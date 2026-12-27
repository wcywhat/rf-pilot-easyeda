"""Scenario B: Power Supply Upgrade Engine (BOM + SCH Primitive + PCB Geometry + Pour Reshape).

Handles:
1. Capacitor voltage overstress / insufficient derating (`CAP_VOLTAGE_OVERSTRESS`, `CAP_VOLTAGE_DERATING_INSUFFICIENT`)
   with cross-scenario precedence exported for `cost_down.py`;
2. Missing LDO / IC decoupling & bulk capacitors (`LDO_MISSING_CAP`, `LDO_OUTPUT_BULK_CAP_MISSING`,
   `MISSING_DECOUPLING_CAP`, `DCDC_MISSING_HOT_LOOP_CAP`, `DECOUPLING_CAP_VALUE_TOO_SMALL`) via synchronized
   SCH+PCB passive insertion or BOM value upgrade;
3. Regulator feedback divider mismatch (`REGULATOR_FB_DIVIDER_MISMATCH`) — only proposes exact swaps when
   datasheet `V_ref` is explicitly known or top/bottom resistors are clearly swapped, otherwise MANUAL_REVIEW;
4. DC-DC nH inductor typo (`DCDC_INDUCTOR_VALUE_TOO_SMALL`) and power-rail series high-R (`POWER_SERIES_HIGH_RESISTANCE`);
5. Power trunk trace widening (`POWER_TRUNK_NECKDOWN`), parallel `NORMAL` power vias (`POWER_VIA_CURRENT_BOTTLENECK`),
   and power copper pour reshaping (`pcb_pour_reshape`);
6. Honest boundary for LDO (SOT-223) -> Switching Buck IC (SOT-23-6) migration requests: outputs an explicit
   MANUAL_REVIEW checklist + verified LCSC parts (`TPS54302DDCR C8598`, etc.) without fake auto-wiring.
"""

from __future__ import annotations

import logging
import subprocess
import math
import re
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.ops import nearest_points, polygonize, unary_union
from shapely.prepared import prep

from rf_pilot.eda.lceda_cli import _OFFLINE_VERIFIED_JLCPCB_CATALOG, search_lcsc_components
from rf_pilot.eprj3.geometry import (
    build_layer_copper_geometry,
    fill_to_geometry,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, SafeEpcb2Patcher
from rf_pilot.eprj3.sch_parser import SchematicDocument
from .cost_down import _extract_smd_package, _parse_catalog_si
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .pi_emc import _is_gnd_net, _is_power_net
from .preflight import PreflightFinding, PreflightReport, _match_pad_to_comp
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    classify_component_role,
    format_capacitance,
    format_inductance,
    format_resistance,
    parse_capacitance_farad,
    parse_inductance_henry,
)

# Verified datasheet reference voltages (V) for explicit FB divider calculations only
_KNOWN_VREF_TABLE: tuple[tuple[str, float], ...] = (
    ("TPS54302", 0.596),
    ("TPS5430", 1.221),
    ("LM317", 1.25),
    ("LM1117", 1.25),
    ("AMS1117-ADJ", 1.25),
    ("AMS1117ADJ", 1.25),
    ("MP1584", 0.80),
    ("MP2359", 0.81),
    ("SY8088", 0.60),
    ("SY8089", 0.60),
    ("MT3608", 0.60),
    ("TPS62", 0.60),
)

_PACKAGE_ORDER = ("0402", "0603", "0805", "1206")


def _find_catalog_part(
    *,
    role: str,
    value_str: str = "",
    value_si: float | None = None,
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> list[dict[str, Any]]:
    cands: list[dict[str, Any]] = []
    if allow_live_lookup and live_session_id:
        try:
            res = search_lcsc_components(
                value=value_str,
                package=package,
                min_voltage_v=min_voltage_v,
                prefer_basic=prefer_basic,
                limit=6,
                session_id=live_session_id,
            )
            cands.extend(res.get("candidates") or [])
        except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError) as exc:
            logging.getLogger(__name__).debug("Live LCSC capacitor lookup unavailable (%s); using offline catalog.", exc)

    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if package and package.upper() != str(item.get("package", "")).upper():
            continue
        desc_u = f"{item.get('description', '')} {item.get('value', '')}".upper()
        if role == "capacitor" and "F" not in str(item.get("value", "")).upper():
            continue
        if role == "resistor" and ("Ω" not in str(item.get("value", "")) and "OHM" not in desc_u):
            continue
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or float(vv) + 1e-6 < min_voltage_v:
                continue
        if value_si is not None:
            it_si = _parse_catalog_si(role, str(item.get("value") or ""))
            if it_si is None:
                continue
            if value_si == 0.0:
                if it_si != 0.0:
                    continue
            elif abs(it_si - value_si) / value_si > 0.05:
                continue
        elif value_str and value_str.strip().upper() not in str(item.get("value") or "").upper():
            continue
        if not any(c.get("lcsc_id") == item["lcsc_id"] for c in cands):
            cands.append(dict(item))

    if prefer_basic:
        cands.sort(key=lambda x: (0 if x.get("is_basic_part") else 1, float(x.get("price_usd") or 99.0), str(x.get("lcsc_id") or "")))
    return cands


def _known_regulator_vref(comp: ComponentPrimitive | None) -> float | None:
    if comp is None:
        return None
    for k in ("Vref", "Reference Voltage", "VFB"):
        raw = comp.attrs.get(k)
        if raw:
            m = re.search(r"(\d+(?:\.\d+)?)\s*V?", str(raw))
            if m:
                v = float(m.group(1))
                if 0.3 <= v <= 2.5:
                    return v
    dev_u = _extract_device_name(comp).upper()
    for token, vref in _KNOWN_VREF_TABLE:
        if token in dev_u:
            return vref
    return None


def _pick_free_sch_spot(sch_doc: SchematicDocument | None, anchor_des: str = "") -> tuple[float, float]:
    """Choose a clean schematic coordinate (0.01-inch units) avoiding existing schematic components."""
    if sch_doc is None or not sch_doc.components:
        return (260.0, -220.0)
    occupied = [(c.x, c.y) for c in sch_doc.components.values() if not c.is_drawing_frame]
    anchor = sch_doc.get_component(anchor_des) if anchor_des else None
    base_x = anchor.x + 80.0 if anchor else (max((p[0] for p in occupied), default=100.0) + 60.0)
    base_y = anchor.y - 40.0 if anchor else -160.0
    for dy in (0.0, -60.0, 60.0, -120.0, 120.0):
        for dx in (0.0, 60.0, 120.0, -60.0, 180.0):
            cx = round(base_x + dx, 2)
            cy = round(base_y + dy, 2)
            if all(math.hypot(cx - ox, cy - oy) >= 45.0 for ox, oy in occupied):
                return (cx, cy)
    return (round(max((p[0] for p in occupied), default=100.0) + 80.0, 2), round(base_y, 2))


# Exact SMD passive dimensions matching SafeEpcb2Patcher._ensure_passive_footprint (in mil):
# (pad_cx, pad_w, pad_h, body_w, body_h)
_PASSIVE_SMD_DIMS: dict[str, tuple[float, float, float, float, float]] = {
    "0402": (17.717, 19.685, 21.26, 39.37, 19.685),
    "0603": (31.496, 31.496, 35.433, 62.992, 31.496),
    "0805": (39.37, 39.37, 49.213, 78.74, 49.213),
    "1206": (62.992, 43.307, 62.992, 125.984, 62.992),
}


def _compute_passive_footprint_geoms(
    px: float,
    py: float,
    angle: float,
    package: str,
) -> tuple[tuple[float, float], tuple[float, float], Any, Any, Any]:
    """Compute exact world (pad1_xy, pad2_xy, pad1_geom, pad2_geom, full_envelope_geom) matching SafeEpcb2Patcher."""
    pkg_norm = SafeEpcb2Patcher._normalize_smd_package(package)
    pad_cx, pad_w, pad_h, body_w, body_h = _PASSIVE_SMD_DIMS.get(pkg_norm, _PASSIVE_SMD_DIMS["0603"])
    px_r = round(float(px), 4)
    py_r = round(float(py), 4)
    ang = float(angle)
    rad = math.radians(ang)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)

    # Local centerY is 0.0 for both pads, so bottom-layer mirror (ly -> -ly) leaves world (wx, wy) invariant
    p1x = round(px_r - pad_cx * cos_a, 4)
    p1y = round(py_r - pad_cx * sin_a, 4)
    p2x = round(px_r + pad_cx * cos_a, 4)
    p2y = round(py_r + pad_cx * sin_a, 4)

    pad1_geom = box(p1x - pad_w / 2.0, p1y - pad_h / 2.0, p1x + pad_w / 2.0, p1y + pad_h / 2.0)
    pad2_geom = box(p2x - pad_w / 2.0, p2y - pad_h / 2.0, p2x + pad_w / 2.0, p2y + pad_h / 2.0)
    hx = round(body_w / 2.0, 3)
    hy = round(body_h / 2.0, 3)
    body_geom = box(px_r - hx, py_r - hy, px_r + hx, py_r + hy)

    if abs(ang % 360.0) > 1e-6:
        pad1_geom = affinity.rotate(pad1_geom, ang, origin=(p1x, p1y))
        pad2_geom = affinity.rotate(pad2_geom, ang, origin=(p2x, p2y))
        body_geom = affinity.rotate(body_geom, ang, origin=(px_r, py_r))

    full_geom = unary_union([pad1_geom, pad2_geom, body_geom])
    return (p1x, p1y), (p2x, p2y), pad1_geom, pad2_geom, full_geom


def _extract_board_polygon(doc: PcbDocument) -> Any | None:
    """Return closed board_outline polygon (supporting non-rectangular outlines) with box fallback."""
    if doc.board_outline:
        segs = [
            LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            for ln in doc.board_outline
            if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 0.2
        ]
        if segs:
            polys = list(polygonize(segs))
            if polys:
                u = unary_union(polys)
                if not u.is_empty:
                    return u
    return _board_bounds_polygon(doc)


def _matching_net_names(doc: PcbDocument, net_name: str) -> set[str]:
    """Collect exact + case-insensitive matching net names present in `doc`."""
    raw = (net_name or "").strip()
    if not raw:
        return set()
    want_u = raw.upper()
    out = {raw, want_u}
    for ln in doc.lines.values():
        if ln.net_name and ln.net_name.strip().upper() == want_u:
            out.add(ln.net_name)
    for ar in doc.arcs.values():
        if ar.net_name and ar.net_name.strip().upper() == want_u:
            out.add(ar.net_name)
    for pd in doc.pads.values():
        if pd.net_name and pd.net_name.strip().upper() == want_u:
            out.add(pd.net_name)
    for vi in doc.vias.values():
        if vi.net_name and vi.net_name.strip().upper() == want_u:
            out.add(vi.net_name)
    for fl in doc.fills.values():
        if fl.net_name and fl.net_name.strip().upper() == want_u:
            out.add(fl.net_name)
    return out


def _build_layer_extra_obstacles(
    doc: PcbDocument,
    layer_id: int,
    *,
    include_all_regions: bool = False,
) -> list[Any]:
    """Collect PROHIBIT/keepout REGION polygons and unnamed solid copper FILLs on `layer_id`."""
    geoms: list[Any] = []
    for rg in doc.regions.values():
        if rg.layer_id not in (layer_id, 0, 12):
            continue
        ptypes_u = {str(x).upper() for x in rg.prohibit_types}
        is_prohibit = (
            include_all_regions
            or rg.prohibits_copper_or_plane
            or str(rg.region_type).upper() == "PROHIBIT"
            or bool(ptypes_u & {"TRACK", "VIA", "COMPONENT", "1", "2", "3", "5"})
        )
        if is_prohibit:
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                geoms.append(g)
    for fl in doc.fills.values():
        if fl.layer_id == layer_id and not fl.net_name and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                geoms.append(fg)
    return geoms


def _build_existing_comp_body_obstacles(doc: PcbDocument, layer_id: int, pad_to_comp: dict[str, str]) -> Any:
    """Build multi-pin IC/package interior body polygons on `layer_id` so new passives never land inside an IC body."""
    pads_by_cid: dict[str, list[PadPrimitive]] = {}
    for pid, pad in doc.pads.items():
        cid = pad_to_comp.get(pid)
        if cid:
            pads_by_cid.setdefault(cid, []).append(pad)

    bodies: list[Any] = []
    for cid, comp in doc.components.items():
        if comp.layer_id != layer_id:
            continue
        fp_u = str(comp.attrs.get("Footprint") or "")
        if fp_u and fp_u in doc.footprint_body_bboxes:
            bx0, by0, bx1, by1 = doc.footprint_body_bboxes[fp_u]
            if bx1 - bx0 > 2.0 and by1 - by0 > 2.0:
                b_box = box(comp.x + bx0, comp.y + by0, comp.x + bx1, comp.y + by1)
                if abs(comp.angle % 360.0) > 1e-6:
                    b_box = affinity.rotate(b_box, comp.angle, origin=(comp.x, comp.y))
                bodies.append(b_box)
        cpads = pads_by_cid.get(cid, [])
        if len(cpads) >= 3:
            hull = MultiPoint([(p.center_x, p.center_y) for p in cpads]).convex_hull
            if not hull.is_empty:
                bodies.append(hull.buffer(4.0))
        elif not cpads:
            bodies.append(Point(comp.x, comp.y).buffer(18.0))
    return unary_union(bodies) if bodies else Polygon()


def _is_pour_connected_to_board_net(doc: PcbDocument, pour_layer: int, pour_geom: Any, net_name: str) -> bool:
    """Verify whether `pour_geom` physically connects to the board's existing pads/vias on `net_name`."""
    if pour_geom is None or pour_geom.is_empty:
        return False
    want_u = net_name.strip().upper()
    net_pads = [p for p in doc.pads.values() if p.net_name.strip().upper() == want_u]
    net_vias = [v for v in doc.vias.values() if v.net_name.strip().upper() == want_u]
    if not net_pads and not net_vias:
        return True
    bridged = pour_geom.buffer(22.0)
    for v in net_vias:
        if bridged.intersects(via_to_geometry(v)):
            return True
    for p in net_pads:
        if (p.layer_id in (pour_layer, 12) or p.hole is not None) and bridged.intersects(pad_to_geometry(p)):
            return True
    for ln in doc.lines.values():
        if ln.layer_id == pour_layer and ln.net_name.strip().upper() == want_u and bridged.intersects(line_to_geometry(ln)):
            return True
    return False


def _route_short_collision_free_trace(
    start_xy: tuple[float, float],
    targets: list[tuple[float, float, PadPrimitive | None]],
    *,
    net_name: str,
    layer_id: int,
    trace_width_mil: float,
    min_clearance_mil: float,
    foreign_obs: Any,
    safe_board_trace: Any | None,
) -> tuple[list[dict[str, Any]], list[Any]]:
    """Try ① straight, ② orthogonal L-shapes, ③ 45° doglegs, ④ compact detours to connect `start_xy` cleanly."""
    sx, sy = round(float(start_xy[0]), 4), round(float(start_xy[1]), 4)
    if not targets:
        return [], []

    width_trials = [round(float(trace_width_mil), 4)]
    if trace_width_mil > 10.0:
        width_trials.append(10.0)
    if trace_width_mil > 8.0:
        width_trials.append(8.0)

    has_obs = foreign_obs is not None and not foreign_obs.is_empty
    prepped_obs = prep(foreign_obs) if has_obs else None

    for w_try in width_trials:
        half_w = w_try / 2.0
        req_buf = half_w + min_clearance_mil + 0.14
        for base_tx, base_ty, tpad in targets:
            attach_pts: list[tuple[float, float]] = [(round(float(base_tx), 4), round(float(base_ty), 4))]
            if tpad is not None and isinstance(tpad.default_pad, dict):
                vx, vy = sx - base_tx, sy - base_ty
                vd = math.hypot(vx, vy)
                if vd > 2.0:
                    pw = float(tpad.default_pad.get("width", 20.0))
                    ph = float(tpad.default_pad.get("height", 20.0))
                    shift = min(pw, ph) * 0.30
                    if shift >= 2.5:
                        cand_att = (round(base_tx + (vx / vd) * shift, 4), round(base_ty + (vy / vd) * shift, 4))
                        if pad_to_geometry(tpad).buffer(-1.0).contains(Point(cand_att)):
                            attach_pts.append(cand_att)

            for tx, ty in attach_pts:
                dist = math.hypot(tx - sx, ty - sy)
                if dist < 0.8:
                    return [], []
                dx, dy = tx - sx, ty - sy
                adx, ady = abs(dx), abs(dy)

                # ① Straight line -> ② Orthogonal L-shapes -> ③ 45° two-segment paths -> ④ Small detours
                cand_polylines: list[list[tuple[float, float]]] = [
                    [(sx, sy), (tx, ty)],
                    [(sx, sy), (tx, sy), (tx, ty)],
                    [(sx, sy), (sx, ty), (tx, ty)],
                ]
                if adx > 2.0 and ady > 2.0:
                    if adx >= ady:
                        step_x = math.copysign(ady, dx)
                        cand_polylines.append([(sx, sy), (round(sx + step_x, 4), ty), (tx, ty)])
                        cand_polylines.append([(sx, sy), (round(tx - step_x, 4), sy), (tx, ty)])
                    else:
                        step_y = math.copysign(adx, dy)
                        cand_polylines.append([(sx, sy), (tx, round(sy + step_y, 4)), (tx, ty)])
                        cand_polylines.append([(sx, sy), (sx, round(ty - step_y, 4)), (tx, ty)])

                # Symmetric 2-segment angled V-deflection around collinear micro-obstacles
                nx, ny = -dy / dist, dx / dist
                mx, my = 0.5 * (sx + tx), 0.5 * (sy + ty)
                for v_off in (22.0, -22.0, 36.0, -36.0):
                    if abs(v_off) <= 0.55 * dist:
                        cand_polylines.append([(sx, sy), (round(mx + nx * v_off, 4), round(my + ny * v_off, 4)), (tx, ty)])

                for d_off in (28.0, -28.0, 48.0, -48.0):
                    cand_polylines.append([(sx, sy), (sx, round(sy + d_off, 4)), (tx, round(sy + d_off, 4)), (tx, ty)])
                    cand_polylines.append([(sx, sy), (round(sx + d_off, 4), sy), (round(sx + d_off, 4), ty), (tx, ty)])

                for raw_pts in cand_polylines:
                    pts: list[tuple[float, float]] = [raw_pts[0]]
                    for pt in raw_pts[1:]:
                        rpt = (round(float(pt[0]), 4), round(float(pt[1]), 4))
                        if math.hypot(rpt[0] - pts[-1][0], rpt[1] - pts[-1][1]) >= 0.6:
                            pts.append(rpt)
                    if len(pts) < 2:
                        continue
                    ls = LineString(pts)
                    if prepped_obs is not None and prepped_obs.intersects(ls.buffer(req_buf, cap_style="round", join_style="round")):
                        continue
                    seg_geoms = [
                        LineString([pts[i], pts[i + 1]]).buffer(half_w, cap_style="round")
                        for i in range(len(pts) - 1)
                    ]
                    trace_u = unary_union(seg_geoms)
                    if safe_board_trace is not None and not safe_board_trace.contains(trace_u):
                        continue
                    if has_obs and trace_u.distance(foreign_obs) < min_clearance_mil + 0.10:
                        continue
                    line_dicts = [
                        {
                            "net": net_name,
                            "layer": layer_id,
                            "start_x": pts[i][0],
                            "start_y": pts[i][1],
                            "end_x": pts[i + 1][0],
                            "end_y": pts[i + 1][1],
                            "width_mil": w_try,
                        }
                        for i in range(len(pts) - 1)
                    ]
                    return line_dicts, seg_geoms
    return [], []


def _collect_same_layer_net_targets(
    doc: PcbDocument,
    origin_xy: tuple[float, float],
    net_name: str,
    layer_id: int,
    anchor_cid: str | None,
    pad_to_comp: dict[str, str],
    *,
    max_dist_mil: float = 320.0,
) -> list[tuple[float, float, PadPrimitive | None]]:
    """Collect nearby same-layer pads, vias, line endpoints & closest line projections for `net_name`."""
    ox, oy = origin_xy
    origin_pt = Point(ox, oy)
    want_u = (net_name or "").strip().upper()
    if not want_u:
        return []

    scored: list[tuple[float, float, float, PadPrimitive | None]] = []
    for pid, pad in doc.pads.items():
        if pad.net_name.strip().upper() != want_u:
            continue
        if pad.layer_id not in (layer_id, 12) and pad.hole is None:
            continue
        d = math.hypot(pad.center_x - ox, pad.center_y - oy)
        if d <= max_dist_mil:
            is_anc = anchor_cid is not None and pad_to_comp.get(pid) == anchor_cid
            # Anchor chip's own pad gets top priority when reachable
            prio = d - (14.0 if is_anc else 0.0)
            scored.append((0.0 if is_anc else 1.0, prio, d, pad))

    pad_targets: list[tuple[float, float, PadPrimitive | None]] = [
        (p.center_x, p.center_y, p)
        for _, _, _, p in sorted(scored, key=lambda t: (t[0], t[1]))
        if p is not None
    ]

    aux_scored: list[tuple[float, float, float]] = []
    for via in doc.vias.values():
        if via.net_name.strip().upper() != want_u:
            continue
        d = math.hypot(via.center_x - ox, via.center_y - oy)
        if d <= max_dist_mil:
            aux_scored.append((d + 4.0, via.center_x, via.center_y))

    for ln in doc.lines.values():
        if ln.layer_id != layer_id or ln.net_name.strip().upper() != want_u:
            continue
        seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if seg.length > 0.2:
            proj = nearest_points(seg, origin_pt)[0]
            dp = math.hypot(proj.x - ox, proj.y - oy)
            if dp <= max_dist_mil:
                aux_scored.append((dp + 12.0, round(proj.x, 4), round(proj.y, 4)))
        for ex, ey in ((ln.start_x, ln.start_y), (ln.end_x, ln.end_y)):
            de = math.hypot(ex - ox, ey - oy)
            if de <= max_dist_mil:
                aux_scored.append((de + 14.0, ex, ey))

    for ar in doc.arcs.values():
        if ar.layer_id != layer_id or ar.net_name.strip().upper() != want_u:
            continue
        for ex, ey in ((ar.start_x, ar.start_y), (ar.end_x, ar.end_y)):
            de = math.hypot(ex - ox, ey - oy)
            if de <= max_dist_mil:
                aux_scored.append((de + 16.0, ex, ey))

    aux_scored.sort(key=lambda t: t[0])
    out = list(pad_targets)
    for _, tx, ty in aux_scored:
        if all(math.hypot(tx - ox_t, ty - oy_t) > 1.5 for ox_t, oy_t, _ in out):
            out.append((tx, ty, None))
    return out[:14]


def _find_pour_via_strap(
    pad_xy: tuple[float, float],
    pad_geom: Any,
    away_from_xy: tuple[float, float],
    *,
    net_name: str,
    layer_id: int,
    trace_width_mil: float,
    min_clearance_mil: float,
    pour_geoms: list[Any],
    foreign_layer_obs: Any,
    foreign_all_obs: Any,
    existing_vias: list[tuple[float, float, float]],
    safe_board_via: Any | None,
    safe_board_trace: Any | None,
    radii: tuple[float, ...],
) -> tuple[dict[str, Any] | None, dict[str, Any] | None, Any | None, Any | None]:
    """Search 30~55 mil around `pad_xy` for a collision-free NORMAL via + short strap into `pour_geoms`."""
    if not pour_geoms:
        return None, None, None, None
    px, py = pad_xy
    ax, ay = away_from_xy
    base_away_deg = math.degrees(math.atan2(py - ay, px - ax))

    hole_dia = 11.811
    via_dia = 23.622
    via_r = via_dia / 2.0
    strap_w = round(float(trace_width_mil), 4)
    half_w = strap_w / 2.0

    has_layer_obs = foreign_layer_obs is not None and not foreign_layer_obs.is_empty
    has_all_obs = foreign_all_obs is not None and not foreign_all_obs.is_empty
    prepped_all = prep(foreign_all_obs) if has_all_obs else None

    # Sort angles so directions pointing away from the opposite pad are tested first
    cand_degs = sorted(
        range(0, 360, 15),
        key=lambda d: abs(((d - base_away_deg + 180.0) % 360.0) - 180.0),
    )

    for r_mil in radii:
        for deg in cand_degs:
            rad = math.radians(deg)
            vx = round(px + r_mil * math.cos(rad), 2)
            vy = round(py + r_mil * math.sin(rad), 2)
            v_pt = Point(vx, vy)
            v_circle = v_pt.buffer(via_r)

            if safe_board_via is not None and not safe_board_via.contains(v_circle):
                continue
            if v_circle.distance(pad_geom) < 3.5:
                continue
            if any(
                math.hypot(vx - evx, vy - evy) < max(via_dia, 0.5 * (via_dia + ev_d)) + min_clearance_mil + 0.15
                for evx, evy, ev_d in existing_vias
            ):
                continue
            if not any(pg.buffer(-4.0).contains(v_pt) or pg.contains(v_circle) for pg in pour_geoms):
                continue
            if prepped_all is not None and prepped_all.intersects(v_pt.buffer(via_r + min_clearance_mil + 0.15)):
                continue
            if has_all_obs and v_circle.distance(foreign_all_obs) < min_clearance_mil + 0.12:
                continue

            strap_geom = LineString([(px, py), (vx, vy)]).buffer(half_w, cap_style="round")
            if safe_board_trace is not None and not safe_board_trace.contains(strap_geom):
                continue
            if has_layer_obs and strap_geom.distance(foreign_layer_obs) < min_clearance_mil + 0.12:
                continue

            ln_dict = {
                "net": net_name,
                "layer": layer_id,
                "start_x": round(px, 4),
                "start_y": round(py, 4),
                "end_x": vx,
                "end_y": vy,
                "width_mil": strap_w,
            }
            via_dict = {
                "net": net_name,
                "x": vx,
                "y": vy,
                "hole_mil": hole_dia,
                "diameter_mil": via_dia,
                "suture": False,
            }
            return ln_dict, via_dict, strap_geom, v_circle
    return None, None, None, None


def _plan_passive_with_reservations(
    doc: PcbDocument,
    *,
    anchor_designator: str = "",
    package: str = "0402",
    layer_id: int = 1,
    net_a: str = "3V3",
    net_b: str = "GND",
    preferred_xy: tuple[float, float] | None = None,
    min_clearance_mil: float = 6.5,
    trace_width_mil: float = 12.0,
    prior_plans: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Internal implementation supporting multi-component reservation awareness without mutating `doc`."""
    pkg_norm = SafeEpcb2Patcher._normalize_smd_package(package)
    eff_layer = int(layer_id) if int(layer_id) in (1, 2) else 1
    copper_layers = doc.copper_layer_ids() or [1, 2]
    if eff_layer not in copper_layers:
        copper_layers = [eff_layer, *copper_layers]

    pad_to_comp = _match_pad_to_comp(doc)
    board_poly = _extract_board_polygon(doc)
    place_clr = float(min_clearance_mil) + 2.0

    safe_board_comp = None
    safe_board_trace = None
    safe_board_via = None
    if board_poly is not None and not board_poly.is_empty:
        safe_board_comp = board_poly.buffer(-max(12.0, place_clr))
        if safe_board_comp.is_empty:
            safe_board_comp = board_poly.buffer(-5.0)
        safe_board_trace = board_poly.buffer(-max(8.0, float(min_clearance_mil)))
        if safe_board_trace.is_empty:
            safe_board_trace = board_poly
        safe_board_via = board_poly.buffer(-15.0)
        if safe_board_via.is_empty:
            safe_board_via = board_poly.buffer(-6.0)

    # Resolve anchor component & anchor power pad coordinates
    anc_u = (anchor_designator or "").strip().upper()
    anchor_cid: str | None = None
    anchor_comp: ComponentPrimitive | None = None
    if anc_u:
        for cid, c in doc.components.items():
            if (c.designator or "").strip().upper() == anc_u or cid.upper() == anc_u:
                anchor_cid = cid
                anchor_comp = c
                break

    net_a_u = (net_a or "").strip().upper()
    net_b_u = (net_b or "").strip().upper()

    anchor_pts: list[tuple[float, float]] = []
    if anchor_cid is not None:
        anc_b_pads = [
            p for pid, p in doc.pads.items()
            if pad_to_comp.get(pid) == anchor_cid and p.net_name.strip().upper() == net_b_u
        ]
        anc_a_pads = [
            p for pid, p in doc.pads.items()
            if pad_to_comp.get(pid) == anchor_cid
            and p.net_name.strip().upper() == net_a_u
            and (p.layer_id in (eff_layer, 12) or p.hole is not None)
        ]
        if anc_a_pads:
            anc_a_pads.sort(
                key=lambda ap: min(
                    (math.hypot(ap.center_x - bp.center_x, ap.center_y - bp.center_y) for bp in anc_b_pads),
                    default=0.0,
                )
            )
            anchor_pts.extend((p.center_x, p.center_y) for p in anc_a_pads[:4])

    if not anchor_pts:
        ref_x = preferred_xy[0] if preferred_xy else (anchor_comp.x if anchor_comp else 200.0)
        ref_y = preferred_xy[1] if preferred_xy else (anchor_comp.y if anchor_comp else 200.0)
        board_a_pads = [
            p for p in doc.pads.values()
            if p.net_name.strip().upper() == net_a_u and (p.layer_id in (eff_layer, 12) or p.hole is not None)
        ]
        if board_a_pads:
            board_a_pads.sort(key=lambda p: math.hypot(p.center_x - ref_x, p.center_y - ref_y))
            anchor_pts.append((board_a_pads[0].center_x, board_a_pads[0].center_y))
        else:
            board_a_lines = [ln for ln in doc.lines.values() if ln.layer_id == eff_layer and ln.net_name.strip().upper() == net_a_u]
            if board_a_lines:
                eps = [(ln.start_x, ln.start_y) for ln in board_a_lines] + [(ln.end_x, ln.end_y) for ln in board_a_lines]
                eps.sort(key=lambda pt: math.hypot(pt[0] - ref_x, pt[1] - ref_y))
                anchor_pts.append(eps[0])
            elif anchor_comp is not None:
                anchor_pts.append((anchor_comp.x, anchor_comp.y))
            elif preferred_xy is not None:
                anchor_pts.append((float(preferred_xy[0]), float(preferred_xy[1])))
            elif board_poly is not None and not board_poly.is_empty:
                c_pt = board_poly.centroid
                anchor_pts.append((round(c_pt.x, 2), round(c_pt.y, 2)))
            else:
                anchor_pts.append((200.0, 200.0))

    # Build reserved geometries from previously scheduled caps in the same reshape batch
    prior_all_geoms: list[Any] = []
    prior_foreign_a_layer: list[Any] = []
    prior_foreign_a_all: list[Any] = []
    prior_foreign_b_layer: list[Any] = []
    prior_foreign_b_all: list[Any] = []
    prior_vias: list[tuple[float, float, float]] = []

    for pp in prior_plans or []:
        if pp.get("pcb_x") is None or pp.get("pcb_y") is None:
            continue
        pp_layer = int(pp.get("layer_id") or 1)
        _, _, pp_p1, pp_p2, pp_full = _compute_passive_footprint_geoms(
            float(pp["pcb_x"]), float(pp["pcb_y"]), float(pp.get("angle") or 0.0), str(pp.get("package") or "0402")
        )
        if pp_layer == eff_layer:
            prior_all_geoms.append(pp_full)
            if str(pp.get("net_a") or "").strip().upper() != net_a_u:
                prior_foreign_a_layer.append(pp_p1)
                prior_foreign_a_all.append(pp_p1)
            if str(pp.get("net_b") or "").strip().upper() != net_a_u:
                prior_foreign_a_layer.append(pp_p2)
                prior_foreign_a_all.append(pp_p2)
            if str(pp.get("net_a") or "").strip().upper() != net_b_u:
                prior_foreign_b_layer.append(pp_p1)
                prior_foreign_b_all.append(pp_p1)
            if str(pp.get("net_b") or "").strip().upper() != net_b_u:
                prior_foreign_b_layer.append(pp_p2)
                prior_foreign_b_all.append(pp_p2)
        for aln in pp.get("auto_lines") or []:
            lg = LineString([(aln["start_x"], aln["start_y"]), (aln["end_x"], aln["end_y"])]).buffer(
                float(aln.get("width_mil", 12.0)) / 2.0, cap_style="round"
            )
            if int(aln.get("layer", 1)) == eff_layer:
                prior_all_geoms.append(lg)
            if str(aln.get("net") or "").strip().upper() != net_a_u:
                if int(aln.get("layer", 1)) == eff_layer:
                    prior_foreign_a_layer.append(lg)
                prior_foreign_a_all.append(lg)
            if str(aln.get("net") or "").strip().upper() != net_b_u:
                if int(aln.get("layer", 1)) == eff_layer:
                    prior_foreign_b_layer.append(lg)
                prior_foreign_b_all.append(lg)
        for avi in pp.get("auto_vias") or []:
            vd = float(avi.get("diameter_mil", 23.622))
            vg = Point(float(avi["x"]), float(avi["y"])).buffer(vd / 2.0)
            prior_vias.append((float(avi["x"]), float(avi["y"]), vd))
            prior_all_geoms.append(vg)
            if str(avi.get("net") or "").strip().upper() != net_a_u:
                prior_foreign_a_layer.append(vg)
                prior_foreign_a_all.append(vg)
            if str(avi.get("net") or "").strip().upper() != net_b_u:
                prior_foreign_b_layer.append(vg)
                prior_foreign_b_all.append(vg)

    # 1) All-obstacle union for component placement on `eff_layer`
    th_pads_all = [pad_to_geometry(p) for p in doc.pads.values() if p.hole is not None and p.layer_id not in (eff_layer, 12)]
    all_copper_obs = unary_union(
        [
            g
            for g in [
                _build_foreign_obstacles(doc, set(), eff_layer),
                *th_pads_all,
                *_build_layer_extra_obstacles(doc, eff_layer, include_all_regions=True),
                *prior_all_geoms,
            ]
            if g is not None and not g.is_empty
        ]
    ) if (doc.pads or doc.lines or doc.arcs or doc.vias or doc.regions or doc.fills or prior_all_geoms) else Polygon()

    comp_body_obs = _build_existing_comp_body_obstacles(doc, eff_layer, pad_to_comp)
    has_all_copper = not all_copper_obs.is_empty
    has_comp_body = not comp_body_obs.is_empty

    _, pad_w_dim, pad_h_dim, _, body_h_dim = _PASSIVE_SMD_DIMS.get(pkg_norm, _PASSIVE_SMD_DIMS["0603"])
    min_center_clear = min(pad_w_dim, pad_h_dim, body_h_dim) / 2.0 + place_clr - 0.3
    prepped_center_block = prep(all_copper_obs.buffer(min_center_clear)) if has_all_copper else None

    # 2) Precompute base foreign obstacle unions for net_a and net_b
    ignore_a = _matching_net_names(doc, net_a)
    ignore_b = _matching_net_names(doc, net_b)
    prohibit_eff = _build_layer_extra_obstacles(doc, eff_layer, include_all_regions=False)
    th_foreign_a = [pad_to_geometry(p) for p in doc.pads.values() if p.hole is not None and p.net_name not in ignore_a]
    th_foreign_b = [pad_to_geometry(p) for p in doc.pads.values() if p.hole is not None and p.net_name not in ignore_b]

    base_foreign_a_layer = unary_union(
        [
            g
            for g in [
                _build_foreign_obstacles(doc, ignore_a, eff_layer),
                *th_foreign_a,
                *prohibit_eff,
                *prior_foreign_a_layer,
            ]
            if g is not None and not g.is_empty
        ]
    )
    base_foreign_b_layer = unary_union(
        [
            g
            for g in [
                _build_foreign_obstacles(doc, ignore_b, eff_layer),
                *th_foreign_b,
                *prohibit_eff,
                *prior_foreign_b_layer,
            ]
            if g is not None and not g.is_empty
        ]
    )

    all_prohibits: list[Any] = []
    for lid_c in copper_layers:
        all_prohibits.extend(_build_layer_extra_obstacles(doc, lid_c, include_all_regions=False))

    base_foreign_a_all = unary_union(
        [
            g
            for g in [
                *(_build_foreign_obstacles(doc, ignore_a, lid_c) for lid_c in copper_layers),
                *th_foreign_a,
                *all_prohibits,
                *prior_foreign_a_all,
            ]
            if g is not None and not g.is_empty
        ]
    )
    base_foreign_b_all = unary_union(
        [
            g
            for g in [
                *(_build_foreign_obstacles(doc, ignore_b, lid_c) for lid_c in copper_layers),
                *th_foreign_b,
                *all_prohibits,
                *prior_foreign_b_all,
            ]
            if g is not None and not g.is_empty
        ]
    )

    # Precompute connected POUR copper polygons for net_a (inner/other layers) and net_b (all copper layers)
    connected_a_pours: list[Any] = []
    connected_b_pours: list[Any] = []
    for lid_c in copper_layers:
        layer_ko = unary_union(_build_layer_extra_obstacles(doc, lid_c, include_all_regions=False))
        if lid_c != eff_layer:
            ga = build_layer_copper_geometry(doc, lid_c, net_a)
            if not ga.is_empty:
                if not layer_ko.is_empty:
                    ga = ga.difference(layer_ko)
                if not ga.is_empty and _is_pour_connected_to_board_net(doc, lid_c, ga, net_a):
                    connected_a_pours.append(ga)
        gb = build_layer_copper_geometry(doc, lid_c, net_b)
        if not gb.is_empty:
            if not layer_ko.is_empty:
                gb = gb.difference(layer_ko)
            if not gb.is_empty and _is_pour_connected_to_board_net(doc, lid_c, gb, net_b):
                connected_b_pours.append(gb)

    existing_via_tuples: list[tuple[float, float, float]] = [
        (v.center_x, v.center_y, v.via_diameter) for v in doc.vias.values()
    ] + prior_vias

    def _placement_valid(cx: float, cy: float, ang: float) -> tuple[bool, tuple[float, float], tuple[float, float], Any, Any, Any]:
        p1_xy, p2_xy, p1_g, p2_g, full_g = _compute_passive_footprint_geoms(cx, cy, ang, pkg_norm)
        if safe_board_comp is not None and not safe_board_comp.contains(full_g):
            return False, p1_xy, p2_xy, p1_g, p2_g, full_g
        if has_comp_body and full_g.intersects(comp_body_obs):
            return False, p1_xy, p2_xy, p1_g, p2_g, full_g
        if has_all_copper and full_g.distance(all_copper_obs) < place_clr + 0.12:
            return False, p1_xy, p2_xy, p1_g, p2_g, full_g
        return True, p1_xy, p2_xy, p1_g, p2_g, full_g

    def _evaluate_candidate(cx: float, cy: float, ang: float) -> dict[str, Any] | None:
        ok, p1_xy, p2_xy, p1_g, p2_g, _ = _placement_valid(cx, cy, ang)
        if not ok:
            return None

        auto_lines: list[dict[str, Any]] = []
        auto_vias: list[dict[str, Any]] = []
        net_a_geoms_layer: list[Any] = []
        net_a_geoms_all: list[Any] = []
        cur_vias = list(existing_via_tuples)

        # Step 2: Connect pad1 (net_a) — include own pad2_geom as foreign obstacle!
        obs_a_layer = p2_g if base_foreign_a_layer.is_empty else base_foreign_a_layer.union(p2_g)
        targets_a = _collect_same_layer_net_targets(
            doc, p1_xy, net_a, eff_layer, anchor_cid, pad_to_comp, max_dist_mil=320.0
        )
        a_lines, a_seg_geoms = _route_short_collision_free_trace(
            p1_xy,
            targets_a,
            net_name=net_a,
            layer_id=eff_layer,
            trace_width_mil=trace_width_mil,
            min_clearance_mil=min_clearance_mil,
            foreign_obs=obs_a_layer,
            safe_board_trace=safe_board_trace,
        )
        net_a_connected = False
        if a_lines:
            auto_lines.extend(a_lines)
            net_a_geoms_layer.extend(a_seg_geoms)
            net_a_geoms_all.extend(a_seg_geoms)
            net_a_connected = True
        elif connected_a_pours:
            obs_a_all = p2_g if base_foreign_a_all.is_empty else base_foreign_a_all.union(p2_g)
            va_ln, va_vi, va_sg, va_vg = _find_pour_via_strap(
                p1_xy,
                p1_g,
                p2_xy,
                net_name=net_a,
                layer_id=eff_layer,
                trace_width_mil=trace_width_mil,
                min_clearance_mil=min_clearance_mil,
                pour_geoms=connected_a_pours,
                foreign_layer_obs=obs_a_layer,
                foreign_all_obs=obs_a_all,
                existing_vias=cur_vias,
                safe_board_via=safe_board_via,
                safe_board_trace=safe_board_trace,
                radii=(30.0, 35.0, 40.0, 46.0, 52.0, 55.0),
            )
            if va_ln is not None and va_vi is not None:
                auto_lines.append(va_ln)
                auto_vias.append(va_vi)
                net_a_geoms_layer.append(va_sg)
                net_a_geoms_all.extend([va_sg, va_vg])
                cur_vias.append((va_vi["x"], va_vi["y"], va_vi["diameter_mil"]))
                net_a_connected = True

        # Step 3: Connect pad2 (net_b / GND) — include own pad1_geom + planned net_a copper as foreign obstacles!
        extra_b_layer = unary_union([p1_g, *net_a_geoms_layer])
        extra_b_all = unary_union([p1_g, *net_a_geoms_all])
        obs_b_layer = extra_b_layer if base_foreign_b_layer.is_empty else base_foreign_b_layer.union(extra_b_layer)
        obs_b_all = extra_b_all if base_foreign_b_all.is_empty else base_foreign_b_all.union(extra_b_all)

        net_b_connected = False
        if connected_b_pours:
            # Case A: Connected GND pour exists -> short 12-mil strap + NORMAL GND via (30~52 mil)
            vb_ln, vb_vi, _, _ = _find_pour_via_strap(
                p2_xy,
                p2_g,
                p1_xy,
                net_name=net_b,
                layer_id=eff_layer,
                trace_width_mil=trace_width_mil,
                min_clearance_mil=min_clearance_mil,
                pour_geoms=connected_b_pours,
                foreign_layer_obs=obs_b_layer,
                foreign_all_obs=obs_b_all,
                existing_vias=cur_vias,
                safe_board_via=safe_board_via,
                safe_board_trace=safe_board_trace,
                radii=(32.0, 36.0, 40.0, 44.0, 48.0, 52.0, 30.0),
            )
            if vb_ln is not None and vb_vi is not None:
                auto_lines.append(vb_ln)
                auto_vias.append(vb_vi)
                net_b_connected = True

        if not net_b_connected:
            # Case B (or fallback when via spot around pad2 is blocked): direct same-layer short trace <= 320 mil
            targets_b = _collect_same_layer_net_targets(
                doc, p2_xy, net_b, eff_layer, anchor_cid, pad_to_comp, max_dist_mil=320.0
            )
            b_lines, _ = _route_short_collision_free_trace(
                p2_xy,
                targets_b,
                net_name=net_b,
                layer_id=eff_layer,
                trace_width_mil=trace_width_mil,
                min_clearance_mil=min_clearance_mil,
                foreign_obs=obs_b_layer,
                safe_board_trace=safe_board_trace,
            )
            if b_lines:
                auto_lines.extend(b_lines)
                net_b_connected = True

        fully_conn = bool(net_a_connected and net_b_connected)
        fallback_note = ""
        if not fully_conn:
            missing_nets = []
            if not net_a_connected:
                missing_nets.append(f"电源端 '{net_a}' (Pin 1)")
            if not net_b_connected:
                missing_nets.append(f"接地端 '{net_b}' (Pin 2)")
            joined_missing = " 与 ".join(missing_nets)
            fallback_note = (
                f"新增 {pkg_norm} 电容在 ({round(cx, 2)}, {round(cy, 2)}) mil 处已安全避障放置并绑定 PAD_NET，"
                f"但周围被异网走线/焊盘高密度封锁（无法满足 ≥{min_clearance_mil:g} mil 安全间距且无可用同网内层铺铜），"
                f"为严防强行穿线撞短路，{joined_missing} 暂保留干净飞线，请在嘉立创EDA中手动推挤微调接通。"
            )

        tot_len = sum(
            math.hypot(ln["end_x"] - ln["start_x"], ln["end_y"] - ln["start_y"])
            for ln in auto_lines
        )
        return {
            "pcb_x": round(float(cx), 4),
            "pcb_y": round(float(cy), 4),
            "angle": float(ang),
            "layer_id": eff_layer,
            "pad1_xy": p1_xy,
            "pad2_xy": p2_xy,
            "auto_lines": auto_lines,
            "auto_vias": auto_vias,
            "net_a_connected": net_a_connected,
            "net_b_connected": net_b_connected,
            "fully_connected": fully_conn,
            "fallback_ratline_note": fallback_note,
            "_score": (
                2 if fully_conn else (1 if (net_a_connected or net_b_connected) else 0),
                -round(tot_len, 2),
                -len(auto_lines),
                0 if ang in (0.0, 90.0) else -1,
            ),
        }

    def _ordered_angles_toward(cx: float, cy: float, ax: float, ay: float) -> list[float]:
        # Order (0, 90, 180, 270) so pad1 (-pad_cx * cos, -pad_cx * sin) faces closest to anchor (ax, ay)
        angs = [0.0, 90.0, 180.0, 270.0]
        angs.sort(
            key=lambda a: (
                round(
                    math.hypot(
                        (cx - 18.0 * math.cos(math.radians(a))) - ax,
                        (cy - 18.0 * math.sin(math.radians(a))) - ay,
                    ),
                    1,
                ),
                0 if a in (0.0, 90.0) else 1,
            )
        )
        return angs

    best_partial: dict[str, Any] | None = None

    # Priority 0: Explicit valid `preferred_xy`
    if preferred_xy is not None:
        px0, py0 = round(float(preferred_xy[0]), 2), round(float(preferred_xy[1]), 2)
        ax0, ay0 = anchor_pts[0]
        pref_hits: list[dict[str, Any]] = []
        for ang in _ordered_angles_toward(px0, py0, ax0, ay0):
            ev = _evaluate_candidate(px0, py0, ang)
            if ev is not None:
                pref_hits.append(ev)
        if pref_hits:
            pref_hits.sort(key=lambda d: d["_score"], reverse=True)
            if pref_hits[0]["fully_connected"]:
                top_res = dict(pref_hits[0])
                top_res.pop("_score", None)
                return top_res
            best_partial = pref_hits[0]

    # Step 1: Concentric ring search from close to far around anchor power pad(s)
    search_radii = (48.0, 56.0, 68.0, 82.0, 98.0, 118.0, 145.0, 180.0, 220.0, 265.0)
    tested_centers: set[tuple[int, int]] = set()

    for r_mil in search_radii:
        ring_full_hits: list[dict[str, Any]] = []
        for ax, ay in anchor_pts:
            for deg in range(0, 360, 15):
                rad = math.radians(deg)
                cx = round(ax + r_mil * math.cos(rad), 2)
                cy = round(ay + r_mil * math.sin(rad), 2)
                ckey = (int(round(cx * 2.0)), int(round(cy * 2.0)))
                if ckey in tested_centers:
                    continue
                tested_centers.add(ckey)
                if prepped_center_block is not None and prepped_center_block.contains(Point(cx, cy)):
                    continue
                for ang in _ordered_angles_toward(cx, cy, ax, ay):
                    ev = _evaluate_candidate(cx, cy, ang)
                    if ev is None:
                        continue
                    if ev["fully_connected"]:
                        ring_full_hits.append(ev)
                        break
                    if best_partial is None or ev["_score"] > best_partial["_score"]:
                        best_partial = ev
        if ring_full_hits:
            ring_full_hits.sort(key=lambda d: d["_score"], reverse=True)
            top_res = dict(ring_full_hits[0])
            top_res.pop("_score", None)
            return top_res

    if best_partial is not None:
        top_res = dict(best_partial)
        top_res.pop("_score", None)
        return top_res

    # Board-wide safe fallback scan if all 265-mil rings around anchor were 100% occupied
    ax0, ay0 = anchor_pts[0]
    if safe_board_comp is not None and not safe_board_comp.is_empty:
        minx, miny, maxx, maxy = safe_board_comp.bounds
    else:
        minx, miny, maxx, maxy = ax0 - 450.0, ay0 - 450.0, ax0 + 450.0, ay0 + 450.0

    grid_pts: list[tuple[float, float]] = []
    gy = miny + 15.0
    while gy <= maxy - 15.0:
        gx = minx + 15.0
        while gx <= maxx - 15.0:
            grid_pts.append((round(gx, 2), round(gy, 2)))
            gx += 45.0
        gy += 45.0
    grid_pts.sort(key=lambda pt: math.hypot(pt[0] - ax0, pt[1] - ay0))

    for gx, gy in grid_pts:
        if prepped_center_block is not None and prepped_center_block.contains(Point(gx, gy)):
            continue
        for ang in (0.0, 90.0):
            ev = _evaluate_candidate(gx, gy, ang)
            if ev is not None:
                top_res = dict(ev)
                top_res.pop("_score", None)
                return top_res

    # Ultimate fallback when board has zero free interior area: return anchor offset without auto_lines
    fx = round(ax0 + 120.0, 4)
    fy = round(ay0, 4)
    p1_xy, p2_xy, _, _, _ = _compute_passive_footprint_geoms(fx, fy, 0.0, pkg_norm)
    return {
        "pcb_x": fx,
        "pcb_y": fy,
        "angle": 0.0,
        "layer_id": eff_layer,
        "pad1_xy": p1_xy,
        "pad2_xy": p2_xy,
        "auto_lines": [],
        "auto_vias": [],
        "net_a_connected": False,
        "net_b_connected": False,
        "fully_connected": False,
        "fallback_ratline_note": (
            f"整板可用净空极度受限，新 {pkg_norm} 电容暂置于 ({fx:.1f}, {fy:.1f}) mil 并绑定 PAD_NET 飞线，"
            "未自动拉线打孔以防短路，请人工腾挪空间并连线。"
        ),
    }


def plan_added_passive_auto_connections(
    doc: PcbDocument,
    *,
    anchor_designator: str = "",
    package: str = "0402",
    layer_id: int = 1,
    net_a: str = "3V3",
    net_b: str = "GND",
    preferred_xy: tuple[float, float] | None = None,
    min_clearance_mil: float = 6.5,
    trace_width_mil: float = 12.0,
) -> dict[str, Any]:
    """Deterministically plan collision-safe nearby SMD placement + last-centimeter net_a/net_b copper traces & vias."""
    return _plan_passive_with_reservations(
        doc,
        anchor_designator=anchor_designator,
        package=package,
        layer_id=layer_id,
        net_a=net_a,
        net_b=net_b,
        preferred_xy=preferred_xy,
        min_clearance_mil=min_clearance_mil,
        trace_width_mil=trace_width_mil,
        prior_plans=None,
    )


def _pick_free_pcb_spot_near(
    doc: PcbDocument,
    anchor_x: float,
    anchor_y: float,
    *,
    clearance_radius_mil: float = 48.0,
    layer_id: int = 1,
) -> tuple[float, float] | None:
    """Try placing a decoupling cap close to an IC/LDO inside board_outline without collisions."""
    board_poly = _board_bounds_polygon(doc)
    obs: list[Any] = []
    for p in doc.pads.values():
        if p.layer_id in (layer_id, 12):
            obs.append(Point(p.center_x, p.center_y).buffer(16.0))
    for v in doc.vias.values():
        obs.append(Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 6.0))
    for c in doc.components.values():
        if c.layer_id == layer_id:
            obs.append(Point(c.x, c.y).buffer(32.0))
    for rg in doc.regions.values():
        if rg.layer_id in (layer_id, 0, 12):
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                obs.append(g)
    obs_u = unary_union(obs) if obs else None

    for r in (90.0, 130.0, 170.0, 210.0):
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            cx = round(anchor_x + r * math.cos(rad), 2)
            cy = round(anchor_y + r * math.sin(rad), 2)
            pt = Point(cx, cy)
            if board_poly is not None and not board_poly.buffer(-clearance_radius_mil).contains(pt):
                continue
            if obs_u is not None and pt.buffer(clearance_radius_mil).intersects(obs_u):
                continue
            return (cx, cy)
    return None


def _find_parallel_power_via_spots(
    doc: PcbDocument,
    rail_net: str,
    center_x: float,
    center_y: float,
    *,
    count: int = 2,
    hole_mil: float = 11.811,
    dia_mil: float = 23.622,
    min_clearance_mil: float = 6.5,
) -> list[tuple[float, float]]:
    """Find collision-free nearby coordinates for parallel NORMAL power vias."""
    copper_layers = doc.copper_layer_ids() or [1, 2]
    board_poly = _board_bounds_polygon(doc)
    obs_list = [_build_foreign_obstacles(doc, {rail_net}, lid) for lid in copper_layers]
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                obs_list.append(g)
    placed: list[tuple[float, float]] = [(v.center_x, v.center_y) for v in doc.vias.values()]
    via_rad = dia_mil / 2.0
    spots: list[tuple[float, float]] = []

    for radius in (32.0, 42.0, 54.0, 66.0):
        for deg in range(0, 360, 30):
            if len(spots) >= count:
                return spots
            rad = math.radians(deg)
            cx = round(center_x + radius * math.cos(rad), 2)
            cy = round(center_y + radius * math.sin(rad), 2)
            pt = Point(cx, cy)
            disc = pt.buffer(via_rad + min_clearance_mil)
            if board_poly is not None and not board_poly.buffer(-15.0).contains(pt):
                continue
            if any(math.hypot(cx - px, cy - py) < dia_mil + min_clearance_mil for px, py in placed):
                continue
            if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_list):
                continue
            placed.append((cx, cy))
            spots.append((cx, cy))
    return spots


def _compute_power_pour_coords(
    doc: PcbDocument,
    rail_net: str,
    existing_pour_poly: Any | None = None,
    expand_mil: float = 40.0,
) -> list[tuple[float, float]] | None:
    """Compute a clean rectangular/polygon boundary inside board_outline covering rail pads or expanding an existing pour."""
    board_poly = _board_bounds_polygon(doc)
    if existing_pour_poly is not None and not existing_pour_poly.is_empty:
        bx0, by0, bx1, by1 = existing_pour_poly.bounds
        x0, y0, x1, y1 = bx0 - expand_mil, by0 - expand_mil, bx1 + expand_mil, by1 + expand_mil
    else:
        rail_u = rail_net.strip().upper()
        pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name.strip().upper() == rail_u]
        if not pts:
            return None
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x0, y0, x1, y1 = min(xs) - 80.0, min(ys) - 80.0, max(xs) + 80.0, max(ys) + 80.0

    if board_poly is not None and not board_poly.is_empty:
        ox0, oy0, ox1, oy1 = board_poly.bounds
        inset = 15.0
        x0 = max(x0, ox0 + inset)
        y0 = max(y0, oy0 + inset)
        x1 = min(x1, ox1 - inset)
        y1 = min(y1, oy1 - inset)
    if x1 - x0 < 30.0 or y1 - y0 < 30.0:
        return None
    return [
        (round(x0, 2), round(y0, 2)),
        (round(x1, 2), round(y0, 2)),
        (round(x1, 2), round(y1, 2)),
        (round(x0, 2), round(y1, 2)),
    ]


def build_power_upgrade_reshape_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    *,
    sch_doc: SchematicDocument | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> tuple[list[dict[str, Any]], dict[str, float], set[str], set[str]]:
    """Build Scenario B power upgrade items + (protected_min_voltage_by_des, protected_designators, covered_finding_keys)."""
    items: list[dict[str, Any]] = []
    protected_min_voltage_by_des: dict[str, float] = {}
    protected_designators: set[str] = set()
    covered_finding_keys: set[tuple[str, str, str]] = set()

    comp_pins, _ = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    des_to_comp = {(c.designator or cid).strip().upper(): c for cid, c in doc.components.items()}
    pad_to_comp = _match_pad_to_comp(doc)
    board_poly = _board_bounds_polygon(doc)

    # Track scheduled additions so duplicate MISSING_DECOUPLING_CAP on the same rail isn't added twice
    scheduled_new_cap_rails: set[tuple[str, str]] = set()  # (rail_upper, cap_kind)
    scheduled_pour_targets: set[tuple[str, int]] = set()
    scheduled_pcb_plans: list[dict[str, Any]] = []

    for f in preflight_report.findings:
        des = f.designators[0] if f.designators else ""
        des_u = des.strip().upper()
        comp = des_to_comp.get(des_u)
        net_u = (f.net_name or "").strip().upper()
        fkey = (f.code, des_u, net_u)

        # 1. Capacitor voltage overstress / insufficient derating
        if f.code in ("CAP_VOLTAGE_OVERSTRESS", "CAP_VOLTAGE_DERATING_INSUFFICIENT") and comp is not None:
            covered_finding_keys.add(fkey)
            rail_v = float(f.metrics.get("rail_voltage_v") or _infer_nominal_rail_voltage(f.net_name) or 12.0)
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            protected_min_voltage_by_des[des_u] = max(protected_min_voltage_by_des.get(des_u, 0.0), req_v)
            protected_designators.add(des_u)

            pkg = _extract_smd_package(comp) or "0603"
            cap_f = parse_capacitance_farad(comp)
            val_s = format_capacitance(cap_f) if cap_f is not None else str(comp.attrs.get("Value") or "10uF").strip()
            if not val_s or val_s.startswith("={"):
                val_s = "10uF"

            same_pkg_cands = _find_catalog_part(
                role="capacitor",
                value_str=val_s,
                value_si=cap_f,
                package=pkg,
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            )
            if same_pkg_cands:
                top = same_pkg_cands[0]
                tier = "P0_CRITICAL" if f.code == "CAP_VOLTAGE_OVERSTRESS" else "P1_RECOMMENDED"
                items.append(
                    {
                        "tier": tier,
                        "domain": "power_upgrade",
                        "title": f"升级电容耐压 {des} -> {top['voltage_rating']} ({top['lcsc_id']})",
                        "plain_summary": (
                            f"电源轨 '{f.net_name}' (~{rail_v:g}V) 上的电容 {des} 当前耐压不足，有击穿或直流偏置容值暴跌风险；"
                            f"建议保持同封装 {pkg} 不变，将原理图/PCB/BOM 同步升级为 {top['lcsc_id']} ({top['mpn']}，{top['value']} {top['voltage_rating']}，{top.get('jlcpcb_part_class', '')})。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": des,
                            "lcsc_id": top["lcsc_id"],
                            "mpn": top.get("mpn", ""),
                            "manufacturer": top.get("manufacturer", ""),
                            "value": top.get("value", val_s),
                            "voltage_rating": top.get("voltage_rating", f"{req_v:g}V"),
                            "package": top.get("package", pkg),
                            "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                            "min_voltage_v": req_v,
                            "reason": f"电源轨 '{f.net_name}' (~{rail_v:g}V) 电容耐压升级至 ≥{req_v:g}V",
                        },
                        "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn", "manufacturer"],
                        "risk_note": "同封装三端同步换料，不改变 PCB 焊盘位置。",
                    }
                )
            else:
                # Try larger package fallback -> MANUAL_REVIEW with package warning!
                larger_cand = None
                if pkg in _PACKAGE_ORDER:
                    for alt_pkg in _PACKAGE_ORDER[_PACKAGE_ORDER.index(pkg) + 1 :]:
                        alt = _find_catalog_part(
                            role="capacitor",
                            value_str=val_s,
                            value_si=cap_f,
                            package=alt_pkg,
                            min_voltage_v=req_v,
                            prefer_basic=True,
                            allow_live_lookup=allow_live_lookup,
                            live_session_id=live_session_id,
                        )
                        if alt:
                            larger_cand = alt[0]
                            break
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"电容 {des} 耐压升规需扩封装 ({pkg} -> {larger_cand['package'] if larger_cand else '更大封装'})",
                        "plain_summary": (
                            f"电源轨 '{f.net_name}' 上的 {des} ({pkg} {val_s}) 需升级到 ≥{req_v:g}V，"
                            f"但同封装 {pkg} 下无匹配耐压料号"
                            + (
                                f"（更大封装 {larger_cand['package']} 备选：{larger_cand['lcsc_id']} {larger_cand['mpn']}），需修改 PCB 封装。"
                                if larger_cand
                                else "，请人工在商城选型并调整封装。"
                            )
                        ),
                        "finding_codes": [f.code],
                        "designators": [des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {"designator": des, "required_voltage_v": req_v, "candidate": larger_cand or {}},
                        "adjustable_fields": [],
                        "risk_note": "封装尺寸变更，不可静默仅改 BOM。",
                    }
                )
            continue

        # 2. Existing small pF decoupling cap on power rail -> upgrade value to 100nF
        if f.code == "DECOUPLING_CAP_VALUE_TOO_SMALL":
            covered_finding_keys.add(fkey)
            cap_des = next((d for d in f.designators[1:] if d.upper().startswith("C")), "")
            cap_comp = des_to_comp.get(cap_des.upper()) if cap_des else None
            if cap_comp is not None:
                protected_designators.add(cap_des.upper())
                rail_v = _infer_nominal_rail_voltage(f.net_name) or 3.3
                req_v = 25.0 if rail_v >= 10.0 else 16.0
                protected_min_voltage_by_des[cap_des.upper()] = req_v
                pkg = _extract_smd_package(cap_comp) or "0402"
                cands = _find_catalog_part(
                    role="capacitor",
                    value_str="100nF",
                    value_si=100e-9,
                    package=pkg,
                    min_voltage_v=req_v,
                    prefer_basic=True,
                    allow_live_lookup=allow_live_lookup,
                    live_session_id=live_session_id,
                )
                if cands:
                    top = cands[0]
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"退耦电容容值升级 {cap_des} -> 100nF ({top['lcsc_id']})",
                            "plain_summary": (
                                f"电源轨 '{f.net_name}' 上的退耦电容 {cap_des} 当前为皮法级，无法滤除供电纹波；"
                                f"建议三端同步替换为 100nF {top['voltage_rating']} ({top['lcsc_id']} {top['mpn']})。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [cap_des],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": cap_des,
                                "lcsc_id": top["lcsc_id"],
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": "100nF",
                                "voltage_rating": top.get("voltage_rating", "16V"),
                                "package": pkg,
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", "Basic Part"),
                                "reason": "电源退耦电容从 pF 级修正为 100nF",
                            },
                            "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn"],
                            "risk_note": "同步修改原理图、PCB 与 BOM 容值，不改变焊盘。",
                        }
                    )
            continue

        # 3. Missing LDO / IC decoupling or bulk cap -> synchronized SCH + PCB passive insertion
        if f.code in ("LDO_MISSING_CAP", "LDO_OUTPUT_BULK_CAP_MISSING", "MISSING_DECOUPLING_CAP", "DCDC_MISSING_HOT_LOOP_CAP"):
            covered_finding_keys.add(fkey)
            rail = f.net_name or "3V3"
            is_bulk = f.code in ("LDO_MISSING_CAP", "LDO_OUTPUT_BULK_CAP_MISSING")
            cap_kind = "bulk" if is_bulk else "decoupling"
            if (rail.upper(), cap_kind) in scheduled_new_cap_rails:
                continue
            scheduled_new_cap_rails.add((rail.upper(), cap_kind))

            rail_v = _infer_nominal_rail_voltage(rail) or 3.3
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            target_val = "10uF" if is_bulk else "100nF"
            target_si = 10e-6 if is_bulk else 100e-9
            pref_pkg = "0603" if is_bulk else "0402"
            cands = _find_catalog_part(
                role="capacitor",
                value_str=target_val,
                value_si=target_si,
                package=pref_pkg,
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            ) or _find_catalog_part(
                role="capacitor",
                value_str=target_val,
                value_si=target_si,
                package="0805" if is_bulk else "0603",
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            )
            top = cands[0] if cands else {
                "lcsc_id": "C19702" if is_bulk else "C1525",
                "mpn": "CL10A106KP8NNNC" if is_bulk else "CL05B104KO5NNNC",
                "manufacturer": "Samsung",
                "package": pref_pkg,
                "value": target_val,
                "voltage_rating": "10V" if is_bulk else "16V",
            }
            sch_x, sch_y = _pick_free_sch_spot(sch_doc, anchor_des=des)
            chosen_pkg = str(top.get("package", pref_pkg))
            comp_layer = comp.layer_id if (comp is not None and comp.layer_id in (1, 2)) else 1
            if scheduled_pcb_plans:
                auto_conn = _plan_passive_with_reservations(
                    doc,
                    anchor_designator=des,
                    package=chosen_pkg,
                    layer_id=comp_layer,
                    net_a=rail,
                    net_b="GND",
                    min_clearance_mil=min_clearance_mil,
                    trace_width_mil=12.0,
                    prior_plans=scheduled_pcb_plans,
                )
            else:
                auto_conn = plan_added_passive_auto_connections(
                    doc,
                    anchor_designator=des,
                    package=chosen_pkg,
                    layer_id=comp_layer,
                    net_a=rail,
                    net_b="GND",
                    min_clearance_mil=min_clearance_mil,
                    trace_width_mil=12.0,
                )
            scheduled_pcb_plans.append(
                {
                    **auto_conn,
                    "package": chosen_pkg,
                    "net_a": rail,
                    "net_b": "GND",
                }
            )
            fully_conn = bool(auto_conn.get("fully_connected"))
            n_auto_lines = len(auto_conn.get("auto_lines") or [])
            n_auto_vias = len(auto_conn.get("auto_vias") or [])
            if fully_conn:
                summary_txt = (
                    f"{des or '电源芯片'} 的供电轨 '{rail}' 缺少{'微法级储能稳压电容' if is_bulk else '100nF 高频退耦电容'}；"
                    f"确认后将在原理图自动新增电容（接入 {rail} 与 GND），同步在 PCB ({auto_conn['pcb_x']:.1f}, {auto_conn['pcb_y']:.1f}) mil "
                    f"就近防撞摆位并自动生成 {n_auto_lines} 段短铜线"
                    + (f"与 {n_auto_vias} 颗 NORMAL 过孔" if n_auto_vias else "")
                    + f"直连电源与地（消灭飞线，BOM 料号 {top['lcsc_id']}）。"
                )
                risk_txt = (
                    f"新电容已通过 Shapely 全层防撞校验（异网净距 ≥{min_clearance_mil:g} mil），"
                    f"自动生成最后一厘米短铜线"
                    + ("与 NORMAL 过孔" if n_auto_vias else "")
                    + "，重铺铜后零飞线连通。"
                )
            else:
                summary_txt = (
                    f"{des or '电源芯片'} 的供电轨 '{rail}' 缺少{'微法级储能稳压电容' if is_bulk else '100nF 高频退耦电容'}；"
                    f"确认后将在原理图自动新增电容（接入 {rail} 与 GND），同步在 PCB 安全空白区放置封装焊盘与 BOM 条目（{top['lcsc_id']}），"
                    "受异网密集走线阻挡的引脚将安全保留飞线（详见 ECO.md 提示）。"
                )
                risk_txt = str(auto_conn.get("fallback_ratline_note") or (
                    "周围异网走线密集封锁，为避免强行穿线短路，未接通端仅安全放置焊盘与网络飞线 (PAD_NET)，请按 ECO.md 手动微调。"
                ))
            tier = "P0_CRITICAL" if f.code == "DCDC_MISSING_HOT_LOOP_CAP" else "P1_RECOMMENDED"
            items.append(
                {
                    "tier": tier,
                    "domain": "power_upgrade",
                    "title": f"在 '{rail}' 电源轨补增{'储能稳压' if is_bulk else '高频退耦'}电容 ({top['value']} {top['package']})",
                    "plain_summary": summary_txt,
                    "finding_codes": [f.code],
                    "designators": [des] if des else [],
                    "nets": [rail, "GND"],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "sch_primitive_patch",
                    "params": {
                        "op": "add_passive_component",
                        "role": "capacitor",
                        "prefix": "C",
                        "value": top.get("value", target_val),
                        "package": chosen_pkg,
                        "lcsc_id": top.get("lcsc_id", ""),
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "voltage_rating": top.get("voltage_rating", f"{req_v:g}V"),
                        "net_a": rail,
                        "net_b": "GND",
                        "sch_x": sch_x,
                        "sch_y": sch_y,
                        "pcb_x": auto_conn["pcb_x"],
                        "pcb_y": auto_conn["pcb_y"],
                        "angle": auto_conn["angle"],
                        "layer_id": auto_conn["layer_id"],
                        "pad1_xy": list(auto_conn["pad1_xy"]),
                        "pad2_xy": list(auto_conn["pad2_xy"]),
                        "auto_lines": auto_conn["auto_lines"],
                        "auto_vias": auto_conn["auto_vias"],
                        "net_a_connected": auto_conn["net_a_connected"],
                        "net_b_connected": auto_conn["net_b_connected"],
                        "fully_connected": auto_conn["fully_connected"],
                        "fallback_ratline_note": auto_conn["fallback_ratline_note"],
                        "anchor_designator": des,
                    },
                    "adjustable_fields": ["value", "package", "lcsc_id", "voltage_rating", "net_a", "net_b"],
                    "risk_note": risk_txt,
                }
            )
            continue

        # 4. Regulator FB divider mismatch (strictly no guessing when V_ref unknown!)
        if f.code == "REGULATOR_FB_DIVIDER_MISMATCH":
            covered_finding_keys.add(fkey)
            reg_des = f.designators[0] if len(f.designators) >= 1 else ""
            rt_des = f.designators[1] if len(f.designators) >= 2 else ""
            rb_des = f.designators[2] if len(f.designators) >= 3 else ""
            r_top = float(f.metrics.get("r_top_ohm") or 0.0)
            r_bot = float(f.metrics.get("r_bot_ohm") or 0.0)
            v_target = float(f.metrics.get("target_rail_v") or 0.0)
            reg_comp = des_to_comp.get(reg_des.upper()) if reg_des else None
            known_vref = _known_regulator_vref(reg_comp)

            can_swap_top_bot = False
            if r_top > 0 and r_bot > 0 and v_target > 0:
                swapped_gain = 1.0 + (r_bot / r_top)
                orig_gain = 1.0 + (r_top / r_bot)
                if known_vref is not None:
                    v_swapped = known_vref * swapped_gain
                    if abs(v_swapped - v_target) / v_target <= 0.10:
                        can_swap_top_bot = True
                else:
                    # Unambiguous top/bottom swap check against standard regulator V_ref rails
                    for std_vref in (0.60, 0.80, 1.25):
                        v_orig = std_vref * orig_gain
                        v_swapped = std_vref * swapped_gain
                        if abs(v_swapped - v_target) / v_target <= 0.06 and abs(v_orig - v_target) / v_target >= 0.40:
                            can_swap_top_bot = True
                            break

            if can_swap_top_bot and rt_des and rb_des:
                rt_comp = des_to_comp.get(rt_des.upper())
                rb_comp = des_to_comp.get(rb_des.upper())
                rt_pkg = _extract_smd_package(rt_comp) if rt_comp else "0402"
                rb_pkg = _extract_smd_package(rb_comp) if rb_comp else "0402"
                rt_new_val = format_resistance(r_bot)
                rb_new_val = format_resistance(r_top)
                rt_cands = _find_catalog_part(role="resistor", value_str=rt_new_val, value_si=r_bot, package=rt_pkg or "0402")
                rb_cands = _find_catalog_part(role="resistor", value_str=rb_new_val, value_si=r_top, package=rb_pkg or "0402")
                protected_designators.update({rt_des.upper(), rb_des.upper()})
                for r_d, new_v, cand_list in ((rt_des, rt_new_val, rt_cands), (rb_des, rb_new_val, rb_cands)):
                    top = cand_list[0] if cand_list else {}
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "power_upgrade",
                            "title": f"对调 FB 反馈电阻 {r_d} -> {new_v} (修正 '{reg_des}' 分压反接)",
                            "plain_summary": (
                                f"稳压芯片 {reg_des} 的上下反馈分压电阻 {rt_des}({format_resistance(r_top)}) 与 {rb_des}({format_resistance(r_bot)}) 明显贴反，"
                                f"对调后 (1 + Rtop/Rbot) 与目标轨 {v_target:g}V 吻合。确认后三端同步修正 {r_d} 阻值为 {new_v}。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [r_d],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": r_d,
                                "lcsc_id": top.get("lcsc_id", ""),
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": new_v,
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                                "reason": f"修正 {reg_des} 上下反馈电阻反接",
                            },
                            "adjustable_fields": ["value", "lcsc_id", "mpn"],
                            "risk_note": "请核对芯片规格书确认基准电压 Vref。",
                        }
                    )
            elif known_vref is not None and r_bot > 0 and v_target > known_vref and rt_des:
                r_top_need = r_bot * (v_target / known_vref - 1.0)
                rt_comp = des_to_comp.get(rt_des.upper())
                rt_pkg = _extract_smd_package(rt_comp) if rt_comp else "0402"
                rt_cands = _find_catalog_part(role="resistor", value_si=r_top_need, package=rt_pkg or "0402")
                if rt_cands:
                    top = rt_cands[0]
                    protected_designators.add(rt_des.upper())
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "power_upgrade",
                            "title": f"修正 FB 上拉电阻 {rt_des} -> {top['value']} (Vref={known_vref}V)",
                            "plain_summary": (
                                f"稳压芯片 {reg_des} 已知基准电压 Vref={known_vref}V、目标输出 {v_target:g}V、"
                                f"下电阻 {rb_des}={format_resistance(r_bot)}，计算需上拉电阻约 {format_resistance(r_top_need)}；"
                                f"建议三端同步替换 {rt_des} 为 {top['value']} ({top['lcsc_id']})。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [rt_des],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": rt_des,
                                "lcsc_id": top["lcsc_id"],
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": top["value"],
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                                "reason": f"按 Vref={known_vref}V 修正 {reg_des} 输出分压电阻",
                            },
                            "adjustable_fields": ["value", "lcsc_id", "mpn"],
                            "risk_note": "请核实规格书 Vref 与允许反馈电阻电流。",
                        }
                    )
                else:
                    items.append(
                        {
                            "tier": "MANUAL_REVIEW",
                            "domain": "power_upgrade",
                            "title": f"人工核定 FB 分压电阻 {reg_des} ({rt_des}/{rb_des})",
                            "plain_summary": (
                                f"稳压器 {reg_des} 反馈分压异常（Rtop={format_resistance(r_top)}, Rbot={format_resistance(r_bot)}, "
                                f"目标轨 {v_target:g}V），基础库未找到精确匹配阻值，请人工核对并选型。"
                            ),
                            "finding_codes": [f.code],
                            "designators": list(f.designators),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": False,
                            "selected_by_default": False,
                            "execution_mode": "manual_only",
                            "params": dict(f.metrics),
                            "adjustable_fields": [],
                            "risk_note": "不得猜测未知阻值。",
                        }
                    )
            else:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"人工核对稳压器 {reg_des} 反馈分压电阻 ({rt_des}/{rb_des})",
                        "plain_summary": (
                            f"稳压器 {reg_des} 的反馈分压比 1+Rtop/Rbot={f.metrics.get('divider_gain')} 与目标轨 {v_target:g}V 不匹配，"
                            f"但芯片基准电压 Vref 未明确且非典型上下贴反，系统拒绝猜测阻值，请对照芯片手册核对后手工修改。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": dict(f.metrics),
                        "adjustable_fields": [],
                        "risk_note": "未知 Vref 时禁止自动修改反馈电阻，避免输出过压烧毁后级芯片。",
                    }
                )
            continue

        # 5. DC-DC nH inductor unit typo
        if f.code == "DCDC_INDUCTOR_VALUE_TOO_SMALL":
            covered_finding_keys.add(fkey)
            ind_des = f.designators[1] if len(f.designators) >= 2 else des
            ind_u = ind_des.strip().upper()
            if ind_u in des_to_comp:
                protected_designators.add(ind_u)
                lv_h = float(f.metrics.get("inductance_h") or 4.7e-9)
                lv_nh = lv_h * 1e9
                target_uh = 4.7 if lv_nh <= 6.8 else 10.0
                target_val = f"{target_uh:g}uH"
                items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "power_upgrade",
                        "title": f"修正 DC-DC 功率电感量级 {ind_des} -> {target_val}",
                        "plain_summary": (
                            f"DC-DC 开关电源电感 {ind_des} 当前感值仅 {format_inductance(lv_h)} (射频 nH 级，极易磁饱和炸管)，"
                            f"建议修改为功率电感 {target_val}（如 4.7uH~10uH 屏蔽功率电感），并核实额定饱和电流 Isat 与焊盘尺寸。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [ind_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": ind_des,
                            "value": target_val,
                            "lcsc_id": "",
                            "mpn": "",
                            "reason": "修正 DC-DC 功率电感 nH 单位错用为 μH 级",
                        },
                        "adjustable_fields": ["value", "lcsc_id", "mpn"],
                        "risk_note": "请核实所选 μH 功率电感的封装尺寸与饱和电流 Isat 是否满足峰值负载电流。",
                    }
                )
            continue

        # 6. Power series high resistance -> 0R basic jumper
        if f.code == "POWER_SERIES_HIGH_RESISTANCE" and comp is not None:
            covered_finding_keys.add(fkey)
            protected_designators.add(des_u)
            pkg = _extract_smd_package(comp) or "0603"
            cands = _find_catalog_part(role="resistor", value_str="0Ω", value_si=0.0, package=pkg)
            top = cands[0] if cands else {"lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "value": "0Ω", "jlcpcb_part_class": "Basic Part"}
            items.append(
                {
                    "tier": "P0_CRITICAL",
                    "domain": "power_upgrade",
                    "title": f"电源串联高阻修正 {des} -> 0Ω ({top['lcsc_id']})",
                    "plain_summary": (
                        f"主电源轨之间串联了高阻值电阻 {des} ({format_resistance(float(f.metrics.get('resistance_ohm') or 0))}) 会导致严重压降掉电，"
                        f"建议三端同步替换为 0Ω 跨接电阻 {top['lcsc_id']} ({top['mpn']})。"
                    ),
                    "finding_codes": [f.code],
                    "designators": [des],
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "bom_3way_sync",
                    "params": {
                        "designator": des,
                        "lcsc_id": top["lcsc_id"],
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "value": "0Ω",
                        "jlcpcb_part_class": top.get("jlcpcb_part_class", "Basic Part"),
                        "reason": "消除电源干路串联高阻压降",
                    },
                    "adjustable_fields": ["value", "lcsc_id", "mpn"],
                    "risk_note": "若该电阻为特殊限流/采样用途，请取消勾选并改用毫欧级采样电阻。",
                }
            )
            continue

        # 7. Power trunk neckdown -> collision-safe widening
        if f.code == "POWER_TRUNK_NECKDOWN" and f.net_name:
            covered_finding_keys.add(fkey)
            rail = f.net_name
            req_w = max(float(f.metrics.get("recommended_min_width_mil") or target_power_width_mil), target_power_width_mil)
            cand_lines: list[dict[str, Any]] = []
            obs_cache: dict[int, Any] = {}
            for ln in doc.lines.values():
                if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= req_w - 0.2:
                    continue
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if seg_ls.length < 18.0:
                    continue
                if ln.layer_id not in obs_cache:
                    obs_cache[ln.layer_id] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                f_obs = obs_cache[ln.layer_id]
                d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
                safe_w = round(min(req_w, 2.0 * (d_obs - min_clearance_mil)), 2)
                if safe_w >= ln.width + 1.5 and safe_w >= 14.0:
                    cand_lines.append({"line_id": ln.id, "old_width_mil": ln.width, "new_width_mil": safe_w})
            if cand_lines:
                items.append(
                    {
                        "tier": "P0_CRITICAL" if f.severity == "CRITICAL" else "P1_RECOMMENDED",
                        "domain": "power_upgrade",
                        "title": f"加粗电源干路 '{rail}' 细线 ({len(cand_lines)} 段 -> ≤{req_w:g} mil)",
                        "plain_summary": (
                            f"电源轨 '{rail}' 存在载流瓶颈细线，确认后将在保证异网间距 ≥{min_clearance_mil} mil 的前提下，"
                            f"自动将 {len(cand_lines)} 段细导线加粗至最高 {req_w:g} mil。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "widen_power_trunk",
                            "net": rail,
                            "target_width_mil": req_w,
                            "min_clearance_mil": min_clearance_mil,
                            "line_ids": [c["line_id"] for c in cand_lines],
                        },
                        "adjustable_fields": ["target_width_mil", "min_clearance_mil"],
                        "risk_note": "线宽已按周边异网障碍物做防撞钳位，不会引发间距 DRC 报错。",
                    }
                )
            continue

        # 8. Power via current bottleneck -> parallel NORMAL power vias
        if f.code == "POWER_VIA_CURRENT_BOTTLENECK" and f.net_name and f.location_mil is not None:
            covered_finding_keys.add(fkey)
            rail = f.net_name
            vx, vy = f.location_mil
            spots = _find_parallel_power_via_spots(
                doc, rail, vx, vy, count=2, min_clearance_mil=min_clearance_mil
            )
            if spots:
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "power_upgrade",
                        "title": f"电源换层瓶颈 '{rail}' 并联补打 {len(spots)} 颗 NORMAL 电源过孔",
                        "plain_summary": (
                            f"电源轨 '{rail}' 在 ({vx:.1f}, {vy:.1f}) mil 处仅靠单颗小过孔换层，载流不足；"
                            f"确认后将在旁侧安全净空区并联补打 {len(spots)} 颗 0.3/0.6mm 标准电源过孔 (NORMAL)。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "add_parallel_power_vias",
                            "net": rail,
                            "anchor_xy": [vx, vy],
                            "via_count": len(spots),
                            "via_coords": [[sx, sy] for sx, sy in spots],
                            "hole_diameter_mil": 11.811,
                            "via_diameter_mil": 23.622,
                            "min_clearance_mil": min_clearance_mil,
                        },
                        "adjustable_fields": ["via_count", "hole_diameter_mil", "via_diameter_mil"],
                        "risk_note": "过孔坐标经过全层异网障碍与板框 15 mil 内缩校验。",
                    }
                )
            else:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"电源过孔 '{rail}' 周围空间受限需人工腾挪补孔",
                        "plain_summary": f"电源轨 '{rail}' 在 ({vx:.1f}, {vy:.1f}) mil 处周边走线过密，无法自动放下并联电源过孔，请手动挪线后补孔。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": dict(f.metrics),
                        "adjustable_fields": [],
                    }
                )

    # 9. Power copper pour reshaping (from existing overflowing/undersized power pours OR neckdowns OR explicit requests)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    for req in upgrade_requests or []:
        if not isinstance(req, dict):
            continue
        rtype = str(req.get("type") or "").strip().lower()
        if rtype in ("reshape_power_pour", "add_power_pour"):
            net = str(req.get("net") or req.get("rail") or "3V3").strip()
            lid = int(req.get("layer_id") or (copper_layers[1] if len(copper_layers) > 2 else copper_layers[-1]))
            expand_mil = float(req.get("expand_mil") or 40.0)
            target_pour = next(
                (pr for pr in doc.pours.values() if pr.net_name.upper() == net.upper() and pr.layer_id == lid),
                None,
            )
            if target_pour is not None:
                p_poly = parse_complex_polygon(target_pour.path)
                explicit_coords = req.get("coords")
                if explicit_coords:
                    coords = [(float(x), float(y)) for x, y in explicit_coords]
                    base_coords = [[float(x), float(y)] for x, y in coords]
                    base_expand_mil = 0.0
                    eff_expand_mil = float(req.get("expand_mil") or 0.0)
                else:
                    coords = _compute_power_pour_coords(doc, net, p_poly, expand_mil=expand_mil)
                    base_coords = (
                        [[round(float(x), 2), round(float(y), 2)] for x, y in list(p_poly.exterior.coords)[:-1]]
                        if (p_poly is not None and not p_poly.is_empty)
                        else ([[float(x), float(y)] for x, y in coords] if coords else [])
                    )
                    base_expand_mil = expand_mil if (p_poly is not None and not p_poly.is_empty) else 0.0
                    eff_expand_mil = expand_mil
                if coords:
                    scheduled_pour_targets.add((net.upper(), lid))
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"重塑电源铺铜 '{net}' (L{lid}, 扩边 {eff_expand_mil:g} mil)",
                            "plain_summary": (
                                f"对电源网络 '{net}' 在 L{lid} 层的铺铜区域进行整形扩展（自动按板框内缩与 PROHIBIT 禁铺区裁切，并清除旧 POURED 缓存）。"
                            ),
                            "finding_codes": ["POWER_POUR_RESHAPE"],
                            "designators": [],
                            "nets": [net],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_pour_reshape",
                            "params": {
                                "op": "reshape_pour",
                                "pour_id": target_pour.id,
                                "net": net,
                                "layer_id": lid,
                                "expand_mil": eff_expand_mil,
                                "base_expand_mil": base_expand_mil,
                                "base_coords": base_coords,
                                "coords": [[float(x), float(y)] for x, y in coords],
                            },
                            "adjustable_fields": ["expand_mil", "net", "layer_id"],
                            "risk_note": "重塑后若接入嘉立创EDA实机，会自动执行 rebuildAllCopperRegions 重铺铜。",
                        }
                    )
            else:
                coords = req.get("coords") or _compute_power_pour_coords(doc, net, None, expand_mil=expand_mil)
                if coords:
                    scheduled_pour_targets.add((net.upper(), lid))
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"新增电源铺铜 '{net}' (L{lid})",
                            "plain_summary": f"在 L{lid} 层为电源轨 '{net}' 新增铺铜区域（自动避让板边与禁铺铜区），降低电源阻抗与温升。",
                            "finding_codes": ["POWER_POUR_ADD"],
                            "designators": [],
                            "nets": [net],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_pour_reshape",
                            "params": {
                                "op": "add_pour",
                                "net": net,
                                "layer_id": lid,
                                "expand_mil": expand_mil,
                                "base_expand_mil": expand_mil,
                                "base_coords": [[float(x), float(y)] for x, y in coords],
                                "coords": [[float(x), float(y)] for x, y in coords],
                            },
                            "adjustable_fields": ["expand_mil", "net", "layer_id"],
                            "risk_note": "新增铺铜仅覆盖该电源轨，请注意同层其他网络走线间距。",
                        }
                    )

        elif rtype in ("ldo_to_buck", "buck_upgrade", "replace_ldo_with_buck"):
            ldo_des = str(req.get("designator") or "U2").strip()
            vin_v = float(req.get("vin_v") or 12.0)
            vout_v = float(req.get("vout_v") or 3.3)
            items.append(
                _build_ldo_to_buck_manual_item(ldo_des=ldo_des, vin_v=vin_v, vout_v=vout_v)
            )

    # Auto-detect existing power POURs that protrude outside board_outline or collide with PROHIBIT keepouts
    keepout_geoms_by_layer: dict[int, list[Any]] = {}
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                keepout_geoms_by_layer.setdefault(rg.layer_id, []).append(g)

    for pr in doc.pours.values():
        if not _is_power_net(pr.net_name):
            continue
        key = (pr.net_name.strip().upper(), pr.layer_id)
        if key in scheduled_pour_targets:
            continue
        p_poly = parse_complex_polygon(pr.path)
        if p_poly is None or p_poly.is_empty:
            continue
        needs_clip = False
        if board_poly is not None and not board_poly.buffer(-5.0).contains(p_poly):
            needs_clip = True
        for k_lid in (pr.layer_id, 0, 12):
            for kg in keepout_geoms_by_layer.get(k_lid, []):
                if p_poly.intersection(kg).area > 10.0:
                    needs_clip = True
                    break
        if needs_clip:
            coords = [(round(float(x), 2), round(float(y), 2)) for x, y in list(p_poly.exterior.coords)[:-1]]
            scheduled_pour_targets.add(key)
            items.append(
                {
                    "tier": "P1_RECOMMENDED",
                    "domain": "power_upgrade",
                    "title": f"裁切/重塑越界电源铺铜 '{pr.net_name}' (L{pr.layer_id})",
                    "plain_summary": (
                        f"电源铺铜 '{pr.net_name}' (L{pr.layer_id}) 存在越出板框或侵入禁铺铜区的部分，"
                        f"确认后将按板框内缩与禁铺区自动裁切整形并清除旧 POURED 缓存。"
                    ),
                    "finding_codes": ["POWER_POUR_BOUNDARY_CLIP"],
                    "designators": [],
                    "nets": [pr.net_name],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "pcb_pour_reshape",
                    "params": {
                        "op": "reshape_pour",
                        "pour_id": pr.id,
                        "net": pr.net_name,
                        "layer_id": pr.layer_id,
                        "expand_mil": 0.0,
                        "coords": [[x, y] for x, y in coords],
                    },
                    "adjustable_fields": ["net", "layer_id"],
                    "risk_note": "自动裁切越界铜皮，不影响板内有效铺铜连接。",
                }
            )

    return items, protected_min_voltage_by_des, protected_designators, covered_finding_keys


def _build_ldo_to_buck_manual_item(*, ldo_des: str, vin_v: float, vout_v: float) -> dict[str, Any]:
    """Explicit honest MANUAL_REVIEW checklist for LDO (SOT-223) -> Switching Buck (SOT-23-6) migration."""
    checklist = [
        f"1. 原理图拆除原 3 引脚线性稳压器 {ldo_des} (如 AMS1117 SOT-223)，替换为 6 引脚同步降压芯片 TPS54302DDCR (LCSC: C8598, SOT-23-6, 4.5~28V 3A)。",
        "2. 补齐 Buck 外围拓扑：BOOT 自举电容 100nF 50V (C307331)、输入高压储能电容 10uF 25V (C15850) + 100nF (C307331)、功率电感 4.7uH~10uH (Isat >= 3.5A)、输出电容 22uF 25V (C45783) x2。",
        f"3. 按公式 Vout = 0.596V * (1 + R_top / R_bot) 配置反馈分压电阻（如目标 {vout_v:g}V：R_top=45.3kΩ/47kΩ, R_bot=10kΩ C25744）。",
        "4. PCB 布局重绘：输入电容 C_in 紧贴 VIN/GND 热回路 (<15 mm²)，功率电感紧贴 SW 脚同层短粗直连（禁止穿层过孔或大铜皮辐射）。",
    ]
    bom_parts = [
        {"role": "Buck IC", "lcsc_id": "C8598", "mpn": "TPS54302DDCR", "package": "SOT-23-6", "spec": "28V 3A 同步降压"},
        {"role": "输入电容", "lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "package": "0805", "spec": "10uF 25V Basic"},
        {"role": "自举/高频退耦", "lcsc_id": "C307331", "mpn": "CL05B104KB54PNC", "package": "0402", "spec": "100nF 50V Basic"},
        {"role": "输出储能电容", "lcsc_id": "C45783", "mpn": "CL21A226MAQNNNE", "package": "0805", "spec": "22uF 25V Basic"},
        {"role": "FB 下拉电阻", "lcsc_id": "C25744", "mpn": "0402WGF1002TCE", "package": "0402", "spec": "10kΩ ±1% Basic"},
    ]
    return {
        "tier": "MANUAL_REVIEW",
        "domain": "power_upgrade",
        "title": f"LDO ({ldo_des}) 升级为开关 Buck (TPS54302) 人工重构清单",
        "plain_summary": (
            f"将 3 引脚 LDO ({ldo_des}, {vin_v:g}V->{vout_v:g}V) 升级为 6 引脚同步降压 DC-DC (SOT-23-6) 属于跨拓扑结构改版，"
            f"需新增电感、自举电容与反馈电阻并重画 SW 热回路，系统不能假装通过改 BOM 自动连线；已为您列出完整改版检查清单与已验证立创商城料号。"
        ),
        "finding_codes": ["LDO_TO_BUCK_TOPOLOGY_MIGRATION"],
        "designators": [ldo_des],
        "nets": [],
        "automatable": False,
        "selected_by_default": False,
        "execution_mode": "manual_only",
        "params": {
            "ldo_designator": ldo_des,
            "vin_v": vin_v,
            "vout_v": vout_v,
            "recommended_buck_lcsc": "C8598",
            "recommended_buck_mpn": "TPS54302DDCR",
            "checklist": checklist,
            "verified_bom_parts": bom_parts,
        },
        "adjustable_fields": [],
        "risk_note": "能力边界说明：3引脚 SOT-223 封装与 6引脚 SOT-23-6 开关电源拓扑不兼容，必须由工程师确认原理图与热回路布局。",
    }
