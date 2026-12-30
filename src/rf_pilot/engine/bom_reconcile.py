"""Universal BOM MPN/LCSC Reconciliation & Multi-Layer GND Stitching Helpers (M2).

Provides 100% generic, zero-board-hardcoding synthesis for:
  1. `reconcile_bom_value_mpn_mismatch`: Resolves `BOM_VALUE_MPN_MISMATCH` by
     matching the schematic's nominal `Value` + package/series against the
     verified LCSC/JLCPCB catalogs (`_OFFLINE_VERIFIED_JLCPCB_CATALOG`,
     `_LCSC_DECAP_CATALOG`, `_DC_BIAS_SAFE_MLCC_POOL`, E24 `0603` resistors)
     and returning a 3-way SCH+PCB+BOM replacement payload.
  2. `add_collision_free_gnd_stitching_vias`: Resolves `SPARSE_GND_STITCHING_VIAS`
     by placing DRC-safe `SUTURE` GND vias near isolated SMD GND pads and across
     overlapping multi-layer GND plane regions.
"""

from __future__ import annotations

import math
import re
from typing import Any

from shapely.geometry import Point
from shapely.ops import unary_union
from shapely.strtree import STRtree

from ..eda.lceda_lcsc import _OFFLINE_VERIFIED_JLCPCB_CATALOG
from ..eprj3.geometry import build_layer_any_ground_geometry, is_ground_net_name, pad_to_geometry
from ..eprj3.parser import MIL_TO_MM, PcbDocument, pad_belongs_to_comp_id
from .analog_dfm_audit import _build_pad_to_comp
from .cad_dfm_rules import _pad_has_hole, check_sparse_gnd_stitching_vias
from .fixer import _build_foreign_obstacles
from .net_split_surgery import select_e24_0603_resistor
from .outline_geom import build_board_outline_polygon, safe_inset_board_polygon
from .pdn_impedance import _LCSC_DECAP_CATALOG
from .rlc_audit import _parse_single_text_si, classify_component_role, is_component_dnp
from .supply_chain_alt import _DC_BIAS_SAFE_MLCC_POOL

_MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM


def _normalize_pkg_token(pkg: str) -> str:
    s = re.sub(r"[^A-Z0-9]+", "", (pkg or "").upper())
    for tok in ("0402", "0603", "0805", "1206", "1210", "3296W", "3296"):
        if tok in s:
            return tok
    return s


def _si_match(a: float | None, b: float | None, rel_tol: float = 0.05) -> bool:
    if a is None or b is None or a <= 0.0 or b <= 0.0:
        return False
    return abs(a - b) / max(a, b) <= rel_tol


def find_bom_reconciliation_candidate(
    *,
    role: str,
    target_value_si: float,
    package_hint: str = "",
    mpn_hint: str = "",
    current_lcsc_id: str = "",
    is_potentiometer: bool = False,
) -> dict[str, Any] | None:
    """Find a verified LCSC part matching nominal SI value & package/series (excluding `current_lcsc_id`)."""
    if target_value_si <= 0.0:
        return None
    pkg_norm = _normalize_pkg_token(package_hint)
    mpn_up = (mpn_hint or "").strip().upper()
    cur_id = (current_lcsc_id or "").strip().upper()
    is_trimmer = bool(is_potentiometer or "3296" in pkg_norm or "3296" in mpn_up)

    candidates: list[tuple[tuple[int, int, int, float], dict[str, Any]]] = []
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        lid = str(item.get("lcsc_id") or "").strip().upper()
        if not lid or lid == cur_id:
            continue
        item_val_s = str(item.get("value") or "").strip()
        item_mpn = str(item.get("mpn") or "").strip()
        item_pkg = str(item.get("package") or "").strip()
        item_desc = str(item.get("description") or "").strip()
        item_pkg_norm = _normalize_pkg_token(item_pkg)
        item_is_pot = bool(
            "3296" in item_pkg_norm
            or "3296" in item_mpn.upper()
            or "POT" in item_desc.upper()
            or "电位器" in item_desc
            or len(item.get("pins") or ()) == 3
        )
        if is_trimmer != item_is_pot:
            continue

        item_val_u = item_val_s.upper()
        if role == "capacitor" and "F" not in item_val_u:
            continue
        if role == "inductor" and "H" not in item_val_u:
            continue
        if role == "resistor" and ("F" in item_val_u or "H" in item_val_u):
            continue

        v_item = _parse_single_text_si(role, item_val_s, explicit_value_field=True)
        if not _si_match(target_value_si, v_item, rel_tol=0.05 if role == "resistor" else 0.12):
            continue
        pkg_rank = 0 if (pkg_norm and item_pkg_norm == pkg_norm) else (1 if not pkg_norm else 2)
        mpn_rank = 0 if (mpn_up and mpn_up in item_mpn.upper()) else 1
        basic_rank = 0 if item.get("is_basic_part") else 1
        rel_err = abs((v_item or target_value_si) - target_value_si) / target_value_si
        err_tier = 0 if rel_err <= 0.005 else (1 if rel_err <= 0.02 else 2)
        candidates.append(((pkg_rank, mpn_rank, err_tier, basic_rank, round(rel_err, 6)), dict(item)))

    if role == "capacitor":
        for cap in _LCSC_DECAP_CATALOG:
            lid = str(cap.lcsc_part).strip().upper()
            if not lid or lid == cur_id:
                continue
            v_item = _parse_single_text_si("capacitor", cap.value_label, explicit_value_field=True)
            if not _si_match(target_value_si, v_item, rel_tol=0.12):
                continue
            pkg_rank = 0 if (pkg_norm and _normalize_pkg_token(cap.package) == pkg_norm) else (1 if not pkg_norm else 2)
            rel_err = abs((v_item or target_value_si) - target_value_si) / target_value_si
            candidates.append(
                (
                    (pkg_rank, 1, 0, rel_err),
                    {
                        "lcsc_id": lid,
                        "mpn": cap.mpn,
                        "manufacturer": "Samsung/YAGEO",
                        "package": cap.package,
                        "value": cap.value_label,
                        "voltage_rating": f"{cap.rated_v:g}V",
                        "part_class": "Basic Part",
                    },
                )
            )
        for ml_id, ml_mpn, ml_mfr, ml_pkg, ml_uf, ml_vr, _diel in _DC_BIAS_SAFE_MLCC_POOL:
            lid = ml_id.strip().upper()
            if not lid or lid == cur_id:
                continue
            v_item = ml_uf * 1e-6
            if not _si_match(target_value_si, v_item, rel_tol=0.12):
                continue
            pkg_rank = 0 if (pkg_norm and _normalize_pkg_token(ml_pkg) == pkg_norm) else (1 if not pkg_norm else 2)
            rel_err = abs(v_item - target_value_si) / target_value_si
            candidates.append(
                (
                    (pkg_rank, 1, 0, rel_err),
                    {
                        "lcsc_id": lid,
                        "mpn": ml_mpn,
                        "manufacturer": ml_mfr,
                        "package": ml_pkg,
                        "value": f"{ml_uf:g}uF",
                        "voltage_rating": f"{ml_vr:g}V",
                        "part_class": "Basic Part",
                    },
                )
            )

    if candidates:
        candidates.sort(key=lambda pair: pair[0])
        return candidates[0][1]

    if role == "resistor" and not is_trimmer and pkg_norm in ("", "0603", "0402", "0805"):
        res_pick = select_e24_0603_resistor(
            target_value_si,
            min_ohm=target_value_si * 0.95,
            max_ohm=target_value_si * 1.05,
            prefer_basic=True,
        )
        if res_pick and str(res_pick.get("lcsc_id") or "").upper() != cur_id:
            return dict(res_pick)
    return None


def build_bom_reconciliation_spec(
    doc: PcbDocument,
    finding_metrics: dict[str, Any],
    designator: str,
) -> dict[str, Any] | None:
    """Build a `bom_3way_sync` reconciliation payload from a `BOM_VALUE_MPN_MISMATCH` finding."""
    des_u = (designator or "").strip().upper()
    comp = next(
        (c for c in doc.components.values() if (c.designator or c.id).strip().upper() == des_u),
        None,
    )
    if comp is None:
        return None
    role = str(finding_metrics.get("role") or "")
    if not role:
        role = classify_component_role(doc, comp.id, {}) or "resistor"
    declared_si = finding_metrics.get("declared_value_si")
    if declared_si is None:
        declared_si = _parse_single_text_si(
            role,
            str(comp.attrs.get("Value") or comp.attrs.get("Name") or ""),
            explicit_value_field=True,
        )
    if declared_si is None or float(declared_si) <= 0.0:
        return None

    comp_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    fp_hint = str(comp.attrs.get("Footprint") or comp.raw.get("footprintName") or "")
    mpn_hint = str(comp.attrs.get("Manufacturer Part") or "")
    cur_lcsc = str(finding_metrics.get("lcsc_id") or comp.attrs.get("Supplier Part") or "").strip().upper()
    cand = find_bom_reconciliation_candidate(
        role=role,
        target_value_si=float(declared_si),
        package_hint=fp_hint,
        mpn_hint=mpn_hint,
        current_lcsc_id=cur_lcsc,
        is_potentiometer=("3296" in fp_hint.upper() or "3296" in mpn_hint.upper() or len(comp_pads) == 3),
    )
    if cand is None:
        return None

    new_lcsc = str(cand.get("lcsc_id") or "").strip().upper()
    new_mpn = str(cand.get("mpn") or "").strip()
    new_mfr = str(cand.get("manufacturer") or "").strip()
    new_val = str(cand.get("value") or comp.attrs.get("Value") or "").strip()
    new_pkg = str(cand.get("package") or fp_hint).strip()
    pclass = str(cand.get("part_class") or cand.get("jlcpcb_part_class") or "Extended Part").strip()

    attr_updates = {
        "Value": new_val,
        "Supplier": "LCSC",
        "Supplier Part": new_lcsc,
        "LCSC Part Name": f"{new_val} {new_mpn}".strip() if (new_val or new_mpn) else new_lcsc,
    }
    if new_mpn:
        attr_updates["Manufacturer Part"] = new_mpn
    if new_mfr:
        attr_updates["Manufacturer"] = new_mfr
    if pclass:
        attr_updates["JLCPCB Part Class"] = pclass

    return {
        "designator": comp.designator or designator,
        "component_id": comp.id,
        "old_lcsc_id": cur_lcsc,
        "old_mpn": mpn_hint,
        "new_lcsc_id": new_lcsc,
        "new_mpn": new_mpn,
        "new_manufacturer": new_mfr,
        "new_value": new_val,
        "new_package": new_pkg,
        "jlcpcb_part_class": pclass,
        "attr_updates": attr_updates,
    }


def build_power_resistor_upgrade_spec(
    doc: PcbDocument,
    finding_metrics: dict[str, Any],
    designator: str,
) -> dict[str, Any] | None:
    """Resolve a 1206 (or recommended >=250mW) LCSC resistor matching `resistance_ohm` for `RESISTOR_POWER_DERATING_EXCEEDED`."""
    des_u = (designator or "").strip().upper()
    comp = next(
        (c for c in doc.components.values() if (c.designator or c.id).strip().upper() == des_u),
        None,
    )
    if comp is None:
        return None
    r_ohm = finding_metrics.get("resistance_ohm")
    if r_ohm is None:
        r_ohm = _parse_single_text_si("resistor", str(comp.attrs.get("Value") or comp.attrs.get("Name") or ""), explicit_value_field=True)
    if r_ohm is None or float(r_ohm) <= 0.0:
        return None
    rec_pkg = str(finding_metrics.get("recommended_min_package") or finding_metrics.get("recommended_package") or "1206").strip()
    target_pkg = "1206" if rec_pkg in ("0805", "1206") else rec_pkg
    cand = find_bom_reconciliation_candidate(
        role="resistor",
        target_value_si=float(r_ohm),
        package_hint=target_pkg,
        current_lcsc_id=str(comp.attrs.get("Supplier Part") or ""),
    )
    if cand is None or _normalize_pkg_token(str(cand.get("package") or "")) != _normalize_pkg_token(target_pkg):
        return None
    return {
        "op": "upgrade_resistor_package_and_bom",
        "designator": comp.designator or designator,
        "from_package": str(finding_metrics.get("package") or comp.attrs.get("FootprintName") or "0603"),
        "target_package": target_pkg,
        "lcsc_id": str(cand["lcsc_id"]).upper(),
        "mpn": str(cand.get("mpn") or ""),
        "manufacturer": str(cand.get("manufacturer") or "UNI-ROYAL"),
        "value": str(cand.get("value") or comp.attrs.get("Value") or ""),
        "jlcpcb_part_class": str(cand.get("part_class") or cand.get("jlcpcb_part_class") or "Extended Part"),
    }


def add_collision_free_gnd_stitching_vias(
    doc: PcbDocument,
    pcb_patcher: Any,
    *,
    pad_to_comp: dict[str, str] | None = None,
    roles: dict[str, str] | None = None,
    min_clearance_mil: float = 7.5,
    via_hole_mil: float = 11.811,
    via_dia_mil: float = 23.622,
    target_mm2_per_via: float = 200.0,
) -> dict[str, Any]:
    """Place DRC-safe `SUTURE` GND stitching vias so `SPARSE_GND_STITCHING_VIAS` is cleared."""
    if pad_to_comp is None:
        pad_to_comp = _build_pad_to_comp(doc)[0]
    if roles is None:
        roles = {}
        for cid, comp in doc.components.items():
            d_u = (comp.designator or cid).strip().upper()
            if d_u.startswith("C"):
                roles[cid] = "capacitor"
            elif d_u.startswith("U"):
                roles[cid] = "ic"

    board_poly = build_board_outline_polygon(doc)
    pre_issues = check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles)
    if not pre_issues or board_poly is None or board_poly.is_empty:
        return {"vias_added": 0, "gnd_via_coords": [], "remaining_sparse": False}

    cu_layers = doc.copper_layer_ids() or [1, 2]
    safe_keepin = safe_inset_board_polygon(board_poly, 24.0)
    if safe_keepin is None or safe_keepin.is_empty:
        safe_keepin = safe_inset_board_polygon(board_poly, 16.0) or board_poly

    obs_by_layer = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in cu_layers]
    # Enforce center_dist >= pad_outer_radius + via_radius + 8.0 mil AND TH drill-hole holeClearance against ALL pads
    from .rf_board_polish import build_th_pad_via_keepout, nudge_rule_violating_gnd_vias

    nudge_rule_violating_gnd_vias(doc, pcb_patcher)
    th_hole_keep = build_th_pad_via_keepout(doc, via_dia_mil=via_dia_mil, via_hole_mil=via_hole_mil)
    all_pads_list: list[Any] = [th_hole_keep] if not th_hole_keep.is_empty else []
    for p in doc.pads.values():
        pg = pad_to_geometry(p)
        b0, b1, b2, b3 = pg.bounds
        pad_outer_r = 0.5 * math.hypot(b2 - b0, b3 - b1)
        all_pads_list.append(Point(p.center_x, p.center_y).buffer(pad_outer_r + 0.5 * via_dia_mil + 8.0))
        all_pads_list.append(pg.buffer(0.5 * via_dia_mil + 8.0))
    all_pads = unary_union(all_pads_list) if all_pads_list else Point(0, 0).buffer(0)

    from ..eprj3.geometry import parse_complex_polygon
    from ..eprj3.parser import parse_epcb2_line
    from shapely.geometry import LineString, box as shapely_box

    def _silk_prim_geom(rt_s: str, d_s: dict[str, Any], pad_r: float) -> Any | None:
        sw_h = 0.5 * float(d_s.get("strokeWidth", 5.0) or 5.0)
        buf_r = sw_h + pad_r
        if rt_s == "LINE":
            return LineString([
                (float(d_s.get("startX", 0.0) or 0.0), float(d_s.get("startY", 0.0) or 0.0)),
                (float(d_s.get("endX", 0.0) or 0.0), float(d_s.get("endY", 0.0) or 0.0)),
            ]).buffer(buf_r)
        if rt_s == "POLY" and isinstance(d_s.get("path"), list):
            ps_g = parse_complex_polygon(d_s["path"])
            return ps_g.boundary.buffer(buf_r) if (ps_g is not None and not ps_g.is_empty) else None
        if rt_s == "RECT":
            rx, ry = float(d_s.get("x", 0.0) or 0.0), float(d_s.get("y", 0.0) or 0.0)
            rw, rh = float(d_s.get("width", 0.0) or 0.0), float(d_s.get("height", 0.0) or 0.0)
            return shapely_box(rx, ry, rx + rw, ry + rh).boundary.buffer(buf_r) if (rw > 0.0 and rh > 0.0) else None
        if rt_s == "CIRCLE":
            cx = float(d_s.get("cx", d_s.get("centerX", d_s.get("x", 0.0))) or 0.0)
            cy = float(d_s.get("cy", d_s.get("centerY", d_s.get("y", 0.0))) or 0.0)
            rr = abs(float(d_s.get("r", d_s.get("radius", 0.0)) or 0.0))
            return Point(cx, cy).buffer(rr + buf_r) if rr > 0.0 else None
        if rt_s == "ARC":
            sx, sy = float(d_s.get("startX", 0.0) or 0.0), float(d_s.get("startY", 0.0) or 0.0)
            ex, ey = float(d_s.get("endX", 0.0) or 0.0), float(d_s.get("endY", 0.0) or 0.0)
            return LineString([(sx, sy), (ex, ey)]).buffer(buf_r)
        return None

    silk_pad_r = 0.5 * via_dia_mil + 5.0
    silk_geoms: list[Any] = []
    for (rt_s, _rid_s), rec_s in doc.compacted_records.items():
        if rt_s in ("LINE", "POLY", "RECT", "CIRCLE", "ARC") and isinstance(rec_s.data, dict) and int(rec_s.data.get("layerId", 0) or 0) in (3, 4):
            g_s = _silk_prim_geom(rt_s, rec_s.data, silk_pad_r)
            if g_s is not None and not g_s.is_empty:
                silk_geoms.append(g_s)

    # Also parse embedded FOOTPRINT Layer 3/4 silkscreen (LINE/POLY/RECT/CIRCLE/ARC) transformed to board coords
    if doc.source_path and doc.source_path.exists():
        from shapely.affinity import rotate as sh_rotate, translate as sh_translate

        fp_silk: dict[str, list[tuple[str, dict[str, Any]]]] = {}
        cur_fp = ""
        for raw_ln in doc.source_path.read_text(encoding="utf-8", errors="ignore").splitlines():
            pr = parse_epcb2_line(raw_ln)
            if pr is None:
                continue
            ot, it = pr
            rt_f = str(ot.get("type") or "")
            if rt_f == "DOCHEAD" and isinstance(it, dict):
                cur_fp = str(it.get("uuid") or "") if it.get("docType") == "FOOTPRINT" else ""
            elif cur_fp and rt_f in ("LINE", "POLY", "RECT", "CIRCLE", "ARC") and isinstance(it, dict):
                if int(it.get("layerId", 0) or 0) in (3, 4):
                    fp_silk.setdefault(cur_fp, []).append((rt_f, it))
        for c in doc.components.values():
            fpu = str(c.attrs.get("Footprint") or "").strip()
            for rt_f, d_f in fp_silk.get(fpu, ()):
                g_loc = _silk_prim_geom(rt_f, d_f, silk_pad_r)
                if g_loc is not None and not g_loc.is_empty:
                    g_rot = sh_rotate(g_loc, float(c.angle or 0.0), origin=(0.0, 0.0)) if abs(float(c.angle or 0.0)) > 0.01 else g_loc
                    silk_geoms.append(sh_translate(g_rot, xoff=float(c.x), yoff=float(c.y)))

    silk_obs = unary_union(silk_geoms) if silk_geoms else Point(0, 0).buffer(0)
    pad_raw_obs = unary_union([pad_to_geometry(p) for p in doc.pads.values()]) if doc.pads else Point(0, 0).buffer(0)
    existing_vias = [(v.center_x, v.center_y, 0.5 * max(v.via_diameter, via_dia_mil)) for v in doc.vias.values()]
    gnd_layers_geoms = {lid: build_layer_any_ground_geometry(doc, lid) for lid in cu_layers}

    area_mm2 = float(board_poly.area) * _MIL2_TO_MM2
    cur_gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    desired_total = max(5, int(math.ceil(area_mm2 / max(target_mm2_per_via, 80.0))) + 1)
    need_count = max(1, desired_total - len(cur_gnd_vias))

    # 1) Prioritize anchors near farthest SMD GND pads (> 260 mil from nearest GND via)
    anchors: list[tuple[float, float]] = []
    if cur_gnd_vias:
        vpts = [Point(v.center_x, v.center_y) for v in cur_gnd_vias]
        vtree = STRtree(vpts)
        far_pads: list[tuple[float, float, float]] = []
        for p in doc.pads.values():
            if p.layer_id not in (1, 2) or _pad_has_hole(p) or not is_ground_net_name(p.net_name):
                continue
            cid = pad_to_comp.get(p.id, "")
            if cid in doc.components and is_component_dnp(doc.components[cid]):
                continue
            d = float(Point(p.center_x, p.center_y).distance(vpts[int(vtree.nearest(Point(p.center_x, p.center_y)))]))
            if d > 240.0:
                far_pads.append((d, p.center_x, p.center_y))
        far_pads.sort(reverse=True)
        for _d, px, py in far_pads:
            anchors.append((px, py))

    # 2) Add uniform board grid anchors covering all quadrants
    bx0, by0, bx1, by1 = safe_keepin.bounds
    cols = max(3, int(math.ceil(math.sqrt(desired_total * max(bx1 - bx0, 1.0) / max(by1 - by0, 1.0)))))
    rows = max(3, int(math.ceil(desired_total / cols)))
    for r in range(rows):
        for c in range(cols):
            gx = bx0 + (c + 0.5) * (bx1 - bx0) / cols
            gy = by0 + (r + 0.5) * (by1 - by0) / rows
            anchors.append((round(gx, 1), round(gy, 1)))

    via_r = 0.5 * via_dia_mil + min_clearance_mil

    def _is_clear_site(cx: float, cy: float) -> bool:
        pt = Point(cx, cy)
        if not safe_keepin.contains(pt):
            return False
        if not all_pads.is_empty and all_pads.contains(pt):
            return False
        if not silk_obs.is_empty and silk_obs.contains(pt):
            return False
        for vx, vy, vr in existing_vias:
            if math.hypot(cx - vx, cy - vy) < (vr + 0.5 * via_dia_mil + min_clearance_mil):
                return False
        disc = pt.buffer(via_r)
        if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_by_layer):
            return False
        # Require overlapping GND copper on >= 1 plane layer (ideally >= 2)
        g_hits = sum(1 for gg in gnd_layers_geoms.values() if not gg.is_empty and gg.intersects(disc))
        return g_hits >= 1

    # Nudge any isolated existing GND via (< 5 mil from footprint silkscreen / Pin-1 marker) into clean open pour
    nudged_vias: list[dict[str, Any]] = []
    if not silk_obs.is_empty:
        trace_pts = [
            pt
            for ln in doc.lines.values()
            for pt in ((ln.start_x, ln.start_y), (ln.end_x, ln.end_y))
        ]
        for v in list(doc.vias.values()):
            if v.locked or not is_ground_net_name(v.net_name):
                continue
            vpt = Point(v.center_x, v.center_y)
            if not silk_obs.contains(vpt):
                continue
            if not pad_raw_obs.is_empty and pad_raw_obs.contains(vpt):
                continue
            if any(math.hypot(v.center_x - tx, v.center_y - ty) <= 4.0 for tx, ty in trace_pts):
                continue
            n_pt: tuple[float, float] | None = None
            for rad in (12.0, 18.0, 26.0, 36.0, 48.0):
                for deg in range(0, 360, 30):
                    cx = round(v.center_x + rad * math.cos(math.radians(deg)), 2)
                    cy = round(v.center_y + rad * math.sin(math.radians(deg)), 2)
                    if _is_clear_site(cx, cy):
                        n_pt = (cx, cy)
                        break
                if n_pt is not None:
                    break
            if n_pt is not None:
                pcb_patcher.delete_via(v.id)
                pcb_patcher.add_via(
                    center_x=n_pt[0],
                    center_y=n_pt[1],
                    net_name="GND",
                    hole_diameter=v.hole_diameter,
                    via_diameter=v.via_diameter,
                    via_type=v.via_type or "NORMAL",
                )
                existing_vias[:] = [
                    (n_pt[0], n_pt[1], vr) if (abs(vx - v.center_x) < 1e-3 and abs(vy - v.center_y) < 1e-3) else (vx, vy, vr)
                    for vx, vy, vr in existing_vias
                ]
                v.center_x, v.center_y = n_pt
                nudged_vias.append({"via_id": v.id, "to": [n_pt[0], n_pt[1]]})

    added_coords: list[list[float]] = []
    # Continue adding while sparse issue persists or need_count not satisfied
    for ax, ay in anchors:
        post = check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles)
        if len(added_coords) >= need_count and not post:
            break
        chosen_pt: tuple[float, float] | None = None
        if _is_clear_site(ax, ay):
            chosen_pt = (round(ax, 2), round(ay, 2))
        else:
            for rad in (28.0, 44.0, 62.0, 84.0, 110.0, 145.0):
                for deg in range(0, 360, 30):
                    cx = round(ax + rad * math.cos(math.radians(deg)), 2)
                    cy = round(ay + rad * math.sin(math.radians(deg)), 2)
                    if _is_clear_site(cx, cy):
                        chosen_pt = (cx, cy)
                        break
                if chosen_pt is not None:
                    break
        if chosen_pt is None:
            continue
        # Require minimum spacing between newly placed stitching vias so they spread out
        if any(math.hypot(chosen_pt[0] - x0, chosen_pt[1] - y0) < 160.0 for x0, y0 in added_coords):
            continue
        pcb_patcher.add_via(
            center_x=chosen_pt[0],
            center_y=chosen_pt[1],
            net_name="GND",
            hole_diameter=via_hole_mil,
            via_diameter=via_dia_mil,
            via_type="SUTURE",
        )
        existing_vias.append((chosen_pt[0], chosen_pt[1], 0.5 * via_dia_mil))
        added_coords.append([chosen_pt[0], chosen_pt[1]])

    remaining = bool(check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles))
    return {
        "vias_added": len(added_coords),
        "gnd_via_coords": added_coords,
        "nudged_silkscreen_vias": nudged_vias,
        "remaining_sparse": remaining,
    }
