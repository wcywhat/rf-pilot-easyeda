"""Collision-safe PCB silkscreen designator placement engine.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import logging
import math
import re
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import nearest_points, unary_union
from shapely.prepared import prep

from ..eprj3.geometry import (
    arc_to_geometry,
    component_body_box,
    component_shape_polygon,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    poly_stroke_to_geometry,
    via_to_geometry,
)
from ..eprj3.parser import (
    ArcPrimitive,
    ComponentPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from .fixer import _board_bounds_polygon

logger = logging.getLogger(__name__)

_IC_PKG_HINT_RE = re.compile(
    r"(?<![A-Z0-9])(?:SOIC|SOP|SSOP|TSSOP|MSOP|QFN|DFN|LQFP|TQFP|QFP|BGA|WLCSP|SOT-?23|SOT-?223|TO-?252|DPAK|SC-?70)(?![A-Z0-9])"
)
_CONN_KW_TOKENS = (
    "SMA", "SMB", "SMC", "BNC", "TNC", "MCX", "MMCX", "IPEX", "UFL", "COAX",
    "HEADER", "HDR", "CONN", "USB", "JACK", "TERM", "SOCKET", "PINHEAD",
    "XH2.54", "PH2.0", "KF128", "KF301", "2.54", "5.08",
    "连接器", "排针", "排母", "接插件", "端子", "插座",
)
_IMP_SUFFIX_RE = re.compile(r"[\s_-]*(?:50|75|100)\s*(?:R|OHM|Ω)\b", re.IGNORECASE)
_VOLT_TOKEN_RE = re.compile(r"(?<![A-Z0-9])([+-]?)(?:(\d+)\.(\d+)V|(\d+)V(\d+)|(\d+)V)(?![0-9])")
_NAMED_RAIL_TOKENS = frozenset({"VCC", "VDD", "VIN", "VOUT", "VBUS", "VBAT", "VSYS", "VREF", "AVCC", "DVCC", "AVDD", "DVDD"})
_GND_TEXT_TOKENS = frozenset({"GND", "AGND", "DGND", "PGND", "VSS"})
_SIGN_TEXT_TOKENS = frozenset({"+", "-"})


def _silk_record_to_geom(rtype: str, data: dict[str, Any], pad_buf: float = 2.0) -> Any:
    """Convert a Layer 3/4 LINE, POLY, RECT, ARC, CIRCLE, or FILL record into a Shapely geometry."""
    if not isinstance(data, dict):
        return None
    if rtype == "LINE":
        sx, sy = float(data.get("startX", 0.0) or 0.0), float(data.get("startY", 0.0) or 0.0)
        ex, ey = float(data.get("endX", 0.0) or 0.0), float(data.get("endY", 0.0) or 0.0)
        sw = max(float(data.get("strokeWidth") or data.get("width") or 5.0) * 0.5, pad_buf)
        return Point(sx, sy).buffer(sw) if math.hypot(ex - sx, ey - sy) < 1e-6 else LineString([(sx, sy), (ex, ey)]).buffer(sw)
    if rtype == "ARC":
        sx, sy = float(data.get("startX", 0.0) or 0.0), float(data.get("startY", 0.0) or 0.0)
        ex, ey = float(data.get("endX", 0.0) or 0.0), float(data.get("endY", 0.0) or 0.0)
        sw = max(float(data.get("strokeWidth") or data.get("width") or 5.0), pad_buf * 2.0)
        g_a = arc_to_geometry(ArcPrimitive(id="s_arc", ticket=0, net_name="", layer_id=3, start_x=sx, start_y=sy, end_x=ex, end_y=ey, angle=float(data.get("angle", 0.0) or 0.0), width=sw))
        return g_a.buffer(pad_buf * 0.5) if (g_a is not None and not g_a.is_empty) else None
    if rtype == "CIRCLE":
        cx_v = next((data[k] for k in ("centerX", "cx", "x") if data.get(k) is not None), None)
        cy_v = next((data[k] for k in ("centerY", "cy", "y") if data.get(k) is not None), None)
        r_v = data.get("radius") if data.get("radius") is not None else (data.get("r") if data.get("r") is not None else (float(data["diameter"]) * 0.5 if data.get("diameter") is not None else None))
        if cx_v is None or cy_v is None or r_v is None:
            return None
        sw = max(float(data.get("strokeWidth") or data.get("width") or 5.0) * 0.5, pad_buf)
        return Point(float(cx_v), float(cy_v)).buffer(abs(float(r_v)) + sw, quad_segs=12)
    if rtype == "RECT":
        if data.get("dotX1") is not None and data.get("dotX2") is not None:
            x0, x1 = sorted((float(data["dotX1"]), float(data["dotX2"])))
            y0, y1 = sorted((float(data["dotY1"]), float(data["dotY2"])))
            g_r = shapely_box(x0, y0, x1, y1)
        else:
            rx, ry = float(data.get("x", 0.0) or 0.0), float(data.get("y", 0.0) or 0.0)
            rw, rh = float(data.get("width", 0.0) or 0.0), float(data.get("height", 0.0) or 0.0)
            if rw <= 0.0 or rh <= 0.0:
                return None
            g_r = shapely_box(rx, ry, rx + rw, ry + rh)
            rot = float(data.get("angle") or data.get("rotation") or 0.0)
            if abs(rot) > 1e-6:
                g_r = affinity.rotate(g_r, rot, origin=(rx, ry))
        return g_r.buffer(pad_buf)
    if rtype == "FILL" and isinstance(data.get("path"), list):
        g_f = parse_complex_polygon(data["path"])
        return g_f.buffer(pad_buf) if (g_f is not None and not g_f.is_empty) else None
    if rtype == "POLY" and isinstance(data.get("path"), list) and data["path"]:
        path, sw = data["path"], max(float(data.get("width") or data.get("strokeWidth") or 6.0), 4.0)
        parts: list[Any] = []
        g_st = poly_stroke_to_geometry(path, width_mil=sw)
        if g_st is not None and not g_st.is_empty:
            parts.append(g_st.buffer(pad_buf * 0.5))
        head = path[0][0] if (isinstance(path[0], list) and path[0]) else path[0]
        nums = [float(v) for v in path if isinstance(v, (int, float))] if not isinstance(path[0], list) else []
        is_closed = head in ("R", "CIRCLE") or (len(nums) >= 6 and math.hypot(nums[0] - nums[-2], nums[1] - nums[-1]) <= 2.0)
        if is_closed:
            g_p = parse_complex_polygon(path)
            if g_p is not None and not g_p.is_empty:
                parts.append(g_p.buffer(pad_buf))
        return unary_union(parts) if parts else None
    return None


def _extract_footprint_silkscreen(doc: PcbDocument) -> dict[tuple[int, str], Polygon]:
    """Parse exact Layer 3/4 silkscreen primitives from embedded/companion FOOTPRINT blocks into world coords."""
    if not doc.components or not doc.source_path or not doc.source_path.is_file():
        return {}
    needed_fps = {str(c.attrs.get("Footprint") or "") for c in doc.components.values() if c.attrs.get("Footprint")}
    if not needed_fps:
        return {}

    from ..eprj3.pcb_reader import _discover_companion_lines, _read_pcb_source_lines, parse_epcb2_line

    try:
        all_lines = _discover_companion_lines(doc.source_path) + _read_pcb_source_lines(doc.source_path)
    except OSError as exc:
        logger.debug("Skipping footprint silkscreen extraction for %s: %s", doc.source_path, exc)
        return {}

    fp_origins: dict[str, tuple[int, float, float]] = {}
    fp_prims: dict[str, dict[tuple[str, str], tuple[int, dict[str, Any] | None]]] = {}
    cur_type, cur_uuid = "", ""
    for raw_ln in all_lines:
        if "||" not in raw_ln:
            continue
        try:
            parsed = parse_epcb2_line(raw_ln)
        except ValueError as exc:
            logger.debug("Skipping malformed line during footprint silkscreen parse: %s", exc)
            continue
        if parsed is None:
            continue
        outer, inner = parsed
        rtype = str(outer.get("type") or "")
        if rtype == "DOCHEAD":
            if isinstance(inner, dict):
                cur_type = str(inner.get("docType") or "")
                cur_uuid = str(inner.get("uuid") or "")
            continue
        if cur_type != "FOOTPRINT" or cur_uuid not in needed_fps:
            continue
        ticket = int(outer.get("ticket", 0))
        if rtype == "CANVAS" and isinstance(inner, dict):
            prev_o = fp_origins.get(cur_uuid)
            if prev_o is None or ticket >= prev_o[0]:
                fp_origins[cur_uuid] = (ticket, float(inner.get("originX") or 0.0), float(inner.get("originY") or 0.0))
        elif rtype in ("LINE", "POLY", "RECT", "ARC", "CIRCLE", "FILL"):
            if inner is not None and int(inner.get("layerId", 0) or 0) not in (3, 4):
                continue
            key = (rtype, str(outer.get("id") or ""))
            bucket = fp_prims.setdefault(cur_uuid, {})
            prev = bucket.get(key)
            if prev is None or ticket >= prev[0]:
                bucket[key] = (ticket, inner)

    fp_local_geoms: dict[str, dict[int, list[Any]]] = {}
    for fp_u, bucket in fp_prims.items():
        _, ox, oy = fp_origins.get(fp_u, (0, 0.0, 0.0))
        for (rtype, _), (_, data) in bucket.items():
            if not isinstance(data, dict):
                continue
            lid = int(data.get("layerId", 0) or 0)
            if lid not in (3, 4):
                continue
            g = _silk_record_to_geom(rtype, data, pad_buf=1.0)
            if g is not None and not g.is_empty:
                if abs(ox) > 1e-6 or abs(oy) > 1e-6:
                    g = affinity.translate(g, -ox, -oy)
                fp_local_geoms.setdefault(fp_u, {}).setdefault(lid, []).append(g)

    out: dict[tuple[int, str], Polygon] = {}
    for cid, comp in doc.components.items():
        fp_u = str(comp.attrs.get("Footprint") or "")
        by_lid = fp_local_geoms.get(fp_u)
        if not by_lid:
            continue
        for local_lid, geoms in by_lid.items():
            world_lid = (4 if local_lid == 3 else 3) if comp.layer_id == 2 else local_lid
            merged_local = unary_union(geoms)
            if merged_local.is_empty:
                continue
            if comp.layer_id == 2:
                merged_local = affinity.scale(merged_local, yfact=-1.0, origin=(0, 0))
            world_g = affinity.translate(affinity.rotate(merged_local, comp.angle, origin=(0, 0)), comp.x, comp.y)
            if not world_g.is_empty:
                out[(world_lid, cid)] = world_g
    return out


def _clamp_string_stroke_width(font_size: float, stroke_width: float) -> float:
    """Clamp excessively thick silkscreen strokes so small labels never render as smudged blobs."""
    if stroke_width > max(6.0, 0.16 * font_size):
        return round(min(max(4.5, 0.12 * font_size), max(3.5, 0.16 * font_size)), 2)
    return stroke_width


def _free_string_polygon(data: dict[str, Any]) -> Polygon | None:
    """Compute world polygon for a free STRING record supporting both `angle` and `rotation` keys."""
    from .cad_dfm_rules import _string_text_polygon

    if data.get("angle") is None and data.get("rotation") is not None:
        return _string_text_polygon(dict(data, angle=data.get("rotation")))
    return _string_text_polygon(data)


def _extract_voltage_tokens(text: str) -> list[float]:
    """Extract signed nominal voltages (in V) from a net or silkscreen string token."""
    out: list[float] = []
    for m in _VOLT_TOKEN_RE.finditer(text.upper()):
        sign = -1.0 if m.group(1) == "-" else 1.0
        if m.group(2) is not None:
            val = float(f"{m.group(2)}.{m.group(3)}")
        elif m.group(4) is not None:
            val = float(f"{m.group(4)}.{m.group(5)}")
        else:
            val = float(m.group(6))
        out.append(sign * val)
    return out


def _is_power_rail_token(tok: str) -> bool:
    u = tok.strip().upper()
    if not u:
        return False
    if u in _NAMED_RAIL_TOKENS or u in _GND_TEXT_TOKENS or u in _SIGN_TEXT_TOKENS:
        return True
    return bool(_VOLT_TOKEN_RE.fullmatch(u))


def auto_place_clean_silkscreen(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    board_margin_mil: float = 10.0,
    pad_margin_mil: float = 4.0,
    label_gap_mil: float = 8.5,
) -> dict[str, Any]:
    """Online silkscreen collision-avoidance placer: guarantees visible Designator labels stay
    strictly inside `BOARD_OUTLINE`, never overlap exposed copper pads or neighbor `component_body_box`
    outlines, enforce `>= 8.5 mil` label-to-label spacing, preserve unambiguous nearest-body ownership,
    avoid vias & same-side copper traces, and anchor tall vertical headers (`H2/H3`) symmetrically at header ends.
    """
    from .preflight import designator_text_polygon

    eff_label_gap = max(8.5, float(label_gap_mil))
    from .outline_geom import safe_inset_board_polygon

    bpoly = _board_bounds_polygon(doc)
    safe_board = safe_inset_board_polygon(bpoly, board_margin_mil) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty:
        safe_board = bpoly

    top_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)]
    bot_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    pad_raw_by_side = {
        3: unary_union(top_pads) if top_pads else Polygon(),
        4: unary_union(bot_pads) if bot_pads else Polygon(),
    }
    eff_pad_margin = max(float(pad_margin_mil), 6.2)
    pad_buf_by_side = {
        3: pad_raw_by_side[3].buffer(eff_pad_margin) if not pad_raw_by_side[3].is_empty else Polygon(),
        4: pad_raw_by_side[4].buffer(eff_pad_margin) if not pad_raw_by_side[4].is_empty else Polygon(),
    }
    pad_sm_geoms_3 = [pad_to_geometry(p).buffer(6.2 if p.layer_id == 12 else 6.0) for p in doc.pads.values() if p.layer_id in (1, 12)]
    pad_sm_geoms_4 = [pad_to_geometry(p).buffer(6.2 if p.layer_id == 12 else 6.0) for p in doc.pads.values() if p.layer_id in (2, 12)]
    pad_sm_by_side = {
        3: unary_union(pad_sm_geoms_3) if pad_sm_geoms_3 else Polygon(),
        4: unary_union(pad_sm_geoms_4) if pad_sm_geoms_4 else Polygon(),
    }
    via_u = unary_union([via_to_geometry(v).buffer(4.5) for v in doc.vias.values()]) if doc.vias else Polygon()

    top_traces = [line_to_geometry(ln).buffer(1.5) for ln in doc.lines.values() if ln.layer_id == 1] + [
        arc_to_geometry(ar).buffer(1.5) for ar in doc.arcs.values() if ar.layer_id == 1
    ]
    bot_traces = [line_to_geometry(ln).buffer(1.5) for ln in doc.lines.values() if ln.layer_id == 2] + [
        arc_to_geometry(ar).buffer(1.5) for ar in doc.arcs.values() if ar.layer_id == 2
    ]
    trace_u_by_side = {
        3: unary_union(top_traces) if top_traces else Polygon(),
        4: unary_union(bot_traces) if bot_traces else Polygon(),
    }

    # Extract per-component AND free board silkscreen primitives (TOP_SILK=3 / BOT_SILK=4)
    comp_silk_items: dict[tuple[int, str], list[Any]] = {}
    free_silk_items: dict[int, list[Any]] = {3: [], 4: []}
    comp_ids_sorted = sorted(doc.components.keys(), key=len, reverse=True)
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype not in ("LINE", "POLY", "RECT", "ARC", "CIRCLE", "FILL") or not isinstance(rec.data, dict):
            continue
        slid = int(rec.data.get("layerId", 0) or 0)
        if slid not in (3, 4):
            continue
        pid_hint = str(rec.data.get("parentId") or "")
        owner_cid = pid_hint if pid_hint in doc.components else next(
            (cid for cid in comp_ids_sorted if pad_belongs_to_comp_id(str(rid), cid)), None
        )
        geom_s = _silk_record_to_geom(rtype, rec.data, pad_buf=2.5)
        if geom_s is not None and not geom_s.is_empty:
            if owner_cid is not None:
                comp_silk_items.setdefault((slid, owner_cid), []).append(geom_s)
            else:
                free_silk_items[slid].append(geom_s)
    comp_silk_u: dict[tuple[int, str], Polygon] = {
        k: unary_union(gs) for k, gs in comp_silk_items.items() if gs
    }
    free_silk_u: dict[int, Polygon] = {
        s: unary_union(gs) if gs else Polygon() for s, gs in free_silk_items.items()
    }
    fp_silk_u = _extract_footprint_silkscreen(doc)

    pads_by_comp: dict[str, list[Polygon]] = {}
    for p_cb in doc.pads.values():
        pg_cb = pad_to_geometry(p_cb)
        for cid_cb in comp_ids_sorted:
            if pad_belongs_to_comp_id(p_cb.id, cid_cb):
                pads_by_comp.setdefault(cid_cb, []).append(pg_cb)
                break

    comp_bodies: dict[str, Polygon] = {}
    core_bodies: dict[str, Polygon] = {}
    for cid, c in doc.components.items():
        b_box = shapely_box(*component_body_box(doc, c))
        c_shp = component_shape_polygon(doc, c)
        side_c = 4 if c.layer_id == 2 else 3
        c_silk = comp_silk_u.get((side_c, cid))
        pieces_core: list[Any] = [b_box]
        cp_list = pads_by_comp.get(cid) or []
        if len(cp_list) >= 3:
            phull = unary_union(cp_list).convex_hull
            if isinstance(phull, Polygon) and not phull.is_empty:
                pieces_core.append(phull)
        if c_shp is not None and not c_shp.is_empty:
            pieces_core.append(c_shp)
        if c_silk is not None and not c_silk.is_empty:
            pieces_core.append(c_silk)
        merged_core = unary_union(pieces_core)
        core_bodies[cid] = merged_core if isinstance(merged_core, Polygon) and not merged_core.is_empty else b_box
        pieces = list(pieces_core)
        fp_id = str(c.attrs.get("Footprint") or "")
        fp_bb = doc.footprint_body_bboxes.get(fp_id)
        if fp_bb is not None:
            fp_p = shapely_box(*fp_bb)
            if c.layer_id == 2:
                fp_p = affinity.scale(fp_p, yfact=-1.0, origin=(0, 0))
            pieces.append(affinity.translate(affinity.rotate(fp_p, c.angle, origin=(0, 0)), c.x, c.y))
        merged_b = unary_union(pieces)
        comp_bodies[cid] = merged_b if isinstance(merged_b, Polygon) and not merged_b.is_empty else b_box
    raw_body_boxes: dict[str, Polygon] = {cid: shapely_box(*component_body_box(doc, c)) for cid, c in doc.components.items()}

    def _calibrated_silk_dims(attr_data: dict[str, Any], val_str: str) -> tuple[float, float]:
        fs_v = max(20.0, float(attr_data.get("fontSize") or 45.0))
        sw_v = max(4.0, float(attr_data.get("strokeWidth") or 6.0))
        w_v = max(fs_v * 0.80, len(val_str) * fs_v * 0.80) + sw_v
        h_v = fs_v * 0.96 + sw_v
        return w_v, h_v

    def _effective_silk_polygon(attr_data: dict[str, Any]) -> Polygon | None:
        base_p = designator_text_polygon(attr_data)
        if base_p is None or base_p.is_empty:
            return None
        val_s = str(attr_data.get("value") or "").strip()
        if not val_s:
            return base_p
        try:
            x_v = float(attr_data["x"])
            y_v = float(attr_data["y"])
            ang_v = float(attr_data.get("angle") or 0.0)
        except (KeyError, TypeError, ValueError):
            return base_p
        w_c, h_c = _calibrated_silk_dims(attr_data, val_s)
        origin = str(attr_data.get("origin") or "LEFT_BOTTOM").upper()
        if "CENTER" in origin and "LEFT" not in origin and "RIGHT" not in origin:
            lx0, lx1 = -0.5 * w_c, 0.5 * w_c
        elif "RIGHT" in origin:
            lx0, lx1 = -w_c, 0.0
        else:
            lx0, lx1 = 0.0, w_c
        if "TOP" in origin:
            ly0, ly1 = -h_c, 0.0
        elif "MIDDLE" in origin or origin == "CENTER":
            ly0, ly1 = -0.5 * h_c, 0.5 * h_c
        else:
            ly0, ly1 = 0.0, h_c
        rad = math.radians(ang_v)
        ca, sa = math.cos(rad), math.sin(rad)
        corners = [
            (x_v + lx * ca - ly * sa, y_v + lx * sa + ly * ca)
            for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1))
        ]
        cal_p = Polygon(corners)
        if cal_p.is_empty or not cal_p.is_valid:
            return base_p
        merged = unary_union([base_p, cal_p]).convex_hull
        return merged if isinstance(merged, Polygon) and not merged.is_empty else cal_p

    # Collect visible Designator ATTR records tied to components
    des_entries: list[tuple[ComponentPrimitive, dict[str, Any], int]] = []
    for rec in doc.compacted_records.values():
        if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
            continue
        ad = rec.data
        if str(ad.get("key") or "") != "Designator":
            continue
        if ad.get("valueVisible") is False:
            continue
        pid = str(ad.get("parentId") or "")
        comp = doc.components.get(pid)
        if comp is None:
            continue
        lid_attr = int(ad.get("layerId") or (4 if comp.layer_id == 2 else 3))
        if lid_attr not in (3, 4):
            continue
        des_entries.append((comp, ad, lid_attr))

    def _is_tall_vertical_header(comp: ComponentPrimitive) -> bool:
        bb = comp_bodies[comp.id].bounds
        bw, bh = bb[2] - bb[0], bb[3] - bb[1]
        return bh > 3.0 * max(bw, 1.0) and bh >= 350.0

    # Order: 1) tall vertical headers (H2/H3 symmetric end-anchors), 2) constrained small passives/switches/LEDs
    # so they secure their tight <=25 mil local slots before big ICs, 3) larger ICs/connectors with roomy perimeters.
    des_entries.sort(
        key=lambda it: (
            0 if _is_tall_vertical_header(it[0]) else (1 if comp_bodies[it[0].id].area < 28000.0 else 2),
            comp_bodies[it[0].id].area if comp_bodies[it[0].id].area < 28000.0 else -comp_bodies[it[0].id].area,
            it[0].designator or it[0].id,
        )
    )

    placed_label_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    placed_des_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    for (rtype, _rid), rec in doc.compacted_records.items():
        if rtype == "STRING" and isinstance(rec.data, dict):
            slid = int(rec.data.get("layerId", 0) or 0)
            if slid in (3, 4) and str(rec.data.get("text") or "").strip():
                sp = _free_string_polygon(rec.data)
                if sp is not None and not sp.is_empty:
                    placed_label_polys[slid].append(sp)

    # Exact component + free silkscreen geometry per side for collision accounting on free STRINGs
    str_silk_obs_chk: dict[int, Polygon] = {}
    for s_o in (3, 4):
        obs_parts: list[Any] = []
        if not free_silk_u[s_o].is_empty:
            obs_parts.append(free_silk_u[s_o])
        for (s_k, cid_k), g_k in comp_silk_u.items():
            if s_k == s_o and not g_k.is_empty:
                obs_parts.append(g_k)
        for (s_k, cid_k), g_k in fp_silk_u.items():
            if s_k == s_o and not g_k.is_empty:
                obs_parts.append(g_k)
        str_silk_obs_chk[s_o] = unary_union(obs_parts) if obs_parts else Polygon()

    def _count_pcb_silk_collisions() -> int:
        cnt = 0
        for s_chk in (3, 4):
            polys_s: list[tuple[str, Polygon]] = []
            for r_chk in doc.compacted_records.values():
                if r_chk.rec_type == "ATTR" and isinstance(r_chk.data, dict) and str(r_chk.data.get("key") or "") == "Designator" and r_chk.data.get("valueVisible") is not False:
                    pid_c = str(r_chk.data.get("parentId") or "")
                    c_obj = doc.components.get(pid_c)
                    if c_obj is None:
                        continue
                    ls_c = int(r_chk.data.get("layerId") or (4 if c_obj.layer_id == 2 else 3))
                    if ls_c == s_chk:
                        ep_c = _effective_silk_polygon(r_chk.data)
                        if ep_c is not None and not ep_c.is_empty:
                            polys_s.append((pid_c, ep_c))
                elif r_chk.rec_type == "STRING" and isinstance(r_chk.data, dict) and int(r_chk.data.get("layerId", 0) or 0) == s_chk:
                    if str(r_chk.data.get("text") or "").strip():
                        sp_c = _free_string_polygon(r_chk.data)
                        if sp_c is not None and not sp_c.is_empty:
                            polys_s.append(("", sp_c))
            pu_sm = pad_sm_by_side[s_chk]
            so_chk = str_silk_obs_chk[s_chk]
            for i_a, (cid_a, pa) in enumerate(polys_s):
                if not pu_sm.is_empty and pa.intersects(pu_sm):
                    cnt += 1
                if not via_u.is_empty and pa.intersects(via_u):
                    cnt += 1
                if safe_board is not None and not safe_board.contains(pa):
                    cnt += 1
                if cid_a and cid_a in comp_bodies:
                    cb_a = comp_bodies[cid_a].bounds
                    if not (cb_a[2] - cb_a[0] > 500.0 and cb_a[3] - cb_a[1] > 500.0):
                        cs_a = comp_silk_u.get((s_chk, cid_a))
                        if cs_a is not None and not cs_a.is_empty and pa.intersects(cs_a):
                            cnt += 1
                elif not cid_a and not so_chk.is_empty and pa.intersects(so_chk):
                    cnt += 1
                for _, pb in polys_s[i_a + 1 :]:
                    if pa.intersects(pb):
                        cnt += 1
        return cnt

    pcb_silkscreen_collisions_before = _count_pcb_silk_collisions()
    already_clean = 0
    relocated: list[dict[str, Any]] = []
    font_scaled_designators: list[dict[str, Any]] = []
    remaining_pad_overlaps = 0
    remaining_out_of_board = 0
    ambiguous_designators_count = 0

    for comp, ad, side in des_entries:
        des = str(ad.get("value") or comp.designator or comp.id).strip()
        pad_u_raw = pad_raw_by_side[side]
        pad_u_sm = pad_sm_by_side[side]
        pad_u_buf = pad_buf_by_side[side]
        trace_u = trace_u_by_side[side]
        own_body = comp_bodies[comp.id]
        own_core = core_bodies[comp.id]
        own_silk = comp_silk_u.get((side, comp.id), Polygon())
        cb = own_body.bounds
        cx, cy = 0.5 * (cb[0] + cb[2]), 0.5 * (cb[1] + cb[3])
        bw_c, bh_c = cb[2] - cb[0], cb[3] - cb[1]
        is_giant_shield = bw_c > 500.0 and bh_c > 500.0
        own_no_overlap_u = unary_union([g for g in (own_body.buffer(1.5), own_silk) if g is not None and not g.is_empty]) if not is_giant_shield else Polygon()
        own_core_u = unary_union([g for g in (own_core.buffer(1.5), own_silk) if g is not None and not g.is_empty]) if not is_giant_shield else Polygon()
        is_tall_hdr = _is_tall_vertical_header(comp)
        is_small_passive = (not is_tall_hdr) and (own_body.area < 12000.0)

        comp_pad_cnt: dict[str, int] = {}
        for p_cnt in doc.pads.values():
            for cid_k in doc.components:
                if pad_belongs_to_comp_id(p_cnt.id, cid_k):
                    comp_pad_cnt[cid_k] = comp_pad_cnt.get(cid_k, 0) + 1
                    break
        foreign_bodies: list[Polygon] = []
        foreign_core_bodies: list[Polygon] = []
        foreign_ic_bodies: list[Polygon] = []
        foreign_core_ic_bodies: list[Polygon] = []
        for ocid, ocomp in doc.components.items():
            if ocid != comp.id and ocomp.layer_id == comp.layer_id:
                obody = comp_bodies[ocid]
                ocore = core_bodies[ocid]
                # Skip giant enclosing carrier/module shield that physically contains `comp`
                if obody.area > 4.0 * max(own_body.area, 100.0) and obody.contains(own_body.centroid):
                    continue
                foreign_bodies.append(obody)
                foreign_core_bodies.append(ocore)
                if comp_pad_cnt.get(ocid, 0) >= 3 or ocore.area >= 9000.0:
                    foreign_ic_bodies.append(obody.buffer(2.5))
                    foreign_core_ic_bodies.append(ocore.buffer(2.5))
        foreign_body_buf_u = unary_union([fb.buffer(2.5) for fb in foreign_bodies]) if foreign_bodies else Polygon()
        foreign_core_buf_u = unary_union([fb.buffer(2.5) for fb in foreign_core_bodies]) if foreign_core_bodies else Polygon()
        foreign_body_raw_u = unary_union(foreign_bodies) if foreign_bodies else Polygon()
        foreign_ic_u = unary_union(foreign_ic_bodies) if foreign_ic_bodies else Polygon()
        foreign_core_ic_u = unary_union(foreign_core_ic_bodies) if foreign_core_ic_bodies else Polygon()
        foreign_silk_list = [g.buffer(2.0) for (s_k, oc_k), g in comp_silk_u.items() if s_k == side and oc_k != comp.id]
        foreign_silk_u = unary_union(foreign_silk_list) if foreign_silk_list else Polygon()

        sib_u = unary_union([g.buffer(eff_label_gap) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()
        sib_tight_u = unary_union([g.buffer(5.0) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()
        sib_raw_u = unary_union(placed_label_polys[side]) if placed_label_polys[side] else Polygon()

        def _ownership_eval(poly: Polygon) -> tuple[float, float, bool]:
            raw_own = raw_body_boxes[comp.id]
            own_d = float(poly.distance(own_body))
            raw_own_d = float(poly.distance(raw_own))
            raw_own_cd = float(poly.centroid.distance(raw_own))
            own_cd = float(poly.centroid.distance(own_body))
            near_d = float("inf")
            near_cd = float("inf")
            raw_near_d = float("inf")
            raw_near_cd = float("inf")
            los = LineString([own_body.centroid, poly.centroid])
            los_blocked = False
            for fb in foreign_bodies:
                d_fb = float(poly.distance(fb))
                if d_fb < near_d:
                    near_d = d_fb
                    near_cd = float(poly.centroid.distance(fb))
                if not los_blocked and not fb.contains(own_body.centroid) and los.intersects(fb) and fb.intersection(los).length > 4.0:
                    los_blocked = True
            for ocid, ocomp in doc.components.items():
                if ocid != comp.id and ocomp.layer_id == comp.layer_id:
                    rb = raw_body_boxes[ocid]
                    if rb.area > 4.0 * max(raw_own.area, 100.0) and rb.contains(raw_own.centroid):
                        continue
                    rd = float(poly.distance(rb))
                    if rd < raw_near_d:
                        raw_near_d = rd
                        raw_near_cd = float(poly.centroid.distance(rb))
            raw_amb = bool(
                math.isfinite(raw_near_d)
                and raw_own_d > 16.0
                and (raw_near_d + 8.0 < raw_own_d or (raw_near_d < 55.0 and raw_near_cd + 12.0 < raw_own_cd))
            )
            is_ambig = bool(
                los_blocked
                or raw_amb
                or (
                    math.isfinite(near_d)
                    and (
                        own_d > 55.0
                        or (own_d > 10.0 and near_d + 2.0 < own_d)
                        or (own_d > 16.0 and (own_d + 10.0 >= near_d or (near_d < 55.0 and near_cd + 12.0 < own_cd)))
                    )
                )
            )
            return own_d, near_d, is_ambig

        cur_poly = _effective_silk_polygon(ad)
        cur_base_poly = designator_text_polygon(ad)
        cur_ang = float(ad.get("angle") or 0.0)
        keep_initial = False
        if cur_poly is not None and not cur_poly.is_empty and min(abs((cur_ang % 360.0) - 0.0), abs((cur_ang % 360.0) - 360.0)) <= 1.0:
            own_d0, _, amb0 = _ownership_eval(cur_poly)
            amb0_base = _ownership_eval(cur_base_poly)[2] if (cur_base_poly is not None and not cur_base_poly.is_empty) else False
            hdr_end_ok = (not is_tall_hdr) or (cur_poly.bounds[1] >= cb[3] + 4.0 or cur_poly.bounds[3] <= cb[1] - 4.0)
            if (
                hdr_end_ok
                and not amb0
                and not amb0_base
                and own_d0 <= 60.0
                and (own_no_overlap_u.is_empty or not cur_poly.intersects(own_no_overlap_u))
                and (safe_board is None or safe_board.contains(cur_poly))
                and (pad_u_buf.is_empty or not cur_poly.intersects(pad_u_buf))
                and (sib_u.is_empty or not cur_poly.intersects(sib_u))
                and (via_u.is_empty or not cur_poly.intersects(via_u))
                and (trace_u.is_empty or not cur_poly.intersects(trace_u))
                and (foreign_body_buf_u.is_empty or not cur_poly.intersects(foreign_body_buf_u))
                and (foreign_silk_u.is_empty or not cur_poly.intersects(foreign_silk_u))
            ):
                keep_initial = True

        if keep_initial and cur_poly is not None:
            already_clean += 1
            placed_label_polys[side].append(cur_poly)
            placed_des_polys[side].append(cur_poly)
            continue

        def _build_silk_cands(tw_v: float, th_v: float) -> list[tuple[float, float, float, int]]:
            out_c: list[tuple[float, float, float, int]] = []
            if is_tall_hdr:
                for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                    for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                        out_c.append((round(cx - 0.5 * tw_v + dx_h, 1), round(cb[3] + ring, 1), 0.0, -1))
                for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                    for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                        out_c.append((round(cx - 0.5 * tw_v + dx_h, 1), round(cb[1] - ring - th_v, 1), 0.0, 0))
                board_cx = 0.5 * (bpoly.bounds[0] + bpoly.bounds[2]) if (bpoly is not None and not bpoly.is_empty) else cx
                side_order = ("left", "right") if cx <= board_cx else ("right", "left")
                for ring in (6.0, 14.0, 24.0, 36.0, 52.0):
                    for sd in side_order:
                        if sd == "left":
                            out_c.append((round(cb[0] - ring - tw_v, 1), round(cb[3] - th_v, 1), 0.0, 1))
                            out_c.append((round(cb[0] - ring - tw_v, 1), round(cy - 0.5 * th_v, 1), 0.0, 1))
                            out_c.append((round(cb[0] - ring, 1), round(cb[3] - tw_v, 1), 90.0, 2))
                        else:
                            out_c.append((round(cb[2] + ring, 1), round(cb[3] - th_v, 1), 0.0, 1))
                            out_c.append((round(cb[2] + ring, 1), round(cy - 0.5 * th_v, 1), 0.0, 1))
                            out_c.append((round(cb[2] + ring + th_v, 1), round(cb[3] - tw_v, 1), 90.0, 2))

            if bw_c > 500.0 and bh_c > 500.0:
                for dy_in in (-150.0, -230.0, -95.0, -310.0):
                    for dx_in in (0.0, -95.0, 95.0):
                        out_c.append((round(cx - 0.5 * tw_v + dx_in, 1), round(cb[3] + dy_in, 1), 0.0, 0))

            for ring in (6.0, 9.5, 14.0, 20.0, 28.0, 38.0, 50.0, 64.0, 80.0, 96.0, 112.0):
                ring_pts = [
                    (cx - 0.5 * tw_v, cb[3] + ring),
                    (cx - 0.5 * tw_v, cb[1] - ring - th_v),
                    (cb[0] - ring - tw_v, cy - 0.5 * th_v),
                    (cb[2] + ring, cy - 0.5 * th_v),
                    (cb[0], cb[3] + ring),
                    (cb[2] - tw_v, cb[3] + ring),
                    (cb[0] - 0.45 * tw_v, cb[3] + ring),
                    (cb[2] - 0.55 * tw_v, cb[3] + ring),
                    (cb[0], cb[1] - ring - th_v),
                    (cb[2] - tw_v, cb[1] - ring - th_v),
                    (cb[0] - 0.45 * tw_v, cb[1] - ring - th_v),
                    (cb[2] - 0.55 * tw_v, cb[1] - ring - th_v),
                    (cb[0] - ring - tw_v, cb[3] - th_v),
                    (cb[2] + ring, cb[3] - th_v),
                    (cb[0] - ring - tw_v, cb[1]),
                    (cb[2] + ring, cb[1]),
                ]
                for px, py in ring_pts:
                    out_c.append((round(px, 1), round(py, 1), 0.0, 0 if ring <= 72.0 else 2))

            for ring in (16.0, 32.0, 52.0, 74.0, 94.0):
                for lat in (-48.0, -32.0, -16.0, 16.0, 32.0, 48.0):
                    out_c.extend(
                        [
                            (round(cx - 0.5 * tw_v + lat, 1), round(cb[3] + ring, 1), 0.0, 1 if ring <= 74.0 else 2),
                            (round(cx - 0.5 * tw_v + lat, 1), round(cb[1] - ring - th_v, 1), 0.0, 1 if ring <= 74.0 else 2),
                            (round(cb[2] + ring, 1), round(cy - 0.5 * th_v + lat, 1), 0.0, 1 if ring <= 74.0 else 2),
                            (round(cb[0] - ring - tw_v, 1), round(cy - 0.5 * th_v + lat, 1), 0.0, 1 if ring <= 74.0 else 2),
                        ]
                    )

            for ring in (6.0, 10.0, 16.0, 24.0, 36.0, 50.0, 68.0):
                out_c.extend(
                    [
                        (round(cb[0] - ring, 1), round(cy - 0.5 * tw_v, 1), 90.0, 3),
                        (round(cb[2] + ring + th_v, 1), round(cy - 0.5 * tw_v, 1), 90.0, 3),
                        (round(cx + 0.5 * th_v, 1), round(cb[3] + ring, 1), 90.0, 3),
                        (round(cx + 0.5 * th_v, 1), round(cb[1] - ring - tw_v, 1), 90.0, 3),
                    ]
                )
            rcb = raw_body_boxes[comp.id].bounds
            rcx, rcy = 0.5 * (rcb[0] + rcb[2]), 0.5 * (rcb[1] + rcb[3])
            if (not is_tall_hdr) and (not is_giant_shield) and any(abs(cb[k] - rcb[k]) > 8.0 for k in range(4)):
                for ring in (6.0, 9.5, 14.0, 20.0):
                    for px, py in (
                        (rcx - 0.5 * tw_v, rcb[3] + ring), (rcx - 0.5 * tw_v, rcb[1] - ring - th_v),
                        (rcb[0] - ring - tw_v, rcy - 0.5 * th_v), (rcb[2] + ring, rcy - 0.5 * th_v),
                    ):
                        out_c.append((round(px, 1), round(py, 1), 0.0, 1))
            for ring in (90.0, 110.0, 130.0, 150.0, 170.0):
                for dx_d, dy_d in ((1, 0), (-1, 0), (0, 1), (0, -1), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7)):
                    px0 = cx + dx_d * ring - (0.5 * tw_v if dx_d == 0 else (tw_v if dx_d < 0 else 0.0))
                    py0 = cy + dy_d * ring - (0.5 * th_v if dy_d == 0 else (th_v if dy_d < 0 else 0.0))
                    out_c.append((round(px0, 1), round(py0, 1), 0.0, 4))
                    out_c.append((round(cx + dx_d * ring, 1), round(cy + dy_d * ring - 0.5 * tw_v, 1), 90.0, 4))
            return out_c

        orig_fs = max(20.0, float(ad.get("fontSize") or 40.0))
        orig_sw = max(5.0, float(ad.get("strokeWidth") or 6.0))
        scale_levels = [orig_fs] + [f for f in (40.0, 38.0, 34.0, 32.0, 30.0, 28.0, 26.0) if f < orig_fs - 0.5]
        own_rect = raw_body_boxes[comp.id]

        # Exhaust ALL strict_own=True & own_no_overlap_u tiers (0° std, 0° trace-soft, compact 28-30mil, upright 90° CCW)
        # BEFORE relaxing strict_own or no_fbody; drop own_no_overlap_u ONLY as an absolute last resort.
        chosen: tuple[float, float, float, float, float, Polygon] | None = None
        tier_specs = (
            (True, True, True, True, True, False, True, True),
            (True, True, True, True, False, False, True, True),
            (True, False, True, True, False, False, True, True),
            (True, False, True, True, False, True, True, True),
            (True, True, True, True, False, True, True, False),
            (True, True, True, False, False, False, True, True),
            (False, False, True, False, False, False, True, True),
            (False, False, True, False, False, True, True, True),
            (False, False, False, False, False, True, True, True),
            (False, False, False, False, False, True, False, False),
        )
        cands_base = _build_silk_cands(*_calibrated_silk_dims(ad, des))
        for tier_idx, (strict_pad, strict_sib, no_fbody, strict_own, no_trace_hard, allow_vert, strict_own_box, use_fp_bb) in enumerate(tier_specs):
            best_score: tuple[float, ...] | None = None
            fs_list = [orig_fs] if tier_idx == 0 else scale_levels
            for fs_try in fs_list:
                sw_try = (6.0 if fs_try >= 39.5 else max(5.0, min(orig_sw, round(fs_try * 0.14, 2)))) if fs_try < orig_fs - 0.5 else orig_sw
                ad_try = dict(ad, fontSize=fs_try, strokeWidth=sw_try)
                cands_cur = cands_base if fs_try == orig_fs else _build_silk_cands(*_calibrated_silk_dims(ad_try, des))
                scale_pen = round(0.35 * max(0.0, orig_fs - fs_try), 2)
                for px, py, ang, grp_rank in cands_cur:
                    is_vert = 1 if abs(ang) > 0.5 else 0
                    if is_vert and not allow_vert:
                        continue
                    probe = dict(ad_try, x=px, y=py, angle=ang, origin="LEFT_BOTTOM")
                    poly = _effective_silk_polygon(probe)
                    if poly is None or poly.is_empty:
                        continue
                    if safe_board is not None and not safe_board.contains(poly):
                        continue
                    pu = pad_u_buf if strict_pad else pad_u_sm
                    if not pu.is_empty and poly.intersects(pu):
                        continue
                    if not via_u.is_empty and poly.intersects(via_u):
                        continue
                    su = sib_u if strict_sib else sib_tight_u
                    if strict_own_box and not su.is_empty and poly.intersects(su):
                        continue
                    if not sib_raw_u.is_empty and poly.intersects(sib_raw_u):
                        continue
                    fic_u = foreign_ic_u if use_fp_bb else foreign_core_ic_u
                    if not fic_u.is_empty and poly.intersects(fic_u):
                        continue
                    fbu = (foreign_body_buf_u if use_fp_bb else foreign_core_buf_u) if strict_pad else foreign_body_raw_u
                    if no_fbody and ((not fbu.is_empty and poly.intersects(fbu)) or (not foreign_silk_u.is_empty and poly.intersects(foreign_silk_u))):
                        continue
                    own_chk_u = own_no_overlap_u if use_fp_bb else own_core_u
                    if strict_own_box and not own_chk_u.is_empty and poly.intersects(own_chk_u):
                        continue

                    own_d, near_d, is_ambig = _ownership_eval(poly)
                    if not is_ambig:
                        base_p = designator_text_polygon(probe)
                        if base_p is not None and not base_p.is_empty:
                            is_ambig = _ownership_eval(base_p)[2]
                    if strict_own and is_ambig:
                        continue
                    edge_d = float(poly.distance(own_rect))
                    max_edge_d = 24.0 if tier_idx <= 1 else (38.0 if strict_own_box else 65.0)
                    if is_small_passive and edge_d > max_edge_d:
                        continue
                    if not strict_own and strict_own_box and own_d > 75.0 and not is_tall_hdr:
                        continue

                    trc_area = poly.intersection(trace_u).area if (not trace_u.is_empty and poly.intersects(trace_u)) else 0.0
                    if no_trace_hard and trc_area > 0.01:
                        continue

                    fb_area = poly.intersection(foreign_body_raw_u).area if (not foreign_body_raw_u.is_empty and poly.intersects(foreign_body_raw_u)) else 0.0
                    own_area = poly.intersection(own_no_overlap_u).area if (not own_no_overlap_u.is_empty and poly.intersects(own_no_overlap_u)) else 0.0
                    margin_bonus = min(max(near_d - own_d, -40.0), 60.0) if math.isfinite(near_d) else 60.0
                    vert_rank = 0 if (not is_vert and (own_d <= 55.0 or is_tall_hdr)) else (1 if not is_vert else 2)
                    ang_pen = 45.0 if is_vert else 0.0
                    dist_pen = 0.0 if is_tall_hdr else (max(0.0, own_d - 25.0) * 6.0 if is_small_passive else max(0.0, own_d - 25.0) * 1.5)
                    far_drift_rank = 1 if (is_small_passive and own_d > 55.0) else 0
                    cost = (
                        1 if is_ambig else 0,
                        far_drift_rank,
                        vert_rank,
                        round(fb_area + own_area, 1),
                        round(dist_pen, 1),
                        scale_pen,
                        float(grp_rank),
                        round(trc_area * 2.5, 1),
                        round(own_d * 1.4 - margin_bonus * 0.45 + ang_pen, 2),
                    )
                    if best_score is None or cost < best_score:
                        best_score = cost
                        chosen = (px, py, ang, fs_try, sw_try, poly)
            if chosen is not None:
                break

        if chosen is None and cur_poly is not None and (
            (not sib_raw_u.is_empty and cur_poly.intersects(sib_raw_u))
            or (not pad_u_sm.is_empty and cur_poly.intersects(pad_u_sm))
            or (not via_u.is_empty and cur_poly.intersects(via_u))
            or (not foreign_ic_u.is_empty and cur_poly.intersects(foreign_ic_u))
        ):
            best_em: tuple[tuple[int, int, float], float, float, float, float, float, Polygon] | None = None
            for fs_em in scale_levels:
                sw_em = max(5.0, min(orig_sw, round(fs_em * 0.14, 2))) if fs_em < orig_fs - 0.5 else orig_sw
                ad_em = dict(ad, fontSize=fs_em, strokeWidth=sw_em)
                for px, py, ang, _ in _build_silk_cands(*_calibrated_silk_dims(ad_em, des)):
                    probe = dict(ad_em, x=px, y=py, angle=ang, origin="LEFT_BOTTOM")
                    poly = _effective_silk_polygon(probe)
                    if poly is None or poly.is_empty:
                        continue
                    if safe_board is not None and not safe_board.contains(poly):
                        continue
                    if not pad_u_sm.is_empty and poly.intersects(pad_u_sm):
                        continue
                    if not via_u.is_empty and poly.intersects(via_u):
                        continue
                    if not sib_raw_u.is_empty and poly.intersects(sib_raw_u):
                        continue
                    hit_ic = 1 if (not foreign_ic_u.is_empty and poly.intersects(foreign_ic_u)) else 0
                    key_em = (hit_ic, 1 if abs(ang) > 0.5 else 0, round(float(poly.distance(own_body)), 2))
                    if best_em is None or key_em < best_em[0]:
                        best_em = (key_em, px, py, ang, fs_em, sw_em, poly)
                if best_em is not None and best_em[0][0] == 0 and best_em[0][1] == 0:
                    break
            if best_em is not None:
                chosen = (best_em[1], best_em[2], best_em[3], best_em[4], best_em[5], best_em[6])

        final_poly = chosen[5] if chosen is not None else cur_poly
        if final_poly is not None and not final_poly.is_empty and _ownership_eval(final_poly)[2]:
            ambiguous_designators_count += 1

        if chosen is not None:
            bx, by, bang, bfs, bsw, bpoly_lbl = chosen
            old_xy = (ad.get("x"), ad.get("y"))
            old_ang = float(ad.get("angle") or 0.0)
            old_orig = str(ad.get("origin") or "LEFT_BOTTOM").upper()
            patcher.set_component_designator_pos(
                comp,
                bx,
                by,
                angle=bang,
                font_size=(bfs if abs(bfs - orig_fs) > 0.25 else None),
                stroke_width=(bsw if abs(bsw - orig_sw) > 0.25 else None),
            )
            if abs(bfs - orig_fs) > 0.25:
                font_scaled_designators.append({"designator": des, "from_fs": orig_fs, "to_fs": bfs})
            placed_label_polys[side].append(bpoly_lbl)
            placed_des_polys[side].append(bpoly_lbl)
            if (
                old_xy[0] is None
                or old_xy[1] is None
                or math.hypot(float(old_xy[0]) - bx, float(old_xy[1]) - by) > 0.25
                or abs((old_ang - bang) % 360.0) > 0.5
                or abs(bfs - orig_fs) > 0.25
                or old_orig != "LEFT_BOTTOM"
            ):
                relocated.append({"designator": des, "from": old_xy, "to": [bx, by], "angle": bang, "font_size": bfs})
            else:
                already_clean += 1
        else:
            if cur_poly is not None:
                placed_label_polys[side].append(cur_poly)
                placed_des_polys[side].append(cur_poly)
                if not pad_u_raw.is_empty and cur_poly.intersection(pad_u_raw).area >= 15.0:
                    remaining_pad_overlaps += 1
                if bpoly is not None and not bpoly.buffer(5.0).contains(cur_poly) and cur_poly.difference(bpoly.buffer(5.0)).area >= 20.0:
                    remaining_out_of_board += 1

    port_strings_relocated = _reposition_misplaced_port_strings(
        doc,
        patcher,
        bpoly=bpoly,
        safe_board=safe_board,
        pad_raw_by_side=pad_raw_by_side,
        pad_buf_by_side=pad_sm_by_side,
        via_u=via_u,
        trace_u_by_side=trace_u_by_side,
        comp_bodies=comp_bodies,
        core_bodies=core_bodies,
        comp_silk_u=comp_silk_u,
        fp_silk_u=fp_silk_u,
        free_silk_u=free_silk_u,
        placed_label_polys=placed_des_polys,
        eff_label_gap=eff_label_gap,
    )

    return {
        "total_checked": len(des_entries),
        "already_clean": already_clean,
        "relocated_count": len(relocated),
        "relocated": relocated,
        "font_scaled_count": len(font_scaled_designators),
        "font_scaled_designators": font_scaled_designators,
        "port_strings_relocated_count": len(port_strings_relocated),
        "port_strings_relocated": port_strings_relocated,
        "remaining_pad_overlaps": remaining_pad_overlaps,
        "remaining_out_of_board": remaining_out_of_board,
        "ambiguous_designators_count": ambiguous_designators_count,
        "pcb_silkscreen_collisions_before": pcb_silkscreen_collisions_before,
        "pcb_silkscreen_collisions_after": _count_pcb_silk_collisions(),
    }


def _build_connector_catalog(
    doc: PcbDocument,
    roles_m: dict[str, str],
    comp_silk_body: dict[str, Polygon],
) -> tuple[list[dict[str, Any]], dict[str, list[dict[str, Any]]], list[tuple[str, float, float]]]:
    """Discover all board connectors (SMA/J*/P*/H*/U* headers/terminals), net index, and IC non-GND pads."""
    from .analog_dfm_audit import _build_pad_to_comp, _comp_text_upper
    from .rf_chain import _extract_device_name, _is_rf_connector

    pad_to_comp, comp_pads_map = _build_pad_to_comp(doc)
    for pid, pad in doc.pads.items():
        if pid not in pad_to_comp:
            p_hint = str(pad.raw.get("parentId") or "")
            if p_hint in doc.components:
                pad_to_comp[pid] = p_hint
                comp_pads_map.setdefault(p_hint, []).append(pad)

    connectors: list[dict[str, Any]] = []
    sig_conn_by_net: dict[str, list[dict[str, Any]]] = {}
    ic_signal_pads: list[tuple[str, float, float]] = []

    for cid, comp in doc.components.items():
        des = (comp.designator or cid).strip()
        des_u = des.upper()
        ctext = _comp_text_upper(comp)
        sfp = str(comp.attrs.get("Supplier Footprint") or "").upper()
        fp_name = str(comp.attrs.get("FootprintName") or "").upper()
        full_text = f"{ctext} {sfp} {fp_name}"
        role = roles_m.get(cid, "other")
        is_rf_c = _is_rf_connector(comp, _extract_device_name(comp))
        has_ic_pkg = bool(_IC_PKG_HINT_RE.search(full_text))
        is_non_conn_role = role in (
            "diode", "tvs_esd", "resistor", "capacitor", "inductor", "ferrite_bead",
            "transistor", "crystal", "ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp",
        )
        is_non_conn_des = bool(re.match(r"^(?:TVS|ESD|PTC|POT|FB|PF|PD|D|R|C|L|Q|F|Y|X)\d", des_u))
        has_conn_kw = any(k in full_text for k in _CONN_KW_TOKENS)
        is_conn = (
            role == "connector"
            or (is_rf_c and not is_non_conn_role and not is_non_conn_des)
            or (
                not has_ic_pkg
                and not is_non_conn_role
                and not is_non_conn_des
                and (
                    des_u.startswith(("J", "CN", "CON", "SMA", "USB", "RF", "HDR"))
                    or bool(re.match(r"^[PH]\d", des_u))
                    or has_conn_kw
                )
            )
        )
        cpads = comp_pads_map.get(cid, [])
        if not is_conn:
            if role in ("ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp") or len(cpads) >= 4:
                for p in cpads:
                    pn_u = (p.net_name or "").strip().upper()
                    if pn_u and not is_ground_net_name(pn_u):
                        ic_signal_pads.append((pn_u, p.center_x, p.center_y))
            continue

        all_nets: set[str] = set()
        sig_pads: list[tuple[str, float, float]] = []
        gnd_pads: list[tuple[float, float]] = []
        all_pad_pts: list[tuple[float, float]] = []
        for p in cpads:
            all_pad_pts.append((p.center_x, p.center_y))
            pn = (p.net_name or "").strip().upper()
            if pn:
                all_nets.add(pn)
                if is_ground_net_name(pn):
                    gnd_pads.append((p.center_x, p.center_y))
                else:
                    sig_pads.append((pn, p.center_x, p.center_y))
        if not cpads:
            for pn_raw in set(doc.component_pin_nets.get(cid, {}).values()):
                pn = pn_raw.strip().upper()
                if pn:
                    all_nets.add(pn)
                    if is_ground_net_name(pn):
                        gnd_pads.append((comp.x, comp.y))
                    else:
                        sig_pads.append((pn, comp.x, comp.y))
            all_pad_pts.append((comp.x, comp.y))

        voltages: list[float] = []
        for n_u in all_nets:
            if not is_ground_net_name(n_u):
                voltages.extend(_extract_voltage_tokens(n_u))
        body_p = comp_silk_body.get(cid) or shapely_box(*component_body_box(doc, comp))
        info = {
            "cid": cid,
            "des": des,
            "des_u": des_u,
            "is_rf": is_rf_c,
            "body_poly": body_p,
            "all_nets": all_nets,
            "sig_pads": sig_pads,
            "gnd_pads": gnd_pads,
            "all_pad_pts": all_pad_pts or [(comp.x, comp.y)],
            "has_gnd": bool(gnd_pads) or any(is_ground_net_name(n) for n in all_nets),
            "voltages": voltages,
            "center": (comp.x, comp.y),
        }
        connectors.append(info)
        seen_n: set[str] = set()
        for pn, _, _ in sig_pads:
            if pn not in seen_n:
                seen_n.add(pn)
                sig_conn_by_net.setdefault(pn, []).append(info)

    return connectors, sig_conn_by_net, ic_signal_pads


def _match_string_owner_connector(
    txt: str,
    cur_pt: Point,
    connectors: list[dict[str, Any]],
    sig_conn_by_net: dict[str, list[dict[str, Any]]],
) -> tuple[str, dict[str, Any] | None, set[str]]:
    """Classify a free STRING (`signal_port` | `polarity` | `generic`) and find its true owner connector."""
    from .cad_dfm_rules import _PORT_LABEL_ALIASES, _PORT_LABEL_RE
    from .pi_emc import _is_power_net

    def _nearest(cands: list[dict[str, Any]]) -> dict[str, Any]:
        return min(
            cands,
            key=lambda c: min(
                min(math.hypot(cur_pt.x - px, cur_pt.y - py) for px, py in c["all_pad_pts"]),
                float(cur_pt.distance(c["body_poly"])),
            ),
        )

    raw_u = txt.strip().upper()
    if not raw_u or len(raw_u) > 28:
        return "generic", None, set()

    # 1. Exact active non-GND, non-power signal net match (stripping optional 50R/50Ω suffix)
    stripped = _IMP_SUFFIX_RE.sub("", raw_u).strip()
    k_nospace = re.sub(r"\s+", "", stripped)
    k_under = re.sub(r"\s+", "_", stripped)
    for key_try in (k_nospace, k_under):
        if key_try and key_try in sig_conn_by_net and not is_ground_net_name(key_try) and not _is_power_net(key_try):
            return "signal_port", _nearest(sig_conn_by_net[key_try]), {key_try}

    # 2. Compound polarity / power-rail labels (e.g. "GND / +5V", "+2.5V / GND", "GND / +3V3", "+5V", "GND", "+")
    raw_toks = [t for t in re.split(r"[/|,;&\s]+", raw_u) if t]
    if raw_toks and all(_is_power_rail_token(t) for t in raw_toks):
        req_volts: list[float] = []
        req_named: list[str] = []
        mentions_gnd = False
        mentions_sign = False
        for tok in raw_toks:
            vs = _extract_voltage_tokens(tok)
            if vs:
                req_volts.extend(vs)
            elif tok in _NAMED_RAIL_TOKENS:
                req_named.append(tok)
            elif tok in _GND_TEXT_TOKENS:
                mentions_gnd = True
            elif tok in _SIGN_TEXT_TOKENS:
                mentions_sign = True

        matched_pol: list[dict[str, Any]] = []
        if req_volts:
            both = [c for c in connectors if any(any(abs(cv - rv) <= 0.05 for cv in c["voltages"]) for rv in req_volts) and (not mentions_gnd or c["has_gnd"])]
            matched_pol = both or [c for c in connectors if any(any(abs(cv - rv) <= 0.05 for cv in c["voltages"]) for rv in req_volts)]
        elif req_named:
            both = [c for c in connectors if any(any(rn in n for n in c["all_nets"]) for rn in req_named) and (not mentions_gnd or c["has_gnd"])]
            matched_pol = both or [c for c in connectors if any(any(rn in n for n in c["all_nets"]) for rn in req_named)]
        elif mentions_gnd or mentions_sign:
            near_c = [
                c for c in connectors
                if (c["has_gnd"] if mentions_gnd else bool(c["sig_pads"]))
                and min(math.hypot(cur_pt.x - px, cur_pt.y - py) for px, py in c["all_pad_pts"]) <= 260.0
            ]
            matched_pol = near_c

        if matched_pol:
            owner = _nearest(matched_pol)
            return "polarity", owner, set(owner["all_nets"])
        return "polarity", None, set()

    # 3. Standard port label alias / RF-connector / designator-token fallback
    if k_nospace and _PORT_LABEL_RE.match(k_nospace) and not is_ground_net_name(k_nospace) and not _is_power_net(k_nospace):
        alias_cands: list[dict[str, Any]] = []
        alias_nets: set[str] = set()
        for al in _PORT_LABEL_ALIASES.get(k_nospace, (k_nospace,)):
            if al in sig_conn_by_net:
                alias_cands.extend(sig_conn_by_net[al])
                alias_nets.add(al)
        if alias_cands:
            return "signal_port", _nearest(alias_cands), alias_nets
        if k_nospace in ("RF", "RF_IN", "RF_OUT", "ANT"):
            rf_conns = [c for c in connectors if c["is_rf"]]
            if rf_conns:
                owner = _nearest(rf_conns)
                return "signal_port", owner, {n for n, _, _ in owner["sig_pads"]}
        des_cands = [
            c for c in connectors
            if any(al in c["des_u"] for al in (k_nospace, "OUT" if k_nospace == "OUTPUT" else ("IN" if k_nospace == "INPUT" else k_nospace)))
        ]
        if des_cands:
            owner = _nearest(des_cands)
            return "signal_port", owner, {n for n, _, _ in owner["sig_pads"]}

    return "generic", None, set()


def _reposition_misplaced_port_strings(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    bpoly: Polygon | None,
    safe_board: Polygon | None,
    pad_raw_by_side: dict[int, Polygon],
    pad_buf_by_side: dict[int, Polygon],
    via_u: Polygon,
    trace_u_by_side: dict[int, Polygon] | None = None,
    comp_bodies: dict[str, Polygon] | None = None,
    core_bodies: dict[str, Polygon] | None = None,
    comp_silk_u: dict[tuple[int, str], Polygon] | None = None,
    fp_silk_u: dict[tuple[int, str], Polygon] | None = None,
    free_silk_u: dict[int, Polygon] | None = None,
    placed_label_polys: dict[int, list[Polygon]],
    eff_label_gap: float,
) -> list[dict[str, Any]]:
    """Relocate colliding, out-of-board, smudged, or misplaced free `STRING` port & polarity labels."""
    from .rlc_audit import classify_component_role

    comp_pins_m = {cid: dict(doc.component_pin_nets.get(cid, {})) for cid in doc.components}
    roles_m = {cid: classify_component_role(doc, cid, comp_pins_m) for cid in doc.components}

    # Build accurate component silkscreen + body geometries (free of ARC-angle fp_bb inflation)
    comp_silk_body: dict[str, Polygon] = {}
    silk_body_obs_by_side: dict[int, Polygon] = {}
    silk_body_raw_by_side: dict[int, Polygon] = {}
    comp_centroids = {cid: shapely_box(*component_body_box(doc, c)).centroid for cid, c in doc.components.items()}
    for cid, c in doc.components.items():
        s_c = 4 if c.layer_id == 2 else 3
        c_core = (core_bodies or {}).get(cid) or shapely_box(*component_body_box(doc, c))
        c_pcb_silk = (comp_silk_u or {}).get((s_c, cid))
        c_fp_silk = (fp_silk_u or {}).get((s_c, cid))
        pieces: list[Any] = []
        cb = c_core.bounds
        is_enclosing_shield = (
            (cb[2] - cb[0] > 500.0 and cb[3] - cb[1] > 500.0)
            and any(ocid != cid and c_core.contains(pt) for ocid, pt in comp_centroids.items())
        )
        if not is_enclosing_shield:
            pieces.append(c_core)
        if c_pcb_silk is not None and not c_pcb_silk.is_empty:
            pieces.append(c_pcb_silk)
            if not is_enclosing_shield and min(c_pcb_silk.bounds[2] - c_pcb_silk.bounds[0], c_pcb_silk.bounds[3] - c_pcb_silk.bounds[1]) <= 500.0:
                ch = c_pcb_silk.convex_hull
                if isinstance(ch, Polygon) and not ch.is_empty:
                    pieces.append(ch)
        if c_fp_silk is not None and not c_fp_silk.is_empty:
            pieces.append(c_fp_silk)
            if not is_enclosing_shield and min(c_fp_silk.bounds[2] - c_fp_silk.bounds[0], c_fp_silk.bounds[3] - c_fp_silk.bounds[1]) <= 500.0:
                ch = c_fp_silk.convex_hull
                if isinstance(ch, Polygon) and not ch.is_empty:
                    pieces.append(ch)
        if not pieces and comp_bodies and cid in comp_bodies:
            pieces.append(comp_bodies[cid])
        elif c_pcb_silk is None and c_fp_silk is None and comp_bodies and cid in comp_bodies and not is_enclosing_shield:
            pieces.append(comp_bodies[cid])
        comp_silk_body[cid] = unary_union(pieces) if pieces else c_core

    for s_side in (3, 4):
        raw_list: list[Any] = []
        buf_list: list[Any] = []
        fs_g = (free_silk_u or {}).get(s_side)
        if fs_g is not None and not fs_g.is_empty:
            raw_list.append(fs_g)
            buf_list.append(fs_g.buffer(3.0))
        for cid, c in doc.components.items():
            if (4 if c.layer_id == 2 else 3) == s_side and cid in comp_silk_body:
                g_c = comp_silk_body[cid]
                if not g_c.is_empty:
                    raw_list.append(g_c)
                    buf_list.append(g_c.buffer(3.5))
        silk_body_raw_by_side[s_side] = unary_union(raw_list) if raw_list else Polygon()
        silk_body_obs_by_side[s_side] = unary_union(buf_list) if buf_list else Polygon()

    pad_5_by_side = {
        s: pad_raw_by_side[s].buffer(5.0) if (s in pad_raw_by_side and not pad_raw_by_side[s].is_empty) else Polygon()
        for s in (3, 4)
    }
    active_ic_geoms = [
        comp_silk_body[cid]
        for cid in doc.components
        if cid in comp_silk_body and roles_m.get(cid) in ("ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp")
    ]
    connectors, sig_conn_by_net, ic_signal_pads = _build_connector_catalog(doc, roles_m, comp_silk_body)

    # Collect all Layer 3/4 free STRING records
    str_items: list[dict[str, Any]] = []
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype != "STRING" or not isinstance(rec.data, dict):
            continue
        lid = int(rec.data.get("layerId", 0) or 0)
        if lid not in (3, 4):
            continue
        txt = str(rec.data.get("text") or "").strip()
        if not txt:
            continue
        poly = _free_string_polygon(rec.data)
        if poly is None or poly.is_empty:
            continue
        xv = float(rec.data.get("x") if rec.data.get("x") is not None else (rec.data.get("positionX") or 0.0))
        yv = float(rec.data.get("y") if rec.data.get("y") is not None else (rec.data.get("positionY") or 0.0))
        ang_raw = rec.data.get("angle") if rec.data.get("angle") is not None else (rec.data.get("rotation") or 0.0)
        cur_ang = float(ang_raw)
        u_txt = re.sub(r"\s+", "", txt.upper())
        kind, owner_conn, matched_nets = _match_string_owner_connector(txt, poly.centroid, connectors, sig_conn_by_net)
        str_items.append(
            {
                "rid": rid,
                "rec": rec,
                "side": lid,
                "txt": txt,
                "u_txt": u_txt,
                "poly": poly,
                "xv": xv,
                "yv": yv,
                "cur_ang": cur_ang,
                "kind": kind,
                "owner_conn": owner_conn,
                "matched_nets": matched_nets,
            }
        )

    relocated_strs: list[dict[str, Any]] = []
    fixed_str_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    seen_str_by_side: dict[int, list[tuple[str, str | None, Polygon]]] = {3: [], 4: []}
    moving_items: list[dict[str, Any]] = []

    # Pass 1: deduplicate stacked identical strings, lock clean strings, queue offending strings
    for item in str_items:
        rid, rec, side = item["rid"], item["rec"], item["side"]
        txt, u_txt, cur_poly = item["txt"], item["u_txt"], item["poly"]
        owner_conn = item["owner_conn"]
        owner_cid = owner_conn["cid"] if owner_conn is not None else None

        is_multipin_conn = owner_conn is not None and (
            len(owner_conn["all_pad_pts"]) > 2 or len(owner_conn["gnd_pads"]) > 1
        )
        is_dup = any(
            su == u_txt
            and (
                (
                    owner_cid is not None
                    and prev_ocid == owner_cid
                    and u_txt not in _SIGN_TEXT_TOKENS
                    and (not is_multipin_conn or prev_p.centroid.distance(cur_poly.centroid) <= 80.0)
                )
                or (owner_cid is None and prev_ocid is None and prev_p.centroid.distance(cur_poly.centroid) <= 120.0)
                or cur_poly.intersects(prev_p)
            )
            for su, prev_ocid, prev_p in seen_str_by_side[side]
        )
        if is_dup:
            patcher._pending_lines.append(patcher._format_record("STRING", rid, patcher._alloc_ticket(), None))
            doc.compacted_records.pop(("STRING", rid), None)
            relocated_strs.append({"string_id": rid, "text": txt, "deduplicated": True})
            continue
        seen_str_by_side[side].append((u_txt, owner_cid, cur_poly))

        pad_chk_u = pad_buf_by_side.get(side, pad_5_by_side[side])
        trace_u = (trace_u_by_side or {}).get(side, Polygon())
        body_obs_u = silk_body_obs_by_side[side]
        occ_cur_list = list(placed_label_polys.get(side, [])) + list(fixed_str_polys[side])
        occ_cur_u = unary_union([g.buffer(max(4.0, eff_label_gap * 0.55)) for g in occ_cur_list]) if occ_cur_list else Polygon()

        ang_mod = item["cur_ang"] % 360.0
        bad_angle = min(ang_mod, 360.0 - ang_mod) > 1.0 and abs(ang_mod - 90.0) > 1.0

        sem_misplaced = False
        if owner_conn is not None:
            tc = cur_poly.centroid
            owner_pad_pts = (
                [(px, py) for n, px, py in owner_conn["sig_pads"] if not item["matched_nets"] or n in item["matched_nets"]]
                or owner_conn["all_pad_pts"]
            )
            d_owner_pad = min(math.hypot(tc.x - px, tc.y - py) for px, py in owner_pad_pts)
            d_owner_body = float(cur_poly.distance(owner_conn["body_poly"]))
            if d_owner_pad > 220.0 and (item["kind"] == "signal_port" or d_owner_body > 160.0):
                sem_misplaced = True
            if item["kind"] == "signal_port" and not sem_misplaced:
                for oc in connectors:
                    if oc["cid"] == owner_cid or not oc["sig_pads"] or (item["matched_nets"] and (oc["all_nets"] & item["matched_nets"])):
                        continue
                    d_oc_pad = min(math.hypot(tc.x - px, tc.y - py) for _, px, py in oc["sig_pads"])
                    if d_oc_pad < d_owner_pad or (float(cur_poly.distance(oc["body_poly"])) + 10.0 < d_owner_body):
                        sem_misplaced = True
                        break
                if not sem_misplaced:
                    for ic_net, icx, icy in ic_signal_pads:
                        if ic_net not in item["matched_nets"]:
                            d_ic_p = math.hypot(tc.x - icx, tc.y - icy)
                            if d_ic_p < 105.0 and d_ic_p < d_owner_pad:
                                sem_misplaced = True
                                break

        hard_needs_move = (
            (not pad_chk_u.is_empty and cur_poly.intersects(pad_chk_u))
            or (not via_u.is_empty and cur_poly.intersects(via_u))
            or (not body_obs_u.is_empty and cur_poly.intersects(body_obs_u))
            or (safe_board is not None and not safe_board.contains(cur_poly))
            or (bpoly is not None and not bpoly.contains(cur_poly))
            or (not occ_cur_u.is_empty and cur_poly.intersects(occ_cur_u))
            or bad_angle
            or sem_misplaced
        )
        soft_trace_move = (not hard_needs_move) and (not trace_u.is_empty and cur_poly.intersects(trace_u))

        if not hard_needs_move and not soft_trace_move:
            data = dict(rec.data)
            cur_fs = max(15.0, float(data.get("fontSize") or 45.0))
            cur_sw = float(data.get("strokeWidth") or 6.0)
            clamped_sw = _clamp_string_stroke_width(cur_fs, cur_sw)
            if abs(clamped_sw - cur_sw) > 0.05:
                data["strokeWidth"] = clamped_sw
                patcher._pending_lines.append(patcher._format_record("STRING", rid, patcher._alloc_ticket(), data))
                rec.data = data
                new_p = _free_string_polygon(data) or cur_poly
                fixed_str_polys[side].append(new_p)
                placed_label_polys[side].append(new_p)
                relocated_strs.append({"string_id": rid, "text": txt, "from": [item["xv"], item["yv"]], "to": [item["xv"], item["yv"]], "fontSize": cur_fs, "strokeWidth": clamped_sw})
            else:
                fixed_str_polys[side].append(cur_poly)
                placed_label_polys[side].append(cur_poly)
            continue

        item["hard_needs_move"] = hard_needs_move
        item["soft_trace_move"] = soft_trace_move
        moving_items.append(item)

    # Order moving strings: signal port labels first, then polarity labels, then generic
    kind_rank = {"signal_port": 0, "polarity": 1, "generic": 2}
    moving_items.sort(key=lambda it: (kind_rank.get(it["kind"], 2), len(it["txt"]), it["rid"]))

    # Pass 2: relocate every offending free STRING to an upright collision-free spot near its true owner
    for item in moving_items:
        rid, rec, side = item["rid"], item["rec"], item["side"]
        txt, cur_poly = item["txt"], item["poly"]
        xv, yv = item["xv"], item["yv"]
        owner_conn = item["owner_conn"]
        matched_nets = item["matched_nets"]
        is_sig_port = item["kind"] == "signal_port"
        data = dict(rec.data)

        pad_u_buf = pad_buf_by_side.get(side, Polygon())
        pad_5_u = pad_5_by_side[side]
        trace_u = (trace_u_by_side or {}).get(side, Polygon())
        body_obs_u = silk_body_obs_by_side[side]
        body_raw_u = silk_body_raw_by_side[side]

        all_occ = list(placed_label_polys.get(side, []))
        occ_std_u = unary_union([g.buffer(max(4.5, eff_label_gap * 0.6)) for g in all_occ]) if all_occ else Polygon()
        occ_tight_u = unary_union([g.buffer(3.0) for g in all_occ]) if all_occ else Polygon()
        occ_raw_u = unary_union(all_occ) if all_occ else Polygon()

        orig_fs = max(20.0, float(data.get("fontSize") or 45.0))
        orig_sw = float(data.get("strokeWidth") or 6.0)
        fs_tries = list(dict.fromkeys([orig_fs] + ([min(orig_fs, 36.0)] if orig_fs > 36.0 else []) + [32.0, 28.0, 26.0, 24.0]))

        other_all_conns = [
            oc for oc in connectors if owner_conn is not None and oc["cid"] != owner_conn["cid"]
        ]
        other_sig_conns = [
            oc for oc in other_all_conns
            if oc["sig_pads"] and not (matched_nets and (oc["all_nets"] & matched_nets))
        ]
        wrong_ic_pts = [
            Point(icx, icy) for ic_net, icx, icy in ic_signal_pads
            if is_sig_port and ic_net not in matched_nets
        ]

        if owner_conn is not None:
            owner_pad_pts = (
                [(px, py) for n, px, py in owner_conn["sig_pads"] if not matched_nets or n in matched_nets]
                or owner_conn["all_pad_pts"]
            )
            owner_body = owner_conn["body_poly"]
            ob = owner_body.bounds
            ocx, ocy = 0.5 * (ob[0] + ob[2]), 0.5 * (ob[1] + ob[3])
            ax = sum(p[0] for p in owner_pad_pts) / len(owner_pad_pts)
            ay = sum(p[1] for p in owner_pad_pts) / len(owner_pad_pts)
        else:
            owner_pad_pts = []
            owner_body = None
            ob = (xv - 10.0, yv - 10.0, xv + 10.0, yv + 10.0)
            ocx, ocy = xv, yv
            anchor_pt = Point(xv, yv)
            if safe_board is not None and not safe_board.contains(anchor_pt):
                _, np_in = nearest_points(anchor_pt, safe_board)
                ax, ay = float(np_in.x), float(np_in.y)
            else:
                ax, ay = xv, yv

        def _gen_cands(tw: float, th: float, ang_deg: float) -> list[tuple[float, float]]:
            bw_t, bh_t = (th, tw) if abs(ang_deg - 90.0) < 0.5 else (tw, th)
            x_off = th if abs(ang_deg - 90.0) < 0.5 else 0.0
            pts: list[tuple[float, float]] = []
            if owner_body is not None:
                for gap in (6.0, 14.0, 24.0, 38.0, 56.0, 80.0, 112.0):
                    for lat in (0.0, -28.0, 28.0, -56.0, 56.0, -92.0, 92.0):
                        pts.append((round(ocx - 0.5 * bw_t + lat + x_off, 1), round(ob[3] + gap, 1)))
                        pts.append((round(ocx - 0.5 * bw_t + lat + x_off, 1), round(ob[1] - gap - bh_t, 1)))
                        pts.append((round(ob[0] - gap - bw_t + x_off, 1), round(ocy - 0.5 * bh_t + lat, 1)))
                        pts.append((round(ob[2] + gap + x_off, 1), round(ocy - 0.5 * bh_t + lat, 1)))
                    pts.extend([
                        (round(ob[0] + x_off, 1), round(ob[3] + gap, 1)),
                        (round(ob[2] - bw_t + x_off, 1), round(ob[3] + gap, 1)),
                        (round(ob[0] + x_off, 1), round(ob[1] - gap - bh_t, 1)),
                        (round(ob[2] - bw_t + x_off, 1), round(ob[1] - gap - bh_t, 1)),
                    ])
                for rad in (28.0, 52.0, 82.0, 118.0, 156.0, 195.0):
                    for deg in range(0, 360, 30):
                        cx_c, cy_c = ax + rad * math.cos(math.radians(deg)), ay + rad * math.sin(math.radians(deg))
                        pts.append((round(cx_c - 0.5 * bw_t + x_off, 1), round(cy_c - 0.5 * bh_t, 1)))
            else:
                pts.append((round(ax - 0.5 * bw_t + x_off, 1), round(ay - 0.5 * bh_t, 1)))
                for rad in (16.0, 36.0, 62.0, 96.0, 136.0, 184.0, 240.0, 310.0, 370.0):
                    for deg in range(0, 360, 30):
                        cx_c, cy_c = ax + rad * math.cos(math.radians(deg)), ay + rad * math.sin(math.radians(deg))
                        pts.append((round(cx_c - 0.5 * bw_t + x_off, 1), round(cy_c - 0.5 * bh_t, 1)))
            return list(dict.fromkeys(pts))

        if item["soft_trace_move"]:
            tiers = [((0.0,), pad_u_buf, body_obs_u, occ_std_u, True, safe_board, 220.0)]
        else:
            relaxed_board = bpoly.buffer(-5.0) if (bpoly is not None and not bpoly.is_empty) else safe_board
            if relaxed_board is not None and relaxed_board.is_empty:
                relaxed_board = bpoly
            tiers = [
                ((0.0,), pad_u_buf, body_obs_u, occ_std_u, True, safe_board, 220.0),
                ((0.0,), pad_u_buf, body_obs_u, occ_tight_u, False, safe_board, 220.0),
                ((90.0,), pad_u_buf, body_obs_u, occ_tight_u, False, safe_board, 220.0),
                ((0.0, 90.0), pad_5_u, body_raw_u, occ_raw_u, False, relaxed_board, 260.0),
            ]

        prep_via = prep(via_u) if not via_u.is_empty else None
        prep_trc = prep(trace_u) if not trace_u.is_empty else None
        chosen_str: tuple[float, float, float, float, float, Polygon] | None = None
        for tier_idx, (ang_list, p_obs, b_obs, o_obs, no_trc_hard, bd_lim, max_odist) in enumerate(tiers):
            prep_bd = prep(bd_lim) if bd_lim is not None else None
            prep_p = prep(p_obs) if not p_obs.is_empty else None
            prep_b = prep(b_obs) if not b_obs.is_empty else None
            prep_o = prep(o_obs) if not o_obs.is_empty else None
            best_score: tuple[float, ...] | None = None
            for fs_try in fs_tries:
                sw_try = _clamp_string_stroke_width(fs_try, orig_sw)
                ref_p = _free_string_polygon(dict(data, x=0.0, y=0.0, angle=0.0, origin="LEFT_BOTTOM", fontSize=fs_try, strokeWidth=sw_try))
                if ref_p is None or ref_p.is_empty:
                    continue
                tw, th = ref_p.bounds[2] - ref_p.bounds[0], ref_p.bounds[3] - ref_p.bounds[1]
                for ang_try in ang_list:
                    ref_pa = _free_string_polygon(dict(data, x=0.0, y=0.0, angle=ang_try, origin="LEFT_BOTTOM", fontSize=fs_try, strokeWidth=sw_try))
                    if ref_pa is None or ref_pa.is_empty:
                        continue
                    rx0, ry0, rx1, ry1 = ref_pa.bounds
                    for cx, cy in _gen_cands(tw, th, ang_try):
                        p_cand = shapely_box(cx + rx0, cy + ry0, cx + rx1, cy + ry1)
                        if prep_bd is not None and not prep_bd.contains(p_cand):
                            continue
                        if prep_p is not None and prep_p.intersects(p_cand):
                            continue
                        if prep_via is not None and prep_via.intersects(p_cand):
                            continue
                        if prep_b is not None and prep_b.intersects(p_cand):
                            continue
                        if prep_o is not None and prep_o.intersects(p_cand):
                            continue
                        trc_a = float(p_cand.intersection(trace_u).area) if (prep_trc is not None and prep_trc.intersects(p_cand)) else 0.0
                        if no_trc_hard and trc_a > 0.01:
                            continue

                        cc = p_cand.centroid
                        if owner_conn is not None and owner_body is not None:
                            d_own_pad = min(math.hypot(cc.x - px, cc.y - py) for px, py in owner_pad_pts)
                            d_own_body = float(p_cand.distance(owner_body))
                            if d_own_pad > max_odist and d_own_body > max_odist * 0.75:
                                continue
                            if is_sig_port:
                                if d_own_pad > max_odist:
                                    continue
                                wrong_c_hit, min_d_other_c = False, 300.0
                                for oc in other_sig_conns:
                                    d_oc_p = min(math.hypot(cc.x - px, cc.y - py) for _, px, py in oc["sig_pads"])
                                    min_d_other_c = min(min_d_other_c, d_oc_p)
                                    if d_oc_p <= d_own_pad + 15.0 or float(p_cand.distance(oc["body_poly"])) <= d_own_body + 8.0:
                                        wrong_c_hit = True
                                        break
                                if wrong_c_hit:
                                    continue
                                min_d_wic = min((float(p_cand.distance(wp)) for wp in wrong_ic_pts), default=220.0)
                                if tier_idx <= 2 and min_d_wic < 60.0:
                                    continue
                            else:
                                min_d_other_c = min(
                                    (min(math.hypot(cc.x - px, cc.y - py) for px, py in oc["all_pad_pts"]) for oc in other_all_conns),
                                    default=250.0,
                                )
                                min_d_wic = 220.0
                            min_d_other_b = min((float(p_cand.distance(oc["body_poly"])) for oc in other_all_conns), default=250.0)
                            other_amb_pen = max(0.0, d_own_pad - min_d_other_c + 10.0) * 2.5 + max(0.0, d_own_body - min_d_other_b + 6.0) * 3.0
                            d_ic = min((float(p_cand.distance(ig)) for ig in active_ic_geoms), default=200.0)
                            score_val = (
                                1 if abs(ang_try) > 0.5 else 0,
                                round(d_own_body * 1.6 + d_own_pad * 0.45 + other_amb_pen + max(0.0, orig_fs - fs_try) * 0.9 + trc_a * 1.5 - 0.75 * min(d_ic, 200.0) - 0.35 * min(min_d_wic, 180.0) - 0.25 * min(min_d_other_c, 260.0), 2),
                            )
                        else:
                            score_val = (
                                1 if abs(ang_try) > 0.5 else 0,
                                round(math.hypot(cc.x - ax, cc.y - ay) + max(0.0, orig_fs - fs_try) * 0.9 + trc_a * 1.5, 2),
                            )
                        if best_score is None or score_val < best_score:
                            best_score = score_val
                            chosen_str = (cx, cy, ang_try, fs_try, sw_try, p_cand)
                if chosen_str is not None and fs_try >= min(orig_fs, 32.0):
                    break
            if chosen_str is not None:
                break

        if chosen_str is not None:
            nx, ny, nang, nfs, nsw, npoly = chosen_str
            new_data = dict(data)
            new_data["x"] = nx
            new_data["y"] = ny
            new_data["angle"] = nang
            new_data["origin"] = "LEFT_BOTTOM"
            new_data["fontSize"] = nfs
            new_data["strokeWidth"] = nsw
            if "positionX" in new_data:
                new_data["positionX"] = nx
            if "positionY" in new_data:
                new_data["positionY"] = ny
            if "rotation" in new_data:
                new_data["rotation"] = nang
            patcher._pending_lines.append(
                patcher._format_record("STRING", rid, patcher._alloc_ticket(), new_data)
            )
            rec.data = new_data
            placed_label_polys[side].append(npoly)
            fixed_str_polys[side].append(npoly)
            relocated_strs.append(
                {
                    "string_id": rid,
                    "text": txt,
                    "from": [xv, yv],
                    "to": [nx, ny],
                    "angle": nang,
                    "fontSize": nfs,
                    "strokeWidth": nsw,
                    "owner_connector": owner_conn["des"] if owner_conn is not None else None,
                }
            )
        else:
            clamped_sw = _clamp_string_stroke_width(orig_fs, orig_sw)
            if abs(clamped_sw - orig_sw) > 0.05:
                new_data = dict(data, strokeWidth=clamped_sw)
                patcher._pending_lines.append(patcher._format_record("STRING", rid, patcher._alloc_ticket(), new_data))
                rec.data = new_data
                cur_poly = _free_string_polygon(new_data) or cur_poly
                relocated_strs.append({"string_id": rid, "text": txt, "from": [xv, yv], "to": [xv, yv], "fontSize": orig_fs, "strokeWidth": clamped_sw})
            placed_label_polys[side].append(cur_poly)
            fixed_str_polys[side].append(cur_poly)

    return relocated_strs
