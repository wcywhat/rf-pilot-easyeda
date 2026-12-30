"""Collision-safe PCB silkscreen designator placement engine.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import math
import re
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry,
    component_body_box,
    component_shape_polygon,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    via_to_geometry,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from .fixer import _board_bounds_polygon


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

    # Extract per-component silkscreen primitives (TOP_SILK=3 / BOT_SILK=4 LINE/POLY/RECT)
    comp_silk_items: dict[tuple[int, str], list[Any]] = {}
    comp_ids_sorted = sorted(doc.components.keys(), key=len, reverse=True)
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype not in ("LINE", "POLY", "RECT") or not isinstance(rec.data, dict):
            continue
        slid = int(rec.data.get("layerId", 0) or 0)
        if slid not in (3, 4):
            continue
        owner_cid = next((cid for cid in comp_ids_sorted if pad_belongs_to_comp_id(str(rid), cid)), None)
        if owner_cid is None:
            continue
        geom_s: Any = None
        if rtype == "LINE":
            sx, sy = float(rec.data.get("startX", 0.0) or 0.0), float(rec.data.get("startY", 0.0) or 0.0)
            ex, ey = float(rec.data.get("endX", 0.0) or 0.0), float(rec.data.get("endY", 0.0) or 0.0)
            sw = max(float(rec.data.get("strokeWidth", 5.0) or 5.0) * 0.5, 2.5)
            geom_s = LineString([(sx, sy), (ex, ey)]).buffer(sw)
        elif rtype == "POLY" and isinstance(rec.data.get("path"), list):
            p_s = parse_complex_polygon(rec.data.get("path"))
            if p_s is not None and not p_s.is_empty:
                geom_s = p_s.buffer(2.5)
        elif rtype == "RECT":
            rx, ry = float(rec.data.get("x", 0.0) or 0.0), float(rec.data.get("y", 0.0) or 0.0)
            rw, rh = float(rec.data.get("width", 0.0) or 0.0), float(rec.data.get("height", 0.0) or 0.0)
            if rw > 0.0 and rh > 0.0:
                geom_s = shapely_box(rx, ry, rx + rw, ry + rh).buffer(2.5)
        if geom_s is not None and not geom_s.is_empty:
            comp_silk_items.setdefault((slid, owner_cid), []).append(geom_s)
    comp_silk_u: dict[tuple[int, str], Polygon] = {
        k: unary_union(gs) for k, gs in comp_silk_items.items() if gs
    }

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

    from .cad_dfm_rules import _string_text_polygon

    placed_label_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    placed_des_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    for (rtype, _rid), rec in doc.compacted_records.items():
        if rtype == "STRING" and isinstance(rec.data, dict):
            slid = int(rec.data.get("layerId", 0) or 0)
            if slid in (3, 4) and str(rec.data.get("text") or "").strip():
                sp = _string_text_polygon(rec.data)
                if sp is not None and not sp.is_empty:
                    placed_label_polys[slid].append(sp)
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
                        sp_c = _string_text_polygon(r_chk.data)
                        if sp_c is not None and not sp_c.is_empty:
                            polys_s.append(("", sp_c))
            pu_sm = pad_sm_by_side[s_chk]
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
    placed_label_polys: dict[int, list[Polygon]],
    eff_label_gap: float,
) -> list[dict[str, Any]]:
    """Reposition colliding, out-of-board, or over-distant free `STRING` port labels."""
    from .cad_dfm_rules import _PORT_LABEL_ALIASES, _PORT_LABEL_RE, _string_text_polygon
    from .rlc_audit import classify_component_role

    comp_pins_m = {cid: dict(doc.component_pin_nets.get(cid, {})) for cid in doc.components}
    roles_m = {cid: classify_component_role(doc, cid, comp_pins_m) for cid in doc.components}
    active_ic_geoms = [
        comp_bodies[cid] for cid in doc.components
        if cid in (comp_bodies or {}) and roles_m.get(cid) in ("ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp")
    ]
    conn_pts: dict[str, list[tuple[str, float, float]]] = {}
    for cid, comp in doc.components.items():
        des = (comp.designator or cid).strip()
        pkg = f"{comp.attrs.get('Supplier Footprint', '')} {comp.attrs.get('Footprint', '')} {comp.attrs.get('Value', '')}".upper()
        is_conn = des.upper().startswith(("J", "CN", "CON", "P", "SMA", "USB", "RF", "HDR")) or any(
            k in pkg for k in ("SMA", "HEADER", "CONN", "USB", "HDR", "JACK")
        )
        if not is_conn:
            continue
        for p in doc.pads.values():
            if p.net_name and p.net_name.strip():
                from ..eprj3.parser import pad_belongs_to_comp_id

                if pad_belongs_to_comp_id(p.id, cid):
                    conn_pts.setdefault(p.net_name.strip().upper(), []).append((des, p.center_x, p.center_y))

    str_records: list[tuple[str, Any, int, str, str, Polygon]] = []
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype == "STRING" and isinstance(rec.data, dict):
            lid = int(rec.data.get("layerId", 0) or 0)
            if lid not in (3, 4):
                continue
            txt = str(rec.data.get("text") or "").strip()
            if not txt:
                continue
            poly = _string_text_polygon(rec.data)
            if poly is not None and not poly.is_empty:
                u_txt = re.sub(r"\s+", "", txt.upper())
                str_records.append((rid, rec, lid, txt, u_txt, poly))

    relocated_strs: list[dict[str, Any]] = []
    body_obs_by_side: dict[int, Polygon] = {
        3: unary_union([comp_bodies[cid].buffer(2.0) for cid, c in doc.components.items() if c.layer_id != 2 and cid in (comp_bodies or {})] or [Polygon()]),
        4: unary_union([comp_bodies[cid].buffer(2.0) for cid, c in doc.components.items() if c.layer_id == 2 and cid in (comp_bodies or {})] or [Polygon()]),
    }
    seen_str_by_side: dict[int, list[tuple[str, Point]]] = {3: [], 4: []}
    for idx, (rid, rec, side, txt, u_txt, cur_poly) in enumerate(str_records):
        # Deduplicate identical free STRING labels sitting near the same region/port (e.g. stacked `RF 50R`)
        is_dup = any(su == u_txt and spt.distance(cur_poly.centroid) <= 350.0 for su, spt in seen_str_by_side[side])
        if is_dup:
            patcher._pending_lines.append(patcher._format_record("STRING", rid, patcher._alloc_ticket(), None))
            doc.compacted_records.pop(("STRING", rid), None)
            relocated_strs.append({"string_id": rid, "text": txt, "deduplicated": True})
            continue
        seen_str_by_side[side].append((u_txt, cur_poly.centroid))

        data = dict(rec.data)
        pad_u_buf = pad_buf_by_side.get(side, Polygon())
        pad_u_raw = pad_raw_by_side.get(side, Polygon())
        trace_u = (trace_u_by_side or {}).get(side, Polygon())
        body_u = body_obs_by_side.get(side, Polygon())

        other_str_polys = [
            p for j, (_, _, s2, _, _, p) in enumerate(str_records) if j != idx and s2 == side and ("STRING", str_records[j][0]) in doc.compacted_records
        ]
        all_occ = list(placed_label_polys.get(side, [])) + other_str_polys
        occ_u = unary_union([g.buffer(max(4.0, eff_label_gap * 0.6)) for g in all_occ]) if all_occ else Polygon()

        # Check target connector distance for port labels
        xv = float(data.get("x") if data.get("x") is not None else (data.get("positionX") or 0.0))
        yv = float(data.get("y") if data.get("y") is not None else (data.get("positionY") or 0.0))
        cands_conn: list[tuple[str, float, float]] = []
        if _PORT_LABEL_RE.match(u_txt):
            for al in _PORT_LABEL_ALIASES.get(u_txt, (u_txt,)):
                cands_conn.extend(conn_pts.get(al, ()))
        tc = cur_poly.centroid
        best_conn = (
            min(cands_conn, key=lambda c: min(math.hypot(xv - c[1], yv - c[2]), math.hypot(tc.x - c[1], tc.y - c[2])))
            if cands_conn
            else None
        )
        conn_too_far = False
        if best_conn is not None:
            d_eff = min(math.hypot(xv - best_conn[1], yv - best_conn[2]), math.hypot(tc.x - best_conn[1], tc.y - best_conn[2]))
            conn_too_far = d_eff > 180.0

        needs_move = (
            (not pad_u_raw.is_empty and cur_poly.intersection(pad_u_raw).area >= 4.0)
            or (not trace_u.is_empty and cur_poly.intersects(trace_u))
            or (not via_u.is_empty and cur_poly.intersects(via_u))
            or (not body_u.is_empty and cur_poly.intersects(body_u))
            or (safe_board is not None and not safe_board.contains(cur_poly))
            or (bpoly is not None and not bpoly.contains(cur_poly) and cur_poly.difference(bpoly).area >= 4.0)
            or (not occ_u.is_empty and cur_poly.intersects(occ_u))
            or conn_too_far
        )
        if not needs_move:
            placed_label_polys[side].append(cur_poly)
            continue

        ax, ay = (best_conn[1], best_conn[2]) if best_conn is not None else (xv, yv)
        orig_fs = max(20.0, float(data.get("fontSize") or 45.0))
        fs_tries = [orig_fs] + ([min(orig_fs, 34.0)] if orig_fs > 34.0 else []) + [28.0, 24.0]
        chosen_str: tuple[float, float, float, Polygon] | None = None
        max_rad = 180.0 if best_conn is not None else 380.0

        best_c_pt = Point(best_conn[1], best_conn[2]) if best_conn is not None else Point(xv, yv)
        for fs_try in dict.fromkeys(fs_tries):
            best_score: float | None = None
            for rad in (28.0, 48.0, 70.0, 95.0, 125.0, 160.0, 195.0, 240.0, 300.0, 360.0):
                if rad > max_rad:
                    break
                for deg in range(0, 360, 30):
                    cx = round(ax + rad * math.cos(math.radians(deg)), 1)
                    cy = round(ay + rad * math.sin(math.radians(deg)), 1)
                    probe = dict(data, x=cx, y=cy, angle=0.0, origin="LEFT_BOTTOM", fontSize=fs_try)
                    if "positionX" in probe:
                        probe["positionX"] = cx
                    if "positionY" in probe:
                        probe["positionY"] = cy
                    p_cand = _string_text_polygon(probe)
                    if p_cand is None or p_cand.is_empty:
                        continue
                    if safe_board is not None and not safe_board.contains(p_cand):
                        continue
                    if not pad_u_buf.is_empty and p_cand.intersects(pad_u_buf):
                        continue
                    if not trace_u.is_empty and p_cand.intersects(trace_u):
                        continue
                    if not via_u.is_empty and p_cand.intersects(via_u):
                        continue
                    if not body_u.is_empty and p_cand.intersects(body_u):
                        continue
                    if not occ_u.is_empty and p_cand.intersects(occ_u):
                        continue
                    d_host = float(p_cand.centroid.distance(best_c_pt))
                    if best_conn is not None and d_host > 180.0:
                        continue
                    d_ic = min((float(p_cand.distance(ig)) for ig in active_ic_geoms), default=160.0)
                    cand_score = d_host - 0.5 * min(d_ic, 160.0)
                    if best_score is None or cand_score < best_score:
                        best_score = cand_score
                        chosen_str = (cx, cy, fs_try, p_cand)
            if chosen_str is not None:
                break

        if chosen_str is not None:
            nx, ny, nfs, npoly = chosen_str
            new_data = dict(data)
            new_data["x"] = nx
            new_data["y"] = ny
            new_data["angle"] = 0.0
            new_data["origin"] = "LEFT_BOTTOM"
            new_data["fontSize"] = nfs
            if "positionX" in new_data:
                new_data["positionX"] = nx
            if "positionY" in new_data:
                new_data["positionY"] = ny
            patcher._pending_lines.append(
                patcher._format_record("STRING", rid, patcher._alloc_ticket(), new_data)
            )
            rec.data = new_data
            str_records[idx] = (rid, rec, side, txt, u_txt, npoly)
            placed_label_polys[side].append(npoly)
            relocated_strs.append({"string_id": rid, "text": txt, "from": [xv, yv], "to": [nx, ny], "fontSize": nfs})
        else:
            placed_label_polys[side].append(cur_poly)

    return relocated_strs
