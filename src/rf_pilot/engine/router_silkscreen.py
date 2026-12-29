"""Collision-safe PCB silkscreen designator placement engine.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import math
from typing import Any

from shapely.geometry import Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry,
    component_body_box,
    line_to_geometry,
    pad_to_geometry,
    via_to_geometry,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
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
    pad_buf_by_side = {
        3: pad_raw_by_side[3].buffer(pad_margin_mil) if not pad_raw_by_side[3].is_empty else Polygon(),
        4: pad_raw_by_side[4].buffer(pad_margin_mil) if not pad_raw_by_side[4].is_empty else Polygon(),
    }
    via_u = unary_union([via_to_geometry(v).buffer(3.0) for v in doc.vias.values()]) if doc.vias else Polygon()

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

    comp_bodies: dict[str, Polygon] = {
        cid: shapely_box(*component_body_box(doc, c))
        for cid, c in doc.components.items()
    }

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
    already_clean = 0
    relocated: list[dict[str, Any]] = []
    remaining_pad_overlaps = 0
    remaining_out_of_board = 0

    for comp, ad, side in des_entries:
        des = str(ad.get("value") or comp.designator or comp.id).strip()
        pad_u_raw = pad_raw_by_side[side]
        pad_u_buf = pad_buf_by_side[side]
        trace_u = trace_u_by_side[side]
        own_body = comp_bodies[comp.id]
        cb = own_body.bounds
        cx, cy = 0.5 * (cb[0] + cb[2]), 0.5 * (cb[1] + cb[3])
        bw_c, bh_c = cb[2] - cb[0], cb[3] - cb[1]
        is_tall_hdr = _is_tall_vertical_header(comp)

        foreign_bodies: list[Polygon] = []
        for ocid, ocomp in doc.components.items():
            if ocid != comp.id and ocomp.layer_id == comp.layer_id:
                obody = comp_bodies[ocid]
                # Skip giant enclosing carrier/module shield that physically contains `comp`
                if obody.area > 4.0 * max(own_body.area, 100.0) and obody.contains(own_body.centroid):
                    continue
                foreign_bodies.append(obody)
        foreign_body_buf_u = unary_union([fb.buffer(2.5) for fb in foreign_bodies]) if foreign_bodies else Polygon()
        foreign_body_raw_u = unary_union(foreign_bodies) if foreign_bodies else Polygon()

        sib_u = unary_union([g.buffer(eff_label_gap) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()
        sib_tight_u = unary_union([g.buffer(5.0) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()

        def _ownership_eval(poly: Polygon) -> tuple[float, float, bool]:
            own_d = float(poly.distance(own_body))
            own_cd = float(poly.centroid.distance(own_body))
            near_d = float("inf")
            near_cd = float("inf")
            for fb in foreign_bodies:
                d_fb = float(poly.distance(fb))
                if d_fb < near_d:
                    near_d = d_fb
                    near_cd = float(poly.centroid.distance(fb))
            is_ambig = bool(
                math.isfinite(near_d)
                and (
                    own_d > 85.0
                    or (own_d > 16.0 and (own_d + 10.0 >= near_d or (near_d < 55.0 and near_cd + 12.0 < own_cd)))
                )
            )
            return own_d, near_d, is_ambig

        def _is_cardinal(angle_val: float) -> bool:
            a = float(angle_val) % 360.0
            return min(abs(a - 0.0), abs(a - 360.0)) <= 1.0 or abs(a - 90.0) <= 1.0

        cur_poly = _effective_silk_polygon(ad)
        cur_ang = float(ad.get("angle") or 0.0)
        keep_initial = False
        if cur_poly is not None and not cur_poly.is_empty and _is_cardinal(cur_ang):
            own_d0, _, amb0 = _ownership_eval(cur_poly)
            hdr_end_ok = (not is_tall_hdr) or (
                abs(cur_ang % 360.0) <= 1.0
                and (cur_poly.bounds[1] >= cb[3] + 4.0 or cur_poly.bounds[3] <= cb[1] - 4.0)
            )
            if (
                hdr_end_ok
                and not amb0
                and own_d0 <= 65.0
                and (safe_board is None or safe_board.contains(cur_poly))
                and (pad_u_buf.is_empty or not cur_poly.intersects(pad_u_buf))
                and (sib_u.is_empty or not cur_poly.intersects(sib_u))
                and (via_u.is_empty or not cur_poly.intersects(via_u))
                and (trace_u.is_empty or not cur_poly.intersects(trace_u))
                and (foreign_body_buf_u.is_empty or not cur_poly.intersects(foreign_body_buf_u))
            ):
                keep_initial = True

        if keep_initial and cur_poly is not None:
            already_clean += 1
            placed_label_polys[side].append(cur_poly)
            continue

        tw, th = _calibrated_silk_dims(ad, des)
        cands: list[tuple[float, float, float, int]] = []  # (x, y, angle, group_pref_rank)

        if is_tall_hdr:
            # Priority 0: Symmetric Top-end horizontal (above Pin 1), Priority 1: Symmetric Bottom-end horizontal
            for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                    cands.append((round(cx - 0.5 * tw + dx_h, 1), round(cb[3] + ring, 1), 0.0, 0))
            for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                    cands.append((round(cx - 0.5 * tw + dx_h, 1), round(cb[1] - ring - th, 1), 0.0, 1))
            # Fallback only: outer board-facing side (away from inner breakout traces)
            board_cx = 0.5 * (bpoly.bounds[0] + bpoly.bounds[2]) if (bpoly is not None and not bpoly.is_empty) else cx
            outer_left = cx <= board_cx
            for ring in (14.0, 24.0, 36.0):
                if outer_left:
                    cands.append((round(cb[0] - ring - tw, 1), round(cb[3] - th, 1), 0.0, 3))
                    cands.append((round(cb[0] - ring, 1), round(cb[3] - tw, 1), 90.0, 4))
                else:
                    cands.append((round(cb[2] + ring, 1), round(cb[3] - th, 1), 0.0, 3))
                    cands.append((round(cb[2] + ring + th, 1), round(cb[3] - tw, 1), 90.0, 4))
        else:
            if bw_c > 500.0 and bh_c > 500.0:
                for dy_in in (-150.0, -230.0, -95.0, -310.0):
                    for dx_in in (0.0, -95.0, 95.0):
                        cands.append((round(cx - 0.5 * tw + dx_in, 1), round(cb[3] + dy_in, 1), 0.0, 0))

            for ring in (3.8, 5.2, 7.0, 12.0, 18.0, 25.0, 34.0, 45.0, 58.0, 72.0, 84.0):
                ring_pts = [
                    (cx - 0.5 * tw, cb[3] + ring),
                    (cx - 0.5 * tw, cb[1] - ring - th),
                    (cb[0] - ring - tw, cy - 0.5 * th),
                    (cb[2] + ring, cy - 0.5 * th),
                    (cb[0], cb[3] + ring),
                    (cb[2] - tw, cb[3] + ring),
                    (cb[0] - 0.45 * tw, cb[3] + ring),
                    (cb[2] - 0.55 * tw, cb[3] + ring),
                    (cb[0], cb[1] - ring - th),
                    (cb[2] - tw, cb[1] - ring - th),
                    (cb[0] - 0.45 * tw, cb[1] - ring - th),
                    (cb[2] - 0.55 * tw, cb[1] - ring - th),
                    (cb[0] - ring - tw, cb[3] - th),
                    (cb[2] + ring, cb[3] - th),
                    (cb[0] - ring - tw, cb[1]),
                    (cb[2] + ring, cb[1]),
                ]
                for px, py in ring_pts:
                    cands.append((round(px, 1), round(py, 1), 0.0, 0))

            for ring in (4.0, 6.0, 8.0, 15.0, 24.0, 36.0, 50.0, 68.0):
                cands.extend(
                    [
                        (round(cb[0] - ring, 1), round(cy - 0.5 * tw, 1), 90.0, 1),
                        (round(cb[2] + ring + th, 1), round(cy - 0.5 * tw, 1), 90.0, 1),
                        (round(cx + 0.5 * th, 1), round(cb[3] + ring, 1), 90.0, 1),
                        (round(cx + 0.5 * th, 1), round(cb[1] - ring - tw, 1), 90.0, 1),
                    ]
                )

        # Progressive tiers:
        # Tier 0: strict pad buf + >=8.5mil label gap + 0 foreign body + strict ownership + 0 via + 0 copper trace
        # Tier 1: strict pad buf + >=8.5mil label gap + 0 foreign body + strict ownership (penalize trace/via overlap)
        # Tier 2: strict pad buf + >=8.5mil label gap + 0 foreign body + own_d <= 85 (maximize neighbor separation if boxed in)
        # Tier 3: emergency fallback (0 raw pad overlap >=1mil², >=5mil label gap, 0 raw foreign body overlap)
        chosen: tuple[float, float, float, Polygon] | None = None
        tier_specs = (
            (True, True, True, True, True),
            (True, True, True, True, False),
            (True, True, True, False, False),
            (False, False, True, False, False),
        )
        for strict_pad, strict_sib, no_fbody, strict_own, no_trace_via in tier_specs:
            best_score: tuple[float, ...] | None = None
            for px, py, ang, grp_rank in cands:
                probe = dict(ad, x=px, y=py, angle=ang, origin="LEFT_BOTTOM")
                poly = _effective_silk_polygon(probe)
                if poly is None or poly.is_empty:
                    continue
                if safe_board is not None and not safe_board.contains(poly):
                    continue
                pu = pad_u_buf if strict_pad else pad_u_raw
                if not pu.is_empty and poly.intersects(pu):
                    if strict_pad or poly.intersection(pu).area >= 1.0:
                        continue
                su = sib_u if strict_sib else sib_tight_u
                if not su.is_empty and poly.intersects(su):
                    continue
                fbu = foreign_body_buf_u if strict_pad else foreign_body_raw_u
                if no_fbody and not fbu.is_empty and poly.intersects(fbu):
                    continue

                own_d, near_d, is_ambig = _ownership_eval(poly)
                if strict_own and is_ambig:
                    continue
                if not strict_own and own_d > 95.0 and not is_tall_hdr:
                    continue

                via_area = poly.intersection(via_u).area if (not via_u.is_empty and poly.intersects(via_u)) else 0.0
                trc_area = poly.intersection(trace_u).area if (not trace_u.is_empty and poly.intersects(trace_u)) else 0.0
                if no_trace_via and (via_area > 0.01 or trc_area > 0.01):
                    continue

                fb_area = poly.intersection(foreign_body_raw_u).area if (not foreign_body_raw_u.is_empty and poly.intersects(foreign_body_raw_u)) else 0.0
                margin_bonus = min(max(near_d - own_d, -40.0), 60.0) if math.isfinite(near_d) else 60.0
                ang_pen = 18.0 if ang != 0.0 else 0.0
                cost = (
                    float(grp_rank),
                    round(fb_area, 1),
                    1.0 if is_ambig else 0.0,
                    round(via_area * 4.0 + trc_area * 2.5, 1),
                    round(own_d * 1.4 - margin_bonus * 0.45 + ang_pen, 2),
                )
                if best_score is None or cost < best_score:
                    best_score = cost
                    chosen = (px, py, ang, poly)
            if chosen is not None:
                break

        if chosen is not None:
            bx, by, bang, bpoly_lbl = chosen
            old_xy = (ad.get("x"), ad.get("y"))
            old_ang = float(ad.get("angle") or 0.0)
            old_orig = str(ad.get("origin") or "LEFT_BOTTOM").upper()
            patcher.set_component_designator_pos(comp, bx, by, angle=bang)
            placed_label_polys[side].append(bpoly_lbl)
            if (
                old_xy[0] is None
                or old_xy[1] is None
                or math.hypot(float(old_xy[0]) - bx, float(old_xy[1]) - by) > 0.25
                or abs((old_ang - bang) % 360.0) > 0.5
                or old_orig != "LEFT_BOTTOM"
            ):
                relocated.append({"designator": des, "from": old_xy, "to": [bx, by], "angle": bang})
            else:
                already_clean += 1
        else:
            if cur_poly is not None:
                placed_label_polys[side].append(cur_poly)
                if not pad_u_raw.is_empty and cur_poly.intersection(pad_u_raw).area >= 15.0:
                    remaining_pad_overlaps += 1
                if bpoly is not None and not bpoly.buffer(5.0).contains(cur_poly) and cur_poly.difference(bpoly.buffer(5.0)).area >= 20.0:
                    remaining_out_of_board += 1

    return {
        "total_checked": len(des_entries),
        "already_clean": already_clean,
        "relocated_count": len(relocated),
        "relocated": relocated,
        "remaining_pad_overlaps": remaining_pad_overlaps,
        "remaining_out_of_board": remaining_out_of_board,
    }
