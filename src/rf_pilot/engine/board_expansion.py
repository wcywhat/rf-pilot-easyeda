"""Universal safe outward PCB board-outline expansion engine.

Expands Layer-11 `BOARD_OUTLINE` along the least-obstructed edge(s) without moving
locked/RF/SMA components or existing copper, and expands canonical copper pours cleanly.
"""

from __future__ import annotations

import re
from typing import Any

from shapely import affinity
from shapely.geometry import box as shapely_box

from ..eprj3.geometry import pad_to_geometry
from ..eprj3.parser import PcbDocument, SafeEpcb2Patcher, pad_belongs_to_comp_id
from .outline_geom import build_board_outline_polygon, safe_inset_board_polygon

_EDGE_CONNECTOR_RE = re.compile(r"^(?:SMA|J|CN|CON|P|USB|RF|BNC|MMCX|U\.?FL)\d*", re.IGNORECASE)
_HOLE_DES_RE = re.compile(r"^(?:H|MH|MTG)\d*$", re.IGNORECASE)
_EDGE_CONN_KW = ("SMA", "BNC", "MMCX", "MCX", "COAX", "IPEX", "U.FL", "USB", "TYPE-C", "TYPEC", "DC-JACK", "DC_JACK", "EDGE")


def _detect_outline_corner_radius(doc: PcbDocument) -> float:
    for rec in doc.compacted_records.values():
        if rec.rec_type != "POLY" or not isinstance(rec.data, dict):
            continue
        lid = int(rec.data.get("layerId", 0) or 0)
        ptype = str(rec.data.get("polyType") or "")
        if lid == 11 or ptype == "BOARD_OUTLINE":
            path = rec.data.get("path")
            if isinstance(path, list) and len(path) >= 7 and path[0] == "R":
                try:
                    return max(0.0, float(path[6] or 0.0))
                except (TypeError, ValueError):
                    return 0.0
    return 20.0


def compute_edge_obstruction_scores(doc: PcbDocument) -> dict[str, float]:
    """Score each board edge (`+X`, `-X`, `+Y`, `-Y`) by edge-connector / mounting-hole obstruction."""
    bpoly = build_board_outline_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        return {"+X": 0.0, "-X": 0.0, "+Y": 0.0, "-Y": 0.0}
    bx0, by0, bx1, by1 = bpoly.bounds
    bw = max(bx1 - bx0, 1.0)
    bh = max(by1 - by0, 1.0)
    edge_band_x = min(140.0, 0.22 * bw)
    edge_band_y = min(140.0, 0.22 * bh)

    scores: dict[str, float] = {"+X": 0.0, "-X": 0.0, "+Y": 0.0, "-Y": 0.0}

    for comp in doc.components.values():
        des = (comp.designator or "").strip().upper()
        pkg = " ".join(
            str(comp.attrs.get(k) or "")
            for k in ("Supplier Footprint", "Footprint", "FootprintName", "DeviceName", "Manufacturer Part", "Name", "Value")
        ).upper()
        is_rf_conn = any(k in pkg for k in ("SMA", "BNC", "MMCX", "MCX", "COAX", "IPEX", "U.FL")) or des.startswith("SMA")
        is_edge_conn = is_rf_conn or bool(_EDGE_CONNECTOR_RE.match(des)) or any(k in pkg for k in _EDGE_CONN_KW)
        is_hole = bool(_HOLE_DES_RE.match(des))
        weight = 100.0 if is_rf_conn else (45.0 if is_edge_conn else (15.0 if is_hole else 4.0))

        # Compute pad bounds separately from rotated fp_body bounds so giant circular arc outlines
        # (e.g. SMA-KWE with fp_body spanning +-464 mil) don't falsely hard-block Y when mounted on -X/+X.
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
        pad_xs = [pad_to_geometry(p).bounds[0] for p in cpads] + [pad_to_geometry(p).bounds[2] for p in cpads]
        pad_ys = [pad_to_geometry(p).bounds[1] for p in cpads] + [pad_to_geometry(p).bounds[3] for p in cpads]
        if pad_xs and pad_ys:
            pad_x0, pad_x1, pad_y0, pad_y1 = min(pad_xs), max(pad_xs), min(pad_ys), max(pad_ys)
        else:
            pad_x0 = pad_x1 = float(comp.x)
            pad_y0 = pad_y1 = float(comp.y)

        body_xs, body_ys = list(pad_xs), list(pad_ys)
        fp_id = str(comp.attrs.get("Footprint") or "")
        for fp_map in (doc.footprint_body_bboxes, doc.footprint_shape_bboxes):
            bb = fp_map.get(fp_id)
            if bb is not None:
                poly_fp = shapely_box(*bb)
                if comp.layer_id == 2:
                    poly_fp = affinity.scale(poly_fp, yfact=-1.0, origin=(0, 0))
                fb0, fb1, fb2, fb3 = affinity.translate(affinity.rotate(poly_fp, comp.angle, origin=(0, 0)), comp.x, comp.y).bounds
                body_xs.extend((fb0, fb2))
                body_ys.extend((fb1, fb3))
        if body_xs and body_ys:
            bx_min, bx_max, by_min, by_max = min(body_xs), max(body_xs), min(body_ys), max(body_ys)
        else:
            bx_min, bx_max, by_min, by_max = pad_x0, pad_x1, pad_y0, pad_y1

        # Edge-mounted connectors: hard-block ONLY dominant protruding axis (or pad-proximate edge <= 40 mil)
        if is_edge_conn:
            overs = {
                "-X": max(0.0, bx0 - bx_min),
                "+X": max(0.0, bx_max - bx1),
                "-Y": max(0.0, by0 - by_min),
                "+Y": max(0.0, by_max - by1),
            }
            max_over = max(overs.values())
            if max_over > 5.0:
                for edge_k, ov in overs.items():
                    if ov >= 0.5 * max_over:
                        scores[edge_k] += 1000.0
            else:
                if (pad_x1 >= bx1 - 40.0 or bx_max >= bx1 - 15.0) and pad_x1 > bx0 + 0.5 * bw:
                    scores["+X"] += 1000.0
                if (pad_x0 <= bx0 + 40.0 or bx_min <= bx0 + 15.0) and pad_x0 < bx1 - 0.5 * bw:
                    scores["-X"] += 1000.0
                if (pad_y1 >= by1 - 40.0 or by_max >= by1 - 15.0) and pad_y1 > by0 + 0.5 * bh:
                    scores["+Y"] += 1000.0
                if (pad_y0 <= by0 + 40.0 or by_min <= by0 + 15.0) and pad_y0 < by1 - 0.5 * bh:
                    scores["-Y"] += 1000.0

        if abs(bx1 - pad_x1) <= edge_band_x:
            scores["+X"] += weight
        if abs(pad_x0 - bx0) <= edge_band_x:
            scores["-X"] += weight
        if abs(by1 - pad_y1) <= edge_band_y:
            scores["+Y"] += weight
        if abs(pad_y0 - by0) <= edge_band_y:
            scores["-Y"] += weight

    return scores


def expand_board_outline_for_fit(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    required_margin_mil: float,
    preferred_edges: tuple[str, ...] = ("+X", "-Y", "+Y", "-X"),
    max_expand_mil: float = 800.0,
    outline_inset_mil: float = 18.0,
) -> dict[str, Any]:
    """Expand Layer-11 `BOARD_OUTLINE` outward along least-obstructed edge(s) and update canonical pours."""
    req = max(0.0, float(required_margin_mil))
    if req <= 0.0:
        return {"expanded": False, "delta_mil": 0.0, "edges_expanded": []}

    bpoly = build_board_outline_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        xs = [c.x for c in doc.components.values()] or [0.0, 1000.0]
        ys = [c.y for c in doc.components.values()] or [0.0, 1000.0]
        bx0, by0, bx1, by1 = min(xs) - 120.0, min(ys) - 120.0, max(xs) + 120.0, max(ys) + 120.0
    else:
        bx0, by0, bx1, by1 = bpoly.bounds

    old_area = max((bx1 - bx0) * (by1 - by0), 1.0)
    scores = compute_edge_obstruction_scores(doc)
    pref_rank = {edge: idx for idx, edge in enumerate(preferred_edges)}
    ordered_edges = sorted(
        ("+X", "-X", "+Y", "-Y"),
        key=lambda e: (round(scores.get(e, 0.0), 3), pref_rank.get(e, 99)),
    )

    cap = min(req, float(max_expand_mil))
    nx0, ny0, nx1, ny1 = bx0, by0, bx1, by1
    chosen_edge = ordered_edges[0]
    edges_expanded: dict[str, float] = {}
    all_px = [c.x for c in doc.components.values()] + [p.center_x for p in doc.pads.values()]
    all_py = [c.y for c in doc.components.values()] + [p.center_y for p in doc.pads.values()]
    c_minx, c_maxx = (min(all_px), max(all_px)) if all_px else (bx0, bx1)
    c_miny, c_maxy = (min(all_py), max(all_py)) if all_py else (by0, by1)

    if chosen_edge == "+X":
        nx1 = round(min(bx1 + float(max_expand_mil), max(bx1 + cap, c_maxx + 140.0)), 2)
        eff_delta = nx1 - bx1
    elif chosen_edge == "-X":
        nx0 = round(max(bx0 - float(max_expand_mil), min(bx0 - cap, c_minx - 140.0)), 2)
        eff_delta = bx0 - nx0
    elif chosen_edge == "+Y":
        ny1 = round(min(by1 + float(max_expand_mil), max(by1 + cap, c_maxy + 140.0)), 2)
        eff_delta = ny1 - by1
    else:
        ny0 = round(max(by0 - float(max_expand_mil), min(by0 - cap, c_miny - 140.0)), 2)
        eff_delta = by0 - ny0
    edges_expanded[chosen_edge] = round(eff_delta, 2)
    cap = eff_delta

    cr = _detect_outline_corner_radius(doc)
    outline_id = patcher.set_board_outline_rect(nx0, ny0, nx1, ny1, corner_radius_mil=cr)
    # Ensure zero stale Layer-11 outline primitives remain active in compacted_records
    for (rtype_o, rid_o), rec_o in list(doc.compacted_records.items()):
        if rid_o != outline_id and isinstance(rec_o.data, dict):
            lid_o = int(rec_o.data.get("layerId", 0) or 0)
            if lid_o == 11 or (rtype_o == "POLY" and str(rec_o.data.get("polyType") or "") == "BOARD_OUTLINE"):
                patcher._pending_lines.append(patcher._format_record(rtype_o, rid_o, patcher._alloc_ticket(), None))
                doc.compacted_records.pop((rtype_o, rid_o), None)

    # Expand canonical pours ONLY on single-net non-isolated layers (never blow up zoned/isolated pours!)
    new_bpoly = build_board_outline_polygon(doc)
    pours_expanded: list[str] = []
    if new_bpoly is not None and not new_bpoly.is_empty:
        pour_inset = max(15.0, float(outline_inset_mil))
        inset_poly = safe_inset_board_polygon(new_bpoly, pour_inset)
        if inset_poly is None or inset_poly.is_empty:
            inset_poly = new_bpoly
        ring = [(round(float(x), 4), round(float(y), 4)) for x, y in inset_poly.exterior.coords]
        from ..eprj3.geometry import parse_complex_polygon
        from .pour_cleanup import is_layer_eligible_for_full_board_pour
        from .power_isolation_audit import find_isolation_boundaries

        old_inset = safe_inset_board_polygon(bpoly, pour_inset)
        if old_inset is None or old_inset.is_empty:
            old_inset = bpoly
        iso_info = find_isolation_boundaries(doc)
        layer_ok_cache: dict[int, bool] = {}

        for pr in list(doc.pours.values()):
            lid = int(pr.layer_id)
            if lid not in layer_ok_cache:
                ok_full, _ = is_layer_eligible_for_full_board_pour(doc, lid, inset_board=old_inset, iso_info=iso_info)
                layer_ok_cache[lid] = ok_full
            if not layer_ok_cache[lid]:
                continue
            pg = parse_complex_polygon(pr.path)
            if pg is None or pg.is_empty or pg.area >= 0.35 * old_area:
                patcher.reshape_pour(pr, ring, outline_inset_mil=pour_inset)
                pours_expanded.append(pr.id)

    return {
        "expanded": True,
        "outline_id": outline_id,
        "delta_mil": round(cap, 2),
        "edges_expanded": edges_expanded,
        "edge_obstruction_scores": scores,
        "old_bounds": [round(bx0, 2), round(by0, 2), round(bx1, 2), round(by1, 2)],
        "new_bounds": [round(nx0, 2), round(ny0, 2), round(nx1, 2), round(ny1, 2)],
        "pours_expanded": pours_expanded,
    }


def execute_pcb_geometry_fix_op(
    doc: PcbDocument,
    pcb_patcher: SafeEpcb2Patcher,
    iid: str,
    params: dict[str, Any],
    live_pcb_ops: dict[str, list[Any]],
) -> tuple[dict[str, Any] | None, dict[str, Any] | None, str | None, str | None]:
    """Execute a `pcb_geometry_fix` reshape op; returns `(eco_action, executed_item, stackup_written, eco_warning)`."""
    import math
    from shapely.geometry import LineString, Point
    from ..eprj3.parser import MIL_TO_MM
    from ..physics.stackups import JLCPCB_STACKUPS
    from .fixer import _build_foreign_obstacles
    from .grounding_si import audit_high_speed_return_paths

    op = str(params.get("op") or "")
    if op == "add_module_antenna_keepout":
        coords = [(float(p[0]), float(p[1])) for p in (params.get("coords") or [])]
        layers = [int(l) for l in (params.get("layers") or [])]
        des = str(params.get("designator") or "U1")
        for lid in layers:
            pcb_patcher.add_keepout_polygon(
                layer_id=lid, coords=coords, name=f"ANT_KEEPOUT_{des}_L{lid}",
                prohibit_types=["TRACK", "COPPER", "PLANE"],
            )
        live_pcb_ops["create_keepout_regions"].append(
            {"name": f"ANT_KEEPOUT_{des}", "layers": layers, "coords": [[x, y] for x, y in coords]}
        )
        return (
            {"action": "ADD_MODULE_ANTENNA_KEEPOUT", "detail": f"[{iid}] 为 {des} 添加铜层 {layers} 天线净空 PROHIBIT 区"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, "layers": layers, "status": "applied"},
            None,
            None,
        )

    if op == "widen_power_trunk":
        rail = str(params.get("net") or "")
        req_w = float(params.get("target_width_mil") or 20.0)
        min_clr = float(params.get("min_clearance_mil") or 6.5)
        obs_cache: dict[int, Any] = {}
        widened = 0
        for ln in list(doc.lines.values()):
            if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= req_w - 0.2:
                continue
            seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            if seg_ls.length < 18.0:
                continue
            if ln.layer_id not in obs_cache:
                obs_cache[ln.layer_id] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
            f_obs = obs_cache[ln.layer_id]
            d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
            cand_w = round(min(req_w, 2.0 * (d_obs - min_clr)), 2)
            if cand_w >= ln.width + 1.5 and cand_w >= 14.0:
                pcb_patcher.update_line(ln, width=cand_w)
                ln.width = cand_w
                live_pcb_ops["line_width_updates"].append(
                    {
                        "id": ln.id, "net": ln.net_name, "layer": ln.layer_id,
                        "start_x": ln.start_x, "start_y": ln.start_y,
                        "end_x": ln.end_x, "end_y": ln.end_y, "width_mil": cand_w,
                    }
                )
                widened += 1
        return (
            {"action": "WIDEN_POWER_TRUNK", "detail": f"[{iid}] 电源干路 '{rail}' 安全加粗 {widened} 段细导线至 ≤{req_w:g} mil"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, "widened_segments": widened, "status": "applied"},
            None,
            None,
        )

    if op == "add_parallel_power_vias":
        rail = str(params.get("net") or "")
        hole_mil = float(params.get("hole_diameter_mil") or 11.811)
        dia_mil = float(params.get("via_diameter_mil") or 23.622)
        want_cnt = int(params.get("via_count") or 2)
        coords = [(float(p[0]), float(p[1])) for p in (params.get("via_coords") or [])][:want_cnt]
        for cx, cy in coords:
            pcb_patcher.add_via(cx, cy, net_name=rail, hole_diameter=hole_mil, via_diameter=dia_mil, via_type="NORMAL")
            live_pcb_ops["create_vias"].append(
                {"net": rail, "x": cx, "y": cy, "hole_mil": hole_mil, "diameter_mil": dia_mil, "suture": False}
            )
        return (
            {"action": "ADD_PARALLEL_POWER_VIAS", "detail": f"[{iid}] 在 '{rail}' 并联补打 {len(coords)} 颗 NORMAL 电源过孔"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, "vias_added": len(coords), "status": "applied"},
            None,
            None,
        )

    if op == "add_hs_return_vias":
        min_clr = float(params.get("min_clearance_mil") or 6.5)
        hs_issues = [x for x in audit_high_speed_return_paths(doc) if x.code == "HS_VIA_MISSING_RETURN_VIA"]
        copper_layers = doc.copper_layer_ids() or [1, 2]
        placed_pts = [(v.center_x, v.center_y) for v in doc.vias.values()]
        board_poly = build_board_outline_polygon(doc)
        added = 0
        for issue in hs_issues:
            if issue.location_mil is None:
                continue
            vx, vy = issue.location_mil
            ref_net = str(issue.metrics.get("ref_net") or "GND")
            obs_l = [_build_foreign_obstacles(doc, {ref_net}, lid) for lid in copper_layers]
            best_pt = None
            for rad_dist in (42.0, 54.0, 66.0, 78.0):
                for deg in range(0, 360, 30):
                    cx = round(vx + rad_dist * math.cos(math.radians(deg)), 2)
                    cy = round(vy + rad_dist * math.sin(math.radians(deg)), 2)
                    disc = Point(cx, cy).buffer(11.811 + min_clr)
                    if board_poly is not None and not board_poly.buffer(-15.0).contains(Point(cx, cy)):
                        continue
                    if any(math.hypot(cx - px, cy - py) < 23.622 + min_clr for px, py in placed_pts):
                        continue
                    if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_l):
                        continue
                    best_pt = (cx, cy)
                    break
                if best_pt:
                    break
            if best_pt:
                pcb_patcher.add_stitching_via(best_pt[0], best_pt[1], net_name=ref_net)
                placed_pts.append(best_pt)
                live_pcb_ops["create_vias"].append({"net": ref_net, "x": best_pt[0], "y": best_pt[1], "suture": True})
                added += 1
        return (
            {"action": "ADD_HS_RETURN_VIAS", "detail": f"[{iid}] 补打 {added} 颗高速回流地过孔"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, "vias_added": added, "status": "applied"},
            None,
            None,
        )

    if op == "write_stackup_layer_phys":
        stackup_name = str(params.get("stackup_name") or "").strip()
        if stackup_name in JLCPCB_STACKUPS:
            st = JLCPCB_STACKUPS[stackup_name]
            written_ids = pcb_patcher.write_stackup_layer_phys(
                prepreg_h_mil=st.prepreg_h_mm / MIL_TO_MM, er=st.er, loss_tangent=st.loss_tangent,
                material_label=stackup_name, outer_cu_mil=st.outer_copper_mm / MIL_TO_MM,
                inner_cu_mil=st.inner_copper_mm / MIL_TO_MM, total_board_mil=st.board_thickness_mm / MIL_TO_MM,
            )
            return (
                {
                    "action": "WRITE_STACKUP_LAYER_PHYS",
                    "detail": (
                        f"[{iid}] 写入物理叠层 {stackup_name} "
                        f"(H={st.prepreg_h_mm}mm, Er={st.er}, tanδ={st.loss_tangent}, {len(written_ids)} 条 LAYER_PHYS)"
                    ),
                },
                {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, "stackup_name": stackup_name, "written_layer_phys_count": len(written_ids), "status": "applied"},
                stackup_name,
                None,
            )
        return (None, None, None, f"[{iid}] 未知叠层预设 '{stackup_name}'，已跳过 LAYER_PHYS 写入。")

    if op == "expand_board_outline":
        exp_res = expand_board_outline_for_fit(
            doc,
            pcb_patcher,
            required_margin_mil=float(params.get("required_margin_mil") or 200.0),
            preferred_edges=tuple(params.get("preferred_edges") or ("+X", "-Y", "+Y", "-X")),
            max_expand_mil=float(params.get("max_expand_mil") or 800.0),
        )
        return (
            {"action": "EXPAND_BOARD_OUTLINE", "detail": f"[{iid}] 外扩板框 {exp_res.get('edges_expanded')}"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, **exp_res, "status": "applied"},
            None,
            None,
        )

    if op == "gnd_stitching":
        from .bom_reconcile import add_collision_free_gnd_stitching_vias

        gs_res = add_collision_free_gnd_stitching_vias(
            doc,
            pcb_patcher,
            min_clearance_mil=float(params.get("min_clearance_mil") or 7.5),
            grid_pitch_mm=float(params.get("grid_pitch_mm") or 7.5),
            force_grid=True,
        )
        via_specs = gs_res.get("via_specs")
        if via_specs:
            for vs in via_specs:
                live_pcb_ops["create_vias"].append({"net": vs["net"], "x": vs["x"], "y": vs["y"], "suture": True})
        else:
            for gx, gy in gs_res.get("gnd_via_coords") or []:
                live_pcb_ops["create_vias"].append({"net": "GND", "x": gx, "y": gy, "suture": True})
        return (
            {"action": "GND_STITCHING_VIAS", "detail": f"[{iid}] 自动补打 {gs_res.get('vias_added', 0)} 颗防撞 GND 缝合地孔"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, **gs_res, "status": "applied"},
            None,
            None,
        )

    if op == "fix_broken_mounting_holes":
        from .mounting_hole_fixer import repair_broken_mounting_holes_in_doc

        mh_res = repair_broken_mounting_holes_in_doc(
            doc,
            pcb_patcher,
            mode=str(params.get("mode") or "auto"),
            enlarge_margin_mm=float(params.get("enlarge_margin_mm") or 1.6),
            min_clearance_mil=float(params.get("min_clearance_mil") or 8.0),
            dry_run=False,
        )
        mh_live = mh_res.get("live_pcb_ops") or {}
        for lk in ("modify_pads", "delete_line_ids", "delete_line_specs", "delete_arc_specs", "delete_via_specs", "create_lines", "create_vias"):
            vals = mh_live.get(lk)
            if vals:
                live_pcb_ops.setdefault(lk, []).extend(vals)
        return (
            {"action": "FIX_BROKEN_MOUNTING_HOLES", "detail": f"[{iid}] 修复 {mh_res.get('repaired_count', 0)} 个破孔安装孔"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, **mh_res, "status": "applied"},
            None,
            None,
        )

    if op in ("solder_mask_bridge", "floating_via", "custom_rule_binding", "port_silkscreen"):
        from . import rf_board_polish as _rbp

        fn_map = {
            "solder_mask_bridge": _rbp.clean_bridging_solder_mask_openings,
            "floating_via": _rbp.clean_or_assign_floating_vias,
            "custom_rule_binding": _rbp.reconcile_asymmetric_custom_rules,
            "port_silkscreen": _rbp.relocate_misplaced_port_strings,
        }
        p_res = fn_map[op](doc, pcb_patcher)
        return (
            {"action": op.upper(), "detail": f"[{iid}] 执行 M3 板级修复 {op}"},
            {"item_id": iid, "execution_mode": "pcb_geometry_fix", "op": op, **p_res, "status": "applied"},
            None,
            None,
        )

    return (None, None, None, None)
