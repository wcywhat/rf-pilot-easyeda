"""Collision-safe deterministic RF PCB fixer & offline geometric DRC verifier."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points, unary_union

from rf_pilot.eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    fill_to_geometry,
    line_to_geometry,
    pad_to_geometry,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, LinePrimitive, PcbDocument, SafeEpcb2Patcher, parse_epcb2
from rf_pilot.physics.impedance import max_stitching_via_pitch_mil, solve_width_for_impedance_mil
from rf_pilot.physics.stackups import JLCPCB_STACKUPS, resolve_stackup
from .analyzer import DiagnosisReport, analyze_rf_pcb, detect_antenna_zone, detect_sharp_corners


@dataclass
class FixActionLog:
    action: str
    detail: str
    metrics: dict[str, Any] = field(default_factory=dict)


@dataclass
class OfflineDrcResult:
    passed: bool
    violation_count: int
    violations: list[str] = field(default_factory=list)


@dataclass
class FixSummary:
    output_epcb2: str
    before: DiagnosisReport
    after: DiagnosisReport
    offline_drc: OfflineDrcResult
    actions: list[FixActionLog] = field(default_factory=list)
    added_via_coords: list[tuple[float, float]] = field(default_factory=list)
    chamfered_vertices: list[tuple[float, float]] = field(default_factory=list)
    pruned_stub_ids: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _build_foreign_obstacles(doc: PcbDocument, ignore_nets: set[str], layer_id: int) -> Any:
    """Union of all copper obstacles NOT belonging to ignore_nets on the given layer (+ through vias)."""
    geoms = []
    for ln in doc.lines.values():
        if ln.layer_id == layer_id and ln.net_name not in ignore_nets:
            geoms.append(line_to_geometry(ln))
    for arc in doc.arcs.values():
        if arc.layer_id == layer_id and arc.net_name not in ignore_nets:
            geoms.append(arc_to_geometry(arc))
    for pad in doc.pads.values():
        if (pad.layer_id == layer_id or pad.layer_id == 12) and pad.net_name not in ignore_nets:
            geoms.append(pad_to_geometry(pad))
    for via in doc.vias.values():
        if via.net_name not in ignore_nets:
            geoms.append(via_to_geometry(via))
    for fl in doc.fills.values():
        if fl.layer_id == layer_id and fl.net_name and fl.net_name not in ignore_nets and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                geoms.append(fg)
    return unary_union(geoms) if geoms else Polygon()


def _board_bounds_polygon(doc: PcbDocument) -> Polygon | None:
    from .outline_geom import build_board_outline_polygon

    return build_board_outline_polygon(doc)


def run_offline_geometric_drc(
    doc: PcbDocument,
    rf_net: str = "RF_ANT",
    min_clearance_mil: float = 5.5,
) -> OfflineDrcResult:
    """Verify zero shorts / clearance violations for RF traces and all stitching vias."""
    violations: list[str] = []
    rf_lines = doc.net_lines(rf_net)
    rf_arcs = doc.net_arcs(rf_net)
    if not rf_lines and not rf_arcs:
        return OfflineDrcResult(passed=False, violation_count=1, violations=[f"Missing RF net {rf_net}"])

    primary_layer = rf_lines[0].layer_id if rf_lines else rf_arcs[0].layer_id
    foreign_rf = _build_foreign_obstacles(doc, ignore_nets={rf_net}, layer_id=primary_layer)
    for ln in rf_lines:
        g = line_to_geometry(ln)
        if not foreign_rf.is_empty:
            dist = g.distance(foreign_rf)
            if dist < min_clearance_mil:
                violations.append(
                    f"RF LINE {ln.id} clearance {dist:.2f} mil < {min_clearance_mil} mil to foreign net"
                )
    for arc in rf_arcs:
        ga = arc_to_geometry(arc)
        if not foreign_rf.is_empty:
            dist = ga.distance(foreign_rf)
            if dist < min_clearance_mil:
                violations.append(
                    f"RF ARC {arc.id} clearance {dist:.2f} mil < {min_clearance_mil} mil to foreign net"
                )

    # Check stitching vias against non-GND nets across top & bottom layers
    non_gnd_all = unary_union(
        [
            g
            for g in (
                _build_foreign_obstacles(doc, ignore_nets={"GND"}, layer_id=1),
                _build_foreign_obstacles(doc, ignore_nets={"GND"}, layer_id=2),
            )
            if not g.is_empty
        ]
    ) if doc.lines or doc.pads or doc.vias else Polygon()

    for via in doc.net_vias("GND"):
        if not via.is_stitching:
            continue
        vg = via_to_geometry(via)
        if not non_gnd_all.is_empty:
            dist = vg.distance(non_gnd_all)
            if dist < min_clearance_mil:
                violations.append(
                    f"Stitching VIA {via.id} at ({via.center_x:.1f},{via.center_y:.1f}) "
                    f"clearance {dist:.2f} mil < {min_clearance_mil} mil"
                )

    return OfflineDrcResult(
        passed=len(violations) == 0,
        violation_count=len(violations),
        violations=violations,
    )


def apply_rf_optimization(
    doc: PcbDocument,
    output_project_dir: str | Path,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    coplanar_gap_mil: float = 8.0,
    min_clearance_mil: float = 6.0,
) -> FixSummary:
    """Deterministically fix RF impedance, 90° corners, GND stitching vias, and antenna keepout."""
    before = analyze_rf_pcb(
        doc,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        coplanar_gap_mil=coplanar_gap_mil,
    )
    stackup = resolve_stackup(doc, stackup_name)
    target_w = round(before.recommended_width_mil, 2)
    target_imp = solve_width_for_impedance_mil(
        target_z0_ohm,
        stackup,
        coplanar_gap_mil=(coplanar_gap_mil if before.recommended_mode == "cpwg" else None),
        freq_ghz=freq_ghz,
    )
    max_pitch_mil = max_stitching_via_pitch_mil(freq_ghz, target_imp.er_eff, fraction=20.0)

    patcher = SafeEpcb2Patcher(doc)
    actions: list[FixActionLog] = []
    chamfered_vertices: list[tuple[float, float]] = []
    pruned_stub_ids: list[str] = []

    from .rf_board_polish import (
        bridge_ref_gnd_splits,
        build_th_pad_via_keepout,
        convert_rf_polys_to_lines_and_arcs,
        find_rf_bias_stem_nets,
        nudge_rule_violating_gnd_vias,
        prune_dangling_copper_stubs,
        reconcile_asymmetric_custom_rules,
        resolve_effective_rf_via_clearance_mil,
        sync_rf_custom_rule_gap,
    )
    from .analyzer import resolve_net_track_pour_gap_mil

    reconcile_asymmetric_custom_rules(doc, patcher)
    nudge_rule_violating_gnd_vias(doc, patcher, rf_net_name=net_name)
    if before.recommended_mode == "cpwg":
        sync_res = sync_rf_custom_rule_gap(doc, patcher, net_name, coplanar_gap_mil)
        if not sync_res.get("updated"):
            rg = resolve_net_track_pour_gap_mil(doc, net_name)
            if rg is not None and rg > 0.5 and abs(rg - coplanar_gap_mil) > 0.2:
                coplanar_gap_mil = rg
                target_imp = solve_width_for_impedance_mil(target_z0_ohm, stackup, coplanar_gap_mil=rg, freq_ghz=freq_ghz)
                target_w = round(target_imp.width_mil, 2)

    poly_conv = convert_rf_polys_to_lines_and_arcs(doc, patcher, net_name)
    if poly_conv.get("converted_poly_count"):
        actions.append(FixActionLog(action="CONVERT_RF_POLY", detail=f"将 {poly_conv['converted_poly_count']} 段射频 POLY 转换为可调线宽/倒角 LINE", metrics=poly_conv))

    rf_lines = doc.net_lines(net_name)
    rf_arcs = doc.net_arcs(net_name)
    primary_layer = rf_lines[0].layer_id if rf_lines else (rf_arcs[0].layer_id if rf_arcs else 1)

    # 0. Safely prune open-circuited dangling RF stubs branching off T-junctions BEFORE corner/width tuning
    pruned_line_set: set[str] = set()
    pruned_arc_set: set[str] = set()
    total_rf_prims = len(rf_lines) + len(rf_arcs)
    for defect in before.defects:
        if defect.code != "RF_STUB_DETECTED":
            continue
        seg_ids = [str(s) for s in (defect.metrics.get("line_ids") or []) if s]
        if not seg_ids:
            continue
        # Never prune locked primitives or delete the entire RF net
        if any(
            (sid in doc.lines and doc.lines[sid].locked) or (sid in doc.arcs and doc.arcs[sid].locked)
            for sid in seg_ids
        ):
            continue
        new_pruned_count = len(pruned_line_set | pruned_arc_set | set(seg_ids))
        if new_pruned_count >= total_rf_prims:
            continue
        removed_now: list[str] = []
        for sid in seg_ids:
            if sid in doc.lines and sid not in pruned_line_set:
                patcher.delete_line(sid)
                pruned_line_set.add(sid)
                removed_now.append(sid)
            elif sid in doc.arcs and sid not in pruned_arc_set:
                patcher.delete_arc(sid)
                pruned_arc_set.add(sid)
                removed_now.append(sid)
        if removed_now:
            pruned_stub_ids.extend(removed_now)
            actions.append(
                FixActionLog(
                    action="PRUNE_RF_STUB",
                    detail=(
                        f"安全剪除悬空射频枝节 {removed_now} "
                        f"(长 {defect.metrics.get('length_mil', 0)} mil, 消除 {defect.metrics.get('notch_freq_ghz', 0)} GHz 陷波)"
                    ),
                    metrics={"pruned_ids": removed_now, **defect.metrics},
                )
            )

    if pruned_line_set:
        rf_lines = [ln for ln in rf_lines if ln.id not in pruned_line_set]
    if pruned_arc_set:
        rf_arcs = [a for a in rf_arcs if a.id not in pruned_arc_set]

    foreign_top = _build_foreign_obstacles(doc, ignore_nets={net_name}, layer_id=primary_layer)

    # Track updated endpoints for chamfering before writing lines
    mutable_lines: dict[str, dict[str, Any]] = {
        ln.id: {
            "line": ln,
            "start": [ln.start_x, ln.start_y],
            "end": [ln.end_x, ln.end_y],
            "width": ln.width,
        }
        for ln in rf_lines
    }
    added_chamfer_segs: list[tuple[tuple[float, float], tuple[float, float], float]] = []

    # 1. Collision-safe width tuning to target 50 ohm
    for ln_id, item in mutable_lines.items():
        ln: LinePrimitive = item["line"]
        if ln.locked:
            continue
        seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        safe_w = target_w
        clamped_by_obs = False
        if not foreign_top.is_empty:
            max_allow_w = 2.0 * (seg.distance(foreign_top) - min_clearance_mil)
            if max_allow_w < target_w:
                safe_w = max(ln.width, round(max(4.0, max_allow_w), 2))
                if safe_w < target_w - 0.35:
                    clamped_by_obs = True
        if abs(safe_w - ln.width) > 0.2:
            item["width"] = safe_w
            actions.append(
                FixActionLog(
                    action="TUNE_TRACE_WIDTH",
                    detail=f"调整线段 {ln_id} 宽度 {ln.width:.2f} -> {safe_w:.2f} mil (目标 {target_z0_ohm}Ω)",
                    metrics={"line_id": ln_id, "old_width_mil": ln.width, "new_width_mil": safe_w},
                )
            )
        if clamped_by_obs:
            actions.append(
                FixActionLog(
                    action="WIDTH_CLAMPED_BY_OBSTACLE",
                    detail=(
                        f"线段 {ln_id} 在当前叠层下达 {target_z0_ohm}Ω 需线宽 {target_w:.2f} mil，"
                        f"但受邻近异网障碍物净距 (≥{min_clearance_mil} mil) 限制，最大安全线宽被钳位在 {safe_w:.2f} mil"
                    ),
                    metrics={
                        "line_id": ln_id,
                        "target_width_mil": round(target_w, 2),
                        "max_safe_width_mil": round(safe_w, 2),
                        "min_clearance_mil": min_clearance_mil,
                    },
                )
            )

    # 1a. Tune Bias-Tee stem traces attached to the RF net
    for stem_u in sorted(find_rf_bias_stem_nets(doc, net_name) - {net_name.strip().upper()}):
        for ln in list(doc.lines.values()):
            if ln.locked or (ln.net_name or "").strip().upper() != stem_u:
                continue
            seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            adj_ids = {
                p.id for p in doc.pads.values()
                if p.layer_id in (ln.layer_id, 12) and (
                    pad_to_geometry(p).buffer(2.0).contains(Point(ln.start_x, ln.start_y))
                    or pad_to_geometry(p).buffer(2.0).contains(Point(ln.end_x, ln.end_y))
                )
            }
            f_stem = unary_union(
                [pad_to_geometry(p) for p in doc.pads.values() if p.id not in adj_ids and p.layer_id in (ln.layer_id, 12) and (p.net_name or "").strip().upper() != stem_u]
                + [line_to_geometry(ol) for ol in doc.lines.values() if ol.layer_id == ln.layer_id and (ol.net_name or "").strip().upper() != stem_u]
            )
            sw_stem = target_w
            if not f_stem.is_empty:
                max_w_s = 2.0 * (seg.distance(f_stem) - min_clearance_mil)
                if max_w_s < target_w:
                    sw_stem = max(ln.width, round(max(4.0, max_w_s), 2))
            if abs(sw_stem - ln.width) > 0.2:
                patcher.update_line(ln, width=round(sw_stem, 4))
                ln.width = round(sw_stem, 4)

    # 1b. Collision-safe width tuning for curved ARC segments on the RF net
    tuned_arc_widths: dict[str, float] = {}
    for arc in rf_arcs:
        tuned_arc_widths[arc.id] = arc.width
        if arc.locked:
            continue
        arc_ls = arc_to_linestring(arc)
        safe_w = target_w
        if not foreign_top.is_empty:
            max_allow_w = 2.0 * (arc_ls.distance(foreign_top) - min_clearance_mil)
            if max_allow_w < target_w:
                safe_w = max(arc.width, round(max(4.0, max_allow_w), 2))
        tuned_arc_widths[arc.id] = safe_w
        if abs(safe_w - arc.width) > 0.2:
            patcher.update_arc(arc, width=round(safe_w, 4))
            actions.append(
                FixActionLog(
                    action="TUNE_TRACE_WIDTH",
                    detail=f"调整圆弧 {arc.id} 宽度 {arc.width:.2f} -> {safe_w:.2f} mil (目标 {target_z0_ohm}Ω)",
                    metrics={"arc_id": arc.id, "old_width_mil": arc.width, "new_width_mil": safe_w},
                )
            )

    # 2. Chamfer 90-degree corners into 45-degree miters (with progressive inner-obstacle collision check!)
    corners = detect_sharp_corners(rf_lines)
    for c in corners:
        a = mutable_lines[c.line_a_id]
        b = mutable_lines[c.line_b_id]
        vx, vy = c.vertex

        def _preview_pull_back(item: dict[str, Any], chamfer_len: float) -> tuple[str, tuple[float, float]] | None:
            sx, sy = item["start"]
            ex, ey = item["end"]
            if math.hypot(sx - vx, sy - vy) <= 0.6:
                dx, dy = ex - sx, ey - sy
                L = math.hypot(dx, dy)
                if L < 2.5 * chamfer_len:
                    return None
                return ("start", (sx + dx / L * chamfer_len, sy + dy / L * chamfer_len))
            if math.hypot(ex - vx, ey - vy) <= 0.6:
                dx, dy = sx - ex, sy - ey
                L = math.hypot(dx, dy)
                if L < 2.5 * chamfer_len:
                    return None
                return ("end", (ex + dx / L * chamfer_len, ey + dy / L * chamfer_len))
            return None

        base_chamfer = min(max(1.4 * target_w, 18.0), 40.0)
        chamfer_w = min(float(a["width"]), float(b["width"]), target_w)
        applied_chamfer = False
        blocked_by_obstacle = False
        for scale_f in (1.0, 0.65, 0.45):
            cand_len = base_chamfer * scale_f
            res_a = _preview_pull_back(a, cand_len)
            res_b = _preview_pull_back(b, cand_len)
            if not (res_a and res_b):
                continue
            end_a, p1 = res_a
            end_b, p2 = res_b
            diag_geom = LineString([p1, p2]).buffer(chamfer_w / 2.0, cap_style="round")
            if not foreign_top.is_empty and diag_geom.distance(foreign_top) < min_clearance_mil:
                blocked_by_obstacle = True
                continue
            a[end_a] = [p1[0], p1[1]]
            b[end_b] = [p2[0], p2[1]]
            added_chamfer_segs.append((p1, p2, chamfer_w))
            chamfered_vertices.append(c.vertex)
            applied_chamfer = True
            actions.append(
                FixActionLog(
                    action="CHAMFER_CORNER_45",
                    detail=f"将 ({vx:.1f}, {vy:.1f}) mil 处 {c.interior_angle_deg}° 拐角安全替换为 45° 倒角 (斜边长 {cand_len:.1f} mil)",
                    metrics={"vertex": list(c.vertex), "chamfer_mil": round(cand_len, 2)},
                )
            )
            break

        if not applied_chamfer and blocked_by_obstacle:
            actions.append(
                FixActionLog(
                    action="SKIP_CHAMFER_OBSTACLE",
                    detail=f"跳过 ({vx:.1f}, {vy:.1f}) mil 处拐角内切倒角：拐角内侧紧贴异网障碍物 (< {min_clearance_mil} mil 安全净距)",
                    metrics={"vertex": list(c.vertex)},
                )
            )

    # Commit updated & chamfered RF line records and collect all active RF polylines (straight LINE + curved ARC!)
    active_rf_geoms = []
    final_rf_paths: list[tuple[LineString, float]] = []
    for ln_id, item in mutable_lines.items():
        ln = item["line"]
        sx, sy = item["start"]
        ex, ey = item["end"]
        w = item["width"]
        if (
            abs(sx - ln.start_x) > 1e-3
            or abs(sy - ln.start_y) > 1e-3
            or abs(ex - ln.end_x) > 1e-3
            or abs(ey - ln.end_y) > 1e-3
            or abs(w - ln.width) > 1e-3
        ):
            patcher.update_line(
                ln,
                startX=round(sx, 4),
                startY=round(sy, 4),
                endX=round(ex, 4),
                endY=round(ey, 4),
                width=round(w, 4),
            )
            ln.start_x, ln.start_y, ln.end_x, ln.end_y, ln.width = round(sx, 4), round(sy, 4), round(ex, 4), round(ey, 4), round(w, 4)
        seg_ls = LineString([(sx, sy), (ex, ey)])
        final_rf_paths.append((seg_ls, w))
        active_rf_geoms.append(seg_ls.buffer(w / 2.0, cap_style="round"))

    for p1, p2, w in added_chamfer_segs:
        cid_ch = patcher.add_line(net_name, primary_layer, p1[0], p1[1], p2[0], p2[1], w)
        doc.lines[cid_ch] = LinePrimitive(
            id=cid_ch, ticket=patcher._next_ticket, layer_id=primary_layer, net_name=net_name,
            start_x=round(p1[0], 4), start_y=round(p1[1], 4),
            end_x=round(p2[0], 4), end_y=round(p2[1], 4), width=round(w, 4),
        )
        seg_ls = LineString([p1, p2])
        final_rf_paths.append((seg_ls, w))
        active_rf_geoms.append(seg_ls.buffer(w / 2.0, cap_style="round"))

    for arc in rf_arcs:
        aw = tuned_arc_widths.get(arc.id, arc.width)
        arc_ls = arc_to_linestring(arc, segments=max(16, int(arc.length_mil / 20.0)))
        final_rf_paths.append((arc_ls, aw))
        active_rf_geoms.append(arc_ls.buffer(aw / 2.0, cap_style="round"))

    rf_union = unary_union(active_rf_geoms)

    # 3. Collision-free viaType=1 GND stitching vias along both sides of RF path
    via_dia = 23.622  # 0.6 mm
    hole_dia = 11.811  # 0.3 mm
    via_r = via_dia / 2.0
    rf_clearance = max(coplanar_gap_mil, 8.0)
    eff_rule_clr = resolve_effective_rf_via_clearance_mil(doc)
    safe_rf_clr = max(min_clearance_mil, rf_clearance + 0.8, eff_rule_clr + 0.4)
    board_poly = _board_bounds_polygon(doc)
    safe_board = board_poly.buffer(-15.0) if (board_poly is not None and not board_poly.is_empty) else None
    ant_rect = detect_antenna_zone(doc)
    ant_keepout_poly = None
    if ant_rect is not None:
        from shapely.geometry import box

        ant_keepout_poly = box(ant_rect[0], ant_rect[1], ant_rect[0] + ant_rect[2], ant_rect[1] + ant_rect[3])
    ant_keepout_buf = ant_keepout_poly.buffer(8.0) if ant_keepout_poly is not None else None

    # Obstacles for GND vias: all non-GND primitives on top/bottom + RF trace + ALL pads + TH drill-hole keepouts
    th_hole_keepout = build_th_pad_via_keepout(doc, via_dia_mil=via_dia, via_hole_mil=hole_dia)
    pad_via_keepouts = [
        (p.id, Point(p.center_x, p.center_y).buffer(0.5 * math.hypot(pg.bounds[2] - pg.bounds[0], pg.bounds[3] - pg.bounds[1]) + via_r + 8.0))
        for p in doc.pads.values()
        for pg in (pad_to_geometry(p),)
    ]
    all_pads_via_clr = (
        unary_union([g for _, g in pad_via_keepouts] + ([th_hole_keepout] if not th_hole_keepout.is_empty else []))
        if (pad_via_keepouts or not th_hole_keepout.is_empty)
        else Polygon()
    )
    non_gnd_obstacles = unary_union(
        [g for g in (_build_foreign_obstacles(doc, {"GND"}, 1), _build_foreign_obstacles(doc, {"GND"}, 2), rf_union) if not g.is_empty]
    )
    existing_gnd_via_pts = list(
        {(round(v.center_x, 1), round(v.center_y, 1)): Point(v.center_x, v.center_y) for v in doc.net_vias("GND")}.values()
    )
    added_via_coords: list[tuple[float, float]] = []

    # 3a. Place low-inductance GND vias right beside shunt RF matching component GND pads (with short GND strap)
    shunt_vias_added = 0
    gnd_pads = [p for p in doc.pads.values() if p.net_name == "GND"]
    for defect in before.defects:
        if defect.code != "HIGH_GND_RETURN_INDUCTANCE" or defect.location_mil is None:
            continue
        gx, gy = defect.location_mil
        g_pt = Point(gx, gy)
        if any(g_pt.distance(ep) <= 38.0 for ep in existing_gnd_via_pts):
            continue
        matched_pad = min(gnd_pads, key=lambda p: math.hypot(p.center_x - gx, p.center_y - gy), default=None)
        if matched_pad is not None and math.hypot(matched_pad.center_x - gx, matched_pad.center_y - gy) <= 3.0:
            pad_geom, matched_pid = pad_to_geometry(matched_pad), matched_pad.id
            pad_layer = matched_pad.layer_id if matched_pad.layer_id in (1, 2) else primary_layer
        else:
            pad_geom, pad_layer, matched_pid = g_pt.buffer(8.0), primary_layer, None

        # Prefer orthogonal cardinal angles aligned with pad axes before 45°, sorted away from active RF trace
        def _shunt_rf_dist(deg: int) -> float:
            return Point(gx + 32.0 * math.cos(math.radians(deg)), gy + 32.0 * math.sin(math.radians(deg))).distance(rf_union)

        cand_angles = sorted((0, 90, 180, 270), key=_shunt_rf_dist, reverse=True) + sorted((45, 135, 225, 315), key=_shunt_rf_dist, reverse=True)
        strap_w, placed_shunt = 12.0, False
        for r_cand in (28.0, 31.0, 34.0, 37.0, 39.0, 25.0):
            if placed_shunt:
                break
            for deg in cand_angles:
                rad = math.radians(deg)
                cx, cy = gx + r_cand * math.cos(rad), gy + r_cand * math.sin(rad)
                cand, cand_circle = Point(cx, cy), Point(cx, cy).buffer(via_r)
                if (safe_board is not None and not safe_board.is_empty and not safe_board.contains(cand_circle)) or (ant_keepout_buf is not None and ant_keepout_buf.intersects(cand_circle)):
                    continue
                if (not th_hole_keepout.is_empty and th_hole_keepout.contains(cand)) or any(pid != matched_pid and pg.contains(cand) for pid, pg in pad_via_keepouts):
                    continue
                if cand_circle.distance(pad_geom) < 5.0:
                    continue
                strap_geom = LineString([(gx, gy), (cx, cy)]).buffer(strap_w / 2.0, cap_style="round")
                if not non_gnd_obstacles.is_empty and (cand_circle.distance(non_gnd_obstacles) < max(min_clearance_mil, eff_rule_clr) or strap_geom.distance(non_gnd_obstacles) < min_clearance_mil):
                    continue
                if any(cand.distance(ep) < (via_dia + 8.0) for ep in existing_gnd_via_pts):
                    continue
                patcher.add_stitching_via(cx, cy, net_name="GND", hole_diameter=hole_dia, via_diameter=via_dia)
                patcher.add_line("GND", pad_layer, gx, gy, cx, cy, strap_w)
                existing_gnd_via_pts.append(cand)
                added_via_coords.append((round(cx, 2), round(cy, 2)))
                shunt_vias_added += 1
                placed_shunt = True
                comp_name = defect.metrics.get("component") or "匹配器件"
                actions.append(
                    FixActionLog(
                        action="ADD_SHUNT_GND_VIA",
                        detail=f"在并联匹配器件 {comp_name} 的 GND 焊盘 ({gx:.1f}, {gy:.1f}) 旁 {r_cand:.0f} mil 处就近补打防撞回流地过孔并短接铜带",
                        metrics={"component": comp_name, "pad_xy_mil": [round(gx, 2), round(gy, 2)], "via_xy_mil": [round(cx, 2), round(cy, 2)], "distance_mil": round(r_cand, 2)},
                    )
                )
                break

    pitch = max(via_dia + 14.0, min(max_pitch_mil * 0.72, 65.0))  # crisp <= 65 mil ruler-straight spacing
    min_any_via_spacing, min_same_side_spacing = via_dia + 14.0, max(via_dia + 14.0, 0.72 * pitch)

    def _can_place_fence_via(cx: float, cy: float, *, ref_u: float | None = None, side: float = 0.0, nx: float = 0.0, ny: float = 0.0) -> bool:
        cand = Point(cx, cy)
        cand_circle = cand.buffer(via_r)
        if (safe_board is not None and not safe_board.is_empty and not safe_board.contains(cand_circle)) or (ant_keepout_buf is not None and ant_keepout_buf.intersects(cand_circle)):
            return False
        if (not all_pads_via_clr.is_empty and all_pads_via_clr.contains(cand)) or (not th_hole_keepout.is_empty and th_hole_keepout.contains(cand)):
            return False
        if not non_gnd_obstacles.is_empty and cand_circle.distance(non_gnd_obstacles) < safe_rf_clr:
            return False
        for ep in existing_gnd_via_pts:
            d_ep = cand.distance(ep)
            if d_ep < min_any_via_spacing:
                return False
            if d_ep < min_same_side_spacing and (ref_u is None or side == 0.0 or ((ep.x * nx + ep.y * ny) - ref_u) * side > -5.0):
                return False
        return True

    for ls, w in final_rf_paths:
        if ls.length < 30.0:
            continue
        base_offset = w / 2.0 + safe_rf_clr + via_r + 1.0
        coords_ls = list(ls.coords)
        if len(coords_ls) == 2:
            (x0, y0), (x1, y1) = coords_ls[0], coords_ls[1]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len < 30.0:
                continue
            if abs(y1 - y0) < 1e-3:
                tx, ty = 1.0, 0.0
            elif abs(x1 - x0) < 1e-3:
                tx, ty = 0.0, 1.0
            else:
                tx, ty = (x1 - x0) / seg_len, (y1 - y0) / seg_len
                if tx < -1e-6 or (abs(tx) <= 1e-6 and ty < 0.0):
                    tx, ty = -tx, -ty
            nx, ny = -ty, tx
            s0_raw, s1_raw = x0 * tx + y0 * ty, x1 * tx + y1 * ty
            s_min, s_max, u_rf = min(s0_raw, s1_raw), max(s0_raw, s1_raw), x0 * nx + y0 * ny

            # Snap to existing straight flanking GND via rows within [base_offset - 4, base_offset + 28]
            perp_lo, perp_hi, s_search_pad = max(w / 2.0 + safe_rf_clr + via_r - 0.5, base_offset - 4.0), base_offset + 28.0, max(2.5 * pitch, 160.0)
            adopted_off: dict[float, float] = {}
            adopted_s: dict[float, list[float]] = {-1.0: [], 1.0: []}
            for side in (-1.0, 1.0):
                band = list(
                    {
                        (round(s_v, 1), round(perp_v, 1)): (s_v, perp_v)
                        for ep in existing_gnd_via_pts
                        for s_v in (ep.x * tx + ep.y * ty,)
                        if (s_min - s_search_pad) <= s_v <= (s_max + s_search_pad)
                        for perp_v in (((ep.x * nx + ep.y * ny) - u_rf) * side,)
                        if perp_lo <= perp_v <= perp_hi
                    }.values()
                )
                if len(band) < 2:
                    continue
                best_cl, best_key = [], (0, -1e9)
                for _, p_anc in band:
                    cl = [it for it in band if abs(it[1] - p_anc) <= 3.5]
                    if len(cl) < 2 or (max(it[0] for it in cl) - min(it[0] for it in cl)) < 15.0:
                        continue
                    mean_p = sum(it[1] for it in cl) / len(cl)
                    std_p = math.sqrt(sum((it[1] - mean_p) ** 2 for it in cl) / len(cl))
                    if std_p > 2.5 or (mean_p - w / 2.0 - via_r) < (safe_rf_clr - 0.25):
                        continue
                    key = (len(cl), -abs(mean_p - base_offset))
                    if key > best_key:
                        best_key, best_cl = key, cl
                if best_cl:
                    adopted_off[side] = round(sum(it[1] for it in best_cl) / len(best_cl), 2)
                    adopted_s[side] = sorted(it[0] for it in best_cl)

            side_offset: dict[float, float] = {-1.0: base_offset, 1.0: base_offset}
            if -1.0 in adopted_off and 1.0 in adopted_off:
                if abs(adopted_off[-1.0] - adopted_off[1.0]) <= 1.0:
                    side_offset[-1.0] = side_offset[1.0] = round(0.5 * (adopted_off[-1.0] + adopted_off[1.0]), 2)
                else:
                    side_offset[-1.0], side_offset[1.0] = adopted_off[-1.0], adopted_off[1.0]
            elif adopted_off:
                shared_off = next(iter(adopted_off.values()))
                side_offset[-1.0] = side_offset[1.0] = shared_off
            for side, other in ((-1.0, 1.0), (1.0, -1.0)):
                if side not in adopted_off and other in adopted_off and safe_board is not None and not safe_board.is_empty:
                    mid_s = 0.5 * (s_min + s_max)
                    if not safe_board.contains(Point(mid_s * tx + (u_rf + side * side_offset[side]) * nx, mid_s * ty + (u_rf + side * side_offset[side]) * ny).buffer(via_r)):
                        side_offset[side] = base_offset

            # Global collinear coordinate grid so separate collinear segments form one continuous straight fence
            s_start, s_end = (s_min + 8.0, s_max - 8.0) if (s_max - s_min) >= 16.0 else (0.5 * (s_min + s_max), 0.5 * (s_min + s_max))
            grid_stations: list[float] = []
            s_cur = math.ceil(s_start / pitch) * pitch
            while s_cur <= s_end + 1e-6:
                grid_stations.append(round(s_cur, 3))
                s_cur += pitch
            if not grid_stations:
                grid_stations = [round(0.5 * (s_min + s_max), 3)]
            end_stations = [
                round(s_cand, 3)
                for s_cand in (s_min + 14.0, s_min + 20.0, s_max - 14.0, s_max - 20.0)
                if s_start <= s_cand <= s_end and all(abs(s_cand - gs) >= 0.65 * pitch for gs in grid_stations)
            ]

            for side in (-1.0, 1.0):
                off, row_s, cand_s = side_offset[side], list(adopted_s[side]), []
                for sa, sb in zip(row_s, row_s[1:]):
                    gap = sb - sa
                    if gap <= 1.35 * pitch or sb < s_start or sa > s_end:
                        continue
                    n_fill = max(1, int(round(gap / pitch)) - 1)
                    for j in range(1, n_fill + 1):
                        sj = round(sa + j * (gap / (n_fill + 1)), 3)
                        if s_start <= sj <= s_end:
                            cand_s.append(sj)
                cand_s.extend(grid_stations)
                cand_s.extend(end_stations)
                for s_val in cand_s:
                    if any(abs(s_val - es) < 0.78 * pitch for es in row_s):
                        continue
                    cx, cy = round(s_val * tx + (u_rf + side * off) * nx, 3), round(s_val * ty + (u_rf + side * off) * ny, 3)
                    if not _can_place_fence_via(cx, cy, ref_u=u_rf, side=side, nx=nx, ny=ny):
                        continue
                    patcher.add_stitching_via(cx, cy, net_name="GND", hole_diameter=hole_dia, via_diameter=via_dia)
                    existing_gnd_via_pts.append(Point(cx, cy))
                    added_via_coords.append((round(cx, 2), round(cy, 2)))
                    row_s.append(s_val)
            continue

        # Curved ARC paths: uniform arc-length sampling with strict up-front clearance checks
        for k in range(max(1, int(ls.length / pitch)) + 1):
            d = min(18.0 + k * pitch, ls.length - 12.0)
            if d <= 0 or d >= ls.length:
                continue
            base_pt, p_prev, p_next = ls.interpolate(d), ls.interpolate(max(0.0, d - 2.0)), ls.interpolate(min(ls.length, d + 2.0))
            seg_d = math.hypot(p_next.x - p_prev.x, p_next.y - p_prev.y)
            if seg_d < 1e-6:
                continue
            nx, ny = -(p_next.y - p_prev.y) / seg_d, (p_next.x - p_prev.x) / seg_d
            ref_u = base_pt.x * nx + base_pt.y * ny
            for side in (-1.0, 1.0):
                cx, cy = round(base_pt.x + side * base_offset * nx, 3), round(base_pt.y + side * base_offset * ny, 3)
                if not _can_place_fence_via(cx, cy, ref_u=ref_u, side=side, nx=nx, ny=ny):
                    continue
                patcher.add_stitching_via(cx, cy, net_name="GND", hole_diameter=hole_dia, via_diameter=via_dia)
                existing_gnd_via_pts.append(Point(cx, cy))
                added_via_coords.append((round(cx, 2), round(cy, 2)))

    if added_via_coords:
        actions.append(
            FixActionLog(
                action="ADD_STITCHING_VIAS",
                detail=f"沿射频走线两侧安全避让区新增 {len(added_via_coords)} 颗 SUTURE GND 缝合过孔 (间距 <= {pitch:.1f} mil)",
                metrics={"added_count": len(added_via_coords), "pitch_mil": round(pitch, 1)},
            )
        )

    # 3b. Auto-add symmetric GND return-path vias next to any RF layer-transition via
    return_vias_added = 0
    for rv in doc.net_vias(net_name):
        rp = Point(rv.center_x, rv.center_y)
        nearby_gnd = sum(1 for ep in existing_gnd_via_pts if rp.distance(ep) <= 45.0)
        if nearby_gnd >= 2:
            continue
        r_off = max(rv.via_diameter / 2.0 + via_r + min_clearance_mil + 2.0, 34.0)
        for angle_deg in (0, 180, 90, 270, 45, 225, 135, 315):
            if nearby_gnd >= 2:
                break
            rad = math.radians(angle_deg)
            cx = rv.center_x + r_off * math.cos(rad)
            cy = rv.center_y + r_off * math.sin(rad)
            cand = Point(cx, cy)
            cand_circle = cand.buffer(via_r)
            if board_poly is not None and not board_poly.buffer(-15.0).contains(cand_circle):
                continue
            if not all_pads_via_clr.is_empty and all_pads_via_clr.contains(cand):
                continue
            if not non_gnd_obstacles.is_empty and cand_circle.distance(non_gnd_obstacles) < min_clearance_mil:
                continue
            if any(cand.distance(ep) < (via_dia + 8.0) for ep in existing_gnd_via_pts):
                continue
            patcher.add_stitching_via(cx, cy, net_name="GND", hole_diameter=hole_dia, via_diameter=via_dia)
            existing_gnd_via_pts.append(cand)
            added_via_coords.append((round(cx, 2), round(cy, 2)))
            nearby_gnd += 1
            return_vias_added += 1

    if return_vias_added:
        actions.append(
            FixActionLog(
                action="ADD_RETURN_PATH_VIAS",
                detail=f"在射频换层过孔旁自动补全 {return_vias_added} 颗伴随 GND 回流地过孔",
                metrics={"added_return_vias": return_vias_added},
            )
        )

    # 3c. Auto-add compact board-edge GND shielding via fence when RF trace cruises close to board outline
    if doc.board_outline and any(d.code == "BOARD_EDGE_RADIATION_NO_FENCE" for d in before.defects):
        outline_segs = [
            LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            for ln in doc.board_outline
            if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 1.0
        ]
        if outline_segs:
            outline_geom = unary_union(outline_segs)
            fence_hole = 11.811  # 0.3 mm
            fence_dia = 19.685   # 0.5 mm compact JLCPCB via
            fence_r = fence_dia / 2.0
            fence_pitch = min(pitch, 60.0)
            edge_vias_added = 0
            for ls, w in final_rf_paths:
                if ls.length < 25.0:
                    continue
                n_pts = max(1, int(ls.length / fence_pitch))
                for k in range(n_pts + 1):
                    d_along = min(15.0 + k * fence_pitch, ls.length - 12.0)
                    if d_along <= 0 or d_along >= ls.length:
                        continue
                    base_pt = ls.interpolate(d_along)
                    edge_pt = nearest_points(outline_geom, base_pt)[0]
                    vx = edge_pt.x - base_pt.x
                    vy = edge_pt.y - base_pt.y
                    dist_c_edge = math.hypot(vx, vy)
                    if dist_c_edge < 1e-3:
                        continue
                    edge_clr = dist_c_edge - w / 2.0
                    if edge_clr < 33.5 or edge_clr > 68.0:
                        continue
                    d_min = w / 2.0 + min_clearance_mil + fence_r
                    d_max = dist_c_edge - 8.0 - fence_r
                    if d_max < d_min:
                        continue
                    d_mid = 0.5 * (d_min + d_max)
                    cx = base_pt.x + (vx / dist_c_edge) * d_mid
                    cy = base_pt.y + (vy / dist_c_edge) * d_mid
                    cand = Point(cx, cy)
                    cand_circle = cand.buffer(fence_r)
                    if board_poly is not None and not board_poly.buffer(-7.8).contains(cand_circle):
                        continue
                    if outline_geom.distance(cand_circle) < 7.8:
                        continue
                    if ant_keepout_poly is not None and ant_keepout_poly.buffer(8.0).intersects(cand_circle):
                        continue
                    if not all_pads_via_clr.is_empty and all_pads_via_clr.contains(cand):
                        continue
                    if not non_gnd_obstacles.is_empty and cand_circle.distance(non_gnd_obstacles) < min_clearance_mil:
                        continue
                    if any(cand.distance(ep) < (fence_dia + 8.0) for ep in existing_gnd_via_pts):
                        continue
                    patcher.add_stitching_via(
                        cx, cy, net_name="GND", hole_diameter=fence_hole, via_diameter=fence_dia
                    )
                    existing_gnd_via_pts.append(cand)
                    added_via_coords.append((round(cx, 2), round(cy, 2)))
                    edge_vias_added += 1

            if edge_vias_added:
                actions.append(
                    FixActionLog(
                        action="ADD_EDGE_SHIELD_VIAS",
                        detail=f"沿贴近板边的射频走线外侧自动补打 {edge_vias_added} 颗 0.3/0.5mm 板边 GND 屏蔽栅栏过孔",
                        metrics={"added_edge_shield_vias": edge_vias_added, "pitch_mil": round(fence_pitch, 1)},
                    )
                )

    # 4. Add Antenna Keepout REGION if missing
    if not before.has_antenna_keepout and ant_rect is not None:
        patcher.add_keepout_region(layer_id=primary_layer, rect_xywh=ant_rect, name="RF_ANT_KEEPOUT")
        actions.append(
            FixActionLog(
                action="ADD_ANT_KEEPOUT",
                detail="在天线辐射区添加原生禁铺铜/禁内电层 REGION (prohibitType=[5,7,8])",
                metrics={"rect_mil": list(ant_rect)},
            )
        )

    # 4b. Bridge L2 REF_GND_SPLIT discontinuities beneath RF trace (respecting newly added stitching/shunt vias!)
    br_res = bridge_ref_gnd_splits(doc, patcher, net_name, min_clearance_mil=min_clearance_mil, extra_via_pts=added_via_coords)
    if br_res.get("bridged_count"):
        actions.append(FixActionLog(action="BRIDGE_REF_GND_SPLIT", detail=f"桥接 {br_res['bridged_count']} 处 L2 地平面跨分割缝", metrics=br_res))

    # 4c. Chamfer any residual 90° corners on attached Bias-Tee stems and prune dangling non-antenna stubs
    from .router_astar import chamfer_90deg_bends

    stem_nets_u = find_rf_bias_stem_nets(doc, net_name) - {net_name.strip().upper()}
    stem_ids = {ln.id for ln in doc.lines.values() if (ln.net_name or "").strip().upper() in stem_nets_u}
    if stem_ids:
        chamfer_90deg_bends(doc, patcher, routed_line_ids=stem_ids)
    stub_res = prune_dangling_copper_stubs(doc, patcher)
    if stub_res.get("pruned_count"):
        pruned_stub_ids.extend(stub_res.get("pruned_line_ids") or [])
        actions.append(FixActionLog(action="PRUNE_DANGLING_STUBS", detail=f"清理 {stub_res['pruned_count']} 段悬空铜箔枝节", metrics=stub_res))

    # 5. Persist explicit physical stackup LAYER_PHYS into patched .epcb2 when specified
    if stackup_name and stackup_name in JLCPCB_STACKUPS:
        st_obj = JLCPCB_STACKUPS[stackup_name]
        tot_mil = (1.0 if "0410" in stackup_name else (1.2 if "12" in stackup_name else 1.6)) / MIL_TO_MM
        patcher.write_stackup_layer_phys(
            prepreg_h_mil=st_obj.prepreg_h_mm / MIL_TO_MM,
            er=st_obj.er,
            loss_tangent=st_obj.loss_tangent,
            material_label=stackup_name,
            total_board_mil=tot_mil,
        )

    out_epcb2 = patcher.write_to_project(output_project_dir)
    patched_doc = parse_epcb2(out_epcb2)
    after = analyze_rf_pcb(
        patched_doc,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        coplanar_gap_mil=coplanar_gap_mil,
    )
    drc = run_offline_geometric_drc(patched_doc, rf_net=net_name, min_clearance_mil=min_clearance_mil - 0.5)

    return FixSummary(
        output_epcb2=str(out_epcb2),
        before=before,
        after=after,
        offline_drc=drc,
        actions=actions,
        added_via_coords=added_via_coords,
        chamfered_vertices=chamfered_vertices,
        pruned_stub_ids=pruned_stub_ids,
    )
