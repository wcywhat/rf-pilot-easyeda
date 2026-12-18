"""Deterministic High-Speed Differential Pair (90Ω/100Ω) Analyzer & Collision-Safe Fixer.

Supports Case 3 (USB 2.0 90Ω / MIPI / HDMI 100Ω differential pairs):
- Measures actual edge-to-edge coupling spacing S and center-to-center pitch P between DP/DM.
- Evaluates Kirschning-Jansen (1984) Z0e, Z0o, and Z_diff.
- Computes P/N trace length skew (mil and ps).
- Detects L2 reference ground splits, 90° corners, and missing layer-transition GND return vias.
- Auto-fixes differential impedance by solving coupled width W (at fixed center pitch so S = P - W)
  and auto-places symmetric collision-safe SUTURE GND return-path vias next to every P/N transition via.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    build_layer_copper_geometry,
    is_ground_net_name,
    line_to_geometry,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, ArcPrimitive, LinePrimitive, PcbDocument, SafeEpcb2Patcher, parse_epcb2
from rf_pilot.physics.impedance import C0_MM_PER_NS, coupled_microstrip_impedance_mil
from rf_pilot.physics.stackups import (
    StackupPreset,
    resolve_adjacent_reference_and_local_stackup,
    resolve_stackup_with_source,
)
from .analyzer import DefectItem, _reference_layer_for, detect_sharp_corners
from .fixer import FixActionLog, OfflineDrcResult, _board_bounds_polygon, _build_foreign_obstacles


@dataclass
class DiffPairDiagnosis:
    project_name: str
    pos_net: str
    neg_net: str
    freq_ghz: float
    target_zdiff_ohm: float
    zdiff_tolerance_pct: float
    stackup_name: str
    stackup_source: str
    avg_width_mil: float
    avg_spacing_mil: float
    center_pitch_mil: float
    z0_even_ohm: float
    z0_odd_ohm: float
    z_diff_ohm: float
    z_diff_error_pct: float
    recommended_width_mil: float
    recommended_spacing_mil: float
    pos_length_mil: float
    neg_length_mil: float
    length_skew_mil: float
    length_skew_ps: float
    ref_gnd_coverage_pct: float
    split_count: int
    sharp_corner_count: int
    missing_return_via_count: int
    health_score: int
    defects: list[DefectItem] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class DiffPairFixSummary:
    output_epcb2: str
    before: DiffPairDiagnosis
    after: DiffPairDiagnosis
    offline_drc: OfflineDrcResult
    actions: list[FixActionLog] = field(default_factory=list)
    added_return_via_coords: list[tuple[float, float]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _measure_pair_geometry(
    pos_lines: list[LinePrimitive],
    neg_lines: list[LinePrimitive],
    pos_arcs: list[ArcPrimitive] | None = None,
    neg_arcs: list[ArcPrimitive] | None = None,
) -> tuple[float, float, float, float, float]:
    """Return (avg_width, avg_edge_spacing, center_pitch, pos_len, neg_len) in mil (LINE + ARC)."""
    p_arcs = pos_arcs or []
    n_arcs = neg_arcs or []
    pos_len = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in pos_lines) + sum(
        a.length_mil for a in p_arcs
    )
    neg_len = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in neg_lines) + sum(
        a.length_mil for a in n_arcs
    )
    all_prims: list[LinePrimitive | ArcPrimitive] = list(pos_lines) + list(neg_lines) + list(p_arcs) + list(n_arcs)
    avg_w = sum(p.width for p in all_prims) / max(len(all_prims), 1)

    spacings: list[float] = []
    for pl in pos_lines:
        p_seg = LineString([(pl.start_x, pl.start_y), (pl.end_x, pl.end_y)])
        same_layer_neg = [nl for nl in neg_lines if nl.layer_id == pl.layer_id]
        if not same_layer_neg:
            continue
        best_center_dist = min(
            p_seg.distance(LineString([(nl.start_x, nl.start_y), (nl.end_x, nl.end_y)]))
            for nl in same_layer_neg
        )
        edge_s = max(best_center_dist - avg_w, 2.0)
        if edge_s <= 30.0:
            spacings.append(edge_s)

    if spacings:
        spacings.sort()
        avg_s = spacings[len(spacings) // 2]  # median ignores uncoupled detour/trombone segments
    else:
        avg_s = 8.0
    pitch = avg_w + avg_s
    return avg_w, avg_s, pitch, pos_len, neg_len


def solve_diff_width_at_fixed_pitch(
    target_zdiff_ohm: float,
    center_pitch_mil: float,
    stackup: StackupPreset,
    freq_ghz: float = 0.48,
    min_spacing_mil: float = 4.5,
) -> tuple[float, float]:
    """Solve coupled width W (mil) keeping center-to-center pitch fixed (S = pitch - W >= min_spacing)."""
    lo = 3.5
    hi = max(lo + 0.5, center_pitch_mil - min_spacing_mil)
    for _ in range(48):
        mid_w = 0.5 * (lo + hi)
        s = max(center_pitch_mil - mid_w, min_spacing_mil)
        res = coupled_microstrip_impedance_mil(mid_w, s, stackup, freq_ghz=freq_ghz)
        if res.z_diff_ohm > target_zdiff_ohm:
            lo = mid_w  # wider W and smaller S -> lower Z_diff
        else:
            hi = mid_w
    w_sol = round(0.5 * (lo + hi), 2)
    s_sol = round(max(center_pitch_mil - w_sol, min_spacing_mil), 2)
    return w_sol, s_sol


def analyze_diff_pair(
    doc: PcbDocument,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
    zdiff_tolerance_pct: float = 10.0,
    max_skew_mil: float = 50.0,
) -> DiffPairDiagnosis:
    """Run deterministic High-Speed Differential Pair diagnosis."""
    resolution = resolve_stackup_with_source(doc, stackup_name)
    stackup: StackupPreset = resolution.stackup

    pos_lines = doc.net_lines(pos_net)
    neg_lines = doc.net_lines(neg_net)
    pos_arcs = doc.net_arcs(pos_net)
    neg_arcs = doc.net_arcs(neg_net)
    if (not pos_lines and not pos_arcs) or (not neg_lines and not neg_arcs):
        raise ValueError(f"Missing lines/arcs for differential pair ({pos_net}, {neg_net}) in {doc.source_path}")

    avg_w, avg_s, pitch, pos_len, neg_len = _measure_pair_geometry(pos_lines, neg_lines, pos_arcs, neg_arcs)
    cms = coupled_microstrip_impedance_mil(avg_w, avg_s, stackup, freq_ghz=freq_ghz)
    err_pct = abs(cms.z_diff_ohm - target_zdiff_ohm) / target_zdiff_ohm * 100.0
    rec_w, rec_s = solve_diff_width_at_fixed_pitch(target_zdiff_ohm, pitch, stackup, freq_ghz=freq_ghz)

    skew_mil = abs(pos_len - neg_len)
    # Signal propagation velocity v = c / sqrt(er_eff_odd) -> ps/mm = sqrt(er_eff_odd) / 0.2998
    skew_ps = (skew_mil * MIL_TO_MM) * math.sqrt(max(cms.er_eff_odd, 1.0)) / (C0_MM_PER_NS * 1e-3)

    defects: list[DefectItem] = []
    if resolution.warning:
        defects.append(DefectItem("STACKUP_UNSPECIFIED", "WARNING", resolution.warning))

    if err_pct > zdiff_tolerance_pct:
        defects.append(
            DefectItem(
                code="DIFF_IMPEDANCE_MISMATCH",
                severity="CRITICAL",
                message=(
                    f"差分对 ({pos_net}/{neg_net}) 当前线宽 {avg_w:.2f} mil、间距 {avg_s:.2f} mil -> "
                    f"Zdiff = {cms.z_diff_ohm:.1f}Ω (偏差 {err_pct:.1f}% > {zdiff_tolerance_pct}%, "
                    f"保持中心距 {pitch:.1f} mil 下推荐 W={rec_w:.2f} mil / S={rec_s:.2f} mil)"
                ),
                metrics={
                    "current_zdiff_ohm": round(cms.z_diff_ohm, 2),
                    "target_zdiff_ohm": target_zdiff_ohm,
                    "rec_width_mil": rec_w,
                    "rec_spacing_mil": rec_s,
                },
            )
        )

    if skew_mil > max_skew_mil:
        defects.append(
            DefectItem(
                code="DIFF_LENGTH_SKEW",
                severity="WARNING",
                message=(
                    f"差分对长度失配 {skew_mil:.1f} mil ({skew_ps:.1f} ps > {max_skew_mil:.0f} mil 红线): "
                    f"{pos_net}={pos_len:.1f} mil, {neg_net}={neg_len:.1f} mil"
                ),
                metrics={"skew_mil": round(skew_mil, 2), "skew_ps": round(skew_ps, 2)},
            )
        )

    # Check reference GND plane coverage under both P and N traces (LINE + ARC) with per-layer cache
    total_len = 0.0
    covered_len = 0.0
    split_count = 0
    ref_gnd_cache: dict[int, Any] = {}

    def _get_ref_gnd(lid: int) -> Any:
        if lid not in ref_gnd_cache:
            ref_gnd_cache[lid] = build_layer_any_ground_geometry(doc, lid)
        return ref_gnd_cache[lid]

    all_pair_prims: list[LinePrimitive | ArcPrimitive] = list(pos_lines) + list(neg_lines) + list(pos_arcs) + list(neg_arcs)
    weighted_zdiff = 0.0
    weighted_ze = 0.0
    weighted_zo = 0.0
    layer_impedances: dict[int, tuple[float, float]] = {}  # layer_id -> (local_h_mm, zdiff_ohm)

    for ln in all_pair_prims:
        if isinstance(ln, ArcPrimitive):
            ls = arc_to_linestring(ln)
            seg_len = ln.length_mil
        else:
            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            seg_len = ls.length
        if seg_len < 1e-3:
            continue
        total_len += seg_len
        ref_layer, local_st = resolve_adjacent_reference_and_local_stackup(
            doc,
            ln.layer_id,
            stackup,
            has_gnd_on_layer_fn=lambda lid: not _get_ref_gnd(lid).is_empty,
        )
        local_cms = coupled_microstrip_impedance_mil(avg_w, avg_s, local_st, freq_ghz=freq_ghz)
        weighted_zdiff += local_cms.z_diff_ohm * seg_len
        weighted_ze += local_cms.z0_even_ohm * seg_len
        weighted_zo += local_cms.z0_odd_ohm * seg_len
        layer_impedances[ln.layer_id] = (round(local_st.prepreg_h_mm, 4), round(local_cms.z_diff_ohm, 2))

        ref_gnd = _get_ref_gnd(ref_layer)
        if ref_gnd.is_empty:
            split_count += 1
            lname = doc.layers[ref_layer].layer_name if ref_layer in doc.layers else f"L{ref_layer}"
            defects.append(
                DefectItem(
                    code="REF_GND_SPLIT",
                    severity="CRITICAL",
                    message=(
                        f"差分线 {ln.net_name} ({ln.id}, L{ln.layer_id}) 物理紧邻参考层 L{ref_layer}({lname}) 无 GND 参考铜皮！"
                        f"实际回流跨至远层 (局部等效介质 H={local_st.prepreg_h_mm:.3f}mm -> 该层局部 Zdiff={local_cms.z_diff_ohm:.1f}Ω)"
                    ),
                    location_mil=((ln.start_x + ln.end_x) / 2.0, (ln.start_y + ln.end_y) / 2.0),
                )
            )
        else:
            inter = ls.intersection(ref_gnd)
            cov_ratio = (inter.length / ls.length) if ls.length > 1e-6 else 1.0
            cov_len = min(1.0, cov_ratio) * seg_len
            covered_len += cov_len
            if seg_len - cov_len > 2.0:
                split_count += 1
                defects.append(
                    DefectItem(
                        code="REF_GND_SPLIT",
                        severity="CRITICAL",
                        message=f"差分线 {ln.net_name} ({ln.id}) 在紧邻参考层 L{ref_layer} 上存在跨分割 ({seg_len - cov_len:.1f} mil)",
                        location_mil=((ln.start_x + ln.end_x) / 2.0, (ln.start_y + ln.end_y) / 2.0),
                    )
                )

    if total_len > 0 and (len(layer_impedances) > 1 or abs(weighted_zdiff / total_len - cms.z_diff_ohm) > 0.2):
        eff_zdiff = weighted_zdiff / total_len
        eff_ze = weighted_ze / total_len
        eff_zo = weighted_zo / total_len
        err_pct = abs(eff_zdiff - target_zdiff_ohm) / target_zdiff_ohm * 100.0
        # Update mismatch defect if layer transition shifted average Zdiff meaningfully
        defects = [d for d in defects if d.code != "DIFF_IMPEDANCE_MISMATCH"]
        if err_pct > zdiff_tolerance_pct or any(
            abs(zd - target_zdiff_ohm) / target_zdiff_ohm * 100.0 > zdiff_tolerance_pct
            for _, zd in layer_impedances.values()
        ):
            layer_desc = ", ".join(f"L{lid}: H={hm}mm/Zdiff={zd}Ω" for lid, (hm, zd) in sorted(layer_impedances.items()))
            defects.insert(
                1 if (defects and defects[0].code == "STACKUP_UNSPECIFIED") else 0,
                DefectItem(
                    code="DIFF_IMPEDANCE_MISMATCH",
                    severity="CRITICAL",
                    message=(
                        f"差分对 ({pos_net}/{neg_net}) 跨层加权 Zdiff = {eff_zdiff:.1f}Ω (分层的局部阻抗: {layer_desc}; "
                        f"主层保持中心距 {pitch:.1f} mil 下推荐 W={rec_w:.2f} mil / S={rec_s:.2f} mil)"
                    ),
                    metrics={
                        "current_zdiff_ohm": round(eff_zdiff, 2),
                        "per_layer_zdiff": {str(k): v[1] for k, v in layer_impedances.items()},
                        "target_zdiff_ohm": target_zdiff_ohm,
                        "rec_width_mil": rec_w,
                        "rec_spacing_mil": rec_s,
                    },
                ),
            )
    else:
        eff_zdiff = cms.z_diff_ohm
        eff_ze = cms.z0_even_ohm
        eff_zo = cms.z0_odd_ohm

    ref_cov_pct = min(100.0, (covered_len / total_len * 100.0)) if total_len > 0 else 100.0

    corners = detect_sharp_corners(pos_lines) + detect_sharp_corners(neg_lines)
    for c in corners:
        bend_label = "直角拐弯" if c.interior_angle_deg >= 80.0 else "锐角拐弯"
        defects.append(
            DefectItem(
                code="SHARP_CORNER_90",
                severity="WARNING",
                message=f"差分线在 ({c.vertex[0]:.1f}, {c.vertex[1]:.1f}) 处存在 {c.interior_angle_deg}° {bend_label}",
                location_mil=c.vertex,
            )
        )

    # Check accompanying GND return-path vias next to every P/N layer-transition via
    pair_vias = doc.net_vias(pos_net) + doc.net_vias(neg_net)
    gnd_via_pts = [Point(v.center_x, v.center_y) for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    missing_ret = 0
    for pv in pair_vias:
        rp = Point(pv.center_x, pv.center_y)
        nearest = min((rp.distance(gp) for gp in gnd_via_pts), default=float("inf"))
        if nearest > 55.0:
            missing_ret += 1
            defects.append(
                DefectItem(
                    code="MISSING_RETURN_VIA",
                    severity="CRITICAL",
                    message=(
                        f"差分换层过孔 {pv.net_name} ({pv.center_x:.1f}, {pv.center_y:.1f}) "
                        f"周围 55 mil 内缺少伴随 GND 回流地过孔"
                    ),
                    location_mil=(pv.center_x, pv.center_y),
                )
            )

    score = 100.0
    score -= min(35.0, err_pct * 0.7)
    score -= min(20.0, (100.0 - ref_cov_pct) * 0.7)
    score -= min(20.0, missing_ret * 10.0)
    score -= min(15.0, max(0.0, skew_mil - max_skew_mil) * 0.25)
    score -= min(10.0, len(corners) * 5.0)
    health_score = max(0, min(100, int(round(score))))

    return DiffPairDiagnosis(
        project_name=doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        zdiff_tolerance_pct=zdiff_tolerance_pct,
        stackup_name=stackup.name,
        stackup_source=resolution.source,
        avg_width_mil=round(avg_w, 2),
        avg_spacing_mil=round(avg_s, 2),
        center_pitch_mil=round(pitch, 2),
        z0_even_ohm=round(eff_ze, 2),
        z0_odd_ohm=round(eff_zo, 2),
        z_diff_ohm=round(eff_zdiff, 2),
        z_diff_error_pct=round(err_pct, 2),
        recommended_width_mil=rec_w,
        recommended_spacing_mil=rec_s,
        pos_length_mil=round(pos_len, 2),
        neg_length_mil=round(neg_len, 2),
        length_skew_mil=round(skew_mil, 2),
        length_skew_ps=round(skew_ps, 2),
        ref_gnd_coverage_pct=round(ref_cov_pct, 2),
        split_count=split_count,
        sharp_corner_count=len(corners),
        missing_return_via_count=missing_ret,
        health_score=health_score,
        defects=defects,
    )


def apply_diff_pair_optimization(
    doc: PcbDocument,
    output_project_dir: str | Path,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
    min_clearance_mil: float = 5.5,
) -> DiffPairFixSummary:
    """Tune differential pair trace widths to target 90Ω/100Ω and add missing GND return-path vias."""
    before = analyze_diff_pair(
        doc,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    )
    patcher = SafeEpcb2Patcher(doc)
    actions: list[FixActionLog] = []

    target_w = before.recommended_width_mil
    pair_lines = doc.net_lines(pos_net) + doc.net_lines(neg_net)
    pair_arcs = doc.net_arcs(pos_net) + doc.net_arcs(neg_net)

    # Pre-build per-layer third-party foreign obstacles + partner-net centerlines for collision-safe clamping
    foreign_by_layer: dict[int, Any] = {}
    partner_center_by_net_layer: dict[tuple[str, int], Any] = {}
    for layer_id in {p.layer_id for p in pair_lines} | {a.layer_id for a in pair_arcs}:
        foreign_by_layer[layer_id] = _build_foreign_obstacles(
            doc, ignore_nets={pos_net, neg_net}, layer_id=layer_id
        )
        for net_n in (pos_net, neg_net):
            segs = [
                LineString([(l.start_x, l.start_y), (l.end_x, l.end_y)])
                for l in doc.net_lines(net_n, layer_id=layer_id)
            ] + [arc_to_linestring(a) for a in doc.net_arcs(net_n, layer_id=layer_id)]
            partner_center_by_net_layer[(net_n, layer_id)] = unary_union(segs) if segs else Polygon()

    def _safe_diff_width(seg_ls: LineString, net_name: str, layer_id: int, orig_w: float) -> float:
        safe_w = target_w
        f_obs = foreign_by_layer.get(layer_id)
        if f_obs is not None and not f_obs.is_empty:
            max_allow_foreign = 2.0 * (seg_ls.distance(f_obs) - min_clearance_mil)
            if max_allow_foreign < safe_w:
                safe_w = max(orig_w, round(max(4.0, max_allow_foreign), 2))
        partner_net = neg_net if net_name == pos_net else pos_net
        p_center = partner_center_by_net_layer.get((partner_net, layer_id))
        if p_center is not None and not p_center.is_empty:
            # Both P and N widen symmetrically -> center_dist - W >= min_clearance_mil
            max_allow_pair = seg_ls.distance(p_center) - min_clearance_mil
            if max_allow_pair < safe_w:
                safe_w = max(orig_w, round(max(4.0, max_allow_pair), 2))
        return safe_w

    updated_count = 0
    clamped_count = 0
    for ln in pair_lines:
        if ln.locked:
            continue
        seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        safe_w = _safe_diff_width(seg_ls, ln.net_name, ln.layer_id, ln.width)
        if safe_w < target_w - 0.1:
            clamped_count += 1
        if abs(ln.width - safe_w) > 0.2:
            patcher.update_line(ln, width=round(safe_w, 4))
            updated_count += 1
    for arc in pair_arcs:
        if arc.locked:
            continue
        safe_w = _safe_diff_width(arc_to_linestring(arc), arc.net_name, arc.layer_id, arc.width)
        if safe_w < target_w - 0.1:
            clamped_count += 1
        if abs(arc.width - safe_w) > 0.2:
            patcher.update_arc(arc, width=round(safe_w, 4))
            updated_count += 1
    if updated_count:
        actions.append(
            FixActionLog(
                action="TUNE_DIFF_WIDTH",
                detail=(
                    f"同步调整差分对 ({pos_net}/{neg_net}) 共 {updated_count} 段线宽 "
                    f"{before.avg_width_mil:.2f} -> {target_w:.2f} mil (间距 {before.recommended_spacing_mil:.2f} mil, 目标 {target_zdiff_ohm}Ω)"
                ),
                metrics={"updated_segments": updated_count, "new_width_mil": target_w},
            )
        )

    # Auto-add symmetric GND return-path vias next to every P/N layer-transition via
    via_dia = 23.622
    hole_dia = 11.811
    via_r = via_dia / 2.0
    board_poly = _board_bounds_polygon(doc)
    non_gnd_obs = unary_union(
        [
            g
            for g in (
                _build_foreign_obstacles(doc, ignore_nets={"GND"}, layer_id=1),
                _build_foreign_obstacles(doc, ignore_nets={"GND"}, layer_id=2),
            )
            if not g.is_empty
        ]
    )
    existing_gnd_pts = [Point(v.center_x, v.center_y) for v in doc.net_vias("GND")]
    added_coords: list[tuple[float, float]] = []

    for pv in doc.net_vias(pos_net) + doc.net_vias(neg_net):
        rp = Point(pv.center_x, pv.center_y)
        if any(rp.distance(gp) <= 50.0 for gp in existing_gnd_pts):
            continue
        r_off = max(pv.via_diameter / 2.0 + via_r + min_clearance_mil + 3.0, 34.0)
        for angle_deg in (90, 270, 0, 180, 45, 225, 135, 315):
            rad = math.radians(angle_deg)
            cx = pv.center_x + r_off * math.cos(rad)
            cy = pv.center_y + r_off * math.sin(rad)
            cand = Point(cx, cy)
            cand_c = cand.buffer(via_r)
            if board_poly is not None and not board_poly.buffer(-15.0).contains(cand_c):
                continue
            if not non_gnd_obs.is_empty and cand_c.distance(non_gnd_obs) < min_clearance_mil:
                continue
            if any(cand.distance(ep) < (via_dia + 8.0) for ep in existing_gnd_pts):
                continue
            patcher.add_stitching_via(cx, cy, net_name="GND", hole_diameter=hole_dia, via_diameter=via_dia)
            existing_gnd_pts.append(cand)
            added_coords.append((round(cx, 2), round(cy, 2)))
            break

    if added_coords:
        actions.append(
            FixActionLog(
                action="ADD_DIFF_RETURN_VIAS",
                detail=f"在差分对换层过孔旁安全避让区自动补齐 {len(added_coords)} 颗 SUTURE GND 回流地过孔",
                metrics={"added_count": len(added_coords)},
            )
        )

    out_epcb2 = patcher.write_to_project(output_project_dir)
    patched = parse_epcb2(out_epcb2)
    after = analyze_diff_pair(
        patched,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    )

    # Offline clearance verification for both P/N nets and newly added GND return vias
    violations: list[str] = []
    for net in (pos_net, neg_net):
        for ln in patched.net_lines(net):
            obs = _build_foreign_obstacles(patched, ignore_nets={net}, layer_id=ln.layer_id)
            if not obs.is_empty:
                d = line_to_geometry(ln).distance(obs)
                if d < 4.0:
                    violations.append(f"{net} line {ln.id} clearance {d:.2f} mil < 4.0 mil")
    non_gnd_after = unary_union(
        [
            g
            for g in (
                _build_foreign_obstacles(patched, ignore_nets={"GND"}, layer_id=1),
                _build_foreign_obstacles(patched, ignore_nets={"GND"}, layer_id=2),
            )
            if not g.is_empty
        ]
    )
    for v in patched.net_vias("GND"):
        if not v.is_stitching:
            continue
        if not non_gnd_after.is_empty:
            d = via_to_geometry(v).distance(non_gnd_after)
            if d < min_clearance_mil - 0.5:
                violations.append(f"Return via {v.id} clearance {d:.2f} mil < {min_clearance_mil - 0.5} mil")

    drc = OfflineDrcResult(passed=len(violations) == 0, violation_count=len(violations), violations=violations)
    return DiffPairFixSummary(
        output_epcb2=str(out_epcb2),
        before=before,
        after=after,
        offline_drc=drc,
        actions=actions,
        added_return_via_coords=added_coords,
    )
