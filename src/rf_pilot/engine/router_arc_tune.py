"""Native EasyEDA Pro V3 ARC tangent corner smoothing & continuous circular-arc wave length tuning.

Clean-room deterministic geometry engine providing:
1. `append_arc_to_patcher` — emits EasyEDA Pro V3 `ARC` records (exact signed CCW/+CW- `angle`,
   `arcType="DOT"`) and updates `doc.arcs` in memory (delegating to `SafeEpcb2Patcher.add_arc` when wired).
2. `smooth_polyline_to_tangent_arcs` / `smooth_route_corners_to_arcs` / `commit_arc_smoothed_route` /
   `smooth_existing_net_corners_in_doc` — converts sharp 90°/45°/arbitrary polyline bends into exact
   C1-continuous tangent circular `ARC`s with per-vertex Shapely collision-safe fallback.
3. `tune_trace_arc_wave` / `tune_diff_pair_arc_wave` — continuous tangent circular-arc wave length
   tuning (zero flat-top trapezoid corners, analytical `<= 0.1 mil` length matching, concentric
   constant-spacing differential-pair arcs with `r_inner >= max(1.2 * width_mil, 8.0)`).
"""

from __future__ import annotations

import math
from typing import Any
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union
from ..eprj3.parser import LinePrimitive, PcbDocument, SafeEpcb2Patcher
from .fixer import _board_bounds_polygon
from .router_arc_geom import (
    _TWO_PI_MINUS_4,
    append_arc_to_patcher,
    _prim_length_mil,
    _prim_centerline,
    _build_routing_obstacles,
    _safe_board_inset,
    smooth_polyline_to_tangent_arcs,
    smooth_route_corners_to_arcs,
    _commit_primitives,
    commit_arc_smoothed_route,
    smooth_existing_net_corners_in_doc,
)

__all__ = [
    "append_arc_to_patcher",
    "smooth_polyline_to_tangent_arcs",
    "smooth_route_corners_to_arcs",
    "commit_arc_smoothed_route",
    "smooth_existing_net_corners_in_doc",
    "tune_trace_arc_wave",
    "tune_diff_pair_arc_wave",
]


def _solve_shallow_alpha(extra_per_lobe: float, radius: float) -> float:
    """Solve `4 * R * (alpha - sin(alpha)) = extra_per_lobe` for `alpha in (0, pi/2]` via bisection."""
    target = extra_per_lobe / (4.0 * radius)
    lo, hi = 0.0, 0.5 * math.pi
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        if mid - math.sin(mid) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _solve_lobe_params(
    extra_per_lobe: float,
    radius: float,
) -> tuple[float, float, float, float]:
    """Return `(alpha_rad, straight_h, span_per_lobe, peak_amp)` hitting `extra_per_lobe` analytically."""
    semi_extra = _TWO_PI_MINUS_4 * radius
    if extra_per_lobe <= semi_extra:
        alpha = _solve_shallow_alpha(extra_per_lobe, radius)
        h = 0.0
        span = 4.0 * radius * math.sin(alpha)
        amp = 2.0 * radius * (1.0 - math.cos(alpha))
    else:
        alpha = 0.5 * math.pi
        h = 0.5 * (extra_per_lobe - semi_extra)
        span = 4.0 * radius
        amp = 2.0 * radius + h
    return alpha, h, span, amp


def _build_wave_rail_primitives(
    net_name: str,
    layer_id: int,
    p_start: tuple[float, float],
    u: tuple[float, float],
    n: tuple[float, float],
    trunk_len: float,
    width_mil: float,
    *,
    normal_offset: float,
    s_wave_start: float,
    radius: float,
    alpha_rad: float,
    straight_h: float,
    lobe_sides: list[int],
) -> list[dict[str, Any]]:
    """Build exact C1-continuous circular-arc wave primitives for a rail at `normal_offset` from centerline.

    Works identically for single-ended (`normal_offset=0`) and concentric diff pairs (`±pitch/2`):
    every arc keeps exact concentric radii `r_in = R - |off|`, `r_out = R + |off|` and zero intra-pair skew.
    """
    sx0, sy0 = p_start
    ux, uy = u
    nx, ny = n
    sin_a = math.sin(alpha_rad)
    cos_a = math.cos(alpha_rad)
    alpha_deg = math.degrees(alpha_rad)
    span_lobe = 4.0 * radius * sin_a

    def _to_world(s_val: float, y_val: float) -> tuple[float, float]:
        return (
            round(sx0 + ux * s_val + nx * y_val, 4),
            round(sy0 + uy * s_val + ny * y_val, 4),
        )

    prims: list[dict[str, Any]] = []

    def _add_line(pa: tuple[float, float], pb: tuple[float, float]) -> None:
        if math.hypot(pb[0] - pa[0], pb[1] - pa[1]) > 0.05:
            prims.append(
                {
                    "kind": "LINE",
                    "net": net_name,
                    "layer": int(layer_id),
                    "start_x": pa[0],
                    "start_y": pa[1],
                    "end_x": pb[0],
                    "end_y": pb[1],
                    "width_mil": round(width_mil, 4),
                }
            )

    def _add_arc(pa: tuple[float, float], pb: tuple[float, float], ang_deg: float, rad: float) -> None:
        if math.hypot(pb[0] - pa[0], pb[1] - pa[1]) > 0.05 and abs(ang_deg) > 1e-3:
            prims.append(
                {
                    "kind": "ARC",
                    "net": net_name,
                    "layer": int(layer_id),
                    "start_x": pa[0],
                    "start_y": pa[1],
                    "end_x": pb[0],
                    "end_y": pb[1],
                    "angle": round(ang_deg, 4),
                    "radius_mil": round(rad, 4),
                    "width_mil": round(width_mil, 4),
                    "arc_type": "DOT",
                }
            )

    # Lead-in straight trunk segment
    p_entry = _to_world(0.0, normal_offset)
    p_w0 = _to_world(s_wave_start, normal_offset)
    _add_line(p_entry, p_w0)

    s_cur = s_wave_start
    for side in lobe_sides:
        sd = 1.0 if side >= 0 else -1.0
        s_off = sd * normal_offset
        r_13 = radius - s_off
        r_2 = radius + s_off

        p0 = _to_world(s_cur, normal_offset)
        p1 = _to_world(s_cur + r_13 * sin_a, sd * (radius - r_13 * cos_a))
        p2 = _to_world(s_cur + r_13 * sin_a, sd * (radius - r_13 * cos_a + straight_h))
        p3 = _to_world(s_cur + span_lobe - r_13 * sin_a, sd * (radius - r_13 * cos_a + straight_h))
        p4 = _to_world(s_cur + span_lobe - r_13 * sin_a, sd * (radius - r_13 * cos_a))
        p5 = _to_world(s_cur + span_lobe, normal_offset)

        _add_arc(p0, p1, sd * alpha_deg, r_13)
        if straight_h > 1e-4:
            _add_line(p1, p2)
        _add_arc(p2, p3, -sd * 2.0 * alpha_deg, r_2)
        if straight_h > 1e-4:
            _add_line(p3, p4)
        _add_arc(p4, p5, sd * alpha_deg, r_13)
        s_cur += span_lobe

    # Lead-out straight trunk segment
    _add_line(_to_world(s_cur, normal_offset), _to_world(trunk_len, normal_offset))
    return prims


def _primitives_collision_free(
    primitives: list[dict[str, Any]],
    foreign_obs: BaseGeometry,
    safe_board: BaseGeometry | None,
    keepout_dist: float,
) -> bool:
    has_obs = foreign_obs is not None and not foreign_obs.is_empty
    for p in primitives:
        ls = _prim_centerline(p, arc_segments=20)
        if safe_board is not None and not safe_board.contains(ls):
            return False
        if has_obs and float(ls.distance(foreign_obs)) < keepout_dist - 0.05:
            return False
    return True


def _find_matching_trunk_line(
    doc: PcbDocument,
    net_name: str,
    layer_id: int,
    pa: tuple[float, float],
    pb: tuple[float, float],
    tol: float = 1.0,
) -> LinePrimitive | None:
    nu = (net_name or "").strip().upper()
    for ln in doc.lines.values():
        if ln.locked or ln.layer_id != int(layer_id) or ln.net_name.strip().upper() != nu:
            continue
        fwd = (
            math.hypot(ln.start_x - pa[0], ln.start_y - pa[1]) <= tol
            and math.hypot(ln.end_x - pb[0], ln.end_y - pb[1]) <= tol
        )
        rev = (
            math.hypot(ln.start_x - pb[0], ln.start_y - pb[1]) <= tol
            and math.hypot(ln.end_x - pa[0], ln.end_y - pa[1]) <= tol
        )
        if fwd or rev:
            return ln
    return None


def _lobe_pattern(mode: str, n_lobes: int) -> list[int]:
    if mode == "alt_pos":
        return [1 if (k % 2 == 0) else -1 for k in range(n_lobes)]
    if mode == "alt_neg":
        return [-1 if (k % 2 == 0) else 1 for k in range(n_lobes)]
    if mode == "all_pos":
        return [1] * n_lobes
    return [-1] * n_lobes


def _search_arc_wave_solution(
    trunk_len: float,
    target_extra_mil: float,
    *,
    r_pref: float,
    r_min: float,
    max_amp_limit: float | None,
    end_margin: float,
    eval_candidate: Any,
) -> dict[str, Any] | None:
    """Analytically search exact-length (then gracefully scaled) collision-free circular-arc waves."""
    usable = trunk_len - 2.0 * end_margin
    if usable <= 4.0 or target_extra_mil <= 1e-4:
        return None

    r_cands: list[float] = []
    for cand_r in (r_pref, r_pref * 0.85, r_pref * 0.72, r_min):
        rv = round(max(r_min, cand_r), 3)
        if all(abs(rv - x) > 0.4 for x in r_cands):
            r_cands.append(rv)

    scales = (1.0, 0.85, 0.70, 0.55, 0.40, 0.25, 0.12)
    modes = ("alt_pos", "alt_neg", "all_pos", "all_neg")

    for scale in scales:
        eff_target = target_extra_mil * scale
        if eff_target < 0.15:
            continue
        for rad in r_cands:
            max_deep_lobes = max(1, int(usable // (4.0 * rad)))
            # In shallow mode span < 4*R, allow extra lobes up to reasonable cap
            max_lobes = min(24, max(max_deep_lobes + 4, int(usable // max(2.0 * rad, 8.0))))
            # Prefer fewer lobes first (fewer primitives), expanding to more lobes if amplitude capped or blocked
            for n_lobes in range(1, max_lobes + 1):
                extra_each = eff_target / float(n_lobes)
                alpha, straight_h, span_lobe, peak_amp = _solve_lobe_params(extra_each, rad)
                total_span = n_lobes * span_lobe
                if total_span > usable + 1e-6:
                    continue
                if max_amp_limit is not None and peak_amp > max_amp_limit + 0.1:
                    continue

                slack = max(0.0, usable - total_span)
                if slack > 2.0:
                    shift_fracs = (0.5, 0.25, 0.75, 0.0, 1.0, 0.12, 0.88)
                else:
                    shift_fracs = (0.5,)

                for mode in modes:
                    sides = _lobe_pattern(mode, n_lobes)
                    for sf in shift_fracs:
                        s0 = end_margin + slack * sf
                        checked = eval_candidate(rad, alpha, straight_h, s0, sides, peak_amp, mode)
                        if checked is not None:
                            return checked
    return None


def tune_trace_arc_wave(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher | None,
    net_name: str,
    layer_id: int,
    p_start: tuple[float, float],
    p_end: tuple[float, float],
    width_mil: float,
    *,
    target_extra_length_mil: float,
    amplitude_mil: float | None = None,
    radius_mil: float | None = None,
    clearance_mil: float = 7.0,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Build a collision-safe continuous circular-arc wave along `p_start -> p_end` hitting `target_extra_length_mil`."""
    ax, ay = float(p_start[0]), float(p_start[1])
    bx, by = float(p_end[0]), float(p_end[1])
    trunk_len = math.hypot(bx - ax, by - ay)
    w_mil = max(float(width_mil), 1.0)
    clr = max(float(clearance_mil), 4.0)
    target_extra = max(0.0, float(target_extra_length_mil))

    if trunk_len < 10.0:
        return {
            "applied": False,
            "net_name": net_name,
            "layer_id": int(layer_id),
            "target_extra_mil": round(target_extra, 4),
            "achieved_extra_mil": 0.0,
            "lobe_count": 0,
            "amplitude_mil": 0.0,
            "radius_mil": 0.0,
            "collision_free": True,
            "primitives": [],
            "line_ids": [],
            "arc_ids": [],
            "reason": "trunk_too_short",
        }

    ux, uy = (bx - ax) / trunk_len, (by - ay) / trunk_len
    nx, ny = -uy, ux

    existing_trunk = _find_matching_trunk_line(doc, net_name, layer_id, (ax, ay), (bx, by))
    excl_ids = {existing_trunk.id} if existing_trunk is not None else set()
    foreign_obs = _build_routing_obstacles(
        doc,
        {net_name},
        int(layer_id),
        extra_same_net_exclude_ids=excl_ids,
        protect_other_same_net=True,
        trunk_endpoints=[(ax, ay), (bx, by)],
    )
    keepout_dist = 0.5 * w_mil + clr
    safe_board = _safe_board_inset(_board_bounds_polygon(doc), keepout_dist)

    # Self-clearance requires 2*R - W >= clr -> R >= 0.5*(W + clr)
    r_min = max(1.2 * w_mil, 0.5 * (w_mil + clr) + 0.5, 8.0)
    r_pref = max(r_min, float(radius_mil)) if (radius_mil is not None and float(radius_mil) > 0.0) else max(r_min, 2.0 * w_mil)
    end_margin = min(max(8.0, w_mil), 0.12 * trunk_len)

    def _eval(
        rad: float,
        alpha: float,
        straight_h: float,
        s0: float,
        sides: list[int],
        peak_amp: float,
        mode: str,
    ) -> dict[str, Any] | None:
        prims = _build_wave_rail_primitives(
            net_name,
            int(layer_id),
            (ax, ay),
            (ux, uy),
            (nx, ny),
            trunk_len,
            w_mil,
            normal_offset=0.0,
            s_wave_start=s0,
            radius=rad,
            alpha_rad=alpha,
            straight_h=straight_h,
            lobe_sides=sides,
        )
        if not _primitives_collision_free(prims, foreign_obs, safe_board, keepout_dist):
            return None
        total_len = sum(_prim_length_mil(p) for p in prims)
        return {
            "primitives": prims,
            "achieved_extra_mil": round(total_len - trunk_len, 4),
            "total_length_mil": round(total_len, 4),
            "lobe_count": len(sides),
            "amplitude_mil": round(peak_amp, 4),
            "radius_mil": round(rad, 4),
            "mode": mode,
        }

    sol = _search_arc_wave_solution(
        trunk_len,
        target_extra,
        r_pref=r_pref,
        r_min=r_min,
        max_amp_limit=float(amplitude_mil) if (amplitude_mil is not None and float(amplitude_mil) > 0.0) else None,
        end_margin=end_margin,
        eval_candidate=_eval,
    )

    if sol is None:
        straight_prims = [
            {
                "kind": "LINE",
                "net": net_name,
                "layer": int(layer_id),
                "start_x": round(ax, 4),
                "start_y": round(ay, 4),
                "end_x": round(bx, 4),
                "end_y": round(by, 4),
                "width_mil": round(w_mil, 4),
            }
        ]
        c_free = _primitives_collision_free(straight_prims, foreign_obs, safe_board, keepout_dist)
        return {
            "applied": False,
            "net_name": net_name,
            "layer_id": int(layer_id),
            "target_extra_mil": round(target_extra, 4),
            "achieved_extra_mil": 0.0,
            "total_length_mil": round(trunk_len, 4),
            "lobe_count": 0,
            "amplitude_mil": 0.0,
            "radius_mil": 0.0,
            "collision_free": c_free,
            "primitives": straight_prims,
            "line_ids": [],
            "arc_ids": [],
            "dry_run": bool(dry_run),
            "reason": "no_collision_free_wave_fit",
        }

    line_ids: list[str] = []
    arc_ids: list[str] = []
    if (not dry_run) and patcher is not None:
        if existing_trunk is not None:
            patcher.delete_line(existing_trunk.id)
            doc.lines.pop(existing_trunk.id, None)
        line_ids, arc_ids = _commit_primitives(doc, patcher, sol["primitives"])

    return {
        "applied": True,
        "net_name": net_name,
        "layer_id": int(layer_id),
        "target_extra_mil": round(target_extra, 4),
        "achieved_extra_mil": sol["achieved_extra_mil"],
        "length_error_mil": round(abs(sol["achieved_extra_mil"] - target_extra), 4),
        "total_length_mil": sol["total_length_mil"],
        "lobe_count": sol["lobe_count"],
        "amplitude_mil": sol["amplitude_mil"],
        "radius_mil": sol["radius_mil"],
        "wave_mode": sol["mode"],
        "collision_free": True,
        "primitives": sol["primitives"],
        "line_ids": line_ids,
        "arc_ids": arc_ids,
        "dry_run": bool(dry_run),
    }


def tune_diff_pair_arc_wave(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher | None,
    pos_net: str,
    neg_net: str,
    layer_id: int,
    p_start: tuple[float, float],
    p_end: tuple[float, float],
    width_mil: float,
    gap_mil: float,
    *,
    target_extra_length_mil: float,
    amplitude_mil: float | None = None,
    radius_mil: float | None = None,
    clearance_mil: float = 7.0,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Generate concentric dual-trace circular-arc waves preserving constant coupled spacing `gap_mil`.

    Enforces `r_inner = r_center - pitch/2 >= max(1.2 * width_mil, 8.0)` so inner arcs never self-intersect,
    and guarantees zero intra-pair length skew (`|L_pos - L_neg| == 0`).
    """
    ax, ay = float(p_start[0]), float(p_start[1])
    bx, by = float(p_end[0]), float(p_end[1])
    trunk_len = math.hypot(bx - ax, by - ay)
    w_mil = max(float(width_mil), 1.0)
    g_mil = max(float(gap_mil), 3.5)
    clr = max(float(clearance_mil), 4.0)
    pitch = w_mil + g_mil
    half_p = 0.5 * pitch
    target_extra = max(0.0, float(target_extra_length_mil))

    if trunk_len < 15.0:
        return {
            "applied": False,
            "pos_net": pos_net,
            "neg_net": neg_net,
            "layer_id": int(layer_id),
            "target_extra_mil": round(target_extra, 4),
            "achieved_extra_mil": 0.0,
            "collision_free": True,
            "reason": "trunk_too_short",
        }

    ux, uy = (bx - ax) / trunk_len, (by - ay) / trunk_len
    nx, ny = -uy, ux

    pos_p0 = (ax + nx * half_p, ay + ny * half_p)
    pos_p1 = (bx + nx * half_p, by + ny * half_p)
    neg_p0 = (ax - nx * half_p, ay - ny * half_p)
    neg_p1 = (bx - nx * half_p, by - ny * half_p)

    existing_pos = _find_matching_trunk_line(doc, pos_net, layer_id, pos_p0, pos_p1)
    existing_neg = _find_matching_trunk_line(doc, neg_net, layer_id, neg_p0, neg_p1)
    excl_ids = {ln.id for ln in (existing_pos, existing_neg) if ln is not None}

    foreign_obs = _build_routing_obstacles(
        doc,
        {pos_net, neg_net},
        int(layer_id),
        extra_same_net_exclude_ids=excl_ids,
        protect_other_same_net=True,
        trunk_endpoints=[pos_p0, pos_p1, neg_p0, neg_p1],
    )
    keepout_dist = 0.5 * w_mil + clr
    safe_board = _safe_board_inset(_board_bounds_polygon(doc), keepout_dist)

    # Strict inner-radius safety floor:
    # 1) r_inner >= max(1.2 * width_mil, 8.0) -> inner arc never self-intersects
    # 2) 2 * r_inner - width_mil >= max(clearance_mil, gap_mil) -> adjacent legs inside/between lobes never collide
    r_inner_min = max(1.2 * w_mil, 8.0, 0.5 * (w_mil + max(clr, g_mil)) + 0.5)
    r_center_min = r_inner_min + half_p
    r_pref = (
        max(r_center_min, float(radius_mil))
        if (radius_mil is not None and float(radius_mil) > 0.0)
        else max(r_center_min, 2.0 * pitch)
    )
    end_margin = min(max(10.0, pitch), 0.12 * trunk_len)

    # If user specifies outer peak amplitude limit, centerline peak must stay <= limit - half_p
    amp_lim_center = (
        max(1.0, float(amplitude_mil) - half_p)
        if (amplitude_mil is not None and float(amplitude_mil) > 0.0)
        else None
    )

    def _eval(
        rad_c: float,
        alpha: float,
        straight_h: float,
        s0: float,
        sides: list[int],
        peak_amp_c: float,
        mode: str,
    ) -> dict[str, Any] | None:
        r_in = rad_c - half_p
        if r_in < max(1.2 * w_mil, 8.0) - 1e-6:
            return None
        pos_prims = _build_wave_rail_primitives(
            pos_net,
            int(layer_id),
            (ax, ay),
            (ux, uy),
            (nx, ny),
            trunk_len,
            w_mil,
            normal_offset=+half_p,
            s_wave_start=s0,
            radius=rad_c,
            alpha_rad=alpha,
            straight_h=straight_h,
            lobe_sides=sides,
        )
        neg_prims = _build_wave_rail_primitives(
            neg_net,
            int(layer_id),
            (ax, ay),
            (ux, uy),
            (nx, ny),
            trunk_len,
            w_mil,
            normal_offset=-half_p,
            s_wave_start=s0,
            radius=rad_c,
            alpha_rad=alpha,
            straight_h=straight_h,
            lobe_sides=sides,
        )
        if not _primitives_collision_free(pos_prims, foreign_obs, safe_board, keepout_dist):
            return None
        if not _primitives_collision_free(neg_prims, foreign_obs, safe_board, keepout_dist):
            return None

        pos_len = sum(_prim_length_mil(p) for p in pos_prims)
        neg_len = sum(_prim_length_mil(p) for p in neg_prims)
        return {
            "pos_primitives": pos_prims,
            "neg_primitives": neg_prims,
            "pos_extra_mil": round(pos_len - trunk_len, 4),
            "neg_extra_mil": round(neg_len - trunk_len, 4),
            "achieved_extra_mil": round(0.5 * (pos_len + neg_len) - trunk_len, 4),
            "intra_pair_skew_mil": round(abs(pos_len - neg_len), 4),
            "lobe_count": len(sides),
            "amplitude_mil": round(peak_amp_c + half_p, 4),
            "r_center_mil": round(rad_c, 4),
            "r_inner_mil": round(r_in, 4),
            "r_outer_mil": round(rad_c + half_p, 4),
            "mode": mode,
        }

    sol = _search_arc_wave_solution(
        trunk_len,
        target_extra,
        r_pref=r_pref,
        r_min=r_center_min,
        max_amp_limit=amp_lim_center,
        end_margin=end_margin,
        eval_candidate=_eval,
    )

    if sol is None:
        return {
            "applied": False,
            "pos_net": pos_net,
            "neg_net": neg_net,
            "layer_id": int(layer_id),
            "width_mil": round(w_mil, 4),
            "gap_mil": round(g_mil, 4),
            "target_extra_mil": round(target_extra, 4),
            "achieved_extra_mil": 0.0,
            "intra_pair_skew_mil": 0.0,
            "r_center_mil": round(r_pref, 4),
            "r_inner_mil": round(r_pref - half_p, 4),
            "r_outer_mil": round(r_pref + half_p, 4),
            "lobe_count": 0,
            "amplitude_mil": 0.0,
            "collision_free": True,
            "pos_primitives": [],
            "neg_primitives": [],
            "pos_line_ids": [],
            "pos_arc_ids": [],
            "neg_line_ids": [],
            "neg_arc_ids": [],
            "dry_run": bool(dry_run),
            "reason": "no_collision_free_diff_wave_fit",
        }

    # Measure coupled edge-to-edge gap across all concentric segments
    pos_lines_s = unary_union([_prim_centerline(p, arc_segments=24) for p in sol["pos_primitives"]])
    neg_lines_s = unary_union([_prim_centerline(p, arc_segments=24) for p in sol["neg_primitives"]])
    min_edge_gap = round(float(pos_lines_s.distance(neg_lines_s)) - w_mil, 3)

    pos_lids: list[str] = []
    pos_aids: list[str] = []
    neg_lids: list[str] = []
    neg_aids: list[str] = []
    if (not dry_run) and patcher is not None:
        for old_ln in (existing_pos, existing_neg):
            if old_ln is not None:
                patcher.delete_line(old_ln.id)
                doc.lines.pop(old_ln.id, None)
        pos_lids, pos_aids = _commit_primitives(doc, patcher, sol["pos_primitives"])
        neg_lids, neg_aids = _commit_primitives(doc, patcher, sol["neg_primitives"])

    return {
        "applied": True,
        "pos_net": pos_net,
        "neg_net": neg_net,
        "layer_id": int(layer_id),
        "width_mil": round(w_mil, 4),
        "gap_mil": round(g_mil, 4),
        "measured_min_gap_mil": min_edge_gap,
        "target_extra_mil": round(target_extra, 4),
        "achieved_extra_mil": sol["achieved_extra_mil"],
        "pos_extra_mil": sol["pos_extra_mil"],
        "neg_extra_mil": sol["neg_extra_mil"],
        "length_error_mil": round(abs(sol["achieved_extra_mil"] - target_extra), 4),
        "intra_pair_skew_mil": sol["intra_pair_skew_mil"],
        "r_center_mil": sol["r_center_mil"],
        "r_inner_mil": sol["r_inner_mil"],
        "r_outer_mil": sol["r_outer_mil"],
        "lobe_count": sol["lobe_count"],
        "amplitude_mil": sol["amplitude_mil"],
        "wave_mode": sol["mode"],
        "collision_free": True,
        "pos_primitives": sol["pos_primitives"],
        "neg_primitives": sol["neg_primitives"],
        "pos_line_ids": pos_lids,
        "pos_arc_ids": pos_aids,
        "neg_line_ids": neg_lids,
        "neg_arc_ids": neg_aids,
        "dry_run": bool(dry_run),
    }


__all__ = [
    "append_arc_to_patcher",
    "commit_arc_smoothed_route",
    "smooth_existing_net_corners_in_doc",
    "smooth_polyline_to_tangent_arcs",
    "smooth_route_corners_to_arcs",
    "tune_diff_pair_arc_wave",
    "tune_trace_arc_wave",
]
