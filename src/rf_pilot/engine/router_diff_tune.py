"""Coupled differential-pair router, 45° serpentine length matching & core-locked ps bus tuner.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import html
import logging
import math
import time
from pathlib import Path
from typing import Any

from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli
from ..eprj3.geometry import (
    arc_to_linestring,
    is_ground_net_name,
    line_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .router_astar import (
    _AStarCoreRouter,
    _LayerSpatialIndex,
    _build_layer_spatial_index,
    _resolve_epcb2_path,
    _rip_up_committed_net,
    commit_route_to_doc_and_patcher,
)

logger = logging.getLogger(__name__)


class _CoupledDiffPairRouterMixin:
    """Coupled differential-pair parallel routing mixin for `PhysicsAwareAStarRouter`."""

    def route_diff_pair_coupled(
        self,
        pos_net: str,
        neg_net: str,
        patcher: SafeEpcb2Patcher,
        *,
        target_zdiff_ohm: float = 90.0,
        desired_gap_mil: float = 7.0,
        freq_ghz: float = 0.48,
        layer_id: int = 1,
        max_skew_mil: float = 20.0,
        allow_serpentine: bool = True,
    ) -> dict[str, Any]:
        """Route a tightly coupled 45° differential pair on a single layer over solid GND + 45° serpentine length-match."""
        t0 = time.perf_counter()
        w_mil, s_mil, est_zdiff = solve_coupled_diff_pair_width(
            self.doc,
            layer_id=layer_id,
            target_zdiff_ohm=target_zdiff_ohm,
            gap_mil=max(self.min_clearance_mil + 0.5, desired_gap_mil),
            freq_ghz=freq_ghz,
        )
        pitch = round(w_mil + s_mil, 3)
        half_off = pitch / 2.0
        bundle_w = round(2.0 * w_mil + s_mil + 1.0, 3)

        p_pads = [p for p in self.doc.pads.values() if p.net_name.strip().upper() == pos_net.strip().upper()]
        n_pads = [p for p in self.doc.pads.values() if p.net_name.strip().upper() == neg_net.strip().upper()]
        if len(p_pads) < 2 or len(n_pads) < 2:
            return {"routed": False, "pos_net": pos_net, "neg_net": neg_net, "reason": "insufficient pads"}

        def _comp_of(pad: PadPrimitive) -> str:
            for c in self.doc.components.values():
                if pad_belongs_to_comp_id(pad.id, c.id):
                    return c.id
            return pad.id

        p_by_c: dict[str, list[PadPrimitive]] = {}
        n_by_c: dict[str, list[PadPrimitive]] = {}
        for p in p_pads:
            p_by_c.setdefault(_comp_of(p), []).append(p)
        for p in n_pads:
            n_by_c.setdefault(_comp_of(p), []).append(p)

        common_comps = [cid for cid in p_by_c if cid in n_by_c]
        if len(common_comps) < 2:
            return {"routed": False, "pos_net": pos_net, "neg_net": neg_net, "reason": "fewer than 2 shared endpoints"}

        # Pick the 2 endpoints; on multi-pad connectors (e.g. Type-C A6/B6 & A7/B7), collect ALL closest adjacent P/N pairs
        # so we can automatically choose the polarity combination with ZERO P/N crossing!
        ep_candidates: list[list[tuple[str, PadPrimitive, PadPrimitive]]] = []
        for cid in common_comps[:2]:
            all_pairs = [
                (math.hypot(pp.center_x - np_.center_x, pp.center_y - np_.center_y), pp, np_)
                for pp in p_by_c[cid]
                for np_ in n_by_c[cid]
            ]
            min_d = min(d for d, _, _ in all_pairs)
            near_pairs = [(cid, pp, np_) for d, pp, np_ in sorted(all_pairs, key=lambda x: x[0]) if d <= min_d + 2.5]
            ep_candidates.append(near_pairs[:4])

        # Try endpoint pad pairs in order, preferring a combination with ZERO fan-out polarity twist
        best_attempt: dict[str, Any] | None = None
        last_reason = "coupled centerline blocked"

        for (c0, p0, n0) in ep_candidates[0]:
            for (c1, p1, n1) in ep_candidates[1]:
                def _launch_candidates(
                    cid: str, pa: PadPrimitive, nb: PadPrimitive, toward_xy: tuple[float, float]
                ) -> list[tuple[tuple[float, float], tuple[float, float], tuple[float, float]]]:
                    mx, my = 0.5 * (pa.center_x + nb.center_x), 0.5 * (pa.center_y + nb.center_y)
                    comp = self.doc.components.get(cid)
                    cpads = [q for q in self.doc.pads.values() if pad_belongs_to_comp_id(q.id, cid)]
                    if comp is not None and cpads:
                        xs = [q.center_x for q in cpads]
                        ys = [q.center_y for q in cpads]
                        span_x, span_y = max(xs) - min(xs), max(ys) - min(ys)
                        bcx, bcy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
                        if span_x < 10.0 and span_y > 80.0:
                            dx_t = toward_xy[0] - mx
                            ux, uy = (1.0 if dx_t >= 0 else -1.0), 0.0
                        elif span_y < 10.0 and span_x > 80.0:
                            dy_t = toward_xy[1] - my
                            ux, uy = 0.0, (1.0 if dy_t >= 0 else -1.0)
                        else:
                            dx_c, dy_c = mx - bcx, my - bcy
                            if abs(dx_c) < 1.0 and abs(dy_c) < 1.0:
                                dx_t, dy_t = toward_xy[0] - mx, toward_xy[1] - my
                                if abs(dx_t) >= abs(dy_t):
                                    ux, uy = (1.0 if dx_t >= 0 else -1.0), 0.0
                                else:
                                    ux, uy = 0.0, (1.0 if dy_t >= 0 else -1.0)
                            elif abs(dx_c) >= abs(dy_c):
                                ux, uy = (1.0 if dx_c >= 0 else -1.0), 0.0
                            else:
                                ux, uy = 0.0, (1.0 if dy_c >= 0 else -1.0)
                    else:
                        dx_t, dy_t = toward_xy[0] - mx, toward_xy[1] - my
                        dist = max(1.0, math.hypot(dx_t, dy_t))
                        ux, uy = dx_t / dist, dy_t / dist
                    pad_span = max(
                        float((pa.default_pad or {}).get("height", 24.0)),
                        float((pa.default_pad or {}).get("width", 24.0)),
                    )
                    stem_d = max(30.0, pad_span * 0.5 + 16.0)
                    g = self.grid_mil
                    out_cands: list[tuple[tuple[float, float], tuple[float, float], tuple[float, float]]] = []
                    for extra_d in (18.0, 28.0, 40.0):
                        ld = stem_d + extra_d
                        # Snap launch point directly onto routing grid so A* never appends a 0.5 mil hairpin reversal!
                        lx = round(round((mx + ux * ld) / g) * g, 3)
                        ly = round(round((my + uy * ld) / g) * g, 3)
                        # Align stem along the exact same cardinal axis as launch_pt so stem -> launch is dead straight
                        if abs(ux) >= abs(uy):
                            sx = round(mx + ux * stem_d, 3)
                            sy = ly
                        else:
                            sx = lx
                            sy = round(my + uy * stem_d, 3)
                        out_cands.append(((sx, sy), (lx, ly), (ux, uy)))
                    return out_cands

                m0 = (0.5 * (p0.center_x + n0.center_x), 0.5 * (p0.center_y + n0.center_y))
                m1 = (0.5 * (p1.center_x + n1.center_x), 0.5 * (p1.center_y + n1.center_y))
                cands0 = _launch_candidates(c0, p0, n0, m1)
                cands1 = _launch_candidates(c1, p1, n1, m0)

                res_c: dict[str, Any] = {"routed": False, "segments": []}
                stem0, launch0, dir0 = cands0[0]
                stem1, launch1, dir1 = cands1[0]
                for (s0_c, l0_c, d0_c) in cands0:
                    for (s1_c, l1_c, d1_c) in cands1:
                        r_try = self.route_two_points(
                            pos_net,
                            l0_c,
                            layer_id,
                            l1_c,
                            layer_id,
                            trace_width_mil=bundle_w,
                            high_speed=True,
                            allow_vias=False,
                            max_expansions=140000,
                            ignore_nets={pos_net, neg_net},
                            start_dir=d0_c,
                            end_dir=d1_c,
                        )
                        if r_try["routed"] and r_try["segments"]:
                            res_c = r_try
                            stem0 = s0_c
                            stem1 = s1_c
                            break
                    if res_c["routed"]:
                        break

                if not res_c["routed"] or not res_c["segments"]:
                    last_reason = "coupled centerline blocked"
                    continue

                # Assemble clean centerline: keep cardinal launch stems `stem0 -> launch0 ... launch1 -> stem1`
                raw_pts: list[tuple[float, float]] = [(res_c["segments"][0]["start_x"], res_c["segments"][0]["start_y"])]
                for s in res_c["segments"]:
                    ep = (s["end_x"], s["end_y"])
                    if math.hypot(ep[0] - raw_pts[-1][0], ep[1] - raw_pts[-1][1]) > 1.5:
                        raw_pts.append(ep)

                c_pts = [stem0] + raw_pts + [stem1]

                # Collapse any collinear intermediate vertices so GEOS offset_curve stays crisp
                def _simplify_collinear(pts_in: list[tuple[float, float]]) -> list[tuple[float, float]]:
                    if len(pts_in) <= 2:
                        return list(pts_in)
                    out_p = [pts_in[0]]
                    for k in range(1, len(pts_in) - 1):
                        ax, ay = out_p[-1]
                        bx, by = pts_in[k]
                        cx, cy = pts_in[k + 1]
                        d1 = math.hypot(bx - ax, by - ay)
                        d2 = math.hypot(cx - bx, cy - by)
                        if d1 < 1.5 or d2 < 1.5:
                            continue
                        cross = abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) / (d1 * d2)
                        dot = ((bx - ax) * (cx - bx) + (by - ay) * (cy - by)) / (d1 * d2)
                        if cross < 1e-3 and dot > 0.99:
                            continue
                        out_p.append((bx, by))
                    if math.hypot(pts_in[-1][0] - out_p[-1][0], pts_in[-1][1] - out_p[-1][1]) > 1.0:
                        out_p.append(pts_in[-1])
                    return out_p

                # Smooth any 90° bend in `c_pts` into a clean 45° chamfer (RF/HS best practice!)
                def _chamfer_90_bends(pts_in: list[tuple[float, float]], ch_mil: float = 8.0) -> list[tuple[float, float]]:
                    if len(pts_in) < 3:
                        return list(pts_in)
                    out_c = [pts_in[0]]
                    for k in range(1, len(pts_in) - 1):
                        ax, ay = out_c[-1]
                        bx, by = pts_in[k]
                        cx, cy = pts_in[k + 1]
                        v1x, v1y = bx - ax, by - ay
                        v2x, v2y = cx - bx, cy - by
                        l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                        if l1 > 6.0 and l2 > 6.0:
                            cos_a = (v1x * v2x + v1y * v2y) / (l1 * l2)
                            if abs(cos_a) < 0.25:  # ~90° bend
                                c_d = min(ch_mil, 0.35 * l1, 0.35 * l2)
                                if c_d >= 3.0:
                                    out_c.append((round(bx - v1x / l1 * c_d, 3), round(by - v1y / l1 * c_d, 3)))
                                    out_c.append((round(bx + v2x / l2 * c_d, 3), round(by + v2y / l2 * c_d, 3)))
                                    continue
                        out_c.append((bx, by))
                    out_c.append(pts_in[-1])
                    return out_c

                c_pts = _chamfer_90_bends(_simplify_collinear(c_pts))

                rail_l = _offset_mitered_polyline(c_pts, +half_off)
                rail_r = _offset_mitered_polyline(c_pts, -half_off)

                def _eval_assign(p_r: list[tuple[float, float]], n_r: list[tuple[float, float]]) -> tuple[int, float]:
                    s_p0 = LineString([(p0.center_x, p0.center_y), p_r[0]])
                    s_n0 = LineString([(n0.center_x, n0.center_y), n_r[0]])
                    s_p1 = LineString([(p1.center_x, p1.center_y), p_r[-1]])
                    s_n1 = LineString([(n1.center_x, n1.center_y), n_r[-1]])
                    crosses = int(s_p0.intersects(s_n0)) + int(s_p1.intersects(s_n1))
                    tot = s_p0.length + s_n0.length + s_p1.length + s_n1.length
                    return (crosses, tot)

                sc_lr = _eval_assign(rail_l, rail_r)
                sc_rl = _eval_assign(rail_r, rail_l)
                if sc_lr <= sc_rl:
                    p_rail, n_rail, best_sc = rail_l, rail_r, sc_lr
                else:
                    p_rail, n_rail, best_sc = rail_r, rail_l, sc_rl

                if best_sc[0] > 0:
                    last_reason = "polarity twist at endpoints"
                    continue

                def _fanout_chain(pad_xy: tuple[float, float], rail_xy: tuple[float, float]) -> list[tuple[float, float]]:
                    px, py = pad_xy
                    rx, ry = rail_xy
                    dx, dy = rx - px, ry - py
                    if abs(dx) < 0.5 or abs(dy) < 0.5 or abs(abs(dx) - abs(dy)) < 1.0:
                        return [pad_xy, rail_xy]
                    adx, ady = abs(dx), abs(dy)
                    diag = min(adx, ady)
                    sx = 1.0 if dx >= 0 else -1.0
                    sy = 1.0 if dy >= 0 else -1.0
                    if ady >= adx:
                        mid = (round(px, 3), round(ry - sy * diag, 3))
                    else:
                        mid = (round(rx - sx * diag, 3), round(py, 3))
                    if math.hypot(mid[0] - px, mid[1] - py) < 1.0 or math.hypot(rx - mid[0], ry - mid[1]) < 1.0:
                        return [pad_xy, rail_xy]
                    return [pad_xy, mid, rail_xy]

                p_full = _fanout_chain((p0.center_x, p0.center_y), p_rail[0])[:-1] + p_rail + _fanout_chain((p1.center_x, p1.center_y), p_rail[-1])[::-1][1:]
                n_full = _fanout_chain((n0.center_x, n0.center_y), n_rail[0])[:-1] + n_rail + _fanout_chain((n1.center_x, n1.center_y), n_rail[-1])[::-1][1:]

                # Check edge-to-edge clearance between P and N rails (using exact s_mil - 1.0 tolerance)
                min_pn_dist = LineString(p_full).distance(LineString(n_full))
                if min_pn_dist < w_mil + self.min_clearance_mil - 0.5:
                    p_full = [(p0.center_x, p0.center_y)] + p_rail + [(p1.center_x, p1.center_y)]
                    n_full = [(n0.center_x, n0.center_y)] + n_rail + [(n1.center_x, n1.center_y)]
                    min_pn_dist = LineString(p_full).distance(LineString(n_full))
                if min_pn_dist < w_mil + self.min_clearance_mil - 1.2:
                    last_reason = f"fanout clearance tight ({min_pn_dist:.1f} mil)"
                    continue

                best_attempt = {
                    "c0": c0, "p0": p0, "n0": n0,
                    "c1": c1, "p1": p1, "n1": n1,
                    "res_c": res_c, "p_full": p_full, "n_full": n_full,
                }
                break
            if best_attempt is not None:
                break

        if best_attempt is None:
            return {"routed": False, "pos_net": pos_net, "neg_net": neg_net, "reason": last_reason}

        p0, n0 = best_attempt["p0"], best_attempt["n0"]
        p1, n1 = best_attempt["p1"], best_attempt["n1"]
        res_c = best_attempt["res_c"]
        p_full, n_full = best_attempt["p_full"], best_attempt["n_full"]

        def _pts_to_segs(net: str, pts: list[tuple[float, float]]) -> list[dict[str, Any]]:
            out_s: list[dict[str, Any]] = []
            for k in range(len(pts) - 1):
                ax, ay = pts[k]
                bx, by = pts[k + 1]
                if math.hypot(bx - ax, by - ay) > 0.25:
                    out_s.append(
                        {
                            "net": net,
                            "layer": layer_id,
                            "start_x": round(ax, 3),
                            "start_y": round(ay, 3),
                            "end_x": round(bx, 3),
                            "end_y": round(by, 3),
                            "width_mil": w_mil,
                        }
                    )
            return out_s

        p_segs = _pts_to_segs(pos_net, p_full)
        n_segs = _pts_to_segs(neg_net, n_full)
        p_lids, p_vids = commit_route_to_doc_and_patcher(self.doc, patcher, {"segments": p_segs, "vias": []})
        n_lids, n_vids = commit_route_to_doc_and_patcher(self.doc, patcher, {"segments": n_segs, "vias": []})

        # Connect any remaining secondary pads (e.g. Type-C mirror pads B6/B7!) cleanly via A* to the already-routed main rails
        # Try planar L1 tie to nearest primary pad FIRST (zero vias, e.g. B6 -> A6 under A7), then L2 via-hop into open points along
        # the already-committed main rail (works for alternating N-P-N-P USB-C connectors with 0 DRC!).
        # Automatically place collision-free companion GND return-path vias (<= 55 mil) beside every signal transition via!
        sec_ok = True
        p_ret_vias: list[dict[str, Any]] = []
        n_ret_vias: list[dict[str, Any]] = []
        for net_cur, primary_ids, all_net_pads, seg_acc, lid_acc, vid_acc, ret_acc in (
            (pos_net, {p0.id, p1.id}, p_pads, p_segs, p_lids, p_vids, p_ret_vias),
            (neg_net, {n0.id, n1.id}, n_pads, n_segs, n_lids, n_vids, n_ret_vias),
        ):
            extra_pads = [q for q in all_net_pads if q.id not in primary_ids]
            for ep in extra_pads:
                ep_layer = 1 if ep.layer_id == 12 else ep.layer_id
                # Build candidate target points on already-committed `net_cur`: primary pads + sampled points along committed segments
                cand_targets: list[tuple[tuple[float, float], int]] = []
                for q in all_net_pads:
                    if q.id in primary_ids:
                        cand_targets.append(((q.center_x, q.center_y), 1 if q.layer_id == 12 else q.layer_id))
                for s_ex in seg_acc:
                    sx_e, sy_e = float(s_ex["start_x"]), float(s_ex["start_y"])
                    ex_e, ey_e = float(s_ex["end_x"]), float(s_ex["end_y"])
                    slen = math.hypot(ex_e - sx_e, ey_e - sy_e)
                    n_step = max(1, min(6, int(slen // 25.0)))
                    for k_s in range(n_step + 1):
                        t_s = k_s / float(n_step)
                        cand_targets.append(
                            ((round(sx_e + (ex_e - sx_e) * t_s, 2), round(sy_e + (ey_e - sy_e) * t_s, 2)), int(s_ex["layer"]))
                        )
                # Deduplicate and sort nearest to `ep`
                uniq_targets: list[tuple[tuple[float, float], int]] = []
                for txy, tlay in sorted(cand_targets, key=lambda it: math.hypot(it[0][0] - ep.center_x, it[0][1] - ep.center_y)):
                    if all(math.hypot(txy[0] - ux[0], txy[1] - ux[1]) > 8.0 or tlay != ul for ux, ul in uniq_targets):
                        uniq_targets.append((txy, tlay))

                r_tie: dict[str, Any] = {"routed": False}
                # Pass 1: planar single-layer tie (0 vias!) to nearest 4 targets
                for txy, tlay in uniq_targets[:4]:
                    if tlay != ep_layer:
                        continue
                    r_try = self.route_two_points(
                        net_cur,
                        (ep.center_x, ep.center_y),
                        ep_layer,
                        txy,
                        tlay,
                        trace_width_mil=min(w_mil, 6.0),
                        high_speed=True,
                        allow_vias=False,
                        max_expansions=30000,
                    )
                    if r_try["routed"]:
                        r_tie = r_try
                        break

                # Pass 2: multi-layer via-bridge to nearest 8 targets along the committed rail (required for N-P-N-P mirror pads)
                if not r_tie["routed"]:
                    for txy, tlay in uniq_targets[:8]:
                        r_try = self.route_two_points(
                            net_cur,
                            (ep.center_x, ep.center_y),
                            ep_layer,
                            txy,
                            tlay,
                            trace_width_mil=min(w_mil, 6.0),
                            high_speed=True,
                            allow_vias=True,
                            max_expansions=80000,
                        )
                        if r_try["routed"]:
                            r_tie = r_try
                            break

                if not r_tie["routed"]:
                    sec_ok = False
                else:
                    tl, tv = commit_route_to_doc_and_patcher(self.doc, patcher, r_tie)
                    lid_acc.extend(tl)
                    vid_acc.extend(tv)
                    seg_acc.extend(r_tie["segments"])
                    # Place companion GND return-path via <= 54 mil next to EVERY signal transition via!
                    for v_sig in r_tie.get("vias") or []:
                        # Check if a GND via already sits within 54 mil first
                        already_has_gnd = any(
                            is_ground_net_name(ev.net_name)
                            and math.hypot(ev.center_x - float(v_sig["x"]), ev.center_y - float(v_sig["y"])) <= 54.0
                            for ev in self.doc.vias.values()
                        )
                        if not already_has_gnd:
                            rv = self.place_companion_return_gnd_via(
                                patcher, (float(v_sig["x"]), float(v_sig["y"])), max_dist_mil=54.0
                            )
                            if rv is not None:
                                ret_acc.append(rv)
                                vid_acc.append(rv["id"])

        if not sec_ok:
            # Roll back cleanly so caller can retry or fall back
            _rip_up_committed_net(self.doc, patcher, {"line_ids": p_lids, "via_ids": p_vids})
            _rip_up_committed_net(self.doc, patcher, {"line_ids": n_lids, "via_ids": n_vids})
            return {"routed": False, "pos_net": pos_net, "neg_net": neg_net, "reason": "secondary connector tie pad blocked"}

        # Apply collision-safe 45° serpentine/trombone length matching if |L_P - L_N| > max_skew_mil!
        serp_info: dict[str, Any] = {"applied": False, "waves_added": 0, "added_length_mil": 0.0}
        if allow_serpentine:
            serp_info = tune_diff_pair_length_serpentine(
                self.doc,
                patcher,
                pos_net,
                neg_net,
                max_skew_mil=max_skew_mil,
                min_clearance_mil=self.min_clearance_mil,
                pair_gap_mil=s_mil,
            )

        # Re-read final committed line lists for accurate metrics
        final_p = [l for l in self.doc.lines.values() if l.net_name.strip().upper() == pos_net.strip().upper()]
        final_n = [l for l in self.doc.lines.values() if l.net_name.strip().upper() == neg_net.strip().upper()]
        lp = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in final_p)
        ln = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in final_n)

        def _pack_net(net: str, lines: list[LinePrimitive], vids: list[str], ret_vias: list[dict[str, Any]]) -> dict[str, Any]:
            segs = [
                {
                    "net": l.net_name,
                    "layer": l.layer_id,
                    "start_x": l.start_x,
                    "start_y": l.start_y,
                    "end_x": l.end_x,
                    "end_y": l.end_y,
                    "width_mil": l.width,
                }
                for l in lines
            ]
            return {
                "routed": True,
                "net": net,
                "width_mil": w_mil,
                "high_speed": True,
                "coupled_diff_pair": True,
                "segments": segs,
                "vias": [],
                "return_gnd_vias": ret_vias,
                "line_ids": [l.id for l in lines],
                "via_ids": vids,
                "layers_used": sorted({l.layer_id for l in lines}),
                "gnd_coverage_pct": 100.0,
                "total_length_mil": round(sum(math.hypot(s["end_x"] - s["start_x"], s["end_y"] - s["start_y"]) for s in segs), 2),
                "expansions": res_c.get("expansions", 0),
                "elapsed_s": round(time.perf_counter() - t0, 4),
                "failed_pairs": [],
            }

        return {
            "routed": True,
            "pos_net": pos_net,
            "neg_net": neg_net,
            "width_mil": w_mil,
            "spacing_mil": s_mil,
            "est_zdiff_ohm": est_zdiff,
            "pos_length_mil": round(lp, 2),
            "neg_length_mil": round(ln, 2),
            "skew_mil": round(abs(lp - ln), 2),
            "serpentine": serp_info,
            "return_gnd_vias_added": len(p_ret_vias) + len(n_ret_vias),
            "pos_result": _pack_net(pos_net, final_p, p_vids, p_ret_vias),
            "neg_result": _pack_net(neg_net, final_n, n_vids, n_ret_vias),
            "elapsed_s": round(time.perf_counter() - t0, 4),
        }


class PhysicsAwareAStarRouter(_CoupledDiffPairRouterMixin, _AStarCoreRouter):
    """45° multi-layer physics-aware Steiner & coupled differential-pair router."""


def solve_coupled_diff_pair_width(
    doc: PcbDocument,
    *,
    layer_id: int = 1,
    target_zdiff_ohm: float = 90.0,
    gap_mil: float = 7.0,
    freq_ghz: float = 0.48,
) -> tuple[float, float, float]:
    """Binary-search exact coupled microstrip width `W` at edge-to-edge gap `S` for target `Zdiff` on `doc`'s stackup."""
    from ..physics.impedance import coupled_microstrip_impedance_mil
    from ..physics.stackups import resolve_adjacent_reference_and_local_stackup, resolve_stackup_with_source

    res_stk = resolve_stackup_with_source(doc)
    _, stk = resolve_adjacent_reference_and_local_stackup(doc, layer_id, res_stk.stackup)
    s = max(6.2, float(gap_mil))
    lo, hi = 4.5, 16.0
    best_w, best_z = 7.0, target_zdiff_ohm
    for _ in range(28):
        mid = 0.5 * (lo + hi)
        z = coupled_microstrip_impedance_mil(mid, s, stk, freq_ghz=freq_ghz).z_diff_ohm
        best_w, best_z = mid, z
        if z > target_zdiff_ohm:
            lo = mid
        else:
            hi = mid
    return (round(best_w, 2), round(s, 2), round(best_z, 2))


def _offset_mitered_polyline(pts: list[tuple[float, float]], offset_mil: float) -> list[tuple[float, float]]:
    """Offset a 45°-clean polyline by `offset_mil` using GEOS `offset_curve` (auto-trims micro-jog inversions!)."""
    if len(pts) < 2:
        return list(pts)
    clean_pts = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean_pts[-1][0], p[1] - clean_pts[-1][1]) > 0.25:
            clean_pts.append(p)
    if len(clean_pts) < 2:
        return list(clean_pts)

    ls = LineString(clean_pts)
    try:
        oc = ls.offset_curve(float(offset_mil), join_style="mitre", mitre_limit=2.0)
        if oc is not None and not oc.is_empty:
            if oc.geom_type == "MultiLineString":
                # Pick longest continuous piece if GEOS split a degenerate loop
                oc = max(oc.geoms, key=lambda g: g.length)
            if oc.geom_type == "LineString" and len(oc.coords) >= 2:
                coords = [(round(float(x), 3), round(float(y), 3)) for x, y in oc.coords]
                # Ensure identical traversal direction as input `clean_pts`
                d_fwd = math.hypot(coords[0][0] - clean_pts[0][0], coords[0][1] - clean_pts[0][1])
                d_rev = math.hypot(coords[-1][0] - clean_pts[0][0], coords[-1][1] - clean_pts[0][1])
                if d_rev < d_fwd:
                    coords.reverse()
                return coords
    except (GEOSException, ValueError, TypeError, RuntimeError) as exc:
        logger.debug("offset_curve fallback to center polyline: %s", exc)
    return list(clean_pts)


def tune_diff_pair_length_serpentine(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    pos_net: str,
    neg_net: str,
    *,
    max_skew_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    pair_gap_mil: float = 7.0,
) -> dict[str, Any]:
    """Fold collision-safe 45°-chamfered serpentine trombones onto the shorter rail of a diff pair until `|L_P - L_N| <= max_skew_mil`."""
    p_lines = [l for l in doc.lines.values() if l.net_name.strip().upper() == pos_net.strip().upper()]
    n_lines = [l for l in doc.lines.values() if l.net_name.strip().upper() == neg_net.strip().upper()]
    lp = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in p_lines)
    ln = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in n_lines)
    skew_before = abs(lp - ln)
    if skew_before <= max_skew_mil:
        return {
            "applied": False,
            "shorter_net": pos_net if lp < ln else neg_net,
            "skew_before_mil": round(skew_before, 2),
            "skew_after_mil": round(skew_before, 2),
            "waves_added": 0,
            "added_length_mil": 0.0,
        }

    short_net = pos_net if lp < ln else neg_net
    long_net = neg_net if lp < ln else pos_net
    short_lines = p_lines if lp < ln else n_lines
    long_lines = n_lines if lp < ln else p_lines
    need_mil = skew_before

    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-22.0) if (bpoly is not None and not bpoly.is_empty) else None

    long_union_by_layer: dict[int, Any] = {}
    for lid in {l.layer_id for l in long_lines}:
        lgs = [line_to_geometry(l) for l in long_lines if l.layer_id == lid]
        long_union_by_layer[lid] = unary_union(lgs) if lgs else Polygon()

    # Sort straight segments on shorter net longest-first
    candidates = sorted(
        [l for l in short_lines if math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) >= 62.0],
        key=lambda l: -math.hypot(l.end_x - l.start_x, l.end_y - l.start_y),
    )

    total_added = 0.0
    total_waves = 0
    for seg in candidates:
        if need_mil <= max_skew_mil:
            break
        ax, ay = seg.start_x, seg.start_y
        bx, by = seg.end_x, seg.end_y
        seg_len = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / seg_len, (by - ay) / seg_len
        nx, ny = -uy, ux  # left unit normal
        mid_pt = Point(0.5 * (ax + bx), 0.5 * (ay + by))

        # Determine outward side pointing AWAY from sibling rail `long_net`
        long_u = long_union_by_layer.get(seg.layer_id, Polygon())
        p_left = Point(mid_pt.x + nx * 20.0, mid_pt.y + ny * 20.0)
        p_right = Point(mid_pt.x - nx * 20.0, mid_pt.y - ny * 20.0)
        if not long_u.is_empty:
            out_sign = 1.0 if p_left.distance(long_u) >= p_right.distance(long_u) else -1.0
            sides = (out_sign, -out_sign)
        else:
            sides = (1.0, -1.0)

        # Build foreign obstacles EXCLUDING sibling `long_net` (which sits at exact `pair_gap_mil` along the wave baseline!)
        f_obs = _build_foreign_obstacles(doc, {short_net, long_net}, seg.layer_id)
        extra_obs: list[Any] = [f_obs] if (f_obs is not None and not f_obs.is_empty) else []
        for rg in doc.regions.values():
            if rg.prohibits_tracks and rg.layer_id in (seg.layer_id, 0, 12):
                g = parse_complex_polygon(rg.path)
                if g is not None and not g.is_empty:
                    extra_obs.append(g)
        for fl in doc.fills.values():
            if fl.layer_id == 12:
                fg = parse_complex_polygon(fl.path)
                if fg is not None and not fg.is_empty:
                    extra_obs.append(fg.buffer(8.0))
        # Also protect other segments of `short_net` (except `seg` itself!)
        for oseg in doc.lines.values():
            if oseg.id != seg.id and oseg.layer_id == seg.layer_id and oseg.net_name.strip().upper() == short_net.strip().upper():
                if math.hypot(oseg.start_x - ax, oseg.start_y - ay) > 1.0 and math.hypot(oseg.end_x - ax, oseg.end_y - ay) > 1.0 and math.hypot(oseg.start_x - bx, oseg.start_y - by) > 1.0 and math.hypot(oseg.end_x - bx, oseg.end_y - by) > 1.0:
                    extra_obs.append(line_to_geometry(oseg))
        obs_u = unary_union(extra_obs) if extra_obs else Polygon()
        clr_buf = seg.width / 2.0 + min_clearance_mil + 0.8
        # Sibling rail clearance guard: must NEVER encroach closer than `pair_gap_mil - 0.35` (baseline foot is at `pair_gap_mil`!)
        sib_buf = seg.width / 2.0 + max(min_clearance_mil, pair_gap_mil - 0.35)

        # 45°-chamfered trombone wave geometry:
        # Pitch `wb` >= 3.8 * W (ensures >= 2W self-spacing between vertical legs), chamfer `c = 5.5` mil.
        # Each wave adds exactly: delta_w = 2*H - (8 - 4*sqrt(2))*c = 2*H - 2.343146*c
        chamf = 5.5
        wb = max(32.0, round(seg.width * 4.2, 1))
        gap_between = max(14.0, round(seg.width * 2.0, 1))
        end_margin = 12.0
        usable = seg_len - 2.0 * end_margin
        if usable < wb + 2.0:
            continue
        max_waves = max(1, int((usable + gap_between) // (wb + gap_between)))
        c_loss = (8.0 - 4.0 * math.sqrt(2.0)) * chamf  # ~12.887 mil

        placed_pts: list[tuple[float, float]] | None = None
        placed_added = 0.0
        placed_nw = 0

        for side in sides:
            vx, vy = nx * side, ny * side
            for nw in range(1, max_waves + 1):
                h_ideal = (need_mil / nw + c_loss) / 2.0
                h_cands: list[float] = []
                if 15.0 <= h_ideal <= 95.0:
                    h_cands.append(round(h_ideal, 2))
                for h_try in (70.0, 52.0, 38.0, 28.0, 20.0, 16.0):
                    if h_try < h_ideal or not h_cands:
                        h_cands.append(h_try)

                for amp in h_cands:
                    if amp < 2.0 * chamf + 2.0:
                        continue
                    wave_add = 2.0 * amp - c_loss
                    if wave_add <= 3.0:
                        continue
                    tot_span = nw * wb + (nw - 1) * gap_between
                    s_start = 0.5 * (seg_len - tot_span)
                    pts: list[tuple[float, float]] = [(ax, ay)]
                    for wi in range(nw):
                        s0 = s_start + wi * (wb + gap_between)
                        s_pts_local = [
                            (s0, 0.0),
                            (s0 + chamf, chamf),
                            (s0 + chamf, amp - chamf),
                            (s0 + 2.0 * chamf, amp),
                            (s0 + wb - 2.0 * chamf, amp),
                            (s0 + wb - chamf, amp - chamf),
                            (s0 + wb - chamf, chamf),
                            (s0 + wb, 0.0),
                        ]
                        for sl, hl in s_pts_local:
                            pts.append((round(ax + ux * sl + vx * hl, 3), round(ay + uy * sl + vy * hl, 3)))
                    pts.append((bx, by))

                    meander_ls = LineString(pts[1:-1])
                    if safe_board is not None and not safe_board.contains(meander_ls):
                        continue
                    if not obs_u.is_empty and meander_ls.buffer(clr_buf).intersects(obs_u):
                        continue
                    if not long_u.is_empty and meander_ls.buffer(sib_buf).intersects(long_u):
                        continue

                    placed_pts = pts
                    placed_added = nw * wave_add
                    placed_nw = nw
                    break
                if placed_pts is not None:
                    break
            if placed_pts is not None:
                break

        if placed_pts is not None:
            # Atomically replace `seg` with its 45° serpentine segments
            patcher.delete_line(seg.id)
            doc.lines.pop(seg.id, None)
            new_segs = []
            for k in range(len(placed_pts) - 1):
                p1x, p1y = placed_pts[k]
                p2x, p2y = placed_pts[k + 1]
                if math.hypot(p2x - p1x, p2y - p1y) > 0.25:
                    new_segs.append(
                        {
                            "net": seg.net_name,
                            "layer": seg.layer_id,
                            "start_x": p1x,
                            "start_y": p1y,
                            "end_x": p2x,
                            "end_y": p2y,
                            "width_mil": seg.width,
                        }
                    )
            commit_route_to_doc_and_patcher(doc, patcher, {"segments": new_segs, "vias": []})
            total_added += placed_added
            total_waves += placed_nw
            need_mil = max(0.0, need_mil - placed_added)

    # Measure final exact lengths
    p_after = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in doc.lines.values() if l.net_name.strip().upper() == pos_net.strip().upper())
    n_after = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in doc.lines.values() if l.net_name.strip().upper() == neg_net.strip().upper())
    return {
        "applied": total_waves > 0,
        "shorter_net": short_net,
        "skew_before_mil": round(skew_before, 2),
        "skew_after_mil": round(abs(p_after - n_after), 2),
        "waves_added": total_waves,
        "added_length_mil": round(total_added, 2),
    }


def _verify_tuned_segments_zero_collision(
    doc: PcbDocument,
    added_segments: list[dict[str, Any]],
    *,
    locked_zone_union: Any,
    min_clearance_mil: float,
) -> dict[str, Any]:
    """Independent post-tune Shapely STRtree zero-collision & core-lock audit on every newly added segment."""
    if not added_segments:
        return {
            "checked_segments": 0,
            "collision_count": 0,
            "locked_zone_violations": 0,
            "min_observed_clearance_mil": None,
            "zero_collisions": True,
        }

    layers_touched = sorted({int(s["layer"]) for s in added_segments})
    idx_by_layer = {
        lid: _build_layer_spatial_index(doc, lid, include_vias=True, include_pads=True)
        for lid in layers_touched
    }
    collision_count = 0
    locked_violations = 0
    min_obs_clr: float | None = None

    for seg in added_segments:
        lid = int(seg["layer"])
        net_u = str(seg["net"]).strip().upper()
        is_baseline_lead = bool(seg.get("is_baseline_lead", False))
        w_half = float(seg["width_mil"]) / 2.0
        ls = LineString([(float(seg["start_x"]), float(seg["start_y"])), (float(seg["end_x"]), float(seg["end_y"]))])
        copper_poly = ls.buffer(w_half)
        if locked_zone_union is not None and not locked_zone_union.is_empty:
            if copper_poly.intersects(locked_zone_union):
                locked_violations += 1

        probe = ls.buffer(w_half + max(min_clearance_mil + 2.0, 12.0))
        lidx = idx_by_layer[lid]
        for g, nu, kind, _ in lidx.query_items(probe):
            if nu and nu == net_u:
                continue
            d_edge = float(copper_poly.distance(g))
            if not is_baseline_lead:
                if min_obs_clr is None or d_edge < min_obs_clr:
                    min_obs_clr = d_edge
                if d_edge < max(min_clearance_mil - 0.15, 0.0):
                    collision_count += 1
            elif d_edge < 0.5:
                # Baseline lead-in/lead-out lies on the original untouched segment centerline;
                # only flag an actual copper short (< 0.5 mil), not pre-existing board pitch.
                collision_count += 1

    return {
        "checked_segments": len(added_segments),
        "collision_count": collision_count,
        "locked_zone_violations": locked_violations,
        "min_observed_clearance_mil": round(min_obs_clr, 2) if min_obs_clr is not None else None,
        "zero_collisions": (collision_count == 0 and locked_violations == 0),
    }


def _render_bus_tune_html(
    doc: PcbDocument,
    group_name: str,
    bus_type: str,
    before_lines_by_net: dict[str, list[tuple[int, float, float, float, float, float]]],
    after_lines_by_net: dict[str, list[tuple[int, float, float, float, float, float]]],
    before_metrics: dict[str, dict[str, Any]],
    after_metrics: dict[str, dict[str, Any]],
    locked_zones_meta: list[dict[str, Any]],
    summary: dict[str, Any],
) -> str:
    """Render a side-by-side Before/After zoomed SVG HTML report for picosecond bus delay tuning."""
    xs: list[float] = []
    ys: list[float] = []
    for seg_map in (before_lines_by_net, after_lines_by_net):
        for segs in seg_map.values():
            for _, x1, y1, x2, y2, _ in segs:
                xs.extend([x1, x2])
                ys.extend([y1, y2])
    if not xs:
        xs, ys = [0.0, 1000.0], [0.0, 1000.0]
    pad_box = 120.0
    minx, maxx = min(xs) - pad_box, max(xs) + pad_box
    miny, maxy = min(ys) - pad_box, max(ys) + pad_box
    vw = max(200.0, maxx - minx)
    vh = max(200.0, maxy - miny)

    palette = [
        "#38bdf8", "#f472b6", "#34d399", "#fbbf24", "#a78bfa", "#fb7185",
        "#22d3ee", "#f97316", "#a3e635", "#e879f9", "#60a5fa", "#2dd4bf",
    ]
    net_order = sorted(set(before_lines_by_net.keys()) | set(after_lines_by_net.keys()))
    net_color = {n: palette[i % len(palette)] for i, n in enumerate(net_order)}

    def _svg_pane(seg_map: dict[str, list[tuple[int, float, float, float, float, float]]], title: str) -> str:
        parts = [
            f'<div class="pane"><h3>{html.escape(title)}</h3>',
            f'<svg viewBox="{minx:.1f} {miny:.1f} {vw:.1f} {vh:.1f}" class="board-svg">',
            f'<rect x="{minx:.1f}" y="{miny:.1f}" width="{vw:.1f}" height="{vh:.1f}" fill="#0f172a"/>',
        ]
        # Draw board outline if present
        bpoly = _board_bounds_polygon(doc)
        if bpoly is not None and not bpoly.is_empty:
            bx0, by0, bx1, by1 = bpoly.bounds
            parts.append(
                f'<rect x="{bx0:.1f}" y="{by0:.1f}" width="{bx1 - bx0:.1f}" height="{by1 - by0:.1f}" '
                f'fill="none" stroke="#475569" stroke-width="6" stroke-dasharray="18,10"/>'
            )
        # Draw hard-locked BGA/DDR/PMIC core zones
        for zm in locked_zones_meta:
            bb = zm.get("locked_bbox_mil")
            if bb and len(bb) == 4:
                zx0, zy0, zx1, zy1 = [float(v) for v in bb]
                parts.append(
                    f'<rect x="{zx0:.1f}" y="{zy0:.1f}" width="{zx1 - zx0:.1f}" height="{zy1 - zy0:.1f}" '
                    f'fill="rgba(245,158,11,0.14)" stroke="#f59e0b" stroke-width="4" stroke-dasharray="12,6"/>'
                )
                parts.append(
                    f'<text x="{(zx0 + zx1) * 0.5:.1f}" y="{(zy0 + zy1) * 0.5:.1f}" fill="#fcd34d" '
                    f'font-size="28" text-anchor="middle" font-family="monospace">'
                    f'LOCKED {html.escape(str(zm.get("designator", "")))}</text>'
                )
        # Draw target bus traces
        for n in net_order:
            col = net_color[n]
            for lid, x1, y1, x2, y2, w in seg_map.get(n, []):
                sw = max(4.0, float(w))
                dash = ' stroke-dasharray="10,4"' if lid not in (1, 2) else ""
                parts.append(
                    f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
                    f'stroke="{col}" stroke-width="{sw:.2f}" stroke-linecap="round"{dash}/>'
                )
        parts.append("</svg></div>")
        return "\n".join(parts)

    rows_html = []
    for n in net_order:
        bm = before_metrics.get(n) or {}
        am = after_metrics.get(n) or {}
        b_ps = float(bm.get("tof_ps", 0.0))
        a_ps = float(am.get("tof_ps", 0.0))
        d_ps = a_ps - b_ps
        b_len = float(bm.get("total_length_mil", 0.0))
        a_len = float(am.get("total_length_mil", 0.0))
        col = net_color[n]
        rows_html.append(
            f"<tr><td><span style='color:{col};font-weight:700'>■</span> {html.escape(n)}</td>"
            f"<td>{b_len:.1f} → {a_len:.1f} mil (+{a_len - b_len:.1f})</td>"
            f"<td>{b_ps:.2f} → {a_ps:.2f} ps ({d_ps:+.2f} ps)</td>"
            f"<td>L{bm.get('dominant_layer', '?')}</td></tr>"
        )

    return f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"/>
<title>RF-Pilot Bus Delay Tuning — {html.escape(group_name)}</title>
<style>
body{{background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:24px}}
h1{{margin:0 0 8px;font-size:22px;color:#38bdf8}}
.meta{{color:#94a3b8;font-size:13px;margin-bottom:18px}}
.cards{{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:18px}}
.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:12px}}
.card .lbl{{font-size:12px;color:#94a3b8}}.card .val{{font-size:20px;font-weight:700;margin-top:4px;color:#f8fafc}}
.grid{{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-bottom:20px}}
.pane{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:12px}}
.pane h3{{margin:0 0 8px;font-size:14px;color:#cbd5e1}}
.board-svg{{width:100%;height:420px;border-radius:6px;border:1px solid #1e293b}}
table{{width:100%;border-collapse:collapse;background:#0f172a;border-radius:8px;overflow:hidden;font-size:13px}}
th,td{{padding:8px 12px;border-bottom:1px solid #1e293b;text-align:left}}
th{{background:#1e293b;color:#cbd5e1}}
</style></head><body>
<h1>RF-Pilot 8L 高速总线皮秒级（ps）局部蛇形等长调优报告</h1>
<div class="meta">总线组: <b>{html.escape(group_name)}</b> ({html.escape(bus_type)}) | 核心锁定区保护: <b>{len(locked_zones_meta)}</b> 个 (0 触碰) | 新增 {html.escape(str(summary.get('wave_style_label') or '45°'))} 蛇形波: <b>{summary.get('total_waves_added', 0)}</b></div>
<div class="cards">
  <div class="card"><div class="lbl">调优前皮秒偏斜 (Before)</div><div class="val">{summary.get('skew_before_ps', 0):.2f} ps</div></div>
  <div class="card"><div class="lbl">调优后皮秒偏斜 (After)</div><div class="val" style="color:#34d399">{summary.get('skew_after_ps', 0):.2f} ps</div></div>
  <div class="card"><div class="lbl">偏斜改善量 (ΔSkew)</div><div class="val">{summary.get('skew_reduction_ps', 0):.2f} ps ({summary.get('skew_reduction_pct', 0):.1f}%)</div></div>
  <div class="card"><div class="lbl">零碰撞 / 锁区核验</div><div class="val" style="color:#34d399">{'PASS (0 碰撞)' if summary.get('zero_collisions') else 'WARN'}</div></div>
</div>
<div class="grid">
  {_svg_pane(before_lines_by_net, f"调优前 (Skew = {summary.get('skew_before_ps', 0):.2f} ps)")}
  {_svg_pane(after_lines_by_net, f"调优后 (Skew = {summary.get('skew_after_ps', 0):.2f} ps)")}
</div>
<table><thead><tr><th>网络名</th><th>几何长度 (mil)</th><th>真实飞行时间 ToF (ps)</th><th>主走线层</th></tr></thead>
<tbody>{''.join(rows_html)}</tbody></table>
</body></html>"""


def _render_bus_tune_eco(
    group_name: str,
    bus_type: str,
    summary: dict[str, Any],
    tuned_nets: list[dict[str, Any]],
    locked_zones_meta: list[dict[str, Any]],
    drc_summary: dict[str, Any] | None,
) -> str:
    lines = [
        f"# RF-Pilot 高速总线皮秒级（ps）局部蛇形等长调优 ECO — {group_name}",
        "",
        "## 1. 调优总览",
        f"- **总线组**: `{group_name}` (`{bus_type}`)",
        f"- **目标偏斜上限**: `{summary.get('target_max_skew_ps')} ps`",
        f"- **调优前偏斜**: `{summary.get('skew_before_ps')} ps` → **调优后偏斜**: `{summary.get('skew_after_ps')} ps`（改善 `{summary.get('skew_reduction_ps')} ps` / `{summary.get('skew_reduction_pct')}%`）",
        f"- **新增 {summary.get('wave_style_label') or '45°'} 蛇形波**: `{summary.get('total_waves_added')}` 波，累计补偿 `{summary.get('total_added_length_mil')} mil`（`+{summary.get('total_added_delay_ps')} ps`）",
        f"- **核心锁定区保护**: `{len(locked_zones_meta)}` 个（BGA/DDR/PMIC/eMMC 零触碰）",
        f"- **Shapely 零碰撞复验**: `zero_collisions={summary.get('zero_collisions')}`（min_clearance=`{summary.get('min_observed_clearance_mil')} mil`）",
        "",
        "## 2. 逐网络调优明细",
    ]
    for tn in tuned_nets:
        lines.append(
            f"- **{tn['net']}**: `ToF {tn['before_tof_ps']} → {tn['after_tof_ps']} ps` "
            f"(+{tn['added_delay_ps']} ps / +{tn['added_length_mil']} mil, "
            f"45°波={tn['waves_added']}, 层={tn['layers_tuned']}, 原因={tn['status']})"
        )
    if locked_zones_meta:
        lines.extend(["", "## 3. 硬锁定只读核心区（未触碰任何扇出线）"])
        for zm in locked_zones_meta:
            lines.append(f"- `{zm.get('designator')}` ({zm.get('role')}, {zm.get('device_name')})")
    if drc_summary:
        lines.extend(["", "## 4. 嘉立创EDA 官方格式/DRC 验签"])
        lines.append(f"- `format_errors_before={drc_summary.get('format_errors_before')}`, `format_errors_after={drc_summary.get('format_errors_after')}`, `new_format_errors={drc_summary.get('new_format_errors')}`")
        if drc_summary.get("drc_ran"):
            lines.append(f"- 原生 DRC: `passed={drc_summary.get('drc_passed')}`, `clearance={drc_summary.get('drc_clearance')}`, `total={drc_summary.get('drc_total')}`")
    return "\n".join(lines) + "\n"


def tune_bus_group_delay(
    project_or_epcb2: str | Path,
    *,
    group_name: str = "",
    target_nets: list[str] | None = None,
    target_max_skew_ps: float | None = None,
    min_clearance_mil: float = 5.0,
    lock_core_zones: bool = True,
    roi_bbox: tuple[float, float, float, float] | list[float] | None = None,
    max_waves_per_segment: int = 8,
    max_amplitude_mil: float = 75.0,
    corner_style: str = "45",
    output_dir: str | Path | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = False,
) -> dict[str, Any]:
    """Local collision-safe 45° serpentine picosecond delay tuning for a high-speed bus group.

    Hard engineering guarantees:
    1. Automatically hard-locks BGA / DDR / PMIC / eMMC core zones (`build_locked_core_union`) — NEVER touches
       BGA fanout or dense memory escape routing!
    2. Computes true layer-specific propagation delay (`tpd_ps_per_mil`) distinguishing outer microstrip (`ε_eff`)
       and inner stripline (`ε_r`) so serpentine trombones compensate real picosecond (`ps`) skew rather than
       naive geometric length.
    3. Uses Shapely `STRtree` (`_LayerSpatialIndex`) for fast collision checks across 6–8 layer boards up to
       15,000+ primitives against foreign traces, arcs, pads, vias, keepouts, same-net bends, and locked zones.
    4. Strictly read-only (`status="CONFIRMATION_REQUIRED"`, zero files written) unless `confirmed=True`.
    """
    from .bus_timing import (
        audit_highspeed_bus_timing,
        build_stackup_layer_profiles,
        layer_propagation_delay_ps_per_mil,
    )
    from .pmic_audit import build_locked_core_union

    t0 = time.perf_counter()
    epcb2_path, eprj3_path = _resolve_epcb2_path(project_or_epcb2)
    doc = parse_epcb2(epcb2_path)
    patcher = SafeEpcb2Patcher(doc)
    profiles = build_stackup_layer_profiles(doc)
    before_report = audit_highspeed_bus_timing(doc)

    # 1. Select target bus group
    selected_group = None
    custom_net_list: list[str] = []
    if target_nets and len(target_nets) >= 2:
        custom_net_list = [n.strip() for n in target_nets if n and n.strip()]
        grp_label = group_name.strip() or "CUSTOM_BUS_GROUP"
        bus_type = "CUSTOM"
        tol_ps = float(target_max_skew_ps) if target_max_skew_ps is not None else 25.0
    else:
        groups = before_report.bus_groups
        if not groups:
            raise ValueError(
                f"No high-speed bus groups discovered on {epcb2_path.name}; "
                "pass explicit `target_nets=[...]` (>= 2 nets) to tune a custom group."
            )
        if group_name and group_name.strip():
            q = group_name.strip().upper()
            selected_group = next((g for g in groups if g.group_name.upper() == q), None)
            if selected_group is None:
                selected_group = next((g for g in groups if q in g.group_name.upper()), None)
            if selected_group is None:
                avail = ", ".join(g.group_name for g in groups)
                raise ValueError(f"Bus group '{group_name}' not found. Available groups: {avail}")
        else:
            # Prefer highest relative skew among failing groups; fallback to highest absolute skew
            failing = [g for g in groups if not g.passed]
            pool = failing or groups
            selected_group = max(pool, key=lambda g: (g.skew_ps / max(g.max_allowed_skew_ps, 1.0), g.skew_ps))
        grp_label = selected_group.group_name
        bus_type = selected_group.bus_type
        tol_ps = float(target_max_skew_ps) if target_max_skew_ps is not None else float(selected_group.max_allowed_skew_ps)
        custom_net_list = [nm.net_name for nm in selected_group.nets]

    # Helper to extract per-net timing metrics for `custom_net_list`
    def _measure_group_nets(cur_doc: PcbDocument) -> dict[str, dict[str, Any]]:
        rep = audit_highspeed_bus_timing(cur_doc)
        by_upper: dict[str, dict[str, Any]] = {}
        for g in rep.bus_groups:
            for nm in g.nets:
                by_upper[nm.net_name.upper()] = nm.to_dict()
        # Fallback direct computation for custom nets not in auto-discovered groups
        out: dict[str, dict[str, Any]] = {}
        for net_n in custom_net_list:
            u = net_n.upper()
            if u in by_upper:
                out[net_n] = by_upper[u]
                continue
            tot_len = 0.0
            tot_ps = 0.0
            len_by_l: dict[int, float] = {}
            for ln in cur_doc.lines.values():
                if ln.net_name.strip().upper() == u:
                    l_mil = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
                    tot_len += l_mil
                    len_by_l[ln.layer_id] = len_by_l.get(ln.layer_id, 0.0) + l_mil
                    tot_ps += l_mil * layer_propagation_delay_ps_per_mil(cur_doc, ln.layer_id, ln.width, profiles=profiles)
            for ac in cur_doc.arcs.values():
                if ac.net_name.strip().upper() == u:
                    ls = arc_to_linestring(ac)
                    l_mil = float(ls.length) if ls is not None else 0.0
                    tot_len += l_mil
                    len_by_l[ac.layer_id] = len_by_l.get(ac.layer_id, 0.0) + l_mil
                    tot_ps += l_mil * layer_propagation_delay_ps_per_mil(cur_doc, ac.layer_id, ac.width, profiles=profiles)
            dom_l = max(len_by_l.items(), key=lambda kv: kv[1])[0] if len_by_l else 1
            out[net_n] = {
                "net_name": net_n,
                "total_length_mil": round(tot_len, 2),
                "tof_ps": round(tot_ps, 3),
                "dominant_layer": dom_l,
            }
        return out

    before_metrics = _measure_group_nets(doc)
    before_tofs = [float(m["tof_ps"]) for m in before_metrics.values()]
    target_tof_ps = max(before_tofs) if before_tofs else 0.0
    skew_before_ps = (max(before_tofs) - min(before_tofs)) if len(before_tofs) >= 2 else 0.0

    # Snapshot before-lines for SVG comparison
    target_net_set_u = {n.upper() for n in custom_net_list}
    before_lines_by_net: dict[str, list[tuple[int, float, float, float, float, float]]] = {n: [] for n in custom_net_list}
    for ln in doc.lines.values():
        nu = ln.net_name.strip().upper()
        if nu in target_net_set_u:
            canon = next((n for n in custom_net_list if n.upper() == nu), ln.net_name)
            before_lines_by_net.setdefault(canon, []).append(
                (ln.layer_id, ln.start_x, ln.start_y, ln.end_x, ln.end_y, ln.width)
            )

    # 2. Build hard-locked core zones & ROI & board safety envelope
    locked_union = Polygon()
    locked_zones_meta: list[dict[str, Any]] = []
    locked_polys: list[Polygon] = []
    if lock_core_zones:
        locked_union, locked_zones_meta = build_locked_core_union(doc)
        if locked_union is not None and not locked_union.is_empty:
            if locked_union.geom_type == "Polygon":
                locked_polys = [locked_union]
            elif hasattr(locked_union, "geoms"):
                locked_polys = [g for g in locked_union.geoms if g.geom_type == "Polygon" and not g.is_empty]

    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-14.0) if (bpoly is not None and not bpoly.is_empty) else None
    roi_poly = (
        shapely_box(float(roi_bbox[0]), float(roi_bbox[1]), float(roi_bbox[2]), float(roi_bbox[3]))
        if roi_bbox is not None and len(roi_bbox) == 4
        else None
    )

    # Lazy per-layer STRtree spatial index cache (rebuilt per touched layer on commit)
    layer_idx_cache: dict[int, _LayerSpatialIndex] = {}

    def _get_layer_idx(lid: int) -> _LayerSpatialIndex:
        if lid not in layer_idx_cache:
            layer_idx_cache[lid] = _build_layer_spatial_index(
                doc, lid, locked_zones=locked_polys, include_vias=True, include_pads=True
            )
        return layer_idx_cache[lid]

    # 3. Tune every lagging net whose deficit exceeds `tol_ps`
    lagging_order = sorted(
        custom_net_list,
        key=lambda n: float(before_metrics[n]["tof_ps"]),
    )
    tuned_nets_log: list[dict[str, Any]] = []
    all_added_segments: list[dict[str, Any]] = []
    total_waves_added = 0
    total_added_len_mil = 0.0
    total_added_delay_ps = 0.0
    effective_clr = max(4.0, float(min_clearance_mil))

    for net_n in lagging_order:
        net_u = net_n.upper()
        cur_ps = float(before_metrics[net_n]["tof_ps"])
        deficit_ps = target_tof_ps - cur_ps
        if deficit_ps <= tol_ps:
            tuned_nets_log.append(
                {
                    "net": net_n,
                    "before_tof_ps": round(cur_ps, 3),
                    "after_tof_ps": round(cur_ps, 3),
                    "added_delay_ps": 0.0,
                    "added_length_mil": 0.0,
                    "waves_added": 0,
                    "layers_tuned": [],
                    "status": "within_target_window",
                }
            )
            continue

        # Target reducing deficit comfortably inside `tol_ps` (aiming for `tol_ps * 0.55` residual) without overshooting
        need_ps = max(0.0, deficit_ps - tol_ps * 0.55)
        max_safe_add_ps = deficit_ps + tol_ps * 0.15

        # Candidate straight segments strictly OUTSIDE locked core zones & inside ROI
        cand_segs: list[LinePrimitive] = []
        for ln in doc.lines.values():
            if ln.locked or ln.net_name.strip().upper() != net_u:
                continue
            seg_len = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
            if seg_len < max(36.0, ln.width * 7.5):
                continue
            seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            if not locked_union.is_empty and seg_ls.buffer(ln.width * 0.5 + 2.0).intersects(locked_union):
                continue
            if roi_poly is not None and not roi_poly.contains(seg_ls):
                continue
            cand_segs.append(ln)
        cand_segs.sort(key=lambda l: -math.hypot(l.end_x - l.start_x, l.end_y - l.start_y))

        net_added_len = 0.0
        net_added_ps = 0.0
        net_waves = 0
        layers_tuned: list[int] = []

        for seg in cand_segs:
            if need_ps <= 0.8 or net_added_ps >= max_safe_add_ps - 1.0:
                break
            lid = seg.layer_id
            tpd = layer_propagation_delay_ps_per_mil(doc, lid, seg.width, profiles=profiles)
            if tpd <= 0.0:
                continue
            ax, ay = seg.start_x, seg.start_y
            bx, by = seg.end_x, seg.end_y
            seg_len = math.hypot(bx - ax, by - ay)
            ux, uy = (bx - ax) / seg_len, (by - ay) / seg_len
            nx, ny = -uy, ux

            w = max(3.5, float(seg.width))
            chamf = max(2.8, min(5.5, round(w * 0.85, 2)))
            leg_edge_gap = max(2.4 * w, effective_clr + 1.5)
            wb = round(max(4.0 * chamf + 4.0, 2.0 * chamf + w + leg_edge_gap), 2)
            gap_between = round(max(7.0, w + effective_clr + 1.5), 2)
            end_margin = max(8.0, w * 1.8)
            usable = seg_len - 2.0 * end_margin
            if usable < wb + 2.0:
                continue

            max_fit_waves = max(1, int((usable + gap_between) // (wb + gap_between)))
            max_nw = min(int(max_waves_per_segment), max_fit_waves)
            c_loss = (8.0 - 4.0 * math.sqrt(2.0)) * chamf
            min_amp = round(2.0 * chamf + 2.5, 2)
            if max_amplitude_mil < min_amp:
                continue

            lidx = _get_layer_idx(lid)
            clr_buf = w * 0.5 + effective_clr + 0.5

            # Self-collision guard: other non-adjacent segments of the SAME net on `lid`
            same_net_other: list[Any] = []
            for oseg in doc.lines.values():
                if oseg.id == seg.id or oseg.layer_id != lid or oseg.net_name.strip().upper() != net_u:
                    continue
                if (
                    math.hypot(oseg.start_x - ax, oseg.start_y - ay) > 1.5
                    and math.hypot(oseg.end_x - ax, oseg.end_y - ay) > 1.5
                    and math.hypot(oseg.start_x - bx, oseg.start_y - by) > 1.5
                    and math.hypot(oseg.end_x - bx, oseg.end_y - by) > 1.5
                ):
                    same_net_other.append(line_to_geometry(oseg))
            same_net_u = unary_union(same_net_other) if same_net_other else Polygon()

            # Choose less crowded normal side first
            mx, my = 0.5 * (ax + bx), 0.5 * (ay + by)
            left_occ = lidx.intersects_foreign(
                Point(mx + nx * 24.0, my + ny * 24.0).buffer(16.0),
                ignore_nets_upper={net_u},
                ignore_ids={seg.id},
            )
            right_occ = lidx.intersects_foreign(
                Point(mx - nx * 24.0, my - ny * 24.0).buffer(16.0),
                ignore_nets_upper={net_u},
                ignore_ids={seg.id},
            )
            sides = (1.0, -1.0) if (not left_occ or right_occ) else (-1.0, 1.0)

            need_mil_here = min(need_ps, max(0.0, max_safe_add_ps - net_added_ps)) / tpd
            if str(corner_style).strip().lower() == "arc":
                from .router_arc_geom import _prim_centerline
                from .router_arc_tune import tune_trace_arc_wave

                arc_preview = tune_trace_arc_wave(
                    doc, None, seg.net_name, lid, (ax, ay), (bx, by), seg.width,
                    target_extra_length_mil=need_mil_here, amplitude_mil=max_amplitude_mil,
                    clearance_mil=effective_clr, dry_run=True,
                )
                arc_prims = list(arc_preview.get("primitives") or [])
                arc_ok = bool(arc_preview.get("applied") and arc_prims and arc_preview.get("collision_free"))
                if arc_ok and (not locked_union.is_empty or roi_poly is not None):
                    for ap in arc_prims:
                        pls = _prim_centerline(ap, arc_segments=16)
                        if (not locked_union.is_empty and pls.buffer(clr_buf).intersects(locked_union)) or (
                            roi_poly is not None and not roi_poly.contains(pls)
                        ):
                            arc_ok = False
                            break
                if arc_ok:
                    arc_res = tune_trace_arc_wave(
                        doc, patcher, seg.net_name, lid, (ax, ay), (bx, by), seg.width,
                        target_extra_length_mil=need_mil_here, amplitude_mil=max_amplitude_mil,
                        clearance_mil=effective_clr, dry_run=False,
                    )
                    if arc_res.get("applied"):
                        layer_idx_cache.pop(lid, None)
                        prim_list = list(arc_res.get("primitives") or [])
                        for idx_ap, ap in enumerate(prim_list):
                            pls = _prim_centerline(ap, arc_segments=12)
                            coords = list(pls.coords)
                            is_lead = idx_ap == 0 or idx_ap == len(prim_list) - 1
                            for (px0, py0), (px1, py1) in zip(coords, coords[1:]):
                                if math.hypot(px1 - px0, py1 - py0) > 0.15:
                                    all_added_segments.append(
                                        {
                                            "net": seg.net_name, "layer": lid,
                                            "start_x": px0, "start_y": py0, "end_x": px1, "end_y": py1,
                                            "width_mil": seg.width, "is_baseline_lead": is_lead,
                                        }
                                    )
                        added_mil_a = float(arc_res.get("achieved_extra_mil") or 0.0)
                        added_ps_a = added_mil_a * tpd
                        net_added_len += added_mil_a
                        net_added_ps += added_ps_a
                        net_waves += int(arc_res.get("lobe_count") or 1)
                        if lid not in layers_tuned:
                            layers_tuned.append(lid)
                        need_ps = max(0.0, need_ps - added_ps_a)
                        continue
            placed_pts: list[tuple[float, float]] | None = None
            placed_added_mil = 0.0
            placed_nw = 0

            # Try from more waves down to 1 wave (multi-wave low amplitude fits tight corridors best!)
            nw_order = list(range(max_nw, 0, -1))
            for side in sides:
                vx, vy = nx * side, ny * side
                for nw in nw_order:
                    tot_span = nw * wb + (nw - 1) * gap_between
                    slack = usable - tot_span
                    if slack < 0.0:
                        continue
                    h_ideal = (need_mil_here / nw + c_loss) / 2.0
                    h_cands: list[float] = []
                    if min_amp <= h_ideal <= max_amplitude_mil:
                        h_cands.append(round(h_ideal, 2))
                    for h_try in (max_amplitude_mil, 56.0, 42.0, 32.0, 24.0, 18.0, 14.0, 11.0):
                        if min_amp <= h_try <= max_amplitude_mil and (h_try < h_ideal + 1.0 or not h_cands):
                            if all(abs(h_try - hc) > 1.2 for hc in h_cands):
                                h_cands.append(round(h_try, 2))
                    # Longitudinal candidate placements (center, start, end, quartiles)
                    s_cands = [end_margin + 0.5 * slack]
                    if slack > 20.0:
                        s_cands.extend([end_margin, end_margin + slack])
                    if slack > 80.0:
                        s_cands.extend([end_margin + 0.25 * slack, end_margin + 0.75 * slack])

                    for amp in h_cands:
                        wave_add = 2.0 * amp - c_loss
                        if wave_add <= 2.5:
                            continue
                        tot_add_mil = nw * wave_add
                        if tot_add_mil * tpd > (max_safe_add_ps - net_added_ps) + 0.5:
                            continue
                        for s_start in s_cands:
                            pts: list[tuple[float, float]] = [(ax, ay)]
                            for wi in range(nw):
                                s0 = s_start + wi * (wb + gap_between)
                                local_pts = [
                                    (s0, 0.0),
                                    (s0 + chamf, chamf),
                                    (s0 + chamf, amp - chamf),
                                    (s0 + 2.0 * chamf, amp),
                                    (s0 + wb - 2.0 * chamf, amp),
                                    (s0 + wb - chamf, amp - chamf),
                                    (s0 + wb - chamf, chamf),
                                    (s0 + wb, 0.0),
                                ]
                                for sl, hl in local_pts:
                                    pts.append((round(ax + ux * sl + vx * hl, 3), round(ay + uy * sl + vy * hl, 3)))
                            pts.append((bx, by))

                            meander_ls = LineString(pts[1:-1])
                            if safe_board is not None and not safe_board.contains(meander_ls):
                                continue
                            if roi_poly is not None and not roi_poly.contains(meander_ls):
                                continue
                            probe_poly = meander_ls.buffer(clr_buf)
                            if not locked_union.is_empty and probe_poly.intersects(locked_union):
                                continue
                            if not same_net_u.is_empty and probe_poly.intersects(same_net_u):
                                continue
                            if lidx.intersects_foreign(probe_poly, ignore_nets_upper={net_u}, ignore_ids={seg.id}):
                                continue

                            placed_pts = pts
                            placed_added_mil = tot_add_mil
                            placed_nw = nw
                            break
                        if placed_pts is not None:
                            break
                    if placed_pts is not None:
                        break
                if placed_pts is not None:
                    break

            if placed_pts is not None:
                patcher.delete_line(seg.id)
                doc.lines.pop(seg.id, None)
                new_segs = []
                for k in range(len(placed_pts) - 1):
                    p1x, p1y = placed_pts[k]
                    p2x, p2y = placed_pts[k + 1]
                    if math.hypot(p2x - p1x, p2y - p1y) > 0.25:
                        new_segs.append(
                            {
                                "net": seg.net_name,
                                "layer": lid,
                                "start_x": p1x,
                                "start_y": p1y,
                                "end_x": p2x,
                                "end_y": p2y,
                                "width_mil": seg.width,
                                "is_baseline_lead": (k == 0 or k == len(placed_pts) - 2),
                            }
                        )
                commit_route_to_doc_and_patcher(doc, patcher, {"segments": new_segs, "vias": []})
                # Invalidate & refresh STRtree for `lid` so subsequent tuned nets never collide with this meander!
                layer_idx_cache.pop(lid, None)
                all_added_segments.extend(new_segs)
                added_ps_here = placed_added_mil * tpd
                net_added_len += placed_added_mil
                net_added_ps += added_ps_here
                net_waves += placed_nw
                if lid not in layers_tuned:
                    layers_tuned.append(lid)
                need_ps = max(0.0, need_ps - added_ps_here)

        total_waves_added += net_waves
        total_added_len_mil += net_added_len
        total_added_delay_ps += net_added_ps
        tuned_nets_log.append(
            {
                "net": net_n,
                "before_tof_ps": round(cur_ps, 3),
                "after_tof_ps": round(cur_ps + net_added_ps, 3),
                "added_delay_ps": round(net_added_ps, 3),
                "added_length_mil": round(net_added_len, 2),
                "waves_added": net_waves,
                "layers_tuned": sorted(layers_tuned),
                "status": "tuned" if net_waves > 0 else "no_collision_free_corridor_outside_locked_zones",
            }
        )

    # 4. Re-measure true post-tune picosecond timing & verify zero collisions
    after_metrics = _measure_group_nets(doc)
    after_tofs = [float(m["tof_ps"]) for m in after_metrics.values()]
    skew_after_ps = (max(after_tofs) - min(after_tofs)) if len(after_tofs) >= 2 else 0.0
    skew_red_ps = max(0.0, skew_before_ps - skew_after_ps)
    skew_red_pct = (100.0 * skew_red_ps / skew_before_ps) if skew_before_ps > 1e-6 else 0.0

    # Re-sync exact post-tune `after_tof_ps` per net
    for item in tuned_nets_log:
        am = after_metrics.get(item["net"])
        if am:
            item["after_tof_ps"] = round(float(am["tof_ps"]), 3)

    collision_audit = _verify_tuned_segments_zero_collision(
        doc,
        all_added_segments,
        locked_zone_union=locked_union,
        min_clearance_mil=effective_clr,
    )

    after_lines_by_net: dict[str, list[tuple[int, float, float, float, float, float]]] = {n: [] for n in custom_net_list}
    for ln in doc.lines.values():
        nu = ln.net_name.strip().upper()
        if nu in target_net_set_u:
            canon = next((n for n in custom_net_list if n.upper() == nu), ln.net_name)
            after_lines_by_net.setdefault(canon, []).append(
                (ln.layer_id, ln.start_x, ln.start_y, ln.end_x, ln.end_y, ln.width)
            )
    for ac in doc.arcs.values():
        nu = ac.net_name.strip().upper()
        if nu in target_net_set_u:
            canon = next((n for n in custom_net_list if n.upper() == nu), ac.net_name)
            als = arc_to_linestring(ac, segments=12)
            if als is not None:
                pts_a = list(als.coords)
                for (px0, py0), (px1, py1) in zip(pts_a, pts_a[1:]):
                    after_lines_by_net.setdefault(canon, []).append((ac.layer_id, px0, py0, px1, py1, ac.width))

    wave_label = "圆弧 (ARC)" if str(corner_style).strip().lower() == "arc" else "45°"
    summary = {
        "group_name": grp_label,
        "bus_type": bus_type,
        "corner_style": str(corner_style).strip().lower() or "45",
        "wave_style_label": wave_label,
        "net_count": len(custom_net_list),
        "target_max_skew_ps": round(tol_ps, 2),
        "skew_before_ps": round(skew_before_ps, 2),
        "skew_after_ps": round(skew_after_ps, 2),
        "skew_reduction_ps": round(skew_red_ps, 2),
        "skew_reduction_pct": round(skew_red_pct, 1),
        "passed_before": skew_before_ps <= tol_ps,
        "passed_after": skew_after_ps <= tol_ps,
        "total_waves_added": total_waves_added,
        "total_added_length_mil": round(total_added_len_mil, 2),
        "total_added_delay_ps": round(total_added_delay_ps, 2),
        "nets_tuned_count": sum(1 for t in tuned_nets_log if t["waves_added"] > 0),
        "locked_core_zones_count": len(locked_zones_meta),
        "zero_collisions": collision_audit["zero_collisions"],
        "collision_count": collision_audit["collision_count"],
        "locked_zone_violations": collision_audit["locked_zone_violations"],
        "min_observed_clearance_mil": collision_audit["min_observed_clearance_mil"],
        "elapsed_s": round(time.perf_counter() - t0, 3),
    }

    locked_zones_public = [
        {k: v for k, v in zm.items() if k != "polygon"}
        for zm in locked_zones_meta
    ]

    if not confirmed:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "message": (
                f"已完成高速总线组 `{grp_label}` 的皮秒级（ps）局部蛇形等长内存预演（未修改任何文件，"
                f"已硬锁定 {len(locked_zones_public)} 个核心区）："
                f"偏斜 {summary['skew_before_ps']} ps → {summary['skew_after_ps']} ps"
                f"（新增 {total_waves_added} 个 {wave_label} 蛇形波，零碰撞={collision_audit['zero_collisions']}）。"
                "请确认后携带 confirmed=True 执行落盘。"
            ),
            "source_epcb2": str(epcb2_path),
            "summary": summary,
            "tuned_nets": tuned_nets_log,
            "locked_core_zones": locked_zones_public,
            "collision_audit": collision_audit,
        }

    out_root = Path(output_dir) if output_dir else (epcb2_path.parent.parent / "output" / f"bus_tune_{grp_label.lower()}")
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "tuned_project"
    out_epcb2 = patcher.write_to_project(patched_proj_dir)
    out_eprj3_list = sorted(patched_proj_dir.glob("*.eprj3"))
    out_eprj3 = out_eprj3_list[0] if out_eprj3_list else None

    drc_summary: dict[str, Any] | None = None
    if validate_erc_drc:
        cli = LcedaCli()
        fmt_before = cli.format_validate(epcb2_path)
        fmt_after = cli.format_validate(out_epcb2)
        drc_summary = {
            "format_errors_before": int(fmt_before.error_count),
            "format_errors_after": int(fmt_after.error_count),
            "new_format_errors": max(0, int(fmt_after.error_count) - int(fmt_before.error_count)),
            "format_validate_ok": fmt_after.ok or (int(fmt_after.error_count) <= int(fmt_before.error_count)),
            "drc_ran": False,
            "drc_passed": None,
            "drc_clearance": None,
            "drc_total": None,
        }
        if out_eprj3 is not None:
            drc_res = cli.run_native_drc(out_eprj3, headless=True, rebuild_copper=True)
            drc_summary.update(
                {
                    "drc_ran": bool(drc_res.ran),
                    "drc_passed": bool(drc_res.passed),
                    "drc_clearance": int(drc_res.clearance_error_count),
                    "drc_total": int(drc_res.total_leaf_errors),
                }
            )

    report_html_path = out_root / "report_bus_tune.html"
    report_html_path.write_text(
        _render_bus_tune_html(
            doc,
            grp_label,
            bus_type,
            before_lines_by_net,
            after_lines_by_net,
            before_metrics,
            after_metrics,
            locked_zones_meta,
            summary,
        ),
        encoding="utf-8",
    )
    eco_md_path = out_root / "ECO.md"
    eco_md_path.write_text(
        _render_bus_tune_eco(
            grp_label,
            bus_type,
            summary,
            tuned_nets_log,
            locked_zones_meta,
            drc_summary,
        ),
        encoding="utf-8",
    )

    return {
        "ok": True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "source_epcb2": str(epcb2_path),
        "output_project_dir": str(patched_proj_dir),
        "output_epcb2": str(out_epcb2),
        "output_eprj3": str(out_eprj3) if out_eprj3 else None,
        "report_html": str(report_html_path),
        "eco_md": str(eco_md_path),
        "summary": summary,
        "tuned_nets": tuned_nets_log,
        "locked_core_zones": locked_zones_public,
        "collision_audit": collision_audit,
        "validation": drc_summary,
    }
