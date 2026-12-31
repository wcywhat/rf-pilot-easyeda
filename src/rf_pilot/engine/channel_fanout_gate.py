"""Deterministic Pre-Route Channel Width, BGA Plane-Web Budget & Legal Fanout Via Gate (units: mil).

Runs BEFORE committing copper tracks or vias to catch:
1. Unroutable corridor / channel width bottlenecks (`compute_channel_width_budget`).
2. Dense BGA / via-array inner-plane antipad copper-web starvation & plane severing
   (`audit_bga_plane_web_budget`).
3. Rotated SMD pad nearest legal fanout via placement avoiding foreign copper,
   solder-mask dam violations, board edges, keepouts, and reserved channels
   (`find_nearest_legal_fanout_via`).
4. Pre-write layer-transition via validation blocking via-in-pad / dam / clearance /
   inset violations and flagging unjustified mid-trace drops with legal pad-adjacent
   alternatives (`validate_fanout_via_gate`).
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any
from shapely.geometry import LineString, Point
from shapely.geometry.base import BaseGeometry
from shapely.strtree import STRtree
from rf_pilot.eprj3.geometry import pad_to_geometry
from rf_pilot.eprj3.parser import PadPrimitive, PcbDocument, pad_belongs_to_comp_id
from .outline_geom import build_board_outline_polygon
from .channel_budget import (
    logger,
    RULE_VIA_IN_PAD_OR_DAM_VIOLATION,
    RULE_UNJUSTIFIED_MIDTRACE_VIA,
    RULE_VIA_CLEARANCE_VIOLATION,
    RULE_VIA_OUTSIDE_BOARD_INSET,
    RULE_VIA_IN_KEEPOUT_REGION,
    _BOARD_EDGE_INSET_MIL,
    _EPS,
    _sf,
    _norm_net,
    _pad_is_through_hole,
    is_thermal_pad,
    _collect_all_layer_foreign_copper,
    _collect_via_keepouts,
    _parse_reserved_channels,
    _tree_min_distance,
    compute_channel_width_budget,
    audit_bga_plane_web_budget,
)

__all__ = [
    "logger",
    "is_thermal_pad",
    "compute_channel_width_budget",
    "audit_bga_plane_web_budget",
    "find_nearest_legal_fanout_via",
    "validate_fanout_via_gate",
]


def _pad_ray_exit_distance(pad_geom: BaseGeometry, px: float, py: float, ux: float, uy: float, span: float) -> float:
    inter = LineString([(px, py), (px + span * ux, py + span * uy)]).intersection(pad_geom)
    if inter.is_empty:
        return 0.0
    max_proj = 0.0

    def _visit(g: BaseGeometry) -> None:
        nonlocal max_proj
        if g.is_empty:
            return
        if hasattr(g, "coords"):
            for x, y in g.coords:
                max_proj = max(max_proj, (float(x) - px) * ux + (float(y) - py) * uy)
        elif hasattr(g, "geoms"):
            for sub in g.geoms:
                _visit(sub)

    _visit(inter)
    return max_proj


def _build_pad_fanout_directions(pad_angle_deg: float) -> list[float]:
    base = float(pad_angle_deg or 0.0) % 360.0
    dirs: list[float] = []
    for ang in [(base + k * 45.0) % 360.0 for k in range(8)] + [k * 45.0 for k in range(8)]:
        if not any(min(abs(ang - p), 360.0 - abs(ang - p)) < 1.0 for p in dirs):
            dirs.append(round(ang, 3))
    return dirs


def find_nearest_legal_fanout_via(
    doc: PcbDocument,
    pad: PadPrimitive,
    *,
    via_dia_mil: float = 19.685,
    via_hole_mil: float = 11.811,
    clearance_mil: float = 6.0,
    solder_mask_dam_mil: float = 3.5,
    max_stub_mil: float = 80.0,
    reserved_channels: list[Any] | None = None,
) -> dict[str, Any]:
    """Search outward from a (possibly rotated) SMD pad for the nearest DRC/DFM-legal fanout via coordinate."""
    px, py = float(pad.center_x), float(pad.center_y)
    pad_net, pad_net_u = (pad.net_name or "").strip(), _norm_net(pad.net_name)
    pad_layer = 1 if int(pad.layer_id) not in (1, 2) else int(pad.layer_id)
    pad_geom, thermal_ok = pad_to_geometry(pad), is_thermal_pad(pad)

    via_r, hole_r = max(float(via_dia_mil) * 0.5, 2.0), max(float(via_hole_mil) * 0.5, 1.0)
    clr, dam = max(float(clearance_mil), 0.0), max(float(solder_mask_dam_mil), 0.0)
    min_pad_center_clr = max(via_r + dam, hole_r + dam)
    max_stub = max(float(max_stub_mil), min_pad_center_clr + 2.0)

    copper_layers = sorted(set(doc.copper_layer_ids()) | {1, 2})
    ignore_u = {pad_net_u} if pad_net_u else set()
    foreign_all, foreign_by_layer = _collect_all_layer_foreign_copper(doc, ignore_u, copper_layers)
    f_all_tree = STRtree(foreign_all) if foreign_all else None
    layer_foreign = foreign_by_layer.get(pad_layer, [])
    f_layer_tree = STRtree(layer_foreign) if layer_foreign else None

    keepouts = _collect_via_keepouts(doc)
    ko_tree = STRtree(keepouts) if keepouts else None
    reserved = _parse_reserved_channels(reserved_channels, default_hw=max(clr, 4.0))
    res_tree = STRtree(reserved) if reserved else None
    board_poly = build_board_outline_polygon(doc)

    same_smd_geoms = [
        pad_to_geometry(o) for o in doc.pads.values()
        if o.id != pad.id and not _pad_is_through_hole(o) and not is_thermal_pad(o) and pad_net_u and _norm_net(o.net_name) == pad_net_u
    ]
    same_smd_tree = STRtree(same_smd_geoms) if same_smd_geoms else None
    same_net_vias = [
        (float(v.center_x), float(v.center_y), max(_sf(v.via_diameter) * 0.5, 2.0))
        for v in doc.vias.values() if pad_net_u and _norm_net(v.net_name) == pad_net_u
    ]

    pbx0, pby0, pbx1, pby1 = pad_geom.bounds
    pad_span = max(math.hypot(pbx1 - pbx0, pby1 - pby0), 10.0) + 10.0
    dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
    stub_half_w = min(3.0, max(1.5, 0.35 * min(max(_sf(dp.get("width"), 16.0), 4.0), max(_sf(dp.get("height"), 16.0), 4.0))))

    blocked_reasons: set[str] = set()
    accepted: list[dict[str, Any]] = []

    def _eval(vx: float, vy: float, dir_deg: float, stub_pts: list[tuple[float, float]], stub_len: float, dogleg: bool) -> None:
        vx, vy = round(vx, 2), round(vy, 2)
        pts_eff = [*stub_pts[:-1], (vx, vy)] if stub_pts else [(vx, vy)]
        pt = Point(vx, vy)
        if board_poly is not None and not board_poly.is_empty:
            if (not board_poly.contains(pt)) or float(pt.distance(board_poly.boundary)) < _BOARD_EDGE_INSET_MIL + via_r - 1e-4:
                blocked_reasons.add("board_outline_inset")
                return
        if ko_tree is not None and len(ko_tree.query(pt.buffer(via_r, quad_segs=10), predicate="intersects")) > 0:
            blocked_reasons.add("keepout_region")
            return
        if res_tree is not None and _tree_min_distance(res_tree, reserved, pt, via_r + clr + 2.0) < via_r + clr - 1e-4:
            blocked_reasons.add("reserved_channel")
            return
        d_parent = float(pt.distance(pad_geom))
        if not thermal_ok and d_parent < min_pad_center_clr - 1e-4:
            blocked_reasons.add("solder_mask_dam_or_via_in_pad")
            return
        if same_smd_tree is not None and _tree_min_distance(same_smd_tree, same_smd_geoms, pt, min_pad_center_clr + 2.0) < min_pad_center_clr - 1e-4:
            blocked_reasons.add("same_net_smd_pad_dam")
            return
        if any(math.hypot(vx - ovx, vy - ovy) < via_r + ovr + clr - 1e-4 for ovx, ovy, ovr in same_net_vias):
            blocked_reasons.add("same_net_via_collision")
            return
        d_foreign = _tree_min_distance(f_all_tree, foreign_all, pt, via_r + clr + 40.0)
        if d_foreign < via_r + clr - 1e-4:
            blocked_reasons.add("foreign_copper_clearance")
            return
        if len(pts_eff) >= 2 and stub_len > _EPS and f_layer_tree is not None:
            stub_out = LineString(pts_eff).difference(pad_geom)
            if not stub_out.is_empty and _tree_min_distance(f_layer_tree, layer_foreign, stub_out, stub_half_w + clr + 2.0) < stub_half_w + clr - 1e-4:
                blocked_reasons.add("stub_crosses_foreign_copper")
                return
        accepted.append({
            "x": vx, "y": vy, "stub_len": stub_len, "dir_deg": dir_deg % 360.0, "dogleg": dogleg,
            "knee_xy": (round(pts_eff[1][0], 2), round(pts_eff[1][1], 2)) if (dogleg and len(pts_eff) == 3) else None,
            "foreign_margin": (d_foreign - via_r) if math.isfinite(d_foreign) else 999.0,
            "pad_edge_gap": max(0.0, d_parent - via_r),
        })

    if thermal_ok:
        _eval(px, py, 0.0, [(px, py)], 0.0, False)

    for deg in _build_pad_fanout_directions(pad.pad_angle):
        rad = math.radians(deg)
        ux, uy = math.cos(rad), math.sin(rad)
        edge_r = _pad_ray_exit_distance(pad_geom, px, py, ux, uy, pad_span)
        min_r = edge_r + min_pad_center_clr + 0.25
        if min_r <= max_stub + _EPS:
            radii, cur = [min_r], min_r + 2.0
            while cur <= max_stub + _EPS:
                radii.append(cur)
                cur += 4.0
            if abs(radii[-1] - max_stub) > 0.5:
                radii.append(max_stub)
            for r in radii:
                _eval(px + r * ux, py + r * uy, deg, [(px, py), (px + r * ux, py + r * uy)], r, False)

        for d1 in (edge_r + 4.0, edge_r + 10.0, edge_r + 18.0):
            if d1 >= max_stub:
                continue
            kx, ky = px + d1 * ux, py + d1 * uy
            for turn in (-45.0, 45.0):
                t_rad = math.radians((deg + turn) % 360.0)
                tx, ty = math.cos(t_rad), math.sin(t_rad)
                d2 = max(6.0, min_pad_center_clr * 0.6)
                while d1 + d2 <= max_stub + _EPS:
                    _eval(kx + d2 * tx, ky + d2 * ty, deg, [(px, py), (kx, ky), (kx + d2 * tx, ky + d2 * ty)], d1 + d2, True)
                    d2 += 6.0

    accepted.sort(key=lambda c: (round(c["stub_len"], 2), 1 if c["dogleg"] else 0, -round(min(c["foreign_margin"], 200.0), 2), c["dir_deg"]))
    unique: list[dict[str, Any]] = []
    for cand in accepted:
        if not any(math.hypot(cand["x"] - p["x"], cand["y"] - p["y"]) < 2.0 for p in unique):
            unique.append(cand)
            if len(unique) >= 12:
                break

    if not unique:
        return {
            "found": False, "pad_id": pad.id, "pad_net": pad_net, "best_xy": None,
            "stub_length_mil": None, "direction_deg": None, "candidates": [],
            "blocked_reasons": sorted(blocked_reasons) or ["no_candidate_within_max_stub"],
        }

    formatted = [
        {
            "xy": (c["x"], c["y"]), "stub_length_mil": round(c["stub_len"], 3), "direction_deg": round(c["dir_deg"], 1),
            "dogleg": c["dogleg"], "knee_xy": c["knee_xy"],
            "min_foreign_clearance_mil": round(c["foreign_margin"], 3), "pad_edge_gap_mil": round(c["pad_edge_gap"], 3),
        }
        for c in unique
    ]
    return {
        "found": True, "pad_id": pad.id, "pad_net": pad_net, "best_xy": formatted[0]["xy"],
        "stub_length_mil": formatted[0]["stub_length_mil"], "direction_deg": formatted[0]["direction_deg"],
        "candidates": formatted, "blocked_reasons": sorted(blocked_reasons),
    }


def _resolve_pad_ref(doc: PcbDocument, pad_ref: Any, net_u: str) -> PadPrimitive | None:
    if isinstance(pad_ref, PadPrimitive):
        return pad_ref
    if not pad_ref:
        return None
    ref_s = str(pad_ref).strip()
    if ref_s in doc.pads:
        return doc.pads[ref_s]
    for sep in (".", "-", ":"):
        if sep in ref_s:
            des_u, pin_u = (s.strip().upper() for s in ref_s.split(sep, 1))
            for comp in doc.components.values():
                if (comp.designator or "").strip().upper() == des_u:
                    for pad in doc.pads.values():
                        if pad_belongs_to_comp_id(pad.id, comp.id) and str(pad.num or "").strip().upper() == pin_u:
                            return pad
    for pad in doc.pads.values():
        if str(pad.num or "").strip().upper() == ref_s.upper() and (not net_u or _norm_net(pad.net_name) == net_u):
            return pad
    return None


def validate_fanout_via_gate(
    doc: PcbDocument,
    proposed_vias: list[dict[str, Any]],
    *,
    max_pad_distance_mil: float = 95.0,
    clearance_mil: float = 6.0,
    solder_mask_dam_mil: float = 3.5,
    allow_midtrace_with_reason: bool = True,
) -> dict[str, Any]:
    """Pre-write gate validating every proposed layer-transition via before committing to PCB copper."""
    clr, dam, max_pad_d = max(float(clearance_mil), 0.0), max(float(solder_mask_dam_mil), 0.0), max(float(max_pad_distance_mil), 1.0)
    copper_layers = sorted(set(doc.copper_layer_ids()) | {1, 2})
    board_poly = build_board_outline_polygon(doc)
    keepouts = _collect_via_keepouts(doc)
    ko_tree = STRtree(keepouts) if keepouts else None
    pad_geom_cache = {pid: pad_to_geometry(p) for pid, p in doc.pads.items()}
    pads_by_net: dict[str, list[PadPrimitive]] = defaultdict(list)
    for pad in doc.pads.values():
        if nu := _norm_net(pad.net_name):
            pads_by_net[nu].append(pad)

    foreign_cache: dict[str, tuple[STRtree | None, list[BaseGeometry]]] = {}

    def _foreign_tree(net_u: str) -> tuple[STRtree | None, list[BaseGeometry]]:
        if net_u not in foreign_cache:
            geoms, _ = _collect_all_layer_foreign_copper(doc, {net_u} if net_u else set(), copper_layers)
            foreign_cache[net_u] = (STRtree(geoms) if geoms else None, geoms)
        return foreign_cache[net_u]

    violations: list[dict[str, Any]] = []
    warnings: list[dict[str, Any]] = []
    alternatives: list[dict[str, Any]] = []
    parsed: list[dict[str, Any]] = []

    for idx, pv in enumerate(proposed_vias):
        net = str(pv.get("net") or pv.get("net_name") or "").strip()
        hole_mil = max(_sf(pv.get("hole_mil", pv.get("hole_diameter")), 11.811), 1.0)
        dia_mil = max(_sf(pv.get("dia_mil", pv.get("via_diameter")), 19.685), hole_mil)
        parsed.append({
            "idx": idx, "net": net, "net_u": _norm_net(net), "x": float(pv["x"]), "y": float(pv["y"]),
            "hole_mil": hole_mil, "dia_mil": dia_mil, "via_r": dia_mil * 0.5, "hole_r": hole_mil * 0.5,
            "pad_ref": pv.get("pad_ref"), "midtrace_reason": str(pv.get("midtrace_reason") or "").strip(),
        })

    for pv in parsed:
        idx, net, net_u = pv["idx"], pv["net"], pv["net_u"]
        vx, vy, via_r, hole_r = pv["x"], pv["y"], pv["via_r"], pv["hole_r"]
        dia_mil, hole_mil = pv["dia_mil"], pv["hole_mil"]
        pt, loc = Point(vx, vy), (round(vx, 2), round(vy, 2))
        alt_attached = False

        def _attach_alt(target_pad: PadPrimitive, reason: str) -> dict[str, Any]:
            nonlocal alt_attached
            alt = find_nearest_legal_fanout_via(
                doc, target_pad, via_dia_mil=dia_mil, via_hole_mil=hole_mil,
                clearance_mil=clr, solder_mask_dam_mil=dam,
            )
            entry = {
                "via_index": idx, "net": net, "reason": reason, "original_xy": loc,
                "target_pad_id": target_pad.id, "found": alt["found"], "best_xy": alt["best_xy"],
                "stub_length_mil": alt["stub_length_mil"], "direction_deg": alt["direction_deg"],
                "blocked_reasons": alt["blocked_reasons"],
            }
            if not alt_attached:
                alternatives.append(entry)
                alt_attached = True
            return entry

        # 1a. Board outline inset (>= 12 mil copper-to-edge)
        if board_poly is not None and not board_poly.is_empty:
            edge_dist = float(pt.distance(board_poly.boundary)) if board_poly.contains(pt) else -float(pt.distance(board_poly))
            if (not board_poly.contains(pt)) or edge_dist < _BOARD_EDGE_INSET_MIL + via_r - 1e-4:
                violations.append({
                    "code": RULE_VIA_OUTSIDE_BOARD_INSET, "severity": "CRITICAL", "hard_block": True,
                    "via_index": idx, "net": net, "location_mil": loc,
                    "edge_clearance_mil": round(edge_dist - via_r, 3), "required_inset_mil": _BOARD_EDGE_INSET_MIL,
                    "message": f"Proposed via #{idx} (`{net}`) at {loc} violates {_BOARD_EDGE_INSET_MIL:.1f} mil board-edge inset (gap {edge_dist - via_r:.2f} mil).",
                })

        # 1b. Keepout region check
        if ko_tree is not None and len(ko_tree.query(pt.buffer(via_r, quad_segs=10), predicate="intersects")) > 0:
            violations.append({
                "code": RULE_VIA_IN_KEEPOUT_REGION, "severity": "CRITICAL", "hard_block": True,
                "via_index": idx, "net": net, "location_mil": loc,
                "message": f"Proposed via #{idx} (`{net}`) at {loc} falls inside a PROHIBIT via keepout.",
            })

        # 1c. All-layer foreign copper clearance check
        f_tree, f_geoms = _foreign_tree(net_u)
        d_foreign = _tree_min_distance(f_tree, f_geoms, pt, via_r + clr + 2.0)
        if d_foreign < via_r + clr - 1e-4:
            violations.append({
                "code": RULE_VIA_CLEARANCE_VIOLATION, "severity": "CRITICAL", "hard_block": True,
                "via_index": idx, "net": net, "location_mil": loc,
                "actual_clearance_mil": round(d_foreign - via_r, 3), "required_clearance_mil": round(clr, 3),
                "message": f"Proposed via #{idx} (`{net}`) at {loc} has foreign copper clearance {d_foreign - via_r:.2f} mil < {clr:.1f} mil.",
            })

        # 1d. Existing same-net via drill collision check
        for ex_v in doc.vias.values():
            if net_u and _norm_net(ex_v.net_name) == net_u:
                ex_hr = max(_sf(ex_v.hole_diameter) * 0.5, 1.0)
                cdist = math.hypot(vx - ex_v.center_x, vy - ex_v.center_y)
                if cdist < hole_r + ex_hr + 8.0 - 1e-4:
                    violations.append({
                        "code": RULE_VIA_CLEARANCE_VIOLATION, "severity": "CRITICAL", "hard_block": True,
                        "via_index": idx, "net": net, "location_mil": loc,
                        "actual_clearance_mil": round(cdist - (hole_r + ex_hr), 3), "required_clearance_mil": 8.0,
                        "message": f"Proposed via #{idx} (`{net}`) at {loc} violates drill-to-drill spacing vs via {ex_v.id}.",
                    })
                    break

        # 1e. Non-thermal SMD pad via-in-pad / solder-mask dam check (HARD BLOCK!)
        same_pads = pads_by_net.get(net_u, []) if net_u else []
        min_dam_center = max(via_r + dam, hole_r + dam)
        for p in same_pads:
            if _pad_is_through_hole(p) or is_thermal_pad(p):
                continue
            d_pad = float(pt.distance(pad_geom_cache[p.id]))
            if d_pad < min_dam_center - 1e-4:
                alt_e = _attach_alt(p, RULE_VIA_IN_PAD_OR_DAM_VIOLATION)
                in_pad = d_pad < via_r - 1e-4
                violations.append({
                    "code": RULE_VIA_IN_PAD_OR_DAM_VIOLATION, "severity": "CRITICAL", "hard_block": True,
                    "via_index": idx, "net": net, "pad_id": p.id, "pad_num": p.num, "location_mil": loc,
                    "via_in_pad": in_pad, "pad_edge_gap_mil": round(d_pad - via_r, 3), "required_dam_mil": round(dam, 3),
                    "alternative_xy": alt_e["best_xy"],
                    "message": (
                        f"HARD BLOCK: Proposed via #{idx} (`{net}`) at {loc} "
                        f"{'overlaps non-thermal SMD pad' if in_pad else 'violates solder-mask dam to SMD pad'} "
                        f"`{p.id}` (gap {d_pad - via_r:.2f} mil < {dam:.1f} mil)."
                    ),
                })

        # 2. Pad-adjacent proximity / unjustified mid-trace via check
        same_smd = [p for p in same_pads if not _pad_is_through_hole(p)]
        prox_pool = same_smd or same_pads
        if not prox_pool:
            warnings.append({
                "code": "VIA_NO_SAME_NET_PAD", "severity": "WARNING", "via_index": idx, "net": net,
                "location_mil": loc, "message": f"Proposed via #{idx} (`{net}`) has no same-net pads in document.",
            })
            continue
        nearest_pad = min(prox_pool, key=lambda p: math.hypot(vx - p.center_x, vy - p.center_y))
        nearest_dist = math.hypot(vx - nearest_pad.center_x, vy - nearest_pad.center_y)
        if nearest_dist > max_pad_d + 1e-4:
            if allow_midtrace_with_reason and pv["midtrace_reason"]:
                warnings.append({
                    "code": "MIDTRACE_VIA_ACCEPTED_WITH_REASON", "severity": "INFO", "via_index": idx,
                    "net": net, "location_mil": loc, "nearest_pad_id": nearest_pad.id,
                    "nearest_pad_distance_mil": round(nearest_dist, 3), "midtrace_reason": pv["midtrace_reason"],
                    "message": f"Mid-trace via #{idx} (`{net}`) at {loc} accepted with reason: {pv['midtrace_reason']}.",
                })
            else:
                ref_pad = _resolve_pad_ref(doc, pv["pad_ref"], net_u)
                alt_target = ref_pad if (ref_pad is not None and not _pad_is_through_hole(ref_pad)) else nearest_pad
                alt_e = _attach_alt(alt_target, RULE_UNJUSTIFIED_MIDTRACE_VIA)
                violations.append({
                    "code": RULE_UNJUSTIFIED_MIDTRACE_VIA, "severity": "ERROR",
                    "hard_block": not allow_midtrace_with_reason, "via_index": idx, "net": net,
                    "nearest_pad_id": nearest_pad.id, "nearest_pad_distance_mil": round(nearest_dist, 3),
                    "max_pad_distance_mil": round(max_pad_d, 3), "location_mil": loc,
                    "alternative_xy": alt_e["best_xy"], "alternative_stub_mil": alt_e["stub_length_mil"],
                    "message": (
                        f"Unjustified mid-trace via #{idx} (`{net}`) at {loc} is {nearest_dist:.1f} mil "
                        f"(> {max_pad_d:.1f} mil) from nearest same-net pad `{nearest_pad.id}`"
                        + (f"; legal pad-adjacent alternative: {alt_e['best_xy']}." if alt_e["found"] else ".")
                    ),
                })

    # 3. Pairwise batch collision check between proposed vias themselves
    for i in range(len(parsed)):
        a = parsed[i]
        for j in range(i + 1, len(parsed)):
            b = parsed[j]
            cdist = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            same_net = bool(a["net_u"] and a["net_u"] == b["net_u"])
            req_sep = (a["hole_r"] + b["hole_r"] + 8.0) if same_net else (a["via_r"] + b["via_r"] + clr)
            if cdist < req_sep - 1e-4:
                violations.append({
                    "code": RULE_VIA_CLEARANCE_VIOLATION, "severity": "CRITICAL", "hard_block": True,
                    "via_index": b["idx"], "peer_via_index": a["idx"], "net": b["net"],
                    "location_mil": (round(b["x"], 2), round(b["y"], 2)),
                    "actual_clearance_mil": round(cdist - (a["via_r"] + b["via_r"]), 3),
                    "required_clearance_mil": round(8.0 if same_net else clr, 3),
                    "message": f"Proposed vias #{a['idx']} (`{a['net']}`) and #{b['idx']} (`{b['net']}`) collide ({cdist:.2f} < {req_sep:.2f} mil).",
                })

    passed = len(violations) == 0
    hard_blocks = sum(1 for v in violations if v.get("hard_block"))
    return {
        "passed": passed, "violations": violations, "warnings": warnings, "alternatives": alternatives,
        "summary": (
            f"[{'PASS' if passed else 'FAIL'}] Validated {len(parsed)} proposed via(s): "
            f"{len(violations)} violation(s) ({hard_blocks} hard block), {len(warnings)} warning(s), {len(alternatives)} pad-adjacent alternative(s)."
        ),
    }
