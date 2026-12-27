"""Tight MCU Macro-Cell Placement, Aligned Fanout Vias, 45° River-Routing, Post-Route Glossing & Pixel Inspector.

Provides five deterministic, DRC-verified PCB physical design & visual verification primitives:
  1. `place_mcu_tight_passive_macrocell`: Edge-aligned, ordered passive rows & crystal Pi-load macrocell around an MCU.
  2. `place_aligned_fanout_vias`: Collinear rail-snapped NORMAL fanout vias with strict all-layer clearances.
  3. `route_bus_river_bundle`: Planar non-crossing bus river-router with exact 45° half-angle miter bisectors
     (`1/cos(22.5°) = 1.08239`) and staggered comb tapers maintaining uniform `pitch = W + S` everywhere.
  4. `gloss_pcb_routes`: Post-route track straightening, collinear merge, staircase/detour collapse, and 90° chamfering.
  5. `inspect_rendered_png_pixels`: Fast NumPy/Pillow pixel-domain visual defect inspector (+ optional gated cloud VLM).
"""

from __future__ import annotations

import base64
import heapq
import json
import math
import os
import re
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from shapely import contains_xy
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union
from shapely.strtree import STRtree

from ..eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    build_layer_copper_geometry,
    component_body_box,
    fill_to_geometry,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    via_to_geometry,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    _HS_NET_RE,
    _collect_keepouts_for_layer,
    _component_footprint_geom,
    _component_pads,
    commit_route_to_doc_and_patcher,
)


_SQRT2 = math.sqrt(2.0)


def _snap_grid(val: float, grid_mil: float) -> float:
    if grid_mil <= 1e-6:
        return round(val, 2)
    return round(round(val / grid_mil) * grid_mil, 2)


def _parse_locked_zones(locked_zones: list[dict[str, Any]] | None) -> list[Polygon]:
    polys: list[Polygon] = []
    for z in locked_zones or []:
        if isinstance(z, Polygon):
            if not z.is_empty:
                polys.append(z)
            continue
        if not isinstance(z, dict):
            continue
        if isinstance(z.get("polygon"), Polygon) and not z["polygon"].is_empty:
            polys.append(z["polygon"])
        elif isinstance(z.get("bbox"), (list, tuple)) and len(z["bbox"]) >= 4:
            x0, y0, x1, y1 = (float(z["bbox"][i]) for i in range(4))
            polys.append(shapely_box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
        elif all(k in z for k in ("x0", "y0", "x1", "y1")):
            x0, y0, x1, y1 = float(z["x0"]), float(z["y0"]), float(z["x1"]), float(z["y1"])
            polys.append(shapely_box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
        elif all(k in z for k in ("left", "bottom", "right", "top")):
            x0, y0, x1, y1 = float(z["left"]), float(z["bottom"]), float(z["right"]), float(z["top"])
            polys.append(shapely_box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
    return polys


def _full_comp_geom_at(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    cx: float,
    cy: float,
    target_angle: float,
    margin_mil: float = 6.0,
) -> Any:
    """Return full union of Layer-48 physical body + copper pads at `(cx, cy, target_angle)`."""
    from shapely.affinity import rotate as shapely_rotate, translate as shapely_translate

    pad_env = _component_footprint_geom(doc, comp, at_xy=(cx, cy), at_angle=target_angle, margin_mil=margin_mil)
    body_now = shapely_box(*component_body_box(doc, comp))
    d_ang = float(target_angle) - float(comp.angle)
    if abs(d_ang) > 1e-4:
        body_rot = shapely_rotate(body_now, d_ang, origin=(comp.x, comp.y), use_radians=False)
    else:
        body_rot = body_now
    body_moved = shapely_translate(body_rot, xoff=cx - comp.x, yoff=cy - comp.y).buffer(margin_mil)
    return unary_union([pad_env, body_moved])


def _comp_pad_extents_at_angle(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    target_angle: float,
) -> tuple[float, float]:
    """Return `(half_w, half_h)` of `comp` body + pads if rotated to `target_angle`."""
    env = _full_comp_geom_at(doc, comp, comp.x, comp.y, target_angle, margin_mil=4.0)
    b = env.bounds
    return (max(14.0, 0.5 * (b[2] - b[0])), max(14.0, 0.5 * (b[3] - b[1])))


def _preferred_edge_angle(doc: PcbDocument, comp: ComponentPrimitive, edge: str) -> float:
    """Choose 0° or 90° so a 2-pin passive stands cleanly perpendicular to the MCU edge facing its pins."""
    pads = _component_pads(doc, comp)
    if len(pads) == 2:
        # Compute native local pad delta at angle=0
        rad0 = math.radians(-comp.angle)
        ca, sa = math.cos(rad0), math.sin(rad0)
        dx0 = (pads[1].center_x - pads[0].center_x) * ca - (pads[1].center_y - pads[0].center_y) * sa
        dy0 = (pads[1].center_x - pads[0].center_x) * sa + (pads[1].center_y - pads[0].center_y) * ca
        native_horiz = abs(dx0) >= abs(dy0)
        if edge in ("TOP", "BOTTOM"):
            # Want pads vertical (one facing MCU edge, one outward)
            return 90.0 if native_horiz else 0.0
        # LEFT / RIGHT: want pads horizontal (one facing MCU edge, one outward)
        return 0.0 if native_horiz else 90.0
    return 0.0 if edge in ("TOP", "BOTTOM") else 90.0


def _relax_1d_monotonic(
    targets: list[float],
    min_gaps: list[float],
    lo_bound: float,
    hi_bound: float,
) -> list[float]:
    """1D monotonic non-overlapping coordinate relaxation keeping items near `targets` with `pos[i+1] - pos[i] >= min_gaps[i]`."""
    n = len(targets)
    if n == 0:
        return []
    pos = [max(lo_bound, min(hi_bound, float(t))) for t in targets]
    # Forward pass
    for i in range(1, n):
        req = pos[i - 1] + min_gaps[i - 1]
        if pos[i] < req:
            pos[i] = req
    # Pull back if exceeding hi_bound
    if pos[-1] > hi_bound:
        pos[-1] = hi_bound
        for i in range(n - 2, -1, -1):
            lim = pos[i + 1] - min_gaps[i]
            if pos[i] > lim:
                pos[i] = lim
    # Final clamp if span exceeds [lo_bound, hi_bound]
    if pos[0] < lo_bound:
        pos[0] = lo_bound
        for i in range(1, n):
            req = pos[i - 1] + min_gaps[i - 1]
            if pos[i] < req:
                pos[i] = req
    return [round(p, 2) for p in pos]


# ---------------------------------------------------------------------------
# 1. Tight Edge-Aligned MCU Passive Macro-Cell Placer
# ---------------------------------------------------------------------------

def place_mcu_tight_passive_macrocell(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    mcu_comp: ComponentPrimitive,
    passive_groups: list[dict[str, Any]],
    *,
    standoff_mil: float = 62.0,
    row_pitch_mil: float = 72.0,
) -> dict[str, Any]:
    """Place MCU support passives & crystal in ordered, edge-aligned, non-overlapping macro-cell rows.

    Each entry in `passive_groups` is:
      `{"comp": ComponentPrimitive | str, "role": "xtal"|"xtal_cap"|"vcap"|"mcu_cap"|"rst"|"boot", "anchor_mcu_pins": list[str]}`
    """
    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-28.0) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty:
        safe_board = bpoly

    mcu_bbox = component_body_box(doc, mcu_comp)
    bx0, by0, bx1, by1 = mcu_bbox
    mcu_pads = _component_pads(doc, mcu_comp)
    mcu_pad_by_num = {str(p.num).strip().upper(): p for p in mcu_pads}
    mcu_pads_by_net: dict[str, list[PadPrimitive]] = {}
    for p in mcu_pads:
        if p.net_name:
            mcu_pads_by_net.setdefault(p.net_name.strip().upper(), []).append(p)

    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values()}
    keepouts_by_layer: dict[int, Any] = {
        1: _collect_keepouts_for_layer(doc, 1),
        2: _collect_keepouts_for_layer(doc, 2),
    }

    # Resolve items and identify which passive IDs we are actively placing
    resolved_items: list[dict[str, Any]] = []
    moving_ids: set[str] = set()
    for raw in passive_groups or []:
        c_obj = raw.get("comp")
        if isinstance(c_obj, str):
            c_obj = comp_by_des.get(c_obj.strip().upper())
        if not isinstance(c_obj, ComponentPrimitive):
            continue
        role = str(raw.get("role") or "mcu_cap").strip().lower()
        pins_in = [str(pn).strip().upper() for pn in (raw.get("anchor_mcu_pins") or []) if str(pn).strip()]
        anchor_pads = [mcu_pad_by_num[pn] for pn in pins_in if pn in mcu_pad_by_num]
        if not anchor_pads:
            # Infer anchor MCU pins from shared non-GND nets
            cpads = _component_pads(doc, c_obj)
            for cp in cpads:
                nu = (cp.net_name or "").strip().upper()
                if nu and not is_ground_net_name(nu) and nu in mcu_pads_by_net:
                    anchor_pads.extend(mcu_pads_by_net[nu])
        if anchor_pads:
            ax = sum(p.center_x for p in anchor_pads) / len(anchor_pads)
            ay = sum(p.center_y for p in anchor_pads) / len(anchor_pads)
        else:
            ax, ay = mcu_comp.x, by0

        # Nearest physical edge of MCU body box
        dists = {
            "LEFT": abs(ax - bx0),
            "RIGHT": abs(bx1 - ax),
            "BOTTOM": abs(ay - by0),
            "TOP": abs(by1 - ay),
        }
        edge = min(dists, key=lambda k: dists[k])
        moving_ids.add(c_obj.id)
        resolved_items.append(
            {
                "comp": c_obj,
                "role": role,
                "anchor_pins": pins_in,
                "anchor_pads": anchor_pads,
                "anchor_xy": (ax, ay),
                "edge": edge,
            }
        )

    # Static foreign obstacles (MCU body + all locked/non-moving components + vias)
    static_obs_by_layer: dict[int, list[Any]] = {1: [], 2: []}
    mcu_poly = shapely_box(*mcu_bbox).buffer(8.0)
    static_obs_by_layer[mcu_comp.layer_id].append(mcu_poly)
    for oc in doc.components.values():
        if oc.id == mcu_comp.id or oc.id in moving_ids:
            continue
        oc_body = shapely_box(*component_body_box(doc, oc)).buffer(8.0)
        oc_fp = _component_footprint_geom(doc, oc, margin_mil=8.0)
        oc_geom = unary_union([oc_body, oc_fp])
        has_th = any(p.layer_id == 12 for p in _component_pads(doc, oc))
        if has_th:
            static_obs_by_layer[1].append(oc_geom)
            static_obs_by_layer[2].append(oc_geom)
        elif oc.layer_id in static_obs_by_layer:
            static_obs_by_layer[oc.layer_id].append(oc_geom)
    for v in doc.vias.values():
        vg = via_to_geometry(v).buffer(6.0)
        static_obs_by_layer[1].append(vg)
        static_obs_by_layer[2].append(vg)

    placed_obs_by_layer: dict[int, list[Any]] = {1: [], 2: []}

    def _slot_is_clear(comp: ComponentPrimitive, cx: float, cy: float, ang: float) -> bool:
        cand = _full_comp_geom_at(doc, comp, cx, cy, ang, margin_mil=7.5)
        if safe_board is not None and not safe_board.contains(cand):
            return False
        ko = keepouts_by_layer.get(comp.layer_id, Polygon())
        if not ko.is_empty and cand.intersects(ko):
            return False
        for og in static_obs_by_layer.get(comp.layer_id, []):
            if cand.intersects(og):
                return False
        for pg in placed_obs_by_layer.get(comp.layer_id, []):
            if cand.intersects(pg):
                return False
        return True

    def _commit_slot(comp: ComponentPrimitive, cx: float, cy: float, ang: float, edge: str, role: str, used_fb: bool) -> dict[str, Any]:
        cx_r, cy_r = _snap_grid(cx, 5.0), _snap_grid(cy, 5.0)
        patcher.move_component(comp, cx_r, cy_r, new_angle=ang)
        fp_g = _full_comp_geom_at(doc, comp, cx_r, cy_r, ang, margin_mil=7.5)
        placed_obs_by_layer.setdefault(comp.layer_id, []).append(fp_g)
        return {
            "designator": comp.designator or comp.id,
            "role": role,
            "edge": edge,
            "x": cx_r,
            "y": cy_r,
            "angle": round(ang % 360.0, 1),
            "fallback": used_fb,
        }

    def _concentric_fallback(
        comp: ComponentPrimitive,
        target_xy: tuple[float, float],
        ang: float,
        *,
        step_mil: float = 15.0,
        max_dist: int = 1350,
    ) -> tuple[float, float, float] | None:
        tx, ty = target_xy
        cand_angs = (ang, (ang + 90.0) % 360.0)
        step = max(5, int(round(step_mil)))
        for dist in range(step, max_dist, step):
            for deg in range(0, 360, 15):
                cx = _snap_grid(tx + dist * math.cos(math.radians(deg)), 5.0)
                cy = _snap_grid(ty + dist * math.sin(math.radians(deg)), 5.0)
                for a_try in cand_angs:
                    if _slot_is_clear(comp, cx, cy, a_try):
                        return (cx, cy, a_try)
        return None

    placed_records: list[dict[str, Any]] = []
    by_edge: dict[str, list[str]] = {"TOP": [], "BOTTOM": [], "LEFT": [], "RIGHT": []}
    fallback_count = 0
    handled_ids: set[str] = set()

    def _edge_xy(ed: str, tan_v: float, depth_off: float) -> tuple[float, float]:
        if ed == "TOP":
            return (tan_v, by1 + depth_off)
        if ed == "BOTTOM":
            return (tan_v, by0 - depth_off)
        if ed == "LEFT":
            return (bx0 - depth_off, tan_v)
        return (bx1 + depth_off, tan_v)

    # Step 1 (Tier 1 Highest Priority): Place Crystal (`xtal` / `mcu_crystal`) FIRST closest to OSC_IN/OSC_OUT
    # (target <= 160 mil), flanked symmetrically by `xtal_cap` (<= 110 mil from crystal)!
    xtal_items = [it for it in resolved_items if it["role"] in ("xtal", "mcu_crystal")]
    xcap_items = [it for it in resolved_items if it["role"] in ("xtal_cap", "mcu_crystal_cap")]

    for xit in xtal_items:
        xcomp: ComponentPrimitive = xit["comp"]
        edge = xit["edge"]
        ax, ay = xit["anchor_xy"]
        x_standoff = max(standoff_mil, 62.0)
        # Pick rotation among (0, 90, 180, 270) minimizing distance from crystal signal pads to anchor MCU pads
        best_ang = _preferred_edge_angle(doc, xcomp, edge)
        hw0, hh0 = _comp_pad_extents_at_angle(doc, xcomp, best_ang)

        tan_x = ax if edge in ("TOP", "BOTTOM") else ay
        depth_x = x_standoff + (hh0 if edge in ("TOP", "BOTTOM") else hw0)
        px, py = _edge_xy(edge, tan_x, depth_x)

        if len(xit["anchor_pads"]) >= 2:
            best_cost = 1e18
            for c_ang in (0.0, 90.0, 180.0, 270.0):
                hw_c, hh_c = _comp_pad_extents_at_angle(doc, xcomp, c_ang)
                d_c = x_standoff + (hh_c if edge in ("TOP", "BOTTOM") else hw_c)
                cx_t, cy_t = _edge_xy(edge, tan_x, d_c)
                patcher.move_component(xcomp, cx_t, cy_t, new_angle=c_ang)
                xpads = [p for p in _component_pads(doc, xcomp) if p.net_name and not is_ground_net_name(p.net_name)]
                if xpads:
                    cost = 0.0
                    for xp in xpads:
                        match_mp = next((mp for mp in xit["anchor_pads"] if mp.net_name.upper() == xp.net_name.upper()), xit["anchor_pads"][0])
                        cost += math.hypot(xp.center_x - match_mp.center_x, xp.center_y - match_mp.center_y)
                    if cost < best_cost:
                        best_cost = cost
                        best_ang = c_ang
                        px, py = cx_t, cy_t

        used_fb = False
        if not _slot_is_clear(xcomp, px, py, best_ang):
            # Search outward directly around MCU OSC_IN/OSC_OUT anchor pad coordinates `(ax, ay)` with 15 mil step!
            fb = _concentric_fallback(xcomp, (ax, ay), best_ang, step_mil=15.0)
            if fb is not None:
                px, py, best_ang = fb
                used_fb = True
                fallback_count += 1
        rec_x = _commit_slot(xcomp, px, py, best_ang, edge, xit["role"], used_fb)
        placed_records.append(rec_x)
        by_edge[edge].append(rec_x["designator"])
        handled_ids.add(xcomp.id)

        # Place matching crystal load caps C_L1 & C_L2 hugging X1 symmetrically (target <= 110 mil from X1)!
        xb = component_body_box(doc, xcomp)
        xhw, xhh = 0.5 * (xb[2] - xb[0]), 0.5 * (xb[3] - xb[1])
        x_nets = {p.net_name.strip().upper() for p in _component_pads(doc, xcomp) if p.net_name and not is_ground_net_name(p.net_name)}
        flank_caps = [
            ci
            for ci in xcap_items
            if ci["comp"].id not in handled_ids
            and (
                not x_nets
                or any(p.net_name.strip().upper() in x_nets for p in _component_pads(doc, ci["comp"]))
            )
        ][:2]
        for fi, cit in enumerate(flank_caps):
            ccomp: ComponentPrimitive = cit["comp"]
            c_ang = _preferred_edge_angle(doc, ccomp, edge)
            chw, chh = _comp_pad_extents_at_angle(doc, ccomp, c_ang)
            side_sign = -1.0 if fi == 0 else 1.0
            if edge in ("TOP", "BOTTOM"):
                span_off = xhw + chw + 18.0
                c_tx, c_ty = rec_x["x"] + side_sign * span_off, rec_x["y"]
            else:
                span_off = xhh + chh + 18.0
                c_tx, c_ty = rec_x["x"], rec_x["y"] + side_sign * span_off
            c_fb = False
            if not _slot_is_clear(ccomp, c_tx, c_ty, c_ang):
                # Try compact rear/side slots directly adjacent to crystal (<= 110 mil) before concentric search
                alt_step = (xhh + chh + 18.0) if edge in ("TOP", "BOTTOM") else (xhw + chw + 18.0)
                alt_sign = 1.0 if edge in ("TOP", "RIGHT") else -1.0
                rear_cands = (
                    [(rec_x["x"] + side_sign * (xhw + 10.0), rec_x["y"] + alt_sign * alt_step),
                     (rec_x["x"] + side_sign * (xhw + chw + 28.0), rec_x["y"])]
                    if edge in ("TOP", "BOTTOM")
                    else [(rec_x["x"] + alt_sign * alt_step, rec_x["y"] + side_sign * (xhh + 10.0)),
                          (rec_x["x"], rec_x["y"] + side_sign * (xhh + chh + 28.0))]
                )
                placed_rear = False
                for ax2, ay2 in rear_cands:
                    if _slot_is_clear(ccomp, ax2, ay2, c_ang):
                        c_tx, c_ty = ax2, ay2
                        placed_rear = True
                        break
                if not placed_rear:
                    fb = _concentric_fallback(ccomp, (rec_x["x"], rec_x["y"]), c_ang, step_mil=15.0)
                    if fb is not None:
                        c_tx, c_ty, c_ang = fb
                        c_fb = True
                        fallback_count += 1
            rec_c = _commit_slot(ccomp, c_tx, c_ty, c_ang, edge, cit["role"], c_fb)
            placed_records.append(rec_c)
            by_edge[edge].append(rec_c["designator"])
            handled_ids.add(ccomp.id)

    # Step 1B (Tier 2 Golden Priority): Place `vcap` / `mcu_special` / `mcu_special_passive` BEFORE ordinary `mcu_cap`!
    # Guarantees VCAP capacitors claim the tightest golden first-row slots (target <= 160 mil) directly facing their MCU pins.
    special_items = [
        it
        for it in resolved_items
        if it["comp"].id not in handled_ids and it["role"] in ("vcap", "mcu_special", "mcu_special_passive")
    ]
    special_items.sort(key=lambda it: (it["edge"], it["anchor_xy"][0], it["anchor_xy"][1], it["comp"].designator or it["comp"].id))
    for vit in special_items:
        vcomp: ComponentPrimitive = vit["comp"]
        edge = vit["edge"]
        ax, ay = vit["anchor_xy"]
        is_horiz_rail = edge in ("TOP", "BOTTOM")
        v_ang = _preferred_edge_angle(doc, vcomp, edge)
        vhw, vhh = _comp_pad_extents_at_angle(doc, vcomp, v_ang)
        v_standoff = max(standoff_mil, 62.0)
        tan_v = ax if is_horiz_rail else ay
        depth_v = v_standoff + (vhh if is_horiz_rail else vhw)
        rail_step_sign = 1.0 if edge in ("TOP", "RIGHT") else -1.0

        placed_v = False
        vx, vy, vf_ang, v_fb = 0.0, 0.0, v_ang, False
        for d_off in (0.0, 30.0, 55.0):
            base_x, base_y = _edge_xy(edge, tan_v, depth_v + d_off)
            for dt in (0.0, 20.0, -20.0, 40.0, -40.0, 60.0, -60.0):
                cx, cy = (base_x + dt, base_y) if is_horiz_rail else (base_x, base_y + dt)
                if _slot_is_clear(vcomp, cx, cy, v_ang):
                    vx, vy, vf_ang = cx, cy, v_ang
                    placed_v = True
                    break
            if placed_v:
                break
        if not placed_v:
            fb = _concentric_fallback(vcomp, (ax, ay), v_ang, step_mil=15.0)
            if fb is not None:
                vx, vy, vf_ang = fb
                v_fb = True
                fallback_count += 1
            else:
                vx, vy = _edge_xy(edge, tan_v, depth_v)
                v_fb = True
                fallback_count += 1
        rec_v = _commit_slot(vcomp, vx, vy, vf_ang, edge, vit["role"], v_fb)
        placed_records.append(rec_v)
        by_edge[edge].append(rec_v["designator"])
        handled_ids.add(vcomp.id)

    # Step 2 (Tier 3): Place all remaining passives (`mcu_cap`, `rst`, `boot`) in ordered, monotonic edge-aligned rows per MCU edge
    role_prio = {"vcap": 0, "mcu_special": 0, "mcu_special_passive": 0, "mcu_cap": 1, "rst": 2, "boot": 3}
    for edge in ("TOP", "BOTTOM", "LEFT", "RIGHT"):
        edge_items = [it for it in resolved_items if it["comp"].id not in handled_ids and it["edge"] == edge]
        if not edge_items:
            continue
        is_horiz_rail = edge in ("TOP", "BOTTOM")
        # Sort monotonically along the edge tangent (anchor X on TOP/BOTTOM, anchor Y on LEFT/RIGHT)
        edge_items.sort(
            key=lambda it: (
                it["anchor_xy"][0] if is_horiz_rail else it["anchor_xy"][1],
                role_prio.get(it["role"], 5),
                it["comp"].designator or it["comp"].id,
            )
        )

        # Compute uniform angle & max half-depth along this edge rail.
        # On fine-pitch MCU edges (<= 25 mil pin pitch, e.g. 0.5mm LQFP-64), reserve >= 115 mil standoff
        # so 22-mil fanout vias escape cleanly before hitting the decoupling/VCAP passive row!
        edge_mcu_pads = [
            mp for mp in mcu_pads
            if (edge == "TOP" and abs(mp.center_y - by1) < 40.0)
            or (edge == "BOTTOM" and abs(mp.center_y - by0) < 40.0)
            or (edge == "LEFT" and abs(mp.center_x - bx0) < 40.0)
            or (edge == "RIGHT" and abs(mp.center_x - bx1) < 40.0)
        ]
        eff_standoff = standoff_mil
        if len(edge_mcu_pads) >= 4:
            e_coords = sorted(mp.center_x if is_horiz_rail else mp.center_y for mp in edge_mcu_pads)
            adj_diffs = [e_coords[i + 1] - e_coords[i] for i in range(len(e_coords) - 1) if (e_coords[i + 1] - e_coords[i]) > 4.0]
            if adj_diffs and min(adj_diffs) < 25.5:
                eff_standoff = max(standoff_mil, 115.0)

        angles = [_preferred_edge_angle(doc, it["comp"], edge) for it in edge_items]
        extents = [_comp_pad_extents_at_angle(doc, it["comp"], ang) for it, ang in zip(edge_items, angles)]
        max_depth = max((e[1] if is_horiz_rail else e[0]) for e in extents)
        base_rail = (
            (by1 + eff_standoff + max_depth)
            if edge == "TOP"
            else (by0 - eff_standoff - max_depth)
            if edge == "BOTTOM"
            else (bx0 - eff_standoff - max_depth)
            if edge == "LEFT"
            else (bx1 + eff_standoff + max_depth)
        )
        base_rail = _snap_grid(base_rail, 5.0)
        rail_step_sign = 1.0 if edge in ("TOP", "RIGHT") else -1.0

        targets = [it["anchor_xy"][0] if is_horiz_rail else it["anchor_xy"][1] for it in edge_items]
        min_gaps = [
            max(
                row_pitch_mil,
                (extents[i][0] + extents[i + 1][0] + 16.0) if is_horiz_rail else (extents[i][1] + extents[i + 1][1] + 16.0),
            )
            for i in range(len(edge_items) - 1)
        ]
        if safe_board is not None:
            sb = safe_board.bounds
            lo_b = (sb[0] + 25.0) if is_horiz_rail else (sb[1] + 25.0)
            hi_b = (sb[2] - 25.0) if is_horiz_rail else (sb[3] - 25.0)
        else:
            lo_b, hi_b = (bx0 - 400.0, bx1 + 400.0) if is_horiz_rail else (by0 - 400.0, by1 + 400.0)

        relaxed_tan = _relax_1d_monotonic(targets, min_gaps, lo_b, hi_b)

        for it, ang, tan_v in zip(edge_items, angles, relaxed_tan):
            comp: ComponentPrimitive = it["comp"]
            placed_here = False
            final_x, final_y, final_ang = 0.0, 0.0, ang
            used_fb = False

            # Try primary rail, then 2nd & 3rd parallel aligned rails, then slight tangent shifts on same rail
            for row_idx in range(3):
                r_coord = _snap_grid(base_rail + rail_step_sign * row_idx * row_pitch_mil, 5.0)
                for dt in (0.0, row_pitch_mil * 0.5, -row_pitch_mil * 0.5, row_pitch_mil, -row_pitch_mil):
                    cx, cy = (tan_v + dt, r_coord) if is_horiz_rail else (r_coord, tan_v + dt)
                    if _slot_is_clear(comp, cx, cy, ang):
                        final_x, final_y, final_ang = cx, cy, ang
                        placed_here = True
                        break
                if placed_here:
                    break

            if not placed_here:
                pref_xy = (tan_v, base_rail) if is_horiz_rail else (base_rail, tan_v)
                fb = _concentric_fallback(comp, pref_xy, ang)
                if fb is not None:
                    final_x, final_y, final_ang = fb
                    used_fb = True
                    fallback_count += 1
                else:
                    final_x, final_y, final_ang = pref_xy[0], pref_xy[1], ang
                    used_fb = True
                    fallback_count += 1

            rec_p = _commit_slot(comp, final_x, final_y, final_ang, edge, it["role"], used_fb)
            placed_records.append(rec_p)
            by_edge[edge].append(rec_p["designator"])
            handled_ids.add(comp.id)

    return {
        "mcu_designator": mcu_comp.designator or mcu_comp.id,
        "placed_count": len(placed_records),
        "placed": placed_records,
        "by_edge": by_edge,
        "fallback_count": fallback_count,
    }


# ---------------------------------------------------------------------------
# 2. Collinear Rail-Aligned Fanout Vias
# ---------------------------------------------------------------------------

def _octilinear_two_seg(a: tuple[float, float], b: tuple[float, float], orth_first: bool = True) -> list[tuple[float, float]]:
    """Connect `a -> b` via 1 straight segment or 2 clean 45°+orthogonal segments."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    adx, ady = abs(dx), abs(dy)
    if adx < 0.25 or ady < 0.25 or abs(adx - ady) < 0.25:
        return [(round(ax, 3), round(ay, 3)), (round(bx, 3), round(by, 3))]
    d_diag = min(adx, ady)
    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    if orth_first:
        mx = bx - sx * d_diag
        my = by - sy * d_diag
    else:
        mx = ax + sx * d_diag
        my = ay + sy * d_diag
    return [
        (round(ax, 3), round(ay, 3)),
        (round(mx, 3), round(my, 3)),
        (round(bx, 3), round(by, 3)),
    ]


def place_aligned_fanout_vias(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    pads: list[PadPrimitive],
    net_name: str,
    *,
    mcu_bbox: tuple[float, float, float, float] | None = None,
    standoff_mil: float = 44.0,
    grid_mil: float = 20.0,
    trace_width_mil: float = 10.0,
    hole_mil: float = 12.0,
    dia_mil: float = 22.0,
) -> list[dict[str, Any]]:
    """Place short orthogonal/45° copper stubs + NORMAL vias aligned along collinear component rails.

    Enforces strict all-layer obstacle clearances:
      - `>= 17 mil` center-to-foreign-copper (`>= max(17.0, dia_mil/2 + 6.0)`) on all copper layers
      - `>= 20 mil` center-to-any-pad (`>= max(20.0, dia_mil/2 + 9.0)`)
      - `>= 35 mil` center-to-any-via (`>= max(35.0, dia_mil + 13.0)`)
    """
    if not pads:
        return []

    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-20.0) if (bpoly is not None and not bpoly.is_empty) else None
    copper_layers = sorted(set(doc.copper_layer_ids()) | {1, 2})
    net_u = (net_name or "").strip().upper()

    foreign_clr_center = max(17.0, dia_mil / 2.0 + 6.0)
    pad_clr_center = max(20.0, dia_mil / 2.0 + 9.0)
    via_clr_center = max(35.0, dia_mil + 13.0)
    stub_clr_edge = 6.5

    # Prebuild all-pad geometry list and PROHIBIT via keepouts
    all_pad_geoms = [pad_to_geometry(p) for p in doc.pads.values()]
    all_pad_tree = STRtree(all_pad_geoms) if all_pad_geoms else None
    via_keepouts: list[Any] = []
    for rg in doc.regions.values():
        if rg.prohibits_vias or rg.prohibits_tracks:
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                via_keepouts.append(g)
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            g = parse_complex_polygon(fl.path)
            if g is not None and not g.is_empty:
                via_keepouts.append(g.buffer(12.0))
    via_ko_union = unary_union(via_keepouts) if via_keepouts else Polygon()

    # Prebuild per-layer foreign copper obstacle trees (excluding `net_name`)
    foreign_by_layer: dict[int, Any] = {
        lid: _build_foreign_obstacles(doc, {net_name}, lid) for lid in copper_layers
    }

    # Helper to infer outward fanout edge for each pad
    comp_boxes = {cid: component_body_box(doc, c) for cid, c in doc.components.items()}

    def _pad_outward_side(pad: PadPrimitive) -> tuple[str, float]:
        if mcu_bbox is not None:
            mx0, my0, mx1, my1 = mcu_bbox
            if mx0 - 30.0 <= pad.center_x <= mx1 + 30.0 and my0 - 30.0 <= pad.center_y <= my1 + 30.0:
                dists = {
                    "LEFT": (abs(pad.center_x - mx0), mx0),
                    "RIGHT": (abs(mx1 - pad.center_x), mx1),
                    "BOTTOM": (abs(pad.center_y - my0), my0),
                    "TOP": (abs(my1 - pad.center_y), my1),
                }
                side = min(dists, key=lambda k: dists[k][0])
                return side, dists[side][1]
        for cid, bb in comp_boxes.items():
            if pad_belongs_to_comp_id(pad.id, cid):
                dists = {
                    "LEFT": (abs(pad.center_x - bb[0]), bb[0]),
                    "RIGHT": (abs(bb[2] - pad.center_x), bb[2]),
                    "BOTTOM": (abs(pad.center_y - bb[1]), bb[1]),
                    "TOP": (abs(bb[3] - pad.center_y), bb[3]),
                }
                side = min(dists, key=lambda k: dists[k][0])
                return side, dists[side][1]
        return ("BOTTOM", pad.center_y)

    # Group SMD pads by `(layer, side, rounded_edge_coord)` to establish common collinear rails
    pad_meta: list[tuple[PadPrimitive, int, str, float]] = []
    for p in pads:
        if p.layer_id == 12:
            continue
        plid = 1 if p.layer_id not in (1, 2) else p.layer_id
        side, edge_c = _pad_outward_side(p)
        pad_meta.append((p, plid, side, edge_c))

    # Compute common rail coordinate per `(side, bucket)` so vias along the same component row align collinearly!
    rail_buckets: dict[tuple[str, int], list[float]] = {}
    for _, _, side, edge_c in pad_meta:
        bkey = (side, int(round(edge_c / 35.0)))
        rail_buckets.setdefault(bkey, []).append(edge_c)
    rail_coord_by_bucket: dict[tuple[str, int], float] = {}
    for bkey, vals in rail_buckets.items():
        side = bkey[0]
        ref_edge = max(vals) if side in ("RIGHT", "TOP") else min(vals)
        sign = 1.0 if side in ("RIGHT", "TOP") else -1.0
        rail_coord_by_bucket[bkey] = _snap_grid(ref_edge + sign * standoff_mil, grid_mil)

    results: list[dict[str, Any]] = []

    def _via_and_stub_valid(
        vx: float,
        vy: float,
        pad: PadPrimitive,
        plid: int,
    ) -> list[tuple[float, float]] | None:
        vpt = Point(vx, vy)
        if safe_board is not None and not safe_board.contains(vpt):
            return None
        if not via_ko_union.is_empty and vpt.buffer(dia_mil / 2.0 + 4.0).intersects(via_ko_union):
            return None
        # Via-to-via >= 35 mil
        for ev in doc.vias.values():
            if math.hypot(vx - ev.center_x, vy - ev.center_y) < via_clr_center - 1e-3:
                return None
        # Via-to-any-pad >= 20 mil
        if all_pad_tree is not None:
            probe_pad = vpt.buffer(pad_clr_center - 0.1)
            for idx in all_pad_tree.query(probe_pad):
                if all_pad_geoms[int(idx)].intersects(probe_pad):
                    return None
        # All-layer foreign copper >= 17 mil
        probe_cu = vpt.buffer(foreign_clr_center - 0.1)
        for f_obs in foreign_by_layer.values():
            if f_obs is not None and not f_obs.is_empty and probe_cu.intersects(f_obs):
                return None
        # Stub geometry clearance on pad's layer (try orth_first then 45_first)
        f_pad_layer = foreign_by_layer.get(plid, Polygon())
        stub_buf = trace_width_mil / 2.0 + stub_clr_edge
        for orth_first in (True, False):
            pts = _octilinear_two_seg((pad.center_x, pad.center_y), (vx, vy), orth_first=orth_first)
            ls = LineString(pts)
            if f_pad_layer is None or f_pad_layer.is_empty or not ls.buffer(stub_buf).intersects(f_pad_layer):
                return pts
        return None

    for pad, plid, side, edge_c in pad_meta:
        bkey = (side, int(round(edge_c / 35.0)))
        rail_c = rail_coord_by_bucket[bkey]
        sign = 1.0 if side in ("RIGHT", "TOP") else -1.0
        is_x_rail = side in ("LEFT", "RIGHT")
        base_tan = _snap_grid(pad.center_y if is_x_rail else pad.center_x, grid_mil)

        chosen: tuple[float, float, float, list[tuple[float, float]]] | None = None
        # Priority 1: stay strictly on the collinear alignment rail `rail_c`
        # Priority 2: step out to parallel aligned outer rails `rail_c + sign * k * grid_mil`
        for step_r in (0, 1, 2, -1):
            rc = _snap_grid(rail_c + sign * step_r * grid_mil, grid_mil)
            for dt_mult in (0, 1, -1, 2, -2):
                tc = _snap_grid(base_tan + dt_mult * grid_mil, grid_mil)
                vx, vy = (rc, tc) if is_x_rail else (tc, rc)
                if math.hypot(vx - pad.center_x, vy - pad.center_y) < 18.0:
                    continue
                stub_pts = _via_and_stub_valid(vx, vy, pad, plid)
                if stub_pts is not None:
                    chosen = (vx, vy, rc, stub_pts)
                    break
            if chosen is not None:
                break

        if chosen is None:
            continue

        vx, vy, rc, stub_pts = chosen
        segs = []
        for k in range(len(stub_pts) - 1):
            ax, ay = stub_pts[k]
            bx, by = stub_pts[k + 1]
            if math.hypot(bx - ax, by - ay) > 0.25:
                segs.append(
                    {
                        "net": net_name,
                        "layer": plid,
                        "start_x": ax,
                        "start_y": ay,
                        "end_x": bx,
                        "end_y": by,
                        "width_mil": trace_width_mil,
                    }
                )
        via_spec = {
            "net": net_name,
            "x": vx,
            "y": vy,
            "hole_mil": hole_mil,
            "diameter_mil": dia_mil,
            "suture": False,
        }
        lids, vids = commit_route_to_doc_and_patcher(doc, patcher, {"segments": segs, "vias": [via_spec]})
        results.append(
            {
                "pad_id": pad.id,
                "pad_num": pad.num,
                "net": net_name,
                "layer": plid,
                "x": vx,
                "y": vy,
                "rail_axis": "x" if is_x_rail else "y",
                "rail_coord": rc,
                "via_id": vids[0] if vids else "",
                "line_ids": lids,
            }
        )

    return results


# ---------------------------------------------------------------------------
# 3. True 45° Bus River-Router (Half-Angle Miter Bisectors + Staggered Comb Tapers)
# ---------------------------------------------------------------------------

def _simplify_collinear_pts(pts: list[tuple[float, float]], tol: float = 0.25) -> list[tuple[float, float]]:
    if len(pts) <= 2:
        return list(pts)
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > tol:
            clean.append(p)
    if len(clean) <= 2:
        return clean
    out = [clean[0]]
    for i in range(1, len(clean) - 1):
        ax, ay = out[-1]
        bx, by = clean[i]
        cx, cy = clean[i + 1]
        l1 = math.hypot(bx - ax, by - ay)
        l2 = math.hypot(cx - bx, cy - by)
        if l1 < tol or l2 < tol:
            continue
        cross = abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) / (l1 * l2)
        dot = ((bx - ax) * (cx - bx) + (by - ay) * (cy - by)) / (l1 * l2)
        if cross < 1e-3 and dot > 0.99:
            continue
        out.append((bx, by))
    out.append(clean[-1])
    return out


def _miter_offset_polyline_exact(
    pts: list[tuple[float, float]],
    offset_mil: float,
) -> list[tuple[float, float]]:
    """Offset a polyline by `offset_mil` to its left normal using exact half-angle miter bisectors.

    At every bend between unit tangents `u1, u2` with left normals `n1, n2`:
      `b = n1 + n2`, `b_hat = b / |b|`, `cos(half_turn) = dot(b_hat, n1)`.
      `P'_i = P_i + (offset_mil / cos(half_turn)) * b_hat`.
    For a 45° corner, `1 / cos(22.5°) = 1.0823922`, keeping perpendicular spacing between
    adjacent lanes strictly equal to `pitch` along both orthogonal and 45° segments!
    """
    clean = _simplify_collinear_pts(pts)
    n = len(clean)
    if n < 2 or abs(offset_mil) < 1e-6:
        return [(round(x, 3), round(y, 3)) for x, y in clean]

    normals: list[tuple[float, float]] = []
    for i in range(n - 1):
        dx = clean[i + 1][0] - clean[i][0]
        dy = clean[i + 1][1] - clean[i][1]
        seg_l = max(1e-9, math.hypot(dx, dy))
        normals.append((-dy / seg_l, dx / seg_l))

    out: list[tuple[float, float]] = []
    # Start endpoint
    out.append((round(clean[0][0] + offset_mil * normals[0][0], 3), round(clean[0][1] + offset_mil * normals[0][1], 3)))
    # Interior miter vertices
    for i in range(1, n - 1):
        n1x, n1y = normals[i - 1]
        n2x, n2y = normals[i]
        bx, by = n1x + n2x, n1y + n2y
        blen = math.hypot(bx, by)
        if blen < 1e-5:
            # 180° hairpin fallback
            out.append((round(clean[i][0] + offset_mil * n1x, 3), round(clean[i][1] + offset_mil * n1y, 3)))
        else:
            bhx, bhy = bx / blen, by / blen
            cos_half = max(0.38, bhx * n1x + bhy * n1y)  # clamp prevents infinite spikes
            scale = offset_mil / cos_half
            out.append((round(clean[i][0] + scale * bhx, 3), round(clean[i][1] + scale * bhy, 3)))
    # End endpoint
    out.append((round(clean[-1][0] + offset_mil * normals[-1][0], 3), round(clean[-1][1] + offset_mil * normals[-1][1], 3)))
    return out


def _longest_increasing_subsequence_indices(vals: list[float], eps: float = 0.2) -> list[int]:
    """Return indices of the Longest Strictly Increasing Subsequence in `vals` (O(N^2), exact)."""
    n = len(vals)
    if n == 0:
        return []
    dp = [1] * n
    prev = [-1] * n
    best_i = 0
    for i in range(n):
        for j in range(i):
            if vals[j] < vals[i] - eps and dp[j] + 1 > dp[i]:
                dp[i] = dp[j] + 1
                prev[i] = j
        if dp[i] > dp[best_i]:
            best_i = i
    seq: list[int] = []
    cur = best_i
    while cur != -1:
        seq.append(cur)
        cur = prev[cur]
    seq.reverse()
    return seq


def _build_wide_corridor_astar_trunk(
    start_xy: tuple[float, float],
    end_xy: tuple[float, float],
    safe_board: Polygon | None,
    foreign_geoms: list[Any],
    half_corridor: float,
    grid_mil: float = 20.0,
) -> list[tuple[float, float]] | None:
    """8-direction wide-corridor grid A* fallback for routing a river trunk around obstacles."""
    if safe_board is None or safe_board.is_empty:
        return None
    bx0, by0, bx1, by1 = safe_board.bounds
    minx = math.floor(bx0 / grid_mil) * grid_mil
    miny = math.floor(by0 / grid_mil) * grid_mil
    nx = int(math.ceil((bx1 - minx) / grid_mil)) + 1
    ny = int(math.ceil((by1 - miny) / grid_mil)) + 1
    if nx * ny > 120000:
        grid_mil = max(grid_mil, math.ceil(math.sqrt((bx1 - bx0) * (by1 - by0) / 80000.0) / 5.0) * 5.0)
        minx = math.floor(bx0 / grid_mil) * grid_mil
        miny = math.floor(by0 / grid_mil) * grid_mil
        nx = int(math.ceil((bx1 - minx) / grid_mil)) + 1
        ny = int(math.ceil((by1 - miny) / grid_mil)) + 1

    xs = minx + np.arange(nx) * grid_mil
    ys = miny + np.arange(ny) * grid_mil
    xx, yy = np.meshgrid(xs, ys)
    shrunk_b = safe_board.buffer(-max(0.0, half_corridor - 4.0))
    valid_b = contains_xy(shrunk_b if not shrunk_b.is_empty else safe_board, xx, yy)
    blocked = ~valid_b

    for fg in foreign_geoms:
        g_inf = fg.buffer(half_corridor)
        gx0, gy0, gx1, gy1 = g_inf.bounds
        ix0 = max(0, int(math.floor((gx0 - minx) / grid_mil)))
        ix1 = min(nx - 1, int(math.ceil((gx1 - minx) / grid_mil)))
        iy0 = max(0, int(math.floor((gy0 - miny) / grid_mil)))
        iy1 = min(ny - 1, int(math.ceil((gy1 - miny) / grid_mil)))
        if ix0 <= ix1 and iy0 <= iy1:
            sub_xx, sub_yy = np.meshgrid(xs[ix0 : ix1 + 1], ys[iy0 : iy1 + 1])
            blocked[iy0 : iy1 + 1, ix0 : ix1 + 1] |= contains_xy(g_inf, sub_xx, sub_yy)

    def _to_g(pt: tuple[float, float]) -> tuple[int, int]:
        return (
            max(0, min(nx - 1, int(round((pt[0] - minx) / grid_mil)))),
            max(0, min(ny - 1, int(round((pt[1] - miny) / grid_mil)))),
        )

    sx, sy = _to_g(start_xy)
    tx, ty = _to_g(end_xy)
    blocked[sy, sx] = False
    blocked[ty, tx] = False

    dirs8 = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2),
    )
    pq: list[tuple[float, float, int, int, int]] = [(0.0, 0.0, sx, sy, -1)]
    best_g: dict[tuple[int, int], float] = {(sx, sy): 0.0}
    parent: dict[tuple[int, int], tuple[int, int] | None] = {(sx, sy): None}
    exp = 0
    found = False
    while pq and exp < 45000:
        _, g_cur, ix, iy, d_prev = heapq.heappop(pq)
        if g_cur > best_g.get((ix, iy), 1e18) + 1e-6:
            continue
        if ix == tx and iy == ty:
            found = True
            break
        exp += 1
        for d_idx, (dx, dy, step_c) in enumerate(dirs8):
            nx_i, ny_i = ix + dx, iy + dy
            if nx_i < 0 or nx_i >= nx or ny_i < 0 or ny_i >= ny or blocked[ny_i, nx_i]:
                continue
            turn_pen = 0.35 if (d_prev >= 0 and d_prev != d_idx) else 0.0
            ng = g_cur + step_c + turn_pen
            if ng + 1e-6 < best_g.get((nx_i, ny_i), 1e18):
                best_g[(nx_i, ny_i)] = ng
                parent[(nx_i, ny_i)] = (ix, iy)
                adx, ady = abs(tx - nx_i), abs(ty - ny_i)
                h = max(adx, ady) + (_SQRT2 - 1.0) * min(adx, ady)
                heapq.heappush(pq, (ng + h * 1.05, ng, nx_i, ny_i, d_idx))

    if not found:
        return None
    raw_path: list[tuple[float, float]] = []
    cur: tuple[int, int] | None = (tx, ty)
    while cur is not None:
        raw_path.append((round(minx + cur[0] * grid_mil, 3), round(miny + cur[1] * grid_mil, 3)))
        cur = parent.get(cur)
    raw_path.reverse()
    raw_path[0] = start_xy
    raw_path[-1] = end_xy
    return _simplify_collinear_pts(raw_path, tol=0.5)


def route_bus_river_bundle(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_names: list[str],
    *,
    layer_id: int = 1,
    trace_width_mil: float = 7.0,
    lane_gap_mil: float = 8.0,
    min_clearance_mil: float = 6.8,
    ref_gnd_layer: int | None = None,
    locked_zones: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """True 45° River-Router for `>= 3` multi-bit bus / breakout header nets on `layer_id`.

    Steps:
      A. Group 2-pad nets into endpoint banks and extract maximal planar non-crossing subsets (LIS).
      B. Compute bank centroids & safe fanout escape waypoints outside pad envelopes.
      C. Route a wide-trunk 45° guide polyline (direct 1/3-segment Z-bus first, wide-corridor A* fallback).
      D. Offset `K` parallel lanes via exact 45° half-angle miter bisectors (`pitch = W + lane_gap_mil`).
      E. Attach staggered 2-segment 45°+orth pad tapers, verify 100% Shapely clearance, and commit.
    """
    pitch = round(float(trace_width_mil) + float(lane_gap_mil), 3)
    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-12.0) if (bpoly is not None and not bpoly.is_empty) else None
    locked_polys = _parse_locked_zones(locked_zones)
    gnd_geom = (
        build_layer_copper_geometry(doc, int(ref_gnd_layer), "GND")
        if ref_gnd_layer is not None
        else Polygon()
    )

    # Identify owner component for every pad (if components exist)
    def _pad_owner(pad: PadPrimitive) -> str:
        for cid in doc.components:
            if pad_belongs_to_comp_id(pad.id, cid):
                return cid
        return ""

    # Step A: Extract valid 2-pad nets on `layer_id` (or TH layer 12)
    routed_nets: list[str] = []
    fallback_nets: list[str] = []
    bundle_reports: list[dict[str, Any]] = []
    total_segments_added = 0

    pairs_by_group: dict[tuple[str, str], list[tuple[str, PadPrimitive, PadPrimitive]]] = {}
    unowned_pairs: list[tuple[str, PadPrimitive, PadPrimitive]] = []
    seen_nets: set[str] = set()

    for net in net_names:
        nu = (net or "").strip().upper()
        if not nu or nu in seen_nets:
            continue
        seen_nets.add(nu)
        npads = [
            p
            for p in doc.pads.values()
            if p.net_name.strip().upper() == nu and p.layer_id in (layer_id, 12)
        ]
        if len(npads) != 2:
            fallback_nets.append(net)
            continue
        pa, pb = npads[0], npads[1]
        ca, cb = _pad_owner(pa), _pad_owner(pb)
        if ca and cb and ca != cb:
            if ca <= cb:
                pairs_by_group.setdefault((ca, cb), []).append((net, pa, pb))
            else:
                pairs_by_group.setdefault((cb, ca), []).append((net, pb, pa))
        else:
            # No component owners (e.g. standalone pads): orient consistently left->right or bottom->top
            if (pa.center_x, pa.center_y) <= (pb.center_x, pb.center_y):
                unowned_pairs.append((net, pa, pb))
            else:
                unowned_pairs.append((net, pb, pa))

    if unowned_pairs:
        pairs_by_group[("__bank_a", "__bank_b")] = unowned_pairs

    def _build_foreign_geoms_for_bundle(bundle_nets_u: set[str]) -> list[Any]:
        geoms: list[Any] = []
        for ln in doc.lines.values():
            if ln.layer_id == layer_id and ln.net_name.strip().upper() not in bundle_nets_u:
                geoms.append(line_to_geometry(ln))
        for ac in doc.arcs.values():
            if ac.layer_id == layer_id and ac.net_name.strip().upper() not in bundle_nets_u:
                geoms.append(arc_to_geometry(ac))
        for p in doc.pads.values():
            if p.layer_id in (layer_id, 12) and p.net_name.strip().upper() not in bundle_nets_u:
                geoms.append(pad_to_geometry(p))
        for v in doc.vias.values():
            if v.net_name.strip().upper() not in bundle_nets_u:
                geoms.append(via_to_geometry(v))
        for fl in doc.fills.values():
            if fl.layer_id == 12:
                fg = parse_complex_polygon(fl.path)
                if fg is not None and not fg.is_empty:
                    geoms.append(fg.buffer(8.0))
        for rg in doc.regions.values():
            if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12):
                kg = parse_complex_polygon(rg.path)
                if kg is not None and not kg.is_empty:
                    geoms.append(kg)
        geoms.extend(locked_polys)
        return geoms

    for gkey, grp_pairs in pairs_by_group.items():
        if len(grp_pairs) < 3:
            fallback_nets.extend(it[0] for it in grp_pairs)
            continue

        # Determine dominant flow vector S_mid -> T_mid
        sx_m = sum(p[1].center_x for p in grp_pairs) / len(grp_pairs)
        sy_m = sum(p[1].center_y for p in grp_pairs) / len(grp_pairs)
        tx_m = sum(p[2].center_x for p in grp_pairs) / len(grp_pairs)
        ty_m = sum(p[2].center_y for p in grp_pairs) / len(grp_pairs)
        flow_dx, flow_dy = tx_m - sx_m, ty_m - sy_m
        is_horiz_flow = abs(flow_dx) >= abs(flow_dy)

        # Tangent axis perpendicular to flow, oriented so cross(flow_unit, tan_unit) > 0 (LEFT normal of flow!)
        if is_horiz_flow:
            flow_sign = 1.0 if flow_dx >= 0 else -1.0
            # Left normal of (+1, 0) is (0, +1); left normal of (-1, 0) is (0, -1)
            tan_x, tan_y = 0.0, flow_sign
        else:
            flow_sign = 1.0 if flow_dy >= 0 else -1.0
            # Left normal of (0, +1) is (-1, 0); left normal of (0, -1) is (+1, 0)
            tan_x, tan_y = -flow_sign, 0.0

        # Project source and target pads onto tangent axis and extract maximal planar non-crossing subset (LIS)
        annotated = []
        for net, ps, pt in grp_pairs:
            s_proj = ps.center_x * tan_x + ps.center_y * tan_y
            t_proj = pt.center_x * tan_x + pt.center_y * tan_y
            annotated.append((s_proj, t_proj, net, ps, pt))
        annotated.sort(key=lambda it: (it[0], it[1]))

        lis_idxs = _longest_increasing_subsequence_indices([it[1] for it in annotated])
        lis_set = set(lis_idxs)
        for idx, it in enumerate(annotated):
            if idx not in lis_set:
                fallback_nets.append(it[2])

        planar = [annotated[i] for i in lis_idxs]
        if len(planar) < 3:
            fallback_nets.extend(it[2] for it in planar)
            continue

        K = len(planar)
        bundle_nets_u = {it[2].strip().upper() for it in planar}
        foreign_geoms = _build_foreign_geoms_for_bundle(bundle_nets_u)
        foreign_tree = STRtree(foreign_geoms) if foreign_geoms else None

        # Step B: Compute bank inner facing edges & safe trunk entry/exit coordinates
        src_boxes = [pad_to_geometry(it[3]).bounds for it in planar]
        dst_boxes = [pad_to_geometry(it[4]).bounds for it in planar]
        s_mid_x = sum(it[3].center_x for it in planar) / K
        s_mid_y = sum(it[3].center_y for it in planar) / K
        t_mid_x = sum(it[4].center_x for it in planar) / K
        t_mid_y = sum(it[4].center_y for it in planar) / K

        # Max lateral spread between pad tangent positions and tightly-packed lane tangent positions
        # Plus staggered comb join depth `0.48 * pitch * (K - 1) / 2` so 45° diagonal tapers keep >= pitch clearance!
        stagger_step = 0.48 * pitch
        max_stagger = stagger_step * 0.5 * (K - 1)

        if is_horiz_flow:
            s_edge = max(b[2] for b in src_boxes) if flow_sign > 0 else min(b[0] for b in src_boxes)
            t_edge = min(b[0] for b in dst_boxes) if flow_sign > 0 else max(b[2] for b in dst_boxes)
            span_flow = abs(t_edge - s_edge)
            max_dy_s = max(abs((s_mid_y + (i - 0.5 * (K - 1)) * pitch * tan_y) - planar[i][3].center_y) for i in range(K))
            max_dy_t = max(abs((t_mid_y + (i - 0.5 * (K - 1)) * pitch * tan_y) - planar[i][4].center_y) for i in range(K))
            taper_s = min(max(30.0, max_dy_s + 18.0), max(24.0, span_flow * 0.32))
            taper_t = min(max(30.0, max_dy_t + 18.0), max(24.0, span_flow * 0.32))
            s_trunk = (round(s_edge + flow_sign * taper_s, 2), round(s_mid_y, 2))
            t_trunk = (round(t_edge - flow_sign * taper_t, 2), round(t_mid_y, 2))
            if (t_trunk[0] - s_trunk[0]) * flow_sign < max(20.0, 2.0 * max_stagger + 16.0):
                # Tight gap between banks: place trunk midpoint squarely in middle
                mid_x = 0.5 * (s_edge + t_edge)
                half_tr = max(12.0, min(0.32 * span_flow, 0.5 * span_flow - 18.0))
                s_trunk = (round(mid_x - flow_sign * half_tr, 2), round(s_mid_y, 2))
                t_trunk = (round(mid_x + flow_sign * half_tr, 2), round(t_mid_y, 2))
        else:
            s_edge = max(b[3] for b in src_boxes) if flow_sign > 0 else min(b[1] for b in src_boxes)
            t_edge = min(b[1] for b in dst_boxes) if flow_sign > 0 else max(b[3] for b in dst_boxes)
            span_flow = abs(t_edge - s_edge)
            max_dx_s = max(abs((s_mid_x + (i - 0.5 * (K - 1)) * pitch * tan_x) - planar[i][3].center_x) for i in range(K))
            max_dx_t = max(abs((t_mid_x + (i - 0.5 * (K - 1)) * pitch * tan_x) - planar[i][4].center_x) for i in range(K))
            taper_s = min(max(30.0, max_dx_s + 18.0), max(24.0, span_flow * 0.32))
            taper_t = min(max(30.0, max_dx_t + 18.0), max(24.0, span_flow * 0.32))
            s_trunk = (round(s_mid_x, 2), round(s_edge + flow_sign * taper_s, 2))
            t_trunk = (round(t_mid_x, 2), round(t_edge - flow_sign * taper_t, 2))
            if (t_trunk[1] - s_trunk[1]) * flow_sign < max(20.0, 2.0 * max_stagger + 16.0):
                mid_y = 0.5 * (s_edge + t_edge)
                half_tr = max(12.0, min(0.32 * span_flow, 0.5 * span_flow - 18.0))
                s_trunk = (round(s_mid_x, 2), round(mid_y - flow_sign * half_tr, 2))
                t_trunk = (round(t_mid_x, 2), round(mid_y + flow_sign * half_tr, 2))

        # Step C: Build Wide-Trunk Guide Polyline (direct 1/3-segment Z-bus first, then U-detour, then wide-corridor A*)
        half_corridor = 0.5 * (K - 1) * pitch + trace_width_mil / 2.0 + min_clearance_mil + 0.5

        def _trunk_is_clear(c_pts: list[tuple[float, float]]) -> bool:
            if len(c_pts) < 2:
                return False
            ls = LineString(c_pts)
            if ls.length < 1.0:
                return False
            corridor = ls.buffer(half_corridor, cap_style="flat", join_style="mitre")
            if safe_board is not None and not safe_board.contains(corridor):
                return False
            if foreign_tree is not None:
                for idx in foreign_tree.query(corridor):
                    if corridor.intersects(foreign_geoms[int(idx)]):
                        return False
            if not gnd_geom.is_empty:
                cov = ls.intersection(gnd_geom.buffer(1.0)).length / max(ls.length, 1e-3)
                if cov < 0.90:
                    return False
            return True

        trunk_candidates: list[list[tuple[float, float]]] = []
        sx, sy = s_trunk
        tx, ty = t_trunk
        dx_t, dy_t = tx - sx, ty - sy

        if is_horiz_flow:
            adx, ady = abs(dx_t), abs(dy_t)
            if ady < 0.5:
                trunk_candidates.append([s_trunk, t_trunk])
            elif adx >= ady + 2.0:
                slack = adx - ady
                for frac in (0.50, 0.35, 0.65, 0.22, 0.78, 0.12, 0.88):
                    x_b1 = round(sx + flow_sign * (frac * slack), 2)
                    x_b2 = round(sx + flow_sign * (frac * slack + ady), 2)
                    trunk_candidates.append([(sx, sy), (x_b1, sy), (x_b2, ty), (tx, ty)])
            else:
                # Tall vertical shift: 3-segment H-45°-V-45°-H or V-bridge
                mid_x = round(0.5 * (sx + tx), 2)
                d_ch = min(0.4 * adx, 0.4 * ady)
                sy_dir = 1.0 if dy_t >= 0 else -1.0
                if d_ch >= 5.0:
                    trunk_candidates.append(
                        [
                            (sx, sy),
                            (round(mid_x - flow_sign * d_ch, 2), sy),
                            (mid_x, round(sy + sy_dir * d_ch, 2)),
                            (mid_x, round(ty - sy_dir * d_ch, 2)),
                            (round(mid_x + flow_sign * d_ch, 2), ty),
                            (tx, ty),
                        ]
                    )
            # 5-segment U-detours above/below center obstacles
            lead_u = max(24.0, max_stagger + 14.0)
            for det in (half_corridor + 45.0, -(half_corridor + 45.0), half_corridor + 110.0, -(half_corridor + 110.0)):
                y_det = round(0.5 * (sy + ty) + det, 2)
                d1, d2 = abs(y_det - sy), abs(ty - y_det)
                if d1 + d2 + 2.0 * lead_u < adx:
                    x1 = round(sx + flow_sign * lead_u, 2)
                    x2 = round(x1 + flow_sign * d1, 2)
                    x4 = round(tx - flow_sign * lead_u, 2)
                    x3 = round(x4 - flow_sign * d2, 2)
                    if (x3 - x2) * flow_sign > 5.0:
                        trunk_candidates.append([(sx, sy), (x1, sy), (x2, y_det), (x3, y_det), (x4, ty), (tx, ty)])
        else:
            adx, ady = abs(dx_t), abs(dy_t)
            if adx < 0.5:
                trunk_candidates.append([s_trunk, t_trunk])
            elif ady >= adx + 2.0:
                slack = ady - adx
                for frac in (0.50, 0.35, 0.65, 0.22, 0.78, 0.12, 0.88):
                    y_b1 = round(sy + flow_sign * (frac * slack), 2)
                    y_b2 = round(sy + flow_sign * (frac * slack + adx), 2)
                    trunk_candidates.append([(sx, sy), (sx, y_b1), (tx, y_b2), (tx, ty)])
            lead_u = max(24.0, max_stagger + 14.0)
            for det in (half_corridor + 45.0, -(half_corridor + 45.0), half_corridor + 110.0, -(half_corridor + 110.0)):
                x_det = round(0.5 * (sx + tx) + det, 2)
                d1, d2 = abs(x_det - sx), abs(tx - x_det)
                if d1 + d2 + 2.0 * lead_u < ady:
                    y1 = round(sy + flow_sign * lead_u, 2)
                    y2 = round(y1 + flow_sign * d1, 2)
                    y4 = round(ty - flow_sign * lead_u, 2)
                    y3 = round(y4 - flow_sign * d2, 2)
                    if (y3 - y2) * flow_sign > 5.0:
                        trunk_candidates.append([(sx, sy), (sx, y1), (x_det, y2), (x_det, y3), (tx, y4), (tx, ty)])

        chosen_trunk: list[tuple[float, float]] | None = None
        for cand in trunk_candidates:
            simp = _simplify_collinear_pts(cand)
            if _trunk_is_clear(simp):
                chosen_trunk = simp
                break

        if chosen_trunk is None:
            astar_t = _build_wide_corridor_astar_trunk(s_trunk, t_trunk, safe_board, foreign_geoms, half_corridor)
            if astar_t is not None and _trunk_is_clear(astar_t):
                chosen_trunk = astar_t

        if chosen_trunk is None:
            fallback_nets.extend(it[2] for it in planar)
            continue

        # Step D: Generate K parallel offset polylines along `chosen_trunk` using exact 45° half-angle miter bisectors!
        # Match left-normal sign of first trunk segment with `tan = (tan_x, tan_y)` so lane 0..K-1 match planar 0..K-1!
        u0x = chosen_trunk[1][0] - chosen_trunk[0][0]
        u0y = chosen_trunk[1][1] - chosen_trunk[0][1]
        u0l = max(1e-9, math.hypot(u0x, u0y))
        n0x, n0y = -u0y / u0l, u0x / u0l
        off_sign = 1.0 if (n0x * tan_x + n0y * tan_y) >= 0 else -1.0

        # Step E: Build each lane's full polyline: src_pad -> staggered 45° taper -> mitered trunk -> staggered 45° taper -> dst_pad
        lane_polylines: list[tuple[str, list[tuple[float, float]]]] = []
        first_seg_len = math.hypot(chosen_trunk[1][0] - chosen_trunk[0][0], chosen_trunk[1][1] - chosen_trunk[0][1])
        last_seg_len = math.hypot(chosen_trunk[-1][0] - chosen_trunk[-2][0], chosen_trunk[-1][1] - chosen_trunk[-2][1])

        def _taper_connect(
            pad_xy: tuple[float, float],
            trunk_end: tuple[float, float],
            trunk_next: tuple[float, float],
            signed_shift: float,
        ) -> list[tuple[float, float]]:
            # Shift join point along the trunk axis (positive=inward toward trunk_next, negative=outward toward pad)
            # so adjacent 45° comb diagonals ALWAYS maintain exact >= pitch clearance even on short lead-in segments!
            vx = trunk_next[0] - trunk_end[0]
            vy = trunk_next[1] - trunk_end[1]
            vlen = max(1e-9, math.hypot(vx, vy))
            ux, uy = vx / vlen, vy / vlen
            shift_eff = min(signed_shift, max(0.0, vlen - 4.0))
            jx = round(trunk_end[0] + ux * shift_eff, 3)
            jy = round(trunk_end[1] + uy * shift_eff, 3)
            px, py = pad_xy
            # Build clean 2-segment orth-then-45° taper into (jx, jy)
            if is_horiz_flow:
                dx = jx - px
                dy = jy - py
                if abs(dy) < 0.25 or abs(dx) < 0.25:
                    pts_t = [(round(px, 3), round(py, 3)), (jx, jy)]
                elif abs(dx) >= abs(dy):
                    sx_d = 1.0 if dx > 0 else -1.0
                    knee = (round(jx - sx_d * abs(dy), 3), round(py, 3))
                    pts_t = [(round(px, 3), round(py, 3)), knee, (jx, jy)]
                else:
                    pts_t = _octilinear_two_seg(pad_xy, (jx, jy), orth_first=False)
            else:
                dx = jx - px
                dy = jy - py
                if abs(dx) < 0.25 or abs(dy) < 0.25:
                    pts_t = [(round(px, 3), round(py, 3)), (jx, jy)]
                elif abs(dy) >= abs(dx):
                    sy_d = 1.0 if dy > 0 else -1.0
                    knee = (round(px, 3), round(jy - sy_d * abs(dx), 3))
                    pts_t = [(round(px, 3), round(py, 3)), knee, (jx, jy)]
                else:
                    pts_t = _octilinear_two_seg(pad_xy, (jx, jy), orth_first=False)
            if shift_eff < -0.25:
                pts_t.append((round(trunk_end[0], 3), round(trunk_end[1], 3)))
            return pts_t

        for i in range(K):
            _, _, net_i, ps_i, pt_i = planar[i]
            off_i = off_sign * (i - 0.5 * (K - 1)) * pitch
            mid_lane = _miter_offset_polyline_exact(chosen_trunk, off_i)
            # Outer lanes join furthest inward; if lead-in segment is short, pull inner lanes back so step NEVER saturates!
            inward = abs(i - 0.5 * (K - 1)) * stagger_step
            shift_s = inward if (max_stagger <= first_seg_len * 0.45) else (inward - max_stagger)
            shift_t = inward if (max_stagger <= last_seg_len * 0.45) else (inward - max_stagger)

            s_taper = _taper_connect((ps_i.center_x, ps_i.center_y), mid_lane[0], mid_lane[1], shift_s)
            t_taper = _taper_connect((pt_i.center_x, pt_i.center_y), mid_lane[-1], mid_lane[-2], shift_t)
            t_taper.reverse()

            # Stitch taper -> interior trunk vertices -> end taper
            core_pts = mid_lane[1:-1]
            full_pts = _simplify_collinear_pts(s_taper + core_pts + t_taper, tol=0.25)
            lane_polylines.append((net_i, full_pts))

        # Verify 100% Shapely clearance: each lane vs foreign obstacles AND pairwise between all lanes!
        req_foreign_buf = trace_width_mil / 2.0 + min_clearance_mil - 0.25
        req_lane_center_dist = trace_width_mil + lane_gap_mil - 0.35

        accepted: list[tuple[str, list[tuple[float, float]], LineString]] = []
        rejected_here: list[str] = []

        for net_i, pts_i in lane_polylines:
            ls_i = LineString(pts_i)
            if ls_i.is_empty or ls_i.length < 1.0:
                rejected_here.append(net_i)
                continue
            ok_foreign = True
            if safe_board is not None and not safe_board.contains(ls_i):
                ok_foreign = False
            if ok_foreign and foreign_tree is not None:
                probe_i = ls_i.buffer(req_foreign_buf, cap_style="round")
                for idx in foreign_tree.query(probe_i):
                    if probe_i.intersects(foreign_geoms[int(idx)]):
                        ok_foreign = False
                        break
            if not ok_foreign:
                rejected_here.append(net_i)
                continue
            # Check pairwise clearance against already-accepted lanes in this bundle
            ok_lanes = True
            for _, _, ls_prev in accepted:
                if ls_i.distance(ls_prev) < req_lane_center_dist:
                    ok_lanes = False
                    break
            if not ok_lanes:
                rejected_here.append(net_i)
                continue
            accepted.append((net_i, pts_i, ls_i))

        if len(accepted) < 3:
            fallback_nets.extend(it[2] for it in planar)
            continue

        fallback_nets.extend(rejected_here)
        bundle_segs_added = 0
        bundle_routed_names: list[str] = []
        for net_i, pts_i, _ in accepted:
            segs = []
            for k in range(len(pts_i) - 1):
                ax, ay = pts_i[k]
                bx, by = pts_i[k + 1]
                if math.hypot(bx - ax, by - ay) > 0.25:
                    segs.append(
                        {
                            "net": net_i,
                            "layer": layer_id,
                            "start_x": round(ax, 3),
                            "start_y": round(ay, 3),
                            "end_x": round(bx, 3),
                            "end_y": round(by, 3),
                            "width_mil": trace_width_mil,
                        }
                    )
            commit_route_to_doc_and_patcher(doc, patcher, {"segments": segs, "vias": []})
            bundle_segs_added += len(segs)
            routed_nets.append(net_i)
            bundle_routed_names.append(net_i)

        total_segments_added += bundle_segs_added
        bundle_reports.append(
            {
                "group": list(gkey),
                "layer": layer_id,
                "lane_count": len(bundle_routed_names),
                "routed_nets": bundle_routed_names,
                "pitch_mil": pitch,
                "trunk_vertices": chosen_trunk,
                "segments_added": bundle_segs_added,
            }
        )

    return {
        "routed_nets": routed_nets,
        "fallback_nets": fallback_nets,
        "bundle_count": len(bundle_reports),
        "segments_added": total_segments_added,
        "pitch_mil": pitch,
        "bundles": bundle_reports,
    }


# ---------------------------------------------------------------------------
# 4. Deterministic Post-Route Glossing (Straightening, Staircase Collapse, 90° Chamfer)
# ---------------------------------------------------------------------------

def _canonical_octilinear_shortcuts(
    a: tuple[float, float],
    b: tuple[float, float],
) -> list[list[tuple[float, float]]]:
    """Return canonical 1-segment or 2-segment (45°+orth / orth+45°) shortcuts from `a` to `b`."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    adx, ady = abs(dx), abs(dy)
    if adx < 0.25 or ady < 0.25 or abs(adx - ady) < 0.25:
        return [[(round(ax, 3), round(ay, 3)), (round(bx, 3), round(by, 3))]]
    d_diag = min(adx, ady)
    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    k1 = (round(ax + sx * d_diag, 3), round(ay + sy * d_diag, 3))  # 45° first, then orth
    k2 = (round(bx - sx * d_diag, 3), round(by - sy * d_diag, 3))  # orth first, then 45°
    return [
        [(round(ax, 3), round(ay, 3)), k1, (round(bx, 3), round(by, 3))],
        [(round(ax, 3), round(ay, 3)), k2, (round(bx, 3), round(by, 3))],
    ]


def _polyline_length(pts: list[tuple[float, float]]) -> float:
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))


def gloss_pcb_routes(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    locked_line_ids: set[str] | None = None,
    protected_nets: set[str] | None = None,
    min_clearance_mil: float = 6.8,
    ref_gnd_layer: int | None = None,
    max_passes: int = 2,
) -> dict[str, Any]:
    """Deterministic post-route glossing: merges collinear splits, collapses A* staircases/detours
    into canonical 2-segment 45°+orthogonal shortcuts, and chamfers 90° corners safely."""
    locked_ids = set(locked_line_ids or set())
    prot_u = {n.strip().upper() for n in (protected_nets or set()) if n}
    segments_before = len(doc.lines)

    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-12.0) if (bpoly is not None and not bpoly.is_empty) else None
    gnd_geom = (
        build_layer_copper_geometry(doc, int(ref_gnd_layer), "GND")
        if ref_gnd_layer is not None
        else Polygon()
    )

    total_jogs_eliminated = 0
    total_chamfers = 0
    total_length_saved = 0.0
    passes_run = 0

    def _pt_key(x: float, y: float) -> tuple[float, float]:
        return (round(x, 2), round(y, 2))

    def _build_layer_index(lid: int) -> tuple[list[tuple[Any, str, str]], STRtree | None]:
        items: list[tuple[Any, str, str]] = []
        for ln in doc.lines.values():
            if ln.layer_id == lid:
                items.append((line_to_geometry(ln), ln.net_name.strip().upper(), ln.id))
        for ac in doc.arcs.values():
            if ac.layer_id == lid:
                items.append((arc_to_geometry(ac), ac.net_name.strip().upper(), ac.id))
        for p in doc.pads.values():
            if p.layer_id in (lid, 12):
                items.append((pad_to_geometry(p), p.net_name.strip().upper(), p.id))
        for v in doc.vias.values():
            items.append((via_to_geometry(v), v.net_name.strip().upper(), v.id))
        for fl in doc.fills.values():
            if fl.layer_id == 12:
                fg = parse_complex_polygon(fl.path)
                if fg is not None and not fg.is_empty:
                    items.append((fg.buffer(8.0), "", fl.id))
        for rg in doc.regions.values():
            if rg.prohibits_tracks and rg.layer_id in (lid, 0, 12):
                kg = parse_complex_polygon(rg.path)
                if kg is not None and not kg.is_empty:
                    items.append((kg, "", rg.id))
        tree = STRtree([it[0] for it in items]) if items else None
        return items, tree

    for _pass in range(max(1, int(max_passes))):
        passes_run += 1
        pass_changed = False

        # Group unlocked, non-protected lines by (net_name, layer_id)
        groups: dict[tuple[str, int], list[LinePrimitive]] = {}
        for ln in doc.lines.values():
            if ln.locked or ln.id in locked_ids:
                continue
            if not ln.net_name or ln.net_name.strip().upper() in prot_u:
                continue
            groups.setdefault((ln.net_name, ln.layer_id), []).append(ln)

        layer_cache: dict[int, tuple[list[tuple[Any, str, str]], STRtree | None]] = {}

        for (net_name, lid), lines_in_grp in sorted(groups.items(), key=lambda kv: (kv[0][1], kv[0][0])):
            if len(lines_in_grp) < 2:
                continue
            net_u = net_name.strip().upper()
            is_hs = bool(_HS_NET_RE.search(net_name))

            if lid not in layer_cache:
                layer_cache[lid] = _build_layer_index(lid)
            idx_items, idx_tree = layer_cache[lid]

            # Build vertex adjacency graph for this (net, layer)
            adj: dict[tuple[float, float], list[tuple[tuple[float, float], LinePrimitive]]] = {}
            for ln in lines_in_grp:
                pa = _pt_key(ln.start_x, ln.start_y)
                pb = _pt_key(ln.end_x, ln.end_y)
                if math.hypot(pb[0] - pa[0], pb[1] - pa[1]) < 0.15:
                    continue
                adj.setdefault(pa, []).append((pb, ln))
                adj.setdefault(pb, []).append((pa, ln))

            # Collect pinned vertices (pads, vias, locked lines, degree != 2, width transition)
            pin_pts = [
                (p.center_x, p.center_y)
                for p in doc.pads.values()
                if p.net_name.strip().upper() == net_u and p.layer_id in (lid, 12)
            ] + [
                (v.center_x, v.center_y)
                for v in doc.vias.values()
                if v.net_name.strip().upper() == net_u
            ]
            locked_pts = [
                _pt_key(l.start_x, l.start_y)
                for l in doc.lines.values()
                if l.layer_id == lid and l.net_name.strip().upper() == net_u and (l.locked or l.id in locked_ids)
            ] + [
                _pt_key(l.end_x, l.end_y)
                for l in doc.lines.values()
                if l.layer_id == lid and l.net_name.strip().upper() == net_u and (l.locked or l.id in locked_ids)
            ]
            locked_set = set(locked_pts)

            pinned: set[tuple[float, float]] = set()
            for vtx, nbrs in adj.items():
                if len(nbrs) != 2 or vtx in locked_set:
                    pinned.add(vtx)
                    continue
                if abs(nbrs[0][1].width - nbrs[1][1].width) > 0.25:
                    pinned.add(vtx)
                    continue
                if any(math.hypot(vtx[0] - px, vtx[1] - py) <= 3.0 for px, py in pin_pts):
                    pinned.add(vtx)

            # Extract maximal degree-2 chains between pinned vertices
            visited_lids: set[str] = set()
            chains: list[tuple[list[tuple[float, float]], list[str], float]] = []

            for start_v in sorted(pinned):
                for nxt_v, ln0 in adj.get(start_v, []):
                    if ln0.id in visited_lids:
                        continue
                    pts_c = [start_v, nxt_v]
                    lids_c = [ln0.id]
                    visited_lids.add(ln0.id)
                    cur_v = nxt_v
                    prev_v = start_v
                    w_c = ln0.width
                    while cur_v not in pinned:
                        nbrs = [it for it in adj.get(cur_v, []) if it[1].id not in visited_lids]
                        if not nbrs:
                            break
                        nn_v, nn_ln = nbrs[0]
                        visited_lids.add(nn_ln.id)
                        pts_c.append(nn_v)
                        lids_c.append(nn_ln.id)
                        prev_v, cur_v = cur_v, nn_v
                    if len(lids_c) >= 2:
                        chains.append((pts_c, lids_c, w_c))

            for chain_pts, chain_lids, seg_w in chains:
                orig_seg_count = len(chain_lids)
                orig_len = _polyline_length(chain_pts)
                chain_lid_set = set(chain_lids)
                cur_pts = list(chain_pts)
                chain_modified = False

                def _candidate_clear(cand_pts: list[tuple[float, float]], old_sub_pts: list[tuple[float, float]]) -> bool:
                    ls_c = LineString(cand_pts)
                    if ls_c.is_empty or ls_c.length < 0.5:
                        return False
                    if safe_board is not None and not safe_board.contains(ls_c):
                        return False
                    if is_hs and not gnd_geom.is_empty:
                        old_cov = LineString(old_sub_pts).intersection(gnd_geom.buffer(1.0)).length / max(
                            LineString(old_sub_pts).length, 1e-3
                        )
                        new_cov = ls_c.intersection(gnd_geom.buffer(1.0)).length / max(ls_c.length, 1e-3)
                        if new_cov + 0.01 < min(0.98, old_cov):
                            return False
                    if idx_tree is not None:
                        probe = ls_c.buffer(seg_w / 2.0 + min_clearance_mil, cap_style="round")
                        for idx in idx_tree.query(probe):
                            og, o_nu, o_id = idx_items[int(idx)]
                            if o_id in chain_lid_set:
                                continue
                            if o_nu != net_u:
                                if probe.intersects(og):
                                    return False
                    return True

                # 4a. Collinear merge
                merged = _simplify_collinear_pts(cur_pts, tol=0.25)
                if len(merged) < len(cur_pts):
                    cur_pts = merged
                    chain_modified = True

                # 4b. Staircase & detour collapse (canonical 2-segment 45°+orth shortcuts)
                i = 0
                while i + 2 < len(cur_pts):
                    best_j = -1
                    best_sc: list[tuple[float, float]] | None = None
                    best_saved = -1.0
                    max_span = min(6, len(cur_pts) - 1 - i)
                    for span in range(max_span, 1, -1):
                        j = i + span
                        sub_old = cur_pts[i : j + 1]
                        old_l = _polyline_length(sub_old)
                        for cand in _canonical_octilinear_shortcuts(cur_pts[i], cur_pts[j]):
                            new_l = _polyline_length(cand)
                            new_segs = len(cand) - 1
                            saved = old_l - new_l
                            # Accept if strictly shorter by >= 1.5 mil OR collapses multi-jog staircase (fewer segments, <= old length)
                            improves = (saved >= 1.5) or (new_segs < span and new_l <= old_l + 0.05)
                            if not improves:
                                continue
                            if _candidate_clear(cand, sub_old):
                                if saved > best_saved or (abs(saved - best_saved) < 0.1 and best_sc is not None and new_segs < len(best_sc) - 1):
                                    best_saved = saved
                                    best_j = j
                                    best_sc = cand
                        if best_sc is not None:
                            break
                    if best_sc is not None and best_j > i:
                        cur_pts = cur_pts[:i] + best_sc + cur_pts[best_j + 1 :]
                        cur_pts = _simplify_collinear_pts(cur_pts, tol=0.25)
                        chain_modified = True
                    else:
                        i += 1

                # 4c. 90° corner & acute (<85° acid-trap) chamfer into clean 45°/octilinear miter
                k = 1
                while k < len(cur_pts) - 1:
                    a, b, c = cur_pts[k - 1], cur_pts[k], cur_pts[k + 1]
                    v1x, v1y = b[0] - a[0], b[1] - a[1]
                    v2x, v2y = c[0] - b[0], c[1] - b[1]
                    l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                    if l1 >= 12.0 and l2 >= 12.0:
                        cos_a = (v1x * v2x + v1y * v2y) / (l1 * l2)
                        is_acute_hook = cos_a <= -0.10
                        is_sharp_90 = abs(cos_a) < 0.15 and l1 >= 22.0 and l2 >= 22.0
                        if is_acute_hook or is_sharp_90:
                            chamfered_here = False
                            for c_leg in (30.0, 22.0, 15.0, 10.0):
                                c_eff = min(c_leg, 0.45 * l1, 0.45 * l2)
                                if c_eff < (6.0 if is_acute_hook else 10.0):
                                    continue
                                q1 = (round(b[0] - v1x / l1 * c_eff, 3), round(b[1] - v1y / l1 * c_eff, 3))
                                q2 = (round(b[0] + v2x / l2 * c_eff, 3), round(b[1] + v2x * 0.0 + v2y / l2 * c_eff, 3))
                                bridge_cands = _canonical_octilinear_shortcuts(q1, q2) if is_acute_hook else [[q1, q2]]
                                for br_pts in bridge_cands:
                                    if _candidate_clear(br_pts, [q1, b, q2]):
                                        cur_pts = cur_pts[:k] + br_pts + cur_pts[k + 1 :]
                                        total_chamfers += 1
                                        chain_modified = True
                                        chamfered_here = True
                                        k += len(br_pts)
                                        break
                                if chamfered_here:
                                    break
                            if chamfered_here:
                                continue
                    k += 1

                if chain_modified:
                    new_seg_count = max(0, len(cur_pts) - 1)
                    new_len = _polyline_length(cur_pts)
                    jogs_cut = max(0, orig_seg_count - new_seg_count)
                    total_jogs_eliminated += jogs_cut
                    total_length_saved += max(0.0, orig_len - new_len)

                    for old_lid in chain_lids:
                        if old_lid in doc.lines:
                            patcher.delete_line(old_lid)
                            doc.lines.pop(old_lid, None)
                    for idx_s in range(len(cur_pts) - 1):
                        p0, p1 = cur_pts[idx_s], cur_pts[idx_s + 1]
                        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.25:
                            patcher.add_line(net_name, lid, p0[0], p0[1], p1[0], p1[1], seg_w)

                    # Invalidate spatial cache for this layer since geometry changed
                    layer_cache.pop(lid, None)
                    pass_changed = True

        if not pass_changed:
            break

    return {
        "jogs_eliminated": total_jogs_eliminated,
        "chamfers_applied": total_chamfers,
        "segments_before": segments_before,
        "segments_after": len(doc.lines),
        "length_saved_mil": round(total_length_saved, 2),
        "passes_run": passes_run,
    }


# ---------------------------------------------------------------------------
# 5. Pixel-Domain Rendered PNG Visual Inspector (Pure Pillow + NumPy)
# ---------------------------------------------------------------------------

def _dilate_3x3(mask: np.ndarray) -> np.ndarray:
    """Fast 8-neighbor binary dilation in pure NumPy (no OpenCV/SciPy dependency)."""
    p = np.pad(mask, 1, mode="constant", constant_values=False)
    return (
        p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:]
        | p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:]
        | p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:]
    )


def _filter_silkscreen_text_components(mask: np.ndarray) -> np.ndarray:
    """Keep only character-sized silkscreen connected components, filtering out large package outlines,
    hollow connector/header courtyard boxes (`H1/H2/H3/USB1`), and long straight outline line segments."""
    h, w = mask.shape
    if not np.any(mask):
        return np.zeros_like(mask, dtype=bool)

    max_glyph_dim = max(34, int(round(0.032 * max(h, w))))
    # Extract horizontal foreground runs per row using vectorized transitions
    runs_y: list[int] = []
    runs_x0: list[int] = []
    runs_x1: list[int] = []
    row_run_ranges: list[tuple[int, int]] = []

    nz_rows = np.flatnonzero(mask.any(axis=1))
    prev_row = -2
    prev_slice = (0, 0)
    parent: list[int] = []

    def _find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def _union(a: int, b: int) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            if ra < rb:
                parent[rb] = ra
            else:
                parent[ra] = rb

    for y_raw in nz_rows:
        y = int(y_raw)
        row = mask[y]
        padded = np.empty(w + 2, dtype=np.int8)
        padded[0] = 0
        padded[1 : w + 1] = row
        padded[w + 1] = 0
        diff = np.diff(padded)
        starts = np.flatnonzero(diff == 1)
        ends = np.flatnonzero(diff == -1) - 1  # inclusive end x
        r_start = len(runs_y)
        for s_i, e_i in zip(starts.tolist(), ends.tolist()):
            idx = len(runs_y)
            runs_y.append(y)
            runs_x0.append(s_i)
            runs_x1.append(e_i)
            parent.append(idx)
        r_end = len(runs_y)
        row_run_ranges.append((r_start, r_end))

        # 8-connect with immediately preceding row (`y - 1`) via two-pointer sweep
        if y == prev_row + 1 and prev_slice[0] < prev_slice[1] and r_start < r_end:
            i = prev_slice[0]
            j = r_start
            while i < prev_slice[1] and j < r_end:
                if runs_x1[i] + 1 < runs_x0[j]:
                    i += 1
                elif runs_x1[j] + 1 < runs_x0[i]:
                    j += 1
                else:
                    _union(i, j)
                    if runs_x1[i] <= runs_x1[j]:
                        i += 1
                    else:
                        j += 1
        prev_row = y
        prev_slice = (r_start, r_end)

    # Aggregate bbox & pixel area per connected component
    comp_stats: dict[int, list[int]] = {}  # root -> [min_x, max_x, min_y, max_y, area]
    n_runs = len(runs_y)
    roots = [0] * n_runs
    for idx in range(n_runs):
        rt = _find(idx)
        roots[idx] = rt
        x0, x1, y = runs_x0[idx], runs_x1[idx], runs_y[idx]
        run_len = x1 - x0 + 1
        st = comp_stats.get(rt)
        if st is None:
            comp_stats[rt] = [x0, x1, y, y, run_len]
        else:
            if x0 < st[0]:
                st[0] = x0
            if x1 > st[1]:
                st[1] = x1
            if y < st[2]:
                st[2] = y
            if y > st[3]:
                st[3] = y
            st[4] += run_len

    # Classify components: reject oversized frames, hollow rectangular boxes, and long thin outline bars
    keep_roots: set[int] = set()
    for rt, (x0, x1, y0, y1, area) in comp_stats.items():
        if area < 3:
            continue
        bw = x1 - x0 + 1
        bh = y1 - y0 + 1
        max_d = max(bw, bh)
        min_d = min(bw, bh)
        fill_ratio = area / float(bw * bh)
        if max_d > max_glyph_dim:
            continue
        if bw >= 18 and bh >= 18 and fill_ratio < 0.28:
            continue
        if max_d >= 18 and min_d <= 3:
            continue
        if max_d >= 14 and min_d <= 2 and fill_ratio >= 0.75:
            continue
        keep_roots.add(rt)

    out = np.zeros_like(mask, dtype=bool)
    for idx in range(n_runs):
        if roots[idx] in keep_roots:
            out[runs_y[idx], runs_x0[idx] : runs_x1[idx] + 1] = True
    return out


def _optional_cloud_vlm_inspect(png_path: Path, domain: str) -> list[dict[str, Any]]:
    """Optional gated cloud VLM visual critique when explicitly enabled via `allow_cloud_vlm=True`."""
    api_key = os.environ.get("RF_PILOT_VLM_API_KEY") or os.environ.get("GEMINI_API_KEY")
    if not api_key:
        return []
    try:
        b64 = base64.b64encode(png_path.read_bytes()).decode("ascii")
        prompt = (
            f"Inspect this EasyEDA Pro {domain.upper()} image for human-eye layout/silkscreen/readability defects. "
            "Return ONLY a JSON array of objects with keys: code, severity (warning|info), message."
        )
        body = json.dumps(
            {
                "contents": [
                    {
                        "parts": [
                            {"text": prompt},
                            {"inline_data": {"mime_type": "image/png", "data": b64}},
                        ]
                    }
                ]
            }
        ).encode("utf-8")
        url = f"https://generativelanguage.googleapis.com/v1beta/models/gemini-2.0-flash:generateContent?key={api_key}"
        req = urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=25) as resp:
            payload = json.loads(resp.read().decode("utf-8", errors="replace"))
        txt = payload["candidates"][0]["content"]["parts"][0]["text"]
        m = re.search(r"\[.*\]", txt, re.DOTALL)
        if not m:
            return []
        raw_list = json.loads(m.group(0))
        out: list[dict[str, Any]] = []
        for item in raw_list:
            if isinstance(item, dict) and item.get("message"):
                out.append(
                    {
                        "code": str(item.get("code") or "VLM_VISUAL_DEFECT"),
                        "severity": str(item.get("severity") or "warning"),
                        "domain": domain,
                        "designators": [],
                        "message": str(item["message"]),
                        "location": None,
                        "subcode": "cloud_vlm",
                        "auto_fixable": False,
                        "source": "cloud_vlm",
                        "metrics": {},
                    }
                )
        return out
    except Exception:
        return []


def inspect_rendered_png_pixels(
    png_path: str | Path,
    *,
    domain: str = "pcb",
    allow_cloud_vlm: bool = False,
) -> list[dict[str, Any]]:
    """Analyze rendered EasyEDA Pro PNG pixels via Pillow + NumPy and return `VisualFinding`-compatible dicts.

    Detects:
      - PCB (`domain == "pcb"`):
        * `PIXEL_SILKSCREEN_BLEED_ON_COPPER`: bright yellow silkscreen touching red exposed SMD pads or grey/white vias
        * `PIXEL_SILKSCREEN_CLUMP`: dense overlapping yellow text blobs
        * `PIXEL_LAYOUT_QUADRANT_IMBALANCE`: severe 4-quadrant component/copper visual imbalance
      - Schematic (`domain == "sch"`):
        * `PIXEL_SCH_TEXT_WIRE_COLLISION`: blue/dark label text colliding directly with green wires or dark-red pins
        * `PIXEL_SCH_EXCESSIVE_WHITESPACE`: > 88% empty canvas ratio with sparse fragmented clusters
    """
    p = Path(png_path)
    if not p.is_file():
        raise FileNotFoundError(f"Rendered PNG not found: {p}")

    dom = (domain or "pcb").strip().lower()
    with Image.open(p) as im:
        rgb = np.asarray(im.convert("RGB"), dtype=np.int16)
    h, w, _ = rgb.shape
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    findings: list[dict[str, Any]] = []

    if dom == "pcb":
        yellow = (r > 190) & (g > 175) & (b < 90)
        red_pad = (r > 165) & (g < 85) & (b < 85)
        via_ring = (np.abs(r - g) < 22) & (np.abs(g - b) < 22) & (r > 155) & (r < 245)
        # Use actual board silkscreen/copper colour pixels (`yellow | red_pad`) so white X=0/Y=0 origin crosshairs
        # and viewport ruler bars never inflate the active board bounding box!
        rm = 36 if (h > 160 and w > 160) else 0
        board_colour_px = yellow | red_pad
        sub_mask = board_colour_px[rm:, rm:]
        ys_e, xs_e = np.where(sub_mask)
        red_bbox_fill = 0.0
        if len(xs_e) > 80:
            bx0_e, bx1_e = rm + int(xs_e.min()), rm + int(xs_e.max()) + 1
            by0_e, by1_e = rm + int(ys_e.min()), rm + int(ys_e.max()) + 1
            if (bx1_e - bx0_e) >= 20 and (by1_e - by0_e) >= 20:
                red_bbox_fill = float(red_pad[by0_e:by1_e, bx0_e:bx1_e].mean())
        # When Top Layer is flooded with red copper pour (>32% of the active board bounding box), red background is
        # solder-masked copper pour (legal under silkscreen); check exposed grey/silver annular via/TH rings!
        exposed_copper = via_ring if red_bbox_fill > 0.32 else (red_pad | via_ring)
        copper_hit = _dilate_3x3(exposed_copper)
        # Filter out large rectangular package outlines / TH header courtyard frames (`H1/H2/H3/USB1`) and long thin bars
        # so only character-sized silkscreen text strokes overlapping exposed copper trigger bleed findings!
        yellow_text = _filter_silkscreen_text_components(yellow)
        bleed = yellow_text & copper_hit

        # Aggregate bleed into 24x24 pixel cells to filter single anti-aliased edge pixels
        cell = 24
        ny_c, nx_c = h // cell, w // cell
        if ny_c > 0 and nx_c > 0:
            b_grid = bleed[: ny_c * cell, : nx_c * cell].reshape(ny_c, cell, nx_c, cell).sum(axis=(1, 3))
            hot_ys, hot_xs = np.where(b_grid >= 6)
            if len(hot_ys) > 0:
                order = np.argsort(-b_grid[hot_ys, hot_xs])
                top_spots = [
                    [int((hot_xs[i] + 0.5) * cell), int((hot_ys[i] + 0.5) * cell), int(b_grid[hot_ys[i], hot_xs[i]])]
                    for i in order[:6]
                ]
                tot_bleed_px = int(b_grid[hot_ys, hot_xs].sum())
                findings.append(
                    {
                        "code": "PIXEL_SILKSCREEN_BLEED_ON_COPPER",
                        "severity": "warning" if len(hot_ys) >= 3 or tot_bleed_px >= 40 else "info",
                        "domain": "pcb",
                        "designators": [],
                        "message": (
                            f"Detected {len(hot_ys)} hotspot(s) ({tot_bleed_px} px) where bright yellow silkscreen "
                            f"touches exposed red copper pads or via rings in {p.name}."
                        ),
                        "location": [float(top_spots[0][0]), float(top_spots[0][1])],
                        "subcode": "silk_copper_bleed",
                        "auto_fixable": True,
                        "source": "pixel_inspector",
                        "metrics": {
                            "hotspot_count": int(len(hot_ys)),
                            "bleed_pixels": tot_bleed_px,
                            "top_hotspots_xy_px": top_spots,
                            "image_size": [int(w), int(h)],
                        },
                    }
                )

        # Clumped/overlapping yellow silkscreen text blobs (28x28 cells with >42% yellow fill)
        c2 = 28
        ny2, nx2 = h // c2, w // c2
        if ny2 > 0 and nx2 > 0:
            y_grid = yellow[: ny2 * c2, : nx2 * c2].reshape(ny2, c2, nx2, c2).sum(axis=(1, 3))
            clump_thresh = int(0.42 * c2 * c2)
            cy_i, cx_i = np.where(y_grid >= clump_thresh)
            if len(cy_i) > 0:
                order2 = np.argsort(-y_grid[cy_i, cx_i])
                top_clumps = [
                    [int((cx_i[i] + 0.5) * c2), int((cy_i[i] + 0.5) * c2), int(y_grid[cy_i[i], cx_i[i]])]
                    for i in order2[:5]
                ]
                findings.append(
                    {
                        "code": "PIXEL_SILKSCREEN_CLUMP",
                        "severity": "warning",
                        "domain": "pcb",
                        "designators": [],
                        "message": (
                            f"Detected {len(cy_i)} abnormally dense yellow silkscreen clump(s) indicating "
                            f"potential colliding text/graphics in {p.name}."
                        ),
                        "location": [float(top_clumps[0][0]), float(top_clumps[0][1])],
                        "subcode": "silk_clump",
                        "auto_fixable": True,
                        "source": "pixel_inspector",
                        "metrics": {
                            "clump_cells": int(len(cy_i)),
                            "max_cell_yellow_px": int(top_clumps[0][2]),
                            "top_clumps_xy_px": top_clumps,
                        },
                    }
                )

        # 4-quadrant component/copper visual balance inside active board region
        non_bg = (r > 32) | (g > 32) | (b > 32)
        active = yellow | red_pad | via_ring | ((b > 125) & (r < 95))
        ys_nb, xs_nb = np.where(non_bg)
        if len(xs_nb) > 200:
            x0_b, x1_b = int(xs_nb.min()), int(xs_nb.max()) + 1
            y0_b, y1_b = int(ys_nb.min()), int(ys_nb.max()) + 1
            if (x1_b - x0_b) >= 60 and (y1_b - y0_b) >= 60:
                mx, my = (x0_b + x1_b) // 2, (y0_b + y1_b) // 2
                q_dens = {
                    "top_left": float(active[y0_b:my, x0_b:mx].mean()),
                    "top_right": float(active[y0_b:my, mx:x1_b].mean()),
                    "bottom_left": float(active[my:y1_b, x0_b:mx].mean()),
                    "bottom_right": float(active[my:y1_b, mx:x1_b].mean()),
                }
                q_vals = list(q_dens.values())
                q_max, q_min = max(q_vals), min(q_vals)
                ratio = q_max / max(q_min, 1e-4)
                if ratio > 5.0 and (q_max - q_min) > 0.08:
                    findings.append(
                        {
                            "code": "PIXEL_LAYOUT_QUADRANT_IMBALANCE",
                            "severity": "info",
                            "domain": "pcb",
                            "designators": [],
                            "message": (
                                f"Severe 4-quadrant PCB visual density imbalance (max/min ratio {ratio:.1f}x, "
                                f"max={100*q_max:.1f}% vs min={100*q_min:.1f}%) in {p.name}."
                            ),
                            "location": [float(mx), float(my)],
                            "subcode": "quadrant_imbalance",
                            "auto_fixable": False,
                            "source": "pixel_inspector",
                            "metrics": {
                                "ratio": round(ratio, 2),
                                "quadrant_density_pct": {k: round(100.0 * v, 2) for k, v in q_dens.items()},
                                "board_bbox_px": [x0_b, y0_b, x1_b, y1_b],
                            },
                        }
                    )

    else:
        # Schematic pixel inspection (exclude outer 4% border frame + bottom-right titleblock)
        my0, my1 = int(h * 0.04), int(h * 0.96)
        mx0, mx1 = int(w * 0.04), int(w * 0.96)
        ri, gi, bi = r[my0:my1, mx0:mx1], g[my0:my1, mx0:mx1], b[my0:my1, mx0:mx1]
        ih, iw = ri.shape

        # Mask out standard bottom-right drawing titleblock
        title_mask = np.zeros((ih, iw), dtype=bool)
        title_mask[int(ih * 0.84) :, int(iw * 0.68) :] = True

        bg_light = (ri > 232) & (gi > 228) & (bi > 218)
        green_wire = (gi > 95) & ((gi - ri) > 35) & ((gi - bi) > 35) & (~title_mask)
        red_pin = (ri > 110) & ((ri - gi) > 40) & ((ri - bi) > 40) & (~title_mask)
        text_px = (((bi > 110) & ((bi - ri) > 35)) | ((ri < 85) & (gi < 85) & (bi < 115))) & (~green_wire) & (~red_pin) & (~title_mask)

        # Directional wire-through-text stroke intersection:
        # 1) Horizontal wire slicing across text strokes on the SAME scanline (left/right 1px neighbors), OR
        # 2) Vertical >=4px continuous wire segment slicing vertically through text strokes.
        # This avoids false positives on standard net labels seated 1px above a horizontal wire!
        wp = green_wire | red_pin
        wp_pad_h = np.pad(wp, ((0, 0), (1, 1)), mode="constant", constant_values=False)
        horiz_touch = wp_pad_h[:, :-2] | wp_pad_h[:, 1:-1] | wp_pad_h[:, 2:]
        wp_pad_v = np.pad(wp, ((2, 2), (0, 0)), mode="constant", constant_values=False)
        vert_stem = wp_pad_v[:-4, :] & wp_pad_v[1:-3, :] & wp_pad_v[2:-2, :] & wp_pad_v[3:-1, :] & wp_pad_v[4:, :]
        vs_pad = np.pad(vert_stem, ((1, 1), (0, 0)), mode="constant", constant_values=False)
        vert_touch = vs_pad[:-2, :] | vs_pad[1:-1, :] | vs_pad[2:, :]
        coll = text_px & (horiz_touch | vert_touch)

        cell = 32
        ny_c, nx_c = ih // cell, iw // cell
        if ny_c > 0 and nx_c > 0:
            c_grid = coll[: ny_c * cell, : nx_c * cell].reshape(ny_c, cell, nx_c, cell).sum(axis=(1, 3))
            hy, hx = np.where(c_grid >= 10)
            if len(hy) > 0:
                order = np.argsort(-c_grid[hy, hx])
                top_hits = [
                    [int(mx0 + (hx[i] + 0.5) * cell), int(my0 + (hy[i] + 0.5) * cell), int(c_grid[hy[i], hx[i]])]
                    for i in order[:6]
                ]
                tot_coll = int(c_grid[hy, hx].sum())
                findings.append(
                    {
                        "code": "PIXEL_SCH_TEXT_WIRE_COLLISION",
                        "severity": "warning" if len(hy) >= 4 else "info",
                        "domain": "sch",
                        "designators": [],
                        "message": (
                            f"Detected {len(hy)} schematic zone(s) ({tot_coll} px) where label text pixels "
                            f"collide directly with green wires or symbol pins in {p.name}."
                        ),
                        "location": [float(top_hits[0][0]), float(top_hits[0][1])],
                        "subcode": "sch_text_wire_collision",
                        "auto_fixable": True,
                        "source": "pixel_inspector",
                        "metrics": {
                            "collision_zones": int(len(hy)),
                            "collision_pixels": tot_coll,
                            "top_zones_xy_px": top_hits,
                            "image_size": [int(w), int(h)],
                        },
                    }
                )

        # Excessive whitespace / tiny fragmented island ratio
        bg_ratio = float(bg_light[~title_mask].mean()) if np.any(~title_mask) else 1.0
        non_bg_int = (~bg_light) & (~title_mask)
        gc = 64
        ngy, ngx = ih // gc, iw // gc
        occ_ratio = 0.0
        if ngy > 0 and ngx > 0:
            occ_grid = non_bg_int[: ngy * gc, : ngx * gc].reshape(ngy, gc, ngx, gc).sum(axis=(1, 3))
            occ_ratio = float((occ_grid >= 40).mean())
        if bg_ratio > 0.88 and occ_ratio < 0.35:
            findings.append(
                {
                    "code": "PIXEL_SCH_EXCESSIVE_WHITESPACE",
                    "severity": "info",
                    "domain": "sch",
                    "designators": [],
                    "message": (
                        f"Schematic canvas has {100.0 * bg_ratio:.1f}% empty whitespace with only "
                        f"{100.0 * occ_ratio:.1f}% occupied layout tiles (clustered islands) in {p.name}."
                    ),
                    "location": [float(w * 0.5), float(h * 0.5)],
                    "subcode": "sch_whitespace_islands",
                    "auto_fixable": False,
                    "source": "pixel_inspector",
                    "metrics": {
                        "whitespace_pct": round(100.0 * bg_ratio, 2),
                        "occupied_tiles_pct": round(100.0 * occ_ratio, 2),
                        "image_size": [int(w), int(h)],
                    },
                }
            )

    if allow_cloud_vlm:
        findings.extend(_optional_cloud_vlm_inspect(p, dom))

    return findings
