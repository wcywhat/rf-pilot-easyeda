"""PCB placement, fine-pitch pad escape, inner-plane via attachment & chamfer helpers.

Split out of `engine/cross_pkg_upgrade.py`.
"""

from __future__ import annotations

import math
import re
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import (
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from .fixer import _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    commit_route_to_doc_and_patcher,
)


def _comp_pad_bbox(doc: PcbDocument, comp: ComponentPrimitive) -> tuple[float, float, float, float]:
    cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    if not cpads:
        return (comp.x - 30.0, comp.y - 30.0, comp.x + 30.0, comp.y + 30.0)
    geoms = [pad_to_geometry(p) for p in cpads]
    u = unary_union(geoms)
    return u.bounds


def _place_component_collision_free(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    comp: ComponentPrimitive,
    pref_xy: tuple[float, float],
    angle: float,
    occupied: list[Any],
    board_poly: Polygon,
    keepout_poly: Polygon | None,
) -> tuple[float, float]:
    """Place `comp` at `pref_xy` or nearest collision-free 20-mil ring position."""
    # First move to angle so pad geometry reflects desired rotation
    patcher.move_component(comp, pref_xy[0], pref_xy[1], new_angle=angle)
    b0 = _comp_pad_bbox(doc, comp)
    hw = max(25.0, 0.5 * (b0[2] - b0[0]) + 18.0)
    hh = max(25.0, 0.5 * (b0[3] - b0[1]) + 18.0)
    safe_b = board_poly.buffer(-22.0)
    occ_u = unary_union(occupied) if occupied else Polygon()

    def _ok(cx: float, cy: float) -> bool:
        box_g = Polygon([(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)])
        if not safe_b.contains(box_g):
            return False
        if keepout_poly is not None and not keepout_poly.is_empty and box_g.intersects(keepout_poly):
            return False
        if not occ_u.is_empty and box_g.intersects(occ_u):
            return False
        return True

    ax, ay = round(pref_xy[0] / 10.0) * 10.0, round(pref_xy[1] / 10.0) * 10.0
    if _ok(ax, ay):
        patcher.move_component(comp, ax, ay, new_angle=angle)
        occupied.append(Polygon([(ax - hw, ay - hh), (ax + hw, ay - hh), (ax + hw, ay + hh), (ax - hw, ay + hh)]))
        return (ax, ay)

    for dist in range(30, 620, 25):
        for deg in range(0, 360, 22):
            cx = round((ax + dist * math.cos(math.radians(deg))) / 10.0) * 10.0
            cy = round((ay + dist * math.sin(math.radians(deg))) / 10.0) * 10.0
            if _ok(cx, cy):
                patcher.move_component(comp, cx, cy, new_angle=angle)
                occupied.append(Polygon([(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]))
                return (cx, cy)

    # Fallback: keep preferred xy
    occupied.append(Polygon([(ax - hw, ay - hh), (ax + hw, ay - hh), (ax + hw, ay + hh), (ax - hw, ay + hh)]))
    return (ax, ay)


def _fine_pitch_pad_outward_normal(
    pad: PadPrimitive,
    comp_all_pads: list[PadPrimitive],
    comp: ComponentPrimitive,
) -> tuple[float, float, float, float] | None:
    """Return `(nx, ny, pad_minor, pad_along_normal)` for a fine-pitch peripheral SMD pad, or `None` if interior/broad."""
    b = pad_to_geometry(pad).bounds
    bw = float(b[2] - b[0])
    bh = float(b[3] - b[1])
    p_minor = min(bw, bh)
    if p_minor > 15.5 or p_minor <= 0.1:
        return None
    if comp_all_pads:
        cx = sum(p.center_x for p in comp_all_pads) / len(comp_all_pads)
        cy = sum(p.center_y for p in comp_all_pads) / len(comp_all_pads)
    else:
        cx, cy = comp.x, comp.y
    dx_c, dy_c = pad.center_x - cx, pad.center_y - cy
    if math.hypot(dx_c, dy_c) < 12.0:
        return None
    if bw > bh + 2.0:
        nx = 1.0 if dx_c >= 0 else -1.0
        return (nx, 0.0, p_minor, bw)
    if bh > bw + 2.0:
        ny = 1.0 if dy_c >= 0 else -1.0
        return (0.0, ny, p_minor, bh)
    if abs(dx_c) >= abs(dy_c):
        return (1.0 if dx_c >= 0 else -1.0, 0.0, p_minor, bw)
    return (0.0, 1.0 if dy_c >= 0 else -1.0, p_minor, bh)


def _fine_pitch_neighbor_escape_runways(
    doc: PcbDocument,
    exclude_net_upper: str,
    via_dia_mil: float,
) -> tuple[list[Any], list[Any]]:
    """Return `(via_center_keepouts, trace_axis_keepouts)` protecting foreign fine-pitch SMD pad escape lanes."""
    via_runways: list[Any] = []
    axis_runways: list[Any] = []
    for comp in doc.components.values():
        all_cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
        cpads = [p for p in all_cpads if p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        for q in cpads:
            qnet = (q.net_name or "").strip().upper()
            if not qnet or qnet in (exclude_net_upper, "GND", "3V3"):
                continue
            info = _fine_pitch_pad_outward_normal(q, all_cpads, comp)
            if info is None:
                continue
            nx, ny, _, p_along = info
            tip_d = 0.5 * p_along
            reach_via = tip_d + 25.0
            reach_axis = tip_d + 24.0
            ls_via = LineString([(q.center_x, q.center_y), (q.center_x + nx * reach_via, q.center_y + ny * reach_via)])
            via_runways.append(ls_via.buffer(via_dia_mil / 2.0 + 6.8))
            ls_axis = LineString(
                [
                    (q.center_x + nx * (tip_d + 2.0), q.center_y + ny * (tip_d + 2.0)),
                    (q.center_x + nx * reach_axis, q.center_y + ny * reach_axis),
                ]
            )
            axis_runways.append(ls_axis.buffer(1.0))
    return via_runways, axis_runways


def _build_fine_pitch_escape_reservations(
    doc: PcbDocument,
    board_poly: Polygon,
    active_signal_nets: set[str],
    *,
    only_pad_ids: set[str] | None = None,
    reach_past_tip_mil: float = 25.5,
    reserve_opposite_via_portal: bool = False,
) -> dict[str, list[str]]:
    """Insert temporary in-memory `LinePrimitive` pad-front escape sentinels into `doc.lines` (never written to patcher)."""
    by_net_upper: dict[str, list[str]] = {}
    safe_board = board_poly.buffer(-14.0) if not board_poly.is_empty else Polygon()
    all_pad_geoms = [pad_to_geometry(p).buffer(2.5) for p in doc.pads.values()]
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                all_pad_geoms.append(fg.buffer(4.0))
    pad_slot_union = unary_union(all_pad_geoms) if all_pad_geoms else Polygon()

    for comp in doc.components.values():
        des_u = (comp.designator or "").strip().upper()
        # Apply exclusively to multi-pin ICs (U1, U2, U3...), never USB1/connectors/switches/headers
        if not re.match(r"^U\d+$", des_u):
            continue
        all_cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
        cpads = [p for p in all_cpads if p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        for p in cpads:
            if only_pad_ids is not None and p.id not in only_pad_ids:
                continue
            pnet = (p.net_name or "").strip()
            pnet_u = pnet.upper()
            if not pnet or pnet_u not in active_signal_nets:
                continue
            info = _fine_pitch_pad_outward_normal(p, all_cpads, comp)
            if info is None:
                continue
            nx, ny, _, p_along = info
            tip_d = 0.5 * p_along
            sx = round(p.center_x + nx * (tip_d + 3.5), 3)
            sy = round(p.center_y + ny * (tip_d + 3.5), 3)
            reach_cands = (reach_past_tip_mil, 28.5, 25.5, 19.5) if reach_past_tip_mil > 25.6 else (reach_past_tip_mil, 19.5)
            chosen_end: tuple[float, float] | None = None
            for r_try in reach_cands:
                ex_t = round(p.center_x + nx * (tip_d + r_try), 3)
                ey_t = round(p.center_y + ny * (tip_d + r_try), 3)
                ls = LineString([(sx, sy), (ex_t, ey_t)])
                if not safe_board.is_empty and not safe_board.contains(ls):
                    continue
                if not pad_slot_union.is_empty and ls.intersects(pad_slot_union):
                    continue
                chosen_end = (ex_t, ey_t)
                break
            if chosen_end is None:
                continue
            ex, ey = chosen_end
            rid = f"__RESERVE_ESCAPE_{p.id}"
            doc.lines[rid] = LinePrimitive(
                id=rid,
                ticket=-1,
                net_name=pnet,
                layer_id=p.layer_id,
                start_x=sx,
                start_y=sy,
                end_x=ex,
                end_y=ey,
                width=0.6,
                locked=False,
            )
            by_net_upper.setdefault(pnet_u, []).append(rid)
            if reserve_opposite_via_portal and p.layer_id in (1, 2):
                opp_lid = 3 - p.layer_id
                px0 = round(ex - nx * 7.0, 3)
                py0 = round(ey - ny * 7.0, 3)
                opp_ls = LineString([(px0, py0), (ex, ey)])
                if pad_slot_union.is_empty or not opp_ls.intersects(pad_slot_union):
                    rid_opp = f"__RESERVE_ESCAPE_OPP_{p.id}"
                    doc.lines[rid_opp] = LinePrimitive(
                        id=rid_opp, ticket=-1, net_name=pnet, layer_id=opp_lid,
                        start_x=px0, start_y=py0, end_x=ex, end_y=ey, width=10.0, locked=False,
                    )
                    by_net_upper[pnet_u].append(rid_opp)
    return by_net_upper


def _find_ultra_tight_pitch_ic_nets(doc: PcbDocument, gap_threshold_mil: float = 10.5) -> tuple[float, set[str]]:
    """Return `(min_adj_pad_gap_mil, nets_touching_tight_ic_upper)` across multi-pin ICs (`U1`, `U2`, ...)."""
    min_gap = 999.0
    tight_nets: set[str] = set()
    for comp in doc.components.values():
        if not re.match(r"^U\d+$", (comp.designator or "").strip().upper()):
            continue
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        geoms = [pad_to_geometry(p) for p in cpads]
        comp_min = 999.0
        for i in range(len(cpads)):
            for j in range(i + 1, len(cpads)):
                if math.hypot(cpads[i].center_x - cpads[j].center_x, cpads[i].center_y - cpads[j].center_y) > 40.0:
                    continue
                d = float(geoms[i].distance(geoms[j]))
                if 0.5 < d < comp_min:
                    comp_min = d
        if comp_min < min_gap:
            min_gap = comp_min
        if comp_min < gap_threshold_mil:
            for p in cpads:
                if p.net_name:
                    tight_nets.add(p.net_name.strip().upper())
    return min_gap, tight_nets


def _attach_smd_pads_to_inner_plane(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    router: PhysicsAwareAStarRouter,
    net_name: str,
    plane_layer: int,
    *,
    via_hole_mil: float = 12.0,
    via_dia_mil: float = 22.0,
    stub_width_mil: float = 10.0,
    min_pad_clr_mil: float = 6.05,
    only_comp_ids: set[str] | None = None,
) -> dict[str, Any]:
    """Attach every SMD pad of `net_name` directly to its solid inner plane via short stub + NORMAL via."""
    plane_geom = parse_complex_polygon(
        next((p.path for p in doc.pours.values() if p.layer_id == plane_layer and p.net_name.upper() == net_name.upper()), [])
    )
    if plane_geom is None or plane_geom.is_empty:
        return {"connected": 0, "unconnected": []}

    plane_safe = plane_geom.buffer(-16.0)
    obs_layers = sorted(set(router.routing_layers) | {plane_layer})
    comps_sorted_by_id_len = sorted(doc.components.values(), key=lambda c: len(c.id), reverse=True)
    pad_owner_map: dict[str, str] = {}
    smd_pads: list[PadPrimitive] = []
    for p in doc.pads.values():
        if p.net_name.strip().upper() != net_name.strip().upper() or p.layer_id not in (1, 2):
            continue
        cid = next((c.id for c in comps_sorted_by_id_len if pad_belongs_to_comp_id(p.id, c.id)), p.id)
        if only_comp_ids is not None and cid not in only_comp_ids:
            continue
        pad_owner_map[p.id] = cid
        smd_pads.append(p)

    by_comp_num: dict[tuple[str, str], list[PadPrimitive]] = {}
    for p in smd_pads:
        by_comp_num.setdefault((pad_owner_map[p.id], p.num), []).append(p)

    connected = 0
    unconnected: list[str] = []
    via_keepout_geoms: list[Any] = [
        pad_to_geometry(p).buffer(via_dia_mil / 2.0 + 5.0)
        for p in doc.pads.values()
        if p.layer_id in (1, 2)
    ]
    for p in doc.pads.values():
        if p.layer_id == 12:
            via_keepout_geoms.append(pad_to_geometry(p).buffer(via_dia_mil / 2.0 + 15.0))
    neighbor_via_runways, neighbor_axis_runways = _fine_pitch_neighbor_escape_runways(
        doc, net_name.strip().upper(), via_dia_mil
    )
    via_keepout_geoms.extend(neighbor_via_runways)
    neighbor_axis_no_go = unary_union(neighbor_axis_runways) if neighbor_axis_runways else Polygon()
    slot_geoms: list[Any] = []
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                slot_geoms.append(fg)
                via_keepout_geoms.append(fg.buffer(via_dia_mil / 2.0 + 14.0))
    all_via_no_go = unary_union(via_keepout_geoms) if via_keepout_geoms else Polygon()
    slot_stub_no_go = unary_union([g.buffer(stub_width_mil / 2.0 + 14.0) for g in slot_geoms]) if slot_geoms else Polygon()

    for (_, pnum), grp in by_comp_num.items():
        if len(grp) > 1:
            grp_sorted = sorted(grp, key=lambda p: (round(p.center_y, 1), round(p.center_x, 1)))
            bridged_all = True
            for i in range(len(grp_sorted) - 1):
                pb = grp_sorted[i + 1]
                nearest = min(grp_sorted[: i + 1], key=lambda q: math.hypot(q.center_x - pb.center_x, q.center_y - pb.center_y))
                span_d = math.hypot(nearest.center_x - pb.center_x, nearest.center_y - pb.center_y)
                if nearest.layer_id != pb.layer_id or span_d > 95.0:
                    bridged_all = False
                    continue
                f_obs_grp = _build_foreign_obstacles(doc, {net_name}, pb.layer_id)
                seg_g = LineString([(nearest.center_x, nearest.center_y), (pb.center_x, pb.center_y)]).buffer(7.0 + min_pad_clr_mil)
                if f_obs_grp is not None and not f_obs_grp.is_empty and seg_g.intersects(f_obs_grp):
                    bridged_all = False
                    continue
                commit_route_to_doc_and_patcher(
                    doc,
                    patcher,
                    {
                        "segments": [
                            {
                                "net": net_name,
                                "layer": pb.layer_id,
                                "start_x": round(nearest.center_x, 3),
                                "start_y": round(nearest.center_y, 3),
                                "end_x": round(pb.center_x, 3),
                                "end_y": round(pb.center_y, 3),
                                "width_mil": 14.0,
                            }
                        ],
                        "vias": [],
                    },
                )
            anchor_pads = [grp_sorted[0], grp_sorted[-1]] if bridged_all else list(grp_sorted)
        else:
            anchor_pads = [grp[0]]

        for pad in anchor_pads:
            gxy = (pad.center_x, pad.center_y)
            dp_info = pad.default_pad or {}
            pw = float(dp_info.get("width", 20.0) or 20.0)
            ph = float(dp_info.get("height", 20.0) or 20.0)
            pad_minor = min(pw, ph)
            pad_major = max(pw, ph)
            eff_stub_w = max(6.2, min(stub_width_mil, round(pad_minor * 0.84, 2)))
            owner_comp = next((c for c in doc.components.values() if pad_belongs_to_comp_id(pad.id, c.id)), None)
            out_deg: float | None = None
            if owner_comp is not None:
                dx_o, dy_o = gxy[0] - owner_comp.x, gxy[1] - owner_comp.y
                if abs(dx_o) > 2.0 or abs(dy_o) > 2.0:
                    if abs(dx_o) >= abs(dy_o):
                        out_deg = 0.0 if dx_o >= 0 else 180.0
                    else:
                        out_deg = 90.0 if dy_o >= 0 else 270.0
            base_degs = [0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0, 22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5]
            is_fine_ic_pad = (
                pad_minor <= 13.0
                and owner_comp is not None
                and bool(re.match(r"^U\d+$", (owner_comp.designator or "").strip().upper()))
            )
            if is_fine_ic_pad and out_deg is not None:
                ordered_degs = [out_deg]
            else:
                ordered_degs = ([out_deg] + [d for d in base_degs if d != out_deg]) if out_deg is not None else base_degs

            f_obs_pad = _build_foreign_obstacles(doc, {net_name}, pad.layer_id)
            f_obs_all = [_build_foreign_obstacles(doc, {net_name}, lid) for lid in obs_layers]
            placed = False

            # Defer fine-pitch (<=0.5mm / pad_minor <= 13.0 mil) IC supply pads until AFTER adjacent signal pads escape,
            # then tie them to the solid inner power plane or adjacent decoupling cap via so they never pinch neighbor signals!
            if not is_ground_net_name(net_name) and is_fine_ic_pad:
                unconnected.append(f"{pad.id}(pin {pad.num})")
                continue

            # Pass A: Single straight segment from pad center to via
            for dist in (28.0, 36.0, 46.0, 52.0, 58.0, 64.0, 72.0, 88.0, 106.0, 126.0, 148.0):
                for deg in ordered_degs:
                    vx = round(gxy[0] + dist * math.cos(math.radians(deg)), 2)
                    vy = round(gxy[1] + dist * math.sin(math.radians(deg)), 2)
                    pt = Point(vx, vy)
                    if not plane_safe.contains(pt):
                        continue
                    if not all_via_no_go.is_empty and pt.intersects(all_via_no_go):
                        continue
                    vdisc = pt.buffer(via_dia_mil / 2.0 + min_pad_clr_mil + 0.5)
                    stub_line = LineString([gxy, (vx, vy)])
                    if not neighbor_axis_no_go.is_empty and stub_line.buffer(eff_stub_w / 2.0 + 4.2).intersects(neighbor_axis_no_go):
                        continue
                    stub = stub_line.buffer(eff_stub_w / 2.0 + min_pad_clr_mil)
                    if not slot_stub_no_go.is_empty and stub_line.intersects(slot_stub_no_go):
                        continue
                    if not f_obs_pad.is_empty and stub.intersects(f_obs_pad):
                        continue
                    if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                        continue
                    if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < via_dia_mil + 13.0 for ev in doc.vias.values()):
                        continue
                    segs_to_commit: list[dict[str, Any]]
                    # Avoid skinny >55 mil power neckdown stubs on fine-pitch rails: widen open-space tail to `stub_width_mil`
                    if dist >= 58.0 and eff_stub_w < stub_width_mil - 1.0:
                        neck_d = min(29.0, 0.5 * pad_major + 15.0)
                        mx = round(gxy[0] + neck_d * math.cos(math.radians(deg)), 3)
                        my = round(gxy[1] + neck_d * math.sin(math.radians(deg)), 3)
                        tail_ls = LineString([(mx, my), (vx, vy)])
                        wide_w = stub_width_mil if (f_obs_pad.is_empty or not tail_ls.buffer(stub_width_mil / 2.0 + 6.05).intersects(f_obs_pad)) else eff_stub_w
                        segs_to_commit = [
                            {"net": net_name, "layer": pad.layer_id, "start_x": round(gxy[0], 3), "start_y": round(gxy[1], 3), "end_x": mx, "end_y": my, "width_mil": eff_stub_w},
                            {"net": net_name, "layer": pad.layer_id, "start_x": mx, "start_y": my, "end_x": vx, "end_y": vy, "width_mil": wide_w},
                        ]
                    else:
                        segs_to_commit = [
                            {
                                "net": net_name,
                                "layer": pad.layer_id,
                                "start_x": round(gxy[0], 3),
                                "start_y": round(gxy[1], 3),
                                "end_x": vx,
                                "end_y": vy,
                                "width_mil": eff_stub_w,
                            }
                        ]
                    commit_route_to_doc_and_patcher(
                        doc,
                        patcher,
                        {
                            "segments": segs_to_commit,
                            "vias": [{"net": net_name, "x": vx, "y": vy, "hole_mil": via_hole_mil, "diameter_mil": via_dia_mil}],
                        },
                    )
                    connected += 1
                    placed = True
                    break
                if placed:
                    break

            # Pass B: 2-segment radial-stem + 45° fanout dogleg for 0.5mm+ pads (skip sideways doglegs on <=0.45mm supply pads
            # where sideways 45° stubs slice across adjacent 15.75-mil signal pins; those tie cleanly to their decoupling cap via!)
            if not placed and out_deg is not None and (10.5 < pad_minor <= 15.5 or (net_name.strip().upper() == "GND" and pad_minor <= 15.5)):
                for stem_d in (round(min(23.5, 0.5 * pad_major + 10.0), 2), 38.0):
                    ex = round(gxy[0] + stem_d * math.cos(math.radians(out_deg)), 2)
                    ey = round(gxy[1] + stem_d * math.sin(math.radians(out_deg)), 2)
                    for fan_dist in (36.0, 48.0, 62.0, 80.0, 98.0):
                        for delta_deg in (0.0, 30.0, -30.0, 45.0, -45.0, 65.0, -65.0):
                            fdeg = (out_deg + delta_deg) % 360.0
                            vx = round(ex + fan_dist * math.cos(math.radians(fdeg)), 2)
                            vy = round(ey + fan_dist * math.sin(math.radians(fdeg)), 2)
                            pt = Point(vx, vy)
                            if not plane_safe.contains(pt):
                                continue
                            if not all_via_no_go.is_empty and pt.intersects(all_via_no_go):
                                continue
                            vdisc = pt.buffer(via_dia_mil / 2.0 + min_pad_clr_mil + 0.5)
                            dog_ls = LineString([gxy, (ex, ey), (vx, vy)])
                            dog_tail = LineString([(ex, ey), (vx, vy)])
                            if not neighbor_axis_no_go.is_empty and dog_ls.buffer(eff_stub_w / 2.0 + 4.2).intersects(neighbor_axis_no_go):
                                continue
                            if not slot_stub_no_go.is_empty and dog_ls.intersects(slot_stub_no_go):
                                continue
                            if not f_obs_pad.is_empty and dog_ls.buffer(eff_stub_w / 2.0 + min_pad_clr_mil).intersects(f_obs_pad):
                                continue
                            if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                                continue
                            if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < via_dia_mil + 12.5 for ev in doc.vias.values()):
                                continue
                            seg2_w = (
                                stub_width_mil
                                if (
                                    stub_width_mil > eff_stub_w
                                    and (f_obs_pad.is_empty or not dog_tail.buffer(stub_width_mil / 2.0 + min_pad_clr_mil).intersects(f_obs_pad))
                                    and (neighbor_axis_no_go.is_empty or not dog_tail.buffer(stub_width_mil / 2.0 + 4.2).intersects(neighbor_axis_no_go))
                                )
                                else eff_stub_w
                            )
                            segs_b: list[dict[str, Any]] = [
                                {"net": net_name, "layer": pad.layer_id, "start_x": round(gxy[0], 3), "start_y": round(gxy[1], 3), "end_x": ex, "end_y": ey, "width_mil": eff_stub_w}
                            ]
                            # When stem_d > 25 or fan_dist > 62 could exceed pi_emc's 25-mil/65-mil short-fanout exemption at skinny width,
                            # step clear of fine-pitch pads and widen the open-space tail to `stub_width_mil` (>= 15 mil)!
                            if seg2_w < stub_width_mil - 0.5 and (stem_d > 24.5 or fan_dist > 62.0):
                                step_clear = min(22.0, fan_dist * 0.45)
                                mx2 = round(ex + step_clear * math.cos(math.radians(fdeg)), 3)
                                my2 = round(ey + step_clear * math.sin(math.radians(fdeg)), 3)
                                outer_tail = LineString([(mx2, my2), (vx, vy)])
                                outer_w = stub_width_mil if (f_obs_pad.is_empty or not outer_tail.buffer(stub_width_mil / 2.0 + min_pad_clr_mil).intersects(f_obs_pad)) else eff_stub_w
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": ex, "start_y": ey, "end_x": mx2, "end_y": my2, "width_mil": eff_stub_w})
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": mx2, "start_y": my2, "end_x": vx, "end_y": vy, "width_mil": outer_w})
                            else:
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": ex, "start_y": ey, "end_x": vx, "end_y": vy, "width_mil": seg2_w})
                            commit_route_to_doc_and_patcher(
                                doc,
                                patcher,
                                {
                                    "segments": segs_b,
                                    "vias": [{"net": net_name, "x": vx, "y": vy, "hole_mil": via_hole_mil, "diameter_mil": via_dia_mil}],
                                },
                            )
                            connected += 1
                            placed = True
                            break
                        if placed:
                            break
                    if placed:
                        break
            if not placed:
                # Enclosed QFN central thermal EPAD fallback: tie straight inward from any same-component perimeter same-net pad,
                # or escape diagonally through a 45° QFN corner gap!
                if owner_comp is not None and math.hypot(gxy[0] - owner_comp.x, gxy[1] - owner_comp.y) < 15.0:
                    same_comp_peers = [
                        q
                        for q in smd_pads
                        if q.id != pad.id
                        and pad_belongs_to_comp_id(q.id, owner_comp.id)
                        and q.layer_id == pad.layer_id
                        and math.hypot(q.center_x - owner_comp.x, q.center_y - owner_comp.y) > 25.0
                    ]
                    for peer in same_comp_peers:
                        tie_ls = LineString([(peer.center_x, peer.center_y), gxy])
                        if f_obs_pad.is_empty or not tie_ls.buffer(6.5 / 2.0 + 6.05).intersects(f_obs_pad):
                            commit_route_to_doc_and_patcher(
                                doc,
                                patcher,
                                {
                                    "segments": [
                                        {
                                            "net": net_name,
                                            "layer": pad.layer_id,
                                            "start_x": round(peer.center_x, 3),
                                            "start_y": round(peer.center_y, 3),
                                            "end_x": round(gxy[0], 3),
                                            "end_y": round(gxy[1], 3),
                                            "width_mil": 6.5,
                                        }
                                    ],
                                    "vias": [],
                                },
                            )
                            connected += 1
                            placed = True
                            break
                if not placed:
                    unconnected.append(f"{pad.id}(pin {pad.num})")

    return {"connected": connected, "unconnected": unconnected}


def _chamfer_diff_sharp_corners_safe(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_names: list[str],
    *,
    chamfer_mil: float = 8.0,
    min_clearance_mil: float = 6.0,
) -> int:
    """Safely replace unobstructed ~90° corners on routed differential rails with 45° chamfers."""
    from .analyzer import detect_sharp_corners

    chamfered = 0
    for net in net_names:
        net_lines = [l for l in doc.lines.values() if l.net_name == net]
        corners = detect_sharp_corners(net_lines)
        if not corners:
            continue
        for c in corners:
            vx, vy = c.vertex
            # Find the exact 2 lines meeting at `c.vertex` on the same layer
            touching = [
                l
                for l in list(doc.lines.values())
                if l.net_name == net
                and (
                    math.hypot(l.start_x - vx, l.start_y - vy) < 0.8
                    or math.hypot(l.end_x - vx, l.end_y - vy) < 0.8
                )
            ]
            if len(touching) != 2 or touching[0].layer_id != touching[1].layer_id:
                continue
            la, lb = touching
            # Do not chamfer right inside a pad center (keep pad exit clean)
            if any(math.hypot(p.center_x - vx, p.center_y - vy) < 10.0 for p in doc.pads.values()):
                continue
            oa = (la.end_x, la.end_y) if math.hypot(la.start_x - vx, la.start_y - vy) < 0.8 else (la.start_x, la.start_y)
            ob = (lb.end_x, lb.end_y) if math.hypot(lb.start_x - vx, lb.start_y - vy) < 0.8 else (lb.start_x, lb.start_y)
            len_a = math.hypot(oa[0] - vx, oa[1] - vy)
            len_b = math.hypot(ob[0] - vx, ob[1] - vy)
            cd = min(chamfer_mil, 0.35 * len_a, 0.35 * len_b)
            if cd < 3.5:
                continue
            pa = (round(vx + (oa[0] - vx) / len_a * cd, 3), round(vy + (oa[1] - vy) / len_a * cd, 3))
            pb = (round(vx + (ob[0] - vx) / len_b * cd, 3), round(vy + (ob[1] - vy) / len_b * cd, 3))
            diag_ls = LineString([pa, pb])
            w = max(la.width, lb.width)
            f_obs = _build_foreign_obstacles(doc, {net}, la.layer_id)
            if f_obs is not None and not f_obs.is_empty and diag_ls.buffer(w / 2.0 + min_clearance_mil + 0.5).intersects(f_obs):
                continue
            # Atomically replace la + lb with shortened segments + 45° diagonal
            patcher.delete_line(la.id)
            patcher.delete_line(lb.id)
            doc.lines.pop(la.id, None)
            doc.lines.pop(lb.id, None)
            commit_route_to_doc_and_patcher(
                doc,
                patcher,
                {
                    "segments": [
                        {"net": net, "layer": la.layer_id, "start_x": oa[0], "start_y": oa[1], "end_x": pa[0], "end_y": pa[1], "width_mil": la.width},
                        {"net": net, "layer": la.layer_id, "start_x": pa[0], "start_y": pa[1], "end_x": pb[0], "end_y": pb[1], "width_mil": w},
                        {"net": net, "layer": lb.layer_id, "start_x": pb[0], "start_y": pb[1], "end_x": ob[0], "end_y": ob[1], "width_mil": lb.width},
                    ],
                    "vias": [],
                },
            )
            chamfered += 1
    return chamfered


def _mcu_pin_outward_target(
    doc: PcbDocument,
    mcu_comp: ComponentPrimitive,
    mcu_bbox: tuple[float, float, float, float],
    pin_a: str,
    offset_mil: float,
    *,
    pin_b: str | None = None,
    tangent_shift_mil: float = 0.0,
) -> tuple[tuple[float, float], float]:
    """Compute an outward courtyard coordinate & angle adjacent to `pin_a` (or midpoint of `pin_a`/`pin_b`)."""
    pads_a = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(pin_a)]
    pads_b = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(pin_b)] if pin_b else []
    if not pads_a:
        return ((round(mcu_bbox[0] - offset_mil, 1), round(mcu_comp.y, 1)), 90.0)
    pa = pads_a[0]
    px = 0.5 * (pa.center_x + pads_b[0].center_x) if pads_b else pa.center_x
    py = 0.5 * (pa.center_y + pads_b[0].center_y) if pads_b else pa.center_y

    d_left = abs(px - mcu_bbox[0])
    d_right = abs(mcu_bbox[2] - px)
    d_bot = abs(py - mcu_bbox[1])
    d_top = abs(mcu_bbox[3] - py)
    m_edge = min(d_left, d_right, d_bot, d_top)
    if m_edge == d_left:
        nx, ny, ang = -1.0, 0.0, 90.0
    elif m_edge == d_right:
        nx, ny, ang = 1.0, 0.0, 90.0
    elif m_edge == d_bot:
        nx, ny, ang = 0.0, -1.0, 0.0
    else:
        nx, ny, ang = 0.0, 1.0, 0.0
    tx, ty = -ny, nx
    return (
        (round(px + nx * offset_mil + tx * tangent_shift_mil, 1), round(py + ny * offset_mil + ty * tangent_shift_mil, 1)),
        ang,
    )
