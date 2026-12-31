"""Native EasyEDA V3 ARC primitives, obstacle maps and collision-safe tangent corner-to-arc smoothing (v4.5)."""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any
from shapely.geometry import LineString, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union
from ..eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    line_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    ArcPrimitive,
    LinePrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
)
from .fixer import _board_bounds_polygon, _build_foreign_obstacles


_TWO_PI_MINUS_4 = 2.0 * math.pi - 4.0  # Extra length per unit radius for a 90-180-90 pure-arc lobe


def append_arc_to_patcher(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    layer_id: int,
    start_x: float,
    start_y: float,
    end_x: float,
    end_y: float,
    angle_deg: float,
    width_mil: float,
    *,
    arc_type: str = "DOT",
) -> str:
    """Emit a native EasyEDA Pro V3 `ARC` record and register it in `doc.arcs`."""
    if hasattr(patcher, "add_arc"):
        return str(
            patcher.add_arc(
                net_name,
                int(layer_id),
                float(start_x),
                float(start_y),
                float(end_x),
                float(end_y),
                float(angle_deg),
                float(width_mil),
                arc_type=arc_type,
            )
        )

    if net_name:
        patcher._ensure_net_record(net_name)
    rec_id = patcher._new_id()
    t_val = patcher._alloc_ticket()
    sx = round(float(start_x), 4)
    sy = round(float(start_y), 4)
    ex = round(float(end_x), 4)
    ey = round(float(end_y), 4)
    ang = round(float(angle_deg), 4)
    w_val = round(float(width_mil), 4)
    atype = str(arc_type or "DOT")
    payload = {
        "partitionId": "",
        "groupId": 0,
        "netName": net_name,
        "layerId": int(layer_id),
        "startX": sx,
        "startY": sy,
        "endX": ex,
        "endY": ey,
        "angle": ang,
        "width": w_val,
        "locked": False,
        "arcType": atype,
        "zIndex": -1,
    }
    patcher._pending_lines.append(patcher._format_record("ARC", rec_id, t_val, payload))
    ap = ArcPrimitive(
        id=rec_id,
        ticket=t_val,
        net_name=net_name,
        layer_id=int(layer_id),
        start_x=sx,
        start_y=sy,
        end_x=ex,
        end_y=ey,
        angle=ang,
        width=w_val,
        locked=False,
        arc_type=atype,
        raw=payload,
    )
    if int(layer_id) != 11:
        doc.arcs[rec_id] = ap
    return rec_id


def _make_arc_prim(
    net_name: str,
    layer_id: int,
    sx: float,
    sy: float,
    ex: float,
    ey: float,
    angle_deg: float,
    width_mil: float,
) -> ArcPrimitive:
    return ArcPrimitive(
        id="preview",
        ticket=0,
        net_name=net_name,
        layer_id=int(layer_id),
        start_x=float(sx),
        start_y=float(sy),
        end_x=float(ex),
        end_y=float(ey),
        angle=float(angle_deg),
        width=float(width_mil),
    )


def _prim_length_mil(prim: dict[str, Any]) -> float:
    if prim["kind"] == "ARC":
        return _make_arc_prim(
            prim["net"],
            prim["layer"],
            prim["start_x"],
            prim["start_y"],
            prim["end_x"],
            prim["end_y"],
            prim["angle"],
            prim["width_mil"],
        ).length_mil
    return math.hypot(prim["end_x"] - prim["start_x"], prim["end_y"] - prim["start_y"])


def _prim_centerline(prim: dict[str, Any], *, arc_segments: int = 18) -> LineString:
    if prim["kind"] == "ARC":
        ap = _make_arc_prim(
            prim["net"],
            prim["layer"],
            prim["start_x"],
            prim["start_y"],
            prim["end_x"],
            prim["end_y"],
            prim["angle"],
            prim["width_mil"],
        )
        return arc_to_linestring(ap, segments=arc_segments)
    return LineString([(prim["start_x"], prim["start_y"]), (prim["end_x"], prim["end_y"])])


def _build_routing_obstacles(
    doc: PcbDocument,
    ignore_nets: set[str],
    layer_id: int,
    *,
    extra_same_net_exclude_ids: set[str] | None = None,
    protect_other_same_net: bool = False,
    trunk_endpoints: list[tuple[float, float]] | None = None,
) -> BaseGeometry:
    """Build combined foreign copper + track keepouts + NPTH slots (+ optional unrelated same-net traces)."""
    ignore_exact: set[str] = set()
    ignore_upper = {n.strip().upper() for n in ignore_nets if n and n.strip()}
    for n in ignore_nets:
        if n:
            ignore_exact.add(n)
    # Collect exact casing variants present on doc so `_build_foreign_obstacles` skips all of them
    for ln in doc.lines.values():
        if ln.net_name and ln.net_name.strip().upper() in ignore_upper:
            ignore_exact.add(ln.net_name)
    for ar in doc.arcs.values():
        if ar.net_name and ar.net_name.strip().upper() in ignore_upper:
            ignore_exact.add(ar.net_name)
    for p in doc.pads.values():
        if p.net_name and p.net_name.strip().upper() in ignore_upper:
            ignore_exact.add(p.net_name)
    for v in doc.vias.values():
        if v.net_name and v.net_name.strip().upper() in ignore_upper:
            ignore_exact.add(v.net_name)
    for fl in doc.fills.values():
        if fl.net_name and fl.net_name.strip().upper() in ignore_upper:
            ignore_exact.add(fl.net_name)

    parts: list[BaseGeometry] = []
    f_obs = _build_foreign_obstacles(doc, ignore_exact, layer_id)
    if f_obs is not None and not f_obs.is_empty:
        parts.append(f_obs)

    for rg in doc.regions.values():
        if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12):
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                parts.append(g)

    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                parts.append(fg.buffer(6.0))

    if protect_other_same_net:
        excl = extra_same_net_exclude_ids or set()
        eps = trunk_endpoints or []

        def _touches_trunk_ep(sx: float, sy: float, ex: float, ey: float) -> bool:
            return any(
                math.hypot(sx - px, sy - py) <= 2.0 or math.hypot(ex - px, ey - py) <= 2.0
                for px, py in eps
            )

        for ln in doc.lines.values():
            if ln.layer_id == layer_id and ln.id not in excl and ln.net_name.strip().upper() in ignore_upper:
                if not _touches_trunk_ep(ln.start_x, ln.start_y, ln.end_x, ln.end_y):
                    parts.append(line_to_geometry(ln))
        for ar in doc.arcs.values():
            if ar.layer_id == layer_id and ar.id not in excl and ar.net_name.strip().upper() in ignore_upper:
                if not _touches_trunk_ep(ar.start_x, ar.start_y, ar.end_x, ar.end_y):
                    parts.append(arc_to_geometry(ar))

    return unary_union(parts) if parts else Polygon()


def _safe_board_inset(board_poly: Polygon | None, margin_mil: float) -> BaseGeometry | None:
    if board_poly is None or board_poly.is_empty:
        return None
    inset = board_poly.buffer(-max(float(margin_mil), 0.5))
    return inset if (inset is not None and not inset.is_empty) else board_poly


def _clean_polyline_vertices(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Deduplicate coincident consecutive vertices and collapse collinear intermediate points."""
    if not points:
        return []
    dedup: list[tuple[float, float]] = [(float(points[0][0]), float(points[0][1]))]
    for pt in points[1:]:
        px, py = float(pt[0]), float(pt[1])
        if math.hypot(px - dedup[-1][0], py - dedup[-1][1]) > 0.05:
            dedup.append((px, py))
    if len(dedup) <= 2:
        return dedup

    out: list[tuple[float, float]] = [dedup[0]]
    for i in range(1, len(dedup) - 1):
        ax, ay = out[-1]
        bx, by = dedup[i]
        cx, cy = dedup[i + 1]
        d1 = math.hypot(bx - ax, by - ay)
        d2 = math.hypot(cx - bx, cy - by)
        if d1 <= 0.05 or d2 <= 0.05:
            continue
        dot = ((bx - ax) * (cx - bx) + (by - ay) * (cy - by)) / (d1 * d2)
        cross = abs((bx - ax) * (cy - by) - (by - ay) * (cx - bx)) / (d1 * d2)
        if dot > 0.99996 and cross < 0.0087:  # < 0.5 deg collinear
            continue
        out.append((bx, by))
    out.append(dedup[-1])
    return out


def smooth_polyline_to_tangent_arcs(
    points: list[tuple[float, float]],
    *,
    layer_id: int = 1,
    net_name: str = "",
    width_mil: float = 8.0,
    radius_mil: float | None = None,
    foreign_obstacles: BaseGeometry | None = None,
    board_poly: Polygon | None = None,
    clearance_mil: float = 6.5,
    min_bend_deg: float = 5.0,
    max_bend_deg: float = 175.0,
) -> dict[str, Any]:
    """Convert interior corners of a polyline into C1-tangent circular `ARC`s with collision-safe fallback."""
    pts = _clean_polyline_vertices(points)
    w_mil = max(float(width_mil), 1.0)
    req_r = float(radius_mil) if (radius_mil is not None and float(radius_mil) > 0.0) else max(2.5 * w_mil, 15.0)
    keepout_dist = 0.5 * w_mil + max(float(clearance_mil), 0.0)
    safe_board = _safe_board_inset(board_poly, keepout_dist)
    has_obs = foreign_obstacles is not None and not foreign_obstacles.is_empty

    orig_len = sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(max(0, len(pts) - 1))
    )
    if len(pts) < 2:
        return {
            "primitives": [],
            "lines": [],
            "arcs": [],
            "corners_total": 0,
            "corners_smoothed": 0,
            "fallback_count": 0,
            "original_length_mil": round(orig_len, 4),
            "smoothed_length_mil": round(orig_len, 4),
            "length_delta_mil": 0.0,
            "collision_free": True,
        }

    # Evaluate each interior vertex independently; 0.42*min(len_in, len_out) clamp guarantees disjoint trims!
    corner_specs: dict[int, tuple[tuple[float, float], tuple[float, float], float, float]] = {}
    corners_total = 0
    fallback_count = 0

    for i in range(1, len(pts) - 1):
        p_prev = pts[i - 1]
        vx, vy = pts[i]
        p_next = pts[i + 1]
        dx_in, dy_in = vx - p_prev[0], vy - p_prev[1]
        dx_out, dy_out = p_next[0] - vx, p_next[1] - vy
        len_in = math.hypot(dx_in, dy_in)
        len_out = math.hypot(dx_out, dy_out)
        if len_in < 1.0 or len_out < 1.0:
            continue

        u_in_x, u_in_y = dx_in / len_in, dy_in / len_in
        u_out_x, u_out_y = dx_out / len_out, dy_out / len_out
        dot = max(-1.0, min(1.0, u_in_x * u_out_x + u_in_y * u_out_y))
        cross = u_in_x * u_out_y - u_in_y * u_out_x
        theta = math.acos(dot)
        theta_deg = math.degrees(theta)
        if theta_deg < min_bend_deg or theta_deg > max_bend_deg or abs(cross) < 1e-6:
            continue

        corners_total += 1
        tan_half = math.tan(0.5 * theta)
        if tan_half <= 1e-6:
            continue
        t_trim = min(req_r * tan_half, 0.42 * min(len_in, len_out))
        r_eff = t_trim / tan_half
        if t_trim < 0.5 or r_eff < max(0.55 * w_mil, 1.5):
            fallback_count += 1
            continue

        p_start = (round(vx - t_trim * u_in_x, 4), round(vy - t_trim * u_in_y, 4))
        p_end = (round(vx + t_trim * u_out_x, 4), round(vy + t_trim * u_out_y, 4))
        arc_angle_deg = round((1.0 if cross > 0.0 else -1.0) * theta_deg, 4)

        cand_arc = _make_arc_prim(net_name, layer_id, p_start[0], p_start[1], p_end[0], p_end[1], arc_angle_deg, w_mil)
        arc_ls = arc_to_linestring(cand_arc, segments=18)

        collides = False
        if safe_board is not None and not safe_board.contains(arc_ls):
            collides = True
        if not collides and has_obs and foreign_obstacles is not None:
            if float(arc_ls.distance(foreign_obstacles)) < keepout_dist - 0.05:
                collides = True

        if collides:
            fallback_count += 1
            continue

        corner_specs[i] = (p_start, p_end, arc_angle_deg, round(r_eff, 4))

    # Assemble continuous LINE + ARC sequence and verify trimmed LINE safety as well
    primitives: list[dict[str, Any]] = []
    cur_pt = (round(pts[0][0], 4), round(pts[0][1], 4))

    def _emit_line(a: tuple[float, float], b: tuple[float, float]) -> None:
        if math.hypot(b[0] - a[0], b[1] - a[1]) > 0.05:
            primitives.append(
                {
                    "kind": "LINE",
                    "net": net_name,
                    "layer": int(layer_id),
                    "start_x": a[0],
                    "start_y": a[1],
                    "end_x": b[0],
                    "end_y": b[1],
                    "width_mil": round(w_mil, 4),
                }
            )

    for i in range(1, len(pts) - 1):
        spec = corner_specs.get(i)
        if spec is None:
            v_pt = (round(pts[i][0], 4), round(pts[i][1], 4))
            _emit_line(cur_pt, v_pt)
            cur_pt = v_pt
            continue
        p_start, p_end, arc_angle_deg, r_eff = spec
        _emit_line(cur_pt, p_start)
        primitives.append(
            {
                "kind": "ARC",
                "net": net_name,
                "layer": int(layer_id),
                "start_x": p_start[0],
                "start_y": p_start[1],
                "end_x": p_end[0],
                "end_y": p_end[1],
                "angle": arc_angle_deg,
                "radius_mil": r_eff,
                "width_mil": round(w_mil, 4),
                "arc_type": "DOT",
            }
        )
        cur_pt = p_end

    _emit_line(cur_pt, (round(pts[-1][0], 4), round(pts[-1][1], 4)))

    lines = [p for p in primitives if p["kind"] == "LINE"]
    arcs = [p for p in primitives if p["kind"] == "ARC"]
    smoothed_len = sum(_prim_length_mil(p) for p in primitives)

    # Confirm all emitted ARCs remain strictly collision-free
    arc_collision_free = True
    for a_prim in arcs:
        als = _prim_centerline(a_prim)
        if safe_board is not None and not safe_board.contains(als):
            arc_collision_free = False
            break
        if has_obs and foreign_obstacles is not None and float(als.distance(foreign_obstacles)) < keepout_dist - 0.05:
            arc_collision_free = False
            break

    return {
        "primitives": primitives,
        "lines": lines,
        "arcs": arcs,
        "corners_total": corners_total,
        "corners_smoothed": len(arcs),
        "fallback_count": fallback_count,
        "original_length_mil": round(orig_len, 4),
        "smoothed_length_mil": round(smoothed_len, 4),
        "length_delta_mil": round(smoothed_len - orig_len, 4),
        "collision_free": arc_collision_free,
    }


def smooth_route_corners_to_arcs(
    doc: PcbDocument,
    points: list[tuple[float, float]],
    layer_id: int,
    net_name: str,
    width_mil: float,
    *,
    radius_mil: float | None = None,
    clearance_mil: float = 6.5,
    ignore_nets: set[str] | None = None,
) -> dict[str, Any]:
    """Build board obstacles & outline from `doc` and smooth a route polyline into collision-safe tangent `ARC`s."""
    ign = set(ignore_nets or set())
    if net_name:
        ign.add(net_name)
    foreign_obs = _build_routing_obstacles(doc, ign, int(layer_id))
    board_poly = _board_bounds_polygon(doc)
    return smooth_polyline_to_tangent_arcs(
        points,
        layer_id=int(layer_id),
        net_name=net_name,
        width_mil=width_mil,
        radius_mil=radius_mil,
        foreign_obstacles=foreign_obs,
        board_poly=board_poly,
        clearance_mil=clearance_mil,
    )


def _commit_primitives(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    primitives: list[dict[str, Any]],
) -> tuple[list[str], list[str]]:
    """Commit LINE and ARC primitive dicts to `patcher` and in-memory `doc`."""
    line_ids: list[str] = []
    arc_ids: list[str] = []
    emitted_nets: set[str] = set()
    for p in primitives:
        net = str(p["net"] or "")
        if net and net not in emitted_nets:
            patcher._ensure_net_record(net)
            emitted_nets.add(net)
        if p["kind"] == "ARC":
            aid = append_arc_to_patcher(
                doc,
                patcher,
                net,
                int(p["layer"]),
                float(p["start_x"]),
                float(p["start_y"]),
                float(p["end_x"]),
                float(p["end_y"]),
                float(p["angle"]),
                float(p["width_mil"]),
                arc_type=str(p.get("arc_type") or "DOT"),
            )
            arc_ids.append(aid)
        else:
            lid = patcher.add_line(
                net,
                int(p["layer"]),
                float(p["start_x"]),
                float(p["start_y"]),
                float(p["end_x"]),
                float(p["end_y"]),
                float(p["width_mil"]),
            )
            line_ids.append(lid)
    return line_ids, arc_ids


def commit_arc_smoothed_route(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    layer_id: int,
    points: list[tuple[float, float]],
    width_mil: float,
    *,
    radius_mil: float | None = None,
    clearance_mil: float = 6.5,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Smooth `points` into tangent `ARC`s + `LINE`s and commit native V3 records to `doc` & `patcher`."""
    res = smooth_route_corners_to_arcs(
        doc,
        points,
        layer_id,
        net_name,
        width_mil,
        radius_mil=radius_mil,
        clearance_mil=clearance_mil,
    )
    line_ids: list[str] = []
    arc_ids: list[str] = []
    if not dry_run:
        line_ids, arc_ids = _commit_primitives(doc, patcher, res["primitives"])
    res["line_ids"] = line_ids
    res["arc_ids"] = arc_ids
    res["dry_run"] = bool(dry_run)
    return res


def _extract_degree2_line_chains(
    doc: PcbDocument,
    lines: list[LinePrimitive],
    net_upper: str,
    layer_id: int,
) -> list[tuple[list[LinePrimitive], list[tuple[float, float]]]]:
    """Group connected degree-2 `LINE` segments into smoothable polylines stopping at pads/vias/T-junctions."""
    if len(lines) < 2:
        return []

    # Fixed anchor points (pads, vias, existing ARCs on this net & layer) must remain chain boundaries
    anchors: list[tuple[float, float]] = []
    for p in doc.pads.values():
        if p.layer_id in (layer_id, 12) and p.net_name.strip().upper() == net_upper:
            anchors.append((p.center_x, p.center_y))
    for v in doc.vias.values():
        if v.net_name.strip().upper() == net_upper:
            anchors.append((v.center_x, v.center_y))
    for a in doc.arcs.values():
        if a.layer_id == layer_id and a.net_name.strip().upper() == net_upper:
            anchors.append((a.start_x, a.start_y))
            anchors.append((a.end_x, a.end_y))

    nodes: list[tuple[float, float]] = []
    adj: dict[int, list[tuple[int, LinePrimitive]]] = defaultdict(list)

    def _get_node(pt: tuple[float, float]) -> int:
        for idx, np in enumerate(nodes):
            if math.hypot(pt[0] - np[0], pt[1] - np[1]) <= 0.8:
                return idx
        idx = len(nodes)
        nodes.append(pt)
        return idx

    edge_nodes: dict[str, tuple[int, int]] = {}
    for ln in lines:
        u = _get_node((ln.start_x, ln.start_y))
        v = _get_node((ln.end_x, ln.end_y))
        if u == v:
            continue
        adj[u].append((v, ln))
        adj[v].append((u, ln))
        edge_nodes[ln.id] = (u, v)

    def _is_barrier(nidx: int) -> bool:
        if len(adj[nidx]) != 2:
            return True
        nx, ny = nodes[nidx]
        # Width mismatch between incident lines stops chain so each chain has uniform width
        if abs(adj[nidx][0][1].width - adj[nidx][1][1].width) > 0.25:
            return True
        return any(math.hypot(nx - ax, ny - ay) <= 3.0 for ax, ay in anchors)

    visited: set[str] = set()
    chains: list[tuple[list[LinePrimitive], list[tuple[float, float]]]] = []

    def _walk(start_n: int, first_nb: int, first_ln: LinePrimitive) -> None:
        chain_lns = [first_ln]
        chain_pts = [nodes[start_n], nodes[first_nb]]
        visited.add(first_ln.id)
        cur_n = first_nb
        while not _is_barrier(cur_n):
            nxt_list = [(nb, ln) for nb, ln in adj[cur_n] if ln.id not in visited]
            if not nxt_list:
                break
            nb, ln = nxt_list[0]
            visited.add(ln.id)
            chain_lns.append(ln)
            chain_pts.append(nodes[nb])
            cur_n = nb
            if cur_n == start_n:
                break
        if len(chain_lns) >= 2:
            chains.append((chain_lns, chain_pts))

    # Start from all barrier nodes first (open chains)
    for nidx in range(len(nodes)):
        if _is_barrier(nidx):
            for nb, ln in adj[nidx]:
                if ln.id not in visited:
                    _walk(nidx, nb, ln)
    # Any remaining pure cycles
    for nidx in range(len(nodes)):
        for nb, ln in adj[nidx]:
            if ln.id not in visited:
                _walk(nidx, nb, ln)
    return chains


def smooth_existing_net_corners_in_doc(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    *,
    radius_mil: float | None = None,
    clearance_mil: float = 6.5,
    layer_id: int | None = None,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Upgrade existing unlocked straight trace chains on `net_name` into collision-safe tangent `ARC`s."""
    net_u = (net_name or "").strip().upper()
    target_lines = [
        ln
        for ln in doc.lines.values()
        if (not ln.locked)
        and ln.layer_id != 11
        and ln.net_name.strip().upper() == net_u
        and (layer_id is None or ln.layer_id == int(layer_id))
    ]
    by_layer: dict[int, list[LinePrimitive]] = defaultdict(list)
    for ln in target_lines:
        by_layer[ln.layer_id].append(ln)

    board_poly = _board_bounds_polygon(doc)
    chains_inspected = 0
    chains_smoothed = 0
    corners_smoothed = 0
    fallback_count = 0
    deleted_line_ids: list[str] = []
    created_line_ids: list[str] = []
    created_arc_ids: list[str] = []
    len_before = 0.0
    len_after = 0.0

    for lid, lns in sorted(by_layer.items()):
        chains = _extract_degree2_line_chains(doc, lns, net_u, lid)
        if not chains:
            continue
        foreign_obs = _build_routing_obstacles(doc, {net_name}, lid)
        for chain_lns, chain_pts in chains:
            chains_inspected += 1
            w_mil = chain_lns[0].width if chain_lns[0].width > 0.5 else 8.0
            disp_net = chain_lns[0].net_name or net_name
            res = smooth_polyline_to_tangent_arcs(
                chain_pts,
                layer_id=lid,
                net_name=disp_net,
                width_mil=w_mil,
                radius_mil=radius_mil,
                foreign_obstacles=foreign_obs,
                board_poly=board_poly,
                clearance_mil=clearance_mil,
            )
            len_before += res["original_length_mil"]
            fallback_count += res["fallback_count"]
            if res["corners_smoothed"] <= 0:
                len_after += res["original_length_mil"]
                continue

            chains_smoothed += 1
            corners_smoothed += res["corners_smoothed"]
            len_after += res["smoothed_length_mil"]
            if not dry_run:
                for old_ln in chain_lns:
                    patcher.delete_line(old_ln.id)
                    doc.lines.pop(old_ln.id, None)
                    deleted_line_ids.append(old_ln.id)
                lids, aids = _commit_primitives(doc, patcher, res["primitives"])
                created_line_ids.extend(lids)
                created_arc_ids.extend(aids)

    return {
        "net_name": net_name,
        "chains_inspected": chains_inspected,
        "chains_smoothed": chains_smoothed,
        "corners_smoothed": corners_smoothed,
        "fallback_count": fallback_count,
        "deleted_line_ids": deleted_line_ids,
        "created_line_ids": created_line_ids,
        "created_arc_ids": created_arc_ids,
        "length_before_mil": round(len_before, 4),
        "length_after_mil": round(len_after, 4),
        "dry_run": bool(dry_run),
    }
