"""v4.5 pre-route corridor cross-section capacity budget and inner-plane BGA antipad web budget."""

from __future__ import annotations

import logging
import math
from collections import defaultdict, deque
from typing import Any
from shapely import make_valid
from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union
from shapely.strtree import STRtree
from rf_pilot.eprj3.geometry import (
    arc_to_geometry, fill_to_geometry, line_to_geometry,
    pad_to_geometry, parse_complex_polygon, via_to_geometry,
)
from rf_pilot.eprj3.parser import PadPrimitive, PcbDocument, ViaPrimitive
from .outline_geom import build_board_outline_polygon


logger = logging.getLogger(__name__)


RULE_CHANNEL_WIDTH_INSUFFICIENT = "CHANNEL_WIDTH_INSUFFICIENT"


RULE_BGA_PLANE_WEB_STARVATION = "BGA_PLANE_WEB_STARVATION"


RULE_VIA_IN_PAD_OR_DAM_VIOLATION = "VIA_IN_PAD_OR_DAM_VIOLATION"


RULE_UNJUSTIFIED_MIDTRACE_VIA = "UNJUSTIFIED_MIDTRACE_VIA"


RULE_VIA_CLEARANCE_VIOLATION = "VIA_CLEARANCE_VIOLATION"


RULE_VIA_OUTSIDE_BOARD_INSET = "VIA_OUTSIDE_BOARD_INSET"


RULE_VIA_IN_KEEPOUT_REGION = "VIA_IN_KEEPOUT_REGION"


_THERMAL_PAD_NUMS = frozenset({"EP", "EPAD", "GND_EP", "THERMAL", "EXP", "DAP", "HEAT", "TAB"})


_BOARD_EDGE_INSET_MIL = 12.0


_EPS = 1e-6


def _sf(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _norm_net(net_name: str | None) -> str:
    return (net_name or "").strip().upper()


def _extract_polygons(geom: BaseGeometry | None, *, min_area: float = 1.0) -> list[Polygon]:
    """Repair if needed and flatten any Shapely geometry into valid non-empty Polygons."""
    if geom is None or geom.is_empty:
        return []
    cur = geom
    if not cur.is_valid:
        try:
            rep = cur.buffer(0)
            cur = make_valid(cur) if rep.is_empty else rep
        except (GEOSException, ValueError):
            cur = make_valid(cur)
    if isinstance(cur, Polygon):
        return [cur] if (not cur.is_empty and cur.area >= min_area) else []
    if hasattr(cur, "geoms"):
        out: list[Polygon] = []
        for g in cur.geoms:
            out.extend(_extract_polygons(g, min_area=min_area))
        return out
    return []


def _pad_hole_diameter(pad: PadPrimitive) -> float:
    h = pad.hole
    if isinstance(h, dict):
        hw = _sf(h.get("width"))
        return max(hw, _sf(h.get("height"), hw), 0.0)
    return max(float(h), 0.0) if isinstance(h, (int, float)) else 0.0


def _pad_is_through_hole(pad: PadPrimitive) -> bool:
    return int(pad.layer_id) == 12 or _pad_hole_diameter(pad) > 0.1


def is_thermal_pad(pad: PadPrimitive) -> bool:
    """Return True if `pad` is an explicit exposed thermal/EPAD where in-pad vias are permitted."""
    if _pad_is_through_hole(pad):
        return False
    raw = pad.raw if isinstance(pad.raw, dict) else {}
    for key in ("isThermalPad", "thermalPad", "exposedPad"):
        val = raw.get(key)
        if val is True or (isinstance(val, str) and val.strip().upper() in ("TRUE", "YES", "1")):
            return True
    role = str(raw.get("padRole") or raw.get("role") or "").strip().upper()
    if any(tok in role for tok in ("THERMAL", "EPAD", "EXPOSED")):
        return True
    num_u = str(pad.num or "").strip().upper()
    if num_u in _THERMAL_PAD_NUMS:
        return True
    dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
    pw, ph = _sf(dp.get("width")), _sf(dp.get("height"))
    return (num_u == "0" and min(pw, ph) >= 60.0) or (min(pw, ph) >= 85.0 and pw * ph >= 7000.0)


def _via_spans_layer(via: ViaPrimitive, layer_id: int) -> bool:
    if str(via.via_type or "NORMAL").strip().upper() not in ("BLIND", "BURIED"):
        return True
    raw = via.raw if isinstance(via.raw, dict) else {}
    if isinstance(lids := raw.get("layerIds"), (list, tuple, set)) and lids:
        return int(layer_id) in {int(_sf(x, -1)) for x in lids}
    if raw.get("startLayerId") is not None and raw.get("endLayerId") is not None:
        return int(layer_id) in (int(_sf(raw["startLayerId"], -1)), int(_sf(raw["endLayerId"], -1)))
    return True


def _piercer_base_diameter(prim: ViaPrimitive | PadPrimitive) -> float:
    if isinstance(prim, ViaPrimitive):
        return max(_sf(prim.via_diameter), _sf(prim.hole_diameter), 0.1)
    hole_d = _pad_hole_diameter(prim)
    dp = prim.default_pad if isinstance(prim.default_pad, dict) else {}
    pw, ph = _sf(dp.get("width")), _sf(dp.get("height"))
    pad_d = min(pw, ph) if (pw > 0.1 and ph > 0.1) else max(pw, ph)
    return max(hole_d, pad_d, 0.1)


def _collect_layer_foreign_geoms(
    doc: PcbDocument,
    layer_id: int,
    ignore_u: set[str],
    *,
    include_track_keepouts: bool = False,
) -> list[BaseGeometry]:
    """Collect foreign copper primitives (and optional track keepouts) on `layer_id`."""
    geoms: list[BaseGeometry] = []
    for ln in doc.lines.values():
        if ln.layer_id == layer_id and _norm_net(ln.net_name) not in ignore_u and not (g := line_to_geometry(ln)).is_empty:
            geoms.append(g)
    for arc in doc.arcs.values():
        if arc.layer_id == layer_id and _norm_net(arc.net_name) not in ignore_u and not (g := arc_to_geometry(arc)).is_empty:
            geoms.append(g)
    for pad in doc.pads.values():
        if (pad.layer_id == layer_id or _pad_is_through_hole(pad)) and _norm_net(pad.net_name) not in ignore_u:
            if not (g := pad_to_geometry(pad)).is_empty:
                geoms.append(g)
    for via in doc.vias.values():
        if _via_spans_layer(via, layer_id) and _norm_net(via.net_name) not in ignore_u and not (g := via_to_geometry(via)).is_empty:
            geoms.append(g)
    for fl in doc.fills.values():
        if fl.layer_id in (layer_id, 12) and fl.fill_style in (0, 1, 2) and _norm_net(fl.net_name) not in ignore_u:
            if not (fg := fill_to_geometry(fl)).is_empty:
                geoms.append(fg)
    if include_track_keepouts:
        for rg in doc.regions.values():
            if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12):
                if (kg := parse_complex_polygon(rg.path)) is not None and not kg.is_empty:
                    geoms.append(kg)
    return geoms


def _collect_all_layer_foreign_copper(
    doc: PcbDocument, ignore_u: set[str], copper_layers: list[int]
) -> tuple[list[BaseGeometry], dict[int, list[BaseGeometry]]]:
    by_layer: dict[int, list[BaseGeometry]] = {}
    all_geoms: list[BaseGeometry] = []
    for lid in copper_layers:
        layer_geoms = _collect_layer_foreign_geoms(doc, lid, ignore_u, include_track_keepouts=False)
        by_layer[lid] = layer_geoms
        all_geoms.extend(layer_geoms)
    return all_geoms, by_layer


def _collect_via_keepouts(doc: PcbDocument) -> list[BaseGeometry]:
    return [
        kg for rg in doc.regions.values()
        if rg.prohibits_vias and (kg := parse_complex_polygon(rg.path)) is not None and not kg.is_empty
    ]


def _parse_reserved_channels(reserved_channels: list[Any] | None, default_hw: float) -> list[BaseGeometry]:
    """Normalize reserved channel descriptors (Shapely geom, dict, bbox tuple, segment tuple) into 2D geometries."""
    if not reserved_channels:
        return []
    out: list[BaseGeometry] = []
    for ch in reserved_channels:
        if isinstance(ch, BaseGeometry):
            if not ch.is_empty:
                out.append(ch.buffer(default_hw) if ch.geom_type in ("Point", "LineString", "MultiLineString") else ch)
        elif isinstance(ch, dict):
            hw = max(_sf(ch.get("width_mil"), 0.0) * 0.5, default_hw)
            if isinstance(g := ch.get("geometry"), BaseGeometry) and not g.is_empty:
                out.append(g.buffer(hw) if g.geom_type in ("Point", "LineString", "MultiLineString") else g)
            elif "p0" in ch and "p1" in ch:
                p0, p1 = ch["p0"], ch["p1"]
                out.append(LineString([(float(p0[0]), float(p0[1])), (float(p1[0]), float(p1[1]))]).buffer(hw, cap_style="round"))
            elif "bbox" in ch and len(ch["bbox"]) == 4:
                x0, y0, x1, y1 = (float(v) for v in ch["bbox"])
                out.append(box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
            elif all(k in ch for k in ("x0", "y0", "x1", "y1")):
                x0, y0, x1, y1 = float(ch["x0"]), float(ch["y0"]), float(ch["x1"]), float(ch["y1"])
                out.append(box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
            elif isinstance(ch.get("polygon"), (list, tuple)) and len(ch["polygon"]) >= 3:
                pg = Polygon([(float(pt[0]), float(pt[1])) for pt in ch["polygon"]])
                if not pg.is_empty:
                    out.append(pg if pg.is_valid else make_valid(pg))
        elif isinstance(ch, (list, tuple)):
            if len(ch) == 4 and all(isinstance(v, (int, float)) for v in ch):
                x0, y0, x1, y1 = (float(v) for v in ch)
                out.append(box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
            elif len(ch) == 2 and all(isinstance(pt, (list, tuple)) and len(pt) == 2 for pt in ch):
                out.append(LineString([(float(ch[0][0]), float(ch[0][1])), (float(ch[1][0]), float(ch[1][1]))]).buffer(default_hw, cap_style="round"))
    return [g for g in out if g is not None and not g.is_empty]


def _tree_min_distance(tree: STRtree | None, geoms: list[BaseGeometry], geom: BaseGeometry, search_r: float) -> float:
    if tree is None or not geoms:
        return float("inf")
    bx0, by0, bx1, by1 = geom.bounds
    hits = tree.query(box(bx0 - search_r, by0 - search_r, bx1 + search_r, by1 + search_r))
    best = float("inf")
    for idx in hits:
        d = float(geom.distance(geoms[int(idx)]))
        if d < best:
            best = d
            if best <= 0.0:
                return 0.0
    return best


def _extract_line_intervals(geom: BaseGeometry | None, cx: float, cy: float, nx: float, ny: float) -> list[tuple[float, float]]:
    if geom is None or geom.is_empty:
        return []
    raw: list[tuple[float, float]] = []

    def _collect(g: BaseGeometry) -> None:
        if g.is_empty:
            return
        if isinstance(g, LineString):
            proj = [(float(x) - cx) * nx + (float(y) - cy) * ny for x, y in g.coords]
            if proj and (max(proj) - min(proj)) > 1e-5:
                raw.append((min(proj), max(proj)))
        elif hasattr(g, "geoms"):
            for sub in g.geoms:
                _collect(sub)

    _collect(geom)
    if not raw:
        return []
    raw.sort(key=lambda iv: iv[0])
    merged = [raw[0]]
    for a, b in raw[1:]:
        pa, pb = merged[-1]
        if a <= pb + 1e-4:
            merged[-1] = (pa, max(pb, b))
        else:
            merged.append((a, b))
    return merged


def _select_centerline_interval_width(intervals: list[tuple[float, float]]) -> float:
    if not intervals:
        return 0.0
    containing = [b - a for a, b in intervals if a - _EPS <= 0.0 <= b + _EPS]
    if containing:
        return max(containing)
    best_iv = min(intervals, key=lambda iv: (min(abs(iv[0]), abs(iv[1])), -(iv[1] - iv[0])))
    return best_iv[1] - best_iv[0]


def compute_channel_width_budget(
    doc: PcbDocument,
    p0: tuple[float, float],
    p1: tuple[float, float],
    *,
    layer_id: int,
    trace_width_mil: float = 6.0,
    clearance_mil: float = 6.0,
    trace_count: int = 1,
    ignore_nets: set[str] | None = None,
    sample_step_mil: float = 15.0,
    search_half_width_mil: float = 120.0,
) -> dict[str, Any]:
    """Sample perpendicular cross-sections along `p0 -> p1` on `layer_id` and compute channel trace capacity."""
    x0, y0, x1, y1 = float(p0[0]), float(p0[1]), float(p1[0]), float(p1[1])
    tw, clr = max(float(trace_width_mil), 0.1), max(float(clearance_mil), 0.0)
    n_traces, step, half_w = max(int(trace_count), 1), max(float(sample_step_mil), 1.0), max(float(search_half_width_mil), 1.0)
    ignore_u = {_norm_net(n) for n in (ignore_nets or set()) if _norm_net(n)}

    board_poly = build_board_outline_polygon(doc)
    obs_geoms = _collect_layer_foreign_geoms(doc, int(layer_id), ignore_u, include_track_keepouts=True)
    obs_tree = STRtree(obs_geoms) if obs_geoms else None

    dx, dy = x1 - x0, y1 - y0
    corridor_len = math.hypot(dx, dy)
    if corridor_len < _EPS:
        nx, ny, sample_pts = 0.0, 1.0, [(x0, y0)]
    else:
        nx, ny = -dy / corridor_len, dx / corridor_len
        n_segs = max(1, int(math.ceil(corridor_len / step)))
        sample_pts = [(x0 + dx * (i / n_segs), y0 + dy * (i / n_segs)) for i in range(n_segs + 1)]

    required_mil = n_traces * tw + (n_traces + 1) * clr
    min_clear = float("inf")
    bottlenecks: list[dict[str, Any]] = []

    for cx, cy in sample_pts:
        xsec = LineString([(cx - half_w * nx, cy - half_w * ny), (cx + half_w * nx, cy + half_w * ny)])
        free_geom: BaseGeometry = xsec.intersection(board_poly) if (board_poly is not None and not board_poly.is_empty) else xsec
        if not free_geom.is_empty and obs_tree is not None:
            hits = obs_tree.query(xsec, predicate="intersects")
            if len(hits) > 0:
                obs_u = unary_union([obs_geoms[int(idx)] for idx in hits])
                try:
                    free_geom = free_geom.difference(obs_u)
                except (GEOSException, ValueError) as exc:
                    logger.debug("Channel cross-section difference fallback at (%.1f, %.1f): %s", cx, cy, exc)
                    free_geom = free_geom.difference(make_valid(obs_u))

        cw = _select_centerline_interval_width(_extract_line_intervals(free_geom, cx, cy, nx, ny))
        min_clear = min(min_clear, cw)
        if cw < required_mil - 1e-4:
            bottlenecks.append({
                "pos_mil": (round(cx, 2), round(cy, 2)),
                "clear_width_mil": round(cw, 3),
                "deficit_mil": round(required_mil - cw, 3),
            })

    min_clear = min_clear if math.isfinite(min_clear) else 0.0
    bottlenecks.sort(key=lambda b: (b["clear_width_mil"], -b["deficit_mil"]))
    pitch = tw + clr
    max_traces_fit = max(0, int(math.floor((min_clear - clr + 1e-5) / pitch))) if pitch > _EPS else 0
    passed = min_clear + 1e-4 >= required_mil
    summary = (
        f"[{'PASS' if passed else 'FAIL'}] L{int(layer_id)} channel ({x0:.1f},{y0:.1f})->({x1:.1f},{y1:.1f}): "
        f"min_clear={min_clear:.2f} mil vs required={required_mil:.2f} mil for {n_traces}x({tw:.1f}/{clr:.1f} mil); "
        f"max_traces_fit={max_traces_fit}, bottlenecks={len(bottlenecks)}."
    )
    return {
        "passed": passed, "layer_id": int(layer_id), "min_clear_mil": round(min_clear, 3),
        "required_mil": round(required_mil, 3), "max_traces_fit": max_traces_fit,
        "trace_count": n_traces, "trace_width_mil": round(tw, 3), "clearance_mil": round(clr, 3),
        "samples_checked": len(sample_pts), "bottlenecks": bottlenecks, "summary": summary,
    }


def _max_collinear_merged_chain(
    nodes: list[dict[str, Any]], merged_edges: list[tuple[int, int]], max_pitch_mil: float
) -> int:
    """Return length of the longest collinear contiguous chain of merged-antipad piercers."""
    if len(nodes) < 3 or not merged_edges:
        return len(nodes) if merged_edges else 0
    min_edge_len = min(math.hypot(nodes[j]["x"] - nodes[i]["x"], nodes[j]["y"] - nodes[i]["y"]) for i, j in merged_edges)
    perp_tol = min(8.0, max(2.5, 0.25 * min(min_edge_len, max_pitch_mil)))
    best_chain, seen_lines = 2, set()

    for i, j in merged_edges:
        xi, yi, xj, yj = nodes[i]["x"], nodes[i]["y"], nodes[j]["x"], nodes[j]["y"]
        dx, dy = xj - xi, yj - yi
        dist = math.hypot(dx, dy)
        if dist < _EPS:
            continue
        ux, uy = dx / dist, dy / dist
        if ux < -_EPS or (abs(ux) <= _EPS and uy < 0.0):
            ux, uy = -ux, -uy
        nx, ny = -uy, ux
        lkey = (int(round(math.degrees(math.atan2(uy, ux)) * 2.0)), int(round((xi * nx + yi * ny) / max(perp_tol * 0.5, 1.0))))
        if lkey in seen_lines:
            continue
        seen_lines.add(lkey)

        cands = [((nd["x"] - xi) * ux + (nd["y"] - yi) * uy, nd) for nd in nodes if abs((nd["x"] - xi) * nx + (nd["y"] - yi) * ny) <= perp_tol]
        if len(cands) < 3:
            continue
        cands.sort(key=lambda item: item[0])
        cur_len = 1
        for k in range(1, len(cands)):
            a, b = cands[k - 1][1], cands[k][1]
            if math.hypot(b["x"] - a["x"], b["y"] - a["y"]) <= a["r_antipad"] + b["r_antipad"] + 1e-4:
                cur_len += 1
                best_chain = max(best_chain, cur_len)
            else:
                cur_len = 1
    return best_chain


def _collect_inner_planes(doc: PcbDocument) -> list[tuple[int, str, Polygon]]:
    grouped: dict[tuple[int, str], list[Polygon]] = defaultdict(list)
    display_net: dict[tuple[int, str], str] = {}
    for pr in doc.pours.values():
        if pr.layer_id not in (1, 2) and (nu := _norm_net(pr.net_name)):
            if polys := _extract_polygons(parse_complex_polygon(pr.path), min_area=100.0):
                key = (int(pr.layer_id), nu)
                grouped[key].extend(polys)
                display_net.setdefault(key, pr.net_name.strip())
    for fl in doc.fills.values():
        if fl.layer_id not in (1, 2) and fl.fill_style == 2 and (nu := _norm_net(fl.net_name)):
            if polys := _extract_polygons(fill_to_geometry(fl), min_area=100.0):
                key = (int(fl.layer_id), nu)
                grouped[key].extend(polys)
                display_net.setdefault(key, fl.net_name.strip())
    return [
        (lid, display_net[(lid, nu)], pg)
        for (lid, nu), polys in sorted(grouped.items())
        for pg in _extract_polygons(unary_union(polys), min_area=100.0)
    ]


def audit_bga_plane_web_budget(
    doc: PcbDocument,
    *,
    min_web_mil: float = 6.0,
    antipad_extra_mil: float = 12.0,
    max_pitch_mil: float = 65.0,
) -> dict[str, Any]:
    """Audit inner power/ground copper planes for antipad copper-web starvation in dense via/TH-pad arrays."""
    req_web, ap_extra, max_pitch = max(float(min_web_mil), 0.1), max(float(antipad_extra_mil), 0.0), max(float(max_pitch_mil), 1.0)
    findings: list[dict[str, Any]] = []
    planes_audited: list[dict[str, Any]] = []

    for lid, net_name, plane_poly in _collect_inner_planes(doc):
        plane_net_u = _norm_net(net_name)
        pbx0, pby0, pbx1, pby1 = plane_poly.bounds
        piercers: list[dict[str, Any]] = []

        def _add_piercer(prim: ViaPrimitive | PadPrimitive, kind: str) -> None:
            r_ap = 0.5 * (_piercer_base_diameter(prim) + ap_extra)
            px, py = float(prim.center_x), float(prim.center_y)
            if pbx0 - r_ap <= px <= pbx1 + r_ap and pby0 - r_ap <= py <= pby1 + r_ap:
                disc = Point(px, py).buffer(r_ap, quad_segs=12)
                if plane_poly.intersects(disc):
                    piercers.append({"id": prim.id, "kind": kind, "net": prim.net_name, "x": px, "y": py, "r_antipad": r_ap, "disc": disc})

        for via in doc.vias.values():
            if _via_spans_layer(via, lid) and _norm_net(via.net_name) != plane_net_u:
                _add_piercer(via, "via")
        for pad in doc.pads.values():
            if _pad_is_through_hole(pad) and _norm_net(pad.net_name) != plane_net_u:
                _add_piercer(pad, "th_pad")

        plane_min_web = float("inf")
        start_idx = len(findings)

        if len(piercers) >= 2:
            pts = [Point(p["x"], p["y"]) for p in piercers]
            qa, qb = STRtree(pts).query(pts, predicate="dwithin", distance=max_pitch)
            adj_starved: dict[int, set[int]] = defaultdict(set)
            pair_web: dict[tuple[int, int], tuple[float, float]] = {}

            for k in range(len(qa)):
                i, j = int(qa[k]), int(qb[k])
                if i >= j:
                    continue
                cdist = math.hypot(piercers[j]["x"] - piercers[i]["x"], piercers[j]["y"] - piercers[i]["y"])
                if cdist <= _EPS or cdist > max_pitch + _EPS:
                    continue
                web = cdist - (piercers[i]["r_antipad"] + piercers[j]["r_antipad"])
                plane_min_web = min(plane_min_web, web)
                if web < req_web - 1e-4:
                    adj_starved[i].add(j)
                    adj_starved[j].add(i)
                    pair_web[(i, j)] = (web, cdist)

            visited: set[int] = set()
            for s in sorted(adj_starved):
                if s in visited:
                    continue
                comp_idxs: list[int] = []
                q: deque[int] = deque([s])
                visited.add(s)
                while q:
                    cur = q.popleft()
                    comp_idxs.append(cur)
                    for nb in adj_starved[cur]:
                        if nb not in visited:
                            visited.add(nb)
                            q.append(nb)

                imap = {orig: loc for loc, orig in enumerate(comp_idxs)}
                nodes = [piercers[idx] for idx in comp_idxs]
                edges = [(imap[i], imap[j], w, d) for (i, j), (w, d) in pair_web.items() if i in imap and j in imap]
                merged_edges = [(a, b) for a, b, w, _ in edges if w <= 1e-4]
                wi, wj, min_web, worst_pitch = min(edges, key=lambda e: e[2])
                worst_mid = (0.5 * (nodes[wi]["x"] + nodes[wj]["x"]), 0.5 * (nodes[wi]["y"] + nodes[wj]["y"]))
                collinear_cnt = _max_collinear_merged_chain(nodes, merged_edges, max_pitch)

                xs, ys = [n["x"] for n in nodes], [n["y"] for n in nodes]
                roi_pad = max(max_pitch * 2.0, max(n["r_antipad"] for n in nodes) * 3.0, 100.0)
                roi_plane = plane_poly.intersection(box(min(xs) - roi_pad, min(ys) - roi_pad, max(xs) + roi_pad, max(ys) + roi_pad))
                orig_parts = _extract_polygons(roi_plane, min_area=1.0)
                ap_u = unary_union([n["disc"] for n in nodes])
                try:
                    rem_geom = roi_plane.difference(ap_u)
                except (GEOSException, ValueError):
                    rem_geom = make_valid(roi_plane).difference(make_valid(ap_u))
                rem_parts = _extract_polygons(rem_geom, min_area=1.0)
                # Count significant plane fragments relative to ROI plane size & worst-pair pitch so compact inner
                # power planes chopped in half are detected as CRITICAL while tiny inter-via diamond slivers stay WARNING.
                sig_area = min(0.15 * max(roi_plane.area, 1.0), max(150.0, 0.25 * worst_pitch * worst_pitch))
                orig_sig = [p for p in orig_parts if p.area >= sig_area]
                rem_sig = [p for p in rem_parts if p.area >= sig_area]
                islands = max(0, len(rem_sig) - len(orig_sig))
                plane_severed = (
                    islands > 0
                    or (len(orig_parts) > 0 and len(rem_parts) == 0)
                    or (len(orig_sig) > 0 and len(rem_sig) == 0 and len(rem_parts) >= 2)
                )

                orig_eroded = _extract_polygons(roi_plane.buffer(-0.5 * req_web), min_area=1.0)
                rem_eroded = _extract_polygons(rem_geom.buffer(-0.5 * req_web), min_area=1.0)
                pinched_neck = len(rem_eroded) > len(orig_eroded) or (len(orig_eroded) > 0 and len(rem_eroded) == 0)

                # Merged antipads that only carve a local void (no isolated plane island) are a WARNING;
                # CRITICAL is reserved for genuinely severed planes (new islands / plane fully removed in ROI).
                is_crit = plane_severed
                cx_avg, cy_avg = sum(xs) / len(xs), sum(ys) / len(ys)
                msg = (
                    f"L{lid} plane `{net_name}` severed/starved by merged antipads across {len(nodes)} piercing vias/pads "
                    f"(collinear={collinear_cnt}, min_web={min_web:.2f} mil <= 0, islands={islands}) near ({cx_avg:.1f}, {cy_avg:.1f}) mil."
                    if is_crit else
                    f"L{lid} plane `{net_name}` pinched copper web {min_web:.2f} mil < {req_web:.1f} mil across {len(nodes)} dense piercing vias/pads near ({cx_avg:.1f}, {cy_avg:.1f}) mil."
                )
                metrics = {
                    "layer_id": lid, "net_name": net_name, "min_web_mil": round(min_web, 3),
                    "required_min_web_mil": round(req_web, 3), "cluster_size": len(nodes),
                    "collinear_merged_count": collinear_cnt, "plane_severed": plane_severed,
                    "isolated_island_count": islands, "worst_pair_pitch_mil": round(worst_pitch, 3),
                }
                findings.append({
                    "code": RULE_BGA_PLANE_WEB_STARVATION, "severity": "CRITICAL" if is_crit else "WARNING",
                    "confidence": "CONFIRMED", "category": "pdn_plane_integrity", "layer_id": lid,
                    "net_name": net_name, "min_web_mil": round(min_web, 3), "required_min_web_mil": round(req_web, 3),
                    "cluster_size": len(nodes), "collinear_merged_count": collinear_cnt,
                    "plane_severed": plane_severed, "isolated_island_count": islands,
                    "pinched_polygon_neck": pinched_neck, "cluster_center_mil": (round(cx_avg, 2), round(cy_avg, 2)),
                    "cluster_bbox_mil": (round(min(xs), 2), round(min(ys), 2), round(max(xs), 2), round(max(ys), 2)),
                    "location_mil": (round(worst_mid[0], 2), round(worst_mid[1], 2)),
                    "piercing_coords_mil": [(round(n["x"], 2), round(n["y"], 2)) for n in nodes[:32]],
                    "message": msg, "metrics": metrics,
                })

        planes_audited.append({
            "layer_id": lid, "net_name": net_name, "piercing_count": len(piercers),
            "min_web_mil": round(plane_min_web, 3) if math.isfinite(plane_min_web) else None,
            "passed": len(findings) == start_idx,
        })

    findings.sort(key=lambda f: (0 if f["severity"] == "CRITICAL" else 1, f["min_web_mil"], f["layer_id"]))
    crit_cnt = sum(1 for f in findings if f["severity"] == "CRITICAL")
    warn_cnt = sum(1 for f in findings if f["severity"] == "WARNING")
    passed = len(findings) == 0
    return {
        "passed": passed, "critical_count": crit_cnt, "warning_count": warn_cnt,
        "planes_audited": planes_audited, "findings": findings,
        "summary": f"[{'PASS' if passed else 'FAIL'}] Audited {len(planes_audited)} inner copper plane(s): {crit_cnt} CRITICAL, {warn_cnt} WARNING BGA plane-web findings.",
    }
