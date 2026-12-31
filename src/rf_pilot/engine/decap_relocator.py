"""Universal topology-driven decoupling capacitor detection & polarity-aligned relocation."""

from __future__ import annotations

import heapq
import logging
import math
import re
from collections import deque
from pathlib import Path
from typing import Any, Iterable

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import is_ground_net_name, via_to_geometry
from ..eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, parse_epcb2
from ..eprj3.sch_parser import SchematicDocument, _point_on_segment, find_esch2_files, parse_esch2
from .fixer import _board_bounds_polygon
from .pi_emc import _is_power_net
from .router_astar import _collect_keepouts_for_layer, _component_footprint_geom, _component_pads, _resolve_epcb2_path

logger = logging.getLogger(__name__)
_CAP_DES_RE = re.compile(r"^C(?:\d+[A-Z]?|_[A-Z0-9_]+)$", re.IGNORECASE)
_TARGET_DES_RE = re.compile(r"^(?:U|IC|P|J|H|CON|CN|HDR|USB|MOD|PWR|BAT|DC)(?:\d+[A-Z]?|_[A-Z0-9_]+)?$", re.IGNORECASE)
_NON_PWR_NET_RE = re.compile(
    r"(?:^|_)(?:SW|LX|XTAL|OSC|CLK|CLOCK|RST|RESET|NRST|SWD|JTAG|SDA|SCL|TXD?|RXD?|"
    r"MOSI|MISO|SCLK|SCK|ADC|DAC|PWM|GPIO|INT|IRQ|BOOT|KEY|BTN|LED|RF|ANT|COMP|FB|ADJ|VREF)(?:$|_|\d)",
    re.IGNORECASE,
)
_EXTRA_PWR_NET_RE = re.compile(r"^(?:V_[A-Z0-9_]+|.*(?:_PWR|_RAIL|_BUS|_VDD|_VCC|_SUP))$", re.IGNORECASE)


def _is_power_rail_net(net: str) -> bool:
    s = (net or "").strip()
    return bool(s and not is_ground_net_name(s) and not _NON_PWR_NET_RE.search(s) and (_is_power_net(s) or _EXTRA_PWR_NET_RE.match(s)))


def _extract_decap_pads(doc: PcbDocument, comp: ComponentPrimitive) -> tuple[PadPrimitive, PadPrimitive, str] | None:
    des = (comp.designator or "").strip()
    pads = _component_pads(doc, comp) if (des and _CAP_DES_RE.match(des)) else []
    if len(pads) != 2:
        return None
    for p in pads:
        hole = float(p.hole.get("width") or p.hole.get("diameter") or 0.0) if isinstance(p.hole, dict) else (float(p.hole) if isinstance(p.hole, (int, float)) else 0.0)
        if p.layer_id not in (1, 2) or hole > 0.0 or float(p.raw.get("holeDiameter") or 0.0) > 0.0:
            return None
    gnds = [p for p in pads if is_ground_net_name(p.net_name)]
    pwrs = [p for p in pads if _is_power_rail_net(p.net_name)]
    return (pwrs[0], gnds[0], pwrs[0].net_name.strip()) if (len(gnds) == 1 and len(pwrs) == 1) else None


def _select_target_pad_pair(
    doc: PcbDocument, comp: ComponentPrimitive, rail_net: str, prefer_pin_num: str | None = None
) -> tuple[PadPrimitive, PadPrimitive | None] | None:
    pads = _component_pads(doc, comp)
    pwrs = [p for p in pads if (p.net_name or "").strip().upper() == rail_net.strip().upper()]
    if not pwrs:
        return None
    if prefer_pin_num:
        pwrs = [p for p in pwrs if str(p.num).strip().upper() == prefer_pin_num.strip().upper()] or pwrs
    gnds = [p for p in pads if is_ground_net_name(p.net_name)]
    return min(((pp, gp) for pp in pwrs for gp in gnds), key=lambda pr: math.hypot(pr[0].center_x - pr[1].center_x, pr[0].center_y - pr[1].center_y)) if gnds else (pwrs[0], None)


def _rotated_pad_xy(comp: ComponentPrimitive, pad: PadPrimitive, at_xy: tuple[float, float], at_angle: float) -> tuple[float, float]:
    rad = math.radians(float(at_angle) - float(comp.angle))
    ca, sa, rx, ry = math.cos(rad), math.sin(rad), pad.center_x - comp.x, pad.center_y - comp.y
    return (at_xy[0] + rx * ca - ry * sa, at_xy[1] + rx * sa + ry * ca)


def _load_sibling_schematics(doc: PcbDocument, project_or_epcb2: str | Path | None = None) -> list[SchematicDocument]:
    sch_files, seen, docs = [], set(), []
    for raw in (project_or_epcb2, getattr(doc, "source_path", None)):
        if not raw:
            continue
        p = Path(raw)
        root = p if p.is_dir() else (p.parent.parent if p.parent.name.lower() == "pcb" else p.parent)
        if not root.is_dir():
            continue
        try:
            for sf in find_esch2_files(root):
                if sf.suffix.lower() in (".esch2", ".epru", ".epro2") and sf.resolve() not in seen:
                    seen.add(sf.resolve())
                    sch_files.append(sf)
        except FileNotFoundError:
            continue
        if sch_files:
            break
    for sf in sch_files:
        try:
            sdoc = parse_esch2(sf)
            if sdoc.components:
                docs.append(sdoc)
        except (OSError, ValueError) as exc:
            logger.warning("Skipping unreadable sibling schematic %s: %s", sf, exc)
    return docs


def _build_page_wire_graph(sdoc: SchematicDocument, page_uuid: str, pin_pts: list[tuple[float, float]]) -> dict[tuple[float, float], list[tuple[tuple[float, float], float]]]:
    segs = [s for wg in sdoc.wires.values() if (not page_uuid or not wg.page_uuid or wg.page_uuid == page_uuid) for s in wg.segments]
    if not segs:
        return {}
    u_pts = list({(round(x * 2.0) / 2.0, round(y * 2.0) / 2.0) for x, y in pin_pts + [(s.start_x, s.start_y) for s in segs] + [(s.end_x, s.end_y) for s in segs]})
    adj: dict[tuple[float, float], list[tuple[tuple[float, float], float]]] = {}
    for s in segs:
        dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
        l2 = dx * dx + dy * dy
        on_seg = [(0.0, (round(s.start_x * 2.0) / 2.0, round(s.start_y * 2.0) / 2.0)), (1.0, (round(s.end_x * 2.0) / 2.0, round(s.end_y * 2.0) / 2.0))]
        if l2 > 1e-9:
            on_seg.extend((max(0.0, min(1.0, ((px - s.start_x) * dx + (py - s.start_y) * dy) / l2)), (px, py)) for px, py in u_pts if _point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.75))
        on_seg.sort(key=lambda it: it[0])
        for (_, a), (_, b) in zip(on_seg, on_seg[1:]):
            if a != b:
                w = math.hypot(b[0] - a[0], b[1] - a[1])
                adj.setdefault(a, []).append((b, w))
                adj.setdefault(b, []).append((a, w))
    return adj


def _wire_distances_from(adj: dict[tuple[float, float], list[tuple[tuple[float, float], float]]], start_xy: tuple[float, float], max_dist: float) -> dict[tuple[float, float], float]:
    dist = {pt: math.hypot(pt[0] - start_xy[0], pt[1] - start_xy[1]) for pt in adj if math.hypot(pt[0] - start_xy[0], pt[1] - start_xy[1]) <= 1.0}
    pq = [(d, s) for s, d in dist.items()]
    heapq.heapify(pq)
    while pq:
        d, u = heapq.heappop(pq)
        if d <= dist.get(u, float("inf")) + 1e-9 and d <= max_dist:
            for v, w in adj.get(u, ()):
                if d + w <= max_dist + 1e-6 and d + w + 1e-9 < dist.get(v, float("inf")):
                    dist[v] = d + w
                    heapq.heappush(pq, (d + w, v))
    return dist


def _pair_caps_from_schematics(
    doc: PcbDocument, sch_docs: list[SchematicDocument], decap_map: dict[str, tuple[ComponentPrimitive, PadPrimitive, PadPrimitive, str]],
    target_map: dict[str, ComponentPrimitive], *, sch_wire_max_dist: float = 60.0, sch_euclid_max_dist: float = 120.0,
) -> dict[str, tuple[str, str | None]]:
    best: dict[str, tuple[tuple[int, float, float], str, str | None]] = {}
    for sdoc in sch_docs:
        by_page: dict[str, list[Any]] = {}
        for sc in sdoc.components.values():
            if not sc.is_drawing_frame and not sc.is_net_flag and sc.designator:
                by_page.setdefault(sc.page_uuid or "", []).append(sc)
        for page_uuid, scomps in by_page.items():
            p_caps, p_tgts, all_pts = [], [], []
            for sc in scomps:
                du = sc.designator.strip().upper()
                if du in decap_map or du in target_map:
                    tips, nets = sdoc.get_component_pin_tips(sc.id), sdoc.get_component_pin_nets(sc.id)
                    all_pts.extend(tips.values())
                    (p_caps if du in decap_map else p_tgts).append((du, sc, tips, nets))
            if not p_caps or not p_tgts:
                continue
            adj = _build_page_wire_graph(sdoc, page_uuid, all_pts)
            for cap_u, c_sc, c_tips, c_nets in p_caps:
                _, pwr_pad, _, rail_net = decap_map[cap_u]
                rail_u = rail_net.upper()
                non_gnd = [(pn, c_tips[pn], (c_nets.get(pn) or "").strip()) for pn in c_tips if not is_ground_net_name(c_nets.get(pn, ""))]
                c_pins = [x for x in non_gnd if x[2].upper() == rail_u or x[0].strip().upper() == str(pwr_pad.num).strip().upper()] or non_gnd
                for _, c_xy, c_snet in c_pins:
                    w_dists = _wire_distances_from(adj, c_xy, sch_wire_max_dist) if adj else {}
                    for tgt_u, t_sc, t_tips, t_nets in p_tgts:
                        pcb_t_nums = {str(p.num).strip().upper() for p in _component_pads(doc, target_map[tgt_u]) if (p.net_name or "").strip().upper() == rail_u}
                        for t_pn, t_xy in (t_tips.items() if pcb_t_nums else ()):
                            t_snet = (t_nets.get(t_pn) or "").strip()
                            if is_ground_net_name(t_snet) or not ((t_snet.upper() == rail_u) or (c_snet and t_snet and c_snet.upper() == t_snet.upper()) or (t_pn.strip().upper() in pcb_t_nums)):
                                continue
                            ed = math.hypot(c_xy[0] - t_xy[0], c_xy[1] - t_xy[1])
                            wd = 0.0 if ed <= 0.75 else min((d for pt, d in w_dists.items() if math.hypot(pt[0] - t_xy[0], pt[1] - t_xy[1]) <= 1.0), default=float("inf"))
                            key = (0, round(wd, 3), round(ed, 3)) if wd <= sch_wire_max_dist + 1e-6 else ((1, round(ed, 3), round(math.hypot(c_sc.x - t_sc.x, c_sc.y - t_sc.y), 3)) if ed <= sch_euclid_max_dist + 1e-6 else None)
                            if key is not None and (cap_u not in best or key < best[cap_u][0]):
                                best[cap_u] = (key, tgt_u, t_pn)
    return {cu: (tu, pn) for cu, (_, tu, pn) in best.items()}


def _min_cost_bipartite_match(cost: list[list[float]]) -> list[tuple[int, int]]:
    """Exact Hungarian O(N^3) minimum-total-cost 1-to-1 matching for rectangular M x N cost matrices."""
    if not cost or not cost[0]:
        return []
    m, n = len(cost), len(cost[0])
    tr = m > n
    mat = [[cost[i][j] for i in range(m)] for j in range(n)] if tr else cost
    rows, cols = len(mat), len(mat[0])
    u, v, p, way = [0.0] * (rows + 1), [0.0] * (cols + 1), [0] * (cols + 1), [0] * (cols + 1)
    for i in range(1, rows + 1):
        p[0], j0, minv, used = i, 0, [float("inf")] * (cols + 1), [False] * (cols + 1)
        while True:
            used[j0], i0, delta, j1 = True, p[j0], float("inf"), 0
            for j in range(1, cols + 1):
                if not used[j]:
                    cur = mat[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j], way[j] = cur, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while j0:
            p[j0], j0 = p[way[j0]], way[j0]
    return sorted(((j - 1, p[j] - 1) if tr else (p[j] - 1, j - 1)) for j in range(1, cols + 1) if p[j] > 0)


def _pair_caps_pcb_fallback(
    doc: PcbDocument, decap_map: dict[str, tuple[ComponentPrimitive, PadPrimitive, PadPrimitive, str]],
    all_caps: list[tuple[ComponentPrimitive, str]], target_map: dict[str, ComponentPrimitive],
    paired_caps: set[str], served_targets: set[tuple[str, str]], *,
    max_ok_dist_mil: float = 250.0, already_adjacent_mil: float = 200.0, cluster_radius_mil: float = 150.0,
) -> dict[str, str]:
    by_rail: dict[str, list[str]] = {}
    for cu, (_, _, _, rn) in decap_map.items():
        if cu not in paired_caps:
            by_rail.setdefault(rn.upper(), []).append(cu)
    matches: dict[str, str] = {}
    for rail_u, free_caps in sorted(by_rail.items()):
        if len(free_caps) < 2:
            continue
        rail_caps = [c for c, rn in all_caps if rn.upper() == rail_u]
        unserved, served_hosts = [], []
        for tu, tc in sorted(target_map.items()):
            pr = _select_target_pad_pair(doc, tc, rail_u)
            if pr is not None:
                txy = (pr[0].center_x, pr[0].center_y)
                has_cap = (rail_u, tu) in served_targets or any(math.hypot(c.x - txy[0], c.y - txy[1]) <= max_ok_dist_mil for c in rail_caps)
                (served_hosts if has_cap else unserved).append((tu, txy))
        if not unserved:
            continue
        excess, seen = [], set()
        for start in sorted(free_caps):
            if start in seen:
                continue
            cluster, q = [], deque([start])
            seen.add(start)
            while q:
                u = q.popleft()
                cluster.append(u)
                for v in free_caps:
                    if v not in seen and math.hypot(decap_map[u][0].x - decap_map[v][0].x, decap_map[u][0].y - decap_map[v][0].y) <= cluster_radius_mil:
                        seen.add(v)
                        q.append(v)
            if len(cluster) < 2:
                continue
            keep, cids = set(), {decap_map[u][0].id for u in cluster}
            for _, hxy in served_hosts:
                if not any(c.id not in cids and math.hypot(c.x - hxy[0], c.y - hxy[1]) <= already_adjacent_mil for c in rail_caps):
                    near = sorted((math.hypot(decap_map[u][0].x - hxy[0], decap_map[u][0].y - hxy[1]), u) for u in cluster if math.hypot(decap_map[u][0].x - hxy[0], decap_map[u][0].y - hxy[1]) <= already_adjacent_mil)
                    if near:
                        keep.add(near[0][1])
            excess.extend(u for u in cluster if u not in keep)
        if excess:
            cost = [[math.hypot(decap_map[cu][0].x - txy[0], decap_map[cu][0].y - txy[1]) for _, txy in unserved] for cu in excess]
            matches.update({excess[ci]: unserved[tj][0] for ci, tj in _min_cost_bipartite_match(cost) if cost[ci][tj] > max_ok_dist_mil})
    return matches


def find_optimal_decap_placement(
    doc: PcbDocument, comp: ComponentPrimitive, pwr_pad: PadPrimitive, gnd_pad: PadPrimitive,
    t_pwr_pad: PadPrimitive, t_gnd_pad: PadPrimitive | None, *, extra_occupied: list[Polygon] | None = None,
    locked_zone_union: Any = None, min_dist_mil: float = 50.0, max_dist_mil: float = 180.0, margin_mil: float = 10.0,
) -> tuple[float, float, float, float] | None:
    """Return collision-free `(x, y, angle, dist_to_target_pwr)` aligned with target power & GND polarity."""
    bpoly = _board_bounds_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        return None
    safe_board = bpoly.buffer(-18.0) if not bpoly.buffer(-18.0).is_empty else bpoly.buffer(-10.0)
    keepout_u = _collect_keepouts_for_layer(doc, comp.layer_id)
    other_geoms: list[Any] = list(extra_occupied or []) + [via_to_geometry(v).buffer(8.0) for v in doc.vias.values()] + [
        _component_footprint_geom(doc, oc, margin_mil=6.0) for oc in doc.components.values()
        if oc.id != comp.id and (oc.layer_id == comp.layer_id or any(p.layer_id == 12 for p in _component_pads(doc, oc)))
    ]
    others_u = unary_union(other_geoms) if other_geoms else Polygon()
    tpx, tpy = float(t_pwr_pad.center_x), float(t_pwr_pad.center_y)
    tgx, tgy = (float(t_gnd_pad.center_x), float(t_gnd_pad.center_y)) if t_gnd_pad is not None else (tpx, tpy)
    pitch = math.hypot(tpx - tgx, tpy - tgy) if t_gnd_pad is not None else 0.0
    centers, base_pts = [(tpx, tpy)], []
    if t_gnd_pad is not None and 10.0 <= pitch <= 220.0:
        mx, my, nx_v, ny_v = 0.5 * (tpx + tgx), 0.5 * (tpy + tgy), -(tpy - tgy) / pitch, (tpx - tgx) / pitch
        centers.insert(0, (mx, my))
        base_pts = [(bx + sgn * off * nx_v, by + sgn * off * ny_v) for off in (65.0, 80.0, 95.0, 110.0, 125.0, 140.0, 155.0, 170.0) for sgn in (1.0, -1.0) for bx, by in ((mx, my), (tpx, tpy))]

    def _eval(r0: float, r1: float, seeds: list[tuple[float, float]]) -> tuple[float, float, float, float] | None:
        raw_pts = list(seeds) + [(ax + r * math.cos(2.0 * math.pi * k / 16.0), ay + r * math.sin(2.0 * math.pi * k / 16.0)) for r in range(int(r0), int(r1) + 1, 15) for ax, ay in centers for k in range(16)]
        pts = list(dict.fromkeys((round(px / 5.0) * 5.0, round(py / 5.0) * 5.0) for px, py in raw_pts))
        best_score, best_choice = float("inf"), None
        for cx, cy in pts:
            cd = math.hypot(cx - tpx, cy - tpy)
            if cd < min_dist_mil - 5.0 or cd > r1 + 25.0:
                continue
            for ang in (0.0, 90.0, 180.0, 270.0):
                if not safe_board.contains(_component_footprint_geom(doc, comp, at_xy=(cx, cy), at_angle=ang, margin_mil=6.0)):
                    continue
                env = _component_footprint_geom(doc, comp, at_xy=(cx, cy), at_angle=ang, margin_mil=margin_mil)
                if (not keepout_u.is_empty and env.intersects(keepout_u)) or (not others_u.is_empty and env.intersects(others_u)) or (locked_zone_union is not None and not locked_zone_union.is_empty and env.intersects(locked_zone_union)):
                    continue
                np_xy, ng_xy = _rotated_pad_xy(comp, pwr_pad, (cx, cy), ang), _rotated_pad_xy(comp, gnd_pad, (cx, cy), ang)
                d_pwr = math.hypot(np_xy[0] - tpx, np_xy[1] - tpy)
                pen = 0.0 if (d_pwr + 1e-3 < math.hypot(ng_xy[0] - tpx, ng_xy[1] - tpy)) else 2000.0
                if t_gnd_pad is not None and pitch > 1e-3:
                    d_gnd = math.hypot(ng_xy[0] - tgx, ng_xy[1] - tgy)
                    pen += (0.0 if (d_gnd + 1e-3 < math.hypot(np_xy[0] - tgx, np_xy[1] - tgy)) else 1500.0) + (5000.0 if LineString([np_xy, (tpx, tpy)]).intersects(LineString([ng_xy, (tgx, tgy)])) else 0.0)
                    vcx, vcy = np_xy[0] - ng_xy[0], np_xy[1] - ng_xy[1]
                    vcn = math.hypot(vcx, vcy)
                    score = d_pwr + 0.85 * d_gnd + (1.0 - (((vcx * (tpx - tgx) + vcy * (tpy - tgy)) / (vcn * pitch)) if vcn > 1e-3 else 0.0)) * 35.0 + pen
                else:
                    score = d_pwr + 0.25 * cd + pen
                score += (abs(cd - 0.5 * (min_dist_mil + max_dist_mil)) * 8.0 if (cd < min_dist_mil or cd > max_dist_mil) else 0.0) + max(0.0, 45.0 - float(bpoly.exterior.distance(Point(cx, cy)))) * 0.4
                if score < best_score:
                    best_score, best_choice = score, (round(cx, 2), round(cy, 2), float(ang), round(cd, 2))
        return best_choice

    return _eval(min_dist_mil, max_dist_mil, base_pts) or _eval(max_dist_mil + 10.0, max_dist_mil + 70.0, [])


def detect_misplaced_decoupling_caps(
    doc: PcbDocument, sch_doc: SchematicDocument | None = None, *, project_or_epcb2: str | Path | None = None,
    locked_designators: set[str] | Iterable[str] | None = None, locked_zone_union: Any = None,
    max_ok_dist_mil: float = 250.0, already_adjacent_mil: float = 200.0, cluster_radius_mil: float = 150.0,
    sch_wire_max_dist: float = 60.0, sch_euclid_max_dist: float = 120.0,
) -> list[dict[str, Any]]:
    """Detect misplaced unlocked 2-pin SMD decoupling caps and suggest polarity-aligned placements."""
    locked_u = {str(d).strip().upper() for d in (locked_designators or ()) if str(d).strip()}
    decap_map, all_caps, target_map = {}, [], {}
    for comp in doc.components.values():
        du = (comp.designator or "").strip().upper()
        ext = _extract_decap_pads(doc, comp) if du else None
        if ext is not None:
            all_caps.append((comp, ext[2]))
            if not bool(comp.raw.get("locked")) and du not in locked_u:
                decap_map[du] = (comp, ext[0], ext[1], ext[2])
        elif du and _TARGET_DES_RE.match(du) and not _CAP_DES_RE.match(du):
            target_map[du] = comp
    if not decap_map or not target_map:
        return []
    sch_docs = [sch_doc] if sch_doc is not None else _load_sibling_schematics(doc, project_or_epcb2)
    sch_pairs = _pair_caps_from_schematics(doc, sch_docs, decap_map, target_map, sch_wire_max_dist=sch_wire_max_dist, sch_euclid_max_dist=sch_euclid_max_dist) if sch_docs else {}
    pcb_pairs = _pair_caps_pcb_fallback(doc, decap_map, all_caps, target_map, set(sch_pairs), {(decap_map[cu][3].upper(), tu) for cu, (tu, _) in sch_pairs.items()}, max_ok_dist_mil=max_ok_dist_mil, already_adjacent_mil=already_adjacent_mil, cluster_radius_mil=cluster_radius_mil)
    out, reserved = [], []
    for cap_u, tgt_u, pref_pin, source in [(cu, tu, pn, "schematic") for cu, (tu, pn) in sorted(sch_pairs.items())] + [(cu, tu, None, "pcb_unserved") for cu, tu in sorted(pcb_pairs.items())]:
        comp, pwr_pad, gnd_pad, rail_net = decap_map[cap_u]
        tcomp = target_map[tgt_u]
        tpair = _select_target_pad_pair(doc, tcomp, rail_net, prefer_pin_num=pref_pin)
        if tpair is None or math.hypot(comp.x - tpair[0].center_x, comp.y - tpair[0].center_y) <= max_ok_dist_mil:
            continue
        t_pwr, t_gnd = tpair
        placed = find_optimal_decap_placement(doc, comp, pwr_pad, gnd_pad, t_pwr, t_gnd, extra_occupied=reserved, locked_zone_union=locked_zone_union)
        if placed is not None:
            reserved.append(_component_footprint_geom(doc, comp, at_xy=(placed[0], placed[1]), at_angle=placed[2], margin_mil=6.0))
        out.append({"designator": comp.designator, "near_designator": tcomp.designator, "target_net": rail_net, "target_power_pad": t_pwr.num, "target_gnd_pad": t_gnd.num if t_gnd is not None else None, "current_distance_mil": round(math.hypot(comp.x - t_pwr.center_x, comp.y - t_pwr.center_y), 2), "pair_source": source, "preferred_distance_mil": round(placed[3], 2) if placed is not None else 100.0, "suggested_xy": [placed[0], placed[1]] if placed is not None else None, "suggested_angle": placed[2] if placed is not None else None})
    return out


def plan_misplaced_decoupling_relocations(
    doc: PcbDocument, *, sch_doc: SchematicDocument | None = None, project_or_epcb2: str | Path | None = None,
    locked_designators: set[str] | Iterable[str] | None = None, existing_moves: list[dict[str, Any]] | None = None,
    locked_zone_union: Any = None, max_ok_dist_mil: float = 250.0,
) -> dict[str, Any]:
    """Convert misplaced decoupling cap detections into `relocate_and_route_pcb` move entries."""
    explicit_u = {str(m.get("designator") or "").strip().upper() for m in (existing_moves or []) if isinstance(m, dict) and str(m.get("designator") or "").strip()}
    eff_locked = {str(d).strip().upper() for d in (locked_designators or ()) if str(d).strip()} | explicit_u
    cands = detect_misplaced_decoupling_caps(doc, sch_doc=sch_doc, project_or_epcb2=project_or_epcb2, locked_designators=eff_locked, locked_zone_union=locked_zone_union, max_ok_dist_mil=max_ok_dist_mil)
    moves = [{"designator": c["designator"], "x": c["suggested_xy"][0], "y": c["suggested_xy"][1], "angle": c["suggested_angle"], "near_designator": c["near_designator"], "target_net": c["target_net"], "preferred_distance_mil": c["preferred_distance_mil"], "allow_push_neighbors": False, "pair_source": c["pair_source"], "auto_decap_relocation": True} for c in cands if c["suggested_xy"] is not None]
    return {"candidates": cands, "component_moves": moves, "reroute_nets": sorted({c["target_net"] for c in cands if c["suggested_xy"] is not None}), "unplaceable": [c for c in cands if c["suggested_xy"] is None]}


def relocate_misplaced_decoupling_caps(
    project_or_epcb2: str | Path, *, sch_doc: SchematicDocument | None = None, locked_designators: list[str] | None = None,
    lock_mechanical_anchors: bool = True, auto_lock_core_zones: bool = False, max_ok_dist_mil: float = 250.0,
    confirmed: bool = False, output_dir: str | Path | None = None, validate_erc_drc: bool = False, **router_kwargs: Any,
) -> dict[str, Any]:
    """Standalone HITL-gated API to detect, relocate, and 45° A*-reroute misplaced decoupling caps."""
    from .router_orchestrator import relocate_and_route_pcb
    from .thermal_mcad import detect_mechanical_anchors

    epcb2_path, _ = _resolve_epcb2_path(project_or_epcb2)
    doc = parse_epcb2(epcb2_path)
    locked_set = {str(d).strip().upper() for d in (locked_designators or []) if str(d).strip()}
    if lock_mechanical_anchors:
        locked_set |= {a.designator.strip().upper() for a in detect_mechanical_anchors(doc) if a.designator}
    locked_zone_union: Any = Polygon()
    if auto_lock_core_zones:
        from .pmic_audit import build_locked_core_union

        l_union, l_meta = build_locked_core_union(doc)
        for zm in l_meta:
            zdes = str(zm.get("designator") or "").strip().upper()
            if zdes:
                locked_set.add(zdes)
        if l_union is not None and not l_union.is_empty:
            locked_zone_union = l_union
    plan = plan_misplaced_decoupling_relocations(
        doc, sch_doc=sch_doc, project_or_epcb2=project_or_epcb2,
        locked_designators=locked_set, locked_zone_union=locked_zone_union, max_ok_dist_mil=max_ok_dist_mil,
    )
    if not plan["component_moves"]:
        return {"ok": True, "status": "NO_CHANGES_NEEDED", "applied": False, "needs_confirmation": False, "source_epcb2": str(epcb2_path), "detected_misplaced_decaps": plan["candidates"], "unplaceable_decaps": plan["unplaceable"], "summary": {"moved_components": 0, "all_routed": True}}
    res = relocate_and_route_pcb(
        project_or_epcb2, component_moves=plan["component_moves"], reroute_nets=plan["reroute_nets"],
        locked_designators=sorted(locked_set), lock_mechanical_anchors=lock_mechanical_anchors,
        auto_lock_core_zones=auto_lock_core_zones, output_dir=output_dir, confirmed=confirmed,
        validate_erc_drc=validate_erc_drc, **router_kwargs,
    )
    res["detected_misplaced_decaps"] = plan["candidates"]
    res["unplaceable_decaps"] = plan["unplaceable"]
    return res
