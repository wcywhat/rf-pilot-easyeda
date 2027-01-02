"""PathFinder Negotiated Congestion Multi-Net Rip-up & Reroute PCB Router (v4.6).

Deterministic pure-Python + NumPy/Shapely 2.5D octilinear (45°) PathFinder solver.
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Any, NamedTuple

import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.strtree import STRtree

from ..eprj3.geometry import arc_to_linestring, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import ArcPrimitive, PcbDocument, SafeEpcb2Patcher
from .fixer import _board_bounds_polygon
from .router_arc_geom import append_arc_to_patcher, smooth_polyline_to_tangent_arcs
from .router_astar import _DIRS_8, _build_layer_spatial_index, commit_route_to_doc_and_patcher, discover_signal_routing_layers

_SQRT2, _INF = math.sqrt(2.0), 1e18


@dataclass
class PathFinderNetSpec:
    """Routing task specification for one net in the PathFinder multi-net solver."""

    net: str
    terminals: list[tuple[float, float, int]] = field(default_factory=list)
    width_mil: float = 8.0
    priority: int = 0
    allow_vias: bool = True
    routing_layers: tuple[int, ...] = (1, 2)
    preferred_layers: tuple[int, ...] = ()


@dataclass
class _NetRouteState:
    spec: PathFinderNetSpec
    routed: bool = False
    unroutable_static: bool = False
    branches: list[tuple[list[tuple[int, int, int]], tuple[float, float] | None, tuple[float, float] | None]] = field(default_factory=list)
    core_idx: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
    halo_idx: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
    via_idx: tuple[np.ndarray, np.ndarray] | None = None
    vhalo_idx: tuple[np.ndarray, np.ndarray] | None = None


_NegGrid = NamedTuple("_NegGrid", [("core_occ", np.ndarray), ("halo_occ", np.ndarray), ("history_cost", np.ndarray), ("via_core_occ", np.ndarray), ("via_halo_occ", np.ndarray), ("via_history", np.ndarray)])


@lru_cache(maxsize=64)
def _disc_offsets(radius_q: int, grid_q: int) -> tuple[tuple[int, int], ...]:
    r_mil, g_mil = radius_q / 100.0, grid_q / 100.0
    rc = int(math.ceil(r_mil / max(g_mil, 0.1)))
    return tuple((dx, dy) for dy in range(-rc, rc + 1) for dx in range(-rc, rc + 1) if math.hypot(dx * g_mil, dy * g_mil) < r_mil - 1e-6)


@lru_cache(maxsize=128)
def _diag_step_extra_offsets(radius_q: int, grid_q: int, sdx: int, sdy: int) -> tuple[tuple[int, int], ...]:
    r_mil, g_mil = radius_q / 100.0, grid_q / 100.0
    rc = int(math.ceil(r_mil / max(g_mil, 0.1))) + 1
    end_s = set(_disc_offsets(radius_q, grid_q))
    end_s |= {(dx + sdx, dy + sdy) for dx, dy in end_s}
    extras = {(sdx, 0), (0, sdy)} | {
        (dx, dy) for dy in range(-rc, rc + 1) for dx in range(-rc, rc + 1)
        if (dx, dy) not in end_s and math.hypot((dx - max(0.0, min(1.0, (dx * sdx + dy * sdy) * 0.5)) * sdx) * g_mil, (dy - max(0.0, min(1.0, (dx * sdx + dy * sdy) * 0.5)) * sdy) * g_mil) < r_mil - 1e-6
    }
    return tuple(sorted(extras - end_s))


def _arc_prim(a: dict[str, Any], net: str) -> ArcPrimitive:
    return ArcPrimitive("pf", 0, net, int(a["layer"]), float(a["start_x"]), float(a["start_y"]), float(a["end_x"]), float(a["end_y"]), float(a["angle"]), float(a["width_mil"]))


def _poly_to_segs(net: str, lid: int, pts: list[tuple[float, float]], w_mil: float) -> list[dict[str, Any]]:
    w_r = round(float(w_mil), 4)
    return [
        {"net": net, "layer": lid, "start_x": round(pts[k][0], 4), "start_y": round(pts[k][1], 4), "end_x": round(pts[k + 1][0], 4), "end_y": round(pts[k + 1][1], 4), "width_mil": w_r}
        for k in range(len(pts) - 1) if math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1]) > 0.05
    ]


def _simplify_grid_path(
    nodes: list[tuple[int, int, int]], routing_layers: list[int], grid_to_xy: Any,
    *, split_nodes: set[tuple[int, int, int]] | None = None,
) -> tuple[list[tuple[int, list[tuple[float, float]]]], list[tuple[float, float]]]:
    """Split a 2.5D grid path into collinear-merged same-layer chains & via coordinates."""
    if not nodes:
        return [], []
    splits, raw_chains, via_xys = split_nodes or set(), [], []
    cur_li, cur_pts = nodes[0][0], [(nodes[0][1], nodes[0][2])]
    for idx, (li_n, ix_n, iy_n) in enumerate(nodes[1:], start=1):
        if li_n != cur_li:
            raw_chains.append((cur_li, cur_pts))
            via_xys.append(grid_to_xy(ix_n, iy_n))
            cur_li, cur_pts = li_n, [(ix_n, iy_n)]
        else:
            cur_pts.append((ix_n, iy_n))
            if idx < len(nodes) - 1 and (li_n, ix_n, iy_n) in splits:
                raw_chains.append((cur_li, cur_pts))
                cur_pts = [(ix_n, iy_n)]
    raw_chains.append((cur_li, cur_pts))
    out: list[tuple[int, list[tuple[float, float]]]] = []
    for li_c, gp in raw_chains:
        if len(gp) >= 2:
            m = [gp[0]] + [gp[i] for i in range(1, len(gp) - 1) if (gp[i][0] - gp[i - 1][0]) * (gp[i + 1][1] - gp[i][1]) != (gp[i][1] - gp[i - 1][1]) * (gp[i + 1][0] - gp[i][0]) or (gp[i][0] - gp[i - 1][0]) * (gp[i + 1][0] - gp[i][0]) + (gp[i][1] - gp[i - 1][1]) * (gp[i + 1][1] - gp[i][1]) <= 0] + [gp[-1]]
            out.append((routing_layers[li_c], [grid_to_xy(gx, gy) for gx, gy in m]))
    return out, via_xys


def _normalize_net_specs(doc: PcbDocument, items: list[str | PathFinderNetSpec | dict[str, Any]], default_layers: tuple[int, ...]) -> list[PathFinderNetSpec]:
    specs: list[PathFinderNetSpec] = []
    for item in items:
        if isinstance(item, str):
            d: dict[str, Any] = {"net": item}
        elif isinstance(item, PathFinderNetSpec):
            d = {"net": item.net, "terminals": item.terminals, "width_mil": item.width_mil, "priority": item.priority, "allow_vias": item.allow_vias, "routing_layers": item.routing_layers, "preferred_layers": item.preferred_layers}
        elif isinstance(item, dict):
            d = item
        else:
            raise TypeError(f"Unsupported net spec type: {type(item).__name__}")
        net = str(d["net"]).strip()
        if d.get("terminals"):
            terms = [(float(t[0]), float(t[1]), int(t[2])) for t in d["terminals"]]
        else:
            nu, terms = net.upper(), []
            for p in sorted((p for p in doc.pads.values() if p.net_name.strip().upper() == nu), key=lambda p: (round(p.center_x, 3), round(p.center_y, 3), p.layer_id, p.id)):
                pt = (round(float(p.center_x), 4), round(float(p.center_y), 4), int(p.layer_id))
                if not any(math.hypot(pt[0] - q[0], pt[1] - q[1]) <= 0.1 and pt[2] == q[2] for q in terms):
                    terms.append(pt)
        rl = tuple(int(x) for x in d["routing_layers"]) if d.get("routing_layers") else tuple(default_layers)
        specs.append(PathFinderNetSpec(net, terms, float(d.get("width_mil", 8.0)), int(d.get("priority", 0)), bool(d.get("allow_vias", True)), rl, tuple(int(x) for x in d.get("preferred_layers") or ())))
    return specs


class PathFinderRouter:
    """Deterministic 2.5D PathFinder Negotiated Congestion Multi-Net PCB Router."""

    def __init__(
        self, doc: PcbDocument, *, grid_mil: float = 10.0, min_clearance_mil: float = 6.0,
        routing_layers: tuple[int, ...] | list[int] | str = (1, 2), via_hole_mil: float = 11.811,
        via_dia_mil: float = 23.622, outline_clearance_mil: float = 12.0,
        locked_zones: list[Polygon] | None = None, h_fac: float = 1.25,
        p_fac_0: float = 0.8, p_growth: float = 1.45, p_fac_max: float = 250.0,
    ) -> None:
        self.doc = doc
        bpoly = _board_bounds_polygon(doc)
        if bpoly is None or bpoly.is_empty:
            raise ValueError("Board outline polygon required for PathFinder routing")
        self.board_poly: Polygon = bpoly
        self.routing_layers = discover_signal_routing_layers(doc) if isinstance(routing_layers, str) and routing_layers.strip().lower() == "auto" else [int(lid) for lid in routing_layers]
        if not self.routing_layers:
            raise ValueError("At least one routing layer is required")
        self.layer_to_idx, self.n_layers = {lid: i for i, lid in enumerate(self.routing_layers)}, len(self.routing_layers)
        self.grid_mil = max(2.5, min(25.0, float(grid_mil)))
        self.grid_q, self.min_clearance_mil = int(round(self.grid_mil * 100.0)), max(2.0, float(min_clearance_mil))
        self.via_hole_mil, self.via_dia_mil, self.outline_clearance_mil = float(via_hole_mil), float(via_dia_mil), max(6.0, float(outline_clearance_mil))
        self.locked_zones = [z for z in (locked_zones or []) if z is not None and not z.is_empty]
        self.h_fac, self.p_fac_0, self.p_growth, self.p_fac_max = float(h_fac), float(p_fac_0), float(p_growth), float(p_fac_max)

        minx, miny, maxx, maxy = bpoly.bounds
        self.minx, self.miny = math.floor(minx / self.grid_mil) * self.grid_mil, math.floor(miny / self.grid_mil) * self.grid_mil
        self.nx, self.ny = int(math.ceil((maxx - self.minx) / self.grid_mil)) + 1, int(math.ceil((maxy - self.miny) / self.grid_mil)) + 1
        self.xs, self.ys = self.minx + np.arange(self.nx) * self.grid_mil, self.miny + np.arange(self.ny) * self.grid_mil
        xx, yy = np.meshgrid(self.xs, self.ys)
        in_b = bpoly.buffer(-self.outline_clearance_mil)
        via_b = bpoly.buffer(-(self.outline_clearance_mil + self.via_dia_mil * 0.5))
        if in_b.is_empty:
            in_b = bpoly.buffer(-4.0)
        if via_b.is_empty:
            via_b = bpoly.buffer(-8.0)
        self.in_board: np.ndarray = contains_xy(bpoly if in_b.is_empty else in_b, xx, yy)
        self.via_in_board: np.ndarray = contains_xy(bpoly if via_b.is_empty else via_b, xx, yy)
        if self.locked_zones:
            lmask = contains_xy(unary_union(self.locked_zones).buffer(1e-3), xx, yy)
            self.in_board &= ~lmask
            self.via_in_board &= ~lmask
        n_st = self.n_layers * self.ny * self.nx
        self._best_g, self._stamp, self._parent, self._gen = [_INF] * n_st, [0] * n_st, [-1] * n_st, 0

    def _xy_to_grid(self, x: float, y: float) -> tuple[int, int]:
        return max(0, min(self.nx - 1, int(round((x - self.minx) / self.grid_mil)))), max(0, min(self.ny - 1, int(round((y - self.miny) / self.grid_mil))))

    def _grid_to_xy(self, ix: int, iy: int) -> tuple[float, float]:
        return round(self.minx + ix * self.grid_mil, 4), round(self.miny + iy * self.grid_mil, 4)

    def _rasterize_geom(self, geom: Any, inflate_mil: float, mask: np.ndarray) -> None:
        if geom is None or geom.is_empty:
            return
        g_inf = geom.buffer(inflate_mil) if inflate_mil > 0.0 else geom
        gx0, gy0, gx1, gy1 = g_inf.bounds
        ix0, ix1 = max(0, int(math.floor((gx0 - self.minx) / self.grid_mil))), min(self.nx - 1, int(math.ceil((gx1 - self.minx) / self.grid_mil)))
        iy0, iy1 = max(0, int(math.floor((gy0 - self.miny) / self.grid_mil))), min(self.ny - 1, int(math.ceil((gy1 - self.miny) / self.grid_mil)))
        if ix0 <= ix1 and iy0 <= iy1:
            xx, yy = np.meshgrid(self.xs[ix0 : ix1 + 1], self.ys[iy0 : iy1 + 1])
            mask[iy0 : iy1 + 1, ix0 : ix1 + 1] |= contains_xy(g_inf, xx, yy)

    def _build_static_obstacles(
        self, net_specs: list[PathFinderNetSpec]
    ) -> tuple[dict[str, np.ndarray], dict[str, np.ndarray], dict[tuple[str, int], list[tuple[Any, str]]], list[tuple[Any, str]]]:
        """Build per-net hard static masks & Shapely obstacle lists for exact verification."""
        batch_u = {s.net.strip().upper() for s in net_specs}
        locked_ids = {p.id for d in (self.doc.lines, self.doc.arcs, self.doc.vias) for p in d.values() if p.locked}
        via_ko = [gp for rg in self.doc.regions.values() if rg.prohibits_vias for gp in (parse_complex_polygon(rg.path),) if gp is not None and not gp.is_empty]
        v_clr = self.via_dia_mil * 0.5 + self.min_clearance_mil + 0.5
        base_vblk = ~self.via_in_board.copy()
        for gp in via_ko:
            self._rasterize_geom(gp, v_clr, base_vblk)

        per_net_obs: dict[int, list[tuple[Any, str, str, bool]]] = {li: [] for li in range(self.n_layers)}
        shared_obs: dict[int, list[tuple[Any, str]]] = {li: [] for li in range(self.n_layers)}
        for li, lid in enumerate(self.routing_layers):
            for geom, nu, kind, pid in _build_layer_spatial_index(self.doc, lid, locked_zones=self.locked_zones).items:
                if kind in ("pad", "pad_th"):
                    pbuf = self.via_dia_mil * 0.5 + (14.0 if kind == "pad_th" else 4.0)
                    self._rasterize_geom(geom, max(v_clr, pbuf), base_vblk)
                    per_net_obs[li].append((geom, nu, kind, False)) if nu in batch_u else shared_obs[li].append((geom, f"{kind}:{nu}"))
                elif kind in ("keepout", "locked_zone", "slot"):
                    ge = geom.buffer(max(0.0, 12.0 - self.min_clearance_mil)) if kind == "slot" else geom
                    self._rasterize_geom(ge, max(v_clr, 0.5 * self.grid_mil + 0.25), base_vblk)
                    shared_obs[li].append((ge, kind))
                elif nu not in batch_u:
                    self._rasterize_geom(geom, v_clr, base_vblk)
                    shared_obs[li].append((geom, f"{kind}:{nu}"))
                elif pid in locked_ids:
                    per_net_obs[li].append((geom, nu, f"locked_{kind}", True))

        base_by_w: dict[float, np.ndarray] = {}
        for w_mil in sorted({round(s.width_mil, 3) for s in net_specs}):
            arr = np.broadcast_to(~self.in_board, (self.n_layers, self.ny, self.nx)).copy()
            for li in range(self.n_layers):
                for geom, kind in shared_obs[li]:
                    infl = w_mil * 0.5 + self.min_clearance_mil + 0.5
                    if kind in ("keepout", "locked_zone", "slot"):
                        infl = max(infl, 0.5 * self.grid_mil + 0.25)
                    self._rasterize_geom(geom, infl, arr[li])
            base_by_w[w_mil] = arr

        trk_blk, via_blk, static_obs = {}, {}, {}
        for spec in net_specs:
            nu, hw_clr = spec.net.strip().upper(), spec.width_mil * 0.5 + self.min_clearance_mil + 0.5
            tmask, vmask = base_by_w[round(spec.width_mil, 3)].copy(), base_vblk.copy()
            for li, lid in enumerate(self.routing_layers):
                obs_l = list(shared_obs[li])
                for geom, onu, tag, blk_via in per_net_obs[li]:
                    if onu != nu:
                        self._rasterize_geom(geom, hw_clr, tmask[li])
                        self._rasterize_geom(geom, v_clr, vmask) if blk_via else None
                        obs_l.append((geom, f"{tag}:{onu}"))
                static_obs[(spec.net, lid)] = obs_l
            al_lis = [self.layer_to_idx[l] for l in spec.routing_layers if l in self.layer_to_idx]
            for tx, ty, tlid in spec.terminals:
                gx, gy = self._xy_to_grid(tx, ty)
                for tli in (al_lis if tlid == 12 else ([self.layer_to_idx[tlid]] if tlid in self.layer_to_idx else [])):
                    tmask[tli, gy, gx] = False
            trk_blk[spec.net], via_blk[spec.net] = tmask, vmask
        return trk_blk, via_blk, static_obs, [(gp, "via_keepout") for gp in via_ko]

    def _populate_footprints(self, state: _NetRouteState, vias: list[tuple[int, int]]) -> None:
        """Compute exact grid centerline & clearance halo NumPy index tuples for `state`."""
        nx, ny, w = self.nx, self.ny, state.spec.width_mil
        trk_q, vtrk_q, vv_q = (int(round((r + self.min_clearance_mil + 0.05) * 100.0)) for r in (w, 0.5 * (self.via_dia_mil + w), self.via_dia_mil))
        trk_o, vtrk_o, vv_o = _disc_offsets(trk_q, self.grid_q), _disc_offsets(vtrk_q, self.grid_q), _disc_offsets(vv_q, self.grid_q)
        core_s, halo_s, vhalo_s = set(), set(), set()

        def _add(cx: int, cy: int, offs: tuple[tuple[int, int], ...], li: int | None) -> None:
            for dx, dy in offs:
                qx, qy = cx + dx, cy + dy
                if 0 <= qx < nx and 0 <= qy < ny:
                    vhalo_s.add((qx, qy)) if li is None else halo_s.add((li, qx, qy))

        for path, _, _ in state.branches:
            for idx, (li, ix, iy) in enumerate(path):
                core_s.add((li, ix, iy))
                _add(ix, iy, trk_o, li)
                _add(ix, iy, vtrk_o, None)
                if idx + 1 < len(path) and path[idx + 1][0] == li and path[idx + 1][1] != ix and path[idx + 1][2] != iy:
                    sdx, sdy = path[idx + 1][1] - ix, path[idx + 1][2] - iy
                    _add(ix, iy, _diag_step_extra_offsets(trk_q, self.grid_q, sdx, sdy), li)
                    _add(ix, iy, _diag_step_extra_offsets(vtrk_q, self.grid_q, sdx, sdy), None)
        for vx, vy in vias:
            for li in range(self.n_layers):
                _add(vx, vy, vtrk_o, li)
            _add(vx, vy, vv_o, None)

        def _to_idx(pts: Any, dim3: bool) -> Any:
            if not pts:
                return None
            c = list(zip(*sorted(pts)))
            return (np.asarray(c[0], np.intp), np.asarray(c[2], np.intp), np.asarray(c[1], np.intp)) if dim3 else (np.asarray(c[1], np.intp), np.asarray(c[0], np.intp))

        state.core_idx, state.halo_idx, state.via_idx, state.vhalo_idx = _to_idx(core_s, True), _to_idx(halo_s, True), _to_idx(vias, False), _to_idx(vhalo_s, False)

    @staticmethod
    def _stamp_net(state: _NetRouteState, delta: int, grid: _NegGrid) -> None:
        for idx, arr in ((state.core_idx, grid.core_occ), (state.halo_idx, grid.halo_occ), (state.via_idx, grid.via_core_occ), (state.vhalo_idx, grid.via_halo_occ)):
            if idx is not None:
                arr[idx] += delta

    def _astar_multi_source(
        self, sources: list[tuple[int, int, int]], target_xy: tuple[int, int], target_lis: set[int],
        allowed_lis: list[int], pref_lis: set[int], allow_vias: bool, static_blk: np.ndarray,
        static_vblk: np.ndarray, grid: _NegGrid, p_fac: float, max_exp: int,
        extra_offs: tuple[tuple[int, int], ...] = (),
    ) -> list[tuple[int, int, int]] | None:
        """Fast flat-indexed 2.5D octilinear A* with PathFinder negotiated congestion costs."""
        nx, ny, stride_l, (ex, ey) = self.nx, self.ny, self.ny * self.nx, target_xy
        via_c, bend_45, bend_90, non_pref = 6.0, 0.35, 2.5, (0.35 if pref_lis else 0.0)

        def _h(ix: int, iy: int, li: int) -> float:
            dx, dy = abs(ix - ex), abs(iy - ey)
            return abs(dx - dy) * 2.0 + min(dx, dy) * (_SQRT2 + 1.0) + (0.0 if li in target_lis else via_c)

        self._gen += 1
        gen, best_g, stamp, parent, pq = self._gen, self._best_g, self._stamp, self._parent, []
        for li, sx, sy in sorted(set(sources)):
            si = li * stride_l + sy * nx + sx
            if li in allowed_lis and stamp[si] != gen:
                stamp[si], best_g[si], parent[si] = gen, 0.0, -1
                heapq.heappush(pq, (_h(sx, sy, li), 0.0, si, -1))

        exp, found, dirs = 0, -1, _DIRS_8
        while pq and exp < max_exp:
            _, g_cur, ci, d_prev = heapq.heappop(pq)
            if g_cur > best_g[ci] + 1e-7:
                continue
            exp += 1
            li, rem = divmod(ci, stride_l)
            iy, ix = divmod(rem, nx)
            if ix == ex and iy == ey and li in target_lis:
                found = ci
                break
            b_l, h_l, o_l, c_l = static_blk[li], grid.history_cost[li], grid.halo_occ[li], grid.core_occ[li]
            lp_pen = non_pref if (pref_lis and li not in pref_lis) else 0.0
            for d_i, (ddx, ddy, dmult) in enumerate(dirs):
                bend = 0.0
                if d_prev != -1 and d_prev != d_i:
                    dp = dirs[d_prev][0] * ddx + dirs[d_prev][1] * ddy
                    if dp < 0:
                        continue
                    bend = bend_90 if dp == 0 else bend_45
                qx, qy = ix + ddx, iy + ddy
                if not (0 <= qx < nx and 0 <= qy < ny) or b_l[qy, qx] or (ddx and ddy and (b_l[iy, qx] or b_l[qy, ix])):
                    continue
                occ = int(o_l[qy, qx]) + (1 if (ddx and ddy and c_l[iy, qx] > 0 and c_l[qy, ix] > 0) else 0)
                for edx, edy in extra_offs:
                    rx, ry = qx + edx, qy + edy
                    if 0 <= rx < nx and 0 <= ry < ny and c_l[ry, rx] > 0:
                        occ += int(c_l[ry, rx])
                ng, ni = g_cur + dmult + bend + lp_pen + (1.0 + float(h_l[qy, qx])) * (1.0 + p_fac * occ), li * stride_l + qy * nx + qx
                if stamp[ni] != gen or ng < best_g[ni] - 1e-7:
                    stamp[ni], best_g[ni], parent[ni] = gen, ng, ci
                    heapq.heappush(pq, (ng + _h(qx, qy, li), ng, ni, d_i))
            if allow_vias and not static_vblk[iy, ix]:
                vb_occ, v_hist = int(grid.via_halo_occ[iy, ix]), float(grid.via_history[iy, ix])
                for nli in allowed_lis:
                    if nli != li and not static_blk[nli, iy, ix]:
                        ng, ni = g_cur + via_c + 2.0 * (1.0 + v_hist) * (1.0 + p_fac * (vb_occ + int(grid.halo_occ[nli, iy, ix]))), nli * stride_l + iy * nx + ix
                        if stamp[ni] != gen or ng < best_g[ni] - 1e-7:
                            stamp[ni], best_g[ni], parent[ni] = gen, ng, ci
                            heapq.heappush(pq, (ng + _h(ix, iy, nli), ng, ni, -1))

        if found == -1:
            return None
        path, ic = [], found
        while ic != -1:
            lc, rc = divmod(ic, stride_l)
            path.append((lc, rc % nx, rc // nx))
            ic = parent[ic]
        return path[::-1]

    def _route_single_net(
        self, spec: PathFinderNetSpec, static_blk: np.ndarray, static_vblk: np.ndarray,
        grid: _NegGrid, p_fac: float, max_exp: int, min_w: float,
    ) -> _NetRouteState:
        """Route all terminals of one net via MST Steiner-like sequential multi-source A*."""
        state = _NetRouteState(spec=spec)
        if len(spec.terminals) < 2:
            state.routed = True
            return state
        allowed_lis = [self.layer_to_idx[l] for l in spec.routing_layers if l in self.layer_to_idx]
        pref_lis = {self.layer_to_idx[l] for l in spec.preferred_layers if l in self.layer_to_idx}
        extra_offs = tuple(sorted(set(_disc_offsets(int(round((0.5 * (spec.width_mil + min_w) + self.min_clearance_mil + 0.05) * 100.0)), self.grid_q)) - set(_disc_offsets(int(round((min_w + self.min_clearance_mil + 0.05) * 100.0)), self.grid_q)))) if spec.width_mil > min_w + 1.0 else ()

        def _tlis(tlid: int) -> set[int]:
            return set(allowed_lis) if tlid == 12 else ({self.layer_to_idx[tlid]} if tlid in self.layer_to_idx and self.layer_to_idx[tlid] in allowed_lis else set())

        t0, t0_lis = spec.terminals[0], _tlis(spec.terminals[0][2])
        if not allowed_lis or not t0_lis:
            state.unroutable_static = True
            return state
        gx0, gy0 = self._xy_to_grid(t0[0], t0[1])
        tree_cells, connected, remaining, vias_found = {(li, gx0, gy0) for li in t0_lis}, [t0], list(spec.terminals[1:]), set()
        term_xy = {(li, gx0, gy0): (t0[0], t0[1]) for li in t0_lis}
        while remaining:
            tb = min(remaining, key=lambda t: (min(math.hypot(t[0] - c[0], t[1] - c[1]) for c in connected), t[0], t[1], t[2]))
            tb_lis = _tlis(tb[2])
            if not tb_lis:
                state.unroutable_static = True
                return state
            gxb, gyb = self._xy_to_grid(tb[0], tb[1])
            hit = [(li, gxb, gyb) for li in sorted(tb_lis) if (li, gxb, gyb) in tree_cells]
            if hit:
                state.branches.append(([hit[0]], term_xy.get(hit[0]), (tb[0], tb[1])))
            else:
                path = self._astar_multi_source(sorted(tree_cells), (gxb, gyb), tb_lis, allowed_lis, pref_lis, spec.allow_vias, static_blk, static_vblk, grid, p_fac, max_exp, extra_offs)
                if path is None:
                    return state
                state.branches.append((path, term_xy.get(path[0]), (tb[0], tb[1])))
                tree_cells.update(path)
                vias_found.update((path[i][1], path[i][2]) for i in range(1, len(path)) if path[i][0] != path[i - 1][0])
            for li in tb_lis:
                tree_cells.add((li, gxb, gyb))
                term_xy[(li, gxb, gyb)] = (tb[0], tb[1])
            connected.append(tb)
            remaining.remove(tb)
        state.routed = True
        self._populate_footprints(state, sorted(vias_found))
        return state

    def _build_net_geometry(self, state: _NetRouteState) -> dict[str, Any]:
        """Convert grid branches into minimal 45°/ortho segments & deduplicated vias."""
        spec = state.spec
        out: dict[str, Any] = {"net": spec.net, "routed": state.routed, "width_mil": round(spec.width_mil, 4), "segments": [], "vias": [], "arcs": [], "chains": [], "layers_used": [], "total_length_mil": 0.0, "line_ids": [], "via_ids": [], "arc_ids": [], "clearance_ok": state.routed, "clearance_violations": []}
        if not state.routed or not state.branches:
            return out
        splits = {state.branches[i][0][0] for i in range(1, len(state.branches)) if state.branches[i][0]}
        chains_out, vias_seen, vias = [], set(), []
        for path, s_ex, e_ex in state.branches:
            if len(path) == 1:
                p0 = s_ex or self._grid_to_xy(path[0][1], path[0][2])
                p1 = e_ex or p0
                if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) > 0.05:
                    chains_out.append((self.routing_layers[path[0][0]], [p0, p1]))
                continue
            b_chains, b_vias = _simplify_grid_path(path, self.routing_layers, self._grid_to_xy, split_nodes=splits)
            for vx, vy in b_vias:
                k = (round(vx, 3), round(vy, 3))
                if k not in vias_seen:
                    vias_seen.add(k)
                    vias.append({"net": spec.net, "x": k[0], "y": k[1], "hole_mil": self.via_hole_mil, "diameter_mil": self.via_dia_mil, "suture": False})
            for c_i, (lid_c, pts_c) in enumerate(b_chains):
                pa = list(pts_c)
                if c_i == 0 and s_ex and math.hypot(pa[0][0] - s_ex[0], pa[0][1] - s_ex[1]) > 0.05:
                    pa.insert(0, (round(s_ex[0], 4), round(s_ex[1], 4)))
                if c_i == len(b_chains) - 1 and e_ex and math.hypot(pa[-1][0] - e_ex[0], pa[-1][1] - e_ex[1]) > 0.05:
                    pa.append((round(e_ex[0], 4), round(e_ex[1], 4)))
                chains_out.append((lid_c, pa))
        segs = [s for lid_c, pts_c in chains_out for s in _poly_to_segs(spec.net, lid_c, pts_c, spec.width_mil)]
        out.update({"segments": segs, "vias": vias, "chains": chains_out, "layers_used": sorted({int(s["layer"]) for s in segs}), "total_length_mil": round(sum(math.hypot(s["end_x"] - s["start_x"], s["end_y"] - s["start_y"]) for s in segs), 3)})
        return out

    def _verify_exact_clearance(
        self, net_results: list[dict[str, Any]], static_obs: dict[tuple[str, int], list[tuple[Any, str]]], via_ko: list[tuple[Any, str]]
    ) -> tuple[list[str], list[tuple[str, str, int, float, float]]]:
        """Exact Shapely centerline-to-obstacle & pairwise net-to-net clearance audit."""
        tol, clr, viols, confs = 0.1, self.min_clearance_mil, [], []
        by_net = {nr["net"]: nr for nr in net_results}

        def _rec(msg: str, na: str, nb: str, lid: int, x: float, y: float) -> None:
            viols.append(msg)
            by_net[na]["clearance_violations"].append(msg)
            if nb and nb in by_net:
                by_net[nb]["clearance_violations"].append(msg)
            confs.append((na, nb, lid, x, y))

        def _hits(tree: STRtree | None, items: list[tuple[Any, str]], geom: Any, req: float) -> bool:
            return tree is not None and any(float(geom.distance(items[int(oi)][0])) < req for oi in tree.query(geom.buffer(req)))

        curves: dict[str, list[tuple[int, LineString, float]]] = {}
        vias: dict[str, list[tuple[Point, float]]] = {}
        for nr in net_results:
            nr["clearance_violations"], nr["clearance_ok"] = [], bool(nr["routed"])
            if nr["routed"]:
                curves[nr["net"]] = [(int(s["layer"]), LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]), float(s["width_mil"])) for s in nr["segments"]] + [(int(a["layer"]), arc_to_linestring(_arc_prim(a, nr["net"]), segments=16), float(a["width_mil"])) for a in (nr.get("arcs") or [])]
                vias[nr["net"]] = [(Point(v["x"], v["y"]), float(v.get("diameter_mil", self.via_dia_mil))) for v in nr["vias"]]

        obs_trees = {k: STRtree([g for g, _ in v]) for k, v in static_obs.items() if v}
        vk_tree = STRtree([g for g, _ in via_ko]) if via_ko else None
        all_pads = [(pad_to_geometry(p), p.net_name.strip().upper()) for p in self.doc.pads.values()]
        pad_tree = STRtree([g for g, _ in all_pads]) if all_pads else None

        routed_nrs = [nr for nr in net_results if nr["routed"]]
        for nr in routed_nrs:
            net, nu, l0 = nr["net"], nr["net"].strip().upper(), self.routing_layers[0]
            for lid, ls, w in curves[net]:
                mp = ls.interpolate(0.5, normalized=True)
                if not self.board_poly.contains(ls):
                    _rec(f"{net}: L{lid} exits board", net, "", lid, mp.x, mp.y)
                if _hits(obs_trees.get((net, lid)), static_obs.get((net, lid), []), ls, 0.5 * w + clr - tol):
                    _rec(f"{net}: L{lid} static clr < {clr:.1f}mil", net, "", lid, mp.x, mp.y)
            for vp, vd in vias[net]:
                rv = 0.5 * vd + clr - tol
                if not self.board_poly.contains(vp) or _hits(vk_tree, via_ko, vp, rv):
                    _rec(f"{net}: via violates board/keepout", net, "", l0, vp.x, vp.y)
                if any(_hits(obs_trees.get((net, lv)), static_obs.get((net, lv), []), vp, rv) for lv in self.routing_layers):
                    _rec(f"{net}: via static clr < {clr:.1f}mil", net, "", l0, vp.x, vp.y)
                if pad_tree is not None and any((pnu == nu and float(vp.distance(pg)) < 0.5 * vd) or (pnu != nu and float(vp.distance(pg)) < rv) for pi in pad_tree.query(vp.buffer(rv)) for pg, pnu in (all_pads[int(pi)],)):
                    _rec(f"{net}: via violates pad clearance", net, "", l0, vp.x, vp.y)

        for i, nra in enumerate(routed_nrs):
            na = nra["net"]
            for nrb in routed_nrs[i + 1 :]:
                nb = nrb["net"]
                for la, lsa, wa in curves[na]:
                    for lb, lsb, wb in curves[nb]:
                        if la == lb and float(lsa.distance(lsb)) < 0.5 * (wa + wb) + clr - tol:
                            mp = lsa.interpolate(0.5, normalized=True)
                            _rec(f"{na} vs {nb} L{la}: clr < {clr:.1f}mil", na, nb, la, mp.x, mp.y)
                for n1, v1, n2, c2 in ((na, vias[na], nb, curves[nb]), (nb, vias[nb], na, curves[na])):
                    for vp, vd in v1:
                        if any(float(vp.distance(ls2)) < 0.5 * (vd + w2) + clr - tol for _, ls2, w2 in c2):
                            _rec(f"{n1} via vs {n2}: clr < {clr:.1f}mil", na, nb, self.routing_layers[0], vp.x, vp.y)
                for vpa, vda in vias[na]:
                    if any(float(vpa.distance(vpb)) < 0.5 * (vda + vdb) + clr - tol for vpb, vdb in vias[nb]):
                        _rec(f"{na} via vs {nb} via: clr < {clr:.1f}mil", na, nb, self.routing_layers[0], vpa.x, vpa.y)

        for nr in net_results:
            nr["clearance_ok"] = bool(nr["routed"]) and not nr["clearance_violations"]
        return viols, confs

    def _apply_arc_smoothing(self, net_results: list[dict[str, Any]], static_obs: dict[tuple[str, int], list[tuple[Any, str]]]) -> None:
        """Apply collision-safe `router_arc_geom` tangent filleting with 45° fallback."""
        def _copper(nr: dict[str, Any], lid: int) -> list[Any]:
            gs = [LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]).buffer(0.5 * float(s["width_mil"]), cap_style="round") for s in nr["segments"] if int(s["layer"]) == lid]
            gs.extend(arc_to_linestring(_arc_prim(a, nr["net"]), segments=16).buffer(0.5 * float(a["width_mil"]), cap_style="round") for a in (nr.get("arcs") or []) if int(a["layer"]) == lid)
            return gs + [Point(v["x"], v["y"]).buffer(0.5 * float(v.get("diameter_mil", self.via_dia_mil))) for v in nr["vias"]]

        for nr in net_results:
            if not nr["routed"] or not nr.get("chains"):
                continue
            net, w_mil, new_segs, new_arcs = nr["net"], float(nr["width_mil"]), [], []
            for lid, pts in nr["chains"]:
                if len(pts) < 3:
                    new_segs.extend(_poly_to_segs(net, lid, pts, w_mil))
                    continue
                obs_p = [g for g, _ in static_obs.get((net, lid), [])] + [g for o in net_results if o["net"] != net and o["routed"] for g in _copper(o, lid)]
                sm = smooth_polyline_to_tangent_arcs(pts, layer_id=lid, net_name=net, width_mil=w_mil, foreign_obstacles=unary_union(obs_p) if obs_p else Polygon(), board_poly=self.board_poly, clearance_mil=self.min_clearance_mil)
                if sm["collision_free"] and sm["corners_smoothed"] > 0:
                    new_segs.extend({"net": net, "layer": int(p["layer"]), "start_x": p["start_x"], "start_y": p["start_y"], "end_x": p["end_x"], "end_y": p["end_y"], "width_mil": float(p["width_mil"])} for p in sm["lines"])
                    new_arcs.extend(sm["arcs"])
                else:
                    new_segs.extend(_poly_to_segs(net, lid, pts, w_mil))
            nr["segments"], nr["arcs"] = new_segs, new_arcs
            nr["layers_used"] = sorted({int(s["layer"]) for s in new_segs} | {int(a["layer"]) for a in new_arcs})
            nr["total_length_mil"] = round(sum(math.hypot(s["end_x"] - s["start_x"], s["end_y"] - s["start_y"]) for s in new_segs) + sum(_arc_prim(a, net).length_mil for a in new_arcs), 3)

    def route_nets(
        self, net_specs: list[PathFinderNetSpec], *, max_iterations: int = 25,
        max_expansions_per_net: int = 80000, corner_style: str = "chamfer_45",
    ) -> dict[str, Any]:
        """Run PathFinder negotiated congestion rip-up & reroute across `net_specs`."""
        t0 = time.perf_counter()
        grid = _NegGrid(
            np.zeros((self.n_layers, self.ny, self.nx), np.int32), np.zeros((self.n_layers, self.ny, self.nx), np.int32),
            np.zeros((self.n_layers, self.ny, self.nx), np.float64), np.zeros((self.ny, self.nx), np.int32),
            np.zeros((self.ny, self.nx), np.int32), np.zeros((self.ny, self.nx), np.float64),
        )
        over_hist: list[int] = []
        reroutes, p_fac, converged, iters, final_viols = 0, self.p_fac_0, True, 0, []
        net_results: list[dict[str, Any]] = []

        if net_specs:
            converged = False
            ordered = sorted(net_specs, key=lambda s: (s.priority, -s.width_mil, (max(t[0] for t in s.terminals) - min(t[0] for t in s.terminals) + max(t[1] for t in s.terminals) - min(t[1] for t in s.terminals)) if len(s.terminals) >= 2 else 0.0, s.net))
            min_w = min(s.width_mil for s in ordered)
            trk_blk, via_blk, static_obs, via_ko = self._build_static_obstacles(ordered)
            states: dict[str, _NetRouteState] = {}
            for spec in ordered:
                st = self._route_single_net(spec, trk_blk[spec.net], via_blk[spec.net], grid, p_fac, max_expansions_per_net, min_w)
                st.unroutable_static = (not st.routed) and len(spec.terminals) >= 2
                states[spec.net] = st
                if st.routed:
                    self._stamp_net(st, +1, grid)

            extra_nets: set[str] = set()
            for it in range(max_iterations + 1):
                iters = it + 1
                trk_over, via_over = (grid.core_occ > 0) & (grid.halo_occ > 1), (grid.via_core_occ > 0) & (grid.via_halo_occ > 1)
                n_over = int(np.count_nonzero(trk_over)) + int(np.count_nonzero(via_over))
                over_hist.append(n_over)
                if n_over == 0 and all(st.routed for st in states.values() if not st.unroutable_static):
                    net_results = [self._build_net_geometry(states[s.net]) for s in ordered]
                    final_viols, shap_conf = self._verify_exact_clearance(net_results, static_obs, via_ko)
                    if not final_viols:
                        converged = not any(st.unroutable_static for st in states.values())
                        break
                    extra_nets = set()
                    for na, nb, lid, cx, cy in shap_conf:
                        extra_nets |= {n for n in (na, nb) if n}
                        li_c, (gx_c, gy_c) = self.layer_to_idx.get(lid, 0), self._xy_to_grid(cx, cy)
                        grid.history_cost[li_c, max(0, gy_c - 1) : gy_c + 2, max(0, gx_c - 1) : gx_c + 2] += self.h_fac * 1.5
                        grid.via_history[max(0, gy_c - 1) : gy_c + 2, max(0, gx_c - 1) : gx_c + 2] += self.h_fac * 1.5
                    net_results = []
                if it >= max_iterations:
                    break
                grid.history_cost[trk_over] += self.h_fac
                grid.via_history[via_over] += self.h_fac * 1.5
                p_fac = min(self.p_fac_max, self.p_fac_0 * (self.p_growth ** (it + 1)))

                def _conflicts(st: _NetRouteState) -> int:
                    return (int(np.count_nonzero(grid.halo_occ[st.core_idx] > 1)) if st.core_idx is not None else 0) + (int(np.count_nonzero(grid.via_halo_occ[st.via_idx] > 1)) if st.via_idx is not None else 0)

                conflicting = sorted(
                    (s.priority, -cnt, s.net) for s in ordered if not states[s.net].unroutable_static
                    for cnt in (_conflicts(states[s.net]),) if (not states[s.net].routed) or cnt > 0 or (s.net in extra_nets)
                )
                forced, extra_nets = set(extra_nets), set()
                if not conflicting:
                    break
                rot = it % len(conflicting)
                for _, _, n_name in conflicting[rot:] + conflicting[:rot]:
                    st_old = states[n_name]
                    if (n_name not in forced) and st_old.routed and _conflicts(st_old) == 0:
                        continue
                    if st_old.routed:
                        self._stamp_net(st_old, -1, grid)
                    st_new = self._route_single_net(st_old.spec, trk_blk[n_name], via_blk[n_name], grid, p_fac, max_expansions_per_net, min_w)
                    reroutes += 1
                    if st_new.routed:
                        states[n_name] = st_new
                    self._stamp_net(states[n_name], +1, grid) if states[n_name].routed else None

            if not net_results:
                net_results = [self._build_net_geometry(states[s.net]) for s in ordered]
                final_viols, _ = self._verify_exact_clearance(net_results, static_obs, via_ko)
            if corner_style.strip().lower() == "arc":
                backup = [(list(nr["segments"]), list(nr["arcs"]), list(nr["layers_used"]), nr["total_length_mil"]) for nr in net_results]
                self._apply_arc_smoothing(net_results, static_obs)
                final_viols, _ = self._verify_exact_clearance(net_results, static_obs, via_ko)
                if final_viols:
                    for nr, (os_, oa_, ol_, olen) in zip(net_results, backup):
                        if nr["clearance_violations"]:
                            nr["segments"], nr["arcs"], nr["layers_used"], nr["total_length_mil"] = os_, oa_, ol_, olen
                    final_viols, _ = self._verify_exact_clearance(net_results, static_obs, via_ko)

        by_net = {nr["net"]: nr for nr in net_results}
        ordered_out = [{k: v for k, v in by_net[s.net].items() if k != "chains"} for s in net_specs]
        failed = [nr["net"] for nr in ordered_out if (not nr["routed"]) or (not nr["clearance_ok"])]
        final_over = over_hist[-1] if over_hist else 0
        converged = converged and not failed and not final_viols and final_over == 0
        return {
            "ok": bool(converged and not failed), "converged": bool(converged), "iterations_run": iters,
            "routed_count": sum(1 for nr in ordered_out if nr["routed"] and nr["clearance_ok"]),
            "failed_nets": failed, "total_vias": sum(len(nr["vias"]) for nr in ordered_out),
            "total_segments": sum(len(nr["segments"]) for nr in ordered_out), "net_results": ordered_out,
            "congestion_history_summary": {
                "initial_overused_cells": over_hist[0] if over_hist else 0, "final_overused_cells": final_over,
                "peak_overused_cells": max(over_hist) if over_hist else 0,
                "max_history_cost": round(float(max(grid.history_cost.max(initial=0.0), grid.via_history.max(initial=0.0))), 3),
                "overused_per_iteration": over_hist, "reroutes_total": reroutes,
                "p_fac_final": round(p_fac, 3), "clearance_violations": len(final_viols),
            },
            "elapsed_s": round(time.perf_counter() - t0, 4),
        }


def route_congested_nets_pathfinder(
    doc: PcbDocument, patcher: SafeEpcb2Patcher | None,
    net_names_or_specs: list[str | PathFinderNetSpec | dict[str, Any]],
    *, grid_mil: float = 10.0, min_clearance_mil: float = 6.0, routing_layers: tuple[int, ...] | list[int] | str = (1, 2),
    max_iterations: int = 25, corner_style: str = "chamfer_45", commit: bool = True,
    locked_zones: list[Polygon] | None = None,
) -> dict[str, Any]:
    """Solve congested multi-net PCB routing via PathFinder and optionally commit cleanly."""
    router = PathFinderRouter(doc, grid_mil=grid_mil, min_clearance_mil=min_clearance_mil, routing_layers=routing_layers, locked_zones=locked_zones)
    specs = _normalize_net_specs(doc, net_names_or_specs, tuple(router.routing_layers))
    res = router.route_nets(specs, max_iterations=max_iterations, corner_style=corner_style)
    committed = False
    if commit and patcher is not None and res["converged"]:
        for nr in res["net_results"]:
            if not nr["routed"]:
                continue
            patcher._ensure_net_record(nr["net"])
            lids, vids = commit_route_to_doc_and_patcher(doc, patcher, nr, chamfer_90=False)
            aids = [append_arc_to_patcher(doc, patcher, nr["net"], int(a["layer"]), float(a["start_x"]), float(a["start_y"]), float(a["end_x"]), float(a["end_y"]), float(a["angle"]), float(a["width_mil"]), arc_type=str(a.get("arc_type") or "DOT")) for a in nr.get("arcs") or []]
            nr["line_ids"], nr["via_ids"], nr["arc_ids"] = lids, vids, aids
        committed = True
    res["committed"] = committed
    return res
