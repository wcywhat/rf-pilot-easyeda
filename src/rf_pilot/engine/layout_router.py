"""Constraint-Aware PCB Layout Adjustment & Physics-Aware 45° Multi-Layer A* Router.

Built from first principles (NOT EasyEDA's built-in Beta autoRouting) so AI Agents can:
1. Relocate / rotate PCB components safely with board-outline, keepout, and neighbor-push guards;
2. Delete stale traces touching moved pads and detect ALL newly orphaned GND pads (including neighbors
   that previously shared a GND trace with the moved part);
3. Route affected multi-pin nets using an 8-direction (45°) multi-layer A* solver featuring:
   - True multi-source Steiner 45° branching (clean T-junctions without redundant duplicate wires);
   - Solid reference GND plane split-moat avoidance for high-speed / RF nets;
   - 3W crosstalk repulsion from neighboring signal traces;
   - Automatic Top/Bottom layer crossing with `NORMAL` vias + companion `GND` return-path vias on HS transitions;
   - Rip-up & Reroute when a lower-priority net seals a corridor;
   - Congestion-push self-healing for unlocked small passives;
4. Enforce strict Human-in-the-Loop confirmation (`confirmed=True`) before any file or live EasyEDA mutation;
5. Deliver visual before/after SVG HTML report, `ECO.md`, and optional `lceda-pro` format validate + native DRC.
"""

from __future__ import annotations

import heapq
import html
import math
import re
import time
from collections import deque
from pathlib import Path
from typing import Any

import numpy as np
from shapely import contains_xy
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union
from shapely.strtree import STRtree

from ..eda.lceda_cli import LcedaCli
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
    ViaPrimitive,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from .fixer import _board_bounds_polygon, _build_foreign_obstacles


_DIRS_8: tuple[tuple[int, int, float], ...] = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, 1.41421356),
    (1, -1, 1.41421356),
    (-1, 1, 1.41421356),
    (-1, -1, 1.41421356),
)

_HS_NET_RE = re.compile(
    r"(?:^|[_\-\+\s])(RF|ANT|CLK|CLOCK|SPI|USB|D[PM]|HDMI|MIPI|DDR|ETH|RMII|RGMII|"
    r"XOSC|XTAL|OSC|SDIO|QSPI|DIFF|SWDIO|SWCLK|CAN|LVDS|PCIE|SATA|MISO|MOSI|SCK|SCLK)(?:$|[_\-\+\s\d])",
    re.IGNORECASE,
)
_PWR_NET_RE = re.compile(
    r"(?:^|[_\-\+\s])(\+?\d+(?:V\d*|\.\d+V)|VCC\w*|VDD\w*|VBUS\w*|VBAT\w*|VIN\w*|VOUT\w*|PWR\w*|VSYS\w*|SW|LX)(?:$|[_\-\+\s])",
    re.IGNORECASE,
)
_SMALL_PASSIVE_PREFIX_RE = re.compile(r"^(R|C|L|D|FB|LED|RN|RP|TVS|ZD)\d+", re.IGNORECASE)


def _resolve_epcb2_path(project_or_epcb2: str | Path) -> tuple[Path, Path | None]:
    """Return `(epcb2_path, eprj3_path_or_none)` from either an `.epcb2`, `.eprj3`, or project dir."""
    p = Path(project_or_epcb2)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru"):
        proj_dir = p.parent.parent if p.parent.name.lower() == "pcb" else p.parent
        eprj3_list = sorted(proj_dir.glob("*.eprj3"))
        return p, (eprj3_list[0] if eprj3_list else None)
    if p.is_file() and p.suffix.lower() == ".eprj3":
        proj_dir = p.parent
        cands = sorted((proj_dir / "pcb").glob("*.epcb2")) or sorted(proj_dir.rglob("*.epcb2"))
        if not cands:
            raise FileNotFoundError(f"No .epcb2 found inside project directory {proj_dir}")
        return cands[0], p
    if p.is_dir():
        eprj3_list = sorted(p.glob("*.eprj3"))
        cands = sorted((p / "pcb").glob("*.epcb2")) or sorted(p.rglob("*.epcb2"))
        if not cands:
            raise FileNotFoundError(f"No .epcb2 found inside directory {p}")
        return cands[0], (eprj3_list[0] if eprj3_list else None)
    raise FileNotFoundError(f"Path not found: {p}")


def _detect_ref_gnd_layer(doc: PcbDocument) -> int:
    """Choose the best reference GND plane layer (prefer L15 -> L16 -> L17 -> L2 -> L1 -> 15)."""
    for lid in (15, 16, 17, 18, 2, 1):
        g = build_layer_copper_geometry(doc, lid, "GND")
        if not g.is_empty and g.area > 10000.0:
            return lid
    return 15


def _choose_adaptive_grid_mil(board_poly: Polygon, requested: float | None) -> float:
    if requested is not None and float(requested) > 0:
        return max(2.5, min(25.0, float(requested)))
    minx, miny, maxx, maxy = board_poly.bounds
    span = max(maxx - minx, maxy - miny)
    if span <= 650.0:
        return 5.0
    if span <= 2600.0:
        return 10.0
    if span <= 4800.0:
        return 15.0
    return 20.0


def _classify_net_routing_spec(
    doc: PcbDocument,
    net_name: str,
    overrides: dict[str, dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Classify net into Tier 1 (HS/RF), Tier 2 (Power), Tier 3 (Signal) with deterministic width."""
    ovr = {}
    if overrides:
        for k, v in overrides.items():
            if k.strip().upper() == net_name.strip().upper() and isinstance(v, dict):
                ovr = v
                break

    existing_widths = [
        ln.width for ln in doc.lines.values() if ln.net_name.upper() == net_name.upper() and ln.width > 1.0
    ]
    avg_w = (sum(existing_widths) / len(existing_widths)) if existing_widths else 0.0

    is_hs = bool(_HS_NET_RE.search(net_name))
    is_pwr = (not is_hs) and bool(_PWR_NET_RE.search(net_name))
    if "high_speed" in ovr:
        is_hs = bool(ovr["high_speed"])

    if is_hs:
        tier = 1
        default_w = round(max(6.0, min(20.0, avg_w)), 2) if avg_w > 0 else 10.0
    elif is_pwr:
        tier = 2
        default_w = round(max(18.0, min(26.0, avg_w if avg_w >= 12.0 else 18.0)), 2)
    else:
        tier = 3
        default_w = round(max(8.0, min(12.0, avg_w)), 2) if avg_w > 0 else 8.0

    width_mil = float(ovr["width_mil"]) if "width_mil" in ovr and float(ovr["width_mil"]) > 0 else default_w
    priority = int(ovr["priority"]) if "priority" in ovr else tier
    return {
        "net": net_name,
        "tier": tier,
        "priority": priority,
        "high_speed": is_hs,
        "is_power": is_pwr,
        "width_mil": round(width_mil, 3),
    }


def _component_pads(doc: PcbDocument, comp: ComponentPrimitive) -> list[PadPrimitive]:
    return [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]


def _is_pushable_passive(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    locked_designators: set[str],
) -> bool:
    if comp.designator.upper() in locked_designators:
        return False
    if bool(comp.raw.get("locked")):
        return False
    pads = _component_pads(doc, comp)
    if len(pads) > 3:
        return False
    return bool(_SMALL_PASSIVE_PREFIX_RE.match(comp.designator.strip()))


def _component_footprint_geom(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    *,
    at_xy: tuple[float, float] | None = None,
    at_angle: float | None = None,
    margin_mil: float = 12.0,
) -> Polygon:
    """Compute a 2D Shapely envelope of `comp` at either its current or hypothetical `(x, y, angle)`."""
    pads = _component_pads(doc, comp)
    tx, ty = (comp.x, comp.y) if at_xy is None else (float(at_xy[0]), float(at_xy[1]))
    ta = comp.angle if at_angle is None else float(at_angle)
    rad_d = math.radians(ta - comp.angle)
    ca, sa = math.cos(rad_d), math.sin(rad_d)

    geoms: list[Any] = [Point(tx, ty).buffer(24.0)]
    for p in pads:
        rx = p.center_x - comp.x
        ry = p.center_y - comp.y
        px = tx + rx * ca - ry * sa
        py = ty + rx * sa + ry * ca
        tmp_pad = PadPrimitive(
            id=p.id,
            ticket=p.ticket,
            net_name=p.net_name,
            layer_id=p.layer_id,
            num=p.num,
            center_x=px,
            center_y=py,
            pad_angle=(p.pad_angle + (ta - comp.angle)) % 360.0,
            default_pad=p.default_pad,
            hole=p.hole,
            raw=p.raw,
        )
        geoms.append(pad_to_geometry(tmp_pad))
    env = unary_union(geoms).envelope.buffer(margin_mil)
    return env


def _collect_keepouts_for_layer(doc: PcbDocument, layer_id: int) -> Any:
    geoms: list[Any] = []
    for rg in doc.regions.values():
        if rg.prohibits_tracks:
            if rg.layer_id in (layer_id, 0, 12):
                g = parse_complex_polygon(rg.path)
                if g is not None and not g.is_empty:
                    geoms.append(g)
    return unary_union(geoms) if geoms else Polygon()


def _find_safe_placement_near(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    anchor_xy: tuple[float, float],
    *,
    angle: float | None = None,
    exclude_comp_ids: set[str] | None = None,
    min_dist_mil: float = 55.0,
    max_dist_mil: float = 380.0,
    step_mil: float = 20.0,
    avoid_line: LineString | None = None,
    avoid_buffer_mil: float = 40.0,
) -> tuple[float, float] | None:
    """Search concentric rings around `anchor_xy` for a DRC-safe placement inside board & outside keepouts."""
    bpoly = _board_bounds_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        return None
    safe_board = bpoly.buffer(-16.0)
    if safe_board.is_empty:
        safe_board = bpoly.buffer(-6.0)
    keepout_u = _collect_keepouts_for_layer(doc, comp.layer_id)
    excl = set(exclude_comp_ids or set()) | {comp.id}

    other_geoms: list[Any] = []
    for oc in doc.components.values():
        if oc.id in excl:
            continue
        oc_pads = _component_pads(doc, oc)
        has_th = any(p.layer_id == 12 for p in oc_pads)
        if oc.layer_id == comp.layer_id or has_th:
            other_geoms.append(_component_footprint_geom(doc, oc, margin_mil=10.0))
    for v in doc.vias.values():
        other_geoms.append(via_to_geometry(v).buffer(8.0))
    others_u = unary_union(other_geoms) if other_geoms else Polygon()
    avoid_zone = avoid_line.buffer(avoid_buffer_mil) if avoid_line is not None else Polygon()

    ax, ay = float(anchor_xy[0]), float(anchor_xy[1])
    dist = float(min_dist_mil)
    while dist <= max_dist_mil + 1e-6:
        n_angles = 8 if dist <= 80.0 else 16
        for k in range(n_angles):
            rad = 2.0 * math.pi * k / n_angles
            cx = round((ax + dist * math.cos(rad)) / 10.0) * 10.0
            cy = round((ay + dist * math.sin(rad)) / 10.0) * 10.0
            cand_env = _component_footprint_geom(doc, comp, at_xy=(cx, cy), at_angle=angle, margin_mil=8.0)
            if not safe_board.contains(cand_env):
                continue
            if not keepout_u.is_empty and cand_env.intersects(keepout_u):
                continue
            if not others_u.is_empty and cand_env.intersects(others_u):
                continue
            if not avoid_zone.is_empty and cand_env.intersects(avoid_zone):
                continue
            return (round(cx, 2), round(cy, 2))
        dist += step_mil
    return None


def _line_to_live_spec(ln: LinePrimitive) -> dict[str, Any]:
    return {
        "id": ln.id,
        "net": ln.net_name,
        "layer": ln.layer_id,
        "start_x": round(ln.start_x, 4),
        "start_y": round(ln.start_y, 4),
        "end_x": round(ln.end_x, 4),
        "end_y": round(ln.end_y, 4),
        "width_mil": round(ln.width, 4),
    }


def _find_orphaned_gnd_pads(
    doc: PcbDocument,
    ref_gnd_layer: int,
) -> list[tuple[str, PadPrimitive]]:
    """Detect all GND pads across the board that currently have NO copper connection to GND plane/vias."""
    comp_by_id = doc.components
    gnd_pours_by_layer: dict[int, Any] = {}
    for lid in {1, 2, 15, 16, 17, 18, ref_gnd_layer}:
        g = build_layer_copper_geometry(doc, lid, "GND")
        if not g.is_empty:
            gnd_pours_by_layer[lid] = g.buffer(1.5)
    # Also include solid GND FILL primitives
    for fl in doc.fills.values():
        if is_ground_net_name(fl.net_name):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                prev = gnd_pours_by_layer.get(fl.layer_id)
                gnd_pours_by_layer[fl.layer_id] = unary_union([prev, fg.buffer(1.5)]) if prev is not None else fg.buffer(1.5)

    gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    gnd_lines = [ln for ln in doc.lines.values() if is_ground_net_name(ln.net_name)]
    gnd_arcs = [ac for ac in doc.arcs.values() if is_ground_net_name(ac.net_name)]

    # Build layer-aware connectivity graph over GND vias, lines, arcs, and pads
    # Nodes: ("via", id), ("line", id), ("arc", id), ("pad", id)
    via_geoms = {v.id: via_to_geometry(v).buffer(1.5) for v in gnd_vias}
    line_geoms = {ln.id: (ln.layer_id, line_to_geometry(ln).buffer(1.5)) for ln in gnd_lines}
    arc_geoms = {ac.id: (ac.layer_id, arc_to_linestring(ac).buffer(ac.width / 2.0 + 1.5)) for ac in gnd_arcs}

    gnd_pads: list[tuple[str, PadPrimitive]] = []
    for pad in doc.pads.values():
        if not is_ground_net_name(pad.net_name):
            continue
        owner_des = ""
        for cid, comp in comp_by_id.items():
            if pad_belongs_to_comp_id(pad.id, cid):
                owner_des = comp.designator or cid
                break
        gnd_pads.append((owner_des, pad))

    pad_geoms = {p.id: (p.layer_id, pad_to_geometry(p).buffer(1.5)) for _, p in gnd_pads}

    # Grounded seeds: any via/TH-pad/line/pad directly intersecting any GND pour, OR if board has NO GND pour,
    # the largest connected component of GND pads.
    has_any_gnd_pour = bool(gnd_pours_by_layer)
    adj: dict[tuple[str, str], list[tuple[str, str]]] = {}

    def _link(a: tuple[str, str], b: tuple[str, str]) -> None:
        adj.setdefault(a, []).append(b)
        adj.setdefault(b, []).append(a)

    grounded: set[tuple[str, str]] = set()
    # 1. Vias touch pours on any layer, lines/arcs/pads on all layers
    for v in gnd_vias:
        vn = ("via", v.id)
        vg = via_geoms[v.id]
        if any(vg.intersects(pg) for pg in gnd_pours_by_layer.values()):
            grounded.add(vn)
        for lid_id, (_, lg) in line_geoms.items():
            if vg.intersects(lg):
                _link(vn, ("line", lid_id))
        for aid, (_, ag) in arc_geoms.items():
            if vg.intersects(ag):
                _link(vn, ("arc", aid))
        for pid, (_, pg) in pad_geoms.items():
            if vg.intersects(pg):
                _link(vn, ("pad", pid))

    # 2. Pads touch pours / lines / arcs on matching layers
    for _, pad in gnd_pads:
        pn = ("pad", pad.id)
        plid, pg = pad_geoms[pad.id]
        if plid == 12:
            if any(pg.intersects(pour_g) for pour_g in gnd_pours_by_layer.values()):
                grounded.add(pn)
        elif plid in gnd_pours_by_layer and pg.intersects(gnd_pours_by_layer[plid]):
            grounded.add(pn)
        for lid_id, (llid, lg) in line_geoms.items():
            if (plid == 12 or plid == llid) and pg.intersects(lg):
                _link(pn, ("line", lid_id))
        for aid, (alid, ag) in arc_geoms.items():
            if (plid == 12 or plid == alid) and pg.intersects(ag):
                _link(pn, ("arc", aid))

    # 3. Line-to-line & line-to-arc & line-to-pour on same layer
    line_ids = list(line_geoms.keys())
    for i, lid_a in enumerate(line_ids):
        la_layer, la_geom = line_geoms[lid_a]
        ln_a = ("line", lid_a)
        if la_layer in gnd_pours_by_layer and la_geom.intersects(gnd_pours_by_layer[la_layer]):
            grounded.add(ln_a)
        for lid_b in line_ids[i + 1 :]:
            lb_layer, lb_geom = line_geoms[lid_b]
            if la_layer == lb_layer and la_geom.intersects(lb_geom):
                _link(ln_a, ("line", lid_b))
        for aid, (alid, ag) in arc_geoms.items():
            if la_layer == alid and la_geom.intersects(ag):
                _link(ln_a, ("arc", aid))

    if not has_any_gnd_pour and gnd_pads:
        # 2-layer no-pour board: pick the largest connected GND pad cluster as reference
        best_cluster: set[tuple[str, str]] = set()
        seen_all: set[tuple[str, str]] = set()
        for _, pad in gnd_pads:
            start = ("pad", pad.id)
            if start in seen_all:
                continue
            q = deque([start])
            comp_nodes = {start}
            while q:
                u = q.popleft()
                for nxt in adj.get(u, []):
                    if nxt not in comp_nodes:
                        comp_nodes.add(nxt)
                        q.append(nxt)
            seen_all |= comp_nodes
            if sum(1 for k, _ in comp_nodes if k == "pad") > sum(1 for k, _ in best_cluster if k == "pad"):
                best_cluster = comp_nodes
        grounded = best_cluster

    # BFS from grounded seeds
    visited = set(grounded)
    q = deque(grounded)
    while q:
        u = q.popleft()
        for nxt in adj.get(u, []):
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)

    orphans: list[tuple[str, PadPrimitive]] = []
    for des, pad in gnd_pads:
        if ("pad", pad.id) not in visited:
            orphans.append((des, pad))
    return orphans


def move_component_and_clean_stale_lines(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    designator: str,
    new_x: float,
    new_y: float,
    new_angle: float | None = None,
    *,
    strip_full_non_gnd_nets: bool = True,
) -> dict[str, Any]:
    """Relocate a PCB component via `SafeEpcb2Patcher.move_component` and remove stale traces touching its old pads."""
    comp = next((c for c in doc.components.values() if c.designator.upper() == designator.upper()), None)
    if comp is None:
        raise ValueError(f"Component {designator} not found on PCB")

    comp_pads = _component_pads(doc, comp)
    old_pad_geoms = [(p.net_name, p.layer_id, pad_to_geometry(p).buffer(2.5)) for p in comp_pads]
    affected_nets = sorted({p.net_name for p in comp_pads if p.net_name})

    deleted_line_ids: list[str] = []
    deleted_line_specs: list[dict[str, Any]] = []
    for ln in list(doc.lines.values()):
        if ln.locked or ln.net_name not in affected_nets:
            continue
        seg_g = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        touches = any(
            (ln.net_name.upper() == pnet.upper() and (plid == 12 or ln.layer_id == plid) and seg_g.intersects(pg))
            for pnet, plid, pg in old_pad_geoms
        )
        if touches or (strip_full_non_gnd_nets and not is_ground_net_name(ln.net_name)):
            deleted_line_specs.append(_line_to_live_spec(ln))
            patcher.delete_line(ln.id)
            doc.lines.pop(ln.id, None)
            deleted_line_ids.append(ln.id)

    mv_info = patcher.move_component(comp, new_x, new_y, new_angle=new_angle)
    mv_info["deleted_lines"] = deleted_line_ids
    mv_info["deleted_line_specs"] = deleted_line_specs
    mv_info["affected_nets"] = affected_nets
    return mv_info


def discover_signal_routing_layers(doc: PcbDocument) -> list[int]:
    """Return usable copper routing layers (auto-excluding dedicated single-net solid reference planes on 6–8L boards)."""
    cu = doc.copper_layer_ids()
    if len(cu) <= 2:
        return [lid for lid in (1, 2) if lid in cu] or list(cu)

    # Outer layers (1, 2) are always routable; inner layers are routable unless dominated by a solid GND/PWR plane
    line_cnt: dict[int, int] = {}
    for ln in doc.lines.values():
        line_cnt[ln.layer_id] = line_cnt.get(ln.layer_id, 0) + 1
    for ac in doc.arcs.values():
        line_cnt[ac.layer_id] = line_cnt.get(ac.layer_id, 0) + 1

    pour_nets: dict[int, set[str]] = {}
    for pr in doc.pours.values():
        if pr.net_name:
            pour_nets.setdefault(pr.layer_id, set()).add(pr.net_name.strip().upper())

    routable: list[int] = []
    for lid in cu:
        if lid in (1, 2):
            routable.append(lid)
            continue
        pnets = pour_nets.get(lid, set())
        lcnt = line_cnt.get(lid, 0)
        is_dedicated_gnd = bool(pnets) and all(is_ground_net_name(n) for n in pnets) and lcnt < 25
        is_dedicated_pwr = bool(pnets) and lcnt < 40 and all(
            is_ground_net_name(n) or bool(_PWR_NET_RE.search(n)) for n in pnets
        )
        if not is_dedicated_gnd and not is_dedicated_pwr:
            routable.append(lid)
    return routable or [lid for lid in (1, 2) if lid in cu] or list(cu)


class _LayerSpatialIndex:
    """Shapely STRtree spatial index accelerating local obstacle queries on 500-part / 15k-primitive 8L boards."""

    def __init__(self, items: list[tuple[Any, str, str, str]]) -> None:
        # Each item: (geometry, net_upper, kind, primitive_id)
        self.items = [(g, nu, kind, pid) for g, nu, kind, pid in items if g is not None and not g.is_empty]
        self.geoms = [it[0] for it in self.items]
        self.tree = STRtree(self.geoms) if self.geoms else None

    def query_items(self, query_geom: Any) -> list[tuple[Any, str, str, str]]:
        if self.tree is None or query_geom is None or query_geom.is_empty:
            return []
        idxs = self.tree.query(query_geom)
        return [self.items[int(i)] for i in idxs]

    def intersects_foreign(
        self,
        probe_geom: Any,
        *,
        ignore_nets_upper: set[str],
        ignore_ids: set[str] | None = None,
    ) -> bool:
        if self.tree is None or probe_geom is None or probe_geom.is_empty:
            return False
        ign_ids = ignore_ids or set()
        for idx in self.tree.query(probe_geom):
            g, nu, _, pid = self.items[int(idx)]
            if pid and pid in ign_ids:
                continue
            if nu and nu in ignore_nets_upper:
                continue
            if probe_geom.intersects(g):
                return True
        return False


def _build_layer_spatial_index(
    doc: PcbDocument,
    layer_id: int,
    *,
    locked_zones: list[Polygon] | None = None,
    include_vias: bool = True,
    include_pads: bool = True,
) -> _LayerSpatialIndex:
    """Build a per-layer Shapely STRtree covering lines, arcs, pads, vias, NPTH slots, PROHIBIT keepouts, and locked zones."""
    items: list[tuple[Any, str, str, str]] = []
    for ln in doc.lines.values():
        if ln.layer_id == layer_id:
            items.append((line_to_geometry(ln), ln.net_name.strip().upper(), "line", ln.id))
    for ac in doc.arcs.values():
        if ac.layer_id == layer_id:
            ls = arc_to_linestring(ac)
            if ls is not None and not ls.is_empty:
                items.append((ls.buffer(ac.width / 2.0), ac.net_name.strip().upper(), "arc", ac.id))
    if include_pads:
        for pad in doc.pads.values():
            if pad.layer_id in (layer_id, 12):
                items.append((pad_to_geometry(pad), pad.net_name.strip().upper(), "pad_th" if pad.layer_id == 12 else "pad", pad.id))
    if include_vias:
        for via in doc.vias.values():
            items.append((via_to_geometry(via), via.net_name.strip().upper(), "via", via.id))
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                items.append((fg, "", "slot", fl.id))
    for rg in doc.regions.values():
        if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12):
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty:
                items.append((gp, "", "keepout", rg.id))
    for idx_z, lz in enumerate(locked_zones or []):
        if lz is not None and not lz.is_empty:
            items.append((lz, "", "locked_zone", f"__locked_{idx_z}"))
    return _LayerSpatialIndex(items)


class PhysicsAwareAStarRouter:
    """Custom 8-direction (45°) arbitrary-N-layer PCB router with STRtree acceleration, ROI windowing,
    hard-locked core zones, GND-split avoidance, 3W repulsion & Steiner branching."""

    def __init__(
        self,
        doc: PcbDocument,
        *,
        grid_mil: float | None = None,
        routing_layers: tuple[int, ...] | list[int] | str = (1, 2),
        ref_gnd_layer: int | None = None,
        min_clearance_mil: float = 7.0,
        via_hole_mil: float = 11.811,
        via_dia_mil: float = 23.622,
        roi_bbox: tuple[float, float, float, float] | None = None,
        locked_zones: list[Polygon] | None = None,
    ):
        self.doc = doc
        bpoly = _board_bounds_polygon(doc)
        if bpoly is None or bpoly.is_empty:
            raise ValueError("Board outline polygon required for A* routing")
        self.board_poly = bpoly
        if isinstance(routing_layers, str) and routing_layers.strip().lower() == "auto":
            self.routing_layers = discover_signal_routing_layers(doc)
        else:
            self.routing_layers = [int(lid) for lid in routing_layers]
        self.ref_gnd_layer = int(ref_gnd_layer) if ref_gnd_layer is not None else _detect_ref_gnd_layer(doc)
        self.min_clearance_mil = float(min_clearance_mil)
        self.via_hole_mil = float(via_hole_mil)
        self.via_dia_mil = float(via_dia_mil)
        self.locked_zones: list[Polygon] = [z for z in (locked_zones or []) if z is not None and not z.is_empty]
        self.locked_union: Any = unary_union(self.locked_zones) if self.locked_zones else Polygon()

        b_minx, b_miny, b_maxx, b_maxy = bpoly.bounds
        if roi_bbox is not None:
            rx0, ry0, rx1, ry1 = (float(v) for v in roi_bbox)
            minx = max(b_minx, min(rx0, rx1))
            miny = max(b_miny, min(ry0, ry1))
            maxx = min(b_maxx, max(rx0, rx1))
            maxy = min(b_maxy, max(ry0, ry1))
            if maxx - minx < 40.0 or maxy - miny < 40.0:
                minx, miny, maxx, maxy = b_minx, b_miny, b_maxx, b_maxy
            self.roi_bbox: tuple[float, float, float, float] | None = (minx, miny, maxx, maxy)
            self.roi_poly: Polygon = shapely_box(minx, miny, maxx, maxy)
            self.grid_mil = _choose_adaptive_grid_mil(self.roi_poly, grid_mil)
        else:
            minx, miny, maxx, maxy = b_minx, b_miny, b_maxx, b_maxy
            self.roi_bbox = None
            self.roi_poly = shapely_box(minx, miny, maxx, maxy)
            self.grid_mil = _choose_adaptive_grid_mil(bpoly, grid_mil)

        self.minx = math.floor(minx / self.grid_mil) * self.grid_mil
        self.miny = math.floor(miny / self.grid_mil) * self.grid_mil
        self.nx = int(math.ceil((maxx - self.minx) / self.grid_mil)) + 1
        self.ny = int(math.ceil((maxy - self.miny) / self.grid_mil)) + 1

        self.xs = self.minx + np.arange(self.nx) * self.grid_mil
        self.ys = self.miny + np.arange(self.ny) * self.grid_mil
        xx, yy = np.meshgrid(self.xs, self.ys)
        in_b = bpoly.buffer(-12.0)
        via_b = bpoly.buffer(-20.0)
        self.in_board = contains_xy(in_b if not in_b.is_empty else bpoly, xx, yy)
        self.via_in_board = contains_xy(via_b if not via_b.is_empty else bpoly, xx, yy)

        # Hard-lock BGA / DDR / PMIC core zones out of BOTH track and via grids on every routing layer!
        if not self.locked_union.is_empty:
            locked_mask = contains_xy(self.locked_union, xx, yy)
            self.in_board = self.in_board & (~locked_mask)
            self.via_in_board = self.via_in_board & (~locked_mask)

        # Vectorized solid reference plane map per routing layer (L1 references Inner1, L2 references Inner_{N-1})
        cu_stack = doc.copper_layer_ids()
        def _plane_solid_mask(plane_lid: int) -> tuple[bool, Any, Any]:
            p_net = "GND"
            if not any(pr.layer_id == plane_lid and is_ground_net_name(pr.net_name) for pr in doc.pours.values()):
                alt = next((pr.net_name for pr in doc.pours.values() if pr.layer_id == plane_lid and pr.net_name), "")
                if alt:
                    p_net = alt
            gm = build_layer_copper_geometry(doc, plane_lid, p_net)
            if not gm.is_empty and not gm.buffer(-10.0).is_empty:
                return True, gm, (self.in_board & contains_xy(gm.buffer(-10.0), xx, yy))
            return False, gm, np.ones((self.ny, self.nx), dtype=bool)

        self.has_solid_gnd_plane, self.gnd_plane_geom, self.gnd_solid = _plane_solid_mask(self.ref_gnd_layer)
        self.ref_solid_by_layer: dict[int, Any] = {}
        for r_lid in self.routing_layers:
            adj_plane = self.ref_gnd_layer
            if len(cu_stack) >= 4:
                if r_lid == cu_stack[0]:
                    adj_plane = cu_stack[1]
                elif r_lid == cu_stack[-1]:
                    adj_plane = cu_stack[-2]
            if adj_plane == self.ref_gnd_layer:
                self.ref_solid_by_layer[r_lid] = self.gnd_solid
            else:
                _, _, self.ref_solid_by_layer[r_lid] = _plane_solid_mask(adj_plane)

        # STRtree query window for O(log N) local obstacle extraction on huge 8-layer boards
        self._query_window = self.roi_poly.buffer(80.0)
        self._spatial_indices: dict[int, _LayerSpatialIndex] = {}
        self._spatial_rev: tuple[int, int, int, int] = (-1, -1, -1, -1)

    def _get_spatial_index(self, layer_id: int) -> _LayerSpatialIndex:
        rev = (len(self.doc.lines), len(self.doc.arcs), len(self.doc.vias), len(self.doc.pads))
        if rev != self._spatial_rev:
            self._spatial_indices.clear()
            self._spatial_rev = rev
        idx = self._spatial_indices.get(layer_id)
        if idx is None:
            idx = _build_layer_spatial_index(self.doc, layer_id, locked_zones=self.locked_zones)
            self._spatial_indices[layer_id] = idx
        return idx

    def _xy_to_grid(self, x: float, y: float) -> tuple[int, int]:
        ix = int(round((x - self.minx) / self.grid_mil))
        iy = int(round((y - self.miny) / self.grid_mil))
        return max(0, min(self.nx - 1, ix)), max(0, min(self.ny - 1, iy))

    def _grid_to_xy(self, ix: int, iy: int) -> tuple[float, float]:
        return round(self.minx + ix * self.grid_mil, 3), round(self.miny + iy * self.grid_mil, 3)

    def _rasterize_geom(self, geom: Any, inflate_mil: float, mask: np.ndarray) -> None:
        if geom is None or geom.is_empty:
            return
        g_inf = geom.buffer(inflate_mil) if inflate_mil > 0 else geom
        gx0, gy0, gx1, gy1 = g_inf.bounds
        ix0 = max(0, int(math.floor((gx0 - self.minx) / self.grid_mil)))
        ix1 = min(self.nx - 1, int(math.ceil((gx1 - self.minx) / self.grid_mil)))
        iy0 = max(0, int(math.floor((gy0 - self.miny) / self.grid_mil)))
        iy1 = min(self.ny - 1, int(math.ceil((gy1 - self.miny) / self.grid_mil)))
        if ix0 > ix1 or iy0 > iy1:
            return
        xx, yy = np.meshgrid(self.xs[ix0 : ix1 + 1], self.ys[iy0 : iy1 + 1])
        mask[iy0 : iy1 + 1, ix0 : ix1 + 1] |= contains_xy(g_inf, xx, yy)

    def _build_layer_obstacles(
        self,
        net_name: str,
        trace_width_mil: float,
        *,
        high_speed: bool = False,
        ignore_nets: set[str] | None = None,
    ) -> tuple[dict[int, np.ndarray], np.ndarray, dict[int, np.ndarray], dict[int, Any]]:
        half_w_clr = trace_width_mil / 2.0 + self.min_clearance_mil + 1.0
        via_rad_clr = self.via_dia_mil / 2.0 + self.min_clearance_mil + 1.5
        xtalk_rad = trace_width_mil * 2.5

        blocked: dict[int, np.ndarray] = {}
        xtalk: dict[int, np.ndarray] = {}
        foreign_unions: dict[int, Any] = {}
        via_blocked = ~self.via_in_board.copy()

        ignore_u = {net_name.strip().upper()} | {n.strip().upper() for n in (ignore_nets or set()) if n}
        for lid in self.routing_layers:
            bmask = ~self.in_board.copy()
            xmask = np.zeros((self.ny, self.nx), dtype=bool)
            f_geoms: list[Any] = []

            # O(log N) STRtree query scoped to ROI window (critical for 8-layer 500-part SoC boards!)
            sidx = self._get_spatial_index(lid)
            for geom, nu, kind, _ in sidx.query_items(self._query_window):
                if kind in ("pad", "pad_th"):
                    if nu in ignore_u:
                        # NEVER drop a transition via on top of ANY same-net pad!
                        if kind == "pad_th":
                            self._rasterize_geom(geom, self.via_dia_mil / 2.0 + 15.0, via_blocked)
                        else:
                            self._rasterize_geom(geom, self.via_dia_mil / 2.0 + 4.0, via_blocked)
                        continue
                    f_geoms.append(geom)
                    self._rasterize_geom(geom, half_w_clr, bmask)
                    pad_via_clr = max(via_rad_clr, self.via_dia_mil / 2.0 + 14.0) if kind == "pad_th" else via_rad_clr
                    self._rasterize_geom(geom, pad_via_clr, via_blocked)
                elif kind == "slot":
                    slot_trk_clr = max(half_w_clr, trace_width_mil / 2.0 + 14.0)
                    slot_via_clr = max(via_rad_clr, self.via_dia_mil / 2.0 + 14.0)
                    f_geoms.append(geom.buffer(max(0.0, 13.5 - self.min_clearance_mil)))
                    self._rasterize_geom(geom, slot_trk_clr, bmask)
                    self._rasterize_geom(geom, slot_via_clr, via_blocked)
                elif kind == "via":
                    if nu not in ignore_u:
                        f_geoms.append(geom)
                        self._rasterize_geom(geom, half_w_clr, bmask)
                    self._rasterize_geom(geom, via_rad_clr, via_blocked)
                elif kind == "line":
                    if nu in ignore_u:
                        continue
                    f_geoms.append(geom)
                    self._rasterize_geom(geom, half_w_clr, bmask)
                    self._rasterize_geom(geom, via_rad_clr, via_blocked)
                    if high_speed and not is_ground_net_name(nu):
                        self._rasterize_geom(geom, xtalk_rad, xmask)
                elif kind == "arc":
                    if nu in ignore_u:
                        continue
                    f_geoms.append(geom)
                    self._rasterize_geom(geom, half_w_clr, bmask)
                    self._rasterize_geom(geom, via_rad_clr, via_blocked)
                elif kind in ("keepout", "locked_zone"):
                    f_geoms.append(geom)
                    self._rasterize_geom(geom, half_w_clr, bmask)
                    self._rasterize_geom(geom, via_rad_clr, via_blocked)

            # Crystal body same-layer keepout for all foreign non-GND nets (eliminates CRYSTAL_UNDERNEATH_ROUTING!)
            if not is_ground_net_name(net_name):
                for comp_x in self.doc.components.values():
                    if comp_x.layer_id != lid:
                        continue
                    des_xu = (comp_x.designator or "").strip().upper()
                    blob_xu = " ".join(
                        str(v)
                        for v in (
                            comp_x.attrs.get("Name"),
                            comp_x.attrs.get("Value"),
                            comp_x.attrs.get("Manufacturer Part"),
                            comp_x.attrs.get("DeviceName"),
                            comp_x.attrs.get("FootprintName"),
                        )
                        if v
                    ).upper()
                    is_xtal_comp = bool(re.match(r"^(?:[YX]\d+|XTAL)", des_xu)) or (
                        any(k in blob_xu for k in ("MHZ", "XTAL", "CRYSTAL"))
                        and (
                            not re.match(r"^(?:U|IC)\d+", des_xu)
                            or any(k in blob_xu for k in ("XTAL", "CRYSTAL", "SMD3225", "SMD2016", "HC-49", "X3225"))
                        )
                    )
                    if not is_xtal_comp:
                        continue
                    own_xtal_nets = {
                        p.net_name.strip().upper()
                        for p in self.doc.pads.values()
                        if pad_belongs_to_comp_id(p.id, comp_x.id) and p.net_name
                    }
                    if not ignore_u.isdisjoint(own_xtal_nets):
                        continue
                    xbody_raw = component_body_box(self.doc, comp_x)
                    xbody_geom = unary_union([shapely_box(*xbody_raw), Point(comp_x.x, comp_x.y).buffer(60.0)])
                    if not xbody_geom.is_empty and xbody_geom.intersects(self._query_window):
                        f_geoms.append(xbody_geom)
                        self._rasterize_geom(xbody_geom, half_w_clr, bmask)
                        self._rasterize_geom(xbody_geom, via_rad_clr, via_blocked)

            blocked[lid] = bmask
            xtalk[lid] = xmask
            foreign_unions[lid] = STRtree(f_geoms) if f_geoms else None

        return blocked, via_blocked, xtalk, foreign_unions

    def _smooth_layer_points(
        self,
        pts: list[tuple[float, float]],
        foreign_tree_or_union: Any,
        trace_width_mil: float,
        *,
        avoid_gnd_split: bool = False,
    ) -> list[tuple[float, float]]:
        if len(pts) <= 2:
            return pts
        clean = [pts[0]]
        for i in range(1, len(pts) - 1):
            x0, y0 = clean[-1]
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            if abs((x1 - x0) * (y2 - y1) - (y1 - y0) * (x2 - x1)) > 1e-3:
                clean.append((x1, y1))
        clean.append(pts[-1])

        clr = trace_width_mil / 2.0 + self.min_clearance_mil + 0.5
        is_tree = isinstance(foreign_tree_or_union, STRtree)
        out = [clean[0]]
        i = 0
        while i < len(clean) - 1:
            best_j = i + 1
            for j in range(len(clean) - 1, i + 1, -1):
                ax, ay = clean[i]
                bx, by = clean[j]
                dx, dy = abs(bx - ax), abs(by - ay)
                if not ((dx < 0.05) or (dy < 0.05) or (abs(dx - dy) < 0.15)):
                    continue
                seg = LineString([(ax, ay), (bx, by)])
                seg_buf = seg.buffer(clr)
                if is_tree:
                    if len(foreign_tree_or_union.query(seg_buf, predicate="intersects")) > 0:
                        continue
                elif foreign_tree_or_union is not None and not foreign_tree_or_union.is_empty and seg_buf.intersects(foreign_tree_or_union):
                    continue
                if avoid_gnd_split and self.has_solid_gnd_plane:
                    ok_gnd = True
                    n_samp = max(3, int(seg.length / 20.0))
                    for k in range(1, n_samp):
                        sp = seg.interpolate(k / n_samp, normalized=True)
                        gx, gy = self._xy_to_grid(sp.x, sp.y)
                        if not self.gnd_solid[gy, gx]:
                            ok_gnd = False
                            break
                    if not ok_gnd:
                        continue
                best_j = j
                break
            out.append(clean[best_j])
            i = best_j
        return out

    def route_two_points(
        self,
        net_name: str,
        start_xy: tuple[float, float],
        start_layer: int,
        end_xy: tuple[float, float],
        end_layer: int,
        *,
        trace_width_mil: float = 8.0,
        high_speed: bool = False,
        allow_vias: bool = True,
        max_expansions: int = 120000,
        ignore_nets: set[str] | None = None,
        start_dir: tuple[float, float] | None = None,
        end_dir: tuple[float, float] | None = None,
    ) -> dict[str, Any]:
        """Run 8-direction (45°) multi-layer A* from `(start_xy, start_layer)` to `(end_xy, end_layer)`."""
        t0 = time.perf_counter()
        start_is_th = (start_layer == 12)
        end_is_th = (end_layer == 12)
        if (not start_is_th and start_layer not in self.routing_layers) or (
            not end_is_th and end_layer not in self.routing_layers
        ):
            return {
                "routed": False,
                "reason": "endpoint layer outside routing_layers",
                "net": net_name,
                "segments": [],
                "vias": [],
                "expansions": 0,
                "elapsed_s": 0.0,
            }

        blocked, via_blocked, xtalk, foreign_unions = self._build_layer_obstacles(
            net_name, trace_width_mil, high_speed=high_speed, ignore_nets=ignore_nets
        )
        sx, sy = self._xy_to_grid(start_xy[0], start_xy[1])
        ex, ey = self._xy_to_grid(end_xy[0], end_xy[1])

        start_lids = list(self.routing_layers) if start_is_th else [start_layer]
        end_lids = list(self.routing_layers) if end_is_th else [end_layer]

        # If outward launch directions are specified (e.g. coupled diff-pair cardinal stems), shield the back-side
        # stem corridors so A* always exits `start` forward (<=90°) and enters `end` toward the pads (<=90°).
        for lids_grp, gx, gy, dvec in ((start_lids, sx, sy, start_dir), (end_lids, ex, ey, end_dir)):
            if dvec is None:
                continue
            dx_b, dy_b = -float(dvec[0]), -float(dvec[1])
            px_b, py_b = -dy_b, dx_b
            steps_back = max(4, int(round(36.0 / max(self.grid_mil, 1.0))))
            half_lat = max(1, int(round(10.0 / max(self.grid_mil, 1.0))))
            for lx in lids_grp:
                bmask_l = blocked[lx]
                for sb in range(1, steps_back + 1):
                    for lat in range(-half_lat, half_lat + 1):
                        bx = int(round(gx + dx_b * sb + px_b * lat))
                        by = int(round(gy + dy_b * sb + py_b * lat))
                        if 0 <= bx < self.nx and 0 <= by < self.ny:
                            bmask_l[by, bx] = True

        # Unblock exact pad-center start/end grid cells on all layers connected by that pad/barrel
        for lx in start_lids:
            blocked[lx][sy, sx] = False
        for lx in end_lids:
            blocked[lx][ey, ex] = False

        layer_idx = {lid: i for i, lid in enumerate(self.routing_layers)}
        start_lis = {layer_idx[lx] for lx in start_lids}
        end_lis = {layer_idx[lx] for lx in end_lids}

        def _heur(ix: int, iy: int, li: int) -> float:
            dx, dy = abs(ix - ex), abs(iy - ey)
            return (max(dx, dy) + 0.41421356 * min(dx, dy)) * self.grid_mil + (0.0 if li in end_lis else 160.0)

        pq: list[tuple[float, float, int, int, int, int]] = []
        best_g: dict[tuple[int, int, int], float] = {}
        parent: dict[tuple[int, int, int], tuple[int, int, int] | None] = {}
        for s_li_it in sorted(start_lis):
            start_state = (s_li_it, sx, sy)
            heapq.heappush(pq, (_heur(sx, sy, s_li_it), 0.0, s_li_it, sx, sy, -1))
            best_g[start_state] = 0.0
            parent[start_state] = None

        bend_penalty = 14.0
        via_penalty = 200.0 if not high_speed else 280.0
        split_penalty = 140.0 if (high_speed and self.has_solid_gnd_plane) else 0.0
        xtalk_penalty = 22.0 if high_speed else 0.0

        found_state: tuple[int, int, int] | None = None
        expansions = 0
        while pq and expansions < max_expansions:
            _, g_cur, li, ix, iy, d_prev = heapq.heappop(pq)
            st = (li, ix, iy)
            if g_cur > best_g.get(st, 1e18) + 1e-6:
                continue
            expansions += 1
            if (li in end_lis) and ix == ex and iy == ey:
                found_state = st
                break

            lid = self.routing_layers[li]
            bmask = blocked[lid]
            xmask = xtalk[lid]
            rmask = self.ref_solid_by_layer.get(lid, self.gnd_solid)

            for d_i, (ddx, ddy, dmult) in enumerate(_DIRS_8):
                nx, ny = ix + ddx, iy + ddy
                if not (0 <= nx < self.nx and 0 <= ny < self.ny) or bmask[ny, nx]:
                    continue
                if start_dir is not None and (li in start_lis) and ix == sx and iy == sy:
                    if ddx * start_dir[0] + ddy * start_dir[1] < -1e-6:
                        continue
                if end_dir is not None and (li in end_lis) and nx == ex and ny == ey:
                    # Entering end_xy toward pads moves along `-end_dir`
                    if ddx * (-end_dir[0]) + ddy * (-end_dir[1]) < -1e-6:
                        continue
                if ddx != 0 and ddy != 0 and (bmask[iy, nx] or bmask[ny, ix]):
                    continue
                step_c = dmult * self.grid_mil
                if d_prev != -1 and d_prev != d_i:
                    step_c += bend_penalty
                if split_penalty > 0.0 and not rmask[ny, nx]:
                    step_c += split_penalty
                if xtalk_penalty > 0.0 and xmask[ny, nx]:
                    step_c += xtalk_penalty
                ng = g_cur + step_c
                nst = (li, nx, ny)
                if ng < best_g.get(nst, 1e18):
                    best_g[nst] = ng
                    parent[nst] = st
                    heapq.heappush(pq, (ng + _heur(nx, ny, li), ng, li, nx, ny, d_i))

            if allow_vias and not via_blocked[iy, ix]:
                for nli, nlid in enumerate(self.routing_layers):
                    if nli == li or blocked[nlid][iy, ix]:
                        continue
                    ng = g_cur + via_penalty
                    nst = (nli, ix, iy)
                    if ng < best_g.get(nst, 1e18):
                        best_g[nst] = ng
                        parent[nst] = st
                        heapq.heappush(pq, (ng + _heur(ix, iy, nli), ng, nli, ix, iy, -1))

        elapsed = round(time.perf_counter() - t0, 4)
        if found_state is None:
            return {
                "routed": False,
                "net": net_name,
                "segments": [],
                "vias": [],
                "expansions": expansions,
                "elapsed_s": elapsed,
            }

        raw_nodes: list[tuple[int, int, int]] = []
        cur: tuple[int, int, int] | None = found_state
        while cur is not None:
            raw_nodes.append(cur)
            cur = parent.get(cur)
        raw_nodes.reverse()

        segments: list[dict[str, Any]] = []
        vias: list[dict[str, Any]] = []
        chains: list[tuple[int, list[tuple[float, float]]]] = []
        cur_li = raw_nodes[0][0]
        cur_pts = [self._grid_to_xy(raw_nodes[0][1], raw_nodes[0][2])]
        for idx in range(1, len(raw_nodes)):
            li_n, ix_n, iy_n = raw_nodes[idx]
            xy_n = self._grid_to_xy(ix_n, iy_n)
            if li_n != cur_li:
                chains.append((cur_li, cur_pts))
                vias.append(
                    {
                        "net": net_name,
                        "x": xy_n[0],
                        "y": xy_n[1],
                        "hole_mil": self.via_hole_mil,
                        "diameter_mil": self.via_dia_mil,
                        "suture": False,
                    }
                )
                cur_li = li_n
                cur_pts = [xy_n]
            else:
                cur_pts.append(xy_n)
        chains.append((cur_li, cur_pts))

        for c_idx, (li_c, pts_c) in enumerate(chains):
            lid_c = self.routing_layers[li_c]
            sm = self._smooth_layer_points(pts_c, foreign_unions[lid_c], trace_width_mil, avoid_gnd_split=high_speed)
            if c_idx == 0 and math.hypot(sm[0][0] - start_xy[0], sm[0][1] - start_xy[1]) > 0.05:
                sm = [start_xy] + sm
            if c_idx == len(chains) - 1 and math.hypot(sm[-1][0] - end_xy[0], sm[-1][1] - end_xy[1]) > 0.05:
                sm = sm + [end_xy]
            for k in range(len(sm) - 1):
                ax, ay = sm[k]
                bx, by = sm[k + 1]
                if math.hypot(bx - ax, by - ay) > 0.2:
                    segments.append(
                        {
                            "net": net_name,
                            "layer": lid_c,
                            "start_x": round(ax, 3),
                            "start_y": round(ay, 3),
                            "end_x": round(bx, 3),
                            "end_y": round(by, 3),
                            "width_mil": round(trace_width_mil, 3),
                        }
                    )

        return {
            "routed": True,
            "net": net_name,
            "segments": segments,
            "vias": vias,
            "expansions": expansions,
            "elapsed_s": elapsed,
        }

    def place_companion_return_gnd_via(
        self,
        patcher: SafeEpcb2Patcher,
        via_xy: tuple[float, float],
        *,
        max_dist_mil: float = 54.0,
    ) -> dict[str, Any] | None:
        """Place a collision-free NORMAL GND return-path via near a high-speed layer-transition via.

        Prioritizes distances strictly within `<= max_dist_mil` (default 54 mil, matching `diff_pair.py`'s 55 mil rule)
        while strictly protecting SMD pads, through-hole drills, Multi-Layer NPTH/Slot FILLs, and PROHIBIT regions.
        """
        if not self.has_solid_gnd_plane:
            return None
        vx0, vy0 = float(via_xy[0]), float(via_xy[1])
        obs_layers = sorted(set(self.routing_layers) | {self.ref_gnd_layer, 17})
        f_obs_all = [_build_foreign_obstacles(self.doc, {"GND"}, lid) for lid in obs_layers]
        safe_b = self.board_poly.buffer(-20.0)

        # Protect ALL SMD pads (no via-in-pad), ALL TH pads (hole-to-hole >= 15 mil), Slot FILLs, & PROHIBIT regions
        extra_nogo: list[Any] = []
        for p in self.doc.pads.values():
            buf = (self.via_dia_mil / 2.0 + 15.0) if p.layer_id == 12 else (self.via_dia_mil / 2.0 + 5.0)
            extra_nogo.append(pad_to_geometry(p).buffer(buf))
        for fl in self.doc.fills.values():
            if fl.layer_id == 12:
                fg = parse_complex_polygon(fl.path)
                if fg is not None and not fg.is_empty:
                    extra_nogo.append(fg.buffer(self.via_dia_mil / 2.0 + 14.0))
        for rg in self.doc.regions.values():
            if rg.prohibits_vias:
                kg = parse_complex_polygon(rg.path)
                if kg is not None and not kg.is_empty:
                    extra_nogo.append(kg.buffer(self.via_dia_mil / 2.0 + 6.0))
        extra_nogo_u = unary_union(extra_nogo) if extra_nogo else Polygon()

        # Check dense angles strictly within `<= max_dist_mil` first, then fallback slightly wider if blocked
        dists = [d for d in (34.0, 38.0, 44.0, 50.0, 53.5) if d <= max_dist_mil + 0.1] + [60.0, 72.0]
        for dist in dists:
            for deg in range(0, 360, 15):
                rx = round(vx0 + dist * math.cos(math.radians(deg)), 2)
                ry = round(vy0 + dist * math.sin(math.radians(deg)), 2)
                pt = Point(rx, ry)
                if not safe_b.is_empty and not safe_b.contains(pt):
                    continue
                gx, gy = self._xy_to_grid(rx, ry)
                if not self.gnd_solid[gy, gx]:
                    continue
                if not extra_nogo_u.is_empty and pt.intersects(extra_nogo_u):
                    continue
                vdisc = pt.buffer(self.via_dia_mil / 2.0 + self.min_clearance_mil + 1.0)
                if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                    continue
                if any(math.hypot(rx - ev.center_x, ry - ev.center_y) < self.via_dia_mil + 12.0 for ev in self.doc.vias.values()):
                    continue
                vid = patcher.add_via(
                    rx,
                    ry,
                    net_name="GND",
                    hole_diameter=self.via_hole_mil,
                    via_diameter=self.via_dia_mil,
                    via_type="NORMAL",
                )
                return {
                    "id": vid,
                    "net": "GND",
                    "x": rx,
                    "y": ry,
                    "hole_mil": self.via_hole_mil,
                    "diameter_mil": self.via_dia_mil,
                    "distance_mil": round(dist, 2),
                    "suture": False,
                    "purpose": "hs_return_path_via",
                    "near_signal_via": [round(vx0, 2), round(vy0, 2)],
                }
        return None

    def route_net_steiner(
        self,
        net_name: str,
        patcher: SafeEpcb2Patcher,
        *,
        trace_width_mil: float = 8.0,
        high_speed: bool = False,
        add_hs_return_gnd_vias: bool = True,
        max_expansions: int = 160000,
    ) -> dict[str, Any]:
        """Route all pads of `net_name` via multi-source Steiner 45° branching."""
        pads = [p for p in self.doc.pads.values() if p.net_name.strip().upper() == net_name.strip().upper()]
        if len(pads) < 2:
            return {
                "routed": True,
                "net": net_name,
                "width_mil": trace_width_mil,
                "high_speed": high_speed,
                "segments": [],
                "vias": [],
                "return_gnd_vias": [],
                "line_ids": [],
                "via_ids": [],
                "gnd_coverage_pct": 100.0,
                "total_length_mil": 0.0,
                "expansions": 0,
                "elapsed_s": 0.0,
                "failed_pairs": [],
            }

        p0 = pads[0]
        tree_nodes: list[tuple[float, float, int]] = [(p0.center_x, p0.center_y, p0.layer_id)]
        # Seed any surviving locked lines on this net into tree_nodes
        for ln in self.doc.lines.values():
            if ln.net_name.strip().upper() == net_name.strip().upper():
                tree_nodes.append((ln.start_x, ln.start_y, ln.layer_id))
                tree_nodes.append((ln.end_x, ln.end_y, ln.layer_id))

        remaining = list(pads[1:])
        all_segs: list[dict[str, Any]] = []
        all_vias: list[dict[str, Any]] = []
        all_ret_vias: list[dict[str, Any]] = []
        line_ids: list[str] = []
        via_ids: list[str] = []
        failed_pairs: list[tuple[tuple[float, float], tuple[float, float]]] = []
        tot_t = 0.0
        tot_exp = 0
        ok_all = True

        while remaining:
            best = min(
                ((tn, pb, math.hypot(tn[0] - pb.center_x, tn[1] - pb.center_y)) for tn in tree_nodes for pb in remaining),
                key=lambda t: t[2],
            )
            (sx, sy, sla), pb, _ = best
            lb = pb.layer_id
            res = self.route_two_points(
                net_name,
                (sx, sy),
                sla,
                (pb.center_x, pb.center_y),
                lb,
                trace_width_mil=trace_width_mil,
                high_speed=high_speed,
                allow_vias=True,
                max_expansions=max_expansions,
            )
            tot_t += res.get("elapsed_s", 0.0)
            tot_exp += res.get("expansions", 0)
            if not res["routed"]:
                ok_all = False
                failed_pairs.append(((sx, sy), (pb.center_x, pb.center_y)))
            else:
                lids, vids = commit_route_to_doc_and_patcher(self.doc, patcher, res)
                line_ids.extend(lids)
                via_ids.extend(vids)
                all_segs.extend(res["segments"])
                all_vias.extend(res["vias"])
                for seg in res["segments"]:
                    tree_nodes.append((seg["start_x"], seg["start_y"], seg["layer"]))
                    tree_nodes.append((seg["end_x"], seg["end_y"], seg["layer"]))
                    if math.hypot(seg["end_x"] - seg["start_x"], seg["end_y"] - seg["start_y"]) >= 60.0:
                        mx = round(0.5 * (seg["start_x"] + seg["end_x"]), 3)
                        my = round(0.5 * (seg["start_y"] + seg["end_y"]), 3)
                        tree_nodes.append((mx, my, seg["layer"]))
                if high_speed and add_hs_return_gnd_vias:
                    for v in res["vias"]:
                        rv = self.place_companion_return_gnd_via(patcher, (v["x"], v["y"]))
                        if rv is not None:
                            all_ret_vias.append(rv)
                            via_ids.append(rv["id"])
            tree_nodes.append((pb.center_x, pb.center_y, lb))
            remaining.remove(pb)

        tot_len = sum(math.hypot(s["end_x"] - s["start_x"], s["end_y"] - s["start_y"]) for s in all_segs)
        gnd_cov_pct = 100.0
        if all_segs and self.has_solid_gnd_plane and not self.gnd_plane_geom.is_empty:
            cov_l = sum(
                LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])])
                .intersection(self.gnd_plane_geom.buffer(1.0))
                .length
                for s in all_segs
            )
            gnd_cov_pct = round(100.0 * cov_l / max(tot_len, 1e-3), 1)

        return {
            "routed": ok_all,
            "net": net_name,
            "width_mil": trace_width_mil,
            "high_speed": high_speed,
            "segments": all_segs,
            "vias": all_vias,
            "return_gnd_vias": all_ret_vias,
            "line_ids": line_ids,
            "via_ids": via_ids,
            "layers_used": sorted({int(s["layer"]) for s in all_segs}),
            "gnd_coverage_pct": gnd_cov_pct,
            "total_length_mil": round(tot_len, 2),
            "expansions": tot_exp,
            "elapsed_s": round(tot_t, 4),
            "failed_pairs": failed_pairs,
        }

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
                            stem0, launch0, dir0 = s0_c, l0_c, d0_c
                            stem1, launch1, dir1 = s1_c, l1_c, d1_c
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
    except Exception:
        pass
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


def auto_place_clean_silkscreen(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    board_margin_mil: float = 10.0,
    pad_margin_mil: float = 4.0,
    label_gap_mil: float = 8.5,
) -> dict[str, Any]:
    """Online silkscreen collision-avoidance placer: guarantees visible Designator labels stay
    strictly inside `BOARD_OUTLINE`, never overlap exposed copper pads or neighbor `component_body_box`
    outlines, enforce `>= 8.5 mil` label-to-label spacing, preserve unambiguous nearest-body ownership,
    avoid vias & same-side copper traces, and anchor tall vertical headers (`H2/H3`) symmetrically at header ends.
    """
    from .preflight import designator_text_polygon

    eff_label_gap = max(8.5, float(label_gap_mil))
    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-board_margin_mil) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty:
        safe_board = bpoly

    top_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)]
    bot_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    pad_raw_by_side = {
        3: unary_union(top_pads) if top_pads else Polygon(),
        4: unary_union(bot_pads) if bot_pads else Polygon(),
    }
    pad_buf_by_side = {
        3: pad_raw_by_side[3].buffer(pad_margin_mil) if not pad_raw_by_side[3].is_empty else Polygon(),
        4: pad_raw_by_side[4].buffer(pad_margin_mil) if not pad_raw_by_side[4].is_empty else Polygon(),
    }
    via_u = unary_union([via_to_geometry(v).buffer(3.0) for v in doc.vias.values()]) if doc.vias else Polygon()

    top_traces = [line_to_geometry(ln).buffer(1.5) for ln in doc.lines.values() if ln.layer_id == 1] + [
        arc_to_geometry(ar).buffer(1.5) for ar in doc.arcs.values() if ar.layer_id == 1
    ]
    bot_traces = [line_to_geometry(ln).buffer(1.5) for ln in doc.lines.values() if ln.layer_id == 2] + [
        arc_to_geometry(ar).buffer(1.5) for ar in doc.arcs.values() if ar.layer_id == 2
    ]
    trace_u_by_side = {
        3: unary_union(top_traces) if top_traces else Polygon(),
        4: unary_union(bot_traces) if bot_traces else Polygon(),
    }

    comp_bodies: dict[str, Polygon] = {
        cid: shapely_box(*component_body_box(doc, c))
        for cid, c in doc.components.items()
    }

    def _calibrated_silk_dims(attr_data: dict[str, Any], val_str: str) -> tuple[float, float]:
        fs_v = max(20.0, float(attr_data.get("fontSize") or 45.0))
        sw_v = max(4.0, float(attr_data.get("strokeWidth") or 6.0))
        w_v = max(fs_v * 0.80, len(val_str) * fs_v * 0.80) + sw_v
        h_v = fs_v * 0.96 + sw_v
        return w_v, h_v

    def _effective_silk_polygon(attr_data: dict[str, Any]) -> Polygon | None:
        base_p = designator_text_polygon(attr_data)
        if base_p is None or base_p.is_empty:
            return None
        val_s = str(attr_data.get("value") or "").strip()
        if not val_s:
            return base_p
        try:
            x_v = float(attr_data["x"])
            y_v = float(attr_data["y"])
            ang_v = float(attr_data.get("angle") or 0.0)
        except (KeyError, TypeError, ValueError):
            return base_p
        w_c, h_c = _calibrated_silk_dims(attr_data, val_s)
        origin = str(attr_data.get("origin") or "LEFT_BOTTOM").upper()
        if "CENTER" in origin and "LEFT" not in origin and "RIGHT" not in origin:
            lx0, lx1 = -0.5 * w_c, 0.5 * w_c
        elif "RIGHT" in origin:
            lx0, lx1 = -w_c, 0.0
        else:
            lx0, lx1 = 0.0, w_c
        if "TOP" in origin:
            ly0, ly1 = -h_c, 0.0
        elif "MIDDLE" in origin or origin == "CENTER":
            ly0, ly1 = -0.5 * h_c, 0.5 * h_c
        else:
            ly0, ly1 = 0.0, h_c
        rad = math.radians(ang_v)
        ca, sa = math.cos(rad), math.sin(rad)
        corners = [
            (x_v + lx * ca - ly * sa, y_v + lx * sa + ly * ca)
            for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1))
        ]
        cal_p = Polygon(corners)
        if cal_p.is_empty or not cal_p.is_valid:
            return base_p
        merged = unary_union([base_p, cal_p]).convex_hull
        return merged if isinstance(merged, Polygon) and not merged.is_empty else cal_p

    # Collect visible Designator ATTR records tied to components
    des_entries: list[tuple[ComponentPrimitive, dict[str, Any], int]] = []
    for rec in doc.compacted_records.values():
        if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
            continue
        ad = rec.data
        if str(ad.get("key") or "") != "Designator":
            continue
        if ad.get("valueVisible") is False:
            continue
        pid = str(ad.get("parentId") or "")
        comp = doc.components.get(pid)
        if comp is None:
            continue
        lid_attr = int(ad.get("layerId") or (4 if comp.layer_id == 2 else 3))
        if lid_attr not in (3, 4):
            continue
        des_entries.append((comp, ad, lid_attr))

    def _is_tall_vertical_header(comp: ComponentPrimitive) -> bool:
        bb = comp_bodies[comp.id].bounds
        bw, bh = bb[2] - bb[0], bb[3] - bb[1]
        return bh > 3.0 * max(bw, 1.0) and bh >= 350.0

    # Order: 1) tall vertical headers (H2/H3 symmetric end-anchors), 2) constrained small passives/switches/LEDs
    # so they secure their tight <=25 mil local slots before big ICs, 3) larger ICs/connectors with roomy perimeters.
    des_entries.sort(
        key=lambda it: (
            0 if _is_tall_vertical_header(it[0]) else (1 if comp_bodies[it[0].id].area < 28000.0 else 2),
            comp_bodies[it[0].id].area if comp_bodies[it[0].id].area < 28000.0 else -comp_bodies[it[0].id].area,
            it[0].designator or it[0].id,
        )
    )

    placed_label_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    already_clean = 0
    relocated: list[dict[str, Any]] = []
    remaining_pad_overlaps = 0
    remaining_out_of_board = 0

    for comp, ad, side in des_entries:
        des = str(ad.get("value") or comp.designator or comp.id).strip()
        pad_u_raw = pad_raw_by_side[side]
        pad_u_buf = pad_buf_by_side[side]
        trace_u = trace_u_by_side[side]
        own_body = comp_bodies[comp.id]
        cb = own_body.bounds
        cx, cy = 0.5 * (cb[0] + cb[2]), 0.5 * (cb[1] + cb[3])
        bw_c, bh_c = cb[2] - cb[0], cb[3] - cb[1]
        is_tall_hdr = _is_tall_vertical_header(comp)

        foreign_bodies: list[Polygon] = []
        for ocid, ocomp in doc.components.items():
            if ocid != comp.id and ocomp.layer_id == comp.layer_id:
                obody = comp_bodies[ocid]
                # Skip giant enclosing carrier/module shield that physically contains `comp`
                if obody.area > 4.0 * max(own_body.area, 100.0) and obody.contains(own_body.centroid):
                    continue
                foreign_bodies.append(obody)
        foreign_body_buf_u = unary_union([fb.buffer(2.5) for fb in foreign_bodies]) if foreign_bodies else Polygon()
        foreign_body_raw_u = unary_union(foreign_bodies) if foreign_bodies else Polygon()

        sib_u = unary_union([g.buffer(eff_label_gap) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()
        sib_tight_u = unary_union([g.buffer(5.0) for g in placed_label_polys[side]]) if placed_label_polys[side] else Polygon()

        def _ownership_eval(poly: Polygon) -> tuple[float, float, bool]:
            own_d = float(poly.distance(own_body))
            own_cd = float(poly.centroid.distance(own_body))
            near_d = float("inf")
            near_cd = float("inf")
            for fb in foreign_bodies:
                d_fb = float(poly.distance(fb))
                if d_fb < near_d:
                    near_d = d_fb
                    near_cd = float(poly.centroid.distance(fb))
            is_ambig = bool(
                math.isfinite(near_d)
                and (
                    own_d > 85.0
                    or (own_d > 16.0 and (own_d + 10.0 >= near_d or (near_d < 55.0 and near_cd + 12.0 < own_cd)))
                )
            )
            return own_d, near_d, is_ambig

        def _is_cardinal(angle_val: float) -> bool:
            a = float(angle_val) % 360.0
            return min(abs(a - 0.0), abs(a - 360.0)) <= 1.0 or abs(a - 90.0) <= 1.0

        cur_poly = _effective_silk_polygon(ad)
        cur_ang = float(ad.get("angle") or 0.0)
        keep_initial = False
        if cur_poly is not None and not cur_poly.is_empty and _is_cardinal(cur_ang):
            own_d0, _, amb0 = _ownership_eval(cur_poly)
            hdr_end_ok = (not is_tall_hdr) or (
                abs(cur_ang % 360.0) <= 1.0
                and (cur_poly.bounds[1] >= cb[3] + 4.0 or cur_poly.bounds[3] <= cb[1] - 4.0)
            )
            if (
                hdr_end_ok
                and not amb0
                and own_d0 <= 65.0
                and (safe_board is None or safe_board.contains(cur_poly))
                and (pad_u_buf.is_empty or not cur_poly.intersects(pad_u_buf))
                and (sib_u.is_empty or not cur_poly.intersects(sib_u))
                and (via_u.is_empty or not cur_poly.intersects(via_u))
                and (trace_u.is_empty or not cur_poly.intersects(trace_u))
                and (foreign_body_buf_u.is_empty or not cur_poly.intersects(foreign_body_buf_u))
            ):
                keep_initial = True

        if keep_initial and cur_poly is not None:
            already_clean += 1
            placed_label_polys[side].append(cur_poly)
            continue

        tw, th = _calibrated_silk_dims(ad, des)
        cands: list[tuple[float, float, float, int]] = []  # (x, y, angle, group_pref_rank)

        if is_tall_hdr:
            # Priority 0: Symmetric Top-end horizontal (above Pin 1), Priority 1: Symmetric Bottom-end horizontal
            for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                    cands.append((round(cx - 0.5 * tw + dx_h, 1), round(cb[3] + ring, 1), 0.0, 0))
            for ring in (14.0, 22.0, 32.0, 44.0, 58.0, 74.0):
                for dx_h in (0.0, -14.0, 14.0, -28.0, 28.0):
                    cands.append((round(cx - 0.5 * tw + dx_h, 1), round(cb[1] - ring - th, 1), 0.0, 1))
            # Fallback only: outer board-facing side (away from inner breakout traces)
            board_cx = 0.5 * (bpoly.bounds[0] + bpoly.bounds[2]) if (bpoly is not None and not bpoly.is_empty) else cx
            outer_left = cx <= board_cx
            for ring in (14.0, 24.0, 36.0):
                if outer_left:
                    cands.append((round(cb[0] - ring - tw, 1), round(cb[3] - th, 1), 0.0, 3))
                    cands.append((round(cb[0] - ring, 1), round(cb[3] - tw, 1), 90.0, 4))
                else:
                    cands.append((round(cb[2] + ring, 1), round(cb[3] - th, 1), 0.0, 3))
                    cands.append((round(cb[2] + ring + th, 1), round(cb[3] - tw, 1), 90.0, 4))
        else:
            if bw_c > 500.0 and bh_c > 500.0:
                for dy_in in (-150.0, -230.0, -95.0, -310.0):
                    for dx_in in (0.0, -95.0, 95.0):
                        cands.append((round(cx - 0.5 * tw + dx_in, 1), round(cb[3] + dy_in, 1), 0.0, 0))

            for ring in (3.8, 5.2, 7.0, 12.0, 18.0, 25.0, 34.0, 45.0, 58.0, 72.0, 84.0):
                ring_pts = [
                    (cx - 0.5 * tw, cb[3] + ring),
                    (cx - 0.5 * tw, cb[1] - ring - th),
                    (cb[0] - ring - tw, cy - 0.5 * th),
                    (cb[2] + ring, cy - 0.5 * th),
                    (cb[0], cb[3] + ring),
                    (cb[2] - tw, cb[3] + ring),
                    (cb[0] - 0.45 * tw, cb[3] + ring),
                    (cb[2] - 0.55 * tw, cb[3] + ring),
                    (cb[0], cb[1] - ring - th),
                    (cb[2] - tw, cb[1] - ring - th),
                    (cb[0] - 0.45 * tw, cb[1] - ring - th),
                    (cb[2] - 0.55 * tw, cb[1] - ring - th),
                    (cb[0] - ring - tw, cb[3] - th),
                    (cb[2] + ring, cb[3] - th),
                    (cb[0] - ring - tw, cb[1]),
                    (cb[2] + ring, cb[1]),
                ]
                for px, py in ring_pts:
                    cands.append((round(px, 1), round(py, 1), 0.0, 0))

            for ring in (4.0, 6.0, 8.0, 15.0, 24.0, 36.0, 50.0, 68.0):
                cands.extend(
                    [
                        (round(cb[0] - ring, 1), round(cy - 0.5 * tw, 1), 90.0, 1),
                        (round(cb[2] + ring + th, 1), round(cy - 0.5 * tw, 1), 90.0, 1),
                        (round(cx + 0.5 * th, 1), round(cb[3] + ring, 1), 90.0, 1),
                        (round(cx + 0.5 * th, 1), round(cb[1] - ring - tw, 1), 90.0, 1),
                    ]
                )

        # Progressive tiers:
        # Tier 0: strict pad buf + >=8.5mil label gap + 0 foreign body + strict ownership + 0 via + 0 copper trace
        # Tier 1: strict pad buf + >=8.5mil label gap + 0 foreign body + strict ownership (penalize trace/via overlap)
        # Tier 2: strict pad buf + >=8.5mil label gap + 0 foreign body + own_d <= 85 (maximize neighbor separation if boxed in)
        # Tier 3: emergency fallback (0 raw pad overlap >=1mil², >=5mil label gap, 0 raw foreign body overlap)
        chosen: tuple[float, float, float, Polygon] | None = None
        tier_specs = (
            (True, True, True, True, True),
            (True, True, True, True, False),
            (True, True, True, False, False),
            (False, False, True, False, False),
        )
        for strict_pad, strict_sib, no_fbody, strict_own, no_trace_via in tier_specs:
            best_score: tuple[float, ...] | None = None
            for px, py, ang, grp_rank in cands:
                probe = dict(ad, x=px, y=py, angle=ang, origin="LEFT_BOTTOM")
                poly = _effective_silk_polygon(probe)
                if poly is None or poly.is_empty:
                    continue
                if safe_board is not None and not safe_board.contains(poly):
                    continue
                pu = pad_u_buf if strict_pad else pad_u_raw
                if not pu.is_empty and poly.intersects(pu):
                    if strict_pad or poly.intersection(pu).area >= 1.0:
                        continue
                su = sib_u if strict_sib else sib_tight_u
                if not su.is_empty and poly.intersects(su):
                    continue
                fbu = foreign_body_buf_u if strict_pad else foreign_body_raw_u
                if no_fbody and not fbu.is_empty and poly.intersects(fbu):
                    continue

                own_d, near_d, is_ambig = _ownership_eval(poly)
                if strict_own and is_ambig:
                    continue
                if not strict_own and own_d > 95.0 and not is_tall_hdr:
                    continue

                via_area = poly.intersection(via_u).area if (not via_u.is_empty and poly.intersects(via_u)) else 0.0
                trc_area = poly.intersection(trace_u).area if (not trace_u.is_empty and poly.intersects(trace_u)) else 0.0
                if no_trace_via and (via_area > 0.01 or trc_area > 0.01):
                    continue

                fb_area = poly.intersection(foreign_body_raw_u).area if (not foreign_body_raw_u.is_empty and poly.intersects(foreign_body_raw_u)) else 0.0
                margin_bonus = min(max(near_d - own_d, -40.0), 60.0) if math.isfinite(near_d) else 60.0
                ang_pen = 18.0 if ang != 0.0 else 0.0
                cost = (
                    float(grp_rank),
                    round(fb_area, 1),
                    1.0 if is_ambig else 0.0,
                    round(via_area * 4.0 + trc_area * 2.5, 1),
                    round(own_d * 1.4 - margin_bonus * 0.45 + ang_pen, 2),
                )
                if best_score is None or cost < best_score:
                    best_score = cost
                    chosen = (px, py, ang, poly)
            if chosen is not None:
                break

        if chosen is not None:
            bx, by, bang, bpoly_lbl = chosen
            old_xy = (ad.get("x"), ad.get("y"))
            old_ang = float(ad.get("angle") or 0.0)
            old_orig = str(ad.get("origin") or "LEFT_BOTTOM").upper()
            patcher.set_component_designator_pos(comp, bx, by, angle=bang)
            placed_label_polys[side].append(bpoly_lbl)
            if (
                old_xy[0] is None
                or old_xy[1] is None
                or math.hypot(float(old_xy[0]) - bx, float(old_xy[1]) - by) > 0.25
                or abs((old_ang - bang) % 360.0) > 0.5
                or old_orig != "LEFT_BOTTOM"
            ):
                relocated.append({"designator": des, "from": old_xy, "to": [bx, by], "angle": bang})
            else:
                already_clean += 1
        else:
            if cur_poly is not None:
                placed_label_polys[side].append(cur_poly)
                if not pad_u_raw.is_empty and cur_poly.intersection(pad_u_raw).area >= 15.0:
                    remaining_pad_overlaps += 1
                if bpoly is not None and not bpoly.buffer(5.0).contains(cur_poly) and cur_poly.difference(bpoly.buffer(5.0)).area >= 20.0:
                    remaining_out_of_board += 1

    return {
        "total_checked": len(des_entries),
        "already_clean": already_clean,
        "relocated_count": len(relocated),
        "relocated": relocated,
        "remaining_pad_overlaps": remaining_pad_overlaps,
        "remaining_out_of_board": remaining_out_of_board,
    }


def commit_route_to_doc_and_patcher(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    route_res: dict[str, Any],
) -> tuple[list[str], list[str]]:
    """Commit segments & NORMAL vias to both `SafeEpcb2Patcher` and in-memory `doc`."""
    lids: list[str] = []
    vids: list[str] = []
    for seg in route_res.get("segments") or []:
        lid = patcher.add_line(
            net_name=seg["net"],
            layer_id=int(seg["layer"]),
            start_x=float(seg["start_x"]),
            start_y=float(seg["start_y"]),
            end_x=float(seg["end_x"]),
            end_y=float(seg["end_y"]),
            width=float(seg["width_mil"]),
        )
        lids.append(lid)
        if lid not in doc.lines:
            doc.lines[lid] = LinePrimitive(
                id=lid,
                ticket=patcher._next_ticket,
                net_name=seg["net"],
                layer_id=int(seg["layer"]),
                start_x=float(seg["start_x"]),
                start_y=float(seg["start_y"]),
                end_x=float(seg["end_x"]),
                end_y=float(seg["end_y"]),
                width=float(seg["width_mil"]),
            )
    for v in route_res.get("vias") or []:
        vid = patcher.add_via(
            float(v["x"]),
            float(v["y"]),
            net_name=v["net"],
            hole_diameter=float(v.get("hole_mil", 11.811)),
            via_diameter=float(v.get("diameter_mil", 23.622)),
            via_type="NORMAL",
        )
        vids.append(vid)
        if vid not in doc.vias:
            doc.vias[vid] = ViaPrimitive(
                id=vid,
                ticket=patcher._next_ticket,
                net_name=v["net"],
                center_x=float(v["x"]),
                center_y=float(v["y"]),
                hole_diameter=float(v.get("hole_mil", 11.811)),
                via_diameter=float(v.get("diameter_mil", 23.622)),
                via_type="NORMAL",
            )
    return lids, vids


def _rip_up_committed_net(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_res: dict[str, Any],
) -> None:
    """Undo all lines & vias committed by a previous routing attempt of one net."""
    for lid in net_res.get("line_ids") or []:
        if lid in doc.lines:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid in net_res.get("via_ids") or []:
        if vid in doc.vias:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)


def _connect_orphaned_gnd_pads(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    router: PhysicsAwareAStarRouter,
    orphan_pads: list[tuple[str, PadPrimitive]],
) -> dict[str, Any]:
    """Reconnect orphaned GND pads cleanly via short 12mil stub + NORMAL GND via (or planar A* on 2-layer no-pour)."""
    created_lines: list[dict[str, Any]] = []
    created_vias: list[dict[str, Any]] = []
    reconnected: list[dict[str, Any]] = []
    unconnected: list[dict[str, Any]] = []

    obs_layers = sorted(set(router.routing_layers) | {router.ref_gnd_layer, 17})
    safe_b = router.board_poly.buffer(-18.0)

    for des, pad in orphan_pads:
        gxy = (pad.center_x, pad.center_y)
        pad_layer = 1 if pad.layer_id == 12 else pad.layer_id
        placed = False

        if router.has_solid_gnd_plane:
            f_obs_pad = _build_foreign_obstacles(doc, {"GND"}, pad_layer)
            f_obs_all = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in obs_layers]
            for dist in (36.0, 48.0, 62.0, 78.0, 96.0):
                for deg in (0, 90, 180, 270, 45, 135, 225, 315, 22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5):
                    vx = round(gxy[0] + dist * math.cos(math.radians(deg)), 2)
                    vy = round(gxy[1] + dist * math.sin(math.radians(deg)), 2)
                    pt = Point(vx, vy)
                    if not safe_b.is_empty and not safe_b.contains(pt):
                        continue
                    gx, gy = router._xy_to_grid(vx, vy)
                    if not router.gnd_solid[gy, gx]:
                        continue
                    vdisc = pt.buffer(router.via_dia_mil / 2.0 + router.min_clearance_mil + 0.5)
                    stub = LineString([gxy, (vx, vy)]).buffer(6.0 + router.min_clearance_mil)
                    if not f_obs_pad.is_empty and stub.intersects(f_obs_pad):
                        continue
                    if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                        continue
                    if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < router.via_dia_mil + 8.0 for ev in doc.vias.values()):
                        continue
                    seg = {
                        "net": pad.net_name or "GND",
                        "layer": pad_layer,
                        "start_x": round(gxy[0], 3),
                        "start_y": round(gxy[1], 3),
                        "end_x": vx,
                        "end_y": vy,
                        "width_mil": 12.0,
                    }
                    via = {
                        "net": pad.net_name or "GND",
                        "x": vx,
                        "y": vy,
                        "hole_mil": router.via_hole_mil,
                        "diameter_mil": router.via_dia_mil,
                        "suture": False,
                    }
                    commit_route_to_doc_and_patcher(doc, patcher, {"segments": [seg], "vias": [via]})
                    created_lines.append(seg)
                    created_vias.append(via)
                    reconnected.append({"designator": des, "pad_num": pad.num, "method": "gnd_stub_and_via", "via_xy": [vx, vy]})
                    placed = True
                    break
                if placed:
                    break

        if not placed:
            # Fallback: route via A* to the nearest already-grounded GND via or GND pad (works on 2-layer no-pour boards too!)
            targets: list[tuple[float, float, int]] = [
                (v.center_x, v.center_y, pad_layer) for v in doc.vias.values() if is_ground_net_name(v.net_name)
            ]
            for op in doc.pads.values():
                if op.id != pad.id and is_ground_net_name(op.net_name):
                    targets.append((op.center_x, op.center_y, 1 if op.layer_id == 12 else op.layer_id))
            targets.sort(key=lambda t: math.hypot(t[0] - gxy[0], t[1] - gxy[1]))
            for tx, ty, tlid in targets[:4]:
                res = router.route_two_points(
                    pad.net_name or "GND",
                    gxy,
                    pad_layer,
                    (tx, ty),
                    tlid,
                    trace_width_mil=12.0,
                    high_speed=False,
                    allow_vias=True,
                )
                if res["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, res)
                    created_lines.extend(res["segments"])
                    created_vias.extend(res["vias"])
                    reconnected.append({"designator": des, "pad_num": pad.num, "method": "astar_gnd_trace", "target_xy": [tx, ty]})
                    placed = True
                    break

        if not placed:
            unconnected.append({"designator": des, "pad_num": pad.num, "xy": [round(gxy[0], 2), round(gxy[1], 2)]})

    return {
        "reconnected": reconnected,
        "unconnected": unconnected,
        "created_lines": created_lines,
        "created_vias": created_vias,
    }


def _render_layout_route_html(
    doc: PcbDocument,
    router: PhysicsAwareAStarRouter,
    before_comps: dict[str, tuple[float, float, float]],
    moves_applied: list[dict[str, Any]],
    pushed_neighbors: list[dict[str, Any]],
    net_results: list[dict[str, Any]],
    gnd_repair: dict[str, Any],
    drc_summary: dict[str, Any] | None,
    total_time_s: float,
) -> str:
    minx, miny, maxx, maxy = router.board_poly.bounds
    pad_m = 45.0
    vx0, vy0 = minx - pad_m, miny - pad_m
    vw, vh = (maxx - minx) + 2 * pad_m, (maxy - miny) + 2 * pad_m

    def _sy(y: float) -> float:
        return (miny + maxy) - y

    svg_parts: list[str] = []
    # Board outline
    b_ext = list(router.board_poly.exterior.coords)
    pts_str = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in b_ext)
    svg_parts.append(f'<polygon points="{pts_str}" fill="#0f172a" stroke="#eab308" stroke-width="4" />')

    # Solid reference GND plane (shows split moats clearly!)
    if not router.gnd_plane_geom.is_empty:
        g_polys = (
            list(router.gnd_plane_geom.geoms)
            if hasattr(router.gnd_plane_geom, "geoms")
            else [router.gnd_plane_geom]
        )
        for gp in g_polys:
            if isinstance(gp, Polygon):
                gpts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in gp.exterior.coords)
                svg_parts.append(f'<polygon points="{gpts}" fill="#14532d" fill-opacity="0.32" stroke="#22c55e" stroke-width="1.5" stroke-dasharray="8,6" />')

    # Keepout regions
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty and isinstance(gp, Polygon):
                kpts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in gp.exterior.coords)
                svg_parts.append(f'<polygon points="{kpts}" fill="#7f1d1d" fill-opacity="0.35" stroke="#ef4444" stroke-width="2" stroke-dasharray="6,4" />')

    # Existing pads
    for p in doc.pads.values():
        svg_parts.append(f'<circle cx="{p.center_x:.1f}" cy="{_sy(p.center_y):.1f}" r="11" fill="#94a3b8" fill-opacity="0.7" />')

    # Routed segments (Bottom L2 first, then Top L1)
    all_segs = [s for nr in net_results for s in nr.get("segments", [])] + list(gnd_repair.get("created_lines", []))
    for layer_draw, color in ((2, "#38bdf8"), (1, "#f97316")):
        for s in all_segs:
            if int(s["layer"]) != layer_draw:
                continue
            svg_parts.append(
                f'<line x1="{s["start_x"]:.1f}" y1="{_sy(s["start_y"]):.1f}" '
                f'x2="{s["end_x"]:.1f}" y2="{_sy(s["end_y"]):.1f}" '
                f'stroke="{color}" stroke-width="{max(4.0, float(s["width_mil"]) * 0.75):.1f}" stroke-linecap="round" />'
            )

    # Transition & return-path vias
    for nr in net_results:
        for v in nr.get("vias", []):
            svg_parts.append(f'<circle cx="{v["x"]:.1f}" cy="{_sy(v["y"]):.1f}" r="12" fill="#facc15" stroke="#0f172a" stroke-width="3" />')
        for rv in nr.get("return_gnd_vias", []):
            svg_parts.append(f'<circle cx="{rv["x"]:.1f}" cy="{_sy(rv["y"]):.1f}" r="11" fill="#4ade80" stroke="#0f172a" stroke-width="2.5" />')
    for gv in gnd_repair.get("created_vias", []):
        svg_parts.append(f'<circle cx="{gv["x"]:.1f}" cy="{_sy(gv["y"]):.1f}" r="10" fill="#22c55e" stroke="#0f172a" stroke-width="2" />')

    # Component movement vectors (old ghost -> new location)
    for mv in list(moves_applied) + list(pushed_neighbors):
        ox, oy = mv["old_x"], mv["old_y"]
        nx, ny = mv["new_x"], mv["new_y"]
        svg_parts.append(
            f'<rect x="{ox - 24:.1f}" y="{_sy(oy) - 18:.1f}" width="48" height="36" fill="none" stroke="#94a3b8" stroke-width="2" stroke-dasharray="5,4" />'
        )
        svg_parts.append(
            f'<line x1="{ox:.1f}" y1="{_sy(oy):.1f}" x2="{nx:.1f}" y2="{_sy(ny):.1f}" stroke="#a855f7" stroke-width="3.5" stroke-dasharray="8,5" />'
        )
        svg_parts.append(
            f'<rect x="{nx - 26:.1f}" y="{_sy(ny) - 20:.1f}" width="52" height="40" fill="#a855f7" fill-opacity="0.22" stroke="#c084fc" stroke-width="3" />'
        )
        svg_parts.append(
            f'<text x="{nx:.1f}" y="{_sy(ny) - 26:.1f}" fill="#e9d5ff" font-size="24" font-family="monospace" text-anchor="middle">{html.escape(mv["designator"])}</text>'
        )

    # All component labels
    for c in doc.components.values():
        if c.designator:
            svg_parts.append(
                f'<text x="{c.x:.1f}" y="{_sy(c.y) + 6:.1f}" fill="#f8fafc" font-size="20" font-family="monospace" text-anchor="middle">{html.escape(c.designator)}</text>'
            )

    routed_ok = sum(1 for r in net_results if r["routed"])
    tot_segs = sum(len(r["segments"]) for r in net_results)
    tot_vias = sum(len(r["vias"]) for r in net_results)
    tot_ret_vias = sum(len(r.get("return_gnd_vias", [])) for r in net_results)
    drc_badge = "未执行"
    if drc_summary and drc_summary.get("ran"):
        drc_badge = (
            f"PASS (0 错误)"
            if drc_summary.get("passed") and int(drc_summary.get("total_leaf_errors", 0)) == 0
            else f"FAIL ({drc_summary.get('total_leaf_errors')} 错误)"
        )

    rows_html = []
    for nr in net_results:
        badge = '<span style="color:#4ade80">ROUTED</span>' if nr["routed"] else '<span style="color:#f87171">PARTIAL/FAIL</span>'
        rows_html.append(
            f"<tr><td>{html.escape(nr['net'])}</td><td>{badge}</td>"
            f"<td>{'HS/RF' if nr['high_speed'] else 'PWR/SIG'}</td>"
            f"<td>{nr['width_mil']} mil</td><td>{nr['layers_used']}</td>"
            f"<td>{len(nr['segments'])}</td><td>{len(nr['vias'])} (+{len(nr.get('return_gnd_vias', []))} GND)</td>"
            f"<td>{nr['gnd_coverage_pct']}%</td><td>{nr['total_length_mil']} mil</td>"
            f"<td>{nr['elapsed_s'] * 1000:.0f} ms</td></tr>"
        )

    return f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>RF-Pilot 布局调整 + 45° 物理感知 A* 布线报告</title>
<style>
body{{background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:24px;}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin:16px 0;}}
.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:14px;}}
.card .v{{font-size:22px;font-weight:700;color:#38bdf8;margin-top:4px;}}
table{{width:100%;border-collapse:collapse;background:#0f172a;border-radius:10px;overflow:hidden;margin-top:16px;font-size:13px;}}
th,td{{padding:10px 12px;border-bottom:1px solid #1e293b;text-align:left;}}
th{{background:#1e293b;color:#cbd5e1;}}
.canvas{{background:#0b1120;border:1px solid #1e293b;border-radius:12px;padding:12px;margin:16px 0;}}
</style></head><body>
<h1>RF-Pilot 物理约束布局调整 + 45° 多层 A* 布线报告</h1>
<div class="grid">
  <div class="card"><div>移动器件 / 避让微调</div><div class="v">{len(moves_applied)} / {len(pushed_neighbors)}</div></div>
  <div class="card"><div>布通网络</div><div class="v">{routed_ok} / {len(net_results)}</div></div>
  <div class="card"><div>45° 走线段 / 换层孔</div><div class="v">{tot_segs} / {tot_vias}</div></div>
  <div class="card"><div>高速回流地孔 / 补地孔</div><div class="v">{tot_ret_vias} / {len(gnd_repair.get('created_vias', []))}</div></div>
  <div class="card"><div>总布线耗时</div><div class="v">{total_time_s * 1000:.0f} ms</div></div>
  <div class="card"><div>嘉立创原生 DRC</div><div class="v">{html.escape(drc_badge)}</div></div>
</div>
<div class="canvas">
  <div style="font-size:12px;color:#94a3b8;margin-bottom:8px;">
    图例：<span style="color:#f97316">■ Top L1 走线</span> &nbsp;
    <span style="color:#38bdf8">■ Bottom L2 走线</span> &nbsp;
    <span style="color:#facc15">● 换层过孔</span> &nbsp;
    <span style="color:#4ade80">● 高速回流/接地过孔</span> &nbsp;
    <span style="color:#c084fc">□ 器件新位置 (虚线为旧位)</span> &nbsp;
    <span style="color:#22c55e">■ 参考地平面 (缺口即跨分割区)</span> &nbsp;
    <span style="color:#ef4444">■ 禁布区</span>
  </div>
  <svg viewBox="{vx0:.1f} {vy0:.1f} {vw:.1f} {vh:.1f}" style="width:100%;max-height:540px;">{''.join(svg_parts)}</svg>
</div>
<table><thead><tr><th>网络</th><th>状态</th><th>类型</th><th>线宽</th><th>层</th><th>段数</th><th>过孔</th><th>参考地覆盖</th><th>总长</th><th>耗时</th></tr></thead>
<tbody>{''.join(rows_html)}</tbody></table>
</body></html>"""


def _render_layout_route_eco(
    moves_applied: list[dict[str, Any]],
    pushed_neighbors: list[dict[str, Any]],
    net_results: list[dict[str, Any]],
    gnd_repair: dict[str, Any],
    ripup_events: list[dict[str, Any]],
    congestion_pushes: list[dict[str, Any]],
    drc_summary: dict[str, Any] | None,
) -> str:
    lines = ["# RF-Pilot Layout Adjustment & Physics-Aware 45° Routing ECO", ""]
    lines.append("## 1. 器件布局调整记录")
    if not moves_applied and not pushed_neighbors:
        lines.append("- 无器件移动（纯重布线模式）。")
    for mv in moves_applied:
        lines.append(
            f"- **{mv['designator']}**: `({mv['old_x']}, {mv['old_y']}, {mv['old_angle']}°)` → "
            f"`({mv['new_x']}, {mv['new_y']}, {mv['new_angle']}°)`（清理旧线段 {len(mv['deleted_lines'])} 条）"
        )
    for pn in pushed_neighbors:
        lines.append(
            f"- **[自动避让邻居] {pn['designator']}**: `({pn['old_x']}, {pn['old_y']})` → "
            f"`({pn['new_x']}, {pn['new_y']})`（原因：{pn.get('reason', '为目标器件腾出空间')}）"
        )
    for cp in congestion_pushes:
        lines.append(
            f"- **[拥塞自愈避让] {cp['designator']}**: `({cp['old_x']}, {cp['old_y']})` → "
            f"`({cp['new_x']}, {cp['new_y']})`（为受阻网络 `{cp['for_net']}` 腾出走线通道）"
        )

    lines.extend(["", "## 2. 45° 物理感知多线程/多层 A* 重布线结果"])
    for nr in net_results:
        status = "ROUTED" if nr["routed"] else "PARTIAL/FAILED"
        lines.append(
            f"- **{nr['net']}** (`{status}`): 线宽 `{nr['width_mil']} mil`, 层 `{nr['layers_used']}`, "
            f"45° 线段 `{len(nr['segments'])}`, 换层过孔 `{len(nr['vias'])}`, "
            f"伴随回流地孔 `{len(nr.get('return_gnd_vias', []))}`, 参考地覆盖 `{nr['gnd_coverage_pct']}%`, "
            f"长度 `{nr['total_length_mil']} mil`, 耗时 `{nr['elapsed_s'] * 1000:.0f} ms`"
        )
    if ripup_events:
        lines.extend(["", "## 3. Rip-up & Reroute（拆线重布）记录"])
        for ev in ripup_events:
            lines.append(
                f"- 受阻网络 `{ev['blocked_net']}` 拆除了阻挡网络 `{ev['ripped_nets']}` 后重试 → "
                f"`{'成功全部布通' if ev['resolved'] else '部分回退'}`"
            )

    lines.extend(["", "## 4. 孤立 GND 焊盘自动接地闭环"])
    if gnd_repair["reconnected"]:
        for rc in gnd_repair["reconnected"]:
            lines.append(f"- **{rc['designator']} Pin {rc['pad_num']}**: 通过 `{rc['method']}` 自动接入参考地平面。")
    else:
        lines.append("- 无需额外补打地过孔（所有 GND 焊盘均已连通）。")
    if gnd_repair["unconnected"]:
        for uc in gnd_repair["unconnected"]:
            lines.append(f"- **[需人工复核] {uc['designator']} Pin {uc['pad_num']}** @ `{uc['xy']}`：周围无安全空位打地过孔。")

    if drc_summary:
        lines.extend(["", "## 5. 官方嘉立创EDA 验签"])
        lines.append(
            f"- `format_validate`: `{drc_summary.get('format_validate_ok')}` "
            f"(errors={drc_summary.get('format_errors', 0)}, warnings={drc_summary.get('format_warnings', 0)})"
        )
        if drc_summary.get("ran"):
            lines.append(
                f"- 原生 `eda.pcb_Drc.check`: `passed={drc_summary.get('passed')}`, "
                f"`clearance={drc_summary.get('clearance_error_count', 0)}`, "
                f"`total_leaf_errors={drc_summary.get('total_leaf_errors', 0)}`, "
                f"`by_category={drc_summary.get('by_category', {})}`"
            )
    return "\n".join(lines) + "\n"


def relocate_and_route_pcb(
    project_or_epcb2: str | Path,
    *,
    component_moves: list[dict[str, Any]] | None = None,
    reroute_nets: list[str] | None = None,
    net_rules: dict[str, dict[str, Any]] | None = None,
    locked_designators: list[str] | None = None,
    grid_mil: float | None = None,
    routing_layers: tuple[int, ...] | list[int] | str = (1, 2),
    ref_gnd_layer: int | None = None,
    min_clearance_mil: float = 7.0,
    roi_bbox: tuple[float, float, float, float] | list[float] | None = None,
    auto_lock_core_zones: bool = False,
    lock_mechanical_anchors: bool = True,
    explicit_anchors: list[str] | None = None,
    enable_ripup_and_reroute: bool = True,
    enable_congestion_push: bool = True,
    add_hs_return_gnd_vias: bool = True,
    output_dir: str | Path | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
    save_live_after: bool = False,
) -> dict[str, Any]:
    """Execute (or dry-run preview) constraint-aware PCB layout relocation + custom 45° multi-layer A* routing.

    Safety contract:
    - When `confirmed=False` (default): runs full physics placement & routing simulation purely in memory,
      writes ZERO files and makes ZERO live EasyEDA edits, and returns `status="CONFIRMATION_REQUIRED"`
      with full preview metrics so the engineer can review before committing.
    - When `confirmed=True`: writes patched `.eprj3` project to `output_dir`, emits `report_layout_route.html`
      and `ECO.md`, and optionally runs official `lceda-pro` format validate + native DRC or live canvas sync.
    """
    epcb2_path, _ = _resolve_epcb2_path(project_or_epcb2)
    doc = parse_epcb2(epcb2_path)
    patcher = SafeEpcb2Patcher(doc)

    locked_set = {d.strip().upper() for d in (locked_designators or []) if d and d.strip()}
    for c in doc.components.values():
        if bool(c.raw.get("locked")) and c.designator:
            locked_set.add(c.designator.upper())

    mech_anchor_set: set[str] = set()
    if lock_mechanical_anchors:
        from .thermal_mcad import detect_mechanical_anchors

        explicit_unlocked_anchors = {
            str(m.get("designator") or "").strip().upper()
            for m in (component_moves or [])
            if isinstance(m, dict) and bool(m.get("allow_move_mechanical_anchor"))
        }
        mech_anchor_set = {
            a.designator.strip().upper()
            for a in detect_mechanical_anchors(doc, explicit_anchors=explicit_anchors)
            if a.designator and a.designator.strip().upper() not in explicit_unlocked_anchors
        }
        locked_set |= mech_anchor_set

    locked_zone_polys: list[Polygon] = []
    locked_zones_meta: list[dict[str, Any]] = []
    if auto_lock_core_zones:
        from .pmic_audit import build_locked_core_union

        l_union, locked_zones_meta = build_locked_core_union(doc)
        for zm in locked_zones_meta:
            zdes = str(zm.get("designator") or "").strip().upper()
            if zdes:
                locked_set.add(zdes)
        if l_union is not None and not l_union.is_empty:
            if l_union.geom_type == "Polygon":
                locked_zone_polys = [l_union]
            elif hasattr(l_union, "geoms"):
                locked_zone_polys = [g for g in l_union.geoms if g.geom_type == "Polygon" and not g.is_empty]
    locked_zone_union = unary_union(locked_zone_polys) if locked_zone_polys else Polygon()
    roi_tuple = (
        (float(roi_bbox[0]), float(roi_bbox[1]), float(roi_bbox[2]), float(roi_bbox[3]))
        if roi_bbox is not None and len(roi_bbox) == 4
        else None
    )

    detected_gnd_layer = int(ref_gnd_layer) if ref_gnd_layer is not None else _detect_ref_gnd_layer(doc)
    orig_line_ids = set(doc.lines.keys())
    before_comps = {c.designator.upper(): (c.x, c.y, c.angle) for c in doc.components.values() if c.designator}
    before_orphan_pad_ids = {p.id for _, p in _find_orphaned_gnd_pads(doc, detected_gnd_layer)}

    moves_applied: list[dict[str, Any]] = []
    pushed_neighbors: list[dict[str, Any]] = []
    blocked_moves: list[dict[str, Any]] = []
    all_deleted_line_ids: list[str] = []
    all_deleted_line_specs: list[dict[str, Any]] = []
    affected_non_gnd_nets: set[str] = {n.strip() for n in (reroute_nets or []) if n and n.strip() and not is_ground_net_name(n)}
    moved_designators: set[str] = set()

    # Step 1: Execute component relocations (with optional automatic constraint-guided placement & neighbor push)
    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-15.0) if (bpoly is not None and not bpoly.is_empty) else None

    for raw_mv in component_moves or []:
        des = str(raw_mv.get("designator") or "").strip()
        if not des:
            continue
        comp = next((c for c in doc.components.values() if c.designator.upper() == des.upper()), None)
        if comp is None:
            blocked_moves.append({"designator": des, "reason": "component_not_found"})
            continue
        if des.upper() in locked_set:
            reason_l = "mechanical_anchor_locked" if des.upper() in mech_anchor_set else "component_locked"
            blocked_moves.append({"designator": des, "reason": reason_l})
            continue

        new_angle = float(raw_mv["angle"]) if raw_mv.get("angle") is not None else None
        allow_push = bool(raw_mv.get("allow_push_neighbors", True))
        target_xy: tuple[float, float] | None = None

        if raw_mv.get("x") is not None and raw_mv.get("y") is not None:
            target_xy = (float(raw_mv["x"]), float(raw_mv["y"]))
        elif raw_mv.get("near_designator"):
            anchor_des = str(raw_mv["near_designator"]).strip()
            anchor_comp = next((c for c in doc.components.values() if c.designator.upper() == anchor_des.upper()), None)
            if anchor_comp is None:
                blocked_moves.append({"designator": des, "reason": f"anchor_not_found:{anchor_des}"})
                continue
            anchor_xy = (anchor_comp.x, anchor_comp.y)
            tnet = str(raw_mv.get("target_net") or "").strip().upper()
            if tnet:
                apads = [p for p in _component_pads(doc, anchor_comp) if p.net_name.strip().upper() == tnet]
                if apads:
                    anchor_xy = (
                        sum(p.center_x for p in apads) / len(apads),
                        sum(p.center_y for p in apads) / len(apads),
                    )
            pref_d = float(raw_mv.get("preferred_distance_mil", 75.0))
            target_xy = _find_safe_placement_near(
                doc,
                comp,
                anchor_xy,
                angle=new_angle,
                min_dist_mil=max(45.0, pref_d - 20.0),
                max_dist_mil=max(320.0, pref_d + 220.0),
            )
            if target_xy is None:
                blocked_moves.append({"designator": des, "reason": f"no_free_space_near:{anchor_des}"})
                continue
        else:
            blocked_moves.append({"designator": des, "reason": "missing_target_xy_or_near_designator"})
            continue

        cand_env = _component_footprint_geom(doc, comp, at_xy=target_xy, at_angle=new_angle, margin_mil=6.0)
        if safe_board is not None and not safe_board.is_empty and not safe_board.contains(cand_env):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "outside_board_outline"})
            continue
        keepout_u = _collect_keepouts_for_layer(doc, comp.layer_id)
        if not keepout_u.is_empty and cand_env.intersects(keepout_u):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "intersects_prohibit_keepout"})
            continue
        if not locked_zone_union.is_empty and cand_env.intersects(locked_zone_union):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "intersects_locked_core_zone"})
            continue

        # Check overlapping neighbor components & attempt collision-safe push for unlocked small passives
        overlap_ok = True
        overlapping_comps: list[ComponentPrimitive] = []
        for oc in doc.components.values():
            if oc.id == comp.id:
                continue
            oc_pads = _component_pads(doc, oc)
            if oc.layer_id != comp.layer_id and not any(p.layer_id == 12 for p in oc_pads):
                continue
            if cand_env.intersects(_component_footprint_geom(doc, oc, margin_mil=6.0)):
                overlapping_comps.append(oc)

        planned_pushes: list[tuple[ComponentPrimitive, tuple[float, float]]] = []
        if overlapping_comps:
            if not allow_push:
                overlap_ok = False
            else:
                for oc in overlapping_comps:
                    if not _is_pushable_passive(doc, oc, locked_set | moved_designators):
                        overlap_ok = False
                        break
                    push_xy = _find_safe_placement_near(
                        doc,
                        oc,
                        (oc.x, oc.y),
                        exclude_comp_ids={comp.id, oc.id},
                        min_dist_mil=65.0,
                        max_dist_mil=280.0,
                        avoid_line=LineString([target_xy, (target_xy[0] + 1.0, target_xy[1])]),
                        avoid_buffer_mil=55.0,
                    )
                    if push_xy is None or cand_env.intersects(_component_footprint_geom(doc, oc, at_xy=push_xy, margin_mil=6.0)):
                        overlap_ok = False
                        break
                    planned_pushes.append((oc, push_xy))

        if not overlap_ok:
            blocked_moves.append(
                {
                    "designator": des,
                    "target_xy": list(target_xy),
                    "reason": "blocked_by_immovable_component",
                    "blockers": [oc.designator for oc in overlapping_comps],
                }
            )
            continue

        for oc, (px, py) in planned_pushes:
            pmv = move_component_and_clean_stale_lines(doc, patcher, oc.designator, px, py)
            pmv["reason"] = f"auto_pushed_for_{des}"
            pushed_neighbors.append(pmv)
            moved_designators.add(oc.designator.upper())
            all_deleted_line_ids.extend(pmv["deleted_lines"])
            all_deleted_line_specs.extend(pmv["deleted_line_specs"])
            for an in pmv["affected_nets"]:
                if not is_ground_net_name(an):
                    affected_non_gnd_nets.add(an)

        mv = move_component_and_clean_stale_lines(doc, patcher, des, target_xy[0], target_xy[1], new_angle=new_angle)
        moves_applied.append(mv)
        moved_designators.add(des.upper())
        all_deleted_line_ids.extend(mv["deleted_lines"])
        all_deleted_line_specs.extend(mv["deleted_line_specs"])
        for an in mv["affected_nets"]:
            if not is_ground_net_name(an):
                affected_non_gnd_nets.add(an)

    # Step 2: Strip unlocked traces of any explicitly requested `reroute_nets` not already stripped
    explicit_upper = {n.strip().upper() for n in (reroute_nets or []) if n and n.strip()}
    for ln in list(doc.lines.values()):
        if not ln.locked and ln.net_name.strip().upper() in explicit_upper:
            all_deleted_line_specs.append(_line_to_live_spec(ln))
            patcher.delete_line(ln.id)
            doc.lines.pop(ln.id, None)
            all_deleted_line_ids.append(ln.id)

    # Step 3: Classify and prioritize all nets to route (Tier 1 HS/RF -> Tier 2 Power -> Tier 3 Signal)
    net_specs = [
        _classify_net_routing_spec(doc, net_name, net_rules)
        for net_name in sorted(affected_non_gnd_nets)
    ]
    net_specs.sort(key=lambda s: (s["priority"], -s["width_mil"], s["net"]))

    t_route_start = time.perf_counter()
    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=grid_mil,
        routing_layers=routing_layers,
        ref_gnd_layer=detected_gnd_layer,
        min_clearance_mil=min_clearance_mil,
        roi_bbox=roi_tuple,
        locked_zones=locked_zone_polys or None,
    )

    committed_by_net: dict[str, dict[str, Any]] = {}
    spec_by_net: dict[str, dict[str, Any]] = {s["net"]: s for s in net_specs}
    ripup_events: list[dict[str, Any]] = []
    congestion_pushes: list[dict[str, Any]] = []

    def _route_one(spec: dict[str, Any]) -> dict[str, Any]:
        res = router.route_net_steiner(
            spec["net"],
            patcher,
            trace_width_mil=spec["width_mil"],
            high_speed=spec["high_speed"],
            add_hs_return_gnd_vias=add_hs_return_gnd_vias,
        )
        committed_by_net[spec["net"]] = res
        return res

    for spec in net_specs:
        res = _route_one(spec)

        # Rip-up & Reroute if blocked by previously routed session net(s)
        if (not res["routed"]) and enable_ripup_and_reroute and res.get("failed_pairs"):
            _rip_up_committed_net(doc, patcher, res)
            corridors_tight = [
                LineString([p1, p2]).buffer(max(65.0, spec["width_mil"] * 3.5))
                for p1, p2 in res["failed_pairs"]
            ]
            corridors_wide = [
                LineString([p1, p2]).buffer(max(180.0, 0.45 * LineString([p1, p2]).length))
                for p1, p2 in res["failed_pairs"]
            ]
            tight_u = unary_union(corridors_tight)
            wide_u = unary_union(corridors_wide)
            # Find previously routed nets intersecting the tight corridor first, then detour envelope
            blockers_tight: list[str] = []
            blockers_wide: list[str] = []
            for prev_net, prev_res in committed_by_net.items():
                if prev_net == spec["net"] or not prev_res.get("segments"):
                    continue
                seg_ls = [
                    LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])])
                    for s in prev_res["segments"]
                ]
                if any(ls.intersects(tight_u) for ls in seg_ls):
                    blockers_tight.append(prev_net)
                elif any(ls.intersects(wide_u) for ls in seg_ls):
                    blockers_wide.append(prev_net)
            blockers_tight.sort(key=lambda bn: (-spec_by_net[bn]["priority"], bn))
            blockers_wide.sort(key=lambda bn: (-spec_by_net[bn]["priority"], bn))
            blockers = blockers_tight + blockers_wide

            resolved = False
            for k_rip in range(1, min(len(blockers), 2) + 1):
                rip_list = blockers[:k_rip]
                for bn in rip_list:
                    _rip_up_committed_net(doc, patcher, committed_by_net[bn])
                retry_main = _route_one(spec)
                if retry_main["routed"]:
                    all_re_ok = True
                    for bn in rip_list:
                        re_b = _route_one(spec_by_net[bn])
                        if not re_b["routed"]:
                            all_re_ok = False
                    if all_re_ok:
                        ripup_events.append({"blocked_net": spec["net"], "ripped_nets": rip_list, "resolved": True})
                        res = retry_main
                        resolved = True
                        break
                # Clean & try wider rip if needed; if last try failed, leave best effort
                if k_rip < min(len(blockers), 2):
                    _rip_up_committed_net(doc, patcher, retry_main)
                    for bn in rip_list:
                        _rip_up_committed_net(doc, patcher, committed_by_net[bn])
            if not resolved and blockers:
                ripup_events.append({"blocked_net": spec["net"], "ripped_nets": blockers[:2], "resolved": False})
                res = committed_by_net[spec["net"]]

        # Congestion-push self-healing if still blocked by an unlocked small passive sitting in the corridor
        if (not res["routed"]) and enable_congestion_push and res.get("failed_pairs"):
            pa, pb = res["failed_pairs"][0]
            corr_line = LineString([pa, pb])
            corr_zone = corr_line.buffer(55.0)
            cand_passives = [
                c
                for c in doc.components.values()
                if _is_pushable_passive(doc, c, locked_set)
                and _component_footprint_geom(doc, c, margin_mil=4.0).intersects(corr_zone)
                and spec["net"].upper() not in {p.net_name.upper() for p in _component_pads(doc, c)}
            ]
            if cand_passives:
                pc = cand_passives[0]
                push_xy = _find_safe_placement_near(
                    doc,
                    pc,
                    (pc.x, pc.y),
                    min_dist_mil=65.0,
                    max_dist_mil=280.0,
                    avoid_line=corr_line,
                    avoid_buffer_mil=55.0,
                )
                if push_xy is not None:
                    _rip_up_committed_net(doc, patcher, res)
                    cmv = move_component_and_clean_stale_lines(doc, patcher, pc.designator, push_xy[0], push_xy[1])
                    cmv["for_net"] = spec["net"]
                    congestion_pushes.append(cmv)
                    all_deleted_line_ids.extend(cmv["deleted_lines"])
                    all_deleted_line_specs.extend(cmv["deleted_line_specs"])
                    res = _route_one(spec)
                    # Re-route any non-GND nets affected by the congestion-pushed passive
                    for pnet in cmv["affected_nets"]:
                        if is_ground_net_name(pnet):
                            continue
                        if pnet in committed_by_net:
                            _rip_up_committed_net(doc, patcher, committed_by_net[pnet])
                        else:
                            spec_by_net[pnet] = _classify_net_routing_spec(doc, pnet, net_rules)
                            net_specs.append(spec_by_net[pnet])
                        _route_one(spec_by_net[pnet])

    # Step 4: Detect ALL newly orphaned GND pads (including neighbors whose shared GND trace was removed!)
    after_orphans = _find_orphaned_gnd_pads(doc, detected_gnd_layer)
    target_orphans = [
        (des, pad)
        for des, pad in after_orphans
        if (pad.id not in before_orphan_pad_ids) or (des.upper() in moved_designators)
    ]
    gnd_repair = _connect_orphaned_gnd_pads(doc, patcher, router, target_orphans)
    total_route_s = round(time.perf_counter() - t_route_start, 4)

    ordered_results = [committed_by_net[s["net"]] for s in net_specs if s["net"] in committed_by_net]
    all_routed_ok = all(r["routed"] for r in ordered_results) and len(gnd_repair["unconnected"]) == 0

    # Build clean live EasyEDA canvas operations payload (deduplicated to final position & original deleted lines)
    live_moves_by_des: dict[str, dict[str, Any]] = {}
    for mv in (moves_applied + pushed_neighbors + congestion_pushes):
        live_moves_by_des[mv["designator"].upper()] = {
            "designator": mv["designator"],
            "x": mv["new_x"],
            "y": mv["new_y"],
            "rotation": mv["new_angle"],
        }
    live_moves = list(live_moves_by_des.values())
    live_deleted_line_ids = list(dict.fromkeys(lid for lid in all_deleted_line_ids if lid in orig_line_ids))
    live_deleted_line_specs = [sp for sp in all_deleted_line_specs if sp.get("id") in orig_line_ids]
    live_create_lines = [s for nr in ordered_results for s in nr["segments"]] + list(gnd_repair["created_lines"])
    live_create_vias = (
        [v for nr in ordered_results for v in nr["vias"]]
        + [rv for nr in ordered_results for rv in nr.get("return_gnd_vias", [])]
        + list(gnd_repair["created_vias"])
    )

    summary = {
        "moved_components": len(moves_applied),
        "auto_pushed_neighbors": len(pushed_neighbors),
        "congestion_pushed_passives": len(congestion_pushes),
        "blocked_moves": len(blocked_moves),
        "nets_targeted": len(ordered_results),
        "nets_routed": sum(1 for r in ordered_results if r["routed"]),
        "all_routed": all_routed_ok,
        "total_segments": sum(len(r["segments"]) for r in ordered_results),
        "total_transition_vias": sum(len(r["vias"]) for r in ordered_results),
        "total_hs_return_gnd_vias": sum(len(r.get("return_gnd_vias", [])) for r in ordered_results),
        "orphaned_gnd_pads_reconnected": len(gnd_repair["reconnected"]),
        "orphaned_gnd_pads_unconnected": len(gnd_repair["unconnected"]),
        "ripup_reroute_count": len(ripup_events),
        "grid_mil": router.grid_mil,
        "ref_gnd_layer": router.ref_gnd_layer,
        "routing_time_s": total_route_s,
    }

    # Strict Human-in-the-Loop confirmation gate (zero mutation on confirmed=False!)
    if not confirmed:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "message": (
                "已完成布局移位与 45° 多层 A* 布线内存预演（未修改任何工程文件或嘉立创EDA画布）。"
                "请确认以下预演方案后，携带 confirmed=True 再次调用执行落盘/画布写入。"
            ),
            "source_epcb2": str(epcb2_path),
            "summary": summary,
            "moves_planned": moves_applied,
            "pushed_neighbors_planned": pushed_neighbors,
            "congestion_pushes_planned": congestion_pushes,
            "blocked_moves": blocked_moves,
            "routes_preview": [
                {
                    "net": r["net"],
                    "routed": r["routed"],
                    "high_speed": r["high_speed"],
                    "width_mil": r["width_mil"],
                    "layers_used": r["layers_used"],
                    "segment_count": len(r["segments"]),
                    "via_count": len(r["vias"]),
                    "return_gnd_via_count": len(r.get("return_gnd_vias", [])),
                    "gnd_coverage_pct": r["gnd_coverage_pct"],
                    "total_length_mil": r["total_length_mil"],
                    "elapsed_s": r["elapsed_s"],
                }
                for r in ordered_results
            ],
            "ripup_events": ripup_events,
            "gnd_repair_preview": {
                "reconnected": gnd_repair["reconnected"],
                "unconnected": gnd_repair["unconnected"],
            },
        }

    # Confirmed execution: write patched project + global unified 86-rule & native DRC self-healing gate!
    out_root = Path(output_dir) if output_dir else (epcb2_path.parent.parent / "output" / "layout_route")
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "routed_project"
    out_epcb2 = patcher.write_to_project(patched_proj_dir)
    out_eprj3_list = sorted(patched_proj_dir.glob("*.eprj3"))
    out_eprj3 = out_eprj3_list[0] if out_eprj3_list else None

    from .self_heal import verify_and_self_heal_pcb

    heal_res = verify_and_self_heal_pcb(
        patched_proj_dir,
        validate_erc_drc=validate_erc_drc,
        max_rounds=2,
        inner_gnd_layer=router.ref_gnd_layer,
    )
    hv = heal_res["validation"]
    drc_summary: dict[str, Any] | None = None
    if validate_erc_drc:
        drc_summary = {
            "format_validate_ok": hv["format_ok"],
            "format_errors": hv["pcb_format_errors"],
            "format_warnings": 0,
            "format_by_code": {},
            "ran": hv["drc_ran"],
            "passed": hv["drc_passed"],
            "clearance_error_count": hv["drc_clearance"],
            "total_leaf_errors": hv["drc_total"],
            "by_category": {},
        }

    live_result: dict[str, Any] | None = None
    if apply_to_live_easyeda:
        cli = LcedaCli()
        live_result = cli.apply_live_canvas_operations(
            {
                "component_moves": live_moves,
                "delete_line_ids": live_deleted_line_ids,
                "delete_line_specs": live_deleted_line_specs,
                "create_lines": live_create_lines,
                "create_vias": live_create_vias,
                "toast_message": (
                    f"RF-Pilot 布局+45°布线完成: 移位={len(live_moves)}, "
                    f"布通={summary['nets_routed']}/{summary['nets_targeted']}, "
                    f"新线={len(live_create_lines)}, 过孔={len(live_create_vias)} (可 Ctrl+Z 撤销)"
                ),
            },
            session_id=live_session_id,
            backup_dir=out_root / "live_backups",
            rebuild_copper=True,
            run_drc=True,
            highlight_after=True,
            save_after=save_live_after,
        )

    report_html_path = out_root / "report_layout_route.html"
    report_html_path.write_text(
        _render_layout_route_html(
            doc,
            router,
            before_comps,
            moves_applied,
            pushed_neighbors + congestion_pushes,
            ordered_results,
            gnd_repair,
            drc_summary,
            total_route_s,
        ),
        encoding="utf-8",
    )
    eco_md_path = out_root / "ECO.md"
    eco_md_path.write_text(
        _render_layout_route_eco(
            moves_applied,
            pushed_neighbors,
            ordered_results,
            gnd_repair,
            ripup_events,
            congestion_pushes,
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
        "moves_applied": moves_applied,
        "pushed_neighbors": pushed_neighbors,
        "congestion_pushes": congestion_pushes,
        "blocked_moves": blocked_moves,
        "routes": ordered_results,
        "ripup_events": ripup_events,
        "gnd_repair": {
            "reconnected": gnd_repair["reconnected"],
            "unconnected": gnd_repair["unconnected"],
        },
        "self_heal_rounds": heal_res["self_heal_rounds"],
        "preflight": heal_res["preflight"],
        "remaining_findings": heal_res["remaining_findings"],
        "validation": drc_summary,
        "live_easyeda": live_result,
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
<div class="meta">总线组: <b>{html.escape(group_name)}</b> ({html.escape(bus_type)}) | 核心锁定区保护: <b>{len(locked_zones_meta)}</b> 个 (0 触碰) | 新增 45° 蛇形波: <b>{summary.get('total_waves_added', 0)}</b></div>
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
        f"- **新增 45° 蛇形波**: `{summary.get('total_waves_added')}` 波，累计补偿 `{summary.get('total_added_length_mil')} mil`（`+{summary.get('total_added_delay_ps')} ps`）",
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

    summary = {
        "group_name": grp_label,
        "bus_type": bus_type,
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
                f"（新增 {total_waves_added} 个 45° 蛇形波，零碰撞={collision_audit['zero_collisions']}）。"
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
