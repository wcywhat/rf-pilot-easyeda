"""Core placement helpers, STRtree spatial indexing & 45° multi-layer A* Steiner router.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import heapq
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

from ..eprj3.geometry import (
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
    """Return `(epcb2_path, eprj3_path_or_none)` from an `.epcb2`, `.epru`, `.epro2`, `.eprj3`, or project dir."""
    p = Path(project_or_epcb2)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        proj_dir = p.parent.parent if p.parent.name.lower() == "pcb" else p.parent
        eprj3_list = sorted(proj_dir.glob("*.eprj3"))
        return p, (eprj3_list[0] if eprj3_list else None)
    if p.is_file() and p.suffix.lower() == ".eprj3":
        proj_dir = p.parent
        cands = sorted((proj_dir / "pcb").glob("*.epcb2")) or sorted(proj_dir.rglob("*.epcb2")) or sorted(proj_dir.rglob("*.epru")) or sorted(proj_dir.rglob("*.epro2"))
        if not cands:
            raise FileNotFoundError(f"No .epcb2/.epru/.epro2 found inside project directory {proj_dir}")
        return cands[0], p
    if p.is_dir():
        eprj3_list = sorted(p.glob("*.eprj3"))
        cands = sorted((p / "pcb").glob("*.epcb2")) or sorted(p.rglob("*.epcb2")) or sorted(p.rglob("*.epru")) or sorted(p.rglob("*.epro2"))
        if not cands:
            raise FileNotFoundError(f"No .epcb2/.epru/.epro2 found inside directory {p}")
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
        elif fl.layer_id == layer_id and (fl.net_name or "").strip():
            fg = fill_to_geometry(fl)
            if fg is not None and not fg.is_empty:
                items.append((fg, fl.net_name.strip().upper(), "line", fl.id))
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype == "POLY" and isinstance(rec.data, dict) and int(rec.data.get("layerId", 0) or 0) == layer_id:
            pnet = str(rec.data.get("netName") or "").strip().upper()
            if not pnet:
                continue
            pts_p: list[tuple[float, float]] = []
            raw_p = rec.data.get("path") or []
            i_p = 0
            while i_p < len(raw_p):
                if isinstance(raw_p[i_p], (int, float)) and i_p + 1 < len(raw_p) and isinstance(raw_p[i_p + 1], (int, float)):
                    pts_p.append((float(raw_p[i_p]), float(raw_p[i_p + 1])))
                    i_p += 2
                else:
                    i_p += 1
            if len(pts_p) >= 2:
                pw = max(float(rec.data.get("width") or 6.0), 1.0)
                items.append((LineString(pts_p).buffer(0.5 * pw, cap_style="round", join_style="round"), pnet, "line", rid))
    for rg in doc.regions.values():
        if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12):
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty:
                items.append((gp, "", "keepout", rg.id))
    for idx_z, lz in enumerate(locked_zones or []):
        if lz is not None and not lz.is_empty:
            items.append((lz, "", "locked_zone", f"__locked_{idx_z}"))
    return _LayerSpatialIndex(items)


class _AStarCoreRouter:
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
        outline_clearance_mil: float = 15.0,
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
        self.outline_clearance_mil = max(15.0, float(outline_clearance_mil))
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
        in_b = bpoly.buffer(-(self.outline_clearance_mil + 5.0))
        via_b = bpoly.buffer(-(self.outline_clearance_mil + self.via_dia_mil * 0.5))
        if in_b.is_empty:
            in_b = bpoly.buffer(-15.0)
        if via_b.is_empty:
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
                if len(out) >= 2:
                    px_v, py_v = out[-1][0] - out[-2][0], out[-1][1] - out[-2][1]
                    n_prev = math.hypot(px_v, py_v)
                    n_cur = math.hypot(bx - ax, by - ay)
                    if n_prev > 1e-3 and n_cur > 1e-3 and (px_v * (bx - ax) + py_v * (by - ay)) / (n_prev * n_cur) <= 0.10:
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
        relax_l2_gnd_penalty: bool = False,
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

        has_bot_gnd_pour = len(self.routing_layers) == 2 and any(p.layer_id == 2 and is_ground_net_name(p.net_name) for p in self.doc.pours.values())
        if has_bot_gnd_pour and not is_ground_net_name(net_name):
            l2_gnd_cut_pen, via_penalty = (12.0, 90.0) if relax_l2_gnd_penalty else (45.0, 450.0)
        else:
            l2_gnd_cut_pen, via_penalty = 0.0, (200.0 if not high_speed else 280.0)
        bend_penalty, split_penalty, xtalk_penalty = 14.0, (140.0 if (high_speed and self.has_solid_gnd_plane) else 0.0), (22.0 if high_speed else 0.0)
        start_end_ign_nets = {net_name.strip().upper()} | {n.strip().upper() for n in (ignore_nets or set()) if n}
        f_idx_by_layer = {lid_i: self._get_spatial_index(lid_i) for lid_i in self.routing_layers}

        found_state: tuple[int, int, int] | None = None
        expansions = 0
        parent: dict[tuple[int, int, int], tuple[int, int, int] | None] = {}
        # Pass 1: strict 45° routing; Pass 2 (only if Pass 1 trapped in 1-cell fine-pitch QFN/LQFP channel): penalized 90° escape (still banning acute <90°)
        for allow_90 in (False, True):
            pq: list[tuple[float, float, int, int, int, int]] = []
            best_g: dict[tuple[int, int, int], float] = {}
            parent = {}
            for s_li_it in sorted(start_lis):
                start_state = (s_li_it, sx, sy)
                heapq.heappush(pq, (_heur(sx, sy, s_li_it), 0.0, s_li_it, sx, sy, -1))
                best_g[start_state], parent[start_state] = 0.0, None
            pass_exp = 0
            while pq and pass_exp < max_expansions:
                _, g_cur, li, ix, iy, d_prev = heapq.heappop(pq)
                st = (li, ix, iy)
                if g_cur > best_g.get(st, 1e18) + 1e-6:
                    continue
                pass_exp += 1
                if (li in end_lis) and ix == ex and iy == ey:
                    found_state = st
                    break
                lid = self.routing_layers[li]
                bmask, xmask = blocked[lid], xtalk[lid]
                rmask, sidx_cur = self.ref_solid_by_layer.get(lid, self.gnd_solid), f_idx_by_layer[lid]
                near_port = (abs(ix - sx) <= 2 and abs(iy - sy) <= 2) or (abs(ix - ex) <= 2 and abs(iy - ey) <= 2)
                for d_i, (ddx, ddy, dmult) in enumerate(_DIRS_8):
                    dot_prev = 1
                    if d_prev != -1:
                        px_d, py_d, _ = _DIRS_8[d_prev]
                        dot_prev = px_d * ddx + py_d * ddy
                        if dot_prev < 0 or (not allow_90 and dot_prev == 0):
                            continue
                    nx, ny = ix + ddx, iy + ddy
                    if not (0 <= nx < self.nx and 0 <= ny < self.ny) or bmask[ny, nx]:
                        continue
                    if start_dir is not None and (li in start_lis) and ix == sx and iy == sy and ddx * start_dir[0] + ddy * start_dir[1] < -1e-6:
                        continue
                    if end_dir is not None and (li in end_lis) and nx == ex and ny == ey and ddx * (-end_dir[0]) + ddy * (-end_dir[1]) < -1e-6:
                        continue
                    if ddx != 0 and ddy != 0 and (bmask[iy, nx] or bmask[ny, ix]):
                        continue
                    if near_port or (ddx != 0 and ddy != 0):
                        p_step = LineString([self._grid_to_xy(ix, iy), self._grid_to_xy(nx, ny)]).buffer(0.5 * trace_width_mil + 1.0)
                        if sidx_cur.intersects_foreign(p_step, ignore_nets_upper=start_end_ign_nets):
                            continue
                    step_c = dmult * self.grid_mil + (l2_gnd_cut_pen if lid == 2 else 0.0)
                    if d_prev != -1 and d_prev != d_i:
                        step_c += bend_penalty * (3.0 if dot_prev == 0 else 1.0)
                    if split_penalty > 0.0 and not rmask[ny, nx]:
                        step_c += split_penalty
                    if xtalk_penalty > 0.0 and xmask[ny, nx]:
                        step_c += xtalk_penalty
                    ng, nst = g_cur + step_c, (li, nx, ny)
                    if ng < best_g.get(nst, 1e18):
                        best_g[nst], parent[nst] = ng, st
                        heapq.heappush(pq, (ng + _heur(nx, ny, li), ng, li, nx, ny, d_i))
                if allow_vias and not via_blocked[iy, ix]:
                    for nli, nlid in enumerate(self.routing_layers):
                        if nli == li or blocked[nlid][iy, ix]:
                            continue
                        ng, nst = g_cur + via_penalty, (nli, ix, iy)
                        if ng < best_g.get(nst, 1e18):
                            best_g[nst], parent[nst] = ng, st
                            heapq.heappush(pq, (ng + _heur(ix, iy, nli), ng, nli, ix, iy, -1))
            expansions += pass_exp
            if found_state is not None:
                break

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
                net_name, (sx, sy), sla, (pb.center_x, pb.center_y), lb,
                trace_width_mil=trace_width_mil, high_speed=high_speed, allow_vias=True, max_expansions=max_expansions,
            )
            if not res["routed"] and len(self.routing_layers) == 2 and not is_ground_net_name(net_name):
                res = self.route_two_points(
                    net_name, (sx, sy), sla, (pb.center_x, pb.center_y), lb,
                    trace_width_mil=trace_width_mil, high_speed=high_speed, allow_vias=True, max_expansions=max_expansions, relax_l2_gnd_penalty=True,
                )
            tot_t += res.get("elapsed_s", 0.0)
            tot_exp += res.get("expansions", 0)
            if not res["routed"]:
                ok_all = False
                failed_pairs.append(((sx, sy), (pb.center_x, pb.center_y)))
            else:
                lids, vids = commit_route_to_doc_and_patcher(self.doc, patcher, res, chamfer_90=True)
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


def _count_90deg_bends(lines: list[LinePrimitive]) -> int:
    by_grp: dict[tuple[int, str], list[LinePrimitive]] = {}
    for ln in lines:
        if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 0.5:
            by_grp.setdefault((ln.layer_id, (ln.net_name or "").strip().upper()), []).append(ln)
    bends = 0
    for grp in by_grp.values():
        vtx: dict[tuple[float, float], list[LinePrimitive]] = {}
        for ln in grp:
            vtx.setdefault((round(ln.start_x, 2), round(ln.start_y, 2)), []).append(ln)
            vtx.setdefault((round(ln.end_x, 2), round(ln.end_y, 2)), []).append(ln)
        for pt, segs in vtx.items():
            if len(segs) < 2:
                continue
            for idx_a in range(len(segs)):
                l1 = segs[idx_a]
                p1 = (l1.end_x, l1.end_y) if (round(l1.start_x, 2), round(l1.start_y, 2)) == pt else (l1.start_x, l1.start_y)
                v1x, v1y = p1[0] - pt[0], p1[1] - pt[1]
                n1 = math.hypot(v1x, v1y)
                if n1 <= 1.0:
                    continue
                for idx_b in range(idx_a + 1, len(segs)):
                    l2 = segs[idx_b]
                    p2 = (l2.end_x, l2.end_y) if (round(l2.start_x, 2), round(l2.start_y, 2)) == pt else (l2.start_x, l2.start_y)
                    v2x, v2y = p2[0] - pt[0], p2[1] - pt[1]
                    n2 = math.hypot(v2x, v2y)
                    if n2 > 1.0 and (v1x * v2x + v1y * v2y) / (n1 * n2) >= -0.10:
                        bends += 1
    return bends


def chamfer_90deg_bends(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    routed_line_ids: set[str] | list[str] | None = None,
    *,
    min_leg_mil: float = 12.0,
    min_clearance_mil: float = 6.5,
) -> dict[str, Any]:
    """Replace sharp <=95° open-space trace bends & junctions outside pad/via copper with DRC-safe 45° chamfers."""
    id_filter = set(routed_line_ids) if routed_line_ids is not None else None
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    sidx_cache: dict[int, _LayerSpatialIndex] = {}
    anchor_geoms = [pad_to_geometry(p).buffer(2.0) for p in doc.pads.values()] + [
        via_to_geometry(v).buffer(2.0) for v in doc.vias.values()
    ]
    anchor_tree = STRtree(anchor_geoms) if anchor_geoms else None
    bpoly = _board_bounds_polygon(doc)
    safe_b = bpoly.buffer(-15.0) if (bpoly is not None and not bpoly.is_empty) else None
    chamfered = 0
    added_ids: list[str] = []
    deleted_ids: list[str] = []
    seen_t_pts: set[tuple[int, str, tuple[float, float]]] = set()

    for _pass in range(3):
        target_lines = [
            ln for ln in doc.lines.values()
            if ln.layer_id in cu_layers and not ln.locked and (id_filter is None or ln.id in id_filter)
        ]
        by_grp: dict[tuple[int, str], list[LinePrimitive]] = {}
        for ln in target_lines:
            if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 1.0:
                by_grp.setdefault((ln.layer_id, (ln.net_name or "").strip().upper()), []).append(ln)
        did_any = False
        for (lid, nu), grp in by_grp.items():
            vtx: dict[tuple[float, float], list[LinePrimitive]] = {}
            for ln in grp:
                vtx.setdefault((round(ln.start_x, 2), round(ln.start_y, 2)), []).append(ln)
                vtx.setdefault((round(ln.end_x, 2), round(ln.end_y, 2)), []).append(ln)
            sidx = sidx_cache.setdefault(lid, _build_layer_spatial_index(doc, lid))
            for pt, segs in vtx.items():
                if len(segs) < 2 or (lid, nu, pt) in seen_t_pts:
                    continue
                if anchor_tree is not None and len(anchor_tree.query(Point(pt), predicate="intersects")) > 0:
                    continue
                # Find any pair of segments meeting at <= 95.7 deg (cos(angle) >= -0.10)
                sharp_pair: tuple[LinePrimitive, LinePrimitive, tuple[float, float], tuple[float, float], float, float, float, float, float, float] | None = None
                for ia in range(len(segs)):
                    la = segs[ia]
                    if la.id not in doc.lines:
                        continue
                    pa = (la.end_x, la.end_y) if (round(la.start_x, 2), round(la.start_y, 2)) == pt else (la.start_x, la.start_y)
                    v1x, v1y = pa[0] - pt[0], pa[1] - pt[1]
                    n1 = math.hypot(v1x, v1y)
                    if n1 <= 4.0:
                        continue
                    for ib in range(ia + 1, len(segs)):
                        lb = segs[ib]
                        if lb.id not in doc.lines:
                            continue
                        pb = (lb.end_x, lb.end_y) if (round(lb.start_x, 2), round(lb.start_y, 2)) == pt else (lb.start_x, lb.start_y)
                        v2x, v2y = pb[0] - pt[0], pb[1] - pt[1]
                        n2 = math.hypot(v2x, v2y)
                        if n2 > 4.0 and (v1x * v2x + v1y * v2y) / (n1 * n2) >= -0.10:
                            sharp_pair = (la, lb, pa, pb, v1x, v1y, n1, v2x, v2y, n2)
                            break
                    if sharp_pair is not None:
                        break
                if sharp_pair is None:
                    continue
                l1, l2, p1, p2, v1x, v1y, n1, v2x, v2y, n2 = sharp_pair
                max_leg = 0.42 * min(n1, n2)
                leg = min(18.0, max(min(min_leg_mil, max_leg), min(max_leg, 0.32 * min(n1, n2))))
                if leg < 2.5:
                    continue
                c1 = (round(pt[0] + leg * v1x / n1, 3), round(pt[1] + leg * v1y / n1, 3))
                c2 = (round(pt[0] + leg * v2x / n2, 3), round(pt[1] + leg * v2y / n2, 3))
                w_use = max(l1.width, l2.width)
                diag_ls = LineString([c1, c2])
                if safe_b is not None and not safe_b.is_empty and not safe_b.contains(diag_ls):
                    continue
                diag_buf = diag_ls.buffer(0.5 * w_use + min_clearance_mil)
                if sidx.intersects_foreign(diag_buf, ignore_nets_upper={nu}):
                    continue
                net_disp = l1.net_name or l2.net_name
                if len(segs) == 2:
                    patcher.delete_line(l1.id)
                    patcher.delete_line(l2.id)
                    doc.lines.pop(l1.id, None)
                    doc.lines.pop(l2.id, None)
                    deleted_ids.extend([l1.id, l2.id])
                    new_segs = ((p1, c1, l1.width), (c1, c2, w_use), (c2, p2, l2.width))
                else:
                    # 3+ way junction: add a 45° gusset brace between c1 and c2 without breaking branch connectivity
                    seen_t_pts.add((lid, nu, pt))
                    new_segs = ((c1, c2, w_use),)
                for sa, sb, sw in new_segs:
                    if math.hypot(sb[0] - sa[0], sb[1] - sa[1]) > 0.5:
                        nid = patcher.add_line(net_disp, lid, sa[0], sa[1], sb[0], sb[1], sw)
                        doc.lines[nid] = LinePrimitive(nid, patcher._next_ticket, net_disp, lid, sa[0], sa[1], sb[0], sb[1], sw)
                        added_ids.append(nid)
                        if id_filter is not None:
                            id_filter.add(nid)
                sidx_cache.pop(lid, None)
                chamfered += 1
                did_any = True
                break
            if did_any:
                break
        if not did_any:
            break

    rem_lines = [
        ln for ln in doc.lines.values()
        if ln.layer_id in cu_layers and not ln.locked and (id_filter is None or ln.id in id_filter)
    ]
    return {
        "routed_90deg_bends": _count_90deg_bends(rem_lines),
        "chamfered_count": chamfered,
        "added_line_ids": added_ids,
        "deleted_line_ids": deleted_ids,
    }


def commit_route_to_doc_and_patcher(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    route_res: dict[str, Any],
    *,
    chamfer_90: bool = False,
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
    if chamfer_90 and len(lids) >= 2:
        ch_res = chamfer_90deg_bends(doc, patcher, routed_line_ids=set(lids))
        deleted_set = set(ch_res["deleted_line_ids"])
        lids = [x for x in lids if x not in deleted_set] + list(ch_res["added_line_ids"])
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
    router: _AStarCoreRouter,
    orphan_pads: list[tuple[str, PadPrimitive]],
) -> dict[str, Any]:
    """Reconnect orphaned GND pads cleanly via short 12mil stub + NORMAL GND via (or planar A* on 2-layer no-pour)."""
    created_lines: list[dict[str, Any]] = []
    created_vias: list[dict[str, Any]] = []
    reconnected: list[dict[str, Any]] = []
    unconnected: list[dict[str, Any]] = []

    obs_layers = sorted(set(router.routing_layers) | {router.ref_gnd_layer, 17})
    safe_b = router.board_poly.buffer(-max(22.0, router.outline_clearance_mil + router.via_dia_mil * 0.5))
    if safe_b.is_empty:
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
                    if any(pad_to_geometry(op).buffer(router.via_dia_mil / 2.0 + 4.0).contains(pt) for op in doc.pads.values()):
                        continue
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
