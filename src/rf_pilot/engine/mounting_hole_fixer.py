"""Universal Broken Mounting-Hole Auto-Repair Engine (`fix_broken_mounting_holes`).

Detects and repairs mechanical mounting holes with broken annular rings
(`PTH_PAD_ANNULAR_RING_VIOLATION`, e.g. `drill=3.200 mm / pad=1.524 mm` where
`pad_dia <= drill_dia` or `annular_ring < 0.075 mm`):

- Strictly filters candidates to **mechanical mounting holes** (standalone un-owned
  mounting pads or 1-pin mechanical mounting-hole footprints on unnetted / GND nets);
  NEVER mutates active multi-pin IC/connector/signal PTH pins!
- Checks clearance of target enlarged pad (`drill_mm + clamp(enlarge_margin_mm, 1.4, 2.0)`)
  against ALL foreign copper across all copper layers (`min_clearance_mil`) AND board
  outline inset (`>= 0.3 mm`).
- Mode `"auto"`:
  - Enlarges pad when clearance & board-edge inset are safe AND pad has a net (e.g. `GND`).
  - Converts to genuine EasyEDA V3 NPTH (`plated=False`, `netName=""`, `layerId=12`,
    hole-only diameter) when enlargement collides with copper/board edge or pad is unnetted.
- Wraps all file mutations in HITL confirmation gate (`confirmed=True, dry_run=False`) +
  `mutation_guard` pad-net blast-radius verification with atomic rollback on any drift,
  and re-audits `audit_jlcpcb_via_and_pth_rules` to verify zero remaining mounting-hole violations.
"""

from __future__ import annotations

from collections import defaultdict, deque
import math
import re
import shutil
import tempfile
from pathlib import Path
from typing import Any, Literal

from shapely.geometry import LineString, MultiLineString, Point, Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry,
    fill_to_geometry,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    MIL_TO_MM,
    MM_TO_MIL,
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    RawRecord,
    SafeEpcb2Patcher,
    find_epcb2_files,
    parse_epcb2,
)
from .analog_dfm_audit import _build_pad_to_comp
from .jlcpcb_capabilities import (
    _extract_pth_pad_dims_mm,
    audit_jlcpcb_via_and_pth_rules,
    classify_pth_against_jlcpcb,
)
from .layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher
from .mutation_guard import (
    rollback_project_dir_from_backup,
    snapshot_pad_nets,
    verify_pad_net_blast_radius,
)
from .outline_geom import build_board_outline_polygon
from .pi_emc import _is_power_net

__all__ = [
    "is_mechanical_mounting_hole_pad",
    "repair_broken_mounting_holes_in_doc",
    "fix_broken_mounting_holes",
]

_MOUNT_DES_RE = re.compile(r"^(?:MH|MTG|H|HOLE|MOUNT|MP|NPTH|M[2-6])\d*$", re.IGNORECASE)
_MOUNT_META_RE = re.compile(
    r"(?:MOUNT|HOLE|NPTH|STANDOFF|M2\.5|M2|M3|M4|M5|定位孔|安装孔|螺丝孔|铜柱)",
    re.IGNORECASE,
)
_ELEC_TERMINAL_DES_RE = re.compile(r"^(?:J|P|CN|CON|TB|TP|X|BT|BAT|JP|LK|TEST|TERM|HDR)\d*$", re.IGNORECASE)
_ELEC_TERMINAL_META_RE = re.compile(
    r"(?:BANANA|TERMINAL|BINDING|TURRET|POST|HEADER|SCREW[_\s-]*TERM|CONNECTOR|TEST[_\s-]*POINT|"
    r"TESTPOINT|LUG|STUD|BUS[_\s-]*BAR|\bBUS\b|PGND|JACK|PLUG|SOCKET|PINHEADER|接线端子|测试点|香蕉|插针|排针)",
    re.IGNORECASE,
)
_ELEC_TERMINAL_NET_RE = re.compile(r"(?:^|_)(?:PGND|BUS)(?:_|$)", re.IGNORECASE)
_OUTLINE_INSET_MM = 0.30


def _resolve_project_and_pcb(project_path: str | Path) -> tuple[Path, Path]:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() == ".eprj3":
        p = p.parent
    epcb = find_epcb2_files(p)[0]
    if p.is_dir():
        return p, epcb
    if epcb.parent.name.lower() == "pcb" and any(epcb.parent.parent.glob("*.eprj3")):
        return epcb.parent.parent, epcb
    return epcb.parent, epcb


def is_mechanical_mounting_hole_pad(
    doc: PcbDocument,
    pad: PadPrimitive,
    pad_to_comp: dict[str, str],
    comp_pads_map: dict[str, list[PadPrimitive]],
    *,
    drill_mm: float,
) -> tuple[bool, str]:
    """Return `(is_mounting_hole, reason)` ensuring active signal/IC pins & 1-pin electrical terminals are never misclassified."""
    net = (pad.net_name or "").strip()
    net_ok = (not net) or is_ground_net_name(net)
    raw_meta = " ".join(str(v) for k, v in (pad.raw or {}).items() if isinstance(v, str) and k not in ("netName", "padType"))
    cid = pad_to_comp.get(pad.id, "")
    if not cid:
        if not net_ok:
            return False, f"standalone_pad_on_active_net:{net}"
        if _ELEC_TERMINAL_NET_RE.search(net) or _ELEC_TERMINAL_META_RE.search(raw_meta):
            return False, f"standalone_electrical_terminal:{net or raw_meta}"
        return True, "standalone_mechanical_pad"

    comp = doc.components.get(cid)
    if comp is None:
        if not net_ok or _ELEC_TERMINAL_NET_RE.search(net) or _ELEC_TERMINAL_META_RE.search(raw_meta):
            return False, f"unowned_electrical_pad:{net}"
        return True, "unowned_pad"

    cpads = comp_pads_map.get(cid, [])
    if len(cpads) > 1:
        return False, f"multi_pin_component:{comp.designator or cid}({len(cpads)}_pins)"
    if not net_ok:
        return False, f"component_pin_on_active_net:{comp.designator or cid}.{pad.num}={net}"

    des = (comp.designator or "").strip()
    meta = " ".join(
        str(comp.attrs.get(k) or "")
        for k in ("FootprintName", "Supplier Footprint", "Value", "DeviceName", "Description", "Name")
    )
    if _ELEC_TERMINAL_DES_RE.match(des) or _ELEC_TERMINAL_META_RE.search(meta) or _ELEC_TERMINAL_META_RE.search(raw_meta):
        return False, f"electrical_terminal_component:{des or cid}"
    if _ELEC_TERMINAL_NET_RE.search(net) and not (_MOUNT_DES_RE.match(des) or _MOUNT_META_RE.search(meta)):
        return False, f"electrical_terminal_net:{des or cid}={net}"
    if _MOUNT_DES_RE.match(des) or _MOUNT_META_RE.search(meta):
        return True, f"single_pin_mounting_component:{des or cid}"
    if not net:
        return True, f"unnetted_single_pin_mechanical_pad:{des or cid}"
    return False, f"ambiguous_single_pin_component:{des or cid}(net={net},drill={drill_mm:.2f}mm)"


def _check_enlarge_clearance(
    doc: PcbDocument,
    pad: PadPrimitive,
    target_pad_mil: float,
    board_poly: Polygon | None,
    *,
    min_clearance_mil: float = 8.0,
) -> tuple[bool, list[str]]:
    """Verify `target_pad_mil` clears board outline (`>= 0.3 mm`), other pads, and all foreign copper."""
    reasons: list[str] = []
    disc = Point(pad.center_x, pad.center_y).buffer(0.5 * target_pad_mil, quad_segs=16)

    # 1. Board outline inset >= 0.30 mm
    if board_poly is not None and not board_poly.is_empty:
        inset_board = board_poly.buffer(-_OUTLINE_INSET_MM * MM_TO_MIL)
        if inset_board.is_empty or not inset_board.contains(disc):
            edge_d_mm = float(board_poly.exterior.distance(Point(pad.center_x, pad.center_y))) * MIL_TO_MM
            reasons.append(
                f"board_edge_clearance:{edge_d_mm:.2f}mm < {0.5 * target_pad_mil * MIL_TO_MM + _OUTLINE_INSET_MM:.2f}mm"
            )

    own_net_u = (pad.net_name or "").strip().upper()
    cu_layers = set(doc.copper_layer_ids() or [1, 2])

    # 2. All OTHER pads (prevent swallowing any neighbor pad regardless of net)
    for op in doc.pads.values():
        if op.id == pad.id:
            continue
        if float(pad_to_geometry(op).distance(disc)) < min_clearance_mil:
            reasons.append(f"pad_collision:{op.id}({op.net_name or 'NO_NET'})")
            break

    # 3. Foreign tracks & arcs on all copper layers
    for ln in doc.lines.values():
        if ln.layer_id not in cu_layers:
            continue
        lu = (ln.net_name or "").strip().upper()
        if own_net_u and lu == own_net_u:
            continue
        if float(line_to_geometry(ln).distance(disc)) < min_clearance_mil:
            reasons.append(f"foreign_track_collision:L{ln.layer_id}:{ln.net_name or 'NO_NET'}")
            break

    for ar in doc.arcs.values():
        if ar.layer_id not in cu_layers:
            continue
        au = (ar.net_name or "").strip().upper()
        if own_net_u and au == own_net_u:
            continue
        if float(arc_to_geometry(ar).distance(disc)) < min_clearance_mil:
            reasons.append(f"foreign_arc_collision:L{ar.layer_id}:{ar.net_name or 'NO_NET'}")
            break

    # 4. Foreign vias
    for v in doc.vias.values():
        vu = (v.net_name or "").strip().upper()
        if own_net_u and vu == own_net_u:
            continue
        if float(Point(v.center_x, v.center_y).distance(disc)) < 0.5 * v.via_diameter + min_clearance_mil:
            reasons.append(f"foreign_via_collision:{v.net_name or 'NO_NET'}")
            break

    # 5. Foreign pours
    foreign_pours = []
    for pr in doc.pours.values():
        if pr.layer_id not in cu_layers:
            continue
        pu = (pr.net_name or "").strip().upper()
        if own_net_u and pu == own_net_u:
            continue
        pg = parse_complex_polygon(pr.path)
        if pg is not None and not pg.is_empty:
            foreign_pours.append(pg)
    if foreign_pours:
        fp_u = unary_union(foreign_pours)
        if float(fp_u.distance(disc)) < min_clearance_mil:
            reasons.append("foreign_pour_collision")

    return (len(reasons) == 0), reasons


def _create_repaired_hole_footprint(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    comp: ComponentPrimitive,
    pad: PadPrimitive,
    *,
    action: Literal["enlarge_pad", "convert_npth"],
    drill_mil: float,
    target_pad_mil: float,
) -> tuple[str, str]:
    """Emit a clean V3 1-pad FOOTPRINT block for a component-owned mounting hole and bind `comp` to it."""
    fp_uuid = patcher._new_id()
    pad_eid = "e1"
    is_npth = action == "convert_npth"
    pad_dia = round(drill_mil if is_npth else target_pad_mil, 4)
    fp_title = f"NPTH_{drill_mil * MIL_TO_MM:.1f}mm" if is_npth else f"PTH_MH_{drill_mil * MIL_TO_MM:.1f}mm"

    pad_rec = {
        "groupId": 0,
        "netName": "",
        "layerId": 12,
        "num": str(pad.num or "1"),
        "centerX": 0.0,
        "centerY": 0.0,
        "padAngle": 0.0,
        "hole": {"holeType": "ROUND", "width": round(drill_mil, 4), "height": round(drill_mil, 4)},
        "defaultPad": {"padType": "ELLIPSE", "width": pad_dia, "height": pad_dia},
        "specialPad": [],
        "padOffsetX": 0,
        "padOffsetY": 0,
        "relativeAngle": 0,
        "plated": not is_npth,
        "padType": "NORMAL",
        "topSolderExpansion": None,
        "bottomSolderExpansion": None,
        "topPasteExpansion": None,
        "bottomPasteExpansion": None,
        "locked": False,
        "zIndex": 10,
        "connectMode": None,
        "spokeSpace": None,
        "spokeWidth": None,
        "spokeAngle": None,
        "padLen": 0,
    }
    blk = [
        patcher._format_dochead("FOOTPRINT", fp_uuid, doc.client or "rf_pilot"),
        patcher._format_record("META", "META", 1, {"title": fp_title, "description": fp_title, "tags": ["MOUNTING_HOLE"], "source": ""}),
        patcher._format_record("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
        patcher._format_record("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
        patcher._format_record("LAYER", '["LAYER",3]', 4, {"layerType": "TOP_SILK", "layerName": "Top Silkscreen Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
        patcher._format_record("LAYER", '["LAYER",12]', 5, {"layerType": "MULTI", "layerName": "Multi-Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
        patcher._format_record("ACTIVE_LAYER", "ACTIVE_LAYER", 6, {"layerId": 1}),
        patcher._format_record("CANVAS", "CANVAS", 7, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        patcher._format_record("PAD", pad_eid, 8, pad_rec),
        patcher._format_record("NET", '["NET",""]', 9, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
    ]
    patcher._pending_lib_blocks.append(("FOOTPRINT", fp_uuid, blk))
    patcher._added_lib_uuids.add(("FOOTPRINT", fp_uuid))
    doc.footprint_uuids.add(fp_uuid)
    doc.footprint_pad_eids[fp_uuid] = {str(pad.num or "1"): pad_eid}

    patcher.update_component_attrs(comp, {"Footprint": fp_uuid, "FootprintName": fp_title})
    comp.attrs["Footprint"] = fp_uuid
    comp.attrs["FootprintName"] = fp_title
    if is_npth:
        patcher.update_pad_net(comp.id, str(pad.num or "1"), pad_eid=pad_eid, new_net="")
        pad.net_name = ""
    else:
        patcher.update_pad_net(comp.id, str(pad.num or "1"), pad_eid=pad_eid, new_net=pad.net_name)

    pad.default_pad = dict(pad_rec["defaultPad"])
    pad.raw = dict(pad.raw)
    pad.raw["defaultPad"] = dict(pad_rec["defaultPad"])
    pad.raw["plated"] = not is_npth
    pad.raw["layerId"] = 12
    pad.layer_id = 12
    if is_npth:
        pad.raw["netName"] = ""
    return fp_uuid, fp_title


def _pad_subset_islands(doc: PcbDocument, net_name: str, target_pad_ids: set[str]) -> list[set[tuple[str, str]]]:
    """Return electrical connected-component node sets on `net_name` covering `target_pad_ids`."""
    net_u = (net_name or "").strip().upper()
    if not net_u or not target_pad_ids:
        return []
    tol = 1.5
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    nodes: dict[tuple[str, str], tuple[int | None, Any]] = {}
    for p in doc.pads.values():
        if (p.net_name or "").strip().upper() == net_u:
            nodes[("pad", p.id)] = (None if p.layer_id == 12 else p.layer_id, pad_to_geometry(p).buffer(tol))
    for ln in doc.lines.values():
        if ln.layer_id in cu_layers and (ln.net_name or "").strip().upper() == net_u:
            nodes[("line", ln.id)] = (ln.layer_id, line_to_geometry(ln).buffer(tol))
    for ar in doc.arcs.values():
        if ar.layer_id in cu_layers and (ar.net_name or "").strip().upper() == net_u:
            nodes[("arc", ar.id)] = (ar.layer_id, arc_to_geometry(ar).buffer(tol))
    for v in doc.vias.values():
        if (v.net_name or "").strip().upper() == net_u:
            nodes[("via", v.id)] = (None, Point(v.center_x, v.center_y).buffer(0.5 * v.via_diameter + tol))
    for pr in doc.pours.values():
        if pr.layer_id in cu_layers and (pr.net_name or "").strip().upper() == net_u:
            pg = parse_complex_polygon(pr.path)
            if pg is not None and not pg.is_empty:
                nodes[("pour", pr.id)] = (pr.layer_id, pg)
    for fl in doc.fills.values():
        if fl.layer_id in cu_layers and (fl.net_name or "").strip().upper() == net_u and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                nodes[("pour", f"fill_{fl.id}")] = (fl.layer_id, fg)

    adj: dict[tuple[str, str], set[tuple[str, str]]] = defaultdict(set)
    keys = list(nodes.keys())
    for i in range(len(keys)):
        ki, (li, gi) = keys[i], nodes[keys[i]]
        for j in range(i + 1, len(keys)):
            kj, (lj, gj) = keys[j], nodes[keys[j]]
            if (li is None or lj is None or li == lj) and gi.intersects(gj):
                adj[ki].add(kj)
                adj[kj].add(ki)

    visited: set[tuple[str, str]] = set()
    islands: list[set[tuple[str, str]]] = []
    for pid in sorted(target_pad_ids):
        pk = ("pad", pid)
        if pk not in nodes:
            islands.append({pk})
            continue
        if pk in visited:
            continue
        comp: set[tuple[str, str]] = set()
        q = deque([pk])
        visited.add(pk)
        while q:
            cur = q.popleft()
            comp.add(cur)
            for nb in adj.get(cur, ()):
                if nb not in visited:
                    visited.add(nb)
                    q.append(nb)
        islands.append(comp)
    return islands


def _pad_subset_component_count(doc: PcbDocument, net_name: str, target_pad_ids: set[str]) -> int:
    return len(_pad_subset_islands(doc, net_name, target_pad_ids))


def _island_routing_anchors(doc: PcbDocument, island: set[tuple[str, str]]) -> list[tuple[float, float, int]]:
    pts: list[tuple[float, float, int]] = []
    for kind, rid in island:
        if kind == "pad" and (p := doc.pads.get(rid)) is not None:
            if p.layer_id == 12:
                pts.extend([(p.center_x, p.center_y, 1), (p.center_x, p.center_y, 2)])
            elif p.layer_id in (1, 2):
                pts.append((p.center_x, p.center_y, p.layer_id))
        elif kind == "line" and (ln := doc.lines.get(rid)) is not None and ln.layer_id in (1, 2):
            pts.extend([(ln.start_x, ln.start_y, ln.layer_id), (ln.end_x, ln.end_y, ln.layer_id)])
        elif kind == "via" and (v := doc.vias.get(rid)) is not None:
            pts.extend([(v.center_x, v.center_y, 1), (v.center_x, v.center_y, 2)])
    return pts


def _prune_or_trim_tracks_entering_npth(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    pad: PadPrimitive,
    old_net: str,
    drill_mil: float,
    min_clearance_mil: float,
) -> dict[str, Any]:
    """Remove or trim `old_net` (or drill-plunging) LINE/ARC/VIA copper entering a newly converted NPTH zone."""
    old_u = (old_net or "").strip().upper()
    cx, cy = pad.center_x, pad.center_y
    hole_r = 0.5 * drill_mil
    clr = max(float(min_clearance_mil), 8.0) + 3.0
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    removed = trimmed = removed_arcs = removed_vias = 0
    deleted_line_ids: list[str] = []
    deleted_line_specs: list[dict[str, Any]] = []
    created_line_specs: list[dict[str, Any]] = []
    deleted_arc_specs: list[dict[str, Any]] = []
    deleted_via_specs: list[dict[str, Any]] = []

    for lid, ln in list(doc.lines.items()):
        if ln.layer_id not in cu_layers:
            continue
        ln_u = (ln.net_name or "").strip().upper()
        seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        excl_r = hole_r + 0.5 * max(ln.width, 6.0) + clr
        dist = float(Point(cx, cy).distance(seg))
        if old_u:
            # Clean all old_net tracks inside clearance zone, AND any foreign track physically intersecting the drill
            if ln_u != old_u and dist >= hole_r + 0.5 * max(ln.width, 6.0) + 2.0:
                continue
        else:
            # Un-netted hole converted to NPTH: still clean GND/empty/any copper plunging straight into the hole clearance
            if dist >= excl_r:
                continue
        if dist >= excl_r:
            continue
        keepout = Point(cx, cy).buffer(excl_r)
        rem = seg.difference(keepout)
        patcher.delete_line(lid)
        doc.lines.pop(lid, None)
        deleted_line_ids.append(lid)
        deleted_line_specs.append({"id": lid, "net": ln.net_name, "layer": ln.layer_id, "start_x": round(ln.start_x, 3), "start_y": round(ln.start_y, 3), "end_x": round(ln.end_x, 3), "end_y": round(ln.end_y, 3), "width_mil": round(ln.width, 3)})
        sub_segs: list[LineString] = []
        if isinstance(rem, LineString) and rem.length >= 8.0:
            sub_segs = [rem]
        elif isinstance(rem, MultiLineString):
            sub_segs = [g for g in rem.geoms if isinstance(g, LineString) and g.length >= 8.0]
        if not sub_segs:
            removed += 1
        else:
            trimmed += 1
            for s in sub_segs:
                coords = list(s.coords)
                if len(coords) >= 2:
                    sx, sy, ex, ey = float(coords[0][0]), float(coords[0][1]), float(coords[-1][0]), float(coords[-1][1])
                    new_id = patcher.add_line(ln.net_name, ln.layer_id, sx, sy, ex, ey, ln.width)
                    doc.lines[new_id] = LinePrimitive(id=new_id, ticket=ln.ticket, layer_id=ln.layer_id, net_name=ln.net_name, start_x=sx, start_y=sy, end_x=ex, end_y=ey, width=ln.width, raw={})
                    created_line_specs.append({"net": ln.net_name, "layer": ln.layer_id, "start_x": round(sx, 3), "start_y": round(sy, 3), "end_x": round(ex, 3), "end_y": round(ey, 3), "width_mil": round(ln.width, 3)})

    for aid, ar in list(doc.arcs.items()):
        if ar.layer_id not in cu_layers:
            continue
        ar_u = (ar.net_name or "").strip().upper()
        dist_a = float(Point(cx, cy).distance(arc_to_geometry(ar)))
        if old_u and ar_u != old_u and dist_a >= hole_r + 2.0:
            continue
        if dist_a < hole_r + clr:
            patcher.delete_arc(aid)
            doc.arcs.pop(aid, None)
            removed_arcs += 1
            deleted_arc_specs.append({"id": aid, "net": ar.net_name, "layer": ar.layer_id, "start_x": round(ar.start_x, 3), "start_y": round(ar.start_y, 3), "end_x": round(ar.end_x, 3), "end_y": round(ar.end_y, 3)})

    for vid, v in list(doc.vias.items()):
        v_u = (v.net_name or "").strip().upper()
        dist_v = math.hypot(v.center_x - cx, v.center_y - cy)
        excl_v = hole_r + 0.5 * max(v.via_diameter, 16.0) + clr
        if old_u and v_u != old_u and dist_v >= hole_r + 0.5 * max(v.via_diameter, 16.0) + 2.0:
            continue
        if dist_v < excl_v:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)
            removed_vias += 1
            deleted_via_specs.append({"id": vid, "net": v.net_name, "x": round(v.center_x, 3), "y": round(v.center_y, 3)})

    return {"removed_lines": removed, "trimmed_lines": trimmed, "removed_arcs": removed_arcs, "removed_vias": removed_vias, "deleted_line_ids": deleted_line_ids, "deleted_line_specs": deleted_line_specs, "created_line_specs": created_line_specs, "deleted_arc_specs": deleted_arc_specs, "deleted_via_specs": deleted_via_specs}


def _route_npth_bypass_if_split(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    old_net: str,
    keep_pad_ids: set[str],
    pre_cc: int,
    min_clearance_mil: float,
    *,
    out_live_lines: list[dict[str, Any]] | None = None,
    out_live_vias: list[dict[str, Any]] | None = None,
) -> tuple[bool, bool]:
    """Return `(was_split, reconnected_ok)` after bridging split `old_net` islands; optionally records live ops."""
    if not old_net or len(keep_pad_ids) <= 1:
        return False, True
    islands = _pad_subset_islands(doc, old_net, keep_pad_ids)
    if len(islands) <= pre_cc:
        return False, True

    inner_gnd = next((l for l in (doc.copper_layer_ids() or [1, 2]) if l not in (1, 2)), None)
    w_mil = 10.0 if _is_power_net(old_net) else 8.0
    clr_hi = max(float(min_clearance_mil), 8.0)

    while len(islands) > pre_cc:
        anchors_0 = _island_routing_anchors(doc, islands[0])
        pair_cands: list[tuple[float, tuple[float, float, int], tuple[float, float, int]]] = []
        for isl_other in islands[1:]:
            for ax, ay, al in anchors_0:
                for bx, by, bl in _island_routing_anchors(doc, isl_other):
                    pair_cands.append((math.hypot(ax - bx, ay - by), (ax, ay, al), (bx, by, bl)))
        pair_cands.sort(key=lambda t: t[0])
        bridged = False
        for grid_m, clr_m, max_exp in ((10.0, clr_hi, 180000), (5.0, max(6.0, float(min_clearance_mil)), 260000)):
            router = PhysicsAwareAStarRouter(
                doc, grid_mil=grid_m, routing_layers=(1, 2), ref_gnd_layer=inner_gnd,
                min_clearance_mil=clr_m, outline_clearance_mil=15.0,
            )
            for _d, (ax, ay, al), (bx, by, bl) in pair_cands[:10]:
                rr = router.route_two_points(
                    old_net, (ax, ay), al, (bx, by), bl,
                    trace_width_mil=w_mil, allow_vias=True, max_expansions=max_exp,
                )
                if rr.get("routed"):
                    pre_lids, pre_vids = set(doc.lines.keys()), set(doc.vias.keys())
                    commit_route_to_doc_and_patcher(doc, patcher, rr, chamfer_90=True)
                    if out_live_lines is not None:
                        for lid in doc.lines:
                            if lid not in pre_lids:
                                ln_n = doc.lines[lid]
                                out_live_lines.append({"net": ln_n.net_name, "layer": ln_n.layer_id, "start_x": round(ln_n.start_x, 3), "start_y": round(ln_n.start_y, 3), "end_x": round(ln_n.end_x, 3), "end_y": round(ln_n.end_y, 3), "width_mil": round(ln_n.width, 3)})
                    if out_live_vias is not None:
                        for vid in doc.vias:
                            if vid not in pre_vids:
                                vn = doc.vias[vid]
                                out_live_vias.append({"net": vn.net_name, "x": round(vn.center_x, 3), "y": round(vn.center_y, 3), "hole_mil": round(vn.hole_diameter, 3), "diameter_mil": round(vn.via_diameter, 3), "suture": False})
                    bridged = True
                    break
            if bridged:
                break
        if not bridged:
            return True, False
        new_islands = _pad_subset_islands(doc, old_net, keep_pad_ids)
        if len(new_islands) >= len(islands):
            return True, False
        islands = new_islands
    return True, True


def repair_broken_mounting_holes_in_doc(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    mode: Literal["auto", "enlarge_pad", "convert_npth"] = "auto",
    enlarge_margin_mm: float = 1.6,
    min_clearance_mil: float = 8.0,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Repair broken mechanical mounting holes in-place on an open `(PcbDocument, SafeEpcb2Patcher)`."""
    if mode not in ("auto", "enlarge_pad", "convert_npth"):
        raise ValueError(f"Unsupported mode {mode!r}; expected 'auto', 'enlarge_pad', or 'convert_npth'")

    margin_mm = max(1.4, min(2.0, float(enlarge_margin_mm)))
    layer_count = len(doc.copper_layer_ids() or [1, 2])
    board_poly = build_board_outline_polygon(doc)
    pad_to_comp, comp_pads_map = _build_pad_to_comp(doc)

    repaired: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    authorized_pin_nets: list[tuple[str, str]] = []
    live_pcb_ops: dict[str, list[Any]] = {k: [] for k in ("modify_pads", "delete_line_ids", "delete_line_specs", "delete_arc_specs", "delete_via_specs", "create_lines", "create_vias")}

    for pad in sorted(doc.pads.values(), key=lambda p: (round(p.center_x, 2), round(p.center_y, 2), p.id)):
        dims = _extract_pth_pad_dims_mm(pad)
        if dims is None:
            continue
        drill_mm, pad_mm = dims
        verdict = classify_pth_against_jlcpcb(drill_mm, pad_mm, layer_count)
        if verdict["legal"] and verdict["annular_ring_mm"] >= 0.075 and pad_mm > drill_mm:
            continue
        if verdict["severity"] != "CRITICAL" and pad_mm > drill_mm and verdict["annular_ring_mm"] >= 0.075:
            continue

        is_mh, mh_reason = is_mechanical_mounting_hole_pad(
            doc, pad, pad_to_comp, comp_pads_map, drill_mm=drill_mm
        )
        if not is_mh:
            skipped.append({
                "pad_id": pad.id,
                "net": pad.net_name,
                "drill_mm": round(drill_mm, 3),
                "pad_mm": round(pad_mm, 3),
                "reason": mh_reason,
            })
            continue

        drill_mil = drill_mm * MM_TO_MIL
        target_pad_mm = drill_mm + margin_mm
        target_pad_mil = target_pad_mm * MM_TO_MIL
        can_enlarge, block_reasons = _check_enlarge_clearance(
            doc, pad, target_pad_mil, board_poly, min_clearance_mil=min_clearance_mil
        )

        if mode == "enlarge_pad":
            if not can_enlarge:
                skipped.append({
                    "pad_id": pad.id, "net": pad.net_name, "drill_mm": round(drill_mm, 3),
                    "pad_mm": round(pad_mm, 3), "reason": "enlarge_pad_blocked:" + ";".join(block_reasons),
                })
                continue
            chosen_action: Literal["enlarge_pad", "convert_npth"] = "enlarge_pad"
        elif mode == "convert_npth":
            chosen_action = "convert_npth"
        else:
            # auto: enlarge only when clearance & edge inset are clean AND pad carries a net (e.g. GND)
            chosen_action = "enlarge_pad" if (can_enlarge and bool((pad.net_name or "").strip())) else "convert_npth"

        old_net = (pad.net_name or "").strip()
        cid = pad_to_comp.get(pad.id, "")
        owner_comp = doc.components.get(cid) if cid else None
        is_standalone = ("PAD", pad.id) in doc.compacted_records

        entry: dict[str, Any] = {
            "pad_id": pad.id, "designator": (owner_comp.designator if owner_comp else ""),
            "pin": str(pad.num or ""), "standalone": is_standalone,
            "location_mil": [round(pad.center_x, 2), round(pad.center_y, 2)],
            "old_net": old_net, "new_net": "" if chosen_action == "convert_npth" else old_net,
            "old_drill_mm": round(drill_mm, 3), "old_pad_mm": round(pad_mm, 3), "action": chosen_action,
            "new_pad_mm": round(drill_mm if chosen_action == "convert_npth" else target_pad_mm, 3),
            "new_plated": chosen_action != "convert_npth", "enlarge_clearance_ok": can_enlarge,
            "enlarge_block_reasons": block_reasons, "classification_reason": mh_reason,
        }

        if not dry_run:
            # Snapshot mutable doc/patcher state so NPTH conversion can cleanly abort if bypass routing fails
            keep_pad_ids = (
                {p.id for p in doc.pads.values() if p.id != pad.id and (p.net_name or "").strip().upper() == old_net.upper()}
                if (chosen_action == "convert_npth" and old_net)
                else set()
            )
            pre_cc = _pad_subset_component_count(doc, old_net, keep_pad_ids) if len(keep_pad_ids) >= 2 else len(keep_pad_ids)
            snap_pend_n = len(patcher._pending_lines)
            snap_lib_n = len(patcher._pending_lib_blocks)
            snap_added_libs = set(patcher._added_lib_uuids)
            snap_fp_uuids = set(doc.footprint_uuids)
            snap_fp_eids = dict(doc.footprint_pad_eids)
            snap_lines, snap_arcs, snap_vias = dict(doc.lines), dict(doc.arcs), dict(doc.vias)
            snap_pad = (dict(pad.raw), pad.layer_id, dict(pad.default_pad) if pad.default_pad else None, dict(pad.hole) if pad.hole else None, pad.net_name)
            snap_comp_attrs = dict(owner_comp.attrs) if owner_comp is not None else None
            snap_comp_rec = doc.compacted_records.get(("PAD", pad.id))

            cleanup_res: dict[str, Any] = {}
            bypass_lines: list[dict[str, Any]] = []
            bypass_vias: list[dict[str, Any]] = []
            if is_standalone:
                nd = dict(pad.raw)
                nd["layerId"] = 12
                nd["hole"] = {"holeType": "ROUND", "width": round(drill_mil, 4), "height": round(drill_mil, 4)}
                if chosen_action == "enlarge_pad":
                    dp = dict(nd.get("defaultPad") or {"padType": "ELLIPSE"})
                    dp["padType"] = dp.get("padType") or "ELLIPSE"
                    dp["width"] = round(target_pad_mil, 4)
                    dp["height"] = round(target_pad_mil, 4)
                    nd["defaultPad"] = dp
                    nd["plated"] = True
                else:
                    nd["plated"] = False
                    nd["netName"] = ""
                    nd["padType"] = "NORMAL"
                    nd["defaultPad"] = {"padType": "ELLIPSE", "width": round(drill_mil, 4), "height": round(drill_mil, 4)}
                t_val = patcher._alloc_ticket()
                patcher._pending_lines.append(patcher._format_record("PAD", pad.id, t_val, nd))
                pad.raw = nd
                pad.layer_id = 12
                pad.default_pad = dict(nd["defaultPad"])
                pad.hole = dict(nd["hole"])
                if chosen_action == "convert_npth":
                    pad.net_name = ""
                    cleanup_res = _prune_or_trim_tracks_entering_npth(doc, patcher, pad, old_net, drill_mil, min_clearance_mil)
                    entry["copper_cleanup"] = {k: cleanup_res[k] for k in ("removed_lines", "trimmed_lines", "removed_arcs", "removed_vias")}
                doc.compacted_records[("PAD", pad.id)] = RawRecord("PCB", doc.doc_uuid, doc.client, "PAD", pad.id, t_val, nd, -1)
            elif owner_comp is not None:
                fp_uuid, fp_title = _create_repaired_hole_footprint(
                    doc, patcher, owner_comp, pad, action=chosen_action, drill_mil=drill_mil, target_pad_mil=target_pad_mil
                )
                entry["new_footprint_uuid"] = fp_uuid
                entry["new_footprint_name"] = fp_title
                if chosen_action == "convert_npth":
                    cleanup_res = _prune_or_trim_tracks_entering_npth(doc, patcher, pad, old_net, drill_mil, min_clearance_mil)
                    entry["copper_cleanup"] = {k: cleanup_res[k] for k in ("removed_lines", "trimmed_lines", "removed_arcs", "removed_vias")}
            else:
                skipped.append({
                    "pad_id": pad.id, "net": old_net, "drill_mm": round(drill_mm, 3), "pad_mm": round(pad_mm, 3),
                    "reason": "non_standalone_pad_missing_owner_component",
                })
                continue

            if chosen_action == "convert_npth" and old_net and len(keep_pad_ids) >= 2:
                was_split, bypass_ok = _route_npth_bypass_if_split(
                    doc, patcher, old_net, keep_pad_ids, pre_cc, min_clearance_mil,
                    out_live_lines=bypass_lines, out_live_vias=bypass_vias,
                )
                entry["old_net_split_detected"] = was_split
                entry["bypass_routed"] = bool(was_split and bypass_ok)
                if was_split and not bypass_ok:
                    del patcher._pending_lines[snap_pend_n:]
                    del patcher._pending_lib_blocks[snap_lib_n:]
                    patcher._added_lib_uuids.clear()
                    patcher._added_lib_uuids.update(snap_added_libs)
                    doc.footprint_uuids.clear()
                    doc.footprint_uuids.update(snap_fp_uuids)
                    doc.footprint_pad_eids.clear()
                    doc.footprint_pad_eids.update(snap_fp_eids)
                    doc.lines.clear()
                    doc.lines.update(snap_lines)
                    doc.arcs.clear()
                    doc.arcs.update(snap_arcs)
                    doc.vias.clear()
                    doc.vias.update(snap_vias)
                    pad.raw, pad.layer_id, pad.default_pad, pad.hole, pad.net_name = snap_pad
                    if owner_comp is not None and snap_comp_attrs is not None:
                        owner_comp.attrs.clear()
                        owner_comp.attrs.update(snap_comp_attrs)
                    if snap_comp_rec is not None:
                        doc.compacted_records[("PAD", pad.id)] = snap_comp_rec
                    skipped.append({
                        "pad_id": pad.id, "net": old_net, "drill_mm": round(drill_mm, 3), "pad_mm": round(pad_mm, 3),
                        "reason": f"convert_npth_aborted_bypass_route_failed:{old_net}",
                    })
                    continue

            if not is_standalone and owner_comp is not None and chosen_action == "convert_npth" and owner_comp.designator:
                authorized_pin_nets.append((owner_comp.designator.strip().upper(), str(pad.num or "1").strip()))

            live_pcb_ops["modify_pads"].append({
                "pad_id": pad.id, "designator": (owner_comp.designator if owner_comp else ""), "pin": str(pad.num or "1"),
                "x": round(pad.center_x, 3), "y": round(pad.center_y, 3), "action": chosen_action,
                "drill_mil": round(drill_mil, 4), "pad_dia_mil": round(drill_mil if chosen_action == "convert_npth" else target_pad_mil, 4),
                "plated": chosen_action != "convert_npth", "net": "" if chosen_action == "convert_npth" else old_net,
                "old_net": old_net, "cleanup_clearance_mil": round(max(float(min_clearance_mil), 8.0) + 3.0, 2),
            })
            if cleanup_res:
                for ck, lk in (("deleted_line_ids", "delete_line_ids"), ("deleted_line_specs", "delete_line_specs"), ("deleted_arc_specs", "delete_arc_specs"), ("deleted_via_specs", "delete_via_specs"), ("created_line_specs", "create_lines")):
                    live_pcb_ops[lk].extend(cleanup_res.get(ck) or [])
            live_pcb_ops["create_lines"].extend(bypass_lines)
            live_pcb_ops["create_vias"].extend(bypass_vias)

        repaired.append(entry)

    post_p2c = _build_pad_to_comp(doc)[0]
    post_findings = audit_jlcpcb_via_and_pth_rules(doc, post_p2c)
    rem_pth = [f for f in post_findings if f.get("code") == "PTH_PAD_ANNULAR_RING_VIOLATION"]
    return {
        "ok": True, "dry_run": dry_run, "mode": mode,
        "repaired_count": len(repaired), "repaired_holes": repaired,
        "skipped_count": len(skipped), "skipped_holes": skipped,
        "authorized_pin_nets": [list(pair) for pair in authorized_pin_nets],
        "remaining_pth_violations": sum(int((f.get("metrics") or {}).get("violation_count", 1)) for f in rem_pth),
        "live_pcb_ops": live_pcb_ops,
    }


def fix_broken_mounting_holes(
    project_path: str | Path,
    *,
    output_dir: str | Path | None = None,
    mode: Literal["auto", "enlarge_pad", "convert_npth"] = "auto",
    enlarge_margin_mm: float = 1.6,
    min_clearance_mil: float = 8.0,
    confirmed: bool = False,
    dry_run: bool = True,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """Repair broken mechanical mounting-hole PTH pads (`PTH_PAD_ANNULAR_RING_VIOLATION`) with HITL & rollback guard."""
    src_root, epcb_path = _resolve_project_and_pcb(project_path)
    doc = parse_epcb2(epcb_path)
    patcher = SafeEpcb2Patcher(doc)

    effective_dry = bool(dry_run) or (not bool(confirmed))
    if effective_dry:
        preview = repair_broken_mounting_holes_in_doc(
            doc, patcher, mode=mode, enlarge_margin_mm=enlarge_margin_mm, min_clearance_mil=min_clearance_mil, dry_run=True
        )
        return {
            **preview, "confirmed": bool(confirmed), "requires_confirmation": not bool(confirmed),
            "modified": False, "output_path": str(output_dir) if output_dir else str(src_root),
            "summary": (
                f"Dry-run preview: {preview['repaired_count']} broken mounting hole(s) queued for repair "
                f"(mode={mode}, skipped={preview['skipped_count']}). Pass confirmed=True, dry_run=False to apply."
            ),
        }

    before_snap = snapshot_pad_nets(doc)
    res = repair_broken_mounting_holes_in_doc(
        doc, patcher, mode=mode, enlarge_margin_mm=enlarge_margin_mm, min_clearance_mil=min_clearance_mil, dry_run=False
    )
    if res["repaired_count"] == 0:
        return {
            **res, "confirmed": True, "modified": False, "rolled_back": False,
            "output_path": str(output_dir) if output_dir else str(src_root),
            "summary": "No broken mechanical mounting holes required modification.",
        }

    in_place = output_dir is None or Path(output_dir).resolve() == src_root.resolve()
    target_dir = src_root if in_place else Path(output_dir)

    with tempfile.TemporaryDirectory(prefix="rf_pilot_mh_fix_") as td:
        td_path = Path(td)
        stage_dir, backup_dir = td_path / "stage_out", td_path / "backup"
        shutil.copytree(src_root, backup_dir)

        written_pcb = patcher.write_to_project(stage_dir)
        post_doc = parse_epcb2(written_pcb)
        guard = verify_pad_net_blast_radius(
            before_snap, snapshot_pad_nets(post_doc),
            authorized_pin_nets=[tuple(p) for p in res["authorized_pin_nets"]], allow_new_designators=False,
        )
        post_findings = audit_jlcpcb_via_and_pth_rules(post_doc, _build_pad_to_comp(post_doc)[0])
        rem_pth_cnt = sum(
            int((f.get("metrics") or {}).get("violation_count", 1))
            for f in post_findings if f.get("code") == "PTH_PAD_ANNULAR_RING_VIOLATION"
        )

        if not guard["passed"]:
            if in_place:
                rollback_project_dir_from_backup(src_root, backup_dir)
            return {
                "ok": False, "dry_run": False, "confirmed": True, "modified": False, "rolled_back": True,
                "violation": guard["summary"], "mutation_guard": guard, "remaining_pth_violations": rem_pth_cnt,
            }

        if in_place:
            rollback_project_dir_from_backup(src_root, stage_dir)
            final_pcb = find_epcb2_files(src_root)[0]
        else:
            if target_dir.exists():
                shutil.rmtree(target_dir)
            shutil.copytree(stage_dir, target_dir)
            final_pcb = find_epcb2_files(target_dir)[0]

    live_result: dict[str, Any] | None = None
    if apply_to_live_easyeda and res.get("live_pcb_ops"):
        from ..eda.lceda_cli import LcedaCli
        from ..eda.lceda_live_helpers import execute_unified_live_push

        live_result = execute_unified_live_push(
            LcedaCli(), session_id=live_session_id, backup_dir=target_dir / "live_backup",
            live_pcb_ops=res["live_pcb_ops"], rebuild_copper=True, run_drc=True, save_after=True,
        )

    return {
        **res, "ok": True if live_result is None else bool(live_result.get("ok")),
        "confirmed": True, "modified": True, "rolled_back": False,
        "output_path": str(target_dir), "pcb_path": str(final_pcb),
        "mutation_guard": guard, "remaining_pth_violations": rem_pth_cnt, "live_easyeda": live_result,
        "summary": (
            f"Repaired {res['repaired_count']} broken mounting hole(s) "
            f"(enlarged={sum(1 for h in res['repaired_holes'] if h['action'] == 'enlarge_pad')}, "
            f"npth={sum(1 for h in res['repaired_holes'] if h['action'] == 'convert_npth')}); "
            f"remaining PTH_PAD_ANNULAR_RING_VIOLATION={rem_pth_cnt}."
        ),
    }
