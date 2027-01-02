"""Deterministic Pre-Flight Board Bring-Up & Fatal Routing Checker.

Checks whether a PCB can safely power up, boot, and communicate BEFORE or ALONGSIDE
RF/High-Speed electromagnetic optimization — strictly using deterministic netlist,
embedded SYMBOL pin tables, and 2D+layer Shapely copper connectivity (zero LLM guessing):

1. UNROUTED_NET — 2D + multi-layer copper Union-Find across PADs, LINEs, ARCs, VIAs, and POURs
   to catch broken/unrouted traces, missing vias, or isolated GND/power islands.
2. POWER_PIN_HAZARD & LDO_SANITY — power-to-GND shorts, floating IC power pins, LDO input/output caps.
3. DECOUPLING_CAP_AUDIT — Euclidean distance from every active IC power pad to nearest same-net C* pad.
4. CRYSTAL_LAYOUT_AUDIT — crystal trace length (<= 500 mil) and foreign noisy trace intrusion under crystal.
5. INTERFACE_AND_BOOT_SANITY — ESP32/MCU EN/NRST floating/GND check, USB D+/D- swap check, UART TX-TX check.
6. MODULE_ANTENNA_KEEPOUT — onboard PCB-antenna copper/trace intrusion across all layers.

Every finding explicitly labels `confidence`:
- `"CONFIRMED"`: 100% deterministically proven from PCB geometry / netlist / embedded SYMBOL pins.
- `"NEEDS_MANUAL_CHECK"`: Flagged anomaly that requires engineer schematic/intent confirmation.
"""

from __future__ import annotations

import logging
import math
import re
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, field
from typing import Any

import shapely
from shapely import affinity
from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.prepared import prep
from shapely.strtree import STRtree

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    build_layer_copper_geometry,
    fill_to_geometry,
    is_ground_net_name,
    parse_complex_polygon,
    poly_stroke_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, PadPrimitive, PcbDocument, pad_belongs_to_comp_id
from .analyzer import audit_module_antenna_keepouts
from .cad_dfm_rules import run_cad_dfm_and_analog_interface_audit
from .grounding_si import (
    audit_ground_plane_integrity,
    audit_high_speed_return_paths,
    audit_multi_domain_grounding,
    check_out_of_outline_components,
    reconcile_unrouted_findings_with_native_drc,
)
from .bus_timing import check_highspeed_bus_timing
from .ir_drop import check_power_ir_drop
from .pi_emc import (
    _is_power_net,
    check_board_edge_radiation,
    check_dcdc_sw_and_hot_loop,
    check_esd_tvs_routing_order,
    check_power_trunk_capacity,
)
from .pmic_audit import check_pmic_and_bga_power
from .sch_pcb_parity import check_sch_pcb_parity_for_preflight, resolve_parity_sch_docs
from .sch_semantic_audit import audit_schematic_semantics
from .supply_chain_alt import check_mlcc_dc_bias_for_preflight
from .thermal_mcad import check_thermal_mcad_for_preflight_with_report
from .rlc_audit import (
    classify_component_role,
    is_component_dnp,
    parse_capacitance_farad,
    parse_resistance_ohm,
    run_rlc_parameter_audit,
)
from .rf_chain import GROUND_NET_EXACT, POWER_PREFIXES, _build_comp_net_maps, _extract_device_name


CONNECTOR_OR_PASSIVE_PREFIXES = (
    "C",
    "R",
    "L",
    "FB",
    "D",
    "LED",
    "Q",
    "SW",
    "KEY",
    "H",
    "P",
    "J",
    "USB",
    "TP",
    "TEST",
    "ANT",
    "RF",
    "M",
    "O",
    "F",
)

LDO_KEYWORDS = ("AMS1117", "LM317", "LM1117", "ME6211", "XC6206", "RT9013", "TLV1117", "AP2112", "HT7333", "LDO")
CRYSTAL_KEYWORDS = ("XTAL", "CRYSTAL", "MHZ", "32.768K", "OSC")


@dataclass
class PreflightFinding:
    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "connectivity" | "power_decoupling" | "clock_crystal" | "boot_interface" | "rf_module_keepout"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


@dataclass
class PreflightReport:
    project_name: str
    has_embedded_symbol_pins: bool
    total_nets_checked: int
    unrouted_net_count: int
    power_decoupling_issue_count: int
    crystal_issue_count: int
    boot_interface_issue_count: int
    module_keepout_issue_count: int
    pi_emc_issue_count: int = 0
    rlc_value_issue_count: int = 0
    hs_bus_timing_issue_count: int = 0
    pmic_power_issue_count: int = 0
    sch_semantic_issue_count: int = 0
    sch_pcb_parity_issue_count: int = 0
    thermal_mcad_issue_count: int = 0
    team_rule_issue_count: int = 0
    analog_dfm_issue_count: int = 0
    pitfall_issue_count: int = 0
    parity: dict[str, Any] = field(default_factory=dict)
    team_rules_applied: str | None = None
    engineer_profile_applied: str | None = None
    profile_focus: dict[str, Any] = field(default_factory=dict)
    confirmed_critical_count: int = 0
    needs_manual_check_count: int = 0
    bringup_ready: bool = True
    findings: list[PreflightFinding] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _is_gnd(net: str) -> bool:
    u = net.strip().upper()
    return (u in GROUND_NET_EXACT and u != "") or u.endswith("_GND") or u.startswith("GND")


def _is_power_rail(net: str) -> bool:
    u = net.strip().upper()
    if not u or _is_gnd(u):
        return False
    if u.startswith(POWER_PREFIXES):
        return True
    if any(tok in u for tok in ("3V3", "3.3V", "5V", "1V8", "2.5V", "12V", "VCC", "VDD", "VBAT", "VBUS")):
        return True
    return False


def _match_pad_to_comp(doc: PcbDocument) -> dict[str, str]:
    """Map world PadPrimitive.id -> owning ComponentPrimitive.id using O(1) prefix buckets & spatial grid."""
    pad_to_comp: dict[str, str] = {}
    if not doc.pads or not doc.components:
        return pad_to_comp

    # Bucket component IDs by 4-char and 2-char prefixes (sorted longest-first inside each bucket)
    buckets_4: dict[str, list[str]] = {}
    buckets_2: dict[str, list[str]] = {}
    short_cids: list[str] = []
    for cid in sorted(doc.components.keys(), key=len, reverse=True):
        if len(cid) >= 4:
            buckets_4.setdefault(cid[:4], []).append(cid)
        elif len(cid) >= 2:
            buckets_2.setdefault(cid[:2], []).append(cid)
        elif cid:
            short_cids.append(cid)

    spatial_grid: dict[tuple[int, int], list[tuple[str, float, float]]] | None = None

    for pid, pad in doc.pads.items():
        matched: str | None = None
        fallback_prefix: str | None = None
        plen = len(pid)
        if plen > 4:
            b4 = buckets_4.get(pid[:4])
            if b4:
                for cid in b4:
                    if plen > len(cid) and pid.startswith(cid):
                        if pad_belongs_to_comp_id(pid, cid):
                            matched = cid
                            break
                        if fallback_prefix is None:
                            fallback_prefix = cid
        if matched is None and plen > 2:
            b2 = buckets_2.get(pid[:2])
            if b2:
                for cid in b2:
                    if plen > len(cid) and pid.startswith(cid):
                        if pad_belongs_to_comp_id(pid, cid):
                            matched = cid
                            break
                        if fallback_prefix is None:
                            fallback_prefix = cid
        if matched is None and short_cids:
            for cid in short_cids:
                if plen > len(cid) and pid.startswith(cid):
                    if pad_belongs_to_comp_id(pid, cid):
                        matched = cid
                        break
                    if fallback_prefix is None:
                        fallback_prefix = cid
        if matched is None and fallback_prefix is not None:
            matched = fallback_prefix
        if matched is None:
            if spatial_grid is None:
                spatial_grid = {}
                for cid, c in doc.components.items():
                    gx, gy = int(math.floor(c.x / 60.0)), int(math.floor(c.y / 60.0))
                    spatial_grid.setdefault((gx, gy), []).append((cid, c.x, c.y))
            best_d = 60.0
            pgx, pgy = int(math.floor(pad.center_x / 60.0)), int(math.floor(pad.center_y / 60.0))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for cid, cx, cy in spatial_grid.get((pgx + dx, pgy + dy), ()):
                        d = math.hypot(pad.center_x - cx, pad.center_y - cy)
                        if d < best_d:
                            best_d = d
                            matched = cid
        if matched is not None:
            pad_to_comp[pid] = matched
    return pad_to_comp


def _check_copper_connectivity(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
    out_of_outline_cids: set[str] | None = None,
) -> tuple[int, list[PreflightFinding]]:
    """Verify 2D + multi-layer physical copper connectivity across all nets with >= 2 pads."""
    findings: list[PreflightFinding] = []
    copper_layers = set(doc.copper_layer_ids() or [1, 2])
    skip_cids = out_of_outline_cids or set()

    pads_by_net: dict[str, list[PadPrimitive]] = {}
    display_net_name: dict[str, str] = {}
    for pad in doc.pads.values():
        if pad.net_name:
            if pad_to_comp.get(pad.id) in skip_cids:
                continue
            ukey = pad.net_name.upper()
            display_net_name.setdefault(ukey, pad.net_name)
            pads_by_net.setdefault(ukey, []).append(pad)

    pours_by_net_layer: dict[tuple[str, int], Any] = {}
    pour_pairs = {(pr.net_name, pr.layer_id) for pr in doc.pours.values() if pr.net_name}
    for net_n, lid in pour_pairs:
        geom = build_layer_copper_geometry(doc, lid, net_n)
        ukey = net_n.upper()
        if (ukey, lid) in pours_by_net_layer:
            pours_by_net_layer[(ukey, lid)] = pours_by_net_layer[(ukey, lid)].union(geom)
        else:
            pours_by_net_layer[(ukey, lid)] = geom

    fills_by_unet: dict[str, list[Any]] = {}
    for fl in doc.fills.values():
        if fl.net_name and fl.layer_id in copper_layers and fl.fill_style in (0, 1, 2):
            fills_by_unet.setdefault(fl.net_name.upper(), []).append(fl)

    lines_by_unet: dict[str, list[Any]] = {}
    for ln in doc.lines.values():
        if ln.net_name:
            lines_by_unet.setdefault(ln.net_name.upper(), []).append(ln)
    arcs_by_unet: dict[str, list[Any]] = {}
    for arc in doc.arcs.values():
        if arc.net_name:
            arcs_by_unet.setdefault(arc.net_name.upper(), []).append(arc)
    vias_by_unet: dict[str, list[Any]] = {}
    for via in doc.vias.values():
        if via.net_name:
            vias_by_unet.setdefault(via.net_name.upper(), []).append(via)

    polys_by_unet: dict[str, list[tuple[Any, int]]] = {}
    for (rt, _), rec in doc.compacted_records.items():
        if rt != "POLY" or not isinstance(rec.data, dict):
            continue
        pnet = str(rec.data.get("netName") or "").strip()
        if not pnet:
            continue
        plid = int(rec.data.get("layerId", 0) or 0)
        ptype = str(rec.data.get("polyType") or "").upper()
        if plid not in copper_layers or ptype == "BOARD_OUTLINE":
            continue
        pgeom = poly_stroke_to_geometry(list(rec.data.get("path") or []), width_mil=float(rec.data.get("width", 6.0) or 6.0))
        if pgeom is not None and not pgeom.is_empty:
            polys_by_unet.setdefault(pnet.upper(), []).append((pgeom, plid))

    for td in doc.teardrops.values():
        if not td.net_name or td.layer_id not in copper_layers or not td.path:
            continue
        td_geom = parse_complex_polygon(td.path)
        if td_geom is None or td_geom.is_empty:
            td_geom = poly_stroke_to_geometry(td.path, width_mil=4.0)
        if td_geom is not None and not td_geom.is_empty:
            polys_by_unet.setdefault(td.net_name.upper(), []).append((td_geom, td.layer_id))

    nets_checked = 0
    for unet, net_pads in sorted(pads_by_net.items()):
        if len(net_pads) < 2:
            continue
        net_name = display_net_name[unet]
        nets_checked += 1

        # Build list of conductive items: (geom, set_of_layers, is_pad_idx_or_None)
        items: list[tuple[Any, set[int], int | None]] = []
        for idx, pad in enumerate(net_pads):
            p_layers = copper_layers if (pad.layer_id == 12 or pad.hole is not None) else {pad.layer_id}
            dp = pad.default_pad
            if isinstance(dp, dict):
                pw = float(dp.get("width", 20.0))
                ph = float(dp.get("height", 20.0))
                ptype = str(dp.get("padType", "RECT")).upper()
                if ptype == "ELLIPSE" or (ptype == "ROUND" and abs(pw - ph) < 1e-6):
                    pgeom = Point(pad.center_x, pad.center_y).buffer(max(pw, ph) / 2.0 + 2.0, quad_segs=4)
                else:
                    pgeom = box(
                        pad.center_x - pw / 2.0 - 2.0,
                        pad.center_y - ph / 2.0 - 2.0,
                        pad.center_x + pw / 2.0 + 2.0,
                        pad.center_y + ph / 2.0 + 2.0,
                    )
                    if abs(pad.pad_angle) > 1e-6:
                        pgeom = affinity.rotate(pgeom, pad.pad_angle, origin=(pad.center_x, pad.center_y))
            else:
                pgeom = Point(pad.center_x, pad.center_y).buffer(14.0, quad_segs=4)
            items.append((pgeom, p_layers, idx))

        net_lines_list = lines_by_unet.get(unet, [])
        if len(net_lines_list) >= 32:
            raw_l_geoms = [LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]) for ln in net_lines_list]
            l_radii = [max(ln.width / 2.0, 0.1) + 1.5 for ln in net_lines_list]
            buf_l_geoms = shapely.buffer(raw_l_geoms, l_radii, quad_segs=4, cap_style="round")
            for ln, lgeom in zip(net_lines_list, buf_l_geoms.tolist()):
                items.append((lgeom, {ln.layer_id}, None))
        else:
            for ln in net_lines_list:
                lgeom = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).buffer(
                    max(ln.width / 2.0, 0.1) + 1.5, cap_style="round", quad_segs=4
                )
                items.append((lgeom, {ln.layer_id}, None))
        for arc in arcs_by_unet.get(unet, []):
            ageom = arc_to_linestring(arc).buffer(max(arc.width / 2.0, 0.1) + 1.5, cap_style="round", quad_segs=4)
            items.append((ageom, {arc.layer_id}, None))
        net_vias_list = vias_by_unet.get(unet, [])
        if len(net_vias_list) >= 32:
            raw_v_pts = shapely.points([(v.center_x, v.center_y) for v in net_vias_list])
            v_radii = [max(v.via_diameter / 2.0, 0.5) + 2.0 for v in net_vias_list]
            for vgeom in shapely.buffer(raw_v_pts, v_radii, quad_segs=4).tolist():
                items.append((vgeom, copper_layers, None))
        else:
            for via in net_vias_list:
                vgeom = Point(via.center_x, via.center_y).buffer(max(via.via_diameter / 2.0, 0.5) + 2.0, quad_segs=4)
                items.append((vgeom, copper_layers, None))
        for pgeom, plid in polys_by_unet.get(unet, []):
            items.append((pgeom.buffer(1.5, quad_segs=4), {plid}, None))
        large_fill_islands: list[tuple[Any, int]] = []
        for fl in fills_by_unet.get(unet, []):
            fgeom = fill_to_geometry(fl)
            if not fgeom.is_empty:
                if fgeom.area >= 25000.0:
                    large_fill_islands.append((fgeom, fl.layer_id))
                else:
                    items.append((fgeom.buffer(2.0, quad_segs=4), {fl.layer_id}, None))
        non_pour_count = len(items)
        net_pour_islands: list[tuple[int, int, Any, Any, tuple[float, float, float, float]]] = []
        for fgeom, flid in large_fill_islands:
            sub_fpolys = [fgeom] if isinstance(fgeom, Polygon) else [
                g for g in getattr(fgeom, "geoms", []) if isinstance(g, Polygon) and not g.is_empty
            ]
            for sp in sub_fpolys:
                p_idx = len(items)
                items.append((sp, {flid}, None))
                net_pour_islands.append((p_idx, flid, sp, prep(sp), sp.bounds))
        for (pn_u, plid), pgeom in pours_by_net_layer.items():
            if pn_u == unet and not pgeom.is_empty:
                sub_polys = [pgeom] if isinstance(pgeom, Polygon) else [
                    g for g in getattr(pgeom, "geoms", []) if isinstance(g, Polygon) and not g.is_empty
                ]
                for sp in sub_polys:
                    p_idx = len(items)
                    items.append((sp, {plid}, None))
                    net_pour_islands.append((p_idx, plid, sp, prep(sp), sp.bounds))

        n_items = len(items)
        parent = list(range(n_items))

        def _find(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def _union(a: int, b: int) -> None:
            ra, rb = _find(a), _find(b)
            if ra != rb:
                parent[ra] = rb

        np_tree: STRtree | None = None
        if non_pour_count >= 64:
            np_geoms = [items[idx][0] for idx in range(non_pour_count)]
            np_tree = STRtree(np_geoms)
            qa, qb = np_tree.query(np_geoms, predicate="intersects")
            mask = qa < qb
            qa_list = qa[mask].tolist()
            qb_list = qb[mask].tolist()
            item_layers = [items[idx][1] for idx in range(non_pour_count)]
            for ia, ib in zip(qa_list, qb_list):
                if _find(ia) != _find(ib) and (item_layers[ia] & item_layers[ib]):
                    _union(ia, ib)
        else:
            bboxes = [items[idx][0].bounds for idx in range(non_pour_count)]
            for i in range(non_pour_count):
                gi, li, _ = items[i]
                bi = bboxes[i]
                for j in range(i + 1, non_pour_count):
                    if _find(i) == _find(j):
                        continue
                    _, lj, _ = items[j]
                    if not (li & lj):
                        continue
                    bj = bboxes[j]
                    if bi[2] < bj[0] or bj[2] < bi[0] or bi[3] < bj[1] or bj[3] < bi[1]:
                        continue
                    if gi.intersects(items[j][0]):
                        _union(i, j)

        # Bridge standard 10-20 mil thermal-relief spoke moat for same-net copper pour islands
        # without calling .buffer(22.0) on huge multi-thousand-hole POURED polygons!
        if net_pour_islands and non_pour_count > 0:
            if np_tree is not None:
                spoke_buf_cache: dict[int, Any] = {}
                for p_idx, plid, sp_poly, pprep, (pb0, pb1, pb2, pb3) in net_pour_islands:
                    # 1. Fast C++ STRtree direct-touch union (covers vias & flooded traces with 0 buffer calls)
                    for hit_i in np_tree.query(sp_poly, predicate="intersects").tolist():
                        if plid in items[hit_i][1] and _find(hit_i) != _find(p_idx):
                            _union(hit_i, p_idx)
                    # 2. Check 20-mil thermal-relief spoke bridge ONLY for remaining disconnected components
                    cand_idxs = np_tree.query(box(pb0 - 21.0, pb1 - 21.0, pb2 + 21.0, pb3 + 21.0)).tolist()
                    for i in cand_idxs:
                        if plid not in items[i][1] or _find(i) == _find(p_idx):
                            continue
                        g_spoke = spoke_buf_cache.get(i)
                        if g_spoke is None:
                            g_spoke = items[i][0].buffer(20.0, quad_segs=3)
                            spoke_buf_cache[i] = g_spoke
                        if pprep.intersects(g_spoke):
                            _union(i, p_idx)
                # Also intersect pour/fill islands sharing the same layer
                for a_idx in range(len(net_pour_islands)):
                    pa_i, pa_lid, pa_poly, pa_prep, ba = net_pour_islands[a_idx]
                    for b_idx in range(a_idx + 1, len(net_pour_islands)):
                        pb_i, pb_lid, pb_poly, _, bb = net_pour_islands[b_idx]
                        if pa_lid != pb_lid or _find(pa_i) == _find(pb_i):
                            continue
                        if ba[2] < bb[0] or bb[2] < ba[0] or ba[3] < bb[1] or bb[3] < ba[1]:
                            continue
                        if pa_prep.intersects(pb_poly):
                            _union(pa_i, pb_i)
            else:
                np_bounds = [items[idx][0].bounds for idx in range(non_pour_count)]
                spoke_buf_cache = {}
                for p_idx, plid, _sp_poly, pprep, (pb0, pb1, pb2, pb3) in net_pour_islands:
                    eb0, eb1, eb2, eb3 = pb0 - 21.0, pb1 - 21.0, pb2 + 21.0, pb3 + 21.0
                    for i in range(non_pour_count):
                        if plid not in items[i][1] or _find(i) == _find(p_idx):
                            continue
                        bi = np_bounds[i]
                        if bi[2] < eb0 or eb2 < bi[0] or bi[3] < eb1 or eb3 < bi[1]:
                            continue
                        g_spoke = spoke_buf_cache.get(i)
                        if g_spoke is None:
                            g_spoke = items[i][0].buffer(20.0, quad_segs=3)
                            spoke_buf_cache[i] = g_spoke
                        if pprep.intersects(g_spoke):
                            _union(i, p_idx)

        pad_roots: dict[int, list[PadPrimitive]] = {}
        for item_idx, (_, _, pad_idx) in enumerate(items):
            if pad_idx is not None:
                pad_roots.setdefault(_find(item_idx), []).append(net_pads[pad_idx])

        if len(pad_roots) > 1:
            islands = sorted(pad_roots.values(), key=len, reverse=True)
            isolated_sample = islands[-1][0]
            comp_id = pad_to_comp.get(isolated_sample.id, "")
            des = doc.components[comp_id].designator if comp_id in doc.components else isolated_sample.id
            involved_des = sorted(
                {
                    doc.components[pad_to_comp[p.id]].designator
                    for grp in islands
                    for p in grp
                    if p.id in pad_to_comp and pad_to_comp[p.id] in doc.components and doc.components[pad_to_comp[p.id]].designator
                }
            )
            findings.append(
                PreflightFinding(
                    code="UNROUTED_NET",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="connectivity",
                    message=(
                        f"网络 '{net_name}' 存在未连通断路/飞线！板内共 {len(net_pads)} 个焊盘分裂为 {len(islands)} 个互不导通的飞线子网 "
                        f"(例如器件 {des} 焊盘#{isolated_sample.num} @ ({isolated_sample.center_x:.1f}, {isolated_sample.center_y:.1f}) mil 未打过孔或走线连通)"
                    ),
                    designators=involved_des[:8],
                    net_name=net_name,
                    location_mil=(round(isolated_sample.center_x, 1), round(isolated_sample.center_y, 1)),
                    metrics={"total_pads": len(net_pads), "copper_islands": len(islands)},
                )
            )
    return nets_checked, findings


def _check_power_and_decoupling(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[PreflightFinding]:
    """Audit active IC power-pin decoupling capacitor proximity and LDO rail sanity."""
    findings: list[PreflightFinding] = []
    comp_pins, net_to_comps = _build_comp_net_maps(doc)

    # Collect valid decoupling capacitor pads (>= 1nF if capacitance is known; exclude pF crystal/RF caps!)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    cap_pads_by_net: dict[str, list[tuple[str, float, float]]] = {}
    any_cap_pads_by_net: dict[str, list[tuple[str, float, float]]] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if not cid or cid not in doc.components or not pad.net_name:
            continue
        if roles.get(cid) == "capacitor" or doc.components[cid].designator.upper().startswith("C"):
            c_obj = doc.components[cid]
            any_cap_pads_by_net.setdefault(pad.net_name, []).append((c_obj.designator, pad.center_x, pad.center_y))
            cv = parse_capacitance_farad(c_obj)
            if cv is None or cv >= 1.0e-9:
                cap_pads_by_net.setdefault(pad.net_name, []).append((c_obj.designator, pad.center_x, pad.center_y))

    # Map (comp_id, pad_num) -> PadPrimitive and comp_id -> list[PadPrimitive]
    comp_pad_objs: dict[tuple[str, str], PadPrimitive] = {}
    pads_by_cid: dict[str, list[PadPrimitive]] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if cid:
            if pad_belongs_to_comp_id(pad.id, cid) or cid in doc.components:
                pads_by_cid.setdefault(cid, []).append(pad)
            if pad.num:
                comp_pad_objs[(cid, pad.num)] = pad

    all_board_nets: set[str] = (
        {p.net_name.strip() for p in doc.pads.values() if p.net_name and p.net_name.strip()}
        | {n.strip() for pm in comp_pins.values() for n in pm.values() if n and n.strip()}
        | {pr.net_name.strip() for pr in doc.pours.values() if pr.net_name and pr.net_name.strip()}
        | {ln.net_name.strip() for ln in doc.lines.values() if ln.net_name and ln.net_name.strip()}
    )
    board_has_gnd = any(is_ground_net_name(n) or _is_gnd(n) for n in all_board_nets)
    board_has_power = any(
        (not is_ground_net_name(n) and not _is_gnd(n)) and (_is_power_net(n) or _is_power_rail(n))
        for n in all_board_nets
    )

    # Identify 1..2-hop RC/LC/ferrite-bead/fuse/diode filtered positive supply nodes
    # (e.g. +5V -> D_OR -> R_10R -> $29N1225 feeding PWM controller VCC) and nets bypassed to GND by >=10nF decoupling caps
    filtered_power_unets: set[str] = set()
    low_z_edges: list[set[str]] = []
    shunt_decap_gnd_unets: set[str] = set()
    for p_cid, p_comp in doc.components.items():
        if is_component_dnp(p_comp):
            continue
        p_role = roles.get(p_cid, "other")
        p_des_u = (p_comp.designator or "").strip().upper()
        p_nets = sorted({nv.strip() for nv in comp_pins.get(p_cid, {}).values() if nv and nv.strip()})
        if p_role == "capacitor" and len(p_nets) == 2:
            cv_d = parse_capacitance_farad(p_comp)
            if cv_d is None or cv_d >= 1.0e-8:
                g0 = is_ground_net_name(p_nets[0]) or _is_gnd(p_nets[0])
                g1 = is_ground_net_name(p_nets[1]) or _is_gnd(p_nets[1])
                if g0 and not g1:
                    shunt_decap_gnd_unets.add(p_nets[1].upper())
                elif g1 and not g0:
                    shunt_decap_gnd_unets.add(p_nets[0].upper())
        is_low_z_filter = False
        if p_role in ("ferrite_bead", "inductor", "diode") or p_des_u.startswith("F"):
            is_low_z_filter = True
        elif p_role == "resistor":
            rv_f = parse_resistance_ohm(p_comp)
            if rv_f is None or rv_f <= 100.0:
                is_low_z_filter = True
        if is_low_z_filter and 2 <= len(p_nets) <= 3:
            non_g = {nv for nv in p_nets if not is_ground_net_name(nv) and not _is_gnd(nv)}
            if len(non_g) >= 2:
                low_z_edges.append(non_g)
    for _hop in range(2):
        for edge_nets in low_z_edges:
            if any(_is_power_net(nv) or _is_power_rail(nv) or nv.upper() in filtered_power_unets for nv in edge_nets):
                for nv in edge_nets:
                    if not (_is_power_net(nv) or _is_power_rail(nv)):
                        filtered_power_unets.add(nv.upper())

    _NON_ACTIVE_IC_DES_PREFIXES = (
        "J", "H", "P", "CN", "CON", "FPC", "USB", "HDMI", "RJ", "TF", "SD", "SIM",
        "LCD", "OLED", "DISP", "TP", "TEST", "SW", "KEY", "BTN", "RN", "RP", "RA",
        "R", "C", "L", "FB", "D", "TVS", "ESD", "LED", "Q", "T", "TR", "K", "RLY",
        "Y", "X", "ANT", "SMA", "M", "MH", "FID", "BZ", "SPK", "MIC", "F", "BT", "BAT",
    )
    _NON_ACTIVE_IC_KEYWORDS = (
        "HEADER", "HDR-", "HDR_", "CONN", "CONNECTOR", "FPC", "SOCKET", "SLOT", "JACK",
        "PLUG", "TERMINAL", "RJ45", "MICROSD", "SD_CARD", "TF-", "SIM_", "RES_ARRAY",
        "排阻", "4P2R", "8P4R", "YC16", "4D02", "4D03", "EXB", "TRANSFORMER", "MAGNETIC",
        "HX11", "HR91", "HANRUN", "PC817", "EL817", "EL357", "TLP", "RCLAMP", "USBLC",
        "SRV05", "TPD2E", "TPD4E", "PESD", "PRTR", "AZ10", "AZC", "CM12", "DFN2510P10",
        "ESD", "TVS", "SP05", "SD05", "LESD", "RELAY", "SHIELD", "激光", "LASER", "BUTTERFLY", "PHOTODIODE",
    )
    _KNOWN_ACTIVE_IC_KEYWORDS = (
        "STM32", "GD32", "ESP32", "ESP8266", "RP2040", "RP2350", "NRF5", "RK35", "RK33",
        "RK80", "AXP", "CH34", "CP210", "FT232", "W25Q", "ATMEGA", "ATTINY", "PIC1",
        "PIC3", "R7FA", "ALLWINNER", "H616", "H618", "LPDDR", "DDR3", "DDR4", "EMMC",
        "AD98", "ADS1", "MCP4", "INA2", "TMS320", "XC7", "EP4C", "RTL8",
    )

    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        des = (comp.designator or cid).strip()
        u_des = des.upper()
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        u_fp = str(comp.attrs.get("FootprintName") or "").upper()
        u_tags = " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or [])).upper()
        u_lpart = str(comp.attrs.get("LCSC Part Name") or "").upper()
        u_comb = f"{u_dev} {u_fp} {u_tags} {u_lpart}"
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})

        role = roles.get(cid, "other")

        # 1. LDO regulator sanity check
        if role == "ldo" or any(kw in u_dev for kw in LDO_KEYWORDS):
            non_gnd_nets = sorted({n for n in pmap.values() if n and not _is_gnd(n)})
            if len(non_gnd_nets) < 2:
                findings.append(
                    PreflightFinding(
                        code="LDO_RAIL_ANOMALY",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"稳压芯片 {des} ({dev_name}) 非地电源网络不足 2 个 ({non_gnd_nets})，疑似输入/输出短路或漏接",
                        designators=[des],
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
            else:
                for rail in non_gnd_nets:
                    if _is_power_rail(rail) and rail not in any_cap_pads_by_net and doc.pads:
                        findings.append(
                            PreflightFinding(
                                code="LDO_MISSING_CAP",
                                severity="WARNING",
                                confidence="CONFIRMED",
                                category="power_decoupling",
                                message=f"稳压芯片 {des} ({dev_name}) 的电源轨 '{rail}' 未检测到滤波/退耦电容，易导致 LDO 自激振荡",
                                designators=[des],
                                net_name=rail,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            )
                        )

        # 1b. RT-001b: Multi-pin active IC (>= 8 pads/pins) completely missing positive supply rail OR ground rail
        if role in ("ic", "dcdc"):
            comp_pads_list = pads_by_cid.get(cid, [])
            total_pin_or_pad_cnt = max(len(comp_pads_list), len(pmap), len(pmeta))
            is_known_ic = any(kw in u_comb for kw in _KNOWN_ACTIVE_IC_KEYWORDS)
            is_non_ic_part = (not is_known_ic) and (
                u_des.startswith(_NON_ACTIVE_IC_DES_PREFIXES)
                or any(kw in u_comb for kw in _NON_ACTIVE_IC_KEYWORDS)
            )
            if total_pin_or_pad_cnt >= 8 and not is_non_ic_part:
                connected_nets = {
                    p.net_name.strip() for p in comp_pads_list if p.net_name and p.net_name.strip()
                } | {
                    n.strip() for n in pmap.values() if n and n.strip()
                } | {
                    str(info.get("net") or "").strip()
                    for info in pmeta.values()
                    if str(info.get("net") or "").strip()
                }
                distinct_pin_nums = (
                    {str(p.num).strip() for p in comp_pads_list if str(p.num).strip()}
                    | {str(k).strip() for k in pmap.keys() if str(k).strip()}
                    | {str(k).strip() for k in pmeta.keys() if str(k).strip()}
                )
                wired_pin_nums = (
                    {
                        str(p.num).strip()
                        for p in comp_pads_list
                        if str(p.num).strip() and p.net_name and p.net_name.strip()
                    }
                    | {str(k).strip() for k, v in pmap.items() if str(k).strip() and v and v.strip()}
                )
                if distinct_pin_nums:
                    all_pins_wired = len(wired_pin_nums) >= len(distinct_pin_nums)
                else:
                    connected_pad_cnt = sum(1 for p in comp_pads_list if p.net_name and p.net_name.strip())
                    all_pins_wired = connected_pad_cnt >= total_pin_or_pad_cnt
                pmeta_pwr_pnums = [
                    pnum_k
                    for pnum_k, info in pmeta.items()
                    for pn in (str(info.get("name") or "").strip().upper(),)
                    if pn
                    and (not (pn in ("VCC-", "VDD-", "VEE", "VSS", "AVSS", "DVSS", "PGND", "AGND", "GND", "V-")))
                    and (
                        pn.startswith(("VDD", "VCC", "AVDD", "DVDD", "PVDD", "VBAT", "VIN", "3V3", "3.3V", "5V", "VBUS"))
                        or str(info.get("type") or "").strip().upper() == "POWER"
                    )
                ]
                has_pmeta_pwr = bool(pmeta_pwr_pnums)
                has_pmeta_gnd = any(
                    pn in ("VSS", "AVSS", "DVSS", "PGND", "AGND", "DGND", "GND") or pn.endswith("_GND")
                    for info in pmeta.values()
                    for pn in (str(info.get("name") or "").strip().upper(),)
                    if pn
                )
                ic_neg_supply_nets = {
                    n
                    for n in connected_nets
                    if re.match(r"^(?:-\d+(?:\.\d+)?V[A-Z0-9_]*|(?:A|D)?VEE|VNEG|VSS_NEG)$", n.strip(), re.IGNORECASE)
                }
                ic_gnd_nets = {n for n in connected_nets if is_ground_net_name(n) or _is_gnd(n)} | ic_neg_supply_nets
                # If SYMBOL metadata explicitly identifies the IC's positive supply pin(s), check whether any of those
                # supply pins is wired to a non-GND net connected to external power/filter/decoupling circuitry!
                pmeta_pwr_externally_wired: set[str] = set()
                for pnum_k in pmeta_pwr_pnums:
                    pnet_k = (pmap.get(pnum_k) or str(pmeta.get(pnum_k, {}).get("net") or "")).strip()
                    if pnet_k and pnet_k not in ic_gnd_nets:
                        ext_peers = net_to_comps.get(pnet_k, set()) - {cid}
                        if ext_peers or _is_power_net(pnet_k) or _is_power_rail(pnet_k) or re.match(r"^\+\d+(?:\.\d+)?V[A-Z0-9_]*$", pnet_k, re.IGNORECASE):
                            pmeta_pwr_externally_wired.add(pnet_k)
                has_local_auto_bias_net = (
                    all_pins_wired
                    and not has_pmeta_pwr
                    and any(n.startswith(("$", "NET", "N$")) for n in connected_nets if n not in ic_gnd_nets)
                )
                ic_pwr_nets = (
                    {
                        n
                        for n in connected_nets
                        if n not in ic_gnd_nets
                        and (
                            _is_power_net(n)
                            or _is_power_rail(n)
                            or bool(re.match(r"^\+\d+(?:\.\d+)?V[A-Z0-9_]*$", n.strip(), re.IGNORECASE))
                            or n.upper() in filtered_power_unets
                            or (has_local_auto_bias_net and n.startswith(("$", "NET", "N$")))
                        )
                    }
                    | pmeta_pwr_externally_wired
                )
                ic_sig_nets = connected_nets - ic_gnd_nets - ic_pwr_nets

                # Trigger on active ICs with routed signal nets when the board (or IC symbol) has power/ground rails
                if len(ic_sig_nets) >= 4 or (len(ic_sig_nets) >= 1 and (has_pmeta_pwr or has_pmeta_gnd or is_known_ic)):
                    missing_pwr = (len(ic_pwr_nets) == 0) and (board_has_power or has_pmeta_pwr)
                    missing_gnd = (len(ic_gnd_nets) == 0) and (board_has_gnd or has_pmeta_gnd)
                    if missing_pwr or missing_gnd:
                        miss_parts: list[str] = []
                        if missing_pwr:
                            miss_parts.append("正电源轨 (VDD/VCC/3V3/5V)")
                        if missing_gnd:
                            miss_parts.append("参考地轨 (GND/VSS)")
                        findings.append(
                            PreflightFinding(
                                code="IC_MISSING_POWER_OR_GROUND_RAIL",
                                severity="CRITICAL",
                                confidence="CONFIRMED",
                                category="power_decoupling",
                                message=(
                                    f"多引脚芯片 {des} ({dev_name}, 共 {total_pin_or_pad_cnt} 脚, 已连 {len(ic_sig_nets)} 条信号网) "
                                    f"完全缺失 {' 与 '.join(miss_parts)} 连接（疑似多部件原理图漏摆电源子符号或电源网络漏接，上电无法工作）！"
                                ),
                                designators=[des],
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                metrics={
                                    "total_pins_or_pads": total_pin_or_pad_cnt,
                                    "power_rail_count": len(ic_pwr_nets),
                                    "ground_rail_count": len(ic_gnd_nets),
                                    "signal_net_count": len(ic_sig_nets),
                                    "missing_power": missing_pwr,
                                    "missing_ground": missing_gnd,
                                },
                            )
                        )

        # 2. Active multi-pin IC decoupling proximity (>= 5 pins, classified as true IC/DCDC — never U5 connector/switch!)
        if len(pmap) < 5 or role not in ("ic", "dcdc"):
            continue

        checked_rails_for_ic: set[str] = set()
        for pnum, net_val in sorted(pmap.items()):
            info = pmeta.get(pnum, {})
            pname = info.get("name", "").upper()
            ptype = info.get("type", "").upper()

            # Check if a dedicated positive supply pin (VDD/VCC/VIN, excluding single-supply VCC-/VEE/VSS!) is floating or shorted to GND
            is_neg_rail_pin = pname in ("VCC-", "VDD-", "VEE", "VSS", "AVSS", "DVSS", "PGND", "AGND", "GND", "V-")
            is_supply_pin_name = (not is_neg_rail_pin) and pname.startswith(
                ("VDD", "VCC", "AVDD", "DVDD", "PVDD", "VBAT", "3V3", "3.3V", "V3", "5V", "VBUS")
            )
            if is_supply_pin_name and not net_val:
                findings.append(
                    PreflightFinding(
                        code="IC_POWER_PIN_FLOATING",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"芯片 {des} ({dev_name}) 电源引脚 #{pnum}({pname}) 未接任何网络（悬空）！",
                        designators=[des],
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
                continue
            if is_supply_pin_name and _is_gnd(net_val):
                findings.append(
                    PreflightFinding(
                        code="IC_POWER_PIN_TIED_TO_GND",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"芯片 {des} ({dev_name}) 正电源引脚 #{pnum}({pname}) 被直连到了 '{net_val}'（上电短路/无法供电）！",
                        designators=[des],
                        net_name=net_val,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
                continue

            if is_neg_rail_pin:
                continue
            # If embedded SYMBOL pin metadata exists, only audit decoupling on true supply pins (not op-amp inputs biased at 2.5V!)
            if pname:
                if not (is_supply_pin_name or ptype == "POWER"):
                    continue
            elif not _is_power_rail(net_val):
                continue
            if not net_val or net_val in checked_rails_for_ic or not doc.pads:
                continue
            checked_rails_for_ic.add(net_val)

            pad_obj = comp_pad_objs.get((cid, pnum))
            px, py = (pad_obj.center_x, pad_obj.center_y) if pad_obj else (comp.x, comp.y)
            cand_caps = cap_pads_by_net.get(net_val, [])
            if not cand_caps:
                # If pF-only caps exist on this rail, rlc_audit emits DECOUPLING_CAP_VALUE_TOO_SMALL instead of duplicating
                if net_val in any_cap_pads_by_net:
                    continue
                findings.append(
                    PreflightFinding(
                        code="MISSING_DECOUPLING_CAP",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=(
                            f"芯片 {des} ({dev_name}) 供电脚 #{pnum}({pname or net_val}) 所在电源轨 '{net_val}' "
                            f"全板未找到任何退耦电容 (C*)"
                        ),
                        designators=[des],
                        net_name=net_val,
                        location_mil=(round(px, 1), round(py, 1)),
                    )
                )
            else:
                nearest_cap, cx, cy = min(cand_caps, key=lambda item: math.hypot(item[1] - px, item[2] - py))
                dist_mil = math.hypot(cx - px, cy - py)
                if dist_mil > 240.0:
                    findings.append(
                        PreflightFinding(
                            code="DECOUPLING_CAP_TOO_FAR",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="power_decoupling",
                            message=(
                                f"芯片 {des} ({dev_name}) 供电脚 #{pnum}({pname or net_val}) 距最近的同网退耦电容 {nearest_cap} "
                                f"达 {dist_mil:.0f} mil ({dist_mil * MIL_TO_MM:.1f} mm > 240 mil 建议上限)，高频退耦效果显著下降"
                            ),
                            designators=[des, nearest_cap],
                            net_name=net_val,
                            location_mil=(round(px, 1), round(py, 1)),
                            metrics={"distance_mil": round(dist_mil, 1), "nearest_cap": nearest_cap},
                        )
                    )
    return findings


def _check_crystal_layout(doc: PcbDocument) -> list[PreflightFinding]:
    """Audit crystal/oscillator components (X*/Y*) for long traces or noisy signal crossings."""
    findings: list[PreflightFinding] = []
    comp_pins, net_to_comps = _build_comp_net_maps(doc)

    for cid, comp in doc.components.items():
        if classify_component_role(doc, cid, comp_pins) != "crystal":
            continue
        des = (comp.designator or cid).strip()
        dev_name = _extract_device_name(comp)

        xtal_nets = sorted({n for n in comp_pins.get(cid, {}).values() if n and not _is_gnd(n) and not _is_power_rail(n)})
        for xnet in xtal_nets:
            xlines = doc.net_lines(xnet)
            xarcs = doc.net_arcs(xnet)
            xlen = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in xlines) + sum(
                a.length_mil for a in xarcs
            )
            if xlen > 500.0:
                findings.append(
                    PreflightFinding(
                        code="CRYSTAL_TRACE_TOO_LONG",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="clock_crystal",
                        message=(
                            f"晶振 {des} ({dev_name}) 时钟线 '{xnet}' 总长达 {xlen:.0f} mil ({xlen * MIL_TO_MM:.1f} mm > 500 mil)，"
                            f"易受寄生电容影响导致频偏或起振困难"
                        ),
                        designators=[des],
                        net_name=xnet,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"length_mil": round(xlen, 1)},
                    )
                )

        # Check foreign non-GND traces passing right under the crystal body (radius 60 mil)
        xtal_zone = Point(comp.x, comp.y).buffer(60.0)
        allowed_nets = set(xtal_nets) | {"GND", ""}
        intruders: set[str] = set()
        for ln in doc.lines.values():
            if ln.layer_id == comp.layer_id and ln.net_name not in allowed_nets and not _is_gnd(ln.net_name):
                if LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).intersects(xtal_zone):
                    intruders.add(ln.net_name)
        if intruders:
            findings.append(
                PreflightFinding(
                    code="CRYSTAL_UNDERNEATH_ROUTING",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="clock_crystal",
                    message=f"晶振 {des} ({dev_name}) 本体下方同层穿过了异网信号线 {sorted(intruders)}，易引入时钟抖动与杂散耦合",
                    designators=[des],
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"intruder_nets": sorted(intruders)},
                )
            )
    return findings


def _check_boot_and_interfaces(doc: PcbDocument) -> list[PreflightFinding]:
    """Check MCU/ESP32 EN/NRST boot pins, USB D+/D- pin polarity, and UART TX/RX wiring."""
    findings: list[PreflightFinding] = []
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    if not doc.component_pin_meta:
        return findings

    usb_dp_endpoints: list[tuple[str, str, str]] = []  # (des, pin_name, net)
    usb_dm_endpoints: list[tuple[str, str, str]] = []
    uart_tx_by_net: dict[str, list[tuple[str, str]]] = {}
    typec_cc_nets_by_comp: dict[str, dict[str, str]] = {}  # des -> {CC1: net, CC2: net}

    for cid, comp in doc.components.items():
        des = (comp.designator or cid).strip()
        u_des = des.upper()
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        pmeta = doc.component_pin_meta.get(cid, {})
        if not pmeta:
            continue

        role_b = classify_component_role(doc, cid, comp_pins)
        is_active_ic = len(pmeta) >= 6 and role_b in ("ic", "dcdc", "ldo")
        is_usb_conn = "TYPE-C" in u_dev or "USB" in u_des or "USB" in u_dev

        for pnum, info in pmeta.items():
            pname = info.get("name", "").strip().upper()
            net_val = info.get("net", "").strip()
            if not pname:
                continue

            # 1. ESP32 / MCU Enable or Reset pin check
            if is_active_ic and pname in ("EN", "CHIP_PU", "NRST", "RESETN", "RSTN"):
                if not net_val:
                    findings.append(
                        PreflightFinding(
                            code="ENABLE_OR_RESET_FLOATING",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"主控芯片 {des} ({dev_name}) 使能/复位引脚 #{pnum}({pname}) 完全悬空，上电可能无法启动！",
                            designators=[des],
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                elif _is_gnd(net_val):
                    findings.append(
                        PreflightFinding(
                            code="ENABLE_OR_RESET_TIED_LOW",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"主控芯片 {des} ({dev_name}) 低有效复位/高有效使能脚 #{pnum}({pname}) 直连到了 '{net_val}'，芯片将永久处于复位死锁状态！",
                            designators=[des],
                            net_name=net_val,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                else:
                    connected_des = [
                        doc.components[oc].designator.upper()
                        for oc in net_to_comps.get(net_val, set())
                        if oc in doc.components
                    ]
                    has_pullup_r = any(d.startswith("R") for d in connected_des)
                    if not has_pullup_r and "ESP32" in u_dev:
                        findings.append(
                            PreflightFinding(
                                code="ESP32_EN_MISSING_RC_PULLUP",
                                severity="WARNING",
                                confidence="NEEDS_MANUAL_CHECK",
                                category="boot_interface",
                                message=(
                                    f"ESP32 模组 {des} 的使能脚 #{pnum}({pname}, 网络 '{net_val}') 未检测到上拉电阻 R*，"
                                    f"请人工核对原理图是否具备 10kΩ 上拉与 0.1~1uF 延时电容（否则无法自动上电复位）"
                                ),
                                designators=[des],
                                net_name=net_val,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            )
                        )

            # 2. Collect USB D+ / D- endpoints for polarity cross-check
            if (is_usb_conn or is_active_ic) and net_val:
                if pname in ("DP1", "DP2", "D+", "UD+", "USB_D+", "USBD+", "IO20", "GPIO20"):
                    usb_dp_endpoints.append((des, pname, net_val))
                elif pname in ("DN1", "DN2", "D-", "UD-", "USB_D-", "USBD-", "IO19", "GPIO19"):
                    usb_dm_endpoints.append((des, pname, net_val))

            # 2b. USB Type-C CC1 / CC2 5.1k pull-down check (floating CC1/CC2 -> 0V on C-to-C cable!)
            if is_usb_conn and pname in ("CC1", "CC2", "CC"):
                if not net_val:
                    findings.append(
                        PreflightFinding(
                            code="TYPEC_CC_FLOATING",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=(
                                f"Type-C 接口 {des} 的配置脚 #{pnum}({pname}) 悬空未接 5.1kΩ 下拉电阻！"
                                f"使用双头 Type-C (C-to-C) 数据线接电脑或 PD 充电器时将无法握手供电 (0V 不开机，仅 A-to-C 线有电)"
                            ),
                            designators=[des],
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                elif _is_gnd(net_val):
                    findings.append(
                        PreflightFinding(
                            code="TYPEC_CC_SHORTED_TO_GND",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"Type-C 接口 {des} 的 #{pnum}({pname}) 未经 5.1kΩ 电阻直接短接到了 GND，违反 Type-C 规范",
                            designators=[des],
                            net_name=net_val,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                else:
                    typec_cc_nets_by_comp.setdefault(des, {})[pname] = net_val

            # 3. Collect UART TX output pins on active ICs
            if is_active_ic and net_val and pname in ("TXD", "TX", "TXD0", "U0TXD", "USART1_TX"):
                uart_tx_by_net.setdefault(net_val, []).append((des, pname))

    # Check Type-C CC1 & CC2 shorted together onto a single shared pull-down resistor
    for tc_des, cc_map in typec_cc_nets_by_comp.items():
        if "CC1" in cc_map and "CC2" in cc_map and cc_map["CC1"] == cc_map["CC2"]:
            findings.append(
                PreflightFinding(
                    code="TYPEC_CC1_CC2_SHARED_RESISTOR",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="boot_interface",
                    message=(
                        f"Type-C 接口 {tc_des} 的 CC1 与 CC2 被并接在同一网络 '{cc_map['CC1']}' 共用单颗下拉电阻！"
                        f"普通 C-to-C 线可用，但遇到带 E-Marker 芯片的 5A/100W 快充线会因内部 Ra(1kΩ) 分压导致 PD 充电器拒绝供电 (0V)，规范要求 CC1/CC2 各自独立接 5.1kΩ 到 GND"
                    ),
                    designators=[tc_des],
                    net_name=cc_map["CC1"],
                )
            )

    # Cross-check USB D+ nets vs D- nets (must NEVER intersect!)
    dp_nets = {n: (des, pn) for des, pn, n in usb_dp_endpoints}
    for dm_des, dm_pn, dm_net in usb_dm_endpoints:
        if dm_net in dp_nets:
            dp_des, dp_pn = dp_nets[dm_net]
            if dp_des != dm_des:
                findings.append(
                    PreflightFinding(
                        code="USB_DP_DM_POLARITY_SWAP",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"致命接线错误：USB 正负差分极性接反！{dp_des} 的正极脚 ({dp_pn}) 与 "
                            f"{dm_des} 的负极脚 ({dm_pn}) 连在了同一网络 '{dm_net}' 上，USB 枚举必败！"
                        ),
                        designators=[dp_des, dm_des],
                        net_name=dm_net,
                    )
                )

    # Cross-check UART TX-to-TX direct collision between two active ICs
    for unet, tx_owners in uart_tx_by_net.items():
        distinct_ics = {des for des, _ in tx_owners}
        if len(distinct_ics) >= 2:
            desc = ", ".join(f"{d}.{p}" for d, p in tx_owners)
            findings.append(
                PreflightFinding(
                    code="UART_TX_TO_TX_COLLISION",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="boot_interface",
                    message=(
                        f"串口收发直连冲突：两颗芯片的发送脚 ({desc}) 同时接在同一网络 '{unet}' 上（TX 撞 TX，未交叉接 RX），串口无法通信！"
                    ),
                    designators=sorted(distinct_ics),
                    net_name=unet,
                )
            )
    return findings


_DIFF_PREFIX_RE = re.compile(
    r"^(USB|MIPI|HDMI|LVDS|PCIE|ETH|MDI|CAN|RS485|DIFF|DSI|CSI|SGMII|SATA|DP\d|TX\d?|RX\d?|CLK)",
    re.IGNORECASE,
)
_DIFF_SUFFIX_PAIRS: tuple[tuple[str, str], ...] = (
    ("_D_P", "_D_N"),
    ("_DP", "_DM"),
    ("_D+", "_D-"),
    ("_P", "_N"),
    ("_H", "_L"),
    ("_A", "_B"),
    ("DP", "DM"),
    ("H", "L"),
    ("+", "-"),
)


def discover_differential_pairs(
    doc: PcbDocument,
    *,
    include_unrouted_pads: bool = False,
) -> list[tuple[str, str, float]]:
    """Auto-discover high-speed differential pairs `(pos_net, neg_net, target_zdiff_ohm)` on `doc`.

    When `include_unrouted_pads=False` (default, used during post-routing audits), only scans routed `LINE`/`ARC` nets.
    When `include_unrouted_pads=True` (used by `BoardConstraintSet` before routing), also scans all multi-pad nets in `doc.pads`.
    """
    routed_nets: dict[str, str] = {}
    for ln in doc.lines.values():
        if ln.net_name and ln.layer_id != 11:
            routed_nets.setdefault(ln.net_name.strip().upper(), ln.net_name.strip())
    for ac in doc.arcs.values():
        if ac.net_name and ac.layer_id != 11:
            routed_nets.setdefault(ac.net_name.strip().upper(), ac.net_name.strip())
    if include_unrouted_pads:
        pad_counts: dict[str, int] = {}
        pad_disp: dict[str, str] = {}
        for pad in doc.pads.values():
            if pad.net_name:
                uk = pad.net_name.strip().upper()
                pad_counts[uk] = pad_counts.get(uk, 0) + 1
                pad_disp.setdefault(uk, pad.net_name.strip())
        for uk, cnt in pad_counts.items():
            if cnt >= 2:
                routed_nets.setdefault(uk, pad_disp[uk])

    pairs: list[tuple[str, str, float]] = []
    used: set[str] = set()
    for u_name in sorted(routed_nets.keys()):
        if u_name in used:
            continue
        if is_ground_net_name(u_name) or any(k in u_name for k in ("VCC", "VDD", "VBAT", "VBUS", "3V3", "5V", "12V", "LED", "SW")):
            continue
        for sp, sn in _DIFF_SUFFIX_PAIRS:
            if not u_name.endswith(sp) or len(u_name) <= len(sp):
                continue
            prefix = u_name[: -len(sp)]
            if sp in ("_H", "H"):
                if not re.match(r"^(CAN\d*|RS485\d*|LIN\d*)$", prefix):
                    continue
            elif sp == "_A":
                if not re.match(r"^(RS485\d*|MODBUS\d*)$", prefix):
                    continue
            elif sp in ("+", "-") and not _DIFF_PREFIX_RE.match(prefix):
                continue
            elif sp == "DP" and prefix and not _DIFF_PREFIX_RE.match(prefix):
                continue
            elif sp == "_P" and not _DIFF_PREFIX_RE.match(prefix):
                continue
            cand_n = prefix + sn
            if cand_n in routed_nets and cand_n != u_name and cand_n not in used:
                p_real, n_real = routed_nets[u_name], routed_nets[cand_n]
                if "USB" in prefix or u_name.startswith("USB"):
                    tz = 90.0
                elif "CAN" in prefix or "RS485" in prefix or "MODBUS" in prefix:
                    tz = 120.0
                else:
                    tz = 100.0
                pairs.append((p_real, n_real, tz))
                used.add(u_name)
                used.add(cand_n)
                break
    return pairs


def _check_differential_pairs(doc: PcbDocument) -> list[PreflightFinding]:
    """Audit every auto-discovered differential pair for uncoupled routing, split layers, length skew, and Zdiff."""
    from .diff_pair import analyze_diff_pair

    findings: list[PreflightFinding] = []
    pairs = discover_differential_pairs(doc)
    for pos_net, neg_net, target_zdiff in pairs:
        p_lines = [l for l in doc.lines.values() if l.net_name == pos_net]
        n_lines = [l for l in doc.lines.values() if l.net_name == neg_net]
        p_arcs = [a for a in doc.arcs.values() if a.net_name == pos_net]
        n_arcs = [a for a in doc.arcs.values() if a.net_name == neg_net]
        if (len(p_lines) + len(p_arcs)) == 0 or (len(n_lines) + len(n_arcs)) == 0:
            continue

        # 1. Layer-coupling & pointwise P-to-N edge spacing audit
        p_len_by_layer: dict[int, float] = {}
        n_len_by_layer: dict[int, float] = {}
        for l in p_lines:
            p_len_by_layer[l.layer_id] = p_len_by_layer.get(l.layer_id, 0.0) + math.hypot(l.end_x - l.start_x, l.end_y - l.start_y)
        for a in p_arcs:
            p_len_by_layer[a.layer_id] = p_len_by_layer.get(a.layer_id, 0.0) + a.length_mil
        for l in n_lines:
            n_len_by_layer[l.layer_id] = n_len_by_layer.get(l.layer_id, 0.0) + math.hypot(l.end_x - l.start_x, l.end_y - l.start_y)
        for a in n_arcs:
            n_len_by_layer[a.layer_id] = n_len_by_layer.get(a.layer_id, 0.0) + a.length_mil

        tot_p = sum(p_len_by_layer.values())
        tot_n = sum(n_len_by_layer.values())
        if max(tot_p, tot_n) < 40.0:
            continue

        split_layer_len = sum(
            abs(p_len_by_layer.get(lid, 0.0) - n_len_by_layer.get(lid, 0.0))
            for lid in (set(p_len_by_layer) | set(n_len_by_layer))
        )
        split_layer_pct = 100.0 * split_layer_len / max(tot_p + tot_n, 1.0)

        avg_w = sum(l.width for l in (p_lines + n_lines)) / max(len(p_lines) + len(n_lines), 1)
        sep_limit = max(28.0, 3.5 * avg_w)
        n_geoms_by_layer: dict[int, list[LineString]] = {}
        for nl in n_lines:
            n_geoms_by_layer.setdefault(nl.layer_id, []).append(LineString([(nl.start_x, nl.start_y), (nl.end_x, nl.end_y)]))

        sample_edges: list[float] = []
        uncoupled_len = 0.0
        worst_pt: tuple[float, float] | None = None
        worst_edge = -1.0
        for pl in p_lines:
            seg_len = math.hypot(pl.end_x - pl.start_x, pl.end_y - pl.start_y)
            if seg_len < 1.0:
                continue
            same_n = n_geoms_by_layer.get(pl.layer_id) or []
            p_ls = LineString([(pl.start_x, pl.start_y), (pl.end_x, pl.end_y)])
            n_s = max(1, int(math.ceil(seg_len / 50.0)))
            step_len = seg_len / n_s
            for k in range(n_s):
                pt = p_ls.interpolate((k + 0.5) / n_s, normalized=True)
                if not same_n:
                    d_edge = 999.0
                else:
                    d_ctr = min(pt.distance(ng) for ng in same_n)
                    d_edge = max(0.0, d_ctr - avg_w)
                if d_edge < 900.0:
                    sample_edges.append(d_edge)
                if d_edge > sep_limit:
                    uncoupled_len += step_len
                    if d_edge > worst_edge:
                        worst_edge = d_edge
                        worst_pt = (round(pt.x, 1), round(pt.y, 1))

        uncoupled_pct = 100.0 * uncoupled_len / max(tot_p, 1.0)
        avg_edge = round(sum(sample_edges) / len(sample_edges), 1) if sample_edges else 999.0
        max_edge = round(max(sample_edges), 1) if sample_edges else 999.0

        if uncoupled_pct >= 35.0 or (set(p_len_by_layer) != set(n_len_by_layer) and split_layer_pct >= 20.0):
            sev = "CRITICAL" if (uncoupled_pct >= 60.0 or split_layer_pct >= 30.0) else "WARNING"
            findings.append(
                PreflightFinding(
                    code="DIFF_PAIR_UNCOUPLED",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="high_speed_diff",
                    message=(
                        f"差分对 {pos_net}/{neg_net} 严重解耦分家或跨异层走线："
                        f"同层沿程平均边间距 {avg_edge} mil（最大 {max_edge} mil，超 {sep_limit:.1f} mil 解耦比例 {uncoupled_pct:.0f}%），"
                        f"层分布 P={sorted(p_len_by_layer)} vs N={sorted(n_len_by_layer)}（应同层紧耦合并行布线！）"
                    ),
                    net_name=f"{pos_net}/{neg_net}",
                    location_mil=worst_pt,
                    metrics={
                        "pos_net": pos_net,
                        "neg_net": neg_net,
                        "avg_edge_spacing_mil": avg_edge,
                        "max_edge_spacing_mil": max_edge,
                        "uncoupled_pct": round(uncoupled_pct, 1),
                        "pos_layers": sorted(p_len_by_layer),
                        "neg_layers": sorted(n_len_by_layer),
                    },
                )
            )

        # 2. Intra-pair length skew audit (recommends 45° serpentine length matching!)
        skew_mil = round(abs(tot_p - tot_n), 1)
        if skew_mil > 50.0:
            shorter = pos_net if tot_p < tot_n else neg_net
            sev = "CRITICAL" if skew_mil > 150.0 else "WARNING"
            findings.append(
                PreflightFinding(
                    code="DIFF_PAIR_LENGTH_SKEW",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="high_speed_diff",
                    message=(
                        f"差分对 {pos_net}/{neg_net} 长度严重失配 {skew_mil:.1f} mil ({skew_mil*0.0254:.2f} mm > 50 mil 红线)："
                        f"{pos_net}={tot_p:.1f} mil, {neg_net}={tot_n:.1f} mil，需对较短线 {shorter} 补 45° 蛇形绕等长！"
                    ),
                    net_name=f"{pos_net}/{neg_net}",
                    location_mil=worst_pt,
                    metrics={
                        "pos_net": pos_net,
                        "neg_net": neg_net,
                        "pos_length_mil": round(tot_p, 1),
                        "neg_length_mil": round(tot_n, 1),
                        "skew_mil": skew_mil,
                        "shorter_net": shorter,
                    },
                )
            )

        # 3. Coupled differential impedance audit via Kirschning-Jansen solver
        try:
            dr = analyze_diff_pair(doc, pos_net, neg_net, target_zdiff_ohm=target_zdiff, freq_ghz=0.48)
            if dr.z_diff_error_pct > 15.0 and (dr.stackup_source == "epcb2_layer_phys" or dr.z_diff_error_pct > 25.0):
                sev = "CRITICAL" if dr.z_diff_error_pct > 25.0 else "WARNING"
                findings.append(
                    PreflightFinding(
                        code="DIFF_PAIR_IMPEDANCE_MISMATCH",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="high_speed_diff",
                        message=(
                            f"差分对 {pos_net}/{neg_net} 实测差分阻抗 Zdiff={dr.z_diff_ohm:.1f}Ω "
                            f"(目标 {target_zdiff:.0f}Ω，偏差 {dr.z_diff_error_pct:.1f}% > 15%，"
                            f"推荐紧耦合线宽 {dr.recommended_width_mil:.2f} mil / 间距 {dr.recommended_spacing_mil:.2f} mil)"
                        ),
                        net_name=f"{pos_net}/{neg_net}",
                        location_mil=worst_pt,
                        metrics={
                            "pos_net": pos_net,
                            "neg_net": neg_net,
                            "z_diff_ohm": dr.z_diff_ohm,
                            "target_zdiff_ohm": target_zdiff,
                            "error_pct": dr.z_diff_error_pct,
                            "recommended_width_mil": dr.recommended_width_mil,
                            "recommended_spacing_mil": dr.recommended_spacing_mil,
                        },
                    )
                )
        except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
            logging.getLogger(__name__).warning("Differential-pair preflight audit failed on %s/%s: %s", pos_net, neg_net, exc)

    return findings


def designator_text_polygon(attr_data: dict[str, Any], *, tight: bool = False) -> Polygon | None:
    """Compute approximate world-space bounding polygon (mil) of an EasyEDA Pro silkscreen Designator ATTR.

    When `tight=False` (default), returns the conservative visual-crowding / placement clearance envelope.
    When `tight=True`, uses EasyEDA Pro's calibrated default vector-font ink extent for bare-pad overlap checks.
    """
    if not isinstance(attr_data, dict):
        return None
    val = str(attr_data.get("value") or "").strip()
    if not val:
        return None
    xv, yv = attr_data.get("x"), attr_data.get("y")
    if xv is None or yv is None:
        return None
    try:
        x = float(xv)
        y = float(yv)
        fs = max(20.0, float(attr_data.get("fontSize") or 45.0))
        stroke_w = max(4.0, float(attr_data.get("strokeWidth") or 6.0))
        ang = float(attr_data.get("angle") or 0.0)
    except (TypeError, ValueError):
        return None

    m_wm, m_wide, m_narrow, m_norm = (0.66, 0.61, 0.42, 0.57) if tight else (0.88, 0.82, 0.68, 0.78)
    glyph_sum = 0.0
    for ch in val.upper():
        if ch in ("W", "M"):
            glyph_sum += fs * m_wm
        elif ch in ("S", "R", "U", "C", "D", "G", "O", "Q", "0", "3", "8"):
            glyph_sum += fs * m_wide
        elif ch in ("I", "1", ".", "-", ":", "'"):
            glyph_sum += fs * m_narrow
        else:
            glyph_sum += fs * m_norm
    if tight:
        w = max(fs * 0.56 + stroke_w * 0.5, glyph_sum + stroke_w * 0.5)
        h = fs * 0.96 + stroke_w * 0.4
    else:
        w = max(fs * 0.78 + stroke_w, glyph_sum + stroke_w)
        h = fs * 1.05 + stroke_w * 0.5
    origin = str(attr_data.get("origin") or "LEFT_BOTTOM").upper()
    if "CENTER" in origin and "LEFT" not in origin and "RIGHT" not in origin:
        lx0, lx1 = -0.5 * w, 0.5 * w
    elif "RIGHT" in origin:
        lx0, lx1 = -w, 0.0
    else:
        lx0, lx1 = 0.0, w
    if "TOP" in origin:
        ly0, ly1 = -h, 0.0
    elif "MIDDLE" in origin or origin == "CENTER":
        ly0, ly1 = -0.5 * h, 0.5 * h
    else:
        ly0, ly1 = 0.0, h

    rad = math.radians(ang)
    ca, sa = math.cos(rad), math.sin(rad)
    corners = []
    for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1)):
        wx = x + lx * ca - ly * sa
        wy = y + lx * sa + ly * ca
        corners.append((wx, wy))
    poly = Polygon(corners)
    return poly if (not poly.is_empty and poly.is_valid) else None


def _check_silkscreen_and_pour_layout(
    doc: PcbDocument,
    out_of_outline_cids: set[str] | None = None,
) -> list[PreflightFinding]:
    """Deterministic visual/DFM layout referee rules (#77-#79):
    77. SILKSCREEN_OUT_OF_BOARD: visible Designator silkscreen extending outside board outline;
    78. SILKSCREEN_OVERLAP_PAD: visible Designator silkscreen overlapping exposed copper pads;
    79. POUR_COVERAGE_ANOMALY: full-board copper pour missing large pourable regions outside PROHIBIT zones.
    """
    from shapely.ops import unary_union
    from .fixer import _board_bounds_polygon
    from ..eprj3.geometry import pad_to_geometry, parse_complex_polygon

    findings: list[PreflightFinding] = []
    skip_cids = out_of_outline_cids or set()
    board_poly = _board_bounds_polygon(doc)
    board_ok_zone = board_poly.buffer(5.0) if (board_poly is not None and not board_poly.is_empty) else None

    top_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)]
    bot_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    top_pad_tree = STRtree(top_pads) if top_pads else None
    bot_pad_tree = STRtree(bot_pads) if bot_pads else None

    for rec in doc.compacted_records.values():
        if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
            continue
        ad = rec.data
        if str(ad.get("key") or "") != "Designator":
            continue
        if ad.get("valueVisible") is False:
            continue
        pid = str(ad.get("parentId") or "")
        if pid in skip_cids:
            continue
        des = str(ad.get("value") or "").strip()
        tpoly = designator_text_polygon(ad, tight=True)
        if tpoly is None:
            continue
        tc = tpoly.centroid
        loc = (round(tc.x, 1), round(tc.y, 1))

        # Rule #77: SILKSCREEN_OUT_OF_BOARD (DFM warning — never a board bring-up electrical blocker)
        comp_obj = doc.components.get(pid)
        if board_ok_zone is not None and not board_ok_zone.contains(tpoly):
            outside_part = tpoly.difference(board_ok_zone)
            if outside_part.area >= 20.0:
                findings.append(
                    PreflightFinding(
                        code="SILKSCREEN_OUT_OF_BOARD",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="layout_silkscreen",
                        message=(
                            f"器件 {des} 可见位号丝印位于 ({loc[0]}, {loc[1]}) mil，已越出板框外 "
                            f"({outside_part.area:.0f} mil²)，制板切边会被截断丢失"
                        ),
                        designators=[des],
                        location_mil=loc,
                        metrics={"designator": des, "outside_area_mil2": round(outside_part.area, 1)},
                    )
                )
        elif board_ok_zone is None and comp_obj is not None:
            # Fallback when BoardOutline is absent: flag visible designator silkscreen floating far (>350 mil) from parent
            p_dist = math.hypot(tc.x - comp_obj.x, tc.y - comp_obj.y)
            if p_dist > 350.0:
                findings.append(
                    PreflightFinding(
                        code="SILKSCREEN_OUT_OF_BOARD",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="layout_silkscreen",
                        message=(
                            f"器件 {des} 可见位号丝印位于 ({loc[0]}, {loc[1]}) mil，"
                            f"距所属器件本体高达 {p_dist:.0f} mil ({p_dist * 0.0254:.1f} mm > 350 mil)，疑似悬飞出板区"
                        ),
                        designators=[des],
                        location_mil=loc,
                        metrics={"designator": des, "parent_distance_mil": round(p_dist, 1), "no_board_outline": True},
                    )
                )

        # Rule #78: SILKSCREEN_OVERLAP_PAD
        lid_attr = int(ad.get("layerId") or (4 if (comp_obj and comp_obj.layer_id == 2) else 3))
        if lid_attr == 3:
            pad_tree, pad_list = top_pad_tree, top_pads
        elif lid_attr == 4:
            pad_tree, pad_list = bot_pad_tree, bot_pads
        else:
            continue
        if pad_tree is not None:
            hit_idxs = pad_tree.query(tpoly, predicate="intersects").tolist()
            if hit_idxs:
                hit_u = unary_union([pad_list[idx_p] for idx_p in hit_idxs])
                ov_area = tpoly.intersection(hit_u).area
                if ov_area >= 15.0:
                    findings.append(
                        PreflightFinding(
                            code="SILKSCREEN_OVERLAP_PAD",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="layout_silkscreen",
                            message=(
                                f"器件 {des} 位号丝印 ({loc[0]}, {loc[1]}) mil 压盖裸铜焊盘 "
                                f"(重叠面积 {ov_area:.0f} mil²)，阻焊开窗会导致丝印残缺不可读"
                            ),
                            designators=[des],
                            location_mil=loc,
                            metrics={"designator": des, "overlap_area_mil2": round(ov_area, 1), "layer_id": lid_attr},
                        )
                    )

    # Rule #79: POUR_COVERAGE_ANOMALY
    if board_poly is not None and not board_poly.is_empty and board_poly.area > 200000.0 and doc.pours:
        inset_board = board_poly.buffer(-22.0)
        if not inset_board.is_empty and inset_board.area > 100000.0:
            from .pour_cleanup import is_layer_eligible_for_full_board_pour
            from .power_isolation_audit import find_isolation_boundaries

            iso_info = find_isolation_boundaries(doc)
            pours_by_layer: dict[int, list[Any]] = {}
            for pr in doc.pours.values():
                if pr.layer_id in (1, 2, 15, 16, 17):
                    pg = parse_complex_polygon(pr.path)
                    if pg is not None and not pg.is_empty:
                        pours_by_layer.setdefault(pr.layer_id, []).append(pg)

            for lid, pgeoms in sorted(pours_by_layer.items()):
                eligible, _skip_reason = is_layer_eligible_for_full_board_pour(
                    doc, lid, inset_board=inset_board, iso_info=iso_info
                )
                if not eligible:
                    continue
                declared_u = unary_union(pgeoms)
                if declared_u.area / max(inset_board.area, 1.0) < 0.35:
                    continue
                prohibits = []
                for rg in doc.regions.values():
                    if (rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT") and rg.layer_id in (lid, 0, 12):
                        kg = parse_complex_polygon(rg.path)
                        if kg is not None and not kg.is_empty:
                            prohibits.append(kg.buffer(20.0))
                pourable = inset_board.difference(unary_union(prohibits)) if prohibits else inset_board
                if pourable.is_empty or pourable.area < 50000.0:
                    continue
                uncovered = pourable.difference(declared_u.buffer(12.0))
                if uncovered.is_empty:
                    continue
                uncov_pct = 100.0 * uncovered.area / max(pourable.area, 1.0)
                pieces = list(uncovered.geoms) if hasattr(uncovered, "geoms") else [uncovered]
                biggest = max(pieces, key=lambda g: g.area)
                if biggest.area >= 60000.0 and uncov_pct >= 10.0:
                    bc = biggest.centroid
                    miss_mm2 = round(uncovered.area * (0.0254 ** 2), 1)
                    findings.append(
                        PreflightFinding(
                            code="POUR_COVERAGE_ANOMALY",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="layout_silkscreen",
                            message=(
                                f"L{lid} 全板铺铜边界在禁布区之外异常留白 {uncov_pct:.1f}% ({miss_mm2} mm²)，"
                                f"最大缺铜区中心 ({bc.x:.1f}, {bc.y:.1f}) mil，建议扩充铺铜至整板边缘仅挖空禁布窗"
                            ),
                            location_mil=(round(bc.x, 1), round(bc.y, 1)),
                            metrics={
                                "layer_id": lid,
                                "uncovered_pct": round(uncov_pct, 1),
                                "uncovered_mm2": miss_mm2,
                                "largest_void_mil2": round(biggest.area, 1),
                            },
                        )
                    )

    return findings


def _check_component_body_overlap(doc: PcbDocument) -> list[PreflightFinding]:
    """Rule #81 COMPONENT_BODY_OVERLAP: two parts on one side occupy the same space (native DRC only checks copper)."""
    from ..eprj3.geometry import component_shape_polygon

    bodies = [(c, g) for c in doc.components.values() if (g := component_shape_polygon(doc, c)) is not None and g.area > 0]
    findings: list[PreflightFinding] = []
    if len(bodies) >= 40:
        geoms = [g for _, g in bodies]
        qa, qb = STRtree(geoms).query(geoms, predicate="intersects")
        cand_pairs = [(int(qa[k]), int(qb[k])) for k in range(len(qa)) if int(qa[k]) < int(qb[k])]
    else:
        cand_pairs = [(i, j) for i in range(len(bodies)) for j in range(i + 1, len(bodies))]

    for i, j in cand_pairs:
        a, ga = bodies[i]
        b, gb = bodies[j]
        if a.layer_id != b.layer_id or (len(bodies) < 40 and not ga.intersects(gb)):
            continue
        inter = ga.intersection(gb)
        pct = 100.0 * inter.area / min(ga.area, gb.area)
        if pct < 5.0:  # touching outlines / silkscreen-width tolerance
            continue
        da, db = a.designator or a.id, b.designator or b.id
        findings.append(
            PreflightFinding(
                code="COMPONENT_BODY_OVERLAP",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="layout_assembly",
                message=f"器件 {da} 与 {db} 的本体重叠（占较小器件的 {pct:.0f}%），无法同时焊接；原生 DRC 只查铜皮，不会报告此问题",
                designators=[da, db],
                location_mil=(round(inter.centroid.x, 1), round(inter.centroid.y, 1)),
                metrics={"overlap_pct_of_smaller": round(pct, 1)},
            )
        )
    return findings


def _build_pruned_ir_drop_doc_view(doc: PcbDocument, pad_to_comp: dict[str, str]) -> PcbDocument:
    """Create a shallow read-only PcbDocument view for fast DC IR-drop solving on 200+ component boards.

    Preserves 100% of power-rail traces, arcs, pours, fills, source/load/bridge pads, and trace-adjacent
    vias/pads while filtering non-power signal primitives, isolated open-circuit DC shunt decoupling
    capacitors (I_DC = 0 A), and redundant excess interior plane-stitching vias (> 24 parallel vias far from
    any trace/pad).
    """
    import copy
    from .ir_drop import is_positive_power_rail

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    pwr_lines = {lid: ln for lid, ln in doc.lines.items() if ln.net_name and is_positive_power_rail(ln.net_name)}
    pwr_arcs = {aid: ar for aid, ar in doc.arcs.items() if ar.net_name and is_positive_power_rail(ar.net_name)}

    # Index trace/arc endpoints by uppercase net for leaf passive detection
    trace_eps_by_unet: dict[str, list[tuple[float, float]]] = {}
    for ln in pwr_lines.values():
        eps = trace_eps_by_unet.setdefault(ln.net_name.upper(), [])
        eps.append((ln.start_x, ln.start_y))
        eps.append((ln.end_x, ln.end_y))
    for ar in pwr_arcs.values():
        eps = trace_eps_by_unet.setdefault(ar.net_name.upper(), [])
        eps.append((ar.start_x, ar.start_y))
        eps.append((ar.end_x, ar.end_y))

    # Identify non-source/non-load leaf passives (2-pin shunt decoupling caps, GPIO pull-up resistors, TVS, LEDs)
    # excluding power-bridge components that connect two distinct positive power rails!
    leaf_passive_cids: set[str] = set()
    for cid in doc.components:
        rc = roles.get(cid, "other")
        if rc not in ("capacitor", "resistor", "tvs_esd", "led", "crystal"):
            continue
        cnets = [nv.strip() for nv in comp_pins.get(cid, {}).values() if nv and nv.strip()]
        pos_rails_on_c = {n.upper() for n in cnets if is_positive_power_rail(n)}
        if len(pos_rails_on_c) >= 2:
            continue  # Power-rail bridge component -> MUST keep!
        if rc == "capacitor":
            if len(cnets) == 2 and any(is_ground_net_name(n) or _is_gnd(n) for n in cnets):
                leaf_passive_cids.add(cid)
        else:
            leaf_passive_cids.add(cid)

    dropped_leaf_pad_pts_by_unet: dict[str, list[tuple[float, float]]] = {}
    kept_leaf_pids: set[str] = set()
    for pid, pad in doc.pads.items():
        if not pad.net_name or not is_positive_power_rail(pad.net_name):
            continue
        cid = pad_to_comp.get(pid, "")
        if cid not in leaf_passive_cids:
            continue
        unet = pad.net_name.upper()
        near_eps = [
            (ex, ey)
            for ex, ey in trace_eps_by_unet.get(unet, ())
            if abs(ex - pad.center_x) <= 26.0 and abs(ey - pad.center_y) <= 26.0
            and math.hypot(ex - pad.center_x, ey - pad.center_y) <= 26.0
        ]
        if len(near_eps) >= 2 and any(
            math.hypot(near_eps[i][0] - near_eps[j][0], near_eps[i][1] - near_eps[j][1]) > 16.0
            for i in range(len(near_eps))
            for j in range(i + 1, min(len(near_eps), 6))
        ):
            kept_leaf_pids.add(pid)
        else:
            dropped_leaf_pad_pts_by_unet.setdefault(unet, []).append((pad.center_x, pad.center_y))

    # Iteratively prune 1..2-segment L-bend dead-end stub lines feeding dropped leaf decoupling caps / pull-ups
    if dropped_leaf_pad_pts_by_unet:
        dead_pts_by_unet = {u: list(pts) for u, pts in dropped_leaf_pad_pts_by_unet.items()}
        for _pass in range(2):
            ep_counts: dict[tuple[str, int, int], int] = {}
            for ln in pwr_lines.values():
                uk = ln.net_name.upper()
                k0 = (uk, int(round(ln.start_x * 0.5)), int(round(ln.start_y * 0.5)))
                k1 = (uk, int(round(ln.end_x * 0.5)), int(round(ln.end_y * 0.5)))
                ep_counts[k0] = ep_counts.get(k0, 0) + 1
                ep_counts[k1] = ep_counts.get(k1, 0) + 1
            next_lines: dict[str, Any] = {}
            removed_any = False
            for lid, ln in pwr_lines.items():
                unet = ln.net_name.upper()
                dpts = dead_pts_by_unet.get(unet)
                if not dpts:
                    next_lines[lid] = ln
                    continue
                s_on_drop = any(abs(ln.start_x - dx) <= 14.0 and abs(ln.start_y - dy) <= 14.0 for dx, dy in dpts)
                e_on_drop = any(abs(ln.end_x - dx) <= 14.0 and abs(ln.end_y - dy) <= 14.0 for dx, dy in dpts)
                if s_on_drop and not e_on_drop:
                    k1 = (unet, int(round(ln.end_x * 0.5)), int(round(ln.end_y * 0.5)))
                    if ep_counts.get(k1, 0) <= 2:
                        dead_pts_by_unet[unet].append((ln.end_x, ln.end_y))
                    removed_any = True
                    continue
                if e_on_drop and not s_on_drop:
                    k0 = (unet, int(round(ln.start_x * 0.5)), int(round(ln.start_y * 0.5)))
                    if ep_counts.get(k0, 0) <= 2:
                        dead_pts_by_unet[unet].append((ln.start_x, ln.start_y))
                    removed_any = True
                    continue
                if s_on_drop and e_on_drop:
                    removed_any = True
                    continue
                next_lines[lid] = ln
            pwr_lines = next_lines
            if not removed_any:
                break

    # Build prepared trace proximity zones from surviving trunk lines/arcs
    trace_segs_by_unet: dict[str, list[LineString]] = {}
    for ln in pwr_lines.values():
        trace_segs_by_unet.setdefault(ln.net_name.upper(), []).append(
            LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        )
    for ar in pwr_arcs.values():
        trace_segs_by_unet.setdefault(ar.net_name.upper(), []).append(arc_to_linestring(ar))

    trace_zone_prep_by_unet: dict[str, Any] = {}
    for u, segs in trace_segs_by_unet.items():
        if segs:
            u_geom = shapely.union_all(segs) if len(segs) > 1 else segs[0]
            trace_zone_prep_by_unet[u] = prep(u_geom.buffer(30.0, quad_segs=2))

    kept_pads: dict[str, PadPrimitive] = {}
    plane_pads_by_group: dict[tuple[str, str, int], list[PadPrimitive]] = {}
    non_cap_pad_pts_by_unet: dict[str, list[tuple[float, float]]] = {}
    for pid, pad in doc.pads.items():
        if not pad.net_name or not is_positive_power_rail(pad.net_name):
            continue
        unet = pad.net_name.upper()
        cid = pad_to_comp.get(pid, "")
        if cid in leaf_passive_cids:
            if pid in kept_leaf_pids:
                kept_pads[pid] = pad
            continue
        tz_prep = trace_zone_prep_by_unet.get(unet)
        near_tr = tz_prep is not None and tz_prep.contains(Point(pad.center_x, pad.center_y))
        if near_tr or not cid:
            kept_pads[pid] = pad
            non_cap_pad_pts_by_unet.setdefault(unet, []).append((pad.center_x, pad.center_y))
        else:
            plane_pads_by_group.setdefault((cid, unet, pad.layer_id), []).append(pad)

    # For large multi-pin BGA/LGA plane-fed pad arrays on a single (comp, rail, layer), keep extremal corner pads
    for (_cid_g, unet, _lid_g), grp_pads in plane_pads_by_group.items():
        if len(grp_pads) <= 4:
            selected = grp_pads
        else:
            extremes = [
                min(grp_pads, key=lambda p: p.center_x),
                max(grp_pads, key=lambda p: p.center_x),
                min(grp_pads, key=lambda p: p.center_y),
                max(grp_pads, key=lambda p: p.center_y),
            ]
            seen_pids: set[str] = set()
            selected = []
            for ep in extremes:
                if ep.id not in seen_pids:
                    seen_pids.add(ep.id)
                    selected.append(ep)
        for sp in selected:
            kept_pads[sp.id] = sp
            non_cap_pad_pts_by_unet.setdefault(unet, []).append((sp.center_x, sp.center_y))

    kept_vias: dict[str, Any] = {}
    plane_only_vias_by_unet: dict[str, list[Any]] = {}
    pad_via_quota: dict[tuple[str, int], int] = {}
    for vid, via in doc.vias.items():
        if not via.net_name or not is_positive_power_rail(via.net_name):
            continue
        unet = via.net_name.upper()
        tz_prep = trace_zone_prep_by_unet.get(unet)
        if tz_prep is not None and tz_prep.contains(Point(via.center_x, via.center_y)):
            kept_vias[vid] = via
            continue
        matched_pad_idx: int | None = None
        for p_idx_k, (px, py) in enumerate(non_cap_pad_pts_by_unet.get(unet, ())):
            if math.hypot(via.center_x - px, via.center_y - py) <= (via.via_diameter + 30.0):
                matched_pad_idx = p_idx_k
                break
        if matched_pad_idx is not None:
            qkey = (unet, matched_pad_idx)
            if pad_via_quota.get(qkey, 0) < 1:
                pad_via_quota[qkey] = 1
                kept_vias[vid] = via
            else:
                plane_only_vias_by_unet.setdefault(unet, []).append(via)
        else:
            plane_only_vias_by_unet.setdefault(unet, []).append(via)

    for unet, pv_list in plane_only_vias_by_unet.items():
        # Keep up to 10 evenly strided plane-to-plane stitching vias (R_parallel < 0.06 mOhm)
        step = max(1, len(pv_list) // 10)
        for via in pv_list[::step][:10]:
            kept_vias[via.id] = via

    view = copy.copy(doc)
    view.lines = pwr_lines
    view.arcs = pwr_arcs
    view.pads = kept_pads
    view.vias = kept_vias
    return view
def run_preflight_audit(
    doc: PcbDocument,
    *,
    team_rules: Any | None = None,
    team_rules_path: str | Any | None = None,
    engineer_profile: str | list[str] | None = None,
    fast_scan: bool = False,
    native_drc: dict[str, Any] | Any | None = None,
) -> PreflightReport:
    """Execute full deterministic Pre-Flight Board Bring-Up, Semantic, Thermal/MCAD & Team Rules Audit."""
    pad_to_comp = _match_pad_to_comp(doc)
    has_sym_pins = any(
        bool(info.get("name"))
        for cmeta in doc.component_pin_meta.values()
        for info in cmeta.values()
    )

    raw_outline = check_out_of_outline_components(doc, pad_to_comp)
    out_des_set = {d for it in raw_outline for d in it.designators}
    out_cids = {
        cid for cid, comp in doc.components.items() if (comp.designator or cid) in out_des_set
    }
    outline_findings = [
        PreflightFinding(
            code=it.code,
            severity=it.severity,
            confidence=it.confidence,
            category=it.category,
            message=it.message,
            designators=it.designators,
            net_name=it.net_name,
            location_mil=it.location_mil,
            metrics=it.metrics,
        )
        for it in raw_outline
    ]

    from .board_surgery import audit_mcu_pinmux_traps
    from .team_rules import audit_team_rules_for_preflight, resolve_team_rules_for_doc
    from .analog_dfm_audit import run_analog_rf_dfm_audit
    from .pitfall_memory import (
        apply_profile_to_findings,
        audit_board_pitfalls,
        build_profile_focus_metadata,
        resolve_engineer_profile,
    )

    active_team_rules = resolve_team_rules_for_doc(doc, team_rules=team_rules, team_rules_path=team_rules_path)
    effective_profile_spec: str | list[str] | None = engineer_profile
    if not effective_profile_spec and active_team_rules is not None and active_team_rules.engineer_profile:
        effective_profile_spec = list(active_team_rules.engineer_profile)
    proj_dir_hint = getattr(doc, "source_path", None)
    resolved_profile = (
        resolve_engineer_profile(effective_profile_spec, project_path=proj_dir_hint)
        if effective_profile_spec
        else None
    )

    # On large multi-hundred-component boards (>= 200 components), pre-build pour geometries in parallel
    # and overlap _check_copper_connectivity + IR-drop + grounding/SI + bus timing across GEOS C++ worker threads.
    if len(doc.components) >= 200:
        cu_lids = doc.copper_layer_ids() or [1, 2]
        if not hasattr(doc, "_layer_copper_geom_cache"):
            setattr(doc, "_layer_copper_geom_cache", {})
        pour_pairs = sorted({(pr.layer_id, pr.net_name) for pr in doc.pours.values() if pr.net_name})
        with ThreadPoolExecutor(max_workers=6) as pool:
            # Start schematic loading immediately so disk/UTF8 scan overlaps warm_pool + ir_view.
            fut_sch = pool.submit(resolve_parity_sch_docs, doc)
            list(pool.map(lambda pair: build_layer_copper_geometry(doc, pair[0], pair[1]), pour_pairs))
            list(pool.map(lambda lid_w: build_layer_any_ground_geometry(doc, lid_w), cu_lids))

            ir_view = _build_pruned_ir_drop_doc_view(doc, pad_to_comp)
            fut_thm = pool.submit(check_thermal_mcad_for_preflight_with_report, doc)
            fut_ir = pool.submit(check_power_ir_drop, ir_view, pad_to_comp)
            fut_gnd = pool.submit(audit_multi_domain_grounding, doc)
            fut_conn = pool.submit(_check_copper_connectivity, doc, pad_to_comp, out_cids)
            fut_ret = pool.submit(audit_high_speed_return_paths, doc)

            raw_bus = check_highspeed_bus_timing(doc)
            raw_pmic = check_pmic_and_bga_power(doc, pad_to_comp)
            pwr_findings = _check_power_and_decoupling(doc, pad_to_comp)
            xtal_findings = _check_crystal_layout(doc)
            boot_findings = _check_boot_and_interfaces(doc) + audit_mcu_pinmux_traps(doc)
            mod_defects = audit_module_antenna_keepouts(doc)
            trunk_issues = check_power_trunk_capacity(doc, pad_to_comp)
            dcdc_issues = check_dcdc_sw_and_hot_loop(doc, pad_to_comp)
            esd_issues = check_esd_tvs_routing_order(doc, pad_to_comp)
            edge_issues = check_board_edge_radiation(doc)
            from .power_isolation_audit import check_same_net_cap_voltage_cliff
            raw_rlc = run_rlc_parameter_audit(doc, pad_to_comp) + check_mlcc_dc_bias_for_preflight(doc, pad_to_comp) + check_same_net_cap_voltage_cliff(doc, pad_to_comp)
            diff_findings = _check_differential_pairs(doc)
            layout_findings = _check_silkscreen_and_pour_layout(doc, out_of_outline_cids=out_cids)
            overlap_findings = _check_component_body_overlap(doc)
            from .circuit_topology_rules import run_circuit_topology_rules

            raw_analog_dfm = (
                run_analog_rf_dfm_audit(doc)
                + run_cad_dfm_and_analog_interface_audit(doc)
                + run_circuit_topology_rules(doc)
            )
            raw_pitfalls = audit_board_pitfalls(
                doc,
                project_path=proj_dir_hint,
                profile=None,
                fast_scan=False,
                include_pinout_audit=True,
            )

            _, shared_sch_docs, _ = fut_sch.result()
            raw_sch_sem = audit_schematic_semantics(doc, sch_docs=shared_sch_docs).issues
            raw_parity_findings, parity_summary = check_sch_pcb_parity_for_preflight(doc, sch_docs=shared_sch_docs)
            raw_thm, base_thermal_rep = fut_thm.result()
            nets_checked, inner_conn_findings = fut_conn.result()
            ir_issues = fut_ir.result()
            gnd_issues = fut_gnd.result()
            ret_issues = fut_ret.result()

        conn_findings = outline_findings + inner_conn_findings
        mod_findings = [
            PreflightFinding(
                code=d.code,
                severity=d.severity,
                confidence="CONFIRMED",
                category="rf_module_keepout",
                message=d.message,
                designators=[str(d.metrics.get("designator"))] if d.metrics.get("designator") else [],
                location_mil=d.location_mil,
                metrics=d.metrics,
            )
            for d in mod_defects
        ]
        raw_pi_emc = trunk_issues + ir_issues + dcdc_issues + esd_issues + edge_issues + gnd_issues + ret_issues
    else:
        nets_checked, inner_conn_findings = _check_copper_connectivity(doc, pad_to_comp, out_of_outline_cids=out_cids)
        conn_findings = outline_findings + inner_conn_findings
        pwr_findings = _check_power_and_decoupling(doc, pad_to_comp)
        xtal_findings = _check_crystal_layout(doc)
        boot_findings = _check_boot_and_interfaces(doc) + audit_mcu_pinmux_traps(doc)

        mod_defects = audit_module_antenna_keepouts(doc)
        mod_findings = [
            PreflightFinding(
                code=d.code,
                severity=d.severity,
                confidence="CONFIRMED",
                category="rf_module_keepout",
                message=d.message,
                designators=[str(d.metrics.get("designator"))] if d.metrics.get("designator") else [],
                location_mil=d.location_mil,
                metrics=d.metrics,
            )
            for d in mod_defects
        ]
        raw_pi_emc = (
            check_power_trunk_capacity(doc, pad_to_comp)
            + check_power_ir_drop(doc, pad_to_comp)
            + check_dcdc_sw_and_hot_loop(doc, pad_to_comp)
            + check_esd_tvs_routing_order(doc, pad_to_comp)
            + check_board_edge_radiation(doc)
            + audit_multi_domain_grounding(doc)
            + audit_high_speed_return_paths(doc)
        )
        from .power_isolation_audit import check_same_net_cap_voltage_cliff
        raw_rlc = run_rlc_parameter_audit(doc, pad_to_comp) + check_mlcc_dc_bias_for_preflight(doc, pad_to_comp) + check_same_net_cap_voltage_cliff(doc, pad_to_comp)
        diff_findings = _check_differential_pairs(doc)
        layout_findings = _check_silkscreen_and_pour_layout(doc, out_of_outline_cids=out_cids)
        overlap_findings = _check_component_body_overlap(doc)
        raw_bus = check_highspeed_bus_timing(doc)
        raw_pmic = check_pmic_and_bga_power(doc, pad_to_comp)
        _, shared_sch_docs, _ = resolve_parity_sch_docs(doc)
        raw_sch_sem = audit_schematic_semantics(doc, sch_docs=shared_sch_docs).issues
        raw_parity_findings, parity_summary = check_sch_pcb_parity_for_preflight(doc, sch_docs=shared_sch_docs)
        raw_thm, base_thermal_rep = check_thermal_mcad_for_preflight_with_report(doc)
        from .circuit_topology_rules import run_circuit_topology_rules

        raw_analog_dfm = (
            run_analog_rf_dfm_audit(doc)
            + run_cad_dfm_and_analog_interface_audit(doc)
            + run_circuit_topology_rules(doc)
        )
        raw_pitfalls = audit_board_pitfalls(
            doc,
            project_path=proj_dir_hint,
            profile=None,
            fast_scan=False,
            include_pinout_audit=True,
        )

    raw_pi_emc = list(raw_pi_emc) + audit_ground_plane_integrity(doc)
    pi_emc_findings = [
        PreflightFinding(
            code=it.code,
            severity=it.severity,
            confidence=it.confidence,
            category=it.category,
            message=it.message,
            designators=it.designators,
            net_name=it.net_name,
            location_mil=it.location_mil,
            metrics=it.metrics,
        )
        for it in raw_pi_emc
    ]

    rlc_findings = [
        PreflightFinding(
            code=rf.code,
            severity=rf.severity,
            confidence=rf.confidence,
            category=rf.category,
            message=rf.message,
            designators=rf.designators,
            net_name=rf.net_name,
            location_mil=rf.location_mil,
            metrics=rf.metrics,
        )
        for rf in raw_rlc
    ]

    pi_emc_findings.extend(diff_findings)
    pi_emc_findings.extend(layout_findings)
    pi_emc_findings.extend(overlap_findings)

    def _convert_issues(raw_issues: list[Any]) -> list[PreflightFinding]:
        return [
            PreflightFinding(
                code=it.code,
                severity=it.severity,
                confidence=it.confidence,
                category=it.category,
                message=it.message,
                designators=list(it.designators),
                net_name=it.net_name,
                location_mil=it.location_mil,
                metrics=dict(it.metrics),
            )
            for it in raw_issues
        ]

    hs_bus_timing_findings = _convert_issues(raw_bus)
    pmic_power_findings = _convert_issues(raw_pmic)
    sch_semantic_findings = _convert_issues(raw_sch_sem)
    sch_pcb_parity_findings = [PreflightFinding(**it) for it in raw_parity_findings]
    thermal_mcad_findings = _convert_issues(raw_thm)

    raw_team = (
        audit_team_rules_for_preflight(
            doc,
            active_team_rules,
            thermal_report=base_thermal_rep,
            base_thermal_findings=thermal_mcad_findings,
        )
        if active_team_rules is not None
        else []
    )
    team_rule_findings = _convert_issues(raw_team)
    analog_dfm_findings = _convert_issues(raw_analog_dfm)
    pitfall_findings = _convert_issues(raw_pitfalls)

    all_findings = (
        conn_findings
        + pwr_findings
        + xtal_findings
        + boot_findings
        + mod_findings
        + pi_emc_findings
        + rlc_findings
        + hs_bus_timing_findings
        + pmic_power_findings
        + sch_semantic_findings
        + sch_pcb_parity_findings
        + thermal_mcad_findings
        + team_rule_findings
        + analog_dfm_findings
        + pitfall_findings
    )
    total_before_profile = len(all_findings)
    profile_focus: dict[str, Any] = {}
    if resolved_profile is not None:
        all_findings = apply_profile_to_findings(all_findings, resolved_profile, fast_scan=bool(fast_scan))
        profile_focus = build_profile_focus_metadata(
            resolved_profile,
            fast_scan=bool(fast_scan),
            total_findings=total_before_profile,
            kept_findings=len(all_findings),
        )

    confirmed_crit = sum(1 for f in all_findings if f.severity == "CRITICAL" and f.confidence == "CONFIRMED")
    manual_cnt = sum(1 for f in all_findings if f.confidence == "NEEDS_MANUAL_CHECK")

    project_name = (
        doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem
    )
    report = PreflightReport(
        project_name=project_name,
        has_embedded_symbol_pins=has_sym_pins,
        total_nets_checked=nets_checked,
        unrouted_net_count=len(conn_findings),
        power_decoupling_issue_count=len(pwr_findings),
        crystal_issue_count=len(xtal_findings),
        boot_interface_issue_count=len(boot_findings),
        module_keepout_issue_count=len(mod_findings),
        pi_emc_issue_count=len(pi_emc_findings),
        rlc_value_issue_count=len(rlc_findings),
        hs_bus_timing_issue_count=len(hs_bus_timing_findings),
        pmic_power_issue_count=len(pmic_power_findings),
        sch_semantic_issue_count=len(sch_semantic_findings),
        sch_pcb_parity_issue_count=len(sch_pcb_parity_findings),
        thermal_mcad_issue_count=len(thermal_mcad_findings),
        team_rule_issue_count=len(team_rule_findings),
        analog_dfm_issue_count=len(analog_dfm_findings),
        pitfall_issue_count=len(pitfall_findings),
        parity=parity_summary,
        team_rules_applied=(
            active_team_rules.source_path or active_team_rules.team_name or "inline_team_rules"
            if active_team_rules is not None
            else None
        ),
        engineer_profile_applied=(resolved_profile.profile_name if resolved_profile is not None else None),
        profile_focus=profile_focus,
        confirmed_critical_count=confirmed_crit,
        needs_manual_check_count=manual_cnt,
        bringup_ready=(confirmed_crit == 0),
        findings=all_findings,
    )
    if native_drc is not None:
        reconcile_unrouted_findings_with_native_drc(report, native_drc, out_of_outline_designators=out_des_set)
    return report
