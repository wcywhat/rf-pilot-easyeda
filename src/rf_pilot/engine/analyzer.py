"""Deterministic RF/High-Speed PCB Analyzer (RF-Engineer Grade).

Implements 10 physical & geometric RF checks:
1. IMPEDANCE_MISMATCH — with real measured same-layer coplanar gap G(x) (auto CPWG vs Microstrip)
   + electrically-short IC pin-escape exemption (< 25 mil & < 3 deg) + configurable tolerance (5% / 10%).
2. REF_GND_SPLIT — exact Shapely difference between RF trace and adjacent reference GND POURED polygon.
3. SHARP_CORNER_90 — interior angle <= 95 deg between connected RF segments.
4. LOW_VIA_STITCHING — lambda_g / 20 GND stitching via coverage audit on both sides.
5. MISSING_ANT_KEEPOUT — antenna radiation keepout REGION (prohibit COPPER/PLANE) verification.
6. STACKUP_UNSPECIFIED — explicit disclosure if .epcb2 LAYER_PHYS lacks substrate Er/H.
7. CROSSTALK_3W_VIOLATION — 3W / 3H electromagnetic isolation check against neighboring aggressor nets.
8. RF_STUB_DETECTED — open-ended dangling T-junction stub detection with quarter-wave notch frequency.
9. MISSING_RETURN_VIA — layer-transition RF signal via without accompanying GND return-path via (<= 50 mil).
10. HIGH_GND_RETURN_INDUCTANCE & PAD_DISCONTINUITY_ANTIPAD — shunt matching pad GND via inductance
    (X_L = 2*pi*f*L) and oversized RF pad L2 reference anti-pad cutout recommendation.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, MultiLineString, Point, Polygon, box

from rf_pilot.eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    build_layer_any_ground_geometry,
    build_layer_copper_geometry,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import (
    MIL_TO_MM,
    ArcPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    pad_belongs_to_comp_id,
)
from rf_pilot.physics.impedance import (
    C0_MM_PER_NS,
    electrical_length_deg,
    evaluate_impedance_mil,
    max_stitching_via_pitch_mil,
    solve_width_for_impedance_mil,
)
from rf_pilot.physics.stackups import (
    StackupPreset,
    resolve_adjacent_reference_and_local_stackup,
    resolve_stackup_with_source,
)


AGGRESSOR_KEYWORDS = ("CLK", "SW", "PWM", "SPI", "OSC", "XTAL", "USB", "DDR", "BUCK", "BOOST", "PWR", "VCC", "3V3", "5V")


@dataclass
class DefectItem:
    code: str
    severity: str  # CRITICAL, WARNING, INFO
    message: str
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


@dataclass
class SegmentProfile:
    line_id: str
    layer_id: int
    start: tuple[float, float]
    end: tuple[float, float]
    length_mil: float
    width_mil: float
    mode: str  # "cpwg" | "microstrip"
    measured_gap_mil: float | None
    z0_ohm: float
    z0_error_pct: float
    electrical_length_deg: float
    loss_db: float
    ref_gnd_covered_pct: float
    split_segments: list[tuple[tuple[float, float], tuple[float, float]]] = field(default_factory=list)


@dataclass
class CornerFinding:
    line_a_id: str
    line_b_id: str
    vertex: tuple[float, float]
    interior_angle_deg: float


@dataclass
class DiagnosisReport:
    project_name: str
    net_name: str
    freq_ghz: float
    target_z0_ohm: float
    z0_tolerance_pct: float
    stackup_name: str
    stackup_source: str
    stackup_description: str
    recommended_width_mil: float
    recommended_width_mm: float
    recommended_mode: str
    max_via_pitch_mil: float
    max_via_pitch_mm: float
    total_rf_length_mil: float
    total_electrical_length_deg: float
    estimated_total_loss_db: float
    avg_z0_ohm: float
    max_z0_error_pct: float
    ref_gnd_coverage_pct: float
    split_count: int
    sharp_corner_count: int
    stitching_via_count: int
    stitching_coverage_pct: float
    has_antenna_keepout: bool
    crosstalk_violation_count: int
    stub_count: int
    missing_return_via_count: int
    pad_parasitic_warning_count: int
    health_score: int
    edge_radiation_count: int = 0
    suture_via_count: int = 0
    segments: list[SegmentProfile] = field(default_factory=list)
    corners: list[CornerFinding] = field(default_factory=list)
    defects: list[DefectItem] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _pts_close(p1: tuple[float, float], p2: tuple[float, float], tol: float = 0.8) -> bool:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1]) <= tol


def _reference_layer_for(doc: PcbDocument, sig_layer_id: int) -> int:
    """Return true physically adjacent inner reference layer from ordered copper stackup."""
    copper = doc.copper_layer_ids()
    if len(copper) >= 2 and sig_layer_id in copper:
        idx = copper.index(sig_layer_id)
        if idx == 0:
            return copper[1]
        if idx == len(copper) - 1:
            return copper[-2]
        return copper[idx - 1]
    if sig_layer_id == 1:
        for candidate in (15, 3, 2):
            if candidate in copper or any(pr.layer_id == candidate for pr in doc.pours.values()):
                return candidate
        return 2
    if sig_layer_id == 2:
        return copper[-2] if len(copper) >= 2 else 1
    return 15 if 15 != sig_layer_id else 2


def resolve_net_track_pour_gap_mil(doc: PcbDocument, net_name: str, layer_id: int = 1) -> float | None:
    """Resolve effective CopperRegion-to-Track (`track_pour`) spacing from custom/default SAFE RULE."""
    from .cad_dfm_rules import _parse_safe_rules_and_selectors, _rule_sp

    ri = _parse_safe_rules_and_selectors(doc)
    nu = (net_name or "").strip().upper()
    rname = ri["net_safe_bindings"].get(nu) or ri.get("default_rule") or ""
    return _rule_sp(ri, rname, layer_id, "track_pour") if rname else None


def measure_coplanar_gap_mil(
    prim: LinePrimitive | ArcPrimitive,
    same_layer_gnd_poly: Any,
    fallback_gap_mil: float | None = None,
) -> float | None:
    """Measure true edge-to-edge gap G (mil) from an RF trace (LINE or ARC) to same-layer GND copper."""
    if same_layer_gnd_poly is None or same_layer_gnd_poly.is_empty:
        return fallback_gap_mil
    trace_geom = arc_to_geometry(prim) if isinstance(prim, ArcPrimitive) else line_to_geometry(prim)
    dist = float(trace_geom.distance(same_layer_gnd_poly))
    if dist < 0.25:
        # Stale copper pour overlaps trace prior to repour; fall back to nominal gap
        return fallback_gap_mil if fallback_gap_mil is not None else 8.0
    return round(dist, 2)


def detect_sharp_corners(
    lines: list[LinePrimitive],
    max_angle_deg: float = 95.0,
    min_angle_deg: float = 15.0,
) -> list[CornerFinding]:
    """Detect connected segments meeting at a true sharp/90-degree corner (15° <= angle <= 95°).

    Angles below `min_angle_deg` represent collinear foldbacks / overlapping micro-segments
    (common on BGA/USB fanout exports) rather than 90-degree bends and are excluded.
    """
    findings: list[CornerFinding] = []
    n = len(lines)
    for i in range(n):
        for j in range(i + 1, n):
            a, b = lines[i], lines[j]
            if a.layer_id != b.layer_id:
                continue
            a_pts = ((a.start_x, a.start_y), (a.end_x, a.end_y))
            b_pts = ((b.start_x, b.start_y), (b.end_x, b.end_y))
            shared = None
            va = None
            vb = None
            for ai, pa in enumerate(a_pts):
                for bi, pb in enumerate(b_pts):
                    if _pts_close(pa, pb):
                        shared = ((pa[0] + pb[0]) / 2.0, (pa[1] + pb[1]) / 2.0)
                        other_a = a_pts[1 - ai]
                        other_b = b_pts[1 - bi]
                        va = (other_a[0] - shared[0], other_a[1] - shared[1])
                        vb = (other_b[0] - shared[0], other_b[1] - shared[1])
                        break
                if shared is not None:
                    break
            if shared is None or va is None or vb is None:
                continue
            la = math.hypot(*va)
            lb = math.hypot(*vb)
            if la < 1.0 or lb < 1.0:
                continue
            cos_theta = max(-1.0, min(1.0, (va[0] * vb[0] + va[1] * vb[1]) / (la * lb)))
            angle = math.degrees(math.acos(cos_theta))
            if min_angle_deg <= angle <= max_angle_deg:
                findings.append(
                    CornerFinding(
                        line_a_id=a.id,
                        line_b_id=b.id,
                        vertex=shared,
                        interior_angle_deg=round(angle, 2),
                    )
                )
    return findings


PCB_ANTENNA_MODULE_KEYWORDS = (
    "WROOM",
    "WROVER",
    "ESP-12",
    "ESP-07",
    "ESP12",
    "ESP32-S3-MINI",
    "ESP32-C3-MINI",
    "ESP32-C6-MINI",
    "NRF52840-MDK",
    "BT-MODULE",
)


def detect_antenna_zone(doc: PcbDocument) -> tuple[float, float, float, float] | None:
    """Find an antenna component (ANT*/J_ANT*) and return its expected keepout rectangle (x, y, w, h)."""
    for comp in doc.components.values():
        des = comp.designator.upper()
        name = str(comp.attrs.get("DeviceName") or comp.attrs.get("Name") or "").upper()
        if des.startswith("ANT") or "ANTENNA" in name or "ANT_" in des:
            return (comp.x - 40.0, comp.y - 80.0, 220.0, 160.0)
    return None


def _clean_dev_label(raw_val: Any) -> str:
    s = str(raw_val or "").strip()
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            if isinstance(obj, dict) and obj.get("name"):
                return str(obj["name"])
        except json.JSONDecodeError:
            pass
    return s


def audit_module_antenna_keepouts(doc: PcbDocument) -> list[DefectItem]:
    """Audit onboard PCB-antenna wireless modules (e.g., ESP32-S3-WROOM-1) for copper/trace intrusion across ALL layers."""
    defects: list[DefectItem] = []
    copper_layers = doc.copper_layer_ids() or [1, 2]

    # Pre-parse all copper/plane PROHIBIT regions by layer (layer 12 applies to all layers)
    keepout_polys_by_layer: dict[int, list[Any]] = {}
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane:
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty:
                if rg.layer_id == 12:
                    for cl in copper_layers:
                        keepout_polys_by_layer.setdefault(cl, []).append(gp)
                else:
                    keepout_polys_by_layer.setdefault(rg.layer_id, []).append(gp)

    # Pre-collect all nets that have pours so we check GND AND power pours
    pour_nets_by_layer: dict[int, set[str]] = {}
    for pr in doc.pours.values():
        if pr.net_name:
            pour_nets_by_layer.setdefault(pr.layer_id, set()).add(pr.net_name)

    for comp in doc.components.values():
        dev_str = str(comp.attrs.get("DeviceName") or comp.attrs.get("Name") or "").upper()
        fp_str = str(comp.attrs.get("FootprintName") or "").upper()
        combined = f"{dev_str} {fp_str}"
        if not any(kw in combined for kw in PCB_ANTENNA_MODULE_KEYWORDS):
            continue
        # External IPEX-only modules (e.g., WROOM-1U / WROOM-32U / WROVER-IE) have no PCB antenna
        if any(ext_tag in combined for ext_tag in ("WROOM-1U", "WROOM-32U", "WROOM-02U", "-1U-", "-32U")):
            continue

        fp_uuid = str(comp.attrs.get("Footprint") or "")
        pad_bb = doc.footprint_pad_bboxes.get(fp_uuid)
        body_bb = doc.footprint_body_bboxes.get(fp_uuid)

        local_ant_box: Polygon | None = None
        if pad_bb and body_bb:
            px0, py0, px1, py1 = pad_bb
            bx0, by0, bx1, by1 = body_bb
            overhangs = [
                ("+Y", by1 - py1, box(bx0, py1 + 15.0, bx1, by1)),
                ("-Y", py0 - by0, box(bx0, by0, bx1, py0 - 15.0)),
                ("+X", bx1 - px1, box(px1 + 15.0, by0, bx1, by1)),
                ("-X", px0 - bx0, box(bx0, by0, px0 - 15.0, by1)),
            ]
            best_dir, best_ov, cand_box = max(overhangs, key=lambda item: item[1])
            if best_ov >= 120.0:
                local_ant_box = cand_box

        if local_ant_box is None:
            # Standard WROOM fallback overhang (+Y side: 700 mil wide x 250 mil antenna section)
            local_ant_box = box(-340.0, 355.0, 340.0, 620.0)

        world_ant = local_ant_box
        if comp.layer_id == 2:
            world_ant = affinity.scale(world_ant, xfact=1.0, yfact=-1.0, origin=(0.0, 0.0))
        if abs(comp.angle) > 1e-6:
            world_ant = affinity.rotate(world_ant, comp.angle, origin=(0.0, 0.0))
        world_ant = affinity.translate(world_ant, xoff=comp.x, yoff=comp.y)
        ant_area = max(world_ant.area, 1.0)
        ant_c = world_ant.centroid

        invaded_pour_layers: list[str] = []
        invaded_trace_count = 0
        missing_keepout_layers: list[int] = []

        for lid in copper_layers:
            lname = doc.layers[lid].layer_name if lid in doc.layers else f"L{lid}"
            kpolys = keepout_polys_by_layer.get(lid, [])
            has_layer_keepout = any(kp.intersection(world_ant).area / ant_area >= 0.5 for kp in kpolys)
            if not has_layer_keepout:
                missing_keepout_layers.append(lid)

            # Check actual poured copper intrusion (unless already blocked by a keepout region!)
            for pnet in sorted(pour_nets_by_layer.get(lid, set())):
                cgeom = build_layer_copper_geometry(doc, lid, pnet)
                if not cgeom.is_empty and cgeom.intersects(world_ant):
                    ov_pct = cgeom.intersection(world_ant).area / ant_area * 100.0
                    if ov_pct >= 5.0 and not has_layer_keepout:
                        invaded_pour_layers.append(f"L{lid}({lname}:{pnet} {ov_pct:.0f}%)")
                        break

            # Check signal traces / vias routed inside the module PCB antenna zone
            for ln in doc.lines.values():
                if ln.layer_id == lid and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).intersects(world_ant):
                    invaded_trace_count += 1
            for arc in doc.arcs.values():
                if arc.layer_id == lid and arc_to_linestring(arc).intersects(world_ant):
                    invaded_trace_count += 1

        for v in doc.vias.values():
            if Point(v.center_x, v.center_y).within(world_ant):
                invaded_trace_count += 1

        invaded_comps: list[str] = []
        for other_c in doc.components.values():
            if other_c.id == comp.id:
                continue
            if Point(other_c.x, other_c.y).within(world_ant):
                odes = other_c.designator or other_c.id
                odev = _clean_dev_label(other_c.attrs.get("DeviceName"))
                side = "背面L2" if other_c.layer_id != comp.layer_id else f"同面L{other_c.layer_id}"
                invaded_comps.append(f"{odes}({odev},{side})" if odev else f"{odes}({side})")

        # Only flag if actual copper pours, components, or traces/vias physically invade the antenna zone!
        # (If the engineer already manually carved out all copper pours around the antenna without using a
        # PROHIBIT REGION, do NOT raise a false alarm about missing PROHIBIT regions!)
        if invaded_pour_layers or invaded_comps or invaded_trace_count > 0:
            details: list[str] = []
            if invaded_pour_layers:
                details.append(f"存在违禁铺铜入侵 [{', '.join(invaded_pour_layers)}]")
            else:
                details.append("各层大面积铺铜已挖空")
            if invaded_comps:
                details.append(f"天线区正下方放置了器件 [{', '.join(invaded_comps[:5])}]")
            if invaded_trace_count > 0:
                details.append(f"天线区正下方穿过了 {invaded_trace_count} 个走线/过孔")
            defects.append(
                DefectItem(
                    code="MODULE_ANTENNA_KEEPOUT_VIOLATION",
                    severity="CRITICAL",
                    message=(
                        f"无线模组 {comp.designator} ({_clean_dev_label(comp.attrs.get('DeviceName', ''))}) 板载 PCB 天线辐射区 "
                        f"({ant_c.x:.1f}, {ant_c.y:.1f}) mil 违规: {'; '.join(details)}（金属外壳/走线会屏蔽天线并导致 Wi-Fi/BLE 严重失谐）"
                    ),
                    location_mil=(round(ant_c.x, 1), round(ant_c.y, 1)),
                    metrics={
                        "designator": comp.designator,
                        "antenna_bbox_mil": [round(x, 1) for x in world_ant.bounds],
                        "invaded_pour_layers": invaded_pour_layers,
                        "invaded_components": invaded_comps,
                        "invaded_trace_or_via_count": invaded_trace_count,
                        "missing_keepout_layers": missing_keepout_layers,
                    },
                )
            )
    return defects


def _detect_rf_stubs(
    doc: PcbDocument,
    rf_lines: list[LinePrimitive],
    net_name: str,
    er_eff: float,
    freq_ghz: float,
    rf_arcs: list[ArcPrimitive] | None = None,
) -> list[DefectItem]:
    """Detect open-circuited dangling stubs branching off a T-junction (degree >= 3)."""
    all_edges: list[LinePrimitive | ArcPrimitive] = list(rf_lines) + list(rf_arcs or [])
    if len(all_edges) < 3:
        return []

    # Cluster endpoints into topological nodes (1.5 mil tolerance)
    nodes: list[tuple[float, float]] = []
    adj: dict[int, list[tuple[int, LinePrimitive | ArcPrimitive]]] = {}

    def _get_node(pt: tuple[float, float]) -> int:
        for idx, np in enumerate(nodes):
            if _pts_close(pt, np, tol=1.5):
                return idx
        idx = len(nodes)
        nodes.append(pt)
        adj[idx] = []
        return idx

    for edge in all_edges:
        u = _get_node((edge.start_x, edge.start_y))
        v = _get_node((edge.end_x, edge.end_y))
        if u != v:
            adj[u].append((v, edge))
            adj[v].append((u, edge))

    # Build terminal anchors (pads + vias on net_name)
    anchors = [Point(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name == net_name] + [
        Point(v.center_x, v.center_y) for v in doc.net_vias(net_name)
    ]

    def _is_anchored(pt: tuple[float, float]) -> bool:
        p = Point(*pt)
        return any(p.distance(a) <= 15.0 for a in anchors)

    defects: list[DefectItem] = []
    # Walk back from every unanchored leaf (degree == 1) toward a T-junction (degree >= 3)
    for leaf_idx, nbrs in adj.items():
        if len(nbrs) != 1:
            continue
        if _is_anchored(nodes[leaf_idx]):
            continue
        # Follow chain until degree != 2
        curr = leaf_idx
        prev = -1
        stub_len_mil = 0.0
        stub_lines: list[str] = []
        reached_junction = False
        is_orphan_island = False
        while True:
            next_edges = [(nxt, ln) for nxt, ln in adj[curr] if nxt != prev]
            if not next_edges:
                break
            nxt, edge = next_edges[0]
            seg_len = edge.length_mil if isinstance(edge, ArcPrimitive) else math.hypot(edge.end_x - edge.start_x, edge.end_y - edge.start_y)
            stub_len_mil += seg_len
            stub_lines.append(edge.id)
            if len(adj[nxt]) >= 3:
                reached_junction = True
                break
            if len(adj[nxt]) == 1:
                if not _is_anchored(nodes[nxt]) and leaf_idx < nxt:
                    is_orphan_island = True
                break
            if len(adj[nxt]) != 2:
                break
            prev, curr = curr, nxt

        if (reached_junction or is_orphan_island) and stub_len_mil > 10.0:
            stub_mm = stub_len_mil * MIL_TO_MM
            elec_deg = electrical_length_deg(stub_mm, freq_ghz, er_eff)
            # Quarter-wave open-stub notch frequency: f_notch = c / (4 * L * sqrt(er_eff))
            f_notch_ghz = C0_MM_PER_NS / (4.0 * stub_mm * math.sqrt(max(er_eff, 1.0)))
            sev = "CRITICAL" if (elec_deg >= 5.0 or stub_len_mil >= 30.0) else "WARNING"
            defects.append(
                DefectItem(
                    code="RF_STUB_DETECTED",
                    severity=sev,
                    message=(
                        f"检测到悬空射频枝节 (Stub) {stub_lines}: 长度 {stub_len_mil:.1f} mil "
                        f"({stub_mm:.2f} mm, 电长度 {elec_deg:.1f}°), 会在 {f_notch_ghz:.2f} GHz 产生四分之一波长陷波"
                    ),
                    location_mil=nodes[leaf_idx],
                    metrics={
                        "line_ids": stub_lines,
                        "length_mil": round(stub_len_mil, 2),
                        "electrical_deg": round(elec_deg, 2),
                        "notch_freq_ghz": round(f_notch_ghz, 2),
                    },
                )
            )
    return defects


def _parallel_overlap_mil(a: LinePrimitive, b: LinePrimitive) -> float:
    """Compute parallel projection overlap length (mil) between two segments (0 if >35° skew)."""
    ax, ay = a.end_x - a.start_x, a.end_y - a.start_y
    bx, by = b.end_x - b.start_x, b.end_y - b.start_y
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    if la < 1e-3 or lb < 1e-3:
        return 0.0
    ux, uy = ax / la, ay / la
    cos_ang = abs((ax * bx + ay * by) / (la * lb))
    if cos_ang < math.cos(math.radians(35.0)):
        return 0.0  # Crossing / non-parallel trace -> negligible broadside coupling
    p0 = (b.start_x - a.start_x) * ux + (b.start_y - a.start_y) * uy
    p1 = (b.end_x - a.start_x) * ux + (b.end_y - a.start_y) * uy
    lo = max(0.0, min(p0, p1))
    hi = min(la, max(p0, p1))
    return max(0.0, hi - lo)


def _detect_crosstalk_3w(
    doc: PcbDocument,
    rf_lines: list[LinePrimitive],
    net_name: str,
    stackup: StackupPreset,
    dominant_gap_mil: float | None = None,
) -> list[DefectItem]:
    """Check 3W / 3H electromagnetic isolation from RF trace to neighboring parallel non-GND nets."""
    defects: list[DefectItem] = []
    reported_pairs: set[tuple[str, str]] = set()
    # Identify nets directly series-bridged to `net_name` across a 2-pin passive (e.g. DC-blocking cap C1/C2):
    # collinear end-to-end segments (par_len < 1 mil) on opposite sides of a series 0603 cap are NOT broadside crosstalk.
    target_u = net_name.strip().upper()
    series_bridged_unets: set[str] = set()
    for cid, pmap in doc.component_pin_nets.items():
        cnets = [str(v).strip().upper() for v in pmap.values() if str(v).strip()]
        if len(cnets) == 2 and target_u in cnets:
            other_u = cnets[1] if cnets[0] == target_u else cnets[0]
            if other_u != target_u and other_u not in ("GND", "AGND", "DGND"):
                series_bridged_unets.add(other_u)
    for rf in rf_lines:
        rf_geom = line_to_geometry(rf)
        # For CPWG on thick 2-layer boards, coplanar ground shields lateral E-field beyond ~(2.5*G + W)
        if dominant_gap_mil is not None and dominant_gap_mil < 50.0 and stackup.prepreg_h_mil > 25.0:
            req_dist = max(3.0 * rf.width, 2.5 * dominant_gap_mil + rf.width)
        else:
            req_dist = max(3.0 * rf.width, min(3.0 * stackup.prepreg_h_mil, 90.0))
        rf_min_x = min(rf.start_x, rf.end_x) - rf.width / 2.0 - req_dist
        rf_max_x = max(rf.start_x, rf.end_x) + rf.width / 2.0 + req_dist
        rf_min_y = min(rf.start_y, rf.end_y) - rf.width / 2.0 - req_dist
        rf_max_y = max(rf.start_y, rf.end_y) + rf.width / 2.0 + req_dist
        for other in doc.lines.values():
            if other.layer_id != rf.layer_id:
                continue
            if other.net_name in (net_name, "GND", ""):
                continue
            ow = other.width / 2.0
            if (
                max(other.start_x, other.end_x) + ow < rf_min_x
                or min(other.start_x, other.end_x) - ow > rf_max_x
                or max(other.start_y, other.end_y) + ow < rf_min_y
                or min(other.start_y, other.end_y) - ow > rf_max_y
            ):
                continue
            pair_key = (rf.id, other.id)
            if pair_key in reported_pairs:
                continue
            d_edge = float(rf_geom.distance(line_to_geometry(other)))
            if d_edge < req_dist:
                par_len = _parallel_overlap_mil(rf, other)
                if par_len < 18.0 and d_edge > 2.0 * rf.width:
                    continue
                if par_len < 1.0 and other.net_name.strip().upper() in series_bridged_unets:
                    continue
                reported_pairs.add(pair_key)
                net_upper = other.net_name.upper()
                is_aggressor = any(kw in net_upper for kw in AGGRESSOR_KEYWORDS)
                sev = "CRITICAL" if is_aggressor else "WARNING"
                mid = ((other.start_x + other.end_x) / 2.0, (other.start_y + other.end_y) / 2.0)
                defects.append(
                    DefectItem(
                        code="CROSSTALK_3W_VIOLATION",
                        severity=sev,
                        message=(
                            f"串扰隔离不足: 邻近{'高噪声' if is_aggressor else '异网'}走线 {other.net_name} ({other.id}) "
                            f"距射频线 {rf.id} 仅 {d_edge:.1f} mil (< 3W/3H 隔离红线 {req_dist:.1f} mil)"
                        ),
                        location_mil=mid,
                        metrics={
                            "rf_line_id": rf.id,
                            "aggressor_net": other.net_name,
                            "aggressor_line_id": other.id,
                            "actual_spacing_mil": round(d_edge, 2),
                            "required_3w_3h_mil": round(req_dist, 2),
                            "is_noisy_aggressor": is_aggressor,
                        },
                    )
                )
    return defects


def _detect_missing_return_vias(
    doc: PcbDocument,
    net_name: str,
    max_return_via_dist_mil: float = 50.0,
) -> list[DefectItem]:
    """Flag any RF signal layer-transition via lacking a nearby GND return-path via (<= 50 mil)."""
    rf_vias = doc.net_vias(net_name)
    if not rf_vias:
        return []
    gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    gnd_pts = [Point(v.center_x, v.center_y) for v in gnd_vias]
    defects: list[DefectItem] = []
    for rv in rf_vias:
        rp = Point(rv.center_x, rv.center_y)
        nearest = min((rp.distance(gp) for gp in gnd_pts), default=float("inf"))
        if nearest > max_return_via_dist_mil:
            defects.append(
                DefectItem(
                    code="MISSING_RETURN_VIA",
                    severity="CRITICAL",
                    message=(
                        f"射频换层过孔 {rv.id} ({rv.center_x:.1f}, {rv.center_y:.1f}) 周围 {max_return_via_dist_mil:.0f} mil 内"
                        f"缺少伴随 GND 回流地过孔 (最近地孔距离 {nearest:.1f} mil)"
                    ),
                    location_mil=(rv.center_x, rv.center_y),
                    metrics={
                        "rf_via_id": rv.id,
                        "nearest_gnd_via_mil": round(nearest, 1) if math.isfinite(nearest) else None,
                    },
                )
            )
    return defects


def _pad_width_mil(pad: PadPrimitive) -> float:
    dp = pad.default_pad
    if isinstance(dp, dict):
        return float(max(dp.get("width", 0.0), dp.get("height", 0.0)))
    return 0.0


def _is_through_hole_pad(pad: PadPrimitive) -> bool:
    """Return True when a pad is a plated through-hole bridging Top/Inner/Bottom copper (layer 12 or drilled hole)."""
    return pad.layer_id == 12 or bool(pad.hole)


def _pad_radius_mil(pad: PadPrimitive) -> float:
    pw = _pad_width_mil(pad)
    if pw > 0.0:
        return pw / 2.0
    if isinstance(pad.hole, dict):
        hw = float(max(pad.hole.get("width", 0.0), pad.hole.get("height", 0.0)))
        if hw > 0.0:
            return hw / 2.0
    return 0.0


def _resolve_copper_pour_pad_conn_type(
    doc: PcbDocument,
    pad: PadPrimitive,
) -> tuple[str, float]:
    """Resolve EasyEDA V3 copper pour pad connection style (`DIVERGENCE`/`THERMAL` vs `DIRECT`) and spoke width."""
    # 1) Per-pad explicit override
    for k in ("padConnect", "connType", "copperConnect", "thermalConnect"):
        v = pad.raw.get(k)
        if v is not None and str(v).strip():
            sw = float(pad.raw.get("spoWidth") or pad.raw.get("spokeWidth") or 10.0)
            return str(v).strip().upper(), sw

    # 2) RULE_SELECTOR (GND net or matching pour) -> RULE ["RULE","COPPER",<ruleName>]
    copper_rules: dict[str, dict[str, Any]] = {}
    default_rule_name: str | None = None
    gnd_selected_rule: str | None = None
    for (rt, rid), rec in doc.compacted_records.items():
        if not isinstance(rec.data, dict):
            continue
        if rt == "RULE" and rid.startswith("["):
            try:
                arr = json.loads(rid)
            except json.JSONDecodeError:
                continue
            if isinstance(arr, list) and len(arr) >= 3 and str(arr[1]).upper() == "COPPER":
                rname = str(arr[2])
                copper_rules[rname] = rec.data
                if str(rec.data.get("ruleState") or "").upper() == "DEFAULT":
                    default_rule_name = rname
        elif rt == "RULE_SELECTOR" and rid.startswith("["):
            try:
                arr = json.loads(rid)
            except json.JSONDecodeError:
                continue
            if isinstance(arr, list) and len(arr) >= 2 and isinstance(arr[1], list) and len(arr[1]) >= 2:
                scope_kind, scope_val = str(arr[1][0]).upper(), str(arr[1][1])
                if scope_kind == "NET" and is_ground_net_name(scope_val):
                    rkv = rec.data.get("ruleKeyValue")
                    if isinstance(rkv, dict) and rkv.get("COPPER"):
                        gnd_selected_rule = str(rkv["COPPER"])

    chosen_name = gnd_selected_rule or default_rule_name or (next(iter(copper_rules)) if copper_rules else None)
    if chosen_name and chosen_name in copper_rules:
        ctx = copper_rules[chosen_name].get("ruleContext")
        if isinstance(ctx, dict):
            section_key = "mulPad" if _is_through_hole_pad(pad) else "sglPad"
            sec = ctx.get(section_key)
            if isinstance(sec, dict) and sec.get("isOpen", True):
                content = sec.get("content")
                if isinstance(content, list) and content:
                    # Prefer layer-specific entry matching pad.layer_id, else first entry
                    chosen_item = next(
                        (it for it in content if isinstance(it, dict) and int(it.get("layerId", -1)) == pad.layer_id),
                        content[0] if isinstance(content[0], dict) else None,
                    )
                    if isinstance(chosen_item, dict):
                        ctype = str(chosen_item.get("connType") or "").strip().upper()
                        swidth = float(chosen_item.get("spoWidth") or 10.0)
                        if ctype:
                            return ctype, swidth

    # 3) Pour-level fallback attribute (for synthetic fixtures)
    for pr in doc.pours.values():
        if not is_ground_net_name(pr.net_name):
            continue
        for k in ("padConnect", "connType"):
            v = pr.raw.get(k)
            if v is not None and str(v).strip():
                sw = float(pr.raw.get("spoWidth") or pr.raw.get("spokeWidth") or 10.0)
                return str(v).strip().upper(), sw
        if pr.raw.get("thermalRelief") is True:
            return "THERMAL", float(pr.raw.get("spokeWidth") or 10.0)

    return "", 0.0


def _detect_pad_parasitics_and_antipad(
    doc: PcbDocument,
    net_name: str,
    freq_ghz: float,
    rec_width_mil: float,
    ref_gnd_poly: Any,
    get_gnd_copper_fn: Any = None,
) -> list[DefectItem]:
    """Check shunt matching pad GND via inductance, RF GND thermal-relief spokes, and oversized RF pad anti-pads."""
    from .rf_chain import _extract_device_name, _is_rf_connector, _is_rf_transceiver

    defects: list[DefectItem] = []
    gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    th_gnd_pads = [p for p in doc.pads.values() if is_ground_net_name(p.net_name) and _is_through_hole_pad(p)]
    only_gnd_via_pts = [Point(v.center_x, v.center_y) for v in gnd_vias]
    th_gnd_pts = [Point(p.center_x, p.center_y) for p in th_gnd_pads]

    # Group expanded component pads by component prefix (world_id = f"{comp_id}{pad_elem_id}")
    comp_pads: dict[str, list[PadPrimitive]] = {}
    for comp_id in doc.components:
        matched = [p for pid, p in doc.pads.items() if pad_belongs_to_comp_id(pid, comp_id)]
        if matched:
            comp_pads[comp_id] = matched

    # 1) Shunt RF matching components (one pad on RF net, another on GND/AGND/DGND/RF_GND)
    for comp_id, pads in comp_pads.items():
        has_rf = any(p.net_name == net_name for p in pads)
        gnd_pads = [p for p in pads if is_ground_net_name(p.net_name)]
        if has_rf and gnd_pads:
            des = doc.components[comp_id].designator or comp_id[:8]
            for gp in gnd_pads:
                if _is_through_hole_pad(gp):
                    # Plated through-hole GND pad itself bridges Top & Bottom ground planes (distance = 0.0 mil)
                    continue
                pt = Point(gp.center_x, gp.center_y)
                nearest_via_mil = min((pt.distance(vp) for vp in only_gnd_via_pts), default=float("inf"))
                nearest_th_mil = min((pt.distance(tp) for tp in th_gnd_pts), default=float("inf"))
                nearest_mil = min(nearest_via_mil, nearest_th_mil)
                if nearest_mil > 40.0:
                    dist_mm = nearest_mil * MIL_TO_MM if math.isfinite(nearest_mil) else 5.0
                    # ~0.8 nH/mm typical narrow trace parasitic inductance
                    l_nh = dist_mm * 0.8
                    xl_ohm = 2.0 * math.pi * freq_ghz * l_nh
                    sev = "CRITICAL" if xl_ohm >= 5.0 else "WARNING"
                    if not gnd_vias:
                        th_clause = (
                            f"，最近插件地焊盘距离 {nearest_th_mil:.1f} mil ({nearest_th_mil * MIL_TO_MM:.2f} mm)"
                            if math.isfinite(nearest_th_mil)
                            else ""
                        )
                        msg = (
                            f"并联匹配器件 {des} 的 GND 焊盘缺少就近回流地孔（全板无 GND 过孔{th_clause}），"
                            f"寄生电感约 {l_nh:.2f} nH (@{freq_ghz}GHz 感抗 {xl_ohm:.1f}Ω)，建议就近盘边打地孔"
                        )
                        via_metric = None
                    else:
                        msg = (
                            f"并联匹配器件 {des} 的 GND 焊盘距最近地过孔达 "
                            f"{nearest_via_mil:.1f} mil ({dist_mm:.2f} mm), 寄生电感约 {l_nh:.2f} nH "
                            f"(@{freq_ghz}GHz 感抗 {xl_ohm:.1f}Ω)，建议就近盘边打地孔"
                        )
                        via_metric = round(nearest_via_mil, 1) if math.isfinite(nearest_via_mil) else None
                    defects.append(
                        DefectItem(
                            code="HIGH_GND_RETURN_INDUCTANCE",
                            severity=sev,
                            message=msg,
                            location_mil=(gp.center_x, gp.center_y),
                            metrics={
                                "component": des,
                                "nearest_gnd_via_mil": via_metric,
                                "nearest_th_gnd_pad_mil": round(nearest_th_mil, 1) if math.isfinite(nearest_th_mil) else None,
                                "board_gnd_via_count": len(gnd_vias),
                                "est_inductance_nh": round(l_nh, 2),
                                "est_reactance_ohm": round(xl_ohm, 2),
                            },
                        )
                    )

    # 1b) UPG-011b: RF IC / RF Connector GND Pad Thermal-Relief Spoke Inductance (`freq_ghz >= 1.0`)
    if freq_ghz >= 1.0 and get_gnd_copper_fn is not None:
        outer_layers = [lid for lid in (doc.copper_layer_ids() or [1, 2]) if lid in (1, 2)] or [1, 2]
        for comp_id, pads in comp_pads.items():
            comp = doc.components[comp_id]
            has_rf = any(p.net_name == net_name for p in pads)
            if not has_rf:
                continue
            dev_name = _extract_device_name(comp)
            is_rf_ic_or_conn = (
                _is_rf_connector(comp, dev_name)
                or _is_rf_transceiver(comp, dev_name)
                or len(pads) >= 4
            )
            if not is_rf_ic_or_conn:
                continue
            gnd_pads = [p for p in pads if is_ground_net_name(p.net_name)]
            if not gnd_pads:
                continue
            spoke_pins: list[str] = []
            spoke_width_mil = 10.0
            spoke_conn_type = ""
            worst_via_dist = 0.0
            first_loc: tuple[float, float] | None = None
            for gp in gnd_pads:
                ctype, sw = _resolve_copper_pour_pad_conn_type(doc, gp)
                if ctype not in ("DIVERGENCE", "THERMAL", "SPOKE"):
                    continue
                check_layers = outer_layers if _is_through_hole_pad(gp) else [gp.layer_id]
                gp_probe = Point(gp.center_x, gp.center_y).buffer(max(_pad_radius_mil(gp), 12.0) + 18.0)
                in_pour = False
                for lid in check_layers:
                    gpoly = get_gnd_copper_fn(lid)
                    if gpoly is not None and not gpoly.is_empty and gp_probe.intersects(gpoly):
                        in_pour = True
                        break
                if not in_pour:
                    continue
                pt = Point(gp.center_x, gp.center_y)
                nearest_via_mil = min((pt.distance(vp) for vp in only_gnd_via_pts), default=float("inf"))
                if nearest_via_mil > 45.0:
                    spoke_pins.append(gp.num or gp.id)
                    spoke_width_mil = sw
                    spoke_conn_type = ctype
                    if math.isfinite(nearest_via_mil):
                        worst_via_dist = max(worst_via_dist, nearest_via_mil)
                    if first_loc is None:
                        first_loc = (round(gp.center_x, 1), round(gp.center_y, 1))
            if spoke_pins:
                des = comp.designator or comp_id[:8]
                via_txt = f"{worst_via_dist:.1f} mil" if worst_via_dist > 0.0 else "无就近地过孔"
                defects.append(
                    DefectItem(
                        code="RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE",
                        severity="WARNING",
                        message=(
                            f"高频射频器件/连接器 {des} ({dev_name}) 的 GND 焊盘 {spoke_pins} 在覆铜区内采用 "
                            f"{spoke_conn_type} 花焊盘十字热连接 (线宽 {spoke_width_mil:g} mil) 且 45 mil 内无紧贴地过孔 "
                            f"(最近 GND 过孔: {via_txt})，在 {freq_ghz:g} GHz 下会引入额外寄生接地电感并劣化隔离度/相位噪声，"
                            f"建议改为全连接 (DIRECT) 并在焊盘旁就近打地过孔"
                        ),
                        location_mil=first_loc,
                        metrics={
                            "component": des,
                            "device_name": dev_name,
                            "conn_type": spoke_conn_type,
                            "spoke_width_mil": round(spoke_width_mil, 2),
                            "affected_pins": spoke_pins,
                            "nearest_gnd_via_mil": round(worst_via_dist, 1) if worst_via_dist > 0.0 else None,
                            "freq_ghz": freq_ghz,
                        },
                    )
                )

    # 2) Oversized RF SMD pad directly over solid L2 GND -> parasitic capacitance / anti-pad cutout hint
    if ref_gnd_poly is not None and not ref_gnd_poly.is_empty:
        for pad in doc.pads.values():
            if pad.net_name != net_name or _is_through_hole_pad(pad):
                continue
            pw = _pad_width_mil(pad)
            if pw >= max(1.8 * rec_width_mil, 35.0):
                pg = pad_to_geometry(pad)
                overlap = pg.intersection(ref_gnd_poly).area / max(pg.area, 1.0)
                if overlap >= 0.8:
                    defects.append(
                        DefectItem(
                            code="PAD_DISCONTINUITY_ANTIPAD",
                            severity="WARNING",
                            message=(
                                f"射频大焊盘 {pad.id} 尺寸 {pw:.1f} mil 远宽于 50Ω 线宽 ({rec_width_mil:.1f} mil) "
                                f"且下方 L2 参考地完整覆盖 ({overlap*100:.0f}%), 易产生容性突变，建议在 L2 做反焊盘挖空以 L3 作参考"
                            ),
                            location_mil=(pad.center_x, pad.center_y),
                            metrics={
                                "pad_id": pad.id,
                                "pad_width_mil": round(pw, 1),
                                "rec_width_mil": round(rec_width_mil, 2),
                                "l2_overlap_pct": round(overlap * 100.0, 1),
                            },
                        )
                    )
    return defects


def analyze_rf_pcb(
    doc: PcbDocument,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    coplanar_gap_mil: float | None = 8.0,
    z0_tolerance_pct: float = 5.0,
) -> DiagnosisReport:
    """Run complete 10-rule RF-engineer-grade electromagnetic & geometric diagnosis."""
    from .rf_chain import extract_copper_poly_segments

    resolution = resolve_stackup_with_source(doc, stackup_name)
    stackup: StackupPreset = resolution.stackup
    poly_lines, poly_arcs, poly_meta = extract_copper_poly_segments(doc, net_name)
    rf_lines = list(doc.net_lines(net_name)) + poly_lines
    rf_arcs = list(doc.net_arcs(net_name)) + poly_arcs
    rf_prims: list[LinePrimitive | ArcPrimitive] = list(rf_lines) + list(rf_arcs)
    if not rf_prims:
        raise ValueError(f"No LINE/ARC/POLY primitives found for net '{net_name}' in {doc.source_path}")

    primary_layer = rf_prims[0].layer_id
    ref_layer = _reference_layer_for(doc, primary_layer)
    gnd_copper_cache: dict[int, Any] = {}

    def _get_gnd_copper(layer_id: int) -> Any:
        if layer_id not in gnd_copper_cache:
            gnd_copper_cache[layer_id] = build_layer_any_ground_geometry(doc, layer_id)
        return gnd_copper_cache[layer_id]

    ref_gnd_poly = _get_gnd_copper(ref_layer)
    same_layer_gnd_poly = _get_gnd_copper(primary_layer)

    # Determine dominant coplanar gap from real same-layer copper (or CopperRegion-to-Track RULE / fallback)
    rule_gap_cache: dict[int, float | None] = {}

    def _eff_fallback_gap(lid: int) -> float | None:
        if coplanar_gap_mil is None:
            return None
        if lid not in rule_gap_cache:
            rg = resolve_net_track_pour_gap_mil(doc, net_name, lid)
            rule_gap_cache[lid] = rg if (rg is not None and rg > 0.5) else coplanar_gap_mil
        return rule_gap_cache[lid]

    has_same_layer_gnd = not same_layer_gnd_poly.is_empty
    sample_gaps = [
        measure_coplanar_gap_mil(pr, _get_gnd_copper(pr.layer_id), fallback_gap_mil=_eff_fallback_gap(pr.layer_id))
        for pr in rf_prims
    ]
    valid_gaps = [g for g in sample_gaps if g is not None]
    dominant_gap = (sum(valid_gaps) / len(valid_gaps)) if valid_gaps else coplanar_gap_mil
    if has_same_layer_gnd and dominant_gap is not None and dominant_gap >= 5.0 * stackup.prepreg_h_mil:
        dominant_gap = None  # Pure microstrip (same-layer GND too far away)

    rec = solve_width_for_impedance_mil(
        target_z0_ohm, stackup, coplanar_gap_mil=dominant_gap, freq_ghz=freq_ghz
    )
    max_pitch_mil = max_stitching_via_pitch_mil(freq_ghz, rec.er_eff, fraction=20.0)

    rf_pad_pts = [Point(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name == net_name]
    same_net_th_pads: list[tuple[Point, float]] = [
        (Point(p.center_x, p.center_y), _pad_radius_mil(p))
        for p in doc.pads.values()
        if p.net_name == net_name and _is_through_hole_pad(p)
    ]

    segments: list[SegmentProfile] = []
    defects: list[DefectItem] = []
    for pm in poly_meta:
        off_pads = pm.get("off_center_pad_landings") or []
        off_txt = ""
        if off_pads:
            worst_off = max(off_pads, key=lambda it: float(it.get("center_offset_mil", 0.0)))
            off_txt = (
                f"（且端点距同网焊盘中心偏移达 {worst_off['center_offset_mil']:.1f} mil > 10 mil，"
                f"存在偏心虚搭风险）"
            )
        s_pt = pm.get("start_mil") or [0.0, 0.0]
        e_pt = pm.get("end_mil") or [0.0, 0.0]
        defects.append(
            DefectItem(
                code="NON_STANDARD_COPPER_POLY_TRACK",
                severity="WARNING",
                message=(
                    f"射频网络 '{net_name}' 使用了铜层多边形 POLY ({pm['poly_id']}, L{pm['layer_id']}, 宽 {pm['width_mil']:.2f} mil, "
                    f"长 {pm['total_length_mil']:.1f} mil) 代替标准走线 LINE{off_txt}；"
                    f"建议转换为标准 LINE 铜箔导线以保证规则绑定、阻抗控制与 DRC 检查正常生效"
                ),
                location_mil=(round((s_pt[0] + e_pt[0]) / 2.0, 1), round((s_pt[1] + e_pt[1]) / 2.0, 1)),
                metrics=dict(pm),
            )
        )
    if resolution.warning:
        defects.append(
            DefectItem(
                code="STACKUP_UNSPECIFIED",
                severity="WARNING",
                message=resolution.warning,
                metrics={"source": resolution.source, "assumed_stackup": stackup.name},
            )
        )

    total_len = 0.0
    covered_len = 0.0
    weighted_z0 = 0.0
    max_err_pct = 0.0
    split_count = 0
    total_elec_deg = 0.0
    total_loss_db = 0.0

    for ln in rf_prims:
        if isinstance(ln, ArcPrimitive):
            ls = arc_to_linestring(ln)
            length = ln.length_mil
        else:
            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            length = ls.length
        if length < 1e-4:
            continue
        total_len += length
        len_mm = length * MIL_TO_MM

        # Real measured coplanar gap & true per-layer local dielectric height H on multi-layer boards
        seg_same_gnd = _get_gnd_copper(ln.layer_id)
        seg_ref_layer, seg_stackup = resolve_adjacent_reference_and_local_stackup(
            doc,
            ln.layer_id,
            stackup,
            has_gnd_on_layer_fn=lambda lid: not _get_gnd_copper(lid).is_empty,
        )
        seg_ref_gnd = _get_gnd_copper(seg_ref_layer)
        measured_g = measure_coplanar_gap_mil(ln, seg_same_gnd, fallback_gap_mil=_eff_fallback_gap(ln.layer_id))
        use_gap = measured_g if (measured_g is not None and measured_g < 5.0 * seg_stackup.prepreg_h_mil) else None

        imp = evaluate_impedance_mil(ln.width, seg_stackup, coplanar_gap_mil=use_gap, freq_ghz=freq_ghz)
        err_pct = abs(imp.z0_ohm - target_z0_ohm) / target_z0_ohm * 100.0
        seg_elec_deg = electrical_length_deg(len_mm, freq_ghz, imp.er_eff)
        seg_loss_db = imp.loss_db_per_cm * (len_mm / 10.0)

        weighted_z0 += imp.z0_ohm * length
        total_elec_deg += seg_elec_deg
        total_loss_db += seg_loss_db

        # Electrically short pin-escape exemption (< 25 mil & < 3 deg directly touching an RF pad)
        touches_pad = any(
            Point(ln.start_x, ln.start_y).distance(pp) <= 12.0 or Point(ln.end_x, ln.end_y).distance(pp) <= 12.0
            for pp in rf_pad_pts
        )
        is_short_pin_escape = length < 25.0 and seg_elec_deg < 3.0 and touches_pad
        if not is_short_pin_escape:
            max_err_pct = max(max_err_pct, err_pct)

        # Reference GND split check (exempt ONLY same-net TH pad antipad disc <= pad_radius + 15.0 mil at endpoints)
        split_segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
        if seg_ref_gnd.is_empty:
            cov_len = 0.0
            split_segs.append(((ln.start_x, ln.start_y), (ln.end_x, ln.end_y)))
        else:
            eff_ref_gnd = seg_ref_gnd
            if same_net_th_pads:
                p_start = Point(ln.start_x, ln.start_y)
                p_end = Point(ln.end_x, ln.end_y)
                for th_center, th_radius in same_net_th_pads:
                    if p_start.distance(th_center) <= th_radius + 5.0 or p_end.distance(th_center) <= th_radius + 5.0:
                        eff_ref_gnd = eff_ref_gnd.union(th_center.buffer(th_radius + 15.0))
            inter = ls.intersection(eff_ref_gnd)
            cov_ratio = (inter.length / ls.length) if ls.length > 1e-6 else 1.0
            cov_len = min(1.0, cov_ratio) * length
            uncovered = ls.difference(eff_ref_gnd)
            if not uncovered.is_empty and uncovered.length > 1.0:
                if isinstance(uncovered, LineString):
                    coords = list(uncovered.coords)
                    split_segs.append((coords[0], coords[-1]))
                elif isinstance(uncovered, MultiLineString):
                    for part in uncovered.geoms:
                        if part.length > 1.0:
                            coords = list(part.coords)
                            split_segs.append((coords[0], coords[-1]))

        covered_len += cov_len
        cov_pct = min(100.0, (cov_len / length) * 100.0)
        if split_segs:
            split_count += len(split_segs)
            for s0, s1 in split_segs:
                mid = ((s0[0] + s1[0]) / 2.0, (s0[1] + s1[1]) / 2.0)
                defects.append(
                    DefectItem(
                        code="REF_GND_SPLIT",
                        severity="CRITICAL",
                        message=(
                            f"线段 {ln.id} 在参考层 L{seg_ref_layer} 上发生参考地跨分割 "
                            f"(未覆盖长度 {math.hypot(s1[0]-s0[0], s1[1]-s0[1]):.1f} mil)"
                        ),
                        location_mil=mid,
                        metrics={"line_id": ln.id, "ref_layer": seg_ref_layer, "coverage_pct": round(cov_pct, 1)},
                    )
                )

        if err_pct > z0_tolerance_pct and not is_short_pin_escape:
            mid = ((ln.start_x + ln.end_x) / 2.0, (ln.start_y + ln.end_y) / 2.0)
            defects.append(
                DefectItem(
                    code="IMPEDANCE_MISMATCH",
                    severity="CRITICAL",
                    message=(
                        f"线段 {ln.id} ({imp.mode.upper()}) 宽度 {ln.width:.2f} mil -> 阻抗 {imp.z0_ohm:.1f}Ω "
                        f"(偏差 {err_pct:.1f}% > {z0_tolerance_pct}%, 推荐线宽 {rec.width_mil:.2f} mil)"
                    ),
                    location_mil=mid,
                    metrics={
                        "line_id": ln.id,
                        "mode": imp.mode,
                        "measured_gap_mil": use_gap,
                        "current_width_mil": round(ln.width, 2),
                        "current_z0_ohm": round(imp.z0_ohm, 2),
                        "target_width_mil": round(rec.width_mil, 2),
                        "error_pct": round(err_pct, 2),
                    },
                )
            )

        segments.append(
            SegmentProfile(
                line_id=ln.id,
                layer_id=ln.layer_id,
                start=(ln.start_x, ln.start_y),
                end=(ln.end_x, ln.end_y),
                length_mil=round(length, 2),
                width_mil=round(ln.width, 2),
                mode=imp.mode,
                measured_gap_mil=use_gap,
                z0_ohm=round(imp.z0_ohm, 2),
                z0_error_pct=round(err_pct, 2),
                electrical_length_deg=round(seg_elec_deg, 2),
                loss_db=round(seg_loss_db, 4),
                ref_gnd_covered_pct=round(cov_pct, 2),
                split_segments=split_segs,
            )
        )

    # 3. Sharp 90-degree corners
    corners = detect_sharp_corners(rf_lines)
    for c in corners:
        defects.append(
            DefectItem(
                code="SHARP_CORNER_90",
                severity="WARNING",
                message=f"射频走线在 ({c.vertex[0]:.1f}, {c.vertex[1]:.1f}) mil 处存在 {c.interior_angle_deg}° 锐角/直角拐弯，建议改为 45° 倒角或圆弧",
                location_mil=c.vertex,
                metrics={"line_a": c.line_a_id, "line_b": c.line_b_id, "angle_deg": c.interior_angle_deg},
            )
        )

    # 4. UPG-012a: GND stitching via coverage audit (lambda_g / 20) — unified unobstructed CPWG lateral corridor
    # Count ALL GND vias (NORMAL or SUTURE) inside the unobstructed CPWG lateral corridor consistently
    # for BOTH `stitching_via_count` and `stitching_coverage_pct` (never counting THT pins as stitching vias!).
    gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    rf_seg_entries: list[tuple[LinePrimitive | ArcPrimitive, LineString]] = []
    for ln in rf_prims:
        ls = arc_to_linestring(ln) if isinstance(ln, ArcPrimitive) else LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        rf_seg_entries.append((ln, ls))

    foreign_traces_by_layer: dict[int, list[tuple[LineString, tuple[float, float, float, float]]]] = {}
    rf_layers_used = {ln.layer_id for ln, _ in rf_seg_entries}
    for other in doc.lines.values():
        if other.layer_id not in rf_layers_used:
            continue
        if other.net_name == net_name or not other.net_name or is_ground_net_name(other.net_name):
            continue
        ols = LineString([(other.start_x, other.start_y), (other.end_x, other.end_y)])
        foreign_traces_by_layer.setdefault(other.layer_id, []).append((ols, ols.bounds))
    for oarc in doc.arcs.values():
        if oarc.layer_id not in rf_layers_used:
            continue
        if oarc.net_name == net_name or not oarc.net_name or is_ground_net_name(oarc.net_name):
            continue
        ols = arc_to_linestring(oarc)
        foreign_traces_by_layer.setdefault(oarc.layer_id, []).append((ols, ols.bounds))

    def _ray_unobstructed(layer_id: int, p0: tuple[float, float], p1: tuple[float, float]) -> bool:
        ft_list = foreign_traces_by_layer.get(layer_id)
        if not ft_list:
            return True
        ray = LineString([p0, p1])
        rx0, ry0, rx1, ry1 = ray.bounds
        for ols, (ox0, oy0, ox1, oy1) in ft_list:
            if ox1 < rx0 or ox0 > rx1 or oy1 < ry0 or oy0 > ry1:
                continue
            if ray.intersects(ols):
                return False
        return True

    eff_gap_for_corridor = dominant_gap if dominant_gap is not None else 8.0
    corridor_via_ids: set[str] = set()
    for ln, ls in rf_seg_entries:
        if ls.length < 1e-4:
            continue
        corridor_r = ln.width / 2.0 + eff_gap_for_corridor + 65.0
        for v in gnd_vias:
            vp = Point(v.center_x, v.center_y)
            if vp.distance(ls) > corridor_r:
                continue
            np_ls = ls.interpolate(ls.project(vp))
            if _ray_unobstructed(ln.layer_id, (np_ls.x, np_ls.y), (v.center_x, v.center_y)):
                corridor_via_ids.add(v.id)

    corridor_gnd_vias = [v for v in gnd_vias if v.id in corridor_via_ids]
    corridor_via_pts = [(v, Point(v.center_x, v.center_y)) for v in corridor_gnd_vias]
    stitching_count = len(corridor_gnd_vias)
    suture_count = sum(1 for v in corridor_gnd_vias if v.is_stitching)

    sample_total = 0
    sample_covered = 0
    search_radius = max_pitch_mil * 1.05
    step = max(max_pitch_mil * 0.5, 40.0)
    for ln, ls in rf_seg_entries:
        if ls.length < 30.0:
            continue
        offset = ln.width / 2.0 + eff_gap_for_corridor + 15.0
        n_steps = max(1, int(ls.length / step))
        for k in range(n_steps + 1):
            d = min(k * step, ls.length)
            pt = ls.interpolate(d)
            d_prev = max(0.0, d - 2.0)
            d_next = min(ls.length, d + 2.0)
            p_prev = ls.interpolate(d_prev)
            p_next = ls.interpolate(d_next)
            seg_d = math.hypot(p_next.x - p_prev.x, p_next.y - p_prev.y)
            if seg_d < 1e-6:
                continue
            dx = (p_next.x - p_prev.x) / seg_d
            dy = (p_next.y - p_prev.y) / seg_d
            nx, ny = -dy, dx
            for side in (-1.0, 1.0):
                probe = Point(pt.x + side * offset * nx, pt.y + side * offset * ny)
                sample_total += 1
                covered = False
                for v, vp in corridor_via_pts:
                    if probe.distance(vp) > search_radius:
                        continue
                    # Require via to sit on the probed side of the RF trace and remain unobstructed
                    side_proj = (v.center_x - pt.x) * (side * nx) + (v.center_y - pt.y) * (side * ny)
                    if side_proj < -5.0:
                        continue
                    if _ray_unobstructed(ln.layer_id, (pt.x, pt.y), (v.center_x, v.center_y)):
                        covered = True
                        break
                if covered:
                    sample_covered += 1

    stitch_cov_pct = (sample_covered / sample_total * 100.0) if sample_total > 0 else (0.0 if (total_len >= 30.0 and stitching_count == 0) else 100.0)
    if stitch_cov_pct < 90.0:
        defects.append(
            DefectItem(
                code="LOW_VIA_STITCHING",
                severity="WARNING",
                message=(
                    f"射频走线两侧 GND 缝合过孔覆盖率仅 {stitch_cov_pct:.1f}% (< 90%，有效走廊内 GND 过孔 {stitching_count} 颗)，"
                    f"{freq_ghz} GHz 下建议最大过孔间距 <= {max_pitch_mil:.1f} mil ({max_pitch_mil * MIL_TO_MM:.2f} mm)"
                ),
                metrics={
                    "coverage_pct": round(stitch_cov_pct, 1),
                    "existing_stitching_vias": stitching_count,
                    "suture_via_count": suture_count,
                    "max_pitch_mil": round(max_pitch_mil, 1),
                },
            )
        )

    # 5. Antenna Keepout Region audit
    ant_rect = detect_antenna_zone(doc)
    has_keepout = True
    if ant_rect is not None:
        ant_box = box(ant_rect[0], ant_rect[1], ant_rect[0] + ant_rect[2], ant_rect[1] + ant_rect[3])
        has_keepout = False
        for rg in doc.regions.values():
            if rg.prohibits_copper_or_plane:
                rg_poly = parse_complex_polygon(rg.path)
                if rg_poly is not None and rg_poly.intersects(ant_box):
                    overlap_ratio = rg_poly.intersection(ant_box).area / max(ant_box.area, 1.0)
                    if overlap_ratio >= 0.5:
                        has_keepout = True
                        break
        if not has_keepout:
            defects.append(
                DefectItem(
                    code="MISSING_ANT_KEEPOUT",
                    severity="CRITICAL",
                    message="天线辐射区域缺少禁止覆铜/禁止内电层 REGION 净空区，易导致天线失谐和效率骤降",
                    location_mil=(ant_rect[0] + ant_rect[2] / 2.0, ant_rect[1] + ant_rect[3] / 2.0),
                    metrics={"recommended_rect_mil": list(ant_rect)},
                )
            )

    # 5b. Onboard PCB-antenna module keepout audit (e.g., ESP32-S3-WROOM-1)
    mod_ant_defects = audit_module_antenna_keepouts(doc)
    if mod_ant_defects:
        has_keepout = False
        defects.extend(mod_ant_defects)

    # 7. 3W / 3H Crosstalk isolation audit
    crosstalk_defects = _detect_crosstalk_3w(doc, rf_lines, net_name, stackup, dominant_gap_mil=dominant_gap)
    defects.extend(crosstalk_defects)

    # 8. Open-circuited RF Stub audit
    stub_defects = _detect_rf_stubs(doc, rf_lines, net_name, rec.er_eff, freq_ghz, rf_arcs=rf_arcs)
    defects.extend(stub_defects)

    # 9. Layer-transition return-path via audit
    return_via_defects = _detect_missing_return_vias(doc, net_name)
    defects.extend(return_via_defects)

    # 10. Shunt matching pad GND inductance, RF thermal-spoke inductance & oversized pad anti-pad cutout audit
    pad_defects = _detect_pad_parasitics_and_antipad(
        doc, net_name, freq_ghz, rec.width_mil, ref_gnd_poly, get_gnd_copper_fn=_get_gnd_copper
    )
    defects.extend(pad_defects)

    # 11. Board-edge RF radiation & edge GND shielding via fence audit
    from .pi_emc import check_board_edge_radiation
    from .rlc_audit import audit_rf_net_rlc

    edge_issues = check_board_edge_radiation(doc, target_nets={net_name})
    edge_defects = [
        DefectItem(
            code=ei.code,
            severity=ei.severity,
            message=ei.message,
            location_mil=ei.location_mil,
            metrics=ei.metrics,
        )
        for ei in edge_issues
    ]
    defects.extend(edge_defects)

    # 12. RF matching & DC-block R/L/C value reactance & ABCD matrix audit
    rlc_rf_issues, _ = audit_rf_net_rlc(doc, {net_name}, freq_ghz=freq_ghz)
    rlc_rf_defects = [
        DefectItem(
            code=ri.code,
            severity=ri.severity,
            message=ri.message,
            location_mil=ri.location_mil,
            metrics=ri.metrics,
        )
        for ri in rlc_rf_issues
    ]
    defects.extend(rlc_rf_defects)

    avg_z0 = weighted_z0 / total_len if total_len > 0 else 0.0
    ref_cov_pct = (covered_len / total_len * 100.0) if total_len > 0 else 0.0

    # Composite RF Health Score (0-100)
    score = 100.0
    score -= min(30.0, max_err_pct * 0.65)
    score -= min(20.0, (100.0 - ref_cov_pct) * 0.7)
    score -= min(12.0, len(corners) * 6.0)
    score -= min(12.0, max(0.0, 90.0 - stitch_cov_pct) * 0.16)
    if not has_keepout:
        score -= 10.0
    score -= min(10.0, len(crosstalk_defects) * 5.0)
    score -= min(10.0, len(stub_defects) * 8.0)
    score -= min(10.0, len(return_via_defects) * 8.0)
    shunt_ind_count = sum(1 for d in pad_defects if d.code == "HIGH_GND_RETURN_INDUCTANCE")
    score -= min(10.0, shunt_ind_count * 6.0)
    score -= min(10.0, len(edge_defects) * 5.0)
    score -= min(15.0, len(rlc_rf_defects) * 8.0)
    health_score = max(0, min(100, int(round(score))))

    return DiagnosisReport(
        project_name=doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        z0_tolerance_pct=z0_tolerance_pct,
        stackup_name=stackup.name,
        stackup_source=resolution.source,
        stackup_description=stackup.description,
        recommended_width_mil=round(rec.width_mil, 2),
        recommended_width_mm=round(rec.width_mm, 4),
        recommended_mode=rec.mode,
        max_via_pitch_mil=round(max_pitch_mil, 2),
        max_via_pitch_mm=round(max_pitch_mil * MIL_TO_MM, 3),
        total_rf_length_mil=round(total_len, 2),
        total_electrical_length_deg=round(total_elec_deg, 1),
        estimated_total_loss_db=round(total_loss_db, 3),
        avg_z0_ohm=round(avg_z0, 2),
        max_z0_error_pct=round(max_err_pct, 2),
        ref_gnd_coverage_pct=round(ref_cov_pct, 2),
        split_count=split_count,
        sharp_corner_count=len(corners),
        stitching_via_count=stitching_count,
        stitching_coverage_pct=round(stitch_cov_pct, 1),
        has_antenna_keepout=has_keepout,
        crosstalk_violation_count=len(crosstalk_defects),
        stub_count=len(stub_defects),
        missing_return_via_count=len(return_via_defects),
        pad_parasitic_warning_count=len(pad_defects),
        health_score=health_score,
        edge_radiation_count=len(edge_defects),
        suture_via_count=suture_count,
        segments=segments,
        corners=corners,
        defects=defects,
    )
