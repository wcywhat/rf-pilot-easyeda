"""Steady-State IC Junction Temperature (T_J) Thermal Physics & 3D MCAD / Daughterboard Overhang Engine.

1. Steady-State IC Junction Temperature Audit (`audit_board_thermals` -> `THERMAL_RUNAWAY_RISK`)
2. Mechanical Anchor Lock (`detect_mechanical_anchors`, `verify_mechanical_anchors_preserved` -> `MECHANICAL_ANCHOR_SHIFTED`)
3. 3D Component Z-Height Envelope (`estimate_component_z_height_mm`, `audit_z_height_limits` -> `MCAD_Z_HEIGHT_EXCEEDED`)
4. 3D Daughterboard / Plug-In Overhangs & Corridors (`infer_mating_overhang_envelopes`, `check_mating_overhang_collisions`,
   `evaluate_candidate_mating_placement` -> `MCAD_MATING_OVERHANG_COLLISION`, `UI_ACTUATION_BLOCKED_BY_OVERHANG`, `MCAD_CONNECTOR_MATING_BLOCKED`)
5. Dual-View Visual Reports (`render_thermal_mcad_svg_html`, `render_thermal_mcad_png`)
"""

from __future__ import annotations

import html
import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from PIL import Image, ImageDraw, ImageFont
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import polygonize, unary_union

from rf_pilot.eprj3.geometry import (
    _sample_arc, build_layer_any_ground_geometry, build_layer_copper_geometry,
    is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon,
)
from rf_pilot.eprj3.parser import (
    MIL_TO_MM, MM_TO_MIL, ComponentPrimitive, PadPrimitive, PcbDocument,
    find_epcb2_files, pad_belongs_to_comp_id, parse_epcb2,
)
from .analyzer import PCB_ANTENNA_MODULE_KEYWORDS, detect_antenna_zone
from .ir_drop import is_positive_power_rail
from .pmic_audit import (
    _NON_REGULATOR_BIG_IC_RE, _PMIC_NAME_RE, _build_comp_maps, _comp_search_text,
    _discover_inductor_coupled_rails, _infer_effective_rail_voltage, estimate_component_body_polygon,
)
from .power_isolation_audit import classify_power_switch_thermal_devices
from .rf_chain import _extract_device_name
from .rlc_audit import classify_component_role, is_component_dnp, parse_resistance_ohm

MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM
THERMAL_SPREAD_RADIUS_MM = 15.0
THERMAL_SPREAD_RADIUS_MIL = THERMAL_SPREAD_RADIUS_MM * MM_TO_MIL
THERMAL_VIA_MARGIN_MIL = 120.0


@dataclass
class ThermalMcadIssue:
    code: str
    severity: str
    confidence: str
    category: str
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ComponentThermalProfile:
    comp_id: str
    designator: str
    part_name: str
    regulator_kind: str
    package_family: str
    layer_id: int
    center_xy: tuple[float, float]
    vin_net: str
    vout_net: str
    vin_v: float
    vout_v: float
    i_load_avg_ma: float
    load_source: str
    iq_ma: float
    p_diss_w: float
    theta_ja_min_pad_c_per_w: float
    theta_ja_floor_c_per_w: float
    theta_jc_c_per_w: float
    theta_ja_eff_c_per_w: float
    outer_cu_area_mm2: float
    inner_cu_area_mm2: float
    thermal_via_count: int
    ambient_temp_c: float
    tj_c: float
    tj_max_c: float
    margin_c: float
    severity: str | None = None
    load_breakdown_ma: dict[str, float] = field(default_factory=dict)
    remedies: list[dict[str, Any]] = field(default_factory=list)
    vin_assumed: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ThermalAuditReport:
    ambient_temp_c: float
    tj_warn_c: float
    tj_max_c: float
    power_components_evaluated: int
    peak_tj_c: float
    peak_designator: str
    total_power_diss_w: float
    critical_count: int
    warning_count: int
    passed: bool
    profiles: list[ComponentThermalProfile] = field(default_factory=list)
    issues: list[ThermalMcadIssue] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class MechanicalAnchor:
    comp_id: str
    designator: str
    anchor_kind: str
    part_name: str
    layer_id: int
    x_mil: float
    y_mil: float
    angle_deg: float
    edge_distance_mil: float | None
    bbox_mil: tuple[float, float, float, float]
    locked_reason: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ComponentZHeightProfile:
    comp_id: str
    designator: str
    part_name: str
    package_tag: str
    side: str
    layer_id: int
    z_height_mm: float
    height_source: str
    bbox_mil: tuple[float, float, float, float]
    center_xy: tuple[float, float]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class MatingOverhangEnvelope:
    comp_id: str
    designator: str
    module_kind: str
    part_name: str
    side: str
    layer_id: int
    header_xy_mil: tuple[float, float]
    header_angle_deg: float
    overhang_direction_deg: float
    under_clearance_z_mm: float
    top_z_mm: float
    overhang_bbox_mil: tuple[float, float, float, float]
    overhang_polygon: Polygon = field(repr=False)
    blocks_top_actuation: bool = True

    def to_dict(self) -> dict[str, Any]:
        verts = [(round(float(x), 2), round(float(y), 2)) for x, y in self.overhang_polygon.exterior.coords] if (self.overhang_polygon and not self.overhang_polygon.is_empty) else []
        d = {k: v for k, v in self.__dict__.items() if k != "overhang_polygon"}
        d["overhang_vertices_mil"] = verts
        return d


@dataclass
class ThermalMcadReport:
    project_name: str
    thermal: ThermalAuditReport
    mechanical_anchors: list[MechanicalAnchor] = field(default_factory=list)
    z_height_profiles: list[ComponentZHeightProfile] = field(default_factory=list)
    max_top_z_actual_mm: float = 0.0
    max_bottom_z_actual_mm: float = 0.0
    mating_envelopes: list[MatingOverhangEnvelope] = field(default_factory=list)
    issues: list[ThermalMcadIssue] = field(default_factory=list)
    critical_count: int = 0
    warning_count: int = 0
    passed: bool = True

    def to_dict(self) -> dict[str, Any]:
        heuristic_loads = sum(1 for p in self.thermal.profiles if p.load_source != "user_override")
        override_loads = sum(1 for p in self.thermal.profiles if p.load_source == "user_override")
        inferred_z = sum(1 for z in self.z_height_profiles if str(z.height_source) != "explicit_attr")
        return {
            "project_name": self.project_name, "thermal": self.thermal.to_dict(),
            "mechanical_anchors": [a.to_dict() for a in self.mechanical_anchors],
            "z_height_profiles": [z.to_dict() for z in self.z_height_profiles],
            "max_top_z_actual_mm": self.max_top_z_actual_mm, "max_bottom_z_actual_mm": self.max_bottom_z_actual_mm,
            "mating_envelopes": [m.to_dict() for m in self.mating_envelopes],
            "issues": [i.to_dict() for i in self.issues],
            "critical_count": self.critical_count, "warning_count": self.warning_count, "passed": self.passed,
            "model_transparency": {
                "measured_geometry": {
                    "power_ics_evaluated": self.thermal.power_components_evaluated,
                    "outer_cu_areas_mm2": {p.designator: round(p.outer_cu_area_mm2, 1) for p in self.thermal.profiles},
                    "inner_cu_areas_mm2": {p.designator: round(p.inner_cu_area_mm2, 1) for p in self.thermal.profiles},
                    "thermal_via_counts": {p.designator: p.thermal_via_count for p in self.thermal.profiles},
                    "mechanical_anchors_detected": len(self.mechanical_anchors),
                    "mating_overhangs_evaluated": len(self.mating_envelopes),
                },
                "assumed_parameters": {
                    "ambient_temp_c": self.thermal.ambient_temp_c,
                    "tj_warn_c": self.thermal.tj_warn_c,
                    "tj_max_c": self.thermal.tj_max_c,
                    "convection_model": "natural_convection_still_air_analytical",
                    "package_theta_ja_model": "Empirical JEDEC-style package R_theta_JA(A_cu, N_via) with copper spreading & thermal via parallel reduction",
                    "heuristic_load_ic_count": heuristic_loads,
                    "user_override_load_ic_count": override_loads,
                    "inferred_z_height_parts_count": inferred_z,
                    "assumed_vin_regulators": {
                        p.designator: {"vin_net": p.vin_net, "assumed_vin_v": p.vin_v}
                        for p in self.thermal.profiles
                        if p.vin_assumed
                    },
                    "model_boundary": "Steady-state single-board copper+via thermal resistance estimate; does not model forced airflow or 3D heatsink CFD.",
                },
                "override_hints": [
                    "Pass `rail_load_overrides_ma={'3V3': 350}` to replace heuristic IC load currents.",
                    "Pass `ambient_temp_c` for elevated enclosure ambient temperatures.",
                    "Pass `max_top_z_mm` / `max_bottom_z_mm` and `explicit_mating_envelopes` for exact enclosure CAD.",
                ],
            },
        }


# ---------------------------------------------------------------------------
# Shared Board Outline & Copper Geometry Helpers
# ---------------------------------------------------------------------------

def _build_board_outline_geometry(doc: PcbDocument) -> tuple[Polygon | None, BaseGeometry | None]:
    segs: list[LineString] = []
    xs: list[float] = []
    ys: list[float] = []
    for ln in doc.board_outline:
        if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 0.05:
            segs.append(LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]))
            xs.extend([ln.start_x, ln.end_x])
            ys.extend([ln.start_y, ln.end_y])
    for (rt, _), rec in doc.compacted_records.items():
        if rt == "ARC" and isinstance(rec.data, dict) and int(rec.data.get("layerId", 0)) == 11:
            sx, sy, ex, ey = float(rec.data.get("startX", 0.0)), float(rec.data.get("startY", 0.0)), float(rec.data.get("endX", 0.0)), float(rec.data.get("endY", 0.0))
            pts = [(sx, sy)] + _sample_arc(sx, sy, ex, ey, float(rec.data.get("angle", 0.0)), segments=12)
            if len(pts) >= 2:
                segs.append(LineString(pts))
                xs.extend(p[0] for p in pts)
                ys.extend(p[1] for p in pts)
    if not segs or not xs or not ys:
        return None, None
    bx0, by0, bx1, by1 = min(xs), min(ys), max(xs), max(ys)
    if (bx1 - bx0) < 80.0 or (by1 - by0) < 80.0:
        return None, None
    boundary = unary_union(segs)
    if polys := list(polygonize(boundary)):
        biggest = max(polys, key=lambda p: p.area)
        if biggest.area >= 0.45 * (bx1 - bx0) * (by1 - by0):
            return biggest, boundary
    hull = boundary.convex_hull
    return (hull if isinstance(hull, Polygon) and hull.area > 1000.0 else box(bx0, by0, bx1, by1)), boundary


def _extract_connected_touching_area_mm2(copper_geom: BaseGeometry, seed_geom: BaseGeometry, clip_window: BaseGeometry) -> float:
    if copper_geom is None or copper_geom.is_empty:
        return 0.0
    clipped = copper_geom.intersection(clip_window)
    if clipped.is_empty:
        return 0.0
    probe = seed_geom.buffer(10.0)
    if isinstance(clipped, Polygon):
        return (clipped.area * MIL2_TO_MM2) if clipped.intersects(probe) else 0.0
    return sum(g.area for g in getattr(clipped, "geoms", ()) if isinstance(g, Polygon) and not g.is_empty and g.intersects(probe)) * MIL2_TO_MM2


# ---------------------------------------------------------------------------
# 1. Steady-State IC Junction Temperature (T_J) Thermal Physics Engine
# ---------------------------------------------------------------------------

_SHUNT_REF_EXCLUDE_RE = re.compile(r"(?:^|[^A-Z0-9])(?:TL431|TLV431|CJ431|AZ431|LM4040|REF30|REF50|ADR3|ADR4|MCP15)(?:[^A-Z0-9]|$)", re.IGNORECASE)
_LDO_FAMILY_RE = re.compile(r"(?:AMS1117|LM1117|TLV1117|LD1117|NCP1117|AZ1117|SPX1117|LM317|LM337|78M05|78L05|L7805|LM7805|CJ78|MC78|7805|7809|7812|7905|7912|ME6211|ME6206|ME6209|XC6206|XC6210|XC6220|RT9013|RT9193|AP2112|AP2114|AP73|HT7333|HT7533|HT7350|SGM20|TLV7[0-6]|LP2985|LP3985|LP5907|MIC52|MIC55|MCP17|TPS7[A0-9]|LT176|LT196|LT304|ADP71|WL28|BL919|TP5108|HE9073|MD53|CE62)", re.IGNORECASE)
_BIPOLAR_HIGH_IQ_LDO_RE = re.compile(r"(?:1117|LM317|LM337|78M|78L|L78|LM78|CJ78|MC78|7805|7809|7812|7905|7912)", re.IGNORECASE)
_DCDC_FAMILY_RE = re.compile(r"(?:TPS54|TPS56|TPS61|TPS62|TPS63|MP1584|MP14|MP22|MP23|MP24|MPM3515|MPM36|SY80|SY81|SY82|SY72|MT2492|MT3608|SX1308|LM2596|LM2576|XL4015|XL4005|XL6009|XL1509|TCS4525|TCS4526|ADP5071|ADP5070|SCT2|JW5[023]|AOZ12|RT80|RT62|ETA[38]|TLV62|LMR14|LMR33|RY8|TMI3|STI34|FP62)", re.IGNORECASE)
_ASYNC_DCDC_RE = re.compile(r"(?:MP1584|LM2596|LM2576|XL4015|XL4005|XL6009|XL1509|MT3608|SX1308|ADP5071|ADP5070|TPS5430(?:[^2]|$)|TPS5450|MC34063)", re.IGNORECASE)
_BOOST_DCDC_RE = re.compile(r"(?:MT3608|SX1308|XL6009|TPS61|SY72|ADP5071|ADP5070|FP62|BOOST|STEP[-_]?UP)", re.IGNORECASE)
_EXTERNAL_CONTROLLER_EXCLUDE_RE = re.compile(r"(?:RT3628|ISL958|NCP81|MP29|IR35|UCC28|UC384|TL494|SG3525)", re.IGNORECASE)
_ATX_OR_EXT_MAIN_CONN_RE = re.compile(r"(?:ATX|24PIN|PWR_24|PCIE_PWR|CPU_PWR|8PIN_PWR)", re.IGNORECASE)

_THERMAL_PKG_RULES: tuple[tuple[tuple[str, ...], str, float, float, float, float], ...] = (
    (("TO-247", "TO247", "TO-264", "TO-3P"), "TO-247 / TO-264", 40.0, 18.0, 2.5, 1.30),
    (("TO-263", "TO263", "D2PAK", "DDPAK"), "TO-263 / D2PAK", 42.0, 20.0, 4.0, 1.35),
    (("TO-252", "TO252", "DPAK", "D-PAK"), "TO-252 / DPAK", 55.0, 28.0, 6.0, 1.25),
    (("TO-220", "TO220"), "TO-220", 50.0, 24.0, 3.5, 1.20),
    (("LFPAK", "SO-8FL", "SO8FL", "POWERPAK", "DIRECTFET", "TDSON", "TOLL"), "LFPAK / PowerPAK", 48.0, 24.0, 5.0, 1.30),
    (("SOT-223", "SOT223"), "SOT-223", 85.0, 45.0, 15.0, 1.00),
    (("SOT-89", "SOT89"), "SOT-89", 115.0, 68.0, 28.0, 0.72),
    (("WLCSP", "DSBGA", "BGA", "_WT"), "QFN-EP <=4mm", 52.0, 30.0, 8.0, 1.10),
    (("ESOP", "HSOP", "HSSOP", "HTSSOP", "PSOP", "SOIC-8-EP", "SOP-8-EP", "SOP8-EP", "EPAD", "-EP", "_EP", "MP1584"), "ESOP-8 / SOIC-8-EP", 55.0, 32.0, 10.0, 1.25),
    (("SOIC-8", "SOP-8", "SO-8", "SOP8", "SOIC8", "MSOP", "TSSOP"), "SOIC-8", 115.0, 75.0, 35.0, 0.55),
    (("DO-214AB", "SMC"), "SMC / DO-214AB", 78.0, 46.0, 14.0, 0.85),
    (("DO-214AA", "SMB"), "SMB / DO-214AA", 95.0, 55.0, 18.0, 0.75),
    (("DO-214AC", "SMA"), "SMA / DO-214AC", 110.0, 65.0, 22.0, 0.68),
    (("SOD-123", "SOD123", "SOD-323", "SOD323"), "SOD-123", 180.0, 115.0, 48.0, 0.35),
    (("SOT-23", "SOT23", "SOT-25", "SOT25", "SOT-26", "SOT26", "SOT-353", "SOT-363", "SC-70", "TSOT"), "SOT-23", 195.0, 125.0, 55.0, 0.30),
)


def classify_thermal_package(comp: ComponentPrimitive, doc: PcbDocument | None = None) -> tuple[str, float, float, float, float]:
    """Return `(package_family, theta_ja_min_pad, theta_ja_floor, theta_jc, spread_factor)` in °C/W."""
    txt = f"{_comp_search_text(comp)} {comp.attrs.get('Supplier Footprint', '')} {comp.attrs.get('Package', '')}".upper()
    if _PMIC_NAME_RE.search(txt) or any(k in txt for k in ("QFN", "DFN", "VQFN", "WQFN", "UQFN", "LFCSP", "LGA")):
        max_mm = max((float(m.group(1)) for m in re.finditer(r"[LW](\d+(?:\.\d+)?)", txt)), default=0.0)
        for m2 in re.finditer(r"(\d+(?:\.\d+)?)\s*[X×*]\s*(\d+(?:\.\d+)?)", txt):
            v1, v2 = float(m2.group(1)), float(m2.group(2))
            if 1.5 <= v1 <= 20.0 and 1.5 <= v2 <= 20.0:
                max_mm = max(max_mm, v1, v2)
        if doc is not None and max_mm == 0.0:
            bx0, by0, bx1, by1 = estimate_component_body_polygon(doc, comp)[0].bounds
            max_mm = max(bx1 - bx0, by1 - by0) * MIL_TO_MM
        return ("QFN-EP >=5mm", 38.0, 22.0, 5.0, 1.40) if (_PMIC_NAME_RE.search(txt) or max_mm >= 4.8) else ("QFN-EP <=4mm", 52.0, 30.0, 8.0, 1.20)
    if "1117" in txt and not any(k in txt for k in ("SOT-89", "SOT89", "SOT-23", "TO-252", "TO-263")):
        return ("SOT-223", 85.0, 45.0, 15.0, 1.00)
    for keys, fam, tmin, tfl, tjc, sk in _THERMAL_PKG_RULES:
        if any(k in txt for k in keys):
            return (fam, tmin, tfl, tjc, sk)
    if doc is not None and 3 <= len(doc.component_pin_nets.get(comp.id, {})) <= 6:
        bx0, by0, bx1, by1 = estimate_component_body_polygon(doc, comp)[0].bounds
        if max(bx1 - bx0, by1 - by0) * MIL_TO_MM <= 3.3:
            return ("SOT-23", 195.0, 125.0, 55.0, 0.30)
    return ("SMD-Generic", 95.0, 55.0, 20.0, 0.75)


def compute_effective_theta_ja(
    theta_ja_min_pad: float, theta_ja_floor: float, outer_cu_mm2: float,
    thermal_via_count: int, inner_cu_mm2: float, *, spread_factor: float = 1.0,
) -> float:
    base_g = 1.0 / max(float(theta_ja_min_pad), 1.0)
    g_cu = float(spread_factor) * 0.00042 * math.sqrt(max(0.0, float(outer_cu_mm2) - 12.0))
    g_vias = 0.0
    if thermal_via_count > 0 and inner_cu_mm2 > 5.0:
        gv, gp = float(thermal_via_count) * 0.0038, 0.00058 * math.sqrt(float(inner_cu_mm2))
        g_vias = float(spread_factor) * (gv * gp) / max(gv + gp, 1e-9)
    return round(max(float(theta_ja_floor), min(float(theta_ja_min_pad), 1.0 / (base_g + g_cu + g_vias))), 2)


def measure_thermal_copper_and_vias(
    doc: PcbDocument, comp: ComponentPrimitive, tab_nets: list[str], *,
    pad_to_comp: dict[str, str] | None = None, comp_pads: dict[str, list[PadPrimitive]] | None = None,
    radius_mm: float = THERMAL_SPREAD_RADIUS_MM, via_margin_mil: float = THERMAL_VIA_MARGIN_MIL,
) -> tuple[float, float, int]:
    clean_nets: list[str] = []
    seen_u: set[str] = set()
    for n in tab_nets:
        if (s := (n or "").strip()) and s.upper() not in seen_u:
            seen_u.add(s.upper())
            clean_nets.append(s)
    if not clean_nets:
        clean_nets, seen_u = ["GND"], {"GND"}

    body_poly = estimate_component_body_polygon(doc, comp, pad_to_comp=pad_to_comp, comp_pads=comp_pads)[0]
    window = Point(body_poly.centroid.x, body_poly.centroid.y).buffer(max(float(radius_mm), 1.0) * MM_TO_MIL, quad_segs=24)
    pads_here = comp_pads.get(comp.id, []) if comp_pads is not None else ([p for pid, p in doc.pads.items() if pad_to_comp.get(pid) == comp.id] if pad_to_comp is not None else [p for pid, p in doc.pads.items() if pad_belongs_to_comp_id(pid, comp.id)])
    mount_layer = comp.layer_id if comp.layer_id in (1, 2) else 1
    other_layers = [lid for lid in (doc.copper_layer_ids() or [1, 2]) if lid != mount_layer]
    wx0, wy0, wx1, wy1 = window.bounds

    outer_area_mm2 = 0.0
    used_any_gnd_outer = False
    for net in clean_nets:
        nu = net.upper()
        net_pads = [pad_to_geometry(p) for p in pads_here if p.net_name.strip().upper() == nu]
        pour_g = build_layer_copper_geometry(doc, mount_layer, net)
        if pour_g.is_empty and is_ground_net_name(net) and not used_any_gnd_outer:
            pour_g = build_layer_any_ground_geometry(doc, mount_layer)
            used_any_gnd_outer = True
        geoms: list[BaseGeometry] = ([] if pour_g.is_empty else [pour_g]) + list(net_pads)
        geoms.extend(line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == mount_layer and ln.width >= 18.0 and ln.net_name.strip().upper() == nu and max(ln.start_x, ln.end_x) >= wx0 and min(ln.start_x, ln.end_x) <= wx1 and max(ln.start_y, ln.end_y) >= wy0 and min(ln.start_y, ln.end_y) <= wy1)
        if geoms:
            outer_area_mm2 += _extract_connected_touching_area_mm2(geoms[0] if len(geoms) == 1 else unary_union(geoms), unary_union(net_pads) if net_pads else body_poly, window)

    max_disk_mm2 = math.pi * (radius_mm ** 2)
    outer_area_mm2 = min(max_disk_mm2, outer_area_mm2)
    via_zone = body_poly.buffer(max(float(via_margin_mil), 20.0))
    vx0, vy0, vx1, vy1 = via_zone.bounds
    any_gnd = any(is_ground_net_name(n) for n in clean_nets)
    thermal_vias = [v for v in doc.vias.values() if (v.net_name.strip().upper() in seen_u or (any_gnd and is_ground_net_name(v.net_name))) and vx0 <= v.center_x <= vx1 and vy0 <= v.center_y <= vy1 and via_zone.contains(Point(v.center_x, v.center_y))]
    via_count = len(thermal_vias) + sum(1 for p in pads_here if p.layer_id == 12 and (p.net_name.strip().upper() in seen_u or is_ground_net_name(p.net_name)))

    inner_area_mm2 = 0.0
    if via_count > 0 and other_layers:
        via_seed = unary_union([Point(v.center_x, v.center_y).buffer(max(v.via_diameter / 2.0, 8.0)) for v in thermal_vias]) if thermal_vias else body_poly
        for lid in other_layers:
            best_l = 0.0
            for net in clean_nets:
                nu = net.upper()
                net_vias = [v for v in thermal_vias if v.net_name.strip().upper() == nu or (is_ground_net_name(net) and is_ground_net_name(v.net_name))]
                net_th_pads = [pad_to_geometry(p) for p in pads_here if p.layer_id == 12 and (p.net_name.strip().upper() == nu or (is_ground_net_name(net) and is_ground_net_name(p.net_name)))]
                if not net_vias and not net_th_pads:
                    continue
                net_seed_geoms: list[BaseGeometry] = [Point(v.center_x, v.center_y).buffer(max(v.via_diameter / 2.0, 8.0)) for v in net_vias] + net_th_pads
                net_seed = unary_union(net_seed_geoms) if net_seed_geoms else via_seed
                ig = build_layer_copper_geometry(doc, lid, net)
                if ig.is_empty and is_ground_net_name(net):
                    ig = build_layer_any_ground_geometry(doc, lid)
                wide_lines = [
                    line_to_geometry(ln)
                    for ln in doc.lines.values()
                    if ln.layer_id == lid
                    and ln.width >= 18.0
                    and (ln.net_name.strip().upper() == nu or (is_ground_net_name(net) and is_ground_net_name(ln.net_name)))
                    and max(ln.start_x, ln.end_x) >= wx0 and min(ln.start_x, ln.end_x) <= wx1
                    and max(ln.start_y, ln.end_y) >= wy0 and min(ln.start_y, ln.end_y) <= wy1
                ]
                layer_geoms: list[BaseGeometry] = ([] if ig.is_empty else [ig]) + wide_lines
                if layer_geoms:
                    comb_ig = layer_geoms[0] if len(layer_geoms) == 1 else unary_union(layer_geoms)
                    best_l = max(best_l, _extract_connected_touching_area_mm2(comb_ig, net_seed, window))
            inner_area_mm2 += best_l
        inner_area_mm2 = min(2.0 * max_disk_mm2, inner_area_mm2)
    return (round(outer_area_mm2, 2), round(inner_area_mm2, 2), int(via_count))


_ADJ_REGULATOR_FAMILY_RE = re.compile(
    r"(?:^|[^A-Z0-9])(?:LM317|LM337|LM350|LM338|LT3080|LT3081|LT3083|TL431|TLV431|AZ431)(?:[^0-9]|$)"
    r"|[-_]ADJ\b|\bADJUSTABLE\b|输出类型[:：]?\s*可调",
    re.IGNORECASE,
)
_ATTR_VOLTAGE_RANGE_RE = re.compile(r"\d+(?:\.\d+)?\s*V?\s*(?:[~～\-–—]|\bto\b)\s*\d+(?:\.\d+)?\s*V?", re.IGNORECASE)
_TEXT_VOLTAGE_RANGE_RE = re.compile(
    r"\d+(?:\.\d+)?\s*V\s*(?:[~～\-–—]|\bto\b)\s*\d+(?:\.\d+)?\s*V?"
    r"|\d+(?:\.\d+)?\s*(?:[~～]|\bto\b)\s*\d+(?:\.\d+)?\s*V",
    re.IGNORECASE,
)
_FLOATING_ADJ_LDO_RE = re.compile(
    r"(?:^|[^A-Z0-9])(?:LM317|LM337|LM350|LM338|LT108[3-6]|LT1117|AMS1117|LM1117|LD1117|TLV1117|NCP1117|AZ1117|SPX1117)(?:[^0-9]|$)",
    re.IGNORECASE,
)
_POT_OR_TRIMMER_RE = re.compile(r"(?:POT|TRIM|3296|3362|3314|3386|3006|电位器|可调电阻|微调)", re.IGNORECASE)


def _has_dedicated_adj_pin(pin_meta: dict[str, dict[str, Any]] | None) -> bool:
    if not pin_meta:
        return False
    for meta in pin_meta.values():
        pname = str(meta.get("name") or "").strip().upper()
        pnet = str(meta.get("net") or "").strip()
        if re.fullmatch(r"ADJ(?:UST)?", pname) or ("ADJ" in pname and pnet and not is_ground_net_name(pnet)):
            return True
    return False


def _infer_fixed_regulator_vout(comp: ComponentPrimitive, search_txt: str, pin_meta: dict[str, dict[str, Any]] | None = None) -> float | None:
    if _has_dedicated_adj_pin(pin_meta) or _ADJ_REGULATOR_FAMILY_RE.search(search_txt):
        return None
    if (out_attr := comp.attrs.get("Output Voltage")) not in (None, ""):
        out_str = str(out_attr).strip()
        if _ATTR_VOLTAGE_RANGE_RE.search(out_str):
            return None
        if (m := re.search(r"(\d+(?:\.\d+)?)\s*V", out_str, re.IGNORECASE)) and 0.6 <= float(m.group(1)) <= 48.0:
            return float(m.group(1))
    u = _TEXT_VOLTAGE_RANGE_RE.sub(" ", search_txt.upper())
    if "ADJ" in u:
        return None
    if m78 := re.search(r"(?:^|[^A-Z0-9])(?:L|LM|MC|CJ)?78(?:M|L|S)?(05|06|08|09|12|15|18|24)(?:[^0-9]|$)", u):
        return float(int(m78.group(1)))
    if mdec := re.search(r"[-_/\s](0\.9|1\.0|1\.1|1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|3\.6|4\.2|5\.0)(?:V|[^0-9.]|$)", u):
        return float(mdec.group(1))
    if mv := re.search(r"[-_/\s](1V2|1V5|1V8|2V5|2V8|3V0|3V3|5V0|5V|9V|12V)(?:[^A-Z0-9]|$)", u):
        return float(mv.group(1).replace("V", ".").rstrip("."))
    for pat in (r"(?:ME6211|ME6206|ME6209)[A-Z]*(12|15|18|25|28|30|33|50)", r"XC6206[A-Z]*(12|15|18|25|28|30|33|50)\d", r"HT7(?:3|5)(18|25|27|30|33|36|50)", r"TLV7\d{2}(12|15|18|25|28|30|33|50)", r"(?:1117|9013|9193|2112|2019|TP5108|WL28\d+|BL919\d*)[A-Z0-9]*[-_](12|15|18|25|28|30|33|50)(?:[^0-9]|$)"):
        if mc := re.search(pat, u):
            return round(int(mc.group(1)) * 0.1, 2)
    return None


def _infer_regulator_vref(search_txt: str, reg_kind: str) -> float | None:
    u = search_txt.upper()
    if "TPS54302" in u or "TPS54202" in u or "TPS56" in u:
        return 0.596
    if "TPS5430" in u and "TPS54308" not in u and "TPS54302" not in u:
        return 1.221
    for keys, vr in ((("1117", "LM317", "LM337", "XL4015", "XL4005", "XL6009", "XL1509"), 1.25), (("LM2596", "LM2576"), 1.23), (("MP1584", "MP2307", "MP1482", "TPS54331", "LM2731"), 0.80), (("SY80", "SY81", "SY82", "MT2492", "MT3608", "SX1308", "TLV62", "SCT2", "JW5", "ETA", "TCS452"), 0.60)):
        if any(k in u for k in keys):
            return vr
    return 1.25 if reg_kind == "ldo" else None


def _solve_fb_divider_vout(doc: PcbDocument, cid: str, vout_net: str, vref_v: float | None, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str], *, search_txt: str = "", reg_kind: str = "") -> float | None:
    if vref_v is None or vref_v <= 0.05:
        return None
    pmeta, pmap = doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {})
    cand_fb = [pnet for pnum, pnet in pmap.items() if pnet and not is_ground_net_name(pnet) and pnet != vout_net and (any(k in str(pmeta.get(pnum, {}).get("name") or "").upper() for k in ("FB", "ADJ", "VFB", "SENSE")) or re.search(r"(?:^|_)(?:FB|VFB|ADJ)\d*$", pnet.upper()))] or [n for n in set(pmap.values()) if n and not is_ground_net_name(n) and not is_positive_power_rail(n) and n != vout_net]
    is_floating_adj = reg_kind == "ldo" and bool(_FLOATING_ADJ_LDO_RE.search(search_txt))
    for fb_net in cand_fb:
        r_top: float | None = None
        r_bot: float | None = None
        for ocid in sorted(net_to_comps.get(fb_net, set())):
            if ocid != cid and ocid in doc.components and not is_component_dnp(doc.components[ocid]) and roles.get(ocid) == "resistor":
                ocomp = doc.components[ocid]
                if len(comp_pins.get(ocid, {})) >= 3 or _POT_OR_TRIMMER_RE.search(_comp_search_text(ocomp)):
                    continue
                onets = [n for n in set(comp_pins.get(ocid, {}).values()) if n and n != fb_net]
                if len(onets) == 1 and (rv := parse_resistance_ohm(ocomp)) is not None and rv > 10.0:
                    if is_ground_net_name(onets[0]):
                        r_bot = rv
                    elif onets[0].upper() == vout_net.upper() or is_positive_power_rail(onets[0]):
                        r_top = rv
        if r_top and r_bot:
            v_calc = vref_v * (1.0 + (r_bot / r_top if is_floating_adj else r_top / r_bot))
            if 0.6 <= v_calc <= 48.0:
                return round(v_calc, 3)
    return None


def _infer_explicit_net_voltage(net_name: str) -> float | None:
    u = (net_name or "").strip().upper()
    if not u or is_ground_net_name(u) or u in ("VIN", "VCC", "VDD", "VSYS", "PWR", "VCC_IN", "PWR_IN", "VOUT"):
        return None
    if any(k in u for k in ("VBAT", "BATT", "LIPO", "LI_ION")):
        return 3.8
    if "VBUS" in u or "USB_5V" in u:
        return 5.0
    if not re.search(r"\d", u):
        return None
    return _infer_effective_rail_voltage(net_name)


def _infer_rail_voltage_with_upstream_hop(doc: PcbDocument, net_name: str, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str], *, exclude_nets: set[str] | None = None) -> float | None:
    u = (net_name or "").strip().upper()
    if not u or is_ground_net_name(u):
        return None
    if any(k in u for k in ("VBAT", "BATT", "LIPO", "LI_ION")):
        return 3.8
    if "VBUS" in u or "USB_5V" in u:
        return 5.0
    direct = _infer_effective_rail_voltage(net_name)
    if direct is not None and u not in ("VIN", "VCC", "VDD", "VSYS", "PWR", "VCC_IN", "PWR_IN"):
        return direct
    excl_u = {n.strip().upper() for n in (exclude_nets or ()) if n}
    best_up: float | None = None
    for cid in sorted(net_to_comps.get(net_name, set())):
        if (comp := doc.components.get(cid)) is None or is_component_dnp(comp):
            continue
        rc, des_u = roles.get(cid, "other"), (comp.designator or "").strip().upper()
        is_pass = (parse_resistance_ohm(comp) or 99.0) <= 4.7 if rc == "resistor" else (rc in ("diode", "ferrite_bead", "inductor", "switch", "transistor") or des_u.startswith(("F", "FB", "D", "SW", "K")))
        if is_pass and len(others := [n for n in set(comp_pins.get(cid, {}).values()) if n and n != net_name and not is_ground_net_name(n)]) == 1:
            up_u = others[0].strip().upper()
            if up_u in excl_u:
                continue
            if rc == "diode" and (dmeta := doc.component_pin_meta.get(cid)):
                net_pnames = {str(dmeta.get(pn, {}).get("name") or "").strip().upper() for pn, pnet in comp_pins.get(cid, {}).items() if pnet == net_name}
                oth_pnames = {str(dmeta.get(pn, {}).get("name") or "").strip().upper() for pn, pnet in comp_pins.get(cid, {}).items() if pnet == others[0]}
                if net_pnames <= {"A", "ANODE", "+"} and oth_pnames <= {"K", "CATHODE", "-"} and net_pnames and oth_pnames:
                    continue
            up_v = 5.0 if "VBUS" in up_u else (3.8 if any(k in up_u for k in ("VBAT", "BATT")) else _infer_effective_rail_voltage(others[0]))
            if up_v is not None:
                cand = max(0.6, up_v - (0.35 if rc == "diode" else 0.0))
                best_up = cand if best_up is None else max(best_up, cand)
    return round(best_up, 2) if best_up is not None else direct


def _resolve_thermal_tab_nets(
    pads_here: list[PadPrimitive],
    *,
    reg_kind: str,
    pkg_family: str,
    vout_net: str,
    gnd_nets: list[str],
    sw_nets: list[str] | None = None,
) -> list[str]:
    """Identify the thermal tab/EP pad dynamically by max pad area (falling back to package defaults)."""
    sized_pads: list[tuple[float, str, str]] = []
    for p in pads_here:
        pnet = (p.net_name or "").strip()
        if not pnet:
            continue
        parea = float(pad_to_geometry(p).area)
        if parea > 0.0:
            sized_pads.append((parea, str(p.num or "").strip().upper(), pnet))

    tab_pad_nets: list[str] = []
    if len(sized_pads) >= 2:
        areas_sorted = sorted(a for a, _, _ in sized_pads)
        median_area = areas_sorted[len(areas_sorted) // 2]
        max_area = areas_sorted[-1]
        for parea, pnum_u, pnet in sorted(sized_pads, key=lambda it: -it[0]):
            is_named_tab = pnum_u in ("EP", "EPAD", "TAB", "HEAT", "0")
            is_dominant_tab = (max_area >= 1.5 * median_area) and (parea >= 0.85 * max_area)
            if (is_named_tab or is_dominant_tab) and pnet.upper() not in {t.upper() for t in tab_pad_nets}:
                tab_pad_nets.append(pnet)

    tabs: list[str] = list(tab_pad_nets)
    if reg_kind == "power_mosfet":
        tabs.extend(sw_nets or [])
        tabs.extend(gnd_nets)
    elif reg_kind == "ldo":
        if tab_pad_nets:
            tabs.extend(gnd_nets)
        elif pkg_family in ("SOT-223", "TO-252 / DPAK", "TO-263 / D2PAK", "TO-220", "SOT-89"):
            tabs.extend([vout_net] + gnd_nets)
        else:
            tabs.extend(gnd_nets or ["GND"])
    else:
        tabs.extend(gnd_nets)

    dedup: list[str] = []
    seen_u: set[str] = set()
    for n in tabs:
        if (s := (n or "").strip()) and s.upper() not in seen_u:
            seen_u.add(s.upper())
            dedup.append(s)
    return dedup or ["GND"]


_STEADY_LOAD_TABLE: tuple[tuple[tuple[str, ...], float], ...] = (
    (("SIM7", "EC20", "EC600", "AIR780", "RFPA", "SKY65"), 240.0), (("EMMC", "SDINBDG", "KLM8G", "KLMAG", "MTFC"), 55.0),
    (("W25Q", "GD25Q", "MX25", "AT24C", "24LC", "EEPROM"), 10.0), (("NRF52", "NRF53", "MSP430", "STM32L", "STM32U"), 25.0),
    (("STM32H7", "STM32F7", "RA6", "R7FA", "RP2040", "RP2350"), 68.0), (("STM32", "GD32", "CH32", "ATMEGA", "ATTINY", "LPC", "SAMD", "EFM32", "PIC1", "PIC3"), 50.0),
    (("LAN87", "RTL8211", "RTL815", "W5500", "DP838", "YT85"), 105.0), (("CH340", "CH343", "CP210", "FT232", "TJA105", "SIT3088", "MAX3485", "MAX485", "SP3485"), 18.0),
    (("AD983", "ADS1", "INA2", "OPA", "LM358", "LM324", "TLV9", "TL07", "NE5532", "SGM8", "MCP6", "BME280", "MPU6050", "ICM4", "LIS3"), 16.0),
)


def _estimate_component_steady_load_ma(comp: ComponentPrimitive, role: str, pin_count: int, rail_net: str) -> float:
    if role == "led":
        return 4.0
    if role in ("capacitor", "resistor", "inductor", "ferrite_bead", "diode", "crystal", "tvs_esd", "switch", "connector", "testpoint_or_jumper"):
        return 0.0
    txt, ru = _comp_search_text(comp).upper(), rail_net.strip().upper()
    if any(k in txt for k in ("RK35", "RK33", "IMX", "ALLWINNER", "H616", "ZYNQ", "FPGA")):
        return 550.0 if any(k in ru for k in ("VDD_CPU", "VDD_ARM", "VDD_BIG")) else (380.0 if any(k in ru for k in ("VDD_LOGIC", "VDD_GPU", "VDD_NPU", "VDD_CORE", "VDD_SOC")) else (160.0 if "DDR" in ru else (32.0 if any(k in ru for k in ("VCCIO", "VDDA", "VCCA", "PMU", "PLL", "1V8", "0V9", "3V3")) else 60.0)))
    if any(k in txt for k in ("ESP32", "ESP8266", "ESP-12", "ESP-07", "WROOM", "WROVER", "AP62", "AP63", "CYW43", "RTL87", "RTL88", "BL602")):
        return 25.0 if any(k in ru for k in ("1V8", "VCCIO", "SD")) else 155.0
    if any(k in txt for k in ("LPDDR", "DDR3", "DDR4", "DDR5")):
        return 135.0 if ("0V6" not in ru and "1V8" not in ru) else 40.0
    for keys, val_ma in _STEADY_LOAD_TABLE:
        if any(k in txt for k in keys):
            return val_ma
    return (65.0 if pin_count >= 48 else (35.0 if pin_count >= 17 else 18.0)) if role == "ic" else 0.0


def _lookup_load_override_ma(overrides: dict[str, float] | None, *keys: str) -> float | None:
    if not overrides:
        return None
    norm = {k.strip().upper(): float(v) for k, v in overrides.items() if k and k.strip()}
    for k in keys:
        if (ku := (k or "").strip().upper()) and ku in norm:
            return max(0.0, norm[ku])
    return None


def _build_thermal_remedies(reg_kind: str, vin_v: float, vout_v: float, i_load_ma: float, p_diss_w: float, pkg_family: str, theta_min_pad: float, theta_floor: float, spread_factor: float, outer_cu_mm2: float, via_count: int, ambient_temp_c: float, tj_warn_c: float) -> list[dict[str, Any]]:
    remedies: list[dict[str, Any]] = []
    i_a = i_load_ma / 1000.0
    if reg_kind == "ldo" and vin_v > vout_v + 0.8 and i_a >= 0.05:
        rec_buck = "SY8089AAAC" if vin_v <= 5.5 else "TPS54302DDCR"
        r_dson, f_khz, th_b = (0.11, 1500.0, 130.0) if rec_buck == "SY8089AAAC" else (0.13, 400.0, 110.0)
        p_buck = (i_a ** 2) * r_dson + 0.006 * vin_v * i_a * (f_khz / 500.0) + vin_v * 0.0005
        tj_buck = round(ambient_temp_c + p_buck * th_b, 1)
        remedies.append({"action": "swap_ldo_to_buck", "tool": "plan_power_topology_swap", "recommended_part": rec_buck, "projected_p_diss_w": round(p_buck, 3), "projected_tj_c": tj_buck, "power_reduction_pct": round(max(0.0, (1.0 - p_buck / max(p_diss_w, 1e-6)) * 100.0), 1), "summary": f"Run `plan_power_topology_swap` to replace LDO with Buck `{rec_buck}` (P_diss {p_diss_w:.2f}W -> {p_buck:.2f}W, projected T_J = {tj_buck:.1f}°C)."})
    target_cu, target_vias = max(350.0, round(outer_cu_mm2 + 250.0, -1)), max(6, via_count + 6)
    proj_theta = compute_effective_theta_ja(theta_min_pad, theta_floor, target_cu, target_vias, 450.0, spread_factor=spread_factor)
    proj_tj = round(ambient_temp_c + p_diss_w * proj_theta, 1)
    ok_alone = proj_tj < tj_warn_c
    remedies.append({"action": "expand_copper_heatsink_and_thermal_vias", "recommended_cu_area_mm2": target_cu, "recommended_thermal_vias": target_vias, "via_drill_mil": 12.0, "projected_theta_ja_c_per_w": proj_theta, "projected_tj_c": proj_tj, "sufficient_alone": ok_alone, "summary": f"Expand `{pkg_family}` heatsink pour to >= {target_cu:.0f} mm² + add {target_vias}x 12-mil thermal vias (Theta_JA -> {proj_theta:.1f} °C/W, T_J -> {proj_tj:.1f}°C" + ("" if ok_alone else "; Buck swap still required") + ")."})
    return remedies


def audit_board_thermals(
    doc: PcbDocument, *, ambient_temp_c: float = 25.0, tj_max_c: float = 125.0,
    tj_warn_c: float = 100.0, rail_load_overrides_ma: dict[str, float] | None = None,
) -> ThermalAuditReport:
    """Steady-state IC junction temperature (T_J) thermal audit across all populated board power devices."""
    p2c, comp_pins, net_to_comps, comp_pads = _build_comp_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    board_poly, _ = _build_board_outline_geometry(doc)
    board_env = board_poly.buffer(65.0) if board_poly is not None else None

    rail_neighbors: dict[str, set[str]] = defaultdict(set)
    ext_powered_rails_u: set[str] = set()
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        rc = roles.get(cid, "other")
        if rc == "connector" and _ATX_OR_EXT_MAIN_CONN_RE.search(_comp_search_text(comp)):
            ext_powered_rails_u.update(nv.upper() for nv in comp_pins.get(cid, {}).values() if nv and is_positive_power_rail(nv))
        if (rc == "ferrite_bead" or (rc == "resistor" and (parse_resistance_ohm(comp) or 99.0) <= 1.0)) and len(nets := [n for n in set(comp_pins.get(cid, {}).values()) if n and not is_ground_net_name(n)]) == 2:
            rail_neighbors[nets[0]].add(nets[1])
            rail_neighbors[nets[1]].add(nets[0])

    reg_entries: list[dict[str, Any]] = []
    reg_cids: set[str] = set()
    async_catch_diodes: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if is_component_dnp(comp) or (board_env is not None and not board_env.contains(Point(comp.x, comp.y))):
            continue
        role, pmap = roles.get(cid, "other"), comp_pins.get(cid, {})
        if len(pmap) < 3 or role in ("capacitor", "resistor", "inductor", "ferrite_bead", "diode", "crystal", "tvs_esd", "led", "connector", "switch", "testpoint_or_jumper"):
            continue
        search_txt = _comp_search_text(comp)
        if _SHUNT_REF_EXCLUDE_RE.search(search_txt) or _EXTERNAL_CONTROLLER_EXCLUDE_RE.search(search_txt):
            continue
        is_big_non_reg = bool(_NON_REGULATOR_BIG_IC_RE.search(search_txt))
        ind_rails, _ = _discover_inductor_coupled_rails(doc, cid, comp_pins, net_to_comps, roles)
        if role == "transistor" or (comp.designator or "").strip().upper().startswith(("Q", "PQ")):
            if not ind_rails:
                continue
            reg_kind = "power_mosfet"
        else:
            is_pmic, is_boost = bool(_PMIC_NAME_RE.search(search_txt)), bool(_BOOST_DCDC_RE.search(search_txt))
            is_dcdc = role == "dcdc" or bool(_DCDC_FAMILY_RE.search(search_txt)) or ((not is_big_non_reg) and len(pmap) <= 32 and len(ind_rails) >= 1)
            is_ldo = (not is_pmic and not is_dcdc) and (role == "ldo" or bool(_LDO_FAMILY_RE.search(search_txt)))
            if not (is_pmic or is_dcdc or is_ldo) or (is_big_non_reg and not is_pmic):
                continue
            reg_kind = "pmic" if is_pmic else ("boost" if (is_dcdc and is_boost) else ("buck" if is_dcdc else "ldo"))
        reg_cids.add(cid)
        reg_entries.append({"cid": cid, "comp": comp, "search_txt": search_txt, "reg_kind": reg_kind, "ind_rails": ind_rails})

    buck_produced_u = {r.upper(): e["cid"] for e in reg_entries if e["reg_kind"] in ("buck", "pmic", "power_mosfet") for r in e["ind_rails"]}
    resolved_regs: list[dict[str, Any]] = []
    rail_producers_count: dict[str, int] = defaultdict(int)

    for entry in reg_entries:
        cid, comp, search_txt, reg_kind, ind_rails = entry["cid"], entry["comp"], entry["search_txt"], entry["reg_kind"], entry["ind_rails"]
        pmap, pmeta = comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        pin_in_nets, pin_out_nets, gnd_nets = [], [], []
        sw_nets = {info["sw_net"] for info in ind_rails.values() if info.get("sw_net")}
        for pnum, pnet in pmap.items():
            if not pnet:
                continue
            if is_ground_net_name(pnet):
                gnd_nets.append(pnet)
                continue
            pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
            if any(k in pname for k in ("SW", "LX", "PHASE")) or re.search(r"(?:^|_)(?:SW|LX|PH)\d*$", pnet.upper()):
                sw_nets.add(pnet)
            elif any(k in pname for k in ("VIN", "PVIN", "AVIN", "VBUS", "VSYS", "VCCIN")) or pname == "IN" or pname.endswith(("_IN", "LDOIN")):
                pin_in_nets.append(pnet)
            elif any(k in pname for k in ("VOUT", "VREG")) or ("LDO" in pname and not pname.endswith("IN")) or pname.startswith(("OUT", "VO")):
                pin_out_nets.append(pnet)

        pos_nets = sorted({n for n in pmap.values() if n and not is_ground_net_name(n) and n not in sw_nets and (is_positive_power_rail(n) or n in pin_in_nets or n in pin_out_nets)})
        if reg_kind == "ldo" and len(pos_nets) < 2:
            for pnum, pnet in sorted(pmap.items()):
                pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
                if pnet and not is_ground_net_name(pnet) and pnet not in pos_nets and pname not in ("EN", "CE", "SHDN", "NC", "FB", "ADJ", "BYP") and not re.search(r"(?:^|_)(?:EN|CE|FB|ADJ|RST)\d*$", pnet.upper()):
                    pos_nets.append(pnet)

        if reg_kind == "pmic":
            out_rails = sorted(set(ind_rails.keys()) | set(pin_out_nets))
            in_rails = [n for n in pos_nets if n not in out_rails and (n.upper() in buck_produced_u or any(k in n.upper() for k in ("SYS", "DCIN", "VBUS", "VBAT", "5V", "12V", "VIN")))]
            out_rails, in_rails = (out_rails or [n for n in pos_nets if n not in in_rails]), (in_rails or (pos_nets[:1] if pos_nets else ["VSYS"]))
            if out_rails:
                for orail in out_rails:
                    rail_producers_count[orail.upper()] += 1
                resolved_regs.append({**entry, "in_rails": in_rails, "out_rails": out_rails, "sw_nets": sorted(sw_nets), "gnd_nets": gnd_nets})
            continue

        vout_fixed, vref_v = _infer_fixed_regulator_vout(comp, search_txt, pin_meta=pmeta), _infer_regulator_vref(search_txt, reg_kind)
        reg_pin_nets_u = {n.strip().upper() for n in pmap.values() if n}
        if reg_kind in ("buck", "power_mosfet") and ind_rails:
            out_net = sorted(ind_rails.keys())[0]
            in_net = pin_in_nets[0] if pin_in_nets else next((n for n in pos_nets if n != out_net), "VIN")
        elif reg_kind == "boost":
            in_net = (list(ind_rails.keys()) or pin_in_nets or pos_nets or ["VIN"])[0]
            out_cands = [n for n in (pin_out_nets + pos_nets) if n != in_net] or [n for swn in sw_nets for ocid in sorted(net_to_comps.get(swn, set())) if ocid != cid and roles.get(ocid) == "diode" for n in set(comp_pins.get(ocid, {}).values()) if n and n != swn and not is_ground_net_name(n)]
            out_net = out_cands[0] if out_cands else "VOUT"
        elif pin_in_nets and pin_out_nets and pin_in_nets[0] != pin_out_nets[0]:
            in_net, out_net = pin_in_nets[0], pin_out_nets[0]
        elif len(pos_nets) >= 2:
            known = sorted([(v, n) for n in pos_nets if (v := _infer_rail_voltage_with_upstream_hop(doc, n, comp_pins, net_to_comps, roles, exclude_nets=reg_pin_nets_u - {n.strip().upper()})) is not None], key=lambda t: t[0], reverse=True)
            if vout_fixed is not None:
                out_net = min(pos_nets, key=lambda n: abs((_infer_rail_voltage_with_upstream_hop(doc, n, comp_pins, net_to_comps, roles, exclude_nets=reg_pin_nets_u - {n.strip().upper()}) or vout_fixed) - vout_fixed) + (50.0 if n in pin_in_nets else 0.0) + (25.0 if buck_produced_u.get(n.upper()) not in (None, cid) else 0.0))
                in_net = next(n for n in pos_nets if n != out_net)
            elif len(known) >= 2:
                in_net, out_net = known[0][1], known[-1][1]
            elif "1117" in search_txt.upper() and "3" in pmap and ("2" in pmap or "4" in pmap):
                in_net, out_net = pmap.get("3") or pos_nets[0], pmap.get("2") or pmap.get("4") or pos_nets[-1]
            else:
                in_net, out_net = pos_nets[0], pos_nets[1]
        elif len(pos_nets) == 1:
            ov = _infer_rail_voltage_with_upstream_hop(doc, pos_nets[0], comp_pins, net_to_comps, roles, exclude_nets=reg_pin_nets_u - {pos_nets[0].strip().upper()})
            in_net, out_net = (pos_nets[0], "VOUT") if (vout_fixed is not None and ov is not None and ov > vout_fixed + 0.4) else ("VIN", pos_nets[0])
        else:
            continue

        v_in_raw = _infer_rail_voltage_with_upstream_hop(doc, in_net, comp_pins, net_to_comps, roles, exclude_nets=(reg_pin_nets_u | {out_net.strip().upper()}) - {in_net.strip().upper()})
        v_out_rail = _infer_rail_voltage_with_upstream_hop(doc, out_net, comp_pins, net_to_comps, roles, exclude_nets=(reg_pin_nets_u | {in_net.strip().upper()}) - {out_net.strip().upper()})
        v_out_explicit = _infer_explicit_net_voltage(out_net)
        v_out_fb = _solve_fb_divider_vout(doc, cid, out_net, vref_v, comp_pins, net_to_comps, roles, search_txt=search_txt, reg_kind=reg_kind)
        if vout_fixed is not None:
            v_out = vout_fixed
        elif v_out_explicit is not None:
            v_out = v_out_explicit
        elif v_out_fb is not None:
            v_out = v_out_fb
        elif v_out_rail is not None:
            v_out = v_out_rail
        else:
            v_out = 5.0 if reg_kind == "boost" else 3.3
        vin_assumed = v_in_raw is None
        v_in = v_in_raw if v_in_raw is not None else (3.7 if reg_kind == "boost" else (5.0 if v_out <= 3.6 else max(v_out + 2.5, 9.0)))
        if reg_kind in ("ldo", "buck", "power_mosfet") and v_in <= v_out:
            if v_out_rail is not None and v_in_raw is not None and v_out_rail > v_in_raw and vout_fixed is None and in_net not in pin_in_nets and out_net not in pin_out_nets:
                in_net, out_net, v_in, v_out = out_net, in_net, v_out_rail, v_in_raw
            else:
                v_in = round(max(v_out + 2.5, 9.0 if v_out > 3.6 else 5.0), 2)
                vin_assumed = True
        elif reg_kind == "boost" and v_out <= v_in:
            v_out = round(max(5.0, v_in + 1.5), 2)

        rail_producers_count[out_net.upper()] += 1
        resolved_regs.append({**entry, "in_rails": [in_net], "out_rails": [out_net], "vin_v": round(v_in, 3), "vout_v": round(v_out, 3), "vin_assumed": vin_assumed, "sw_nets": sorted(sw_nets), "gnd_nets": gnd_nets})
        if reg_kind in ("buck", "boost") and _ASYNC_DCDC_RE.search(search_txt):
            for swn in sw_nets:
                for ocid in sorted(net_to_comps.get(swn, set())):
                    if ocid != cid and ocid in doc.components and not is_component_dnp(doc.components[ocid]) and roles.get(ocid) == "diode":
                        dnets = set(comp_pins.get(ocid, {}).values())
                        if (reg_kind == "buck" and any(is_ground_net_name(n) for n in dnets)) or (reg_kind == "boost" and out_net in dnets):
                            async_catch_diodes.append({"diode_cid": ocid, "parent_reg": comp.designator or cid, "reg_kind": reg_kind, "vin_v": v_in, "vout_v": v_out, "out_net": out_net, "sw_net": swn})

    def _direct_rail_load_ma(rail_name: str) -> tuple[float, dict[str, float]]:
        if not rail_name or rail_name in ("VIN", "VOUT"):
            return 0.0, {}
        cluster, queue = {rail_name}, [rail_name]
        while queue:
            for nb in rail_neighbors.get(queue.pop(), ()):
                if nb not in cluster and not is_ground_net_name(nb):
                    cluster.add(nb)
                    queue.append(nb)
        bd: dict[str, float] = {}
        seen_c: set[str] = set()
        for rnet in sorted(cluster):
            for lcid in sorted(net_to_comps.get(rnet, set())):
                if lcid not in reg_cids and lcid not in seen_c and lcid in doc.components and not is_component_dnp(doc.components[lcid]):
                    seen_c.add(lcid)
                    if (est := _estimate_component_steady_load_ma(doc.components[lcid], roles.get(lcid, "other"), len(comp_pins.get(lcid, {})), rail_name)) > 0.0:
                        bd[doc.components[lcid].designator or lcid] = round(est, 1)
        div = max(1, rail_producers_count.get(rail_name.upper(), 1)) + (3 if rail_name.upper() in ext_powered_rails_u else 0)
        return sum(bd.values()) / float(div), ({k: round(v / float(div), 1) for k, v in bd.items()} if div > 1 else bd)

    rail_direct_cache = {orail: _direct_rail_load_ma(orail) for reg in resolved_regs for orail in reg["out_rails"]}
    reg_out_ma, reg_src, reg_bd = {}, {}, {}
    for reg in resolved_regs:
        if reg["reg_kind"] != "pmic":
            cid, out_net, des = reg["cid"], reg["out_rails"][0], reg["comp"].designator or reg["cid"]
            if (ovr := _lookup_load_override_ma(rail_load_overrides_ma, out_net, des)) is not None:
                reg_out_ma[cid], reg_src[cid], reg_bd[cid] = ovr, "user_override", {"user_override": round(ovr, 1)}
            else:
                d_ma, bd = rail_direct_cache.get(out_net, (0.0, {}))
                reg_out_ma[cid], reg_src[cid], reg_bd[cid] = d_ma, "power_tree_estimate", dict(bd)

    for _ in range(2):
        refl_u: dict[str, list[tuple[str, float]]] = defaultdict(list)
        for reg in resolved_regs:
            rk = reg["reg_kind"]
            cid = reg["cid"]
            if rk == "pmic":
                vin_net_p = reg["in_rails"][0]
                vin_vp = _infer_rail_voltage_with_upstream_hop(doc, vin_net_p, comp_pins, net_to_comps, roles) or 5.0
                p_out_mw = 0.0
                for orail in reg["out_rails"]:
                    ovr_p = _lookup_load_override_ma(rail_load_overrides_ma, orail)
                    rv_p = _infer_rail_voltage_with_upstream_hop(doc, orail, comp_pins, net_to_comps, roles) or 1.8
                    rma_p = ovr_p if ovr_p is not None else rail_direct_cache.get(orail, (35.0, {}))[0]
                    p_out_mw += rv_p * max(rma_p, 0.0)
                if p_out_mw > 0.0:
                    i_in_pmic = p_out_mw / max(0.88 * vin_vp, 0.5) + 2.5
                    refl_u[vin_net_p.upper()].append((f"subreg:{reg['comp'].designator or cid}", round(i_in_pmic, 1)))
            else:
                i_out = reg_out_ma.get(cid, 0.0) or (90.0 if rk == "ldo" else 200.0)
                i_in = (i_out + (5.0 if _BIPOLAR_HIGH_IQ_LDO_RE.search(reg["search_txt"]) else 0.1)) if rk == "ldo" else ((reg["vout_v"] * i_out) / max(0.89 * reg["vin_v"], 0.5) + 0.8)
                refl_u[reg["in_rails"][0].upper()].append((f"subreg:{reg['comp'].designator or cid}", round(i_in, 1)))
        for reg in resolved_regs:
            cid, rk = reg["cid"], reg["reg_kind"]
            if rk == "pmic" or reg_src.get(cid) == "user_override":
                continue
            out_net = reg["out_rails"][0]
            d_ma, bd = rail_direct_cache.get(out_net, (0.0, {}))
            mbd, self_tag = dict(bd), f"subreg:{reg['comp'].designator or cid}"
            for tag, rma in refl_u.get(out_net.upper(), ()):
                if tag != self_tag:
                    mbd[tag] = rma
                    d_ma += rma
            if d_ma < 5.0:
                d_ma = 80.0 if (rk == "ldo" and "SOT-23" in classify_thermal_package(reg["comp"], doc)[0]) else (120.0 if rk == "ldo" else 220.0)
                mbd["offboard_nominal"] = d_ma
            if rk == "ldo":
                st = reg["search_txt"].upper()
                ldo_rated_ma = 200.0 if "6206" in st else (500.0 if any(k in st for k in ("6211", "9013", "2112", "7333")) else 1000.0)
                if d_ma > ldo_rated_ma:
                    mbd["ldo_overcurrent_rated_ma"] = ldo_rated_ma
                d_ma = min(d_ma, 3000.0)
            reg_out_ma[cid], reg_bd[cid] = round(d_ma, 2), mbd

    profiles: list[ComponentThermalProfile] = []
    issues: list[ThermalMcadIssue] = []

    def _record(cid_k: str, comp_k: ComponentPrimitive, rk_k: str, vin_n: str, vout_n: str, vin_k: float, vout_k: float, i_ma_k: float, src_k: str, iq_k: float, p_w_k: float, tabs_k: list[str], bd_k: dict[str, float], extra_des: list[str] | None = None, vin_assumed_k: bool = False) -> None:
        des_k, part_k = comp_k.designator or cid_k, _extract_device_name(comp_k) or comp_k.designator or cid_k
        pkg_f, th_min, th_fl, th_jc, sk = classify_thermal_package(comp_k, doc)
        ocu, icu, nvias = measure_thermal_copper_and_vias(doc, comp_k, tabs_k, pad_to_comp=p2c, comp_pads=comp_pads)
        th_eff = compute_effective_theta_ja(th_min, th_fl, ocu, nvias, icu, spread_factor=sk)
        tj = round(float(ambient_temp_c) + p_w_k * th_eff, 1)
        sev = "CRITICAL" if tj >= float(tj_max_c) else ("WARNING" if tj >= float(tj_warn_c) else None)
        rems = _build_thermal_remedies(rk_k, vin_k, vout_k, i_ma_k, p_w_k, pkg_f, th_min, th_fl, sk, ocu, nvias, float(ambient_temp_c), float(tj_warn_c)) if sev else []
        bp = estimate_component_body_polygon(doc, comp_k, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0]
        cxy = (round(float(bp.centroid.x), 2), round(float(bp.centroid.y), 2))
        profiles.append(ComponentThermalProfile(cid_k, des_k, part_k, rk_k, pkg_f, int(comp_k.layer_id), cxy, vin_n, vout_n, round(vin_k, 2), round(vout_k, 2), round(i_ma_k, 1), src_k, round(iq_k, 2), round(p_w_k, 3), th_min, th_fl, th_jc, th_eff, ocu, icu, nvias, float(ambient_temp_c), tj, float(tj_max_c), round(float(tj_max_c) - tj, 1), sev, bd_k, rems, vin_assumed_k))
        if sev is not None:
            msg = f"{rk_k.upper()} `{des_k}` (`{part_k}`, {pkg_f}) steady-state T_J = {tj:.1f}°C (limit {tj_max_c:.0f}°C, T_amb = {ambient_temp_c:.0f}°C): {vin_k:.2f}V -> {vout_k:.2f}V @ {i_ma_k:.0f} mA dissipates P_diss = {p_w_k:.2f} W into Theta_JA,eff = {th_eff:.1f} °C/W (Cu = {ocu:.1f} mm², vias = {nvias}). {rems[0]['summary'] if rems else ''}".strip()
            issues.append(ThermalMcadIssue("THERMAL_RUNAWAY_RISK", sev, "CONFIRMED", "thermal", msg, [des_k] + (extra_des or []), vout_n, cxy, {"regulator_kind": rk_k, "package_family": pkg_f, "vin_v": round(vin_k, 2), "vout_v": round(vout_k, 2), "vin_assumed": vin_assumed_k, "i_load_avg_ma": round(i_ma_k, 1), "p_diss_w": round(p_w_k, 3), "theta_ja_eff_c_per_w": th_eff, "outer_cu_area_mm2": ocu, "inner_cu_area_mm2": icu, "thermal_via_count": nvias, "ambient_temp_c": float(ambient_temp_c), "tj_c": tj, "tj_max_c": float(tj_max_c), "remedies": rems}))

    for reg in resolved_regs:
        cid, comp, rk, stxt = reg["cid"], reg["comp"], reg["reg_kind"], reg["search_txt"]
        pkg_f_reg = classify_thermal_package(comp, doc)[0]
        pads_reg = comp_pads.get(cid, [])
        if rk == "pmic":
            vin_net = reg["in_rails"][0]
            vin_v = _infer_rail_voltage_with_upstream_hop(doc, vin_net, comp_pins, net_to_comps, roles) or 5.0
            ind_u, p_w, i_sum, bd_p = {r.upper() for r in reg["ind_rails"]}, vin_v * 0.0025, 0.0, {}
            for orail in reg["out_rails"]:
                ovr = _lookup_load_override_ma(rail_load_overrides_ma, orail)
                rv = _infer_rail_voltage_with_upstream_hop(doc, orail, comp_pins, net_to_comps, roles) or 1.8
                rma = ovr if ovr is not None else rail_direct_cache.get(orail, (35.0, {}))[0]
                rma = (120.0 if orail.upper() in ind_u else 22.0) if rma < 8.0 else rma
                if orail.upper() in ind_u:
                    ia = rma / 1000.0
                    p_w += (ia ** 2) * 0.11 + 0.015 * vin_v * ia
                else:
                    rma = rma if ovr is not None else min(rma, 120.0)
                    v_par = 3.3 if (rv <= 2.9 and any("3V3" in ir.upper() for ir in reg["in_rails"])) else min(vin_v, max(rv + 0.7, 3.3))
                    p_w += max(0.0, v_par - rv) * (rma / 1000.0)
                i_sum += rma
                bd_p[orail] = round(rma, 1)
            tabs_p = _resolve_thermal_tab_nets(pads_reg, reg_kind=rk, pkg_family=pkg_f_reg, vout_net=reg["out_rails"][0], gnd_nets=reg["gnd_nets"])
            _record(cid, comp, rk, vin_net, ",".join(reg["out_rails"][:3]) + ("..." if len(reg["out_rails"]) > 3 else ""), vin_v, 1.8, i_sum, "pmic_multi_rail_sum", 2.5, p_w, tabs_p, bd_p)
        else:
            vin_net, vout_net, vin_v, vout_v = reg["in_rails"][0], reg["out_rails"][0], reg["vin_v"], reg["vout_v"]
            i_ma, ia = reg_out_ma.get(cid, 100.0), reg_out_ma.get(cid, 100.0) / 1000.0
            if rk == "ldo":
                iq = 5.0 if _BIPOLAR_HIGH_IQ_LDO_RE.search(stxt) else 0.08
                p_w = max(0.0, vin_v - vout_v) * ia + vin_v * (iq / 1000.0)
            elif rk == "power_mosfet":
                iq, p_w = 0.0, (ia ** 2) * 0.035 + 0.003 * vin_v * ia
            else:
                is_async, ust = bool(_ASYNC_DCDC_RE.search(stxt)), stxt.upper()
                f_khz = 150.0 if any(k in ust for k in ("LM2596", "XL4015", "XL6009")) else (52.0 if "LM2576" in ust else (2200.0 if "TCS452" in ust else (1400.0 if any(k in ust for k in ("SY80", "MT2492", "MT3608", "TLV62")) else 600.0)))
                iq = 3.5 if any(k in ust for k in ("LM2596", "LM2576", "XL4015")) else 0.5
                if rk == "boost":
                    duty = max(0.08, min(0.88, 1.0 - vin_v / max(vout_v, vin_v + 0.2)))
                    i_sw = ia / max(1.0 - duty, 0.15)
                    p_w = (i_sw ** 2) * (duty * 0.14 if is_async else 0.14) + 0.006 * vout_v * i_sw * (f_khz / 500.0) + vin_v * (iq / 1000.0)
                else:
                    duty = max(0.05, min(0.95, vout_v / max(vin_v, vout_v + 0.2)))
                    p_cond = (1.15 * duty * ia) if any(k in ust for k in ("LM2596", "LM2576")) else ((ia ** 2) * (duty * (0.16 if "MP1584" in ust else 0.12) + (1.0 - duty) * (0.0 if is_async else 0.09)))
                    p_w = p_cond + 0.006 * vin_v * ia * (f_khz / 500.0) + vin_v * (iq / 1000.0)
            tabs = _resolve_thermal_tab_nets(pads_reg, reg_kind=rk, pkg_family=pkg_f_reg, vout_net=vout_net, gnd_nets=reg["gnd_nets"], sw_nets=reg["sw_nets"])
            _record(cid, comp, rk, vin_net, vout_net, vin_v, vout_v, i_ma, reg_src.get(cid, "power_tree_estimate"), iq, p_w, tabs, reg_bd.get(cid, {}), vin_assumed_k=bool(reg.get("vin_assumed", False)))

    for sw in classify_power_switch_thermal_devices(
        doc, comp_pins, roles, comp_pads=comp_pads, exclude_cids=reg_cids,
        board_env=board_env, rail_load_overrides_ma=rail_load_overrides_ma,
    ):
        _record(
            sw["cid"], sw["comp"], sw["reg_kind"], sw["vin_net"], sw["vout_net"],
            sw["vin_v"], sw["vout_v"], sw["i_load_ma"], sw["load_source"], sw["iq_ma"],
            sw["p_diss_w"], sw["tab_nets"], sw["load_breakdown_ma"], vin_assumed_k=bool(sw["vin_assumed"]),
        )

    seen_diodes: set[str] = set()
    for cd in async_catch_diodes:
        dcid = cd["diode_cid"]
        if dcid not in seen_diodes and dcid in doc.components:
            seen_diodes.add(dcid)
            p_i_ma = next((p.i_load_avg_ma for p in profiles if p.designator == cd["parent_reg"]), 200.0)
            duty = max(0.05, min(0.95, cd["vout_v"] / max(cd["vin_v"], cd["vout_v"] + 0.2)))
            p_d = 0.48 * ((1.0 - duty) if cd["reg_kind"] == "buck" else 1.0) * (p_i_ma / 1000.0)
            _record(dcid, doc.components[dcid], "catch_diode", cd["sw_net"], cd["out_net"], cd["vin_v"], cd["vout_v"], p_i_ma, f"catch_diode_of_{cd['parent_reg']}", 0.0, p_d, ["GND" if cd["reg_kind"] == "buck" else cd["out_net"]], {cd["parent_reg"]: round(p_i_ma, 1)}, extra_des=[cd["parent_reg"]])

    crit_n, warn_n = sum(1 for i in issues if i.severity == "CRITICAL"), sum(1 for i in issues if i.severity == "WARNING")
    peak_prof = max(profiles, key=lambda p: p.tj_c, default=None)
    return ThermalAuditReport(float(ambient_temp_c), float(tj_warn_c), float(tj_max_c), len(profiles), peak_prof.tj_c if peak_prof else float(ambient_temp_c), peak_prof.designator if peak_prof else "", round(sum(p.p_diss_w for p in profiles), 3), crit_n, warn_n, (crit_n == 0 and warn_n == 0), profiles, issues)


# ---------------------------------------------------------------------------
# 2. Mechanical Anchor Lock Engine (`MECHANICAL_ANCHOR_SHIFTED`)
# ---------------------------------------------------------------------------

_MOUNT_HOLE_TEXT_RE = re.compile(r"(?:MOUNT|M2\.5|M2|M3|M4|NPTH|STANDOFF|HOLE|定位孔|安装孔|螺丝孔|铜柱)", re.IGNORECASE)
_EXT_IO_CONNECTOR_RE = re.compile(r"(?:TYPE[-_]?C|USB|MICRO[-_]?USB|MINI[-_]?USB|DC[-_]?005|DC005|BARREL|PJ[-_]\d|AUDIO|EARPHONE|RJ45|HR911|ETH|HDMI|VGA|SMA|RP[-_]?SMA|BNC|MMCX|IPEX|U\.FL|TF[-_]|MICRO[-_]?SD|SD[-_]?CARD|SIM[-_]?CARD|XT30|XT60|FPC|FFC|MIPI|CSI|DSI|CAM)", re.IGNORECASE)
_UI_CONTROL_RE = re.compile(r"(?:TACT|BUTTON|PUSH[-_]?BTN|SWITCH|KEY|OLED|LCD|TFT|DISPLAY|SSD1306|ST7735|ST7789|ILI9341|按键|轻触|屏幕|显示屏)", re.IGNORECASE)


def _pad_drill_mil(pad: PadPrimitive) -> float:
    h = pad.hole
    return max(float(h.get("width") or 0.0), float(h.get("height") or 0.0)) if isinstance(h, dict) else (float(h) if isinstance(h, (int, float)) else 0.0)


def _is_mounting_hole_component(comp: ComponentPrimitive, pads: list[PadPrimitive], pin_count: int, search_txt: str) -> bool:
    des_u = (comp.designator or "").strip().upper()
    if re.match(r"^(?:MH|HOLE|FIX|MTG)\d*$", des_u):
        return True
    eff_pins = max(len(pads), pin_count)
    if eff_pins <= 1 and (max((_pad_drill_mil(p) for p in pads), default=0.0) >= 78.0 or any(p.raw.get("plated") is False for p in pads)):
        return True
    return bool(eff_pins <= 1 and _MOUNT_HOLE_TEXT_RE.search(search_txt) and not des_u.startswith(("R", "C", "L", "U", "Q", "D")))


def detect_mechanical_anchors(
    doc: PcbDocument, *, explicit_anchors: list[str] | None = None,
    include_ui_controls: bool = True, edge_threshold_mil: float = 250.0,
) -> list[MechanicalAnchor]:
    """Detect all mechanically constrained components (mounting holes, board-edge I/O, UI controls, explicit)."""
    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    _, board_boundary = _build_board_outline_geometry(doc)
    explicit_u = {s.strip().upper() for s in (explicit_anchors or []) if s and s.strip()}

    anchors: list[MechanicalAnchor] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        des = (comp.designator or cid).strip()
        des_u = des.upper()
        is_explicit = (des_u in explicit_u) or (cid.upper() in explicit_u)
        if is_component_dnp(comp) and not is_explicit:
            continue
        pads, pin_cnt, stxt, role = comp_pads.get(cid, []), len(comp_pins.get(cid, {})), _comp_search_text(comp), roles.get(cid, "other")
        body_poly = estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0]
        bx0, by0, bx1, by1 = body_poly.bounds
        edge_dist = round(float(body_poly.distance(board_boundary)), 2) if board_boundary is not None else None
        is_locked = bool((comp.raw or {}).get("locked", False))
        kind, reason = None, ""

        non_conn_roles = ("dcdc", "ldo", "ic", "inductor", "capacitor", "resistor", "tvs_esd", "diode", "transistor", "ferrite_bead", "crystal")
        if _is_mounting_hole_component(comp, pads, pin_cnt, stxt):
            kind, reason = "mounting_hole", "Mechanical mounting hole / chassis standoff"
        elif (
            role not in non_conn_roles
            and (
                re.match(r"^(?:USB|DC|SMA|BNC|RJ|ETH|HDMI|SD|TF|SIM|FPC|CAM|ANT)\d*[A-Z]?$", des_u)
                or (role == "connector" and bool(_EXT_IO_CONNECTOR_RE.search(stxt)) and not des_u.startswith(("U", "R", "C", "L", "Q", "D")))
            )
        ):
            if (not re.search(r"(?:FPC|FFC|CAM|CSI|DSI|MIPI)", f"{des_u} {stxt}", re.IGNORECASE)) or edge_dist is None or edge_dist <= float(edge_threshold_mil) or is_locked:
                kind, reason = "board_edge_connector", (f"External I/O connector (edge_dist={edge_dist} mil)" if edge_dist is not None else "External I/O connector")
        elif (role == "connector" or re.match(r"^(?:H|J|CN|CON|P|HDR)\d+$", des_u)) and max(len(pads), pin_cnt) >= 2:
            if is_locked:
                kind, reason = "locked_header", "Locked multi-pin expansion header"
            elif edge_dist is not None and edge_dist <= float(edge_threshold_mil):
                kind, reason = "board_edge_connector", f"Board-edge multi-pin header ({edge_dist:.1f} mil from outline)"
        if kind is None and include_ui_controls and (role == "switch" or re.match(r"^(?:SW|KEY|BTN|OLED|LCD|DISP|TFT)\d*$", des_u) or (not des_u.startswith(("R", "C", "L", "U", "Q", "D")) and bool(_UI_CONTROL_RE.search(stxt)))):
            kind, reason = "ui_control", "Human UI switch / display mount"
        if is_explicit:
            kind, reason = kind or "explicit", (f"{reason} + explicit engineer lock" if reason else "Explicit engineer-locked anchor")
        if kind is not None:
            anchors.append(MechanicalAnchor(cid, des, kind, _extract_device_name(comp) or des, int(comp.layer_id), round(float(comp.x), 3), round(float(comp.y), 3), round(float(comp.angle) % 360.0, 3), edge_dist, (round(float(bx0), 2), round(float(by0), 2), round(float(bx1), 2), round(float(by1), 2)), reason))
    return anchors


def _shortest_angle_delta_deg(a1: float, a2: float) -> float:
    return abs(((float(a2) - float(a1) + 180.0) % 360.0) - 180.0)


def verify_mechanical_anchors_preserved(
    before_doc: PcbDocument, after_doc: PcbDocument, explicit_anchors: list[str] | None = None,
    tol_mil: float = 0.5, *, angle_tol_deg: float = 0.5, include_ui_controls: bool = True,
) -> list[ThermalMcadIssue]:
    """Emit `MECHANICAL_ANCHOR_SHIFTED` (`CRITICAL`) if any anchor was deleted, moved > `tol_mil`, rotated > 0.5°, or flipped side."""
    before_anchors = detect_mechanical_anchors(before_doc, explicit_anchors=explicit_anchors, include_ui_controls=include_ui_controls)
    after_by_id = dict(after_doc.components)
    after_by_des_list: dict[str, list[ComponentPrimitive]] = defaultdict(list)
    for comp in after_doc.components.values():
        if comp.designator:
            after_by_des_list[comp.designator.strip().upper()].append(comp)

    used_after_ids: set[str] = set()
    issues: list[ThermalMcadIssue] = []
    for anc in before_anchors:
        acomp = after_by_id[anc.comp_id] if (anc.comp_id in after_by_id and anc.comp_id not in used_after_ids) else None
        if acomp is None and (cands := [c for c in after_by_des_list.get(anc.designator.upper(), ()) if c.id not in used_after_ids]):
            acomp = min(cands, key=lambda c: math.hypot(float(c.x) - anc.x_mil, float(c.y) - anc.y_mil))
        if acomp is None:
            issues.append(ThermalMcadIssue("MECHANICAL_ANCHOR_SHIFTED", "CRITICAL", "CONFIRMED", "mcad_mechanical", f"Mechanical anchor `{anc.designator}` ({anc.anchor_kind}: `{anc.part_name}`) at ({anc.x_mil:.1f}, {anc.y_mil:.1f}) mil was DELETED.", [anc.designator], "", (anc.x_mil, anc.y_mil), {"anchor_kind": anc.anchor_kind, "violation": "deleted", "before_xy_mil": [anc.x_mil, anc.y_mil], "after_xy_mil": None, "tol_mil": float(tol_mil)}))
            continue
        used_after_ids.add(acomp.id)
        shift_mil = math.hypot(float(acomp.x) - anc.x_mil, float(acomp.y) - anc.y_mil)
        d_ang = _shortest_angle_delta_deg(anc.angle_deg, float(acomp.angle))
        side_flipped = int(acomp.layer_id) != anc.layer_id
        reasons = ([f"moved {shift_mil:.2f} mil (> {tol_mil:.2f} mil)"] if shift_mil > float(tol_mil) else []) + ([f"rotated {d_ang:.2f}° (> {angle_tol_deg:.2f}°)"] if d_ang > float(angle_tol_deg) else []) + ([f"flipped layer L{anc.layer_id} -> L{acomp.layer_id}"] if side_flipped else [])
        if reasons:
            viol = "+".join(k for k, c in (("moved", shift_mil > float(tol_mil)), ("rotated", d_ang > float(angle_tol_deg)), ("flipped_side", side_flipped)) if c)
            issues.append(ThermalMcadIssue("MECHANICAL_ANCHOR_SHIFTED", "CRITICAL", "CONFIRMED", "mcad_mechanical", f"Mechanical anchor `{anc.designator}` ({anc.anchor_kind}: `{anc.part_name}`) violated lock constraint: {', '.join(reasons)}.", [anc.designator], "", (round(float(acomp.x), 2), round(float(acomp.y), 2)), {"anchor_kind": anc.anchor_kind, "violation": viol, "before_xy_mil": [anc.x_mil, anc.y_mil], "after_xy_mil": [round(float(acomp.x), 3), round(float(acomp.y), 3)], "shift_mil": round(shift_mil, 3), "shift_mm": round(shift_mil * MIL_TO_MM, 4), "before_angle_deg": anc.angle_deg, "after_angle_deg": round(float(acomp.angle) % 360.0, 3), "delta_angle_deg": round(d_ang, 3), "before_layer_id": anc.layer_id, "after_layer_id": int(acomp.layer_id), "tol_mil": float(tol_mil)}))
    return issues


# ---------------------------------------------------------------------------
# 3. 3D Component Z-Height Estimator & Zone Limit Audit (`MCAD_Z_HEIGHT_EXCEEDED`)
# ---------------------------------------------------------------------------

_MODEL_H_MM_RE = re.compile(r"(?:^|[-_\s])H(\d+(?:\.\d+)?)(?:MM)?(?:$|[-_\s])", re.IGNORECASE)
_Z_HEIGHT_CONN_MOD_TABLE: tuple[tuple[tuple[str, ...], float, str], ...] = (
    (("RJ45", "HR911", "8P8C"), 13.50, "RJ45"), (("BNC",), 13.00, "BNC"), (("DC-005", "DC005", "DC_005", "BARREL"), 11.00, "DC-005"),
    (("USB-A", "USB_A", "USBA"), 7.20, "USB-A"), (("PJ-3", "AUDIO", "EARPHONE"), 5.00, "Audio-Jack"), (("MINI-USB", "MINI_USB"), 4.00, "Mini-USB"),
    (("TYPE-C", "TYPE_C", "USB-C", "USBC"), 3.26, "USB-Type-C"), (("WROOM", "WROVER", "ESP-12", "ESP-07", "ESP32-S3-MINI", "ESP32-C3-MINI"), 3.20, "ESP32-WROOM"),
    (("MICRO-USB", "MICRO_USB", "MICROUSB"), 3.00, "Micro-USB"), (("FPC", "FFC"), 2.00, "FPC-Connector"), (("TF-", "TF_", "MICRO-SD", "MICROSD"), 1.85, "TF-MicroSD"),
    (("IPEX", "U.FL", "UFL"), 1.25, "IPEX"), (("8X10.2", "8*10.2", "8X10.5", "10X10.2", "10*10.2", "10X10.5"), 10.50, "Electrolytic-10.2mm"),
    (("6.3X7.7", "6.3*7.7", "D6.3X7.7"), 7.80, "Electrolytic-6.3x7.7"), (("4X5.4", "4*5.4", "5X5.4", "5*5.4", "6.3X5.4", "6.3*5.4"), 5.50, "Electrolytic-5.4mm"),
    (("SMD-4", "SOP-4", "TLP1", "TLP2", "PC817", "EL817", "LTV-817"), 2.10, "SOP-4-Opto"), (("HC-49S", "HC49S", "HC-49"), 3.50, "HC-49S"), (("OSC-SMD",), 0.80, "SMD-XTAL"),
)
_Z_HEIGHT_IC_TABLE: tuple[tuple[tuple[str, ...], float, str], ...] = (
    (("TO-220", "TO220"), 9.20, "TO-220"), (("TO-263", "TO263", "D2PAK"), 4.60, "TO-263"), (("TO-252", "TO252", "DPAK"), 2.35, "TO-252"),
    (("DO-214", "SMA", "SMB", "SMC"), 2.30, "DO-214"), (("SOT-223", "SOT223", "1117"), 1.80, "SOT-223"),
    (("SOIC", "SOP-8", "SOP8", "ESOP", "HSOP", "PSOP", "SOP-14", "SOP-16"), 1.75, "SOIC"), (("LQFP", "TQFP", "QFP"), 1.60, "LQFP"),
    (("SOT-89", "SOT89"), 1.60, "SOT-89"), (("BGA", "FBGA", "TFBGA", "LFBGA"), 1.40, "BGA"), (("SOD-323", "SOD323", "SOD-523", "SOD523"), 0.95, "SOD-323"),
    (("SOT-23", "SOT23", "SOT-25", "SOT25", "SOT-26", "SOT26", "SOT-323", "SOT-353", "SOT-363", "SC-70", "SOD-123", "TSSOP", "MSOP", "VSSOP"), 1.15, "SOT-23"),
    (("QFN", "DFN", "UQFN", "VQFN", "WQFN", "LGA", "WLCSP"), 0.95, "QFN/LGA"),
)


def _parse_explicit_height_attr_mm(raw_val: Any) -> float | None:
    if raw_val in (None, "") or not (s := str(raw_val).strip()) or s.startswith("={"):
        return None
    if not (m := re.search(r"(\d+(?:\.\d+)?)\s*(mm|mil|in)?", s, re.IGNORECASE)):
        return None
    u = (m.group(2) or "mm").lower()
    val = float(m.group(1)) * (MIL_TO_MM if u == "mil" else (25.4 if u == "in" else 1.0))
    return round(val, 2) if 0.1 <= val <= 85.0 else None


def estimate_component_z_height_detail(comp: ComponentPrimitive, doc: PcbDocument | None = None) -> tuple[float, str, str]:
    """Return `(z_height_mm, height_source, package_tag)` for `comp` above its mounting PCB surface."""
    for hkey in ("Height", "Max Height", "Seated Height", "Component Height", "Package Height"):
        if (hv := _parse_explicit_height_attr_mm(comp.attrs.get(hkey))) is not None:
            return (hv, "explicit_attr", hkey)
    des_u = (comp.designator or "").strip().upper()
    txt = f"{_comp_search_text(comp)} {comp.attrs.get('Supplier Footprint', '')} {comp.attrs.get('Package', '')}".upper()
    if re.match(r"^(?:MH|HOLE|MTG)\d*$", des_u) or ("MOUNT" in txt and "HOLE" in txt):
        return (0.0, "package_catalog", "Mounting-Hole")
    for mkey in ("3D Model Title", "FootprintName", "Supplier Footprint"):
        raw_m = str(comp.attrs.get(mkey) or "")
        if re.search(r"(?:CONN|HDR|HEADER|PIN)[-_]H\d+(?!\.\d)(?!MM)\b", raw_m, re.IGNORECASE):
            continue
        if (mh := _MODEL_H_MM_RE.search(raw_m)) and 0.2 <= float(mh.group(1)) <= 60.0:
            h_mm = round(float(mh.group(1)), 2)
            return (h_mm, "3d_model", f"3D-H{h_mm:.2f}mm")
    if "HDMI" in txt:
        return (3.20 if ("MINI" in txt or "MICRO" in txt) else 6.20, "package_catalog", "HDMI")
    if "SMA" in txt and not any(k in txt for k in ("DO-214", "SS14", "SS24", "SS34", "SS54", "SMBJ", "SMAJ", "B5819")) and (des_u.startswith(("SMA", "ANT", "RF", "J", "P", "CON")) or any(k in txt for k in ("SMA-K", "RP-SMA", "COAX", "RF"))):
        return (6.50, "package_catalog", "SMA-RF")
    if "SD" in txt and any(k in txt for k in ("CARD", "SLOT")) and "MICRO" not in txt:
        return (2.90, "package_catalog", "SD-Slot")
    for keys, hz, tag in _Z_HEIGHT_CONN_MOD_TABLE:
        if any(k in txt for k in keys):
            return (hz, "package_catalog", tag)
    if des_u.startswith(("SW", "KEY", "BTN")) or any(k in txt for k in ("TACT", "SWITCH", "BTN", "TS-1")):
        return (2.00, "package_catalog", "Tactile-3x4-SMD") if any(k in txt for k in ("3X4", "3*4", "3.0X4.0", "2.6X1.6", "3X2", "TS-1088", "贴片微动")) else (5.00, "package_catalog", "Tactile-6x6")
    if not des_u.startswith(("U", "R", "C", "L", "D", "Q")):
        if (des_u.startswith(("H", "J", "CN", "HDR", "OLED", "LCD")) or any(k in txt for k in ("HDR", "HEADER", "PINHEADER", "FEMALE", "CONN-TH", "XH2.54", "KF301", "KF128"))) and not any(k in txt for k in ("1.27", "FPC", "FFC", "0402", "0603", "0805")):
            return (8.50, "package_catalog", "Header-2.54mm")
        if "1.27" in txt and any(k in txt for k in ("HDR", "HEADER", "PIN")):
            return (4.50, "package_catalog", "Header-1.27mm")
    if any(k in txt for k in ("3225", "5032", "2520", "2016", "3215")) and (des_u.startswith(("Y", "X")) or any(k in txt for k in ("XTAL", "CRYSTAL", "OSC", "MHZ", "32.768", "SX3M"))):
        return (0.80, "package_catalog", "SMD-XTAL")
    if des_u.startswith("L") or any(k in txt for k in ("IND", "CDRH", "SWPA", "IHLP", "SRP", "FXL")):
        for ikeys, ihz, itag in ((("12X12", "12*12", "1260", "1265", "1270", "CDRH12"), 6.00, "Inductor-12x12"), (("1040", "1050", "10X10", "10*10", "CDRH10"), 4.20, "Inductor-1040"), (("5040",), 4.00, "Inductor-5040"), (("0630", "6030", "0620", "6X6", "6*6", "5X5", "CDRH6"), 3.00, "Inductor-0630"), (("4018", "4020", "0420", "4X4", "3015", "2520"), 2.00, "Inductor-4x4")):
            if any(k in txt for k in ikeys):
                return (ihz, "package_catalog", itag)
    for keys, hz, tag in _Z_HEIGHT_IC_TABLE:
        if any(k in txt for k in keys):
            return (hz, "package_catalog", tag)
    if _PMIC_NAME_RE.search(txt):
        return (0.95, "package_catalog", "QFN/LGA")
    for code, h_val in (("1210", 1.90), ("1206", 1.60), ("0805", 1.25), ("0603", 0.85), ("0402", 0.55), ("0201", 0.35), ("01005", 0.25)):
        if re.search(rf"(?:^|[^0-9]){code}(?:[^0-9]|$)", txt):
            return (h_val, "package_catalog", code)
    return (0.95, "default_fallback", "Passive-SMD") if des_u.startswith(("R", "C")) else (1.50, "default_fallback", "Generic-IC")


def estimate_component_z_height_mm(comp: ComponentPrimitive, doc: PcbDocument | None = None) -> float:
    """Estimate 3D component seated Z-height (mm) above the PCB copper surface."""
    return estimate_component_z_height_detail(comp, doc)[0]


def audit_z_height_limits(
    doc: PcbDocument, *, max_top_z_mm: float | None = None,
    max_bottom_z_mm: float | None = None, height_zones: list[dict[str, Any]] | None = None,
) -> tuple[list[ComponentZHeightProfile], list[ThermalMcadIssue]]:
    """Profile all component Z-heights and check optional global/zone enclosure ceiling constraints."""
    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc)
    profiles: list[ComponentZHeightProfile] = []
    issues: list[ThermalMcadIssue] = []
    parsed_zones = [(str(z.get("name") or f"Zone_{i+1}"), box(float(z["bbox_mil"][0]), float(z["bbox_mil"][1]), float(z["bbox_mil"][2]), float(z["bbox_mil"][3])), str(z.get("side") or "both").lower(), float(z["max_z_mm"])) for i, z in enumerate(height_zones or []) if isinstance(z.get("bbox_mil"), (list, tuple)) and len(z["bbox_mil"]) == 4 and z.get("max_z_mm") is not None]
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        z_mm, h_src, pkg_tag = estimate_component_z_height_detail(comp, doc)
        side = "bottom" if comp.layer_id == 2 else "top"
        bpoly = estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0]
        bx0, by0, bx1, by1 = bpoly.bounds
        cxy = (round(float(bpoly.centroid.x), 2), round(float(bpoly.centroid.y), 2))
        des, part = comp.designator or cid, _extract_device_name(comp) or comp.designator or cid
        profiles.append(ComponentZHeightProfile(cid, des, part, pkg_tag, side, int(comp.layer_id), z_mm, h_src, (round(float(bx0), 2), round(float(by0), 2), round(float(bx1), 2), round(float(by1), 2)), cxy))
        if z_mm <= 0.0:
            continue
        checks = [(f"global_{side}", float(lim)) for lim in [max_bottom_z_mm if side == "bottom" else max_top_z_mm] if lim is not None and z_mm > float(lim) + 1e-6]
        checks.extend((zn, zl) for zn, zp, zs, zl in parsed_zones if zs in ("both", side) and bpoly.intersects(zp) and z_mm > zl + 1e-6)
        for zname, zlim in checks:
            over = z_mm - zlim
            sev = "CRITICAL" if (over > 0.5 or z_mm >= zlim * 1.15) else "WARNING"
            issues.append(ThermalMcadIssue("MCAD_Z_HEIGHT_EXCEEDED", sev, "CONFIRMED", "mcad_z_height", f"Component `{des}` (`{part}`, {pkg_tag}, {side}) height {z_mm:.2f} mm exceeds `{zname}` limit {zlim:.2f} mm by +{over:.2f} mm.", [des], "", cxy, {"zone": zname, "side": side, "z_height_mm": z_mm, "max_z_mm": zlim, "excess_mm": round(over, 2), "package_tag": pkg_tag, "height_source": h_src}))
    return profiles, issues


# ---------------------------------------------------------------------------
# 4. 3D Daughterboard / Plug-In Peripheral Mating Overhang & Keepout Engine
# ---------------------------------------------------------------------------

_MATING_MODULE_CATALOG: dict[str, dict[str, Any]] = {
    "oled_096_i2c": {"module_kind": "oled_096_i2c", "label": '0.96" I2C 4-Pin OLED (27.3x27.8mm)', "width_mil": 1075.0, "forward_mil": 980.0, "back_mil": 95.0, "under_clearance_z_mm": 3.5, "top_z_mm": 11.5, "blocks_top_actuation": True},
    "oled_130_i2c": {"module_kind": "oled_130_i2c", "label": '1.3" I2C 4-Pin OLED (35.5x33.5mm)', "width_mil": 1398.0, "forward_mil": 1200.0, "back_mil": 100.0, "under_clearance_z_mm": 3.5, "top_z_mm": 11.8, "blocks_top_actuation": True},
    "tft_144_spi": {"module_kind": "tft_144_spi", "label": '0.96"/1.44" SPI TFT Module', "width_mil": 1180.0, "forward_mil": 1600.0, "back_mil": 95.0, "under_clearance_z_mm": 3.5, "top_z_mm": 12.0, "blocks_top_actuation": True},
    "tft_180_spi": {"module_kind": "tft_180_spi", "label": '1.8" SPI TFT Module (35x56mm)', "width_mil": 1380.0, "forward_mil": 2050.0, "back_mil": 95.0, "under_clearance_z_mm": 3.5, "top_z_mm": 12.5, "blocks_top_actuation": True},
    "tft_240_spi": {"module_kind": "tft_240_spi", "label": '2.4" SPI TFT Module (42.5x70mm)', "width_mil": 1670.0, "forward_mil": 2580.0, "back_mil": 105.0, "under_clearance_z_mm": 3.5, "top_z_mm": 13.0, "blocks_top_actuation": True},
    "esp01_2x4": {"module_kind": "esp01_2x4", "label": "ESP-01 2x4P Module", "width_mil": 563.0, "forward_mil": 820.0, "back_mil": 120.0, "under_clearance_z_mm": 8.5, "top_z_mm": 14.5, "blocks_top_actuation": True},
    "nrf24l01_2x4": {"module_kind": "nrf24l01_2x4", "label": "NRF24L01 2x4P Module", "width_mil": 590.0, "forward_mil": 980.0, "back_mil": 120.0, "under_clearance_z_mm": 8.5, "top_z_mm": 14.5, "blocks_top_actuation": True},
}


def _normalize_mating_spec_dict(raw: dict[str, Any]) -> dict[str, Any]:
    kind = str(raw.get("module_kind") or raw.get("preset") or "").strip().lower()
    base = dict(_MATING_MODULE_CATALOG.get(kind, _MATING_MODULE_CATALOG["oled_096_i2c"]))
    if kind:
        base["module_kind"] = kind
    elif any(k in raw for k in ("width_mm", "width_mil", "forward_ext_mm", "forward_mil")):
        base["module_kind"] = "custom"
    if "width_mil" in raw or "width_mm" in raw:
        base["width_mil"] = float(raw["width_mil"]) if "width_mil" in raw else float(raw["width_mm"]) * MM_TO_MIL
    if "back_mil" in raw or "back_ext_mil" in raw or "back_ext_mm" in raw:
        base["back_mil"] = float(raw.get("back_mil", raw.get("back_ext_mil", float(raw.get("back_ext_mm", 0.0)) * MM_TO_MIL)))
    if "forward_mil" in raw or "forward_ext_mil" in raw:
        base["forward_mil"] = float(raw.get("forward_mil", raw.get("forward_ext_mil")))
    elif "forward_ext_mm" in raw:
        base["forward_mil"] = float(raw["forward_ext_mm"]) * MM_TO_MIL
    elif "length_mil" in raw or "length_mm" in raw:
        tot_l = float(raw["length_mil"]) if "length_mil" in raw else float(raw["length_mm"]) * MM_TO_MIL
        base["forward_mil"] = max(200.0, tot_l - float(base.get("back_mil", 115.0)))
    if raw.get("female_socket") is True and "under_clearance_z_mm" not in raw:
        base["under_clearance_z_mm"], base["top_z_mm"] = 8.5, max(float(base["top_z_mm"]), 16.5)
    for k in ("under_clearance_z_mm", "top_z_mm", "overhang_dir_deg"):
        if k in raw:
            base[k] = float(raw[k])
    if "blocks_top_actuation" in raw:
        base["blocks_top_actuation"] = bool(raw["blocks_top_actuation"])
    if "overhang_side" in raw:
        base["overhang_side"] = str(raw["overhang_side"]).strip().upper()
    return base


def _match_catalog_from_text(text: str, pin_count: int = 4) -> dict[str, Any] | None:
    u = (text or "").upper()
    if not u or any(k in u for k in ("FPC", "FFC", "MIPI", "DSI", "0.5MM")):
        return None
    if any(k in u for k in ("OLED", "SSD1306", "SH1106")):
        return dict(_MATING_MODULE_CATALOG["oled_130_i2c" if ("1.3" in u or "130" in u or "SH1106" in u) else "oled_096_i2c"])
    if any(k in u for k in ("TFT", "ST7735", "ST7789", "ILI9341", "LCD_SPI")):
        return dict(_MATING_MODULE_CATALOG["tft_240_spi" if ("2.4" in u or "ILI9341" in u) else ("tft_180_spi" if "1.8" in u else "tft_144_spi")])
    if "ESP-01" in u or "ESP01" in u:
        return dict(_MATING_MODULE_CATALOG["esp01_2x4"])
    if "NRF24" in u:
        return dict(_MATING_MODULE_CATALOG["nrf24l01_2x4"])
    return dict(_MATING_MODULE_CATALOG["tft_144_spi"]) if ("LCD" in u and 4 <= pin_count <= 16) else None


def infer_mating_spec_from_subcircuit(action_or_spec: dict[str, Any] | str | None) -> dict[str, Any] | None:
    """Auto-infer 3D daughterboard mating overhang specification from a keyword, spec dict, or `add_subcircuit` action."""
    if action_or_spec is None:
        return None
    if isinstance(action_or_spec, str):
        return _match_catalog_from_text(action_or_spec)
    if not isinstance(action_or_spec, dict):
        return None
    if isinstance(action_or_spec.get("mating_envelope"), dict):
        return _normalize_mating_spec_dict(action_or_spec["mating_envelope"])
    if any(k in action_or_spec for k in ("module_kind", "width_mil", "width_mm", "forward_mil", "forward_ext_mm", "under_clearance_z_mm")):
        return _normalize_mating_spec_dict(action_or_spec)
    tokens, max_pins = [str(action_or_spec.get("name") or ""), str(action_or_spec.get("subcircuit_name") or "")], 4
    for cs in action_or_spec.get("components") or []:
        if isinstance(cs, dict):
            if isinstance(cs.get("mating_envelope"), dict):
                return _normalize_mating_spec_dict(cs["mating_envelope"])
            tokens.extend([str(cs.get("value") or ""), str(cs.get("package") or ""), str(cs.get("mpn") or "")])
            max_pins = max(max_pins, len(cs.get("pins") or {}))
    return _match_catalog_from_text(" ".join(tokens), pin_count=max_pins)


def _build_overhang_polygon_world(hx_mil: float, hy_mil: float, header_angle_deg: float, layer_id: int, spec: dict[str, Any], *, side_sign: float = 1.0) -> tuple[Polygon, float]:
    half_w, fwd, back = float(spec["width_mil"]) / 2.0, float(spec["forward_mil"]), float(spec.get("back_mil", 115.0))
    local = box(-half_w, -back, half_w, fwd) if side_sign >= 0.0 else box(-half_w, -fwd, half_w, back)
    local_dir = 90.0 if side_sign >= 0.0 else 270.0
    poly = affinity.scale(local, yfact=-1.0, origin=(0.0, 0.0)) if layer_id == 2 else local
    if layer_id == 2:
        local_dir = (-local_dir) % 360.0
    if abs(header_angle_deg) > 1e-6:
        poly = affinity.rotate(poly, header_angle_deg, origin=(0.0, 0.0))
    return affinity.translate(poly, hx_mil, hy_mil), round((local_dir + float(header_angle_deg)) % 360.0, 2)


def _detect_header_pin_row_axis(comp: ComponentPrimitive, pads: list[PadPrimitive]) -> tuple[tuple[float, float], float, float]:
    """Return `((cx, cy), world_row_angle_deg, local_row_axis_deg)` preserving 0°/180° and 90°/270° distinction for vertical-row headers."""
    if len(pads) >= 2:
        cx, cy = sum(p.center_x for p in pads) / len(pads), sum(p.center_y for p in pads) / len(pads)
        xs, ys = [p.center_x - cx for p in pads], [p.center_y - cy for p in pads]
        if (sum(x * x for x in xs) + sum(y * y for y in ys)) > 25.0:
            # Rotate pad offsets into component local frame (-comp.angle) so vertical-pad headers get local_axis ~= 90° and preserve full 360° rotation!
            rad_inv = math.radians(-float(comp.angle))
            ca, sa = math.cos(rad_inv), math.sin(rad_inv)
            lxs = [x * ca - y * sa for x, y in zip(xs, ys)]
            lys = [x * sa + y * ca for x, y in zip(xs, ys)]
            sxx, syy, sxy = sum(x * x for x in lxs), sum(y * y for y in lys), sum(x * y for x, y in zip(lxs, lys))
            local_axis = (math.degrees(0.5 * math.atan2(2.0 * sxy, sxx - syy))) % 180.0
            if local_axis > 135.0:
                local_axis -= 180.0
            world_row_angle = (float(comp.angle) + local_axis) % 360.0
            return ((cx, cy), world_row_angle, local_axis % 180.0)
    return ((float(comp.x), float(comp.y)), float(comp.angle) % 360.0, 0.0)


def _resolve_overhang_polygon_unified(
    hx: float,
    hy: float,
    row_angle_deg: float,
    layer_id: int,
    spec: dict[str, Any],
    *,
    board_poly: Polygon | None,
    forbid_board_overhang: bool,
    enclosure_outline_mil: Polygon | tuple[float, float, float, float] | None,
    side_sign_override: float | None = None,
) -> tuple[Polygon, float]:
    """Single source of truth for overhang polygon & world direction shared by `infer_mating_overhang_envelopes` and `evaluate_candidate_mating_placement`."""
    if "overhang_dir_deg" in spec and spec["overhang_dir_deg"] not in (None, ""):
        t_dir = float(spec["overhang_dir_deg"]) % 360.0
        p_p, d_p = _build_overhang_polygon_world(hx, hy, row_angle_deg, layer_id, spec, side_sign=1.0)
        p_m, d_m = _build_overhang_polygon_world(hx, hy, row_angle_deg, layer_id, spec, side_sign=-1.0)
        return (p_m, d_m) if _shortest_angle_delta_deg(d_m, t_dir) < _shortest_angle_delta_deg(d_p, t_dir) else (p_p, d_p)

    side_sign, dir_resolved = (side_sign_override, True) if side_sign_override is not None else (1.0, False)
    if not dir_resolved:
        ov_side = str(spec.get("overhang_side") or "").strip().upper()
        if ov_side in ("-Y", "-NORMAL", "SOUTH", "MINUS"):
            side_sign, dir_resolved = -1.0, True
        elif ov_side in ("+Y", "+NORMAL", "NORTH", "PLUS"):
            side_sign, dir_resolved = 1.0, True

    if not dir_resolved and board_poly is not None and not forbid_board_overhang and enclosure_outline_mil is None:
        p_p, _ = _build_overhang_polygon_world(hx, hy, row_angle_deg, layer_id, spec, side_sign=1.0)
        p_m, _ = _build_overhang_polygon_world(hx, hy, row_angle_deg, layer_id, spec, side_sign=-1.0)
        in_p = p_p.intersection(board_poly).area / max(p_p.area, 1.0)
        in_m = p_m.intersection(board_poly).area / max(p_m.area, 1.0)
        if in_p < 0.45 and in_m >= in_p + 0.35:
            side_sign = -1.0
    return _build_overhang_polygon_world(hx, hy, row_angle_deg, layer_id, spec, side_sign=side_sign)


def infer_mating_overhang_envelopes(
    doc: PcbDocument, *, explicit_envelopes: dict[str, dict[str, Any]] | list[dict[str, Any]] | None = None,
    forbid_board_overhang: bool = False, enclosure_outline_mil: Polygon | tuple[float, float, float, float] | None = None,
) -> list[MatingOverhangEnvelope]:
    """Infer 3D daughterboard overhang envelopes for display/module headers on `doc`."""
    _, comp_pins, _, comp_pads = _build_comp_maps(doc)
    board_poly, _ = _build_board_outline_geometry(doc)
    explicit_by_des = {k.strip().upper(): _normalize_mating_spec_dict(v) for k, v in explicit_envelopes.items() if isinstance(v, dict)} if isinstance(explicit_envelopes, dict) else ({str(it["designator"]).strip().upper(): _normalize_mating_spec_dict(it) for it in (explicit_envelopes or []) if isinstance(it, dict) and it.get("designator")})

    envelopes: list[MatingOverhangEnvelope] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        des, pads = (comp.designator or cid).strip(), comp_pads.get(cid, [])
        des_u, pin_cnt = des.upper(), max(len(pads), len(comp_pins.get(cid, {})))
        spec = explicit_by_des.get(des_u) or explicit_by_des.get(cid.upper()) or (_normalize_mating_spec_dict(comp.attrs["mating_envelope"]) if isinstance(comp.attrs.get("mating_envelope"), dict) else None)
        if spec is None and 4 <= pin_cnt <= 16:
            spec = _match_catalog_from_text(f"{des} {_comp_search_text(comp)}", pin_count=pin_cnt)
        if spec is None:
            continue
        if "FEMALE" in _comp_search_text(comp).upper() and des_u not in explicit_by_des:
            spec = {**spec, "under_clearance_z_mm": max(float(spec["under_clearance_z_mm"]), 8.5), "top_z_mm": max(float(spec["top_z_mm"]), 16.5)}

        (hx, hy), row_angle, local_axis = _detect_header_pin_row_axis(comp, pads)
        side_override: float | None = None
        ov_side = str(spec.get("overhang_side") or comp.attrs.get("overhang_side") or "").strip().upper()
        if ov_side in ("-Y", "-NORMAL", "SOUTH", "MINUS"):
            side_override = -1.0
        elif ov_side in ("+Y", "+NORMAL", "NORTH", "PLUS"):
            side_override = 1.0
        if side_override is None:
            fp_uuid = str(comp.attrs.get("Footprint") or "")
            fp_bb, pad_bb = (doc.footprint_shape_bboxes.get(fp_uuid) or doc.footprint_body_bboxes.get(fp_uuid)), doc.footprint_pad_bboxes.get(fp_uuid)
            if fp_bb is not None and pad_bb is not None:
                # Check Y-asymmetry for horizontal-row headers, X-asymmetry for vertical-row headers
                is_vert_local = abs(local_axis - 90.0) < 35.0
                neg_ext = (pad_bb[0] - fp_bb[0]) if is_vert_local else (pad_bb[1] - fp_bb[1])
                pos_ext = (fp_bb[2] - pad_bb[2]) if is_vert_local else (fp_bb[3] - pad_bb[3])
                if abs(neg_ext - pos_ext) > 220.0:
                    # For vertical local row (+normal is -X in local frame), +X corresponds to side_sign=-1.0
                    side_override = (1.0 if neg_ext > pos_ext else -1.0) if is_vert_local else (-1.0 if neg_ext > pos_ext else 1.0)
                    fp_back = min(neg_ext, pos_ext)
                    if des_u not in explicit_by_des and 20.0 <= fp_back < float(spec.get("back_mil", 95.0)):
                        spec = {**spec, "back_mil": round(fp_back, 1)}
                elif des_u not in explicit_by_des and pos_ext > 10.0 and neg_ext > 10.0:
                    fp_min_back = min(pos_ext, neg_ext)
                    if 20.0 <= fp_min_back < float(spec.get("back_mil", 95.0)):
                        spec = {**spec, "back_mil": round(fp_min_back, 1)}
        if side_override is None:
            rad_n = math.radians(_build_overhang_polygon_world(hx, hy, row_angle, comp.layer_id, spec, side_sign=1.0)[1])
            proj_origin = (float(comp.x) - hx) * math.cos(rad_n) + (float(comp.y) - hy) * math.sin(rad_n)
            if abs(proj_origin) > 400.0:
                side_override = -1.0 if proj_origin < 0 else 1.0

        poly, w_dir = _resolve_overhang_polygon_unified(
            hx, hy, row_angle, comp.layer_id, spec,
            board_poly=board_poly, forbid_board_overhang=forbid_board_overhang,
            enclosure_outline_mil=enclosure_outline_mil, side_sign_override=side_override,
        )
        bx0, by0, bx1, by1 = poly.bounds
        envelopes.append(MatingOverhangEnvelope(cid, des, str(spec["module_kind"]), _extract_device_name(comp) or str(spec.get("label") or des), "bottom" if comp.layer_id == 2 else "top", int(comp.layer_id), (round(hx, 2), round(hy, 2)), round(row_angle, 2), w_dir, float(spec["under_clearance_z_mm"]), float(spec["top_z_mm"]), (round(float(bx0), 2), round(float(by0), 2), round(float(bx1), 2), round(float(by1), 2)), poly, bool(spec.get("blocks_top_actuation", True))))
    return envelopes


def _collect_rf_antenna_zones(doc: PcbDocument) -> list[tuple[str, Polygon]]:
    zones: list[tuple[str, Polygon]] = []
    if (ant_rect := detect_antenna_zone(doc)) is not None:
        zones.append(("ANT_ZONE", box(ant_rect[0], ant_rect[1], ant_rect[0] + ant_rect[2], ant_rect[1] + ant_rect[3])))
    for rg in doc.regions.values():
        if any(k in (rg.name or "").upper() for k in ("ANT", "RADIAT", "RF_KEEPOUT", "WIFI", "BLE")) and isinstance(rp := parse_complex_polygon(rg.path), Polygon) and not rp.is_empty:
            zones.append((rg.name or f"REGION_{rg.id}", rp))
    for cid, comp in doc.components.items():
        comb = "" if is_component_dnp(comp) else _comp_search_text(comp).upper()
        if not comb or not any(kw in comb for kw in PCB_ANTENNA_MODULE_KEYWORDS) or any(ext in comb for ext in ("WROOM-1U", "WROOM-32U", "WROOM-02U", "-1U-", "-32U")):
            continue
        fp_uuid = str(comp.attrs.get("Footprint") or "")
        pad_bb, body_bb = doc.footprint_pad_bboxes.get(fp_uuid), doc.footprint_body_bboxes.get(fp_uuid)
        local_ant: Polygon | None = None
        if pad_bb and body_bb:
            px0, py0, px1, py1 = pad_bb
            bx0, by0, bx1, by1 = body_bb
            best_ov, best_box = max([(by1 - py1, box(bx0, py1 + 10.0, bx1, by1)), (py0 - by0, box(bx0, by0, bx1, py0 - 10.0)), (bx1 - px1, box(px1 + 10.0, by0, bx1, by1)), (px0 - bx0, box(bx0, by0, px0 - 10.0, by1))], key=lambda t: t[0])
            local_ant = best_box if best_ov >= 110.0 else None
        w_ant = affinity.scale(local_ant or box(-340.0, 355.0, 340.0, 620.0), yfact=-1.0 if comp.layer_id == 2 else 1.0, origin=(0.0, 0.0))
        zones.append((f"{comp.designator or cid}_PCB_ANTENNA", affinity.translate(affinity.rotate(w_ant, comp.angle, origin=(0.0, 0.0)) if abs(comp.angle) > 1e-6 else w_ant, comp.x, comp.y)))
    return zones


def _is_ui_actuation_or_top_entry_part(comp: ComponentPrimitive, role: str, search_txt: str) -> tuple[bool, str]:
    des_u, u = (comp.designator or "").strip().upper(), search_txt.upper()
    is_semiconductor_or_passive = (
        des_u.startswith(("U", "IC", "R", "C", "L", "D", "Q", "FB"))
        or role in ("ic", "diode", "transistor", "ldo", "dcdc", "pmic", "opamp", "resistor", "capacitor", "inductor", "ferrite_bead", "tvs_esd", "crystal")
        or any(k in u for k in ("SOD-", "SOT-", "SC-70", "SOIC", "TSSOP", "QFN", "BGA", "1N4148", "LVC1G", "3157", "ANALOG SWITCH", "模拟开关", "开关二极管"))
    )
    if re.match(r"^(?:SW|KEY|BTN)\d*$", des_u) or (
        not is_semiconductor_or_passive
        and (role == "switch" or any(k in u for k in ("TACT", "PUSHBUTTON", "DIP-SW", "DIP_SW", "拨码", "按键", "轻触", "微动")))
    ):
        return (True, "tactile_button_or_switch")
    if not des_u.startswith(("R", "C", "L", "D", "Q")) and any(k in u for k in ("VEML", "APDS", "BH1750", "TSL25", "MAX3010", "VL53L", "OPT300", "PHOTODIODE", "环境光", "光学")):
        return (True, "optical_sensor_window")
    return (True, "top_entry_connector") if (des_u.startswith(("USB", "SD", "TF")) and any(k in u for k in ("VERTICAL", "TOP-ENTRY", "立式"))) else (False, "")


def _coerce_enclosure_polygon(enclosure_outline_mil: Any, board_poly: Polygon | None, forbid_board_overhang: bool) -> Polygon | None:
    if isinstance(enclosure_outline_mil, Polygon) and not enclosure_outline_mil.is_empty:
        return enclosure_outline_mil
    if isinstance(enclosure_outline_mil, (tuple, list)) and len(enclosure_outline_mil) == 4:
        return box(float(enclosure_outline_mil[0]), float(enclosure_outline_mil[1]), float(enclosure_outline_mil[2]), float(enclosure_outline_mil[3]))
    return board_poly if (forbid_board_overhang and board_poly is not None) else None


_EDGE_PLUG_CONN_RE = re.compile(r"(?:TYPE[-_]?C|USB[-_]?C|MICRO[-_]?USB|MINI[-_]?USB|USB[-_]?A|RJ45|HR911|HDMI|DC[-_]?005|DC005|TF[-_]|MICRO[-_]?SD|SD[-_]?CARD)", re.IGNORECASE)


def _check_board_edge_plug_corridors(doc: PcbDocument, p2c: dict[str, str], comp_pins: dict[str, dict[str, str]], comp_pads: dict[str, list[PadPrimitive]], roles: dict[str, str], board_poly: Polygon | None) -> list[ThermalMcadIssue]:
    if board_poly is None or board_poly.is_empty:
        return []
    cand_conns: list[tuple[str, ComponentPrimitive, str]] = []
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        des_u, stxt = (comp.designator or cid).strip().upper(), _comp_search_text(comp)
        if des_u.startswith(("U", "R", "C", "L", "Q", "D", "SW", "KEY", "LED")) or not (roles.get(cid) == "connector" or des_u.startswith(("USB", "DC", "RJ", "HDMI", "SD", "TF"))):
            continue
        if _EDGE_PLUG_CONN_RE.search(f"{des_u} {stxt}") and not any(k in stxt.upper() for k in ("VERTICAL", "立式", "FPC", "FFC", "HEADER", "PINHEADER")):
            cand_conns.append((cid, comp, stxt))
    if not cand_conns:
        return []
    issues: list[ThermalMcadIssue] = []
    # Only build full Shapely bodies for >=0.80mm components near candidate edge plugs (exact bbox filter + single Z lookup).
    plug_zones: list[tuple[float, float, float, float]] = []
    for _, comp_c, _ in cand_conns:
        plug_zones.append((comp_c.x - 650.0, comp_c.y - 650.0, comp_c.x + 650.0, comp_c.y + 650.0))
    comp_bodies: dict[str, tuple[ComponentPrimitive, Any, float]] = {}
    for cid_b, comp_b in doc.components.items():
        if is_component_dnp(comp_b):
            continue
        if not any(zx0 <= comp_b.x <= zx1 and zy0 <= comp_b.y <= zy1 for zx0, zy0, zx1, zy1 in plug_zones):
            continue
        zh_b = estimate_component_z_height_mm(comp_b, doc)
        if zh_b >= 0.80:
            comp_bodies[cid_b] = (comp_b, estimate_component_body_polygon(doc, comp_b, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0], zh_b)
    for cid, comp, stxt in sorted(cand_conns, key=lambda it: (it[1].designator or it[0])):
        des = (comp.designator or cid).strip()
        body_poly = comp_bodies[cid][1] if cid in comp_bodies else estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0]
        cx, cy = float(body_poly.centroid.x), float(body_poly.centroid.y)
        bx0, by0, bx1, by1 = body_poly.bounds
        span_w, half_span = max(80.0, min(bx1 - bx0, by1 - by0) * 0.78), max(60.0, 0.5 * max(bx1 - bx0, by1 - by0))

        def _probe(dir_deg: float) -> tuple[bool, list[str]]:
            corr = affinity.translate(affinity.rotate(box(half_span + 8.0, -span_w * 0.42, half_span + 340.0, span_w * 0.42), dir_deg, origin=(0.0, 0.0)), cx, cy)
            inside_ratio = corr.intersection(board_poly).area / max(corr.area, 1.0)
            blk = [ocomp.designator or ocid for ocid, (ocomp, obody, ozh) in comp_bodies.items() if ocid != cid and ocomp.layer_id == comp.layer_id and ozh >= 0.80 and corr.intersects(obody) and corr.intersection(obody).area > 6.0]
            return (True, []) if (not blk and inside_ratio <= 0.80) else ((len(blk) == 0 and inside_ratio <= 0.55), sorted(set(blk)))

        exp_dir = comp.attrs.get("mating_dir_deg")
        mouth_dir: float | None = float(exp_dir) % 360.0 if exp_dir not in (None, "") else None
        if mouth_dir is None and len(smd_pads := [p for p in comp_pads.get(cid, []) if p.layer_id != 12 and _pad_drill_mil(p) <= 1.0]) >= 4:
            sx, sy = sum(p.center_x for p in smd_pads) / len(smd_pads), sum(p.center_y for p in smd_pads) / len(smd_pads)
            if math.hypot(cx - sx, cy - sy) >= 48.0:
                cdir = math.degrees(math.atan2(cy - sy, cx - sx)) % 360.0
                m_tip = Point(cx + math.cos(math.radians(cdir)) * (half_span + 60.0), cy + math.sin(math.radians(cdir)) * (half_span + 60.0))
                r_tip = Point(cx - math.cos(math.radians(cdir)) * (half_span + 40.0), cy - math.sin(math.radians(cdir)) * (half_span + 40.0))
                if board_poly.contains(m_tip) and not board_poly.contains(r_tip):
                    mouth_dir = cdir
        if mouth_dir is not None:
            ok, blk = _probe(mouth_dir)
            if not ok and blk:
                issues.append(ThermalMcadIssue("MCAD_CONNECTOR_MATING_BLOCKED", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"Connector `{des}` (`{_extract_device_name(comp) or des}`) mating mouth points inward at {mouth_dir:.0f}° into blocking components {', '.join(blk[:5])}.", [des] + blk[:5], "", (round(cx, 2), round(cy, 2)), {"mating_direction_deg": round(mouth_dir, 1), "blocking_designators": blk, "detection_mode": "inward_mouth_blocked"}))
            continue
        res4 = [_probe(((float(comp.angle) % 90.0) + k * 90.0) % 360.0) for k in range(4)]
        if all((not ok and len(blk) > 0) for ok, blk in res4):
            least_blk = min((blk for _, blk in res4), key=len)
            issues.append(ThermalMcadIssue("MCAD_CONNECTOR_MATING_BLOCKED", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"Connector `{des}` (`{_extract_device_name(comp) or des}`) is landlocked across all 4 mating directions (nearest blockers: {', '.join(least_blk[:5])}).", [des] + least_blk[:5], "", (round(cx, 2), round(cy, 2)), {"blocking_designators": least_blk, "detection_mode": "all_directions_landlocked"}))
    return issues


def check_mating_overhang_collisions(
    doc: PcbDocument, *, envelopes: list[MatingOverhangEnvelope] | None = None,
    explicit_envelopes: dict[str, dict[str, Any]] | list[dict[str, Any]] | None = None,
    forbid_board_overhang: bool = False, enclosure_outline_mil: Polygon | tuple[float, float, float, float] | None = None,
    check_edge_plug_corridors: bool = True,
) -> list[ThermalMcadIssue]:
    """Audit 3D daughterboard overhang Z-collisions, blocked UI buttons, shadowed antennas, & blocked plug corridors."""
    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    board_poly, _ = _build_board_outline_geometry(doc)
    envs = envelopes if envelopes is not None else infer_mating_overhang_envelopes(doc, explicit_envelopes=explicit_envelopes, forbid_board_overhang=forbid_board_overhang, enclosure_outline_mil=enclosure_outline_mil)
    enclosure_poly = _coerce_enclosure_polygon(enclosure_outline_mil, board_poly, forbid_board_overhang)
    rf_ant_zones = _collect_rf_antenna_zones(doc)
    issues: list[ThermalMcadIssue] = []
    comp_meta = (
        {cid: (comp, estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0], *estimate_component_z_height_detail(comp, doc)[::2]) for cid, comp in doc.components.items() if not is_component_dnp(comp)}
        if envs
        else {}
    )

    for idx_e, env in enumerate(envs):
        opoly = env.overhang_polygon
        if opoly is None or opoly.is_empty:
            continue
        for ocid, (ocomp, obody, oz_mm, opkg) in sorted(comp_meta.items(), key=lambda kv: (kv[1][0].designator or kv[0])):
            if ocid == env.comp_id or int(ocomp.layer_id) != env.layer_id or not opoly.intersects(obody) or opoly.intersection(obody).area <= 4.0:
                continue
            odes, opart, ocxy = ocomp.designator or ocid, _extract_device_name(ocomp) or ocomp.designator or ocid, (round(float(obody.centroid.x), 2), round(float(obody.centroid.y), 2))
            if oz_mm > env.under_clearance_z_mm - 0.3:
                issues.append(ThermalMcadIssue("MCAD_MATING_OVERHANG_COLLISION", "CRITICAL" if oz_mm >= env.under_clearance_z_mm else "WARNING", "CONFIRMED", "mcad_mating_overhang", f"Plugged-in `{env.module_kind}` on `{env.designator}` (Z-clearance {env.under_clearance_z_mm:.2f} mm) collides in 3D with `{odes}` (`{opart}`, {opkg}, Z={oz_mm:.2f} mm).", [env.designator, odes], "", ocxy, {"header_designator": env.designator, "module_kind": env.module_kind, "colliding_designator": odes, "colliding_package": opkg, "component_z_height_mm": oz_mm, "under_clearance_z_mm": env.under_clearance_z_mm, "interference_mm": round(oz_mm - env.under_clearance_z_mm, 2), "subreason": "z_height_interference"}))
            if env.blocks_top_actuation and (ui_res := _is_ui_actuation_or_top_entry_part(ocomp, roles.get(ocid, "other"), _comp_search_text(ocomp)))[0]:
                issues.append(ThermalMcadIssue("UI_ACTUATION_BLOCKED_BY_OVERHANG", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"Plugged-in `{env.module_kind}` on `{env.designator}` overhangs `{odes}` (`{opart}`, {ui_res[1]}, Z={oz_mm:.2f} mm), blocking human actuation / optical access.", [env.designator, odes], "", ocxy, {"header_designator": env.designator, "module_kind": env.module_kind, "blocked_designator": odes, "ui_kind": ui_res[1], "component_z_height_mm": oz_mm, "under_clearance_z_mm": env.under_clearance_z_mm}))
        for oenv in envs[idx_e + 1 :]:
            if oenv.layer_id == env.layer_id and opoly.intersects(oenv.overhang_polygon) and opoly.intersection(oenv.overhang_polygon).area > 10.0:
                z_lo, z_hi = max(env.under_clearance_z_mm, oenv.under_clearance_z_mm), min(env.top_z_mm, oenv.top_z_mm)
                if z_hi >= z_lo - 0.3:
                    ic = opoly.intersection(oenv.overhang_polygon).centroid
                    issues.append(ThermalMcadIssue("MCAD_MATING_OVERHANG_COLLISION", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"3D volume collision between `{env.module_kind}` (`{env.designator}`) and `{oenv.module_kind}` (`{oenv.designator}`).", [env.designator, oenv.designator], "", (round(float(ic.x), 2), round(float(ic.y), 2)), {"header_designator": env.designator, "colliding_designator": oenv.designator, "z_overlap_mm": [round(z_lo, 2), round(z_hi, 2)], "subreason": "daughterboard_3d_volume_overlap"}))
        for ant_lbl, ant_poly in rf_ant_zones:
            if opoly.intersects(ant_poly) and opoly.intersection(ant_poly).area >= 25.0:
                ac, ant_des = opoly.intersection(ant_poly).centroid, ant_lbl.split("_PCB_ANTENNA")[0]
                issues.append(ThermalMcadIssue("MCAD_MATING_OVERHANG_COLLISION", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"Plugged-in `{env.module_kind}` on `{env.designator}` overhangs RF antenna zone `{ant_lbl}`, detuning 2.4 GHz wireless radiation.", [env.designator] + ([ant_des] if ant_des and ant_des not in ("ANT_ZONE", env.designator) else []), "", (round(float(ac.x), 2), round(float(ac.y), 2)), {"header_designator": env.designator, "module_kind": env.module_kind, "antenna_zone": ant_lbl, "overlap_area_mm2": round(opoly.intersection(ant_poly).area * MIL2_TO_MM2, 2), "subreason": "rf_antenna_keepout_shadowed"}))
        if enclosure_poly is not None and not (outside := opoly.difference(enclosure_poly.buffer(5.0))).is_empty and outside.area >= 25.0:
            oc = outside.centroid
            issues.append(ThermalMcadIssue("MCAD_MATING_OVERHANG_COLLISION", "CRITICAL", "CONFIRMED", "mcad_mating_overhang", f"Plugged-in `{env.module_kind}` on `{env.designator}` protrudes {outside.area * MIL2_TO_MM2:.1f} mm² outside the board/enclosure boundary.", [env.designator], "", (round(float(oc.x), 2), round(float(oc.y), 2)), {"header_designator": env.designator, "module_kind": env.module_kind, "protruding_area_mm2": round(outside.area * MIL2_TO_MM2, 2), "subreason": "enclosure_wall_overhang"}))
    if check_edge_plug_corridors:
        issues.extend(_check_board_edge_plug_corridors(doc, p2c, comp_pins, comp_pads, roles, board_poly))
    return issues


def evaluate_candidate_mating_placement(
    doc: PcbDocument, candidate_or_x: tuple[float, float, float, int] | tuple[float, float, float] | float = 0.0,
    y_or_spec: float | dict[str, Any] | str | None = None, angle_deg: float = 0.0, layer_id: int = 1,
    mating_spec: dict[str, Any] | str | None = None, *, x_mil: float | None = None, y_mil: float | None = None,
    test_orientations: bool = True, forbid_board_overhang: bool = True,
    enclosure_outline_mil: Polygon | tuple[float, float, float, float] | None = None,
    exclude_comp_ids: set[str] | None = None,
) -> tuple[bool, float, list[str], Polygon]:
    """Evaluate 3D daughterboard clearance across `(0°, 90°, 180°, 270°)` for `interface_expansion.py`."""
    if isinstance(candidate_or_x, (tuple, list)):
        seq = list(candidate_or_x)
        hx, hy = float(seq[0]), float(seq[1]) if len(seq) >= 2 else 0.0
        hang, hlid = (float(seq[2]) if len(seq) >= 3 else float(angle_deg)), (int(seq[3]) if len(seq) >= 4 else int(layer_id))
    else:
        hx = float(x_mil) if x_mil is not None else float(candidate_or_x)
        hy = float(y_mil) if y_mil is not None else (float(y_or_spec) if isinstance(y_or_spec, (int, float)) else 0.0)
        hang, hlid = float(angle_deg), int(layer_id)
    eff_in = mating_spec if mating_spec is not None else (y_or_spec if not isinstance(y_or_spec, (int, float)) else None)
    if (spec := infer_mating_spec_from_subcircuit(eff_in)) is None:
        return (True, round(hang % 360.0, 2), [], Polygon())

    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    board_poly, _ = _build_board_outline_geometry(doc)
    enclosure_poly = _coerce_enclosure_polygon(enclosure_outline_mil, board_poly, forbid_board_overhang)
    rf_ant_zones = _collect_rf_antenna_zones(doc)
    existing_envs = infer_mating_overhang_envelopes(
        doc, forbid_board_overhang=forbid_board_overhang, enclosure_outline_mil=enclosure_outline_mil
    )
    excl = exclude_comp_ids or set()
    comp_obs = [(comp.designator or cid, estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0], estimate_component_z_height_mm(comp, doc), _is_ui_actuation_or_top_entry_part(comp, roles.get(cid, "other"), _comp_search_text(comp))[0]) for cid, comp in doc.components.items() if cid not in excl and not is_component_dnp(comp) and int(comp.layer_id) == hlid]

    base_ang = round(hang % 360.0, 2)
    cand_angles = [base_ang] + ([round((base_ang + sa) % 360.0, 2) for sa in (90.0, 180.0, 270.0)] if test_orientations else [])
    under_z, top_z, blocks_ui = float(spec["under_clearance_z_mm"]), float(spec["top_z_mm"]), bool(spec.get("blocks_top_actuation", True))
    best_tuple: tuple[int, float, float, list[str], Polygon] | None = None
    for cand_ang in cand_angles:
        opoly, _ = _resolve_overhang_polygon_unified(
            hx, hy, cand_ang, hlid, spec,
            board_poly=board_poly, forbid_board_overhang=forbid_board_overhang,
            enclosure_outline_mil=enclosure_outline_mil,
        )
        blockers = [des for des, bp, zh, ui_blk in comp_obs if opoly.intersects(bp) and opoly.intersection(bp).area > 4.0 and (zh > under_z - 0.3 or (blocks_ui and ui_blk))]
        blockers.extend(eenv.designator for eenv in existing_envs if eenv.comp_id not in excl and eenv.layer_id == hlid and opoly.intersects(eenv.overhang_polygon) and opoly.intersection(eenv.overhang_polygon).area > 10.0 and min(top_z, eenv.top_z_mm) >= max(under_z, eenv.under_clearance_z_mm) - 0.3)
        blockers.extend(f"ANTENNA:{al}" for al, ap in rf_ant_zones if opoly.intersects(ap) and opoly.intersection(ap).area >= 25.0)
        outside_pen = 0.0
        if enclosure_poly is not None and not (outside := opoly.difference(enclosure_poly.buffer(5.0))).is_empty and outside.area >= 25.0:
            blockers.append("BOARD_OUTLINE")
            outside_pen = outside.area
        uniq_blk = sorted(set(blockers))
        item = (len(uniq_blk), outside_pen + (0.0 if abs(cand_ang - base_ang) < 1e-3 else 0.01), cand_ang, uniq_blk, opoly)
        if best_tuple is None or item[:2] < best_tuple[:2]:
            best_tuple = item
            if not uniq_blk:
                break
    assert best_tuple is not None
    return (len(best_tuple[3]) == 0, best_tuple[2], best_tuple[3], best_tuple[4])


# ---------------------------------------------------------------------------
# 5. Unified Orchestrator & Visual Thermal + 3D MCAD Reports (SVG HTML & PNG)
# ---------------------------------------------------------------------------

def check_thermal_mcad_for_preflight_with_report(
    doc: PcbDocument,
) -> tuple[list[ThermalMcadIssue], ThermalAuditReport]:
    """Run steady-state thermal + 3D overhang audit once, returning both issues and `ThermalAuditReport` for reuse."""
    thermal_rep = audit_board_thermals(doc)
    ov_issues = check_mating_overhang_collisions(doc)
    return list(thermal_rep.issues) + ov_issues, thermal_rep


def check_thermal_mcad_for_preflight(doc: PcbDocument) -> list[ThermalMcadIssue]:
    """Fast preflight hook running steady-state IC thermal audit + 3D daughterboard overhang & plug corridor checks."""
    issues, _ = check_thermal_mcad_for_preflight_with_report(doc)
    return issues


def run_thermal_mcad_audit(
    project_or_doc: PcbDocument | str | Path, *, ambient_temp_c: float = 25.0, tj_max_c: float = 125.0,
    tj_warn_c: float = 100.0, rail_load_overrides_ma: dict[str, float] | None = None,
    explicit_anchors: list[str] | None = None, include_ui_controls: bool = True,
    max_top_z_mm: float | None = None, max_bottom_z_mm: float | None = None,
    height_zones: list[dict[str, Any]] | None = None,
    explicit_mating_envelopes: dict[str, dict[str, Any]] | list[dict[str, Any]] | None = None,
    forbid_board_overhang: bool = False, enclosure_outline_mil: Polygon | tuple[float, float, float, float] | None = None,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
) -> ThermalMcadReport:
    """Run complete steady-state thermal + mechanical anchor + 3D Z-height + daughterboard overhang + MCAD keepout audit."""
    doc = project_or_doc if isinstance(project_or_doc, PcbDocument) else parse_epcb2(find_epcb2_files(project_or_doc)[0])
    pname = doc.source_path.parent.parent.name if doc.source_path.parent.name.lower() == "pcb" else doc.source_path.stem
    thermal_rep = audit_board_thermals(doc, ambient_temp_c=ambient_temp_c, tj_max_c=tj_max_c, tj_warn_c=tj_warn_c, rail_load_overrides_ma=rail_load_overrides_ma)
    anchors = detect_mechanical_anchors(doc, explicit_anchors=explicit_anchors, include_ui_controls=include_ui_controls)
    z_profiles, z_issues = audit_z_height_limits(doc, max_top_z_mm=max_top_z_mm, max_bottom_z_mm=max_bottom_z_mm, height_zones=height_zones)
    mating_envs = infer_mating_overhang_envelopes(doc, explicit_envelopes=explicit_mating_envelopes, forbid_board_overhang=forbid_board_overhang, enclosure_outline_mil=enclosure_outline_mil)
    mating_issues = check_mating_overhang_collisions(doc, envelopes=mating_envs, forbid_board_overhang=forbid_board_overhang, enclosure_outline_mil=enclosure_outline_mil)
    mcad_issues: list[ThermalMcadIssue] = []
    if mcad_constraints is not None:
        from .mcad_keepout import audit_mcad_keepout_constraints

        mk_res = audit_mcad_keepout_constraints(doc, mcad_constraints, z_profiles=z_profiles)
        for iss in mk_res.get("issues") or []:
            if isinstance(iss, ThermalMcadIssue):
                mcad_issues.append(iss)
            elif isinstance(iss, dict):
                loc = iss.get("location_mil")
                loc_t = (float(loc[0]), float(loc[1])) if isinstance(loc, (list, tuple)) and len(loc) >= 2 else None
                mcad_issues.append(ThermalMcadIssue(
                    str(iss.get("code") or "MCAD_KEEPOUT"), str(iss.get("severity") or "CRITICAL"),
                    str(iss.get("confidence") or "CONFIRMED"), str(iss.get("category") or "mcad_keepout"),
                    str(iss.get("message") or ""), list(iss.get("designators") or []),
                    str(iss.get("net_name") or ""), loc_t, dict(iss.get("metrics") or {}),
                ))
    all_issues = list(thermal_rep.issues) + z_issues + mating_issues + mcad_issues
    crit_n, warn_n = sum(1 for i in all_issues if i.severity == "CRITICAL"), sum(1 for i in all_issues if i.severity == "WARNING")
    return ThermalMcadReport(pname, thermal_rep, anchors, z_profiles, round(max((p.z_height_mm for p in z_profiles if p.side == "top"), default=0.0), 2), round(max((p.z_height_mm for p in z_profiles if p.side == "bottom"), default=0.0), 2), mating_envs, all_issues, crit_n, warn_n, (crit_n == 0 and warn_n == 0))


def _tj_to_hex_and_rgba(tj_c: float) -> tuple[str, tuple[int, int, int]]:
    return ("#38bdf8", (56, 189, 248)) if tj_c <= 42.0 else (("#10b981", (16, 185, 129)) if tj_c <= 68.0 else (("#eab308", (234, 179, 8)) if tj_c < 100.0 else (("#f97316", (249, 115, 22)) if tj_c < 125.0 else ("#ef4444", (239, 68, 68)))))


def _compute_board_viewport(doc: PcbDocument, envs: list[dict[str, Any]], panel_w: float, panel_h: float, margin_px: float = 34.0) -> tuple[float, float, float, float, float]:
    xs = [ln.start_x for ln in doc.board_outline] + [ln.end_x for ln in doc.board_outline] + [ln.start_x for ln in doc.lines.values()] + [ln.end_x for ln in doc.lines.values()] + [c.x for c in doc.components.values()] + [p.center_x for p in doc.pads.values()]
    ys = [ln.start_y for ln in doc.board_outline] + [ln.end_y for ln in doc.board_outline] + [ln.start_y for ln in doc.lines.values()] + [ln.end_y for ln in doc.lines.values()] + [c.y for c in doc.components.values()] + [p.center_y for p in doc.pads.values()]
    for env in envs:
        if isinstance(bb := env.get("overhang_bbox_mil"), (list, tuple)) and len(bb) == 4:
            xs.extend([float(bb[0]), float(bb[2])])
            ys.extend([float(bb[1]), float(bb[3])])
    xs, ys = xs or [0.0, 1200.0], ys or [0.0, 800.0]
    min_x, max_x, min_y, max_y = min(xs) - 55.0, max(xs) + 55.0, min(ys) - 55.0, max(ys) + 55.0
    span_x, span_y = max(max_x - min_x, 120.0), max(max_y - min_y, 120.0)
    scale = min((panel_w - 2.0 * margin_px) / span_x, (panel_h - 2.0 * margin_px) / span_y)
    return (min_x, min_y, scale, (panel_w - span_x * scale) * 0.5, (panel_h - span_y * scale) * 0.5)


def _poly_to_svg_d(geom: BaseGeometry | None, tx) -> list[str]:
    if geom is None or geom.is_empty:
        return []
    out: list[str] = []
    for poly in ([geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", ()) if isinstance(g, Polygon)]):
        if len(pts := [tx(x, y) for x, y in poly.exterior.coords]) >= 3:
            d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts) + " Z"
            for hole in poly.interiors:
                if len(hpts := [tx(x, y) for x, y in hole.coords]) >= 3:
                    d += " M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in hpts) + " Z"
            out.append(d)
    return out


def _coerce_report_dict(doc: PcbDocument, report: ThermalMcadReport | dict[str, Any] | None) -> dict[str, Any]:
    return run_thermal_mcad_audit(doc).to_dict() if report is None else (report.to_dict() if isinstance(report, ThermalMcadReport) else dict(report))


def render_thermal_mcad_svg_html(
    doc: PcbDocument, report: ThermalMcadReport | dict[str, Any] | None = None, output_path: str | Path | None = None,
) -> str:
    """Render interactive dual-view SVG HTML report (`report_thermal_mcad.html`): Thermal Map + 3D MCAD Overhang Map."""
    rep = _coerce_report_dict(doc, report)
    th = rep.get("thermal") or {}
    t_profiles, anchors, z_profiles, envs, issues = list(th.get("profiles") or []), list(rep.get("mechanical_anchors") or []), list(rep.get("z_height_profiles") or []), list(rep.get("mating_envelopes") or []), list(rep.get("issues") or [])
    esc, svg_w, svg_h = html.escape, 620.0, 440.0
    min_x, min_y, scale, pad_x, pad_y = _compute_board_viewport(doc, envs, svg_w, svg_h)
    tx = lambda wx, wy: (pad_x + (wx - min_x) * scale, svg_h - (pad_y + (wy - min_y) * scale))

    cu_layers = doc.copper_layer_ids() or [1, 2]
    bg_els = [f'<path d="{d}" fill="#0f3d2e" fill-opacity="0.30" fill-rule="evenodd" stroke="#14532d" stroke-width="0.6"/>' for d in _poly_to_svg_d(build_layer_any_ground_geometry(doc, cu_layers[0]), tx)]
    bg_els.extend(f'<line x1="{tx(ln.start_x, ln.start_y)[0]:.1f}" y1="{tx(ln.start_x, ln.start_y)[1]:.1f}" x2="{tx(ln.end_x, ln.end_y)[0]:.1f}" y2="{tx(ln.end_x, ln.end_y)[1]:.1f}" stroke="#334155" stroke-width="{max(0.8, ln.width * scale):.1f}" stroke-opacity="0.7"/>' for ln in doc.lines.values() if ln.layer_id != 11)
    bg_els.extend(f'<line x1="{tx(ln.start_x, ln.start_y)[0]:.1f}" y1="{tx(ln.start_x, ln.start_y)[1]:.1f}" x2="{tx(ln.end_x, ln.end_y)[0]:.1f}" y2="{tx(ln.end_x, ln.end_y)[1]:.1f}" stroke="#eab308" stroke-width="1.8"/>' for ln in doc.board_outline)
    shared_bg = "".join(bg_els)

    t_defs: list[str] = []
    t_els: list[str] = [shared_bg] + [f'<circle cx="{tx(v.center_x, v.center_y)[0]:.1f}" cy="{tx(v.center_x, v.center_y)[1]:.1f}" r="{max(1.4, v.via_diameter * 0.5 * scale):.1f}" fill="#1e293b" stroke="#38bdf8" stroke-width="0.6" stroke-opacity="0.6"/>' for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    for idx_p, tp in enumerate(t_profiles):
        tj, (hex_c, _), gid = float(tp.get("tj_c", 25.0)), _tj_to_hex_and_rgba(float(tp.get("tj_c", 25.0))), f"thGrad_{idx_p}"
        t_defs.append(f'<radialGradient id="{gid}" cx="50%" cy="50%" r="50%"><stop offset="0%" stop-color="{hex_c}" stop-opacity="0.68"/><stop offset="55%" stop-color="{hex_c}" stop-opacity="0.24"/><stop offset="100%" stop-color="{hex_c}" stop-opacity="0.0"/></radialGradient>')
        sx, sy = tx(float(tp["center_xy"][0]), float(tp["center_xy"][1]))
        halo_r = max(24.0, min(88.0, THERMAL_SPREAD_RADIUS_MIL * scale * 0.55))
        tip = esc(f"{tp['designator']} ({tp['part_name']}, {tp['package_family']}): T_J={tj:.1f}°C | P={tp['p_diss_w']:.2f}W | Theta_JA={tp['theta_ja_eff_c_per_w']:.1f}°C/W | Cu={tp['outer_cu_area_mm2']:.1f}mm² | Vias={tp['thermal_via_count']}")
        bx, by = min(svg_w - 195.0, max(8.0, sx + 10.0)), min(svg_h - 24.0, max(18.0, sy - 10.0 + (idx_p % 3 - 1) * 18.0))
        lbl = f"{esc(str(tp['designator']))}: {tj:.1f}°C ({tp['p_diss_w']:.2f}W | {tp['outer_cu_area_mm2']:.0f}mm² | {tp['thermal_via_count']}v)"
        t_els.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="{halo_r:.1f}" fill="url(#{gid})"><title>{tip}</title></circle><circle cx="{sx:.1f}" cy="{sy:.1f}" r="6.5" fill="#020617" stroke="{hex_c}" stroke-width="2.2"><title>{tip}</title></circle><rect x="{bx:.1f}" y="{by - 12.0:.1f}" width="186" height="17" rx="4" fill="#0f172a" fill-opacity="0.92" stroke="{hex_c}" stroke-width="1.2"/><text x="{bx + 5.0:.1f}" y="{by:.1f}" fill="#f8fafc" font-size="10.2" font-family="monospace">{lbl}</text>')

    colliding_des = {d for iss in issues if iss.get("category") == "mcad_mating_overhang" for d in (iss.get("designators") or [])}
    anchor_set = {str(a["designator"]).upper() for a in anchors}
    m_els: list[str] = [shared_bg]
    for zp in z_profiles:
        bb, zh, des = zp["bbox_mil"], float(zp["z_height_mm"]), str(zp["designator"])
        x0, y1 = tx(float(bb[0]), float(bb[1]))
        x1, y0 = tx(float(bb[2]), float(bb[3]))
        rx, ry, rw, rh = min(x0, x1), min(y0, y1), max(4.0, abs(x1 - x0)), max(4.0, abs(y1 - y0))
        is_col, is_anc = des in colliding_des, des.upper() in anchor_set
        sc, fc = ("#ef4444", "#7f1d1d") if is_col else (("#a855f7", "#3b0764") if is_anc else (("#f59e0b" if zh >= 4.5 else "#475569"), "#1e293b"))
        ztip = esc(f"{des} ({zp['package_tag']}, {zp['side']}): Z={zh:.2f}mm")
        m_els.append(f'<rect x="{rx:.1f}" y="{ry:.1f}" width="{rw:.1f}" height="{rh:.1f}" fill="{fc}" fill-opacity="0.65" stroke="{sc}" stroke-width="{1.8 if (is_col or is_anc) else 0.9}"><title>{ztip}</title></rect>')
        if zh >= 1.5:
            bh, bc, cx_p, cy_p = min(26.0, max(4.0, zh * 2.2)), ("#ef4444" if is_col else ("#fbbf24" if zh >= 5.0 else "#38bdf8")), rx + rw * 0.5, ry + rh * 0.5
            m_els.append(f'<rect x="{cx_p - 2.0:.1f}" y="{cy_p - bh:.1f}" width="4.0" height="{bh:.1f}" rx="1" fill="{bc}" fill-opacity="0.9"/>' + (f'<text x="{cx_p + 4.0:.1f}" y="{cy_p - 2.0:.1f}" fill="#e2e8f0" font-size="9.2" font-family="monospace">{esc(des)} {zh:.1f}mm</text>' if (zh >= 3.0 or is_col) else ""))
    m_els.extend(f'<circle cx="{tx(float(a["x_mil"]), float(a["y_mil"]))[0]:.1f}" cy="{tx(float(a["x_mil"]), float(a["y_mil"]))[1]:.1f}" r="5.0" fill="none" stroke="#c084fc" stroke-width="1.6"/><text x="{tx(float(a["x_mil"]), float(a["y_mil"]))[0] + 6.0:.1f}" y="{tx(float(a["x_mil"]), float(a["y_mil"]))[1] + 3.0:.1f}" fill="#e9d5ff" font-size="8.8" font-weight="700" font-family="monospace">[LOCK:{esc(str(a["designator"]))}]</text>' for a in anchors[:28])
    for env in envs:
        if len(verts := (env.get("overhang_vertices_mil") or [])) >= 3:
            pts_str = " ".join(f"{tx(float(vx), float(vy))[0]:.1f},{tx(float(vx), float(vy))[1]:.1f}" for vx, vy in verts)
            oc, fc, fop = ("#ef4444", "url(#ovHatchErr)", "0.85") if env["designator"] in colliding_des else ("#22d3ee", "#06b6d4", "0.18")
            bb = env["overhang_bbox_mil"]
            lx, ly = tx(0.5 * (float(bb[0]) + float(bb[2])), 0.5 * (float(bb[1]) + float(bb[3])))
            m_els.append(f'<polygon points="{pts_str}" fill="{fc}" fill-opacity="{fop}" stroke="{oc}" stroke-width="2.2" stroke-dasharray="7 4"/><text x="{lx - 55.0:.1f}" y="{ly:.1f}" fill="{oc}" font-size="10.5" font-weight="700" font-family="monospace">3D OVERHANG: {esc(str(env["designator"]))} ({esc(str(env["module_kind"]))} Z&gt;={env["under_clearance_z_mm"]:.1f}mm)</text>')

    th_rows = "".join(f"<tr><td><code>{esc(str(p['designator']))}</code></td><td>{esc(str(p['part_name']))}</td><td>{esc(str(p['regulator_kind']).upper())}</td><td>{esc(str(p['package_family']))}</td><td>{p['vin_v']:.2f}V &rarr; {p['vout_v']:.2f}V</td><td>{p['i_load_avg_ma']:.0f} mA</td><td><b>{p['p_diss_w']:.3f} W</b></td><td>{p['outer_cu_area_mm2']:.1f} / {p['inner_cu_area_mm2']:.0f} mm&sup2; ({p['thermal_via_count']}v)</td><td>{p['theta_ja_eff_c_per_w']:.1f} &deg;C/W</td><td style='color:{_tj_to_hex_and_rgba(float(p['tj_c']))[0]};font-weight:700;'>{p['tj_c']:.1f} &deg;C</td></tr>" for p in t_profiles) or "<tr><td colspan='10'>No active power-dissipating regulators detected on board.</td></tr>"
    iss_rows = "".join(f"<tr><td><b style='color:{'#ef4444' if i['severity']=='CRITICAL' else '#f59e0b'}'>{esc(str(i['severity']))}</b></td><td><code>{esc(str(i['code']))}</code></td><td>{esc(','.join(i.get('designators') or []))}</td><td>{esc(str(i['message']))}</td></tr>" for i in issues) or "<tr><td colspan='4' style='color:#34d399;'>0 Thermal / 3D MCAD violations — all steady-state junction temperatures &amp; 3D clearances verified!</td></tr>"
    v_badge = "<span style='background:#7f1d1d;color:#fecaca;padding:4px 10px;border-radius:6px;font-weight:700;'>CRITICAL RISK</span>" if rep.get("critical_count", 0) > 0 else ("<span style='background:#78350f;color:#fde68a;padding:4px 10px;border-radius:6px;font-weight:700;'>WARNING</span>" if rep.get("warning_count", 0) > 0 else "<span style='background:#064e3b;color:#a7f3d0;padding:4px 10px;border-radius:6px;font-weight:700;'>PASS</span>")

    html_out = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"/><title>RF-Pilot Steady-State Thermal &amp; 3D MCAD Audit - {esc(str(rep.get('project_name', 'PCB')))}</title>
<style>body{{background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:22px;}} h1{{margin:0 0 6px;font-size:21px;color:#f8fafc;display:flex;align-items:center;justify-content:space-between;}} h2{{font-size:15px;color:#38bdf8;margin:20px 0 8px;}} .kpis{{display:grid;grid-template-columns:repeat(5,1fr);gap:10px;margin:14px 0;}} .kpi{{background:#0f172a;border:1px solid #1e293b;border-radius:9px;padding:10px 13px;}} .kpi .lbl{{color:#94a3b8;font-size:11.5px;}} .kpi .val{{font-size:17px;font-weight:700;margin-top:3px;color:#f1f5f9;}} .dual{{display:grid;grid-template-columns:1fr 1fr;gap:14px;}} .pane{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:10px;}} .ptitle{{font-size:13px;font-weight:600;color:#cbd5e1;margin-bottom:6px;display:flex;justify-content:space-between;}} svg{{width:100%;height:auto;background:#020617;border-radius:6px;border:1px solid #1e293b;display:block;}} table{{width:100%;border-collapse:collapse;font-size:12.2px;background:#0f172a;border-radius:8px;overflow:hidden;}} th,td{{padding:7px 9px;border-bottom:1px solid #1e293b;text-align:left;}} th{{background:#111827;color:#94a3b8;}} code{{background:#020617;padding:1px 5px;border-radius:4px;color:#7dd3fc;}}</style></head><body>
<h1><span>RF-Pilot Steady-State Thermal Physics &amp; 3D MCAD Overhang Report — {esc(str(rep.get('project_name', 'PCB')))}</span>{v_badge}</h1>
<div class="kpis">
  <div class="kpi"><div class="lbl">Peak Steady-State T_J (T_amb={th.get('ambient_temp_c', 25.0):.0f}&deg;C)</div><div class="val">{th.get('peak_tj_c', 25.0):.1f} &deg;C {f"({esc(str(th.get('peak_designator')))})" if th.get('peak_designator') else ""}</div></div>
  <div class="kpi"><div class="lbl">Power Devices &amp; Total Loss</div><div class="val">{th.get('power_components_evaluated', 0)} ICs &middot; {th.get('total_power_diss_w', 0.0):.2f} W</div></div>
  <div class="kpi"><div class="lbl">Locked Mechanical Anchors</div><div class="val">{len(anchors)} Anchors</div></div>
  <div class="kpi"><div class="lbl">3D Z-Height Envelope (Top / Bot)</div><div class="val">{rep.get('max_top_z_actual_mm', 0.0):.2f} / {rep.get('max_bottom_z_actual_mm', 0.0):.2f} mm</div></div>
  <div class="kpi"><div class="lbl">3D Plug-In Overhangs &amp; Issues</div><div class="val">{len(envs)} Modules &middot; {len(issues)} Issues</div></div>
</div>
<div class="dual">
  <div class="pane"><div class="ptitle"><span>Steady-State PCB Thermal Map (T_J Halos &amp; Heatsink Cu)</span><span style="color:#94a3b8;font-size:11px;">30&deg;C Blue &rarr; 85&deg;C Amber &rarr; 125&deg;C+ Red</span></div><svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}"><defs>{''.join(t_defs)}</defs>{''.join(t_els)}</svg></div>
  <div class="pane"><div class="ptitle"><span>3D Z-Height, Locked Anchors &amp; Daughterboard Mating Overhang Map</span><span style="color:#94a3b8;font-size:11px;">Purple=Locked &middot; Dashed=3D Overhang</span></div><svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}"><defs><pattern id="ovHatchErr" width="10" height="10" patternTransform="rotate(45 0 0)" patternUnits="userSpaceOnUse"><rect width="10" height="10" fill="#7f1d1d" fill-opacity="0.35"/><line x1="0" y1="0" x2="0" y2="10" stroke="#ef4444" stroke-width="2"/></pattern></defs>{''.join(m_els)}</svg></div>
</div>
<h2>1. Steady-State Power IC Junction Temperature (T_J) &amp; Copper Heatsink Audit</h2>
<table><thead><tr><th>Ref</th><th>Part</th><th>Topology</th><th>Package</th><th>Vin &rarr; Vout</th><th>I_load,avg</th><th>P_diss</th><th>Cu Area (Out/In, Vias)</th><th>&Theta;_JA,eff</th><th>Steady T_J</th></tr></thead><tbody>{th_rows}</tbody></table>
<h2>2. Thermal &amp; 3D MCAD Verification Findings ({len(issues)})</h2>
<table><thead><tr><th>Severity</th><th>Rule Code</th><th>Designators</th><th>Engineering Diagnosis &amp; Remedy</th></tr></thead><tbody>{iss_rows}</tbody></table>
</body></html>"""
    if output_path is not None:
        out = Path(output_path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(html_out, encoding="utf-8")
    return html_out


def _load_pillow_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for fname in ("consola.ttf", "segoeui.ttf", "arial.ttf", "msyh.ttc", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(fname, size=size)
        except OSError:
            continue
    return ImageFont.load_default()


def _draw_dashed_polygon_pillow(draw: ImageDraw.ImageDraw, pts: list[tuple[int, int]], color: tuple[int, int, int, int], *, dash_px: int = 11, gap_px: int = 6, width: int = 3) -> None:
    if len(pts) < 2:
        return
    ring = pts + [pts[0]]
    for i in range(len(ring) - 1):
        x0, y0 = ring[i]
        x1, y1 = ring[i + 1]
        if (seg_len := math.hypot(x1 - x0, y1 - y0)) >= 1.0:
            ux, uy, pos = (x1 - x0) / seg_len, (y1 - y0) / seg_len, 0.0
            while pos < seg_len:
                ep = min(seg_len, pos + dash_px)
                draw.line([(int(round(x0 + ux * pos)), int(round(y0 + uy * pos))), (int(round(x0 + ux * ep)), int(round(y0 + uy * ep)))], fill=color, width=width)
                pos += dash_px + gap_px


def render_thermal_mcad_png(
    doc: PcbDocument, report: ThermalMcadReport | dict[str, Any] | None = None,
    output_path: str | Path = "thermal_mcad_overview.png",
) -> Path:
    """Render crisp high-res dual-pane Pillow PNG (`thermal_mcad_overview.png`) of Thermal Map + 3D MCAD Overhangs."""
    rep = _coerce_report_dict(doc, report)
    th = rep.get("thermal") or {}
    t_profiles, anchors, z_profiles, envs, issues = list(th.get("profiles") or []), list(rep.get("mechanical_anchors") or []), list(rep.get("z_height_profiles") or []), list(rep.get("mating_envelopes") or []), list(rep.get("issues") or [])
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    img_w, img_h, panel_w, panel_h = 1840, 960, 880.0, 845.0
    img = Image.new("RGBA", (img_w, img_h), (11, 17, 32, 255))
    draw = ImageDraw.Draw(img, "RGBA")
    f_title, f_sub, f_tag = _load_pillow_font(19), _load_pillow_font(13), _load_pillow_font(11)

    draw.rectangle([0, 0, img_w, 76], fill=(15, 23, 42, 255))
    verdict = "CRITICAL" if rep.get("critical_count", 0) > 0 else ("WARNING" if rep.get("warning_count", 0) > 0 else "PASS")
    draw.text((24, 13), f"RF-Pilot Steady-State Thermal & 3D MCAD Audit: {str(rep.get('project_name', 'PCB'))[:36]} | Peak T_J = {th.get('peak_tj_c', 25.0):.1f} C | Max Z = {rep.get('max_top_z_actual_mm', 0.0):.2f} mm | [{verdict}]", fill=(248, 250, 252, 255), font=f_title)
    draw.text((24, 44), f"Power ICs: {th.get('power_components_evaluated', 0)} (Total P_diss = {th.get('total_power_diss_w', 0.0):.2f} W) | Locked Mechanical Anchors: {len(anchors)} | 3D Plug-In Overhangs: {len(envs)} | Findings: {len(issues)}", fill=(148, 163, 184, 255), font=f_sub)
    min_x, min_y, scale, pad_x, pad_y = _compute_board_viewport(doc, envs, panel_w, panel_h, margin_px=40.0)

    def _draw_base_pcb(ox: int, oy: int, title: str):
        draw.rectangle([ox, oy, int(ox + panel_w), int(oy + panel_h)], fill=(2, 6, 23, 255), outline=(30, 41, 59, 255), width=2)
        draw.text((ox + 14, oy + 10), title, fill=(125, 211, 252, 255), font=f_sub)
        pt = lambda wx, wy: (int(round(ox + pad_x + (wx - min_x) * scale)), int(round(oy + panel_h - (pad_y + (wy - min_y) * scale))))
        for ln in doc.lines.values():
            if ln.layer_id != 11:
                draw.line([pt(ln.start_x, ln.start_y), pt(ln.end_x, ln.end_y)], fill=(51, 65, 85, 190), width=max(1, int(round(ln.width * scale))))
        for ln in doc.board_outline:
            draw.line([pt(ln.start_x, ln.start_y), pt(ln.end_x, ln.end_y)], fill=(234, 179, 8, 255), width=2)
        return pt

    pt_l = _draw_base_pcb(24, 94, f"LEFT: STEADY-STATE PCB THERMAL MAP (T_amb = {th.get('ambient_temp_c', 25.0):.0f} C)")
    halo_layer = Image.new("RGBA", (img_w, img_h), (0, 0, 0, 0))
    hdraw = ImageDraw.Draw(halo_layer, "RGBA")
    for tp in t_profiles:
        _, rgb = _tj_to_hex_and_rgba(float(tp.get("tj_c", 25.0)))
        cx_p, cy_p = pt_l(float(tp["center_xy"][0]), float(tp["center_xy"][1]))
        max_r = int(max(30.0, min(95.0, THERMAL_SPREAD_RADIUS_MIL * scale * 0.55)))
        for frac, alpha in ((1.0, 32), (0.68, 68), (0.38, 125)):
            rr = max(6, int(round(max_r * frac)))
            hdraw.ellipse([cx_p - rr, cy_p - rr, cx_p + rr, cy_p + rr], fill=(rgb[0], rgb[1], rgb[2], alpha))
    img = Image.alpha_composite(img, halo_layer)
    draw = ImageDraw.Draw(img, "RGBA")

    for idx_p, tp in enumerate(t_profiles):
        tj = float(tp.get("tj_c", 25.0))
        _, rgb = _tj_to_hex_and_rgba(tj)
        cx_p, cy_p = pt_l(float(tp["center_xy"][0]), float(tp["center_xy"][1]))
        draw.ellipse([cx_p - 6, cy_p - 6, cx_p + 6, cy_p + 6], fill=(2, 6, 23, 255), outline=(rgb[0], rgb[1], rgb[2], 255), width=2)
        lbl = f"{tp['designator']} {tj:.1f}C | {tp['p_diss_w']:.2f}W | {tp['theta_ja_eff_c_per_w']:.0f}C/W | {tp['outer_cu_area_mm2']:.0f}mm2/{tp['thermal_via_count']}v"
        lx, ly = min(24 + int(panel_w) - 275, max(34, cx_p + 10)), min(94 + int(panel_h) - 28, max(128, cy_p - 10 + (idx_p % 4 - 1) * 20))
        draw.rectangle([lx, ly, lx + 266, ly + 18], fill=(15, 23, 42, 235), outline=(rgb[0], rgb[1], rgb[2], 255), width=1)
        draw.text((lx + 5, ly + 2), lbl[:42], fill=(248, 250, 252, 255), font=f_tag)

    pt_r = _draw_base_pcb(936, 94, "RIGHT: 3D Z-HEIGHT, LOCKED ANCHORS & DAUGHTERBOARD OVERHANGS")
    colliding_des = {d for iss in issues if iss.get("category") == "mcad_mating_overhang" for d in (iss.get("designators") or [])}
    anchor_set = {str(a["designator"]).upper() for a in anchors}
    for zp in z_profiles:
        p0, p1 = pt_r(float(zp["bbox_mil"][0]), float(zp["bbox_mil"][1])), pt_r(float(zp["bbox_mil"][2]), float(zp["bbox_mil"][3]))
        rx0, ry0, rx1, ry1 = min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1])
        des, zh = str(zp["designator"]), float(zp["z_height_mm"])
        is_col, is_anc = des in colliding_des, des.upper() in anchor_set
        out_c = (239, 68, 68, 255) if is_col else ((192, 132, 252, 255) if is_anc else ((245, 158, 11, 220) if zh >= 4.5 else (71, 85, 105, 190)))
        fill_c = (127, 29, 29, 155) if is_col else ((59, 7, 100, 135) if is_anc else (30, 41, 59, 120))
        draw.rectangle([rx0, ry0, max(rx0 + 3, rx1), max(ry0 + 3, ry1)], fill=fill_c, outline=out_c, width=2 if (is_col or is_anc) else 1)
        if zh >= 2.0:
            bh, mx, my = min(28, max(5, int(round(zh * 2.4)))), (rx0 + rx1) // 2, (ry0 + ry1) // 2
            draw.rectangle([mx - 2, my - bh, mx + 2, my], fill=(239, 68, 68, 255) if is_col else ((251, 191, 36, 255) if zh >= 5.0 else (56, 189, 248, 255)))
    for anc in anchors[:24]:
        ax, ay = pt_r(float(anc["x_mil"]), float(anc["y_mil"]))
        draw.text((ax + 5, ay - 6), f"[LOCK:{anc['designator']}]", fill=(233, 213, 255, 255), font=f_tag)

    ov_layer = Image.new("RGBA", (img_w, img_h), (0, 0, 0, 0))
    odraw = ImageDraw.Draw(ov_layer, "RGBA")
    for env in envs:
        if len(verts := (env.get("overhang_vertices_mil") or [])) >= 3:
            pts_px, has_col = [pt_r(float(vx), float(vy)) for vx, vy in verts], (env["designator"] in colliding_des)
            odraw.polygon(pts_px, fill=(239, 68, 68, 64) if has_col else (34, 211, 238, 44))
            _draw_dashed_polygon_pillow(odraw, pts_px, (239, 68, 68, 255) if has_col else (34, 211, 238, 255))
            lx, ly = pt_r(0.5 * (float(env["overhang_bbox_mil"][0]) + float(env["overhang_bbox_mil"][2])), 0.5 * (float(env["overhang_bbox_mil"][1]) + float(env["overhang_bbox_mil"][3])))
            odraw.text((max(946, lx - 85), ly - 6), f"3D OVERHANG: {env['designator']} ({env['module_kind']})", fill=(254, 202, 202, 255) if has_col else (165, 243, 252, 255), font=f_tag)
    img = Image.alpha_composite(img, ov_layer)
    img.convert("RGB").save(out, format="PNG")
    return out
