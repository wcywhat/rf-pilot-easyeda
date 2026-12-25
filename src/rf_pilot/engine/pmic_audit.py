"""Deterministic Multi-Rail PMIC Power Tree, Via-Array Ampacity, BGA Backside Decoupling & Core-Zone Auditor.

Built for complex 4-layer to 8+ layer Linux SoC / BGA / LPDDR / multi-rail PMIC boards (e.g. RK3566 + RK809-5 +
TCS4525 + LPDDR4) as well as compact 2/4-layer MCU/RF boards, working identically whether the EasyEDA Pro `.epcb2`
file contains expanded `PAD` records or bare `COMPONENT` + `PAD_NET` records (`len(doc.pads) == 0`).

Capabilities:
1. 4-tier Component Body / Footprint Box Estimator:
   - Priority 1: footprint component-shape layer 48 (`component_shape_polygon`)
   - Priority 2: expanded `doc.pads` bounding box
   - Priority 3: `3D Model Transform` / `3D Model Title` (`L{mm}-W{mm}` rotated by `comp.angle`)
   - Priority 4: deterministic pin-count (`PAD_NET`) heuristic
2. Hard-Locked Core-Zone Detector (`detect_locked_core_zones`, `build_locked_core_union`):
   - Protects high-density SoC / BGA / LPDDR / DDR / eMMC / multi-rail PMIC zones during surgical PCB edits.
3. Multi-Rail PMIC & External DC-DC Power Tree Builder:
   - Excludes DNP (`NC`/`DNP`) regulators, tracks direct LDO rails and inductor-coupled buck outputs
     (`PMIC/DCDC -> SW net -> Inductor -> Power Rail`) as well as ferrite-bead coupled supply feeds.
4. Core Power Rail Via-Array Ampacity Audit (`PMIC_POWER_VIA_ARRAY_UNDERSIZED`):
   - Reuses `ir_drop.ipc2152_via_temp_rise_c`, `via_resistance_ohm`, `board_thickness_mm`,
     `is_positive_power_rail`, and `infer_rail_nominal_voltage` for 100% consistent barrel physics.
5. BGA Backside High-Frequency Decoupling Distribution Audit (`BGA_BACKSIDE_DECOUPLING_SPARSE`):
   - Verifies backside-under-BGA and perimeter (`<= 180 mil`) high-frequency (`<= 1 uF`) decoupling
     across every core SoC/DDR power rail (`VDD_CPU`, `VDD_GPU`, `VDD_LOGIC`, `VDD_NPU`, `VCC_DDR`, `VCC0V6_DDR`).
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely import affinity
from shapely.geometry import MultiPolygon, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import (
    component_shape_polygon,
    is_ground_net_name,
    pad_to_geometry,
)
from rf_pilot.eprj3.parser import (
    MM_TO_MIL,
    ComponentPrimitive,
    PadPrimitive,
    PcbDocument,
    ViaPrimitive,
    pad_belongs_to_comp_id,
)
from .ir_drop import (
    UM_TO_MIL,
    VIA_PLATING_THICKNESS_UM,
    board_thickness_mm,
    infer_rail_nominal_voltage,
    ipc2152_via_temp_rise_c,
    is_positive_power_rail,
    via_resistance_ohm,
)
from .pi_emc import DCDC_IC_KEYWORDS
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role,
    is_component_dnp,
    parse_capacitance_farad,
    parse_capacitor_voltage_rating,
    parse_resistance_ohm,
)


# ---------------------------------------------------------------------------
# Constants & Deterministic Recognition Patterns
# ---------------------------------------------------------------------------

# IPC-2152 internal barrel / clustered power-via thermal derating relative to
# isolated external barrel rating (`k_internal / k_external = 0.024 / 0.048 = 0.5`).
# With 25 um plating: 6 mil drill -> ~0.74 A @ 20 C (0.55 A @ 10 C);
# 12 mil drill -> ~1.23 A @ 20 C (0.91 A @ 10 C).
INTERNAL_VIA_THERMAL_DERATING = 0.5

_LOCKED_CORE_ZONE_RE = re.compile(
    r"(?:BGA|FBGA|LPDDR|DDR3|DDR4|DDR5|RK35|RK33|STM32H7|IMX|RK809|RK808|RK817|RK806|AXP|PMIC|EMMC|SDINBDG)",
    re.IGNORECASE,
)

_PMIC_NAME_RE = re.compile(
    r"(?:RK809|RK808|RK817|RK806|AXP\d|AXP|TPS65|MAX77|PMIC|DA906|BD718|PCA945|PF810|PF820|LP875|RT503|MP547|MT63|S2MPS)",
    re.IGNORECASE,
)

_EXTRA_DCDC_RE = re.compile(
    r"(?:TCS452|SY80|SY81|SY82|SY72|RT80|RT62|ETA3|ETA8|JW5|SCT2|AOZ|LM25|XL40|XL60|MT24|MT36|TLV62|AP34|RY8|BL80|SGM6|TMI3|TMI8|FP62|STI34)",
    re.IGNORECASE,
)

_EXTRA_LDO_RE = re.compile(
    r"(?:TP5108|AMS1117|LM1117|LM317|ME6211|ME6206|XC6206|RT9013|TLV1117|TLV7|AP2112|HT7333|LD1117|MCP17|MIC5|SGM20|BL919|WL286)",
    re.IGNORECASE,
)

_BOOST_REG_RE = re.compile(
    r"(?:BOOST|SY720|MT3608|TPS61|XL60|SX1308|STEP[-_]?UP|LED[-_]?DRV|BACKLIGHT)",
    re.IGNORECASE,
)

_NON_REGULATOR_BIG_IC_RE = re.compile(
    r"(?:RK35|RK33|STM32|ESP32|ESP8266|IMX|ALLWINNER|H616|RP2040|NRF52|NRF53|LPDDR|DDR3|DDR4|DDR5|"
    r"EMMC|SDINBDG|AP62|AP63|CYW43|RTL87|RTL88|BL602|FPC|HDMI|USB|TYPE[-_]?C|PZ254|AFE03|AFC01|TF-)",
    re.IGNORECASE,
)

_BGA_TITLE_RE = re.compile(
    r"(?:^|[^A-Z0-9])(?:F|T|L|V|U)?BGA(?:[^A-Z]|$)",
    re.IGNORECASE,
)

_EMMC_HINT_RE = re.compile(
    r"(?:EMMC|SDINBDG|KLM8G|KLMAG|KLMBG|MTFC)",
    re.IGNORECASE,
)

_LW_MM_RE = re.compile(
    r"(?:^|[_\-\s])L(\d+(?:\.\d+)?)\s*[-xX×_]\s*W(\d+(?:\.\d+)?)(?:$|[_\-\s])",
    re.IGNORECASE,
)

_WL_MM_RE = re.compile(
    r"(?:^|[_\-\s])W(\d+(?:\.\d+)?)\s*[-xX×_]\s*L(\d+(?:\.\d+)?)(?:$|[_\-\s])",
    re.IGNORECASE,
)

_SMD_PKG_DIMENSIONS_MIL: dict[str, tuple[float, float]] = {
    "0201": (24.0, 12.0),
    "0402": (40.0, 20.0),
    "0603": (63.0, 32.0),
    "0805": (80.0, 50.0),
    "1206": (126.0, 63.0),
    "1210": (126.0, 100.0),
}

_SMALL_DECAP_PKG_RE = re.compile(r"(?:^|[^0-9])(0201|0402|0603)(?:[^0-9]|$)")

# Deterministic core/system power rail peak current profile (Amps)
_EXACT_RAIL_CURRENTS_A: dict[str, float] = {
    "VDD_CPU": 3.0,
    "VDD_ARM": 3.0,
    "VDD_BIG": 3.0,
    "VDD_LIT": 2.0,
    "VDD_LOGIC": 2.0,
    "VDD_CORE": 2.0,
    "VDD_SOC": 2.0,
    "VDD_GPU": 2.0,
    "VDD_NPU": 1.5,
    "VCC_DDR": 1.5,
    "VDD_DDR": 1.5,
    "VDDQ_DDR": 1.5,
    "VDD2_DDR": 1.5,
    "VCC0V6_DDR": 0.8,
    "VDDQ_0V6": 0.8,
    "VTT_DDR": 0.8,
    "VCC1V8_DDR": 0.4,
    "VCC5V0_SYS": 2.5,
    "VCC_5V0_SYS": 2.5,
    "VCC3V3_SYS": 1.5,
    "VCC_3V3_SYS": 1.5,
    "VCC12V_DCIN": 2.0,
    "VCC_12V_DCIN": 2.0,
    "VCC_3V3": 1.0,
    "VDD_3V3": 1.0,
    "3V3": 1.0,
    "VCCA_1V8": 0.5,
    "VCC_1V8": 0.5,
    "VDD_1V8": 0.5,
    "VCC1V8": 0.5,
    "VDDA_0V9": 0.4,
    "VDD_0V9": 0.4,
    "VDDA0V9_IMAGE": 0.35,
    "VDDA0V9_PMU": 0.35,
    "VCC3V3_PMU": 0.4,
    "VCC3V3_SD": 0.4,
    "VCCIO_FLASH": 0.35,
    "VCCIO_SD": 0.35,
    "VCCIO_WL": 0.35,
    "VCCIO_ACODEC": 0.3,
}

# High-current BGA core rails audited for sparse backside / perimeter HF decoupling
_BGA_CORE_RAIL_EXACT = {
    "VDD_CPU",
    "VDD_ARM",
    "VDD_BIG",
    "VDD_LIT",
    "VDD_GPU",
    "VDD_LOGIC",
    "VDD_CORE",
    "VDD_SOC",
    "VDD_NPU",
    "VCC_DDR",
    "VDD_DDR",
    "VDDQ_DDR",
    "VDD2_DDR",
    "VCC0V6_DDR",
    "VDDQ_0V6",
    "VCORE",
}


# ---------------------------------------------------------------------------
# Public Dataclasses (all JSON-serializable via `.to_dict()`)
# ---------------------------------------------------------------------------

@dataclass
class PmicDeviceSummary:
    comp_id: str
    designator: str
    device_name: str
    regulator_kind: str  # "pmic" | "dcdc" | "ldo"
    layer_id: int
    pin_count: int
    center_xy: tuple[float, float]
    input_rails: list[str] = field(default_factory=list)
    output_rails: list[str] = field(default_factory=list)
    inductor_outputs: dict[str, dict[str, str]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PowerRailViaAudit:
    net_name: str
    nominal_v: float | None
    required_current_a: float
    current_source: str  # "user_override" | "engineering_profile"
    via_count: int
    min_required_vias: int
    via_hole_mil: float
    single_via_ampacity_10c_a: float
    single_via_ampacity_20c_a: float
    total_via_capacity_10c_a: float
    total_via_capacity_a: float  # Continuous rating @ 20 C rise
    single_via_resistance_mohm: float
    parallel_via_resistance_mohm: float
    layers_with_copper: list[int] = field(default_factory=list)
    pour_layers: list[int] = field(default_factory=list)
    relies_on_vias: bool = False
    centroid_mil: tuple[float, float] | None = None
    source_regulators: list[str] = field(default_factory=list)
    load_ics: list[str] = field(default_factory=list)
    severity: str | None = None  # "CRITICAL" | "WARNING" | None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BgaDecouplingAudit:
    comp_id: str
    designator: str
    device_name: str
    layer_id: int
    pin_count: int
    center_xy: tuple[float, float]
    body_bbox_mil: tuple[float, float, float, float]
    rails: list[dict[str, Any]] = field(default_factory=list)
    core_rails_checked: int = 0
    sparse_core_rails: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PmicAuditIssue:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str = "pi_pmic"
    message: str = ""
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PmicAuditReport:
    board_thickness_mm: float
    copper_layer_count: int
    pmic_count: int
    dcdc_count: int
    ldo_count: int
    pmic_devices: list[PmicDeviceSummary] = field(default_factory=list)
    power_tree_edges: list[dict[str, Any]] = field(default_factory=list)
    rail_via_audits: list[PowerRailViaAudit] = field(default_factory=list)
    bga_decoupling_audits: list[BgaDecouplingAudit] = field(default_factory=list)
    locked_core_zones: list[dict[str, Any]] = field(default_factory=list)
    critical_count: int = 0
    warning_count: int = 0
    passed: bool = True
    issues: list[PmicAuditIssue] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        # Serialize locked_core_zones safely without raw Shapely Polygon objects
        safe_zones: list[dict[str, Any]] = []
        for z in self.locked_core_zones:
            safe_zones.append({k: v for k, v in z.items() if k != "polygon"})
        return {
            "board_thickness_mm": self.board_thickness_mm,
            "copper_layer_count": self.copper_layer_count,
            "pmic_count": self.pmic_count,
            "dcdc_count": self.dcdc_count,
            "ldo_count": self.ldo_count,
            "pmic_devices": [d.to_dict() for d in self.pmic_devices],
            "power_tree_edges": list(self.power_tree_edges),
            "rail_via_audits": [r.to_dict() for r in self.rail_via_audits],
            "bga_decoupling_audits": [b.to_dict() for b in self.bga_decoupling_audits],
            "locked_core_zones": safe_zones,
            "critical_count": self.critical_count,
            "warning_count": self.warning_count,
            "passed": self.passed,
            "issues": [i.to_dict() for i in self.issues],
        }


# ---------------------------------------------------------------------------
# Internal Net / Pad Mapping & Component Metadata Helpers
# ---------------------------------------------------------------------------

def _is_positive_supply_rail(net_name: str) -> bool:
    """Return True for positive DC supply rails, excluding trailing cathode/negative rails like `LED-`."""
    s = (net_name or "").strip()
    if not s or s.endswith("-"):
        return False
    return is_positive_power_rail(s)


def _infer_effective_rail_voltage(net_name: str) -> float | None:
    """Infer nominal voltage (V), refining core SoC/DDR rails whose names omit numeric digits."""
    u = (net_name or "").strip().upper()
    if not u or is_ground_net_name(u):
        return None
    if u in ("VDD_CPU", "VDD_ARM", "VDD_BIG", "VDD_LIT", "VDD_GPU", "VDD_LOGIC", "VDD_NPU", "VDD_CORE", "VDD_SOC", "VCORE"):
        return 0.9
    if u in ("VCC_DDR", "VDD_DDR", "VDD2_DDR", "VDDQ_DDR"):
        return 1.1
    if u in ("VCC0V6_DDR", "VDDQ_0V6", "VTT_DDR"):
        return 0.6
    return infer_rail_nominal_voltage(net_name)


def _match_pad_to_comp_local(doc: PcbDocument) -> dict[str, str]:
    """Map world `PadPrimitive.id` -> owning `ComponentPrimitive.id` using O(1) prefix buckets."""
    pad_to_comp: dict[str, str] = {}
    if not doc.pads or not doc.components:
        return pad_to_comp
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
            for cid in buckets_4.get(pid[:4], ()):
                if plen > len(cid) and pid.startswith(cid):
                    if pad_belongs_to_comp_id(pid, cid):
                        matched = cid
                        break
                    if fallback_prefix is None:
                        fallback_prefix = cid
        if matched is None and plen > 2:
            for cid in buckets_2.get(pid[:2], ()):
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
                for cid, comp in doc.components.items():
                    gx, gy = int(math.floor(comp.x / 60.0)), int(math.floor(comp.y / 60.0))
                    spatial_grid.setdefault((gx, gy), []).append((cid, comp.x, comp.y))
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


def _build_comp_maps(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> tuple[dict[str, str], dict[str, dict[str, str]], dict[str, set[str]], dict[str, list[PadPrimitive]]]:
    """Return `(pad_to_comp, comp_pins, net_to_comps, comp_pads)` across both bare and expanded `.epcb2` files."""
    p2c = pad_to_comp if pad_to_comp is not None else _match_pad_to_comp_local(doc)
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    comp_pads: dict[str, list[PadPrimitive]] = defaultdict(list)

    for pad in doc.pads.values():
        cid = p2c.get(pad.id)
        if not cid or cid not in doc.components:
            continue
        comp_pads[cid].append(pad)
        if pad.net_name:
            pmap = comp_pins.setdefault(cid, {})
            pkey = pad.num or pad.id
            if pkey not in pmap:
                pmap[pkey] = pad.net_name
            net_to_comps.setdefault(pad.net_name, set()).add(cid)

    return p2c, comp_pins, net_to_comps, comp_pads


def _comp_search_text(comp: ComponentPrimitive) -> str:
    """Concatenate stable identifying metadata strings for regex matching."""
    parts = [
        _extract_device_name(comp),
        str(comp.attrs.get("3D Model Title") or ""),
        str(comp.attrs.get("FootprintName") or ""),
        str(comp.attrs.get("LCSC Part Name") or ""),
        str(comp.attrs.get("Value") or ""),
        str(comp.attrs.get("DeviceTitle") or ""),
    ]
    return " ".join(p for p in parts if p).strip()


def _is_copper_layer(layer_id: int) -> bool:
    return layer_id in (1, 2) or (15 <= layer_id <= 46)


# ---------------------------------------------------------------------------
# 1. Accurate Component Footprint / Body Box Estimation
# ---------------------------------------------------------------------------

def _transform_local_poly(local_poly: Polygon, comp: ComponentPrimitive) -> Polygon:
    """Apply EasyEDA V3 footprint-to-world transform (bottom Y-mirror, CCW rotation, translation)."""
    poly = local_poly
    if comp.layer_id == 2:
        poly = affinity.scale(poly, yfact=-1.0, origin=(0.0, 0.0))
    if abs(comp.angle) > 1e-6:
        poly = affinity.rotate(poly, comp.angle, origin=(0.0, 0.0))
    return affinity.translate(poly, comp.x, comp.y)


def _poly_from_3d_transform(comp: ComponentPrimitive) -> Polygon | None:
    """Parse EasyEDA Pro `3D Model Transform` (`sx,sy,sz,rx,ry,rz,ox,oy,oz` in mil) into world Polygon."""
    raw = comp.attrs.get("3D Model Transform")
    if not raw or not isinstance(raw, str):
        return None
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) < 8:
        return None
    try:
        vals = [float(p) for p in parts[:9]]
    except ValueError:
        return None
    sx, sy = vals[0], vals[1]
    ox, oy = vals[6], vals[7]
    if not (5.0 <= sx <= 6000.0 and 5.0 <= sy <= 6000.0):
        return None
    local = box(ox - sx / 2.0, oy - sy / 2.0, ox + sx / 2.0, oy + sy / 2.0)
    return _transform_local_poly(local, comp)


def _poly_from_3d_title_lw(comp: ComponentPrimitive) -> Polygon | None:
    """Parse `L{mm}-W{mm}` (or `W{mm}-L{mm}`) from `3D Model Title` / `FootprintName` into rotated world Polygon."""
    for key in ("3D Model Title", "FootprintName"):
        raw = comp.attrs.get(key)
        if not raw or not isinstance(raw, str):
            continue
        m_lw = _LW_MM_RE.search(raw)
        if m_lw:
            l_mm, w_mm = float(m_lw.group(1)), float(m_lw.group(2))
            if 0.3 <= l_mm <= 200.0 and 0.3 <= w_mm <= 200.0:
                l_mil = l_mm * MM_TO_MIL
                w_mil = w_mm * MM_TO_MIL
                local = box(-l_mil / 2.0, -w_mil / 2.0, l_mil / 2.0, w_mil / 2.0)
                return _transform_local_poly(local, comp)
        m_wl = _WL_MM_RE.search(raw)
        if m_wl:
            w_mm, l_mm = float(m_wl.group(1)), float(m_wl.group(2))
            if 0.3 <= l_mm <= 200.0 and 0.3 <= w_mm <= 200.0:
                l_mil = l_mm * MM_TO_MIL
                w_mil = w_mm * MM_TO_MIL
                local = box(-l_mil / 2.0, -w_mil / 2.0, l_mil / 2.0, w_mil / 2.0)
                return _transform_local_poly(local, comp)
    return None


def _ensure_polygon(geom: BaseGeometry, fallback_xy: tuple[float, float]) -> Polygon:
    """Coerce any non-empty Shapely geometry into a valid single Polygon."""
    if isinstance(geom, Polygon) and not geom.is_empty:
        return geom
    if geom is not None and not geom.is_empty:
        hull = geom.convex_hull
        if isinstance(hull, Polygon) and not hull.is_empty:
            return hull
        x0, y0, x1, y1 = geom.bounds
        return box(x0, y0, max(x1, x0 + 10.0), max(y1, y0 + 10.0))
    cx, cy = fallback_xy
    return box(cx - 25.0, cy - 25.0, cx + 25.0, cy + 25.0)


def estimate_component_body_polygon(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    comp_pins: dict[str, dict[str, str]] | None = None,
    pad_to_comp: dict[str, str] | None = None,
    *,
    comp_pads: dict[str, list[PadPrimitive]] | None = None,
) -> tuple[Polygon, str]:
    """Estimate world physical body `Polygon` and source tag for `comp`.

    Priority order:
      1. `component_shape_polygon(doc, comp)` (footprint layer 48)
      2. Expanded `doc.pads` bounding box
      3. `3D Model Transform` (exact offset + size) or `L{mm}-W{mm}` from `3D Model Title`
      4. Deterministic pin-count (`PAD_NET`) heuristic
    """
    # Priority 1: footprint component-shape layer (48)
    shape_poly = component_shape_polygon(doc, comp)
    if shape_poly is not None and not shape_poly.is_empty:
        return _ensure_polygon(shape_poly, (comp.x, comp.y)), "footprint_shape_layer48"

    # Priority 2: expanded doc.pads bounding box
    pads_for_comp: list[PadPrimitive]
    if comp_pads is not None:
        pads_for_comp = comp_pads.get(comp.id, [])
    elif pad_to_comp is not None:
        pads_for_comp = [p for pid, p in doc.pads.items() if pad_to_comp.get(pid) == comp.id]
    else:
        pads_for_comp = [p for pid, p in doc.pads.items() if pad_belongs_to_comp_id(pid, comp.id)]

    if pads_for_comp:
        pad_geoms = [pad_to_geometry(p) for p in pads_for_comp]
        merged = unary_union(pad_geoms)
        x0, y0, x1, y1 = merged.bounds
        if (x1 - x0) < 10.0:
            mx = 0.5 * (x0 + x1)
            x0, x1 = mx - 10.0, mx + 10.0
        if (y1 - y0) < 10.0:
            my = 0.5 * (y0 + y1)
            y0, y1 = my - 10.0, my + 10.0
        return box(x0, y0, x1, y1), "expanded_pads"

    # Priority 3a: 3D Model Transform (exact mil size + footprint-origin offset)
    xf_poly = _poly_from_3d_transform(comp)
    if xf_poly is not None and not xf_poly.is_empty:
        return xf_poly, "3d_model_transform"

    # Priority 3b: L{mm}-W{mm} parsed from 3D Model Title / FootprintName
    lw_poly = _poly_from_3d_title_lw(comp)
    if lw_poly is not None and not lw_poly.is_empty:
        return lw_poly, "3d_model_title_lw"

    # Priority 4: heuristic size from pin count / standard package hint
    search_txt = _comp_search_text(comp)
    if _EMMC_HINT_RE.search(search_txt):
        # Standard FBGA-153 eMMC body: 11.5 mm x 13.0 mm
        local = box(-11.5 * MM_TO_MIL / 2.0, -13.0 * MM_TO_MIL / 2.0, 11.5 * MM_TO_MIL / 2.0, 13.0 * MM_TO_MIL / 2.0)
        return _transform_local_poly(local, comp), "package_heuristic_emmc"

    m_smd = _SMALL_DECAP_PKG_RE.search(search_txt)
    if comp_pins is not None:
        pin_cnt = len(comp_pins.get(comp.id, {}))
    else:
        pin_cnt = len(doc.component_pin_nets.get(comp.id, {}))

    if m_smd and pin_cnt <= 4:
        w_mil, h_mil = _SMD_PKG_DIMENSIONS_MIL[m_smd.group(1)]
        local = box(-w_mil / 2.0, -h_mil / 2.0, w_mil / 2.0, h_mil / 2.0)
        return _transform_local_poly(local, comp), "pin_count_heuristic"

    if pin_cnt >= 200:
        side = max(400.0, math.sqrt(pin_cnt) * 26.0)
        w_mil = h_mil = side
    elif pin_cnt >= 48:
        side = max(200.0, math.sqrt(pin_cnt) * 32.0)
        w_mil = h_mil = side
    elif pin_cnt >= 16:
        side = max(120.0, math.sqrt(pin_cnt) * 35.0)
        w_mil = h_mil = side
    elif pin_cnt >= 5:
        side = max(80.0, 50.0 + pin_cnt * 6.0)
        w_mil = h_mil = side
    else:
        w_mil, h_mil = 60.0, 40.0

    local = box(-w_mil / 2.0, -h_mil / 2.0, w_mil / 2.0, h_mil / 2.0)
    return _transform_local_poly(local, comp), "pin_count_heuristic"


def estimate_component_bbox(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    comp_pins: dict[str, dict[str, str]] | None = None,
    pad_to_comp: dict[str, str] | None = None,
) -> tuple[float, float, float, float]:
    """Return world bounding box `(x0, y0, x1, y1)` in mil for `comp`."""
    poly, _ = estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=pad_to_comp)
    x0, y0, x1, y1 = poly.bounds
    return (round(float(x0), 2), round(float(y0), 2), round(float(x1), 2), round(float(y1), 2))


# ---------------------------------------------------------------------------
# 2. Hard-Locked Core-Zone Detector
# ---------------------------------------------------------------------------

def _classify_core_role_tag(search_txt: str, pin_count: int) -> str:
    u = search_txt.upper()
    if _PMIC_NAME_RE.search(u):
        return "pmic"
    if re.search(r"LPDDR|DDR3|DDR4|DDR5", u):
        return "ddr_memory"
    if _EMMC_HINT_RE.search(u):
        return "emmc_storage"
    if re.search(r"RK35|RK33|STM32H7|IMX", u) or (pin_count >= 100 and _BGA_TITLE_RE.search(u)):
        return "soc_bga"
    if _EXTRA_DCDC_RE.search(u) or any(k in u for k in DCDC_IC_KEYWORDS):
        return "dcdc_bga"
    if _BGA_TITLE_RE.search(u):
        return "core_bga"
    return "high_density_ic"


def detect_locked_core_zones(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    *,
    margin_mil: float = 45.0,
) -> list[dict[str, Any]]:
    """Detect high-density SoC / BGA / LPDDR / DDR / eMMC / multi-rail PMIC zones that must remain locked.

    Returns list of dicts with keys:
        `designator`, `part_name`, `role_tag`, `layer_id`, `center_xy`, `bbox_mil`, `polygon`
        (plus `comp_id`, `pin_count`, `body_source`).
    """
    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc, pad_to_comp)
    zones: list[dict[str, Any]] = []
    margin = max(float(margin_mil), 0.0)

    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        pin_cnt = len(comp_pins.get(cid, {}))
        search_txt = _comp_search_text(comp)
        if not (pin_cnt >= 48 or bool(_LOCKED_CORE_ZONE_RE.search(search_txt))):
            continue

        body_poly, body_src = estimate_component_body_polygon(
            doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads
        )
        buffered = body_poly.buffer(margin) if margin > 0.0 else body_poly
        buffered_poly = _ensure_polygon(buffered, (comp.x, comp.y))
        x0, y0, x1, y1 = buffered_poly.bounds
        centroid = buffered_poly.centroid
        dev_name = _extract_device_name(comp)
        role_tag = _classify_core_role_tag(search_txt, pin_cnt)

        zones.append(
            {
                "designator": comp.designator or cid,
                "comp_id": cid,
                "part_name": dev_name,
                "role_tag": role_tag,
                "layer_id": int(comp.layer_id),
                "pin_count": pin_cnt,
                "body_source": body_src,
                "center_xy": (round(float(centroid.x), 2), round(float(centroid.y), 2)),
                "bbox_mil": (round(float(x0), 2), round(float(y0), 2), round(float(x1), 2), round(float(y1), 2)),
                "polygon": buffered_poly,
            }
        )

    return zones


def build_locked_core_union(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    *,
    margin_mil: float = 45.0,
) -> tuple[Polygon | MultiPolygon, list[dict[str, Any]]]:
    """Return `(unioned_locked_geometry, zones)` ready for direct obstacle exclusion in `layout_router.py`."""
    zones = detect_locked_core_zones(doc, pad_to_comp=pad_to_comp, margin_mil=margin_mil)
    if not zones:
        return Polygon(), zones
    unioned = unary_union([z["polygon"] for z in zones])
    if unioned.is_empty:
        return Polygon(), zones
    return unioned, zones  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# 3. Multi-Rail PMIC & External DC-DC Power Tree Builder
# ---------------------------------------------------------------------------

def _is_boost_regulator(search_txt: str) -> bool:
    return bool(_BOOST_REG_RE.search(search_txt))


def _infer_fixed_vout_from_text(comp: ComponentPrimitive, search_txt: str) -> float | None:
    out_attr = comp.attrs.get("Output Voltage")
    if out_attr not in (None, ""):
        m = re.search(r"(\d+(?:\.\d+)?)\s*V", str(out_attr), flags=re.IGNORECASE)
        if m:
            val = float(m.group(1))
            if 0.6 <= val <= 48.0:
                return val
    u = search_txt.upper()
    m_dash = re.search(r"[-_](1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|5\.0|5|9|12)(?:V|[^0-9.]|$)", u)
    if m_dash:
        return float(m_dash.group(1))
    # Compact LDO suffix like TP5108E23E-28 -> 2.8V, TP5108E23E-18 -> 1.8V, AMS1117-33 -> 3.3V
    m_code = re.search(r"[-_](12|15|18|25|28|30|33|50)(?:[^0-9]|$)", u)
    if m_code:
        c = m_code.group(1)
        return float(f"{c[0]}.{c[1]}")
    return None


def _discover_inductor_coupled_rails(
    doc: PcbDocument,
    cid: str,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
) -> tuple[dict[str, dict[str, str]], list[tuple[str, str, str]]]:
    """Find inductor-coupled rails (`SW -> L -> PowerRail`) and ferrite-bead coupled rails (`node -> FB -> PowerRail`).

    Returns `(inductor_rails, bead_rails)` where:
      - `inductor_rails`: `{rail_net: {"inductor": des, "sw_net": sw_net}}`
      - `bead_rails`: `[(rail_net, bead_des, node_net), ...]`
    """
    inductor_rails: dict[str, dict[str, str]] = {}
    bead_rails: list[tuple[str, str, str]] = []
    comp_nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})

    for net in comp_nets:
        if is_ground_net_name(net) or _is_positive_supply_rail(net):
            continue
        for other_cid in sorted(net_to_comps.get(net, set())):
            if other_cid == cid or other_cid not in doc.components:
                continue
            other_comp = doc.components[other_cid]
            if is_component_dnp(other_comp):
                continue
            orole = roles.get(other_cid, "other")
            if orole not in ("inductor", "ferrite_bead"):
                continue
            onets = [n for n in comp_pins.get(other_cid, {}).values() if n]
            unique_onets = set(onets)
            if len(unique_onets) != 2:
                continue
            far_nets = [n for n in unique_onets if n != net]
            if not far_nets:
                continue
            far_net = far_nets[0]
            if not _is_positive_supply_rail(far_net):
                continue
            odes = other_comp.designator or other_cid
            if orole == "inductor":
                inductor_rails.setdefault(far_net, {"inductor": odes, "sw_net": net})
            else:
                bead_rails.append((far_net, odes, net))

    return inductor_rails, bead_rails


def _discover_regulators_and_tree(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
    p2c: dict[str, str],
    comp_pads: dict[str, list[PadPrimitive]],
) -> tuple[list[PmicDeviceSummary], list[dict[str, Any]], set[str]]:
    """Identify all active PMICs, external DC-DC converters, and LDOs, then build hierarchical power-tree edges."""
    # Pre-scan candidates
    candidates: dict[str, dict[str, Any]] = {}
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        role = roles.get(cid, "other")
        if role in (
            "capacitor",
            "resistor",
            "inductor",
            "ferrite_bead",
            "diode",
            "transistor",
            "crystal",
            "tvs_esd",
            "led",
            "connector",
            "switch",
            "testpoint_or_jumper",
        ):
            continue

        pmap = comp_pins.get(cid, {})
        pin_cnt = len(pmap)
        search_txt = _comp_search_text(comp)
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        is_big_non_reg = bool(_NON_REGULATOR_BIG_IC_RE.search(search_txt))

        ind_rails, bead_rails = _discover_inductor_coupled_rails(doc, cid, comp_pins, net_to_comps, roles)
        direct_pos_counts: dict[str, int] = defaultdict(int)
        for nv in pmap.values():
            if nv and _is_positive_supply_rail(nv):
                direct_pos_counts[nv] += 1

        is_pmic_name = bool(_PMIC_NAME_RE.search(search_txt))
        is_dcdc_name = (
            role == "dcdc"
            or any(kw in u_dev for kw in DCDC_IC_KEYWORDS)
            or bool(_EXTRA_DCDC_RE.search(search_txt))
        )
        is_ldo_name = role == "ldo" or bool(_EXTRA_LDO_RE.search(search_txt))
        is_boost = _is_boost_regulator(search_txt)

        # Structural buck / PMIC detection (excludes SoCs, DDR, WiFi modules, FPC headers)
        structural_buck = (not is_big_non_reg) and pin_cnt <= 80 and len(ind_rails) >= 1
        structural_pmic = (not is_big_non_reg) and pin_cnt < 150 and (
            len(ind_rails) >= 2 or (is_dcdc_name and len(set(direct_pos_counts.keys()) | set(ind_rails.keys())) >= 4)
        )

        if is_pmic_name or structural_pmic:
            reg_kind = "pmic"
        elif is_dcdc_name or structural_buck:
            reg_kind = "dcdc"
        elif is_ldo_name:
            reg_kind = "ldo"
        else:
            continue

        # On boost converters (e.g. SY7201 backlight), the inductor sits on the INPUT side (VIN -> L -> SW)
        buck_outputs: dict[str, dict[str, str]] = {}
        boost_ind_inputs: set[str] = set()
        for rail, info in ind_rails.items():
            if is_boost and rail in direct_pos_counts:
                boost_ind_inputs.add(rail)
            else:
                buck_outputs[rail] = info

        candidates[cid] = {
            "comp": comp,
            "dev_name": dev_name,
            "search_txt": search_txt,
            "reg_kind": reg_kind,
            "pin_cnt": pin_cnt,
            "is_boost": is_boost,
            "direct_pos_counts": dict(direct_pos_counts),
            "buck_outputs": buck_outputs,
            "boost_ind_inputs": boost_ind_inputs,
            "bead_rails": bead_rails,
        }

    # Global lookup: rails produced via buck inductor by a regulator
    rail_inductor_producer: dict[str, str] = {}
    for cid, info in candidates.items():
        for rail in info["buck_outputs"]:
            rail_inductor_producer.setdefault(rail.upper(), cid)

    # Separate input vs output rails for every regulator
    summaries: list[PmicDeviceSummary] = []
    edges: list[dict[str, Any]] = []
    regulator_cids: set[str] = set()

    for cid, info in candidates.items():
        comp: ComponentPrimitive = info["comp"]
        reg_kind: str = info["reg_kind"]
        dev_name: str = info["dev_name"]
        search_txt: str = info["search_txt"]
        direct_counts: dict[str, int] = info["direct_pos_counts"]
        buck_outputs: dict[str, dict[str, str]] = info["buck_outputs"]
        boost_ind_inputs: set[str] = info["boost_ind_inputs"]
        bead_rails: list[tuple[str, str, str]] = info["bead_rails"]
        is_boost: bool = info["is_boost"]
        pmeta = doc.component_pin_meta.get(cid, {})

        input_rails: list[str] = []
        output_rails: list[str] = []
        input_set: set[str] = set()
        output_set: set[str] = set()

        # 1. Inductor-coupled buck outputs are confirmed outputs
        for rail in sorted(buck_outputs.keys()):
            output_set.add(rail)

        # 2. Boost input inductor rails are confirmed inputs
        for rail in sorted(boost_ind_inputs):
            input_set.add(rail)

        # 3. Remaining direct positive power rails on `cid`
        remaining_direct = [r for r in sorted(direct_counts.keys()) if r not in output_set and r not in input_set]
        if remaining_direct:
            # Check explicit pin metadata when available
            meta_in: set[str] = set()
            meta_out: set[str] = set()
            for pnum, pnet in comp_pins.get(cid, {}).items():
                if pnet not in remaining_direct:
                    continue
                pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
                if not pname:
                    continue
                if any(k in pname for k in ("VIN", "PVIN", "AVIN", "VBUS", "VSYS", "SUPPLY", "IN")):
                    meta_in.add(pnet)
                elif any(k in pname for k in ("VOUT", "OUT", "VO", "VREG", "LDO", "BUCK")):
                    meta_out.add(pnet)

            fixed_vout = _infer_fixed_vout_from_text(comp, search_txt)
            # Determine voltages across all rails on this regulator (including buck outputs)
            all_v_map: dict[str, float] = {}
            for r in set(remaining_direct) | output_set | input_set:
                rv = _infer_effective_rail_voltage(r)
                if rv is not None:
                    all_v_map[r] = rv
            max_v = max(all_v_map.values()) if all_v_map else None
            min_v = min(all_v_map.values()) if all_v_map else None

            for r in remaining_direct:
                ru = r.upper()
                # (a) Driven by another regulator's buck inductor -> definitely an input bus!
                prod_cid = rail_inductor_producer.get(ru)
                if prod_cid is not None and prod_cid != cid:
                    input_set.add(r)
                    continue

                # (b) Explicit schematic pin name
                if r in meta_in and r not in meta_out:
                    input_set.add(r)
                    continue
                if r in meta_out and r not in meta_in:
                    output_set.add(r)
                    continue

                # (c) Multi-rail PMIC rules
                if reg_kind == "pmic":
                    pin_c = direct_counts.get(r, 1)
                    if pin_c >= 3 or any(k in ru for k in ("DCIN", "VBUS", "VBAT", "VSYS", "5V0_SYS", "3V3_SYS", "12V")):
                        input_set.add(r)
                    else:
                        output_set.add(r)
                    continue

                # (d) Single-channel DC-DC or LDO
                if buck_outputs:
                    # Buck regulator already has its inductor-coupled output -> remaining direct rail is VIN
                    input_set.add(r)
                    continue

                rv = all_v_map.get(r)
                if is_boost:
                    if any(k in ru for k in ("SYS", "5V", "3V3", "VIN", "VBAT", "VBUS", "DCIN")) and not any(
                        k in ru for k in ("LED", "BL", "OUT", "BOOST")
                    ):
                        input_set.add(r)
                    else:
                        output_set.add(r)
                elif fixed_vout is not None and rv is not None:
                    if abs(rv - fixed_vout) / max(fixed_vout, 0.5) <= 0.15:
                        output_set.add(r)
                    elif rv > fixed_vout * 1.12:
                        input_set.add(r)
                    else:
                        output_set.add(r)
                elif max_v is not None and min_v is not None and max_v > min_v + 0.05 and rv is not None:
                    if abs(rv - max_v) <= abs(rv - min_v):
                        input_set.add(r)
                    else:
                        output_set.add(r)
                else:
                    # Ambiguous single-rail fallback: treat SYS/IN/BUS as input, else output
                    if any(k in ru for k in ("DCIN", "VIN", "VBUS", "VBAT", "VSYS", "SYS")):
                        input_set.add(r)
                    else:
                        output_set.add(r)

        # 4. Ferrite-bead coupled supply inputs (e.g. RK809 audio PA VCC5V0_SYS via L8)
        bead_inputs: list[str] = []
        for far_rail, _bdes, _node in bead_rails:
            if far_rail in output_set or far_rail in input_set:
                continue
            if far_rail.upper() in rail_inductor_producer or any(
                k in far_rail.upper() for k in ("SYS", "5V", "12V", "VIN", "VBAT", "VBUS")
            ):
                bead_inputs.append(far_rail)

        # Sort direct inputs by pin count descending so primary supply rail comes first
        direct_inputs_sorted = sorted(input_set, key=lambda r: (-direct_counts.get(r, 0), r))
        input_rails = direct_inputs_sorted + sorted(set(bead_inputs))
        output_rails = sorted(output_set)

        # Refine classification: a candidate promoted to PMIC only if name matches or >= 3 distinct positive output rails
        if reg_kind == "pmic" and not _PMIC_NAME_RE.search(search_txt) and len(output_rails) < 3:
            reg_kind = "dcdc" if buck_outputs else "ldo"
        elif reg_kind in ("dcdc", "ldo") and len(output_rails) >= 3:
            reg_kind = "pmic"

        # Drop false candidates with zero outputs (e.g. lone IC that didn't drive any rail)
        if not output_rails:
            continue

        regulator_cids.add(cid)
        body_poly, _ = estimate_component_body_polygon(
            doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads
        )
        centroid = body_poly.centroid
        summary = PmicDeviceSummary(
            comp_id=cid,
            designator=comp.designator or cid,
            device_name=dev_name,
            regulator_kind=reg_kind,
            layer_id=int(comp.layer_id),
            pin_count=info["pin_cnt"],
            center_xy=(round(float(centroid.x), 2), round(float(centroid.y), 2)),
            input_rails=input_rails,
            output_rails=output_rails,
            inductor_outputs=buck_outputs,
        )
        summaries.append(summary)

        primary_parent = input_rails[0] if input_rails else "(external_input)"
        for out_rail in output_rails:
            ind_info = buck_outputs.get(out_rail)
            edges.append(
                {
                    "parent_rail": primary_parent,
                    "regulator": summary.designator,
                    "regulator_name": summary.device_name,
                    "regulator_kind": summary.regulator_kind,
                    "child_rail": out_rail,
                    "inductor": ind_info["inductor"] if ind_info else None,
                    "sw_net": ind_info["sw_net"] if ind_info else None,
                    "nominal_v": _infer_effective_rail_voltage(out_rail),
                }
            )

    return summaries, edges, regulator_cids


# ---------------------------------------------------------------------------
# 4. Core Power Rail Via-Array Ampacity Audit (IPC-2152 Barrel Physics)
# ---------------------------------------------------------------------------

def single_via_ampacity_a(
    hole_dia_mil: float,
    delta_t_c: float = 20.0,
    *,
    plating_thickness_um: float = VIA_PLATING_THICKNESS_UM,
    internal_derating: float = INTERNAL_VIA_THERMAL_DERATING,
) -> float:
    """Invert `ir_drop.ipc2152_via_temp_rise_c` via binary search to compute single-via ampacity (A).

    Uses 25 um copper barrel plating (matching `ir_drop.VIA_PLATING_THICKNESS_UM`) and applies the
    IPC-2152 internal-barrel / clustered-via derating factor (`0.5`).
    """
    plating_thk_mil = max(float(plating_thickness_um), 5.0) * UM_TO_MIL
    target_dt = max(float(delta_t_c), 1.0)
    hole = max(float(hole_dia_mil), 4.0)

    lo, hi = 0.0, 25.0
    while ipc2152_via_temp_rise_c(hi, hole, plating_thk_mil) < target_dt and hi < 200.0:
        hi *= 2.0
    for _ in range(44):
        mid = 0.5 * (lo + hi)
        if ipc2152_via_temp_rise_c(mid, hole, plating_thk_mil) < target_dt:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi) * max(float(internal_derating), 0.1)


def estimate_rail_peak_current_a(
    net_name: str,
    rail_currents_a: dict[str, float] | None = None,
) -> tuple[float, str]:
    """Return `(peak_current_a, source_tag)` from user override or deterministic engineering profile."""
    if rail_currents_a:
        if net_name in rail_currents_a:
            return max(float(rail_currents_a[net_name]), 0.05), "user_override"
        u_target = net_name.strip().upper()
        for k, v in rail_currents_a.items():
            if k.strip().upper() == u_target:
                return max(float(v), 0.05), "user_override"

    u = net_name.strip().upper()
    if u in _EXACT_RAIL_CURRENTS_A:
        return _EXACT_RAIL_CURRENTS_A[u], "engineering_profile"

    # Pattern matches ordered from highest-current core rails to auxiliary rails
    if any(k in u for k in ("VDD_CPU", "VDD_ARM", "VCORE_CPU")):
        return 3.0, "engineering_profile"
    if any(k in u for k in ("VDD_LOGIC", "VDD_GPU", "VDD_CORE", "VDD_SOC")):
        return 2.0, "engineering_profile"
    if "VDD_NPU" in u:
        return 1.5, "engineering_profile"
    if "0V6" in u and "DDR" in u:
        return 0.8, "engineering_profile"
    if "1V8" in u and "DDR" in u:
        return 0.4, "engineering_profile"
    if "DDR" in u:
        return 1.5, "engineering_profile"
    if "12V" in u and any(k in u for k in ("DCIN", "IN", "SYS", "MAIN", "PWR")):
        return 2.0, "engineering_profile"
    if any(k in u for k in ("5V0_SYS", "5V_SYS", "VSYS_5V")):
        return 2.5, "engineering_profile"
    if any(k in u for k in ("3V3_SYS", "3.3V_SYS", "VSYS_3V3")):
        return 1.5, "engineering_profile"
    if any(k in u for k in ("1V8", "1.8V")):
        return 0.5, "engineering_profile"
    if any(k in u for k in ("0V9", "0.9V")):
        return 0.4, "engineering_profile"
    if any(k in u for k in ("VCCIO", "PMU", "SD", "HDMI", "LED")):
        return 0.35, "engineering_profile"
    if any(k in u for k in ("VBUS", "VBAT", "VSYS", "DCIN", "5V0", "5V")):
        return 1.5, "engineering_profile"
    if any(k in u for k in ("3V3", "3.3V")):
        return 1.0, "engineering_profile"
    return 0.4, "engineering_profile"


def _audit_power_rail_vias(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
    pmic_devices: list[PmicDeviceSummary],
    rail_currents_a: dict[str, float] | None,
    h_board_mm: float,
) -> tuple[list[PowerRailViaAudit], list[PmicAuditIssue]]:
    """Audit via-array current capacity for every multi-layer core/system power rail."""
    audits: list[PowerRailViaAudit] = []
    issues: list[PmicAuditIssue] = []

    # Map uppercase net -> canonical display name + copper layers + pour layers + vias
    net_disp: dict[str, str] = {}
    layers_by_unet: dict[str, set[int]] = defaultdict(set)
    pour_layers_by_unet: dict[str, set[int]] = defaultdict(set)
    vias_by_unet: dict[str, list[ViaPrimitive]] = defaultdict(list)

    for ln in doc.lines.values():
        if ln.net_name and _is_copper_layer(ln.layer_id):
            u = ln.net_name.upper()
            net_disp.setdefault(u, ln.net_name)
            layers_by_unet[u].add(ln.layer_id)
    for ar in doc.arcs.values():
        if ar.net_name and _is_copper_layer(ar.layer_id):
            u = ar.net_name.upper()
            net_disp.setdefault(u, ar.net_name)
            layers_by_unet[u].add(ar.layer_id)
    for pr in doc.pours.values():
        if pr.net_name and _is_copper_layer(pr.layer_id):
            u = pr.net_name.upper()
            net_disp.setdefault(u, pr.net_name)
            layers_by_unet[u].add(pr.layer_id)
            pour_layers_by_unet[u].add(pr.layer_id)
    for fl in doc.fills.values():
        if fl.net_name and fl.fill_style in (0, 1, 2) and _is_copper_layer(fl.layer_id):
            u = fl.net_name.upper()
            net_disp.setdefault(u, fl.net_name)
            layers_by_unet[u].add(fl.layer_id)
            pour_layers_by_unet[u].add(fl.layer_id)
    for pad in doc.pads.values():
        if pad.net_name and _is_copper_layer(pad.layer_id):
            u = pad.net_name.upper()
            net_disp.setdefault(u, pad.net_name)
            layers_by_unet[u].add(pad.layer_id)
    for v in doc.vias.values():
        if v.net_name:
            u = v.net_name.upper()
            net_disp.setdefault(u, v.net_name)
            vias_by_unet[u].append(v)

    # Index regulator-driven rails and regulator designators per rail
    reg_sources_by_unet: dict[str, list[str]] = defaultdict(list)
    reg_rail_unets: set[str] = set()
    reg_cids_by_unet: dict[str, set[str]] = defaultdict(set)
    for dev in pmic_devices:
        for r in dev.output_rails:
            ru = r.upper()
            net_disp.setdefault(ru, r)
            reg_sources_by_unet[ru].append(dev.designator)
            reg_cids_by_unet[ru].add(dev.comp_id)
            if dev.regulator_kind in ("pmic", "dcdc"):
                reg_rail_unets.add(ru)
        if dev.regulator_kind in ("pmic", "dcdc"):
            for r in dev.input_rails:
                ru = r.upper()
                net_disp.setdefault(ru, r)
                reg_rail_unets.add(ru)
                reg_cids_by_unet[ru].add(dev.comp_id)

    # Index multi-pin (>= 20 pin) active ICs per positive supply rail
    multipin_ic_des_by_unet: dict[str, list[str]] = defaultdict(list)
    multipin_ic_cids_by_unet: dict[str, set[str]] = defaultdict(set)
    cids_by_unet: dict[str, set[str]] = defaultdict(set)
    for net, cids in net_to_comps.items():
        if not net:
            continue
        u = net.upper()
        cids_by_unet[u].update(cids)
        if not _is_positive_supply_rail(net):
            continue
        net_disp.setdefault(u, net)
        for cid in sorted(cids):
            comp = doc.components.get(cid)
            if comp is None or is_component_dnp(comp):
                continue
            if roles.get(cid, "other") in ("connector", "switch", "testpoint_or_jumper"):
                continue
            if len(comp_pins.get(cid, {})) >= 20:
                multipin_ic_des_by_unet[u].append(comp.designator or cid)
                multipin_ic_cids_by_unet[u].add(cid)

    _DEDICATED_PWR_CONN_KEYWORDS = (
        "TYPE-C", "TYPE_C", "USB", "JACK", "BARREL", "BATTERY", "DC-", "DC_", "XT30", "XT60",
    )

    def _is_voltage_sense_or_divider_net(unet_k: str) -> bool:
        """Return True if `unet_k` is a high-impedance voltage-sense / resistor-divider node (e.g. RA6E2 USB_VBUS)."""
        # Driven by any PMIC / DC-DC / LDO output -> real supply rail
        if unet_k in reg_sources_by_unet or unet_k in reg_rail_unets:
            return False
        net_cids = [c for c in cids_by_unet.get(unet_k, set()) if c in doc.components and not is_component_dnp(doc.components[c])]
        if not net_cids:
            return False
        has_high_r_to_pwr = False
        has_high_r_to_gnd = False
        max_multipin_ic_pins_on_net = 0
        for cid in net_cids:
            comp = doc.components[cid]
            role_c = roles.get(cid, "other")
            # Driven by a power inductor or ferrite bead -> real power rail
            if role_c in ("inductor", "ferrite_bead", "ldo", "dcdc"):
                return False
            u_des = (comp.designator or "").strip().upper()
            u_search = _comp_search_text(comp).upper()
            # Driven by a dedicated power connector (USB / Type-C / DC jack / Battery — NOT a generic 2.54mm GPIO breakout header!)
            if role_c == "connector" and (
                u_des.startswith(("USB", "DC", "BAT", "PWR", "VIN"))
                or any(kw in u_search for kw in _DEDICATED_PWR_CONN_KEYWORDS)
            ):
                return False
            if role_c == "resistor":
                rv = parse_resistance_ohm(comp)
                if rv is not None and rv >= 100.0:
                    other_nets = [
                        nv for nv in comp_pins.get(cid, {}).values() if nv and nv.upper() != unet_k
                    ]
                    for onet in other_nets:
                        if is_ground_net_name(onet):
                            has_high_r_to_gnd = True
                        elif _is_positive_supply_rail(onet):
                            has_high_r_to_pwr = True
            if cid in multipin_ic_cids_by_unet.get(unet_k, set()):
                pins_here = sum(1 for nv in comp_pins.get(cid, {}).values() if nv and nv.upper() == unet_k)
                if pins_here > max_multipin_ic_pins_on_net:
                    max_multipin_ic_pins_on_net = pins_here
        # Voltage-divider sense net: fed through >=100Ω from a supply rail (with optional GND divider leg) into a single sense pin
        if has_high_r_to_pwr and (has_high_r_to_gnd or max_multipin_ic_pins_on_net <= 1) and max_multipin_ic_pins_on_net <= 1:
            return True
        return False

    candidate_unets = sorted(
        u for u in (reg_rail_unets | set(multipin_ic_des_by_unet.keys()))
        if _is_positive_supply_rail(net_disp.get(u, u)) and not _is_voltage_sense_or_divider_net(u)
    )

    for unet in candidate_unets:
        net_name = net_disp.get(unet, unet)
        vias = vias_by_unet.get(unet, [])
        cu_layers = sorted(layers_by_unet.get(unet, set()))
        pour_layers = sorted(pour_layers_by_unet.get(unet, set()))

        # Must have layer transitions (copper on >= 2 layers OR vias present)
        if len(cu_layers) < 2 and len(vias) == 0:
            continue

        # Check whether the rail actually relies on vias to transfer power between layers
        active_cids = reg_cids_by_unet.get(unet, set()) | multipin_ic_cids_by_unet.get(unet, set())
        active_comp_layers = {
            doc.components[c].layer_id for c in active_cids if c in doc.components and _is_copper_layer(doc.components[c].layer_id)
        }
        same_single_pour_layer = (
            len(cu_layers) == 1
            or (
                len(pour_layers) == 1
                and bool(active_comp_layers)
                and active_comp_layers == set(pour_layers)
                and len(cu_layers) <= 1
            )
        )
        relies_on_vias = (len(cu_layers) >= 2) and (len(vias) > 0) and (not same_single_pour_layer)

        i_peak_a, i_src = estimate_rail_peak_current_a(net_name, rail_currents_a)
        v_nom = _infer_effective_rail_voltage(net_name)

        if vias:
            avg_hole_mil = sum(max(float(v.hole_diameter), 4.0) for v in vias) / len(vias)
            cap_10c_total = sum(single_via_ampacity_a(v.hole_diameter, delta_t_c=10.0) for v in vias)
            cap_20c_total = sum(single_via_ampacity_a(v.hole_diameter, delta_t_c=20.0) for v in vias)
            avg_cap_10c = cap_10c_total / len(vias)
            avg_cap_20c = cap_20c_total / len(vias)
            min_req_vias = max(1, math.ceil(i_peak_a / max(avg_cap_20c, 1e-6)))
            r_single_mohm = via_resistance_ohm(avg_hole_mil, h_board_mm) * 1e3
            # Parallel conductance sum across all vias
            g_total = sum(1.0 / max(via_resistance_ohm(v.hole_diameter, h_board_mm), 1e-9) for v in vias)
            r_parallel_mohm = (1.0 / g_total) * 1e3 if g_total > 0 else r_single_mohm
            cx = sum(v.center_x for v in vias) / len(vias)
            cy = sum(v.center_y for v in vias) / len(vias)
            centroid: tuple[float, float] | None = (round(cx, 2), round(cy, 2))
        else:
            avg_hole_mil = 8.0
            avg_cap_10c = single_via_ampacity_a(avg_hole_mil, delta_t_c=10.0)
            avg_cap_20c = single_via_ampacity_a(avg_hole_mil, delta_t_c=20.0)
            cap_10c_total = 0.0
            cap_20c_total = 0.0
            min_req_vias = max(1, math.ceil(i_peak_a / max(avg_cap_20c, 1e-6)))
            r_single_mohm = via_resistance_ohm(avg_hole_mil, h_board_mm) * 1e3
            r_parallel_mohm = 0.0
            centroid = None

        sev: str | None = None
        if relies_on_vias and len(vias) > 0 and cap_20c_total < i_peak_a * 0.85:
            sev = "CRITICAL" if cap_20c_total < i_peak_a * 0.55 else "WARNING"

        src_regs = sorted(set(reg_sources_by_unet.get(unet, [])))
        load_ics = sorted(set(multipin_ic_des_by_unet.get(unet, [])))

        audit_entry = PowerRailViaAudit(
            net_name=net_name,
            nominal_v=v_nom,
            required_current_a=round(i_peak_a, 3),
            current_source=i_src,
            via_count=len(vias),
            min_required_vias=min_req_vias,
            via_hole_mil=round(avg_hole_mil, 2),
            single_via_ampacity_10c_a=round(avg_cap_10c, 3),
            single_via_ampacity_20c_a=round(avg_cap_20c, 3),
            total_via_capacity_10c_a=round(cap_10c_total, 3),
            total_via_capacity_a=round(cap_20c_total, 3),
            single_via_resistance_mohm=round(r_single_mohm, 3),
            parallel_via_resistance_mohm=round(r_parallel_mohm, 3),
            layers_with_copper=cu_layers,
            pour_layers=pour_layers,
            relies_on_vias=relies_on_vias,
            centroid_mil=centroid,
            source_regulators=src_regs,
            load_ics=load_ics,
            severity=sev,
        )
        audits.append(audit_entry)

        if sev is not None:
            designators = sorted(set(src_regs + load_ics))
            issues.append(
                PmicAuditIssue(
                    code="PMIC_POWER_VIA_ARRAY_UNDERSIZED",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="pi_pmic",
                    message=(
                        f"Power rail `{net_name}` spans copper layers {cu_layers} with only {len(vias)} via(s) "
                        f"(avg {avg_hole_mil:.1f} mil drill, total IPC-2152 capacity {cap_20c_total:.2f} A @ 20°C rise) "
                        f"for estimated {i_peak_a:.2f} A peak load; add at least {max(1, min_req_vias - len(vias))} "
                        f"parallel power via(s) (minimum {min_req_vias} vias recommended)."
                    ),
                    designators=designators,
                    net_name=net_name,
                    location_mil=centroid,
                    metrics={
                        "via_count": len(vias),
                        "min_required_vias": min_req_vias,
                        "total_via_capacity_a": round(cap_20c_total, 3),
                        "total_via_capacity_10c_a": round(cap_10c_total, 3),
                        "required_current_a": round(i_peak_a, 3),
                        "via_hole_mil": round(avg_hole_mil, 2),
                        "single_via_ampacity_10c_a": round(avg_cap_10c, 3),
                        "single_via_ampacity_20c_a": round(avg_cap_20c, 3),
                        "parallel_via_resistance_mohm": round(r_parallel_mohm, 3),
                        "layers_with_copper": cu_layers,
                        "pour_layers": pour_layers,
                    },
                )
            )

    return audits, issues


# ---------------------------------------------------------------------------
# 5. BGA Backside High-Frequency Decoupling Distribution Audit
# ---------------------------------------------------------------------------

def _is_bga_core_rail(net_name: str) -> bool:
    u = net_name.strip().upper()
    if u in _BGA_CORE_RAIL_EXACT:
        return True
    return any(
        u.startswith(prefix)
        for prefix in ("VDD_CPU", "VDD_GPU", "VDD_LOGIC", "VDD_NPU", "VCC_DDR", "VDD_DDR", "VCC0V6_DDR")
    )


def _is_bga_soc_or_ddr(
    comp: ComponentPrimitive,
    cid: str,
    pin_count: int,
    regulator_cids: set[str],
) -> bool:
    """Return True for BGA/FBGA SoC or DDR memory packages (excluding WLCSP/BGA DC-DC regulators)."""
    if is_component_dnp(comp) or cid in regulator_cids:
        return False
    if pin_count >= 100:
        return True
    search_txt = _comp_search_text(comp)
    if _BGA_TITLE_RE.search(search_txt):
        # Also skip explicit small WLCSP regulators that might not have been linked to an inductor
        if _EXTRA_DCDC_RE.search(search_txt) or _PMIC_NAME_RE.search(search_txt):
            return False
        return True
    return False


def _is_qualifying_decap(comp: ComponentPrimitive, comp_pins_for_cap: dict[str, str]) -> tuple[bool, float | None, float | None]:
    """Return `(qualifies, capacitance_f, voltage_rating_v)` for a non-DNP BGA decoupling capacitor."""
    if is_component_dnp(comp):
        return False, None, None
    cap_nets = [n for n in comp_pins_for_cap.values() if n]
    # When both nets are known, ensure one side returns to ground (true shunt decoupling cap)
    if len(set(cap_nets)) >= 2 and not any(is_ground_net_name(n) for n in cap_nets):
        return False, None, None
    cap_f = parse_capacitance_farad(comp)
    v_rate = parse_capacitor_voltage_rating(comp)
    search_txt = _comp_search_text(comp)
    is_small_pkg = bool(_SMALL_DECAP_PKG_RE.search(search_txt))
    if cap_f is not None and cap_f > 22.5e-6 and not is_small_pkg:
        return False, cap_f, v_rate
    return True, cap_f, v_rate


def _audit_bga_decoupling(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
    regulator_cids: set[str],
    p2c: dict[str, str],
    comp_pads: dict[str, list[PadPrimitive]],
) -> tuple[list[BgaDecouplingAudit], list[PmicAuditIssue]]:
    """Audit backside-under-BGA and perimeter (`<= 180 mil`) high-frequency decoupling coverage."""
    audits: list[BgaDecouplingAudit] = []
    issues: list[PmicAuditIssue] = []

    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        pmap = comp_pins.get(cid, {})
        pin_cnt = len(pmap)
        if not _is_bga_soc_or_ddr(comp, cid, pin_cnt, regulator_cids):
            continue

        bga_rails = sorted(
            {
                nv
                for nv in pmap.values()
                if nv and _is_positive_supply_rail(nv) and nv.upper().startswith(("VDD", "VCC", "AVDD", "DVDD", "PVDD", "IOVDD"))
            }
        )
        if not bga_rails:
            continue

        body_poly, _ = estimate_component_body_polygon(
            doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads
        )
        body_expanded_60 = body_poly.buffer(60.0)
        perimeter_zone_180 = body_poly.buffer(180.0)
        bx0, by0, bx1, by1 = body_poly.bounds
        centroid = body_poly.centroid
        bga_des = comp.designator or cid
        dev_name = _extract_device_name(comp)

        rail_summaries: list[dict[str, Any]] = []
        core_rails_checked = 0
        sparse_core_rails: list[str] = []

        for rail in bga_rails:
            is_core = _is_bga_core_rail(rail)
            if is_core:
                core_rails_checked += 1

            backside_caps: list[str] = []
            backside_hf_caps: list[str] = []
            perimeter_caps: list[str] = []
            perimeter_hf_caps: list[str] = []
            v_ratings: list[float] = []

            for ccid in sorted(net_to_comps.get(rail, set())):
                if ccid == cid or ccid not in doc.components:
                    continue
                if roles.get(ccid) != "capacitor":
                    continue
                cap = doc.components[ccid]
                ok, cap_f, v_rate = _is_qualifying_decap(cap, comp_pins.get(ccid, {}))
                if not ok:
                    continue

                # Use expanded pads centroid if available, else component (x, y)
                cpads = comp_pads.get(ccid, [])
                if cpads:
                    pt = Point(
                        sum(p.center_x for p in cpads) / len(cpads),
                        sum(p.center_y for p in cpads) / len(cpads),
                    )
                else:
                    pt = Point(cap.x, cap.y)

                is_hf = cap_f is not None and cap_f <= 1.05e-6
                cdes = cap.designator or ccid
                if cap.layer_id != comp.layer_id and body_expanded_60.contains(pt):
                    backside_caps.append(cdes)
                    if is_hf:
                        backside_hf_caps.append(cdes)
                    if v_rate is not None:
                        v_ratings.append(v_rate)
                elif perimeter_zone_180.contains(pt):
                    perimeter_caps.append(cdes)
                    if is_hf:
                        perimeter_hf_caps.append(cdes)
                    if v_rate is not None:
                        v_ratings.append(v_rate)

            total_near = len(backside_caps) + len(perimeter_caps)
            total_hf = len(backside_hf_caps) + len(perimeter_hf_caps)

            sev: str | None = None
            if is_core:
                if total_near == 0:
                    sev = "CRITICAL"
                elif total_hf == 0:
                    sev = "WARNING"

            if sev is not None:
                sparse_core_rails.append(rail)
                if total_near == 0:
                    msg = (
                        f"BGA {bga_des} ({dev_name}) core power rail `{rail}` has 0 decoupling capacitors "
                        f"on the backside under the BGA or within 180 mil of the BGA perimeter; "
                        f"place low-ESL 0201/0402 100nF–1uF backside decoupling capacitors directly under power balls."
                    )
                else:
                    msg = (
                        f"BGA {bga_des} ({dev_name}) core power rail `{rail}` has {total_near} bulk capacitor(s) near the BGA "
                        f"but 0 high-frequency (<= 1uF) decoupling capacitors on the backside or within 180 mil perimeter; "
                        f"add 0201/0402 100nF–1uF HF decoupling capacitors to suppress high-di/dt core switching impedance."
                    )
                issues.append(
                    PmicAuditIssue(
                        code="BGA_BACKSIDE_DECOUPLING_SPARSE",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="pi_pmic",
                        message=msg,
                        designators=[bga_des] + sorted(backside_caps + perimeter_caps)[:6],
                        net_name=rail,
                        location_mil=(round(float(centroid.x), 2), round(float(centroid.y), 2)),
                        metrics={
                            "bga_designator": bga_des,
                            "bga_part_name": dev_name,
                            "backside_under_bga_cap_count": len(backside_caps),
                            "backside_hf_cap_count": len(backside_hf_caps),
                            "perimeter_near_bga_cap_count": len(perimeter_caps),
                            "perimeter_hf_cap_count": len(perimeter_hf_caps),
                            "total_near_caps": total_near,
                            "total_hf_caps": total_hf,
                            "backside_under_bga_caps": sorted(backside_caps),
                            "perimeter_near_bga_caps": sorted(perimeter_caps),
                        },
                    )
                )

            rail_summaries.append(
                {
                    "net_name": rail,
                    "is_core_rail": is_core,
                    "backside_under_bga_caps": sorted(backside_caps),
                    "backside_hf_caps": sorted(backside_hf_caps),
                    "perimeter_near_bga_caps": sorted(perimeter_caps),
                    "perimeter_hf_caps": sorted(perimeter_hf_caps),
                    "total_near_caps": total_near,
                    "total_hf_caps": total_hf,
                    "min_voltage_rating_v": min(v_ratings) if v_ratings else None,
                    "severity": sev,
                }
            )

        audits.append(
            BgaDecouplingAudit(
                comp_id=cid,
                designator=bga_des,
                device_name=dev_name,
                layer_id=int(comp.layer_id),
                pin_count=pin_cnt,
                center_xy=(round(float(centroid.x), 2), round(float(centroid.y), 2)),
                body_bbox_mil=(round(float(bx0), 2), round(float(by0), 2), round(float(bx1), 2), round(float(by1), 2)),
                rails=rail_summaries,
                core_rails_checked=core_rails_checked,
                sparse_core_rails=sparse_core_rails,
            )
        )

    return audits, issues


# ---------------------------------------------------------------------------
# 6. Public Entry Points
# ---------------------------------------------------------------------------

def audit_pmic_and_bga_power(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    *,
    rail_currents_a: dict[str, float] | None = None,
) -> PmicAuditReport:
    """Run full Multi-Rail PMIC power-tree, via-array ampacity, BGA decoupling & locked core-zone audit."""
    p2c, comp_pins, net_to_comps, comp_pads = _build_comp_maps(doc, pad_to_comp)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    h_board_mm = board_thickness_mm(doc)
    cu_layers = doc.copper_layer_ids() or [1, 2]

    # 1. Locked core zones
    locked_zones = detect_locked_core_zones(doc, pad_to_comp=p2c)

    # 2. Multi-rail PMIC & external DC-DC/LDO power tree
    pmic_devices, power_tree_edges, regulator_cids = _discover_regulators_and_tree(
        doc, comp_pins, net_to_comps, roles, p2c, comp_pads
    )

    # 3. Core power rail via-array ampacity check
    rail_via_audits, via_issues = _audit_power_rail_vias(
        doc, comp_pins, net_to_comps, roles, pmic_devices, rail_currents_a, h_board_mm
    )

    # 4. BGA backside & perimeter HF decoupling distribution check
    bga_audits, bga_issues = _audit_bga_decoupling(
        doc, comp_pins, net_to_comps, roles, regulator_cids, p2c, comp_pads
    )

    all_issues = via_issues + bga_issues
    crit_cnt = sum(1 for i in all_issues if i.severity == "CRITICAL")
    warn_cnt = sum(1 for i in all_issues if i.severity == "WARNING")

    return PmicAuditReport(
        board_thickness_mm=round(h_board_mm, 3),
        copper_layer_count=len(cu_layers),
        pmic_count=sum(1 for d in pmic_devices if d.regulator_kind == "pmic"),
        dcdc_count=sum(1 for d in pmic_devices if d.regulator_kind == "dcdc"),
        ldo_count=sum(1 for d in pmic_devices if d.regulator_kind == "ldo"),
        pmic_devices=pmic_devices,
        power_tree_edges=power_tree_edges,
        rail_via_audits=rail_via_audits,
        bga_decoupling_audits=bga_audits,
        locked_core_zones=locked_zones,
        critical_count=crit_cnt,
        warning_count=warn_cnt,
        passed=(crit_cnt == 0),
        issues=all_issues,
    )


def check_pmic_and_bga_power(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> list[PmicAuditIssue]:
    """Preflight-compatible entry point returning `list[PmicAuditIssue]`."""
    return audit_pmic_and_bga_power(doc, pad_to_comp=pad_to_comp).issues
