"""Deterministic DC Power Rail IR-Drop & Copper Trace Temperature Rise Analyzer (Rule #80).

Physics-accurate 1D resistive network + sheet-plane bypass model for EasyEDA Pro `.epcb2` boards:
1. Temperature-dependent copper resistivity:
      rho(T) = 1.68e-8 * (1 + 0.00393 * (T - 20.0))  [Ohm*m]   (default T = 55.0 C)
2. Per-layer copper thickness from `doc.layer_phys`, falling back to standard JLCPCB finishes:
      outer layers (L1/L2) = 1.0 oz (35.0 um), inner layers = 0.5 oz (17.5 um).
3. Exact Ohm's law for straight `LINE` and curved `ARC` (`arc.length_mil`) trace segments:
      R_seg = rho(T) * L_m / (W_m * t_m)
4. Cylindrical plated-through-hole via barrel resistance (25 um copper wall plating):
      R_via = rho(T) * h_m / (pi * ((d_hole_m / 2)^2 - (max(d_hole_m / 2 - 25e-6, 1e-6))^2))
5. Solid copper `POUR` / `POURED` / `FILL` plane awareness:
      each connected same-net pour island forms a low-resistance sheet supernode (0.002 Ohm
      node-to-node bypass), preventing false positives on 4+ layer solid power planes while
      still flagging split-plane bridges and unpoured skinny trace trunks.
6. Combined Multi-Source Dijkstra shortest resistive path + exact Kirchhoff Current Law (KCL)
   nodal effective resistance solver so parallel vias and parallel traces automatically receive
   exact parallel resistance reduction.
7. Copper trace temperature rise estimation via IPC-2152 inverse formula:
      I = k * dT^0.44 * A_mil2^0.725  =>  dT = (I / (k * A_mil2^0.725))^(1 / 0.44)

Model boundary:
    "1D trace+via resistive network with sheet-plane bypass; not a 3D irregular copper FEM solver"
"""

from __future__ import annotations

import heapq
import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any

import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.prepared import prep

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_copper_geometry,
    pad_to_geometry,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import (
    MIL_TO_MM,
    ArcPrimitive,
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    ViaPrimitive,
)
from .pi_emc import DCDC_IC_KEYWORDS, LDO_OR_PMIC_KEYWORDS, _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import _infer_nominal_rail_voltage, classify_component_role


# ---------------------------------------------------------------------------
# Physical Constants
# ---------------------------------------------------------------------------
COPPER_RHO_20C_OHM_M = 1.68e-8
COPPER_ALPHA_PER_C = 0.00393
DEFAULT_OPERATING_TEMP_C = 55.0
MIL_TO_M = 25.4e-6
MM_TO_MIL = 1.0 / MIL_TO_MM
UM_TO_MIL = 1.0 / 25.4
DEFAULT_OUTER_COPPER_UM = 35.0  # 1.0 oz finished outer copper
DEFAULT_INNER_COPPER_UM = 17.5  # 0.5 oz inner copper
VIA_PLATING_THICKNESS_UM = 25.0  # 25 um cylindrical barrel copper plating
DEFAULT_BOARD_THICKNESS_MM = 1.6
POUR_SHEET_BYPASS_OHM = 0.002  # Conservative 2 mOhm node-to-node bypass inside connected pour island
POUR_HALF_BYPASS_OHM = POUR_SHEET_BYPASS_OHM / 2.0
ZERO_OHM_CONTRACT_THRESHOLD = 1e-6

IR_DROP_MODEL_BOUNDARY = (
    "1D trace+via resistive network with sheet-plane bypass; not a 3D irregular copper FEM solver"
)

# Keywords for deterministic load current estimation
_HIGH_CURRENT_SOC_KEYWORDS = (
    "ESP32",
    "ESP8266",
    "ESP-",
    "WIFI",
    "WI-FI",
    "AP62",
    "AP63",
    "CYW43",
    "RTL87",
    "RTL88",
    "BL602",
    "RK35",
    "RK33",
    "IMX",
    "ALLWINNER",
    "H616",
    "SIM7",
    "EC20",
    "EC600",
    "AIR780",
    "FPGA",
    "ZYNQ",
    "无线模块",
)

_MCU_KEYWORDS = (
    "STM32",
    "GD32",
    "ATMEGA",
    "ATTINY",
    "RP2040",
    "RP2350",
    "NRF52",
    "NRF53",
    "CH32",
    "LPC",
    "MSP430",
    "SAMD",
    "EFM32",
    "MCU",
    "单片机",
    "微控制器",
    "处理器",
)

_BOOST_REG_KEYWORDS = (
    "BOOST",
    "MT3608",
    "TPS61",
    "XL60",
    "SX1308",
    "STEP-UP",
    "STEP_UP",
)

_DEDICATED_POWER_CONN_KEYWORDS = (
    "TYPE-C",
    "TYPE_C",
    "USB",
    "DC_JACK",
    "DC-JACK",
    "DCJACK",
    "JACK",
    "BARREL",
    "BATTERY",
    "XT30",
    "XT60",
    "KF128",
    "POWER",
)

_NEGATIVE_RAIL_PREFIXES = (
    "-",
    "VEE",
    "VSS",
    "AVSS",
    "DVSS",
    "VNEG",
    "NEG_",
    "N5V",
    "N12V",
    "N3V3",
)


# ---------------------------------------------------------------------------
# Dataclasses (PreflightFinding / PiEmcIssue compatible)
# ---------------------------------------------------------------------------
@dataclass
class IrDropBottleneck:
    primitive_id: str
    kind: str  # "line" | "arc" | "via" | "pour"
    layer_id: int
    width_mil: float  # trace/arc width_mil, or via hole_diameter_mil
    length_mil: float  # trace/arc length_mil, or board height in mil for via
    resistance_mohm: float
    midpoint_mil: tuple[float, float]
    temp_rise_c: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class IrDropPathResult:
    net_name: str
    nominal_v: float
    source_designators: list[str]
    load_designator: str
    load_comp_id: str
    load_pad_id: str
    load_current_a: float
    current_source: str  # "user_override" | "component_estimate"
    path_resistance_mohm: float
    dijkstra_resistance_mohm: float
    delta_v_mv: float
    drop_pct: float
    temp_rise_c: float
    severity: str | None  # "CRITICAL" | "WARNING" | None
    via_count_on_path: int = 0
    uses_pour_plane: bool = False
    bottleneck: IrDropBottleneck | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class IrDropRailResult:
    net_name: str
    nominal_v: float
    source_designators: list[str]
    load_designators: list[str]
    has_pour_plane: bool
    pour_layers: list[int] = field(default_factory=list)
    worst_path_resistance_mohm: float = 0.0
    worst_delta_v_mv: float = 0.0
    worst_drop_pct: float = 0.0
    worst_temp_rise_c: float = 0.0
    worst_severity: str | None = None
    paths: list[IrDropPathResult] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class IrDropFinding:
    """Finding schema matching `PreflightFinding` and `PiEmcIssue` 1:1."""

    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "pi_power"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class IrDropReport:
    ambient_temp_c: float
    copper_resistivity_ohm_m: float
    board_thickness_mm: float
    rails_analyzed: int
    critical_count: int
    warning_count: int
    passed: bool
    model_boundary: str = IR_DROP_MODEL_BOUNDARY
    board_thickness_measured: bool = True
    rails: list[IrDropRailResult] = field(default_factory=list)
    findings: list[IrDropFinding] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        all_paths = [p for r in self.rails for p in r.paths]
        measured_geo: dict[str, Any] = {
            "rails_analyzed": self.rails_analyzed,
            "pour_assisted_rails": [r.net_name for r in self.rails if r.has_pour_plane],
            "total_paths_solved": len(all_paths),
        }
        assumed_params: dict[str, Any] = {
            "ambient_temp_c": self.ambient_temp_c,
            "copper_resistivity_ohm_m": self.copper_resistivity_ohm_m,
            "default_outer_copper_um": DEFAULT_OUTER_COPPER_UM,
            "default_inner_copper_um": DEFAULT_INNER_COPPER_UM,
            "via_plating_thickness_um": VIA_PLATING_THICKNESS_UM,
            "pour_sheet_bypass_ohm": POUR_SHEET_BYPASS_OHM,
            "heuristic_current_paths_count": sum(1 for p in all_paths if p.current_source != "user_override"),
            "user_override_current_paths_count": sum(1 for p in all_paths if p.current_source == "user_override"),
            "model_boundary": self.model_boundary,
        }
        if self.board_thickness_measured:
            measured_geo["board_thickness_mm"] = self.board_thickness_mm
        else:
            assumed_params["fallback_board_thickness_mm"] = self.board_thickness_mm
        d["model_transparency"] = {
            "measured_geometry": measured_geo,
            "assumed_parameters": assumed_params,
            "override_hints": [
                "Pass `load_current_overrides_a={'U1': 0.45}` to replace component-type estimated load currents.",
                "Pass `ambient_temp_c` to evaluate copper resistance at elevated board temperature.",
            ],
        }
        return d


# ---------------------------------------------------------------------------
# Pure Physics Formulas
# ---------------------------------------------------------------------------
def copper_resistivity_ohm_m(temp_c: float = DEFAULT_OPERATING_TEMP_C) -> float:
    """Copper DC electrical resistivity rho(T) in Ohm*m."""
    return COPPER_RHO_20C_OHM_M * (1.0 + COPPER_ALPHA_PER_C * (float(temp_c) - 20.0))


def layer_copper_thickness_um(
    doc: PcbDocument,
    layer_id: int,
    outer_layers: set[int] | None = None,
) -> float:
    """Return copper thickness (um) on `layer_id` from `doc.layer_phys` or JLCPCB defaults."""
    lp = doc.layer_phys.get(layer_id)
    if lp is not None and lp.thickness_mil > 0.1:
        return float(lp.thickness_mil) * 25.4
    outers = outer_layers if outer_layers is not None else {1, 2}
    if layer_id in (1, 2) or layer_id in outers:
        return DEFAULT_OUTER_COPPER_UM
    return DEFAULT_INNER_COPPER_UM


def board_thickness_mm(doc: PcbDocument) -> float:
    """Return finished board thickness (mm) summed from `doc.layer_phys` copper+substrate layers, or 1.6 mm."""
    if not doc.layer_phys:
        return DEFAULT_BOARD_THICKNESS_MM

    total_mil = 0.0
    for lid, lp in doc.layer_phys.items():
        if lp.thickness_mil <= 0.0:
            continue
        linfo = doc.layers.get(lid)
        if linfo is not None:
            ltype = linfo.layer_type.upper()
            if "SOLDER" in ltype or "PASTE" in ltype or "SILK" in ltype:
                continue
        elif lid in (3, 4, 5, 6, 7, 8):
            continue
        total_mil += float(lp.thickness_mil)

    total_mm = total_mil * MIL_TO_MM
    if 0.2 <= total_mm <= 10.0:
        return total_mm
    return DEFAULT_BOARD_THICKNESS_MM


def trace_segment_resistance_ohm(
    length_mil: float,
    width_mil: float,
    thickness_um: float,
    temp_c: float = DEFAULT_OPERATING_TEMP_C,
) -> float:
    """Exact DC resistance (Ohm) of a rectangular copper trace segment: R = rho * L / (W * t)."""
    if length_mil <= 0.0:
        return 0.0
    rho = copper_resistivity_ohm_m(temp_c)
    l_m = float(length_mil) * MIL_TO_M
    w_m = max(float(width_mil), 0.5) * MIL_TO_M
    t_m = max(float(thickness_um), 1.0) * 1e-6
    return rho * l_m / (w_m * t_m)


def via_resistance_ohm(
    hole_diameter_mil: float,
    board_height_mm: float = DEFAULT_BOARD_THICKNESS_MM,
    temp_c: float = DEFAULT_OPERATING_TEMP_C,
    plating_thickness_um: float = VIA_PLATING_THICKNESS_UM,
) -> float:
    """Exact DC resistance (Ohm) of a cylindrical plated-through-hole via barrel."""
    rho = copper_resistivity_ohm_m(temp_c)
    h_m = max(float(board_height_mm), 0.1) * 1e-3
    d_hole_m = max(float(hole_diameter_mil), 2.0) * MIL_TO_M
    r_outer = d_hole_m / 2.0
    plating_m = max(float(plating_thickness_um), 1.0) * 1e-6
    r_inner = max(r_outer - plating_m, 1e-6)
    if r_inner >= r_outer:
        r_inner = r_outer * 0.5
    area_m2 = math.pi * (r_outer * r_outer - r_inner * r_inner)
    return rho * h_m / area_m2


def ipc2152_temp_rise_c(
    current_a: float,
    width_mil: float,
    copper_thk_mil: float = 1.378,
    is_internal: bool = False,
) -> float:
    """Inverse IPC-2152/IPC-2221 copper trace temperature rise dT (C) for current `current_a`."""
    cur = max(float(current_a), 0.0)
    if cur <= 1e-9:
        return 0.0
    area_mil2 = max(float(width_mil), 0.5) * max(float(copper_thk_mil), 0.35)
    k = 0.024 if is_internal else 0.048
    denom = k * (area_mil2 ** 0.725)
    return (cur / denom) ** (1.0 / 0.44)


def ipc2152_via_temp_rise_c(
    current_a: float,
    hole_dia_mil: float,
    plating_thk_mil: float = VIA_PLATING_THICKNESS_UM * UM_TO_MIL,
) -> float:
    """Inverse IPC-2152 plated via barrel temperature rise dT (C) for current `current_a`."""
    cur = max(float(current_a), 0.0)
    if cur <= 1e-9:
        return 0.0
    area_mil2 = math.pi * max(float(hole_dia_mil), 4.0) * max(float(plating_thk_mil), 0.35)
    denom = 0.048 * (area_mil2 ** 0.725)
    return (cur / denom) ** (1.0 / 0.44)


def classify_ir_drop_severity(nominal_v: float, delta_v_mv: float, drop_pct: float) -> str | None:
    """Deterministic severity threshold for `POWER_IR_DROP_EXCESSIVE`."""
    if drop_pct >= 5.0 or (nominal_v <= 3.6 and delta_v_mv >= 165.0):
        return "CRITICAL"
    if drop_pct >= 3.0 or (nominal_v <= 3.6 and delta_v_mv >= 100.0):
        return "WARNING"
    return None


# ---------------------------------------------------------------------------
# Power Rail & Component Role / Current Helpers
# ---------------------------------------------------------------------------
def is_positive_power_rail(net_name: str) -> bool:
    """Return True for positive DC power rails (`3V3`, `5V`, `+12V`, `VBUS`, `VCC*`, `VDD*`, etc.)."""
    u = (net_name or "").strip().upper()
    if not u or _is_gnd_net(u):
        return False
    if u.startswith(_NEGATIVE_RAIL_PREFIXES) or re.search(r"(?:^|_)-\d", u):
        return False
    return _is_power_net(u)


def infer_rail_nominal_voltage(net_name: str, default_v: float | None = None) -> float | None:
    """Infer nominal DC voltage (V) from a positive power rail name."""
    u = (net_name or "").strip().upper()
    if not u or _is_gnd_net(u):
        return None

    v = _infer_nominal_rail_voltage(u)
    if v is not None:
        return v

    # Handle additional common suffixes such as 12VDC, 5VSYS, 5VPWR, 3.3VA, 3.3VD
    m_ext = re.search(
        r"(?<![0-9])(\d{1,2}(?:\.\d+)?)\s*V(?:DC|PWR|SYS|RF|ISO|A|D|_|$)",
        u,
    )
    if m_ext:
        val = float(m_ext.group(1))
        if 0.6 <= val <= 48.0:
            return val

    # Compact forms like VDD33, VCC33, VDD18, VCC18, VDD25, VCC50
    m_compact = re.search(r"(?:VDD|VCC|V)[_-]?(33|18|25|12|15|50)(?![0-9])", u)
    if m_compact:
        code = m_compact.group(1)
        return float(f"{code[0]}.{code[1]}")

    if "VSYS" in u or "VIN" in u:
        return 5.0
    if u.startswith(("VDD", "VCC", "AVDD", "DVDD", "PVDD", "IOVDD")):
        return 3.3
    return default_v


def _infer_regulator_fixed_vout(comp: ComponentPrimitive) -> float | None:
    """Extract fixed output voltage (V) from regulator attrs or device name (e.g. AMS1117-3.3 -> 3.3)."""
    out_attr = comp.attrs.get("Output Voltage")
    if out_attr not in (None, ""):
        m = re.search(r"(\d+(?:\.\d+)?)\s*V", str(out_attr), flags=re.IGNORECASE)
        if m:
            val = float(m.group(1))
            if 0.6 <= val <= 48.0:
                return val

    dev = _extract_device_name(comp).upper()
    m_dash = re.search(r"[-_](1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|5\.0|5|9|12)(?:V|[^0-9.]|$)", dev)
    if m_dash:
        return float(m_dash.group(1))
    m_33 = re.search(r"(?:7333|6211.*33|6206.*33|9013.*33|2112.*3\.3|1117.*33)", dev)
    if m_33:
        return 3.3
    m_50 = re.search(r"(?:7805|78M05|78L05|1117.*50|7350)", dev)
    if m_50:
        return 5.0
    return None


def estimate_component_load_current_a(
    doc: PcbDocument,
    comp_id: str,
    role: str,
    *,
    is_regulator_input: bool = False,
    net_name: str = "",
) -> float:
    """Deterministically estimate DC load current (A) drawn by `comp_id` on `net_name`."""
    if is_regulator_input:
        return 0.50

    comp = doc.components.get(comp_id)
    if comp is None:
        return 0.15

    u_net = (net_name or "").upper()
    if "MOTOR" in u_net:
        return 1.00

    u_dev = _extract_device_name(comp).upper()
    u_fp = str(comp.attrs.get("FootprintName") or "").upper()
    tags = " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or [])).upper()
    combined = f"{u_dev} {u_fp} {tags}"

    if any(kw in combined for kw in _HIGH_CURRENT_SOC_KEYWORDS):
        return 0.50
    if any(kw in combined for kw in _MCU_KEYWORDS):
        return 0.15
    if role == "ic":
        return 0.10
    return 0.10


def _match_pad_to_comp(doc: PcbDocument) -> dict[str, str]:
    """Map world PadPrimitive.id -> owning ComponentPrimitive.id (mirrors preflight._match_pad_to_comp)."""
    pad_to_comp: dict[str, str] = {}
    comp_ids_sorted = sorted(doc.components.keys(), key=len, reverse=True)
    for pid, pad in doc.pads.items():
        matched = None
        for cid in comp_ids_sorted:
            if pid.startswith(cid) and len(pid) > len(cid):
                matched = cid
                break
        if matched is None:
            best_d = 60.0
            for cid, c in doc.components.items():
                d = math.hypot(pad.center_x - c.x, pad.center_y - c.y)
                if d < best_d:
                    best_d = d
                    matched = cid
        if matched is not None:
            pad_to_comp[pid] = matched
    return pad_to_comp


def _build_enriched_comp_net_maps(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> tuple[dict[str, dict[str, str]], dict[str, set[str]]]:
    """Combine `component_pin_nets` with `pad_to_comp` so synthetic boards without PAD_NET still map cleanly."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    for pad in doc.pads.values():
        if not pad.net_name:
            continue
        cid = pad_to_comp.get(pad.id)
        if not cid or cid not in doc.components:
            continue
        pmap = comp_pins.setdefault(cid, {})
        pkey = pad.num or pad.id
        if pkey not in pmap:
            pmap[pkey] = pad.net_name
        net_to_comps.setdefault(pad.net_name, set()).add(cid)
    return comp_pins, net_to_comps


def _classify_regulator_pad_direction(
    doc: PcbDocument,
    cid: str,
    pad: PadPrimitive,
    unet: str,
    v_nom: float,
    comp_pins: dict[str, dict[str, str]],
) -> str:
    """Return `'source'` if regulator `cid` outputs `unet`, `'load'` if `unet` is its input."""
    comp = doc.components[cid]
    u_dev = _extract_device_name(comp).upper()

    # 1. Explicit pin name metadata from SYMBOL
    pmeta = doc.component_pin_meta.get(cid, {})
    pname = str(pmeta.get(pad.num, {}).get("name") or "").strip().upper()
    if pname:
        if any(k in pname for k in ("VOUT", "OUT", "VO", "VREG", "SW", "LX")):
            return "source"
        if any(k in pname for k in ("VIN", "IN", "PVIN", "AVIN", "VBUS", "VSYS", "SUPPLY")):
            return "load"

    # 2. Voltage hierarchy across all positive power rails connected to this regulator
    pos_rails: list[tuple[str, float]] = []
    seen_u: set[str] = set()
    for nv in comp_pins.get(cid, {}).values():
        if nv and is_positive_power_rail(nv):
            uk = nv.upper()
            if uk not in seen_u:
                seen_u.add(uk)
                rv = infer_rail_nominal_voltage(nv)
                if rv is not None:
                    pos_rails.append((uk, rv))

    is_boost = any(kw in u_dev for kw in _BOOST_REG_KEYWORDS)
    if len(pos_rails) >= 2:
        vs = [rv for _, rv in pos_rails]
        min_v, max_v = min(vs), max(vs)
        if max_v > min_v + 0.05:
            if is_boost:
                return "source" if abs(v_nom - max_v) <= abs(v_nom - min_v) else "load"
            return "source" if abs(v_nom - min_v) <= abs(v_nom - max_v) else "load"

    # 3. Fixed output voltage embedded in device name / attrs (e.g. AMS1117-3.3)
    v_fixed = _infer_regulator_fixed_vout(comp)
    if v_fixed is not None:
        if abs(v_nom - v_fixed) / max(v_fixed, 0.5) <= 0.15:
            return "source"
        if (not is_boost and v_nom > v_fixed * 1.15) or (is_boost and v_nom < v_fixed * 0.85):
            return "load"

    # 4. Default: treat regulator on a single known rail as source of that rail
    return "source"


def _classify_rail_sources_and_loads(
    doc: PcbDocument,
    unet: str,
    v_nom: float,
    net_pads: list[PadPrimitive],
    pad_to_comp: dict[str, str],
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
    power_bridge_cids: set[str],
) -> tuple[list[int], list[int], set[str]]:
    """Classify pad indices on `unet` into (source_pad_indices, load_pad_indices, reg_input_load_cids)."""
    reg_source_pads: list[int] = []
    reg_load_pads: list[int] = []
    reg_input_load_cids: set[str] = set()
    dedicated_conn_pads: list[int] = []
    generic_conn_pads: list[int] = []
    bridge_pads: list[int] = []
    ic_load_pads: list[int] = []
    motor_load_pads: list[int] = []

    for idx, pad in enumerate(net_pads):
        cid = pad_to_comp.get(pad.id, "")
        comp = doc.components.get(cid)
        if comp is None:
            continue
        des = (comp.designator or "").strip()
        u_des = des.upper()
        u_dev = _extract_device_name(comp).upper()
        u_fp = str(comp.attrs.get("FootprintName") or "").upper()
        role_c = roles.get(cid, "other")

        is_dedicated_conn = (
            role_c == "connector" and u_des.startswith(("USB", "DC", "BAT", "PWR", "VIN"))
        ) or (
            role_c == "connector" and any(kw in f"{u_dev} {u_fp}" for kw in _DEDICATED_POWER_CONN_KEYWORDS)
        )
        is_motor_terminal = ("MOTOR" in unet) and (
            role_c == "connector" or u_des.startswith(("M", "H", "J", "P", "CON"))
        )
        is_reg = role_c in ("ldo", "dcdc") or any(kw in u_dev for kw in LDO_OR_PMIC_KEYWORDS)

        # Buck output inductor bridging SW_NODE -> output power rail acts as regulator source
        is_buck_output_inductor = False
        if role_c == "inductor":
            other_nets = [
                nv
                for nv in comp_pins.get(cid, {}).values()
                if nv and nv.upper() != unet and not _is_gnd_net(nv)
            ]
            for onet in other_nets:
                if any(
                    roles.get(oc) == "dcdc"
                    or any(dk in _extract_device_name(doc.components[oc]).upper() for dk in DCDC_IC_KEYWORDS)
                    for oc in net_to_comps.get(onet, set())
                    if oc != cid and oc in doc.components
                ):
                    is_buck_output_inductor = True
                    break

        if is_motor_terminal:
            motor_load_pads.append(idx)
        elif is_dedicated_conn:
            dedicated_conn_pads.append(idx)
        elif is_buck_output_inductor:
            reg_source_pads.append(idx)
        elif is_reg:
            direction = _classify_regulator_pad_direction(doc, cid, pad, unet, v_nom, comp_pins)
            if direction == "source":
                reg_source_pads.append(idx)
            else:
                reg_load_pads.append(idx)
                reg_input_load_cids.add(cid)
        elif cid in power_bridge_cids and role_c in ("switch", "ferrite_bead", "resistor", "diode", "inductor", "other"):
            bridge_pads.append(idx)
        elif role_c == "ic":
            ic_load_pads.append(idx)
        elif role_c == "connector":
            generic_conn_pads.append(idx)

    # Priority for rail voltage sources:
    # 1. Explicit regulator / Buck inductor output (e.g. LDO output on 3V3)
    # 2. Dedicated power connector (USB / Type-C / DC Jack / Battery)
    # 3. Power bridge (fuse / switch / ferrite bead / 0R jumper from upstream rail)
    # 4. Generic connector header fallback (if active IC or regulator loads exist)
    if reg_source_pads:
        source_indices = reg_source_pads
        load_indices = ic_load_pads + reg_load_pads + motor_load_pads
        if not load_indices:
            load_indices = bridge_pads
    elif dedicated_conn_pads:
        source_indices = dedicated_conn_pads
        load_indices = ic_load_pads + reg_load_pads + motor_load_pads
        if not load_indices:
            load_indices = bridge_pads
    elif bridge_pads:
        source_indices = bridge_pads
        load_indices = ic_load_pads + reg_load_pads + motor_load_pads
    elif generic_conn_pads and (ic_load_pads or reg_load_pads or motor_load_pads):
        source_indices = generic_conn_pads
        load_indices = ic_load_pads + reg_load_pads + motor_load_pads
    else:
        return [], [], set()

    return source_indices, load_indices, reg_input_load_cids


# ---------------------------------------------------------------------------
# Resistive Network Construction & Exact KCL + Dijkstra Solver
# ---------------------------------------------------------------------------
@dataclass
class _GraphEdge:
    u: int
    v: int
    r_ohm: float
    kind: str  # "line" | "arc" | "via" | "pour" | "contact"
    primitive_id: str
    layer_id: int
    width_mil: float
    length_mil: float
    midpoint_mil: tuple[float, float]


def _extract_connected_polygons(geom: BaseGeometry) -> list[Polygon]:
    """Split a Shapely geometry into positive-area connected Polygon islands."""
    if geom is None or geom.is_empty:
        return []
    out: list[Polygon] = []
    if isinstance(geom, Polygon):
        if geom.area > 1.0:
            out.append(geom)
    elif hasattr(geom, "geoms"):
        for g in geom.geoms:
            out.extend(_extract_connected_polygons(g))
    return out


class _RailResistiveGraph:
    """1D trace + via + sheet-plane resistive network for a single power rail."""

    def __init__(
        self,
        doc: PcbDocument,
        net_name: str,
        net_pads: list[PadPrimitive],
        ambient_temp_c: float,
    ) -> None:
        self.doc = doc
        self.net_name = net_name
        self.unet = net_name.upper()
        self.net_pads = net_pads
        self.ambient_temp_c = ambient_temp_c

        self.net_lines: list[LinePrimitive] = [
            ln for ln in doc.lines.values() if ln.net_name.upper() == self.unet
        ]
        self.net_arcs: list[ArcPrimitive] = [
            ar for ar in doc.arcs.values() if ar.net_name.upper() == self.unet
        ]
        self.net_vias: list[ViaPrimitive] = [
            v for v in doc.vias.values() if v.net_name.upper() == self.unet
        ]

        # Collect all active copper layers (doc stackup + any copper layer observed on this net)
        doc_cu = doc.copper_layer_ids() or [1, 2]
        observed_cu: set[int] = set(doc_cu)
        for ln in self.net_lines:
            if ln.layer_id in (1, 2) or 15 <= ln.layer_id <= 46:
                observed_cu.add(ln.layer_id)
        for ar in self.net_arcs:
            if ar.layer_id in (1, 2) or 15 <= ar.layer_id <= 46:
                observed_cu.add(ar.layer_id)
        for pr in doc.pours.values():
            if pr.net_name.upper() == self.unet and (pr.layer_id in (1, 2) or 15 <= pr.layer_id <= 46):
                observed_cu.add(pr.layer_id)
        for fl in doc.fills.values():
            if (
                fl.net_name.upper() == self.unet
                and fl.fill_style in (0, 1, 2)
                and (fl.layer_id in (1, 2) or 15 <= fl.layer_id <= 46)
            ):
                observed_cu.add(fl.layer_id)
        for p in net_pads:
            if p.layer_id in (1, 2) or 15 <= p.layer_id <= 46:
                observed_cu.add(p.layer_id)

        self.copper_layers: list[int] = sorted(observed_cu)
        self.outer_layers: set[int] = (
            {doc_cu[0], doc_cu[-1]} if len(doc_cu) >= 2 else set(doc_cu)
        ) | ({1, 2} & observed_cu)
        self.h_board_mm = board_thickness_mm(doc)

        # Build connected copper pour / fill islands per copper layer
        self.pour_islands_by_layer: dict[int, list[Polygon]] = {}
        for lid in self.copper_layers:
            g = build_layer_copper_geometry(doc, lid, net_name)
            islands = _extract_connected_polygons(g)
            if islands:
                self.pour_islands_by_layer[lid] = islands

        self.pour_layers: list[int] = sorted(self.pour_islands_by_layer.keys())
        self.has_pour_plane: bool = bool(self.pour_layers)

        # Raw graph nodes & edges
        self.node_meta: list[dict[str, Any]] = []
        self.edges: list[_GraphEdge] = []
        self.pad_node_ids: list[int] = []  # index aligned with net_pads

        self._build()

    def _add_node(self, kind: str, layer_id: int, x: float, y: float, **extra: Any) -> int:
        nid = len(self.node_meta)
        meta: dict[str, Any] = {"kind": kind, "layer_id": layer_id, "x": x, "y": y}
        meta.update(extra)
        self.node_meta.append(meta)
        return nid

    def _add_contact(self, u: int, v: int) -> None:
        if u == v:
            return
        self.edges.append(
            _GraphEdge(
                u=u,
                v=v,
                r_ohm=0.0,
                kind="contact",
                primitive_id="",
                layer_id=self.node_meta[u]["layer_id"],
                width_mil=0.0,
                length_mil=0.0,
                midpoint_mil=(self.node_meta[u]["x"], self.node_meta[u]["y"]),
            )
        )

    def _build(self) -> None:
        # 1. Create canonical pad nodes (one per PadPrimitive; through-hole pads span all copper layers)
        pad_geoms: list[BaseGeometry] = []
        pad_layers_list: list[set[int]] = []
        for idx, pad in enumerate(self.net_pads):
            is_th = pad.layer_id == 12 or pad.hole is not None
            p_layers = set(self.copper_layers) if is_th else {pad.layer_id}
            pad_layers_list.append(p_layers)
            pad_geoms.append(pad_to_geometry(pad))
            nid = self._add_node("pad", pad.layer_id, pad.center_x, pad.center_y, pad_idx=idx)
            self.pad_node_ids.append(nid)

        # 2. Create pour supernodes for every connected pour island on every layer
        pour_nodes_by_layer: dict[int, list[tuple[int, Polygon, Any, tuple[float, float, float, float]]]] = defaultdict(list)
        for lid, islands in self.pour_islands_by_layer.items():
            for isl_idx, poly in enumerate(islands):
                c = poly.centroid
                pnid = self._add_node(
                    "pour", lid, c.x, c.y, island_idx=isl_idx, pour_id=f"pour_L{lid}_{isl_idx}"
                )
                pour_nodes_by_layer[lid].append((pnid, poly, prep(poly), poly.bounds))

        # 3. Determine which layers actually have copper (pads, traces, arcs, or pours) for via attachment
        layers_with_copper: set[int] = set(self.pour_islands_by_layer.keys())
        for ln in self.net_lines:
            layers_with_copper.add(ln.layer_id)
        for ar in self.net_arcs:
            layers_with_copper.add(ar.layer_id)
        for p_layers in pad_layers_list:
            layers_with_copper.update(p_layers)

        # Create via nodes: one core node + one layer-contact node per copper layer present on this net
        via_layer_nodes: dict[int, list[tuple[int, ViaPrimitive, BaseGeometry]]] = defaultdict(list)
        for via in self.net_vias:
            r_via = via_resistance_ohm(
                via.hole_diameter,
                board_height_mm=self.h_board_mm,
                temp_c=self.ambient_temp_c,
            )
            core_nid = self._add_node("via_core", 0, via.center_x, via.center_y, via_id=via.id)
            vgeom = via_to_geometry(via)
            v_lids = sorted(lid for lid in self.copper_layers if lid in layers_with_copper)
            for lid in v_lids:
                lnid = self._add_node("via_layer", lid, via.center_x, via.center_y, via_id=via.id)
                via_layer_nodes[lid].append((lnid, via, vgeom))
                # Half barrel resistance from layer contact to core -> any layer-to-layer hop = exact R_via
                self.edges.append(
                    _GraphEdge(
                        u=lnid,
                        v=core_nid,
                        r_ohm=r_via / 2.0,
                        kind="via",
                        primitive_id=via.id,
                        layer_id=lid,
                        width_mil=float(via.hole_diameter),
                        length_mil=round(self.h_board_mm * MM_TO_MIL, 2),
                        midpoint_mil=(via.center_x, via.center_y),
                    )
                )

        # 4. Build per-layer trace & arc resistive segments with exact T-junction / pad / via splitting
        lines_by_layer: dict[int, list[LinePrimitive]] = defaultdict(list)
        for ln in self.net_lines:
            lines_by_layer[ln.layer_id].append(ln)
        arcs_by_layer: dict[int, list[ArcPrimitive]] = defaultdict(list)
        for ar in self.net_arcs:
            arcs_by_layer[ar.layer_id].append(ar)

        # Track trace/arc vertices per layer for snapping: list of (nid, x, y, max_w, prim_ids_set)
        trace_verts_by_layer: dict[int, list[dict[str, Any]]] = defaultdict(list)

        def _get_or_create_trace_vertex(
            lid: int,
            x: float,
            y: float,
            width_mil: float,
            prim_id: str,
            exclude_nid: int | None = None,
            merge_tol: float = 2.0,
        ) -> int:
            bucket = trace_verts_by_layer[lid]
            best_v: dict[str, Any] | None = None
            best_d = merge_tol
            for item in bucket:
                if item["nid"] == exclude_nid:
                    continue
                d = math.hypot(x - item["x"], y - item["y"])
                if d <= best_d:
                    best_d = d
                    best_v = item
            if best_v is not None:
                best_v["max_w"] = max(best_v["max_w"], width_mil)
                best_v["prim_ids"].add(prim_id)
                return int(best_v["nid"])
            nid = self._add_node("vertex", lid, x, y)
            bucket.append({"nid": nid, "x": x, "y": y, "max_w": width_mil, "prim_ids": {prim_id}})
            return nid

        for lid in sorted(set(lines_by_layer.keys()) | set(arcs_by_layer.keys())):
            thk_um = layer_copper_thickness_um(self.doc, lid, outer_layers=self.outer_layers)
            layer_lines = lines_by_layer.get(lid, [])
            layer_arcs = arcs_by_layer.get(lid, [])

            # Collect candidate interior split points on this layer: pads, vias, trace/arc endpoints, crossings
            layer_pad_pts: list[tuple[float, float, BaseGeometry]] = [
                (self.net_pads[i].center_x, self.net_pads[i].center_y, pad_geoms[i])
                for i in range(len(self.net_pads))
                if lid in pad_layers_list[i]
            ]
            layer_via_pts: list[tuple[float, float, BaseGeometry]] = [
                (via.center_x, via.center_y, vgeom) for _, via, vgeom in via_layer_nodes.get(lid, [])
            ]
            endpoint_pts: list[tuple[float, float, str]] = []
            line_ls_list: list[tuple[LinePrimitive, LineString, float]] = []
            for ln in layer_lines:
                seg_len = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
                if seg_len <= 1e-6:
                    continue
                line_ls_list.append((ln, LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]), seg_len))
                endpoint_pts.append((ln.start_x, ln.start_y, ln.id))
                endpoint_pts.append((ln.end_x, ln.end_y, ln.id))
            for ar in layer_arcs:
                endpoint_pts.append((ar.start_x, ar.start_y, ar.id))
                endpoint_pts.append((ar.end_x, ar.end_y, ar.id))

            # Precompute line-line X-crossings on this layer
            crossing_pts_by_lid: dict[str, list[tuple[float, float]]] = defaultdict(list)
            for i in range(len(line_ls_list)):
                ln_i, ls_i, _ = line_ls_list[i]
                bi = ls_i.bounds
                for j in range(i + 1, len(line_ls_list)):
                    ln_j, ls_j, _ = line_ls_list[j]
                    bj = ls_j.bounds
                    if bi[2] < bj[0] or bj[2] < bi[0] or bi[3] < bj[1] or bj[3] < bi[1]:
                        continue
                    inter = ls_i.intersection(ls_j)
                    if inter.is_empty:
                        continue
                    if isinstance(inter, Point):
                        crossing_pts_by_lid[ln_i.id].append((inter.x, inter.y))
                        crossing_pts_by_lid[ln_j.id].append((inter.x, inter.y))

            # Split each LINE at interior junctions/pads/vias and emit resistive edges
            for ln, ls, seg_len in line_ls_list:
                split_dists: list[float] = []
                perp_tol = max(ln.width / 2.0 + 2.5, 5.0)
                ls_buf = ls.buffer(max(ln.width / 2.0 + 2.5, 3.0))
                bx0, by0, bx1, by1 = ls.bounds
                bx0 -= perp_tol + 24.0
                by0 -= perp_tol + 24.0
                bx1 += perp_tol + 24.0
                by1 += perp_tol + 24.0

                for px, py, pgeom in layer_pad_pts:
                    if not (bx0 <= px <= bx1 and by0 <= py <= by1):
                        continue
                    pt = Point(px, py)
                    if ls.distance(pt) <= perp_tol or ls_buf.intersects(pgeom):
                        d_along = ls.project(pt)
                        if 2.0 < d_along < seg_len - 2.0:
                            split_dists.append(d_along)

                for vx, vy, vgeom in layer_via_pts:
                    if not (bx0 <= vx <= bx1 and by0 <= vy <= by1):
                        continue
                    pt = Point(vx, vy)
                    if ls.distance(pt) <= perp_tol or ls_buf.intersects(vgeom):
                        d_along = ls.project(pt)
                        if 2.0 < d_along < seg_len - 2.0:
                            split_dists.append(d_along)

                for ex, ey, owner_id in endpoint_pts:
                    if owner_id == ln.id or not (bx0 <= ex <= bx1 and by0 <= ey <= by1):
                        continue
                    pt = Point(ex, ey)
                    if ls.distance(pt) <= perp_tol:
                        d_along = ls.project(pt)
                        if 2.0 < d_along < seg_len - 2.0:
                            split_dists.append(d_along)

                for cx, cy in crossing_pts_by_lid.get(ln.id, ()):
                    d_along = ls.project(Point(cx, cy))
                    if 2.0 < d_along < seg_len - 2.0:
                        split_dists.append(d_along)

                # Deduplicate split positions within 2.0 mil
                split_dists.sort()
                clean_splits: list[float] = [0.0]
                for d in split_dists:
                    if d - clean_splits[-1] >= 2.0 and seg_len - d >= 2.0:
                        clean_splits.append(d)
                clean_splits.append(seg_len)

                dx = (ln.end_x - ln.start_x) / seg_len
                dy = (ln.end_y - ln.start_y) / seg_len
                for k in range(len(clean_splits) - 1):
                    s0, s1 = clean_splits[k], clean_splits[k + 1]
                    sub_len = s1 - s0
                    x0, y0 = ln.start_x + dx * s0, ln.start_y + dy * s0
                    x1, y1 = ln.start_x + dx * s1, ln.start_y + dy * s1
                    u_nid = _get_or_create_trace_vertex(lid, x0, y0, ln.width, ln.id)
                    v_nid = _get_or_create_trace_vertex(lid, x1, y1, ln.width, ln.id, exclude_nid=u_nid)
                    r_sub = trace_segment_resistance_ohm(sub_len, ln.width, thk_um, self.ambient_temp_c)
                    self.edges.append(
                        _GraphEdge(
                            u=u_nid,
                            v=v_nid,
                            r_ohm=r_sub,
                            kind="line",
                            primitive_id=ln.id,
                            layer_id=lid,
                            width_mil=float(ln.width),
                            length_mil=float(sub_len),
                            midpoint_mil=((x0 + x1) / 2.0, (y0 + y1) / 2.0),
                        )
                    )

            # Emit ARC resistive edges using exact `arc.length_mil`
            for ar in layer_arcs:
                arc_len = float(ar.length_mil)
                if arc_len <= 1e-6:
                    continue
                als = arc_to_linestring(ar, segments=16)
                als_len = max(als.length, 1e-6)
                perp_tol = max(ar.width / 2.0 + 2.5, 5.0)
                als_buf = als.buffer(max(ar.width / 2.0 + 2.5, 3.0))

                # Support interior pad/via taps along curved arcs as well
                fracs: list[float] = []
                for px, py, pgeom in layer_pad_pts:
                    pt = Point(px, py)
                    if als.distance(pt) <= perp_tol or als_buf.intersects(pgeom):
                        f = als.project(pt) / als_len
                        if 0.02 < f < 0.98 and arc_len * f >= 2.0 and arc_len * (1.0 - f) >= 2.0:
                            fracs.append(f)
                for vx, vy, vgeom in layer_via_pts:
                    pt = Point(vx, vy)
                    if als.distance(pt) <= perp_tol or als_buf.intersects(vgeom):
                        f = als.project(pt) / als_len
                        if 0.02 < f < 0.98 and arc_len * f >= 2.0 and arc_len * (1.0 - f) >= 2.0:
                            fracs.append(f)

                fracs.sort()
                clean_f = [0.0]
                for f in fracs:
                    if (f - clean_f[-1]) * arc_len >= 2.0 and (1.0 - f) * arc_len >= 2.0:
                        clean_f.append(f)
                clean_f.append(1.0)

                for k in range(len(clean_f) - 1):
                    f0, f1 = clean_f[k], clean_f[k + 1]
                    sub_len = arc_len * (f1 - f0)
                    p0 = Point(ar.start_x, ar.start_y) if k == 0 else als.interpolate(f0, normalized=True)
                    p1 = Point(ar.end_x, ar.end_y) if k == len(clean_f) - 2 else als.interpolate(f1, normalized=True)
                    pm = als.interpolate((f0 + f1) / 2.0, normalized=True)
                    u_nid = _get_or_create_trace_vertex(lid, p0.x, p0.y, ar.width, ar.id)
                    v_nid = _get_or_create_trace_vertex(lid, p1.x, p1.y, ar.width, ar.id, exclude_nid=u_nid)
                    r_sub = trace_segment_resistance_ohm(sub_len, ar.width, thk_um, self.ambient_temp_c)
                    self.edges.append(
                        _GraphEdge(
                            u=u_nid,
                            v=v_nid,
                            r_ohm=r_sub,
                            kind="arc",
                            primitive_id=ar.id,
                            layer_id=lid,
                            width_mil=float(ar.width),
                            length_mil=float(sub_len),
                            midpoint_mil=(pm.x, pm.y),
                        )
                    )

        # Precompute per-layer vertex buffer geometries + bounds once instead of O(N_pads * N_verts)
        vert_geom_by_layer: dict[int, list[tuple[dict[str, Any], BaseGeometry, tuple[float, float, float, float]]]] = {}
        for lid_k, verts_k in trace_verts_by_layer.items():
            items_k: list[tuple[dict[str, Any], BaseGeometry, tuple[float, float, float, float]]] = []
            for v in verts_k:
                vb = Point(v["x"], v["y"]).buffer(2.0)
                items_k.append((v, vb, vb.bounds))
            vert_geom_by_layer[lid_k] = items_k

        via_buf2_by_layer: dict[int, list[tuple[int, ViaPrimitive, BaseGeometry, BaseGeometry, tuple[float, float, float, float]]]] = {}
        for lid_k, vlist_k in via_layer_nodes.items():
            v_items: list[tuple[int, ViaPrimitive, BaseGeometry, BaseGeometry, tuple[float, float, float, float]]] = []
            for vn_id, via, vgeom in vlist_k:
                vb2 = vgeom.buffer(2.0)
                v_items.append((vn_id, via, vgeom, vb2, vb2.bounds))
            via_buf2_by_layer[lid_k] = v_items

        # 5. Connect pads -> trace vertices, vias, and pours on matching layers
        for idx, pad in enumerate(self.net_pads):
            p_nid = self.pad_node_ids[idx]
            pgeom = pad_geoms[idx]
            pgeom_touch = pgeom.buffer(2.5)
            pt0, pt1, pt2, pt3 = pgeom_touch.bounds
            pgeom_pour = pgeom.buffer(22.0)  # Bridge standard thermal-relief spoke moat

            for lid in pad_layers_list[idx]:
                # 5a. Pad <-> trace/arc vertices (exact overlap first, else max(width, 20 mil) snap)
                verts = trace_verts_by_layer.get(lid, [])
                touched_any = False
                for v, vbuf, (vx0, vy0, vx1, vy1) in vert_geom_by_layer.get(lid, ()):
                    if pt2 < vx0 or vx1 < pt0 or pt3 < vy0 or vy1 < pt1:
                        continue
                    if pgeom_touch.intersects(vbuf):
                        self._add_contact(p_nid, int(v["nid"]))
                        touched_any = True
                if not touched_any and verts:
                    best_v = None
                    best_d = float("inf")
                    for v in verts:
                        snap_tol = max(float(v["max_w"]), 20.0)
                        d = math.hypot(pad.center_x - v["x"], pad.center_y - v["y"])
                        if d <= snap_tol and d < best_d:
                            best_d = d
                            best_v = v
                    if best_v is not None:
                        self._add_contact(p_nid, int(best_v["nid"]))

                # 5b. Pad <-> same-layer vias directly touching pad
                for vn_id, _via, _vgeom, vbuf2, (vb0, vb1, vb2, vb3) in via_buf2_by_layer.get(lid, ()):
                    if pt2 < vb0 or vb2 < pt0 or pt3 < vb1 or vb3 < pt1:
                        continue
                    if pgeom_touch.intersects(vbuf2):
                        self._add_contact(p_nid, vn_id)

                # 5c. Pad <-> same-layer connected copper pour supernode
                pb0, pb1, pb2, pb3 = pgeom_pour.bounds
                for pnid, _poly, pprep, (qb0, qb1, qb2, qb3) in pour_nodes_by_layer.get(lid, []):
                    if pb2 < qb0 or qb2 < pb0 or pb3 < qb1 or qb3 < pb1:
                        continue
                    if pprep.intersects(pgeom_pour):
                        self.edges.append(
                            _GraphEdge(
                                u=p_nid,
                                v=pnid,
                                r_ohm=POUR_HALF_BYPASS_OHM,
                                kind="pour",
                                primitive_id=str(self.node_meta[pnid]["pour_id"]),
                                layer_id=lid,
                                width_mil=0.0,
                                length_mil=0.0,
                                midpoint_mil=(pad.center_x, pad.center_y),
                            )
                        )

        # 6. Connect vias -> trace vertices, nearby touching vias, and pours on each layer
        for lid, vlist in via_layer_nodes.items():
            verts = trace_verts_by_layer.get(lid, [])
            v_geoms_l = vert_geom_by_layer.get(lid, ())
            pours = pour_nodes_by_layer.get(lid, [])
            for vi_idx, (vn_id, via, vgeom) in enumerate(vlist):
                vgeom_touch = vgeom.buffer(2.5)
                vt0, vt1, vt2, vt3 = vgeom_touch.bounds
                vgeom_pour = vgeom.buffer(22.0)
                vb0, vb1, vb2, vb3 = vgeom_pour.bounds

                touched_pour = False
                for pnid, _poly, pprep, (qb0, qb1, qb2, qb3) in pours:
                    if vb2 < qb0 or qb2 < vb0 or vb3 < qb1 or qb3 < vb1:
                        continue
                    if pprep.intersects(vgeom_pour):
                        touched_pour = True
                        self.edges.append(
                            _GraphEdge(
                                u=vn_id,
                                v=pnid,
                                r_ohm=POUR_HALF_BYPASS_OHM,
                                kind="pour",
                                primitive_id=str(self.node_meta[pnid]["pour_id"]),
                                layer_id=lid,
                                width_mil=0.0,
                                length_mil=0.0,
                                midpoint_mil=(via.center_x, via.center_y),
                            )
                        )

                touched_vert = False
                for v, vbuf, (vx0, vy0, vx1, vy1) in v_geoms_l:
                    if vt2 < vx0 or vx1 < vt0 or vt3 < vy0 or vy1 < vt1:
                        continue
                    if vgeom_touch.intersects(vbuf):
                        self._add_contact(vn_id, int(v["nid"]))
                        touched_vert = True
                if not touched_vert and not touched_pour and verts:
                    best_v = None
                    best_d = float("inf")
                    for v in verts:
                        snap_tol = max(float(via.via_diameter) / 2.0, float(v["max_w"]), 20.0)
                        d = math.hypot(via.center_x - v["x"], via.center_y - v["y"])
                        if d <= snap_tol and d < best_d:
                            best_d = d
                            best_v = v
                    if best_v is not None:
                        self._add_contact(vn_id, int(best_v["nid"]))

                # Directly overlapping via annular rings on the same layer touch with 0 Ohm
                for vj_idx in range(vi_idx + 1, len(vlist)):
                    vn_id2, _, vgeom2 = vlist[vj_idx]
                    if vgeom_touch.intersects(vgeom2):
                        self._add_contact(vn_id, vn_id2)

        # 7. Connect trace/arc vertices inside pours to their pour supernode, and snap dangling endpoints
        deg: dict[int, int] = defaultdict(int)
        same_edge_pairs: set[tuple[int, int]] = set()
        for e in self.edges:
            deg[e.u] += 1
            deg[e.v] += 1
            same_edge_pairs.add((min(e.u, e.v), max(e.u, e.v)))

        for lid, verts in trace_verts_by_layer.items():
            pours = pour_nodes_by_layer.get(lid, [])
            for v in verts:
                vnid = int(v["nid"])
                vpt_buf = Point(v["x"], v["y"]).buffer(max(float(v["max_w"]) / 2.0, 5.0))
                vb0, vb1, vb2, vb3 = vpt_buf.bounds
                for pnid, _poly, pprep, (qb0, qb1, qb2, qb3) in pours:
                    if vb2 < qb0 or qb2 < vb0 or vb3 < qb1 or qb3 < vb1:
                        continue
                    if pprep.intersects(vpt_buf):
                        self.edges.append(
                            _GraphEdge(
                                u=vnid,
                                v=pnid,
                                r_ohm=POUR_HALF_BYPASS_OHM,
                                kind="pour",
                                primitive_id=str(self.node_meta[pnid]["pour_id"]),
                                layer_id=lid,
                                width_mil=0.0,
                                length_mil=0.0,
                                midpoint_mil=(v["x"], v["y"]),
                            )
                        )
                        deg[vnid] += 1

            # Dangling trace endpoints (degree == 1) snap to nearest distinct-primitive vertex within max(width, 20 mil)
            for i, vi in enumerate(verts):
                ni = int(vi["nid"])
                if deg[ni] > 1:
                    continue
                best_j = None
                best_d = float("inf")
                for j, vj in enumerate(verts):
                    if i == j:
                        continue
                    nj = int(vj["nid"])
                    if (min(ni, nj), max(ni, nj)) in same_edge_pairs:
                        continue
                    if vi["prim_ids"] == vj["prim_ids"] and len(vi["prim_ids"]) == 1:
                        continue
                    snap_tol = max(float(vi["max_w"]), float(vj["max_w"]), 20.0)
                    d = math.hypot(vi["x"] - vj["x"], vi["y"] - vj["y"])
                    if d <= snap_tol and d < best_d:
                        best_d = d
                        best_j = nj
                if best_j is not None:
                    self._add_contact(ni, best_j)
                    deg[ni] += 1
                    deg[best_j] += 1

    def solve_sources_to_loads(
        self,
        source_pad_indices: list[int],
        load_pad_indices: list[int],
    ) -> dict[int, dict[str, Any]]:
        """Contract 0-Ohm contacts, run Multi-Source Dijkstra + Exact KCL Nodal Solver for each load pad.

        Returns map `load_pad_idx -> {r_eff_ohm, r_dijkstra_ohm, path_edges, kcl_voltages, super_node, ...}`.
        """
        n_raw = len(self.node_meta)
        if n_raw == 0 or not source_pad_indices or not load_pad_indices:
            return {}

        # 1. Contract zero-ohm contact edges (and sub-micro-ohm sliver edges) via Union-Find
        parent = list(range(n_raw))

        def _find(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def _union(a: int, b: int) -> None:
            ra, rb = _find(a), _find(b)
            if ra != rb:
                parent[ra] = rb

        for e in self.edges:
            if e.r_ohm < ZERO_OHM_CONTRACT_THRESHOLD:
                _union(e.u, e.v)

        root_to_sid: dict[int, int] = {}
        for i in range(n_raw):
            r = _find(i)
            if r not in root_to_sid:
                root_to_sid[r] = len(root_to_sid)

        n_super = len(root_to_sid)
        raw_to_super = [root_to_sid[_find(i)] for i in range(n_raw)]

        # Collect contracted positive-resistance edges
        contracted_edges: list[tuple[int, int, _GraphEdge]] = []
        pair_edges: dict[tuple[int, int], list[int]] = defaultdict(list)
        for e in self.edges:
            if e.r_ohm < ZERO_OHM_CONTRACT_THRESHOLD:
                continue
            su, sv = raw_to_super[e.u], raw_to_super[e.v]
            if su == sv:
                continue
            e_idx = len(contracted_edges)
            contracted_edges.append((su, sv, e))
            key = (su, sv) if su < sv else (sv, su)
            pair_edges[key].append(e_idx)

        # Build parallel-reduced adjacency for Dijkstra (combines direct parallel edges between same supernodes)
        adj_dijk: list[list[tuple[int, float, int]]] = [[] for _ in range(n_super)]
        for (a, b), e_idxs in pair_edges.items():
            g_sum = sum(1.0 / contracted_edges[ei][2].r_ohm for ei in e_idxs)
            r_par = 1.0 / g_sum
            # Representative edge: lowest-resistance individual edge in parallel bundle
            rep_ei = min(e_idxs, key=lambda ei: contracted_edges[ei][2].r_ohm)
            adj_dijk[a].append((b, r_par, rep_ei))
            adj_dijk[b].append((a, r_par, rep_ei))

        source_supers = {raw_to_super[self.pad_node_ids[si]] for si in source_pad_indices}

        # 2. Multi-source Dijkstra from all source pad supernodes
        dist = [float("inf")] * n_super
        prev_node: list[int | None] = [None] * n_super
        prev_edge: list[int | None] = [None] * n_super
        pq: list[tuple[float, int]] = []
        for ss in sorted(source_supers):
            dist[ss] = 0.0
            heapq.heappush(pq, (0.0, ss))

        while pq:
            d_u, u = heapq.heappop(pq)
            if d_u > dist[u] + 1e-12:
                continue
            for v, r_w, rep_ei in adj_dijk[u]:
                cand = d_u + r_w
                if cand < dist[v] - 1e-12:
                    dist[v] = cand
                    prev_node[v] = u
                    prev_edge[v] = rep_ei
                    heapq.heappush(pq, (cand, v))

        # Identify reachable non-source supernodes for exact KCL nodal solve
        reachable_non_source = sorted(
            s for s in range(n_super) if s not in source_supers and math.isfinite(dist[s])
        )
        load_supers_needed = sorted(
            {
                raw_to_super[self.pad_node_ids[li]]
                for li in load_pad_indices
                if math.isfinite(dist[raw_to_super[self.pad_node_ids[li]]])
                and raw_to_super[self.pad_node_ids[li]] not in source_supers
            }
        )

        # 3. Exact KCL nodal conductance solve: G * V = RHS (all load pads in one vectorized solve!)
        kcl_r_by_super: dict[int, float] = {}
        kcl_v_vec_by_super: dict[int, dict[int, float]] = {}
        if reachable_non_source and load_supers_needed and len(reachable_non_source) <= 1200:
            s_to_col = {s: idx for idx, s in enumerate(reachable_non_source)}
            m = len(reachable_non_source)
            g_mat = np.zeros((m, m), dtype=np.float64)
            for su, sv, e in contracted_edges:
                iu = s_to_col.get(su)
                iv = s_to_col.get(sv)
                if iu is None and iv is None:
                    continue
                # Only include edges inside reachable subgraph (source or reachable non-source)
                if (iu is None and su not in source_supers) or (iv is None and sv not in source_supers):
                    continue
                g_val = 1.0 / e.r_ohm
                if iu is not None:
                    g_mat[iu, iu] += g_val
                if iv is not None:
                    g_mat[iv, iv] += g_val
                if iu is not None and iv is not None:
                    g_mat[iu, iv] -= g_val
                    g_mat[iv, iu] -= g_val

            rhs = np.zeros((m, len(load_supers_needed)), dtype=np.float64)
            for col_idx, ls_node in enumerate(load_supers_needed):
                rhs[s_to_col[ls_node], col_idx] = 1.0

            try:
                v_sol = np.linalg.solve(g_mat, rhs)
                for col_idx, ls_node in enumerate(load_supers_needed):
                    r_eff = float(v_sol[s_to_col[ls_node], col_idx])
                    r_dijk = dist[ls_node]
                    # Rayleigh's Monotonicity invariant: 0 <= R_eff <= R_dijkstra
                    if math.isfinite(r_eff) and 0.0 <= r_eff <= r_dijk * 1.001 + 1e-9:
                        kcl_r_by_super[ls_node] = r_eff
                        v_map: dict[int, float] = {ss: 0.0 for ss in source_supers}
                        for s_id, row_i in s_to_col.items():
                            v_map[s_id] = float(v_sol[row_i, col_idx])
                        kcl_v_vec_by_super[ls_node] = v_map
            except np.linalg.LinAlgError:
                pass

        # 4. Assemble per-load-pad solution
        results: dict[int, dict[str, Any]] = {}
        for li in load_pad_indices:
            ls_node = raw_to_super[self.pad_node_ids[li]]
            r_dijk = dist[ls_node]
            if not math.isfinite(r_dijk):
                continue

            if ls_node in source_supers:
                results[li] = {
                    "r_eff_ohm": 0.0,
                    "r_dijkstra_ohm": 0.0,
                    "path_edges": [],
                    "edge_currents_per_amp": {},
                    "uses_pour_plane": False,
                    "via_count": 0,
                }
                continue

            # Reconstruct Dijkstra shortest-path edges
            path_edges: list[tuple[int, int, _GraphEdge]] = []
            cur: int | None = ls_node
            visited_guard: set[int] = set()
            while cur is not None and cur not in source_supers and cur not in visited_guard:
                visited_guard.add(cur)
                ei = prev_edge[cur]
                if ei is None:
                    break
                path_edges.append(contracted_edges[ei])
                cur = prev_node[cur]
            path_edges.reverse()

            r_eff = kcl_r_by_super.get(ls_node, r_dijk)
            v_map = kcl_v_vec_by_super.get(ls_node)

            # Current fraction I_e / I_load flowing through each path edge (1.0 if pure series / fallback)
            edge_currents_per_amp: dict[int, float] = {}
            for pe_idx, (su, sv, e) in enumerate(path_edges):
                if v_map is not None and su in v_map and sv in v_map:
                    frac = abs(v_map[su] - v_map[sv]) / e.r_ohm
                    edge_currents_per_amp[pe_idx] = min(max(frac, 0.0), 1.0)
                else:
                    edge_currents_per_amp[pe_idx] = 1.0

            via_ids_on_path = {e.primitive_id for _, _, e in path_edges if e.kind == "via" and e.primitive_id}
            uses_pour = any(e.kind == "pour" for _, _, e in path_edges)

            results[li] = {
                "r_eff_ohm": r_eff,
                "r_dijkstra_ohm": r_dijk,
                "path_edges": path_edges,
                "edge_currents_per_amp": edge_currents_per_amp,
                "uses_pour_plane": uses_pour,
                "via_count": len(via_ids_on_path),
            }
        return results


def _extract_bottleneck_and_temp_rise(
    doc: PcbDocument,
    outer_layers: set[int],
    path_edges: list[tuple[int, int, _GraphEdge]],
    edge_currents_per_amp: dict[int, float],
    load_current_a: float,
) -> tuple[IrDropBottleneck | None, float]:
    """Identify highest-resistance primitive on path (aggregating split sub-segments) & worst IPC-2152 dT."""
    if not path_edges:
        return None, 0.0

    # Aggregate split sub-segments belonging to the same primitive_id along this path
    agg: dict[tuple[str, str], dict[str, Any]] = {}
    worst_temp_rise = 0.0

    for idx, (_, _, e) in enumerate(path_edges):
        if e.kind == "contact":
            continue
        cur_e = load_current_a * edge_currents_per_amp.get(idx, 1.0)
        seg_dt = 0.0
        if e.kind in ("line", "arc"):
            thk_um = layer_copper_thickness_um(doc, e.layer_id, outer_layers=outer_layers)
            seg_dt = ipc2152_temp_rise_c(
                cur_e,
                e.width_mil,
                copper_thk_mil=thk_um * UM_TO_MIL,
                is_internal=(e.layer_id not in outer_layers),
            )
            worst_temp_rise = max(worst_temp_rise, seg_dt)
        elif e.kind == "via":
            seg_dt = ipc2152_via_temp_rise_c(cur_e, e.width_mil)
            worst_temp_rise = max(worst_temp_rise, seg_dt)

        key = (e.kind, e.primitive_id)
        if key not in agg:
            agg[key] = {
                "kind": e.kind,
                "primitive_id": e.primitive_id,
                "layer_id": e.layer_id,
                "width_mil": e.width_mil,
                "length_mil": e.length_mil,
                "r_ohm": e.r_ohm,
                "weighted_x": e.midpoint_mil[0] * max(e.r_ohm, 1e-9),
                "weighted_y": e.midpoint_mil[1] * max(e.r_ohm, 1e-9),
                "r_weight_sum": max(e.r_ohm, 1e-9),
                "temp_rise_c": seg_dt,
            }
        else:
            rec = agg[key]
            rec["r_ohm"] += e.r_ohm
            # For vias, both halves (L_a -> core and core -> L_b) share the same length (board height)
            if e.kind in ("line", "arc"):
                rec["length_mil"] += e.length_mil
            w_r = max(e.r_ohm, 1e-9)
            rec["weighted_x"] += e.midpoint_mil[0] * w_r
            rec["weighted_y"] += e.midpoint_mil[1] * w_r
            rec["r_weight_sum"] += w_r
            rec["temp_rise_c"] = max(rec["temp_rise_c"], seg_dt)

    # Prefer trace/arc/via bottlenecks over pour bypass edges
    non_pour = [v for v in agg.values() if v["kind"] != "pour"]
    candidates = non_pour if non_pour else list(agg.values())
    if not candidates:
        return None, round(worst_temp_rise, 2)

    top = max(candidates, key=lambda item: item["r_ohm"])
    mx = top["weighted_x"] / top["r_weight_sum"]
    my = top["weighted_y"] / top["r_weight_sum"]
    bn = IrDropBottleneck(
        primitive_id=str(top["primitive_id"]),
        kind=str(top["kind"]),
        layer_id=int(top["layer_id"]),
        width_mil=round(float(top["width_mil"]), 2),
        length_mil=round(float(top["length_mil"]), 1),
        resistance_mohm=round(float(top["r_ohm"]) * 1000.0, 3),
        midpoint_mil=(round(mx, 1), round(my, 1)),
        temp_rise_c=round(float(top["temp_rise_c"]), 2),
    )
    return bn, round(worst_temp_rise, 2)


# ---------------------------------------------------------------------------
# Public APIs
# ---------------------------------------------------------------------------
def analyze_board_ir_drop(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    *,
    rail_currents_a: dict[str, float] | None = None,
    ambient_temp_c: float = DEFAULT_OPERATING_TEMP_C,
) -> IrDropReport:
    """Analyze DC IR-drop and IPC-2152 trace temperature rise across all positive power rails on `doc`."""
    rho = copper_resistivity_ohm_m(ambient_temp_c)
    h_mm = board_thickness_mm(doc)

    if not doc.pads or not doc.components:
        return IrDropReport(
            ambient_temp_c=round(float(ambient_temp_c), 1),
            copper_resistivity_ohm_m=rho,
            board_thickness_mm=round(h_mm, 3),
            rails_analyzed=0,
            critical_count=0,
            warning_count=0,
            passed=True,
            board_thickness_measured=bool(doc.layer_phys),
        )

    p2c = pad_to_comp if pad_to_comp is not None else _match_pad_to_comp(doc)
    comp_pins, net_to_comps = _build_enriched_comp_net_maps(doc, p2c)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    # Case-insensitive user current overrides
    override_currents: dict[str, float] = {}
    if rail_currents_a:
        for k, v in rail_currents_a.items():
            if k and float(v) > 0.0:
                override_currents[k.strip().upper()] = float(v)

    # Identify 2/3-pin power-rail bridge components (switches, fuses, diodes, ferrite beads, 0R jumpers)
    power_bridge_cids: set[str] = set()
    for cid in doc.components:
        c_pwr_nets = {n.upper() for n in comp_pins.get(cid, {}).values() if n and is_positive_power_rail(n)}
        if len(c_pwr_nets) >= 2:
            power_bridge_cids.add(cid)

    # Group pads by positive power rail
    pads_by_unet: dict[str, list[PadPrimitive]] = {}
    net_disp: dict[str, str] = {}
    for pad in doc.pads.values():
        if pad.net_name and is_positive_power_rail(pad.net_name):
            uk = pad.net_name.upper()
            net_disp.setdefault(uk, pad.net_name)
            pads_by_unet.setdefault(uk, []).append(pad)

    rail_results: list[IrDropRailResult] = []
    findings: list[IrDropFinding] = []

    for unet, net_pads in sorted(pads_by_unet.items()):
        net_name = net_disp[unet]
        v_nom = infer_rail_nominal_voltage(net_name, default_v=3.3)
        if v_nom is None or v_nom <= 0.0:
            continue

        source_indices, load_indices, reg_input_load_cids = _classify_rail_sources_and_loads(
            doc,
            unet,
            v_nom,
            net_pads,
            p2c,
            comp_pins,
            net_to_comps,
            roles,
            power_bridge_cids,
        )
        if not source_indices or not load_indices:
            continue

        graph = _RailResistiveGraph(doc, net_name, net_pads, ambient_temp_c=ambient_temp_c)
        if not graph.net_lines and not graph.net_arcs and not graph.net_vias and not graph.has_pour_plane:
            continue

        pad_solutions = graph.solve_sources_to_loads(source_indices, load_indices)
        if not pad_solutions:
            continue

        src_des_list = sorted(
            {
                doc.components[p2c[net_pads[si].id]].designator or p2c[net_pads[si].id]
                for si in source_indices
                if net_pads[si].id in p2c and p2c[net_pads[si].id] in doc.components
            }
        )

        # Group load pads by owning load component: select each load IC's lowest-resistance supply pad
        loads_by_comp: dict[str, list[int]] = defaultdict(list)
        for li in load_indices:
            if li not in pad_solutions:
                continue
            cid = p2c.get(net_pads[li].id, "")
            if cid and cid in doc.components:
                loads_by_comp[cid].append(li)

        if not loads_by_comp:
            continue

        rail_paths: list[IrDropPathResult] = []
        for load_cid, pad_idxs in sorted(loads_by_comp.items()):
            best_li = min(pad_idxs, key=lambda idx: pad_solutions[idx]["r_eff_ohm"])
            sol = pad_solutions[best_li]
            load_des = doc.components[load_cid].designator or load_cid

            if unet in override_currents:
                i_load = override_currents[unet]
                cur_src = "user_override"
            else:
                est_i = estimate_component_load_current_a(
                    doc,
                    load_cid,
                    roles.get(load_cid, "other"),
                    is_regulator_input=(load_cid in reg_input_load_cids),
                    net_name=net_name,
                )
                # Minimum 0.15 A floor for trunk check when an active IC / regulator load exists
                i_load = max(est_i, 0.15)
                cur_src = "component_estimate"

            r_eff_ohm = float(sol["r_eff_ohm"])
            r_dijk_ohm = float(sol["r_dijkstra_ohm"])
            delta_v_mv = i_load * r_eff_ohm * 1000.0
            drop_pct = (delta_v_mv / 1000.0) / v_nom * 100.0
            bn, temp_rise_c = _extract_bottleneck_and_temp_rise(
                doc,
                graph.outer_layers,
                sol["path_edges"],
                sol["edge_currents_per_amp"],
                i_load,
            )
            sev = classify_ir_drop_severity(v_nom, delta_v_mv, drop_pct)

            rail_paths.append(
                IrDropPathResult(
                    net_name=net_name,
                    nominal_v=round(v_nom, 3),
                    source_designators=src_des_list,
                    load_designator=load_des,
                    load_comp_id=load_cid,
                    load_pad_id=net_pads[best_li].id,
                    load_current_a=round(i_load, 4),
                    current_source=cur_src,
                    path_resistance_mohm=round(r_eff_ohm * 1000.0, 3),
                    dijkstra_resistance_mohm=round(r_dijk_ohm * 1000.0, 3),
                    delta_v_mv=round(delta_v_mv, 2),
                    drop_pct=round(drop_pct, 2),
                    temp_rise_c=round(temp_rise_c, 2),
                    severity=sev,
                    via_count_on_path=int(sol["via_count"]),
                    uses_pour_plane=bool(sol["uses_pour_plane"]),
                    bottleneck=bn,
                )
            )

        # Sort paths worst-first so deduplication per bottleneck always preserves the worst severity
        rail_paths.sort(key=lambda p: (-p.drop_pct, -p.delta_v_mv, p.load_designator))
        worst = rail_paths[0]
        rail_results.append(
            IrDropRailResult(
                net_name=net_name,
                nominal_v=round(v_nom, 3),
                source_designators=src_des_list,
                load_designators=sorted({p.load_designator for p in rail_paths}),
                has_pour_plane=graph.has_pour_plane,
                pour_layers=graph.pour_layers,
                worst_path_resistance_mohm=worst.path_resistance_mohm,
                worst_delta_v_mv=worst.delta_v_mv,
                worst_drop_pct=worst.drop_pct,
                worst_temp_rise_c=worst.temp_rise_c,
                worst_severity=worst.severity,
                paths=rail_paths,
            )
        )

        # Emit deterministic POWER_IR_DROP_EXCESSIVE findings (deduplicated per bottleneck on same rail)
        reported_bn_ids: set[str] = set()
        for pr in rail_paths:
            if pr.severity is None:
                continue
            bn = pr.bottleneck
            bn_key = f"{bn.kind}:{bn.primitive_id}" if bn else f"pad:{pr.load_pad_id}"
            if bn_key in reported_bn_ids:
                continue
            reported_bn_ids.add(bn_key)

            src_label = "/".join(pr.source_designators[:2]) if pr.source_designators else "PWR_SRC"
            if bn is not None:
                loc = bn.midpoint_mil
                if bn.kind == "via":
                    bn_desc = (
                        f"瓶颈过孔 {bn.primitive_id} (钻孔 {bn.width_mil:.1f} mil, "
                        f"阻值 {bn.resistance_mohm:.2f} mΩ)"
                    )
                else:
                    bn_desc = (
                        f"瓶颈走线 {bn.primitive_id} (L{bn.layer_id}, 宽 {bn.width_mil:.1f} mil × "
                        f"长 {bn.length_mil:.1f} mil, 阻值 {bn.resistance_mohm:.1f} mΩ)"
                    )
            else:
                load_pad_obj = doc.pads.get(pr.load_pad_id)
                loc = (
                    (round(load_pad_obj.center_x, 1), round(load_pad_obj.center_y, 1))
                    if load_pad_obj is not None
                    else None
                )
                bn_desc = "串联供电路径"

            findings.append(
                IrDropFinding(
                    code="POWER_IR_DROP_EXCESSIVE",
                    severity=pr.severity,
                    confidence="CONFIRMED",
                    category="pi_power",
                    message=(
                        f"直流电源轨 '{net_name}' ({pr.nominal_v:.2g}V) 从 {src_label} → {pr.load_designator} "
                        f"存在超标 IR 压降：在 {pr.load_current_a:.2f}A 负载电流下路径总阻值 {pr.path_resistance_mohm:.1f} mΩ，"
                        f"直流跌压 ΔV = {pr.delta_v_mv:.1f} mV ({pr.drop_pct:.2f}%)，"
                        f"铜箔温升 ΔT ≈ {pr.temp_rise_c:.1f}°C（{bn_desc}）。"
                        f"建议加宽电源干线（≥25~40 mil）、并联过孔或改用整层电源铺铜平面"
                    ),
                    designators=([pr.source_designators[0]] if pr.source_designators else []) + [pr.load_designator],
                    net_name=net_name,
                    location_mil=loc,
                    metrics={
                        "nominal_v": pr.nominal_v,
                        "load_current_a": pr.load_current_a,
                        "path_resistance_mohm": pr.path_resistance_mohm,
                        "delta_v_mv": pr.delta_v_mv,
                        "drop_pct": pr.drop_pct,
                        "temp_rise_c": pr.temp_rise_c,
                        "bottleneck_width_mil": bn.width_mil if bn is not None else None,
                        "bottleneck_length_mil": bn.length_mil if bn is not None else None,
                        "bottleneck_id": bn.primitive_id if bn is not None else "",
                        "bottleneck_kind": bn.kind if bn is not None else "",
                        "bottleneck_resistance_mohm": bn.resistance_mohm if bn is not None else 0.0,
                        "ambient_temp_c": round(float(ambient_temp_c), 1),
                        "current_source": pr.current_source,
                        "model_boundary": IR_DROP_MODEL_BOUNDARY,
                    },
                )
            )

    crit_cnt = sum(1 for f in findings if f.severity == "CRITICAL")
    warn_cnt = sum(1 for f in findings if f.severity == "WARNING")
    return IrDropReport(
        ambient_temp_c=round(float(ambient_temp_c), 1),
        copper_resistivity_ohm_m=rho,
        board_thickness_mm=round(h_mm, 3),
        rails_analyzed=len(rail_results),
        critical_count=crit_cnt,
        warning_count=warn_cnt,
        passed=(crit_cnt == 0 and warn_cnt == 0),
        model_boundary=IR_DROP_MODEL_BOUNDARY,
        board_thickness_measured=bool(doc.layer_phys),
        rails=rail_results,
        findings=findings,
    )


def check_power_ir_drop(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    *,
    rail_currents_a: dict[str, float] | None = None,
    ambient_temp_c: float = DEFAULT_OPERATING_TEMP_C,
) -> list[IrDropFinding]:
    """Preflight-ready Rule #80 wrapper returning `POWER_IR_DROP_EXCESSIVE` findings compatible with `PreflightFinding`."""
    report = analyze_board_ir_drop(
        doc,
        pad_to_comp=pad_to_comp,
        rail_currents_a=rail_currents_a,
        ambient_temp_c=ambient_temp_c,
    )
    return report.findings
