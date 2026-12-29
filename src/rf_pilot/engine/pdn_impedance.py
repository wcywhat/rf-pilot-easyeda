"""Frequency-Domain Power Distribution Network (PDN) Target Impedance & Anti-Resonance Engine.

Vectorized NumPy frequency-domain solver (10 kHz – 500 MHz) for EasyEDA Pro `.eprj3`/`.epcb2` boards:
1. Rail discovery & target impedance Z_target = (V_dd * ripple_pct / 100) / Delta_I_transient
   evaluated up to f_PDN,max (100 MHz general MCU/RF rails; 250 MHz high-speed SoC/DDR core rails).
2. Geometry-aware parasitic extraction: shunt capacitors, Class-II MLCC DC-bias derating C_eff(V_dd),
   empirical ESR(C_nom, pkg, tech) + sqrt(f) skin loss, mounting + spreading loop inductance
   L_loop = L_body + L_trace + L_via + L_spread, VRM RL branch, 4+ layer parallel-plate C_plane,
   and active-IC package/on-die handoff capacitance.
3. Topographic-prominence (>= 2.5 dB) parallel anti-resonance detector, sub-ms LCSC Basic Part
   decoupling optimizer, and publication-quality dark-mode SVG/HTML + 1600x960 Pillow PNG charts.
"""

from __future__ import annotations

import html, inspect, io, math, re, time
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, NamedTuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from shapely.geometry import Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import is_ground_net_name, parse_complex_polygon
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument, ViaPrimitive, find_epcb2_files, parse_epcb2
from rf_pilot.physics.stackups import StackupResolution, resolve_stackup_with_source
from .ir_drop import _HIGH_CURRENT_SOC_KEYWORDS, _MCU_KEYWORDS, board_thickness_mm, infer_rail_nominal_voltage, is_positive_power_rail
from .pi_emc import DCDC_IC_KEYWORDS, LDO_OR_PMIC_KEYWORDS
from .pmic_audit import _build_comp_maps, _discover_regulators_and_tree, _infer_effective_rail_voltage, _is_bga_core_rail, estimate_rail_peak_current_a
from .rf_chain import _extract_device_name
from .rlc_audit import classify_component_role, format_capacitance, is_component_dnp, parse_capacitance_farad, parse_capacitor_voltage_rating, parse_resistance_ohm

try:
    from .supply_chain_alt import estimate_mlcc_dc_bias_retention as _ext_dc_bias_fn
except (ImportError, SyntaxError):
    _ext_dc_bias_fn = None

EPS0_F_PER_M = 8.854187817e-12
MU0_OVER_2PI_NH_PER_MM = 0.20  # mu_0 / (2*pi) = 2e-7 H/m = 0.20 nH/mm
MIL_TO_M = 25.4e-6
TRACE_STUB_IND_NH_PER_MM = 0.50
TWO_LAYER_SPREAD_NH_PER_MM = 0.35
TWO_LAYER_SPREAD_CAP_MM = 25.0
PLANE_PERFORATION_FILL_FACTOR = 0.92

PACKAGE_BODY_ESL_NH: dict[str, float] = {
    "01005": 0.20, "0201": 0.28, "0402": 0.42, "0603": 0.62, "0805": 0.85,
    "1206": 1.10, "1210": 1.25, "1812": 1.45, "TANTALUM": 1.90, "RADIAL": 2.40,
}
_PKG_ESR_SCALE: dict[str, float] = {
    "01005": 1.18, "0201": 1.10, "0402": 0.96, "0603": 1.00, "0805": 1.06, "1206": 1.14, "1210": 1.18,
}
_MLCC_ESR_ANCHORS: tuple[tuple[float, float], ...] = (
    (10e-12, 0.145), (100e-12, 0.085), (1e-9, 0.054), (10e-9, 0.033), (100e-9, 0.017),
    (470e-9, 0.011), (1e-6, 0.0085), (4.7e-6, 0.0058), (10e-6, 0.0040), (22e-6, 0.0030), (47e-6, 0.0025),
)
_METRIC_TO_EIA_PKG: tuple[tuple[float, float, str], ...] = (
    (0.45, 0.25, "01005"), (0.75, 0.42, "0201"), (1.25, 0.70, "0402"),
    (1.85, 1.05, "0603"), (2.40, 1.50, "0805"), (3.50, 1.95, "1206"), (3.60, 2.80, "1210"),
)
_OPAMP_DRIVER_RE = re.compile(
    r"(?<![A-Z])(?:LM321|LM358|LM324|LM258|LM224|LM2904|LM2902|LMV321|LMV358|LMV324|"
    r"OPA\d|OP07|OP27|TL07\d?|TL08\d?|TL97\d?|NE5532|NJM4558|RC4558|JRC4558|"
    r"AD8\d{2,3}|MCP60\d{2}|TLV23\d{2}|TLV90\d{2}|GS85\d{2}|SGM85\d{2}|"
    r"TSV91\d|LMC64\d{2}|THS\d{3,4}|LMH6\d{3}|INA\d{3})|运放|运算放大器"
)
_OPAMP_OUT_PIN_RE = re.compile(r"^(?:(?:[VA]?OUT|VO|O)[_ ]?[1-4A-D]?|[1-4A-D][_ ]?(?:[VA]?OUT|VO))$")
_OPAMP_INM_PIN_RE = re.compile(r"^(?:(?:-IN|IN-|INN)[_ ]?[1-4A-D]?|[1-4A-D][_ ]?(?:-IN|IN-|INN))$")
_OPAMP_HIGHZ_IN_PIN_RE = re.compile(
    r"^(?:[+-]IN[1-4A-D]?|IN[1-4A-D]?[+-]|[1-4A-D]IN[+-]|IN[PN][1-4A-D]?|VIN[1-4A-D]?[+-]|V?REF|BIAS)$"
)
_VREF_DRIVER_PART_RE = re.compile(
    r"(?<![A-Z])(?:LT1009|TL431|AZ431|TLV431|CJ431|LM4040|LM385|LM285|LM336|"
    r"REF30\d{2}|REF31\d{2}|REF33\d{2}|REF50\d{2}|REF19\d|REF0[123]|"
    r"ADR\d{3,4}|MAX6\d{3}|ISL210\d{2}|LM4128|LM4132|MCP15\d{2})"
)
_VREF_DRIVER_TAG_RE = re.compile(r"电压基准|基准源|基准电压|基准芯片|VOLTAGE\s*REF|SHUNT\s*REF")
_VREF_DRIVER_RE = re.compile(
    _VREF_DRIVER_PART_RE.pattern + "|" + _VREF_DRIVER_TAG_RE.pattern
)
_POWER_REGULATOR_IDENTITY_RE = re.compile(
    r"(?<![A-Z])(?:AMS1117|LM1117|TLV1117|LD1117|LM317|LM337|LM78\d{2}|78L\d{2}|LM79\d{2}|"
    r"ME6211|XC6206|RT9013|RT9193|SPX3819|AP2112|MIC5205|TPS7[A-Z0-9]{2,4}|"
    r"TPS54\d{2,3}|TPS56\d{2,3}|TPS62\d{2,3}|TPS63\d{2,3}|MP1584|MP2359|MP2451|"
    r"SY80\d{2}|SY81\d{2}|SY82\d{2}|LM2596|XL4015|MT3608|ETA34\d{2}|RY84\d{2}|RY91\d{2}|"
    r"RK80\d|AXP\d{3}|PMIC|LDO|BUCK|BOOST|DC-DC)|线性稳压|开关稳压|降压稳压|升压稳压|三端稳压"
)
_SHUNT_VREF_RE = re.compile(r"(?<![A-Z])(?:LT1009|TL431|AZ431|TLV431|CJ431|LM4040|LM385|LM285|LM336)")
_VREF_OUT_PIN_RE = re.compile(r"^(?:V?OUT|VO|V?REF|REF_?OUT|CATHODE|K|KA|REG)$")
_POWER_SUPPLY_PIN_NAMES = frozenset({
    "V+", "V-", "VCC", "VDD", "VSS", "GND", "AGND", "DGND", "VIN", "IN", "ANODE", "A", "EN", "SHDN", "NC",
})
_DIGITAL_CORE_KEYWORDS: tuple[str, ...] = (
    "SX126", "SX127", "SX128", "CC110", "CC25", "CC26", "NRF24", "NRF52", "NRF53",
    "DW1000", "DW3000", "RTL8", "MT76", "WIFI", "BLE", "LORA", "ZIGBEE",
    "FPGA", "CPLD", "ZYNQ", "ICE40", "ECP5", "DSP", "TMS320", "CORTEX", "RISC-V",
    "USB3", "PHY", "LAN87", "W5500", "FT232", "CH340", "CP210", "MCU", "SOC",
    "DRV8", "TMC2", "单片机", "微控制器", "主控", "处理器", "无线收发",
)

_RAIL_PRIORITY_EXACT: dict[str, int] = {
    "VDD_CPU": 100, "VDD_ARM": 99, "VDD_BIG": 98, "VDD_LOGIC": 96, "VDD_CORE": 95,
    "VDD_GPU": 94, "VDD_NPU": 92, "VDD_SOC": 91, "VCC_DDR": 90, "VDD_DDR": 90,
    "VDDQ_DDR": 89, "VCC0V6_DDR": 88, "3V3": 85, "+3V3": 85, "+3.3V": 85, "3.3V": 85,
    "VCC_3V3": 84, "VDD_3V3": 84, "VCC3V3": 83, "VCC3V3_SYS": 83, "1V8": 80, "+1V8": 80,
    "VCC_1V8": 80, "VDD_1V8": 80, "5V": 76, "+5V": 76, "VCC_5V": 75, "VCC5V0_SYS": 75, "VCC": 74, "VDD": 74,
}


class _LcscCapSpec(NamedTuple):
    lcsc_part: str
    mpn: str
    value_label: str
    c_nom_f: float
    rated_v: float
    package: str
    dielectric: str
    tech: str = "mlcc"
    bonus_db: float = 0.20
    bga_only: bool = False


_LCSC_DECAP_CATALOG: tuple[_LcscCapSpec, ...] = (
    _LcscCapSpec("C1523", "0402B102K500NT", "1nF", 1.0e-9, 50.0, "0402", "X7R", bonus_db=0.10),
    _LcscCapSpec("C15195", "CL05B103KO5NNNC", "10nF", 10.0e-9, 16.0, "0402", "X7R", bonus_db=0.25),
    _LcscCapSpec("C1525", "CL05B104KO5NNNC", "100nF", 100.0e-9, 16.0, "0402", "X7R", bonus_db=0.48),
    _LcscCapSpec("C307331", "CL05B104KB54PNC", "100nF", 100.0e-9, 50.0, "0402", "X7R", bonus_db=0.35),
    _LcscCapSpec("C16772", "CL05B224KO5NNNC", "220nF", 220.0e-9, 16.0, "0402", "X7R", bonus_db=0.20),
    _LcscCapSpec("C29823", "CL05A474KA5NNNC", "470nF", 470.0e-9, 25.0, "0402", "X5R", bonus_db=0.20),
    _LcscCapSpec("C52923", "CL05A105KA5NQNC", "1uF", 1.0e-6, 25.0, "0402", "X5R", bonus_db=0.48),
    _LcscCapSpec("C15849", "CL10A105KB8NNNC", "1uF", 1.0e-6, 50.0, "0603", "X5R", bonus_db=0.30),
    _LcscCapSpec("C23630", "CL10A225KO8NNNC", "2.2uF", 2.2e-6, 16.0, "0603", "X5R", bonus_db=0.18),
    _LcscCapSpec("C23733", "CL05A475MP5NRNC", "4.7uF", 4.7e-6, 10.0, "0402", "X5R", bonus_db=0.20),
    _LcscCapSpec("C19666", "CL10A475KO8NNNC", "4.7uF", 4.7e-6, 16.0, "0603", "X5R", bonus_db=0.22),
    _LcscCapSpec("C19702", "CL10A106KP8NNNC", "10uF", 10.0e-6, 10.0, "0603", "X5R", bonus_db=0.30),
    _LcscCapSpec("C15850", "CL21A106KAYNNNE", "10uF", 10.0e-6, 25.0, "0805", "X5R", bonus_db=0.28),
    _LcscCapSpec("C440198", "GRM21BR61H106KE43L", "10uF", 10.0e-6, 50.0, "0805", "X5R", bonus_db=0.24),
    _LcscCapSpec("C270435", "CL03B104KO3NNNC", "100nF", 100.0e-9, 16.0, "0201", "X7R", bonus_db=0.10, bga_only=True),
)


@dataclass
class CapacitorBranchModel:
    comp_id: str
    designator: str
    value_label: str
    c_nom_f: float
    c_eff_f: float
    dc_bias_retention: float
    dc_bias_source: str
    rated_v: float
    package: str
    dielectric: str
    tech: str
    esr_ohm: float
    l_body_nh: float
    l_trace_nh: float
    l_via_nh: float
    l_spread_nh: float
    l_loop_nh: float
    srf_hz: float
    srf_mhz: float
    dist_to_ic_mm: float
    stub_len_mm: float
    layer_id: int
    xy_mil: tuple[float, float]
    value_inferred: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class AntiResonancePeak:
    f_peak_hz: float
    f_peak_mhz: float
    z_peak_ohm: float
    z_target_ohm: float
    exceeds_target: bool
    in_target_band: bool
    q_prominence_db: float
    over_target_db: float
    culprits: list[str]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class DecouplingAddition:
    lcsc_part: str
    mpn: str
    value_label: str
    package: str
    dielectric: str
    rated_v: float
    quantity: int
    c_nom_f: float
    c_eff_each_f: float
    esr_each_mohm: float
    l_loop_each_nh: float
    srf_mhz: float
    placement_rule: str
    rationale: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PdnImpedanceFinding:
    code: str
    severity: str
    confidence: str = "CONFIRMED"
    category: str = "pi_pdn"
    message: str = ""
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ---------------------------------------------------------------------------
# Capacitor DC-Bias Derating & ESR / ESL Physics Formulas
# ---------------------------------------------------------------------------
def estimate_mlcc_dc_bias_retention_builtin(
    c_nom_f: float, rated_v: float, applied_v: float,
    package: str = "0402", dielectric: str = "X7R", tech: str = "mlcc",
) -> float:
    """Physics-grounded ferroelectric Class-II BaTiO3 DC-bias retention ratio in [0.15, 1.0]."""
    if applied_v <= 0.0 or tech != "mlcc":
        return 1.0
    diel_u = (dielectric or "X7R").strip().upper()
    if diel_u in ("C0G", "NP0", "NPO", "FILM", "TANTALUM", "AL_ELECTROLYTIC"):
        return 1.0
    pkg_map = {
        "01005": (1.60, 0.047), "0201": (1.42, 0.10), "0402": (1.18, 0.47),
        "0603": (0.92, 2.20), "0805": (0.74, 4.70), "1206": (0.58, 10.0), "1210": (0.50, 22.0),
    }
    alpha_pkg, ref_uf = pkg_map.get(package, (0.85, 1.0))
    diel_mult = {"X7R": 1.00, "X6S": 1.14, "X5R": 1.18, "Y5V": 1.85}.get(diel_u, 1.05)
    density = min(max(1.0 + 0.14 * math.log10(max((c_nom_f * 1e6) / ref_uf, 0.1)), 0.65), 1.65)
    u_ratio = max(float(applied_v), 0.0) / max(float(rated_v), 2.0)
    return float(min(max(1.0 / (1.0 + alpha_pkg * diel_mult * density * (u_ratio ** 1.75)), 0.15), 1.0))


def compute_dc_bias_retention(
    *, c_nom_f: float, rated_v: float, applied_v: float,
    package: str, dielectric: str, tech: str, comp: ComponentPrimitive | None = None,
) -> tuple[float, str]:
    """Compute effective capacitance retention ratio, preferring `.supply_chain_alt` when available."""
    if tech != "mlcc" or dielectric.upper() in ("C0G", "NP0", "NPO"):
        return 1.0, "class1_or_bulk_zero_loss"
    if _ext_dc_bias_fn is not None:
        sig = inspect.signature(_ext_dc_bias_fn)
        tech_tag = "TANT_POLYMER" if tech == "tantalum" else ("AL_ELEC" if tech == "electrolytic" else "CLASS2_MLCC")
        aliases: dict[str, Any] = {
            "c_nom_f": c_nom_f, "capacitance_f": c_nom_f, "v_dc": applied_v, "applied_v": applied_v,
            "v_bias": applied_v, "vdd_v": applied_v, "v_rated": rated_v, "rated_v": rated_v,
            "package": package, "pkg": package, "dielectric": dielectric, "cap_technology": tech_tag, "comp": comp,
        }
        kwargs: dict[str, Any] = {}
        ok = True
        for pname, param in sig.parameters.items():
            if param.kind in (inspect.Parameter.VAR_POSITIONAL, inspect.Parameter.VAR_KEYWORD):
                continue
            if pname in aliases and aliases[pname] is not None:
                kwargs[pname] = aliases[pname]
            elif param.default is inspect.Parameter.empty:
                ok = False
                break
        if ok and kwargs:
            try:
                raw_res = _ext_dc_bias_fn(**kwargs)
            except (TypeError, ValueError):
                raw_res = None
            if isinstance(raw_res, dict) and isinstance(raw_res.get("retention_ratio"), (int, float)):
                return min(max(float(raw_res["retention_ratio"]), 0.08), 1.0), "supply_chain_alt"
            if isinstance(raw_res, (int, float)):
                val = float(raw_res) / 100.0 if 1.05 < float(raw_res) <= 105.0 else float(raw_res)
                if 0.05 <= val <= 1.05:
                    return min(max(val, 0.08), 1.0), "supply_chain_alt"
    return estimate_mlcc_dc_bias_retention_builtin(c_nom_f, rated_v, applied_v, package, dielectric, tech), "builtin_ferroelectric_model"


def estimate_capacitor_esr_ohm(
    c_nom_f: float, package: str = "0402", tech: str = "mlcc", dielectric: str = "X7R",
) -> float:
    """Empirical capacitor ESR (Ohm at SRF) across MLCC, Tantalum, and Aluminum Electrolytic parts."""
    c_clamped = max(float(c_nom_f), 1e-12)
    c_uf = c_clamped * 1e6
    if tech == "tantalum":
        return float(min(max(0.16 * ((47.0 / max(c_uf, 4.7)) ** 0.35), 0.080), 0.240))
    if tech == "electrolytic":
        return float(min(max(0.24 * ((47.0 / max(c_uf, 4.7)) ** 0.38), 0.100), 0.350))
    anchors = _MLCC_ESR_ANCHORS
    if c_clamped <= anchors[0][0]:
        base_esr = anchors[0][1]
    elif c_clamped >= anchors[-1][0]:
        base_esr = anchors[-1][1]
    else:
        log_c, base_esr = math.log10(c_clamped), anchors[4][1]
        for idx in range(len(anchors) - 1):
            c0, r0 = anchors[idx]
            c1, r1 = anchors[idx + 1]
            if c0 <= c_clamped <= c1:
                t = (log_c - math.log10(c0)) / max(math.log10(c1) - math.log10(c0), 1e-9)
                base_esr = 10.0 ** (math.log10(r0) + t * (math.log10(r1) - math.log10(r0)))
                break
    diel_scale = 0.85 if dielectric.upper() in ("C0G", "NP0", "NPO") else 1.0
    return float(max(base_esr * _PKG_ESR_SCALE.get(package, 1.0) * diel_scale, 0.0020))


def via_loop_inductance_nh(h_plane_mm: float, drill_dia_mm: float = 0.30) -> float:
    h_mm, d_mm = max(float(h_plane_mm), 0.04), max(float(drill_dia_mm), 0.12)
    return float(MU0_OVER_2PI_NH_PER_MM * h_mm * (math.log(max(4.0 * h_mm / d_mm, 1.05)) + 1.0))


def spreading_inductance_nh(
    dist_ic_mm: float, *, has_adjacent_gnd_plane: bool, h_cavity_mm: float, r0_mm: float = 0.50,
) -> float:
    r_mm = max(float(dist_ic_mm), 0.15)
    if has_adjacent_gnd_plane:
        return float(MU0_OVER_2PI_NH_PER_MM * max(float(h_cavity_mm), 0.10) * math.log(1.0 + r_mm / max(r0_mm, 0.15)))
    return float(TWO_LAYER_SPREAD_NH_PER_MM * min(r_mm, TWO_LAYER_SPREAD_CAP_MM))


# ---------------------------------------------------------------------------
# Package, Dielectric & Fast Pour-Outline Board Context Helpers
# ---------------------------------------------------------------------------
def _comp_metadata_blob(comp: ComponentPrimitive) -> str:
    parts = [comp.designator or ""]
    for key in ("FootprintName", "Value", "LCSC Part Name", "Description", "Supplier Part", "3D Model Title"):
        if (val := comp.attrs.get(key)) not in (None, ""):
            parts.append(str(val))
    if isinstance(tags := comp.attrs.get("DeviceTags"), (list, tuple)):
        parts.extend(str(t) for t in tags)
    if dev := _extract_device_name(comp):
        parts.append(dev)
    return " ".join(parts).upper()


def _infer_cap_tech_pkg_dielectric(
    comp: ComponentPrimitive, c_nom_f: float, cpads: list[PadPrimitive],
) -> tuple[str, str, str]:
    blob = _comp_metadata_blob(comp)
    if any(k in blob for k in ("TANTALUM", "钽", "CASE-A", "CASE-B", "CASE-C", "CASE-D", "TAJA", "TAJB", "T491")):
        tech = "tantalum"
    elif any(k in blob for k in ("ELECTROLYTIC", "电解", "ALUMINUM", "铝", "CAP-TH", "RADIAL", "ECAP", "SMD_D4", "SMD_D5", "SMD_D6", "SMD_D8", "SMD_D10")):
        tech = "electrolytic"
    else:
        tech = "mlcc"

    fp_str = f"{comp.attrs.get('FootprintName') or ''} {_extract_device_name(comp)} {comp.attrs.get('LCSC Part Name') or ''}".upper()
    pkg = next((c for c in ("01005", "0201", "0402", "0603", "0805", "1206", "1210", "1812") if re.search(rf"(?:^|[^0-9]){c}(?:[^0-9]|$)", fp_str)), "")
    if not pkg:
        pkg = next((pc for pat, pc in (
            (r"\b(?:CL03|GRM03|GCM03|CC0201)\w*", "0201"), (r"\b(?:CL05|GRM15|GCM15|GJM15|CC0402)\w*", "0402"),
            (r"\b(?:CL10|GRM18|GCM18|CC0603)\w*", "0603"), (r"\b(?:CL21|GRM21|GCM21|CC0805)\w*", "0805"),
            (r"\b(?:CL31|GRM31|GCM31|CC1206)\w*", "1206"),
        ) if re.search(pat, blob)), "")
    if not pkg and (m_lw := re.search(r"L(\d+(?:\.\d+)?)\s*[-_X×]\s*W(\d+(?:\.\d+)?)", blob)):
        l_mm, w_mm = sorted((float(m_lw.group(1)), float(m_lw.group(2))), reverse=True)
        pkg = next((cp for ml, mw, cp in _METRIC_TO_EIA_PKG if l_mm <= ml and w_mm <= mw), "")
    if not pkg and len(cpads) >= 2:
        span = math.hypot(cpads[0].center_x - cpads[1].center_x, cpads[0].center_y - cpads[1].center_y)
        pkg = next((cp for lim, cp in ((18.0, "0201"), (34.0, "0402"), (55.0, "0603"), (80.0, "0805"), (125.0, "1206")) if span <= lim), "")
        if not pkg and span > 145.0 and c_nom_f >= 22e-6 and tech == "mlcc":
            tech = "electrolytic"

    if tech == "tantalum":
        return tech, pkg or "TANTALUM", "TANTALUM"
    if tech == "electrolytic":
        return tech, pkg or "RADIAL", "AL_ELECTROLYTIC"
    pkg = pkg or ("0805" if c_nom_f >= 10e-6 else ("0603" if c_nom_f >= 1e-6 else "0402"))
    if c_nom_f >= 47e-6 and pkg not in ("0402", "0603", "0805", "1206", "1210"):
        return "electrolytic", "RADIAL", "AL_ELECTROLYTIC"
    if any(k in blob for k in ("C0G", "NP0", "NPO")) or re.search(r"(?:0201|0402|0603|0805)CG\d", blob):
        return tech, pkg, "C0G"
    diel = next((d for d in ("X7R", "X6S", "Y5V", "X5R") if d in blob), "C0G" if c_nom_f <= 1.0e-9 else ("X5R" if c_nom_f >= 4.7e-6 else "X7R"))
    return tech, pkg, diel


def _default_voltage_rating(c_nom_f: float, pkg: str, vdd_v: float) -> float:
    floor_v = max(6.3, math.ceil(vdd_v * 1.4))
    if c_nom_f >= 10e-6:
        base = 6.3 if pkg in ("0402", "0603") else (10.0 if pkg == "0805" else 16.0)
    elif c_nom_f >= 1e-6:
        base = 10.0 if pkg in ("0201", "0402") else (16.0 if pkg == "0603" else 25.0)
    elif c_nom_f >= 10e-9:
        base = 16.0 if pkg in ("0201", "0402") else 50.0
    else:
        base = 25.0 if pkg == "0201" else 50.0
    return float(max(base, floor_v))


def _resolve_rail_voltage(net_name: str) -> float | None:
    u = net_name.strip().upper()
    if m_p := re.search(r"(?<![0-9])(\d{1,2})[PV](\d{1,2})V?(?![0-9])", u):
        val = float(f"{m_p.group(1)}.{m_p.group(2)}")
        if 0.5 <= val <= 48.0:
            return val
    return _infer_effective_rail_voltage(net_name) or infer_rail_nominal_voltage(net_name)


def _resolve_pcb_document(project_or_doc: str | Path | PcbDocument) -> PcbDocument:
    return project_or_doc if isinstance(project_or_doc, PcbDocument) else parse_epcb2(find_epcb2_files(Path(project_or_doc))[0])


def _rail_base_priority(net_name: str) -> int:
    u = net_name.strip().upper()
    if u in _RAIL_PRIORITY_EXACT:
        return _RAIL_PRIORITY_EXACT[u]
    if _is_bga_core_rail(u):
        return 93
    if "DDR" in u:
        return 87
    if "3V3" in u or "3.3V" in u:
        return 79
    if any(k in u for k in ("1V8", "1.8V", "0V9", "1V2", "1P05", "1P8")):
        return 78
    return 72 if "5V" in u else (66 if "12V" in u else 50)


def _infer_pdn_max_freq_hz(
    net_name: str,
    vdd_v: float,
    has_high_speed_soc: bool,
    f_max_hz: float,
    *,
    board_speed_profile: str = "digital_mcu_or_rf",
    driver_class: str = "",
) -> float:
    if driver_class in ("opamp_output", "voltage_reference", "virtual_ground_ref_input"):
        return min(1.0e6, float(f_max_hz))
    if board_speed_profile == "analog_or_low_speed":
        return min(5.0e6, float(f_max_hz))
    u = net_name.strip().upper()
    is_core = _is_bga_core_rail(u) or "DDR" in u or vdd_v <= 1.55 or (has_high_speed_soc and vdd_v <= 1.95)
    return min(250.0e6 if is_core else 100.0e6, float(f_max_hz))


def _classify_board_speed_profile(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    roles: dict[str, str],
    net_disp: dict[str, str],
) -> str:
    """Classify board digital speed regime from actual populated ICs (avoid 100 MHz SoC mask on pure analog boards)."""
    if any(_is_bga_core_rail(u) or "DDR" in u for u in net_disp):
        return "high_speed_soc"
    has_digital = False
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        blob = _comp_metadata_blob(comp)
        if any(kw in blob for kw in _HIGH_CURRENT_SOC_KEYWORDS):
            return "high_speed_soc"
        if roles.get(cid) == "ic" and len(comp_pins.get(cid, {})) >= 90:
            return "high_speed_soc"
        if any(kw in blob for kw in _MCU_KEYWORDS) or any(kw in blob for kw in _DIGITAL_CORE_KEYWORDS):
            has_digital = True
    return "digital_mcu_or_rf" if has_digital else "analog_or_low_speed"


def _is_opamp_highz_input_pin_set(
    doc: PcbDocument,
    cid: str,
    rail_pnums: list[str],
    ppins: dict[str, str],
    cpads: list[PadPrimitive],
) -> tuple[bool, list[str]]:
    """Return `(all_highz_inputs, pin_labels)` for an op-amp IC touching a candidate virtual-ground rail."""
    pmeta = doc.component_pin_meta.get(cid) or {}
    labels: list[str] = []
    if pmeta:
        for pnum in sorted(rail_pnums):
            meta = pmeta.get(pnum) or {}
            pname = re.sub(r"[\s_]", "", str(meta.get("name") or "").strip().upper())
            ptype = str(meta.get("type") or "").strip().upper()
            if ptype == "POWER" or not pname or pname in _POWER_SUPPLY_PIN_NAMES:
                return False, []
            if not _OPAMP_HIGHZ_IN_PIN_RE.match(pname):
                return False, []
            labels.append(f"{pnum}({pname})")
        return bool(labels), labels
    # Fallback without symbol pin metadata: JEDEC dual/quad/single op-amp input pin numbers
    pin_cnt = max(len(cpads), len(ppins))
    blob = _comp_metadata_blob(doc.components[cid])
    if pin_cnt == 8 and re.search(r"(?:LM358|LM258|LM2904|TL072|TL082|TL972|NE5532|OPA2|MCP60\d2|TLV\d{3}2)", blob):
        in_pins = {"2", "3", "5", "6"}
    elif pin_cnt == 14 and re.search(r"(?:LM324|LM224|LM2902|TL074|TL084|OPA4|MCP60\d4|TLV\d{3}4)", blob):
        in_pins = {"2", "3", "5", "6", "9", "10", "12", "13"}
    elif pin_cnt == 5 and re.search(r"(?:LM321|LMV321)", blob):
        in_pins = {"1", "3"}
    else:
        return False, []
    if all(pnum in in_pins for pnum in rail_pnums):
        return True, [f"{pnum}(IN)" for pnum in sorted(rail_pnums)]
    return False, []


def _detect_virtual_ground_ref_input(
    ctx: _BoardPdnContext,
    net_name: str,
    rail_cids: list[str],
    reg_kind: str,
) -> tuple[bool, list[str], list[dict[str, Any]]]:
    """Detect off-board virtual-ground/reference headers feeding only analog op-amp high-Z inputs (< 5 mA DC)."""
    doc, unet = ctx.doc, net_name.strip().upper()
    if ctx.board_speed_profile != "analog_or_low_speed" or reg_kind in ("pmic", "dcdc", "ldo") or unet in ctx.reg_source_cids_by_unet:
        return False, [], []
    # Require 0 active local power regulators on the board so real regulated power trees are never misclassified
    if ctx.reg_kind_by_unet:
        return False, [], []

    v_rail = _resolve_rail_voltage(net_name) or 2.5
    connector_cids: list[str] = []
    analog_targets: list[str] = []
    est_dc_ma = 0.0

    for cid in rail_cids:
        comp = doc.components[cid]
        role = ctx.roles.get(cid, "other")
        blob = _comp_metadata_blob(comp)
        if role in ("ldo", "dcdc") or _POWER_REGULATOR_IDENTITY_RE.search(blob):
            return False, [], []
        if role == "connector":
            connector_cids.append(cid)
            continue
        if role in ("capacitor", "testpoint_or_jumper"):
            continue
        if role == "ic":
            if not _OPAMP_DRIVER_RE.search(blob):
                return False, [], []
            ppins = dict(doc.component_pin_nets.get(cid) or {})
            ppins.update(ctx.comp_pins.get(cid) or {})
            rail_pnums = [pnum for pnum, pnet in ppins.items() if pnet and pnet.strip().upper() == unet]
            ok_in, plabels = _is_opamp_highz_input_pin_set(doc, cid, rail_pnums, ppins, ctx.comp_pads.get(cid, []))
            if not ok_in:
                return False, [], []
            des = comp.designator or cid
            analog_targets.extend(f"{des}.{lb}" for lb in plabels)
            continue
        if role == "resistor":
            r_ohm = parse_resistance_ohm(comp)
            other_nets = [n for n in ctx.comp_pins.get(cid, {}).values() if n and n.strip().upper() != unet]
            for onet in other_nets:
                if is_ground_net_name(onet):
                    est_dc_ma += (v_rail / max(r_ohm or 1000.0, 1.0)) * 1000.0
                elif is_positive_power_rail(onet) and (v_oth := _resolve_rail_voltage(onet)) is not None:
                    est_dc_ma += (abs(v_rail - v_oth) / max(r_ohm or 1000.0, 1.0)) * 1000.0
                else:
                    for ocid in ctx.cids_by_unet.get(onet.strip().upper(), set()):
                        if ocid == cid or ocid not in doc.components or is_component_dnp(doc.components[ocid]):
                            continue
                        orole = ctx.roles.get(ocid, "other")
                        if orole in ("resistor", "capacitor", "connector", "testpoint_or_jumper"):
                            continue
                        ob = _comp_metadata_blob(doc.components[ocid])
                        if orole == "ic" and _OPAMP_DRIVER_RE.search(ob):
                            opins = dict(doc.component_pin_nets.get(ocid) or {})
                            opins.update(ctx.comp_pins.get(ocid) or {})
                            on_pnums = [pn for pn, pnet in opins.items() if pnet and pnet.strip().upper() == onet.strip().upper()]
                            ok_h, hlabels = _is_opamp_highz_input_pin_set(doc, ocid, on_pnums, opins, ctx.comp_pads.get(ocid, []))
                            if ok_h:
                                analog_targets.extend(f"{doc.components[ocid].designator or ocid}.{lb} via {comp.designator or cid}" for lb in hlabels)
                        else:
                            return False, [], []
            continue
        return False, [], []

    if not connector_cids or not analog_targets or est_dc_ma >= 5.0:
        return False, [], []

    conn_des = sorted({doc.components[c].designator or c for c in connector_cids})
    details = [
        {
            "designator": des,
            "device": _extract_device_name(doc.components[c]) or des,
            "driver_class": "virtual_ground_ref_input",
            "output_pins": [],
            "input_connectors": conn_des,
            "analog_input_targets": sorted(set(analog_targets))[:8],
            "estimated_dc_load_ma": round(est_dc_ma, 3),
        }
        for c, des in [(c, doc.components[c].designator or c) for c in connector_cids]
    ]
    return True, conn_des, details


def _detect_rail_driver_source(
    ctx: _BoardPdnContext,
    net_name: str,
    rail_cids: list[str],
    reg_kind: str,
) -> tuple[str, list[str], list[dict[str, Any]]]:
    """Detect whether a rail is driven by an op-amp output or precision voltage reference via pin metadata & tags."""
    doc, unet = ctx.doc, net_name.strip().upper()
    opamp_hits: list[dict[str, Any]] = []
    vref_hits: list[dict[str, Any]] = []

    reg_cids_on_rail = ctx.reg_source_cids_by_unet.get(unet, set())
    for cid in rail_cids:
        comp = doc.components[cid]
        blob = _comp_metadata_blob(comp)
        # Never misclassify real LDO/Buck/PMIC regulators whose descriptions mention an internal bandgap reference
        primary_identity = " ".join(
            [
                _extract_device_name(comp),
                str(comp.attrs.get("Manufacturer Part") or ""),
                str(comp.attrs.get("Value") or ""),
                str(comp.attrs.get("LCSC Part Name") or ""),
                " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or []) if t),
            ]
        ).upper()
        if (
            ctx.roles.get(cid) in ("ldo", "dcdc")
            or cid in reg_cids_on_rail
            or _POWER_REGULATOR_IDENTITY_RE.search(primary_identity)
            or _POWER_REGULATOR_IDENTITY_RE.search(blob)
        ):
            continue
        is_opamp = bool(_OPAMP_DRIVER_RE.search(primary_identity) or _OPAMP_DRIVER_RE.search(blob))
        is_vref = bool(_VREF_DRIVER_PART_RE.search(blob) or _VREF_DRIVER_TAG_RE.search(primary_identity))
        if not is_opamp and not is_vref:
            continue

        pmeta = doc.component_pin_meta.get(cid) or {}
        ppins = dict(doc.component_pin_nets.get(cid) or {})
        ppins.update(ctx.comp_pins.get(cid) or {})
        rail_pnums = [
            pnum for pnum, pnet in ppins.items()
            if pnet and pnet.strip().upper() == unet
        ]
        for pnum, meta in pmeta.items():
            mnet = str(meta.get("net") or "").strip().upper()
            if mnet == unet and pnum not in rail_pnums:
                rail_pnums.append(pnum)
        if not rail_pnums:
            continue

        dev_label = _extract_device_name(comp) or str(comp.attrs.get("Manufacturer Part") or comp.attrs.get("Value") or "")
        des = comp.designator or cid

        if is_opamp:
            out_pins: list[str] = []
            has_inm_fb = False
            for pnum in sorted(rail_pnums):
                meta = pmeta.get(pnum) or {}
                pname = str(meta.get("name") or "").strip().upper()
                ptype = str(meta.get("type") or "").strip().upper()
                if pname and _OPAMP_INM_PIN_RE.match(pname):
                    has_inm_fb = True
                if (pname and _OPAMP_OUT_PIN_RE.match(pname)) or (
                    ptype in ("OUT", "OUTPUT") and pname not in _POWER_SUPPLY_PIN_NAMES
                ):
                    out_pins.append(f"{pnum}({pname or ptype})")
            if out_pins:
                opamp_hits.append({
                    "designator": des,
                    "device": dev_label,
                    "driver_class": "opamp_output",
                    "output_pins": out_pins,
                    "unity_gain_buffer": has_inm_fb,
                })
                continue

        if is_vref:
            ref_pins: list[str] = []
            for pnum in sorted(rail_pnums):
                meta = pmeta.get(pnum) or {}
                pname = str(meta.get("name") or "").strip().upper()
                ptype = str(meta.get("type") or "").strip().upper()
                if (pname and _VREF_OUT_PIN_RE.match(pname)) or (
                    ptype in ("OUT", "OUTPUT") and pname not in _POWER_SUPPLY_PIN_NAMES
                ):
                    ref_pins.append(f"{pnum}({pname or ptype})")
            # Shunt reference fallback when symbol pin names are absent (2-net device touching rail + GND)
            if not ref_pins and not pmeta and _SHUNT_VREF_RE.search(blob) and not reg_kind:
                other_nets = {n.strip().upper() for n in ppins.values() if n and n.strip().upper() != unet}
                if other_nets and all(is_ground_net_name(n) for n in other_nets):
                    ref_pins = [f"{p}(SHUNT_REF)" for p in sorted(rail_pnums)]
            if ref_pins:
                vref_hits.append({
                    "designator": des,
                    "device": dev_label,
                    "driver_class": "voltage_reference",
                    "output_pins": ref_pins,
                    "unity_gain_buffer": False,
                })

    if opamp_hits:
        return "opamp_output", [h["designator"] for h in opamp_hits], opamp_hits
    if vref_hits:
        return "voltage_reference", [h["designator"] for h in vref_hits], vref_hits
    if reg_kind in ("pmic", "dcdc", "ldo"):
        return reg_kind, [], []
    is_vgnd, vgnd_des, vgnd_details = _detect_virtual_ground_ref_input(ctx, net_name, rail_cids, reg_kind)
    if is_vgnd:
        return "virtual_ground_ref_input", vgnd_des, vgnd_details
    return "external_or_unclassified", [], []


def _fast_outline_union(paths: list[list[Any]]) -> BaseGeometry:
    polys = [g.simplify(2.0, preserve_topology=False) for p in paths if (g := parse_complex_polygon(p)) is not None and not g.is_empty]
    return Polygon() if not polys else (polys[0] if len(polys) == 1 else unary_union(polys))


class _BoardPdnContext(NamedTuple):
    doc: PcbDocument
    stackup_res: StackupResolution
    copper_layers: list[int]
    h_board_mm: float
    h_plane_mm: float
    h_cavity_mm: float
    has_adjacent_gnd_plane: bool
    comp_pins: dict[str, dict[str, str]]
    comp_pads: dict[str, list[PadPrimitive]]
    roles: dict[str, str]
    net_disp: dict[str, str]
    cids_by_unet: dict[str, set[str]]
    vias_by_unet: dict[str, list[ViaPrimitive]]
    gnd_vias: list[ViaPrimitive]
    reg_source_cids_by_unet: dict[str, set[str]]
    reg_kind_by_unet: dict[str, str]
    gnd_outline_by_layer: dict[int, BaseGeometry]
    pwr_paths_by_layer_unet: dict[tuple[int, str], list[list[Any]]]
    board_speed_profile: str


def _build_board_pdn_context(doc: PcbDocument) -> _BoardPdnContext:
    stackup_res = resolve_stackup_with_source(doc)
    st = stackup_res.stackup
    copper_layers = doc.copper_layer_ids() or [1, 2]
    n_cu = max(len(copper_layers), st.layer_count)
    h_board = board_thickness_mm(doc)
    h_plane_mm = float(st.prepreg_h_mm) if n_cu >= 4 else max(float(st.prepreg_h_mm), h_board)

    p2c, comp_pins, net_to_comps, comp_pads = _build_comp_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    pmic_devs, _, _ = _discover_regulators_and_tree(doc, comp_pins, net_to_comps, roles, p2c, comp_pads)

    reg_source_cids_by_unet: dict[str, set[str]] = defaultdict(set)
    reg_kind_by_unet: dict[str, str] = {}
    for dev in pmic_devs:
        for out_r in dev.output_rails:
            ru = out_r.strip().upper()
            reg_source_cids_by_unet[ru].add(dev.comp_id)
            if reg_kind_by_unet.get(ru) != "pmic":
                reg_kind_by_unet[ru] = dev.regulator_kind

    gnd_paths: dict[int, list[list[Any]]] = defaultdict(list)
    pwr_paths: dict[tuple[int, str], list[list[Any]]] = defaultdict(list)
    for pr in doc.pours.values():
        if pr.net_name and pr.path:
            if is_ground_net_name(pr.net_name):
                gnd_paths[pr.layer_id].append(pr.path)
            elif is_positive_power_rail(pr.net_name):
                pwr_paths[(pr.layer_id, pr.net_name.strip().upper())].append(pr.path)
    for fl in doc.fills.values():
        if fl.net_name and fl.path and fl.fill_style in (0, 1, 2):
            if is_ground_net_name(fl.net_name):
                gnd_paths[fl.layer_id].append(fl.path)
            elif is_positive_power_rail(fl.net_name):
                pwr_paths[(fl.layer_id, fl.net_name.strip().upper())].append(fl.path)

    gnd_outline = {
        lid: gu for lid in (copper_layers if len(copper_layers) >= 4 else ())
        if lid in gnd_paths and not (gu := _fast_outline_union(gnd_paths[lid])).is_empty
    }
    has_adj_gnd = (len(copper_layers) >= 4 and bool(gnd_outline)) or (len(copper_layers) >= 4 and not doc.pours and not doc.fills)
    h_cavity_mm = float(st.stripline_b_mm) if (n_cu >= 6 and st.stripline_b_mm) else (
        max(min(h_board - 2.0 * h_plane_mm, 1.25), max(h_plane_mm * 3.5, 0.45)) if n_cu >= 4 else h_board
    )

    net_disp: dict[str, str] = {}
    cids_by_unet: dict[str, set[str]] = defaultdict(set)
    for net, cids in net_to_comps.items():
        if net:
            uk = net.strip().upper()
            net_disp.setdefault(uk, net.strip())
            cids_by_unet[uk].update(cids)

    vias_by_unet: dict[str, list[ViaPrimitive]] = defaultdict(list)
    gnd_vias: list[ViaPrimitive] = []
    for v in doc.vias.values():
        if v.net_name:
            uk = v.net_name.strip().upper()
            net_disp.setdefault(uk, v.net_name.strip())
            vias_by_unet[uk].append(v)
            if is_ground_net_name(v.net_name):
                gnd_vias.append(v)

    board_speed_profile = _classify_board_speed_profile(doc, comp_pins, roles, net_disp)

    return _BoardPdnContext(
        doc=doc, stackup_res=stackup_res, copper_layers=copper_layers, h_board_mm=h_board,
        h_plane_mm=h_plane_mm, h_cavity_mm=h_cavity_mm, has_adjacent_gnd_plane=has_adj_gnd,
        comp_pins=comp_pins, comp_pads=comp_pads, roles=roles, net_disp=net_disp,
        cids_by_unet=cids_by_unet, vias_by_unet=vias_by_unet, gnd_vias=gnd_vias,
        reg_source_cids_by_unet=reg_source_cids_by_unet, reg_kind_by_unet=reg_kind_by_unet,
        gnd_outline_by_layer=gnd_outline, pwr_paths_by_layer_unet=pwr_paths,
        board_speed_profile=board_speed_profile,
    )


def _discover_candidate_power_rails(ctx: _BoardPdnContext, power_net: str) -> list[str]:
    doc = ctx.doc
    if power_net.strip():
        target = power_net.strip()
        tu = target.upper()
        if tu in ctx.net_disp:
            return [ctx.net_disp[tu]]
        tu_s = tu.lstrip("+")
        alt = tu_s.replace("3.3V", "3V3") if "3.3V" in tu_s else tu_s.replace("3V3", "3.3V")
        for cand_u in (tu_s, alt):
            for uk, disp in ctx.net_disp.items():
                if uk.lstrip("+") == cand_u:
                    return [disp]
        return [target]

    scored_ic, scored_fb = [], []
    for unet, disp_name in ctx.net_disp.items():
        if disp_name.endswith("-") or not is_positive_power_rail(disp_name):
            continue
        cids = [c for c in ctx.cids_by_unet.get(unet, set()) if c in doc.components and not is_component_dnp(doc.components[c])]
        if not cids:
            continue
        ic_cnt, cap_cnt, has_high_r, has_drv = 0, 0, False, (unet in ctx.reg_source_cids_by_unet)
        for cid in cids:
            rc = ctx.roles.get(cid, "other")
            if rc == "ic" or (rc in ("ldo", "dcdc") and cid not in ctx.reg_source_cids_by_unet.get(unet, set())):
                ic_cnt += 1
            elif rc == "capacitor" and any(is_ground_net_name(n) for n in ctx.comp_pins.get(cid, {}).values() if n):
                cap_cnt += 1
            elif rc in ("inductor", "ferrite_bead", "ldo", "dcdc"):
                has_drv = True
            elif rc == "resistor" and (rv := parse_resistance_ohm(doc.components[cid])) is not None and rv >= 100.0:
                has_high_r = True
        if has_high_r and not has_drv and cap_cnt == 0 and ic_cnt <= 1:
            continue
        sc = _rail_base_priority(disp_name) * 100 + min(ic_cnt, 30) * 3 + min(cap_cnt, 30)
        if ic_cnt > 0:
            scored_ic.append((sc, disp_name))
        elif cap_cnt > 0 or has_drv:
            scored_fb.append((sc, disp_name))
    return [name for _, name in sorted(scored_ic or scored_fb, key=lambda item: (-item[0], item[1]))[:24]]


# ---------------------------------------------------------------------------
# Per-Rail Geometry, Parasitic Extraction & Inter-Plane Capacitance
# ---------------------------------------------------------------------------
def _nearest_dist_mil(x: float, y: float, pts: list[tuple[float, float]]) -> float | None:
    return min(math.hypot(x - px, y - py) for px, py in pts) if pts else None


def _compute_plane_overlap_capacitance_f(ctx: _BoardPdnContext, net_name: str) -> float:
    if len(ctx.copper_layers) < 4 or not ctx.gnd_outline_by_layer:
        return 0.0
    doc, unet, er, cu = ctx.doc, net_name.strip().upper(), float(ctx.stackup_res.stackup.er), ctx.copper_layers
    c_total_f = 0.0
    for idx in range(len(cu) - 1):
        la, lb = cu[idx], cu[idx + 1]
        if (la, unet) in ctx.pwr_paths_by_layer_unet and lb in ctx.gnd_outline_by_layer:
            pwr_lid, gnd_lid = la, lb
        elif (lb, unet) in ctx.pwr_paths_by_layer_unet and la in ctx.gnd_outline_by_layer:
            pwr_lid, gnd_lid = lb, la
        else:
            continue
        pwr_poly = _fast_outline_union(ctx.pwr_paths_by_layer_unet[(pwr_lid, unet)])
        if pwr_poly.is_empty:
            continue
        gnd_poly = ctx.gnd_outline_by_layer[gnd_lid]
        pb, gb = pwr_poly.bounds, gnd_poly.bounds
        if pb[2] <= gb[0] or gb[2] <= pb[0] or pb[3] <= gb[1] or gb[3] <= pb[1]:
            continue
        overlap_mil2 = float(pwr_poly.intersection(gnd_poly).area) * PLANE_PERFORATION_FILL_FACTOR
        if overlap_mil2 <= 10.0:
            continue
        h_pair_mm = ctx.h_plane_mm if idx in (0, len(cu) - 2) else ctx.h_cavity_mm
        if la in doc.layer_phys and lb in doc.layer_phys:
            zlo, zhi = sorted((doc.layer_phys[la].z_index, doc.layer_phys[lb].z_index))
            sub_mils = [
                lp.thickness_mil for lp in doc.layer_phys.values()
                if zlo < lp.z_index < zhi and lp.thickness_mil > 0.5
                and (doc.layers.get(lp.layer_id) is None or doc.layers[lp.layer_id].layer_type.upper() == "SUBSTRATE")
            ]
            if sub_mils:
                h_pair_mm = sum(sub_mils) * MIL_TO_MM
        c_total_f += EPS0_F_PER_M * er * ((overlap_mil2 * MIL_TO_M * MIL_TO_M) / max(h_pair_mm * 1e-3, 25e-6))
    return float(c_total_f)


def _extract_rail_model(
    ctx: _BoardPdnContext, net_name: str, *, vdd_override_v: float | None,
    transient_current_a: float | None, ripple_tolerance_pct: float,
    f_max_hz: float, apply_dc_bias_derating: bool,
) -> dict[str, Any]:
    doc, unet = ctx.doc, net_name.strip().upper()
    rail_cids = sorted(c for c in ctx.cids_by_unet.get(unet, set()) if c in doc.components and not is_component_dnp(doc.components[c]))
    src_reg_cids = ctx.reg_source_cids_by_unet.get(unet, set())

    if vdd_override_v is not None and float(vdd_override_v) > 0.0:
        vdd_v, vdd_source = float(vdd_override_v), "user_override"
    else:
        inv = _resolve_rail_voltage(net_name)
        vdd_v, vdd_source = (float(inv), "inferred_from_rail_name") if (inv is not None and inv > 0.0) else (3.3, "default_3v3")

    load_ic_cids, downstream_reg_cids, source_cids = [], [], list(sorted(src_reg_cids))
    has_high_speed_soc, has_mcu = False, False
    for cid in rail_cids:
        rc = ctx.roles.get(cid, "other")
        blob = _comp_metadata_blob(doc.components[cid])
        has_high_speed_soc = has_high_speed_soc or any(kw in blob for kw in _HIGH_CURRENT_SOC_KEYWORDS)
        has_mcu = has_mcu or any(kw in blob for kw in _MCU_KEYWORDS)
        if cid in src_reg_cids:
            continue
        if rc == "ic":
            load_ic_cids.append(cid)
        elif rc in ("ldo", "dcdc") or any(kw in blob for kw in LDO_OR_PMIC_KEYWORDS):
            (source_cids if not source_cids else downstream_reg_cids).append(cid)
        elif rc in ("inductor", "connector") and not source_cids:
            source_cids.append(cid)

    target_load_cids = load_ic_cids or downstream_reg_cids
    ic_pin_pts: list[tuple[float, float, int]] = []
    ic_gnd_pts: dict[int, list[tuple[float, float]]] = defaultdict(list)
    max_load_pins, total_load_pwr_pins = 0, 0
    for lcid in target_load_cids:
        max_load_pins = max(max_load_pins, len(ctx.comp_pins.get(lcid, {})))
        total_load_pwr_pins += sum(1 for nv in ctx.comp_pins.get(lcid, {}).values() if nv and nv.strip().upper() == unet)
        lpads = [p for p in ctx.comp_pads.get(lcid, []) if p.net_name.strip().upper() == unet]
        if lpads:
            ic_pin_pts.extend((p.center_x, p.center_y, p.layer_id) for p in lpads)
        else:
            lc = doc.components[lcid]
            ic_pin_pts.append((lc.x, lc.y, lc.layer_id))
        for p in ctx.comp_pads.get(lcid, []):
            if is_ground_net_name(p.net_name):
                ic_gnd_pts[p.layer_id].append((p.center_x, p.center_y))

    reg_kind = ctx.reg_kind_by_unet.get(unet, "")
    if not reg_kind and source_cids:
        sblob = _comp_metadata_blob(doc.components[source_cids[0]])
        if ctx.roles.get(source_cids[0]) in ("dcdc", "inductor") or any(k in sblob for k in DCDC_IC_KEYWORDS):
            reg_kind = "dcdc"
        elif ctx.roles.get(source_cids[0]) == "ldo" or any(k in sblob for k in LDO_OR_PMIC_KEYWORDS):
            reg_kind = "ldo"
        else:
            reg_kind = "external"

    driver_class, driver_designators, driver_details = _detect_rail_driver_source(ctx, net_name, rail_cids, reg_kind)
    pdn_digital_cap_exempt = driver_class in ("opamp_output", "voltage_reference", "virtual_ground_ref_input")
    if driver_designators:
        for d_des in driver_designators:
            for cid in rail_cids:
                if (doc.components[cid].designator or cid) == d_des and cid not in source_cids:
                    source_cids.append(cid)

    if max_load_pins >= 90 or _is_bga_core_rail(unet):
        c_die_f, r_die_ohm, l_die_h = 5.5e-9, 0.065, 0.38e-9
    elif pdn_digital_cap_exempt or ctx.board_speed_profile == "analog_or_low_speed":
        c_die_f, r_die_ohm, l_die_h = 0.0, 0.25, 1.0e-9
    elif load_ic_cids:
        c_die_f, r_die_ohm, l_die_h = min(1.3e-9 + 0.35e-9 * max(total_load_pwr_pins, 1), 3.2e-9), 0.17, 0.80e-9
    else:
        c_die_f, r_die_ohm, l_die_h = 0.0, 0.20, 1.0e-9

    if transient_current_a is not None and float(transient_current_a) > 0.0:
        delta_i_a = float(transient_current_a)
        peak_i_a, transient_source = delta_i_a * 2.0, "user_override"
    else:
        prof_peak_a, _ = estimate_rail_peak_current_a(net_name)
        if pdn_digital_cap_exempt:
            peak_i_a = min(prof_peak_a, 0.005 if driver_class == "virtual_ground_ref_input" else 0.05)
            delta_i_a, transient_source = 0.5 * peak_i_a, f"analog_{driver_class}_conservative_default"
        elif ctx.board_speed_profile == "analog_or_low_speed":
            peak_i_a = min(prof_peak_a, 0.20)
            delta_i_a, transient_source = 0.5 * peak_i_a, "analog_board_conservative_default"
        elif _is_bga_core_rail(unet) or "DDR" in unet:
            peak_i_a = prof_peak_a
            delta_i_a, transient_source = 0.5 * peak_i_a, "0.5x_estimated_rail_peak"
        elif has_high_speed_soc:
            peak_i_a = max(prof_peak_a, 1.0)
            delta_i_a, transient_source = 0.5 * peak_i_a, "0.5x_estimated_rail_peak"
        elif has_mcu or load_ic_cids:
            peak_i_a = max(min(prof_peak_a, 0.8) if (not has_high_speed_soc and prof_peak_a <= 1.05) else prof_peak_a, 0.5)
            delta_i_a, transient_source = 0.5 * peak_i_a, "0.5x_estimated_rail_peak"
        else:
            peak_i_a = max(prof_peak_a, 0.5)
            delta_i_a, transient_source = 0.5 * peak_i_a, "0.5x_estimated_rail_peak"

    z_target_ohm = (vdd_v * (max(float(ripple_tolerance_pct), 0.2) / 100.0)) / max(delta_i_a, 1e-4)
    f_pdn_max_hz = _infer_pdn_max_freq_hz(
        net_name,
        vdd_v,
        has_high_speed_soc,
        f_max_hz,
        board_speed_profile=ctx.board_speed_profile,
        driver_class=driver_class,
    )

    vrm_dist_mm = 12.0
    if source_cids and ic_pin_pts:
        sx = sum(doc.components[c].x for c in source_cids) / len(source_cids)
        sy = sum(doc.components[c].y for c in source_cids) / len(source_cids)
        vrm_dist_mm = min(math.hypot(sx - px, sy - py) for px, py, _ in ic_pin_pts) * MIL_TO_MM

    r_base, l_base = (0.008, 18.0) if reg_kind in ("pmic", "dcdc") else ((0.016, 26.0) if reg_kind == "ldo" else (0.020, 38.0))
    r_vrm_ohm = float(min(max(r_base + (0.00025 if ctx.has_adjacent_gnd_plane else 0.00045) * vrm_dist_mm, 0.005), 0.028))
    l_vrm_nh = float(min(max(l_base + (0.45 if ctx.has_adjacent_gnd_plane else 0.85) * vrm_dist_mm, 15.0), 60.0))

    pwr_vias = ctx.vias_by_unet.get(unet, [])
    pwr_via_pts = [(v.center_x, v.center_y) for v in pwr_vias]
    gnd_via_pts = [(v.center_x, v.center_y) for v in ctx.gnd_vias]
    avg_drill_mm = ((sum(max(v.hole_diameter, 6.0) for v in pwr_vias) / len(pwr_vias)) * MIL_TO_MM) if pwr_vias else 0.30
    if len(ctx.copper_layers) >= 4 and ctx.has_adjacent_gnd_plane:
        # 4L+ stackup: GND via reaches L2 (h_plane_mm), PWR via reaches L3 (h_plane_mm + h_cavity_mm); ~28% mutual cancellation on adjacent via pair
        h_pwr_via_mm = ctx.h_plane_mm + ctx.h_cavity_mm
        base_via_nh = 0.72 * (via_loop_inductance_nh(ctx.h_plane_mm, avg_drill_mm) + via_loop_inductance_nh(h_pwr_via_mm, avg_drill_mm))
    else:
        base_via_nh = via_loop_inductance_nh(ctx.h_plane_mm, avg_drill_mm)

    cap_branches: list[CapacitorBranchModel] = []
    for cid in rail_cids:
        if ctx.roles.get(cid) != "capacitor":
            continue
        comp = doc.components[cid]
        pin_nets = [n for n in ctx.comp_pins.get(cid, {}).values() if n]
        if not (any(n.strip().upper() == unet for n in pin_nets) and any(is_ground_net_name(n) for n in pin_nets)):
            continue
        parsed_c = parse_capacitance_farad(comp)
        val_inferred = parsed_c is None or parsed_c <= 0.0
        c_nom = 100.0e-9 if val_inferred else float(parsed_c)  # type: ignore[arg-type]

        cpads = ctx.comp_pads.get(cid, [])
        tech, pkg, dielectric = _infer_cap_tech_pkg_dielectric(comp, c_nom, cpads)
        v_rated = parse_capacitor_voltage_rating(comp) or _default_voltage_rating(c_nom, pkg, vdd_v)
        retention, bias_src = (
            compute_dc_bias_retention(c_nom_f=c_nom, rated_v=v_rated, applied_v=vdd_v, package=pkg, dielectric=dielectric, tech=tech, comp=comp)
            if apply_dc_bias_derating else (1.0, "disabled")
        )
        c_eff_f = max(c_nom * retention, 1e-13)
        esr_ohm = estimate_capacitor_esr_ohm(c_nom, package=pkg, tech=tech, dielectric=dielectric)
        l_body_nh = PACKAGE_BODY_ESL_NH.get(pkg, 0.62)

        if cpads:
            cx_mil, cy_mil = sum(p.center_x for p in cpads) / len(cpads), sum(p.center_y for p in cpads) / len(cpads)
            p_pads = [p for p in cpads if p.net_name.strip().upper() == unet]
            g_pads = [p for p in cpads if is_ground_net_name(p.net_name)]
            p_pt = (p_pads[0].center_x, p_pads[0].center_y) if p_pads else (cx_mil, cy_mil)
            g_pt = (g_pads[0].center_x, g_pads[0].center_y) if g_pads else (cx_mil, cy_mil)
        else:
            cx_mil, cy_mil = comp.x, comp.y
            p_pt = g_pt = (cx_mil, cy_mil)

        same_layer_ic = [(px, py) for px, py, plid in ic_pin_pts if plid == comp.layer_id]
        dist_ic_mm = max(min(math.hypot(cx_mil - px, cy_mil - py) for px, py, _ in ic_pin_pts) * MIL_TO_MM, 0.20) if ic_pin_pts else 4.0

        dp_cands = [d for d in (_nearest_dist_mil(p_pt[0], p_pt[1], pwr_via_pts), _nearest_dist_mil(p_pt[0], p_pt[1], same_layer_ic)) if d is not None]
        dg_cands = [d for d in (_nearest_dist_mil(g_pt[0], g_pt[1], gnd_via_pts), _nearest_dist_mil(g_pt[0], g_pt[1], ic_gnd_pts.get(comp.layer_id, []))) if d is not None]
        stub_len_mm = max((min(min(dp_cands) * MIL_TO_MM, 5.0) if dp_cands else 0.45) + (min(min(dg_cands) * MIL_TO_MM, 5.0) if dg_cands else 0.45), 0.25)
        l_trace_nh = TRACE_STUB_IND_NH_PER_MM * stub_len_mm

        d_p_mil = _nearest_dist_mil(p_pt[0], p_pt[1], pwr_via_pts)
        d_g_mil = _nearest_dist_mil(g_pt[0], g_pt[1], gnd_via_pts)
        dp_via_mm = (d_p_mil if d_p_mil is not None else 9999.0) * MIL_TO_MM
        dg_via_mm = (d_g_mil if d_g_mil is not None else 9999.0) * MIL_TO_MM
        if not ctx.has_adjacent_gnd_plane and same_layer_ic and dist_ic_mm <= 3.0 and min(dp_via_mm, dg_via_mm) > 3.5:
            l_via_nh = 0.0
        elif ctx.has_adjacent_gnd_plane:
            near_gv = sum(1 for vx, vy in gnd_via_pts if math.hypot(g_pt[0] - vx, g_pt[1] - vy) * MIL_TO_MM <= 1.2)
            l_via_nh = base_via_nh * (0.65 if near_gv >= 2 else 1.0)
        else:
            l_via_nh = base_via_nh if min(dp_via_mm, dg_via_mm) <= 6.0 else 0.25

        l_spread_nh = spreading_inductance_nh(dist_ic_mm, has_adjacent_gnd_plane=ctx.has_adjacent_gnd_plane, h_cavity_mm=ctx.h_cavity_mm)
        l_loop_nh = l_body_nh + l_trace_nh + l_via_nh + l_spread_nh
        srf_hz = 1.0 / (2.0 * math.pi * math.sqrt(max(l_loop_nh * 1e-9 * c_eff_f, 1e-30)))

        cap_branches.append(CapacitorBranchModel(
            comp_id=cid, designator=comp.designator or cid, value_label=format_capacitance(c_nom),
            c_nom_f=c_nom, c_eff_f=c_eff_f, dc_bias_retention=round(retention, 4), dc_bias_source=bias_src,
            rated_v=round(v_rated, 2), package=pkg, dielectric=dielectric, tech=tech, esr_ohm=round(esr_ohm, 5),
            l_body_nh=round(l_body_nh, 4), l_trace_nh=round(l_trace_nh, 4), l_via_nh=round(l_via_nh, 4),
            l_spread_nh=round(l_spread_nh, 4), l_loop_nh=round(l_loop_nh, 4), srf_hz=round(srf_hz, 1),
            srf_mhz=round(srf_hz * 1e-6, 3), dist_to_ic_mm=round(dist_ic_mm, 2), stub_len_mm=round(stub_len_mm, 2),
            layer_id=int(comp.layer_id), xy_mil=(round(cx_mil, 1), round(cy_mil, 1)), value_inferred=val_inferred,
        ))

    cap_branches.sort(key=lambda b: (-b.c_nom_f, b.dist_to_ic_mm, b.designator))
    return {
        "power_net": net_name, "vdd_v": round(vdd_v, 3), "vdd_source": vdd_source,
        "estimated_peak_current_a": round(peak_i_a, 3), "transient_current_a": round(delta_i_a, 3),
        "transient_source": transient_source, "z_target_ohm": z_target_ohm, "f_pdn_max_hz": f_pdn_max_hz,
        "load_designators": sorted({doc.components[c].designator or c for c in target_load_cids}),
        "source_designators": sorted({doc.components[c].designator or c for c in source_cids}),
        "driver_class": driver_class,
        "driver_designators": driver_designators,
        "driver_details": driver_details,
        "pdn_digital_cap_exempt": pdn_digital_cap_exempt,
        "board_speed_profile": ctx.board_speed_profile,
        "vrm_model": {
            "regulator_kind": reg_kind or "external", "r_vrm_mohm": round(r_vrm_ohm * 1e3, 2),
            "l_vrm_nh": round(l_vrm_nh, 2), "vrm_to_ic_dist_mm": round(vrm_dist_mm, 2),
        },
        "r_vrm_ohm": r_vrm_ohm, "l_vrm_h": l_vrm_nh * 1e-9,
        "c_plane_f": _compute_plane_overlap_capacitance_f(ctx, net_name),
        "c_die_f": c_die_f, "r_die_ohm": r_die_ohm, "l_die_h": l_die_h,
        "loss_tangent": float(ctx.stackup_res.stackup.loss_tangent),
        "base_via_nh": base_via_nh, "capacitors": cap_branches,
    }


# ---------------------------------------------------------------------------
# Vectorized NumPy Solver, Anti-Resonance Peak Finder & Decoupling Optimizer
# ---------------------------------------------------------------------------
def _branch_admittance_matrix(
    freqs: np.ndarray, omega: np.ndarray, c_eff_arr: np.ndarray,
    l_loop_arr: np.ndarray, esr_arr: np.ndarray, srf_arr: np.ndarray, l_pcb_nh_arr: np.ndarray,
) -> np.ndarray:
    if len(c_eff_arr) == 0:
        return np.zeros((0, len(freqs)), dtype=np.complex128)
    ratio = np.maximum(freqs[None, :] / np.maximum(srf_arr[:, None], 1.0), 1.0)
    r_cap = esr_arr[:, None] * (1.0 + 0.18 * (np.sqrt(ratio) - 1.0))
    r_pcb = l_pcb_nh_arr[:, None] * (1.5e-3 + 2.8e-3 * np.sqrt(freqs[None, :] * 1e-6))
    x_tot = omega[None, :] * l_loop_arr[:, None] - 1.0 / (omega[None, :] * c_eff_arr[:, None])
    return 1.0 / ((r_cap + r_pcb) + 1j * x_tot)


def solve_pdn_frequency_response(
    freqs: np.ndarray, *, capacitors: list[CapacitorBranchModel], r_vrm_ohm: float, l_vrm_h: float,
    c_plane_f: float = 0.0, c_die_f: float = 0.0, r_die_ohm: float = 0.17,
    l_die_h: float = 0.80e-9, loss_tangent: float = 0.02,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Solve vectorized PDN impedance Z_PDN(f) across `freqs` in < 0.2 ms."""
    omega = 2.0 * np.pi * freqs
    y_total = (1.0 / ((r_vrm_ohm + 2.0e-3 * np.sqrt(freqs * 1e-6)) + 1j * (omega * l_vrm_h))).astype(np.complex128)
    if c_plane_f >= 5.0e-12:
        y_total = y_total + 1.0 / ((0.008 + loss_tangent / (omega * c_plane_f)) + 1j * (omega * 0.04e-9 - 1.0 / (omega * c_plane_f)))
    if c_die_f >= 10.0e-12:
        y_total = y_total + 1.0 / (r_die_ohm + 1j * (omega * l_die_h - 1.0 / (omega * c_die_f)))
    if capacitors:
        y_mat = _branch_admittance_matrix(
            freqs, omega,
            np.array([c.c_eff_f for c in capacitors], dtype=np.float64),
            np.array([c.l_loop_nh * 1e-9 for c in capacitors], dtype=np.float64),
            np.array([c.esr_ohm for c in capacitors], dtype=np.float64),
            np.array([c.srf_hz for c in capacitors], dtype=np.float64),
            np.array([max(c.l_loop_nh - c.l_body_nh, 0.05) for c in capacitors], dtype=np.float64),
        )
        y_total = y_total + np.sum(y_mat, axis=0)
    else:
        y_mat = np.zeros((0, len(freqs)), dtype=np.complex128)
    z_complex = 1.0 / y_total
    return z_complex, np.abs(z_complex), y_total, y_mat


def _format_culprit_group(caps: list[CapacitorBranchModel]) -> str:
    des = ",".join(c.designator for c in caps[:4]) + (f"+{len(caps) - 4}" if len(caps) > 4 else "")
    avg_srf = sum(c.srf_mhz for c in caps) / len(caps)
    return f"{f'{len(caps)}x ' if len(caps) > 1 else ''}{caps[0].value_label} {caps[0].package} ({des} @ {avg_srf:.2g}MHz)"


def detect_anti_resonance_peaks(
    freqs: np.ndarray, z_mag: np.ndarray, *, capacitors: list[CapacitorBranchModel],
    y_mat: np.ndarray, z_target_ohm: float, f_pdn_max_hz: float,
    c_plane_f: float = 0.0, c_die_f: float = 0.0, l_die_h: float = 0.80e-9,
    l_vrm_nh: float = 25.0, min_prominence_db: float = 2.5,
) -> list[AntiResonancePeak]:
    """Detect parallel anti-resonance peaks with topographic prominence >= `min_prominence_db`."""
    n = len(freqs)
    if n < 5 or (not capacitors and c_plane_f < 5e-12 and c_die_f < 10e-12):
        return []
    z_db = 20.0 * np.log10(np.maximum(z_mag, 1e-9))
    groups: dict[tuple[str, str], list[int]] = defaultdict(list)
    for idx, cap in enumerate(capacitors):
        groups[(cap.value_label, cap.package)].append(idx)

    srf_vals = [c.srf_hz for c in capacitors]
    if c_plane_f >= 5e-12:
        srf_vals.append(1.0 / (2.0 * math.pi * math.sqrt(0.04e-9 * c_plane_f)))
    if c_die_f >= 10e-12:
        srf_vals.append(1.0 / (2.0 * math.pi * math.sqrt(max(l_die_h * c_die_f, 1e-30))))
    min_srf, max_srf = (min(srf_vals), max(srf_vals)) if srf_vals else (0.0, 0.0)

    peaks: list[AntiResonancePeak] = []
    for k in range(1, n - 1):
        if not (z_db[k] >= z_db[k - 1] and z_db[k] > z_db[k + 1]):
            continue
        li, ri = k, k
        while li > 0 and z_db[li - 1] <= z_db[k]:
            li -= 1
        while ri < n - 1 and z_db[ri + 1] <= z_db[k]:
            ri += 1
        l_min, r_min = float(np.min(z_db[li : k + 1])), float(np.min(z_db[k : ri + 1]))
        if (z_db[k] - l_min) < 1.0 or (z_db[k] - r_min) < 1.0:
            continue
        prom_db = float(z_db[k] - max(l_min, r_min))
        if prom_db < min_prominence_db:
            continue

        f_pk = float(freqs[k])
        is_inter = len(srf_vals) >= 2 and (min_srf * 0.85 <= f_pk <= max(max_srf * 1.15, freqs[-1]))
        is_vrm = len(srf_vals) >= 1 and f_pk < min_srf * 0.95 and prom_db >= max(min_prominence_db, 3.5)
        if not (is_inter or is_vrm):
            continue

        low_c_lbl, low_c_adm, high_c_lbl, high_c_adm = "", -1.0, "", -1.0
        for g_idxs in groups.values():
            g_caps = [capacitors[i] for i in g_idxs]
            g_adm = float(np.abs(np.sum(y_mat[g_idxs, k])))
            if (sum(c.srf_hz for c in g_caps) / len(g_caps)) >= f_pk:
                if g_adm > low_c_adm:
                    low_c_adm, low_c_lbl = g_adm, _format_culprit_group(g_caps)
            elif g_adm > high_c_adm:
                high_c_adm, high_c_lbl = g_adm, _format_culprit_group(g_caps)

        hf_pf = (c_plane_f + c_die_f) * 1e12
        if hf_pf >= 20.0 and (2.0 * math.pi * f_pk * (c_plane_f + c_die_f)) > low_c_adm:
            tag = f"C_pkg/plane({hf_pf:.0f}pF)"
            low_c_lbl = f"{low_c_lbl} + {tag}" if low_c_lbl else tag
        high_c_lbl = high_c_lbl or f"VRM Inductance ({l_vrm_nh:.0f}nH)"
        low_c_lbl = low_c_lbl or f"C_pkg/plane({max(hf_pf, 50.0):.0f}pF)"

        z_pk = float(z_mag[k])
        peaks.append(AntiResonancePeak(
            f_peak_hz=round(f_pk, 1), f_peak_mhz=round(f_pk * 1e-6, 3), z_peak_ohm=round(z_pk, 4),
            z_target_ohm=round(z_target_ohm, 4), exceeds_target=bool(z_pk > z_target_ohm),
            in_target_band=bool(f_pk <= f_pdn_max_hz * 1.001), q_prominence_db=round(prom_db, 2),
            over_target_db=round(20.0 * math.log10(max(z_pk, 1e-9) / max(z_target_ohm, 1e-9)), 2),
            culprits=[low_c_lbl, high_c_lbl],
        ))
    peaks.sort(key=lambda p: (-int(p.exceeds_target), -int(p.in_target_band), -p.z_peak_ohm))
    return peaks


def synthesize_decoupling_optimization(
    freqs: np.ndarray, y_initial: np.ndarray, z_initial_mag: np.ndarray, *,
    peaks_before: list[AntiResonancePeak], vdd_v: float, z_target_ohm: float,
    f_min_hz: float, f_pdn_max_hz: float, has_adjacent_gnd_plane: bool,
    h_cavity_mm: float, base_via_nh: float, apply_dc_bias_derating: bool,
    is_bga_core: bool = False, max_parts: int = 8,
) -> dict[str, Any]:
    """Deterministically synthesize LCSC Basic decoupling additions in < 2 ms."""
    omega = 2.0 * np.pi * freqs
    band_mask = (freqs >= f_min_hz * 0.999) & (freqs <= f_pdn_max_hz * 1.001)
    if not np.any(band_mask):
        band_mask = np.ones_like(freqs, dtype=bool)
    eval_mask = band_mask.copy()
    for pk in peaks_before:
        if pk.exceeds_target:
            idx = int(np.argmin(np.abs(freqs - pk.f_peak_hz)))
            eval_mask[max(0, idx - 12) : min(len(freqs), idx + 13)] = True

    b_band, b_eval = float(np.max(z_initial_mag[band_mask])), float(np.max(z_initial_mag[eval_mask]))
    if b_band <= z_target_ohm and not any(p.exceeds_target for p in peaks_before):
        return {
            "optimized": False, "meets_target_before": True, "meets_target_after": True,
            "before_max_z_ohm": round(b_band, 4), "after_max_z_ohm": round(b_band, 4),
            "before_eval_peak_z_ohm": round(b_eval, 4), "after_eval_peak_z_ohm": round(b_eval, 4),
            "peak_reduction_db": 0.0, "recommended_additions": [], "z_optimized_mag": z_initial_mag,
        }

    l_mount = TRACE_STUB_IND_NH_PER_MM * 0.50 + ((base_via_nh * 0.75) if has_adjacent_gnd_plane else 0.0) + spreading_inductance_nh(1.1, has_adjacent_gnd_plane=has_adjacent_gnd_plane, h_cavity_mm=h_cavity_mm)
    prepared: list[dict[str, Any]] = []
    for sp in _LCSC_DECAP_CATALOG:
        if (sp.bga_only and not is_bga_core) or sp.rated_v < vdd_v * 1.15:
            continue
        ret = compute_dc_bias_retention(c_nom_f=sp.c_nom_f, rated_v=sp.rated_v, applied_v=vdd_v, package=sp.package, dielectric=sp.dielectric, tech=sp.tech)[0] if apply_dc_bias_derating else 1.0
        c_eff = sp.c_nom_f * ret
        esr = estimate_capacitor_esr_ohm(sp.c_nom_f, package=sp.package, tech=sp.tech, dielectric=sp.dielectric)
        l_body = PACKAGE_BODY_ESL_NH.get(sp.package, 0.42)
        l_loop = l_body + l_mount
        srf_hz = 1.0 / (2.0 * math.pi * math.sqrt(l_loop * 1e-9 * c_eff))
        y_vec = _branch_admittance_matrix(freqs, omega, np.array([c_eff]), np.array([l_loop * 1e-9]), np.array([esr]), np.array([srf_hz]), np.array([max(l_loop - l_body, 0.05)]))[0]
        prepared.append({"spec": sp, "c_eff_f": c_eff, "esr_ohm": esr, "l_loop_nh": l_loop, "srf_mhz": srf_hz * 1e-6, "y_vec": y_vec})

    y_cur, z_cur = y_initial.copy(), z_initial_mag.copy()
    chosen: dict[int, int] = defaultdict(int)
    for _ in range(max_parts):
        c_band, c_eval = float(np.max(z_cur[band_mask])), float(np.max(z_cur[eval_mask]))
        red_now = 20.0 * math.log10(max(b_eval, 1e-9) / max(c_eval, 1e-9))
        if c_band <= z_target_ohm and c_eval <= z_target_ohm and (not peaks_before or red_now >= 10.0 or c_eval <= z_target_ohm * 0.85):
            break
        best_i, best_obj, best_y, best_z = -1, 0.55 * (20.0 * math.log10(max(c_band, 1e-9))) + 0.45 * (20.0 * math.log10(max(c_eval, 1e-9))), None, None
        for idx, pc in enumerate(prepared):
            y_try = y_cur + pc["y_vec"]
            z_try = np.abs(1.0 / y_try)
            te, tb = float(np.max(z_try[eval_mask])), float(np.max(z_try[band_mask]))
            ab = z_try[band_mask] > z_target_ohm
            ex = float(np.mean(20.0 * np.log10(z_try[band_mask][ab] / z_target_ohm))) if np.any(ab) else 0.0
            obj = 0.55 * (20.0 * np.log10(max(tb, 1e-9))) + 0.45 * (20.0 * np.log10(max(te, 1e-9))) + 0.15 * ex - pc["spec"].bonus_db
            if obj < best_obj - 0.25:
                best_obj, best_i, best_y, best_z = obj, idx, y_try, z_try
        if best_i < 0 or best_y is None or best_z is None:
            break
        chosen[best_i] += 1
        y_cur, z_cur = best_y, best_z

    additions: list[DecouplingAddition] = []
    for idx in sorted(chosen.keys(), key=lambda i: -prepared[i]["spec"].c_nom_f):
        pc, sp = prepared[idx], prepared[idx]["spec"]
        srf_m = float(pc["srf_mhz"])
        additions.append(DecouplingAddition(
            lcsc_part=sp.lcsc_part, mpn=sp.mpn, value_label=sp.value_label, package=sp.package,
            dielectric=sp.dielectric, rated_v=sp.rated_v, quantity=chosen[idx], c_nom_f=sp.c_nom_f,
            c_eff_each_f=round(float(pc["c_eff_f"]), 12), esr_each_mohm=round(float(pc["esr_ohm"]) * 1e3, 2),
            l_loop_each_nh=round(float(pc["l_loop_nh"]), 3), srf_mhz=round(srf_m, 2),
            placement_rule="Place <= 60 mil (1.5 mm) from target IC VDD/GND pins with direct short via fanout",
            rationale=f"Bridges impedance valley near SRF ~ {srf_m:.1f} MHz (C_eff={format_capacitance(pc['c_eff_f'])} @ {vdd_v:.2g}V, L_loop={pc['l_loop_nh']:.2f} nH)",
        ))

    a_band, a_eval = float(np.max(z_cur[band_mask])), float(np.max(z_cur[eval_mask]))
    red_band_db = 20.0 * math.log10(max(b_band, 1e-9) / max(a_band, 1e-9))
    red_eval_db = 20.0 * math.log10(max(b_eval, 1e-9) / max(a_eval, 1e-9))
    red_db = red_band_db if b_band > z_target_ohm else red_eval_db
    return {
        "optimized": bool(additions), "meets_target_before": bool(b_band <= z_target_ohm),
        "meets_target_after": bool(a_band <= z_target_ohm), "before_max_z_ohm": round(b_band, 4),
        "after_max_z_ohm": round(a_band, 4), "before_eval_peak_z_ohm": round(b_eval, 4),
        "after_eval_peak_z_ohm": round(a_eval, 4), "peak_reduction_db": round(max(red_db, 0.0), 2),
        "recommended_additions": [a.to_dict() for a in additions], "z_optimized_mag": z_cur,
    }


# ---------------------------------------------------------------------------
# Publication-Quality Log-Log HTML+SVG & 1600x960 Pillow PNG Renderers
# ---------------------------------------------------------------------------
def _fmt_freq(f_hz: float) -> str:
    if f_hz >= 1e6:
        v = f_hz / 1e6
        return f"{v:.0f} MHz" if abs(v - round(v)) < 0.05 else f"{v:.1f} MHz"
    if f_hz >= 1e3:
        v = f_hz / 1e3
        return f"{v:.0f} kHz" if abs(v - round(v)) < 0.05 else f"{v:.1f} kHz"
    return f"{f_hz:.0f} Hz"


def _fmt_z(z_ohm: float) -> str:
    if z_ohm < 1.0:
        mv = z_ohm * 1e3
        return f"{mv:.0f} mΩ" if mv >= 9.95 else f"{mv:.1f} mΩ"
    return f"{z_ohm:.2f} Ω" if z_ohm < 10.0 else f"{z_ohm:.0f} Ω"


def _prepare_chart_data(report: dict[str, Any], primary: dict[str, Any]) -> dict[str, Any]:
    curve = primary.get("frequency_curve") or {}
    freqs_raw = np.array(curve.get("freqs_hz") or [], dtype=np.float64)
    z_cur_raw = np.array(curve.get("z_pdn_ohm") or [], dtype=np.float64)
    z_opt_raw = np.array(curve.get("z_pdn_opt_ohm") or [], dtype=np.float64)
    f_min_cfg = float(report.get("f_min_hz", 10e3))
    f_max_cfg = float(report.get("f_max_hz", 500e6))
    f_min = f_min_cfg if (math.isfinite(f_min_cfg) and f_min_cfg > 0.0) else 10e3
    f_max = f_max_cfg if (math.isfinite(f_max_cfg) and f_max_cfg > f_min) else max(f_min * 10.0, 500e6)

    n_common = min(len(freqs_raw), len(z_cur_raw))
    if n_common >= 2:
        freqs_raw = freqs_raw[:n_common]
        z_cur_raw = z_cur_raw[:n_common]
        z_opt_raw = z_opt_raw[:n_common] if len(z_opt_raw) >= n_common else z_cur_raw.copy()
        valid = np.isfinite(freqs_raw) & (freqs_raw > 0.0) & np.isfinite(z_cur_raw) & (z_cur_raw > 0.0)
        freqs = freqs_raw[valid]
        z_cur = z_cur_raw[valid]
        z_opt = np.where(np.isfinite(z_opt_raw[valid]) & (z_opt_raw[valid] > 0.0), z_opt_raw[valid], z_cur)
    else:
        freqs = np.geomspace(f_min, f_max, 32, dtype=np.float64)
        z_cur = np.full(32, max(float(primary.get("z_target_ohm") or 0.1), 1e-3), dtype=np.float64)
        z_opt = z_cur.copy()

    if len(freqs) < 2:
        freqs = np.geomspace(f_min, f_max, 32, dtype=np.float64)
        z_cur = np.full(32, max(float(primary.get("z_target_ohm") or 0.1), 1e-3), dtype=np.float64)
        z_opt = z_cur.copy()

    f_min = min(f_min, float(np.min(freqs)))
    f_max = max(f_max, float(np.max(freqs)))
    max_z_val = float(np.max(z_cur))
    z_min, z_max = 1.0e-3, 10.0 ** math.ceil(math.log10(min(max(100.0, max_z_val * 1.35), 1000.0)))
    lf0, lf1, lz0, lz1 = math.log10(f_min), math.log10(f_max), math.log10(z_min), math.log10(z_max)

    x_ticks = [
        ((10.0 ** dec) * mult, mult == 1)
        for dec in range(int(math.floor(lf0)), int(math.ceil(lf1)) + 1)
        for mult in range(1, 10) if f_min * 0.999 <= (10.0 ** dec) * mult <= f_max * 1.001
    ]
    y_ticks = [
        ((10.0 ** dec) * mult, mult == 1)
        for dec in range(int(round(lz0)), int(round(lz1)) + 1)
        for mult in range(1, 10) if z_min * 0.999 <= (10.0 ** dec) * mult <= z_max * 1.001
    ]

    omega = 2.0 * np.pi * freqs
    v_curves, seen_vg = [], set()
    for cap in primary["capacitors"]:
        gk = f"{cap['value_label']}_{cap['package']}"
        if gk not in seen_vg and len(seen_vg) < 6:
            seen_vg.add(gk)
            v_curves.append(np.hypot(float(cap["esr_ohm"]), omega * (float(cap["l_loop_nh"]) * 1e-9) - 1.0 / (omega * float(cap["c_eff_f"]))))

    valleys, seen_sb = [], set()
    for cap in sorted(primary["capacitors"], key=lambda c: float(c["srf_hz"])):
        shz, bk = float(cap["srf_hz"]), f"{cap['value_label']}_{cap['package']}"
        if f_min * 1.02 <= shz <= f_max * 0.98 and bk not in seen_sb and len(valleys) < 5:
            seen_sb.add(bk)
            idx = int(np.argmin(np.abs(freqs - shz)))
            valleys.append({"f_hz": float(freqs[idx]), "z_ohm": float(z_cur[idx]), "label": f"SRF {cap['designator']} ({cap['value_label']}): {_fmt_freq(shz)}"})

    return {
        "freqs": freqs, "z_cur": z_cur, "z_opt": z_opt, "f_min": f_min, "f_max": f_max,
        "z_min": z_min, "z_max": z_max, "lf0": lf0, "lf1": lf1, "lz0": lz0, "lz1": lz1,
        "x_ticks": x_ticks, "y_ticks": y_ticks, "v_curves": v_curves, "valleys": valleys,
        "has_opt": bool(primary["optimization"]["optimized"]),
        "has_violation": (not primary["meets_target"]) or any(p["exceeds_target"] for p in primary["anti_resonance_peaks"]),
    }


def _place_non_overlapping_box(
    cx: int, cy: int, bw: int, bh: int,
    bounds: tuple[int, int, int, int], occupied: list[tuple[int, int, int, int]],
) -> tuple[int, int]:
    """Deterministically place a `(bw, bh)` callout box near `(cx, cy)` without overlapping `occupied` boxes."""
    x_lo, y_lo, x_hi, y_hi = bounds
    for dy in (-38, -70, 16, -102, 48, -134):
        for dx_shift in (0, -90, 90, -170, 170):
            bx = min(max(cx - bw // 2 + dx_shift, x_lo), max(x_lo, x_hi - bw))
            by = min(max(cy + dy, y_lo), max(y_lo, y_hi - bh))
            cand = (bx - 4, by - 4, bx + bw + 4, by + bh + 4)
            if not any(not (cand[2] <= ox0 or ox1 <= cand[0] or cand[3] <= oy0 or oy1 <= cand[1]) for ox0, oy0, ox1, oy1 in occupied):
                occupied.append(cand)
                return bx, by
    bx = min(max(cx - bw // 2, x_lo), max(x_lo, x_hi - bw))
    by = min(max(cy - 38, y_lo), max(y_lo, y_hi - bh))
    occupied.append((bx, by, bx + bw, by + bh))
    return bx, by


def _load_pil_font(size_px: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    names = ("segoeuib.ttf", "arialbd.ttf", "consolab.ttf", "DejaVuSans-Bold.ttf") if bold else ("segoeui.ttf", "arial.ttf", "consola.ttf", "DejaVuSans.ttf")
    for fname in names:
        try:
            return ImageFont.truetype(fname, max(10, int(size_px)))
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=max(10, int(size_px)))
    except TypeError:
        return ImageFont.load_default()


def render_pdn_svg_html(report: dict[str, Any], output_path: str | Path | None = None) -> str:
    """Render dark-mode engineering HTML report with interactive log-log PDN impedance SVG."""
    rail_list: list[dict[str, Any]] = report.get("rail_list") or []
    primary = next((r for r in rail_list if r["power_net"] == report.get("primary_rail", "")), rail_list[0] if rail_list else None)
    if primary is None:
        empty = "<!DOCTYPE html><html><body style='background:#0b1120;color:#e2e8f0;font-family:sans-serif;padding:32px;'><h1>PDN Impedance Audit</h1><p>No positive DC power rails detected.</p></body></html>"
        if output_path is not None:
            Path(output_path).parent.mkdir(parents=True, exist_ok=True)
            Path(output_path).write_text(empty, encoding="utf-8")
        return empty

    cd = _prepare_chart_data(report, primary)
    freqs, z_cur, z_opt = cd["freqs"], cd["z_cur"], cd["z_opt"]
    f_min, f_max, z_min, z_max, lf0, lf1, lz0, lz1 = cd["f_min"], cd["f_max"], cd["z_min"], cd["z_max"], cd["lf0"], cd["lf1"], cd["lz0"], cd["lz1"]
    svg_w, svg_h, ml, mr, mt, mb = 1140.0, 540.0, 88.0, 38.0, 44.0, 62.0
    pw, ph = svg_w - ml - mr, svg_h - mt - mb
    mx = lambda fv: ml + ((math.log10(min(max(fv, f_min), f_max)) - lf0) / max(lf1 - lf0, 1e-9)) * pw
    my = lambda zv: mt + ph - ((math.log10(min(max(zv, z_min), z_max)) - lz0) / max(lz1 - lz0, 1e-9)) * ph

    z_tgt_raw = float(primary.get("z_target_ohm", 0.1))
    z_tgt = z_tgt_raw if (math.isfinite(z_tgt_raw) and z_tgt_raw > 0.0) else 0.1
    f_pdn_raw = float(primary.get("f_pdn_max_hz", 100e6))
    f_pdn_max = f_pdn_raw if (math.isfinite(f_pdn_raw) and f_pdn_raw > 0.0) else 100e6
    x_pdn, y_tgt = mx(f_pdn_max), my(z_tgt)
    els = [
        f'<rect x="0" y="0" width="{svg_w:.0f}" height="{svg_h:.0f}" rx="12" fill="#0f172a" stroke="#1e293b" stroke-width="1.5"/>',
        f'<rect x="{ml:.1f}" y="{mt:.1f}" width="{pw:.1f}" height="{ph:.1f}" fill="#090f1d" stroke="#334155" stroke-width="1"/>',
    ]
    if y_tgt > mt:
        els.append(f'<rect x="{ml:.1f}" y="{mt:.1f}" width="{max(x_pdn - ml, 0.0):.1f}" height="{y_tgt - mt:.1f}" fill="#ef4444" fill-opacity="0.08"/>')
    for fv, maj in cd["x_ticks"]:
        xp = mx(fv)
        els.append(f'<line x1="{xp:.1f}" y1="{mt:.1f}" x2="{xp:.1f}" y2="{mt + ph:.1f}" stroke="{"#283548" if maj else "#152033"}" stroke-width="{"1.2" if maj else "0.7"}"/>')
        if maj:
            els.append(f'<text x="{xp:.1f}" y="{mt + ph + 22:.1f}" fill="#94a3b8" font-size="12" text-anchor="middle">{html.escape(_fmt_freq(fv))}</text>')
    els.append(f'<text x="{mx(f_max):.1f}" y="{mt + ph + 22:.1f}" fill="#94a3b8" font-size="12" text-anchor="middle">{html.escape(_fmt_freq(f_max))}</text>')
    for zv, maj in cd["y_ticks"]:
        yp = my(zv)
        els.append(f'<line x1="{ml:.1f}" y1="{yp:.1f}" x2="{ml + pw:.1f}" y2="{yp:.1f}" stroke="{"#283548" if maj else "#152033"}" stroke-width="{"1.2" if maj else "0.7"}"/>')
        if maj:
            els.append(f'<text x="{ml - 10:.1f}" y="{yp + 4:.1f}" fill="#94a3b8" font-size="12" text-anchor="end">{html.escape(_fmt_z(zv))}</text>')
    for zc_ind in cd["v_curves"]:
        els.append(f'<polyline points="{" ".join(f"{mx(float(f)):.1f},{my(float(z)):.1f}" for f, z in zip(freqs, zc_ind))}" fill="none" stroke="#475569" stroke-width="1.0" stroke-dasharray="3 3" opacity="0.45"/>')

    els.append(f'<line x1="{x_pdn:.1f}" y1="{mt:.1f}" x2="{x_pdn:.1f}" y2="{mt + ph:.1f}" stroke="#f59e0b" stroke-width="1.2" stroke-dasharray="4 4" opacity="0.65"/>')
    els.append(f'<line x1="{ml:.1f}" y1="{y_tgt:.1f}" x2="{x_pdn:.1f}" y2="{y_tgt:.1f}" stroke="#f59e0b" stroke-width="2.4" stroke-dasharray="8 5"/>')
    if f_pdn_max < f_max * 0.98:
        els.append(f'<line x1="{x_pdn:.1f}" y1="{y_tgt:.1f}" x2="{mx(f_max):.1f}" y2="{my(z_tgt * (f_max / f_pdn_max)):.1f}" stroke="#f59e0b" stroke-width="1.6" stroke-dasharray="4 5" opacity="0.6"/>')
    els.append(f'<text x="{ml + 10:.1f}" y="{max(y_tgt - 8.0, mt + 14.0):.1f}" fill="#fbbf24" font-size="12" font-weight="600">Z_target = {html.escape(_fmt_z(z_tgt))} (&le; {_fmt_freq(f_pdn_max)})</text>')
    if cd["has_opt"]:
        els.append(f'<polyline points="{" ".join(f"{mx(float(f)):.1f},{my(float(z)):.1f}" for f, z in zip(freqs, z_opt))}" fill="none" stroke="#10b981" stroke-width="2.8" stroke-linejoin="round"/>')
    cur_col = "#fb7185" if cd["has_violation"] else "#38bdf8"
    els.append(f'<polyline points="{" ".join(f"{mx(float(f)):.1f},{my(float(z)):.1f}" for f, z in zip(freqs, z_cur))}" fill="none" stroke="{cur_col}" stroke-width="2.8" stroke-linejoin="round"/>')

    leg_x, leg_h = ml + 12.0, (68 if cd["has_opt"] else 50)
    occ_svg = [(int(leg_x), int(mt + 8), int(leg_x + 325), int(mt + 8 + leg_h)), (int(ml + 6), int(y_tgt - 22), int(ml + 260), int(y_tgt + 4))]
    for idx_v, vm in enumerate(cd["valleys"]):
        vx, vy = mx(vm["f_hz"]), my(vm["z_ohm"])
        els.append(f'<circle cx="{vx:.1f}" cy="{vy:.1f}" r="4.5" fill="#22c55e" stroke="#052e16" stroke-width="1.5"/><text x="{min(max(vx, ml + 65), ml + pw - 65):.1f}" y="{min(vy + 18.0 + (idx_v % 2) * 14.0, mt + ph - 8.0):.1f}" fill="#4ade80" font-size="11" text-anchor="middle">{html.escape(vm["label"])}</text>')
    for pk in primary["anti_resonance_peaks"][:3]:
        px, py = mx(float(pk["f_peak_hz"])), my(float(pk["z_peak_ohm"]))
        lbl = f"Anti-Resonance {pk['f_peak_mhz']:.3g} MHz: {_fmt_z(pk['z_peak_ohm'])} {'>' if pk['exceeds_target'] else '<='} Z_target"
        bw = len(lbl) * 7 + 16
        bx, by = _place_non_overlapping_box(int(px), int(py), bw, 22, (int(ml + 8), int(mt + 8), int(ml + pw - 8), int(mt + ph - 28)), occ_svg)
        pcol = "#ef4444" if pk["exceeds_target"] else "#f59e0b"
        els.append(f'<line x1="{px:.1f}" y1="{py:.1f}" x2="{bx + bw / 2:.1f}" y2="{by + 11:.1f}" stroke="{pcol}" stroke-width="1.2" opacity="0.7"/><circle cx="{px:.1f}" cy="{py:.1f}" r="5.5" fill="{pcol}" stroke="#fff" stroke-width="1.5"/><rect x="{bx}" y="{by}" width="{bw}" height="22" rx="5" fill="#3b0712" fill-opacity="0.92" stroke="{pcol}" stroke-width="1.3"/><text x="{bx + bw / 2:.1f}" y="{by + 15}" fill="#fecaca" font-size="11.5" font-weight="700" text-anchor="middle">{html.escape(lbl)}</text>')

    els.append(f'<text x="{ml + pw / 2:.1f}" y="{svg_h - 14:.1f}" fill="#cbd5e1" font-size="13" font-weight="600" text-anchor="middle">Frequency (Hz — Log Scale)</text><text x="22" y="{mt + ph / 2:.1f}" fill="#cbd5e1" font-size="13" font-weight="600" text-anchor="middle" transform="rotate(-90 22 {mt + ph / 2:.1f})">|Z_PDN(f)| Impedance (Ω — Log Scale)</text>')
    els.append(f'<rect x="{leg_x:.1f}" y="{mt + 8:.1f}" width="320" height="{leg_h}" rx="6" fill="#0f172a" fill-opacity="0.92" stroke="#334155"/><line x1="{leg_x + 12:.1f}" y1="{mt + 24:.1f}" x2="{leg_x + 38:.1f}" y2="{mt + 24:.1f}" stroke="{cur_col}" stroke-width="3"/><text x="{leg_x + 46:.1f}" y="{mt + 28:.1f}" fill="#e2e8f0" font-size="12">Current |Z_PDN(f)| (max {_fmt_z(primary["max_z_in_band_ohm"])})</text><line x1="{leg_x + 12:.1f}" y1="{mt + 43:.1f}" x2="{leg_x + 38:.1f}" y2="{mt + 43:.1f}" stroke="#f59e0b" stroke-width="2.4" stroke-dasharray="6 4"/><text x="{leg_x + 46:.1f}" y="{mt + 47:.1f}" fill="#fbbf24" font-size="12">Target Mask Z_target = {_fmt_z(z_tgt)}</text>')
    if cd["has_opt"]:
        els.append(f'<line x1="{leg_x + 12:.1f}" y1="{mt + 62:.1f}" x2="{leg_x + 38:.1f}" y2="{mt + 62:.1f}" stroke="#10b981" stroke-width="3"/><text x="{leg_x + 46:.1f}" y="{mt + 66:.1f}" fill="#6ee7b7" font-size="12">Optimized |Z_PDN,opt(f)| (-{primary["optimization"]["peak_reduction_db"]:.1f} dB)</text>')
    svg_block = f'<svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" width="100%" style="max-width:1140px;display:block;margin:0 auto;">' + "".join(els) + "</svg>"

    badge = lambda ok: '<span style="color:#4ade80;font-weight:700;">PASS</span>' if ok else '<span style="color:#fb7185;font-weight:700;">EXCEEDS</span>'
    cap_tbody = "".join(f"<tr><td><b>{html.escape(c['designator'])}</b></td><td>{html.escape(c['value_label'])}</td><td>{html.escape(c['package'])} / {html.escape(c['dielectric'])}</td><td>{c['rated_v']:.1f} V</td><td>{c['dc_bias_retention'] * 100.0:.1f}% ({html.escape(format_capacitance(c['c_eff_f']))})</td><td>{c['esr_ohm'] * 1e3:.1f} mΩ</td><td>{c['l_body_nh']:.2f} / {c['l_trace_nh']:.2f} / {c['l_via_nh']:.2f} / {c['l_spread_nh']:.2f} nH</td><td><b>{c['l_loop_nh']:.2f} nH</b></td><td>{c['dist_to_ic_mm']:.1f} mm</td><td>{c['srf_mhz']:.2f} MHz</td></tr>" for c in primary["capacitors"]) or "<tr><td colspan='10'>No shunt decoupling capacitors populated on this rail.</td></tr>"
    pk_tbody = "".join(f"<tr><td><b>{pk['f_peak_mhz']:.2f} MHz</b></td><td>{html.escape(_fmt_z(pk['z_peak_ohm']))}</td><td>{pk['q_prominence_db']:.1f} dB</td><td>{badge(not pk['exceeds_target'])}</td><td>{html.escape(' vs '.join(pk['culprits']))}</td></tr>" for pk in primary["anti_resonance_peaks"]) or "<tr><td colspan='5'>No parallel anti-resonance spikes (&gt;= 2.5 dB prominence) detected.</td></tr>"

    opt = primary["optimization"]
    opt_rows = "".join(f"<tr><td><b>{a['quantity']}x {html.escape(a['value_label'])} {html.escape(a['package'])} {html.escape(a['dielectric'])}</b></td><td><code>{html.escape(a['lcsc_part'])}</code> ({html.escape(a['mpn'])})</td><td>{a['srf_mhz']:.1f} MHz</td><td>{a['l_loop_each_nh']:.2f} nH / {a['esr_each_mohm']:.1f} mΩ</td><td>{html.escape(a['placement_rule'])} — {html.escape(a['rationale'])}</td></tr>" for a in opt.get("recommended_additions", []))
    b_z = opt["before_max_z_ohm"] if opt["before_max_z_ohm"] > z_tgt else opt["before_eval_peak_z_ohm"]
    a_z = opt["after_max_z_ohm"] if opt["before_max_z_ohm"] > z_tgt else opt["after_eval_peak_z_ohm"]
    opt_sec = f"<h2>Decoupling Optimization Plan (-{opt['peak_reduction_db']:.1f} dB Spike Suppression: {_fmt_z(b_z)} &rarr; {_fmt_z(a_z)})</h2><table><thead><tr><th>Addition</th><th>LCSC Basic Part</th><th>Installed SRF</th><th>L_loop / ESR</th><th>Placement &amp; Rationale</th></tr></thead><tbody>{opt_rows}</tbody></table>" if opt_rows else ""

    multi_sec = ""
    if len(rail_list) > 1:
        r_rows = "".join(f"<tr><td><b>{html.escape(r['power_net'])}</b></td><td>{r['vdd_v']:.2f} V</td><td>{r['transient_current_a']:.2f} A</td><td>{html.escape(_fmt_z(r['z_target_ohm']))}</td><td>{html.escape(_fmt_z(r['max_z_in_band_ohm']))} @ {r['max_z_freq_mhz']:.1f} MHz</td><td>{r['capacitor_count']} ({r['total_effective_capacitance_uf']:.2f} uF eff)</td><td>{len(r['anti_resonance_peaks'])}</td><td>{badge(bool(r['meets_target']))}</td></tr>" for r in rail_list)
        multi_sec = f"<h2>Board-Wide Multi-Rail PDN Summary</h2><table><thead><tr><th>Power Rail</th><th>V_dd</th><th>&Delta;I_step</th><th>Z_target</th><th>Worst In-Band |Z|</th><th>Shunt Caps</th><th>Peaks</th><th>Status</th></tr></thead><tbody>{r_rows}</tbody></table>"

    st_col, st_txt = ("#10b981", "COMPLIANT") if primary["meets_target"] else ("#ef4444", "TARGET EXCEEDED")
    doc_html = (
        f"<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><title>PDN Impedance Report — {html.escape(primary['power_net'])}</title>"
        "<style>body{background:#0b1120;color:#e2e8f0;font-family:'Segoe UI',system-ui,sans-serif;margin:0;padding:28px 36px;line-height:1.5;}h1{font-size:22px;margin:0 0 6px;color:#f8fafc;}h2{font-size:16px;margin:26px 0 10px;color:#38bdf8;border-bottom:1px solid #1e293b;padding-bottom:6px;}.sub{color:#94a3b8;font-size:13px;margin-bottom:18px;}.kpis{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px;margin-bottom:20px;}.kpi{background:#111827;border:1px solid #1f2937;border-radius:10px;padding:12px 14px;}.kpi .lbl{color:#94a3b8;font-size:11px;text-transform:uppercase;}.kpi .val{font-size:18px;font-weight:700;color:#f8fafc;margin-top:3px;}table{width:100%;border-collapse:collapse;background:#0f172a;border:1px solid #1e293b;border-radius:8px;overflow:hidden;font-size:12.5px;margin-bottom:18px;}th{background:#1e293b;color:#cbd5e1;text-align:left;padding:9px 11px;}td{padding:8px 11px;border-top:1px solid #1e293b;}code{background:#1e293b;color:#6ee7b7;padding:2px 6px;border-radius:4px;}</style></head><body>"
        f"<h1>Frequency-Domain PDN Target Impedance &amp; Anti-Resonance Report</h1><div class='sub'>Primary Rail: <b>{html.escape(primary['power_net'])}</b> &bull; Stackup: {html.escape(str(report.get('stackup_name', '')))} ({report.get('copper_layer_count', 2)}L, h_plane={report.get('h_plane_mm', 0):.3f} mm) &bull; Runtime: {report.get('runtime_ms', 0):.2f} ms</div>"
        f"<div class='kpis'><div class='kpi'><div class='lbl'>Rail Status</div><div class='val' style='color:{st_col};'>{st_txt}</div></div><div class='kpi'><div class='lbl'>Supply / Step Current</div><div class='val'>{primary['vdd_v']:.2f} V / {primary['transient_current_a']:.2f} A</div></div><div class='kpi'><div class='lbl'>Target Z_target ({report.get('ripple_tolerance_pct', 5.0):.1f}%)</div><div class='val'>{html.escape(_fmt_z(z_tgt))}</div></div><div class='kpi'><div class='lbl'>Worst In-Band |Z_PDN|</div><div class='val'>{html.escape(_fmt_z(primary['max_z_in_band_ohm']))} @ {primary['max_z_freq_mhz']:.1f} MHz</div></div><div class='kpi'><div class='lbl'>Effective Decoupling</div><div class='val'>{primary['total_effective_capacitance_uf']:.2f} uF ({primary['capacitor_count']} caps)</div></div><div class='kpi'><div class='lbl'>Plane Capacitance</div><div class='val'>{primary['plane_capacitance_pf']:.1f} pF</div></div></div>"
        f"{svg_block}{opt_sec}<h2>Parallel Anti-Resonance Peaks (&ge; 2.5 dB Prominence)</h2><table><thead><tr><th>Peak Frequency</th><th>|Z_peak|</th><th>Prominence</th><th>Compliance</th><th>Resonating Culprit Groups</th></tr></thead><tbody>{pk_tbody}</tbody></table>"
        f"<h2>Extracted Capacitor Geometry &amp; Parasitics ({html.escape(primary['power_net'])})</h2><table><thead><tr><th>Des</th><th>Nominal</th><th>Pkg / Diel</th><th>Rated V</th><th>DC-Bias C_eff</th><th>ESR</th><th>L_body / trace / via / spread</th><th>Total L_loop</th><th>IC Dist</th><th>Installed SRF</th></tr></thead><tbody>{cap_tbody}</tbody></table>{multi_sec}</body></html>"
    )
    if output_path is not None:
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        Path(output_path).write_text(doc_html, encoding="utf-8")
    return doc_html


def render_pdn_png(report: dict[str, Any], output_path: str | Path | None = None, *, width: int = 1600, height: int = 960) -> bytes:
    """Render crisp 1600x960 dark-mode log-log PDN impedance PNG chart using Pillow."""
    img = Image.new("RGB", (width, height), (11, 17, 32))
    draw = ImageDraw.Draw(img)
    f_title, f_sub = _load_pil_font(26, bold=True), _load_pil_font(16)
    f_axis, f_tick, f_call = _load_pil_font(15, bold=True), _load_pil_font(14), _load_pil_font(14, bold=True)

    rail_list: list[dict[str, Any]] = report.get("rail_list") or []
    primary = next((r for r in rail_list if r["power_net"] == report.get("primary_rail", "")), rail_list[0] if rail_list else None)
    if primary is None:
        draw.text((60, 60), "Frequency-Domain PDN Target Impedance Audit", fill=(248, 250, 252), font=f_title)
        draw.text((60, 108), "No positive DC power rails detected on this PCB.", fill=(148, 163, 184), font=f_sub)
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        if output_path is not None:
            Path(output_path).parent.mkdir(parents=True, exist_ok=True)
            Path(output_path).write_bytes(buf.getvalue())
        return buf.getvalue()

    cd = _prepare_chart_data(report, primary)
    freqs, z_cur, z_opt = cd["freqs"], cd["z_cur"], cd["z_opt"]
    f_min, f_max, z_min, z_max, lf0, lf1, lz0, lz1 = cd["f_min"], cd["f_max"], cd["z_min"], cd["z_max"], cd["lf0"], cd["lf1"], cd["lz0"], cd["lz1"]
    z_tgt_raw = float(primary.get("z_target_ohm", 0.1))
    z_tgt = z_tgt_raw if (math.isfinite(z_tgt_raw) and z_tgt_raw > 0.0) else 0.1
    f_pdn_raw = float(primary.get("f_pdn_max_hz", 100e6))
    f_pdn_max = f_pdn_raw if (math.isfinite(f_pdn_raw) and f_pdn_raw > 0.0) else 100e6

    draw.rounded_rectangle((28, 20, width - 28, 112), radius=12, fill=(17, 24, 39), outline=(31, 41, 55), width=2)
    draw.text((48, 34), f"PDN Target Impedance & Anti-Resonance Profile — Rail: {primary['power_net']}", fill=(248, 250, 252), font=f_title)
    draw.text((48, 74), f"Vdd = {primary['vdd_v']:.2f} V  |  dI_step = {primary['transient_current_a']:.2f} A  |  Z_target = {_fmt_z(z_tgt)} (<= {_fmt_freq(f_pdn_max)})  |  Caps = {primary['capacitor_count']} ({primary['total_effective_capacitance_uf']:.2f} uF eff)  |  Stackup: {report.get('stackup_name', '')} ({report.get('copper_layer_count', 2)}L)", fill=(148, 163, 184), font=f_sub)
    b_ok = bool(primary["meets_target"])
    draw.rounded_rectangle((width - 255, 38, width - 48, 88), radius=8, fill=(16, 185, 129) if b_ok else (239, 68, 68))
    draw.text((width - 235, 52), "PASS: <= Z_target" if b_ok else "EXCEEDS Z_target", fill=(255, 255, 255), font=f_axis)

    ml, mr, mt, mb = 126, 56, 136, 122
    pw, ph = width - ml - mr, height - mt - mb
    draw.rectangle((ml, mt, ml + pw, mt + ph), fill=(9, 15, 29), outline=(51, 65, 85), width=2)
    px = lambda fv: ml + ((math.log10(min(max(fv, f_min), f_max)) - lf0) / max(lf1 - lf0, 1e-9)) * pw
    py = lambda zv: mt + ph - ((math.log10(min(max(zv, z_min), z_max)) - lz0) / max(lz1 - lz0, 1e-9)) * ph

    x_pdn, y_tgt = px(f_pdn_max), py(z_tgt)
    if y_tgt > mt + 2:
        draw.rectangle((ml + 2, mt + 2, int(x_pdn), int(y_tgt)), fill=(27, 19, 32))
    for fv, maj in cd["x_ticks"]:
        xp = int(round(px(fv)))
        draw.line((xp, mt, xp, mt + ph), fill=(42, 56, 76) if maj else (20, 30, 48), width=2 if maj else 1)
        if maj:
            lbl = _fmt_freq(fv)
            draw.text((xp - len(lbl) * 4, mt + ph + 12), lbl, fill=(148, 163, 184), font=f_tick)
    lbl_end = _fmt_freq(f_max)
    draw.text((int(px(f_max)) - len(lbl_end) * 4, mt + ph + 12), lbl_end, fill=(148, 163, 184), font=f_tick)
    for zv, maj in cd["y_ticks"]:
        yp = int(round(py(zv)))
        draw.line((ml, yp, ml + pw, yp), fill=(42, 56, 76) if maj else (20, 30, 48), width=2 if maj else 1)
        if maj:
            yl = _fmt_z(zv)
            draw.text((ml - 14 - len(yl) * 8, yp - 9), yl, fill=(148, 163, 184), font=f_tick)

    for zc_ind in cd["v_curves"]:
        draw.line([(px(float(f)), py(float(z))) for f, z in zip(freqs, zc_ind)], fill=(58, 72, 94), width=1)
    for dx in np.arange(float(ml), x_pdn, 22.0):
        draw.line((float(dx), y_tgt, min(float(dx) + 14.0, x_pdn), y_tgt), fill=(245, 158, 11), width=3)
    for dy in np.arange(float(mt), float(mt + ph), 18.0):
        draw.line((x_pdn, float(dy), x_pdn, min(float(dy) + 10.0, float(mt + ph))), fill=(180, 120, 20), width=2)
    tgt_ty = max(int(y_tgt) - 24, mt + 8)
    draw.text((ml + 14, tgt_ty), f"Z_target = {_fmt_z(z_tgt)} (<= {_fmt_freq(f_pdn_max)})", fill=(251, 191, 36), font=f_call)

    if cd["has_opt"]:
        draw.line([(px(float(f)), py(float(z))) for f, z in zip(freqs, z_opt)], fill=(16, 185, 129), width=4)
    cur_rgb = (251, 113, 133) if cd["has_violation"] else (56, 189, 248)
    draw.line([(px(float(f)), py(float(z))) for f, z in zip(freqs, z_cur)], fill=cur_rgb, width=4)

    lx0, ly0, lh = ml + 16, mt + 14, (98 if cd["has_opt"] else 70)
    occupied = [(lx0 - 6, ly0 - 6, lx0 + 412, ly0 + lh + 6), (ml + 10, tgt_ty - 4, ml + 310, tgt_ty + 24)]
    draw.rounded_rectangle((lx0, ly0, lx0 + 404, ly0 + lh), radius=8, fill=(15, 23, 42), outline=(51, 65, 85), width=2)
    draw.line((lx0 + 16, ly0 + 22, lx0 + 52, ly0 + 22), fill=cur_rgb, width=4)
    draw.text((lx0 + 64, ly0 + 13), f"Current |Z_PDN(f)| (max {_fmt_z(primary['max_z_in_band_ohm'])})", fill=(226, 232, 240), font=f_tick)
    draw.line((lx0 + 16, ly0 + 48, lx0 + 30, ly0 + 48), fill=(245, 158, 11), width=3)
    draw.line((lx0 + 38, ly0 + 48, lx0 + 52, ly0 + 48), fill=(245, 158, 11), width=3)
    draw.text((lx0 + 64, ly0 + 39), f"Target Mask Z_target = {_fmt_z(z_tgt)}", fill=(251, 191, 36), font=f_tick)
    if cd["has_opt"]:
        draw.line((lx0 + 16, ly0 + 76, lx0 + 52, ly0 + 76), fill=(16, 185, 129), width=4)
        draw.text((lx0 + 64, ly0 + 67), f"Optimized |Z_PDN,opt(f)| (-{primary['optimization']['peak_reduction_db']:.1f} dB)", fill=(110, 231, 183), font=f_tick)

    for idx_v, vm in enumerate(cd["valleys"]):
        vx, vy = px(vm["f_hz"]), py(vm["z_ohm"])
        draw.ellipse((vx - 6, vy - 6, vx + 6, vy + 6), fill=(34, 197, 94), outline=(5, 46, 22), width=2)
        draw.text((int(min(max(vx - 85, ml + 10), ml + pw - 210)), int(min(vy + 12 + (idx_v % 2) * 20, mt + ph - 24))), vm["label"], fill=(74, 222, 128), font=f_tick)

    plot_bounds = (ml + 10, mt + 10, ml + pw - 10, mt + ph - 30)
    for pk in primary["anti_resonance_peaks"][:3]:
        px_p, py_p = px(float(pk["f_peak_hz"])), py(float(pk["z_peak_ohm"]))
        p_col = (239, 68, 68) if pk["exceeds_target"] else (245, 158, 11)
        txt = f"Anti-Resonance {pk['f_peak_mhz']:.3g} MHz: {_fmt_z(pk['z_peak_ohm'])} {'>' if pk['exceeds_target'] else '<='} Z_target"
        bw = len(txt) * 8 + 22
        bx, by = _place_non_overlapping_box(int(px_p), int(py_p), bw, 28, plot_bounds, occupied)
        draw.line((px_p, py_p, bx + bw // 2, by + 14), fill=p_col, width=2)
        draw.ellipse((px_p - 7, py_p - 7, px_p + 7, py_p + 7), fill=p_col, outline=(255, 255, 255), width=2)
        draw.rounded_rectangle((bx, by, bx + bw, by + 28), radius=6, fill=(58, 12, 18), outline=p_col, width=2)
        draw.text((bx + 11, by + 5), txt, fill=(254, 202, 202), font=f_call)

    draw.text((ml + pw // 2 - 125, mt + ph + 44), f"Frequency ({_fmt_freq(f_min)} — {_fmt_freq(f_max)} Log Scale)", fill=(203, 213, 225), font=f_axis)
    opt_d = primary["optimization"]
    if primary.get("pdn_digital_cap_exempt"):
        foot = f"Analog driver exempt ({primary.get('driver_class', 'analog')}): DO NOT add direct low-ESR MLCCs (phase-margin / oscillation risk; use R_iso or in-loop compensation)."
    elif opt_d.get("recommended_additions"):
        b_z = opt_d["before_max_z_ohm"] if opt_d["before_max_z_ohm"] > z_tgt else opt_d["before_eval_peak_z_ohm"]
        a_z = opt_d["after_max_z_ohm"] if opt_d["before_max_z_ohm"] > z_tgt else opt_d["after_eval_peak_z_ohm"]
        p_str = ", ".join(f"{a['quantity']}x {a['value_label']} {a['package']} ({a['lcsc_part']})" for a in opt_d["recommended_additions"][:4])
        foot = f"Recommended Decoupling Fix (-{opt_d['peak_reduction_db']:.1f} dB, {_fmt_z(b_z)} -> {_fmt_z(a_z)}): Add {p_str} <= 60 mil from IC pins"
    elif primary.get("meets_target"):
        foot = f"Rail '{primary['power_net']}' meets target impedance across {_fmt_freq(f_min)} – {_fmt_freq(f_pdn_max)}."
    else:
        foot = f"Rail '{primary['power_net']}' EXCEEDS Z_target ({_fmt_z(z_tgt)}); add high-voltage low-ESL decoupling capacitors near load IC pins."
    draw.text((48, height - 38), foot, fill=(110, 231, 183) if not cd["has_violation"] else (253, 224, 71), font=f_sub)

    buf = io.BytesIO()
    img.save(buf, format="PNG")
    raw = buf.getvalue()
    if output_path is not None:
        Path(output_path).parent.mkdir(parents=True, exist_ok=True)
        Path(output_path).write_bytes(raw)
    return raw


# ---------------------------------------------------------------------------
# Public Entry Points
# ---------------------------------------------------------------------------
def _primary_rail_sort_key(r: dict[str, Any]) -> tuple[int, int, int, int, float]:
    not_exempt = 0 if r.get("pdn_digital_cap_exempt") else 1
    viol = int((not r["meets_target"]) or any(p["exceeds_target"] for p in r["anti_resonance_peaks"]))
    has_caps = 1 if r["capacitor_count"] > 0 else 0
    bp = _rail_base_priority(r["power_net"])
    return (not_exempt, viol and has_caps, viol, 3 if bp >= 83 else (2 if bp >= 72 else 1), float(r["exceedance_ratio"]))


def analyze_pdn_impedance(
    project_or_doc: str | Path | PcbDocument, *, power_net: str = "",
    vdd_override_v: float | None = None, transient_current_a: float | None = None,
    ripple_tolerance_pct: float = 5.0, f_min_hz: float = 10e3, f_max_hz: float = 500e6,
    num_points: int = 400, apply_dc_bias_derating: bool = True, output_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Run physics-grounded frequency-domain PDN target impedance & anti-resonance analysis."""
    t0 = time.perf_counter()
    doc = _resolve_pcb_document(project_or_doc)
    ctx = _build_board_pdn_context(doc)
    f_lo, f_hi, n_pts = max(float(f_min_hz), 100.0), max(float(f_max_hz), 1000.0), max(int(num_points), 32)
    f_hi_eff = max(f_hi, f_lo * 10.0)
    freqs = np.geomspace(f_lo, f_hi_eff, n_pts, dtype=np.float64)

    candidate_rails = _discover_candidate_power_rails(ctx, power_net)
    rail_dicts: list[dict[str, Any]] = []
    findings: list[PdnImpedanceFinding] = []
    single_or_explicit = bool(power_net.strip()) or len(candidate_rails) == 1
    override_note = ""
    if not single_or_explicit and len(candidate_rails) > 1 and (vdd_override_v is not None or transient_current_a is not None):
        override_note = (
            f"Multi-rail board ({len(candidate_rails)} rails) without explicit power_net: "
            f"applied overrides only to highest-priority rail '{candidate_rails[0]}'. Pass power_net='<RAIL>' to target another rail."
        )

    for idx_r, r_net in enumerate(candidate_rails):
        apply_ov_here = single_or_explicit or idx_r == 0
        rmodel = _extract_rail_model(ctx, r_net, vdd_override_v=vdd_override_v if apply_ov_here else None, transient_current_a=transient_current_a if apply_ov_here else None, ripple_tolerance_pct=ripple_tolerance_pct, f_max_hz=f_hi_eff, apply_dc_bias_derating=apply_dc_bias_derating)
        caps: list[CapacitorBranchModel] = rmodel["capacitors"]
        z_tgt, f_pdn_max = float(rmodel["z_target_ohm"]), float(rmodel["f_pdn_max_hz"])
        driver_class = str(rmodel["driver_class"])
        driver_designators: list[str] = list(rmodel["driver_designators"])
        driver_details: list[dict[str, Any]] = list(rmodel["driver_details"])
        is_analog_exempt = bool(rmodel["pdn_digital_cap_exempt"])

        z_cplx, z_mag, y_tot, y_mat = solve_pdn_frequency_response(freqs, capacitors=caps, r_vrm_ohm=rmodel["r_vrm_ohm"], l_vrm_h=rmodel["l_vrm_h"], c_plane_f=rmodel["c_plane_f"], c_die_f=rmodel["c_die_f"], r_die_ohm=rmodel["r_die_ohm"], l_die_h=rmodel["l_die_h"], loss_tangent=rmodel["loss_tangent"])
        band_idxs = np.where((freqs >= f_lo * 0.999) & (freqs <= f_pdn_max * 1.001))[0]
        if len(band_idxs) == 0:
            band_idxs = np.arange(len(freqs))
        worst_idx = int(band_idxs[int(np.argmax(z_mag[band_idxs]))])
        max_z_band, max_z_f_mhz = float(z_mag[worst_idx]), float(freqs[worst_idx]) * 1e-6

        if is_analog_exempt:
            peaks: list[AntiResonancePeak] = []
            opt_raw: dict[str, Any] = {
                "optimized": False,
                "pdn_digital_cap_exempt": True,
                "exempt_reason": f"analog_driver_{driver_class}_capacitive_load_stability_guard",
                "meets_target_before": True,
                "meets_target_after": True,
                "before_max_z_ohm": round(max_z_band, 4),
                "after_max_z_ohm": round(max_z_band, 4),
                "before_eval_peak_z_ohm": round(max_z_band, 4),
                "after_eval_peak_z_ohm": round(max_z_band, 4),
                "peak_reduction_db": 0.0,
                "recommended_additions": [],
            }
            z_opt_mag = z_mag.copy()
            meets_target = True
        else:
            peaks = detect_anti_resonance_peaks(freqs, z_mag, capacitors=caps, y_mat=y_mat, z_target_ohm=z_tgt, f_pdn_max_hz=f_pdn_max, c_plane_f=rmodel["c_plane_f"], c_die_f=rmodel["c_die_f"], l_die_h=rmodel["l_die_h"], l_vrm_nh=float(rmodel["vrm_model"]["l_vrm_nh"]))
            if ctx.board_speed_profile == "analog_or_low_speed":
                peaks = [p for p in peaks if p.in_target_band]
            opt_raw = synthesize_decoupling_optimization(freqs, y_tot, z_mag, peaks_before=peaks, vdd_v=float(rmodel["vdd_v"]), z_target_ohm=z_tgt, f_min_hz=f_lo, f_pdn_max_hz=f_pdn_max, has_adjacent_gnd_plane=ctx.has_adjacent_gnd_plane, h_cavity_mm=ctx.h_cavity_mm, base_via_nh=float(rmodel["base_via_nh"]), apply_dc_bias_derating=apply_dc_bias_derating, is_bga_core=_is_bga_core_rail(r_net))
            z_opt_mag = opt_raw.pop("z_optimized_mag")
            meets_target = bool(max_z_band <= z_tgt)

        nom_uf = sum(c.c_nom_f for c in caps) * 1e6
        eff_uf = sum(c.c_eff_f for c in caps) * 1e6
        dc_loss_pct = round(max(0.0, (1.0 - eff_uf / nom_uf) * 100.0), 1) if nom_uf > 1e-9 else 0.0
        rail_dicts.append({
            "power_net": r_net, "vdd_v": rmodel["vdd_v"], "vdd_source": rmodel["vdd_source"],
            "driver_class": driver_class, "driver_designators": driver_designators,
            "driver_details": driver_details, "pdn_digital_cap_exempt": is_analog_exempt,
            "board_speed_profile": ctx.board_speed_profile,
            "estimated_peak_current_a": rmodel["estimated_peak_current_a"], "transient_current_a": rmodel["transient_current_a"],
            "transient_source": rmodel["transient_source"], "z_target_ohm": round(z_tgt, 5), "z_target_mohm": round(z_tgt * 1e3, 2),
            "f_pdn_max_hz": round(f_pdn_max, 1), "f_pdn_max_mhz": round(f_pdn_max * 1e-6, 2),
            "load_designators": rmodel["load_designators"], "source_designators": rmodel["source_designators"],
            "capacitor_count": len(caps), "plane_capacitance_pf": round(rmodel["c_plane_f"] * 1e12, 2),
            "total_nominal_capacitance_uf": round(nom_uf, 4),
            "total_effective_capacitance_uf": round(eff_uf, 4),
            "dc_bias_loss_pct": dc_loss_pct,
            "ic_package_die_capacitance_pf": round(rmodel["c_die_f"] * 1e12, 1), "vrm_model": rmodel["vrm_model"],
            "max_z_in_band_ohm": round(max_z_band, 4), "max_z_freq_mhz": round(max_z_f_mhz, 3),
            "exceedance_ratio": round(max_z_band / max(z_tgt, 1e-6), 3), "meets_target": meets_target,
            "anti_resonance_peaks": [p.to_dict() for p in peaks], "capacitors": [c.to_dict() for c in caps], "optimization": opt_raw,
            "frequency_curve": {"freqs_hz": [round(float(x), 2) for x in freqs], "z_pdn_ohm": [round(float(x), 6) for x in z_mag], "z_pdn_opt_ohm": [round(float(x), 6) for x in z_opt_mag], "z_phase_deg": [round(float(x), 2) for x in np.degrees(np.angle(z_cplx))]},
        })

        if is_analog_exempt:
            drv_desc = ", ".join(
                f"{d['designator']}({d['device']} pins={','.join(d['output_pins'])}"
                f"{', unity-gain buffer' if d.get('unity_gain_buffer') else ''})"
                for d in driver_details
            ) or ",".join(driver_designators)
            cap_summary = (
                f"{len(caps)} cap(s), {nom_uf:.3g} uF nominal ({eff_uf:.3g} uF eff): "
                + ", ".join(f"{c.designator}({c.value_label} {c.package})" for c in caps[:6])
                if caps else "0 direct shunt caps currently attached"
            )
            if driver_class == "opamp_output" and caps:
                f_code = "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK"
                f_sev = "WARNING"
                f_msg = (
                    f"Rail '{r_net}' ({rmodel['vdd_v']:.2f}V) is driven by op-amp output {drv_desc} and is EXEMPT from "
                    f"digital PDN low-ESR MLCC additions (recommended_additions=[]). Directly paralleling low-ESR MLCCs "
                    f"on an op-amp output erodes phase margin and triggers oscillation — existing direct capacitive load "
                    f"already attached: {cap_summary}. Use a series isolation resistor R_iso (10-100 Ω) or in-the-loop "
                    f"compensation instead of adding parallel MLCCs."
                )
            elif driver_class == "opamp_output":
                f_code = "PDN_ANALOG_DRIVER_EXEMPT"
                f_sev = "INFO"
                f_msg = (
                    f"Rail '{r_net}' ({rmodel['vdd_v']:.2f}V) is driven by op-amp output {drv_desc}; exempt from digital "
                    f"PDN MLCC synthesis because directly paralleling low-ESR MLCCs degrades phase margin and can oscillate "
                    f"(existing direct capacitive load: {cap_summary}). Use series R_iso or in-the-loop compensation if filtering is required."
                )
            elif driver_class == "virtual_ground_ref_input":
                f_code = "PDN_ANALOG_DRIVER_EXEMPT"
                f_sev = "INFO"
                targets_str = ", ".join(driver_details[0].get("analog_input_targets", [])[:5]) if driver_details else "op-amp high-Z inputs"
                f_msg = (
                    f"Rail '{r_net}' ({rmodel['vdd_v']:.2f}V) enters via external connector(s) {','.join(driver_designators)} "
                    f"and feeds only analog op-amp high-Z inputs/bias resistors ({targets_str}, < 5 mA DC load); classified as "
                    f"virtual_ground_ref_input and EXEMPT from digital 10 uF low-ESR MLCC additions (recommended_additions=[]) "
                    f"to avoid destabilizing an off-board op-amp virtual-ground buffer (existing caps: {cap_summary})."
                )
            else:
                f_code = "PDN_ANALOG_DRIVER_EXEMPT"
                f_sev = "WARNING" if nom_uf >= 0.1 else "INFO"
                f_msg = (
                    f"Rail '{r_net}' ({rmodel['vdd_v']:.2f}V) is driven by precision voltage reference {drv_desc}; exempt from "
                    f"digital PDN low-ESR MLCC additions (recommended_additions=[]). Precision references have strict capacitive-load "
                    f"ESR stability boundaries and may oscillate with arbitrary low-ESR MLCCs — existing direct capacitive load: "
                    f"{cap_summary}. Verify datasheet stability boundary or isolate with series R_iso / buffer."
                )
            findings.append(PdnImpedanceFinding(
                code=f_code,
                severity=f_sev,
                message=f_msg,
                designators=(driver_designators + [c.designator for c in caps[:4]])[:6],
                net_name=r_net,
                location_mil=caps[0].xy_mil if caps else None,
                metrics={
                    "driver_class": driver_class,
                    "driver_designators": driver_designators,
                    "driver_details": driver_details,
                    "pdn_digital_cap_exempt": True,
                    "existing_cap_count": len(caps),
                    "existing_total_nominal_uf": round(nom_uf, 4),
                    "existing_total_effective_uf": round(eff_uf, 4),
                    "existing_capacitors": [f"{c.designator}({c.value_label} {c.package})" for c in caps],
                    "recommended_mitigation": "Do not add direct low-ESR MLCCs; insert series isolation resistor R_iso or in-the-loop compensation.",
                },
            ))
        elif ex_peaks := [p for p in peaks if p.exceeds_target]:
            wp = ex_peaks[0]
            rec_t = ", ".join(f"{a['quantity']}x {a['value_label']} {a['package']} ({a['lcsc_part']})" for a in opt_raw.get("recommended_additions", [])[:3])
            msg = f"Power rail '{r_net}' ({rmodel['vdd_v']:.2f}V) exhibits a {wp.q_prominence_db:.1f} dB parallel anti-resonance spike at {wp.f_peak_mhz:.2f} MHz reaching {_fmt_z(wp.z_peak_ohm)} (Z_target = {_fmt_z(z_tgt)}) between {wp.culprits[0]} and {wp.culprits[1]}." + (f" Recommended bridge: {rec_t} (-{opt_raw['peak_reduction_db']:.1f} dB)." if rec_t else "")
            findings.append(PdnImpedanceFinding(code="PDN_ANTI_RESONANCE_SPIKE", severity="CRITICAL" if (wp.in_target_band and wp.z_peak_ohm >= z_tgt * 2.0) else "WARNING", message=msg, designators=(rmodel["load_designators"] + [c.designator for c in caps[:4]])[:6], net_name=r_net, location_mil=caps[0].xy_mil if caps else None, metrics={"f_peak_mhz": wp.f_peak_mhz, "z_peak_ohm": wp.z_peak_ohm, "z_target_ohm": round(z_tgt, 4), "q_prominence_db": wp.q_prominence_db, "culprits": wp.culprits, "peak_reduction_db": opt_raw["peak_reduction_db"]}))
        elif not meets_target:
            msg = f"Power rail '{r_net}' ({rmodel['vdd_v']:.2f}V) impedance reaches {_fmt_z(max_z_band)} at {max_z_f_mhz:.1f} MHz, exceeding Z_target = {_fmt_z(z_tgt)} (Delta_I = {rmodel['transient_current_a']:.2f}A, {len(caps)} decoupling cap(s))."
            findings.append(PdnImpedanceFinding(code="PDN_TARGET_IMPEDANCE_EXCEEDED", severity="CRITICAL" if max_z_band >= z_tgt * 2.5 else "WARNING", message=msg, designators=rmodel["load_designators"][:5], net_name=r_net, location_mil=caps[0].xy_mil if caps else None, metrics={"max_z_in_band_ohm": round(max_z_band, 4), "max_z_freq_mhz": round(max_z_f_mhz, 3), "z_target_ohm": round(z_tgt, 4), "capacitor_count": len(caps)}))

    pr = (rail_dicts[0] if power_net.strip() else max(rail_dicts, key=_primary_rail_sort_key)) if rail_dicts else None
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    crit_cnt = sum(1 for f in findings if f.severity == "CRITICAL")
    warn_cnt = sum(1 for f in findings if f.severity == "WARNING")

    empty_vdd = float(vdd_override_v if vdd_override_v is not None else 3.3)
    empty_di = max(float(transient_current_a if transient_current_a is not None else 0.5), 1e-6)
    empty_zt = round(empty_vdd * (float(ripple_tolerance_pct) / 100.0) / empty_di, 5)
    stackup_is_measured = str(ctx.stackup_res.source or "") == "epcb2_layer_phys"
    gnd_plane_is_measured = bool(ctx.gnd_outline_by_layer)
    inferred_cap_cnt = sum(
        1 for r in rail_dicts for c in (r.get("capacitors") or []) if bool(c.get("value_inferred"))
    )
    measured_geo: dict[str, Any] = {
        "copper_layer_count": len(ctx.copper_layers),
        "stackup_source": ctx.stackup_res.source,
        "has_adjacent_gnd_plane_measured": gnd_plane_is_measured,
        "rails_analyzed": len(rail_dicts),
        "primary_capacitor_count": pr["capacitor_count"] if pr else 0,
    }
    exempt_analog_rails = [r["power_net"] for r in rail_dicts if r.get("pdn_digital_cap_exempt")]
    note_parts: list[str] = [override_note] if override_note else []
    if ctx.board_speed_profile == "analog_or_low_speed":
        note_parts.append(
            "No high-speed digital MCU/SoC/FPGA/RF core detected (board_speed_profile='analog_or_low_speed'): "
            "dynamically scaled PDN evaluation bandwidth to <= 5.0 MHz and conservative analog load-step current "
            "(pass transient_current_a / f_max_hz to override)."
        )
    if exempt_analog_rails:
        note_parts.append(
            f"Analog-driver rail(s) {exempt_analog_rails} exempted from direct low-ESR MLCC synthesis to protect phase margin."
        )
    override_note = " ".join(note_parts)

    assumed_params: dict[str, Any] = {
        "board_speed_profile": ctx.board_speed_profile,
        "f_pdn_max_adaptation_note": (
            "Pure analog / LDO / op-amp / low-speed DAC board: scaled f_pdn_max <= 5 MHz (1 MHz for op-amp/vref rails) and conservative transient current."
            if ctx.board_speed_profile == "analog_or_low_speed"
            else "Digital MCU/SoC/RF board: evaluated with standard 100 MHz (or 250 MHz core/DDR) PDN bandwidth."
        ),
        "per_rail_driver_classes": {r["power_net"]: r.get("driver_class", "external_or_unclassified") for r in rail_dicts},
        "exempt_analog_rails": exempt_analog_rails,
        "vdd_source": pr["vdd_source"] if pr else ("override" if vdd_override_v is not None else "default_fallback"),
        "transient_source": pr["transient_source"] if pr else ("override" if transient_current_a is not None else "default_fallback"),
        "per_rail_vdd_sources": {r["power_net"]: r["vdd_source"] for r in rail_dicts},
        "per_rail_transient_sources": {r["power_net"]: r["transient_source"] for r in rail_dicts},
        "inferred_capacitor_values_count": inferred_cap_cnt,
        "ripple_tolerance_pct": float(ripple_tolerance_pct),
        "vrm_model": pr["vrm_model"] if pr else {},
        "ic_die_parasitic_model": {
            "primary_c_die_pf": pr["ic_package_die_capacitance_pf"] if pr else 0.0,
            "note": "Analytical package+die capacitance/ESR/ESL branch coupled to PDN",
        },
        "esl_esr_model": "Package-size ESL + via/spreading loop inductance + frequency-dependent MLCC ESR(f)",
        "plane_perforation_fill_factor": 0.92,
        "dc_bias_derating_enabled": bool(apply_dc_bias_derating),
        "model_boundary": "Lumped RLC + parallel-plane cavity analytical model (10 kHz - 500 MHz); not a 3D full-wave SIwave FEM.",
    }
    if stackup_is_measured:
        measured_geo["stackup_name"] = ctx.stackup_res.stackup.name
        measured_geo["h_plane_mm"] = round(ctx.h_plane_mm, 4)
        assumed_params["estimated_plane_capacitance_pf"] = pr["plane_capacitance_pf"] if pr else 0.0
    else:
        assumed_params["fallback_stackup_name"] = ctx.stackup_res.stackup.name
        assumed_params["fallback_h_plane_mm"] = round(ctx.h_plane_mm, 4)
        assumed_params["estimated_plane_capacitance_pf"] = pr["plane_capacitance_pf"] if pr else 0.0
    if ctx.has_adjacent_gnd_plane and not gnd_plane_is_measured:
        assumed_params["bare_4l_assumed_gnd_plane"] = True

    result: dict[str, Any] = {
        "project_path": str(doc.source_path), "stackup_name": ctx.stackup_res.stackup.name,
        "stackup_source": ctx.stackup_res.source, "stackup_warning": ctx.stackup_res.warning,
        "copper_layer_count": len(ctx.copper_layers), "has_adjacent_gnd_plane": ctx.has_adjacent_gnd_plane,
        "h_plane_mm": round(ctx.h_plane_mm, 4), "f_min_hz": f_lo, "f_max_hz": f_hi_eff, "num_points": n_pts,
        "ripple_tolerance_pct": float(ripple_tolerance_pct), "apply_dc_bias_derating": bool(apply_dc_bias_derating),
        "primary_rail": pr["power_net"] if pr else "", "power_net": pr["power_net"] if pr else power_net,
        "board_speed_profile": ctx.board_speed_profile,
        "driver_class": pr.get("driver_class", "external_or_unclassified") if pr else "external_or_unclassified",
        "pdn_digital_cap_exempt": bool(pr.get("pdn_digital_cap_exempt", False)) if pr else False,
        "vdd_v": pr["vdd_v"] if pr else empty_vdd, "transient_current_a": pr["transient_current_a"] if pr else empty_di,
        "z_target_ohm": pr["z_target_ohm"] if pr else empty_zt, "z_target_mohm": pr["z_target_mohm"] if pr else round(empty_zt * 1e3, 2),
        "override_note": override_note,
        "f_pdn_max_hz": pr["f_pdn_max_hz"] if pr else 100.0e6, "f_pdn_max_mhz": pr["f_pdn_max_mhz"] if pr else 100.0,
        "capacitor_count": pr["capacitor_count"] if pr else 0, "plane_capacitance_pf": pr["plane_capacitance_pf"] if pr else 0.0,
        "total_nominal_capacitance_uf": pr["total_nominal_capacitance_uf"] if pr else 0.0,
        "total_effective_capacitance_uf": pr["total_effective_capacitance_uf"] if pr else 0.0,
        "dc_bias_loss_pct": pr["dc_bias_loss_pct"] if pr else 0.0,
        "max_z_in_band_ohm": pr["max_z_in_band_ohm"] if pr else 0.0, "max_z_freq_mhz": pr["max_z_freq_mhz"] if pr else 0.0,
        "meets_target": pr["meets_target"] if pr else True, "anti_resonance_peaks": pr["anti_resonance_peaks"] if pr else [],
        "capacitors": pr["capacitors"] if pr else [], "vrm_model": pr["vrm_model"] if pr else {},
        "optimization": pr["optimization"] if pr else {}, "frequency_curve": pr["frequency_curve"] if pr else {},
        "rails_analyzed": len(rail_dicts), "passed": all(r["meets_target"] for r in rail_dicts) if rail_dicts else True,
        "critical_count": crit_cnt, "warning_count": warn_cnt, "rails": {r["power_net"]: r for r in rail_dicts},
        "rail_list": rail_dicts, "findings": [f.to_dict() for f in findings], "runtime_ms": round(elapsed_ms, 2),
        "model_transparency": {
            "measured_geometry": measured_geo,
            "assumed_parameters": assumed_params,
            "override_hints": [
                "Pass `vdd_override_v` to override inferred rail voltage.",
                "Pass `transient_current_a` (Delta_I_step in A) to replace heuristic IC load-step current.",
                "Pass `ripple_tolerance_pct` (default 5.0%) to tighten target impedance Z_target.",
            ],
        },
        "html_report_path": None, "png_chart_path": None,
    }

    if output_dir is not None:
        out_root = Path(output_dir)
        out_root.mkdir(parents=True, exist_ok=True)
        html_p, png_p = out_root / "report_pdn_impedance.html", out_root / "pdn_impedance_curve.png"
        render_pdn_svg_html(result, html_p)
        render_pdn_png(result, png_p)
        result["html_report_path"], result["png_chart_path"] = str(html_p.resolve()), str(png_p.resolve())
    return result


def check_pdn_impedance(
    doc: PcbDocument, *, power_net: str = "", ripple_tolerance_pct: float = 5.0,
) -> list[PdnImpedanceFinding]:
    """Preflight-compatible wrapper returning `list[PdnImpedanceFinding]`."""
    res = analyze_pdn_impedance(doc, power_net=power_net, ripple_tolerance_pct=ripple_tolerance_pct)
    return [PdnImpedanceFinding(**f) for f in res["findings"]]
