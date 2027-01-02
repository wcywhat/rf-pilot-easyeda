"""Deterministic Analog Circuit, Resistor Power Derating, RF Cascade & DFM/Testability Auditor.

Implements 4 zero-hallucination physics & manufacturability sign-off suites for EasyEDA `.epcb2`/`.epru`:
1. Item #3 — Board-Wide SMD Resistor 50% Power Derating (`RESISTOR_POWER_DERATING_EXCEEDED`).
2. Item #4 — Analog Circuit 3-Rule Deep Audit (`AC_COUPLING_MISSING_DC_BIAS`,
   `OPAMP_CLASSB_VIRTUAL_GND_DEADBAND`, `UNUSED_OPAMP_PINS_FLOATING`).
3. Item #5 — RF System-Level Cascade Power Budget (`RF_CASCADE_BUDGET_VIOLATION`):
   verified RF stage catalog + exact 50 Ohm ABCD Pi/T resistive attenuator loss from board resistors.
4. Item #6 — DFM Hand-Solder & Board Testability 3-Rule Audit (`SMD_THERMAL_RELIEF_MISSING`,
   `FINE_PITCH_SOLDER_BRIDGE_RISK`, `INTERFACE_POLARITY_SILKSCREEN_MISSING`).
"""

from __future__ import annotations

import logging
import math
import re
from collections import deque
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely.errors import GEOSException
from shapely.geometry.base import BaseGeometry

logger = logging.getLogger(__name__)
from shapely.ops import unary_union
from shapely.prepared import prep
from shapely.strtree import STRtree

from rf_pilot.eprj3.geometry import build_layer_copper_geometry, fill_to_geometry, is_ground_net_name, pad_to_geometry
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from .power_isolation_audit import is_diode_not_rf_sma
from .rf_chain import _build_comp_net_maps, _extract_device_name, _is_rf_connector, discover_rf_chains
from .rlc_audit import (
    classify_component_role,
    format_capacitance,
    format_resistance,
    is_component_dnp,
    parse_capacitance_farad,
    parse_resistance_ohm,
)


@dataclass
class AnalogDfmFinding:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "rlc_power" | "analog_circuit" | "rf_cascade" | "dfm_manufacturability"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


SMD_RESISTOR_RATED_POWER_W: dict[str, float] = {
    "0201": 0.05, "0402": 0.0625, "0603": 0.10, "0805": 0.125,
    "1206": 0.25, "1210": 0.50, "2010": 0.75, "2512": 1.00,
}
_SMD_PACKAGES_ORDERED: tuple[tuple[str, float], ...] = tuple(sorted(SMD_RESISTOR_RATED_POWER_W.items(), key=lambda kv: kv[1]))

_DIGITAL_SIGNAL_TOKENS: frozenset[str] = frozenset({
    "SDA", "SCL", "TX", "RX", "TXD", "RXD", "MOSI", "MISO", "SCLK", "SCK", "CLK",
    "CS", "NSS", "PWM", "SW", "LX", "RST", "NRST", "RESET", "EN", "ENABLE", "GPIO",
    "INT", "IRQ", "DET", "SENSE", "FB", "COMP", "RF", "ANT", "DP", "DM", "CAN",
    "LIN", "AUD", "MIC", "SPK", "TUNE", "VTUNE", "UART", "SPI", "I2C", "SWDIO",
    "SWCLK", "BOOT", "KEY", "BTN", "LED", "SIGNAL", "SIG", "DATA", "SYNC",
})

_CLASSB_OPAMP_RE = re.compile(r"(?<![A-Z])LM(?:321|358|324|258|224|2904|2902)(?![0-9])")
_DUAL_OPAMP_RE = re.compile(
    r"(?<![A-Z])(?:LM358|LM258|LM2904|LMV358|TL072|TL082|TL972|NE5532|NJM4558|RC4558|"
    r"JRC4558|OPA2\d{2,3}|MCP6002|MCP6022|AD8066|AD8606|AD8656|TLV2372|TLV9002|"
    r"TLV9062|GS8552|GS8592|SGM8552|TSV912|LMC6482|TP2272)(?![0-9])"
)
_QUAD_OPAMP_RE = re.compile(
    r"(?<![A-Z])(?:LM324|LM224|LM2902|LMV324|TL074|TL084|OPA4\d{2,3}|MCP6004|"
    r"MCP6024|TLV2374|TLV9004|GS8554|SGM8554|TSV914)(?![0-9])"
)
_ANALOG_IC_HINT_RE = re.compile(
    r"(?<![A-Z])(?:LM321|LM358|LM324|LM258|LM224|LM2904|LM2902|LMV321|LMV358|LMV324|"
    r"LM393|LM339|LM311|TL07|TL08|TL97|NE5532|OPA\d|OP07|OP27|MCP60|AD80|AD86|AD62|"
    r"TLV23|TLV35|TLV90|GS85|SGM85|TSV91|LMC64|THS\d|LMH6|ADS1[12]|MCP3[24]|INA[123]|"
    r"MAX4\d{2})|运放|运算放大器|比较器|模数转换"
)
_SHUNT_REF_RE = re.compile(r"(?<![A-Z])(?:TL431|LM4040|LT1009|LM385|REF[1235]\d|ADR[345]\d|MAX6\d{3})")
_OUT_PIN_RE = re.compile(r"^(?:(?:V?OUT|O)([1-4A-D])?|([1-4A-D])V?OUT)$")
_INP_PIN_RE = re.compile(r"^(?:(?:\+IN|IN\+|INP)([1-4A-D])?|V?IN([1-4A-D])(?:\+|P)|([1-4A-D])(?:\+IN|IN\+|INP))$")
_INM_PIN_RE = re.compile(r"^(?:(?:-IN|IN-|INN)([1-4A-D])?|V?IN([1-4A-D])(?:-|N)|([1-4A-D])(?:-IN|IN-|INN))$")
_VGND_NET_TOKENS = ("VREF", "VGND", "VMID", "MID_RAIL", "2V5", "2.5V", "1V65", "1.65V", "HALF", "BIAS", "VCOM")
_AUDIO_NET_TOKENS = ("AUDIO", "AUD_", "_AUD", "SPK", "LINE_OUT", "LINEOUT", "AOUT", "AC_OUT", "HP_OUT")

# Verified RF Stage Parameter Catalog (typical datasheet specifications)
RF_STAGE_CATALOG: list[dict[str, Any]] = [
    {"family": "MAX2750/2751/2752", "patterns": ("MAX2750", "MAX2751", "MAX2752"), "stage_type": "source", "p_out_dbm": -3.0},
    {"family": "ADF4351/4350", "patterns": ("ADF4351", "ADF4350"), "stage_type": "source", "p_out_dbm": 5.0},
    {"family": "SI5351", "patterns": ("SI5351",), "stage_type": "source", "p_out_dbm": 10.0},
    {"family": "AD9833", "patterns": ("AD9833",), "stage_type": "source", "p_out_dbm": -4.0},
    {"family": "ERA-3+", "patterns": ("ERA-3SM", "ERA-3+", "ERA-3"), "stage_type": "amplifier", "gain_db": 21.0, "op1db_dbm": 12.5, "ip1db_dbm": -7.5, "i_bias_ma": 35.0},
    {"family": "SPF5189Z", "patterns": ("SPF5189",), "stage_type": "amplifier", "gain_db": 18.5, "op1db_dbm": 22.5, "ip1db_dbm": 5.0, "i_bias_ma": 90.0},
    {"family": "MAR-6+", "patterns": ("MAR-6SM", "MAR-6+", "MAR-6"), "stage_type": "amplifier", "gain_db": 20.0, "op1db_dbm": 3.5, "ip1db_dbm": -15.5, "i_bias_ma": 16.0},
    {"family": "BGA2817", "patterns": ("BGA2817",), "stage_type": "amplifier", "gain_db": 24.5, "op1db_dbm": 1.5, "ip1db_dbm": -22.0, "i_bias_ma": 12.5},
    {"family": "BGA2869", "patterns": ("BGA2869",), "stage_type": "amplifier", "gain_db": 25.0, "op1db_dbm": -3.0, "ip1db_dbm": -27.0, "i_bias_ma": 20.0},
    {"family": "PGA-103+", "patterns": ("PGA-103", "PGA103"), "stage_type": "amplifier", "gain_db": 21.0, "op1db_dbm": 22.0, "ip1db_dbm": 2.0, "i_bias_ma": 97.0},
    {"family": "GALI-39+", "patterns": ("GALI-39", "GALI39"), "stage_type": "amplifier", "gain_db": 22.5, "op1db_dbm": 14.5, "ip1db_dbm": -7.0, "i_bias_ma": 65.0},
    {"family": "SBB5089Z", "patterns": ("SBB5089",), "stage_type": "amplifier", "gain_db": 20.0, "op1db_dbm": 20.5, "ip1db_dbm": 1.5, "i_bias_ma": 75.0},
    {"family": "ADE-3G+", "patterns": ("ADE-3G",), "stage_type": "mixer", "lo_nom_dbm": 7.0, "lo_min_dbm": 4.0, "lo_max_dbm": 10.0, "conv_loss_db": 6.5, "rf_ip1db_dbm": 1.0},
    {"family": "ADE-25MH+", "patterns": ("ADE-25MH",), "stage_type": "mixer", "lo_nom_dbm": 13.0, "lo_min_dbm": 10.0, "lo_max_dbm": 16.0, "conv_loss_db": 7.0, "rf_ip1db_dbm": 9.0},
    {"family": "ADE-25+", "patterns": ("ADE-25",), "stage_type": "mixer", "lo_nom_dbm": 7.0, "lo_min_dbm": 4.0, "lo_max_dbm": 10.0, "conv_loss_db": 7.0, "rf_ip1db_dbm": 1.0},
    {"family": "ADE-1+", "patterns": ("ADE-1+", "ADE-1"), "stage_type": "mixer", "lo_nom_dbm": 7.0, "lo_min_dbm": 4.0, "lo_max_dbm": 10.0, "conv_loss_db": 5.0, "rf_ip1db_dbm": 1.0},
    {"family": "RMS-1", "patterns": ("RMS-1",), "stage_type": "mixer", "lo_nom_dbm": 7.0, "lo_min_dbm": 4.0, "lo_max_dbm": 10.0, "conv_loss_db": 6.0, "rf_ip1db_dbm": 1.0},
    {"family": "IAM-81008", "patterns": ("IAM-81008", "IAM81008"), "stage_type": "mixer", "lo_nom_dbm": 0.0, "lo_min_dbm": -5.0, "lo_max_dbm": 5.0, "conv_loss_db": -10.0, "rf_ip1db_dbm": -5.0},
]

_CHIP_ATTEN_RE = re.compile(r"(?<![A-Z])(?:PAT|GAT|LAT|VAT|HAT)-?(\d{1,2}(?:\.\d+)?)\+?(?![0-9])")
_HMC_ATTEN_RE = re.compile(r"(?<![A-Z])HMC(?:273|307|424|470|472|542|624|802)")
_RF_FILTER_RE = re.compile(r"(?<![A-Z])(?:SAW|BPF|LPF|HPF|LFCN|BFCN|B39\d{2}|SF2\d{3}|TA0\d{3}|FILTER)")
_POWER_SILK_KW = ("+", "-", "5V", "12V", "24V", "3V3", "3.3V", "2.5V", "2V5", "1V8", "VIN", "VOUT", "VCC", "VDD", "VBUS", "GND", "PWR", "POWER", "BAT", "DC", "电源", "供电")
_RF_SILK_KW = ("RF", "ANT", "IN", "OUT", "INPUT", "OUTPUT", "LO", "IF", "SMA", "TX", "RX", "50", "VCO", "SIG", "CLK", "射频", "天线", "输入", "输出", "混频")
_HEADER_SILK_KW = _POWER_SILK_KW + _RF_SILK_KW + ("SDA", "SCL", "MOSI", "MISO", "SCK", "CS", "SWD", "DIO", "RST", "EN", "IO", "GPIO", "ADC", "DAC", "PWM", "UART", "SPI", "I2C", "CAN", "JTAG", "CH", "PIN")
_SELF_KEYED_CONN_KW = ("SIM", "TF_CARD", "SD_CARD", "MICROSD", "HDMI", "RJ45", "PCIE", "DIMM", "SODIMM", "SATA", "M.2", "NGFF", "FPC", "FFC", "USB", "TYPE-C", "TYPE_C")
_CHIP_ANTENNA_KW = ("CHIP_ANTENNA", "CHIP_ANT", "CERAMIC_ANT", "PCB_ANT", "ANT_2G4_CHIP", "ANT_CHIP")


# ---------------------------------------------------------------------------
# Shared Helpers
# ---------------------------------------------------------------------------
def _comp_text_upper(comp: ComponentPrimitive) -> str:
    parts = [_extract_device_name(comp)] + [str(comp.attrs.get(k) or "") for k in ("Value", "LCSC Part Name", "Manufacturer Part", "FootprintName")]
    if isinstance(comp.attrs.get("DeviceTags"), list):
        parts.extend(str(t) for t in comp.attrs["DeviceTags"])
    return " ".join(p for p in parts if p and not p.startswith("={")).upper()


def _classify_role(doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]]) -> str:
    """Wrap `classify_component_role` with safe fallback for non-numeric passive designators (`R_BIAS`, `C_IN`, etc.)."""
    role = classify_component_role(doc, cid, comp_pins)
    if role == "connector" and is_diode_not_rf_sma(doc.components[cid], pad_count=len(comp_pins.get(cid, {})) or None, pin_nets=comp_pins.get(cid)):
        return "diode"
    if role != "other":
        return role
    comp = doc.components[cid]
    u_des, text = (comp.designator or "").strip().upper(), _comp_text_upper(comp)
    if u_des.startswith("R_") or re.search(r"(?<![A-Z])(?:RES[_-]|R(?:0201|0402|0603|0805|1206|1210|2010|2512))", text):
        return "resistor"
    if u_des.startswith("C_") or re.search(r"(?<![A-Z])(?:CAP[_-]|C(?:0201|0402|0603|0805|1206|1210))", text):
        return "capacitor"
    if u_des.startswith("L_") or re.search(r"(?<![A-Z])(?:IND[_-]|L(?:0402|0603|0805))", text):
        return "inductor"
    return role


def _build_pad_to_comp(doc: PcbDocument) -> tuple[dict[str, str], dict[str, list[PadPrimitive]]]:
    """Map pad.id -> comp.id and comp.id -> list[PadPrimitive] without circular imports."""
    pad_to_comp: dict[str, str] = {}
    comp_pads: dict[str, list[PadPrimitive]] = {}
    if not doc.pads or not doc.components:
        return pad_to_comp, comp_pads

    comp_set = set(doc.components.keys())
    comp_lens = sorted({len(cid) for cid in comp_set if cid}, reverse=True)
    grid: dict[tuple[int, int], list[tuple[str, float, float]]] | None = None
    for pid, pad in doc.pads.items():
        matched, plen = None, len(pid)
        for clen in comp_lens:
            if plen > clen and (cand := pid[:clen]) in comp_set and not (cand[-1].isdigit() and pid[clen].isdigit()):
                matched = cand
                break
        if matched is None:
            if grid is None:
                grid = {}
                for cid, comp in doc.components.items():
                    grid.setdefault((int(math.floor(comp.x / 60.0)), int(math.floor(comp.y / 60.0))), []).append((cid, comp.x, comp.y))
            best_d, pgx, pgy = 60.0, int(math.floor(pad.center_x / 60.0)), int(math.floor(pad.center_y / 60.0))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for cid, cx, cy in grid.get((pgx + dx, pgy + dy), ()):
                        d = math.hypot(pad.center_x - cx, pad.center_y - cy)
                        if d < best_d:
                            best_d, matched = d, cid
        if matched is not None:
            pad_to_comp[pid] = matched
            comp_pads.setdefault(matched, []).append(pad)
    return pad_to_comp, comp_pads


def _infer_signed_dc_rail_voltage(net_name: str) -> tuple[float | None, bool]:
    """Return `(voltage_v, is_explicit)` for deterministic DC power/ground rails, else `(None, False)`."""
    u = (net_name or "").strip().upper()
    if not u:
        return None, False
    if is_ground_net_name(u):
        return 0.0, True
    if any(tok in _DIGITAL_SIGNAL_TOKENS for tok in re.split(r"[^A-Z0-9]+", u) if tok):
        return None, False
    if (m := re.search(r"(?<![A-Z0-9])-(\d{1,2})V(\d)(?![0-9])", u)):
        return -float(f"{m.group(1)}.{m.group(2)}"), True
    for pat in (r"(?<![A-Z0-9])-(\d{1,2}(?:\.\d+)?)\s*V(?:DC|EE|SS|OUT|IN|_|$)", r"(?:^|_)(?:N|NEG_?|VEE_?)-?(\d{1,2}(?:\.\d+)?)V(?:DC|OUT|_|$)"):
        if (m := re.search(pat, u)) and 0.6 <= float(m.group(1)) <= 48.0:
            return -float(m.group(1)), True
    if is_positive_power_rail(u) or re.match(r"^\+?\d{1,2}(?:\.\d+)?V(?:OUT|IN|DC|REF|_|$)", u):
        v = infer_rail_nominal_voltage(u)
        if v is not None:
            return v, bool(re.search(r"\d", u)) or ("VBUS" in u) or ("VBAT" in u)
    return None, False


def _is_dc_rail_or_vref_net(net_name: str) -> bool:
    u = (net_name or "").strip().upper()
    return bool(u) and (
        is_ground_net_name(u)
        or _infer_signed_dc_rail_voltage(u)[0] is not None
        or any(tok in u for tok in ("VREF", "VMID", "VGND", "VBIAS", "AVDD", "DVDD", "VCC", "VDD", "VEE"))
    )


# ---------------------------------------------------------------------------
# Item #3: Board-Wide SMD Resistor 50% Power Derating Audit
# ---------------------------------------------------------------------------
def _detect_smd_resistor_package(comp: ComponentPrimitive, comp_pads: list[PadPrimitive]) -> str | None:
    fp = str(comp.attrs.get("FootprintName") or "").upper()
    if any(k in fp for k in ("-TH", "_TH", "AXIAL", "DIP", "3296", "3362", "POT", "TRIM")) or (comp_pads and all(p.hole is not None for p in comp_pads)):
        return None
    for src in (fp, str(comp.attrs.get("Package") or "").upper(), _extract_device_name(comp).upper(), str(comp.attrs.get("LCSC Part Name") or "").upper()):
        if src and (m := re.search(r"(?<![0-9])(0201|0402|0603|0805|1206|1210|2010|2512)(?![0-9])", src)):
            return m.group(1)
    return None


def _parse_explicit_power_watts(comp: ComponentPrimitive) -> float | None:
    for key in ("Power(Watts)", "Power", "Rated Power"):
        s = str(comp.attrs.get(key) or "").strip()
        if not s or s.startswith("={"):
            continue
        if (m := re.search(r"(\d+(?:\.\d+)?)\s*/\s*(\d+(?:\.\d+)?)\s*W\b", s, flags=re.IGNORECASE)) and float(m.group(2)) > 0:
            return float(m.group(1)) / float(m.group(2))
        if (m := re.search(r"(\d+(?:\.\d+)?)\s*mW\b", s, flags=re.IGNORECASE)):
            return float(m.group(1)) * 1e-3
        if (m := re.search(r"(\d+(?:\.\d+)?)\s*W\b", s, flags=re.IGNORECASE)):
            return float(m.group(1))
    return None


def _recommend_min_smd_package(power_w: float) -> str:
    return next((pkg for pkg, rw in _SMD_PACKAGES_ORDERED if 0.5 * rw >= power_w), "2512+ / through-hole power resistor")


def _is_low_z_active_pin(pin_name: str, role: str) -> bool:
    if role in ("capacitor", "testpoint_or_jumper"):
        return False
    u = re.sub(r"[\s_+\-]", "", pin_name.strip().upper())
    if role in ("ldo", "dcdc"):
        return u not in ("FB", "ADJ", "EN", "SHDN", "SS", "COMP", "SYNC", "PG", "PGOOD")
    if not u:
        return role in ("ic", "transistor")
    high_z = ("IN", "FB", "ADJ", "VREF", "EN", "SHDN", "RST", "ADC", "AIN", "SENSE", "COMP", "GATE", "NC")
    return not ("OUT" not in u and any(u == h or u.startswith(h) or u.endswith(h) for h in high_z))


def _infer_mmic_bias_drop(doc: PcbDocument, r_cid: str, r_ohm: float, n1: str, n2: str, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]) -> tuple[float, dict[str, Any]] | None:
    """Estimate voltage drop I_bias*R across a series RF MMIC bias resistor (0-2 choke hops to known MMIC)."""
    if is_ground_net_name(n1) or is_ground_net_name(n2) or r_ohm > 1000.0:
        return None
    for mmic_side, sup_side in ((n1, n2), (n2, n1)):
        if _infer_signed_dc_rail_voltage(sup_side)[0] is None and not any(
            sc != r_cid and (scomp := doc.components.get(sc)) is not None and not is_component_dnp(scomp) and (roles.get(sc) in ("ldo", "dcdc") or (roles.get(sc) == "connector" and not _is_rf_connector(scomp, _extract_device_name(scomp))) or (roles.get(sc) == "capacitor" and (parse_capacitance_farad(scomp) or 0.0) >= 1e-9 and any(is_ground_net_name(pn) for pn in comp_pins.get(sc, {}).values())))
            for sc in net_to_comps.get(sup_side, set())
        ):
            continue
        q, seen = deque([(mmic_side, 0)]), {mmic_side, sup_side}
        while q:
            cur, depth = q.popleft()
            for oc in sorted(net_to_comps.get(cur, set())):
                if oc == r_cid or (ocomp := doc.components.get(oc)) is None or is_component_dnp(ocomp):
                    continue
                if (spec := _match_rf_stage_spec(ocomp)) and (i_ma := spec.get("i_bias_ma")):
                    pnames = [str(doc.component_pin_meta.get(oc, {}).get(pn, {}).get("name") or "").upper() for pn, pnet in comp_pins.get(oc, {}).items() if pnet == cur]
                    if pnames and all("IN" in p and not any(k in p for k in ("OUT", "DC", "VCC", "VDD", "BIAS")) for p in pnames):
                        continue
                    if 0.05 <= (dv := (float(i_ma) * 1e-3) * r_ohm) <= 24.0:
                        return dv, {"mmic_designator": doc.components[oc].designator or oc, "mmic_family": spec["family"], "assumed_i_bias_ma": float(i_ma), "model_transparency": {"i_bias_source": "typical_datasheet_spec", "mmic_family": spec["family"], "i_bias_ma": float(i_ma)}}
                if depth < 2 and roles.get(oc) in ("inductor", "ferrite_bead"):
                    for nxt in [x for x in comp_pins.get(oc, {}).values() if x and x not in seen and not is_ground_net_name(x)]:
                        seen.add(nxt)
                        q.append((nxt, depth + 1))
    return None


def check_resistor_power_derating(doc: PcbDocument) -> list[AnalogDfmFinding]:
    """Audit all non-DNP SMD resistors against a strict 50% steady-state power derating ceiling."""
    findings: list[AnalogDfmFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    _, comp_pads_map = _build_pad_to_comp(doc)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}

    all_r_info: dict[str, tuple[float, str, str]] = {}
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or roles[cid] != "resistor":
            continue
        r_ohm = parse_resistance_ohm(comp)
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})
        if r_ohm is not None and r_ohm >= 0.05 and len(nets) == 2:
            all_r_info[cid] = (r_ohm, nets[0], nets[1])

    net_dc_v = {net: _infer_signed_dc_rail_voltage(net) for net in net_to_comps}

    # Exact 1-node KCL for isolated resistive divider nodes: V_mid = sum(V_k / R_k) / sum(1 / R_k)
    divider_node_v: dict[str, tuple[float, bool]] = {}
    for net, cids in net_to_comps.items():
        if net_dc_v.get(net, (None, False))[0] is not None:
            continue
        branches: list[tuple[float, float, bool]] = []
        ok_node = True
        for cid in cids:
            role = roles.get(cid, "other")
            if cid in all_r_info:
                rv, na, nb = all_r_info[cid]
                vo, expo = net_dc_v.get(nb if na == net else na, (None, False))
                if vo is None:
                    ok_node = False
                    break
                branches.append((rv, vo, expo))
            elif role in ("capacitor", "testpoint_or_jumper"):
                continue
            elif role in ("ic", "ldo", "dcdc"):
                pmeta = doc.component_pin_meta.get(cid, {})
                if any(_is_low_z_active_pin(str(pmeta.get(pn, {}).get("name") or ""), role) for pn, pnet in comp_pins.get(cid, {}).items() if pnet == net):
                    ok_node = False
                    break
            else:
                ok_node = False
                break
        if ok_node and len(branches) >= 2 and len({round(b[1], 4) for b in branches}) >= 2:
            g_sum = sum(1.0 / b[0] for b in branches)
            divider_node_v[net] = (sum(b[1] / b[0] for b in branches) / g_sum, all(b[2] for b in branches))

    for cid, (r_ohm, n1, n2) in sorted(all_r_info.items(), key=lambda kv: doc.components[kv[0]].designator):
        comp = doc.components[cid]
        pkg = _detect_smd_resistor_package(comp, comp_pads_map.get(cid, []))
        exp_pwr = _parse_explicit_power_watts(comp)
        if exp_pwr is not None and exp_pwr > 0.0:
            rated_w, pkg_label = exp_pwr, pkg or "SMD(custom)"
        elif pkg is not None:
            rated_w, pkg_label = SMD_RESISTOR_RATED_POWER_W[pkg], pkg
        else:
            continue

        v1, exp1 = net_dc_v.get(n1, (None, False))
        v2, exp2 = net_dc_v.get(n2, (None, False))
        dv, topology, is_confirmed, extra = None, "", False, {}

        if v1 is not None and v2 is not None:
            # Never manufacture a differential voltage between two non-ground rails unless BOTH rail names encode explicit voltages.
            if (v1 != 0.0 and v2 != 0.0) and not (exp1 and exp2):
                dv = None
            else:
                dv, topology, is_confirmed = abs(v1 - v2), "rail_to_rail", (exp1 and exp2)
        elif (v1 is not None and n2 in divider_node_v) or (v2 is not None and n1 in divider_node_v):
            v_known, exp_k, vm, exp_m = (v1, exp1, *divider_node_v[n2]) if v1 is not None else (v2, exp2, *divider_node_v[n1])
            assert v_known is not None
            dv, topology, is_confirmed = abs(v_known - vm), "resistive_divider", (exp_k and exp_m)
        elif (v1 is not None) ^ (v2 is not None):
            v_rail, mid_net = (v1, n2) if v1 is not None else (v2, n1)
            mid_comps = [c for c in net_to_comps.get(mid_net, set()) if c != cid and not is_component_dnp(doc.components[c])]
            if len(mid_comps) == 1 and roles.get(mid_comps[0]) == "led":
                led_cid = mid_comps[0]
                led_nets = [n for n in comp_pins.get(led_cid, {}).values() if n and n != mid_net]
                if len(led_nets) == 1:
                    v_other, _ = net_dc_v.get(led_nets[0], (None, False))
                    if v_other is not None and v_rail is not None and abs(v_rail - v_other) > 2.0:
                        dv, topology, is_confirmed = abs(v_rail - v_other) - 2.0, "led_series", False
                        extra = {"led_designator": doc.components[led_cid].designator, "led_vf_assumed_v": 2.0}
        if dv is None and (mmic_res := _infer_mmic_bias_drop(doc, cid, r_ohm, n1, n2, comp_pins, net_to_comps, roles)) is not None:
            dv, extra = mmic_res
            topology, is_confirmed = "mmic_bias_resistor", False

        if dv is None or dv <= 1e-6:
            continue
        power_w, derated_w = (dv * dv) / r_ohm, 0.5 * rated_w
        if power_w <= derated_w:
            continue

        severity = "CRITICAL" if power_w > rated_w else "WARNING"
        rec_pkg, ratio_pct, des = _recommend_min_smd_package(power_w), (power_w / rated_w) * 100.0, comp.designator or cid
        status_cn = f"超过额定功率 ({power_w * 1e3:.1f} mW > {rated_w * 1e3:.1f} mW，有烧毁风险)" if severity == "CRITICAL" else f"超过 50% 降额红线 ({power_w * 1e3:.1f} mW > {derated_w * 1e3:.1f} mW)"
        findings.append(
            AnalogDfmFinding(
                code="RESISTOR_POWER_DERATING_EXCEEDED", severity=severity,
                confidence="CONFIRMED" if is_confirmed else "NEEDS_MANUAL_CHECK", category="rlc_power",
                message=f"贴片电阻 {des} ({format_resistance(r_ohm)}, 封装 {pkg_label}, 额定 {rated_w * 1e3:.1f} mW) 跨接 {n1} ↔ {n2} (压降 {dv:.2f} V)，功耗 {power_w * 1e3:.1f} mW ({ratio_pct:.0f}% 额定)，{status_cn}；建议升级至至少 {rec_pkg}",
                designators=[des], net_name=n1 if not is_ground_net_name(n1) else n2,
                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                metrics={
                    "resistance_ohm": round(r_ohm, 4), "package": pkg_label, "rated_power_w": round(rated_w, 5),
                    "derated_limit_w": round(derated_w, 5), "estimated_voltage_drop_v": round(dv, 3),
                    "estimated_power_w": round(power_w, 5), "power_ratio_pct": round(ratio_pct, 1),
                    "topology": topology, "recommended_min_package": rec_pkg, "nets": [n1, n2], **extra,
                },
            )
        )
    return findings


# ---------------------------------------------------------------------------
# Item #4: Analog Circuit 3-Rule Deep Audit
# ---------------------------------------------------------------------------
def _extract_opamp_channels(
    doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]], comp_pads: list[PadPrimitive]
) -> tuple[list[dict[str, str]], bool]:
    pmeta = doc.component_pin_meta.get(cid, {})
    if pmeta:
        ch_buckets: dict[str, dict[str, str]] = {}
        for pnum, info in pmeta.items():
            compact = re.sub(r"[\s_]", "", str(info.get("name") or "").strip().upper())
            if not compact:
                continue
            for key, rx in (("out", _OUT_PIN_RE), ("inp", _INP_PIN_RE), ("inm", _INM_PIN_RE)):
                if (m := rx.match(compact)):
                    ch = next((g for g in m.groups() if g), "1")
                    ch_buckets.setdefault(ch, {})[key] = pnum
                    break
        channels = [{"label": f"CH{k}", "out": v["out"], "inm": v["inm"], "inp": v["inp"]} for k, v in sorted(ch_buckets.items()) if {"out", "inm", "inp"} <= v.keys()]
        if channels:
            return channels, True

    text = _comp_text_upper(doc.components[cid])
    pin_cnt = max(len(comp_pads), len(pmeta), len(comp_pins.get(cid, {})))
    if _DUAL_OPAMP_RE.search(text) and pin_cnt == 8:
        return [{"label": "CHA", "out": "1", "inm": "2", "inp": "3"}, {"label": "CHB", "out": "7", "inm": "6", "inp": "5"}], False
    if _QUAD_OPAMP_RE.search(text) and pin_cnt == 14:
        return [
            {"label": "CH1", "out": "1", "inm": "2", "inp": "3"}, {"label": "CH2", "out": "7", "inm": "6", "inp": "5"},
            {"label": "CH3", "out": "8", "inm": "9", "inp": "10"}, {"label": "CH4", "out": "14", "inm": "13", "inp": "12"},
        ], False
    if re.search(r"(?<![A-Z])LM321(?![0-9])", text) and pin_cnt == 5:
        return [{"label": "CH1", "out": "4", "inm": "3", "inp": "1"}], False
    return [], False


def _is_analog_high_z_input_pin(pin_name: str, comp_text: str, role: str) -> bool:
    if role in ("ldo", "dcdc", "connector", "switch", "testpoint_or_jumper"):
        return False
    u = re.sub(r"[\s_]", "", pin_name.strip().upper())
    if not u or "OUT" in u:
        return False
    if re.fullmatch(r"(?:[+-]?IN[1-4A-D]?[+-]?|[1-4A-D]?IN[+-]|IN[PN][1-4A-D]?)", u):
        return bool(_ANALOG_IC_HINT_RE.search(comp_text)) or ("+" in u or "-" in u)
    return bool(re.fullmatch(r"(?:AIN\d*|ADC\d*|ADCIN\d*|VIN[+-PN])", u)) or (u == "VIN" and bool(_ANALOG_IC_HINT_RE.search(comp_text)))


def _node_has_dc_bias_path(
    doc: PcbDocument, start_net: str, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str], max_hops: int = 4
) -> bool:
    """BFS over DC-conductive elements (R/L/FB/D, never C) to detect any DC bias reference."""
    visited: set[str] = {start_net}
    queue: deque[tuple[str, int]] = deque([(start_net, 0)])
    while queue:
        net, depth = queue.popleft()
        if _is_dc_rail_or_vref_net(net):
            return True
        for cid in net_to_comps.get(net, set()):
            comp = doc.components.get(cid)
            if comp is None or is_component_dnp(comp):
                continue
            role = roles.get(cid, "other")
            if role == "capacitor":
                continue
            pmap = comp_pins.get(cid, {})
            if role in ("resistor", "inductor", "ferrite_bead", "diode"):
                if depth < max_hops:
                    for nxt in pmap.values():
                        if nxt and nxt not in visited:
                            visited.add(nxt)
                            queue.append((nxt, depth + 1))
            elif role in ("ldo", "dcdc", "transistor"):
                return True
            elif role == "ic":
                pmeta, ctext = doc.component_pin_meta.get(cid, {}), _comp_text_upper(comp)
                for pnum, pnet in pmap.items():
                    if pnet != net:
                        continue
                    pname = str(pmeta.get(pnum, {}).get("name") or "")
                    if not pname:
                        if not _ANALOG_IC_HINT_RE.search(ctext):
                            return True
                    elif not _is_analog_high_z_input_pin(pname, ctext, role) and pname.strip().upper() not in ("NC", "N/C", "DNC"):
                        return True
    return False


def _find_opamp_supply_nets(doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]], comp_pads: list[PadPrimitive]) -> tuple[str, str]:
    pmeta, pmap = doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {})
    v_plus, v_minus = "", ""
    for pnum, info in pmeta.items():
        pname = re.sub(r"[\s_]", "", str(info.get("name") or "").upper())
        if pname in ("V+", "VCC+", "VDD+", "VCC", "VDD", "VS+", "VPOS"):
            v_plus = pmap.get(pnum, "")
        elif pname in ("V-", "VCC-", "VDD-", "VEE", "VSS", "GND", "VS-", "VNEG"):
            v_minus = pmap.get(pnum, "")
    if not v_minus:
        text, pin_cnt = _comp_text_upper(doc.components[cid]), max(len(comp_pads), len(pmeta), len(pmap))
        if re.search(r"(?<![A-Z])LM321(?![0-9])", text) and pin_cnt == 5:
            return v_plus or pmap.get("5", ""), pmap.get("2", "")
        if _DUAL_OPAMP_RE.search(text) and pin_cnt == 8:
            return v_plus or pmap.get("8", ""), pmap.get("4", "")
        if _QUAD_OPAMP_RE.search(text) and pin_cnt == 14:
            return v_plus or pmap.get("4", ""), pmap.get("11", "")
    return v_plus, v_minus


def check_analog_circuit_hazards(doc: PcbDocument) -> list[AnalogDfmFinding]:
    """Run the 3-rule analog circuit deep audit: AC bias, Class-B virtual GND deadband, unused op-amp channels."""
    findings: list[AnalogDfmFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    _, comp_pads_map = _build_pad_to_comp(doc)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}
    hf_rf_nets = {str(n.get("net_name") or "") for ch in discover_rf_chains(doc).get("chains", []) if ch.get("chain_category") == "rf_high_freq" for n in ch.get("nets", [])}
    net_pin_count: dict[str, int] = {}
    for pmap in comp_pins.values():
        for pnet in pmap.values():
            if pnet:
                net_pin_count[pnet] = net_pin_count.get(pnet, 0) + 1

    # Rule 4.1: AC_COUPLING_MISSING_DC_BIAS
    flagged_bias: set[tuple[str, str]] = set()
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator):
        if is_component_dnp(comp) or roles[cid] != "capacitor":
            continue
        c_val = parse_capacitance_farad(comp)
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})
        if c_val is None or not (1e-9 <= c_val <= 100e-6) or len(nets) != 2 or any(_is_dc_rail_or_vref_net(n) for n in nets) or all(n in hf_rf_nets for n in nets):
            continue
        for side_net in nets:
            targets: list[tuple[str, str, bool]] = []
            for ic_cid in sorted(net_to_comps.get(side_net, set())):
                if ic_cid == cid or roles.get(ic_cid) != "ic" or is_component_dnp(doc.components[ic_cid]):
                    continue
                ic_comp, pmeta, pmap = doc.components[ic_cid], doc.component_pin_meta.get(ic_cid, {}), comp_pins.get(ic_cid, {})
                ic_text = _comp_text_upper(ic_comp)
                if pmeta:
                    for pn, pnet in pmap.items():
                        if pnet == side_net and _is_analog_high_z_input_pin(str(pmeta.get(pn, {}).get("name") or ""), ic_text, "ic"):
                            targets.append((ic_comp.designator or ic_cid, f"{pn}({pmeta[pn].get('name')})", True))
                else:
                    for ch in _extract_opamp_channels(doc, ic_cid, comp_pins, comp_pads_map.get(ic_cid, []))[0]:
                        for key, lbl in (("inp", "+IN"), ("inm", "-IN")):
                            if pmap.get(ch[key]) == side_net:
                                targets.append((ic_comp.designator or ic_cid, f"{ch[key]}({lbl})", False))
            dedup = (comp.designator or cid, side_net)
            if not targets or dedup in flagged_bias or _node_has_dc_bias_path(doc, side_net, comp_pins, net_to_comps, roles):
                continue
            flagged_bias.add(dedup)
            confirmed = any(t[2] for t in targets)
            pin_desc = ", ".join(f"{t[0]}.{t[1]}" for t in targets)
            findings.append(
                AnalogDfmFinding(
                    code="AC_COUPLING_MISSING_DC_BIAS", severity="CRITICAL" if confirmed else "WARNING",
                    confidence="CONFIRMED" if confirmed else "NEEDS_MANUAL_CHECK", category="analog_circuit",
                    message=f"交流耦合电容 {comp.designator} ({format_capacitance(c_val)}) 节点 {side_net} 直连高阻模拟输入 {pin_desc} 但缺失直流偏置通路；建议在 {side_net} 增加偏置电阻至 VREF/MID_RAIL 或 GND",
                    designators=[comp.designator or cid] + sorted({t[0] for t in targets}), net_name=side_net,
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"capacitor": comp.designator or cid, "capacitance_f": c_val, "target_input_pins": [f"{t[0]}.{t[1]}" for t in targets]},
                )
            )

    # Rule 4.2 (Class-B virtual GND deadband) & Rule 4.3 (Unused op-amp pins floating)
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator):
        if is_component_dnp(comp) or roles[cid] != "ic":
            continue
        ctext = _comp_text_upper(comp)
        is_classb, is_dual, is_quad = bool(_CLASSB_OPAMP_RE.search(ctext)), bool(_DUAL_OPAMP_RE.search(ctext)), bool(_QUAD_OPAMP_RE.search(ctext))
        if not (is_classb or is_dual or is_quad):
            continue
        channels, from_meta = _extract_opamp_channels(doc, cid, comp_pins, comp_pads_map.get(cid, []))
        if not channels:
            continue
        pmap = comp_pins.get(cid, {})
        v_plus, v_minus = _find_opamp_supply_nets(doc, cid, comp_pins, comp_pads_map.get(cid, []))
        is_single = is_ground_net_name(v_minus) and not (v_plus and (_infer_signed_dc_rail_voltage(v_plus)[0] or 0.0) < 0.0)
        des, dev_name = comp.designator or cid, _extract_device_name(comp)

        if is_classb and is_single:
            for ch in channels:
                n_out, n_inm, n_inp = pmap.get(ch["out"], ""), pmap.get(ch["inm"], ""), pmap.get(ch["inp"], "")
                if not n_out:
                    continue
                is_vgnd = any(t in n_out.upper() for t in _VGND_NET_TOKENS)
                is_audio = any(t in n_out.upper() for t in _AUDIO_NET_TOKENS)
                is_follower, inp_mid = bool(n_inm) and (n_out == n_inm), False
                if is_follower and n_inp:
                    if any(t in n_inp.upper() for t in _VGND_NET_TOKENS):
                        inp_mid = True
                    else:
                        has_rv, has_rg = False, False
                        for oc in net_to_comps.get(n_inp, set()):
                            if oc == cid or is_component_dnp(doc.components[oc]):
                                continue
                            if _SHUNT_REF_RE.search(_comp_text_upper(doc.components[oc])):
                                inp_mid = True
                                break
                            if roles.get(oc) == "resistor":
                                for on in comp_pins.get(oc, {}).values():
                                    if on and on != n_inp:
                                        has_rg |= is_ground_net_name(on)
                                        has_rv |= (_infer_signed_dc_rail_voltage(on)[0] or 0.0) > 0.0
                        inp_mid = inp_mid or (has_rv and has_rg)
                drives_ac = any(
                    oc != cid and roles.get(oc) == "capacitor" and not is_component_dnp(doc.components[oc])
                    and (parse_capacitance_farad(doc.components[oc]) or 0.0) >= 100e-9
                    and any(n and n != n_out and not _is_dc_rail_or_vref_net(n) for n in comp_pins.get(oc, {}).values())
                    for oc in net_to_comps.get(n_out, set())
                )
                if not (is_vgnd or (is_follower and inp_mid) or is_audio or drives_ac):
                    continue
                _dum = lambda nu: any(  # noqa: E731
                    roles.get(rc) == "resistor" and not is_component_dnp(doc.components[rc])
                    and (rv := parse_resistance_ohm(doc.components[rc])) is not None and 200.0 <= rv <= 15000.0
                    and any(on and on != nu and (is_ground_net_name(on) or on == v_plus or (_infer_signed_dc_rail_voltage(on)[0] or 0.0) > 0.0) for on in comp_pins.get(rc, {}).values())
                    for rc in net_to_comps.get(nu, set())
                )
                has_dummy = _dum(n_out) or any(
                    roles.get(rc) == "resistor" and not is_component_dnp(doc.components[rc]) and 0.0 < (parse_resistance_ohm(doc.components[rc]) or 0.0) <= 47.0
                    and any(ni and ni != n_out and ni != v_plus and not is_ground_net_name(ni) and _dum(ni) for ni in comp_pins.get(rc, {}).values())
                    for rc in net_to_comps.get(n_out, set())
                )
                if not has_dummy:
                    findings.append(
                        AnalogDfmFinding(
                            code="OPAMP_CLASSB_VIRTUAL_GND_DEADBAND", severity="WARNING",
                            confidence="CONFIRMED" if from_meta else "NEEDS_MANUAL_CHECK", category="analog_circuit",
                            message=f"单电源 Class-B 运放 {des} ({dev_name}, {ch['label']}) 输出驱动 {n_out} 未接 Class-A 偏置假负载电阻，存在交越死区；建议在 {n_out} 与 GND 间并联 1kΩ–4.7kΩ 偏置电阻（如 C21190）",
                            designators=[des], net_name=n_out, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            metrics={
                                "device": dev_name, "channel": ch["label"], "out_pin": ch["out"], "v_plus_net": v_plus, "v_minus_net": v_minus,
                                "trigger_reason": "virtual_ground_follower" if (is_vgnd or inp_mid) else "ac_audio_output",
                                "recommended_dummy_load_ohm": "1k-4.7k", "recommended_lcsc": "C21190",
                            },
                        )
                    )

        if is_dual or is_quad:
            for ch in channels:
                n_out, n_inm, n_inp = pmap.get(ch["out"], ""), pmap.get(ch["inm"], ""), pmap.get(ch["inp"], "")
                inp_f, inm_f = (not n_inp) or net_pin_count.get(n_inp, 0) <= 1, (not n_inm) or net_pin_count.get(n_inm, 0) <= 1
                both_gnd = is_ground_net_name(n_inp) and is_ground_net_name(n_inm) and n_out != n_inm
                if not (inp_f or inm_f or both_gnd):
                    continue
                findings.append(
                    AnalogDfmFinding(
                        code="UNUSED_OPAMP_PINS_FLOATING", severity="WARNING",
                        confidence="CONFIRMED" if from_meta else "NEEDS_MANUAL_CHECK", category="analog_circuit",
                        message=f"多通道运放 {des} ({dev_name}) 通道 {ch['label']} (OUT=Pin{ch['out']}, -IN=Pin{ch['inm']}, +IN=Pin{ch['inp']}) {'两输入端短接至 GND 且无反馈' if both_gnd else '输入引脚悬空'}，易自激振荡；建议接成单位增益跟随器：OUT(Pin{ch['out']}) → -IN(Pin{ch['inm']})，+IN(Pin{ch['inp']}) → VREF/MID_RAIL",
                        designators=[des], net_name=n_out or n_inp or n_inm, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={
                            "device": dev_name, "channel": ch["label"],
                            "pins": {"out": ch["out"], "inm": ch["inm"], "inp": ch["inp"]},
                            "nets": {"out": n_out, "inm": n_inm, "inp": n_inp},
                            "hazard_kind": "both_inputs_shorted_to_gnd" if both_gnd else "floating_input_pins",
                        },
                    )
                )
    return findings


# ---------------------------------------------------------------------------
# Item #5: RF System-Level Cascade Power Budget Audit
# ---------------------------------------------------------------------------
def _match_rf_stage_spec(comp: ComponentPrimitive) -> dict[str, Any] | None:
    text = _comp_text_upper(comp)
    return next((spec for spec in RF_STAGE_CATALOG if any(p in text for p in spec["patterns"])), None)


def _pi_pad_loss_db(r_sh1: float, r_ser: float, r_sh2: float, z0: float = 50.0) -> float:
    a, b = 1.0 + r_ser / r_sh2, r_ser
    c, d = (1.0 / r_sh1) + (1.0 / r_sh2) + r_ser / (r_sh1 * r_sh2), 1.0 + r_ser / r_sh1
    return max(0.0, -20.0 * math.log10(max(abs(2.0 / (a + b / z0 + c * z0 + d)), 1e-12)))


def _t_pad_loss_db(r_ser1: float, r_shunt: float, r_ser2: float, z0: float = 50.0) -> float:
    a, b = 1.0 + r_ser1 / r_shunt, r_ser1 + r_ser2 + (r_ser1 * r_ser2) / r_shunt
    c, d = 1.0 / r_shunt, 1.0 + r_ser2 / r_shunt
    return max(0.0, -20.0 * math.log10(max(abs(2.0 / (a + b / z0 + c * z0 + d)), 1e-12)))


def _detect_passive_attenuators(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]
) -> tuple[list[dict[str, Any]], set[str]]:
    shunt_by_net: dict[str, list[tuple[str, float]]] = {}
    series_r: list[tuple[str, float, str, str]] = []
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or roles.get(cid) != "resistor":
            continue
        rv, nets = parse_resistance_ohm(comp), sorted({n for n in comp_pins.get(cid, {}).values() if n})
        if rv is None or not (1.0 <= rv <= 2000.0) or len(nets) != 2:
            continue
        n0, n1 = nets
        if is_ground_net_name(n0) and not is_ground_net_name(n1):
            shunt_by_net.setdefault(n1, []).append((cid, rv))
        elif is_ground_net_name(n1) and not is_ground_net_name(n0):
            shunt_by_net.setdefault(n0, []).append((cid, rv))
        elif not _is_dc_rail_or_vref_net(n0) and not _is_dc_rail_or_vref_net(n1):
            series_r.append((cid, rv, n0, n1))

    attens: list[dict[str, Any]] = []
    consumed: set[str] = set()
    for r_ser_c, r_ser_v, na, nb in series_r:
        if r_ser_c in consumed:
            continue
        sh_a, sh_b = [x for x in shunt_by_net.get(na, []) if x[0] not in consumed], [x for x in shunt_by_net.get(nb, []) if x[0] not in consumed]
        if sh_a and sh_b and (loss_db := _pi_pad_loss_db(sh_a[0][1], r_ser_v, sh_b[0][1])) >= 0.5:
            r1_c, r1_v = sh_a[0]
            r2_c, r2_v = sh_b[0]
            consumed.update((r_ser_c, r1_c, r2_c))
            attens.append({
                "kind": "pi_attenuator", "net_a": na, "net_b": nb, "loss_db": round(loss_db, 2), "source_basis": "measured_from_board",
                "designator": "+".join(sorted(doc.components[x].designator or x for x in (r1_c, r_ser_c, r2_c))),
                "part": f"Pi-Pad({format_resistance(r1_v)}/{format_resistance(r_ser_v)}/{format_resistance(r2_v)})",
            })

    for mid_net, sh_list in shunt_by_net.items():
        avail = [x for x in sh_list if x[0] not in consumed]
        if not avail or any(roles.get(c) not in ("resistor", "testpoint_or_jumper") for c in net_to_comps.get(mid_net, set()) if not is_component_dnp(doc.components[c])):
            continue
        ser_mid = [it for it in series_r if it[0] not in consumed and (it[2] == mid_net or it[3] == mid_net)]
        if len(ser_mid) == 2:
            sh_c, sh_v = avail[0]
            s1_c, s1_v, s1_a, s1_b = ser_mid[0]
            s2_c, s2_v, s2_a, s2_b = ser_mid[1]
            na, nb = (s1_b if s1_a == mid_net else s1_a), (s2_b if s2_a == mid_net else s2_a)
            if na != nb and (loss_db := _t_pad_loss_db(s1_v, sh_v, s2_v)) >= 0.5:
                consumed.update((sh_c, s1_c, s2_c))
                attens.append({
                    "kind": "t_attenuator", "net_a": na, "net_b": nb, "loss_db": round(loss_db, 2), "source_basis": "measured_from_board",
                    "designator": "+".join(sorted(doc.components[x].designator or x for x in (s1_c, sh_c, s2_c))),
                    "part": f"T-Pad({format_resistance(s1_v)}/{format_resistance(sh_v)}/{format_resistance(s2_v)})",
                })
    return attens, consumed


def _classify_rf_ic_ports(doc: PcbDocument, cid: str, stage_type: str, comp_pins: dict[str, dict[str, str]]) -> dict[str, list[str]]:
    pmeta, pmap = doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {})
    ports: dict[str, list[str]] = {"out": [], "in": [], "lo": [], "rf": [], "if": []}

    def _add(k: str, n: str) -> None:
        if n and not _is_dc_rail_or_vref_net(n) and n not in ports[k]:
            ports[k].append(n)

    for pnum, net in pmap.items():
        if not net or _is_dc_rail_or_vref_net(net):
            continue
        pn, un = str(pmeta.get(pnum, {}).get("name") or "").strip().upper(), net.upper()
        if stage_type == "source":
            if not any(k in pn for k in ("TUNE", "BYP", "SHDN", "EN", "CLK_IN", "REFIN", "SCLK", "DATA", "LE", "MUX", "LD")) and (
                any(k in pn for k in ("OUT", "CLK0", "CLK1", "CLK2", "RF")) or (not pn and "TUNE" not in un and un != "IN")
            ):
                _add("out", net)
        elif stage_type == "amplifier":
            if "OUT" in pn:
                _add("out", net)
            elif "IN" in pn:
                _add("in", net)
        elif stage_type == "mixer":
            utoks = re.split(r"[^A-Z0-9]+", un)
            for pk in ("LO", "RF", "IF"):
                if re.search(rf"(?<![A-Z]){pk}(?![A-Z])", pn) or pk in utoks:
                    _add(pk.lower(), net)
                    break

    sig_nets = sorted({n for n in pmap.values() if n and not _is_dc_rail_or_vref_net(n)})
    if stage_type == "source" and not ports["out"]:
        for n in sig_nets:
            if not any(k in n.upper() for k in ("TUNE", "CTRL", "SHDN", "EN", "BYP")):
                _add("out", n)
    elif stage_type == "amplifier" and not ports["in"] and not ports["out"] and len(sig_nets) == 2:
        ports["in"], ports["out"] = list(sig_nets), list(sig_nets)
    return ports


def check_rf_cascade_power_budget(doc: PcbDocument) -> list[AnalogDfmFinding]:
    """Propagate dBm power along RF chains and flag mixer LO drive and amplifier P1dB violations."""
    findings: list[AnalogDfmFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}
    active_stages = {cid: spec for cid, comp in doc.components.items() if not is_component_dnp(comp) and (spec := _match_rf_stage_spec(comp)) is not None}
    if not active_stages:
        return findings

    chain_count = int(discover_rf_chains(doc).get("discovered_chain_count", 0))
    passive_attens, consumed_r = _detect_passive_attenuators(doc, comp_pins, net_to_comps, roles)
    passive_edges: dict[str, list[dict[str, Any]]] = {}

    def _add_edge(na: str, nb: str, edge: dict[str, Any]) -> None:
        passive_edges.setdefault(na, []).append({**edge, "next_net": nb})
        passive_edges.setdefault(nb, []).append({**edge, "next_net": na})

    for att in passive_attens:
        _add_edge(att["net_a"], att["net_b"], att)
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or cid in active_stages or cid in consumed_r:
            continue
        sig_nets = sorted({n for n in comp_pins.get(cid, {}).values() if n and not _is_dc_rail_or_vref_net(n)})
        if len(sig_nets) != 2:
            continue
        na, nb = sig_nets
        role, ctext, des = roles.get(cid, "other"), _comp_text_upper(comp), comp.designator or cid
        m_att = _CHIP_ATTEN_RE.search(ctext)
        if m_att or _HMC_ATTEN_RE.search(ctext):
            _add_edge(na, nb, {"kind": "chip_attenuator", "loss_db": float(m_att.group(1)) if m_att else 3.0, "designator": des, "part": _extract_device_name(comp), "source_basis": "typical_datasheet_spec"})
        elif _RF_FILTER_RE.search(ctext) or des.upper().startswith(("FL", "BPF", "LPF", "SAW")):
            _add_edge(na, nb, {"kind": "rf_filter", "loss_db": 2.0, "designator": des, "part": _extract_device_name(comp), "source_basis": "typical_datasheet_spec"})
        elif role == "capacitor":
            _add_edge(na, nb, {"kind": "dc_block_cap", "loss_db": 0.0, "designator": des, "part": str(comp.attrs.get("Value") or "C"), "source_basis": "measured_from_board"})
        elif role == "resistor" and (rv := parse_resistance_ohm(comp)) is not None and rv <= 1.0:
            _add_edge(na, nb, {"kind": "zero_ohm_link", "loss_db": 0.0, "designator": des, "part": format_resistance(rv), "source_basis": "measured_from_board"})

    stage_ports = {cid: _classify_rf_ic_ports(doc, cid, spec["stage_type"], comp_pins) for cid, spec in active_stages.items()}
    sources = [cid for cid, spec in active_stages.items() if spec["stage_type"] == "source"]
    if not sources:
        return findings

    emitted: set[tuple[str, str]] = set()

    def _emit(fkey: tuple[str, str], sev: str, msg: str, comp: ComponentPrimitive, net: str, trace: list[dict[str, Any]], extra: dict[str, Any]) -> None:
        if fkey in emitted:
            return
        emitted.add(fkey)
        used_board = any(s.get("source_basis") == "measured_from_board" for s in trace)
        findings.append(
            AnalogDfmFinding(
                code="RF_CASCADE_BUDGET_VIOLATION", severity=sev, confidence="NEEDS_MANUAL_CHECK", category="rf_cascade",
                message=msg, designators=[s["designator"] for s in trace], net_name=net, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                metrics={
                    **extra, "discovered_rf_chain_count": chain_count, "stage_trace": trace,
                    "model_transparency": {"active_stages": "typical_datasheet_spec", "passive_attenuators": "measured_from_board" if used_board else "none"},
                },
            )
        )

    def _walk(curr_net: str, p_dbm: float, trace: list[dict[str, Any]], v_nets: frozenset[str], v_comps: frozenset[str]) -> None:
        for edge in passive_edges.get(curr_net, []):
            nxt = edge["next_net"]
            if nxt in v_nets:
                continue
            loss_db = float(edge["loss_db"])
            p_next = p_dbm - loss_db
            nxt_trace = trace + ([{"stage": edge["kind"], "designator": edge["designator"], "part": edge["part"], "p_in_dbm": round(p_dbm, 2), "gain_db": round(-loss_db, 2), "p_out_dbm": round(p_next, 2), "limit_dbm": None, "source_basis": edge["source_basis"]}] if loss_db > 0.0 else [])
            _walk(nxt, p_next, nxt_trace, v_nets | {nxt}, v_comps)

        for tgt_cid in sorted(net_to_comps.get(curr_net, set())):
            if tgt_cid in v_comps or tgt_cid not in active_stages:
                continue
            spec, comp, ports = active_stages[tgt_cid], doc.components[tgt_cid], stage_ports[tgt_cid]
            des, stype = comp.designator or tgt_cid, spec["stage_type"]

            if stype == "amplifier":
                if ports["in"] and curr_net not in ports["in"]:
                    continue
                gain_db, op1db, ip1db = float(spec["gain_db"]), float(spec["op1db_dbm"]), float(spec["ip1db_dbm"])
                p_out_lin = p_dbm + gain_db
                new_trace = trace + [{"stage": "amplifier", "designator": des, "part": spec["family"], "p_in_dbm": round(p_dbm, 2), "gain_db": round(gain_db, 2), "p_out_dbm": round(p_out_lin, 2), "limit_dbm": op1db, "source_basis": "typical_datasheet_spec"}]
                if p_dbm > ip1db - 1.0 or p_out_lin > op1db - 1.0:
                    sev = "CRITICAL" if (p_out_lin >= op1db or p_dbm >= ip1db) else "WARNING"
                    rec_att = max(3.0, math.ceil(p_out_lin - (op1db - 3.0)))
                    _emit((des, "amp_p1db"), sev, f"射频放大级 {des} ({spec['family']}) 触发 P1dB 压缩超限：P_in = {p_dbm:+.1f} dBm (IP1dB = {ip1db:+.1f} dBm)，线性输出 P_out = {p_out_lin:+.1f} dBm (OP1dB = {op1db:+.1f} dBm)；建议前级串联 ≥{rec_att:.0f} dB 50Ω Pi/T 衰减器", comp, curr_net, new_trace, {"violation_type": "amplifier_p1db_compression", "stage_designator": des, "stage_part": spec["family"], "p_in_dbm": round(p_dbm, 2), "p_out_linear_dbm": round(p_out_lin, 2), "ip1db_dbm": ip1db, "op1db_dbm": op1db})
                for out_net in ports["out"]:
                    if out_net != curr_net and out_net not in v_nets:
                        _walk(out_net, min(p_out_lin, op1db), new_trace, v_nets | {out_net}, v_comps | {tgt_cid})

            elif stype == "mixer":
                is_lo = curr_net in ports["lo"] or (not ports["lo"] and not ports["rf"])
                if is_lo:
                    lo_min, lo_max, lo_nom = float(spec["lo_min_dbm"]), float(spec["lo_max_dbm"]), float(spec["lo_nom_dbm"])
                    new_trace = trace + [{"stage": "mixer_lo", "designator": des, "part": spec["family"], "p_in_dbm": round(p_dbm, 2), "gain_db": 0.0, "p_out_dbm": round(p_dbm, 2), "limit_dbm": lo_nom, "source_basis": "typical_datasheet_spec"}]
                    if p_dbm < lo_min or p_dbm > lo_max:
                        vtype = "mixer_lo_underdrive" if p_dbm < lo_min else "mixer_lo_overdrive"
                        err = (lo_min - p_dbm) if p_dbm < lo_min else (p_dbm - lo_max)
                        hint = f"本振欠驱（需增加约 {lo_nom - p_dbm:.1f} dB 缓冲放大）" if p_dbm < lo_min else f"本振过驱（需串联约 {p_dbm - lo_nom:.1f} dB Pi/T 衰减器）"
                        _emit((des, vtype), "CRITICAL" if err >= 3.0 else "WARNING", f"混频器 {des} ({spec['family']}) LO 本振功率超标：P_LO = {p_dbm:+.1f} dBm，超出要求 [{lo_min:+.0f}, {lo_max:+.0f}] dBm（标称 {lo_nom:+.0f} dBm），{hint}", comp, curr_net, new_trace, {"violation_type": vtype, "stage_designator": des, "stage_part": spec["family"], "p_lo_dbm": round(p_dbm, 2), "lo_nom_dbm": lo_nom, "lo_min_dbm": lo_min, "lo_max_dbm": lo_max})
                elif curr_net in ports["rf"]:
                    rf_ip1db, conv_loss = float(spec["rf_ip1db_dbm"]), float(spec["conv_loss_db"])
                    p_if = p_dbm - conv_loss
                    new_trace = trace + [{"stage": "mixer_rf", "designator": des, "part": spec["family"], "p_in_dbm": round(p_dbm, 2), "gain_db": round(-conv_loss, 2), "p_out_dbm": round(p_if, 2), "limit_dbm": rf_ip1db, "source_basis": "typical_datasheet_spec"}]
                    if p_dbm > rf_ip1db - 1.0:
                        _emit((des, "mixer_rf_p1db"), "CRITICAL" if p_dbm >= rf_ip1db else "WARNING", f"混频器 {des} ({spec['family']}) RF 输入过载：P_RF = {p_dbm:+.1f} dBm 超越 IP1dB ({rf_ip1db:+.1f} dBm)；建议前级加衰减器", comp, curr_net, new_trace, {"violation_type": "mixer_rf_p1db_compression", "stage_designator": des, "stage_part": spec["family"], "p_rf_dbm": round(p_dbm, 2), "rf_ip1db_dbm": rf_ip1db})
                    for if_net in ports["if"]:
                        if if_net not in v_nets:
                            _walk(if_net, p_if, new_trace, v_nets | {if_net}, v_comps | {tgt_cid})

    for src_cid in sorted(sources, key=lambda c: doc.components[c].designator):
        spec, comp = active_stages[src_cid], doc.components[src_cid]
        p_out = float(spec["p_out_dbm"])
        init_trace = [{"stage": "source", "designator": comp.designator or src_cid, "part": spec["family"], "p_in_dbm": None, "gain_db": 0.0, "p_out_dbm": p_out, "limit_dbm": None, "source_basis": "typical_datasheet_spec"}]
        for out_net in stage_ports[src_cid]["out"]:
            _walk(out_net, p_out, init_trace, frozenset({out_net}), frozenset({src_cid}))
    return findings


# ---------------------------------------------------------------------------
# Item #6: DFM Hand-Solder & Board Testability 3-Rule Audit
# ---------------------------------------------------------------------------
def _get_board_copper_sglpad_rules(doc: PcbDocument) -> tuple[dict[int, str], str]:
    by_layer: dict[int, str] = {}
    default_conn = "DIVERGENCE"
    rec = doc.compacted_records.get(("RULE", '["RULE","COPPER","copperRegion"]'))
    sgl = rec.data.get("ruleContext", {}).get("sglPad") if (rec and isinstance(rec.data, dict)) else None
    if isinstance(sgl, dict) and sgl.get("isOpen") is not False and isinstance(sgl.get("content"), list) and sgl["content"]:
        default_conn = str(sgl["content"][0].get("connType") or default_conn).strip().upper()
        for it in sgl["content"]:
            if isinstance(it, dict) and isinstance(it.get("layerId"), int) and it.get("connType"):
                by_layer[it["layerId"]] = str(it["connType"]).strip().upper()
    return by_layer, default_conn


def _pad_solder_expansion_mil(pad: PadPrimitive) -> float:
    for key in ("topSolderExpansion" if pad.layer_id == 1 else "bottomSolderExpansion", "topSolderExpansion", "solderMaskExpansion"):
        if (raw_v := pad.raw.get(key)) is not None:
            try:
                return max(0.0, float(raw_v))
            except (TypeError, ValueError):
                return 2.0
    return 2.0


def _is_bga_or_csp_component(comp: ComponentPrimitive, pads: list[PadPrimitive]) -> bool:
    if re.search(r"(?<![A-Z])(?:[LTUVFW]?FBGA|BGA|WLCSP|DSBGA|CSP)(?![A-Z])", _comp_text_upper(comp)):
        return True
    return len(pads) >= 16 and sum(1 for p in pads if re.fullmatch(r"[A-HJ-NP-TV-Y]{1,2}\d{1,2}", str(p.num).strip().upper())) >= len(pads) * 0.6


def _collect_silkscreen_labels(doc: PcbDocument) -> list[tuple[int, float, float, str]]:
    labels: list[tuple[int, float, float, str]] = []
    skip_keys = {"Designator", "Footprint", "Device", "Unique ID", "Supplier", "Supplier Part", "Manufacturer", "Manufacturer Part"}
    for rec in doc.compacted_records.values():
        if not isinstance(rec.data, dict) or rec.data.get("layerId") not in (3, 4):
            continue
        rx, ry = rec.data.get("x"), rec.data.get("y")
        if rx is None or ry is None:
            continue
        if rec.rec_type == "STRING" and (txt := str(rec.data.get("text") or "").strip()):
            lid, x0, y0, u_txt = int(rec.data["layerId"]), float(rx), float(ry), txt.upper()
            labels.append((lid, x0, y0, u_txt))
            fs = float(rec.data.get("fontSize", 40.0) or 40.0)
            est_w, est_h = max(fs * 0.8, len(u_txt) * fs * 0.78), fs * 1.05
            ang = math.radians(float(rec.data.get("angle", 0.0) or 0.0))
            ca, sa = math.cos(ang), math.sin(ang)
            labels.append((lid, x0 + 0.5 * est_w * ca - 0.5 * est_h * sa, y0 + 0.5 * est_w * sa + 0.5 * est_h * ca, u_txt))
            labels.append((lid, x0 + est_w * ca - 0.5 * est_h * sa, y0 + est_w * sa + 0.5 * est_h * ca, u_txt))
        elif rec.rec_type == "ATTR" and str(rec.data.get("key") or "") not in skip_keys and rec.data.get("valueVisible") is not False and (val := str(rec.data.get("value") or "").strip()):
            labels.append((int(rec.data["layerId"]), float(rx), float(ry), val.upper()))
    return labels


def check_dfm_hand_solder_and_testability(doc: PcbDocument) -> list[AnalogDfmFinding]:
    """Run DFM 3-rule audit: SMD thermal relief, fine-pitch solder bridge risk, interface silkscreen polarity."""
    findings: list[AnalogDfmFinding] = []
    if not doc.components:
        return findings

    comp_pins, _ = _build_comp_net_maps(doc)
    pad_to_comp, comp_pads_map = _build_pad_to_comp(doc)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}

    # --- Rule 6.1: SMD_THERMAL_RELIEF_MISSING ---
    board_sgl_by_layer, board_sgl_default = _get_board_copper_sglpad_rules(doc)
    pour_keys = {(pr.layer_id, pr.net_name.strip().upper()) for pr in doc.pours.values() if pr.layer_id in (1, 2) and pr.net_name.strip()}
    fill_geoms: dict[tuple[int, str], list[BaseGeometry]] = {}
    for fl in doc.fills.values():
        if fl.layer_id in (1, 2) and fl.fill_style == 0 and fl.net_name.strip():
            try:
                fg = fill_to_geometry(fl)
            except (ValueError, TypeError, GEOSException) as exc:
                logger.debug("Skipping malformed FILL %s in DFM thermal-relief audit: %s", fl.id, exc)
                continue
            if not fg.is_empty and fg.area >= 4000.0:
                fill_geoms.setdefault((fl.layer_id, fl.net_name.strip().upper()), []).append(fg)
    fill_prep = {k: prep(g[0] if len(g) == 1 else unary_union(g)) for k, g in fill_geoms.items()}
    copper_prep: dict[tuple[int, str], Any] = {}

    tr_roles = {"resistor", "capacitor", "inductor", "diode", "led", "ferrite_bead", "ic", "ldo", "dcdc"}
    ep_names = {"0", "EP", "EPAD", "GND_EP", "PAD", "TAB", "HEAT", "TH", "THERMAL"}
    tr_by_group: dict[tuple[str, str, int], list[dict[str, Any]]] = {}
    tr_by_comp: dict[tuple[str, str], list[dict[str, Any]]] = {}

    for pad in doc.pads.values():
        if pad.layer_id not in (1, 2) or pad.hole is not None or not pad.net_name:
            continue
        cid = pad_to_comp.get(pad.id)
        if cid is None or cid not in doc.components or is_component_dnp(doc.components[cid]) or roles.get(cid) not in tr_roles:
            continue
        key = (pad.layer_id, pad.net_name.strip().upper())
        has_pour, has_fill = key in pour_keys, key in fill_prep
        if not has_pour and not has_fill:
            continue
        pgeom = pad_to_geometry(pad)
        if str(pad.num or "").strip().upper() in ep_names or pgeom.area > 2500.0:
            continue
        in_fill = bool(has_fill and fill_prep[key].intersects(pgeom))
        in_pour = False
        if has_pour and not in_fill:
            if key not in copper_prep:
                cg = build_layer_copper_geometry(doc, key[0], pad.net_name)
                copper_prep[key] = prep(cg) if not cg.is_empty else None
            in_pour = bool(copper_prep[key] is not None and copper_prep[key].intersects(pgeom))
        pad_cm = str(pad.raw.get("connectMode") or "").strip().upper()
        reason = "solid_copper_fill_bypass" if in_fill else ("pad_direct_connect" if (in_pour and pad_cm == "DIRECT") else ("board_rule_direct_connect" if (in_pour and not pad_cm and board_sgl_by_layer.get(pad.layer_id, board_sgl_default) == "DIRECT") else ""))
        if not reason:
            continue
        des = doc.components[cid].designator or cid
        hit = {"designator": des, "pad_num": str(pad.num or pad.id), "layer_id": pad.layer_id, "net_name": pad.net_name, "reason": reason, "x": round(pad.center_x, 1), "y": round(pad.center_y, 1)}
        (tr_by_group.setdefault((reason, pad.net_name, pad.layer_id), []) if reason == "board_rule_direct_connect" else tr_by_comp.setdefault((des, reason), [])).append(hit)

    for (reason, net_name, lid), hits in sorted(tr_by_group.items()):
        des_list = sorted({h["designator"] for h in hits})
        preview = ", ".join(des_list[:8]) + (f" 等共 {len(des_list)} 颗" if len(des_list) > 8 else "")
        findings.append(
            AnalogDfmFinding(
                code="SMD_THERMAL_RELIEF_MISSING", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
                message=f"板级覆铜规则（Layer {lid}, 网络 {net_name}）将贴片焊盘设为全连接 (DIRECT)，涉及 {preview}（共 {len(hits)} 个焊盘），易立碑/虚焊；建议在嘉立创EDA覆铜规则中将 sglPad 改为发散连接 (DIVERGENCE)",
                designators=des_list[:20], net_name=net_name, location_mil=(hits[0]["x"], hits[0]["y"]),
                metrics={"reason": reason, "layer_id": lid, "affected_component_count": len(des_list), "affected_pad_count": len(hits), "affected_designators": des_list, "affected_pads": hits[:50]},
            )
        )
    comp_tr_items = sorted(tr_by_comp.items())
    if len(comp_tr_items) <= 15:
        for (des, reason), hits in comp_tr_items:
            cause = "焊盘显式设为 DIRECT 全连接" if reason == "pad_direct_connect" else "位于实心铺铜 FILL 内绕过了热焊盘发散连接"
            findings.append(
                AnalogDfmFinding(
                    code="SMD_THERMAL_RELIEF_MISSING", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
                    message=f"贴片器件 {des} 焊盘 {','.join(sorted({h['pad_num'] for h in hits}))} (网络 {hits[0]['net_name']}) {cause}，散热过快易虚焊/立碑；建议改为发散连接 (DIVERGENCE)",
                    designators=[des], net_name=hits[0]["net_name"], location_mil=(hits[0]["x"], hits[0]["y"]), metrics={"reason": reason, "affected_pads": hits},
                )
            )
    else:
        all_hits = [h for _, hl in comp_tr_items for h in hl]
        des_list = sorted({h["designator"] for h in all_hits})
        findings.append(
            AnalogDfmFinding(
                code="SMD_THERMAL_RELIEF_MISSING", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
                message=f"共 {len(des_list)} 颗贴片器件（{len(all_hits)} 个焊盘）缺失热焊盘发散连接（示例：{', '.join(des_list[:8])}）；建议改为发散连接 (DIVERGENCE)",
                designators=des_list[:20], net_name=all_hits[0]["net_name"], location_mil=(all_hits[0]["x"], all_hits[0]["y"]),
                metrics={"reason": "multiple_pad_or_fill_direct", "affected_component_count": len(des_list), "affected_pad_count": len(all_hits), "affected_designators": des_list},
            )
        )

    # --- Rule 6.2: FINE_PITCH_SOLDER_BRIDGE_RISK ---
    gap_thresh_mil, web_thresh_mil = 9.8425, 3.5
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator):
        outer_pads = [p for p in comp_pads_map.get(cid, []) if p.layer_id in (1, 2)]
        if is_component_dnp(comp) or len(outer_pads) < 4:
            continue
        is_bga, worst, risk_pairs = _is_bga_or_csp_component(comp, outer_pads), None, 0
        for lid in (1, 2):
            lpads = [p for p in outer_pads if p.layer_id == lid]
            if len(lpads) < 2:
                continue
            geoms, exps = [pad_to_geometry(p) for p in lpads], [_pad_solder_expansion_mil(p) for p in lpads]
            if len(lpads) > 16:
                tree = STRtree(geoms)
                pairs = [(i, int(j)) for i, g in enumerate(geoms) for j in tree.query(g.buffer(gap_thresh_mil + 0.5)) if int(j) > i]
            else:
                pairs = [(i, j) for i in range(len(lpads)) for j in range(i + 1, len(lpads))]
            for i, j in pairs:
                pi, pj = lpads[i], lpads[j]
                if pi.net_name == pj.net_name:
                    continue
                gap_mil = float(geoms[i].distance(geoms[j]))
                if gap_mil > gap_thresh_mil:
                    continue
                web_mil = gap_mil - (exps[i] + exps[j])
                if web_mil < web_thresh_mil:
                    risk_pairs += 1
                    if worst is None or web_mil < worst["solder_web_mil"]:
                        worst = {
                            "pad_a": str(pi.num or pi.id), "pad_b": str(pj.num or pj.id), "net_a": pi.net_name, "net_b": pj.net_name,
                            "gap_mil": round(gap_mil, 3), "gap_mm": round(gap_mil * MIL_TO_MM, 4),
                            "solder_web_mil": round(web_mil, 3), "solder_web_mm": round(web_mil * MIL_TO_MM, 4),
                            "loc": (round((pi.center_x + pj.center_x) / 2.0, 1), round((pi.center_y + pj.center_y) / 2.0, 1)),
                        }
        if worst is not None:
            des, fp_name = comp.designator or cid, str(comp.attrs.get("FootprintName") or _extract_device_name(comp))
            findings.append(
                AnalogDfmFinding(
                    code="FINE_PITCH_SOLDER_BRIDGE_RISK", severity="INFO" if is_bga else "WARNING",
                    confidence="CONFIRMED", category="dfm_manufacturability",
                    message=f"{'BGA/CSP 封装' if is_bga else '细间距封装'} {des} ({fp_name}) 相邻异网焊盘 Pin{worst['pad_a']}/Pin{worst['pad_b']} 铜间距 {worst['gap_mm']:.3f} mm，绿油阻焊桥估算仅 {worst['solder_web_mm']:.3f} mm ({worst['solder_web_mil']:.2f} mil < 3.5 mil)，{'建议使用回流焊 + 标准钢网' if is_bga else '手工焊接极易连锡桥接，建议钢网回流焊或收窄阻焊开窗'}",
                    designators=[des], net_name=worst["net_a"] or worst["net_b"], location_mil=worst["loc"],
                    metrics={
                        "footprint": fp_name, "is_bga": is_bga, "min_gap_mil": worst["gap_mil"], "min_gap_mm": worst["gap_mm"],
                        "solder_web_mil": worst["solder_web_mil"], "solder_web_mm": worst["solder_web_mm"],
                        "tightest_pair": [worst["pad_a"], worst["pad_b"]], "tightest_nets": [worst["net_a"], worst["net_b"]], "risk_pair_count": risk_pairs,
                    },
                )
            )

    # --- Rule 6.3: INTERFACE_POLARITY_SILKSCREEN_MISSING ---
    from .rf_chain import classify_coax_connector_domains
    coax_domains, silk_labels = classify_coax_connector_domains(doc), _collect_silkscreen_labels(doc)
    xs = [x for ln in doc.board_outline for x in (ln.start_x, ln.end_x)] or [c.x for c in doc.components.values()]
    ys = [y for ln in doc.board_outline for y in (ln.start_y, ln.end_y)] or [c.y for c in doc.components.values()]
    bbounds = (min(xs), min(ys), max(xs), max(ys)) if xs else None
    radius_mil, missing_headers, emitted_pwr_rf = 350.0, [], 0

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator):
        if is_component_dnp(comp) or roles.get(cid) != "connector":
            continue
        dev_name, ctext, pmap = _extract_device_name(comp), _comp_text_upper(comp), comp_pins.get(cid, {})
        nets = [n for n in pmap.values() if n]
        if not nets or any(k in ctext for k in _CHIP_ANTENNA_KW):
            continue
        des, u_des, iface_kind = comp.designator or cid, (comp.designator or cid).upper(), ""
        if _is_rf_connector(comp, dev_name) or "BNC" in ctext:
            ck = (coax_domains.get(cid) or {}).get("port_kind")
            iface_kind = "analog_coax" if ck == "low_freq_analog" else ("dc_coax" if ck == "dc_control" else "rf")
        elif any(k in ctext for k in _SELF_KEYED_CONN_KW):
            continue
        else:
            has_gnd = any(is_ground_net_name(n) for n in nets)
            has_pwr = any(not is_ground_net_name(n) and _is_dc_rail_or_vref_net(n) for n in nets)
            if any(k in ctext for k in ("DC_JACK", "DC-JACK", "BARREL", "KF128", "XT30", "XT60", "POWER", "PWR", "BATTERY")) or u_des.startswith(("DC", "PWR", "BAT", "VIN")) or (len(pmap) <= 4 and has_gnd and has_pwr):
                iface_kind = "power"
            elif len(pmap) >= 2:
                near_edge = True
                if bbounds is not None:
                    bx0, by0, bx1, by1 = bbounds
                    near_edge = min(abs(comp.x - bx0), abs(bx1 - comp.x), abs(comp.y - by0), abs(by1 - comp.y)) <= max(600.0, 0.25 * min(max(bx1 - bx0, 1.0), max(by1 - by0, 1.0)))
                if near_edge:
                    iface_kind = "header"
        if not iface_kind:
            continue

        anchors = [(comp.x, comp.y)] + [(p.center_x, p.center_y) for p in comp_pads_map.get(cid, [])]
        expected_kw = _POWER_SILK_KW if iface_kind == "power" else (_RF_SILK_KW if iface_kind in ("rf", "analog_coax", "dc_coax") else _HEADER_SILK_KW + tuple(n.upper() for n in nets if not n.startswith("$") and len(n) >= 2))
        if any(any(math.hypot(sx - ax, sy - ay) <= radius_mil for ax, ay in anchors) and any(kw in stxt for kw in expected_kw) for _, sx, sy, stxt in silk_labels):
            continue

        if iface_kind in ("power", "rf", "analog_coax", "dc_coax"):
            if emitted_pwr_rf < 10:
                emitted_pwr_rf += 1
                kind_cn = {"power": "电源接口", "rf": "射频同轴接口", "analog_coax": "低频模拟同轴接口", "dc_coax": "直流调谐/控制同轴接口"}[iface_kind]
                hint = {"power": "正负极性/电压（如 +5V / GND / + / -）", "rf": "端口功能（如 RF_IN / RF_OUT / LO / ANT）", "analog_coax": "端口功能（如 SIG_IN / SIG_OUT / IF_OUT）", "dc_coax": "端口功能（如 VTUNE / VCTRL）"}[iface_kind]
                findings.append(
                    AnalogDfmFinding(
                        code="INTERFACE_POLARITY_SILKSCREEN_MISSING", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
                        message=f"{kind_cn} {des} ({dev_name}) 周围 350 mil (9 mm) 内未检测到丝印极性或功能标识；建议补标 {hint}",
                        designators=[des], net_name=next((n for n in nets if not is_ground_net_name(n)), nets[0]),
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"interface_kind": iface_kind, "device": dev_name, "nets": sorted(set(nets)), "search_radius_mil": radius_mil},
                    )
                )
        else:
            missing_headers.append({"designator": des, "device": dev_name, "nets": sorted(set(nets)), "loc": (round(comp.x, 1), round(comp.y, 1))})

    if len(missing_headers) <= 4:
        for hdr in missing_headers:
            findings.append(
                AnalogDfmFinding(
                    code="INTERFACE_POLARITY_SILKSCREEN_MISSING", severity="INFO", confidence="CONFIRMED", category="dfm_manufacturability",
                    message=f"板边排针/接口 {hdr['designator']} ({hdr['device']}) 周围 350 mil 内未检测到功能丝印标注，建议标明引脚定义（{', '.join(hdr['nets'][:4])}）",
                    designators=[hdr["designator"]], net_name=hdr["nets"][0] if hdr["nets"] else "", location_mil=hdr["loc"],
                    metrics={"interface_kind": "header", "device": hdr["device"], "nets": hdr["nets"], "search_radius_mil": radius_mil},
                )
            )
    elif missing_headers:
        des_list = [h["designator"] for h in missing_headers]
        findings.append(
            AnalogDfmFinding(
                code="INTERFACE_POLARITY_SILKSCREEN_MISSING", severity="INFO", confidence="CONFIRMED", category="dfm_manufacturability",
                message=f"共 {len(missing_headers)} 个板边排针/接口（{', '.join(des_list[:8])}）周围 350 mil 内缺少功能丝印标注，建议补充引脚丝印",
                designators=des_list[:15], net_name="", location_mil=missing_headers[0]["loc"],
                metrics={"interface_kind": "header", "missing_count": len(missing_headers), "affected_designators": des_list, "search_radius_mil": radius_mil},
            )
        )
    return findings


def run_analog_rf_dfm_audit(doc: PcbDocument) -> list[AnalogDfmFinding]:
    """Run all 4 deterministic Wave-4 Analog, Resistor Power Derating, RF Cascade & DFM checks."""
    findings: list[AnalogDfmFinding] = []
    findings.extend(check_resistor_power_derating(doc))
    findings.extend(check_analog_circuit_hazards(doc))
    findings.extend(check_rf_cascade_power_budget(doc))
    findings.extend(check_dfm_hand_solder_and_testability(doc))
    return findings
