"""Universal Vendor-Agnostic 5-Domain MCU Hardware Contract & Minimum-System Synthesis Solver.

Given ANY `McuDatasheetProfile` (live EasyEDA System Library + LCSC PDF, or local `.pdf`/`.md`/`.json`),
deterministically extracts a vendor-agnostic 5-domain hardware contract with ZERO chip-model `if/elif`
template branching, classifies any source `PcbDocument` into retired private minimum-system vs preserved
reusable peripherals vs power regulator stage, and solves minimum-crossing spatial/capability pin assignment.
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from typing import Any

from ..eprj3.parser import ComponentPrimitive, PcbDocument, pad_belongs_to_comp_id
from .datasheet_ingest import McuDatasheetProfile, McuPinSpec


# ---------------------------------------------------------------------------
# Verified JLCPCB SMT Reference Parts (Keyed Strictly by Physical Electrical Spec)
# ---------------------------------------------------------------------------
VERIFIED_JLCPCB_PARTS: dict[str, dict[str, str]] = {
    "LDO_3V3_1A": {"cid": "C6186", "mpn": "AMS1117-3.3", "pkg": "SOT-223", "val": "3.3V 1A", "cls": "Basic Part"},
    "USB_C_16P": {"cid": "C2765186", "mpn": "TYPE-C 16PIN 2MD(073)", "pkg": "SMD", "val": "Type-C 16P", "cls": "Extended Part"},
    "UART_BRIDGE": {"cid": "C3035748", "mpn": "CH340X", "pkg": "MSOP-10", "val": "USB-UART", "cls": "Extended Part"},
    "HDR_20P": {"cid": "C25687202", "mpn": "FG-PZ2.54-1-20P", "pkg": "HDR-1x20", "val": "1x20P 2.54mm", "cls": "Extended Part"},
    "HDR_4P": {"cid": "C42391438", "mpn": "FG-PZ2.54-01-04P", "pkg": "HDR-1x4", "val": "1x4P 2.54mm", "cls": "Extended Part"},
    "LED_0603": {"cid": "C965799", "mpn": "XL-1608SURC-06", "pkg": "0603", "val": "Red LED", "cls": "Extended Part"},
    "SW_TACT": {"cid": "C455280", "mpn": "TS-1088R-02026", "pkg": "SMD,4x3mm", "val": "Tactile SW", "cls": "Extended Part"},
}

_CAP_TABLE_PF: tuple[tuple[float, str, str, str], ...] = (
    (10.0, "10pF", "C1634", "0603"),
    (12.0, "12pF", "C38523", "0603"),
    (15.0, "15pF", "C1644", "0603"),
    (18.0, "18pF", "C1647", "0603"),
    (20.0, "20pF", "C1648", "0603"),
    (22.0, "22pF", "C1653", "0603"),
    (1000.0, "1nF", "C1588", "0603"),
    (100_000.0, "100nF", "C14663", "0603"),
    (1_000_000.0, "1uF", "C15849", "0603"),
    (2_200_000.0, "2.2uF", "C23630", "0603"),
    (4_700_000.0, "4.7uF", "C19666", "0603"),
    (10_000_000.0, "10uF", "C15850", "0805"),
    (22_000_000.0, "22uF", "C45783", "0805"),
)

_RES_TABLE_OHM: tuple[tuple[float, str, str, str], ...] = (
    (0.0, "0Ω", "C21189", "0603"),
    (22.0, "22Ω", "C23345", "0603"),
    (100.0, "100Ω", "C22775", "0603"),
    (330.0, "330Ω", "C23138", "0603"),
    (470.0, "470Ω", "C23179", "0603"),
    (1000.0, "1kΩ", "C21190", "0603"),
    (2200.0, "2.2kΩ", "C4190", "0603"),
    (3300.0, "3.3kΩ", "C22978", "0603"),
    (4700.0, "4.7kΩ", "C23162", "0603"),
    (5100.0, "5.1kΩ", "C23186", "0603"),
    (10000.0, "10kΩ", "C25804", "0603"),
    (22000.0, "22kΩ", "C31850", "0603"),
    (47000.0, "47kΩ", "C25819", "0603"),
    (100000.0, "100kΩ", "C25803", "0603"),
    (1000000.0, "1MΩ", "C22935", "0603"),
)

_IND_TABLE_NH: tuple[tuple[float, str, str, str], ...] = (
    (3.9, "3.9nH", "C76548", "0402"),
    (6.8, "6.8nH", "C76550", "0402"),
)

_CRYSTAL_4P_TABLE_MHZ: tuple[tuple[float, str, str, str], ...] = (
    (8.0, "8MHz", "C2682774", "SMD3225-4P"),
    (12.0, "12MHz", "C9002", "SMD3225-4P"),
    (16.0, "16MHz", "C13738", "SMD3225-4P"),
)


def parse_value_to_pf(val_str: str) -> float | None:
    m = re.search(r"(\d+(?:\.\d+)?)\s*(pF|nF|uF|µF|μF)", val_str.strip(), re.IGNORECASE)
    if not m:
        return None
    num = float(m.group(1))
    unit = m.group(2).lower()
    if unit == "pf":
        return num
    if unit == "nf":
        return num * 1e3
    return num * 1e6


def parse_value_to_ohm(val_str: str) -> float | None:
    s = val_str.strip()
    m_eu = re.fullmatch(r"(\d+)([RrKkMm])(\d+)", s)
    if m_eu:
        val = float(f"{m_eu.group(1)}.{m_eu.group(3)}")
        sep = m_eu.group(2).upper()
        return val * (1.0 if sep == "R" else (1e3 if sep == "K" else 1e6))
    m = re.search(r"(\d+(?:\.\d+)?)\s*(MΩ|Mohm|kΩ|kohm|k|Ω|ohm|R)\b", s, re.IGNORECASE)
    if not m:
        return None
    num = float(m.group(1))
    u = m.group(2).lower()
    if u.startswith("m"):
        return num * 1e6
    if u.startswith("k"):
        return num * 1e3
    return num


def resolve_capacitor_part(val_str: str) -> tuple[str, str, str]:
    """Return `(canonical_value_str, lcsc_id, package)` for any capacitance string."""
    pf = parse_value_to_pf(val_str) or 100_000.0
    best = min(_CAP_TABLE_PF, key=lambda row: abs(math.log10(max(pf, 1.0)) - math.log10(row[0])))
    return (best[1], best[2], best[3])


def resolve_resistor_part(val_str: str) -> tuple[str, str, str]:
    """Return `(canonical_value_str, lcsc_id, package)` for any resistance string."""
    ohm = parse_value_to_ohm(val_str)
    if ohm is None:
        ohm = 10000.0
    if ohm <= 0.5:
        return ("0Ω", "C21189", "0603")
    best = min(_RES_TABLE_OHM[1:], key=lambda row: abs(math.log10(ohm) - math.log10(row[0])))
    return (best[1], best[2], best[3])


def resolve_crystal_4p_part(freq_mhz: float) -> tuple[str, str, str]:
    """Return `(freq_label, lcsc_id, package)` for a 4-pin SMD3225 crystal (Pins 1=IN, 2=GND, 3=OUT, 4=GND)."""
    best = min(_CRYSTAL_4P_TABLE_MHZ, key=lambda row: abs(freq_mhz - row[0]))
    return (f"{freq_mhz:g}MHz", best[2], best[3])


# ---------------------------------------------------------------------------
# 5-Domain Universal MCU Hardware Contract Dataclasses
# ---------------------------------------------------------------------------
@dataclass
class PowerDomainContract:
    digital_supply_pins: list[str] = field(default_factory=list)
    analog_supply_pins: list[str] = field(default_factory=list)
    backup_supply_pins: list[str] = field(default_factory=list)
    usb_supply_pins: list[str] = field(default_factory=list)
    ground_pins: list[str] = field(default_factory=list)
    analog_ground_pins: list[str] = field(default_factory=list)
    epad_ground_pins: list[str] = field(default_factory=list)
    vdd_min_v: float = 2.0
    vdd_max_v: float = 3.6
    nominal_vdd_v: float = 3.3
    peak_current_ma: float = 100.0
    hf_decoupling_value: str = "100nF"
    hf_decoupling_lcsc_id: str = "C14663"
    bulk_decoupling_value: str = "10uF"
    bulk_decoupling_lcsc_id: str = "C15850"
    analog_filter_required: bool = False
    decoupling_anchor_pins: list[str] = field(default_factory=list)

    def all_supply_pins(self) -> list[str]:
        return sorted(
            set(self.digital_supply_pins + self.analog_supply_pins + self.backup_supply_pins + self.usb_supply_pins),
            key=lambda p: (int(p) if p.isdigit() else 9999, p),
        )

    def all_ground_pins(self) -> list[str]:
        return sorted(
            set(self.ground_pins + self.analog_ground_pins + self.epad_ground_pins),
            key=lambda p: (int(p) if p.isdigit() else 9999, p),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class SpecialPinPassiveReq:
    pin_number: str
    pin_name: str
    passive_kind: str  # "C" | "R" | "L"
    value_str: str
    min_voltage_v: float
    target_net: str  # "GND" | "VDD"
    lcsc_part_id: str
    package: str = "0603"
    reason: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ClockAndStorageContract:
    is_integrated_rf_module: bool = False
    has_onboard_antenna: bool = False
    osc_high_in_pin: str | None = None
    osc_high_out_pin: str | None = None
    osc_low_in_pin: str | None = None
    osc_low_out_pin: str | None = None
    external_qspi_pins: list[str] = field(default_factory=list)
    requires_external_flash: bool = False
    requires_external_hse_crystal: bool = False
    retire_old_external_crystal: bool = False
    crystal_freq_mhz: float | None = None
    crystal_lcsc_id: str = ""
    crystal_package: str = "SMD3225-4P"
    crystal_cl_pf: float | None = None
    matched_load_cap_pf: float | None = None
    load_cap_value_str: str = ""
    load_cap_lcsc_id: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ResetPinContract:
    pin_number: str
    pin_name: str
    net_name: str
    active_low: bool = True
    pull_resistor_value: str = "10kΩ"
    pull_resistor_lcsc_id: str = "C25804"
    pull_target_net: str = "3V3"
    rc_cap_value: str = "100nF"
    rc_cap_lcsc_id: str = "C14663"
    attach_reset_button: bool = True

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BootPinContract:
    pin_number: str
    pin_name: str
    net_name: str
    default_pull: str  # "UP" | "DOWN" | "NONE"
    pull_resistor_value: str = "10kΩ"
    pull_resistor_lcsc_id: str = "C25804"
    pull_target_net: str = "GND"
    attach_boot_button: bool = False
    button_target_net: str = "3V3"
    also_breakout_to_header: bool = True

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class DebugInterfaceContract:
    swd_dio_pin: str | None = None
    swd_clk_pin: str | None = None
    single_wire_debug_pin: str | None = None
    uart_tx_pin: str | None = None
    uart_rx_pin: str | None = None
    usb_dp_pin: str | None = None
    usb_dm_pin: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BootResetDebugContract:
    reset_pin: ResetPinContract | None = None
    boot_pins: list[BootPinContract] = field(default_factory=list)
    debug_interface: DebugInterfaceContract = field(default_factory=DebugInterfaceContract)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PinCapabilitySpec:
    pin_number: str
    pin_name: str
    electrical_type: str
    capabilities: list[str] = field(default_factory=list)
    five_volt_tolerant: bool = False
    usable_as_general_io: bool = True
    physical_side: str = "LEFT"  # "LEFT" | "BOTTOM" | "RIGHT" | "TOP" | "CENTER"
    rel_x: float = 0.0
    rel_y: float = 0.0
    perimeter_angle_deg: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class McuHardwareContract:
    part_number: str
    manufacturer: str
    package: str
    pin_count: int
    lcsc_id: str
    power_domains: PowerDomainContract
    special_external_passives: list[SpecialPinPassiveReq]
    clock_and_storage: ClockAndStorageContract
    boot_reset_debug: BootResetDebugContract
    io_mux_matrix: dict[str, PinCapabilitySpec]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ---------------------------------------------------------------------------
# Package Perimeter Geometry Estimator (Vendor-Agnostic JEDEC / Castellated)
# ---------------------------------------------------------------------------
def _estimate_pin_geometry(
    pin_num: str,
    pin_name: str,
    total_pins: int,
    package: str,
    is_rf_module: bool,
) -> tuple[str, float, float, float]:
    """Return `(physical_side, rel_x, rel_y, angle_deg)` in EasyEDA 0° footprint coordinates."""
    u_name = pin_name.upper()
    if not pin_num.isdigit():
        return ("CENTER", 0.0, 0.0, 0.0)
    idx = int(pin_num)
    pkg_u = package.upper()

    is_quad = bool(re.match(r"^(LQFP|UFQFPN|QFN|QFP)-?\d+", pkg_u))
    is_dual = bool(re.match(r"^(TSSOP|SOP|SOIC|MSOP|SSOP|DIP)-?\d+", pkg_u))

    if is_quad:
        m_n = re.search(r"(\d+)", pkg_u)
        perim_n = int(m_n.group(1)) if m_n else (total_pins - (total_pins % 4))
        perim_n = max(4, perim_n - (perim_n % 4))
        if idx > perim_n or re.search(r"\b(EPAD|EP)\b", u_name):
            return ("CENTER", 0.0, 0.0, 0.0)
        k = perim_n // 4
        # EasyEDA IPC-7351 Zero-Orientation B: 1..k BOTTOM (L->R), k+1..2k RIGHT (B->T), 2k+1..3k TOP (R->L), 3k+1..4k LEFT (T->B)
        if idx <= k:
            t = ((idx - 0.5) / k) * 2.0 - 1.0
            rx, ry, side = t * 0.85, -1.0, "BOTTOM"
        elif idx <= 2 * k:
            t = ((idx - k - 0.5) / k) * 2.0 - 1.0
            rx, ry, side = 1.0, t * 0.85, "RIGHT"
        elif idx <= 3 * k:
            t = ((idx - 2 * k - 0.5) / k) * 2.0 - 1.0
            rx, ry, side = -t * 0.85, 1.0, "TOP"
        else:
            t = ((idx - 3 * k - 0.5) / k) * 2.0 - 1.0
            rx, ry, side = -1.0, -t * 0.85, "LEFT"
        return (side, round(rx, 4), round(ry, 4), round(math.degrees(math.atan2(ry, rx)), 2))

    if is_dual or (is_rf_module and total_pins <= 22):
        # 2-sided dual or 2-row RF module (e.g. 18 perimeter pads + Pin 19 EPAD): Left top-to-bottom, Right bottom-to-top
        has_epad = re.search(r"\b(EPAD|EP)\b", u_name) or (is_rf_module and total_pins % 2 == 1 and idx == total_pins)
        if has_epad:
            return ("CENTER", 0.0, 0.0, 0.0)
        perim_n = total_pins - 1 if (is_rf_module and total_pins % 2 == 1) else total_pins
        half = max(1, perim_n // 2)
        if idx <= half:
            t = 1.0 - ((idx - 0.5) / half) * 2.0
            rx, ry, side = -1.0, t * 0.9, "LEFT"
        else:
            t = ((idx - half - 0.5) / max(1, perim_n - half)) * 2.0 - 1.0
            rx, ry, side = 1.0, t * 0.9, "RIGHT"
        return (side, round(rx, 4), round(ry, 4), round(math.degrees(math.atan2(ry, rx)), 2))

    # 3-sided U-shaped castellated RF module (antenna at TOP +Y; Left 1..L, Bottom L+1..L+B, Right L+B+1..P, P+1=EPAD)
    if re.search(r"\b(EPAD|EP)\b", u_name) or (is_rf_module and idx == total_pins and total_pins >= 35):
        return ("CENTER", 0.0, 0.0, 0.0)
    perim_n = total_pins - 1 if (is_rf_module and total_pins >= 35) else total_pins
    side_cnt = max(1, int(round(perim_n * 0.35)))
    bot_cnt = max(1, perim_n - 2 * side_cnt)
    if idx <= side_cnt:
        t = 1.0 - ((idx - 0.5) / side_cnt) * 2.0
        rx, ry, side = -1.0, t * 0.9, "LEFT"
    elif idx <= side_cnt + bot_cnt:
        t = ((idx - side_cnt - 0.5) / bot_cnt) * 2.0 - 1.0
        rx, ry, side = t * 0.85, -1.0, "BOTTOM"
    else:
        rem = max(1, perim_n - side_cnt - bot_cnt)
        t = ((idx - side_cnt - bot_cnt - 0.5) / rem) * 2.0 - 1.0
        rx, ry, side = 1.0, t * 0.9, "RIGHT"
    return (side, round(rx, 4), round(ry, 4), round(math.degrees(math.atan2(ry, rx)), 2))


# ---------------------------------------------------------------------------
# 5-Domain Hardware Contract Extractor (100% Vendor-Agnostic)
# ---------------------------------------------------------------------------
_SPECIAL_CAP_PIN_RE = re.compile(
    r"\b(VCAP(?:_?\d+)?|VDDCORE|VDD_?CORE|DEC\d+|VREG_?(?:VOUT|OUT|CAP)|CORE_?REG_?CAP|LDO_?CAP|CEXT|REG_?CAP|CAP_?OUT)\b",
    re.IGNORECASE,
)
_SPECIAL_RES_PIN_RE = re.compile(
    r"\b(RBIAS|IREF|REXTR?|RREF|[A-Z0-9]+_RREF|[A-Z0-9]+_RBIAS|[A-Z0-9]+_IREF|RES_?REF|EXT_?R)\b",
    re.IGNORECASE,
)
_RESET_PIN_RE = re.compile(
    r"(?:^|[/\-_\(])(NRST(?:_?B)?|NRESET|RSTN|RESETN|RST_?B|RESET_?B|RESET|\bEN\b|CHIP_PU|\bRUN\b|POR_?B|MCLR)(?:$|[/\-_\)])",
    re.IGNORECASE,
)
_BOOT_PIN_RE = re.compile(
    r"(?:^|[/\-_\(])(BOOT\d*|BOOT_?SEL|BOOT_?MODE|NBOOT\d*)(?:$|[/\-_\)])",
    re.IGNORECASE,
)


def _find_matching_notes(pin_name: str, pin_trap_reason: str, raw_notes: list[str]) -> str:
    tokens = [t for t in re.split(r"[/\-\(\)\s]+", pin_name.strip()) if len(t) >= 3]
    matched = [pin_trap_reason] if pin_trap_reason else []
    for ln in raw_notes:
        if any(re.search(rf"\b{re.escape(tok)}\b", ln, re.IGNORECASE) for tok in tokens):
            matched.append(ln)
    return " ; ".join(matched)


def extract_mcu_hardware_contract(profile: McuDatasheetProfile) -> McuHardwareContract:
    """Deterministically extract the 5-domain `McuHardwareContract` from any `McuDatasheetProfile`."""
    pkg_u = profile.package.upper()
    is_bare_jedec = bool(re.match(r"^(LQFP|UFQFPN|QFN|QFP|TSSOP|SOP|SOIC|MSOP|SSOP|BGA|DIP)-\d+$", pkg_u))
    is_rf_module = (not is_bare_jedec) and (
        bool(profile.peripherals.is_integrated_rf_module)
        or bool(re.search(r"(WROOM|WROVER|MODULE|SMD,\d+X\d+)", f"{profile.part_number} {pkg_u}", re.IGNORECASE))
    )
    has_antenna = is_rf_module and (
        bool(profile.peripherals.has_onboard_antenna)
        or not bool(re.search(r"(?:IPEX[_-]?ONLY|-U$)", profile.part_number.upper()))
    )

    ordered_pins = sorted(
        profile.pins.values(),
        key=lambda p: (int(p.pin_number) if p.pin_number.isdigit() else 9999, p.pin_number),
    )
    total_pins = max(profile.pin_count, len(ordered_pins))
    raw_notes = list(profile.peripherals.raw_notes or [])

    # --- Domain 1 & Domain 2 scan: Power/Ground pins vs Special External Stabilization/Reference Passives ---
    dig_vdd: list[str] = []
    ana_vdd: list[str] = []
    bak_vdd: list[str] = []
    usb_vdd: list[str] = []
    dig_gnd: list[str] = []
    ana_gnd: list[str] = []
    epad_gnd: list[str] = []
    special_passives: list[SpecialPinPassiveReq] = []
    special_pin_nums: set[str] = set()

    nom_vdd = 3.3 if (profile.vdd_min_v <= 3.3 <= profile.vdd_max_v + 0.05) else (
        5.0 if profile.vdd_min_v >= 4.2 else round(0.5 * (profile.vdd_min_v + profile.vdd_max_v), 2)
    )

    for ps in ordered_pins:
        pnum = ps.pin_number
        pname = ps.pin_name.strip()
        u = pname.upper()
        et = ps.electrical_type.upper()
        note_blob = _find_matching_notes(pname, ps.trap_reason, raw_notes)

        is_reset_or_boot = bool(_RESET_PIN_RE.search(u) or _BOOT_PIN_RE.search(u) or et in ("BOOT", "RESET", "CLOCK", "DEBUG", "NC"))
        is_special_cap = (
            et in ("VCAP", "REG")
            or bool(_SPECIAL_CAP_PIN_RE.search(u))
            or (
                et in ("PASSIVE", "SPECIAL", "ANALOG_ONLY", "IO")
                and not is_reset_or_boot
                and bool(re.search(r"(\d+(?:\.\d+)?)\s*(?:uF|µF|μF|nF)\b.*?\b(?:to\s+GND|to\s+VSS|stabiliz|regulator|external\s+cap)", note_blob, re.IGNORECASE))
            )
        )
        is_special_res = (
            not is_special_cap
            and not is_reset_or_boot
            and (
                bool(_SPECIAL_RES_PIN_RE.search(u))
                or (
                    et in ("PASSIVE", "REF", "SPECIAL", "ANALOG_ONLY", "IO")
                    and bool(re.search(r"(\d+(?:\.\d+)?)\s*(?:MΩ|kΩ|kohm|Ω|ohm)\b.*?\b(?:to\s+GND|to\s+VSS|to\s+VDD|reference|bias|precision)", note_blob, re.IGNORECASE))
                    and not re.search(r"\bpull-?(?:up|down)\b", note_blob, re.IGNORECASE)
                )
            )
        )

        if is_special_cap:
            m_cap = re.search(r"(\d+(?:\.\d+)?\s*(?:uF|µF|μF|nF|pF))", note_blob, re.IGNORECASE)
            if m_cap:
                raw_val = m_cap.group(1).replace("µ", "u").replace("μ", "u")
            elif profile.peripherals.vcap_capacitance_uf > 0:
                raw_val = f"{profile.peripherals.vcap_capacitance_uf:g}uF"
            else:
                raw_val = "2.2uF"
            val_s, cid, pkg_c = resolve_capacitor_part(raw_val)
            t_net = "VDD" if re.search(r"\bto\s+(?:VDD|VCC|3V3)\b", note_blob, re.IGNORECASE) else "GND"
            special_passives.append(
                SpecialPinPassiveReq(
                    pin_number=pnum,
                    pin_name=pname,
                    passive_kind="C",
                    value_str=val_s,
                    min_voltage_v=max(10.0, round(nom_vdd * 2.0, 1)),
                    target_net=t_net,
                    lcsc_part_id=cid,
                    package=pkg_c,
                    reason=ps.trap_reason or f"External stabilization capacitor on {pname}",
                )
            )
            special_pin_nums.add(pnum)
            continue

        if is_special_res:
            m_res = re.search(r"(\d+(?:\.\d+)?\s*(?:MΩ|Mohm|kΩ|kohm|k|Ω|ohm|R))\b", note_blob, re.IGNORECASE)
            raw_r = m_res.group(1) if m_res else "10kΩ"
            val_s, cid, pkg_r = resolve_resistor_part(raw_r)
            t_net = "VDD" if re.search(r"\bto\s+(?:VDD|VCC|3V3)\b", note_blob, re.IGNORECASE) else "GND"
            special_passives.append(
                SpecialPinPassiveReq(
                    pin_number=pnum,
                    pin_name=pname,
                    passive_kind="R",
                    value_str=val_s,
                    min_voltage_v=25.0,
                    target_net=t_net,
                    lcsc_part_id=cid,
                    package=pkg_r,
                    reason=ps.trap_reason or f"External reference resistor on {pname}",
                )
            )
            special_pin_nums.add(pnum)
            continue

        if et == "GND" or re.fullmatch(r"(VSS\w*|VSSA|GND\w*|AGND|DGND|PGND|EPAD\w*|EP)", u):
            side_g, _, _, _ = _estimate_pin_geometry(pnum, pname, total_pins, profile.package, is_rf_module)
            if side_g == "CENTER" or re.search(r"\b(EPAD|EP)\b", u):
                epad_gnd.append(pnum)
            elif re.search(r"(VSSA|AGND|VREF\-)", u):
                ana_gnd.append(pnum)
            else:
                dig_gnd.append(pnum)
            continue

        if et == "POWER" or re.fullmatch(r"(VDD\w*|VDDA|AVDD\w*|IOVDD\w*|DVDD\w*|VBAT|VREF\+?|VCC\w*|3V3|VDDUSB)", u):
            if re.search(r"(VDDA|AVDD|VREF\+?)", u):
                ana_vdd.append(pnum)
            elif "VBAT" in u:
                bak_vdd.append(pnum)
            elif "USB" in u:
                usb_vdd.append(pnum)
            else:
                dig_vdd.append(pnum)
            continue

    # Cluster perimeter supply pins so adjacent corner pins (e.g. Pin 64 VDD & Pin 1 VBAT) share local HF cap cleanly
    all_sup = sorted(set(dig_vdd + ana_vdd + bak_vdd + usb_vdd), key=lambda x: int(x) if x.isdigit() else 9999)
    anchors: list[str] = []
    perim_mod = max(4, total_pins)
    for sp in all_sup:
        if not sp.isdigit():
            anchors.append(sp)
            continue
        isp = int(sp)
        if any(
            a.isdigit() and min(abs(isp - int(a)), perim_mod - abs(isp - int(a))) <= 3
            for a in anchors
        ):
            continue
        anchors.append(sp)

    bulk_raw = "22uF" if (profile.peak_current_ma >= 300.0 or is_rf_module) else (profile.peripherals.bulk_cap_value or "10uF")
    bulk_val, bulk_cid, _ = resolve_capacitor_part(bulk_raw)
    hf_val, hf_cid, _ = resolve_capacitor_part(profile.peripherals.decoupling_cap_value or "100nF")

    power_contract = PowerDomainContract(
        digital_supply_pins=dig_vdd,
        analog_supply_pins=ana_vdd,
        backup_supply_pins=bak_vdd,
        usb_supply_pins=usb_vdd,
        ground_pins=dig_gnd,
        analog_ground_pins=ana_gnd,
        epad_ground_pins=epad_gnd,
        vdd_min_v=profile.vdd_min_v,
        vdd_max_v=profile.vdd_max_v,
        nominal_vdd_v=nom_vdd,
        peak_current_ma=profile.peak_current_ma,
        hf_decoupling_value=hf_val,
        hf_decoupling_lcsc_id=hf_cid,
        bulk_decoupling_value=bulk_val,
        bulk_decoupling_lcsc_id=bulk_cid,
        analog_filter_required=len(ana_vdd) > 0,
        decoupling_anchor_pins=anchors or (all_sup[:1] if all_sup else []),
    )

    # --- Domain 3: Clock & Storage ---
    osc_hi_in: str | None = None
    osc_hi_out: str | None = None
    osc_lo_in: str | None = None
    osc_lo_out: str | None = None
    qspi_pins: list[str] = []

    for ps in ordered_pins:
        if ps.pin_number in special_pin_nums:
            continue
        u = ps.pin_name.upper()
        fns = {f.upper() for f in ps.functions}
        if "32" in u and re.search(r"(OSC32|XTAL32|X32)", u):
            if re.search(r"(IN|X1|1\b)", u) and osc_lo_in is None:
                osc_lo_in = ps.pin_number
            elif osc_lo_out is None:
                osc_lo_out = ps.pin_number
        elif ps.electrical_type.upper() == "CLOCK" or re.search(r"(OSC_?IN|OSC_?OUT|XTAL|EXTAL|\bXIN\b|\bXOUT\b)", u):
            if "OSC32" in fns:
                continue
            if re.search(r"(OSC_?IN|OSCIN|XTAL1|XTAL_?IN|EXTAL|\bXIN\b)", u) and osc_hi_in is None:
                osc_hi_in = ps.pin_number
            elif re.search(r"(OSC_?OUT|OSCOUT|XTAL2|XTAL_?OUT|\bXTAL\b|\bXOUT\b)", u) and osc_hi_out is None:
                osc_hi_out = ps.pin_number
            elif osc_hi_in is None:
                osc_hi_in = ps.pin_number
            elif osc_hi_out is None:
                osc_hi_out = ps.pin_number
        if re.search(r"\b(?:QSPI|USB_?BOOT|FLASH)_(?:SS|CS|CLK|SCK|SD\d|IO\d)\b", u):
            qspi_pins.append(ps.pin_number)

    needs_hse = (not is_rf_module) and (osc_hi_in is not None) and (osc_hi_out is not None)
    xtal_mhz: float | None = None
    xtal_cid = ""
    cl_pf: float | None = None
    c_load_pf: float | None = None
    c_load_str = ""
    c_load_cid = ""
    if needs_hse:
        xtal_mhz = float(profile.peripherals.crystal_freq_mhz or 8.0)
        _, xtal_cid, _ = resolve_crystal_4p_part(xtal_mhz)
        cl_pf = float(profile.peripherals.crystal_load_cap_pf or 12.0)
        # C_load ≈ 2 * (C_L - C_stray), C_stray ≈ 3.0 pF, clamped to [10pF, 22pF] C0G Basic Parts
        est_pf = max(8.0, min(27.0, 2.0 * (cl_pf - 3.0)))
        c_load_str, c_load_cid, _ = resolve_capacitor_part(f"{est_pf:g}pF")
        c_load_pf = parse_value_to_pf(c_load_str)

    clock_contract = ClockAndStorageContract(
        is_integrated_rf_module=is_rf_module,
        has_onboard_antenna=has_antenna,
        osc_high_in_pin=osc_hi_in,
        osc_high_out_pin=osc_hi_out,
        osc_low_in_pin=osc_lo_in,
        osc_low_out_pin=osc_lo_out,
        external_qspi_pins=qspi_pins,
        requires_external_flash=len(qspi_pins) >= 4,
        requires_external_hse_crystal=needs_hse,
        retire_old_external_crystal=is_rf_module or not needs_hse,
        crystal_freq_mhz=xtal_mhz,
        crystal_lcsc_id=xtal_cid,
        crystal_cl_pf=cl_pf,
        matched_load_cap_pf=c_load_pf,
        load_cap_value_str=c_load_str,
        load_cap_lcsc_id=c_load_cid,
    )

    # --- Domain 4: Boot, Reset & Debug ---
    reset_spec: ResetPinContract | None = None
    boot_specs: list[BootPinContract] = []
    swd_dio: str | None = None
    swd_clk: str | None = None
    sdi_pin: str | None = None
    uart_tx: str | None = None
    uart_rx: str | None = None
    usb_dp: str | None = None
    usb_dm: str | None = None

    power_or_gnd = set(power_contract.all_supply_pins() + power_contract.all_ground_pins()) | special_pin_nums
    clock_used = {p for p in (osc_hi_in, osc_hi_out) if p}

    for ps in ordered_pins:
        pnum = ps.pin_number
        if pnum in power_or_gnd or pnum in clock_used:
            continue
        pname = ps.pin_name.strip()
        u = pname.upper()
        et = ps.electrical_type.upper()
        fns = {f.upper() for f in ps.functions}
        note_blob = _find_matching_notes(pname, ps.trap_reason, raw_notes)

        # Reset detection
        if reset_spec is None and ("RESET" in fns or et == "RESET" or _RESET_PIN_RE.search(u)):
            active_low = not bool(re.search(r"active[-_\s]*high", note_blob, re.IGNORECASE))
            r_net = "EN" if u == "EN" else "NRST"
            rc_val = "1uF" if is_rf_module else "100nF"
            rc_s, rc_cid, _ = resolve_capacitor_part(rc_val)
            reset_spec = ResetPinContract(
                pin_number=pnum,
                pin_name=pname,
                net_name=r_net,
                active_low=active_low,
                pull_resistor_value="10kΩ",
                pull_resistor_lcsc_id="C25804",
                pull_target_net="3V3" if active_low else "GND",
                rc_cap_value=rc_s,
                rc_cap_lcsc_id=rc_cid,
                attach_reset_button=True,
            )
            continue

        # Boot / Strapping detection
        if et == "BOOT" or "BOOT" in fns or _BOOT_PIN_RE.search(u):
            m_r = re.search(r"(\d+(?:\.\d+)?\s*(?:kΩ|kohm|k|Ω|ohm))\b", note_blob, re.IGNORECASE)
            r_val_s, r_cid, _ = resolve_resistor_part(m_r.group(1) if m_r else "10kΩ")
            explicit_down = bool(re.search(r"pull[-_\s]*down|to\s+GND|to\s+VSS", note_blob, re.IGNORECASE))
            explicit_up = bool(re.search(r"pull[-_\s]*up|to\s+3V3|to\s+VDD|to\s+VCC", note_blob, re.IGNORECASE))
            is_primary_boot_name = bool(
                re.search(r"(?:^|[/\-_\(])(BOOT0|BOOT_?SEL|BOOT|IO0|GPIO0|IO9|GPIO9)(?:$|[/\-_\)])", u)
            )
            if explicit_down:
                pull_dir = "DOWN"
            elif explicit_up:
                pull_dir = "UP"
            elif re.search(r"(?:^|[/\-_\(])(IO0|GPIO0|IO9|GPIO9|NBOOT)", u):
                pull_dir = "UP"
            elif re.search(r"(?:^|[/\-_\(])(BOOT0|BOOT_?SEL|BOOT\b)", u):
                pull_dir = "DOWN"
            else:
                pull_dir = "NONE"

            if pull_dir != "NONE":
                has_primary_already = any(b.attach_boot_button for b in boot_specs)
                attach_btn = is_primary_boot_name and not has_primary_already
                clean_tok = re.sub(r"[^A-Za-z0-9_]", "_", pname.split("/")[0].split("-")[0]).strip("_") or f"BOOT_{pnum}"
                boot_specs.append(
                    BootPinContract(
                        pin_number=pnum,
                        pin_name=pname,
                        net_name=clean_tok,
                        default_pull=pull_dir,
                        pull_resistor_value=r_val_s,
                        pull_resistor_lcsc_id=r_cid,
                        pull_target_net="3V3" if pull_dir == "UP" else "GND",
                        attach_boot_button=attach_btn,
                        button_target_net="GND" if pull_dir == "UP" else "3V3",
                        also_breakout_to_header=True,
                    )
                )

        # Native Debug & USB/UART discovery
        if swd_dio is None and re.search(r"(SWDIO|JTMS|\bSWD\b)", u):
            swd_dio = pnum
        elif swd_clk is None and re.search(r"(SWCLK|JTCK)", u):
            swd_clk = pnum
        elif sdi_pin is None and ("SDI" in fns or re.search(r"\b(SWIM|SDI|UPDI)\b", u)):
            sdi_pin = pnum

        if usb_dp is None and ("USB_DP" in fns or re.search(r"(USB\d*_?D[P\+]|OTG_?FS_?DP|\bD\+|\bDP\b)", u)):
            usb_dp = pnum
        elif usb_dm is None and ("USB_DM" in fns or re.search(r"(USB\d*_?D[M\-]|OTG_?FS_?DM|\bD\-|\bDM\b)", u)):
            usb_dm = pnum

        if uart_tx is None and (re.search(r"(\bTXD0?\b|U[S]?ART[01]_?TX)", u)):
            uart_tx = pnum
        elif uart_rx is None and (re.search(r"(\bRXD0?\b|U[S]?ART[01]_?RX)", u)):
            uart_rx = pnum

    # Fallback USB pair / UART pair from io_mux capability tags when pin names are pure port names (e.g. PA11/PA12, PA9/PA10)
    reserved_dbg = {p for p in (swd_dio, swd_clk, sdi_pin, reset_spec.pin_number if reset_spec else None) if p}
    if usb_dp is None or usb_dm is None:
        dp_cands = [ps.pin_number for ps in ordered_pins if "USB_DP" in [f.upper() for f in ps.functions] and ps.pin_number not in reserved_dbg]
        dm_cands = [ps.pin_number for ps in ordered_pins if "USB_DM" in [f.upper() for f in ps.functions] and ps.pin_number not in reserved_dbg]
        if dp_cands and dm_cands:
            usb_dp = usb_dp or dp_cands[0]
            usb_dm = usb_dm or next((m for m in dm_cands if m != usb_dp), None)
        else:
            usb_generic = [
                ps.pin_number
                for ps in ordered_pins
                if "USB" in [f.upper() for f in ps.functions] and ps.pin_number not in reserved_dbg
            ]
            if len(usb_generic) >= 2:
                usb_dm, usb_dp = usb_generic[0], usb_generic[1]

    usb_pair_set = {p for p in (usb_dp, usb_dm) if p}
    if uart_tx is None or uart_rx is None:
        tx_cands = [
            ps.pin_number
            for ps in ordered_pins
            if "UART_TX" in [f.upper() for f in ps.functions] and ps.pin_number not in (reserved_dbg | usb_pair_set)
        ]
        rx_cands = [
            ps.pin_number
            for ps in ordered_pins
            if "UART_RX" in [f.upper() for f in ps.functions] and ps.pin_number not in (reserved_dbg | usb_pair_set)
        ]
        if tx_cands and rx_cands:
            uart_tx = uart_tx or tx_cands[0]
            uart_rx = uart_rx or next((r for r in rx_cands if r != uart_tx), None)
        else:
            uart_generic = [
                ps.pin_number
                for ps in ordered_pins
                if "UART" in [f.upper() for f in ps.functions]
                and ps.pin_number not in (reserved_dbg | usb_pair_set)
                and not ps.is_reserved_or_trap
            ]
            if len(uart_generic) >= 2:
                uart_tx = uart_tx or uart_generic[0]
                uart_rx = uart_rx or next((r for r in uart_generic if r != uart_tx), None)

    boot_reset_debug = BootResetDebugContract(
        reset_pin=reset_spec,
        boot_pins=boot_specs,
        debug_interface=DebugInterfaceContract(
            swd_dio_pin=swd_dio,
            swd_clk_pin=swd_clk,
            single_wire_debug_pin=sdi_pin,
            uart_tx_pin=uart_tx,
            uart_rx_pin=uart_rx,
            usb_dp_pin=usb_dp,
            usb_dm_pin=usb_dm,
        ),
    )

    # --- Domain 5: IO Mux Matrix & Perimeter Spatial Geometry ---
    boot_pnums = {b.pin_number for b in boot_specs}
    hard_consumed = (
        power_or_gnd
        | clock_used
        | {p for p in (osc_lo_in, osc_lo_out) if p and not is_rf_module}
        | ({reset_spec.pin_number} if reset_spec else set())
        | {p for p in (swd_dio, swd_clk, sdi_pin) if p}
    )

    io_matrix: dict[str, PinCapabilitySpec] = {}
    for ps in ordered_pins:
        pnum = ps.pin_number
        side, rx, ry, ang = _estimate_pin_geometry(pnum, ps.pin_name, total_pins, profile.package, is_rf_module)
        caps = list(dict.fromkeys(f.upper() for f in ps.functions))
        if pnum == usb_dp and "USB_DP" not in caps:
            caps.append("USB_DP")
        if pnum == usb_dm and "USB_DM" not in caps:
            caps.append("USB_DM")
        if pnum == uart_tx and "UART_TX" not in caps:
            caps.append("UART_TX")
        if pnum == uart_rx and "UART_RX" not in caps:
            caps.append("UART_RX")

        et = ps.electrical_type.upper()
        is_gpio_capable_strap = (
            et == "BOOT"
            and "GPIO" in caps
            and pnum not in boot_pnums
            and not re.search(r"VDD_SPI|ROM\s+boot|DO\s+NOT\s+USE", ps.trap_reason, re.IGNORECASE)
        )
        usable_io = (
            (et == "IO" or is_gpio_capable_strap)
            and (pnum not in hard_consumed)
            and (pnum not in boot_pnums)
            and (not ps.is_reserved_or_trap or pnum in usb_pair_set or is_gpio_capable_strap)
        )
        io_matrix[pnum] = PinCapabilitySpec(
            pin_number=pnum,
            pin_name=ps.pin_name,
            electrical_type=et,
            capabilities=caps,
            five_volt_tolerant=bool(ps.five_volt_tolerant),
            usable_as_general_io=usable_io,
            physical_side=side,
            rel_x=rx,
            rel_y=ry,
            perimeter_angle_deg=ang,
        )

    return McuHardwareContract(
        part_number=profile.part_number,
        manufacturer=profile.manufacturer,
        package=profile.package,
        pin_count=total_pins,
        lcsc_id=profile.lcsc_id,
        power_domains=power_contract,
        special_external_passives=special_passives,
        clock_and_storage=clock_contract,
        boot_reset_debug=boot_reset_debug,
        io_mux_matrix=io_matrix,
    )


# ---------------------------------------------------------------------------
# Universal Source-Board Classifier & Bipartite Minimum-Crossing Remapper
# ---------------------------------------------------------------------------
@dataclass
class SourceBoardPartition:
    old_mcu: ComponentPrimitive | None
    old_mcu_private_min_sys: list[ComponentPrimitive] = field(default_factory=list)
    reusable_peripherals: list[ComponentPrimitive] = field(default_factory=list)
    power_regulator_stage: list[ComponentPrimitive] = field(default_factory=list)


def detect_primary_mcu_component(doc: PcbDocument, explicit_des: str = "") -> ComponentPrimitive | None:
    if explicit_des:
        for c in doc.components.values():
            if c.designator.upper() == explicit_des.strip().upper():
                return c
    best: tuple[int, ComponentPrimitive] | None = None
    for c in doc.components.values():
        des_u = c.designator.upper()
        if not des_u.startswith(("U", "IC", "MCU")):
            continue
        blob = " ".join(
            str(c.attrs.get(k) or "") for k in ("Manufacturer Part", "DeviceName", "Value", "Description")
        ).upper()
        if any(k in blob for k in ("TYPE-C", "CH340", "CP210", "FT232", "AMS1117", "RT9193", "ME6211", "LM1117", "XC6206")):
            continue
        pcnt = sum(1 for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id))
        if pcnt < 8:
            continue
        sc = pcnt
        if best is None or sc > best[0]:
            best = (sc, c)
    return best[1] if best else None


def classify_source_board(doc: PcbDocument, explicit_mcu_des: str = "") -> SourceBoardPartition:
    """Partition `doc` components into `old_mcu_private_min_sys`, `reusable_peripherals`, and `power_regulator_stage`."""
    old_mcu = detect_primary_mcu_component(doc, explicit_des=explicit_mcu_des)
    private_min_sys: list[ComponentPrimitive] = [old_mcu] if old_mcu else []
    reusable: list[ComponentPrimitive] = []
    pwr_stage: list[ComponentPrimitive] = []

    for c in sorted(doc.components.values(), key=lambda x: x.designator):
        if old_mcu and c.id == old_mcu.id:
            continue
        des_u = c.designator.upper()
        blob = " ".join(
            str(c.attrs.get(k) or "") for k in ("Manufacturer Part", "DeviceName", "Value", "Description")
        ).upper()
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id)]
        nets_u = {p.net_name.upper() for p in cpads if p.net_name}

        is_xtal_comp = des_u.startswith(("X", "Y")) or any(k in blob for k in ("MHZ", "32.768", "CRYSTAL", "XTAL"))
        is_xtal_passive = des_u.startswith(("C", "R")) and bool(
            nets_u & {"OSCIN", "OSCOUT", "OSC_IN", "OSC_OUT", "XTAL1", "XTAL2", "XIN", "XOUT", "PC14", "PC15"}
        )
        is_private_mcu_passive = des_u.startswith(("C", "R", "L", "ANT")) and (
            bool(nets_u & {"VCAP", "VCAP1", "VCAP2", "VCAP_1", "VCAP_2", "BOOT0", "BOOT1", "NRST", "EN", "RF_ANT", "RF_CHIP"})
            or "ANTENNA" in blob
        )
        is_regulator = any(k in blob for k in ("AMS1117", "RT9193", "ME6211", "LM1117", "XC6206", "TLV1117", "AP2112", "LDO"))
        is_pwr_only_cap = des_u.startswith("C") and bool(nets_u & {"5V", "+5V", "12V", "+12V", "VBUS", "VIN"}) and ("GND" in nets_u)

        if is_xtal_comp or is_xtal_passive or is_private_mcu_passive:
            private_min_sys.append(c)
        elif is_regulator or is_pwr_only_cap:
            pwr_stage.append(c)
        else:
            reusable.append(c)

    return SourceBoardPartition(
        old_mcu=old_mcu,
        old_mcu_private_min_sys=private_min_sys,
        reusable_peripherals=reusable,
        power_regulator_stage=pwr_stage,
    )


def _clean_signal_net_name(pin_name: str, fallback: str) -> str:
    head = pin_name.strip().split("/")[0].split("(")[0].split("-")[0].strip()
    cleaned = re.sub(r"[^A-Za-z0-9_]", "_", head).strip("_")
    if not cleaned or cleaned.upper() in ("GND", "3V3", "5V", "VDD", "VSS", "VCC"):
        return fallback
    return cleaned


def _valid_lcsc_or_default(raw_cid: str, default_cid: str) -> str:
    s = (raw_cid or "").strip().upper()
    if re.fullmatch(r"C[1-8]\d{2,9}", s) and not s.startswith("C99"):
        return s
    return default_cid


def synthesize_universal_upgrade_plan(
    doc: PcbDocument,
    target_profile: McuDatasheetProfile,
    contract: McuHardwareContract | None = None,
    *,
    explicit_mcu_des: str = "",
) -> dict[str, Any]:
    """Build a vendor-agnostic schematic, BOM diff, and zero-crossing spatial pin mapping plan."""
    hw = contract or extract_mcu_hardware_contract(target_profile)
    part = classify_source_board(doc, explicit_mcu_des=explicit_mcu_des)
    old_mcu = part.old_mcu
    old_mcu_des = old_mcu.designator if old_mcu else "U3"
    raw_old_name = (
        str(old_mcu.attrs.get("Manufacturer Part") or old_mcu.attrs.get("Value") or old_mcu.attrs.get("DeviceName") or "OLD_MCU")
        if old_mcu
        else "OLD_MCU"
    )
    if raw_old_name.strip().startswith("{"):
        m_nm = re.search(r'"name"\s*:\s*"([^"]+)"', raw_old_name)
        old_mcu_name = m_nm.group(1) if m_nm else "OLD_MCU"
    else:
        old_mcu_name = raw_old_name
    old_mcu_pkg = str(old_mcu.attrs.get("Supplier Footprint") or "UNKNOWN") if old_mcu else "UNKNOWN"

    # Discover preserved reusable board subsystems
    headers_20p: list[ComponentPrimitive] = []
    headers_dbg: list[ComponentPrimitive] = []
    usb_comp: ComponentPrimitive | None = None
    uart_comp: ComponentPrimitive | None = None
    ldo_comp: ComponentPrimitive | None = None
    switches: list[ComponentPrimitive] = []
    leds: list[ComponentPrimitive] = []

    for c in part.power_regulator_stage:
        blob = " ".join(str(v) for v in c.attrs.values()).upper()
        if any(k in blob for k in ("AMS1117", "RT9193", "ME6211", "LM1117", "XC6206", "LDO")) and ldo_comp is None:
            ldo_comp = c

    for c in part.reusable_peripherals:
        des_u = c.designator.upper()
        blob = " ".join(str(v) for v in c.attrs.values()).upper()
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id)]
        if ("TYPE-C" in blob or des_u.startswith("USB")) and usb_comp is None:
            usb_comp = c
        elif any(k in blob for k in ("CH340", "CP210", "FT232")) and uart_comp is None:
            uart_comp = c
        elif des_u.startswith(("H", "J", "P")) and len(cpads) >= 12:
            headers_20p.append(c)
        elif des_u.startswith(("H", "J", "P")) and 3 <= len(cpads) <= 6:
            headers_dbg.append(c)
        elif des_u.startswith(("SW", "KEY", "K")):
            switches.append(c)
        elif des_u.startswith("LED"):
            leds.append(c)

    removed: list[dict[str, str]] = []
    for rc in part.old_mcu_private_min_sys:
        mpn = str(rc.attrs.get("Manufacturer Part") or rc.attrs.get("DeviceName") or rc.attrs.get("Value") or rc.designator)
        if old_mcu and rc.id == old_mcu.id:
            removed.append({"designator": rc.designator, "part": mpn, "reason": f"跨封装/跨架构替换主控为 {hw.part_number} ({hw.package})"})
        else:
            removed.append({"designator": rc.designator, "part": mpn, "reason": f"清理旧主控私有最小系统外围，按 {hw.part_number} 硬件契约重构"})

    used_des: set[str] = {old_mcu_des.upper()}

    def _alloc_des(preferred: str, prefix: str) -> str:
        cand = (preferred or "").strip()
        if cand and cand.upper() not in used_des:
            used_des.add(cand.upper())
            return cand
        idx = 1
        while f"{prefix}{idx}".upper() in used_des:
            idx += 1
        d_out = f"{prefix}{idx}"
        used_des.add(d_out.upper())
        return d_out

    headers_20p.sort(key=lambda c: c.x)
    left_hdr_des = _alloc_des(headers_20p[0].designator if len(headers_20p) >= 1 else "H2", "H")
    right_hdr_des = _alloc_des(headers_20p[1].designator if len(headers_20p) >= 2 else "H3", "H")
    left_hdr_cid = _valid_lcsc_or_default(str(headers_20p[0].attrs.get("Supplier Part") or "") if len(headers_20p) >= 1 else "", VERIFIED_JLCPCB_PARTS["HDR_20P"]["cid"])
    right_hdr_cid = _valid_lcsc_or_default(str(headers_20p[1].attrs.get("Supplier Part") or "") if len(headers_20p) >= 2 else "", VERIFIED_JLCPCB_PARTS["HDR_20P"]["cid"])
    dbg_hdr_des = _alloc_des(headers_dbg[0].designator if headers_dbg else "H1", "H")
    dbg_hdr_cid = _valid_lcsc_or_default(str(headers_dbg[0].attrs.get("Supplier Part") or "") if headers_dbg else "", VERIFIED_JLCPCB_PARTS["HDR_4P"]["cid"])

    ldo_des = _alloc_des(ldo_comp.designator if ldo_comp else "U1", "U")
    usb_des = _alloc_des(usb_comp.designator if usb_comp else "USB1", "USB")
    usb_cid = _valid_lcsc_or_default(str(usb_comp.attrs.get("Supplier Part") or "") if usb_comp else "", VERIFIED_JLCPCB_PARTS["USB_C_16P"]["cid"])
    uart_des = _alloc_des(uart_comp.designator if uart_comp else "U2", "U")
    uart_cid = _valid_lcsc_or_default(str(uart_comp.attrs.get("Supplier Part") or "") if uart_comp else "", VERIFIED_JLCPCB_PARTS["UART_BRIDGE"]["cid"])

    sw_rst_des = _alloc_des(switches[0].designator if len(switches) >= 1 else "SW1", "SW")
    sw_boot_des = _alloc_des(switches[1].designator if len(switches) >= 2 else "SW2", "SW")
    sw_usr_des = _alloc_des(switches[2].designator if len(switches) >= 3 else "SW3", "SW")
    sw_cid = _valid_lcsc_or_default(str(switches[0].attrs.get("Supplier Part") or "") if switches else "", VERIFIED_JLCPCB_PARTS["SW_TACT"]["cid"])

    led_pwr_des = _alloc_des(leds[0].designator if len(leds) >= 1 else "LED1", "LED")
    led_usr_des = _alloc_des(leds[1].designator if len(leds) >= 2 else "LED2", "LED")
    led_cid = _valid_lcsc_or_default(str(leds[0].attrs.get("Supplier Part") or "") if leds else "", VERIFIED_JLCPCB_PARTS["LED_0603"]["cid"])

    # --- Power Stage Evaluation ---
    upgraded: list[dict[str, str]] = []
    added: list[dict[str, str]] = []
    board_periph_ma = 45.0  # CH340X + LEDs + pull-ups
    total_req_ma = round((hw.power_domains.peak_current_ma + board_periph_ma) * 1.35, 1)
    ldo_old_mpn = str(ldo_comp.attrs.get("Manufacturer Part") or ldo_comp.attrs.get("Value") or "LDO") if ldo_comp else "None"
    ldo_cid = VERIFIED_JLCPCB_PARTS["LDO_3V3_1A"]["cid"]
    if ldo_comp is None or total_req_ma > 300.0 or any(k in ldo_old_mpn.upper() for k in ("RT9193", "XC6206", "ME6211", "LP2985")):
        upgraded.append(
            {
                "designator": ldo_des,
                "from": ldo_old_mpn,
                "to": "AMS1117-3.3 (C6186, 1A SOT-223 Basic Part)",
                "reason": f"系统总峰值电流需求 ~{total_req_ma:.0f}mA (主控峰值 {hw.power_domains.peak_current_ma:.0f}mA + 外设)，配置 1A LDO 与 22uF 25V 储能电容",
            }
        )

    # --- Build Target MCU Pin Net Map (`mcu_nets`) & Excluded NC List (`mcu_nc`) ---
    mcu_nets: dict[str, str] = {}
    assigned_pins: set[str] = set()
    pin_migration: list[dict[str, str]] = []

    for gp in hw.power_domains.all_ground_pins():
        mcu_nets[gp] = "GND"
        assigned_pins.add(gp)
    for vp in hw.power_domains.all_supply_pins():
        mcu_nets[vp] = "3V3"
        assigned_pins.add(vp)
    pin_migration.append(
        {
            "old_function": "Power 3.3V & GND Domains",
            "new_pin": f"{old_mcu_des} Supply={hw.power_domains.all_supply_pins()} / GND={hw.power_domains.all_ground_pins()}",
            "new_net": "3V3 / GND",
            "note": f"VDD=[{hw.power_domains.vdd_min_v:g}V,{hw.power_domains.vdd_max_v:g}V], HF退耦 {len(hw.power_domains.decoupling_anchor_pins)}x {hw.power_domains.hf_decoupling_value} + {hw.power_domains.bulk_decoupling_value}",
        }
    )

    # Domain 2: Special External Stabilization / Reference Passives (VCAP, VDDCORE, DEC, RREF, RBIAS, etc.)
    special_sch_items: list[dict[str, Any]] = []
    for sp_req in hw.special_external_passives:
        prefix_p = "C" if sp_req.passive_kind == "C" else ("R" if sp_req.passive_kind == "R" else "L")
        p_des = _alloc_des("", prefix_p)
        net_tok = _clean_signal_net_name(sp_req.pin_name, f"SPEC_PIN_{sp_req.pin_number}").upper()
        if net_tok in mcu_nets.values():
            net_tok = f"{net_tok}_{sp_req.pin_number}"
        mcu_nets[sp_req.pin_number] = net_tok
        assigned_pins.add(sp_req.pin_number)
        t_rail = "3V3" if sp_req.target_net.upper() == "VDD" else "GND"
        special_sch_items.append(
            {
                "des": p_des,
                "cid": sp_req.lcsc_part_id,
                "role": "mcu_special_passive",
                "anchor_mcu_pin": sp_req.pin_number,
                "passive_kind": sp_req.passive_kind,
                "value": sp_req.value_str,
                "nets": {"1": net_tok, "2": t_rail},
            }
        )
        added.append(
            {
                "designator": p_des,
                "part": f"{sp_req.value_str} {sp_req.package} ({sp_req.lcsc_part_id})",
                "reason": f"紧贴 {old_mcu_des} Pin {sp_req.pin_number} ({sp_req.pin_name}) 合成专用外部无源元件 -> {t_rail}",
            }
        )
        pin_migration.append(
            {
                "old_function": f"Special Pin ({sp_req.pin_name})",
                "new_pin": f"{old_mcu_des} Pin {sp_req.pin_number} ({sp_req.pin_name})",
                "new_net": net_tok,
                "note": f"外接 {p_des} ({sp_req.value_str}, {sp_req.lcsc_part_id}) 至 {t_rail}",
            }
        )

    # Domain 3: External High-Speed Crystal & Matched C0G Load Capacitors
    crystal_sch_items: list[dict[str, Any]] = []
    clk = hw.clock_and_storage
    if clk.requires_external_hse_crystal and clk.osc_high_in_pin and clk.osc_high_out_pin:
        x_des = _alloc_des("X1", "X")
        cx1_des = _alloc_des("", "C")
        cx2_des = _alloc_des("", "C")
        mcu_nets[clk.osc_high_in_pin] = "HSE_IN"
        mcu_nets[clk.osc_high_out_pin] = "HSE_OUT"
        assigned_pins.update({clk.osc_high_in_pin, clk.osc_high_out_pin})
        crystal_sch_items.extend(
            [
                {
                    "des": x_des,
                    "cid": clk.crystal_lcsc_id,
                    "role": "mcu_crystal",
                    "anchor_mcu_pin": clk.osc_high_in_pin,
                    "anchor_mcu_pin_b": clk.osc_high_out_pin,
                    "value": f"{clk.crystal_freq_mhz:g}MHz",
                    "nets": {"1": "HSE_IN", "2": "GND", "3": "HSE_OUT", "4": "GND"},
                },
                {
                    "des": cx1_des,
                    "cid": clk.load_cap_lcsc_id,
                    "role": "mcu_crystal_cap",
                    "anchor_mcu_pin": clk.osc_high_in_pin,
                    "value": clk.load_cap_value_str,
                    "nets": {"1": "HSE_IN", "2": "GND"},
                },
                {
                    "des": cx2_des,
                    "cid": clk.load_cap_lcsc_id,
                    "role": "mcu_crystal_cap",
                    "anchor_mcu_pin": clk.osc_high_out_pin,
                    "value": clk.load_cap_value_str,
                    "nets": {"1": "HSE_OUT", "2": "GND"},
                },
            ]
        )
        added.append(
            {
                "designator": f"{x_des} / {cx1_des} / {cx2_des}",
                "part": f"{clk.crystal_freq_mhz:g}MHz ({clk.crystal_lcsc_id}) + 2x {clk.load_cap_value_str} C0G ({clk.load_cap_lcsc_id})",
                "reason": f"为外部高速时钟脚 Pin {clk.osc_high_in_pin}/{clk.osc_high_out_pin} 合成谐振回路 (CL={clk.crystal_cl_pf:g}pF)",
            }
        )
        pin_migration.append(
            {
                "old_function": "External High-Speed Crystal (HSE)",
                "new_pin": f"{old_mcu_des} Pin {clk.osc_high_in_pin} / Pin {clk.osc_high_out_pin}",
                "new_net": "HSE_IN / HSE_OUT",
                "note": f"{x_des} ({clk.crystal_freq_mhz:g}MHz) + {cx1_des}/{cx2_des} ({clk.load_cap_value_str})",
            }
        )

    # Domain 4: Reset RC, Boot/Strapping Pulls, Native Debug & USB/UART Bridge Assignment
    brd = hw.boot_reset_debug
    rst_net_for_hdr: str | None = None
    reset_sch_items: list[dict[str, Any]] = []
    if brd.reset_pin is not None:
        rp = brd.reset_pin
        mcu_nets[rp.pin_number] = rp.net_name
        assigned_pins.add(rp.pin_number)
        rst_net_for_hdr = rp.net_name
        r_rst = _alloc_des("R4", "R")
        c_rst = _alloc_des("C16", "C")
        btn_rail = "GND" if rp.active_low else "3V3"
        reset_sch_items.extend(
            [
                {"des": r_rst, "cid": rp.pull_resistor_lcsc_id, "role": "rst_pull", "anchor_mcu_pin": rp.pin_number, "value": rp.pull_resistor_value, "nets": {"1": rp.pull_target_net, "2": rp.net_name}},
                {"des": c_rst, "cid": rp.rc_cap_lcsc_id, "role": "rst_cap", "anchor_mcu_pin": rp.pin_number, "value": rp.rc_cap_value, "nets": {"1": rp.net_name, "2": btn_rail}},
                {"des": sw_rst_des, "cid": sw_cid, "role": "sw_en", "nets": {"1": rp.net_name, "2": btn_rail}},
            ]
        )
        pin_migration.append(
            {
                "old_function": "System Reset / Chip Enable",
                "new_pin": f"{old_mcu_des} Pin {rp.pin_number} ({rp.pin_name})",
                "new_net": rp.net_name,
                "note": f"配 {r_rst}({rp.pull_resistor_value} -> {rp.pull_target_net}) + {c_rst}({rp.rc_cap_value}) RC 延时 + {sw_rst_des} 复位键",
            }
        )

    boot_sch_items: list[dict[str, Any]] = []
    boot_breakout_pins: set[str] = set()
    for idx_b, bp in enumerate(brd.boot_pins):
        mcu_nets[bp.pin_number] = bp.net_name
        assigned_pins.add(bp.pin_number)
        if bp.also_breakout_to_header:
            boot_breakout_pins.add(bp.pin_number)
        r_bt = _alloc_des("R8" if idx_b == 0 else "", "R")
        boot_sch_items.append(
            {
                "des": r_bt,
                "cid": bp.pull_resistor_lcsc_id,
                "role": "boot",
                "anchor_mcu_pin": bp.pin_number,
                "value": bp.pull_resistor_value,
                "nets": {"1": bp.pull_target_net, "2": bp.net_name},
            }
        )
        if bp.attach_boot_button:
            boot_sch_items.append(
                {"des": sw_boot_des, "cid": sw_cid, "role": "sw_boot", "nets": {"1": bp.net_name, "2": bp.button_target_net}}
            )
        pin_migration.append(
            {
                "old_function": f"Boot / Strapping ({bp.pin_name})",
                "new_pin": f"{old_mcu_des} Pin {bp.pin_number} ({bp.pin_name})",
                "new_net": bp.net_name,
                "note": f"配 {r_bt}({bp.pull_resistor_value} 默认拉至 {bp.pull_target_net})"
                + (f" + {sw_boot_des} 启动键 (-> {bp.button_target_net})" if bp.attach_boot_button else ""),
            }
        )

    dbg = brd.debug_interface
    # Native USB D+/D- (assigned before UART so shared pins prioritize native USB differential pair)
    has_native_usb = bool(dbg.usb_dp_pin and dbg.usb_dm_pin and dbg.usb_dp_pin not in assigned_pins and dbg.usb_dm_pin not in assigned_pins)
    usb_breakout_pins: set[str] = set()
    if has_native_usb and dbg.usb_dp_pin and dbg.usb_dm_pin:
        mcu_nets[dbg.usb_dm_pin] = "USB_D_N"
        mcu_nets[dbg.usb_dp_pin] = "USB_D_P"
        assigned_pins.update({dbg.usb_dm_pin, dbg.usb_dp_pin})
        usb_breakout_pins.update({dbg.usb_dm_pin, dbg.usb_dp_pin})
        pin_migration.append(
            {
                "old_function": "Native USB Differential Pair (D-/D+)",
                "new_pin": f"{old_mcu_des} Pin {dbg.usb_dm_pin} / Pin {dbg.usb_dp_pin}",
                "new_net": "USB_D_N / USB_D_P",
                "note": "90Ω 紧耦合等长差分对引出至排针相邻槽位",
            }
        )

    # Native SWD / Single-wire debug pins
    dbg_hdr_nets = {"1": "GND", "2": "TXD0", "3": "RXD0", "4": "3V3"}
    if dbg.swd_dio_pin and dbg.swd_clk_pin and dbg.swd_dio_pin not in assigned_pins and dbg.swd_clk_pin not in assigned_pins:
        mcu_nets[dbg.swd_dio_pin] = "SWDIO"
        mcu_nets[dbg.swd_clk_pin] = "SWCLK"
        assigned_pins.update({dbg.swd_dio_pin, dbg.swd_clk_pin})
        dbg_hdr_nets = {"1": "GND", "2": "SWDIO", "3": "SWCLK", "4": "3V3"}
        pin_migration.append(
            {
                "old_function": "Native SWD Debug Interface",
                "new_pin": f"{old_mcu_des} Pin {dbg.swd_dio_pin}(SWDIO) / Pin {dbg.swd_clk_pin}(SWCLK)",
                "new_net": "SWDIO / SWCLK",
                "note": f"直连 4P 调试排针 {dbg_hdr_des} (1=GND, 2=SWDIO, 3=SWCLK, 4=3V3)",
            }
        )
    elif dbg.single_wire_debug_pin and dbg.single_wire_debug_pin not in assigned_pins:
        mcu_nets[dbg.single_wire_debug_pin] = "DBG_SDI"
        assigned_pins.add(dbg.single_wire_debug_pin)
        dbg_hdr_nets = {"1": "GND", "2": "DBG_SDI", "3": rst_net_for_hdr or "3V3", "4": "3V3"}

    # UART Bridge (TXD0 / RXD0) -> pick dedicated UART pins if free, else two right-hemisphere UART/GPIO pins
    tx_pin = dbg.uart_tx_pin if (dbg.uart_tx_pin and dbg.uart_tx_pin not in assigned_pins) else None
    rx_pin = dbg.uart_rx_pin if (dbg.uart_rx_pin and dbg.uart_rx_pin not in assigned_pins and dbg.uart_rx_pin != tx_pin) else None
    if tx_pin is None or rx_pin is None:
        free_io_cands = sorted(
            [
                spec
                for pnum, spec in hw.io_mux_matrix.items()
                if pnum not in assigned_pins and spec.usable_as_general_io
            ],
            key=lambda s: (
                0 if "UART" in s.capabilities else 1,
                0 if s.rel_x >= 0 else 1,
                s.rel_y,
            ),
        )
        if tx_pin is None and free_io_cands:
            tx_pin = free_io_cands[0].pin_number
            free_io_cands = [s for s in free_io_cands if s.pin_number != tx_pin]
        if rx_pin is None and free_io_cands:
            rx_pin = free_io_cands[0].pin_number

    uart_breakout_pins: set[str] = set()
    if tx_pin and rx_pin:
        mcu_nets[tx_pin] = "TXD0"
        mcu_nets[rx_pin] = "RXD0"
        assigned_pins.update({tx_pin, rx_pin})
        if clk.is_integrated_rf_module:
            uart_breakout_pins.update({tx_pin, rx_pin})
        pin_migration.append(
            {
                "old_function": f"USB-UART Bridge ({uart_des} CH340X)",
                "new_pin": f"{old_mcu_des} Pin {tx_pin}(TX) / Pin {rx_pin}(RX)",
                "new_net": "TXD0 / RXD0",
                "note": f"与 {uart_des} Pin 8(TXD)->RXD0、Pin 9(RXD)->TXD0 交叉互联",
            }
        )

    # User LED & User Button -> pick two bottom/right usable general IO pins
    free_general_io = [
        spec
        for pnum, spec in hw.io_mux_matrix.items()
        if pnum not in assigned_pins and spec.usable_as_general_io
    ]
    bottom_right_io = sorted(
        free_general_io,
        key=lambda s: (0 if s.physical_side in ("BOTTOM", "RIGHT") else 1, s.rel_y, -s.rel_x),
    )
    led_usr_net = "LED_USR_IO"
    btn_usr_net = "BTN_USR_IO"
    led_usr_pin: str | None = None
    btn_usr_pin: str | None = None
    if len(bottom_right_io) >= 2:
        # Prefer right-most bottom pins for clean downward routing to LED/Switch island
        cands_br = sorted(bottom_right_io[:6], key=lambda s: (-s.rel_x, s.rel_y))
        led_spec = cands_br[0]
        btn_spec = cands_br[1]
        led_usr_pin = led_spec.pin_number
        btn_usr_pin = btn_spec.pin_number
        led_usr_net = _clean_signal_net_name(led_spec.pin_name, f"GPIO_{led_usr_pin}")
        btn_usr_net = _clean_signal_net_name(btn_spec.pin_name, f"GPIO_{btn_usr_pin}")
        if btn_usr_net == led_usr_net:
            btn_usr_net = f"{btn_usr_net}_{btn_usr_pin}"
        mcu_nets[led_usr_pin] = led_usr_net
        mcu_nets[btn_usr_pin] = btn_usr_net
        assigned_pins.update({led_usr_pin, btn_usr_pin})
        pin_migration.append(
            {
                "old_function": f"User LED ({led_usr_des}) & User Button ({sw_usr_des})",
                "new_pin": f"{old_mcu_des} Pin {led_usr_pin} ({led_spec.pin_name}) / Pin {btn_usr_pin} ({btn_spec.pin_name})",
                "new_net": f"{led_usr_net} / {btn_usr_net}",
                "note": "避开高阻/弱驱动与启动陷阱脚，就近连接底部指示灯与硬件消抖按键",
            }
        )

    # Assign clean net names to all remaining usable general IO pins
    used_net_names = set(mcu_nets.values()) | {"5V", "3V3", "GND", "CC1", "CC2", "USB_P", "USB_N", "LED1_K", "LED2_K", "SW3_N"}
    general_breakout_pins: set[str] = set()
    for pnum, spec in hw.io_mux_matrix.items():
        if pnum in assigned_pins or not spec.usable_as_general_io:
            continue
        cand_net = _clean_signal_net_name(spec.pin_name, f"IO_{pnum}")
        if cand_net in used_net_names:
            cand_net = f"{cand_net}_{pnum}"
        used_net_names.add(cand_net)
        mcu_nets[pnum] = cand_net
        assigned_pins.add(pnum)
        general_breakout_pins.add(pnum)

    # --- Bipartite Minimum-Crossing Hemisphere Assignment onto Left (H2) & Right (H3) 20P Headers ---
    # Eligible breakout pins: general IOs + user LED/BTN IOs + boot breakout pins + native USB pair + RF module UART0
    breakout_pool = (
        general_breakout_pins
        | ({led_usr_pin} if led_usr_pin else set())
        | ({btn_usr_pin} if btn_usr_pin else set())
        | boot_breakout_pins
        | usb_breakout_pins
        | uart_breakout_pins
    )

    left_pool: list[PinCapabilitySpec] = []
    right_pool: list[PinCapabilitySpec] = []
    for pnum in breakout_pool:
        sp = hw.io_mux_matrix[pnum]
        if sp.rel_x < -1e-4:
            left_pool.append(sp)
        else:
            right_pool.append(sp)

    # Keep native USB diff pair together on the SAME header so `route_diff_pair_coupled` has adjacent slots!
    if len(usb_breakout_pins) == 2:
        u_specs = [hw.io_mux_matrix[p] for p in usb_breakout_pins]
        avg_ux = 0.5 * (u_specs[0].rel_x + u_specs[1].rel_x)
        # On 3-sided RF modules where left bottom meets bottom row, route USB pair to Right header if Left is already full
        put_usb_right = (avg_ux >= -1e-4) or (clk.is_integrated_rf_module and len(left_pool) > 17)
        for us in u_specs:
            left_pool = [x for x in left_pool if x.pin_number != us.pin_number]
            right_pool = [x for x in right_pool if x.pin_number != us.pin_number]
            if put_usb_right:
                right_pool.append(us)
            else:
                left_pool.append(us)

    def _hemisphere_unwrap_key(s: PinCapabilitySpec) -> tuple[int, float]:
        # Unwrap Top-Center (|x|=0) -> Top-Corner (|x|=1) -> Side (y=+1..-1) -> Bottom-Corner (-|x|=-1) -> Bottom-Center (0)
        if s.physical_side == "TOP":
            return (0, abs(s.rel_x))
        if s.physical_side in ("LEFT", "RIGHT"):
            return (1, -s.rel_y)
        return (2, -abs(s.rel_x))

    left_pool.sort(key=_hemisphere_unwrap_key)
    right_pool.sort(key=_hemisphere_unwrap_key)

    # Rebalance across bottom/top boundary if one side exceeds header capacity while the other has spare slots
    left_cap = 16 if (rst_net_for_hdr and clk.is_integrated_rf_module) else 17
    right_cap = 16
    while len(left_pool) > left_cap and len(right_pool) < right_cap:
        right_pool.append(left_pool.pop())
        right_pool.sort(key=_hemisphere_unwrap_key)
    while len(right_pool) > right_cap and len(left_pool) < left_cap:
        left_pool.append(right_pool.pop())
        left_pool.sort(key=_hemisphere_unwrap_key)

    left_selected = left_pool[:left_cap]
    right_selected = right_pool[:right_cap]

    # Any surplus general IO pins beyond 2x20P header capacity are safely left unconnected (NC) rather than floating wires
    selected_breakout_pnums = {s.pin_number for s in (left_selected + right_selected)}
    for pnum in list(general_breakout_pins):
        if pnum not in selected_breakout_pnums:
            mcu_nets.pop(pnum, None)

    left_hdr_nets: dict[str, str] = {"1": "3V3", "2": "GND"}
    l_slot = 3
    if rst_net_for_hdr and clk.is_integrated_rf_module:
        left_hdr_nets[str(l_slot)] = rst_net_for_hdr
        l_slot += 1
    for s in left_selected:
        left_hdr_nets[str(l_slot)] = mcu_nets[s.pin_number]
        l_slot += 1
    left_hdr_nets["20"] = "GND"
    left_hdr_nc = [str(k) for k in range(1, 21) if str(k) not in left_hdr_nets]

    right_hdr_nets: dict[str, str] = {"1": "5V", "2": "3V3", "3": "GND"}
    r_slot = 4
    for s in right_selected:
        right_hdr_nets[str(r_slot)] = mcu_nets[s.pin_number]
        r_slot += 1
    if "19" not in right_hdr_nets:
        right_hdr_nets["19"] = "3V3"
    right_hdr_nets["20"] = "GND"
    right_hdr_nc = [str(k) for k in range(1, 21) if str(k) not in right_hdr_nets]

    pin_migration.append(
        {
            "old_function": f"Left 20P Breakout Header ({left_hdr_des})",
            "new_pin": f"{len(left_selected)} pins ({', '.join(mcu_nets[s.pin_number] for s in left_selected[:6])}{'...' if len(left_selected) > 6 else ''})",
            "new_net": f"{left_hdr_des} Pin 3..{l_slot - 1}",
            "note": "左半球引脚按逆时针单调顺排映射，保证 0 飞线交叉",
        }
    )
    pin_migration.append(
        {
            "old_function": f"Right 20P Breakout Header ({right_hdr_des})",
            "new_pin": f"{len(right_selected)} pins ({', '.join(mcu_nets[s.pin_number] for s in right_selected[:6])}{'...' if len(right_selected) > 6 else ''})",
            "new_net": f"{right_hdr_des} Pin 4..{r_slot - 1}",
            "note": "右半球引脚按顺时针单调顺排映射，保证 0 飞线交叉",
        }
    )

    mcu_nc = sorted(
        [pnum for pnum in target_profile.pins if pnum not in mcu_nets],
        key=lambda x: (int(x) if x.isdigit() else 9999, x),
    )

    # Synthesize MCU Decoupling Capacitors (1 bulk + 1 HF 100nF per supply cluster anchor)
    mcu_decoup_items: list[dict[str, Any]] = []
    primary_sup_anchor = hw.power_domains.decoupling_anchor_pins[0] if hw.power_domains.decoupling_anchor_pins else "1"
    c_bulk_mcu = _alloc_des("C8", "C")
    mcu_decoup_items.append(
        {
            "des": c_bulk_mcu,
            "cid": "C15850",
            "role": "mcu_cap",
            "anchor_mcu_pin": primary_sup_anchor,
            "value": "10uF",
            "nets": {"1": "3V3", "2": "GND"},
        }
    )
    hf_des_list: list[str] = []
    for idx_a, anc_pin in enumerate(hw.power_domains.decoupling_anchor_pins):
        c_hf = _alloc_des("C7" if idx_a == 0 else "", "C")
        hf_des_list.append(c_hf)
        mcu_decoup_items.append(
            {
                "des": c_hf,
                "cid": hw.power_domains.hf_decoupling_lcsc_id,
                "role": "mcu_cap",
                "anchor_mcu_pin": anc_pin,
                "value": hw.power_domains.hf_decoupling_value,
                "nets": {"1": "3V3", "2": "GND"},
            }
        )
    added.append(
        {
            "designator": " / ".join([c_bulk_mcu] + hf_des_list),
            "part": f"10uF 25V (C15850) + {len(hf_des_list)}x {hw.power_domains.hf_decoupling_value} 50V ({hw.power_domains.hf_decoupling_lcsc_id})",
            "reason": f"紧贴 {old_mcu_des} 各供电簇 ({hw.power_domains.decoupling_anchor_pins}) 放置就近高频与储能退耦电容",
        }
    )

    # Assemble complete non-overlapping Schematic specs (generous spacing including dedicated slot for multi-part U1.2/U1.3!)
    r_cc1 = _alloc_des("R1", "R")
    r_cc2 = _alloc_des("R2", "R")
    c_in_b = _alloc_des("C2", "C")
    c_in_h = _alloc_des("C1", "C")
    c_out_b = _alloc_des("C4", "C")
    c_out_h = _alloc_des("C3", "C")
    c_u1 = _alloc_des("C6", "C")
    c_u2 = _alloc_des("C18", "C")
    r_led1 = _alloc_des("R5", "R")
    r_led2 = _alloc_des("R6", "R")
    r_sw3 = _alloc_des("R10", "R")
    c_sw3 = _alloc_des("C17", "C")

    sch_specs: list[dict[str, Any]] = [
        {"des": old_mcu_des, "cid": hw.lcsc_id, "role": "mcu", "x": 980, "y": -680, "rot": 0, "nets": mcu_nets, "nc": mcu_nc, "mpn": hw.part_number, "pkg": hw.package},
        {"des": left_hdr_des, "cid": left_hdr_cid, "role": "hdr_left", "x": 180, "y": -680, "rot": 0, "nets": left_hdr_nets, "nc": left_hdr_nc},
        {"des": right_hdr_des, "cid": right_hdr_cid, "role": "hdr_right", "x": 2160, "y": -680, "rot": 0, "nets": right_hdr_nets, "nc": right_hdr_nc},
        {"des": dbg_hdr_des, "cid": dbg_hdr_cid, "role": "hdr_dbg", "x": 2160, "y": -1240, "rot": 0, "nets": dbg_hdr_nets},
        {
            "des": usb_des,
            "cid": usb_cid,
            "role": "usb",
            "x": 180,
            "y": 260,
            "rot": 0,
            "nets": {
                "A1B12": "GND", "B1A12": "GND", "13": "GND", "14": "GND",
                "S1": "GND", "S2": "GND", "S3": "GND", "S4": "GND",
                "A4B9": "5V", "B4A9": "5V", "A5": "CC1", "B5": "CC2",
                "A6": "USB_P", "B6": "USB_P", "A7": "USB_N", "B7": "USB_N",
            },
            "nc": ["A8", "B8"],
        },
        {"des": r_cc1, "cid": "C23186", "role": "usb_cc", "x": 600, "y": 340, "rot": 0, "nets": {"1": "CC1", "2": "GND"}},
        {"des": r_cc2, "cid": "C23186", "role": "usb_cc", "x": 600, "y": 180, "rot": 0, "nets": {"1": "CC2", "2": "GND"}},
        {"des": ldo_des, "cid": ldo_cid, "role": "ldo", "x": 1180, "y": 260, "rot": 0, "nets": {"1": "GND", "2": "3V3", "3": "5V", "4": "3V3"}},
        {"des": c_in_b, "cid": "C45783", "role": "pwr_in", "x": 880, "y": 340, "rot": 0, "nets": {"1": "5V", "2": "GND"}},
        {"des": c_in_h, "cid": "C14663", "role": "pwr_in", "x": 880, "y": 180, "rot": 0, "nets": {"1": "5V", "2": "GND"}},
        {"des": c_out_b, "cid": "C45783", "role": "pwr_out", "x": 1480, "y": 340, "rot": 0, "nets": {"1": "3V3", "2": "GND"}},
        {"des": c_out_h, "cid": "C14663", "role": "pwr_out", "x": 1480, "y": 180, "rot": 0, "nets": {"1": "3V3", "2": "GND"}},
        {
            "des": uart_des,
            "cid": uart_cid,
            "role": "uart",
            "x": 1920,
            "y": 260,
            "rot": 0,
            "nets": {"1": "USB_P", "2": "USB_N", "3": "GND", "7": "3V3", "8": "RXD0", "9": "TXD0", "10": "3V3"}
            if (tx_pin and rx_pin)
            else {"1": "USB_P", "2": "USB_N", "3": "GND", "7": "3V3", "10": "3V3"},
            "nc": ["4", "5", "6"] if (tx_pin and rx_pin) else ["4", "5", "6", "8", "9"],
        },
        {"des": c_u1, "cid": "C14663", "role": "uart_cap", "x": 2240, "y": 340, "rot": 0, "nets": {"1": "3V3", "2": "GND"}},
        {"des": c_u2, "cid": "C14663", "role": "uart_cap", "x": 2240, "y": 180, "rot": 0, "nets": {"1": "3V3", "2": "GND"}},
        {"des": led_pwr_des, "cid": led_cid, "role": "led_pwr", "x": 760, "y": -1340, "rot": 0, "nets": {"1": "LED1_K", "2": "3V3"}},
        {"des": r_led1, "cid": "C21190", "role": "led_pwr_r", "x": 1040, "y": -1340, "rot": 0, "nets": {"1": "LED1_K", "2": "GND"}},
        {"des": led_usr_des, "cid": led_cid, "role": "led_usr", "x": 760, "y": -1520, "rot": 0, "nets": {"1": "LED2_K", "2": "3V3"}},
        {"des": r_led2, "cid": "C21190", "role": "led_usr_r", "x": 1040, "y": -1520, "rot": 0, "nets": {"1": "LED2_K", "2": led_usr_net if led_usr_pin else "GND"}},
        {"des": r_sw3, "cid": "C21190", "role": "sw_usr_r", "x": 1380, "y": -1340, "rot": 0, "nets": {"1": btn_usr_net if btn_usr_pin else "3V3", "2": "SW3_N"}},
        {"des": sw_usr_des, "cid": sw_cid, "role": "sw_usr", "x": 1660, "y": -1340, "rot": 0, "nets": {"1": "SW3_N", "2": "GND"}},
        {"des": c_sw3, "cid": "C14663", "role": "sw_usr_c", "x": 1660, "y": -1520, "rot": 0, "nets": {"1": "SW3_N", "2": "GND"}},
    ]

    # Place dynamic contract-synthesized items neatly in dedicated Schematic subcircuit grid rows
    dyn_groups = mcu_decoup_items + reset_sch_items + boot_sch_items + special_sch_items + crystal_sch_items
    for idx_d, item in enumerate(dyn_groups):
        col = idx_d % 6
        row = idx_d // 6
        item["x"] = 180 + col * 340
        item["y"] = -1760 - row * 220
        item["rot"] = 0
        sch_specs.append(item)

    # Track explicitly which `part.reusable_peripherals` components were preserved into `sch_specs` vs dropped unmodeled!
    preserved_reusable_ids: set[str] = set()
    if usb_comp is not None:
        preserved_reusable_ids.add(usb_comp.id)
    if uart_comp is not None:
        preserved_reusable_ids.add(uart_comp.id)
    for hc in headers_20p[:2]:
        preserved_reusable_ids.add(hc.id)
    for hc in headers_dbg[:1]:
        preserved_reusable_ids.add(hc.id)
    for lc in leds[:2]:
        preserved_reusable_ids.add(lc.id)
    if len(switches) >= 1 and brd.reset_pin is not None:
        preserved_reusable_ids.add(switches[0].id)
    if len(switches) >= 2 and any(bp.attach_boot_button for bp in brd.boot_pins):
        preserved_reusable_ids.add(switches[1].id)
    if len(switches) >= 3:
        preserved_reusable_ids.add(switches[2].id)

    # Companion passives directly supporting a preserved USB/UART/LED/Switch peripheral are covered by its synthesized block
    preserved_companion_nets: set[str] = set()
    for pc in part.reusable_peripherals:
        if pc.id in preserved_reusable_ids:
            for p in doc.pads.values():
                if pad_belongs_to_comp_id(p.id, pc.id) and p.net_name:
                    nu = p.net_name.strip().upper()
                    if nu not in ("", "GND", "3V3", "+3V3", "3.3V", "5V", "+5V", "VCC", "VDD"):
                        preserved_companion_nets.add(nu)
    for c in part.reusable_peripherals:
        if c.id in preserved_reusable_ids:
            continue
        des_u = c.designator.upper()
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id)]
        cnets_u = {p.net_name.strip().upper() for p in cpads if p.net_name}
        if des_u.startswith(("R", "C")) and len(cpads) == 2:
            if (cnets_u & {"CC1", "CC2"}) and usb_comp is not None:
                preserved_reusable_ids.add(c.id)
            elif (cnets_u & preserved_companion_nets) and (leds or switches):
                preserved_reusable_ids.add(c.id)
            elif des_u.startswith("C") and (cnets_u <= {"3V3", "+3V3", "3.3V", "VCC", "VDD", "GND"}):
                preserved_reusable_ids.add(c.id)

    dropped_unmodeled_peripherals: list[dict[str, str]] = []
    for c in part.reusable_peripherals:
        if c.id in preserved_reusable_ids:
            continue
        raw_val = str(
            c.attrs.get("Value")
            or c.attrs.get("Manufacturer Part")
            or c.attrs.get("DeviceName")
            or c.designator
        ).strip()
        if raw_val.startswith("{"):
            m_v = re.search(r'"name"\s*:\s*"([^"]+)"', raw_val)
            raw_val = m_v.group(1) if m_v else c.designator
        pkg_str = str(
            c.attrs.get("Supplier Footprint")
            or c.attrs.get("Package")
            or "UNKNOWN"
        ).strip() or "UNKNOWN"
        c_nets = sorted({p.net_name.strip() for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id) and p.net_name})
        net_note = f"（原板连接网络: {', '.join(c_nets[:5])}）" if c_nets else ""
        dropped_unmodeled_peripherals.append(
            {
                "designator": c.designator,
                "value": raw_val,
                "package": pkg_str,
                "reason": (
                    f"原板外围器件 {c.designator} ({raw_val}){net_note} 未包含在标准最小系统/通用双排针开发板拓扑模型中，"
                    f"本次自动重构未迁入新原理图，请按目标主控外设需求人工评估补回或裁剪。"
                ),
            }
        )

    rec_board_mil = (2100.0, 2800.0) if hw.pin_count >= 80 else (1800.0, 2600.0)

    return {
        "old_mcu_designator": old_mcu_des,
        "old_mcu_part": old_mcu_name,
        "old_mcu_package": old_mcu_pkg,
        "target_mcu_part": hw.part_number,
        "target_mcu_package": hw.package,
        "target_mcu_lcsc": hw.lcsc_id,
        "is_wireless_module": clk.is_integrated_rf_module,
        "has_onboard_antenna": clk.has_onboard_antenna,
        "contract": hw.to_dict(),
        "removed_components": removed,
        "upgraded_components": upgraded,
        "added_components": added,
        "dropped_unmodeled_peripherals": dropped_unmodeled_peripherals,
        "sch_specs": sch_specs,
        "pin_migration_table": pin_migration,
        "recommended_board_mil": rec_board_mil,
        "key_pin_assignments": {
            "user_led_pin": led_usr_pin,
            "user_led_net": led_usr_net if led_usr_pin else "",
            "user_btn_pin": btn_usr_pin,
            "user_btn_net": btn_usr_net if btn_usr_pin else "",
            "boot_btn_pin": next((b.pin_number for b in brd.boot_pins if b.attach_boot_button), None),
            "uart_tx_pin": tx_pin,
            "uart_rx_pin": rx_pin,
            "usb_dm_pin": dbg.usb_dm_pin if has_native_usb else None,
            "usb_dp_pin": dbg.usb_dp_pin if has_native_usb else None,
        },
    }


def _extract_gpio_num_or_pin(pin_spec: McuPinSpec | None, fallback_pnum: str) -> str:
    if pin_spec is not None:
        m_io = re.search(r"(?:GPIO|IO)(\d+)", pin_spec.pin_name, re.IGNORECASE)
        if m_io:
            return m_io.group(1)
    return fallback_pnum


def generate_universal_board_pins_h(
    plan: dict[str, Any],
    target_profile: McuDatasheetProfile,
) -> str:
    """Generate C firmware header `board_pins.h` directly from the universal upgrade plan and pin metadata."""
    target_mcu = plan["target_mcu_part"]
    kp = plan.get("key_pin_assignments") or {}
    mcu_sp = next((s for s in plan["sch_specs"] if s["role"] == "mcu"), None)

    lines = [
        f"/* Auto-generated by RF-Pilot Universal MCU Contract Engine for {target_mcu} */",
        "#pragma once",
        "",
        f'#define BOARD_MCU_PART "{target_mcu}"',
        f'#define BOARD_MCU_PACKAGE "{plan["target_mcu_package"]}"',
    ]

    for macro, pkey, comment in (
        ("BOARD_USER_LED_GPIO", "user_led_pin", "User LED active-low"),
        ("BOARD_USER_BTN_GPIO", "user_btn_pin", "User Button with RC debounce"),
        ("BOARD_BOOT_BTN_GPIO", "boot_btn_pin", "Boot Mode Selection"),
        ("BOARD_UART0_TX_GPIO", "uart_tx_pin", "UART TX -> USB-UART RXD"),
        ("BOARD_UART0_RX_GPIO", "uart_rx_pin", "UART RX -> USB-UART TXD"),
        ("BOARD_USB_DM_GPIO", "usb_dm_pin", "Native USB D-"),
        ("BOARD_USB_DP_GPIO", "usb_dp_pin", "Native USB D+"),
    ):
        pnum = kp.get(pkey)
        if pnum:
            ps = target_profile.pins.get(str(pnum))
            val_tok = _extract_gpio_num_or_pin(ps, str(pnum))
            pname = ps.pin_name if ps else f"Pin {pnum}"
            lines.append(f"#define {macro:21s} {val_tok:<4s} /* {pname} (Pin {pnum}): {comment} */")

    occupied_io_traps = [
        ps
        for ps in target_profile.pins.values()
        if ps.electrical_type.upper() == "IO"
        and ps.is_reserved_or_trap
        and "USB" not in " ".join(ps.functions).upper()
    ]
    if occupied_io_traps:
        labels = []
        for ps in sorted(occupied_io_traps, key=lambda x: (int(x.pin_number) if x.pin_number.isdigit() else 999, x.pin_number)):
            m_io = re.search(r"(?:GPIO|IO)(\d+)", ps.pin_name, re.IGNORECASE)
            labels.append(f"GPIO{m_io.group(1)}" if m_io else ps.pin_name)
        lines.extend(["", f"/* Reserved / internally occupied trap pins (DO NOT USE): {', '.join(labels)} */"])

    lines.append("")
    if mcu_sp:
        for pnum, net in sorted(mcu_sp["nets"].items(), key=lambda kv: (int(kv[0]) if kv[0].isdigit() else 9999, kv[0])):
            if net in ("GND", "3V3", "5V"):
                continue
            cname = re.sub(r"[^A-Za-z0-9]+", "_", net).upper()
            lines.append(f"#define PIN_MCU_{cname:14s} {pnum:>3s}  /* {target_mcu} Pin {pnum} -> {net} */")
    return "\n".join(lines) + "\n"
