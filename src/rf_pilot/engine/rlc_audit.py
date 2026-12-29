"""Deterministic R / L / C Physical Parameter Parser, RF ABCD Matching Solver & Value Sign-Off Engine.

Unlocks physics-based component value verification beyond pure copper geometry:
1. Exact SI physical value parsers (`Ω`, `F`, `H`) across schematic `Value`, `LCSC Part Name`, `Description`,
   Euro notation (`4K7`, `4R7`, `3n9`, `2p2`), and EIA codes.
2. Tag/Pin/Footprint-based component role classifier (`classify_component_role`) immune to non-standard
   designators (e.g. an SMA connector or terminal block named `U5`, or an SPI DAC IC named `P1`).
3. 2-Port Complex ABCD Matrix RF Matching & S11/S21 Solver + RF DC-block/inductor unit-typo (`nH` vs `uH`) audit.
4. Power/Regulator (`FB/ADJ` divider ratio, power series high-R, DC-DC `nH` inductor typo, pF decoupling vs μF bulk),
   Clock/Reset (`pF` crystal load cap vs `100nF` typo, `EN/NRST` `τ = R*C`), Type-C `5.1kΩ`, I2C pull-up, and LED Ohm's law.
"""

from __future__ import annotations

import cmath
import math
import re
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Any

from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument
from rf_pilot.physics.impedance import (
    C0_M_PER_S,
    _conductor_loss_db_per_m,
    _dielectric_loss_db_per_m,
    microstrip_impedance,
)
from rf_pilot.physics.stackups import resolve_stackup_with_source
from .pi_emc import DCDC_IC_KEYWORDS, TVS_KEYWORDS, _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name, _is_rf_connector, discover_rf_chains


_RES_UNIT_MULT = {
    "m": 1e-3,
    "": 1.0,
    "r": 1.0,
    "k": 1e3,
    "meg": 1e6,
    "M": 1e6,
    "g": 1e9,
}

_CAP_UNIT_MULT = {
    "p": 1e-12,
    "n": 1e-9,
    "u": 1e-6,
    "μ": 1e-6,
    "m": 1e-3,
    "": 1.0,
}

_IND_UNIT_MULT = {
    "p": 1e-12,
    "n": 1e-9,
    "u": 1e-6,
    "μ": 1e-6,
    "m": 1e-3,
    "": 1.0,
}


@dataclass
class RlcFinding:
    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "rlc_rf" | "rlc_power" | "rlc_clock_reset" | "rlc_interface"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


def format_resistance(ohms: float) -> str:
    if ohms == 0.0:
        return "0Ω"
    if ohms < 1.0:
        return f"{ohms * 1e3:.3g}mΩ"
    if ohms < 1e3:
        return f"{ohms:.4g}Ω"
    if ohms < 1e6:
        return f"{ohms / 1e3:.4g}kΩ"
    return f"{ohms / 1e6:.4g}MΩ"


def format_capacitance(farads: float) -> str:
    if farads < 1e-9:
        return f"{farads * 1e12:.4g}pF"
    if farads < 1e-6:
        return f"{farads * 1e9:.4g}nF"
    return f"{farads * 1e6:.4g}μF"


def format_inductance(henries: float) -> str:
    if henries < 1e-6:
        return f"{henries * 1e9:.4g}nH"
    if henries < 1e-3:
        return f"{henries * 1e6:.4g}μH"
    return f"{henries * 1e3:.4g}mH"


def _candidate_value_strings(comp: ComponentPrimitive, specific_key: str) -> list[str]:
    out: list[str] = []
    for k in ("Value", specific_key, "LCSC Part Name", "Description", "Manufacturer Part"):
        v = comp.attrs.get(k)
        if v is not None:
            s = str(v).strip()
            if s and not s.startswith("={"):
                out.append(s)
    dname = _extract_device_name(comp)
    if dname:
        out.append(dname)
    return out


_DNP_TOKENS = {
    "NC",
    "N/C",
    "DNP",
    "DNS",
    "DNI",
    "NF",
    "NM",
    "NO FIT",
    "NOFIT",
    "NOT POPULATED",
    "DO NOT POPULATE",
    "不贴",
    "不焊",
    "不焊接",
    "空贴",
    "预留",
}


def is_component_dnp(comp: ComponentPrimitive) -> bool:
    """Return True when a component is marked Do-Not-Populate / Not-Connected (e.g. Pi-match shunt placeholder `NC`)."""
    for key in ("Value", "Mount Type", "Mounted", "BOM", "Supplier Part"):
        raw = comp.attrs.get(key)
        if raw is None:
            continue
        s = str(raw).strip().upper()
        if s in _DNP_TOKENS or s.startswith(("DNP ", "NC ", "DNS ", "DNI ", "不贴", "不焊")):
            return True
    return False


def _strip_lcsc_suffix(mpn: str) -> str:
    return re.sub(r"_C\d+$", "", mpn.strip().upper())


def _decode_eia_digit_code(code: str, base_unit: float) -> float | None:
    """Decode 3- or 4-digit EIA value code (e.g. '104' -> 10*10^4 * base, '4701' -> 470*10^1 * base, '2R2' -> 2.2 * base, 'R47' -> 0.47 * base)."""
    s = code.strip().upper()
    if s.startswith("R") and s[1:].isdigit():
        return float(f"0.{s[1:]}") * base_unit
    if "R" in s:
        m_r = re.fullmatch(r"(\d+)R(\d+)", s)
        if m_r:
            return float(f"{m_r.group(1)}.{m_r.group(2)}") * base_unit
        return None
    if re.fullmatch(r"0{3,4}", s):
        return 0.0
    if len(s) == 3 and s.isdigit():
        return float(s[:2]) * (10 ** int(s[2])) * base_unit
    if len(s) == 4 and s.isdigit():
        return float(s[:3]) * (10 ** int(s[3])) * base_unit
    return None


def _decode_resistor_mpn_ohm(mpn: str) -> float | None:
    """Decode resistance from standard SMD resistor / trimmer MPNs when schematic Value is omitted."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    # 1) Uni-Royal / Royalohm: 0402WGF4701TCE (4.7k), 0402WGF220JTCE (22R), 0805W8F0000T5E (0R), 0603WAF4R70T5E
    m = re.match(r"^(?:0201|0402|0603|0805|1206|1210|2010|2512)W[A-Z0-9]{2}(0000|\d+R\d+|\d{4}|\d{3})(?:[JFGKMT]|$)", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1.0)
    # 2) Yageo RC/RT/RL series: RC0402FR-07240RL (240R), RC0402FR-0710KL (10k), RC0603JR-070RL (0R), RC0402FR-074K7L (4.7k)
    m = re.match(r"^R[CTLV]\d{4}[A-Z]{2}-\d{2}([0-9]+(?:[RKM][0-9]*)?)L?$", s)
    if m:
        tok = m.group(1)
        if tok in ("0R", "0"):
            return 0.0
        m_eu = re.fullmatch(r"(\d+)([RKM])(\d*)", tok)
        if m_eu:
            whole, sep, frac = m_eu.groups()
            num = float(f"{whole}.{frac}") if frac else float(whole)
            return num * (1.0 if sep == "R" else (1e3 if sep == "K" else 1e6))
    # 3) Vishay CRCW: CRCW040210K0FKED (10k), CRCW04020000Z0ED (0R), CRCW06034R70FKEA (4.7R)
    m = re.match(r"^CRCW\d{4}(0000Z|\d+[RKM]\d+)[A-Z0-9]{3,5}$", s)
    if m:
        tok = m.group(1)
        if tok.startswith("0000"):
            return 0.0
        m_eu = re.fullmatch(r"(\d+)([RKM])(\d+)", tok)
        if m_eu:
            whole, sep, frac = m_eu.groups()
            return float(f"{whole}.{frac}") * (1.0 if sep == "R" else (1e3 if sep == "K" else 1e6))
    # 4) Panasonic ERJ: ERJ2GE0R00X (0R), ERJ2RKF1002X (10k), ERJ3GEYJ472V (4.7k)
    m = re.match(r"^ERJ[0-9A-Z]{3,5}?(0R00|\d+R\d+|\d{3,4})[VX]$", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1.0)
    # 5) Ralec RMC: RMC04021M5%N (1M), RMC040210K1%N (10k)
    m = re.match(r"^RMC\d{4}(\d+(?:\.\d+)?)([RKM]?)\d+%", s)
    if m:
        num, sep = float(m.group(1)), m.group(2)
        return num * (1e6 if sep == "M" else (1e3 if sep == "K" else 1.0))
    # 5b) FOJAN / Fenghua thick-film SMD resistors: FRC0603F3601TS (3.6k), FRC0402J103TS (10k), FRC0603F4R70TS (4.7R), FRC0603J000TS (0R)
    m = re.match(r"^FRC(?:0201|0402|0603|0805|1206|1210|2010|2512)[BDFGJK](0000|000|R\d+|\d+R\d+|\d{4}|\d{3})(?:[A-Z]{1,4}|$)", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1.0)
    # 6) Bourns / precision cermet trimmer potentiometers: JT3296X-1-502LF (5k), 3296W-1-103LF (10k)
    m = re.search(r"(?:3296|3266|3362|3386)[A-Z0-9-]*-([1-9]\d[0-6])(?:[A-Z]|$)", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1.0)
    return None


def _decode_capacitor_mpn_farad(mpn: str) -> float | None:
    """Decode capacitance from standard MLCC MPNs (Samsung CL, Yageo CC, Fenghua/Walsin, Murata GRM, TDK CGA, Taiyo Yuden)."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    # 1) Samsung CL series: CL05A475MQ5NRNC (4.7uF), CL21A106KAYNNNE (10uF), CL05C0R5CB5NNNC (0.5pF)
    m = re.match(r"^CL\d{2}[A-Z](\d{2}[0-7]|\dR\d)[A-Z0-9]{6,10}$", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-12)
    # 2) Yageo CC series: CC0603KRX7R9BB104 (100nF), CC0402JRNPO9BN220 (22pF)
    m = re.match(r"^CC\d{4}[A-Z]{2}(?:NPO|NP0|C0G|X5R|X7R|X6S|Y5V)[0-9A-Z]{3}(\d{2}[0-7]|\dR\d)$", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-12)
    # 3) Fenghua / Walsin / TDK CGA / FCC: 0402CG220J500NT (22pF), 0402B681K500NT (680pF), 0603X106M100CT (10uF)
    m = re.match(
        r"^(?:FCC|CGA)?(?:0201|0402|0603|0805|1206|1210)(?:CG|NP0|NPO|X5R|X7R|X6S|Y5V|B|X|F|Y)(\d{2}[0-7]|\dR\d)[A-Z]\d{2,3}[A-Z0-9]*$",
        s,
    )
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-12)
    # 4) Murata GRM / GCM / GJM: GRM155R71C104KA88D (100nF), GJM1555C1H2R2WB01D (2.2pF)
    m = re.match(r"^(?:GRM|GCM|GJM)\d{2}[A-Z0-9]{4}(\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9]{3,6}$", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-12)
    # 5) Taiyo Yuden xMK series: JMK063ABJ105MP-F (1uF), LMK107BJ106MALTD (10uF)
    m = re.match(r"^[JLETMUAG]MK\d{3}[A-Z0-9]{2,4}(\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9-]*$", s)
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-12)
    return None


def _decode_inductor_mpn_henry(mpn: str) -> float | None:
    """Decode inductance from standard RF & power inductor MPNs (Murata LQW/LQG, TDK MLP/VLS/SLF, Sunlord SWPA/WPN, FXL/MCS)."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    # 1) RF nH inductors (Murata LQW18AN47NG00D -> 47nH, LQG15HS2N2S02D -> 2.2nH, SDFL1005Q15NJTF -> 15nH)
    m = re.match(r"^(?:LQW|LQG|LQP|SDFL|MLG|HK)\d{2,4}[A-Z]{1,3}(\d+N\d*|\d+R\d+|R\d+)[A-Z0-9]+$", s)
    if m:
        tok = m.group(1)
        if "N" in tok:
            w, f = tok.split("N", 1)
            return float(f"{w}.{f}" if f else w) * 1e-9
        if tok.startswith("R"):
            return float(f"0.{tok[1:]}") * 1e-6
        if "R" in tok:
            w, f = tok.split("R", 1)
            return float(f"{w}.{f}") * 1e-6
    # 2) Power uH inductors (MLP2520S4R7MT0S1 -> 4.7uH, WPN252012HR24MT -> 0.24uH, WPN252012H100MT -> 10uH, MCS20FC-R47MHC -> 0.47uH, FXL0420-6R8-M -> 6.8uH)
    m = re.match(
        r"^(?:MLP|VLS|SLF|SPM|SWPA|MWSA|WPN|FXL|MCS|SRP|IHLP|XAL|XFL|NRS|SRN|LQH)[0-9A-Z]+?(?:-)?(R\d+|\d+R\d+|[1-9]\d[0-2])(?:-)?[MKTN][A-Z0-9]*$",
        s,
    )
    if m:
        return _decode_eia_digit_code(m.group(1), 1e-6)
    return None


def parse_resistance_ohm(comp: ComponentPrimitive) -> float | None:
    """Parse exact resistance in Ohms from a resistor component's attributes."""
    for idx, raw in enumerate(_candidate_value_strings(comp, "Resistance")):
        # 1) Explicit unit token: e.g. 5.1kΩ, 100mΩ, 4.7K, 100R, 0Ω, 0R, 1MΩ
        m_zero = re.search(r"(?<![A-Za-z0-9.])0(?:\.0+)?\s*(?:Ω|ohm|ohms|R)\b", raw, flags=re.IGNORECASE)
        if m_zero:
            return 0.0
        if idx == 0 and raw.strip() in ("0", "0.0", "000", "0000"):
            return 0.0

        # Euro notation: 4K7, 4R7, 5K1, 0R05, 2M2 (only on clean Value tokens, not part numbers like CR0201)
        if idx <= 1:
            m_euro = re.fullmatch(r"(\d+)([RrKkMm])(\d+)", raw.strip())
            if m_euro:
                whole, sep, frac = m_euro.groups()
                num = float(f"{whole}.{frac}")
                mult = 1.0 if sep in "Rr" else (1e3 if sep in "Kk" else 1e6)
                return num * mult

        # Explicit Ω / ohm / R / kΩ / MΩ / mΩ
        for m in re.finditer(
            r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*(meg|m|k|K|M|G|R|r)?\s*(Ω|ohm|ohms)?(?![A-Za-z0-9])",
            raw,
        ):
            num_s, prefix_s, ohm_sym = m.groups()
            prefix_s = prefix_s or ""
            ohm_sym = ohm_sym or ""
            # Require either explicit Ω/ohm/R or explicit k/M suffix on primary Value field
            if not ohm_sym and not prefix_s:
                if idx == 0 and re.fullmatch(r"\d+(?:\.\d+)?", raw.strip()):
                    return float(num_s)
                continue
            if not ohm_sym and idx >= 2:
                # Inside LCSC Part Name / DeviceName without Ω symbol, avoid matching "50mW" or "0603"!
                continue
            val = float(num_s)
            if prefix_s == "M" or prefix_s.lower() == "meg":
                mult = 1e6
            elif prefix_s == "m":
                mult = 1e-3 if ohm_sym else 1e6  # bare "1m" on Value usually 1M or 1mΩ if Ω present
            elif prefix_s in ("k", "K"):
                mult = 1e3
            elif prefix_s == "G":
                mult = 1e9
            elif prefix_s in ("R", "r"):
                mult = 1.0
            else:
                mult = 1.0
            return val * mult
        mpn_r = _decode_resistor_mpn_ohm(raw)
        if mpn_r is not None:
            return mpn_r
    return None


_SAMSUNG_VOLT_CODE = {
    "R": 4.0,
    "Q": 6.3,
    "P": 10.0,
    "O": 16.0,
    "A": 25.0,
    "L": 35.0,
    "B": 50.0,
    "C": 100.0,
    "D": 200.0,
    "E": 250.0,
    "G": 500.0,
    "H": 630.0,
    "I": 1000.0,
    "J": 2000.0,
}

_YAGEO_VOLT_CODE = {
    "4": 4.0,
    "5": 6.3,
    "6": 10.0,
    "7": 16.0,
    "8": 25.0,
    "9": 50.0,
    "0": 100.0,
    "A": 200.0,
    "B": 500.0,
    "C": 1000.0,
}

_MURATA_VOLT_CODE = {
    "0E": 2.5,
    "0G": 4.0,
    "0J": 6.3,
    "1A": 10.0,
    "1C": 16.0,
    "1E": 25.0,
    "YA": 35.0,
    "1V": 35.0,
    "1H": 50.0,
    "2A": 100.0,
    "2D": 200.0,
    "2E": 250.0,
    "2W": 450.0,
    "2H": 500.0,
    "3A": 1000.0,
}

_TAIYO_VOLT_CODE = {
    "A": 4.0,
    "J": 6.3,
    "L": 10.0,
    "E": 16.0,
    "T": 25.0,
    "G": 35.0,
    "U": 50.0,
    "H": 100.0,
    "Q": 250.0,
}


def _decode_capacitor_mpn_voltage(mpn: str) -> float | None:
    """Decode rated DC voltage (Volts) from standard MLCC manufacturer part numbers."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    # 1) Samsung CL series: CL05A475MQ5NRNC -> 'Q' = 6.3V, CL21A106KAYNNNE -> 'A' = 25V
    m = re.match(r"^CL\d{2}[A-Z](?:\d{2}[0-7]|\dR\d)[A-Z]([RQPOALBCDEGHIJ])[A-Z0-9]{4,8}$", s)
    if m:
        return _SAMSUNG_VOLT_CODE.get(m.group(1))
    # 2) Yageo CC series: CC0603KRX7R9BB104 -> '9' = 50V
    m = re.match(r"^CC\d{4}[A-Z]{2}(?:NPO|NP0|C0G|X5R|X7R|X6S|Y5V)([4567890ABC])[A-Z]{2}(?:\d{2}[0-7]|\dR\d)$", s)
    if m:
        return _YAGEO_VOLT_CODE.get(m.group(1))
    # 3) Fenghua / Walsin / TDK CGA / FCC: 0402CG220J500NT -> '500' = 50V, 0603X106M100CT -> '100' = 10V, 6R3 -> 6.3V
    m = re.match(
        r"^(?:FCC|CGA)?(?:0201|0402|0603|0805|1206|1210)(?:CG|NP0|NPO|X5R|X7R|X6S|Y5V|B|X|F|Y)(?:\d{2}[0-7]|\dR\d)[A-Z](6R3|\d{3})[A-Z][A-Z0-9]*$",
        s,
    )
    if m:
        vc = m.group(1)
        if vc == "6R3":
            return 6.3
        # TDK CGA uses 3-digit EIA (500=50V, 250=25V, 160=16V, 100=10V) or code (1C=16V already excluded by \d{3})
        v_eia = _decode_eia_digit_code(vc, 1.0)
        if v_eia is not None and 2.5 <= v_eia <= 3000.0:
            return v_eia
    # 4) Murata GRM / GCM / GJM: GRM155R71C104KA88D -> '1C' = 16V, GJM1555C1H2R2WB01D -> '1H' = 50V
    m = re.match(r"^(?:GRM|GCM|GJM)\d{2}[A-Z0-9]{2}(0E|0G|0J|1A|1C|1E|YA|1V|1H|2A|2D|2E|2W|2H|3A)(?:\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9]{3,6}$", s)
    if m:
        return _MURATA_VOLT_CODE.get(m.group(1))
    # 5) Taiyo Yuden xMK series: JMK063ABJ105MP-F -> 'J' = 6.3V
    m = re.match(r"^([AJLETGUHQ])MK\d{3}[A-Z0-9]{2,4}(?:\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9-]*$", s)
    if m:
        return _TAIYO_VOLT_CODE.get(m.group(1))
    return None


def parse_capacitor_voltage_rating(comp: ComponentPrimitive) -> float | None:
    """Parse capacitor DC voltage rating in Volts from `Voltage Rating`, `Value` ('10uF/6.3V'), or MPN."""
    candidates: list[str] = []
    vr_attr = comp.attrs.get("Voltage Rating")
    if vr_attr not in (None, ""):
        candidates.append(str(vr_attr))
    candidates.extend(_candidate_value_strings(comp, "Voltage Rating"))
    for raw in candidates:
        s = raw.strip()
        if not s or s.startswith("={"):
            continue
        # Match explicit voltage tokens like "6.3V", "16VDC", "50V", "2kV", "10uF/25V" (avoiding dielectric "Y5V"/"Z5V")
        for m in re.finditer(r"(?<![A-Za-z0-9.])(\d+(?:\.\d+)?)\s*([kK])?[vV](?:DC)?(?![A-Za-z0-9])", s):
            num_v = float(m.group(1)) * (1000.0 if m.group(2) else 1.0)
            if 1.5 <= num_v <= 5000.0:
                return num_v
        v_mpn = _decode_capacitor_mpn_voltage(s)
        if v_mpn is not None:
            return v_mpn
    return None


def parse_capacitance_farad(comp: ComponentPrimitive) -> float | None:
    """Parse exact capacitance in Farads from a capacitor component's attributes."""
    for idx, raw in enumerate(_candidate_value_strings(comp, "Capacitance")):
        # Euro notation: 2p2, 4u7, 1n5, 3P3
        if idx <= 1:
            m_euro = re.fullmatch(r"(\d+)([pPnNuUμ])(\d+)[fF]?", raw.strip())
            if m_euro:
                whole, sep, frac = m_euro.groups()
                num = float(f"{whole}.{frac}")
                return num * _CAP_UNIT_MULT[sep.lower()]

        for m in re.finditer(r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*([pPnNuUμm])\s*[fF](?![A-Za-z0-9])", raw):
            num_s, u_s = m.groups()
            key = "u" if u_s in ("U", "u", "μ") else u_s.lower()
            return float(num_s) * _CAP_UNIT_MULT[key]

        # Pure 3-digit EIA code on explicit Value field (e.g., "104" = 100nF, "220" = 22pF)
        if idx == 0 and re.fullmatch(r"[1-9]\d[0-7]", raw.strip()):
            s = raw.strip()
            pf = float(s[:2]) * (10 ** int(s[2]))
            return pf * 1e-12

        mpn_c = _decode_capacitor_mpn_farad(raw)
        if mpn_c is not None:
            return mpn_c
    return None


def parse_inductance_henry(comp: ComponentPrimitive) -> float | None:
    """Parse exact inductance in Henries from an inductor component's attributes (excludes ferrite bead Ω)."""
    for idx, raw in enumerate(_candidate_value_strings(comp, "Inductance")):
        if idx <= 1:
            m_euro = re.fullmatch(r"(\d+)([nNuUμm])(\d+)[hH]?", raw.strip())
            if m_euro:
                whole, sep, frac = m_euro.groups()
                num = float(f"{whole}.{frac}")
                key = "u" if sep in ("U", "u", "μ") else sep.lower()
                return num * _IND_UNIT_MULT[key]

        for m in re.finditer(r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*([pPnNuUμm])\s*[hH](?![A-Za-z0-9])", raw):
            num_s, u_s = m.groups()
            key = "u" if u_s in ("U", "u", "μ") else u_s.lower()
            return float(num_s) * _IND_UNIT_MULT[key]

        mpn_l = _decode_inductor_mpn_henry(raw)
        if mpn_l is not None:
            return mpn_l
    return None


def classify_component_role(
    doc: PcbDocument,
    comp_id: str,
    comp_pins: dict[str, dict[str, str]] | None = None,
) -> str:
    """Classify component role from official LCSC DeviceTags, device/footprint title, pin count, and designator.

    Immune to non-standard designator habits (e.g. SMA connector named `U5`, screw terminal named `U3`,
    slide switch named `U5`, or SPI DAC IC named `P1`).
    """
    comp = doc.components.get(comp_id)
    if comp is None:
        return "unknown"

    des = (comp.designator or "").strip()
    u_des = des.upper()
    dev_name = _extract_device_name(comp)
    u_dev = dev_name.upper()
    u_fp = str(comp.attrs.get("FootprintName") or "").upper()
    tags_list = comp.attrs.get("DeviceTags") or []
    tags_str = " ".join(str(t) for t in tags_list).upper()
    lpart = str(comp.attrs.get("LCSC Part Name") or "").upper()
    combined = f"{tags_str} {u_dev} {u_fp} {lpart}"

    if comp_pins is not None:
        pin_cnt = len(comp_pins.get(comp_id, {}))
    else:
        pin_cnt = len(doc.component_pin_nets.get(comp_id, {}))

    # 1. Testpoints, solder jumpers, fiducials, mounting holes
    if (
        any(k in combined for k in ("短接焊盘", "TEST-POINT", "TESTPOINT", "SOLDER_JUMPER", "FIDUCIAL", "定位孔"))
        or u_des.startswith(("TP", "TEST", "FID", "MH"))
    ):
        return "testpoint_or_jumper"

    # 2. Switches / pushbuttons (even if named U5 like MSK12D4G2 on watch_board!)
    if any(k in combined for k in ("按键", "开关", "SWITCH", "TACTILE", "MSK12", "MS-22")) or u_des.startswith(("SW", "KEY")):
        return "switch"

    # 3. Explicit LCSC active IC / regulator taxonomy BEFORE checking connector prefix `P*` (fixes P1 = MCP4921 DAC on Lab1!)
    if any(k in tags_str for k in ("线性稳压器", "LDO")) or any(k in u_dev for k in ("AMS1117", "LM317", "LM1117", "ME6211", "XC6206", "RT9013", "TLV1117", "AP2112", "HT7333")):
        return "ldo"
    if any(k in tags_str for k in ("DC-DC", "开关稳压器")) or any(k in u_dev for k in DCDC_IC_KEYWORDS):
        return "dcdc"
    if any(
        k in tags_str
        for k in ("芯片", "处理器", "单片机", "微控制器", "收发器", "放大器", "逻辑", "存储器", "无线模块", "WIFI", "蓝牙", "ADC", "DAC", "接口芯片", "电源管理")
    ) or any(
        k in u_dev
        for k in ("ESP32", "ESP8266", "STM32", "GD32", "CH340", "CH343", "CP210", "FT232", "RP2040", "NRF52", "SX12", "AP62", "RK35", "MCP49", "TL972", "LM321", "LM358", "NE5532", "MAX27", "ERA-3", "ADE-25")
    ):
        return "ic"

    # 4. Connectors / headers / coaxial RF jacks / screw terminals (even if named U3 / U5!)
    if any(
        k in combined
        for k in (
            "连接器",
            "排针",
            "排母",
            "接线端子",
            "SMA-",
            "SMA_",
            "IPEX",
            "U.FL",
            "TYPE-C",
            "TYPE_C",
            "KF128",
            "HDR-TH",
            "HDR-SMD",
            "CONN-",
            "RJ45",
            "FPC-",
        )
    ):
        return "connector"

    # 5. Transistors (MUST come BEFORE crystals because Chinese '晶体管' = transistor contains '晶体'!)
    if re.match(r"^Q\d+", u_des) or any(k in tags_str for k in ("三极管", "晶体管", "MOS", "场效应管", "BJT", "IGBT")):
        return "transistor"

    # 6. Crystals / oscillators (exclude '晶体管'!)
    if any(k in combined for k in ("晶振", "石英晶体", "无源晶振", "有源晶振", "谐振器", "振荡器", "XTAL", "CRYSTAL")) or re.match(r"^[XY]\d+", u_des):
        return "crystal"

    # 7. TVS / ESD protection diodes/arrays
    if any(k in combined for k in ("TVS", "ESD", "静电")) or u_des.startswith(("TVS", "ESD")) or any(k in u_dev for k in TVS_KEYWORDS):
        return "tvs_esd"

    # 8. LEDs (exclude OLED displays / resistors / capacitors / connectors whose names contain 'OLED_' or 'LED_')
    if (
        u_des.startswith(("LED", "DS"))
        or (
            not u_des.startswith(("R", "C", "L", "J", "H", "P", "U", "CN", "CON"))
            and (
                "发光二极管" in combined
                or bool(re.search(r"(?<![A-Z])LED(?:0|_|-|\b)", combined))
            )
            and "OLED" not in combined
        )
    ):
        return "led"

    # 9. Resistors, Capacitors, Ferrite Beads, Inductors, Diodes
    # If an engineer replaces a ferrite bead footprint (FB*) with a 0Ω jumper resistor, respect the 0R part!
    val_clean = re.sub(r"\s+", "", str(comp.attrs.get("Value") or comp.attrs.get("Name") or "")).upper()
    if val_clean in ("0R", "0Ω", "0OHM", "0.0R", "000", "0R0", "0R00"):
        return "resistor"
    if (
        "磁珠" in combined
        or "FERRITE" in combined
        or u_des.startswith("FB")
        or re.match(r"^(?:BLM|MMZ|MPZ|GZ|CBG|UPZ|FBM)\d{2}", u_dev)
    ):
        return "ferrite_bead"
    if "电阻" in tags_str or re.match(r"^R\d+", u_des):
        return "resistor"
    if "电容" in tags_str or re.match(r"^C\d+", u_des):
        return "capacitor"
    if "电感" in tags_str or re.match(r"^L\d+", u_des):
        return "inductor"
    if "二极管" in tags_str or re.match(r"^D\d+", u_des):
        return "diode"

    # 9. Fallback by pin count & designator
    if u_des.startswith(("USB", "J", "CON", "CN", "ANT", "H")) and pin_cnt <= 24:
        return "connector"
    if pin_cnt >= 5:
        return "ic"
    if u_des.startswith("P") and pin_cnt <= 6:
        return "connector"
    return "other"


# ---------------------------------------------------------------------------
# RF 2-Port ABCD Matrix L / pi / T Matching Network & S11/S21 Solver
# ---------------------------------------------------------------------------
@dataclass
class MatchingElement:
    topology: str  # "series" | "shunt" | "tline"
    kind: str  # "R" | "L" | "C" | "TL"
    value_si: float  # Ohms / Henries / Farads, or physical length in meters for kind == "TL"
    designator: str = ""
    z0_ohm: float = 50.0
    er_eff: float = 1.0
    loss_db_per_cm: float = 0.0


@dataclass
class AbcdMatchingResult:
    freq_ghz: float
    z_load_ohm: float
    z_source_ohm: float
    z_in_real_ohm: float
    z_in_imag_ohm: float
    reflection_mag: float
    s11_db: float
    s21_db: float
    vswr: float
    total_electrical_length_deg: float = 0.0


def evaluate_rf_matching_abcd(
    elements: list[MatchingElement],
    freq_ghz: float,
    z_load_ohm: float = 50.0,
    z_source_ohm: float = 50.0,
) -> AbcdMatchingResult:
    """Cascade lumped R/L/C elements AND distributed lossy microstrip transmission lines using 2x2 complex ABCD matrices."""
    omega = 2.0 * math.pi * max(freq_ghz, 1e-6) * 1e9
    A = complex(1.0, 0.0)
    B = complex(0.0, 0.0)
    C_m = complex(0.0, 0.0)
    D = complex(1.0, 0.0)
    total_elec_deg = 0.0

    for el in elements:
        k = el.kind.upper()
        val = max(el.value_si, 0.0)
        if k == "TL" or el.topology == "tline":
            if val <= 0.0:
                continue
            z0_tl = max(el.z0_ohm, 1.0)
            er_e = max(el.er_eff, 1.0)
            beta = omega * math.sqrt(er_e) / C0_M_PER_S
            alpha_np_per_m = (max(el.loss_db_per_cm, 0.0) * 100.0) / 8.685889638
            gamma_l = complex(alpha_np_per_m, beta) * val
            ch_gl = cmath.cosh(gamma_l)
            sh_gl = cmath.sinh(gamma_l)
            a2 = ch_gl
            b2 = complex(z0_tl, 0.0) * sh_gl
            c2 = sh_gl / complex(z0_tl, 0.0)
            d2 = ch_gl
            total_elec_deg += math.degrees(beta * val)
        else:
            if k == "R":
                z_el = complex(val, 0.0)
            elif k == "L":
                z_el = complex(0.0, omega * val)
            elif k == "C":
                z_el = complex(0.0, -1.0 / max(omega * val, 1e-30))
            else:
                continue

            if el.topology == "series":
                a2, b2, c2, d2 = 1.0 + 0j, z_el, 0j, 1.0 + 0j
            else:  # shunt to GND
                y_el = (1.0 / z_el) if abs(z_el) > 1e-18 else complex(1e18, 0.0)
                a2, b2, c2, d2 = 1.0 + 0j, 0j, y_el, 1.0 + 0j

        A, B, C_m, D = (
            A * a2 + B * c2,
            A * b2 + B * d2,
            C_m * a2 + D * c2,
            C_m * b2 + D * d2,
        )

    zl = complex(z_load_ohm, 0.0)
    zs = complex(z_source_ohm, 0.0)
    denom_zin = C_m * zl + D
    z_in = (A * zl + B) / denom_zin if abs(denom_zin) > 1e-18 else complex(1e12, 0.0)

    gamma = (z_in - zs) / (z_in + zs) if abs(z_in + zs) > 1e-18 else complex(1.0, 0.0)
    g_mag = min(1.0, abs(gamma))
    s11_db = 20.0 * math.log10(max(g_mag, 1e-6))

    # Exact 2-port ABCD -> S21 conversion with real reference impedances Zs, Zl
    denom_s21 = A * zl + B + C_m * zs * zl + D * zs
    s21 = (2.0 * math.sqrt(zs.real * zl.real) / denom_s21) if abs(denom_s21) > 1e-18 else 0j
    s21_db = 20.0 * math.log10(max(abs(s21), 1e-6))
    vswr = (1.0 + g_mag) / max(1.0 - g_mag, 1e-4)

    return AbcdMatchingResult(
        freq_ghz=freq_ghz,
        z_load_ohm=z_load_ohm,
        z_source_ohm=z_source_ohm,
        z_in_real_ohm=round(z_in.real, 2),
        z_in_imag_ohm=round(z_in.imag, 2),
        reflection_mag=round(g_mag, 4),
        s11_db=round(s11_db, 2),
        s21_db=round(s21_db, 2),
        vswr=round(min(vswr, 999.0), 2),
        total_electrical_length_deg=round(total_elec_deg, 2),
    )


def audit_rf_net_rlc(
    doc: PcbDocument,
    rf_nets: set[str],
    freq_ghz: float = 2.45,
) -> tuple[list[RlcFinding], dict[str, Any]]:
    """Audit R/L/C values along an RF signal chain/net and solve cascaded ABCD matching response."""
    findings: list[RlcFinding] = []
    comp_pins, _ = _build_comp_net_maps(doc)
    rf_unets = {n.upper() for n in rf_nets if n and not _is_gnd_net(n) and not _is_power_net(n)}
    if not rf_unets:
        return findings, {}

    omega = 2.0 * math.pi * max(freq_ghz, 1e-3) * 1e9
    raw_elements: list[tuple[MatchingElement, str, str | None, tuple[float, float]]] = []
    series_adj: dict[str, set[str]] = defaultdict(set)
    source_nets: set[str] = set()
    load_nets: set[str] = set()
    rf_load_nets: set[str] = set()
    source_pts: list[tuple[float, float]] = []
    load_pts: list[tuple[float, float]] = []
    has_series_resistor = False

    # Pre-scan series 2-pin passives & endpoints so we can isolate true RF transmission paths from Bias-Tee DC feed branches
    # (e.g., ERA-3SM+ RF_OUT -> L_choke(47nH) -> $1N11 -> R_bias(51.1Ω) -> $1N5 -> C_bypass(100nF||GND) + 2.54mm DC header!)
    from .rf_chain import LOW_FREQ_ANALOG_KEYWORDS, RF_TRANSCEIVER_KEYWORDS

    passive_candidates: list[tuple[str, ComponentPrimitive, str, str, str]] = []
    endpoint_ic_names: list[str] = []
    for cid, comp in doc.components.items():
        role = classify_component_role(doc, cid, comp_pins)
        pmap = comp_pins.get(cid, {})
        comp_rf_unets = {n.upper() for n in pmap.values() if n and n.upper() in rf_unets}
        if role == "ic" and comp_rf_unets:
            source_nets |= comp_rf_unets
            source_pts.append((comp.x, comp.y))
            endpoint_ic_names.append(_extract_device_name(comp).upper())
            continue
        if role == "connector" and comp_rf_unets:
            load_nets |= comp_rf_unets
            load_pts.append((comp.x, comp.y))
            if _is_rf_connector(comp, _extract_device_name(comp)):
                rf_load_nets |= comp_rf_unets
            continue
        if role not in ("capacitor", "inductor", "resistor"):
            continue
        if is_component_dnp(comp):
            continue
        nets = [n for n in pmap.values() if n]
        if len(nets) != 2:
            continue
        n0, n1 = nets[0], nets[1]
        u0, u1 = n0.upper(), n1.upper()
        if not ((u0 in rf_unets) or (u1 in rf_unets)):
            continue
        if _is_power_net(n0) or _is_power_net(n1):
            continue
        passive_candidates.append((cid, comp, role, n0, n1))
        if not (_is_gnd_net(n0) or _is_gnd_net(n1)) and u0 != u1:
            series_adj[u0].add(u1)
            series_adj[u1].add(u0)

    # Skip GHz 2.45 GHz nH->uH / SRF checks when the chain strictly terminates on sub-100 MHz DDS/DAC/Op-Amp ICs (e.g. AD9833 LC LPF -> SMA)
    if endpoint_ic_names and all(any(lk in nm for lk in LOW_FREQ_ANALOG_KEYWORDS) for nm in endpoint_ic_names) and not any(
        any(rk in nm for rk in RF_TRANSCEIVER_KEYWORDS) for nm in endpoint_ic_names
    ):
        return findings, {}

    target_load_nets = rf_load_nets or load_nets
    signal_path_nets: set[str] | None = None
    if source_nets and target_load_nets:
        # Collect every net lying on any simple path over series passives between RF IC(s) and RF antenna/coax port(s)
        on_simple_path: set[str] = set()
        max_hops = 8

        def _dfs_paths(cur: str, visited: set[str]) -> bool:
            reached = cur in target_load_nets
            if len(visited) <= max_hops:
                for nxt in series_adj.get(cur, ()):
                    if nxt not in visited:
                        if _dfs_paths(nxt, visited | {nxt}):
                            reached = True
            if reached:
                on_simple_path.add(cur)
            return reached

        for sn in source_nets:
            _dfs_paths(sn, {sn})
        if on_simple_path:
            signal_path_nets = on_simple_path

    for cid, comp, role, n0, n1 in passive_candidates:
        u0, u1 = n0.upper(), n1.upper()
        is_shunt_gnd = _is_gnd_net(n0) or _is_gnd_net(n1)
        topo = "shunt" if is_shunt_gnd else "series"
        des = comp.designator or cid
        loc = (round(comp.x, 1), round(comp.y, 1))
        active_net = n0 if u0 in rf_unets else n1
        u_active = active_net.upper()
        u_other = (u1 if u_active == u0 else u0) if topo == "series" else None

        # Skip Bias-Tee DC feed side-branches that leave the RF signal path and never reach an RF connector/antenna!
        if signal_path_nets is not None:
            if topo == "shunt" and u_active not in signal_path_nets:
                continue
            if topo == "series" and (u_active not in signal_path_nets or (u_other and u_other not in signal_path_nets)):
                continue

        if role == "capacitor":
            c_val = parse_capacitance_farad(comp)
            if c_val is None or c_val <= 0:
                continue
            raw_elements.append(
                (MatchingElement(topology=topo, kind="C", value_si=c_val, designator=des), u_active, u_other, (comp.x, comp.y))
            )
            xc = 1.0 / (omega * c_val)
            if topo == "series":
                if xc > 35.0:
                    findings.append(
                        RlcFinding(
                            code="RF_SERIES_CAP_REACTANCE_TOO_HIGH",
                            severity="CRITICAL" if xc > 120.0 else "WARNING",
                            confidence="CONFIRMED",
                            category="rlc_rf",
                            message=(
                                f"射频串联隔直/耦合电容 {des} 容值过小 ({format_capacitance(c_val)})：在 {freq_ghz} GHz 下容抗高达 "
                                f"{xc:.1f}Ω (> 35Ω)，会严重阻断射频能量传输！"
                            ),
                            designators=[des],
                            net_name=active_net,
                            location_mil=loc,
                            metrics={"capacitance_f": c_val, "reactance_ohm": round(xc, 2), "freq_ghz": freq_ghz},
                        )
                    )
                elif c_val >= 100e-9 and freq_ghz >= 0.3:
                    findings.append(
                        RlcFinding(
                            code="RF_SERIES_CAP_SRF_TOO_LOW",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="rlc_rf",
                            message=(
                                f"射频串联电容 {des} 选用了电源级大容量 ({format_capacitance(c_val)})：大容值 MLCC 自谐振频率 (SRF) 通常仅十余 MHz，"
                                f"在 {freq_ghz} GHz 射频频段呈寄生电感特性且介质损耗偏高，建议改用 10pF~1nF C0G/NP0 高频射频电容"
                            ),
                            designators=[des],
                            net_name=active_net,
                            location_mil=loc,
                            metrics={"capacitance_f": c_val, "freq_ghz": freq_ghz},
                        )
                    )
            else:  # shunt C to GND
                if c_val >= 1e-9 and freq_ghz >= 0.3:
                    findings.append(
                        RlcFinding(
                            code="RF_SHUNT_CAP_SHORTS_SIGNAL",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="rlc_rf",
                            message=(
                                f"射频对地并联匹配电容 {des} 容值过大 ({format_capacitance(c_val)})：在 {freq_ghz} GHz 下对地容抗仅 "
                                f"{xc:.2f}Ω，会将射频信号直接对地短路（疑似 pF 误贴为 nF/μF）！"
                            ),
                            designators=[des],
                            net_name=active_net,
                            location_mil=loc,
                            metrics={"capacitance_f": c_val, "reactance_ohm": round(xc, 3), "freq_ghz": freq_ghz},
                        )
                    )

        elif role == "inductor":
            l_val = parse_inductance_henry(comp)
            if l_val is None or l_val <= 0:
                continue
            raw_elements.append(
                (MatchingElement(topology=topo, kind="L", value_si=l_val, designator=des), u_active, u_other, (comp.x, comp.y))
            )
            xl = omega * l_val
            if topo == "series" and l_val >= 0.47e-6:
                findings.append(
                    RlcFinding(
                        code="RF_INDUCTOR_UNIT_TYPO_UH",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="rlc_rf",
                        message=(
                            f"射频串联电感 {des} 感值异常偏大 ({format_inductance(l_val)})：在 {freq_ghz} GHz 下感抗高达 "
                            f"{xl:.0f}Ω，形同开路阻断射频信号（极可能把 nH 误选成了 μH 功率电感）！"
                        ),
                        designators=[des],
                        net_name=active_net,
                        location_mil=loc,
                        metrics={"inductance_h": l_val, "reactance_ohm": round(xl, 1), "freq_ghz": freq_ghz},
                    )
                )
            elif topo == "shunt" and l_val >= 1e-6 and freq_ghz >= 0.4:
                findings.append(
                    RlcFinding(
                        code="RF_INDUCTOR_UNIT_TYPO_UH",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="rlc_rf",
                        message=(
                            f"射频并联匹配电感 {des} 选用了 {format_inductance(l_val)} (感抗 {xl:.0f}Ω @{freq_ghz}GHz)，"
                            f"远超 GHz 级匹配电感常规 nH 范围（疑似 nH 误填为 μH，除非用作静电泄放扼流圈）"
                        ),
                        designators=[des],
                        net_name=active_net,
                        location_mil=loc,
                        metrics={"inductance_h": l_val, "reactance_ohm": round(xl, 1), "freq_ghz": freq_ghz},
                    )
                )

        elif role == "resistor":
            r_val = parse_resistance_ohm(comp)
            if r_val is None:
                continue
            has_series_resistor = has_series_resistor or (topo == "series" and r_val > 2.0)
            raw_elements.append(
                (MatchingElement(topology=topo, kind="R", value_si=r_val, designator=des), u_active, u_other, (comp.x, comp.y))
            )
            if topo == "series" and r_val >= 300.0:
                findings.append(
                    RlcFinding(
                        code="RF_SERIES_RESISTOR_TOO_LARGE",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="rlc_rf",
                        message=(
                            f"射频主干路径串联了高阻值电阻 {des} ({format_resistance(r_val)})，"
                            f"会导致 50Ω 射频信号严重衰减（若为 0Ω 兼容跳线电阻请核对阻值是否贴错）！"
                        ),
                        designators=[des],
                        net_name=active_net,
                        location_mil=loc,
                        metrics={"resistance_ohm": r_val},
                    )
                )

    # Topologically sort matching elements from RF IC (source) -> series hops -> 50Ω connector/antenna (load)
    # because 2-port ABCD matrix multiplication M_1 * M_2 * ... * M_k is non-commutative!
    net_hop: dict[str, int] = {}
    if source_nets:
        q = list(sorted(source_nets))
        for sn in q:
            net_hop[sn] = 0
        idx_q = 0
        while idx_q < len(q):
            cur = q[idx_q]
            idx_q += 1
            for nxt in sorted(series_adj.get(cur, ())):
                if nxt not in net_hop:
                    net_hop[nxt] = net_hop[cur] + 1
                    q.append(nxt)
    elif load_nets:
        q = list(sorted(load_nets))
        rev_hop: dict[str, int] = {ln: 0 for ln in q}
        idx_q = 0
        while idx_q < len(q):
            cur = q[idx_q]
            idx_q += 1
            for nxt in sorted(series_adj.get(cur, ())):
                if nxt not in rev_hop:
                    rev_hop[nxt] = rev_hop[cur] + 1
                    q.append(nxt)
        max_h = max(rev_hop.values(), default=0)
        net_hop = {u: max_h - h for u, h in rev_hop.items()}

    def _topo_sort_key(item: tuple[MatchingElement, str, str | None, tuple[float, float]], orig_idx: int) -> tuple[int, float, int]:
        el, u_a, u_b, (cx, cy) = item
        ha = net_hop.get(u_a, 50)
        if el.topology == "shunt" or not u_b:
            stage = 2 * ha
        else:
            hb = net_hop.get(u_b, ha + 1)
            stage = 2 * min(ha, hb) + 1
        if source_pts:
            spatial = min(math.hypot(cx - sx, cy - sy) for sx, sy in source_pts)
        elif load_pts:
            spatial = -min(math.hypot(cx - lx, cy - ly) for lx, ly in load_pts)
        else:
            spatial = 0.0
        return (stage, round(spatial, 2), orig_idx)

    sorted_items = [
        it
        for _, it in sorted(enumerate(raw_elements), key=lambda pair: _topo_sort_key(pair[1], pair[0]))
    ]
    lumped_elements: list[MatchingElement] = [it[0] for it in sorted_items]

    # Interleave distributed lossy microstrip transmission-line (TL) segments for every routed RF net along the cascade!
    stackup = resolve_stackup_with_source(doc, preset_name=None).stackup
    unet_to_name: dict[str, str] = {}
    for n in rf_nets:
        if n and not _is_gnd_net(n) and not _is_power_net(n):
            unet_to_name[n.upper()] = n

    def _make_tl_element(unet: str, seg_len_mil: float, avg_w_mil: float, suffix: str = "") -> MatchingElement:
        w_mm = max(avg_w_mil, 3.0) * 0.0254
        z0_tl, er_eff_tl = microstrip_impedance(w_mm, stackup, include_solder_mask=True, freq_ghz=freq_ghz)
        loss_m = _dielectric_loss_db_per_m(freq_ghz, stackup.er, er_eff_tl, stackup.loss_tangent) + _conductor_loss_db_per_m(
            freq_ghz, z0_tl, w_mm
        )
        n_disp = unet_to_name.get(unet, unet)
        return MatchingElement(
            topology="tline",
            kind="TL",
            value_si=seg_len_mil * 2.54e-5,
            designator=f"TL({n_disp}{suffix})",
            z0_ohm=round(z0_tl, 2),
            er_eff=round(er_eff_tl, 4),
            loss_db_per_cm=round(loss_m / 100.0, 5),
        )

    net_trace_geom: dict[str, tuple[float, float]] = {}  # unet -> (total_len_mil, avg_width_mil)
    active_path_unets = (signal_path_nets & set(unet_to_name)) if signal_path_nets else set(unet_to_name)
    for unet in active_path_unets:
        rname = unet_to_name[unet]
        nlines = doc.net_lines(rname)
        narcs = doc.net_arcs(rname)
        w_len_sum = 0.0
        tot_len = 0.0
        for ln in nlines:
            seg_l = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
            tot_len += seg_l
            w_len_sum += seg_l * ln.width
        for ar in narcs:
            seg_l = ar.length_mil
            tot_len += seg_l
            w_len_sum += seg_l * ar.width
        if tot_len >= 8.0:
            net_trace_geom[unet] = (tot_len, w_len_sum / tot_len if tot_len > 0 else 12.0)

    elements: list[MatchingElement] = []
    if lumped_elements:
        # Group shunts by net and interleave inter-component microstrip TL spans along hop order
        emitted_tl_nets: set[str] = set()
        shunts_on_net: dict[str, list[MatchingElement]] = defaultdict(list)
        for el, u_a, _, _ in sorted_items:
            if el.topology == "shunt":
                shunts_on_net[u_a].append(el)

        def _emit_net_tlines_if_needed(unet: str | None, split_count: int = 1, slot_idx: int = 0) -> None:
            if not unet or unet not in net_trace_geom:
                return
            tot_l, avg_w = net_trace_geom[unet]
            seg_l = tot_l / max(split_count, 1)
            if seg_l >= 5.0:
                sfx = f"#{slot_idx + 1}" if split_count > 1 else ""
                elements.append(_make_tl_element(unet, seg_l, avg_w, suffix=sfx))

        # Walk stages in order: for each net hop, interleave [TL_before_shunt -> Shunts -> TL_after_shunt] -> Series
        shunt_seen_idx: dict[str, int] = defaultdict(int)
        for idx_it, (el, u_a, u_b, _) in enumerate(sorted_items):
            if el.topology == "shunt":
                k_sh = len(shunts_on_net[u_a])
                cur_s = shunt_seen_idx[u_a]
                if cur_s == 0:
                    _emit_net_tlines_if_needed(u_a, split_count=k_sh + 1, slot_idx=0)
                    emitted_tl_nets.add(u_a)
                elements.append(el)
                _emit_net_tlines_if_needed(u_a, split_count=k_sh + 1, slot_idx=cur_s + 1)
                shunt_seen_idx[u_a] += 1
            else:
                ha = net_hop.get(u_a, 0)
                hb = net_hop.get(u_b, ha + 1) if u_b else (ha + 1)
                u_enter, u_exit = (u_a, u_b) if ha <= hb else (u_b, u_a)
                if u_enter and u_enter not in emitted_tl_nets and u_enter not in shunts_on_net:
                    _emit_net_tlines_if_needed(u_enter, split_count=1, slot_idx=0)
                    emitted_tl_nets.add(u_enter)
                elements.append(el)
                # Check if u_exit has no shunts and no further series elements entering from u_exit
                later_touches_exit = any(
                    u_exit in (it2[1], it2[2]) for it2 in sorted_items[idx_it + 1 :]
                )
                if u_exit and not later_touches_exit and u_exit not in emitted_tl_nets and u_exit not in shunts_on_net:
                    _emit_net_tlines_if_needed(u_exit, split_count=1, slot_idx=0)
                    emitted_tl_nets.add(u_exit)

    abcd_summary: dict[str, Any] = {}
    if lumped_elements:
        abcd = evaluate_rf_matching_abcd(elements, freq_ghz=freq_ghz, z_load_ohm=50.0, z_source_ohm=50.0)

        def _fmt_abcd_el(e: MatchingElement) -> str:
            if e.kind == "TL":
                len_mil = e.value_si / 2.54e-5
                beta = omega * math.sqrt(max(e.er_eff, 1.0)) / C0_M_PER_S
                theta_deg = math.degrees(beta * e.value_si)
                return f"{len_mil:.1f}mil (Z0={e.z0_ohm:.1f}Ω, θ={theta_deg:.1f}°)"
            if e.kind == "C":
                return format_capacitance(e.value_si)
            if e.kind == "L":
                return format_inductance(e.value_si)
            return format_resistance(e.value_si)

        abcd_summary = {
            "elements": [
                {
                    "designator": e.designator,
                    "topology": e.topology,
                    "kind": e.kind,
                    "value": _fmt_abcd_el(e),
                }
                for e in elements
            ],
            "z_in_ohm": f"{abcd.z_in_real_ohm} {'+' if abcd.z_in_imag_ohm >= 0 else '-'} j{abs(abcd.z_in_imag_ohm)}",
            "s11_50r_db": abcd.s11_db,
            "s21_50r_db": abcd.s21_db,
            "vswr_50r": abcd.vswr,
            "total_electrical_length_deg": abcd.total_electrical_length_deg,
        }
        # Flag extreme reactive transmission blockage (> 15 dB insertion loss in 50R system, unless resistive attenuator)
        if abcd.s21_db < -15.0 and not has_series_resistor and not findings:
            lumped_des = [e.designator for e in lumped_elements]
            findings.append(
                RlcFinding(
                    code="RF_MATCHING_ABCD_SEVERE_MISMATCH",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="rlc_rf",
                    message=(
                        f"射频匹配网络 {lumped_des} (含微带线电长度 {abcd.total_electrical_length_deg:.1f}°) 在 {freq_ghz} GHz 下按 50Ω 端口分布参数 ABCD 矩阵核算传输损耗达 "
                        f"S21 = {abcd.s21_db:.1f} dB (Z_in = {abcd_summary['z_in_ohm']} Ω, S11 = {abcd.s11_db:.1f} dB)，"
                        f"请核对匹配拓扑顺序与芯片共轭目标阻抗"
                    ),
                    designators=lumped_des,
                    metrics=abcd_summary,
                )
            )
    return findings, abcd_summary


def _infer_nominal_rail_voltage(net_name: str) -> float | None:
    """Infer nominal DC rail voltage from standard power net names (e.g. '3V3'/'3.3V'->3.3, '+5V'->5.0)."""
    u = net_name.strip().upper()
    if not u or _is_gnd_net(u):
        return None
    # Match patterns like 3V3, 1V8, 2V5
    m_v = re.search(r"(?<![0-9])(\d{1,2})V(\d)(?![0-9])", u)
    if m_v:
        return float(f"{m_v.group(1)}.{m_v.group(2)}")
    # Match patterns like 3.3V, 5.0V, +5V, 12V, 24V
    m_dec = re.search(r"(?<![0-9])(\d{1,2}(?:\.\d+)?)\s*V(?:OLT|CC|DD|OUT|BUS|IN|_|$)", u)
    if m_dec:
        v = float(m_dec.group(1))
        if 0.6 <= v <= 48.0:
            return v
    if "VBUS" in u:
        return 5.0
    if "VBAT" in u:
        return 3.7
    return None


def run_rlc_parameter_audit(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[RlcFinding]:
    """Run all deterministic R / L / C physical value checks across power, clock/reset, interfaces, and RF chains."""
    findings: list[RlcFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    # Pre-parse R, C, L SI values for every passive component
    r_values: dict[str, float] = {}
    c_values: dict[str, float] = {}
    l_values: dict[str, float] = {}
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        role = roles[cid]
        if role == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None:
                r_values[cid] = rv
        elif role == "capacitor":
            cv = parse_capacitance_farad(comp)
            if cv is not None:
                c_values[cid] = cv
        elif role == "inductor":
            lv = parse_inductance_henry(comp)
            if lv is not None:
                l_values[cid] = lv

    # Map net_upper -> list of (cid, c_farad) for 2-pin capacitors referenced to GND
    shunt_caps_by_unet: dict[str, list[tuple[str, float]]] = {}
    # Map net_upper -> list of (cid, r_ohm, other_net) for 2-pin resistors
    resistors_by_unet: dict[str, list[tuple[str, float, str]]] = {}

    for cid, comp in doc.components.items():
        pmap = comp_pins.get(cid, {})
        nets = [n for n in pmap.values() if n]
        if len(nets) != 2:
            continue
        n0, n1 = nets[0], nets[1]
        if cid in c_values:
            if _is_gnd_net(n0) and not _is_gnd_net(n1):
                shunt_caps_by_unet.setdefault(n1.upper(), []).append((cid, c_values[cid]))
            elif _is_gnd_net(n1) and not _is_gnd_net(n0):
                shunt_caps_by_unet.setdefault(n0.upper(), []).append((cid, c_values[cid]))
        if cid in r_values:
            rv = r_values[cid]
            resistors_by_unet.setdefault(n0.upper(), []).append((cid, rv, n1))
            resistors_by_unet.setdefault(n1.upper(), []).append((cid, rv, n0))

    # -----------------------------------------------------------------------
    # 1. RF Chains R/L/C Audit (auto-discovered high-freq RF chains)
    # -----------------------------------------------------------------------
    rf_discovery = discover_rf_chains(doc, max_hops=6)
    audited_rf_unets: set[str] = set()
    for ch in rf_discovery.get("chains") or []:
        if ch.get("chain_category") != "rf_high_freq":
            continue
        ch_nets = {
            str(item.get("net_name") or "") if isinstance(item, dict) else str(item or "")
            for item in (ch.get("nets") or [])
        }
        new_nets = {n for n in ch_nets if n and n.upper() not in audited_rf_unets}
        if not new_nets:
            continue
        audited_rf_unets.update(n.upper() for n in new_nets)
        rf_f, _ = audit_rf_net_rlc(doc, new_nets, freq_ghz=2.45)
        findings.extend(rf_f)

    # -----------------------------------------------------------------------
    # 2. Power & Regulators: Series High-R, DC-DC nH typo, FB divider, pF vs μF caps
    # -----------------------------------------------------------------------
    # 2a. Main Power Rail Series High-Resistance Check
    for cid, rv in r_values.items():
        if rv < 100.0:
            continue
        nets = [n for n in comp_pins.get(cid, {}).values() if n]
        if len(nets) != 2:
            continue
        n0, n1 = nets[0], nets[1]
        if _is_power_net(n0) and _is_power_net(n1) and n0.upper() != n1.upper():
            # Exempt resistive voltage-divider sense nodes (e.g. +5V -> 15kΩ -> USB_VBUS -> 30kΩ -> GND feeding 3.3V MCU VBUS sense pin!)
            has_gnd_divider_leg = any(
                rc_other != cid and rv_other >= 100.0 and _is_gnd_net(onet)
                for un in (n0.upper(), n1.upper())
                for rc_other, rv_other, onet in resistors_by_unet.get(un, [])
            )
            if has_gnd_divider_leg:
                continue
            # Verify at least one side feeds an IC, regulator, or motor header (not a voltage reference bias)
            downstream_cids = (net_to_comps.get(n0, set()) | net_to_comps.get(n1, set())) - {cid}
            feeds_major = any(
                roles.get(dc) in ("ic", "ldo", "dcdc") or "MOTOR" in (n0 + n1).upper()
                for dc in downstream_cids
            )
            if feeds_major:
                comp = doc.components[cid]
                des = comp.designator or cid
                findings.append(
                    RlcFinding(
                        code="POWER_SERIES_HIGH_RESISTANCE",
                        severity="CRITICAL" if rv >= 470.0 else "WARNING",
                        confidence="CONFIRMED",
                        category="rlc_power",
                        message=(
                            f"主电源轨 '{n0}' 与 '{n1}' 之间串联了高阻值电阻 {des} ({format_resistance(rv)})！"
                            f"负载稍一抽流就会产生巨大欧姆压降导致掉电（若本意为 0Ω 跨接电阻或毫欧级采样电阻，属于严重贴错阻值）"
                        ),
                        designators=[des],
                        net_name=n1,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"resistance_ohm": rv, "rail_a": n0, "rail_b": n1},
                    )
                )

    # 2b. DC-DC Switching Inductor nH Unit-Typo Check (< 100 nH)
    for l_cid, lv in l_values.items():
        if lv >= 100e-9:
            continue
        l_nets = [n for n in comp_pins.get(l_cid, {}).values() if n and not _is_gnd_net(n)]
        if len(l_nets) != 2:
            continue
        if any(_is_power_net(n) for n in l_nets):
            other_cids = (net_to_comps.get(l_nets[0], set()) | net_to_comps.get(l_nets[1], set())) - {l_cid}
            dcdc_ic = next((oc for oc in other_cids if roles.get(oc) == "dcdc"), None)
            if dcdc_ic is not None:
                l_comp = doc.components[l_cid]
                l_des = l_comp.designator or l_cid
                ic_des = doc.components[dcdc_ic].designator or dcdc_ic
                findings.append(
                    RlcFinding(
                        code="DCDC_INDUCTOR_VALUE_TOO_SMALL",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="rlc_power",
                        message=(
                            f"DC-DC 开关电源 {ic_des} 的功率电感 {l_des} 感值仅 {format_inductance(lv)} (< 100 nH)！"
                            f"开关电源功率电感通常需 0.47μH~47μH，误用 nH 级射频电感会导致磁芯瞬间饱和并烧毁开关管！"
                        ),
                        designators=[ic_des, l_des],
                        location_mil=(round(l_comp.x, 1), round(l_comp.y, 1)),
                        metrics={"inductance_h": lv},
                    )
                )

    # 2c. Regulator FB / ADJ Feedback Divider Ratio Check + LDO Bulk μF Cap Check + IC pF-only Decoupling Check
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        role = roles[cid]
        des = comp.designator or cid
        dev_name = _extract_device_name(comp)
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})

        # LDO Output Bulk Stability Capacitor Check (>= 1 μF)
        if role == "ldo":
            # Identify output rail: match Output Voltage attr or lowest non-GND rail or VOUT pin
            out_rails: list[str] = []
            for pnum, net_v in pmap.items():
                if not net_v or _is_gnd_net(net_v):
                    continue
                pname = pmeta.get(pnum, {}).get("name", "").upper()
                if any(k in pname for k in ("OUT", "VO")):
                    out_rails.append(net_v)
            if not out_rails:
                non_gnd = sorted({n for n in pmap.values() if n and _is_power_net(n)})
                if len(non_gnd) >= 2:
                    # Pick rail with lower nominal voltage as LDO output
                    with_v = [(n, _infer_nominal_rail_voltage(n) or 99.0) for n in non_gnd]
                    with_v.sort(key=lambda item: item[1])
                    out_rails.append(with_v[0][0])
            for orail in set(out_rails):
                known_caps = shunt_caps_by_unet.get(orail.upper(), [])
                all_c_cids_on_rail = [
                    oc for oc in net_to_comps.get(orail, set()) if roles.get(oc) == "capacitor"
                ]
                # Only assert missing bulk cap when ALL capacitors on that rail had readable values (zero false alarm on unlabelled caps!)
                if known_caps and len(known_caps) == len(all_c_cids_on_rail):
                    max_c = max(cv for _, cv in known_caps)
                    if max_c < 1.0e-6:
                        cap_des = [doc.components[cc].designator or cc for cc, _ in known_caps]
                        findings.append(
                            RlcFinding(
                                code="LDO_OUTPUT_BULK_CAP_MISSING",
                                severity="WARNING",
                                confidence="CONFIRMED",
                                category="rlc_power",
                                message=(
                                    f"线性稳压器 {des} ({dev_name}) 输出轨 '{orail}' 仅检测到小容量电容 "
                                    f"{cap_des} (最大 {format_capacitance(max_c)} < 1μF)，缺少微法级 (建议 4.7μF~22μF) 储能稳压电容，易引发 LDO 环路自激振荡"
                                ),
                                designators=[des] + cap_des[:3],
                                net_name=orail,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                metrics={"max_capacitance_f": max_c},
                            )
                        )

        # FB / ADJ Voltage Divider Check
        if role in ("ldo", "dcdc", "ic"):
            for pnum, fb_net in pmap.items():
                if not fb_net or _is_gnd_net(fb_net) or _is_power_net(fb_net):
                    continue
                pname = pmeta.get(pnum, {}).get("name", "").strip().upper()
                is_fb = pname in ("FB", "VFB", "ADJ", "FEEDBACK") or (
                    "LM317" in dev_name.upper() and pname in ("ADJ", "ADJUST", "1")
                )
                if not is_fb:
                    continue
                r_connected = resistors_by_unet.get(fb_net.upper(), [])
                r_bot_list = [(rc, rv) for rc, rv, onet in r_connected if _is_gnd_net(onet) and rv > 0]
                r_top_list = [(rc, rv, onet) for rc, rv, onet in r_connected if _is_power_net(onet) and rv > 0]
                if len(r_bot_list) == 1 and len(r_top_list) == 1:
                    rb_cid, r_bot = r_bot_list[0]
                    rt_cid, r_top, out_rail = r_top_list[0]
                    v_target = _infer_nominal_rail_voltage(out_rail)
                    if v_target is None:
                        continue
                    gain = 1.0 + (r_top / r_bot)
                    is_lm317 = "317" in dev_name.upper() or ("1117" in dev_name.upper() and "ADJ" in dev_name.upper())
                    v_min = 1.20 * gain if is_lm317 else 0.56 * gain
                    v_max = 1.32 * gain if is_lm317 else 1.30 * gain
                    if v_target < v_min * 0.80 or v_target > v_max * 1.25:
                        rt_des = doc.components[rt_cid].designator or rt_cid
                        rb_des = doc.components[rb_cid].designator or rb_cid
                        v_typ = (1.25 if is_lm317 else 0.60) * gain
                        findings.append(
                            RlcFinding(
                                code="REGULATOR_FB_DIVIDER_MISMATCH",
                                severity="CRITICAL",
                                confidence="CONFIRMED",
                                category="rlc_power",
                                message=(
                                    f"稳压器 {des} ({dev_name}) 反馈脚 ({pname}) 分压比异常：上拉 {rt_des}={format_resistance(r_top)} (接 '{out_rail}') / "
                                    f"下拉 {rb_des}={format_resistance(r_bot)} (接 GND)，分压增益 1+Rtop/Rbot = {gain:.2f} "
                                    f"(按典型基准推算输出约 {v_typ:.2f}V)，与目标电源轨 '{out_rail}' ({v_target}V) 严重不符（疑似上下分压电阻贴反或错值）！"
                                ),
                                designators=[des, rt_des, rb_des],
                                net_name=fb_net,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                metrics={
                                    "r_top_ohm": r_top,
                                    "r_bot_ohm": r_bot,
                                    "divider_gain": round(gain, 3),
                                    "target_rail_v": v_target,
                                    "estimated_vout_typ": round(v_typ, 2),
                                },
                            )
                        )

        # IC Supply Decoupling pF-Only Misuse Check
        if role == "ic":
            checked_u: set[str] = set()
            for pnum, net_v in pmap.items():
                if not net_v or not _is_power_net(net_v) or net_v.upper() in checked_u:
                    continue
                pname = pmeta.get(pnum, {}).get("name", "").upper()
                if pmeta and pname and not (
                    pname.startswith(("VDD", "VCC", "AVDD", "DVDD", "PVDD", "VBAT", "3V3", "3.3V", "V3", "5V", "VBUS"))
                    or pmeta.get(pnum, {}).get("type", "").upper() == "POWER"
                ):
                    continue
                checked_u.add(net_v.upper())
                known_caps = shunt_caps_by_unet.get(net_v.upper(), [])
                all_c_on_rail = [oc for oc in net_to_comps.get(net_v, set()) if roles.get(oc) == "capacitor"]
                if known_caps and len(known_caps) == len(all_c_on_rail):
                    max_c = max(cv for _, cv in known_caps)
                    if max_c < 1.0e-9:
                        cap_des = [doc.components[cc].designator or cc for cc, _ in known_caps]
                        findings.append(
                            RlcFinding(
                                code="DECOUPLING_CAP_VALUE_TOO_SMALL",
                                severity="WARNING",
                                confidence="CONFIRMED",
                                category="rlc_power",
                                message=(
                                    f"芯片 {des} ({dev_name}) 电源轨 '{net_v}' 上的滤波电容 {cap_des} 最大容值仅 "
                                    f"{format_capacitance(max_c)} (< 1nF 皮法级)，无法提供有效电源退耦（电源去耦通常需 100nF + 1~10μF）"
                                ),
                                designators=[des] + cap_des[:3],
                                net_name=net_v,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                metrics={"max_capacitance_f": max_c},
                            )
                        )

    # -----------------------------------------------------------------------
    # 3. Clock, Reset/EN, Type-C CC, I2C, and LED Checks
    # -----------------------------------------------------------------------
    # 3a. Passive Crystal Load Capacitor Check (6pF..36pF normal; >=500pF fatal!)
    for cid, comp in doc.components.items():
        if roles[cid] != "crystal":
            continue
        pmap = comp_pins.get(cid, {})
        # Skip active CMOS oscillators that have a positive power supply pin
        if any(_is_power_net(n) for n in pmap.values() if n):
            continue
        des = comp.designator or cid
        xtal_nets = sorted({n for n in pmap.values() if n and not _is_gnd_net(n)})
        for xn in xtal_nets:
            for c_cid, cv in shunt_caps_by_unet.get(xn.upper(), []):
                if cv >= 500e-12 or cv < 2e-12:
                    c_comp = doc.components[c_cid]
                    c_des = c_comp.designator or c_cid
                    findings.append(
                        RlcFinding(
                            code="CRYSTAL_LOAD_CAP_WRONG_VALUE",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="rlc_clock_reset",
                            message=(
                                f"无源晶振 {des} 引脚网络 '{xn}' 的对地负载电容 {c_des} 容值为 {format_capacitance(cv)} "
                                f"(正常晶振负载电容为 6pF~36pF)！容值错配会导致晶振完全不起振、主控死机！"
                            ),
                            designators=[des, c_des],
                            net_name=xn,
                            location_mil=(round(c_comp.x, 1), round(c_comp.y, 1)),
                            metrics={"capacitance_f": cv},
                        )
                    )

    # 3b. EN / NRST RC Time Constant & Type-C CC 5.1kΩ & I2C Pull-Up Checks
    _NON_I2C_PUSHPULL_TOKENS = ("SPI", "QSPI", "OSPI", "ISP", "UART", "USART", "SWD", "JTAG", "TFT", "LCD_S", "OLED_SPI")
    i2c_nets: dict[str, str] = {}  # unet -> display net_name
    for ln in doc.lines.values():
        if ln.net_name:
            u = ln.net_name.upper()
            if any(tok in u for tok in _NON_I2C_PUSHPULL_TOKENS):
                continue
            if u in ("SDA", "SCL", "I2C_SDA", "I2C_SCL") or re.search(r"(?:^|_)(?:I2C\d*_)?(?:SDA|SCL)\d*$", u):
                i2c_nets.setdefault(u, ln.net_name)

    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        role = roles[cid]
        des = comp.designator or cid
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        pmeta = doc.component_pin_meta.get(cid, {})

        for pnum, info in pmeta.items():
            pname = info.get("name", "").strip().upper()
            net_v = info.get("net", "").strip()
            if not pname or not net_v:
                continue

            # Collect I2C nets from official SYMBOL pin names (excluding push-pull SPI OLED nets like SPI_SCL / SPI_SDA)
            if role == "ic" and (pname in ("SDA", "SCL", "I2C_SDA", "I2C_SCL") or re.fullmatch(r"I2C\d*_(?:SDA|SCL)", pname)):
                if not any(tok in net_v.upper() for tok in _NON_I2C_PUSHPULL_TOKENS) and len(net_to_comps.get(net_v, set())) >= 2:
                    i2c_nets.setdefault(net_v.upper(), net_v)

            # MCU / ESP32 EN / NRST RC Time Constant Check
            if role == "ic" and pname in ("EN", "CHIP_PU", "NRST", "RESETN", "RSTN"):
                pullups = [
                    (rc, rv)
                    for rc, rv, onet in resistors_by_unet.get(net_v.upper(), [])
                    if _is_power_net(onet)
                ]
                delay_caps = shunt_caps_by_unet.get(net_v.upper(), [])
                if pullups:
                    r_cid, rv = pullups[0]
                    r_des = doc.components[r_cid].designator or r_cid
                    if rv < 200.0 or rv > 500e3:
                        findings.append(
                            RlcFinding(
                                code="RESET_PULLUP_VALUE_ANOMALY",
                                severity="WARNING",
                                confidence="CONFIRMED",
                                category="rlc_clock_reset",
                                message=(
                                    f"主控 {des} 复位/使能脚 ({pname}, 网络 '{net_v}') 上拉电阻 {r_des} 阻值为 {format_resistance(rv)} "
                                    f"(常规范围 4.7kΩ~100kΩ)，阻值过小会导致按键/下载电路拉不低复位，过大易受静电误复位"
                                ),
                                designators=[des, r_des],
                                net_name=net_v,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                metrics={"resistance_ohm": rv},
                            )
                        )
                    elif delay_caps:
                        c_cid, cv = max(delay_caps, key=lambda it: it[1])
                        c_des = doc.components[c_cid].designator or c_cid
                        tau_ms = rv * cv * 1000.0
                        min_tau_ms = 0.20 if "ESP32" in u_dev else 0.05
                        if tau_ms < min_tau_ms:
                            findings.append(
                                RlcFinding(
                                    code="RESET_RC_TIME_CONSTANT_TOO_SHORT",
                                    severity="WARNING",
                                    confidence="CONFIRMED",
                                    category="rlc_clock_reset",
                                    message=(
                                        f"主控 {des} 复位/使能脚 ({pname}) 的 RC 上电延时过短：{r_des}({format_resistance(rv)}) × "
                                        f"{c_des}({format_capacitance(cv)}) → τ = {tau_ms * 1000:.1f} μs (< {min_tau_ms * 1000:.0f} μs 建议下限)，"
                                        f"电源爬升期间可能提前释放复位导致上电不启动（建议如 10kΩ + 100nF~1μF, τ = 1~10 ms）"
                                    ),
                                    designators=[des, r_des, c_des],
                                    net_name=net_v,
                                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                    metrics={"r_ohm": rv, "c_farad": cv, "tau_ms": round(tau_ms, 5)},
                                )
                            )

            # Type-C CC1 / CC2 Exact 5.1kΩ Pull-Down Check
            if (role == "connector" or "TYPE-C" in u_dev or "USB" in des.upper()) and pname in ("CC1", "CC2", "CC"):
                pulldowns = [
                    (rc, rv)
                    for rc, rv, onet in resistors_by_unet.get(net_v.upper(), [])
                    if _is_gnd_net(onet)
                ]
                for r_cid, rv in pulldowns:
                    if not (4000.0 <= rv <= 6200.0):
                        r_comp = doc.components[r_cid]
                        r_des = r_comp.designator or r_cid
                        findings.append(
                            RlcFinding(
                                code="TYPEC_CC_WRONG_RESISTOR_VALUE",
                                severity="CRITICAL",
                                confidence="CONFIRMED",
                                category="rlc_interface",
                                message=(
                                    f"Type-C 接口 {des} 的 {pname} 脚 (网络 '{net_v}') 对地下拉电阻 {r_des} 阻值为 "
                                    f"{format_resistance(rv)}，不符合 USB Type-C 受电端 Rd = 5.1kΩ (±10%) 规范，会导致 PD/C-to-C 充电器拒绝供电！"
                                ),
                                designators=[des, r_des],
                                net_name=net_v,
                                location_mil=(round(r_comp.x, 1), round(r_comp.y, 1)),
                                metrics={"resistance_ohm": rv, "expected_ohm": 5100.0},
                            )
                        )

    # 3c. I2C SDA / SCL Pull-Up Range Audit (680Ω .. 22kΩ)
    for unet, disp_net in sorted(i2c_nets.items()):
        all_r_on_i2c = [
            oc
            for oc in net_to_comps.get(disp_net, set())
            if roles.get(oc) == "resistor"
            and any(_is_power_net(n) for n in comp_pins.get(oc, {}).values() if n)
        ]
        if not all_r_on_i2c:
            if len(net_to_comps.get(disp_net, set())) >= 2:
                findings.append(
                    RlcFinding(
                        code="I2C_PULLUP_MISSING",
                        severity="WARNING",
                        confidence="NEEDS_MANUAL_CHECK",
                        category="rlc_interface",
                        message=(
                            f"I2C 总线网络 '{disp_net}' 未检测到外部上拉电阻 (建议 2.2kΩ~10kΩ 上拉至电源轨)；"
                            f"I2C 为开漏总线，仅靠芯片内部弱上拉在高速或长线下极易通信失败"
                        ),
                        net_name=disp_net,
                    )
                )
        else:
            for r_cid in all_r_on_i2c:
                if r_cid not in r_values:
                    continue
                rv = r_values[r_cid]
                if rv < 470.0 or rv > 33e3:
                    r_comp = doc.components[r_cid]
                    r_des = r_comp.designator or r_cid
                    findings.append(
                        RlcFinding(
                            code="I2C_PULLUP_WRONG_VALUE",
                            severity="CRITICAL" if rv < 330.0 else "WARNING",
                            confidence="CONFIRMED",
                            category="rlc_interface",
                            message=(
                                f"I2C 总线 '{disp_net}' 的上拉电阻 {r_des} 阻值为 {format_resistance(rv)} "
                                f"(标准范围 1kΩ~15kΩ)！"
                                + ("阻值过小会导致开漏引脚无法拉低逻辑 0 甚至烧毁 IO 口" if rv < 470.0 else "阻值过大导致总线上升沿过缓、400kHz 通信报错")
                            ),
                            designators=[r_des],
                            net_name=disp_net,
                            location_mil=(round(r_comp.x, 1), round(r_comp.y, 1)),
                            metrics={"resistance_ohm": rv},
                        )
                    )

    # 3d. LED Current-Limiting Resistor Ohm's Law Check
    for cid, comp in doc.components.items():
        if roles[cid] != "led":
            continue
        pmap = comp_pins.get(cid, {})
        nets = [n for n in pmap.values() if n]
        if len(nets) != 2:
            continue
        des = comp.designator or cid
        n0, n1 = nets[0], nets[1]
        loc = (round(comp.x, 1), round(comp.y, 1))

        # Direct Power-to-GND across a 2-pin passive LED without any series resistor!
        if (_is_power_net(n0) and _is_gnd_net(n1)) or (_is_power_net(n1) and _is_gnd_net(n0)):
            p_rail = n0 if _is_power_net(n0) else n1
            findings.append(
                RlcFinding(
                    code="LED_MISSING_SERIES_RESISTOR",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="rlc_interface",
                    message=f"发光二极管 {des} 直接跨接在电源轨 '{p_rail}' 与 GND 之间，未串联任何限流电阻，上电将瞬间过流烧毁！",
                    designators=[des],
                    net_name=p_rail,
                    location_mil=loc,
                )
            )
            continue

        # Find series current-limiting resistor attached to the non-power/non-GND intermediate node
        mid_net = n1 if (_is_power_net(n0) or _is_gnd_net(n0)) else (n0 if (_is_power_net(n1) or _is_gnd_net(n1)) else "")
        fixed_rail = n0 if mid_net == n1 else (n1 if mid_net == n0 else "")
        if not mid_net:
            continue
        cand_rs = resistors_by_unet.get(mid_net.upper(), [])
        if len(cand_rs) != 1:
            continue
        r_cid, rv, other_end = cand_rs[0]
        r_des = doc.components[r_cid].designator or r_cid
        pwr_rail = fixed_rail if _is_power_net(fixed_rail) else (other_end if _is_power_net(other_end) else "")
        v_sup = (_infer_nominal_rail_voltage(pwr_rail) if pwr_rail else None) or 3.3
        v_headroom = max(v_sup - 2.0, 0.6)

        if rv < 33.0:
            est_ma = (v_headroom / max(rv, 0.5)) * 1000.0
            findings.append(
                RlcFinding(
                    code="LED_CURRENT_TOO_HIGH",
                    severity="CRITICAL" if rv <= 15.0 else "WARNING",
                    confidence="CONFIRMED",
                    category="rlc_interface",
                    message=(
                        f"LED {des} 串联限流电阻 {r_des} 阻值仅 {format_resistance(rv)} (在 ~{v_sup}V 供电下估算电流高达 "
                        f"~{est_ma:.0f} mA > 常规贴片 LED 20mA 极限)，极易烧毁 LED 或拉垮 GPIO！"
                    ),
                    designators=[des, r_des],
                    net_name=mid_net,
                    location_mil=loc,
                    metrics={"resistance_ohm": rv, "est_current_ma": round(est_ma, 1), "supply_v": v_sup},
                )
            )
        elif rv > 68e3:
            est_ua = (v_headroom / rv) * 1e6
            findings.append(
                RlcFinding(
                    code="LED_CURRENT_TOO_LOW",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="rlc_interface",
                    message=(
                        f"LED {des} 串联限流电阻 {r_des} 阻值高达 {format_resistance(rv)} (估算电流仅 {est_ua:.1f} μA)，"
                        f"会导致指示灯肉眼几乎不亮（疑似把 Ω/kΩ 贴成了百 kΩ/MΩ）"
                    ),
                    designators=[des, r_des],
                    net_name=mid_net,
                    location_mil=loc,
                    metrics={"resistance_ohm": rv, "est_current_ua": round(est_ua, 1), "supply_v": v_sup},
                )
            )

    # -----------------------------------------------------------------------
    # 7. Capacitor Voltage Rating Anti-Explosion & Derating Audit
    # -----------------------------------------------------------------------
    for cid, comp in doc.components.items():
        if roles.get(cid) != "capacitor" or is_component_dnp(comp):
            continue
        v_rated = parse_capacitor_voltage_rating(comp)
        if v_rated is None or v_rated <= 0:
            continue
        nets = [n for n in comp_pins.get(cid, {}).values() if n]
        if len(nets) != 2:
            continue
        n0, n1 = nets[0], nets[1]
        pwr_net = ""
        if _is_gnd_net(n0) and _is_power_net(n1):
            pwr_net = n1
        elif _is_gnd_net(n1) and _is_power_net(n0):
            pwr_net = n0
        if not pwr_net:
            continue
        v_rail = _infer_nominal_rail_voltage(pwr_net)
        if v_rail is None or v_rail <= 0:
            continue
        des = comp.designator or cid
        loc = (round(comp.x, 1), round(comp.y, 1))
        c_str = format_capacitance(c_values[cid]) if cid in c_values else ""
        cap_desc = f"{des} ({c_str + ', ' if c_str else ''}耐压 {v_rated:g}V)"

        if v_rated <= v_rail * 1.02:
            findings.append(
                RlcFinding(
                    code="CAP_VOLTAGE_OVERSTRESS",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="rlc_power",
                    message=(
                        f"电容耐压击穿/爆裂红牌警告：电源轨 '{pwr_net}' (~{v_rail:g}V) 上的电容 {cap_desc} "
                        f"额定耐压 ≤ 工作电压！上电后极易介质击穿短路甚至起火爆裂，建议选用 ≥ {max(10.0, math.ceil(v_rail * 1.8)):g}V 耐压规格！"
                    ),
                    designators=[des],
                    net_name=pwr_net,
                    location_mil=loc,
                    metrics={"rated_voltage_v": v_rated, "rail_voltage_v": v_rail},
                )
            )
        elif v_rated < v_rail * 1.25:
            findings.append(
                RlcFinding(
                    code="CAP_VOLTAGE_DERATING_INSUFFICIENT",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="rlc_power",
                    message=(
                        f"电容耐压降额裕量不足：电源轨 '{pwr_net}' (~{v_rail:g}V) 上的电容 {cap_desc} "
                        f"耐压裕量仅 {(v_rated / v_rail - 1.0) * 100:.0f}% (< 25% 安全下限)，浪涌冲击易失效且 MLCC 直流偏置容量严重衰减，"
                        f"建议升级至 ≥ {math.ceil(v_rail * 1.6):g}V 耐压"
                    ),
                    designators=[des],
                    net_name=pwr_net,
                    location_mil=loc,
                    metrics={"rated_voltage_v": v_rated, "rail_voltage_v": v_rail},
                )
            )

    # -----------------------------------------------------------------------
    # 8. Unvalued Passive (Missing `Value` / Unbound MPN) SMT Production Mistake Check
    # -----------------------------------------------------------------------
    missing_passives: list[tuple[str, ComponentPrimitive, str, list[str]]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        role = roles.get(cid, "")
        if role not in ("resistor", "capacitor", "inductor") or is_component_dnp(comp):
            continue
        has_val = (cid in r_values) or (cid in c_values) or (cid in l_values)
        if has_val:
            continue
        cnets = [n for n in comp_pins.get(cid, {}).values() if n]
        if not cnets:
            continue
        missing_passives.append((cid, comp, role, cnets))

    role_cn = {"resistor": "电阻", "capacitor": "电容", "inductor": "电感"}
    if 0 < len(missing_passives) <= 5:
        for cid, comp, role, cnets in missing_passives:
            des = comp.designator or cid
            non_gnd = next((n for n in cnets if not _is_gnd_net(n)), cnets[0])
            findings.append(
                RlcFinding(
                    code="PASSIVE_VALUE_MISSING",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="rlc_bom",
                    message=(
                        f"BOM 参数缺失防呆：{role_cn[role]} {des} (连接网络 {cnets}) 未填写可读物理参数 Value 且未绑定可识别的立创商城料号，"
                        f"无法核验电气合理性，且在 SMT 贴片生产中极易漏贴或贴错！"
                    ),
                    designators=[des],
                    net_name=non_gnd,
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"role": role, "nets": cnets},
                )
            )
    elif len(missing_passives) > 5:
        sample_des = [c.designator or cid for cid, c, _, _ in missing_passives[:10]]
        c0 = missing_passives[0][1]
        findings.append(
            RlcFinding(
                code="PASSIVE_VALUE_MISSING",
                severity="WARNING",
                confidence="CONFIRMED",
                category="rlc_bom",
                message=(
                    f"BOM 批量参数缺失防呆：全板共有 {len(missing_passives)} 颗阻容感器件（如 {sample_des} 等）未填写 Value 参数且未绑定立创料号，"
                    f"请在原理图中补齐阻容感数值后再投板 SMT 贴片！"
                ),
                designators=sample_des,
                location_mil=(round(c0.x, 1), round(c0.y, 1)),
                metrics={"missing_count": len(missing_passives), "sample_designators": sample_des},
            )
        )

    return findings
