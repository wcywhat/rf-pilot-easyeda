"""Unified Passive Component Value Fallback Chain & Word-Boundary DNP Exclusion.

Deterministic SI value extraction (`Ω`, `F`, `H`, `V`) across EasyEDA Pro component
attributes in strict priority order:
1. Explicit value attributes: `Value`, `Resistance`, `Capacitance`, `Inductance`, `阻值`, `容值`, `感值`
2. `Comment`
3. `Name` (e.g. `8.2k`, `10p`, `550`, `2.2uH`, `0`, `DNP` — excluding SMD package codes)
4. `DeviceName` / `LCSC Part Name` / `Manufacturer Part` / `Description` (including EIA MPN codes)

Also provides word-boundary `is_component_dnp(comp)` immune to part-number substrings
(`LM358NC`, `NTC`, `INDUCTOR`, `SYNC`, `BNC`, `CONN`, `INC`).
"""

from __future__ import annotations

import json
import re
from typing import Any

from rf_pilot.eprj3.parser import ComponentPrimitive

SMD_PACKAGE_CODES: frozenset[str] = frozenset({
    "01005", "0201", "0402", "0603", "0805",
    "1206", "1210", "1812", "2010", "2512",
})

_CAP_UNIT_MULT = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "μ": 1e-6, "µ": 1e-6, "m": 1e-3, "": 1.0}
_IND_UNIT_MULT = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "μ": 1e-6, "µ": 1e-6, "m": 1e-3, "": 1.0}
_UNIROYAL_SUB_OHM_MULT = {"J": 1e-1, "K": 1e-2, "L": 1e-3, "M": 1e-4}

_TOLERANCE_TOKEN_RE = re.compile(
    r"(?:±|\+/-|\+-)\s*\d+(?:\.\d+)?\s*(?:%|(?:[pPnNuUµμmMkKG])?(?:[fFhH]|Ω|ohm|ohms))(?![A-Za-z0-9])",
    flags=re.IGNORECASE,
)
_DNP_WORD_RE = re.compile(
    r"\b(?:DNP|DNI|DNS|NC|N/C|NM|NF|NO\s*FIT|NOT\s+POPULATED|DO\s+NOT\s+POPULATE)\b",
    flags=re.IGNORECASE,
)
_DNP_ZH_RE = re.compile(r"(?:不贴|不焊|空贴)")
_BOM_NO_VALUES: frozenset[str] = frozenset({"no", "false", "0", "否"})
_MOUNT_NO_VALUES: frozenset[str] = frozenset({"no", "false", "0", "否", "unmounted", "dnp"})
_BOM_FLAG_ATTRS = ("Add into BOM", "BOM", "Include in BOM")
_DNP_TEXT_ATTRS = ("Value", "Comment", "Name", "BOM", "Mount Type", "Mounted", "Supplier Part")

_EXPLICIT_VALUE_ATTRS = ("Value", "Resistance", "Capacitance", "Inductance", "阻值", "容值", "感值")
_ROLE_EXPLICIT_MAP = {
    "resistor": ("Value", "Resistance", "阻值"),
    "capacitor": ("Value", "Capacitance", "容值"),
    "inductor": ("Value", "Inductance", "感值"),
}

_SAMSUNG_VOLT_CODE = {"R": 4.0, "Q": 6.3, "P": 10.0, "O": 16.0, "A": 25.0, "L": 35.0, "B": 50.0, "C": 100.0, "D": 200.0, "E": 250.0, "G": 500.0, "H": 630.0, "I": 1000.0, "J": 2000.0}
_YAGEO_VOLT_CODE = {"4": 4.0, "5": 6.3, "6": 10.0, "7": 16.0, "8": 25.0, "9": 50.0, "0": 100.0, "A": 200.0, "B": 500.0, "C": 1000.0}
_MURATA_VOLT_CODE = {"0E": 2.5, "0G": 4.0, "0J": 6.3, "1A": 10.0, "1C": 16.0, "1E": 25.0, "YA": 35.0, "1V": 35.0, "1H": 50.0, "2A": 100.0, "2D": 200.0, "2E": 250.0, "2W": 450.0, "2H": 500.0, "3A": 1000.0}
_TAIYO_VOLT_CODE = {"A": 4.0, "J": 6.3, "L": 10.0, "E": 16.0, "T": 25.0, "G": 35.0, "U": 50.0, "H": 100.0, "Q": 250.0}


def _strip_tolerance_tokens(raw: str) -> str:
    """Strip tolerance clauses (e.g. '±0.05pF', '±10%', '+/-0.1pF') before nominal SI parsing."""
    return _TOLERANCE_TOKEN_RE.sub(" ", raw or "")


def _unwrap_attr_text(raw: Any) -> str:
    if raw is None:
        return ""
    s = str(raw).strip()
    if not s or s.startswith("={"):
        return ""
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            if isinstance(obj, dict) and obj.get("name"):
                name_s = str(obj["name"]).strip()
                return "" if name_s.startswith("={") else name_s
        except (json.JSONDecodeError, TypeError):
            pass
    return s


def _is_dnp_text(text: str) -> bool:
    s = (text or "").strip()
    if not s or s.startswith("={"):
        return False
    return bool(_DNP_WORD_RE.search(s) or _DNP_ZH_RE.search(s) or s == "预留")


def is_component_dnp(comp: ComponentPrimitive) -> bool:
    """Return True when a component is marked Do-Not-Populate / Not-Connected using word boundaries."""
    for bom_key in _BOM_FLAG_ATTRS:
        raw = comp.attrs.get(bom_key)
        if raw is not None and str(raw).strip().lower() in _BOM_NO_VALUES:
            return True
    for m_key in ("Mount Type", "Mounted"):
        raw = comp.attrs.get(m_key)
        if raw is not None and str(raw).strip().lower() in _MOUNT_NO_VALUES:
            return True
    for key in _DNP_TEXT_ATTRS:
        s = _unwrap_attr_text(comp.attrs.get(key))
        if s and _is_dnp_text(s):
            return True
    return False


def format_resistance(ohms: float) -> str:
    if ohms == 0.0:
        return "0Ω"
    if ohms < 1.0:
        return f"{ohms * 1e3:.3g}mΩ"
    if ohms < 1e3:
        return f"{ohms:.4g}Ω"
    return f"{ohms / 1e3:.4g}kΩ" if ohms < 1e6 else f"{ohms / 1e6:.4g}MΩ"


def format_capacitance(farads: float) -> str:
    if farads < 1e-9:
        return f"{farads * 1e12:.4g}pF"
    return f"{farads * 1e9:.4g}nF" if farads < 1e-6 else f"{farads * 1e6:.4g}μF"


def format_inductance(henries: float) -> str:
    if henries < 1e-6:
        return f"{henries * 1e9:.4g}nH"
    return f"{henries * 1e6:.4g}μH" if henries < 1e-3 else f"{henries * 1e3:.4g}mH"


def _strip_lcsc_suffix(mpn: str) -> str:
    return re.sub(r"_C\d+$", "", mpn.strip().upper())


def _decode_eia_digit_code(code: str, base_unit: float) -> float | None:
    """Decode 3- or 4-digit EIA value code (e.g. '104'->10*10^4, '3601'->360*10^1, '2R2'->2.2, 'R47'->0.47)."""
    s = code.strip().upper()
    if s.startswith("R") and s[1:].isdigit():
        return float(f"0.{s[1:]}") * base_unit
    if "R" in s:
        m_r = re.fullmatch(r"(\d+)R(\d*)", s)
        return float(f"{m_r.group(1)}.{m_r.group(2)}" if m_r.group(2) else m_r.group(1)) * base_unit if m_r else None
    if re.fullmatch(r"0{3,4}", s):
        return 0.0
    if len(s) == 3 and s.isdigit():
        return float(s[:2]) * (10 ** int(s[2])) * base_unit
    if len(s) == 4 and s.isdigit():
        return float(s[:3]) * (10 ** int(s[3])) * base_unit
    return None


def _eval_euro_rkm_token(tok: str) -> float | None:
    if tok in ("0R", "0", "0R0", "0R00"):
        return 0.0
    if tok.startswith("R") and tok[1:].isdigit():
        return float(f"0.{tok[1:]}")
    m_eu = re.fullmatch(r"(\d+)([RKM])(\d*)", tok)
    if not m_eu:
        return None
    whole, sep, frac = m_eu.groups()
    num = float(f"{whole}.{frac}") if frac else float(whole)
    return num * (1.0 if sep == "R" else (1e3 if sep == "K" else 1e6))


def _decode_resistor_mpn_ohm(mpn: str) -> float | None:
    """Decode resistance from standard SMD resistor / trimmer MPNs."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    if m := re.match(r"^(?:0201|0402|0603|0805|1206|1210|2010|2512)W[A-Z0-9]{2}(\d{3})([JKLM])(?:[TBA]|$)", s):
        return float(m.group(1)) * _UNIROYAL_SUB_OHM_MULT[m.group(2)]
    if m := re.match(r"^(?:0201|0402|0603|0805|1206|1210|2010|2512)W[A-Z0-9]{2}(0000|\d+R\d*|\d{4}|\d{3})(?:[JFGKMTBA]|$)", s):
        return _decode_eia_digit_code(m.group(1), 1.0)
    if m := re.match(r"^R[CTLV]\d{4}[A-Z]{2}-\d{2}(R\d+|[0-9]+(?:[RKM][0-9]*)?)L?$", s):
        return _eval_euro_rkm_token(m.group(1))
    if m := re.match(r"^CRCW\d{4}(0000Z|\d+[RKM]\d*)[A-Z0-9]{3,5}$", s):
        return 0.0 if m.group(1).startswith("0000") else _eval_euro_rkm_token(m.group(1))
    if m := re.match(r"^ERJ[0-9A-Z]{3,5}?(0R00|\d+R\d*|\d{3,4})[VX]$", s):
        return _decode_eia_digit_code(m.group(1), 1.0)
    if m := re.match(r"^RMC\d{4}(\d+(?:\.\d+)?)([RKM]?)\d+%", s):
        num, sep = float(m.group(1)), m.group(2)
        return num * (1e6 if sep == "M" else (1e3 if sep == "K" else 1.0))
    if m := re.match(r"^(?:FRC|WR|CR|RM)(?:0201|0402|0603|0805|1206|1210|2010|2512|02|03|04|06|08|12)[A-Z\-]{1,4}(0000|000|R\d+|\d+R\d*|\d{4}|\d{3})(?:\s*[A-Z]{1,4}|$)", s):
        return _decode_eia_digit_code(m.group(1), 1.0)
    if m := re.match(r"^RMC[FP]\d{4}[A-Z]{2}(0R0|0000|\d+[RKM]\d*|\d{3,4})[A-Z0-9]*$", s):
        return _eval_euro_rkm_token(m.group(1)) or _decode_eia_digit_code(m.group(1), 1.0)
    if m := re.match(r"^RTT\d{2}(000|0000|\d+R\d*|\d{3,4})[A-Z]{2,3}$", s):
        return _decode_eia_digit_code(m.group(1), 1.0)
    if m := re.search(r"(?:3296|3266|3362|3386|3006|3314|3299|3329|3352)[A-Z0-9-]*-([1-9]\d[0-6])(?:[A-Z]|$)", s):
        return _decode_eia_digit_code(m.group(1), 1.0)
    return None


def _decode_capacitor_mpn_farad(mpn: str) -> float | None:
    """Decode capacitance from standard MLCC MPNs."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    for pat in (
        r"^CL\d{2}[A-Z](\d{2}[0-7]|\dR\d)[A-Z0-9]{6,10}$",
        r"^CC\d{4}[A-Z]{2}(?:NPO|NP0|C0G|X5R|X7R|X6S|Y5V)[0-9A-Z]{3}(\d{2}[0-7]|\dR\d)$",
        r"^(?:FCC|CGA)?(?:0201|0402|0603|0805|1206|1210)(?:CG|NP0|NPO|X5R|X7R|X6S|Y5V|B|X|F|Y)(\d{2}[0-7]|\dR\d)[A-Z]\d{2,3}[A-Z0-9]*$",
        r"^(?:GRM|GCM|GJM)\d{2}[A-Z0-9]{4}(\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9]{3,6}$",
        r"^[JLETMUAG]MK\d{3}[A-Z0-9]{2,4}(\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9-]*$",
    ):
        if m := re.match(pat, s):
            return _decode_eia_digit_code(m.group(1), 1e-12)
    if m := re.match(r"^(?:CAP|MLCC|C)[-_ ]?(?:0201|0402|0603|0805|1206|1210)?[-_ ]?([1-9]\d[0-7]|\dR\d)$", s):
        return _decode_eia_digit_code(m.group(1), 1e-12)
    return _decode_eia_digit_code(s, 1e-12) if re.fullmatch(r"[1-9]\d[0-7]", s) else None


def _decode_inductor_mpn_henry(mpn: str) -> float | None:
    """Decode inductance from standard RF & power inductor MPNs."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    if m := re.match(r"^(?:LQW|LQG|LQP|SDFL|MLG|HK)\d{2,4}[A-Z]{1,3}(\d+N\d*|\d+R\d+|R\d+)[A-Z0-9]+$", s):
        tok = m.group(1)
        if "N" in tok:
            w, f = tok.split("N", 1)
            return float(f"{w}.{f}" if f else w) * 1e-9
        return float(f"0.{tok[1:]}") * 1e-6 if tok.startswith("R") else float(tok.replace("R", ".")) * 1e-6
    if m := re.match(r"^(?:MLP|VLS|SLF|SPM|SWPA|MWSA|WPN|FXL|MCS|SRP|IHLP|XAL|XFL|NRS|SRN|LQH)[0-9A-Z]+?(?:-)?(R\d+|\d+R\d+|[1-9]\d[0-2])(?:-)?[MKTN][A-Z0-9]*$", s):
        return _decode_eia_digit_code(m.group(1), 1e-6)
    if m := re.match(r"^(?:IND|L)[-_ ]?(?:0201|0402|0603|0805|1206)?[-_ ]?(\d+R\d+|R\d+)$", s):
        return _decode_eia_digit_code(m.group(1), 1e-6)
    return _decode_eia_digit_code(s, 1e-6) if re.fullmatch(r"(?:\d+R\d+|R\d+)", s) else None


def _decode_capacitor_mpn_voltage(mpn: str) -> float | None:
    """Decode rated DC voltage (Volts) from standard MLCC manufacturer part numbers."""
    s = _strip_lcsc_suffix(mpn)
    if not s:
        return None
    if m := re.match(r"^CL\d{2}[A-Z](?:\d{2}[0-7]|\dR\d)[A-Z]([RQPOALBCDEGHIJ])[A-Z0-9]{4,8}$", s):
        return _SAMSUNG_VOLT_CODE.get(m.group(1))
    if m := re.match(r"^CC\d{4}[A-Z]{2}(?:NPO|NP0|C0G|X5R|X7R|X6S|Y5V)([4567890ABC])[A-Z]{2}(?:\d{2}[0-7]|\dR\d)$", s):
        return _YAGEO_VOLT_CODE.get(m.group(1))
    if m := re.match(r"^(?:FCC|CGA)?(?:0201|0402|0603|0805|1206|1210)(?:CG|NP0|NPO|X5R|X7R|X6S|Y5V|B|X|F|Y)(?:\d{2}[0-7]|\dR\d)[A-Z](6R3|\d{3})[A-Z][A-Z0-9]*$", s):
        vc = m.group(1)
        if vc == "6R3":
            return 6.3
        v_eia = _decode_eia_digit_code(vc, 1.0)
        return v_eia if (v_eia is not None and 2.5 <= v_eia <= 3000.0) else None
    if m := re.match(r"^(?:GRM|GCM|GJM)\d{2}[A-Z0-9]{2}(0E|0G|0J|1A|1C|1E|YA|1V|1H|2A|2D|2E|2W|2H|3A)(?:\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9]{3,6}$", s):
        return _MURATA_VOLT_CODE.get(m.group(1))
    if m := re.match(r"^([AJLETGUHQ])MK\d{3}[A-Z0-9]{2,4}(?:\d{2}[0-7]|\dR\d)[A-Z][A-Z0-9-]*$", s):
        return _TAIYO_VOLT_CODE.get(m.group(1))
    return None


def _iter_passive_candidates(comp: ComponentPrimitive, role: str | None = None) -> list[tuple[str, str, int]]:
    """Return `[(source_key, cleaned_text, tier)]` in strict priority order (1..4)."""
    t1_keys = _ROLE_EXPLICIT_MAP.get(role or "", _EXPLICIT_VALUE_ATTRS)
    candidates: list[tuple[str, str, int]] = []
    seen: set[tuple[str, str]] = set()

    def _push(src: str, val: str, tier: int) -> None:
        if val and (src, val) not in seen:
            seen.add((src, val))
            candidates.append((src, val, tier))

    for k in t1_keys:
        _push(k, _unwrap_attr_text(comp.attrs.get(k)), 1)
    if role in _ROLE_EXPLICIT_MAP:
        for k in _EXPLICIT_VALUE_ATTRS:
            if k not in t1_keys:
                _push(k, _unwrap_attr_text(comp.attrs.get(k)), 1)
    _push("Comment", _unwrap_attr_text(comp.attrs.get("Comment")), 2)
    _push("Name", _unwrap_attr_text(comp.attrs.get("Name")), 3)
    for k in ("DeviceName", "LCSC Part Name", "Manufacturer Part", "Description"):
        _push(k, _unwrap_attr_text(comp.attrs.get(k)), 4)
    return candidates


def _candidate_value_strings(comp: ComponentPrimitive, specific_key: str) -> list[str]:
    role = {"Resistance": "resistor", "Capacitance": "capacitor", "Inductance": "inductor"}.get(specific_key)
    return [val for _, val, _ in _iter_passive_candidates(comp, role=role)]


def _parse_single_text_si(
    role: str, raw: str, *, explicit_value_field: bool = False, allow_bare_number: bool = True,
) -> float | None:
    """Parse SI value from a single attribute string with strict SMD-package bare-integer exclusion."""
    s = (raw or "").strip()
    if not s or s.startswith("={") or _is_dnp_text(s):
        return None
    s_clean = _strip_tolerance_tokens(s)
    s_str = s_clean.strip()
    if not s_str:
        return None

    if role == "resistor":
        if re.search(r"(?<![A-Za-z0-9.])0(?:\.0+)?\s*(?:Ω|ohm|ohms|R)\b", s_clean, flags=re.IGNORECASE) or (
            explicit_value_field and s_str in ("0", "0.0", "000", "0000")
        ):
            return 0.0
        for m_eu in re.finditer(r"(?<![A-Za-z0-9_])(\d+)([RrKkMm])(\d+)(?![A-Za-z0-9_])", s_clean):
            whole, sep, frac = m_eu.groups()
            return float(f"{whole}.{frac}") * (1.0 if sep in "Rr" else (1e3 if sep in "Kk" else 1e6))
        for m_rsub in re.finditer(r"(?<![A-Za-z0-9_])R(0\d+)(?![A-Za-z0-9_])", s_clean, flags=re.IGNORECASE):
            if explicit_value_field:
                return float(f"0.{m_rsub.group(1)}")
        for m in re.finditer(r"(?<![A-Za-z0-9_])(\d+(?:\.\d+)?)\s*(meg|m|k|K|M|G|R|r)?\s*(Ω|ohm|ohms)?(?![A-Za-z0-9])", s_clean):
            num_s, pfx, ohm_sym = m.group(1), m.group(2) or "", m.group(3) or ""
            tail = s_clean[m.end() :].lstrip()
            if not ohm_sym and not pfx:
                if not (explicit_value_field and allow_bare_number) or num_s in SMD_PACKAGE_CODES:
                    continue
                if tail and re.match(r"^(?:%|V\b|VDC|VAC|A\b|mA|uA|W\b|mW|Hz|kHz|MHz|GHz|ppm|°C)", tail, re.IGNORECASE):
                    continue
                if re.fullmatch(r"\d+(?:\.\d+)?", s_str) or all(tok in SMD_PACKAGE_CODES or re.fullmatch(r"\d+(?:\.\d+)?%?", tok) for tok in s_str.split()):
                    return float(num_s)
                continue
            if not ohm_sym:
                if not explicit_value_field and pfx not in ("k", "K", "M", "meg", "R", "r"):
                    continue
                if tail[:4].upper().startswith(("HZ", "BPS", "V", "A", "W", "F", "H", "B")):
                    continue
            mult = 1e6 if (pfx == "M" or pfx.lower() == "meg") else (
                (1e-3 if ohm_sym else 1e6) if pfx == "m" else (1e3 if pfx in ("k", "K") else (1e9 if pfx == "G" else 1.0))
            )
            return float(num_s) * mult
        return _decode_resistor_mpn_ohm(s)

    if role == "capacitor":
        if explicit_value_field:
            for m_eu in re.finditer(r"(?<![A-Za-z0-9_])(\d+)([pPnNuUµμ])(\d+)[fF]?(?![A-Za-z0-9_])", s_clean):
                whole, sep, frac = m_eu.groups()
                return float(f"{whole}.{frac}") * _CAP_UNIT_MULT["u" if sep in ("U", "u", "μ", "µ") else sep.lower()]
        pat = r"(?<![A-Za-z0-9_])(\d+(?:\.\d+)?)\s*([pPnNuUµμm])\s*([fF])?(?![A-Za-z0-9])" if explicit_value_field else r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*([pPnNuUµμm])\s*([fF])(?![A-Za-z0-9])"
        for m in re.finditer(pat, s_clean):
            num_s, u_s, f_sym = m.groups()
            if u_s == "m" and not f_sym:
                continue
            return float(num_s) * _CAP_UNIT_MULT["u" if u_s in ("U", "u", "μ", "µ") else u_s.lower()]
        if explicit_value_field and allow_bare_number and s_str not in SMD_PACKAGE_CODES and re.fullmatch(r"[1-9]\d[0-7]", s_str):
            return float(s_str[:2]) * (10 ** int(s_str[2])) * 1e-12
        return _decode_capacitor_mpn_farad(s)

    if role == "inductor":
        if explicit_value_field:
            for m_eu in re.finditer(r"(?<![A-Za-z0-9_])(\d+)([nNuUµμm])(\d+)[hH]?(?![A-Za-z0-9_])", s_clean):
                whole, sep, frac = m_eu.groups()
                return float(f"{whole}.{frac}") * _IND_UNIT_MULT["u" if sep in ("U", "u", "μ", "µ") else sep.lower()]
            if re.fullmatch(r"(?:\d+R\d+|R\d+)", s_str, flags=re.IGNORECASE):
                return _decode_eia_digit_code(s_str, 1e-6)
        pat = r"(?<![A-Za-z0-9_])(\d+(?:\.\d+)?)\s*([pPnNuUµμm])\s*([hH])?(?![A-Za-z0-9])" if explicit_value_field else r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*([pPnNuUµμm])\s*([hH])(?![A-Za-z0-9])"
        for m in re.finditer(pat, s_clean):
            num_s, u_s, h_sym = m.groups()
            if u_s == "m" and not h_sym:
                continue
            return float(num_s) * _IND_UNIT_MULT["u" if u_s in ("U", "u", "μ", "µ") else u_s.lower()]
        return _decode_inductor_mpn_henry(s)

    return None


def extract_passive_value_string(comp: ComponentPrimitive, role: str | None = None) -> tuple[str, str]:
    """Return `(val_str, source)` following the unified 4-tier fallback chain."""
    roles = (role,) if role in ("resistor", "capacitor", "inductor") else ("resistor", "capacitor", "inductor")
    for src, txt, tier in _iter_passive_candidates(comp, role=role):
        if tier <= 3 and _is_dnp_text(txt):
            return (txt, src)
        for r_cand in roles:
            if _parse_single_text_si(r_cand, txt, explicit_value_field=(tier <= 3)) is not None:
                return (txt, src)
    return ("", "")


def parse_resistance_ohm(comp: ComponentPrimitive) -> float | None:
    """Parse exact resistance in Ohms from a resistor component's fallback chain."""
    for _, raw, tier in _iter_passive_candidates(comp, role="resistor"):
        if (val := _parse_single_text_si("resistor", raw, explicit_value_field=(tier <= 3))) is not None:
            return val
    return None


def parse_capacitance_farad(comp: ComponentPrimitive) -> float | None:
    """Parse exact capacitance in Farads from a capacitor component's fallback chain."""
    for _, raw, tier in _iter_passive_candidates(comp, role="capacitor"):
        if (val := _parse_single_text_si("capacitor", raw, explicit_value_field=(tier <= 3))) is not None:
            return val
    return None


def parse_inductance_henry(comp: ComponentPrimitive) -> float | None:
    """Parse exact inductance in Henries from an inductor component's fallback chain."""
    for _, raw, tier in _iter_passive_candidates(comp, role="inductor"):
        if (val := _parse_single_text_si("inductor", raw, explicit_value_field=(tier <= 3))) is not None:
            return val
    return None


def parse_capacitor_voltage_rating(comp: ComponentPrimitive) -> float | None:
    """Parse capacitor DC voltage rating in Volts from `Voltage Rating`, fallback attributes, or MPN."""
    candidates: list[str] = []
    if (vr_attr := comp.attrs.get("Voltage Rating")) not in (None, ""):
        candidates.append(str(vr_attr))
    candidates.extend(val for _, val, _ in _iter_passive_candidates(comp, role="capacitor"))
    for raw in candidates:
        s = raw.strip()
        if not s or s.startswith("={"):
            continue
        for m in re.finditer(r"(?<![A-Za-z0-9.])(\d+(?:\.\d+)?)\s*([kK])?[vV](?:DC)?(?![A-Za-z0-9])", s):
            num_v = float(m.group(1)) * (1000.0 if m.group(2) else 1.0)
            if 1.5 <= num_v <= 5000.0:
                return num_v
        if (v_mpn := _decode_capacitor_mpn_voltage(s)) is not None:
            return v_mpn
    return None
