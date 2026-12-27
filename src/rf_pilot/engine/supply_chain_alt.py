"""Physics-Grounded MLCC DC-Bias Effective Capacitance & Supply-Chain Alternative Part Engine.

1. Ferroelectric Domain-Saturation MLCC DC-Bias Engine (`estimate_mlcc_dc_bias_retention`):
   Distinguishes non-derating caps (`C0G`/`NP0`, Aluminum Electrolytic, Tantalum/Polymer, Film, `< 10 nF`)
   from Class-II/III MLCCs (`X7R`, `X7S`, `X6S`, `X5R`, `Y5V`, `Z5U`) using calibrated active dielectric
   volume and knee voltage `V_50%(pkg, C_nom, V_rated, dielectric)`.
2. Board-Level MLCC DC-Bias & Regulator Stability Auditor (`audit_mlcc_dc_bias`,
   `check_mlcc_dc_bias_for_preflight`): emits `MLCC_DC_BIAS_DERATING_CRITICAL` (`CRITICAL` / `WARNING`).
3. BOM Supply-Chain Risk Audit & Smart Alternative Part Finder (`audit_bom_supply_chain_risk`,
   `find_alternative_part`): 45+ verified active ICs/MOSFETs across 12 hardware families + passives,
   optional live LCSC enrichment, pinout diffing, board `Vin`/`Vout` gating, E24 divider retuning, & cost delta.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import re
from typing import Any

from rf_pilot.eda.lceda_cli import (
    _OFFLINE_VERIFIED_JLCPCB_CATALOG,
    fetch_lcsc_device_datasheet,
    search_lcsc_components,
)
from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument, find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import SchematicDocument, parse_esch2
from .cost_down import _classify_part_library, _extract_smd_package, _is_effective_dnp, _parse_catalog_si, _parse_dielectric
from .datasheet_ingest import ingest_mcu_datasheet
from .pi_emc import DCDC_IC_KEYWORDS, _is_gnd_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role, format_capacitance, format_inductance, format_resistance,
    parse_capacitance_farad, parse_capacitor_voltage_rating, parse_inductance_henry, parse_resistance_ohm,
)

__all__ = [
    "EXTENDED_FEEDER_FEE_CNY", "SupplyChainFinding", "CrossRefPartSpec",
    "classify_capacitor_technology", "estimate_mlcc_dc_bias_retention",
    "audit_mlcc_dc_bias", "check_mlcc_dc_bias_for_preflight",
    "audit_bom_supply_chain_risk", "find_alternative_part",
]

EXTENDED_FEEDER_FEE_CNY: float = 20.0
USD_TO_CNY_REF: float = 7.25
RULE_MLCC_DC_BIAS: str = "MLCC_DC_BIAS_DERATING_CRITICAL"

_MLCC_PKG_EFF_VOLUME: dict[str, float] = {
    "01005": 0.008, "0201": 0.024, "0402": 0.095, "0603": 0.640, "0805": 2.650,
    "1206": 7.400, "1210": 13.50, "1812": 25.00, "2220": 42.00,
}
_DIELECTRIC_ALPHA: dict[str, float] = {
    "X7R": 0.78, "X7T": 0.84, "X7S": 0.90, "X6S": 0.98, "X5R": 1.04, "Y5V": 1.95, "Z5U": 2.00,
}
_DC_BIAS_BETA: float = 1.68
_DC_BIAS_FLOOR: float = 0.08
_SMALL_MLCC_PACKAGES: frozenset[str] = frozenset({"01005", "0201", "0402", "0603", "0805"})

_MPN_PACKAGE_PREFIXES: tuple[tuple[str, str], ...] = (
    ("CL02", "01005"), ("CL03", "0201"), ("CL05", "0402"), ("CL10", "0603"), ("CL21", "0805"), ("CL31", "1206"), ("CL32", "1210"),
    ("GRM02", "01005"), ("GJM02", "01005"), ("GRM03", "0201"), ("GJM03", "0201"), ("GRM15", "0402"), ("GJM15", "0402"), ("GCM15", "0402"),
    ("GRM18", "0603"), ("GCM18", "0603"), ("GRM21", "0805"), ("GCM21", "0805"), ("GRM31", "1206"), ("GCM31", "1206"), ("GRM32", "1210"),
    ("CM03", "0201"), ("CM05", "0402"), ("CM105", "0603"), ("CM21", "0805"), ("CM316", "1206"),
    ("CGA2", "0402"), ("CGA3", "0603"), ("CGA4", "0805"), ("CGA5", "1206"),
    ("C0603", "0201"), ("C1005", "0402"), ("C1608", "0603"), ("C2012", "0805"), ("C3216", "1206"),
)
_METRIC_LW_TO_EIA: tuple[tuple[float, float, str], ...] = (
    (0.4, 0.2, "01005"), (0.6, 0.3, "0201"), (1.0, 0.5, "0402"), (1.6, 0.8, "0603"),
    (2.0, 1.25, "0805"), (3.2, 1.6, "1206"), (3.2, 2.5, "1210"),
)
_DOMESTIC_MFG_TOKENS: tuple[str, ...] = (
    "GIGADEVICE", "兆易", "WCH", "沁恒", "GEEHY", "极海", "ARTERY", "雅特力", "ESPRESSIF", "乐鑫",
    "MICRONE", "微盟", "CJ", "JCET", "长电", "长晶", "HOLTEK", "合泰", "RICHTEK", "立锜",
    "SILERGY", "矽力杰", "AEROSEMI", "航天民芯", "SCT", "芯洲", "JOULWATT", "杰华特", "ETA", "钰泰",
    "SUOSEMI", "硕芯", "SIT", "芯力特", "GAINSIL", "聚洵", "COSINE", "科芯", "TECH PUBLIC", "台舟",
    "UMW", "友台", "HGSEMI", "华冠", "FH", "风华", "CCTC", "三环", "UNI-ROYAL", "厚声", "SUNLORD", "顺络",
    "ROCKCHIP", "瑞芯微", "3PEAK", "思瑞浦", "SGMICRO", "圣邦", "CHIPOWN", "芯朋", "SOUTHCHIP", "南芯",
)
_FOREIGN_HIGH_RISK_IC_TOKENS: tuple[tuple[str, str], ...] = (
    ("STM32F103", "STM32F103C8T6"), ("STM32F405", "STM32F405RGT6"), ("TPS54302", "TPS54302DDCR"),
    ("TPS5430", "TPS5430DDAR"), ("TPS54331", "TPS54331DR"), ("TLV62569", "TLV62569DBVR"),
    ("TLV75533", "TLV75533PDBVR"), ("MP1584", "MP1584EN"), ("CP2102", "CP2102N-A02-GQFN28R"),
    ("FT232R", "FT232RL-REEL"), ("SN65HVD230", "SN65HVD230DR"), ("TJA1050", "TJA1050T"),
    ("MAX3485", "MAX3485ESA+T"), ("AMS1117-3.3", "AMS1117-3.3"), ("AP2112K-3.3", "AP2112K-3.3TRG1"),
    ("XC6206P332", "XC6206P332MR"), ("USBLC6-2", "USBLC6-2SC6"), ("AD9833", ""),
    ("LT3045", ""), ("LT3094", ""), ("ISL9113", ""),
)


@dataclass
class SupplyChainFinding:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str
    confidence: str
    category: str = "rlc_power"
    message: str = ""
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ===========================================================================
# 1. Physics-Grounded MLCC DC-Bias Effective Capacitance Engine
# ===========================================================================
def _clean_attr_text(val: Any) -> str:
    if val is None:
        return ""
    s = str(val).strip()
    if not s or s.startswith("={"):
        return ""
    if s.startswith("{"):
        try:
            parsed = json.loads(s)
            if isinstance(parsed, dict) and parsed.get("name"):
                return str(parsed["name"]).strip()
        except json.JSONDecodeError:
            return s
    return s


def _effective_device_label(comp: ComponentPrimitive) -> str:
    return (
        _extract_device_name(comp)
        or _clean_attr_text(comp.attrs.get("Manufacturer Part"))
        or _clean_attr_text(comp.attrs.get("LCSC Part Name"))
        or _clean_attr_text(comp.attrs.get("Value"))
    )


def _effective_component_role(doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]]) -> str:
    role = classify_component_role(doc, cid, comp_pins)
    if role != "other":
        return role
    comp = doc.components.get(cid)
    if comp is None:
        return role
    u_des = (comp.designator or "").strip().upper()
    u_dev = _effective_device_label(comp).upper()
    pin_cnt = len(comp_pins.get(cid, {}))
    if any(k in u_dev for k in ("AMS1117", "LM1117", "LD1117", "TLV1117", "CJT1117", "ME6211", "XC6206", "RT9013", "AP2112", "HT7333", "TLV755", "LP5907")):
        return "ldo"
    if any(k in u_dev for k in DCDC_IC_KEYWORDS) or any(k in u_dev for k in ("TPS54", "MP1584", "SY808", "MT2492", "MT3608", "SX1308", "JW5068", "SCT24")):
        return "dcdc"
    if pin_cnt == 2:
        if u_des.startswith("C") and parse_capacitance_farad(comp) is not None:
            return "capacitor"
        if u_des.startswith("L") and parse_inductance_henry(comp) is not None:
            return "inductor"
        if u_des.startswith("R") and parse_resistance_ohm(comp) is not None:
            return "resistor"
    return role


def _normalize_mlcc_package(raw_pkg: str, mpn_hint: str = "") -> str:
    blob = f"{raw_pkg} {mpn_hint}".strip().upper()
    if not blob or any(tok in blob for tok in ("CASE-", "CASE_", "7343", "6032", "3528", "CAP-SMD_BD", "CAP-TH_BD", "C_ELE")):
        return ""
    # Check metric & vendor MPN prefixes FIRST so TDK C0603 (EIA 0201) is not misread as EIA 0603!
    s_mpn = re.sub(r"_C\d+$", "", mpn_hint.strip().upper()) if mpn_hint else ""
    raw_u = re.sub(r"_C\d+$", "", raw_pkg.strip().upper())
    cand_tokens = [t for t in (s_mpn, raw_u) if t]
    for tok in re.split(r"[\s,;()/]+", blob):
        clean_t = re.sub(r"_C\d+$", "", tok)
        if clean_t and clean_t not in cand_tokens:
            cand_tokens.append(clean_t)
    for token in cand_tokens:
        for pref, eia in _MPN_PACKAGE_PREFIXES:
            if token.startswith(pref):
                # Guard against plain EasyEDA footprint names like "C0603" (no trailing MPN suffix)
                if pref == "C0603" and len(token) <= 6:
                    continue
                return eia
        if m_ty := re.match(r"^[AJLETGUHQ]MK(063|105|107|212|316|325)", token):
            return {"063": "0201", "105": "0402", "107": "0603", "212": "0805", "316": "1206", "325": "1210"}[m_ty.group(1)]
    for eia in ("01005", "0201", "0402", "0603", "0805", "1206", "1210", "1812", "2220"):
        if re.search(rf"(?<![0-9]){eia}(?![0-9])", blob):
            return eia
    if m_lw := re.search(r"L(\d+(?:\.\d+)?)\s*[-X×_]\s*W(\d+(?:\.\d+)?)", blob):
        l_mm, w_mm = float(m_lw.group(1)), float(m_lw.group(2))
        for ref_l, ref_w, eia in _METRIC_LW_TO_EIA:
            if abs(l_mm - ref_l) <= 0.18 and abs(w_mm - ref_w) <= 0.15:
                return eia
    return ""


def _decode_dielectric_from_text(blob: str) -> str:
    u = (blob or "").upper()
    if not u:
        return ""
    for tok in ("C0G", "NP0", "NPO", "U2J"):
        if re.search(rf"(?<![A-Z0-9]){tok}(?![A-Z0-9])", u) or "CG" in re.findall(r"(?:0201|0402|0603|0805|1206)(CG)", u):
            return "C0G"
    for tok in ("X7R", "X7S", "X7T", "X6S", "X5R", "Y5V", "Z5U"):
        if tok in u:
            return tok
    for token in re.split(r"[\s,;()/]+", u):
        clean = re.sub(r"_C\d+$", "", token)
        if m_cl := re.match(r"^CL\d{2}([CBAXYF])(?:\d{2}[0-7]|\dR\d)", clean):
            return {"C": "C0G", "B": "X7R", "A": "X5R", "X": "X6S", "Y": "X7S", "F": "Y5V"}[m_cl.group(1)]
        if m_grm := re.match(r"^(?:GRM|GCM|GJM)\d{2}[0-9A-Z](5C|R7|R6|C8|C7|F5)", clean):
            return {"5C": "C0G", "R7": "X7R", "R6": "X5R", "C8": "X6S", "C7": "X7S", "F5": "Y5V"}[m_grm.group(1)]
        if m_fh := re.match(r"^(?:0201|0402|0603|0805|1206)(CG|B|X|F)(?:\d{2}[0-7]|\dR\d)", clean):
            return {"CG": "C0G", "B": "X7R", "X": "X5R", "F": "Y5V"}[m_fh.group(1)]
        if m_ty := re.match(r"^[AJLETGUHQ]MK\d{3}[A-Z]?(CG|B7|BJ|C6|C7)", clean):
            return {"CG": "C0G", "B7": "X7R", "BJ": "X5R", "C6": "X6S", "C7": "X7S"}[m_ty.group(1)]
    return ""


def _detect_exempt_cap_technology(blob: str) -> str:
    u = (blob or "").upper()
    if not u:
        return ""
    if any(k in u for k in ("AL_ELEC", "ELECTROLYTIC", "ALUMINUM", "E-CAP", "ECAP", "C_ELE", "CAP-SMD_BD", "CAP-TH_BD", "电解", "铝电解")) or re.search(
        r"\b(?:4|5|6\.3|8|10|12\.5|16)\s*[X×]\s*(?:5\.4|5\.8|7\.7|10\.2|10\.5|13\.5)\b", u
    ):
        return "AL_ELEC"
    if any(k in u for k in ("TANT", "POSCAP", "POLYMER", "SP-CAP", "CASE-A", "CASE-B", "CASE-C", "CASE-D", "CASE_A", "CASE_B", "CASE_C", "CASE_D", "7343", "6032", "3528-21", "钽", "固态电容")):
        return "TANT_POLYMER"
    if any(k in u for k in ("FILM", "CBB", "MKP", "MKT", "POLYPROPYLENE", "POLYESTER", "薄膜")):
        return "FILM"
    return ""


def classify_capacitor_technology(comp: ComponentPrimitive) -> dict[str, Any]:
    """Classify a `ComponentPrimitive` capacitor's technology, EIA package, dielectric, and rated voltage."""
    keys = ("Value", "Dielectric", "Temperature Coefficient", "Type", "LCSC Part Name", "Description", "Manufacturer Part", "Package", "Supplier Footprint", "FootprintName", "3D Model Title")
    fields = [_clean_attr_text(comp.attrs.get(k)) for k in keys]
    dev_name = _extract_device_name(comp)
    if dev_name:
        fields.append(dev_name)
    if tags := " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or [])):
        fields.append(tags)
    blob = " ".join(f for f in fields if f)

    exempt_tech = _detect_exempt_cap_technology(blob)
    diel = _parse_dielectric(comp)
    diel = "C0G" if diel == "NP0/C0G" else (diel or _decode_dielectric_from_text(blob))
    mpn_hint = _clean_attr_text(comp.attrs.get("Manufacturer Part")) or dev_name
    fp_raw = _clean_attr_text(comp.attrs.get("Package") or comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName"))
    pkg = "" if exempt_tech else (_normalize_mlcc_package(fp_raw, mpn_hint) or _extract_smd_package(comp) or _normalize_mlcc_package(blob, mpn_hint))
    v_rated, c_nom_f = parse_capacitor_voltage_rating(comp), parse_capacitance_farad(comp)

    if exempt_tech:
        cap_tech = exempt_tech
    elif diel == "C0G" or (c_nom_f is not None and c_nom_f < 10e-9 and not diel):
        cap_tech = "CLASS1_C0G"
        if not diel and c_nom_f is not None and c_nom_f < 1e-9:
            diel = "C0G"
    else:
        cap_tech = "CLASS2_MLCC"
    return {"cap_technology": cap_tech, "package": pkg, "dielectric": diel, "v_rated_v": v_rated, "c_nom_f": c_nom_f}


def estimate_mlcc_dc_bias_retention(
    c_nom_f: float,
    v_dc: float,
    package: str,
    dielectric: str = "",
    v_rated: float | None = None,
    cap_technology: str = "",
) -> dict[str, Any]:
    """Estimate real DC-bias effective capacitance using ferroelectric domain saturation physics."""
    c_nom, abs_v = max(0.0, float(c_nom_f)), abs(float(v_dc))
    raw_blob = f"{package} {dielectric} {cap_technology}"
    exempt_tech = _detect_exempt_cap_technology(f"{cap_technology} {package} {dielectric}")
    diel = _decode_dielectric_from_text(f"{dielectric} {cap_technology} {package}")
    pkg_norm = "" if exempt_tech else _normalize_mlcc_package(package)

    if c_nom <= 0.0:
        return {
            "c_nom_f": 0.0, "c_eff_f": 0.0, "retention_ratio": 1.0, "loss_pct": 0.0, "v_dc": float(v_dc),
            "package": pkg_norm or package.strip().upper(), "dielectric": diel or dielectric.strip().upper(),
            "cap_technology": exempt_tech or cap_technology or "UNKNOWN", "is_class2_mlcc": False, "v50_knee_v": None,
        }

    is_exempt = (
        bool(exempt_tech)
        or diel in ("C0G", "NP0", "NPO", "U2J")
        or "C0G" in raw_blob.upper()
        or "NP0" in raw_blob.upper()
        or (c_nom < 10e-9 and diel not in _DIELECTRIC_ALPHA)
    )
    if is_exempt:
        ret = 1.0 if abs_v < 1e-6 else round(max(0.99, 1.0 - 0.001 * min(abs_v, 10.0)), 4)
        return {
            "c_nom_f": c_nom, "c_eff_f": c_nom * ret, "retention_ratio": ret,
            "loss_pct": round((1.0 - ret) * 100.0, 2), "v_dc": float(v_dc),
            "package": pkg_norm or package.strip().upper(), "dielectric": diel or ("C0G" if not exempt_tech else exempt_tech),
            "cap_technology": exempt_tech or "CLASS1_C0G", "is_class2_mlcc": False, "v50_knee_v": None,
        }

    c_uf = c_nom * 1e6
    eff_pkg = pkg_norm if pkg_norm in _MLCC_PKG_EFF_VOLUME else "0805"
    if not diel:
        diel = "X5R" if (c_uf >= 2.2 and eff_pkg in ("01005", "0201", "0402", "0603")) else "X7R"
    alpha = _DIELECTRIC_ALPHA.get(diel, _DIELECTRIC_ALPHA["X5R"])
    vc_ratio = _MLCC_PKG_EFF_VOLUME[eff_pkg] / max(c_uf, 1e-4)
    vr_eff = float(v_rated) if (v_rated is not None and v_rated > 0) else 10.0
    if vr_eff >= 10.0:
        m_vr = 1.0 + 0.30 * min(1.8, (vr_eff - 10.0) / 15.0) * min(1.0, vc_ratio / 0.04)
    else:
        low_v_frac = max(0.0, min(1.0, (10.0 - vr_eff) / 3.7))
        hi_c_frac = max(0.0, min(1.0, (c_uf - 4.7) / 15.3))
        m_vr = 1.0 - 0.32 * low_v_frac * hi_c_frac
    v50 = 9.5 * (vc_ratio ** 0.31) * m_vr
    ret = 1.0 if abs_v < 1e-6 else round(max(_DC_BIAS_FLOOR, min(1.0, 1.0 / (1.0 + alpha * ((abs_v / max(v50, 0.15)) ** _DC_BIAS_BETA)))), 4)
    return {
        "c_nom_f": c_nom, "c_eff_f": c_nom * ret, "retention_ratio": ret,
        "loss_pct": round((1.0 - ret) * 100.0, 2), "v_dc": float(v_dc), "package": pkg_norm,
        "dielectric": diel, "cap_technology": "CLASS2_MLCC", "is_class2_mlcc": True, "v50_knee_v": round(v50, 3),
    }


# ===========================================================================
# 2. Board-Level MLCC DC-Bias & Regulator / VCAP Stability Auditor
# ===========================================================================
_NON_RAIL_SIGNAL_RE = re.compile(
    r"(?:^|_)(?:EN|ENABLE|SHDN|RST|NRST|RESET|RESETN|RSTN|CHIP_PU|PWRGD|PGOOD|PG|POK|"
    r"FLT|FAULT|INT|DET|SENSE|ADC|PWM|SDA|SCL|TX|RX|CLK|SWD|BOOT|BST|CBST|FB|VFB|COMP|SS)(?:_|\d|#|$)",
    re.IGNORECASE,
)
_LOW_VOLT_CORE_RAIL_RE = re.compile(
    r"(?:VCCCORE|VCORE|VCCGT|VCCSA|VCCGFX|VDD_CORE|VDD_CPU|VDD_ARM|VDD_GPU|VDD_LOGIC|"
    r"VDD_NPU|VDD_SOC|VDD_LIT|VDD_BIG|VDD_VDENC|VCC_DDR|VDD_DDR|VDDQ_DDR|VDD2_DDR|VTT_DDR)",
    re.IGNORECASE,
)
_VCAP_PIN_OR_NET_RE = re.compile(r"^(?:MCU_)?VCAP(?:_?[12])?$", re.IGNORECASE)
_BIPOLAR_1117_RE = re.compile(r"(?:AMS1117|LM1117|LD1117|TLV1117|CJT1117|NCP1117|AZ1117|SPX1117)", re.IGNORECASE)
_MULTI_RAIL_PMIC_RE = re.compile(r"(?:RK809|RK808|RK817|RK806|AXP\d|TPS65|MP547|BD718|PCA945)", re.IGNORECASE)


def _infer_signed_dc_rail_voltage(net_name: str) -> float | None:
    u = (net_name or "").strip().upper()
    if not u or _is_gnd_net(u) or u.startswith("$") or _NON_RAIL_SIGNAL_RE.search(u):
        return None
    if re.search(r"(?:^|_)(?:LX|PH|PHASE)\d*$", u) or re.fullmatch(r"(?:BUCK_|DCDC_)?SW\d*", u):
        return None
    sign = -1.0 if (u.startswith("-") or re.search(r"(?:^|_)-(?:\d|V)", u) or u.startswith(("VEE", "NEG_", "N5V", "N12V", "N15V", "N3V3"))) else 1.0

    if m_v := re.search(r"(?<![0-9])(\d{1,2})V(\d{1,2})(?![0-9])", u):
        if 0.4 <= (val := float(f"{m_v.group(1)}.{m_v.group(2)}")) <= 60.0:
            return sign * val
    if m_pre := re.search(r"[+_-]?V(\d{1,2}\.\d+)(?:[A-Z_]|$)", u):
        if 0.4 <= (val := float(m_pre.group(1))) <= 60.0:
            return sign * val
    if m_dec := re.search(r"(?<![0-9])(\d{1,2}(?:\.\d+)?)\s*V(?:OLT|CC|DD|EE|OUT|BUS|IN|DC|PWR|SYS|A|D|_|\+|-|$)", u):
        if 0.4 <= (val := float(m_dec.group(1))) <= 60.0:
            return sign * val
    if m_cmp := re.search(r"(?:VDD|VCC|VEE)[_-]?(09|10|11|12|15|18|25|28|30|33|50)(?![0-9])", u):
        c = m_cmp.group(1)
        return sign * float(f"{c[0]}.{c[1]}")
    if _LOW_VOLT_CORE_RAIL_RE.search(u):
        return 1.1 if "DDR" in u else 0.9
    if "VBUS" in u:
        return 5.0
    if "VBAT" in u or "VSYS" in u:
        return 3.7
    return None


def _build_complete_pin_nets(doc: PcbDocument, pad_to_comp: dict[str, str] | None = None) -> dict[str, dict[str, str]]:
    comp_pins, _ = _build_comp_net_maps(doc)
    merged = {cid: dict(pmap) for cid, pmap in comp_pins.items()}
    if doc.pads and doc.components:
        if pad_to_comp is None:
            from .preflight import _match_pad_to_comp

            pad_to_comp = _match_pad_to_comp(doc)
        for pid, pad in doc.pads.items():
            if (cid := pad_to_comp.get(pid)) and pad.net_name:
                merged.setdefault(cid, {}).setdefault(str(pad.num or pid), pad.net_name)
    return merged


def _infer_ldo_fixed_vout(comp: ComponentPrimitive, dev_name: str) -> float | None:
    out_attr = _clean_attr_text(comp.attrs.get("Output Voltage"))
    if out_attr and (m := re.search(r"(\d+(?:\.\d+)?)\s*V", out_attr, re.IGNORECASE)) and 0.6 <= float(m.group(1)) <= 36.0:
        return float(m.group(1))
    u = dev_name.upper()
    if m_dash := re.search(r"[-_](1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|5\.0|5)(?:V|[^0-9.]|$)", u):
        return float(m_dash.group(1))
    if re.search(r"(?:7333|6211C33|6206P33|9013-?33|75533|2112.*3\.3|1117.*33|5907.*3\.3)", u):
        return 3.3
    return 5.0 if re.search(r"(?:7805|78M05|78L05|1117.*50|7350|6211C50)", u) else None


_DC_BIAS_SAFE_MLCC_POOL: tuple[tuple[str, str, str, str, float, float, str], ...] = (
    ("C28323", "CL21B105KBFNNNE", "Samsung Electro-Mechanics", "0805", 1.0, 50.0, "X7R"),
    ("C1779", "CL21A475KAQNNNE", "Samsung Electro-Mechanics", "0805", 4.7, 25.0, "X5R"),
    ("C15850", "CL21A106KAYNNNE", "Samsung Electro-Mechanics", "0805", 10.0, 25.0, "X5R"),
    ("C440198", "GRM21BR61H106KE43L", "Murata Electronics", "0805", 10.0, 50.0, "X5R"),
    ("C45783", "CL21A226MAQNNNE", "Samsung Electro-Mechanics", "0805", 22.0, 25.0, "X5R"),
    ("C12891", "CL31A226KAHNNNE", "Samsung Electro-Mechanics", "1206", 22.0, 25.0, "X5R"),
)


def _recommend_dc_bias_safe_mlccs(c_nom_f: float, abs_v_rail: float, min_eff_target_uf: float = 0.0) -> list[dict[str, Any]]:
    c_uf = c_nom_f * 1e6
    min_safe_vr = max(16.0, round(abs_v_rail * 1.5, 1))
    target_uf = max(c_uf, min_eff_target_uf)
    recs: list[dict[str, Any]] = []
    for lcsc, mpn, mfr, pkg, nom_uf, vr, diel in _DC_BIAS_SAFE_MLCC_POOL:
        if vr + 1e-6 < min_safe_vr or (nom_uf + 1e-6 < min(c_uf, 22.0) and nom_uf < target_uf):
            continue
        est = estimate_mlcc_dc_bias_retention(nom_uf * 1e-6, abs_v_rail, pkg, dielectric=diel, v_rated=vr)
        recs.append({
            "lcsc_id": lcsc, "mpn": mpn, "manufacturer": mfr, "package": pkg,
            "value": f"{nom_uf:g}uF", "nominal_uf": nom_uf, "voltage_rating": f"{vr:g}V",
            "dielectric": diel, "part_class": "Basic Part", "c_eff_at_rail_uf": round(est["c_eff_f"] * 1e6, 2),
            "retention_pct": round(est["retention_ratio"] * 100.0, 1),
        })
    recs.sort(key=lambda r: (0 if r["c_eff_at_rail_uf"] >= max(min_eff_target_uf, 0.5 * c_uf) else 1, r["nominal_uf"]))
    return recs[:3]


def _discover_regulator_and_vcap_requirements(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    roles: dict[str, str],
) -> tuple[dict[str, dict[str, Any]], dict[str, float]]:
    from .power_topology import classify_regulator_pin_role

    rail_reqs: dict[str, dict[str, Any]] = {}
    inferred_rail_v: dict[str, float] = {}
    inductors_by_unet: dict[str, list[tuple[str, str]]] = defaultdict(list)
    resistors_by_unet: dict[str, list[tuple[str, float, str]]] = defaultdict(list)

    for cid, comp in doc.components.items():
        if _is_effective_dnp(comp):
            continue
        role, nets = roles.get(cid, "other"), [n for n in comp_pins.get(cid, {}).values() if n]
        if len(nets) != 2:
            continue
        n0, n1 = nets[0], nets[1]
        if role == "inductor" and not _is_gnd_net(n0) and not _is_gnd_net(n1):
            if (lv := parse_inductance_henry(comp)) is None or lv >= 0.22e-6:
                inductors_by_unet[n0.upper()].append((cid, n1))
                inductors_by_unet[n1.upper()].append((cid, n0))
        elif role == "resistor" and (rv := parse_resistance_ohm(comp)) is not None and rv > 0:
            resistors_by_unet[n0.upper()].append((cid, rv, n1))
            resistors_by_unet[n1.upper()].append((cid, rv, n0))

    for cid, comp in doc.components.items():
        if _is_effective_dnp(comp):
            continue
        role, des = roles.get(cid, "other"), (comp.designator or cid).strip()
        dev_name = _effective_device_label(comp)
        u_dev, pmap, pmeta = dev_name.upper(), comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})

        if role == "ic":
            vcap_nets = [
                nv.strip() for pnum, nv in pmap.items()
                if nv and not _is_gnd_net(nv) and (_VCAP_PIN_OR_NET_RE.match((pmeta.get(pnum, {}).get("name") or "").strip()) or _VCAP_PIN_OR_NET_RE.match(nv.strip()))
            ]
            for vnet in sorted(set(vcap_nets)):
                uv = vnet.upper()
                inferred_rail_v.setdefault(uv, 1.25)
                min_eff = 3.0 if sum(1 for n in vcap_nets if n.upper() == uv) >= 2 else 1.3
                rail_reqs[uv] = {
                    "kind": "MCU_VCAP", "regulator_des": des, "device_name": dev_name or des, "rail_name": vnet,
                    "min_eff_uf": min_eff, "min_paper_nom_uf": 2.0 if min_eff < 2.0 else 4.0,
                    "label": f"主控 {des} 核心稳压引脚 VCAP",
                }
            continue

        if role == "ldo":
            is_1117 = bool(_BIPOLAR_1117_RE.search(u_dev))
            min_eff, fixed_vout = (4.7 if is_1117 else 0.65), _infer_ldo_fixed_vout(comp, dev_name)
            out_nets = [
                nv for pnum, nv in pmap.items()
                if nv and not _is_gnd_net(nv) and classify_regulator_pin_role((pmeta.get(pnum, {}).get("name") or "").strip(), pnum) == "VOUT"
            ]
            if not out_nets and is_1117:
                out_nets = [pmap[p] for p in ("2", "4") if pmap.get(p) and not _is_gnd_net(pmap[p])]
            if not out_nets:
                cand_rails = sorted([(n, abs(v)) for n in set(pmap.values()) if n and not _is_gnd_net(n) and (v := _infer_signed_dc_rail_voltage(n)) is not None], key=lambda t: t[1])
                if len(cand_rails) >= 2:
                    out_nets.append(cand_rails[0][0])
            for onet in sorted(set(out_nets)):
                uo = onet.upper()
                if fixed_vout is not None and _infer_signed_dc_rail_voltage(onet) is None:
                    inferred_rail_v.setdefault(uo, fixed_vout)
                if uo not in rail_reqs or min_eff > rail_reqs[uo]["min_eff_uf"]:
                    rail_reqs[uo] = {
                        "kind": "LDO_1117" if is_1117 else "LDO_CMOS", "regulator_des": des, "device_name": dev_name or des,
                        "rail_name": onet, "min_eff_uf": min_eff, "min_paper_nom_uf": min_eff,
                        "label": f"LDO 稳压器 {des} ({dev_name or 'LDO'}) 输出轨",
                    }

        elif role == "dcdc" and not _MULTI_RAIL_PMIC_RE.search(u_dev) and len(pmap) <= 24:
            is_boost = any(k in u_dev for k in ("MT3608", "SX1308", "SY720", "ISL9113", "TPS61", "XL60", "BOOST"))
            out_nets, sw_nets = [], []
            for pnum, nv in pmap.items():
                if not nv or _is_gnd_net(nv):
                    continue
                prole = classify_regulator_pin_role((pmeta.get(pnum, {}).get("name") or "").strip(), pnum)
                if prole == "VOUT":
                    out_nets.append(nv)
                elif prole == "SW" or nv.upper() in inductors_by_unet:
                    sw_nets.append(nv)
            if not is_boost:
                for swn in sw_nets:
                    out_nets.extend(on for _, on in inductors_by_unet.get(swn.upper(), ()) if not _is_gnd_net(on))
            elif not out_nets:
                cand_rails = sorted([(n, abs(v)) for n in set(pmap.values()) if n and not _is_gnd_net(n) and (v := _infer_signed_dc_rail_voltage(n)) is not None], key=lambda t: t[1], reverse=True)
                if len(cand_rails) >= 2:
                    out_nets.append(cand_rails[0][0])

            fb_vout: float | None = None
            vref_known = (
                1.221 if ("TPS5430" in u_dev and "54302" not in u_dev) else 0.596 if "TPS54302" in u_dev else
                0.800 if any(k in u_dev for k in ("MP1584", "TPS54331", "SCT2432")) else 1.230 if "LM2596" in u_dev else
                0.600 if any(k in u_dev for k in ("SY808", "SY811", "MT2492", "MT3608", "SX1308", "JW5068", "TLV62569", "ETA1471")) else None
            )
            if vref_known is not None:
                for nv in set(pmap.values()):
                    if not nv or _is_gnd_net(nv):
                        continue
                    r_conn = resistors_by_unet.get(nv.upper(), [])
                    r_bots, r_tops = [rv for _, rv, on in r_conn if _is_gnd_net(on)], [(rv, on) for _, rv, on in r_conn if not _is_gnd_net(on)]
                    if len(r_bots) == 1 and len(r_tops) == 1 and 0.8 <= (v_est := round(vref_known * (1.0 + r_tops[0][0] / r_bots[0]), 2)) <= 36.0:
                        fb_vout = v_est
                        if not out_nets:
                            out_nets.append(r_tops[0][1])

            for onet in sorted(set(out_nets)):
                uo = onet.upper()
                if fb_vout is not None and _infer_signed_dc_rail_voltage(onet) is None:
                    inferred_rail_v.setdefault(uo, fb_vout)
                if uo not in rail_reqs or 6.5 > rail_reqs[uo]["min_eff_uf"]:
                    rail_reqs[uo] = {
                        "kind": "DCDC_BOOST" if is_boost else "DCDC_BUCK", "regulator_des": des, "device_name": dev_name or des,
                        "rail_name": onet, "min_eff_uf": 6.5, "min_paper_nom_uf": 6.5,
                        "label": f"{'Boost' if is_boost else 'Buck'} 开关稳压器 {des} ({dev_name or 'DCDC'}) 输出轨",
                    }
    return rail_reqs, inferred_rail_v


def audit_mlcc_dc_bias(doc: PcbDocument, pad_to_comp: dict[str, str] | None = None) -> dict[str, Any]:
    """Audit all populated shunt capacitors across DC power rails (`|V_rail| >= 1.8V`) and MCU `VCAP` pins."""
    if not doc.components:
        return {"total_shunt_caps_evaluated": 0, "rails_evaluated": 0, "critical_count": 0, "warning_count": 0, "capacitor_entries": [], "rail_summaries": [], "findings": []}

    comp_pins = _build_complete_pin_nets(doc, pad_to_comp)
    roles = {cid: _effective_component_role(doc, cid, comp_pins) for cid in doc.components}
    rail_reqs, reg_rail_volts = _discover_regulator_and_vcap_requirements(doc, comp_pins, roles)

    shunt_caps_by_unet: dict[str, list[ComponentPrimitive]] = defaultdict(list)
    rail_display_name: dict[str, str] = {}
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if _is_effective_dnp(comp) or roles.get(cid) != "capacitor":
            continue
        nets = [n.strip() for n in comp_pins.get(cid, {}).values() if n and n.strip()]
        if len(nets) == 2 and (_is_gnd_net(nets[0]) != _is_gnd_net(nets[1])):
            rail_net = nets[1] if _is_gnd_net(nets[0]) else nets[0]
            rail_display_name.setdefault(rail_net.upper(), rail_net)
            shunt_caps_by_unet[rail_net.upper()].append(comp)

    cap_entries, rail_summaries, findings = [], [], []
    for u_rail, caps in sorted(shunt_caps_by_unet.items()):
        rname, req_info = rail_display_name[u_rail], rail_reqs.get(u_rail)
        is_vcap = bool(req_info and req_info["kind"] == "MCU_VCAP")
        v_rail = _infer_signed_dc_rail_voltage(rname)
        if v_rail is None:
            v_rail = reg_rail_volts.get(u_rail)
        if v_rail is None or (abs(v_rail) < 1.8 and not is_vcap):
            continue
        abs_v = abs(v_rail)

        sum_nom_f, sum_eff_f, has_unparsed_or_unknown_bulk = 0.0, 0.0, False
        rail_cap_records: list[dict[str, Any]] = []
        for comp in caps:
            des = (comp.designator or comp.id).strip()
            tinfo = classify_capacitor_technology(comp)
            c_nom_f, pkg, diel, v_rated, cap_tech = tinfo["c_nom_f"], tinfo["package"], tinfo["dielectric"], tinfo["v_rated_v"], tinfo["cap_technology"]
            if c_nom_f is None or c_nom_f <= 0:
                has_unparsed_or_unknown_bulk = True
                continue
            if cap_tech == "CLASS2_MLCC" and not pkg and c_nom_f >= 1.0e-6:
                has_unparsed_or_unknown_bulk = True
            est = estimate_mlcc_dc_bias_retention(c_nom_f, v_rail, pkg, dielectric=diel, v_rated=v_rated, cap_technology=cap_tech)
            sum_nom_f += est["c_nom_f"]
            sum_eff_f += est["c_eff_f"]
            rec = {
                "designator": des, "comp_id": comp.id, "net_name": rname, "rail_voltage_v": round(v_rail, 3),
                "c_nom_uf": round(est["c_nom_f"] * 1e6, 4), "c_eff_uf": round(est["c_eff_f"] * 1e6, 4),
                "retention_ratio": est["retention_ratio"], "loss_pct": est["loss_pct"], "package": pkg,
                "dielectric": est["dielectric"], "v_rated_v": v_rated, "cap_technology": cap_tech,
                "is_class2_mlcc": est["is_class2_mlcc"], "v50_knee_v": est["v50_knee_v"], "location_mil": (round(comp.x, 1), round(comp.y, 1)),
            }
            rail_cap_records.append(rec)
            cap_entries.append(rec)
        if not rail_cap_records:
            continue

        sum_nom_uf, sum_eff_uf = round(sum_nom_f * 1e6, 3), round(sum_eff_f * 1e6, 3)
        severe_mlccs = [
            r for r in rail_cap_records
            if r["is_class2_mlcc"] and r["c_nom_uf"] >= 1.0
            and (r["retention_ratio"] < 0.30 or (req_info is not None and r["package"] in _SMALL_MLCC_PACKAGES and r["retention_ratio"] < 0.62))
        ]

        rail_crit_emitted = False
        if (
            req_info is not None and not has_unparsed_or_unknown_bulk
            and sum_nom_uf + 1e-6 >= req_info["min_paper_nom_uf"] and sum_eff_uf < req_info["min_eff_uf"]
            and any(r["is_class2_mlcc"] and r["c_nom_uf"] >= 1.0 and (r["package"] in _SMALL_MLCC_PACKAGES or r["retention_ratio"] < 0.45) for r in rail_cap_records)
        ):
            rail_crit_emitted = True
            worst = min((r for r in rail_cap_records if r["is_class2_mlcc"] and r["c_nom_uf"] >= 1.0), key=lambda r: r["retention_ratio"])
            recs = _recommend_dc_bias_safe_mlccs(worst["c_nom_uf"] * 1e-6, abs_v, min_eff_target_uf=req_info["min_eff_uf"])
            rec_txt = " / ".join(f"{rc['lcsc_id']} ({rc['mpn']}, {rc['package']} {rc['nominal_uf']:g}μF {rc['voltage_rating']} {rc['dielectric']}, 偏压实效≈{rc['c_eff_at_rail_uf']:g}μF)" for rc in recs[:2])
            des_list = [req_info["regulator_des"]] + [r["designator"] for r in rail_cap_records if r["c_nom_uf"] >= 1.0]
            msg = (
                f"{req_info['label']} '{rname}' ({v_rail:g}V)：标称 {worst['c_nom_uf']:g}μF {worst['package']} {worst['dielectric']} 电容 ({worst['designator']}) "
                f"在 {abs_v:g}V 直流偏压下真实有效容值仅剩 {worst['c_eff_uf']:.2f}μF (-{worst['loss_pct']:.0f}%)，整轨有效总容值 ∑C_eff={sum_eff_uf:.2f}μF "
                f"（纸面标称 ∑C_nom={sum_nom_uf:.2f}μF）低于稳压器/手册稳定下限 {req_info['min_eff_uf']:g}μF！"
                + (f" 建议更换为嘉立创 SMT 基础库大封装高耐压料号：{rec_txt}。" if rec_txt else "")
            )
            findings.append(SupplyChainFinding(
                code=RULE_MLCC_DC_BIAS, severity="CRITICAL", confidence="CONFIRMED", category="rlc_power",
                message=msg, designators=des_list[:6], net_name=rname, location_mil=worst["location_mil"],
                metrics={
                    "rail_voltage_v": round(v_rail, 3), "regulator_designator": req_info["regulator_des"], "regulator_kind": req_info["kind"],
                    "sum_c_nom_uf": sum_nom_uf, "sum_c_eff_uf": sum_eff_uf, "min_required_c_eff_uf": req_info["min_eff_uf"],
                    "worst_cap_designator": worst["designator"], "worst_cap_package": worst["package"], "worst_cap_c_nom_uf": worst["c_nom_uf"],
                    "worst_cap_c_eff_uf": worst["c_eff_uf"], "worst_cap_retention_ratio": worst["retention_ratio"], "worst_cap_loss_pct": worst["loss_pct"],
                    "recommended_replacements": recs,
                },
            ))

        if not rail_crit_emitted:
            warn_caps = [
                r for r in rail_cap_records
                if r["is_class2_mlcc"] and r["c_nom_uf"] >= 1.0 and r["retention_ratio"] < 0.30
            ]
            if warn_caps:
                worst_w = min(warn_caps, key=lambda r: r["retention_ratio"])
                recs = _recommend_dc_bias_safe_mlccs(worst_w["c_nom_uf"] * 1e-6, abs_v)
                rec_txt = " / ".join(f"{rc['lcsc_id']} ({rc['package']} {rc['nominal_uf']:g}μF {rc['voltage_rating']}, 实效≈{rc['c_eff_at_rail_uf']:g}μF)" for rc in recs[:2])
                w_des, vr_lbl = [r["designator"] for r in warn_caps], (f" {worst_w['v_rated_v']:g}V" if worst_w["v_rated_v"] else "")
                msg = (
                    f"电源轨 '{rname}' ({v_rail:g}V) 储能 MLCC {', '.join(w_des[:4])} 直流偏压严重缩水：{worst_w['designator']} 标称 {worst_w['c_nom_uf']:g}μF "
                    f"({worst_w['package']} {worst_w['dielectric']}{vr_lbl}) 在 {abs_v:g}V 偏压下有效容值仅剩 {worst_w['c_eff_uf']:.2f}μF (-{worst_w['loss_pct']:.0f}%)；"
                    f"整轨并联实效 ∑C_eff={sum_eff_uf:.2f}μF。" + (f" 建议升级封装至基础库：{rec_txt}。" if rec_txt else "")
                )
                findings.append(SupplyChainFinding(
                    code=RULE_MLCC_DC_BIAS, severity="WARNING", confidence="CONFIRMED", category="rlc_power",
                    message=msg, designators=w_des[:6], net_name=rname, location_mil=worst_w["location_mil"],
                    metrics={
                        "rail_voltage_v": round(v_rail, 3), "sum_c_nom_uf": sum_nom_uf, "sum_c_eff_uf": sum_eff_uf, "affected_cap_count": len(warn_caps),
                        "worst_cap_designator": worst_w["designator"], "worst_cap_package": worst_w["package"], "worst_cap_c_nom_uf": worst_w["c_nom_uf"],
                        "worst_cap_c_eff_uf": worst_w["c_eff_uf"], "worst_cap_retention_ratio": worst_w["retention_ratio"], "worst_cap_loss_pct": worst_w["loss_pct"],
                        "recommended_replacements": recs,
                    },
                ))

        rail_summaries.append({
            "net_name": rname, "rail_voltage_v": round(v_rail, 3), "capacitor_count": len(rail_cap_records),
            "sum_c_nom_uf": sum_nom_uf, "sum_c_eff_uf": sum_eff_uf, "effective_retention_pct": round(100.0 * sum_eff_f / max(sum_nom_f, 1e-18), 1),
            "min_required_c_eff_uf": req_info["min_eff_uf"] if req_info else None, "regulator_designator": req_info["regulator_des"] if req_info else "",
            "severe_derating_caps": [r["designator"] for r in severe_mlccs],
        })

    return {
        "total_shunt_caps_evaluated": len(cap_entries), "rails_evaluated": len(rail_summaries),
        "critical_count": sum(1 for f in findings if f.severity == "CRITICAL"),
        "warning_count": sum(1 for f in findings if f.severity == "WARNING"),
        "capacitor_entries": cap_entries, "rail_summaries": rail_summaries, "findings": [f.to_dict() for f in findings],
    }


def check_mlcc_dc_bias_for_preflight(doc: PcbDocument, pad_to_comp: dict[str, str] | None = None) -> list[SupplyChainFinding]:
    """Return `SupplyChainFinding` list for direct wiring into `run_preflight_audit`."""
    return [
        SupplyChainFinding(
            code=d["code"], severity=d["severity"], confidence=d["confidence"], category=d["category"],
            message=d["message"], designators=list(d["designators"]), net_name=d["net_name"],
            location_mil=tuple(d["location_mil"]) if d.get("location_mil") else None, metrics=dict(d["metrics"]),
        )
        for d in audit_mlcc_dc_bias(doc, pad_to_comp=pad_to_comp)["findings"]
    ]


# ===========================================================================
# 3. Verified Cross-Reference Hardware Engineering Database (45+ Active Parts)
# ===========================================================================
@dataclass(frozen=True)
class CrossRefPartSpec:
    mpn: str
    lcsc_id: str
    manufacturer: str
    is_domestic: bool
    part_class: str
    family: str
    sub_role: str
    package: str
    stock: int
    unit_price_cny: float
    vin_min_v: float
    vin_max_v: float
    iout_or_id_max_a: float | None = None
    vout_fixed_v: float | None = None
    vref_v: float | None = None
    fsw_khz: float | None = None
    is_synchronous: bool | None = None
    rds_on_mohm: float | None = None
    theta_ja_c_per_w: float | None = None
    needs_external_crystal: bool = False
    vcap_pins_count: int = 0
    pins: tuple[tuple[str, str], ...] = ()
    aliases: tuple[str, ...] = ()
    engineering_note: str = ""

    def pin_map(self) -> dict[str, str]:
        return dict(self.pins)


_P_SOT223_1117 = (("1", "GND"), ("2", "VOUT"), ("3", "VIN"), ("4", "VOUT"))
_P_SOT23_3_LDO = (("1", "GND"), ("2", "VOUT"), ("3", "VIN"))
_P_SOT89_HT73 = (("1", "GND"), ("2", "VIN"), ("3", "VOUT"))
_P_SOT23_5_LDO = (("1", "VIN"), ("2", "GND"), ("3", "EN"), ("4", "NC"), ("5", "VOUT"))
_P_SOIC8_5430 = (("1", "BOOT"), ("2", "NC"), ("3", "NC"), ("4", "FB"), ("5", "EN"), ("6", "GND"), ("7", "VIN"), ("8", "SW"), ("9", "EP_GND"))
_P_SOIC8_SCT2432 = (("1", "BOOT"), ("2", "VIN"), ("3", "EN"), ("4", "RT_CLK"), ("5", "FB"), ("6", "SS"), ("7", "GND"), ("8", "SW"), ("9", "EP_GND"))
_P_SOIC8_54331 = (("1", "BOOT"), ("2", "VIN"), ("3", "EN"), ("4", "SS"), ("5", "FB"), ("6", "COMP"), ("7", "GND"), ("8", "SW"), ("9", "EP_GND"))
_P_SOIC8_1584 = (("1", "SW"), ("2", "EN"), ("3", "COMP"), ("4", "FB"), ("5", "GND"), ("6", "FREQ"), ("7", "VIN"), ("8", "BOOT"), ("9", "EP_GND"))
_P_SOT23_6_2492 = (("1", "BOOT"), ("2", "GND"), ("3", "FB"), ("4", "EN"), ("5", "VIN"), ("6", "SW"))
_P_SOT23_6_54302 = (("1", "GND"), ("2", "SW"), ("3", "VIN"), ("4", "FB"), ("5", "EN"), ("6", "BOOT"))
_P_SOT23_5_8089 = (("1", "EN"), ("2", "GND"), ("3", "SW"), ("4", "VIN"), ("5", "FB"))
_P_SOT23_6_3608 = (("1", "SW"), ("2", "GND"), ("3", "FB"), ("4", "EN"), ("5", "VIN"), ("6", "NC"))
_P_LQFP48_F103 = (("1", "VBAT"), ("7", "NRST"), ("8", "VSSA"), ("9", "VDDA"), ("13", "PA3"), ("23", "VSS_1"), ("24", "VDD_1"), ("32", "PA11_USBDM"), ("33", "PA12_USBDP"), ("34", "PA13_SWDIO"), ("35", "VSS_2"), ("36", "VDD_2"), ("37", "PA14_SWCLK"), ("44", "BOOT0"), ("47", "VSS_3"), ("48", "VDD_3"))
_P_LQFP48_G431 = (("1", "VBAT"), ("7", "PG10_NRST"), ("8", "VSSA"), ("9", "VDDA"), ("13", "PA3"), ("23", "VSS_1"), ("24", "VDD_1"), ("32", "PA11_USBDM"), ("33", "PA12_USBDP"), ("34", "PA13_SWDIO"), ("35", "VSS_2"), ("36", "VDD_2"), ("37", "PA14_SWCLK"), ("44", "PB8_BOOT0"), ("47", "VSS_3"), ("48", "VDD_3"))
_P_LQFP64_F405 = (("1", "VBAT"), ("7", "NRST"), ("12", "VSSA"), ("13", "VDDA"), ("18", "VSS"), ("19", "VDD"), ("31", "VCAP_1"), ("32", "VDD"), ("44", "PA11_USBDM"), ("45", "PA12_USBDP"), ("46", "PA13_SWDIO"), ("47", "VCAP_2"), ("48", "VDD"), ("49", "PA14_SWCLK"), ("60", "BOOT0"), ("63", "VSS"), ("64", "VDD"))
_P_LQFP64_AT32 = (("1", "VBAT"), ("7", "NRST"), ("12", "VSSA"), ("13", "VDDA"), ("18", "VSS"), ("19", "VDD"), ("31", "VSS_INTERNAL"), ("32", "VDD"), ("44", "PA11_USBDM"), ("45", "PA12_USBDP"), ("46", "PA13_SWDIO"), ("47", "VSS_INTERNAL"), ("48", "VDD"), ("49", "PA14_SWCLK"), ("60", "BOOT0"), ("63", "VSS"), ("64", "VDD"))
_P_SOP16_CH340G = (("1", "GND"), ("2", "TXD"), ("3", "RXD"), ("4", "V3"), ("5", "UD+"), ("6", "UD-"), ("7", "XI"), ("8", "XO"), ("13", "DTR#"), ("14", "RTS#"), ("16", "VCC"))
_P_SOP16_CH340C = (("1", "GND"), ("2", "TXD"), ("3", "RXD"), ("4", "V3"), ("5", "UD+"), ("6", "UD-"), ("7", "NC"), ("8", "NC"), ("13", "DTR#"), ("14", "RTS#"), ("16", "VCC"))
_P_SOIC8_CAN230 = (("1", "TXD"), ("2", "GND"), ("3", "VCC"), ("4", "RXD"), ("5", "VREF"), ("6", "CANL"), ("7", "CANH"), ("8", "RS"))
_P_SOIC8_CAN1050 = (("1", "TXD"), ("2", "GND"), ("3", "VCC"), ("4", "RXD"), ("5", "VREF"), ("6", "CANL"), ("7", "CANH"), ("8", "S"))
_P_SOIC8_CAN1051 = (("1", "TXD"), ("2", "GND"), ("3", "VCC"), ("4", "RXD"), ("5", "VIO"), ("6", "CANL"), ("7", "CANH"), ("8", "S"))
_P_SOIC8_RS485 = (("1", "RO"), ("2", "RE_N"), ("3", "DE"), ("4", "DI"), ("5", "GND"), ("6", "A"), ("7", "B"), ("8", "VCC"))
_P_SOT23_MOS = (("1", "G"), ("2", "S"), ("3", "D"))
_P_SOIC8_OPAMP = (("1", "1OUT"), ("2", "1IN-"), ("3", "1IN+"), ("4", "GND"), ("5", "2IN+"), ("6", "2IN-"), ("7", "2OUT"), ("8", "VCC"))
_P_SOT23_6_USBLC6 = (("1", "IO1"), ("2", "GND"), ("3", "IO2"), ("4", "IO2"), ("5", "VBUS"), ("6", "IO1"))

_VERIFIED_XREF_DB: tuple[CrossRefPartSpec, ...] = (
    # --- 3.3V Linear LDOs ---
    CrossRefPartSpec("AMS1117-3.3", "C6186", "AMS", False, "Basic Part", "LDO_3V3", "ldo", "SOT-223", 480000, 0.32, 4.5, 15.0, 1.0, 3.3, None, None, True, None, 65.0, False, 0, _P_SOT223_1117, ("LM1117-3.3", "AMS1117-3.3V"), "经典 1A SOT-223 线性稳压器，静态电流 ~5mA，输出需 C_eff >= 4.7uF"),
    CrossRefPartSpec("UMW AMS1117-3.3", "C347222", "UMW (友台半导体)", True, "Basic Part", "LDO_3V3", "ldo", "SOT-223", 310000, 0.22, 4.5, 15.0, 1.0, 3.3, None, None, True, None, 65.0, False, 0, _P_SOT223_1117, ("AMS1117-3.3-UMW",), "国产友台 100% Pin-to-Pin 嘉立创基础库直替"),
    CrossRefPartSpec("ME6211C33M5G-N", "C82942", "MICRONE (南京微盟)", True, "Basic Part", "LDO_3V3", "ldo", "SOT-23-5", 620000, 0.24, 3.6, 6.0, 0.5, 3.3, None, None, True, None, 200.0, False, 0, _P_SOT23_5_LDO, ("ME6211C33M5G", "ME6211C33"), "国产低功耗 CMOS LDO (Iq=40uA)，1uF MLCC 即可稳定"),
    CrossRefPartSpec("RT9013-33GB", "C47773", "Richtek (立锜)", True, "Basic Part", "LDO_3V3", "ldo", "SOT-23-5", 190000, 0.42, 3.6, 5.5, 0.5, 3.3, None, None, True, None, 210.0, False, 0, _P_SOT23_5_LDO, ("RT9013-33",), "低噪高 PSRR CMOS LDO (Iq=25uA)，与 ME6211/AP2112 原位兼容"),
    CrossRefPartSpec("AP2112K-3.3TRG1", "C51118", "Diodes Inc", False, "Extended Part", "LDO_3V3", "ldo", "SOT-23-5", 145000, 0.36, 3.6, 6.0, 0.6, 3.3, None, None, True, None, 190.0, False, 0, _P_SOT23_5_LDO, ("AP2112K-3.3",), "600mA SOT-23-5 CMOS LDO (扩展库)"),
    CrossRefPartSpec("TLV75533PDBVR", "C134077", "Texas Instruments", False, "Extended Part", "LDO_3V3", "ldo", "SOT-23-5", 28000, 1.15, 3.6, 5.5, 0.5, 3.3, None, None, True, None, 200.0, False, 0, _P_SOT23_5_LDO, ("TLV75533P",), "TI 500mA SOT-23-5 LDO (扩展库，可由国产 ME6211 基础库直替)"),
    CrossRefPartSpec("XC6206P332MR", "C5446", "Torex", False, "Basic Part", "LDO_3V3", "ldo", "SOT-23-3", 540000, 0.18, 3.6, 6.0, 0.2, 3.3, None, None, True, None, 250.0, False, 0, _P_SOT23_3_LDO, ("XC6206P332",), "1uA 超低静态电流 200mA SOT-23-3 LDO"),
    CrossRefPartSpec("CJ6206P332MR", "C9900", "CJ (江苏长晶)", True, "Basic Part", "LDO_3V3", "ldo", "SOT-23-3", 410000, 0.11, 3.6, 6.0, 0.25, 3.3, None, None, True, None, 250.0, False, 0, _P_SOT23_3_LDO, ("ME6206A33M3G",), "国产长晶 100% Pin-to-Pin 替代 XC6206P332MR (SMT基础库)"),
    CrossRefPartSpec("HT7333-A", "C21583", "Holtek (合泰)", True, "Basic Part", "LDO_3V3", "ldo", "SOT-89", 230000, 0.38, 3.5, 30.0, 0.25, 3.3, None, None, True, None, 130.0, False, 0, _P_SOT89_HT73, ("HT7333",), "宽输入 30V 耐压 4uA 超低静态电流 SOT-89 LDO"),
    # --- Step-Down Buck & Boost DC-DCs ---
    CrossRefPartSpec("TPS5430DDAR", "C9864", "Texas Instruments", False, "Extended Part", "BUCK_DCDC", "buck", "SOIC-8-EP", 22000, 4.85, 5.5, 36.0, 3.0, None, 1.221, 500.0, False, 110.0, 42.0, False, 0, _P_SOIC8_5430, ("TPS5430DDA",), "TI 36V 3A 非同步降压 Buck (Vref=1.221V, 500kHz, 扩展库)"),
    CrossRefPartSpec("UMW TPS5430DDAR", "", "UMW (友台半导体)", True, "Extended Part", "BUCK_DCDC", "buck", "SOIC-8-EP", 46000, 1.65, 5.5, 36.0, 3.0, None, 1.221, 500.0, False, 110.0, 42.0, False, 0, _P_SOIC8_5430, ("HGSEMI TPS5430DDAR",), "国产 100% Pin-to-Pin 同 Vref(1.221V) 原位直替 TPS5430DDAR（请以立创实时库核对料号）"),
    CrossRefPartSpec("SCT2432STER", "", "SCT (芯洲科技)", True, "Extended Part", "BUCK_DCDC", "buck", "SOIC-8-EP", 35000, 1.75, 4.5, 40.0, 3.5, None, 0.800, 570.0, True, 90.0, 42.0, False, 0, _P_SOIC8_SCT2432, ("SCT2432",), "国产 40V 3.5A 同步降压 SOIC-8-EP（Pin2=VIN/Pin7=GND，与 TPS5430DDAR 非 P2P，需改线并重算 Vref=0.80V 分压）"),
    CrossRefPartSpec("TPS54331DR", "C9865", "Texas Instruments", False, "Basic Part", "BUCK_DCDC", "buck", "SOIC-8", 68000, 2.35, 3.5, 28.0, 3.0, None, 0.800, 570.0, False, 80.0, 75.0, False, 0, _P_SOIC8_54331, ("TPS54331",), "嘉立创 SMT 基础库 28V 3A Buck (Vref=0.80V, 非P2P需改线+重算分压)"),
    CrossRefPartSpec("MP1584EN", "C14259", "MPS", False, "Extended Part", "BUCK_DCDC", "buck", "SOIC-8-EP", 94000, 1.95, 4.5, 28.0, 3.0, None, 0.800, 1000.0, False, 120.0, 50.0, False, 0, _P_SOIC8_1584, ("MP1584EN-LF-Z",), "MPS 28V 3A 1MHz Buck (SOIC-8-EP, Vref=0.80V, 非P2P)"),
    CrossRefPartSpec("SY8113BADC", "", "Silergy (矽力杰)", True, "Extended Part", "BUCK_DCDC", "buck", "SOT-23-6", 95000, 0.58, 4.5, 18.0, 3.0, None, 0.600, 500.0, True, 80.0, 120.0, False, 0, _P_SOT23_6_2492, ("SY8113B",), "国产矽力杰 18V 3A 同步降压 SOT-23-6 (与 MT2492 100% P2P, Vref=0.60V)"),
    CrossRefPartSpec("MT2492", "C89358", "Aerosemi (西安航天民芯)", True, "Basic Part", "BUCK_DCDC", "buck", "SOT-23-6", 320000, 0.48, 4.5, 16.0, 2.0, None, 0.600, 600.0, True, 95.0, 130.0, False, 0, _P_SOT23_6_2492, ("MT2492-SOT23",), "国产 SMT 基础库 16V 2A 同步降压 SOT-23-6 (与 SY8113BADC P2P, Vref=0.60V)"),
    CrossRefPartSpec("TPS54302DDCR", "C8598", "Texas Instruments", False, "Extended Part", "BUCK_DCDC", "buck", "SOT-23-6", 18000, 2.95, 4.5, 28.0, 3.0, None, 0.596, 400.0, True, 85.0, 115.0, False, 0, _P_SOT23_6_54302, ("TPS54302DDC", "TPS54302"), "TI 28V 3A 同步降压 SOT-23-6 (Vref=0.596V)"),
    CrossRefPartSpec("SY8089AAAC", "C78989", "Silergy (矽力杰)", True, "Basic Part", "BUCK_DCDC", "buck", "SOT-23-5", 450000, 0.35, 2.7, 5.5, 2.0, None, 0.600, 1500.0, True, 80.0, 140.0, False, 0, _P_SOT23_5_8089, ("SY8089A", "SY8089"), "国产 SMT 基础库 5.5V 2A 1.5MHz 同步降压 (严禁用于 >5.5V 输入轨!)"),
    CrossRefPartSpec("SY8088AAC", "", "Silergy (矽力杰)", True, "Extended Part", "BUCK_DCDC", "buck", "SOT-23-5", 180000, 0.28, 2.5, 5.5, 1.0, None, 0.600, 1500.0, True, 110.0, 140.0, False, 0, _P_SOT23_5_8089, ("SY8088A", "SY8088"), "国产矽力杰 5.5V 1A 同步降压 SOT-23-5，与 SY8089AAAC / TLV62569 100% P2P（注意最大输出电流 1A）"),
    CrossRefPartSpec("TLV62569DBVR", "C131026", "Texas Instruments", False, "Extended Part", "BUCK_DCDC", "buck", "SOT-23-5", 31000, 1.65, 2.5, 5.5, 2.0, None, 0.600, 1500.0, True, 75.0, 140.0, False, 0, _P_SOT23_5_8089, ("TLV62569DBV", "TLV62569"), "TI 5.5V 2A 同步降压 SOT-23-5 (可由国产基础库 SY8089AAAC 原位直替)"),
    CrossRefPartSpec("MT3608", "C84817", "Aerosemi (西安航天民芯)", True, "Basic Part", "BOOST_DCDC", "boost", "SOT-23-6", 380000, 0.36, 2.0, 24.0, 2.0, None, 0.600, 1200.0, False, 85.0, 135.0, False, 0, _P_SOT23_6_3608, ("MT3608B",), "国产 SMT 基础库 24V 2A 1.2MHz 升压 Boost (Vref=0.60V)"),
    CrossRefPartSpec("SX1308", "C78162", "Suosemi (硕芯科技)", True, "Basic Part", "BOOST_DCDC", "boost", "SOT-23-6", 260000, 0.33, 2.0, 24.0, 2.0, None, 0.600, 1200.0, False, 85.0, 135.0, False, 0, _P_SOT23_6_3608, ("SDB628",), "国产 SMT 基础库 100% Pin-to-Pin 直替 MT3608"),
    # --- 32-bit MCUs (LQFP-48 & LQFP-64) ---
    CrossRefPartSpec("STM32F103C8T6", "C8734", "STMicroelectronics", False, "Basic Part", "MCU_F103_48", "mcu", "LQFP-48", 160000, 8.50, 2.0, 3.6, 0.15, None, None, 72000.0, None, None, 55.0, True, 0, _P_LQFP48_F103, ("STM32F103C8", "STM32F103CBT6"), "ST 72MHz Cortex-M3 64KB Flash MCU"),
    CrossRefPartSpec("APM32F103C8T6", "C529315", "Geehy (极海半导体)", True, "Basic Part", "MCU_F103_48", "mcu", "LQFP-48", 140000, 3.80, 2.0, 3.6, 0.15, None, None, 96000.0, None, None, 55.0, True, 0, _P_LQFP48_F103, ("APM32F103CBT6",), "国产极海 96MHz Cortex-M3，SMT基础库 100% 软硬件 P2P 直替 STM32F103C8T6"),
    CrossRefPartSpec("GD32F103C8T6", "C24530", "GigaDevice (兆易创新)", True, "Extended Part", "MCU_F103_48", "mcu", "LQFP-48", 110000, 4.60, 2.6, 3.6, 0.15, None, None, 108000.0, None, None, 55.0, True, 0, _P_LQFP48_F103, ("GD32F103CBT6",), "国产兆易 108MHz Cortex-M3 硬件 100% P2P (注意 VDD_min=2.6V 及零等待周期软件延时)"),
    CrossRefPartSpec("CH32V203C8T6", "C3030519", "WCH (南京沁恒)", True, "Extended Part", "MCU_F103_48", "mcu", "LQFP-48", 95000, 2.95, 2.5, 3.6, 0.12, None, None, 144000.0, None, None, 55.0, True, 0, _P_LQFP48_F103, ("CH32V203C8",), "国产沁恒 144MHz RISC-V 硬件引脚 100% P2P 替代 STM32F103C8T6 (指令集不同，需重编译固件)"),
    CrossRefPartSpec("STM32G431CBT6", "C529332", "STMicroelectronics", False, "Extended Part", "MCU_F103_48", "mcu", "LQFP-48", 42000, 9.80, 1.71, 3.6, 0.15, None, None, 170000.0, None, None, 55.0, True, 0, _P_LQFP48_G431, ("STM32G431C8T6",), "170MHz Cortex-M4F+CORDIC 升级款 (Pin44 为 PB8-BOOT0 复用，需核查外围上拉)"),
    CrossRefPartSpec("ESP32-S3-WROOM-1-N16R8", "C2913202", "Espressif (乐鑫科技)", True, "Extended Part", "MCU_F103_48", "mcu", "ESP32-S3-WROOM-1", 125000, 15.50, 3.0, 3.6, 0.50, None, None, 240000.0, None, None, 35.0, False, 0, (("1", "GND"), ("2", "3V3"), ("3", "EN"), ("13", "IO19_USBDM"), ("14", "IO20_USBDP")), ("ESP32-S3-WROOM-1",), "国产乐鑫双核 240MHz Wi-Fi/BLE5 无线模组跨封装升级 (需重绘封装与天线净空)"),
    CrossRefPartSpec("STM32F405RGT6", "C15742", "STMicroelectronics", False, "Extended Part", "MCU_F405_64", "mcu", "LQFP-64", 38000, 18.50, 1.8, 3.6, 0.20, None, None, 168000.0, None, None, 46.0, True, 2, _P_LQFP64_F405, ("STM32F405RG",), "ST 168MHz Cortex-M4F 1MB Flash (Pin31/47 需外接 2x 2.2uF VCAP 电容)"),
    CrossRefPartSpec("GD32F405RGT6", "C108620", "GigaDevice (兆易创新)", True, "Extended Part", "MCU_F405_64", "mcu", "LQFP-64", 44000, 12.80, 2.6, 3.6, 0.20, None, None, 168000.0, None, None, 46.0, True, 2, _P_LQFP64_F405, ("GD32F405RG",), "国产兆易 168MHz Cortex-M4F 100% Pin-to-Pin 含 VCAP 引脚兼容"),
    CrossRefPartSpec("AT32F403ARGT7", "C5122553", "Artery (雅特力)", True, "Extended Part", "MCU_F405_64", "mcu", "LQFP-64", 36000, 9.20, 2.6, 3.6, 0.18, None, None, 240000.0, None, None, 46.0, True, 0, _P_LQFP64_AT32, ("AT32F403ARG",), "国产雅特力 240MHz M4F 高主频替代 (内置 LDO 免外置 VCAP，Pin31/47 改接 VSS/省去 2x2.2uF)"),
    # --- USB-UART, CAN, RS-485, MOSFETs, OpAmps & ESD ---
    CrossRefPartSpec("CP2102N-A02-GQFN28R", "C6568", "Silicon Labs", False, "Extended Part", "USB_UART", "usb_uart", "QFN-28", 34000, 9.50, 3.0, 5.25, 0.10, None, None, None, None, None, 38.0, False, 0, (("3", "GND"), ("4", "D+"), ("5", "D-"), ("6", "VDD"), ("7", "VREGIN"), ("25", "RXD"), ("26", "TXD")), ("CP2102N-A02", "CP2102"), "Silicon Labs QFN-28 免晶振 USB 转串口"),
    CrossRefPartSpec("FT232RL-REEL", "C8690", "FTDI", False, "Basic Part", "USB_UART", "usb_uart", "SSOP-28", 55000, 13.80, 3.3, 5.25, 0.10, None, None, None, None, None, 60.0, False, 0, (("1", "TXD"), ("5", "RXD"), ("7", "GND"), ("15", "USBDP"), ("16", "USBDM"), ("20", "VCC")), ("FT232RL",), "FTDI SSOP-28 工业级 USB 转串口 (单价高)"),
    CrossRefPartSpec("CH340G", "C14267", "WCH (南京沁恒)", True, "Basic Part", "USB_UART", "usb_uart", "SOP-16", 420000, 1.85, 3.3, 5.3, 0.05, None, None, None, None, None, 85.0, True, 0, _P_SOP16_CH340G, (), "国产沁恒 SOP-16 USB 转串口 (Pin7/8 需外置 12MHz 晶振 + 2x22pF 电容)"),
    CrossRefPartSpec("CH340C", "C84681", "WCH (南京沁恒)", True, "Basic Part", "USB_UART", "usb_uart", "SOP-16", 510000, 1.95, 3.3, 5.3, 0.05, None, None, None, None, None, 85.0, False, 0, _P_SOP16_CH340C, (), "国产沁恒内置时钟 SOP-16 (与 CH340G 原位兼容，直接省去 12MHz 晶振 + 2x22pF!)"),
    CrossRefPartSpec("CH340N", "C2977767", "WCH (南京沁恒)", True, "Basic Part", "USB_UART", "usb_uart", "SOP-8", 390000, 1.65, 3.3, 5.3, 0.05, None, None, None, None, None, 110.0, False, 0, (("1", "UD+"), ("2", "UD-"), ("3", "GND"), ("4", "RTS#"), ("5", "VCC"), ("6", "TXD"), ("7", "RXD"), ("8", "V3")), (), "国产沁恒超小 SOP-8 免晶振 USB 转串口 (SMT基础库极简降本)"),
    CrossRefPartSpec("CH343P", "C2847813", "WCH (南京沁恒)", True, "Extended Part", "USB_UART", "usb_uart", "QFN-16", 110000, 2.40, 3.0, 5.5, 0.05, None, None, None, None, None, 55.0, False, 0, (("1", "VIO"), ("4", "GND"), ("5", "UD+"), ("6", "UD-"), ("11", "TXD"), ("12", "RXD"), ("16", "VCC")), ("CH343P-QFN16",), "国产沁恒 6Mbps 高速免晶振 QFN-16 USB-UART (独立 VIO 支持 1.8V/3.3V MCU)"),
    CrossRefPartSpec("SN65HVD230DR", "C12084", "Texas Instruments", False, "Basic Part", "CAN_XCVR_3V3", "can", "SOIC-8", 92000, 3.90, 3.0, 3.6, 0.08, None, None, None, None, None, 110.0, False, 0, _P_SOIC8_CAN230, ("SN65HVD230", "VP230"), "TI 3.3V 1Mbps CAN 收发器 SOIC-8"),
    CrossRefPartSpec("SIT65HVD230DR", "C387373", "SIT (湖南芯力特)", True, "Extended Part", "CAN_XCVR_3V3", "can", "SOIC-8", 130000, 1.45, 3.0, 3.6, 0.08, None, None, None, None, None, 110.0, False, 0, _P_SOIC8_CAN230, ("SIT65HVD230",), "国产芯力特 3.3V CAN 收发器 100% Pin-to-Pin 直替 SN65HVD230DR"),
    CrossRefPartSpec("TJA1050T", "C8716", "NXP", False, "Extended Part", "CAN_XCVR_5V", "can", "SOIC-8", 41000, 3.50, 4.75, 5.25, 0.09, None, None, None, None, None, 115.0, False, 0, _P_SOIC8_CAN1050, ("TJA1050", "TJA1050T/CM,118"), "NXP 5V 供电 1Mbps CAN 收发器"),
    CrossRefPartSpec("SIT1051T/3", "C2688547", "SIT (湖南芯力特)", True, "Extended Part", "CAN_XCVR_5V", "can", "SOIC-8", 115000, 1.55, 4.5, 5.5, 0.09, None, None, None, None, None, 110.0, False, 0, _P_SOIC8_CAN1051, ("SIT1051T/3", "TJA1051T/3"), "国产芯力特 5Mbps CAN-FD 收发器 (Pin5 为 VIO 电平适配脚，接 3.3V/5V I/O 电源)"),
    CrossRefPartSpec("MAX3485ESA+T", "C19738", "Analog Devices / Maxim", False, "Extended Part", "RS485_XCVR", "rs485", "SOIC-8", 29000, 7.20, 3.0, 3.6, 0.08, None, None, None, None, None, 115.0, False, 0, _P_SOIC8_RS485, ("MAX3485", "MAX3485ESA"), "ADI/Maxim 3.3V 10Mbps RS-485 收发器 (扩展库高价进口料)"),
    CrossRefPartSpec("SIT3485EESA", "C2849803", "SIT (湖南芯力特)", True, "Basic Part", "RS485_XCVR", "rs485", "SOIC-8", 280000, 1.35, 3.0, 3.6, 0.08, None, None, None, None, None, 110.0, False, 0, _P_SOIC8_RS485, ("SIT3485",), "国产芯力特 ±15kV ESD 12Mbps RS-485，SMT基础库 100% P2P 直替 MAX3485"),
    CrossRefPartSpec("SP3485EN-L/TR", "C8963", "MaxLinear", False, "Basic Part", "RS485_XCVR", "rs485", "SOIC-8", 175000, 2.10, 3.0, 3.6, 0.08, None, None, None, None, None, 115.0, False, 0, _P_SOIC8_RS485, ("SP3485EN",), "SMT 基础库 3.3V 10Mbps RS-485 100% P2P"),
    CrossRefPartSpec("AO3400A", "C20917", "Alpha & Omega (AOS)", False, "Basic Part", "NMOS_SOT23", "nmos", "SOT-23", 860000, 0.28, 0.0, 30.0, 5.7, None, None, None, None, 26.5, 125.0, False, 0, _P_SOT23_MOS, ("AO3400",), "30V 5.7A 低开启电压 SOT-23 N-MOSFET"),
    CrossRefPartSpec("CJ3400", "C727119", "CJ (江苏长晶)", True, "Basic Part", "NMOS_SOT23", "nmos", "SOT-23", 640000, 0.16, 0.0, 30.0, 5.8, None, None, None, None, 26.0, 125.0, False, 0, _P_SOT23_MOS, (), "国产长晶 SMT 基础库 30V 5.8A N-MOS，100% P2P 直替 AO3400A"),
    CrossRefPartSpec("SI2302CDS", "C10487", "Vishay", False, "Basic Part", "NMOS_SOT23", "nmos", "SOT-23", 410000, 0.32, 0.0, 20.0, 2.9, None, None, None, None, 57.0, 130.0, False, 0, _P_SOT23_MOS, ("SI2302", "SI2302CDS-T1-GE3"), "20V 2.9A SOT-23 N-MOS (100% P2P，需核对 20V 耐压与电流裕量)"),
    CrossRefPartSpec("AO3401A", "C15127", "Alpha & Omega (AOS)", False, "Basic Part", "PMOS_SOT23", "pmos", "SOT-23", 720000, 0.30, 0.0, 30.0, 4.0, None, None, None, None, 50.0, 125.0, False, 0, _P_SOT23_MOS, ("AO3401",), "-30V -4.0A SOT-23 P-MOSFET"),
    CrossRefPartSpec("CJ3401", "C75882", "CJ (江苏长晶)", True, "Basic Part", "PMOS_SOT23", "pmos", "SOT-23", 580000, 0.17, 0.0, 30.0, 4.2, None, None, None, None, 48.0, 125.0, False, 0, _P_SOT23_MOS, (), "国产长晶 SMT 基础库 -30V -4.2A P-MOS，100% P2P 直替 AO3401A"),
    CrossRefPartSpec("LM358DR", "C7950", "Texas Instruments", False, "Basic Part", "OPAMP_DUAL_SOIC8", "opamp", "SOIC-8", 680000, 0.45, 3.0, 32.0, 0.04, None, None, 1000.0, None, None, 110.0, False, 0, _P_SOIC8_OPAMP, ("LM358", "LM358DT"), "32V 通用双运放 SOIC-8 (非轨到轨)"),
    CrossRefPartSpec("COS358SR", "C2920341", "Cosine (科芯微)", True, "Extended Part", "OPAMP_DUAL_SOIC8", "opamp", "SOIC-8", 120000, 0.26, 3.0, 36.0, 0.04, None, None, 1200.0, None, None, 110.0, False, 0, _P_SOIC8_OPAMP, ("COS358",), "国产 36V 宽压双运放 100% Pin-to-Pin 直替 LM358DR"),
    CrossRefPartSpec("GS8552-SR", "C127456", "Gainsil (聚洵半导体)", True, "Basic Part", "OPAMP_DUAL_SOIC8", "opamp", "SOIC-8", 165000, 0.88, 2.5, 5.5, 0.045, None, None, 1500.0, None, None, 110.0, False, 0, _P_SOIC8_OPAMP, ("GS8552",), "国产零漂移精密轨到轨双运放 (Vos<10uV, 仅限 <=5.5V 低压供电轨 P2P 升级)"),
    CrossRefPartSpec("LMV358IDR", "C7972", "Texas Instruments", False, "Basic Part", "OPAMP_DUAL_SOIC8", "opamp", "SOIC-8", 290000, 0.62, 2.7, 5.5, 0.04, None, None, 1000.0, None, None, 110.0, False, 0, _P_SOIC8_OPAMP, ("LMV358",), "低压 2.7~5.5V 轨到轨双运放 SOIC-8 (严禁用于 >5.5V 供电轨)"),
    CrossRefPartSpec("USBLC6-2SC6", "C7519", "STMicroelectronics", False, "Basic Part", "USB_ESD_SOT23_6", "esd", "SOT-23-6", 530000, 0.65, 0.0, 5.5, None, None, None, None, None, None, None, False, 0, _P_SOT23_6_USBLC6, ("USBLC6-2", "USBLC6"), "ST USB 2.0 低容值 (2.5pF) ESD 保护阵列 SOT-23-6"),
    CrossRefPartSpec("TECH PUBLIC USBLC6-2SC6", "C2827654", "TECH PUBLIC (台舟电子)", True, "Basic Part", "USB_ESD_SOT23_6", "esd", "SOT-23-6", 690000, 0.19, 0.0, 5.5, None, None, None, None, None, None, None, False, 0, _P_SOT23_6_USBLC6, ("TP-USBLC6-2SC6",), "国产台舟 SMT 基础库 2.2pF USB ESD 阵列，100% P2P 降本直替"),
)


def _norm_part_lookup_key(raw: str) -> str:
    return re.sub(r"[\s]+", " ", re.sub(r"_C\d+$", "", (raw or "").strip().upper()))


def _extract_query_fixed_vout_hint(q: str) -> float | None:
    u = (q or "").upper()
    if m := re.search(r"[-_](1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|5\.0|5)(?:V|[^0-9.]|$)", u):
        return float(m.group(1))
    if "ADJ" in u:
        return -1.0  # Sentinel for adjustable variant (never match a fixed-voltage LDO!)
    if m2 := re.search(r"(?:ME6211|ME6206|XC6206|CJ6206)[A-Z](12|15|18|25|28|30|33|50)", u):
        c = m2.group(1)
        return float(f"{c[0]}.{c[1]}")
    if m3 := re.search(r"(?:RT9013|TLV755|AP2112K?)[-_]?(12|15|18|25|28|30|33|50)(?![0-9])", u):
        c = m3.group(1)
        return float(f"{c[0]}.{c[1]}")
    return None


def _lookup_xref_part(query: str) -> CrossRefPartSpec | None:
    q = _norm_part_lookup_key(query)
    if not q:
        return None
    q_compact = re.sub(r"[^A-Z0-9.+/-]", "", q)
    for sp in _VERIFIED_XREF_DB:
        if (sp.lcsc_id and q == sp.lcsc_id.upper()) or q == sp.mpn.upper() or any(q == al.upper() for al in sp.aliases):
            return sp

    # Guard against matching a wrong fixed-voltage LDO (e.g. AMS1117-5.0 -> AMS1117-3.3)
    q_vout = _extract_query_fixed_vout_hint(q)
    if len(q_compact) >= 5:
        matches: list[tuple[int, CrossRefPartSpec]] = []
        for sp in _VERIFIED_XREF_DB:
            if q_vout is not None and sp.vout_fixed_v is not None:
                if q_vout < 0 or abs(q_vout - sp.vout_fixed_v) > 0.05:
                    continue
            keys = [sp.mpn.upper(), *(al.upper() for al in sp.aliases)]
            for k in keys:
                kc = re.sub(r"[^A-Z0-9.+/-]", "", k)
                if len(kc) < 5:
                    continue
                if q_compact == kc:
                    return sp
                if q_compact.startswith(kc):
                    rest = q_compact[len(kc):]
                    # Never cross a numeric model boundary (e.g. TPS5430 -> TPS54302)
                    if kc[-1].isdigit() and rest[0].isdigit():
                        continue
                    # Only allow benign reel/grade/packaging suffixes (never package/pin-count shifts like RGT vs VGT or CH340G vs CH340E)
                    if re.fullmatch(r"(?:[-/+]?(?:TR|TRG1|T1|GE3|REEL|LFZ|LF|N|R|T|G|P|B|E|V|118|CM118))*", rest):
                        matches.append((len(kc), sp))
                elif kc.startswith(q_compact) and len(q_compact) >= 6:
                    rest = kc[len(q_compact):]
                    if q_compact[-1].isdigit() and rest[0].isdigit():
                        continue
                    if re.fullmatch(r"(?:[-/+]?(?:TR|TRG1|T1|GE3|REEL|LFZ|LF|N|R|T|G|RGT6|C8T6|CBT6|DBVR|DDCR|DDAR|DR|SR|IDR|EESA|ESA\+T|SC6|GB|MR|AAAC|AAC|M5G-N|M5G|A02-GQFN28R))*", rest):
                        matches.append((len(q_compact), sp))
        if matches:
            matches.sort(key=lambda item: item[0], reverse=True)
            return matches[0][1]
    return None


# ===========================================================================
# 4. BOM Supply-Chain Risk Audit & Smart Alternative Part Finder
# ===========================================================================
def _is_domestic_manufacturer(mfg: str, mpn: str = "") -> bool:
    blob = f"{mfg} {mpn}".upper()
    return any(tok in blob for tok in _DOMESTIC_MFG_TOKENS)


def _extract_comp_lcsc_id(comp: ComponentPrimitive | Any) -> str:
    attrs = getattr(comp, "attrs", {}) or {}
    for key in ("Supplier Part", "LCSC Part"):
        if m := re.search(r"\b(C[1-9]\d{1,8})\b", _clean_attr_text(attrs.get(key)), re.IGNORECASE):
            return m.group(1).upper()
    for key in ("Manufacturer Part", "DeviceName", "Name", "Value"):
        if m := re.search(r"(?:^|_)(C[1-9]\d{1,8})$", _clean_attr_text(attrs.get(key)), re.IGNORECASE):
            return m.group(1).upper()
    return ""


def _load_project_pcb_and_sch(project_path: str | Path) -> tuple[PcbDocument | None, list[SchematicDocument], list[str]]:
    p = Path(project_path)
    if not p.exists():
        raise FileNotFoundError(f"Project path does not exist: {p}")
    notes, pcb_doc, sch_docs = [], None, []
    search_root = p.parent if (p.is_file() and p.suffix.lower() == ".eprj3") else p
    try:
        if epcb_files := find_epcb2_files(search_root):
            pcb_doc = parse_epcb2(epcb_files[0])
    except (FileNotFoundError, ValueError, OSError) as exc:
        notes.append(f"PCB load note: {exc}")
    if p.is_file() and p.suffix.lower() == ".esch2":
        try:
            sch_docs.append(parse_esch2(p))
        except (ValueError, OSError, json.JSONDecodeError) as exc:
            notes.append(f"SCH load note ({p.name}): {exc}")
    else:
        sch_dir = search_root if search_root.is_dir() else (p.parent if p.is_file() else None)
        if sch_dir is not None and sch_dir.is_dir():
            for esch in sorted(sch_dir.rglob("*.esch2"))[:40]:
                try:
                    sch_docs.append(parse_esch2(esch))
                except (ValueError, OSError, json.JSONDecodeError) as exc:
                    notes.append(f"SCH load note ({esch.name}): {exc}")
    return pcb_doc, sch_docs, notes


def audit_bom_supply_chain_risk(project_path: str | Path | PcbDocument) -> dict[str, Any]:
    """Audit project BOM Basic/Extended/Missing LCSC ratios, ¥20 feeder fees, foreign IC risk & MLCC DC-bias risk."""
    notes, sch_docs = [], []
    doc: PcbDocument | None = project_path if isinstance(project_path, PcbDocument) else None
    if doc is None:
        doc, sch_docs, notes = _load_project_pcb_and_sch(project_path)

    populated_count = dnp_skipped = basic_placements = extended_placements = missing_lcsc_placements = 0
    unique_basic_keys, unique_extended_keys, unique_missing_keys, seen_designators = set(), set(), set(), set()
    single_source_foreign_ics: list[dict[str, Any]] = []

    def _record_item(des: str, role: str, mpn: str, val: str, pkg: str, lcsc_id: str, pclass: str, mfg: str) -> None:
        nonlocal populated_count, basic_placements, extended_placements, missing_lcsc_placements
        populated_count += 1
        if des:
            seen_designators.add(des.upper())
        line_key = lcsc_id or f"{mpn}|{val}|{pkg}".strip("|") or des
        if pclass == "Basic Part":
            basic_placements += 1
            unique_basic_keys.add(line_key)
        elif pclass == "Extended Part":
            extended_placements += 1
            unique_extended_keys.add(line_key)
        else:
            missing_lcsc_placements += 1
            unique_missing_keys.add(line_key)
        if role in ("ic", "ldo", "dcdc", "transistor"):
            u_blob = f"{mpn} {val}".upper()
            xref = _lookup_xref_part(lcsc_id or mpn or val)
            if xref is not None and not xref.is_domestic:
                single_source_foreign_ics.append({"designator": des, "mpn": xref.mpn, "lcsc_id": lcsc_id or xref.lcsc_id, "manufacturer": xref.manufacturer, "part_class": pclass, "has_domestic_alternative": True, "family": xref.family})
            elif xref is None and not _is_domestic_manufacturer(mfg, u_blob):
                for tok, ref_mpn in _FOREIGN_HIGH_RISK_IC_TOKENS:
                    if tok in u_blob:
                        single_source_foreign_ics.append({"designator": des, "mpn": mpn or val, "lcsc_id": lcsc_id, "manufacturer": mfg or "Foreign/Single-Source", "part_class": pclass, "has_domestic_alternative": bool(ref_mpn), "reference_family_part": ref_mpn})
                        break

    if doc is not None and doc.components:
        comp_pins = _build_complete_pin_nets(doc)
        for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
            des = (comp.designator or "").strip()
            if not des or des.startswith("={"):
                continue
            role = _effective_component_role(doc, cid, comp_pins)
            if role == "testpoint_or_jumper" or des.upper().startswith(("TP", "FID", "MH")):
                continue
            if _is_effective_dnp(comp):
                dnp_skipped += 1
                continue
            lcsc = _extract_comp_lcsc_id(comp)
            xref_l = _lookup_xref_part(lcsc) if lcsc else None
            pclass = xref_l.part_class if xref_l is not None else _classify_part_library(comp, lcsc)
            mpn = _clean_attr_text(comp.attrs.get("Manufacturer Part")) or _extract_device_name(comp)
            pkg = _extract_smd_package(comp) or _clean_attr_text(comp.attrs.get("Package") or comp.attrs.get("FootprintName"))
            _record_item(des, role, mpn, _clean_attr_text(comp.attrs.get("Value")) or mpn, pkg, lcsc, pclass, _clean_attr_text(comp.attrs.get("Manufacturer")))

    cat_basic_ids = {str(it["lcsc_id"]).upper() for it in _OFFLINE_VERIFIED_JLCPCB_CATALOG if it.get("is_basic_part")}
    for sdoc in sch_docs:
        for scomp in sdoc.components.values():
            if scomp.is_net_flag or scomp.is_drawing_frame:
                continue
            des = (scomp.designator or "").strip()
            if not des or des.upper() in seen_designators or des.upper().startswith(("TP", "FID", "MH")):
                continue
            if str(scomp.attrs.get("Add into BOM") or scomp.attrs.get("Mounted") or "").strip().upper() in ("NO", "FALSE", "0", "DNP", "NC"):
                dnp_skipped += 1
                continue
            lcsc = _extract_comp_lcsc_id(scomp)
            pcls_raw = str(scomp.attrs.get("JLCPCB Part Class") or "").lower()
            xref_s = _lookup_xref_part(lcsc) if lcsc else None
            if "basic" in pcls_raw or "基础" in pcls_raw:
                pclass = "Basic Part"
            elif "extended" in pcls_raw or "扩展" in pcls_raw:
                pclass = "Extended Part"
            elif xref_s is not None:
                pclass = xref_s.part_class
            elif lcsc and lcsc.upper() in cat_basic_ids:
                pclass = "Basic Part"
            else:
                pclass = "Extended Part" if lcsc else "Unset / Missing Supplier Part"
            mpn = _clean_attr_text(scomp.attrs.get("Manufacturer Part")) or scomp.name
            pkg = _clean_attr_text(scomp.attrs.get("Package") or scomp.attrs.get("Supplier Footprint"))
            role_guess = "ic" if des.upper().startswith("U") else ("capacitor" if des.upper().startswith("C") else "other")
            _record_item(des, role_guess, mpn, scomp.value or mpn, pkg, lcsc, pclass, _clean_attr_text(scomp.attrs.get("Manufacturer")))

    mlcc_audit = audit_mlcc_dc_bias(doc) if (doc is not None and doc.components) else {"critical_count": 0, "warning_count": 0, "findings": []}
    ext_unique = len(unique_extended_keys)
    return {
        "total_populated_parts": populated_count, "dnp_skipped_count": dnp_skipped,
        "unique_bom_lines": len(unique_basic_keys | unique_extended_keys | unique_missing_keys),
        "basic_part_count": basic_placements, "unique_basic_lines": len(unique_basic_keys),
        "extended_part_count": extended_placements, "unique_extended_lines": ext_unique,
        "missing_lcsc_count": missing_lcsc_placements, "unique_missing_lcsc_lines": len(unique_missing_keys),
        "estimated_extended_feeder_fee_cny": round(ext_unique * EXTENDED_FEEDER_FEE_CNY, 2),
        "feeder_fee_per_extended_line_cny": EXTENDED_FEEDER_FEE_CNY,
        "single_source_or_foreign_ic_count": len(single_source_foreign_ics),
        "single_source_or_foreign_ics": single_source_foreign_ics[:25],
        "mlcc_dc_bias_risk_count": mlcc_audit["critical_count"] + mlcc_audit["warning_count"],
        "mlcc_dc_bias_critical_count": mlcc_audit["critical_count"],
        "mlcc_dc_bias_warning_count": mlcc_audit["warning_count"],
        "mlcc_dc_bias_findings": mlcc_audit["findings"], "notes": notes,
    }


def _extract_board_target_context(doc: PcbDocument | None, sch_docs: list[SchematicDocument], designator: str, part_or_lcsc: str) -> dict[str, Any]:
    ctx: dict[str, Any] = {
        "matched_designator": "", "resolved_query": (part_or_lcsc or "").strip(),
        "board_vin_v": None, "board_vout_v": None, "operating_rail_v": None,
        "r_top_old_ohm": None, "r_bot_old_ohm": None, "r_top_des": "", "r_bot_des": "",
        "has_external_crystal": False, "crystal_designators": [], "inductor_old_uh": None, "inductor_des": "",
    }
    if doc is None or not doc.components:
        if designator and sch_docs:
            for sdoc in sch_docs:
                if (sc := sdoc.get_component(designator)) is not None:
                    ctx["matched_designator"] = sc.designator or designator
                    if not ctx["resolved_query"]:
                        ctx["resolved_query"] = _extract_comp_lcsc_id(sc) or _clean_attr_text(sc.attrs.get("Manufacturer Part")) or sc.value or sc.name
                    break
        return ctx

    comp_pins = _build_complete_pin_nets(doc)
    roles = {cid: _effective_component_role(doc, cid, comp_pins) for cid in doc.components}
    want_des, want_q = designator.strip().upper(), _norm_part_lookup_key(part_or_lcsc)
    target_cid = next((cid for cid, c in doc.components.items() if (c.designator or "").strip().upper() == want_des), None) if want_des else None
    if target_cid is None and want_q:
        for cid, comp in doc.components.items():
            if not _is_effective_dnp(comp) and want_q in (_extract_comp_lcsc_id(comp).upper(), _norm_part_lookup_key(_effective_device_label(comp))):
                target_cid = cid
                break
    if target_cid is None:
        return ctx

    tcomp = doc.components[target_cid]
    ctx["matched_designator"] = (tcomp.designator or target_cid).strip()
    if not ctx["resolved_query"]:
        ctx["resolved_query"] = _extract_comp_lcsc_id(tcomp) or _effective_device_label(tcomp)

    attached_nets = [n for n in comp_pins.get(target_cid, {}).values() if n and not _is_gnd_net(n)]
    rail_volts = [abs(v) for n in attached_nets if (v := _infer_signed_dc_rail_voltage(n)) is not None]
    for cid, comp in doc.components.items():
        if cid == target_cid or _is_effective_dnp(comp):
            continue
        cnets = [n for n in comp_pins.get(cid, {}).values() if n]
        if not (set(cnets) & set(attached_nets)):
            continue
        r = roles.get(cid, "other")
        if r == "inductor" and len(cnets) == 2 and (lv := parse_inductance_henry(comp)) is not None and lv >= 0.22e-6:
            ctx["inductor_old_uh"], ctx["inductor_des"] = round(lv * 1e6, 2), (comp.designator or cid)
            rail_volts.extend(abs(vo) for on in cnets if (vo := _infer_signed_dc_rail_voltage(on)) is not None)
        elif r == "crystal":
            ctx["has_external_crystal"] = True
            ctx["crystal_designators"].append(comp.designator or cid)

    for fn in attached_nets:
        if _infer_signed_dc_rail_voltage(fn) is not None:
            continue
        r_legs = [
            (cid, parse_resistance_ohm(doc.components[cid]), [n for n in comp_pins.get(cid, {}).values() if n and n != fn])
            for cid in doc.components
            if roles.get(cid) == "resistor" and not _is_effective_dnp(doc.components[cid]) and fn in comp_pins.get(cid, {}).values()
        ]
        bots = [(cid, rv) for cid, rv, ons in r_legs if rv and ons and _is_gnd_net(ons[0])]
        tops = [(cid, rv, ons[0]) for cid, rv, ons in r_legs if rv and ons and not _is_gnd_net(ons[0])]
        if len(bots) == 1 and len(tops) == 1:
            ctx["r_bot_des"], ctx["r_bot_old_ohm"] = doc.components[bots[0][0]].designator or bots[0][0], round(bots[0][1], 2)
            ctx["r_top_des"], ctx["r_top_old_ohm"] = doc.components[tops[0][0]].designator or tops[0][0], round(tops[0][1], 2)
            if (v_top := _infer_signed_dc_rail_voltage(tops[0][2])) is not None:
                rail_volts.append(abs(v_top))

    uniq_v = sorted({round(v, 3) for v in rail_volts if v > 0})
    if len(uniq_v) >= 2:
        ctx["board_vin_v"], ctx["board_vout_v"], ctx["operating_rail_v"] = uniq_v[-1], uniq_v[0], uniq_v[-1]
    elif len(uniq_v) == 1:
        ctx["operating_rail_v"] = ctx["board_vin_v"] = uniq_v[0]
    return ctx


def _normalize_pin_semantic(pin_name: str, sub_role: str) -> str:
    u = re.sub(r"[^A-Z0-9_+-]", "", (pin_name or "").strip().upper())
    if not u:
        return ""
    if u in ("NC", "DNC", "UNUSED"):
        return "NC"
    if u in ("GND", "PGND", "AGND", "VSS", "VSS_1", "VSS_2", "VSS_3", "EP_GND", "EPAD"):
        return "GND"
    if sub_role in ("ldo", "buck", "boost"):
        from .power_topology import classify_regulator_pin_role

        role = classify_regulator_pin_role(u)
        return role if role != "UNKNOWN" else u
    if u.startswith("VDD"):
        return "VDD"
    if "NRST" in u:
        return "NRST"
    if "BOOT0" in u:
        return "BOOT0"
    if u in ("TXD", "D", "DI"):
        return "TX"
    if u in ("RXD", "R", "RO"):
        return "RX"
    if u in ("UD+", "D+", "USBDP", "PA12_USBDP"):
        return "USB_DP"
    return "USB_DM" if u in ("UD-", "D-", "USBDM", "PA11_USBDM") else u


def _compare_pinouts_and_tier(target: CrossRefPartSpec, cand: CrossRefPartSpec) -> tuple[str, float, list[str]]:
    t_pins, c_pins, notes = target.pin_map(), cand.pin_map(), []
    same_pkg = target.package.upper().replace("-EP", "") == cand.package.upper().replace("-EP", "")
    if target.package.upper() != cand.package.upper():
        notes.append(f"封装差异：{target.package} -> {cand.package}")
    if not t_pins or not c_pins:
        return ("PIN_TO_PIN_DROP_IN" if same_pkg else "NON_PIN_TO_PIN_REDESIGN"), (100.0 if same_pkg else 0.0), notes

    all_nums = sorted(set(t_pins) | set(c_pins), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
    matched_cnt, passive_pin_shift, hard_mismatch = 0, False, not same_pkg
    for pnum in all_nums:
        tp, cp = t_pins.get(pnum, "MISSING"), c_pins.get(pnum, "MISSING")
        ts, cs = _normalize_pin_semantic(tp, target.sub_role), _normalize_pin_semantic(cp, cand.sub_role)
        if ts == cs:
            matched_cnt += 1
            if tp != cp:
                notes.append(f"Pin {pnum}: {tp} -> {cp} (功能兼容)")
                passive_pin_shift = passive_pin_shift or ("BOOT0" in cp.upper() and "PB8" in cp.upper())
        elif (tp in ("XI", "XO") and cs == "NC") or (tp.startswith("VCAP") and "INTERNAL" in cp):
            matched_cnt += 1
            passive_pin_shift = True
            notes.append(f"Pin {pnum}: {tp} -> {cp} (省去外围无源器件)")
        elif tp == "VREF" and cp == "VIO":
            matched_cnt += 1
            passive_pin_shift = True
            notes.append(f"Pin {pnum}: {tp} -> {cp} (需将该脚连接至 MCU I/O 电源轨 3.3V/5V)")
        else:
            hard_mismatch = True
            notes.append(f"Pin {pnum} 不兼容: {tp} -> {cp}")

    pct = round(100.0 * matched_cnt / max(len(all_nums), 1), 1)
    vref_changed = target.vref_v is not None and cand.vref_v is not None and abs(target.vref_v - cand.vref_v) > 0.015
    if vref_changed:
        notes.append(f"反馈基准电压 Vref 变化: {target.vref_v:.3f}V -> {cand.vref_v:.3f}V (必须重算 FB 分压电阻)")
    if hard_mismatch:
        return "NON_PIN_TO_PIN_REDESIGN", (pct if same_pkg else round(pct * 0.35, 1)), notes
    if vref_changed or passive_pin_shift or (target.needs_external_crystal != cand.needs_external_crystal):
        return "PIN_COMPATIBLE_PASSIVE_RETUNE", pct, (notes or ["封装与引脚原位兼容，仅需调整外围无源器件"])
    return "PIN_TO_PIN_DROP_IN", 100.0, (notes or ["100% 原位 Pin-to-Pin 兼容，无需改板"])


def _compare_limit_params(target: CrossRefPartSpec, cand: CrossRefPartSpec, board_ctx: dict[str, Any]) -> tuple[bool, dict[str, Any]]:
    b_vin = board_ctx.get("board_vin_v")
    ranges_disjoint = (cand.vin_max_v < target.vin_min_v - 0.05) or (cand.vin_min_v > target.vin_max_v + 0.05)
    vout_mismatch = (
        target.vout_fixed_v is not None
        and cand.vout_fixed_v is not None
        and abs(target.vout_fixed_v - cand.vout_fixed_v) > 0.05
    )
    if b_vin is not None:
        vin_ok = (not vout_mismatch) and not (b_vin > cand.vin_max_v + 0.05 or (cand.vin_min_v > 0 and b_vin < cand.vin_min_v - 0.1))
    else:
        vin_ok = (not ranges_disjoint) and (not vout_mismatch)
    vin_verdict = (
        "INCOMPATIBLE_FOR_BOARD" if not vin_ok else
        "BETTER" if (cand.vin_max_v > target.vin_max_v + 0.2 and cand.vin_min_v <= target.vin_min_v + 0.05) else
        "TIGHTER_CHECK_MARGIN" if (cand.vin_max_v + 0.2 < target.vin_max_v or cand.vin_min_v > target.vin_min_v + 0.15) else "EQUAL"
    )
    cmp_hi = lambda tv, cv: {"target": tv, "candidate": cv, "verdict": "EQUAL" if (tv is None or cv is None) else ("BETTER" if cv > tv * 1.05 else ("TIGHTER_CHECK_MARGIN" if cv < tv * 0.95 else "EQUAL"))}
    cmp_lo = lambda tv, cv: {"target": tv, "candidate": cv, "verdict": "EQUAL" if (tv is None or cv is None) else ("BETTER" if cv < tv * 0.95 else ("TIGHTER_CHECK_MARGIN" if cv > tv * 1.08 else "EQUAL"))}
    iout_cmp, rds_cmp, tja_cmp = cmp_hi(target.iout_or_id_max_a, cand.iout_or_id_max_a), cmp_lo(target.rds_on_mohm, cand.rds_on_mohm), cmp_lo(target.theta_ja_c_per_w, cand.theta_ja_c_per_w)
    vref_verdict = "EQUAL" if ((target.vref_v is None and cand.vref_v is None) or (target.vref_v is not None and cand.vref_v is not None and abs(target.vref_v - cand.vref_v) <= 0.015)) else "TIGHTER_CHECK_MARGIN"
    fsw_verdict = "EQUAL" if (target.fsw_khz is None or cand.fsw_khz is None or abs(cand.fsw_khz - target.fsw_khz) / max(target.fsw_khz, 1.0) <= 0.20) else ("BETTER" if (target.sub_role == "mcu" and (cand.fsw_khz or 0) > (target.fsw_khz or 0)) else "TIGHTER_CHECK_MARGIN")
    subs = [vin_verdict, iout_cmp["verdict"], rds_cmp["verdict"], tja_cmp["verdict"]]
    overall = "INCOMPATIBLE_FOR_BOARD" if "INCOMPATIBLE_FOR_BOARD" in subs else ("TIGHTER_CHECK_MARGIN" if "TIGHTER_CHECK_MARGIN" in subs else ("BETTER" if "BETTER" in subs else "EQUAL"))
    isa_compat: bool | None = None
    if target.sub_role == "mcu" and cand.sub_role == "mcu":
        t_isa = "RISCV" if target.mpn.upper().startswith(("CH32V", "ESP32-C")) else ("XTENSA" if target.mpn.upper().startswith("ESP32") else "ARM")
        c_isa = "RISCV" if cand.mpn.upper().startswith(("CH32V", "ESP32-C")) else ("XTENSA" if cand.mpn.upper().startswith("ESP32") else "ARM")
        isa_compat = (t_isa == c_isa)
    return vin_ok, {
        "overall_verdict": overall,
        "vin_range_v": {"target": [target.vin_min_v, target.vin_max_v], "candidate": [cand.vin_min_v, cand.vin_max_v], "board_vin_v": b_vin, "verdict": vin_verdict},
        "iout_or_id_max_a": iout_cmp, "vref_v": {"target": target.vref_v, "candidate": cand.vref_v, "verdict": vref_verdict},
        "fsw_khz": {"target": target.fsw_khz, "candidate": cand.fsw_khz, "verdict": fsw_verdict},
        "rds_on_mohm": rds_cmp, "theta_ja_c_per_w": tja_cmp, "dc_bias_c_eff_uf": {"target": None, "candidate": None, "verdict": "EQUAL"},
        **({"firmware_isa_compatible": isa_compat} if isa_compat is not None else {}),
    }


def _compute_required_passive_changes(target: CrossRefPartSpec, cand: CrossRefPartSpec, board_ctx: dict[str, Any]) -> tuple[list[dict[str, Any]], float]:
    from .power_topology import solve_buck_boost_inductor_uh, solve_e24_feedback_divider

    changes: list[dict[str, Any]] = []
    extra_cny = 0.0

    if target.vref_v is not None and cand.vref_v is not None and abs(target.vref_v - cand.vref_v) > 0.015:
        vout_targets: list[float] = []
        if board_ctx.get("board_vout_v") and board_ctx["board_vout_v"] > max(target.vref_v, cand.vref_v) + 0.1:
            vout_targets.append(float(board_ctx["board_vout_v"]))
        elif board_ctx.get("r_top_old_ohm") and board_ctx.get("r_bot_old_ohm"):
            if (v_calc := round(target.vref_v * (1.0 + board_ctx["r_top_old_ohm"] / board_ctx["r_bot_old_ohm"]), 2)) > cand.vref_v + 0.1:
                vout_targets.append(v_calc)
        div_profiles = []
        for vo in (vout_targets or [5.0, 3.3]):
            if vo <= cand.vref_v + 0.05:
                continue
            old_div = {"r_top_label": format_resistance(board_ctx["r_top_old_ohm"]), "r_bot_label": format_resistance(board_ctx["r_bot_old_ohm"])} if (board_ctx.get("r_top_old_ohm") and board_ctx.get("r_bot_old_ohm") and len(vout_targets) == 1) else solve_e24_feedback_divider(vo, target.vref_v)
            new_div = solve_e24_feedback_divider(vo, cand.vref_v)
            div_profiles.append({
                "vout_target_v": vo, "r_top_designator": board_ctx.get("r_top_des") or "R_FB_TOP", "r_bot_designator": board_ctx.get("r_bot_des") or "R_FB_BOT",
                "r_top_old": old_div["r_top_label"], "r_bot_old": old_div["r_bot_label"],
                "r_top_new": new_div["r_top_label"], "r_top_new_ohm": new_div["r_top_ohm"], "r_top_new_lcsc": new_div["r_top_lcsc"],
                "r_bot_new": new_div["r_bot_label"], "r_bot_new_ohm": new_div["r_bot_ohm"], "r_bot_new_lcsc": new_div["r_bot_lcsc"],
                "vout_actual_v": new_div["vout_actual_v"], "error_pct": new_div["error_pct"],
            })
        if div_profiles:
            p0 = div_profiles[0]
            changes.append({
                "change_type": "FEEDBACK_DIVIDER_RETUNE",
                "summary": f"基准电压 Vref 由 {target.vref_v:.3f}V 变为 {cand.vref_v:.3f}V：以 {p0['vout_target_v']:g}V 输出为例，{p0['r_top_designator']} {p0['r_top_old']} -> {p0['r_top_new']} ({p0['r_top_new_lcsc']})，{p0['r_bot_designator']} {p0['r_bot_old']} -> {p0['r_bot_new']} ({p0['r_bot_new_lcsc']})，实出 {p0['vout_actual_v']:.3f}V (误差 {p0['error_pct']:.2f}%)",
                "e24_solutions": div_profiles,
            })

    if target.sub_role in ("buck", "boost") and cand.sub_role in ("buck", "boost") and target.fsw_khz and cand.fsw_khz and abs(cand.fsw_khz - target.fsw_khz) / target.fsw_khz > 0.25:
        vin_ref = float(board_ctx.get("board_vin_v") or min(12.0, cand.vin_max_v))
        vout_ref = float(board_ctx.get("board_vout_v") or (5.0 if cand.sub_role == "boost" else 3.3))
        if cand.sub_role == "buck" and vin_ref <= vout_ref + 0.5:
            vout_ref = 1.8 if vin_ref <= 3.6 else 3.3
        i_ref, topo = min(1.5, float(cand.iout_or_id_max_a or 1.5) * 0.6), ("BOOST" if cand.sub_role == "boost" else "BUCK")
        l_old = board_ctx.get("inductor_old_uh") or solve_buck_boost_inductor_uh(vin_ref, vout_ref, i_ref, target.fsw_khz, topology=topo)["selected_uh"]
        l_new = solve_buck_boost_inductor_uh(vin_ref, vout_ref, i_ref, cand.fsw_khz, topology=topo)
        changes.append({"change_type": "INDUCTOR_FSW_RETUNE", "summary": f"开关频率由 {target.fsw_khz:g}kHz 变为 {cand.fsw_khz:g}kHz：建议功率电感 {board_ctx.get('inductor_des') or 'L1'} 由 {l_old:g}μH 调整为 {l_new['value']} ({l_new['lcsc_id']} {l_new['mpn']})", "inductor_old_uh": l_old, "inductor_new": l_new})

    if target.is_synchronous is False and cand.is_synchronous is True:
        extra_cny -= 0.18
        changes.append({"change_type": "REMOVE_ASYNC_SCHOTTKY_DIODE", "summary": "候选为同步整流架构，可省去原非同步拓扑外置续流肖特基二极管 (如 SS34 C8678，单板省 ~¥0.18)"})
    elif target.is_synchronous is True and cand.is_synchronous is False:
        extra_cny += 0.18
        changes.append({"change_type": "ADD_ASYNC_SCHOTTKY_DIODE", "summary": "候选为非同步架构，SW 与 GND 之间必须外加续流肖特基二极管 SS34 (C8678, SMA 40V 3A, 基础库)"})

    if target.needs_external_crystal and not cand.needs_external_crystal:
        extra_cny -= 0.45
        xtal_lbl = ", ".join(board_ctx["crystal_designators"]) if board_ctx.get("crystal_designators") else "12MHz 晶振"
        changes.append({"change_type": "REMOVE_EXTERNAL_CRYSTAL", "summary": f"{cand.mpn} 内置高精度时钟，可直接省去外置 {xtal_lbl} + 2×22pF 负载电容（省 3 颗物料及 ~¥0.45/板）"})
    elif not target.needs_external_crystal and cand.needs_external_crystal:
        extra_cny += 0.45
        changes.append({"change_type": "ADD_EXTERNAL_CRYSTAL", "summary": f"{cand.mpn} 需外接 12MHz 无源晶振 + 2×22pF C0G 负载电容 (C1555/C1653)；免晶振请优先选 CH340C/CH340N/CH343P"})

    if target.vcap_pins_count > 0 and cand.vcap_pins_count == 0:
        extra_cny -= 0.06
        changes.append({"change_type": "REMOVE_VCAP_CAPACITORS", "summary": f"{cand.mpn} 内置内核稳压滤波，无需外接 {target.vcap_pins_count}×2.2μF VCAP 电容（原 VCAP 引脚改接 VSS）"})
    return changes, round(extra_cny, 4)


def _find_passive_alternatives(
    query: str, target_comp: ComponentPrimitive | None, board_ctx: dict[str, Any], *,
    prefer_domestic: bool, prefer_basic_library: bool, allow_non_pin_to_pin: bool, board_qty: int,
) -> dict[str, Any] | None:
    cat_by_lcsc = {str(it["lcsc_id"]).upper(): dict(it) for it in _OFFLINE_VERIFIED_JLCPCB_CATALOG}
    q_up, role, pkg, diel = query.strip().upper(), "", "", ""
    src_cat, c_si, r_si, l_si, v_rated = cat_by_lcsc.get(q_up), None, None, None, None
    cur_class, cur_lcsc, cur_mpn, cur_price_cny = "Extended Part", (q_up if re.match(r"^C[1-9]\d{1,8}$", q_up) else ""), query.strip(), 0.05

    if target_comp is not None:
        cur_lcsc = _extract_comp_lcsc_id(target_comp) or cur_lcsc
        cur_class, cur_mpn, pkg = _classify_part_library(target_comp, cur_lcsc), (_effective_device_label(target_comp) or cur_mpn), _extract_smd_package(target_comp)
        c_si, r_si, l_si = parse_capacitance_farad(target_comp), parse_resistance_ohm(target_comp), parse_inductance_henry(target_comp)
        if c_si is not None and (cur_mpn.upper().startswith(("C", "GRM", "GCM")) or (target_comp.designator or "").upper().startswith("C")):
            tinfo = classify_capacitor_technology(target_comp)
            role, pkg, v_rated, diel = "capacitor", (tinfo["package"] or pkg), tinfo["v_rated_v"], tinfo["dielectric"]
        elif r_si is not None:
            role = "resistor"
        elif l_si is not None:
            role = "inductor"

    if not role and src_cat is not None:
        cur_lcsc, cur_mpn = str(src_cat["lcsc_id"]).upper(), str(src_cat["mpn"])
        cur_class = "Basic Part" if src_cat.get("is_basic_part") else "Extended Part"
        cur_price_cny = round(float(src_cat.get("price_usd") or 0.005) * USD_TO_CNY_REF, 4)
        pkg, diel = str(src_cat.get("package") or ""), str(src_cat.get("dielectric") or "")
        v_rated = float(src_cat["voltage_v"]) if src_cat.get("voltage_v") is not None else None
        val_s = str(src_cat.get("value") or "")
        if "F" in val_s.upper():
            role, c_si = "capacitor", _parse_catalog_si("capacitor", val_s)
        elif "H" in val_s.upper():
            role, l_si = "inductor", _parse_catalog_si("inductor", val_s)
        elif "Ω" in val_s or "OHM" in val_s.upper():
            role, r_si = "resistor", _parse_catalog_si("resistor", val_s)

    if not role:
        dummy = ComponentPrimitive(id="_q", ticket=0, layer_id=1, x=0.0, y=0.0, angle=0.0, attrs={"Value": query, "Manufacturer Part": query})
        pkg, diel, v_rated = _normalize_mlcc_package(query, query), _decode_dielectric_from_text(query), parse_capacitor_voltage_rating(dummy)
        if (c_si := parse_capacitance_farad(dummy)) is not None:
            role = "capacitor"
        elif (l_si := parse_inductance_henry(dummy)) is not None:
            role = "inductor"
        elif (r_si := parse_resistance_ohm(dummy)) is not None:
            role = "resistor"
    if not role:
        return None

    op_v = float(board_ctx.get("operating_rail_v") or (5.0 if (role == "capacitor" and (c_si or 0) >= 1e-6) else 3.3))
    target_c_eff_uf = round(estimate_mlcc_dc_bias_retention(c_si, op_v, pkg or "0603", dielectric=diel, v_rated=v_rated)["c_eff_f"] * 1e6, 3) if (role == "capacitor" and c_si is not None) else None
    val_si = c_si if role == "capacitor" else (r_si if role == "resistor" else l_si)
    if val_si is None:
        return None
    target_tol_pct: float | None = None
    if role == "resistor":
        tol_src = f"{query} {cur_mpn}" + (f" {_clean_attr_text(target_comp.attrs.get('Tolerance'))}" if target_comp is not None else "")
        if m_tol := re.search(r"(?:±|\+/-)?\s*(0\.1|0\.25|0\.5|1|2|5|10)\s*%", tol_src):
            target_tol_pct = float(m_tol.group(1))
    target_is_class1 = (role == "capacitor" and diel in ("C0G", "NP0", "NPO", "U2J"))
    cards: list[dict[str, Any]] = []

    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        it_val = str(item.get("value") or "")
        if (role == "capacitor" and "F" not in it_val.upper()) or (role == "resistor" and "Ω" not in it_val) or (role == "inductor" and "H" not in it_val.upper()):
            continue
        it_si = _parse_catalog_si(role, it_val)
        if it_si is None or (val_si == 0.0 and it_si != 0.0):
            continue
        same_val = (val_si == 0.0 and it_si == 0.0) or (val_si > 0.0 and 0.95 <= (it_si / val_si) <= 1.05)
        if val_si > 0.0 and not (same_val or (role == "capacitor" and (c_si or 0) >= 1e-6 and 1.0 <= (it_si / val_si) <= 2.5 and str(item.get("package")) in ("0805", "1206"))):
            continue
        it_lcsc, it_pkg = str(item["lcsc_id"]).upper(), str(item.get("package") or "")
        same_pkg = (not pkg) or (it_pkg.upper() == pkg.upper())
        if it_lcsc == cur_lcsc or ((not same_pkg or not same_val) and not allow_non_pin_to_pin):
            continue

        # Enforce Class-I dielectric preservation (never downgrade C0G/NP0 to X7R/X5R)
        it_diel = str(item.get("dielectric") or "").upper()
        if target_is_class1 and it_diel not in ("C0G", "NP0", "NPO", "U2J"):
            continue
        # Enforce resistor tolerance preservation (never downgrade ±1% precision resistor to ±5%)
        if role == "resistor" and target_tol_pct is not None:
            it_desc = str(item.get("description") or "")
            if m_it_tol := re.search(r"(?:±|\+/-)?\s*(0\.1|0\.25|0\.5|1|2|5|10)\s*%", it_desc):
                if float(m_it_tol.group(1)) > target_tol_pct + 1e-6:
                    continue

        it_vr = float(item["voltage_v"]) if item.get("voltage_v") is not None else 50.0
        min_req_vr = max(v_rated or 0.0, op_v / 0.85)
        vin_ok = (it_vr + 1e-6 >= min_req_vr) if role == "capacitor" else (op_v <= it_vr * 0.85)
        cand_c_eff_uf, dc_verdict = None, "EQUAL"
        if role == "capacitor":
            cand_c_eff_uf = round(estimate_mlcc_dc_bias_retention(it_si, op_v, it_pkg, dielectric=it_diel, v_rated=it_vr)["c_eff_f"] * 1e6, 3)
            if target_c_eff_uf is not None:
                dc_verdict = "BETTER" if cand_c_eff_uf > target_c_eff_uf * 1.15 else ("TIGHTER_CHECK_MARGIN" if cand_c_eff_uf < target_c_eff_uf * 0.90 else "EQUAL")

        it_class = "Basic Part" if item.get("is_basic_part") else "Extended Part"
        it_price_cny = round(float(item.get("price_usd") or 0.005) * USD_TO_CNY_REF, 4)
        unit_delta = round(it_price_cny - cur_price_cny, 4)
        feeder_delta = -EXTENDED_FEEDER_FEE_CNY if (cur_class != "Basic Part" and it_class == "Basic Part") else (EXTENDED_FEEDER_FEE_CNY if (cur_class == "Basic Part" and it_class != "Basic Part") else 0.0)
        tier = "PIN_TO_PIN_DROP_IN" if (same_pkg and same_val) else ("PIN_COMPATIBLE_PASSIVE_RETUNE" if same_pkg else "NON_PIN_TO_PIN_REDESIGN")
        cards.append({
            "lcsc_id": it_lcsc, "mpn": str(item.get("mpn") or ""), "manufacturer": str(item.get("manufacturer") or ""),
            "is_domestic": _is_domestic_manufacturer(str(item.get("manufacturer") or ""), str(item.get("mpn") or "")),
            "part_class": it_class, "stock": int(item.get("stock") or 0), "unit_price_cny": it_price_cny, "package": it_pkg, "value": it_val,
            "compatibility_tier": tier, "pin_compatibility_pct": 100.0 if same_pkg else 50.0,
            "pin_diff_notes": (["2-Pin SMD 焊盘完全一致"] if same_val else [f"2-Pin SMD 焊盘一致，容值/阻值微调 ({it_val})"]) if same_pkg else [f"封装尺寸升级：{pkg} -> {it_pkg}，需扩大 PCB 焊盘与避让间距"],
            "vin_compatible": vin_ok,
            "limit_params_comparison": {
                "overall_verdict": "INCOMPATIBLE_FOR_BOARD" if not vin_ok else ("TIGHTER_CHECK_MARGIN" if dc_verdict == "TIGHTER_CHECK_MARGIN" else ("BETTER" if dc_verdict == "BETTER" or (v_rated is not None and it_vr > v_rated) else "EQUAL")),
                "vin_range_v": {"target": [0.0, v_rated], "candidate": [0.0, it_vr], "board_vin_v": op_v, "verdict": "INCOMPATIBLE_FOR_BOARD" if not vin_ok else ("BETTER" if (v_rated is not None and it_vr > v_rated) else "EQUAL")},
                "iout_or_id_max_a": {"target": None, "candidate": None, "verdict": "EQUAL"}, "vref_v": {"target": None, "candidate": None, "verdict": "EQUAL"},
                "fsw_khz": {"target": None, "candidate": None, "verdict": "EQUAL"}, "rds_on_mohm": {"target": None, "candidate": None, "verdict": "EQUAL"},
                "theta_ja_c_per_w": {"target": None, "candidate": None, "verdict": "EQUAL"},
                "dc_bias_c_eff_uf": {"target": target_c_eff_uf, "candidate": cand_c_eff_uf, "operating_v_dc": op_v, "verdict": dc_verdict},
            },
            "required_passive_changes": [],
            "cost_impact": {"board_qty": max(1, board_qty), "unit_delta_cny": unit_delta, "feeder_fee_delta_cny": feeder_delta, "total_batch_delta_cny": round(unit_delta * max(1, board_qty) + feeder_delta, 2)},
        })

    cards.sort(key=lambda c: (0 if c["vin_compatible"] else 1, 0 if (prefer_basic_library and c["part_class"] == "Basic Part") else 1, 0 if c["compatibility_tier"] == "PIN_TO_PIN_DROP_IN" else 1, 0 if (prefer_domestic and c["is_domestic"]) else 1, -(c["limit_params_comparison"]["dc_bias_c_eff_uf"]["candidate"] or 0.0), c["cost_impact"]["total_batch_delta_cny"]))
    val_disp = format_capacitance(val_si) if role == "capacitor" else (format_resistance(val_si) if role == "resistor" else format_inductance(val_si))
    return {"target_summary": {"query": query, "designator": board_ctx.get("matched_designator") or "", "mpn": cur_mpn, "lcsc_id": cur_lcsc, "role": role, "value": val_disp, "package": pkg, "part_class": cur_class, "unit_price_cny": cur_price_cny, "operating_rail_v": op_v, "dc_bias_c_eff_uf": target_c_eff_uf}, "candidates": cards[:8]}


def _enrich_candidates_live_lcsc(cards: list[dict[str, Any]], live_notes: list[str]) -> None:
    for card in cards[:6]:
        q = card.get("lcsc_id") or card.get("mpn") or ""
        if not q:
            continue
        try:
            res = search_lcsc_components(keyword=str(q), prefer_basic=True, limit=4)
            hit = next((it for it in (res.get("candidates") or []) if str(it.get("lcsc_id") or "").upper() == str(card.get("lcsc_id") or "").upper() or str(it.get("mpn") or "").upper() == str(card.get("mpn") or "").upper()), None)
            if hit is not None:
                if hit.get("stock") is not None:
                    card["stock"] = int(hit["stock"])
                if hit.get("price_cny") is not None:
                    card["unit_price_cny"] = round(float(hit["price_cny"]), 4)
                elif hit.get("price_usd") is not None:
                    card["unit_price_cny"] = round(float(hit["price_usd"]) * USD_TO_CNY_REF, 4)
                if hit.get("part_class") in ("Basic Part", "Extended Part"):
                    card["part_class"] = hit["part_class"]
                if hit.get("datasheet_url"):
                    card["datasheet_url"] = str(hit["datasheet_url"])
                card["live_lcsc_source"] = str(res.get("source") or "live_lcsc")
        except (FileNotFoundError, RuntimeError, ValueError, OSError) as exc:
            live_notes.append(f"search_lcsc_components({q}): {exc}")
        if not card.get("datasheet_url") and card.get("lcsc_id"):
            try:
                if (ds := fetch_lcsc_device_datasheet(str(card["lcsc_id"]), download_pdf=False)).get("datasheet_url"):
                    card["datasheet_url"] = str(ds["datasheet_url"])
            except (FileNotFoundError, RuntimeError, ValueError, OSError) as exc:
                live_notes.append(f"fetch_lcsc_device_datasheet({card['lcsc_id']}): {exc}")


def find_alternative_part(
    part_or_lcsc: str = "",
    *,
    project_path: str | Path | None = None,
    designator: str = "",
    prefer_domestic: bool = True,
    prefer_basic_library: bool = True,
    allow_non_pin_to_pin: bool = True,
    board_qty: int = 5,
    allow_live_lcsc: bool = False,
) -> dict[str, Any]:
    """Resolve pin-to-pin & cross-topology alternative parts + BOM supply-chain & MLCC DC-bias risk audit."""
    qty = max(1, int(board_qty))
    bom_audit, pcb_doc, sch_docs, live_notes = None, None, [], []
    if project_path is not None and str(project_path).strip() != "":
        pcb_doc, sch_docs, load_notes = _load_project_pcb_and_sch(project_path)
        live_notes.extend(load_notes)
        bom_audit = audit_bom_supply_chain_risk(pcb_doc if (pcb_doc is not None and pcb_doc.components) else project_path)

    board_ctx = _extract_board_target_context(pcb_doc, sch_docs, designator, part_or_lcsc)
    effective_query = (board_ctx["resolved_query"] or part_or_lcsc or "").strip()
    if not effective_query:
        return {
            "ok": bom_audit is not None,
            "mode": "bom_audit_only",
            "bom_supply_chain_audit": bom_audit,
            "target_part": None,
            "board_context": board_ctx,
            "candidates": [],
            "live_lookup_notes": live_notes,
            **({} if bom_audit is not None else {"error": "Provide part_or_lcsc or a valid project_path (with optional designator) to run part lookup or BOM audit."}),
        }

    target_spec = _lookup_xref_part(effective_query)
    if target_spec is not None:
        cards: list[dict[str, Any]] = []
        for cand in (sp for sp in _VERIFIED_XREF_DB if sp.family == target_spec.family and sp.mpn != target_spec.mpn):
            tier, pin_pct, pin_notes = _compare_pinouts_and_tier(target_spec, cand)
            if tier == "NON_PIN_TO_PIN_REDESIGN" and not allow_non_pin_to_pin:
                continue
            vin_ok, limit_cmp = _compare_limit_params(target_spec, cand, board_ctx)
            passive_changes, extra_passive_cny = _compute_required_passive_changes(target_spec, cand, board_ctx)
            unit_delta = round(cand.unit_price_cny - target_spec.unit_price_cny + extra_passive_cny, 4)
            feeder_delta = -EXTENDED_FEEDER_FEE_CNY if (target_spec.part_class != "Basic Part" and cand.part_class == "Basic Part") else (EXTENDED_FEEDER_FEE_CNY if (target_spec.part_class == "Basic Part" and cand.part_class != "Basic Part") else 0.0)
            cards.append({
                "lcsc_id": cand.lcsc_id, "mpn": cand.mpn, "manufacturer": cand.manufacturer, "is_domestic": cand.is_domestic,
                "part_class": cand.part_class, "stock": cand.stock, "unit_price_cny": cand.unit_price_cny, "package": cand.package,
                "compatibility_tier": tier, "pin_compatibility_pct": pin_pct, "pin_diff_notes": pin_notes,
                "vin_compatible": vin_ok, "limit_params_comparison": limit_cmp, "required_passive_changes": passive_changes,
                "cost_impact": {"board_qty": qty, "unit_delta_cny": unit_delta, "passive_bom_delta_per_board_cny": extra_passive_cny, "feeder_fee_delta_cny": feeder_delta, "total_batch_delta_cny": round(unit_delta * qty + feeder_delta, 2)},
                "engineering_note": cand.engineering_note,
            })
        if allow_live_lcsc and cards:
            _enrich_candidates_live_lcsc(cards, live_notes)
        tier_rank = {"PIN_TO_PIN_DROP_IN": 0, "PIN_COMPATIBLE_PASSIVE_RETUNE": 1, "NON_PIN_TO_PIN_REDESIGN": 2}
        cards.sort(key=lambda c: (0 if c["vin_compatible"] else 1, tier_rank.get(c["compatibility_tier"], 3), 0 if (c["limit_params_comparison"]["vin_range_v"]["candidate"][1] >= max(target_spec.vin_min_v + 0.5, 0.44 * target_spec.vin_max_v)) else 1, 0 if (prefer_domestic and c["is_domestic"]) else 1, 0 if (prefer_basic_library and c["part_class"] == "Basic Part") else 1, c["cost_impact"]["total_batch_delta_cny"]))
        return {
            "ok": True, "mode": "verified_xref_database",
            "target_part": {"query": effective_query, "designator": board_ctx.get("matched_designator") or designator, "mpn": target_spec.mpn, "lcsc_id": target_spec.lcsc_id, "manufacturer": target_spec.manufacturer, "is_domestic": target_spec.is_domestic, "part_class": target_spec.part_class, "package": target_spec.package, "family": target_spec.family, "unit_price_cny": target_spec.unit_price_cny, "vin_range_v": [target_spec.vin_min_v, target_spec.vin_max_v], "vref_v": target_spec.vref_v, "fsw_khz": target_spec.fsw_khz, "engineering_note": target_spec.engineering_note},
            "board_context": board_ctx, "candidates": cards, "bom_supply_chain_audit": bom_audit, "live_lookup_notes": live_notes,
        }

    target_comp = next((c for c in pcb_doc.components.values() if (c.designator or "").strip().upper() == str(board_ctx["matched_designator"]).upper()), None) if (pcb_doc is not None and board_ctx.get("matched_designator")) else None
    passive_res = _find_passive_alternatives(effective_query, target_comp, board_ctx, prefer_domestic=prefer_domestic, prefer_basic_library=prefer_basic_library, allow_non_pin_to_pin=allow_non_pin_to_pin, board_qty=qty)
    if passive_res is not None:
        if allow_live_lcsc and passive_res["candidates"]:
            _enrich_candidates_live_lcsc(passive_res["candidates"], live_notes)
        return {"ok": True, "mode": "passive_catalog_and_dc_bias_upgrade", "target_part": passive_res["target_summary"], "board_context": board_ctx, "candidates": passive_res["candidates"], "bom_supply_chain_audit": bom_audit, "live_lookup_notes": live_notes}

    live_cands: list[dict[str, Any]] = []
    if allow_live_lcsc:
        try:
            s_res = search_lcsc_components(keyword=effective_query, prefer_basic=prefer_basic_library, limit=8)
            for it in s_res.get("candidates") or []:
                it_cls = "Basic Part" if it.get("is_basic_part") else str(it.get("part_class") or "Extended Part")
                p_cny = round(float(it["price_cny"]), 4) if it.get("price_cny") is not None else round(float(it.get("price_usd") or 0.1) * USD_TO_CNY_REF, 4)
                f_delta = -EXTENDED_FEEDER_FEE_CNY if it_cls == "Basic Part" else 0.0
                live_cands.append({
                    "lcsc_id": str(it.get("lcsc_id") or ""), "mpn": str(it.get("mpn") or ""), "manufacturer": str(it.get("manufacturer") or ""),
                    "is_domestic": _is_domestic_manufacturer(str(it.get("manufacturer") or ""), str(it.get("mpn") or "")),
                    "part_class": it_cls, "stock": int(it.get("stock") or 0), "unit_price_cny": p_cny, "package": str(it.get("package") or ""),
                    "compatibility_tier": "NON_PIN_TO_PIN_REDESIGN", "pin_compatibility_pct": 0.0,
                    "pin_diff_notes": ["来自嘉立创实时库检索结果，请人工核对引脚定义与极限参数"], "vin_compatible": True,
                    "limit_params_comparison": {"overall_verdict": "TIGHTER_CHECK_MARGIN"}, "required_passive_changes": [],
                    "cost_impact": {"board_qty": qty, "unit_delta_cny": 0.0, "feeder_fee_delta_cny": f_delta, "total_batch_delta_cny": round(f_delta, 2)},
                })
        except (FileNotFoundError, RuntimeError, ValueError, OSError) as exc:
            live_notes.append(f"live search fallback({effective_query}): {exc}")
        try:
            if (prof := ingest_mcu_datasheet(effective_query, allow_live_lcsc=True, download_pdf=False)).datasheet_url:
                live_notes.append(f"Datasheet URL: {prof.datasheet_url}")
        except (FileNotFoundError, RuntimeError, ValueError, OSError) as exc:
            live_notes.append(f"ingest_mcu_datasheet({effective_query}): {exc}")

    return {
        "ok": bool(live_cands), "mode": "live_lcsc_fallback" if live_cands else "no_verified_match",
        "target_part": {"query": effective_query, "designator": board_ctx.get("matched_designator") or designator},
        "board_context": board_ctx, "candidates": live_cands, "bom_supply_chain_audit": bom_audit, "live_lookup_notes": live_notes,
    }
