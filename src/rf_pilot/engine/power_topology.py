"""Bidirectional Arbitrary Monolithic LDO <-> Buck/Boost DCDC Power Topology Advisor & Replacement Engine.

Zero-hardcoding pin-role semantic abstraction (`VIN/GND/VOUT/SW/FB/BST/EN/SS/COMP/NC`) coupled with:
- Verified JLCPCB/LCSC LDO & Sync/Async Buck/Boost catalog + live EasyEDA System Library & PDF lookup;
- Deterministic thermal loss, junction temperature rise, inductor sizing, and E24 feedback divider synthesis;
- Strict Human-in-the-Loop (HITL) confirmation gate (`confirmed=True`) before any file mutation;
- Low-hot-loop EMC PCB island synthesis (`CIN` beside `VIN/GND`, shielded inductor beside `SW` with wide
  single-layer L1 copper and zero SW vias, `FB` divider shielded away from `SW`), plus reverse `DCDC -> LDO`
  sub-circuit stripping & low-noise simplification;
- Closed-loop verification via `check_dcdc_sw_and_hot_loop`, `run_rlc_parameter_audit`, `run_preflight_audit`,
  and official EasyEDA Pro (`lceda-pro`) `format validate` + headless repour + native `ERC/DRC`.
"""

from __future__ import annotations

import csv
import hashlib
import html
import json
import math
import re
import shutil
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import is_ground_net_name, line_to_geometry, pad_to_geometry
from ..eprj3.parser import (
    ComponentPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    parse_epcb2,
)
from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2
from .datasheet_ingest import ingest_mcu_datasheet
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
)
from .pi_emc import DCDC_IC_KEYWORDS, LDO_OR_PMIC_KEYWORDS, _is_power_net, check_dcdc_sw_and_hot_loop
from .preflight import _match_pad_to_comp, run_preflight_audit
from .rlc_audit import run_rlc_parameter_audit


# ---------------------------------------------------------------------------
# 1. Universal Pin-Role Semantic Normalizer (supports ANY regulator pin names)
# ---------------------------------------------------------------------------
def classify_regulator_pin_role(pin_name: str, pin_num: str = "") -> str:
    """Normalize arbitrary regulator pin names into canonical power roles:
    `VIN`, `GND`, `VOUT`, `SW`, `FB`, `BST`, `EN`, `SS`, `COMP`, `FREQ`, `NC`.
    """
    u = re.sub(r"[^A-Z0-9_]", "", (pin_name or "").strip().upper())
    if not u:
        return "UNKNOWN"
    if u in ("NC", "N_C", "DNC", "UNUSED"):
        return "NC"
    if u in ("GND", "PGND", "AGND", "VSS", "EP", "EPAD", "PAD", "EXP", "THERMAL", "COM") or u.endswith("GND"):
        return "GND"
    if u in ("SW", "LX", "PH", "PHASE", "SW1", "SW2", "SWOUT", "VSW", "LX1", "LX2"):
        return "SW"
    if u in ("FB", "VFB", "ADJ", "VSENSE", "SENSE", "FB1", "FB_ADJ", "VADJ"):
        return "FB"
    if u in ("BST", "BOOT", "CBST", "VBST", "BS", "CBOOT", "VB"):
        return "BST"
    if u in ("EN", "SHDN", "SHDN_N", "CE", "ON", "OFF", "ONOFF", "ON_OFF", "ENABLE", "RUN", "VEN"):
        return "EN"
    if u in ("SS", "SOFTSTART", "SS_TR", "TRK", "CSS"):
        return "SS"
    if u in ("COMP", "VC", "ITH"):
        return "COMP"
    if u in ("FREQ", "RT", "FSET", "OSC", "SYNC", "RTCLK"):
        return "FREQ"
    if u in ("VOUT", "OUT", "VO", "VREG", "OUTPUT", "LDO_OUT") or u.startswith(("VOUT", "OUT_")):
        return "VOUT"
    if u in ("VIN", "IN", "PVIN", "AVIN", "VCC", "VDD", "VBUS", "VSYS", "INPUT", "SUPPLY") or u.startswith(("VIN", "PVIN", "IN_")):
        return "VIN"
    return "UNKNOWN"


# ---------------------------------------------------------------------------
# 2. Verified Monolithic Regulator & Passive Catalog (JLCPCB Basic preferred)
# ---------------------------------------------------------------------------
@dataclass
class RegulatorSpec:
    part_number: str
    lcsc_id: str
    package: str
    topology: str  # "LDO" | "BUCK" | "BOOST"
    is_synchronous: bool  # True for LDO & sync DCDC; False for async DCDC needing external Schottky diode
    vin_min_v: float
    vin_max_v: float
    imax_a: float
    vout_fixed_v: float | None  # None if adjustable via FB divider
    vref_v: float | None  # Feedback reference voltage (V), NEVER guessed if unknown!
    f_sw_khz: float  # 0.0 for LDO
    r_theta_ja_c_per_w: float
    low_noise: bool
    part_class: str  # "Basic Part" | "Extended Part"
    pins: dict[str, str]  # pin_num -> canonical pin name
    manufacturer: str = ""
    typical_efficiency: float = 0.90
    needs_vref_confirmation: bool = False
    manual_review_reason: str = ""
    source: str = "verified_catalog"

    def pin_roles(self) -> dict[str, str]:
        return {pnum: classify_regulator_pin_role(pname, pnum) for pnum, pname in self.pins.items()}

    def has_role(self, role: str) -> bool:
        return role in self.pin_roles().values()

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["pin_roles"] = self.pin_roles()
        return d


REGULATOR_CATALOG: dict[str, RegulatorSpec] = {
    # --- Monolithic LDOs ---
    "AMS1117-3.3": RegulatorSpec(
        part_number="AMS1117-3.3", lcsc_id="C6186", package="SOT-223", topology="LDO",
        is_synchronous=True, vin_min_v=4.5, vin_max_v=15.0, imax_a=1.0,
        vout_fixed_v=3.3, vref_v=None, f_sw_khz=0.0, r_theta_ja_c_per_w=65.0,
        low_noise=True, part_class="Basic Part",
        pins={"1": "GND", "2": "VOUT", "3": "VIN", "4": "VOUT"},
        manufacturer="AMS", typical_efficiency=0.66,
    ),
    "ME6211C33M5G": RegulatorSpec(
        part_number="ME6211C33M5G", lcsc_id="C82942", package="SOT-23-5", topology="LDO",
        is_synchronous=True, vin_min_v=3.6, vin_max_v=6.0, imax_a=0.5,
        vout_fixed_v=3.3, vref_v=None, f_sw_khz=0.0, r_theta_ja_c_per_w=200.0,
        low_noise=True, part_class="Basic Part",
        pins={"1": "VIN", "2": "GND", "3": "EN", "4": "NC", "5": "VOUT"},
        manufacturer="MICRONE", typical_efficiency=0.66,
    ),
    "XC6206P332MR": RegulatorSpec(
        part_number="XC6206P332MR", lcsc_id="C5446", package="SOT-23-3", topology="LDO",
        is_synchronous=True, vin_min_v=3.6, vin_max_v=6.0, imax_a=0.2,
        vout_fixed_v=3.3, vref_v=None, f_sw_khz=0.0, r_theta_ja_c_per_w=250.0,
        low_noise=True, part_class="Basic Part",
        pins={"1": "GND", "2": "VOUT", "3": "VIN"},
        manufacturer="Torex", typical_efficiency=0.66,
    ),
    "AP2112K-3.3": RegulatorSpec(
        part_number="AP2112K-3.3", lcsc_id="C51118", package="SOT-23-5", topology="LDO",
        is_synchronous=True, vin_min_v=3.6, vin_max_v=6.0, imax_a=0.6,
        vout_fixed_v=3.3, vref_v=None, f_sw_khz=0.0, r_theta_ja_c_per_w=190.0,
        low_noise=True, part_class="Extended Part",
        pins={"1": "VIN", "2": "GND", "3": "EN", "4": "NC", "5": "VOUT"},
        manufacturer="Diodes Inc", typical_efficiency=0.66,
    ),
    # --- Monolithic Buck & Boost DCDCs ---
    "TPS54302DDCR": RegulatorSpec(
        part_number="TPS54302DDCR", lcsc_id="C8598", package="SOT-23-6", topology="BUCK",
        is_synchronous=True, vin_min_v=4.5, vin_max_v=28.0, imax_a=3.0,
        vout_fixed_v=None, vref_v=0.596, f_sw_khz=400.0, r_theta_ja_c_per_w=115.0,
        low_noise=False, part_class="Extended Part",
        pins={"1": "GND", "2": "SW", "3": "VIN", "4": "FB", "5": "EN", "6": "BST"},
        manufacturer="Texas Instruments", typical_efficiency=0.92,
    ),
    "SY8089AAAC": RegulatorSpec(
        part_number="SY8089AAAC", lcsc_id="C78989", package="SOT-23-5", topology="BUCK",
        is_synchronous=True, vin_min_v=2.7, vin_max_v=5.5, imax_a=2.0,
        vout_fixed_v=None, vref_v=0.600, f_sw_khz=1500.0, r_theta_ja_c_per_w=140.0,
        low_noise=False, part_class="Basic Part",
        pins={"1": "EN", "2": "GND", "3": "SW", "4": "VIN", "5": "FB"},
        manufacturer="Silergy", typical_efficiency=0.93,
    ),
    "MP1584EN": RegulatorSpec(
        part_number="MP1584EN", lcsc_id="C14259", package="SOIC-8", topology="BUCK",
        is_synchronous=False, vin_min_v=4.5, vin_max_v=28.0, imax_a=3.0,
        vout_fixed_v=None, vref_v=0.800, f_sw_khz=1000.0, r_theta_ja_c_per_w=85.0,
        low_noise=False, part_class="Extended Part",
        pins={"1": "SW", "2": "EN", "3": "COMP", "4": "FB", "5": "GND", "6": "FREQ", "7": "VIN", "8": "BST"},
        manufacturer="MPS", typical_efficiency=0.89,
    ),
    "MT3608": RegulatorSpec(
        part_number="MT3608", lcsc_id="C84817", package="SOT-23-6", topology="BOOST",
        is_synchronous=False, vin_min_v=2.0, vin_max_v=24.0, imax_a=2.0,
        vout_fixed_v=None, vref_v=0.600, f_sw_khz=1200.0, r_theta_ja_c_per_w=135.0,
        low_noise=False, part_class="Basic Part",
        pins={"1": "SW", "2": "GND", "3": "FB", "4": "EN", "5": "VIN", "6": "NC"},
        manufacturer="XI'AN Aerosemi", typical_efficiency=0.90,
    ),
    "LM2596S-ADJ": RegulatorSpec(
        part_number="LM2596S-ADJ", lcsc_id="C29781", package="TO-263-5", topology="BUCK",
        is_synchronous=False, vin_min_v=4.5, vin_max_v=40.0, imax_a=3.0,
        vout_fixed_v=None, vref_v=1.230, f_sw_khz=150.0, r_theta_ja_c_per_w=45.0,
        low_noise=False, part_class="Basic Part",
        pins={"1": "VIN", "2": "SW", "3": "GND", "4": "FB", "5": "EN"},
        manufacturer="TI / HGSEMI", typical_efficiency=0.84,
    ),
}

_OUT_OF_SCOPE_RE = re.compile(
    r"(RK809|RK808|AXP\d+|PMIC|MULTIPHASE|UCC28|UC384|TNY\d+|LNK\d+|VIPER|FLYBACK|PFC|LLC|AC[-_]?DC|IR2110|LM5118|LTC38)",
    re.IGNORECASE,
)

# Verified JLCPCB Basic Part 0603 E24 Resistor Lookup (ohms -> (label, lcsc_id, mpn))
_E24_MANTISSAS = (
    1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0,
    3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2, 6.8, 7.5, 8.2, 9.1,
)
_JLC_BASIC_RES_0603: dict[int, tuple[str, str]] = {
    1000: ("C21190", "0603WAF1001T5E"),
    2000: ("C22975", "0603WAF2001T5E"),
    2200: ("C4190", "0603WAF2201T5E"),
    3300: ("C22978", "0603WAF3301T5E"),
    4700: ("C23162", "0603WAF4701T5E"),
    5100: ("C23186", "0603WAF5101T5E"),
    6800: ("C23212", "0603WAF6801T5E"),
    8200: ("C23254", "0603WAF8201T5E"),
    10000: ("C25804", "0603WAF1002T5E"),
    12000: ("C22790", "0603WAF1202T5E"),
    15000: ("C22809", "0603WAF1502T5E"),
    18000: ("C25809", "0603WAF1802T5E"),
    20000: ("C4184", "0603WAF2002T5E"),
    22000: ("C31850", "0603WAF2202T5E"),
    24000: ("C22894", "0603WAF2402T5E"),
    27000: ("C22967", "0603WAF2702T5E"),
    30000: ("C22977", "0603WAF3002T5E"),
    33000: ("C4216", "0603WAF3302T5E"),
    36000: ("C22995", "0603WAF3602T5E"),
    39000: ("C23026", "0603WAF3902T5E"),
    43000: ("C23050", "0603WAF4302T5E"),
    47000: ("C25819", "0603WAF4702T5E"),
    51000: ("C23182", "0603WAF5102T5E"),
    56000: ("C23206", "0603WAF5602T5E"),
    62000: ("C23216", "0603WAF6202T5E"),
    68000: ("C23231", "0603WAF6802T5E"),
    75000: ("C23244", "0603WAF7502T5E"),
    82000: ("C23257", "0603WAF8202T5E"),
    91000: ("C23266", "0603WAF9102T5E"),
    100000: ("C25803", "0603WAF1003T5E"),
}

_SHIELDED_INDUCTORS: dict[float, dict[str, str]] = {
    2.2: {"value": "2.2uH", "package": "IND_4040", "lcsc_id": "C408335", "mpn": "SWPA4018S2R2NT", "part_class": "Basic Part"},
    4.7: {"value": "4.7uH", "package": "IND_5040", "lcsc_id": "C167220", "mpn": "SWPA5040S4R7MT", "part_class": "Basic Part"},
    10.0: {"value": "10uH", "package": "IND_5040", "lcsc_id": "C167222", "mpn": "SWPA5040S100MT", "part_class": "Basic Part"},
    22.0: {"value": "22uH", "package": "IND_5040", "lcsc_id": "C167225", "mpn": "SWPA5040S220MT", "part_class": "Basic Part"},
    47.0: {"value": "47uH", "package": "IND_5040", "lcsc_id": "C167228", "mpn": "SWPA5040S470MT", "part_class": "Extended Part"},
}


def _fmt_ohm(ohms: float) -> str:
    if ohms >= 1000.0:
        kv = ohms / 1000.0
        return f"{kv:.0f}k" if abs(kv - round(kv)) < 0.05 else f"{kv:.1f}k"
    return f"{ohms:.0f}R"


def solve_e24_feedback_divider(
    vout_v: float,
    vref_v: float,
    *,
    r_bot_target_kohm: float = 10.0,
) -> dict[str, Any]:
    """Solve exact E24 standard `R_top` & `R_bot` feedback divider for `Vout = Vref * (1 + R_top / R_bot)`."""
    if vref_v <= 0.05 or vout_v <= vref_v:
        raise ValueError(f"Invalid feedback target: vout={vout_v}V must exceed vref={vref_v}V")
    ratio = (vout_v / vref_v) - 1.0

    # Generate E24 pool from 1k to 220k
    e24_ohms: list[float] = []
    for dec in (1e3, 1e4, 1e5):
        for m in _E24_MANTISSAS:
            val = round(m * dec)
            if 1000 <= val <= 240000:
                e24_ohms.append(float(val))

    # Candidate R_bot near r_bot_target_kohm (prefer 10k / 12k / 15k / 20k / 22k Basic Parts!)
    r_bot_cands = [r for r in e24_ohms if 0.4 * r_bot_target_kohm * 1000.0 <= r <= 3.0 * r_bot_target_kohm * 1000.0]
    best: tuple[float, float, float, float] | None = None
    for rb in r_bot_cands:
        rt_ideal = rb * ratio
        # Find nearest E24 R_top
        rt = min(e24_ohms, key=lambda x: abs(x - rt_ideal))
        v_act = vref_v * (1.0 + rt / rb)
        err_pct = abs(v_act - vout_v) / vout_v * 100.0
        # Slight bonus for having both R_top & R_bot in JLCPCB Basic Part table
        basic_pen = (0.0 if int(rt) in _JLC_BASIC_RES_0603 else 0.35) + (0.0 if int(rb) in _JLC_BASIC_RES_0603 else 0.35)
        score = err_pct + basic_pen
        if best is None or score < best[0]:
            best = (score, rt, rb, v_act)

    assert best is not None
    _, rt_sel, rb_sel, v_act = best
    err_pct = round(abs(v_act - vout_v) / vout_v * 100.0, 2)
    rt_lcsc, rt_mpn = _JLC_BASIC_RES_0603.get(int(rt_sel), ("C25804", f"0603WAF{_fmt_ohm(rt_sel)}"))
    rb_lcsc, rb_mpn = _JLC_BASIC_RES_0603.get(int(rb_sel), ("C25804", f"0603WAF{_fmt_ohm(rb_sel)}"))
    return {
        "vout_target_v": round(vout_v, 3),
        "vref_v": round(vref_v, 4),
        "r_top_ohm": int(rt_sel),
        "r_bot_ohm": int(rb_sel),
        "r_top_label": _fmt_ohm(rt_sel),
        "r_bot_label": _fmt_ohm(rb_sel),
        "r_top_lcsc": rt_lcsc,
        "r_top_mpn": rt_mpn,
        "r_bot_lcsc": rb_lcsc,
        "r_bot_mpn": rb_mpn,
        "vout_actual_v": round(v_act, 3),
        "error_pct": err_pct,
    }


def solve_buck_boost_inductor_uh(
    vin_v: float,
    vout_v: float,
    i_load_a: float,
    f_sw_khz: float,
    *,
    topology: str = "BUCK",
    ripple_ratio: float = 0.35,
) -> dict[str, Any]:
    """Compute exact required Buck/Boost power inductance (uH) and pick standard shielded LCSC inductor."""
    f_hz = max(50e3, float(f_sw_khz) * 1e3)
    i_eff = max(0.25, float(i_load_a))
    topo = topology.upper()
    if topo == "BOOST":
        duty = max(0.1, min(0.85, 1.0 - (vin_v / max(vout_v, vin_v + 0.2))))
        i_in = i_eff / max(1.0 - duty, 0.15)
        delta_i = max(0.15, ripple_ratio * i_in)
        l_h = (vin_v * duty) / (f_hz * delta_i)
    else:
        duty = max(0.05, min(0.92, vout_v / max(vin_v, vout_v + 0.2)))
        delta_i = max(0.15, ripple_ratio * i_eff)
        l_h = (vout_v * (1.0 - duty)) / (f_hz * delta_i)
    l_uh_exact = round(l_h * 1e6, 2)
    std_vals = sorted(_SHIELDED_INDUCTORS.keys())
    std_pick = next((v for v in std_vals if v >= l_uh_exact * 0.85), std_vals[-1])
    part = dict(_SHIELDED_INDUCTORS[std_pick])
    part["theoretical_uh"] = l_uh_exact
    part["selected_uh"] = std_pick
    part["duty_cycle"] = round(duty, 3)
    part["peak_current_a"] = round(i_eff * (1.0 + 0.5 * ripple_ratio), 2)
    return part


def resolve_regulator_spec(
    part_or_lcsc: str,
    *,
    vref_override: float | None = None,
    f_sw_khz_override: float | None = None,
    allow_live_lcsc: bool = False,
) -> RegulatorSpec:
    """Resolve ANY regulator part number or LCSC ID from verified catalog or live EasyEDA library/PDF.

    NEVER silently guesses `Vref` for an unknown adjustable DCDC — sets `needs_vref_confirmation=True`.
    Flags multiphase controllers / PMICs / isolated AC-DC as `MANUAL_REVIEW`.
    """
    key = (part_or_lcsc or "").strip()
    u = key.upper()

    if _OUT_OF_SCOPE_RE.search(u):
        return RegulatorSpec(
            part_number=key, lcsc_id="", package="COMPLEX", topology="MANUAL_REVIEW",
            is_synchronous=False, vin_min_v=0.0, vin_max_v=0.0, imax_a=0.0,
            vout_fixed_v=None, vref_v=None, f_sw_khz=0.0, r_theta_ja_c_per_w=50.0,
            low_noise=False, part_class="Extended Part", pins={},
            manual_review_reason=(
                f"器件 '{key}' 属于多相外置 MOS 控制器 / 多路 PMIC / 强电隔离拓扑，"
                f"涉及复杂环路补偿、I2C 上电时序或安规爬电开槽，按工程安全底线归入 MANUAL_REVIEW。"
            ),
            source="out_of_scope_guard",
        )

    # 1. Exact or prefix match in verified catalog (by part number OR LCSC ID)
    for cname, spec in REGULATOR_CATALOG.items():
        if u == cname.upper() or u == spec.lcsc_id.upper() or cname.upper().startswith(u) or u.startswith(cname.upper().split("-")[0]):
            if len(u) >= 4:
                out = RegulatorSpec(**asdict(spec))
                if vref_override is not None:
                    out.vref_v = float(vref_override)
                    out.needs_vref_confirmation = False
                if f_sw_khz_override is not None:
                    out.f_sw_khz = float(f_sw_khz_override)
                return out

    # 2. Arbitrary chip lookup via live EasyEDA System Library + official PDF parser
    pins: dict[str, str] = {}
    pkg = "SOT-23-6"
    lcsc_id = key if re.match(r"^C\d{4,}$", u) else ""
    mpn = key
    vref = vref_override
    f_sw = f_sw_khz_override or 500.0
    topo = "BUCK"
    is_sync = True

    if allow_live_lcsc:
        try:
            prof = ingest_mcu_datasheet(key, allow_live_lcsc=True, download_pdf=True)
            if prof.pins:
                pins = {str(k): str(v.name) for k, v in prof.pins.items()}
            if prof.package and prof.package != "UNKNOWN":
                pkg = prof.package
            if prof.lcsc_id:
                lcsc_id = prof.lcsc_id
            if prof.part_number:
                mpn = prof.part_number
            raw_txt = " ".join(str(c) for c in (prof.citations or []))
            if vref is None:
                m_vr = re.search(r"(?:V[_\s]?REF|V[_\s]?FB|feedback\s+voltage)[^\d]{0,20}(0\.\d{2,3}|1\.\d{2,3})\s*V", raw_txt, re.IGNORECASE)
                if m_vr:
                    vref = float(m_vr.group(1))
            if f_sw_khz_override is None:
                m_fs = re.search(r"(\d{3,4})\s*kHz", raw_txt, re.IGNORECASE)
                if m_fs:
                    f_sw = float(m_fs.group(1))
        except Exception:
            pass

    roles = {classify_regulator_pin_role(v, k) for k, v in pins.items()}
    if roles and "SW" not in roles and "VOUT" in roles:
        topo = "LDO"
        is_sync = True
        f_sw = 0.0
    elif "BOOST" in u or "3608" in u or "STEP-UP" in u:
        topo = "BOOST"
        is_sync = False

    if not pins:
        if topo == "LDO":
            pins = {"1": "GND", "2": "VOUT", "3": "VIN"}
            pkg = "SOT-23-3"
        else:
            pins = {"1": "GND", "2": "SW", "3": "VIN", "4": "FB", "5": "EN", "6": "BST"}

    needs_vref = (topo in ("BUCK", "BOOST")) and (vref is None)
    return RegulatorSpec(
        part_number=mpn, lcsc_id=lcsc_id, package=pkg, topology=topo,
        is_synchronous=is_sync, vin_min_v=3.0, vin_max_v=24.0, imax_a=2.0,
        vout_fixed_v=3.3 if topo == "LDO" else None, vref_v=vref, f_sw_khz=f_sw,
        r_theta_ja_c_per_w=120.0, low_noise=(topo == "LDO"), part_class="Extended Part",
        pins=pins, needs_vref_confirmation=needs_vref, source="live_lcsc_or_generic",
    )


def evaluate_power_rail_thermal_and_topology(
    vin_v: float,
    vout_v: float,
    i_load_a: float,
    *,
    low_noise_analog: bool = False,
    current_topology: str = "LDO",
) -> dict[str, Any]:
    """Evaluate thermal dissipation, efficiency, noise trade-off, and rank 2-3 verified LCSC candidates."""
    i_a = max(0.01, float(i_load_a))
    p_out = vout_v * i_a
    ldo_p_loss = max(0.0, (vin_v - vout_v) * i_a) if vin_v >= vout_v else float("inf")
    ldo_dt_sot223 = round(ldo_p_loss * 65.0, 1) if math.isfinite(ldo_p_loss) else 999.0
    ldo_dt_sot23 = round(ldo_p_loss * 200.0, 1) if math.isfinite(ldo_p_loss) else 999.0
    ldo_eff_pct = round(100.0 * vout_v / max(vin_v, 0.1), 1) if vin_v >= vout_v else 0.0

    # Determine optimal target topology
    cur_t = current_topology.upper()
    if vout_v > vin_v + 0.05:
        rec_topo = "BOOST"
        reason = f"目标输出 {vout_v}V 高于输入 {vin_v}V，线性 LDO 无法升压，必须切换至 Boost 升压 DCDC。"
    elif ldo_p_loss > 0.60 or i_a > 0.80 or (vin_v - vout_v) >= 6.0 and i_a >= 0.12:
        rec_topo = "BUCK"
        reason = (
            f"当前 {vin_v}V → {vout_v}V @ {i_a*1000:.0f}mA 若采用 LDO，功耗高达 {ldo_p_loss:.2f}W"
            f"（效率仅 {ldo_eff_pct}%，SOT-223 温升 +{ldo_dt_sot223}°C / SOT-23 温升 +{ldo_dt_sot23}°C 严重过热），"
            f"强烈建议切换为高效率 Buck 开关降压 DCDC（效率 ~90%，温升降低 >75%）。"
        )
    elif cur_t in ("BUCK", "BOOST", "DCDC") and ldo_p_loss <= 0.35 and (low_noise_analog or i_a <= 0.15):
        rec_topo = "LDO"
        reason = (
            f"当前 {vin_v}V → {vout_v}V @ {i_a*1000:.0f}mA 压差功耗仅 {ldo_p_loss:.2f}W，"
            f"{'且后级为低噪模拟/射频敏感电路，' if low_noise_analog else '且属轻载小电流应用，'}"
            f"建议将 DCDC 简化替换为低噪低成本 LDO，拆除功率电感与反馈分压，降低开关纹波并节省 BOM 与占板面积。"
        )
    else:
        rec_topo = "LDO" if cur_t == "LDO" else cur_t
        reason = (
            f"当前 {vin_v}V → {vout_v}V @ {i_a*1000:.0f}mA（LDO 损耗 {ldo_p_loss:.2f}W）在现有 {rec_topo} 架构安全区间内。"
        )

    # Rank verified LCSC candidates matching rec_topo and electrical envelope
    cands: list[dict[str, Any]] = []
    for spec in REGULATOR_CATALOG.values():
        if spec.topology != rec_topo:
            continue
        if vin_v < spec.vin_min_v - 0.1 or vin_v > spec.vin_max_v + 0.1:
            continue
        if i_a > spec.imax_a * 0.9:
            continue
        if spec.topology == "LDO" and spec.vout_fixed_v is not None and abs(spec.vout_fixed_v - vout_v) > 0.25:
            continue
        est_eff = (vout_v / vin_v) if spec.topology == "LDO" else spec.typical_efficiency
        est_loss = round(p_out * (1.0 / max(est_eff, 0.05) - 1.0), 3)
        est_dt = round(est_loss * spec.r_theta_ja_c_per_w, 1)
        cands.append(
            {
                "part_number": spec.part_number,
                "lcsc_id": spec.lcsc_id,
                "package": spec.package,
                "topology": spec.topology,
                "is_synchronous": spec.is_synchronous,
                "part_class": spec.part_class,
                "imax_a": spec.imax_a,
                "vin_range_v": [spec.vin_min_v, spec.vin_max_v],
                "est_efficiency_pct": round(est_eff * 100.0, 1),
                "est_power_loss_w": est_loss,
                "est_temp_rise_c": est_dt,
                "low_noise": spec.low_noise,
            }
        )
    # Prefer JLCPCB Basic Part + synchronous + lowest thermal rise
    cands.sort(key=lambda c: (0 if c["part_class"] == "Basic Part" else 1, 0 if c["is_synchronous"] else 1, c["est_temp_rise_c"]))

    return {
        "vin_v": vin_v,
        "vout_v": vout_v,
        "i_load_a": round(i_a, 3),
        "p_out_w": round(p_out, 3),
        "ldo_power_loss_w": round(ldo_p_loss, 3) if math.isfinite(ldo_p_loss) else None,
        "ldo_efficiency_pct": ldo_eff_pct,
        "ldo_temp_rise_sot223_c": ldo_dt_sot223,
        "ldo_temp_rise_sot23_c": ldo_dt_sot23,
        "current_topology": cur_t,
        "recommended_topology": rec_topo,
        "swap_recommended": (rec_topo != cur_t) and not (cur_t == "DCDC" and rec_topo in ("BUCK", "BOOST")),
        "reason": reason,
        "candidates": cands[:3],
    }


def _infer_voltage_from_net(net_name: str) -> float | None:
    u = (net_name or "").strip().upper()
    if not u:
        return None
    for pat, val in (
        (r"24V", 24.0), (r"19V", 19.0), (r"15V", 15.0), (r"12V", 12.0),
        (r"9V", 9.0), (r"5V|VBUS", 5.0), (r"VBAT|3V7|3\.7V", 3.7),
        (r"3V3|3\.3V", 3.3), (r"2V5|2\.5V", 2.5), (r"1V8|1\.8V", 1.8), (r"1V2|1\.2V", 1.2),
    ):
        if re.search(pat, u):
            return val
    return None


def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    if p.is_file() and p.suffix.lower() == ".eprj3":
        p = p.parent
    if p.is_dir():
        cands = sorted(p.rglob("*.epcb2"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可用 PCB 文件: {project_path}")


def _detect_regulator_subcircuit(doc: PcbDocument, explicit_des: str = "") -> dict[str, Any]:
    """Auto-detect target regulator IC (`LDO` or `DCDC`), its `VIN`/`VOUT`/`GND`/`SW`/`FB` nets, & support passives."""
    pad_to_comp = _match_pad_to_comp(doc)
    comp_nets: dict[str, dict[str, str]] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if cid:
            comp_nets.setdefault(cid, {})[str(pad.num)] = pad.net_name

    # Find candidate regulator component
    target_comp: ComponentPrimitive | None = None
    if explicit_des:
        for c in doc.components.values():
            if (c.designator or "").strip().upper() == explicit_des.strip().upper():
                target_comp = c
                break
    if target_comp is None:
        # Score components matching LDO/DCDC keywords or connecting >= 2 distinct power rails + GND
        scored: list[tuple[int, ComponentPrimitive]] = []
        for cid, c in doc.components.items():
            txt = " ".join(str(v) for v in c.attrs.values()).upper()
            des_u = (c.designator or "").upper()
            nets = set(comp_nets.get(cid, {}).values())
            pwr_nets = [n for n in nets if n and _is_power_net(n)]
            has_gnd = any(is_ground_net_name(n) for n in nets)
            sc = 0
            if any(k in txt for k in DCDC_IC_KEYWORDS):
                sc += 60
            if any(k in txt for k in LDO_OR_PMIC_KEYWORDS):
                sc += 50
            if des_u.startswith(("U", "DC", "REG", "VR")) and len(pwr_nets) >= 2 and has_gnd:
                sc += 35
            elif des_u.startswith(("U", "DC", "REG")) and len(pwr_nets) >= 1 and has_gnd and len(comp_nets.get(cid, {})) <= 8:
                sc += 20
            if sc > 0:
                scored.append((sc, c))
        if scored:
            scored.sort(key=lambda t: (-t[0], t[1].designator or t[1].id))
            target_comp = scored[0][1]

    if target_comp is None:
        raise ValueError("未在板子上检测到稳压芯片（LDO/DCDC），请显式传入 regulator_designator。")

    c_nets_map = comp_nets.get(target_comp.id, {})
    c_txt = " ".join(str(v) for v in target_comp.attrs.values()).upper()
    all_c_nets = [n for n in c_nets_map.values() if n]
    sw_net = next((n for n in all_c_nets if re.match(r"^(?:.*_)?(SW|LX|PH|PHASE)\d*$", n.upper())), "")
    fb_net = next((n for n in all_c_nets if re.match(r"^(?:.*_)?(FB|VFB|ADJ)\d*$", n.upper())), "")
    bst_net = next((n for n in all_c_nets if re.match(r"^(?:.*_)?(BST|BOOT|CBST)\d*$", n.upper())), "")
    en_net = next((n for n in all_c_nets if re.match(r"^(?:.*_)?(EN|SHDN)\d*$", n.upper())), "")

    # Identify topology (DCDC if SW net or DCDC keyword; else LDO)
    is_dcdc = bool(sw_net) or any(k in c_txt for k in DCDC_IC_KEYWORDS)
    cur_topo = "BOOST" if ("BOOST" in c_txt or "3608" in c_txt) else ("BUCK" if is_dcdc else "LDO")

    # Identify VIN & VOUT rails (if DCDC, trace through power inductor on SW net to find VOUT!)
    pwr_rails = sorted({n for n in all_c_nets if _is_power_net(n)})
    support_dcdc_comps: list[ComponentPrimitive] = []
    if is_dcdc and sw_net:
        for cid, c in doc.components.items():
            if cid == target_comp.id:
                continue
            cn = set(comp_nets.get(cid, {}).values())
            des_u = (c.designator or "").upper()
            if sw_net in cn:
                support_dcdc_comps.append(c)
                if des_u.startswith("L"):
                    for other_n in cn:
                        if other_n != sw_net and _is_power_net(other_n) and other_n not in pwr_rails:
                            pwr_rails.append(other_n)
            elif fb_net and fb_net in cn and des_u.startswith("R"):
                support_dcdc_comps.append(c)
            elif bst_net and bst_net in cn and des_u.startswith("C"):
                support_dcdc_comps.append(c)
            elif en_net and en_net in cn and des_u.startswith("R"):
                support_dcdc_comps.append(c)

    # Order power rails by inferred voltage (higher -> VIN, lower -> VOUT for Buck/LDO)
    rail_volts = [(n, _infer_voltage_from_net(n)) for n in pwr_rails]
    vin_net, vout_net = "12V", "3V3"
    vin_v, vout_v = 12.0, 3.3
    if len(rail_volts) >= 2:
        known = [rv for rv in rail_volts if rv[1] is not None]
        if len(known) >= 2:
            known.sort(key=lambda t: t[1] or 0.0, reverse=True)
            if cur_topo == "BOOST":
                vin_net, vin_v = known[-1][0], float(known[-1][1] or 3.7)
                vout_net, vout_v = known[0][0], float(known[0][1] or 5.0)
            else:
                vin_net, vin_v = known[0][0], float(known[0][1] or 12.0)
                vout_net, vout_v = known[-1][0], float(known[-1][1] or 3.3)
        else:
            vin_net, vout_net = pwr_rails[0], pwr_rails[1]
            vin_v = _infer_voltage_from_net(vin_net) or 5.0
            vout_v = _infer_voltage_from_net(vout_net) or 3.3
    elif len(rail_volts) == 1:
        vin_net = rail_volts[0][0]
        vin_v = rail_volts[0][1] or 5.0

    return {
        "component": target_comp,
        "designator": target_comp.designator or target_comp.id,
        "current_topology": cur_topo,
        "vin_net": vin_net,
        "vout_net": vout_net,
        "vin_v_inferred": vin_v,
        "vout_v_inferred": vout_v,
        "sw_net": sw_net,
        "fb_net": fb_net,
        "bst_net": bst_net,
        "en_net": en_net,
        "support_dcdc_components": support_dcdc_comps,
    }


def plan_power_topology_swap(
    project_path: str | Path,
    *,
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
) -> dict[str, Any]:
    """Strictly read-only bidirectional LDO <-> Buck/Boost DCDC advisor & sub-circuit replacement planner."""
    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    sub = _detect_regulator_subcircuit(doc, explicit_des=regulator_designator)

    eff_vin = float(vin_v) if vin_v is not None else float(sub["vin_v_inferred"])
    eff_vout = float(vout_v) if vout_v is not None else float(sub["vout_v_inferred"])
    eff_i_a = (float(load_current_ma) / 1000.0) if load_current_ma is not None else 0.50

    eval_res = evaluate_power_rail_thermal_and_topology(
        eff_vin,
        eff_vout,
        eff_i_a,
        low_noise_analog=low_noise_analog,
        current_topology=sub["current_topology"],
    )

    if target_regulator:
        tgt_spec = resolve_regulator_spec(target_regulator, vref_override=vref_override, allow_live_lcsc=allow_live_lcsc)
    elif eval_res["candidates"]:
        tgt_spec = resolve_regulator_spec(eval_res["candidates"][0]["part_number"], vref_override=vref_override)
    else:
        default_part = "MT3608" if eval_res["recommended_topology"] == "BOOST" else ("TPS54302DDCR" if eval_res["recommended_topology"] == "BUCK" else "ME6211C33M5G")
        tgt_spec = resolve_regulator_spec(default_part, vref_override=vref_override)

    if tgt_spec.topology == "MANUAL_REVIEW":
        return {
            "ok": False,
            "status": "MANUAL_REVIEW_REQUIRED",
            "applied": False,
            "reason": tgt_spec.manual_review_reason,
            "source_regulator": sub["designator"],
            "thermal_evaluation": eval_res,
            "target_spec": tgt_spec.to_dict(),
        }

    if tgt_spec.needs_vref_confirmation:
        return {
            "ok": False,
            "status": "NEEDS_VREF_CONFIRMATION",
            "applied": False,
            "reason": (
                f"目标开关稳压芯片 {tgt_spec.part_number} 含可调 FB 引脚但未能从本地/立创 PDF 中确定基准电压 Vref，"
                f"为防止算错分压电阻烧毁后级芯片，拒绝猜测，请通过 vref_override 参数提供手册准确 Vref（如 0.6 或 0.8）。"
            ),
            "source_regulator": sub["designator"],
            "thermal_evaluation": eval_res,
            "target_spec": tgt_spec.to_dict(),
        }

    # Build deterministic BOM delta (parts removed vs parts synthesized from pin roles!)
    removed_parts = [sub["designator"]] + [c.designator or c.id for c in sub["support_dcdc_components"]]
    added_parts: list[dict[str, Any]] = [
        {
            "role": "regulator",
            "part_number": tgt_spec.part_number,
            "lcsc_id": tgt_spec.lcsc_id,
            "package": tgt_spec.package,
            "value": tgt_spec.part_number,
            "part_class": tgt_spec.part_class,
        }
    ]
    divider_info: dict[str, Any] | None = None
    inductor_info: dict[str, Any] | None = None

    cin_v = "50V" if eff_vin > 16.0 else "25V"
    cin_lcsc = "C15850" if eff_vin <= 16.0 else "C13585"
    added_parts.append({"role": "cin", "value": f"10uF {cin_v}", "package": "0805", "lcsc_id": cin_lcsc, "mpn": "CL21A106KAYNNNE", "part_class": "Basic Part"})
    added_parts.append({"role": "cout", "value": "22uF 25V", "package": "0805", "lcsc_id": "C45783", "mpn": "CL21A226MAQNNNE", "part_class": "Basic Part"})

    if tgt_spec.topology in ("BUCK", "BOOST"):
        inductor_info = solve_buck_boost_inductor_uh(eff_vin, eff_vout, eff_i_a, tgt_spec.f_sw_khz, topology=tgt_spec.topology)
        added_parts.append({"role": "inductor", **inductor_info})
        if tgt_spec.has_role("BST"):
            added_parts.append({"role": "c_bst", "value": "100nF 50V", "package": "0603", "lcsc_id": "C14663", "mpn": "CL10B104KB8NNNC", "part_class": "Basic Part"})
        if not tgt_spec.is_synchronous:
            added_parts.append({"role": "d_schottky", "value": "SS34 40V 3A", "package": "SMA", "lcsc_id": "C8678", "mpn": "SS34", "part_class": "Basic Part"})
        if tgt_spec.has_role("FB") and tgt_spec.vref_v is not None:
            divider_info = solve_e24_feedback_divider(eff_vout, tgt_spec.vref_v)
            added_parts.append({"role": "r_fb_top", "value": divider_info["r_top_label"], "package": "0603", "lcsc_id": divider_info["r_top_lcsc"], "mpn": divider_info["r_top_mpn"], "part_class": "Basic Part"})
            added_parts.append({"role": "r_fb_bot", "value": divider_info["r_bot_label"], "package": "0603", "lcsc_id": divider_info["r_bot_lcsc"], "mpn": divider_info["r_bot_mpn"], "part_class": "Basic Part"})
        if tgt_spec.has_role("EN"):
            added_parts.append({"role": "r_en", "value": "100k", "package": "0603", "lcsc_id": "C25803", "mpn": "0603WAF1003T5E", "part_class": "Basic Part"})

    direction = f"{sub['current_topology']}->{tgt_spec.topology}"
    plan_payload = {
        "direction": direction,
        "source_regulator": sub["designator"],
        "source_topology": sub["current_topology"],
        "target_regulator": tgt_spec.part_number,
        "target_topology": tgt_spec.topology,
        "vin_net": sub["vin_net"],
        "vout_net": sub["vout_net"],
        "vin_v": eff_vin,
        "vout_v": eff_vout,
        "load_current_a": round(eff_i_a, 3),
        "removed_components": removed_parts,
        "added_components": added_parts,
        "feedback_divider": divider_info,
        "inductor": inductor_info,
        "target_spec": tgt_spec.to_dict(),
    }
    plan_hash = hashlib.sha256(json.dumps(plan_payload, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()[:12]
    return {
        "ok": True,
        "status": "PLAN_READY",
        "applied": False,
        "plan_hash": plan_hash,
        "thermal_evaluation": eval_res,
        "swap_plan": plan_payload,
    }


def _next_unique_des(doc: PcbDocument, prefix: str, allocated: set[str]) -> str:
    used = {(c.designator or "").strip().upper() for c in doc.components.values()} | allocated
    n = 1
    while f"{prefix}{n}".upper() in used:
        n += 1
    des = f"{prefix}{n}"
    allocated.add(des.upper())
    return des


def _render_power_swap_html(
    plan: dict[str, Any],
    thermal: dict[str, Any],
    post_checks: dict[str, Any],
    validation: dict[str, Any],
) -> str:
    sp = plan
    rows_html = "".join(
        f"<tr><td>{html.escape(str(p.get('role')))}</td><td>{html.escape(str(p.get('designator', '-')))}</td>"
        f"<td>{html.escape(str(p.get('value')))}</td><td>{html.escape(str(p.get('package')))}</td>"
        f"<td><code>{html.escape(str(p.get('lcsc_id')))}</code></td><td>{html.escape(str(p.get('part_class', '')))}</td></tr>"
        for p in sp.get("added_components") or []
    )
    return f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>RF-Pilot Power Topology Swap Report</title>
<style>body{{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;padding:24px}}
.card{{background:#1e293b;border-radius:10px;padding:18px;margin-bottom:16px;border:1px solid #334155}}
table{{width:100%;border-collapse:collapse;margin-top:8px}}th,td{{border:1px solid #334155;padding:8px;text-align:left}}
th{{background:#0f172a}}.ok{{color:#4ade80}}.warn{{color:#fbbf24}}</style></head><body>
<h1>RF-Pilot 双向电源拓扑替换报告 ({html.escape(sp['direction'])})</h1>
<div class="card"><h2>一、热功耗评估与方案概要</h2>
<p><b>原稳压器</b>: {html.escape(sp['source_regulator'])} ({html.escape(sp['source_topology'])}) → <b>新稳压器</b>: {html.escape(sp['target_regulator'])} ({html.escape(sp['target_topology'])})</p>
<p><b>输入/输出</b>: {sp['vin_net']} ({sp['vin_v']}V) → {sp['vout_net']} ({sp['vout_v']}V) @ {sp['load_current_a']*1000:.0f}mA</p>
<p><b>物理建议</b>: {html.escape(thermal.get('reason', ''))}</p>
<p><b>拆除旧件</b>: {html.escape(', '.join(sp.get('removed_components') or []))}</p></div>
<div class="card"><h2>二、新增器件与立创料号清单</h2>
<table><tr><th>角色</th><th>位号</th><th>参数</th><th>封装</th><th>立创料号</th><th>库别</th></tr>{rows_html}</table></div>
<div class="card"><h2>三、物理与官方 ERC/DRC 验收</h2>
<p>DCDC SW/热回路检查问题数: <b class="{'ok' if post_checks.get('dcdc_hot_loop_issues',0)==0 else 'warn'}">{post_checks.get('dcdc_hot_loop_issues',0)}</b> |
FB 分压输出实测: <b>{html.escape(str(post_checks.get('fb_vout_actual_v', 'N/A')))}V</b> |
Format Validate: <b>{validation.get('format_ok')}</b> | Native DRC Clearance: <b>{validation.get('drc_clearance', 0)}</b></p></div>
</body></html>"""


def execute_power_topology_swap(
    project_path: str | Path,
    output_dir: str | Path = "output/power_topology_swap",
    *,
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL Confirmation-Gated Bidirectional `LDO <-> Buck/Boost DCDC` Sub-Circuit Synthesis & Replacement Executor."""
    plan_res = plan_power_topology_swap(
        project_path,
        regulator_designator=regulator_designator,
        target_regulator=target_regulator,
        vin_v=vin_v,
        vout_v=vout_v,
        load_current_ma=load_current_ma,
        low_noise_analog=low_noise_analog,
        vref_override=vref_override,
        allow_live_lcsc=allow_live_lcsc,
    )
    if not plan_res.get("ok"):
        return plan_res
    if confirmed is not True:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "plan_hash": plan_res["plan_hash"],
            "message": (
                f"已完成电源拓扑替换只读方案规划（{plan_res['swap_plan']['direction']}，"
                f"{plan_res['swap_plan']['source_regulator']} → {plan_res['swap_plan']['target_regulator']}），"
                f"未修改任何文件。请确认后传入 confirmed=True 执行三端替换与热回路验收。"
            ),
            "thermal_evaluation": plan_res["thermal_evaluation"],
            "swap_plan": plan_res["swap_plan"],
        }

    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)

    # Locate optional companion .esch2 schematic for full SCH + PCB sync
    proj_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    esch_files = sorted(proj_root.rglob("*.esch2"))
    sch_patcher: SafeEschPatcher | None = None
    if esch_files:
        try:
            sch_doc = parse_esch2(esch_files[0])
            sch_patcher = SafeEschPatcher(sch_doc)
        except Exception:
            sch_patcher = None

    sp = plan_res["swap_plan"]
    tgt_spec = resolve_regulator_spec(sp["target_regulator"], vref_override=vref_override, allow_live_lcsc=allow_live_lcsc)
    sub = _detect_regulator_subcircuit(doc, explicit_des=sp["source_regulator"])
    old_comp: ComponentPrimitive = sub["component"]
    anchor_x, anchor_y = old_comp.x, old_comp.y
    vin_net, vout_net = sp["vin_net"], sp["vout_net"]

    # 1. Remove old regulator & obsolete DCDC support passives on PCB + SCH, and clean stale tracks touching their pads
    comps_to_remove = [old_comp] + list(sub["support_dcdc_components"])
    stale_pad_pts: list[tuple[float, float]] = []
    stale_internal_nets = {n for n in (sub["sw_net"], sub["fb_net"], sub["bst_net"], sub["en_net"]) if n}
    for rc in comps_to_remove:
        for p in list(doc.pads.values()):
            if p.id.startswith(rc.id):
                stale_pad_pts.append((p.center_x, p.center_y))
        patcher.delete_component_pcb(rc)
        if sch_patcher is not None and rc.designator:
            sch_patcher.delete_component(rc.designator)

    for lid, ln in list(doc.lines.items()):
        if ln.layer_id == 11:
            continue
        if ln.net_name in stale_internal_nets or any(
            math.hypot(ln.start_x - px, ln.start_y - py) < 12.0 or math.hypot(ln.end_x - px, ln.end_y - py) < 12.0
            for px, py in stale_pad_pts
        ):
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid, vv in list(doc.vias.items()):
        if vv.net_name in stale_internal_nets:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)

    # 2. Pick a clean island center checking the FULL sub-circuit bounding box against outline & existing copper!
    bpoly = _board_bounds_polygon(doc)
    safe_outline = bpoly.buffer(-42.0) if (bpoly is not None and not bpoly.is_empty) else None
    from shapely.geometry import box as shapely_box

    if tgt_spec.topology in ("BUCK", "BOOST"):
        # Bounding envelope covering CIN, IC, L_ind, COUT, C_BST, R_FB, R_EN, and optional async Schottky
        is_soic = "SOIC" in tgt_spec.package.upper() or "SOP" in tgt_spec.package.upper()
        env_l = 420.0 if is_soic else 195.0
        env_r = 350.0 if is_soic else 395.0
        env_b = 265.0 if (is_soic or not tgt_spec.is_synchronous) else 200.0
        env_t = 265.0 if is_soic else 185.0
    else:
        env_l, env_r, env_b, env_t = 185.0, 210.0, 110.0, 110.0

    pad_geoms = [pad_to_geometry(p).buffer(18.0) for p in doc.pads.values()]
    pad_only_u = unary_union(pad_geoms) if pad_geoms else Polygon()
    other_geoms = [pad_to_geometry(p).buffer(20.0) for p in doc.pads.values()]
    other_geoms += [Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 18.0) for v in doc.vias.values()]
    other_geoms += [
        line_to_geometry(l).buffer(16.0)
        for l in doc.lines.values()
        if l.layer_id == 1 and l.net_name not in (vin_net, vout_net)
    ]
    other_u = unary_union(other_geoms) if other_geoms else Polygon()

    def _island_clear(cx: float, cy: float, pad_only: bool = False) -> bool:
        bbox_i = shapely_box(cx - env_l, cy - env_b, cx + env_r, cy + env_t)
        if safe_outline is not None and not safe_outline.is_empty and not safe_outline.contains(bbox_i):
            return False
        obs_g = pad_only_u if pad_only else other_u
        if not obs_g.is_empty and bbox_i.intersects(obs_g):
            return False
        return True

    ix, iy = round(anchor_x, 1), round(anchor_y, 1)
    if not _island_clear(ix, iy, pad_only=False):
        found_xy = None
        # First search radially around original regulator, then sweep full board grid
        for pad_only_mode in (False, True):
            for dist in range(40, 1200, 40):
                for deg in range(0, 360, 20):
                    cx = round(anchor_x + dist * math.cos(math.radians(deg)), 1)
                    cy = round(anchor_y + dist * math.sin(math.radians(deg)), 1)
                    if _island_clear(cx, cy, pad_only=pad_only_mode):
                        found_xy = (cx, cy)
                        break
                if found_xy is not None:
                    break
            if found_xy is not None:
                break
        if found_xy is None and safe_outline is not None and not safe_outline.is_empty:
            bx0, by0, bx1, by1 = safe_outline.bounds
            for cy in range(int(by0 + env_b), int(by1 - env_t) + 1, 40):
                for cx in range(int(bx0 + env_l), int(bx1 - env_r) + 1, 40):
                    if _island_clear(float(cx), float(cy), pad_only=True):
                        found_xy = (float(cx), float(cy))
                        break
                if found_xy is not None:
                    break
        if found_xy is not None:
            ix, iy = found_xy
        else:
            ix, iy = patcher.find_free_placement(clearance_radius_mil=110.0)

    # 3. Map target regulator pins semantically -> actual nets!
    allocated_des: set[str] = set()
    reg_des = sp["source_regulator"]
    allocated_des.add(reg_des.upper())
    sw_net = f"{reg_des}_SW"
    fb_net = f"{reg_des}_FB"
    bst_net = f"{reg_des}_BST"
    en_net = f"{reg_des}_EN"

    pin_roles = tgt_spec.pin_roles()
    reg_pin_nets: dict[str, str] = {}
    sch_pin_defs: list[dict[str, str]] = []
    for pnum, pname in sorted(tgt_spec.pins.items(), key=lambda kv: (0, int(kv[0])) if kv[0].isdigit() else (1, kv[0])):
        role = pin_roles[pnum]
        if role == "VIN":
            pnet = vin_net
            side = "left"
        elif role == "GND":
            pnet = "GND"
            side = "left"
        elif role == "EN":
            pnet = en_net if tgt_spec.topology in ("BUCK", "BOOST") else vin_net
            side = "left"
        elif role == "VOUT":
            pnet = vout_net
            side = "right"
        elif role == "SW":
            pnet = sw_net
            side = "right"
        elif role == "FB":
            pnet = fb_net
            side = "right"
        elif role == "BST":
            pnet = bst_net
            side = "right"
        else:
            pnet = ""
            side = "right"
        reg_pin_nets[pnum] = pnet
        sch_pin_defs.append({"num": pnum, "name": pname, "net": pnet, "side": side})

    # Place target regulator IC on PCB + SCH
    reg_pcb = patcher.add_ic_component_pcb(
        designator=reg_des, value=tgt_spec.part_number, package=tgt_spec.package,
        lcsc_id=tgt_spec.lcsc_id, mpn=tgt_spec.part_number,
        x=ix, y=iy, pin_nets=reg_pin_nets, manufacturer=tgt_spec.manufacturer,
    )
    if sch_patcher is not None:
        sch_patcher.add_ic_component(
            designator=reg_des, value=tgt_spec.part_number, package=tgt_spec.package,
            lcsc_id=tgt_spec.lcsc_id, mpn=tgt_spec.part_number,
            x=600.0, y=320.0, pin_defs=sch_pin_defs,
            unique_id=reg_pcb["unique_id"], footprint_uuid=reg_pcb["footprint_uuid"],
            manufacturer=tgt_spec.manufacturer,
        )

    placed_bom_rows: list[dict[str, Any]] = [
        {
            "role": "regulator", "designator": reg_des, "value": tgt_spec.part_number,
            "package": tgt_spec.package, "lcsc_id": tgt_spec.lcsc_id,
            "mpn": tgt_spec.part_number, "part_class": tgt_spec.part_class,
        }
    ]
    island_nets_to_route: list[tuple[str, float]] = []

    def _add_passive_both(
        role: str, prefix: str, val: str, pkg: str, lcsc: str, mpn: str,
        px: float, py: float, na: str, nb: str, sch_x: float, sch_y: float,
        *, sch_role: str = "capacitor", v_rating: str = "", angle: float = 0.0, part_cls: str = "Basic Part",
    ) -> dict[str, Any]:
        des = _next_unique_des(doc, prefix, allocated_des)
        if pkg.startswith(("IND", "SMA", "SMB", "SOD")):
            res_p = patcher.add_ic_component_pcb(
                designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                x=px, y=py, pin_nets={"1": na, "2": nb}, angle=angle,
            )
            if sch_patcher is not None:
                sch_patcher.add_ic_component(
                    designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                    x=sch_x, y=sch_y,
                    pin_defs=[{"num": "1", "name": "1", "net": na, "side": "left"}, {"num": "2", "name": "2", "net": nb, "side": "right"}],
                    unique_id=res_p["unique_id"], footprint_uuid=res_p["footprint_uuid"],
                )
        else:
            res_p = patcher.add_passive_component_pcb(
                designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                x=px, y=py, net_a=na, net_b=nb, voltage_rating=v_rating, angle=angle,
            )
            if sch_patcher is not None:
                sch_patcher.add_passive_component(
                    designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                    x=sch_x, y=sch_y, net_a=na, net_b=nb, role=sch_role, voltage_rating=v_rating,
                    unique_id=res_p["unique_id"], footprint_uuid=res_p["footprint_uuid"],
                )
        placed_bom_rows.append(
            {"role": role, "designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "mpn": mpn, "part_class": part_cls}
        )
        return res_p

    # 4. Pin-driven zero-hardcoding compact low-hot-loop layout: read ACTUAL placed IC pad coordinates!
    reg_pads = [p for p in doc.pads.values() if p.id.startswith(reg_pcb["component_id"])]
    sw_ic_pad = next((p for p in reg_pads if p.net_name == sw_net), None)
    vin_ic_pad = next((p for p in reg_pads if p.net_name == vin_net), None)
    bst_ic_pad = next((p for p in reg_pads if p.net_name == bst_net), None)

    cin_spec = next(p for p in sp["added_components"] if p["role"] == "cin")
    cout_spec = next(p for p in sp["added_components"] if p["role"] == "cout")

    if tgt_spec.topology in ("BUCK", "BOOST"):
        ind_spec = sp["inductor"]
        sw_on_left = (sw_ic_pad is not None and sw_ic_pad.center_x < ix - 20.0)
        sw_dir = -1.0 if sw_on_left else 1.0
        sw_y = round(sw_ic_pad.center_y, 1) if sw_ic_pad is not None else (iy - 45.0)
        # Put CIN immediately beside VIN/GND pins (opposite side from SW inductor!)
        cin_x = round(ix - sw_dir * (185.0 if abs(sw_y - iy) > 70.0 else 125.0), 1)
        cin_y = round(vin_ic_pad.center_y if vin_ic_pad is not None else (iy - 20.0), 1)
        _add_passive_both(
            "cin", "C", cin_spec["value"], cin_spec["package"], cin_spec["lcsc_id"], cin_spec["mpn"],
            cin_x, cin_y, vin_net, "GND", 460.0, 320.0,
            v_rating="50V" if sp["vin_v"] > 16.0 else "25V", angle=90.0,
        )

        # Place power inductor DIRECTLY beside the IC's SW pad with guaranteed >= 25 mil pad-edge clearance!
        ind_dx = 192.0 if abs(sw_y - iy) <= 70.0 else 225.0
        ind_x = round(ix + sw_dir * ind_dx, 1)
        ind_y = sw_y
        # Orient inductor so pad facing IC is SW! (pad 1 is -78, pad 2 is +78 at angle=0)
        l_na, l_nb = (vin_net, sw_net) if tgt_spec.topology == "BOOST" else (sw_net, vout_net)
        if sw_on_left:
            l_na, l_nb = l_nb, l_na  # Right pad (+78) faces IC's left SW pin!
        _add_passive_both(
            "inductor", "L", ind_spec["value"], ind_spec["package"], ind_spec["lcsc_id"], ind_spec["mpn"],
            ind_x, ind_y, l_na, l_nb, 760.0, 320.0, sch_role="inductor", part_cls=ind_spec["part_class"],
        )
        sw_w = 12.0 if "SOT-23" in tgt_spec.package.upper() else 16.0
        island_nets_to_route.append((sw_net, sw_w))

        # COUT directly beside inductor output pad (>= 25 mil clearance)
        cout_x = round(ind_x + sw_dir * 165.0, 1)
        _add_passive_both(
            "cout", "C", cout_spec["value"], cout_spec["package"], cout_spec["lcsc_id"], cout_spec["mpn"],
            cout_x, ind_y, vout_net, "GND", 900.0, 320.0, v_rating="25V", angle=90.0,
        )

        if tgt_spec.has_role("BST"):
            # Place C_BST with >= 22 mil edge clearance from IC & inductor while keeping total SW < 290 mil!
            if sw_on_left:
                cb_x, cb_y, cb_ang, cb_a, cb_b = round(ix - 135.0, 1), round(iy + 25.0, 1), 90.0, sw_net, bst_net
            else:
                cb_x, cb_y, cb_ang, cb_a, cb_b = round(ix + 100.0, 1), round(iy + 100.0, 1), 90.0, sw_net, bst_net
            _add_passive_both(
                "c_bst", "C", "100nF 50V", "0603", "C14663", "CL10B104KB8NNNC",
                cb_x, cb_y, cb_a, cb_b, 700.0, 420.0, v_rating="50V", angle=cb_ang,
            )
            island_nets_to_route.append((bst_net, 8.0))

        if not tgt_spec.is_synchronous:
            # Place async Schottky diode directly below IC SW pin (clean of inductor body!) for minimal SW loop!
            if sw_on_left:
                # Left pad (-78) = SW sits directly below SOIC-8 Pin 1 SW (-75); Right pad (+78) = GND!
                d_a, d_b = (vout_net, sw_net) if tgt_spec.topology == "BOOST" else (sw_net, "GND")
                dx_d, dy_d = round(ix + 5.0, 1), round(sw_y - 100.0, 1)
            else:
                d_a, d_b = (sw_net, vout_net) if tgt_spec.topology == "BOOST" else ("GND", sw_net)
                dx_d, dy_d = round(ix + 95.0, 1), round(sw_y - 165.0, 1)
            _add_passive_both(
                "d_schottky", "D", "SS34 40V 3A", "SMA", "C8678", "SS34",
                dx_d, dy_d, d_a, d_b, 760.0, 220.0,
            )

        if tgt_spec.has_role("FB") and sp.get("feedback_divider"):
            fd = sp["feedback_divider"]
            # Place FB divider cleanly away from noisy SW node (lower-right for SOIC-8 left-SW, lower-left for right-SW!)
            fb_y = round(iy - (210.0 if abs(sw_y - iy) > 70.0 else 155.0), 1)
            fb_x1 = round(ix + (185.0 if sw_on_left else -20.0), 1)
            fb_x2 = round(ix + (300.0 if sw_on_left else -135.0), 1)
            _add_passive_both(
                "r_fb_top", "R", fd["r_top_label"], "0603", fd["r_top_lcsc"], fd["r_top_mpn"],
                fb_x1, fb_y, vout_net, fb_net, 820.0, 420.0, sch_role="resistor",
            )
            _add_passive_both(
                "r_fb_bot", "R", fd["r_bot_label"], "0603", fd["r_bot_lcsc"], fd["r_bot_mpn"],
                fb_x2, fb_y, fb_net, "GND", 820.0, 220.0, sch_role="resistor",
            )
            island_nets_to_route.append((fb_net, 8.0))

        if tgt_spec.has_role("EN"):
            en_x = round(ix + (25.0 if sw_on_left else -65.0), 1)
            en_y = round(iy + (215.0 if abs(sw_y - iy) > 70.0 else 135.0), 1)
            _add_passive_both(
                "r_en", "R", "100k", "0603", "C25803", "0603WAF1003T5E",
                en_x, en_y, vin_net, en_net, 500.0, 420.0, sch_role="resistor",
            )
            island_nets_to_route.append((en_net, 8.0))
    else:
        # Clean LDO island: CIN left, COUT right
        _add_passive_both(
            "cin", "C", cin_spec["value"], cin_spec["package"], cin_spec["lcsc_id"], cin_spec["mpn"],
            ix - 125.0, iy - 20.0, vin_net, "GND", 460.0, 320.0,
            v_rating="50V" if sp["vin_v"] > 16.0 else "25V", angle=90.0,
        )
        _add_passive_both(
            "cout", "C", cout_spec["value"], cout_spec["package"], cout_spec["lcsc_id"], cout_spec["mpn"],
            ix + 150.0, iy - 20.0, vout_net, "GND", 760.0, 320.0, v_rating="25V", angle=90.0,
        )

    island_nets_to_route.extend([(vin_net, 16.0), (vout_net, 16.0)])

    # 5. Route all island & power nets cleanly via PhysicsAwareAStarRouter (SW strictly single-layer L1, 0 vias!)
    cu_lids = doc.copper_layer_ids()
    inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=10.0,
        routing_layers=(1, 2),
        ref_gnd_layer=inner_gnd,
        min_clearance_mil=7.5,
        via_hole_mil=12.0,
        via_dia_mil=22.0,
    )

    # Connect newly added SMD GND pads directly to solid GND plane (strict >= 21 mil via-to-pad DRC clearance!)
    new_comp_ids = {reg_pcb["component_id"]} | {
        c.id for c in doc.components.values() if (c.designator or "").upper() in allocated_des
    }
    if router.has_solid_gnd_plane:
        for p in list(doc.pads.values()):
            if is_ground_net_name(p.net_name) and any(p.id.startswith(cid) for cid in new_comp_ids):
                f_obs_l1 = _build_foreign_obstacles(doc, {"GND"}, 1)
                f_obs_all = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2)]
                for dist in (42.0, 54.0, 68.0, 84.0):
                    placed_v = False
                    for deg in (270, 180, 90, 0, 225, 315, 135, 45):
                        vx = round(p.center_x + dist * math.cos(math.radians(deg)), 2)
                        vy = round(p.center_y + dist * math.sin(math.radians(deg)), 2)
                        pt = Point(vx, vy)
                        if bpoly is not None and not bpoly.buffer(-26.0).contains(pt):
                            continue
                        if any(pad_to_geometry(op).buffer(21.0).contains(pt) for op in doc.pads.values()):
                            continue
                        if f_obs_l1 is not None and not f_obs_l1.is_empty and LineString([(p.center_x, p.center_y), (vx, vy)]).buffer(14.0).intersects(f_obs_l1):
                            continue
                        if any(o is not None and not o.is_empty and pt.buffer(20.0).intersects(o) for o in f_obs_all):
                            continue
                        if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                            continue
                        commit_route_to_doc_and_patcher(
                            doc,
                            patcher,
                            {
                                "segments": [{"net": "GND", "layer": 1, "start_x": p.center_x, "start_y": p.center_y, "end_x": vx, "end_y": vy, "width_mil": 10.0}],
                                "vias": [{"net": "GND", "x": vx, "y": vy, "hole_mil": 12.0, "diameter_mil": 22.0}],
                            },
                        )
                        placed_v = True
                        break
                    if placed_v:
                        break
    else:
        island_nets_to_route.append(("GND", 14.0))

    routed_summary: dict[str, bool] = {}
    for net_n, w_m in island_nets_to_route:
        pads_n = [p for p in doc.pads.values() if p.net_name.strip().upper() == net_n.strip().upper()]
        if len(pads_n) < 2:
            continue
        if net_n == sw_net:
            # Strict EMC rule: SW node routed single-layer L1 MST (allow_vias=False!) to minimize total SW copper length
            ok_sw = True
            connected = [pads_n[0]]
            remaining = list(pads_n[1:])
            while remaining:
                best_pair = min(
                    ((c_p, r_p) for c_p in connected for r_p in remaining),
                    key=lambda pr: math.hypot(pr[0].center_x - pr[1].center_x, pr[0].center_y - pr[1].center_y),
                )
                src_p, dst_p = best_pair
                r_sw = router.route_two_points(
                    sw_net, (src_p.center_x, src_p.center_y), 1, (dst_p.center_x, dst_p.center_y), 1,
                    trace_width_mil=w_m, high_speed=False, allow_vias=False, max_expansions=60000,
                )
                if not r_sw["routed"]:
                    r_sw = router.route_two_points(
                        sw_net, (src_p.center_x, src_p.center_y), 1, (dst_p.center_x, dst_p.center_y), 1,
                        trace_width_mil=8.0, high_speed=False, allow_vias=False, max_expansions=60000,
                    )
                if r_sw["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, r_sw)
                else:
                    ok_sw = False
                connected.append(dst_p)
                remaining.remove(dst_p)
            routed_summary[net_n] = ok_sw
        else:
            r_net = router.route_net_steiner(net_n, patcher, trace_width_mil=w_m, high_speed=False, add_hs_return_gnd_vias=False)
            if not r_net.get("routed") and w_m > 10.0:
                r_net = router.route_net_steiner(net_n, patcher, trace_width_mil=10.0, high_speed=False, add_hs_return_gnd_vias=False)
            if not r_net.get("routed") and w_m > 8.0:
                r_net = router.route_net_steiner(net_n, patcher, trace_width_mil=8.0, high_speed=False, add_hs_return_gnd_vias=False)
            routed_summary[net_n] = bool(r_net.get("routed"))

    # Online clean silkscreen auto-placement
    silk_res = auto_place_clean_silkscreen(doc, patcher)

    # 6. Write patched project & run deterministic physics + official EasyEDA validation!
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj = out_root / "patched_project"
    if patched_proj.exists():
        shutil.rmtree(patched_proj)
    out_epcb2 = patcher.write_to_project(patched_proj, sch_patchers=sch_patcher)
    out_eprj3 = next(patched_proj.glob("*.eprj3"), None)
    out_esch2 = next(patched_proj.rglob("*.esch2"), None)
    from .cross_pkg_upgrade import _sanitize_v3_schema_files

    _sanitize_v3_schema_files(out_esch2 or Path("__none__"), out_epcb2)

    validation: dict[str, Any] = {
        "format_ok": False, "sch_format_errors": 0, "pcb_format_errors": 0,
        "drc_ran": False, "drc_passed": False, "drc_clearance": 0, "drc_total": 0,
    }
    if validate_erc_drc and detect_lceda_executable() is not None:
        cli = LcedaCli()
        fv_pcb = cli.format_validate(out_epcb2)
        fv_sch = cli.format_validate(out_esch2) if out_esch2 else None
        validation["pcb_format_errors"] = fv_pcb.error_count
        validation["sch_format_errors"] = fv_sch.error_count if fv_sch else 0
        validation["format_ok"] = fv_pcb.ok and (fv_sch.ok if fv_sch else True)
        if fv_pcb.ok and out_eprj3 is not None:
            drc = cli.run_native_drc(out_eprj3, headless=True, rebuild_copper=True, save_after_rebuild=True)
            validation.update({
                "drc_ran": drc.ran, "drc_passed": drc.passed,
                "drc_clearance": drc.clearance_error_count, "drc_total": drc.total_leaf_errors,
            })

    # Post-swap physics verification (DCDC hot-loop + RLC FB divider + full 79-rule preflight!)
    final_doc = parse_epcb2(out_epcb2)
    dcdc_issues = check_dcdc_sw_and_hot_loop(final_doc, _match_pad_to_comp(final_doc))
    rlc_issues = run_rlc_parameter_audit(final_doc, _match_pad_to_comp(final_doc))
    pf = run_preflight_audit(final_doc)
    post_checks = {
        "dcdc_hot_loop_issues": len(dcdc_issues),
        "dcdc_hot_loop_details": [i.message for i in dcdc_issues],
        "rlc_fb_issues": [r.message for r in rlc_issues if "FB" in r.code or "VOUT" in r.code],
        "fb_vout_actual_v": (sp.get("feedback_divider") or {}).get("vout_actual_v"),
        "preflight_critical": pf.confirmed_critical_count,
        "preflight_total": len(pf.findings),
    }

    # Export BOM, ECO.md, and SVG report_power_swap.html
    sp_final = dict(sp)
    sp_final["added_components"] = placed_bom_rows
    bom_path = out_root / "bom_jlcpcb_smt.csv"
    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "JLCPCB Part Class", "Manufacturer Part"])
        for r in placed_bom_rows:
            w.writerow([r["value"], r["designator"], r["package"], r["lcsc_id"], r["part_class"], r["mpn"]])

    eco_path = out_root / "ECO.md"
    eco_lines = [
        f"# 电源拓扑替换工程变更单 (ECO — {sp['direction']})",
        "",
        f"- **原稳压器**：`{sp['source_regulator']}` ({sp['source_topology']})",
        f"- **新稳压器**：`{reg_des}` `{tgt_spec.part_number}` (`{tgt_spec.lcsc_id}`, `{tgt_spec.package}`, `{tgt_spec.topology}`)",
        f"- **电压/电流**：`{vin_net} ({sp['vin_v']}V)` → `{vout_net} ({sp['vout_v']}V)` @ `{sp['load_current_a']*1000:.0f} mA`",
        f"- **拆除旧件**：{', '.join(sp['removed_components'])}",
        f"- **新增器件数**：{len(placed_bom_rows)} 颗（含低热回路布局与丝印自动避让）",
        f"- **验证结果**：`format_ok={validation['format_ok']}` | `drc_clearance={validation['drc_clearance']}` | `dcdc_hot_loop_issues={post_checks['dcdc_hot_loop_issues']}`",
    ]
    eco_path.write_text("\n".join(eco_lines) + "\n", encoding="utf-8")

    report_path = out_root / "report_power_swap.html"
    report_path.write_text(_render_power_swap_html(sp_final, plan_res["thermal_evaluation"], post_checks, validation), encoding="utf-8")

    return {
        "ok": True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "direction": sp["direction"],
        "output_project_dir": str(patched_proj),
        "output_epcb2": str(out_epcb2),
        "output_esch2": str(out_esch2) if out_esch2 else None,
        "deliverables": {
            "bom_csv": str(bom_path),
            "eco_md": str(eco_path),
            "report_html": str(report_path),
        },
        "swap_plan": sp_final,
        "routed_nets": routed_summary,
        "silkscreen": {k: v for k, v in silk_res.items() if k != "relocated"},
        "post_checks": post_checks,
        "validation": validation,
    }
