"""Deterministic 6–8 Layer High-Speed Bus Timing (Picosecond Time-of-Flight) & Multilayer SI Physics Audit Engine.

Validates high-speed parallel and serial buses on 2/4/6/8+ layer PCBs using exact physical stackup Z-profiles
and layer-dependent propagation velocity (microstrip vs. stripline) rather than naive physical length matching:

1. Stackup Layer Velocity & Z-Profile (`build_stackup_layer_profiles`, `layer_propagation_delay_ps_per_mil`):
   - Computes exact physical `z_mil` for every copper layer from Top (`0.0 mil`) to Bottom (`total_thickness_mil`,
     defaulting to `62.0 mil` when `LAYER_PHYS` is absent).
   - Computes Hammerstad-Jensen outer microstrip effective permittivity `er_eff(H, W)` and full-dielectric inner
     stripline propagation delay `tpd_ps_per_mil = sqrt(er_eff) / 299.792458 * 25.4`, plus vertical via barrel
     Z-delay and transition pad capacitive loading (`1.5 ps`).
2. High-Speed Bus Group Discovery & Picosecond Time-of-Flight (`discover_highspeed_bus_groups`,
   `audit_highspeed_bus_timing`):
   - Auto-discovers LPDDR4/DDR byte lanes & Addr/Cmd/Clk, eMMC 8-bit, SDMMC/SDIO, MIPI DSI/CSI, HDMI,
     RGMII TX/RX, and USB3/PCIe/SATA SuperSpeed SerDes differential pairs across both RK3566 and generic naming.
   - Integrates per-segment LINE + ARC propagation delay by layer plus via Z-span delay to catch the classic
     "cross-layer velocity trap" (traces matched in mils yet failing in picoseconds across outer vs. inner layers).
   - Emits `BUS_GROUP_TIMING_SKEW` findings when picosecond skew exceeds protocol engineering budgets.
3. 8-Layer Stripline Dual-Reference-Plane Split Audit (`STRIPLINE_DUAL_REF_PLANE_SPLIT`):
   - Audits inner high-speed stripline signal layers against BOTH upper and lower adjacent reference planes
     (pours + solid fills covering >= 15% of board area) using Shapely `STRtree`, prepared geometries, and
     contiguous `linemerge` gap measurement.
4. High-Speed Via Stub Resonance Audit (`HS_VIA_STUB_RESONANCE`):
   - Measures unused hanging plated-through-hole barrel stubs on GHz nets (`USB3_*`, `PCIE_*`, `SATA*`,
     `HDMI_TX*`, `MIPI_*`, `LPDDR4_*`), computes exact quarter-wave resonance `f_notch_ghz` and `lambda_g/16`
     SI degradation onset `f_onset_ghz`, and aggregates worst-via findings per net with layer-reassignment
     and backdrill/blind-via remediation.
"""

from __future__ import annotations

import logging
from shapely.errors import GEOSException

import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely import affinity, clip_by_rect
from shapely.geometry import LineString, MultiLineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import linemerge, unary_union
from shapely.prepared import prep
from shapely.strtree import STRtree

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    fill_to_geometry,
    is_ground_net_name,
    parse_complex_polygon,
    parse_single_polygon,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, ArcPrimitive, LinePrimitive, PcbDocument, ViaPrimitive
from rf_pilot.physics.impedance import C0_MM_PER_NS


# ---------------------------------------------------------------------------
# Physical Constants & Engineering Timing Budgets
# ---------------------------------------------------------------------------
DEFAULT_FR4_ER: float = 4.2
DEFAULT_BOARD_THICKNESS_MIL: float = 62.0
DEFAULT_OUTER_CU_MIL: float = 1.378  # 1 oz finished copper
DEFAULT_INNER_CU_MIL: float = 0.689  # 0.5 oz finished copper
VIA_TRANSITION_CAP_LOAD_PS: float = 1.5  # Typical via pad/antipad capacitive delay per layer transition
VIA_ENDPOINT_TOL_MIL: float = 12.0
MIN_ROUTED_NET_LENGTH_MIL: float = 15.0

PLANE_MIN_BOARD_COVERAGE_RATIO: float = 0.15
DUAL_REF_MIN_TOTAL_UNCOV_MIL: float = 60.0
DUAL_REF_MIN_SINGLE_GAP_MIL: float = 45.0
DUAL_REF_CRITICAL_GAP_MIL: float = 100.0
DUAL_REF_SLIVER_MIN_MIL: float = 20.0
DUAL_REF_ANTIPAD_EXEMPT_MIL: float = 26.0

# Protocol picosecond skew budgets (engineering targets)
BUS_SKEW_BUDGETS_PS: dict[str, float] = {
    "LPDDR4_BYTE": 15.0,
    "LPDDR4_CA": 35.0,
    "MIPI_DSI": 15.0,
    "MIPI_CSI": 15.0,
    "HDMI": 20.0,
    "RGMII_TX": 35.0,
    "RGMII_RX": 35.0,
    "EMMC": 40.0,
    "SDMMC": 60.0,
    "USB3_SERDES": 5.0,
}

# Power/Ground quick exclusions (zero dependency on pi_emc to keep module standalone & cycle-free)
_POWER_PREFIXES = (
    "VCC",
    "VDD",
    "VCCA",
    "VCCD",
    "VDDA",
    "VDDD",
    "VDDIO",
    "VCCIO",
    "VBUS",
    "VBAT",
    "VSYS",
    "VOUT",
    "VIN",
    "VREF",
    "AVDD",
    "DVDD",
    "DOVDD",
    "PVDD",
    "PWR",
    "+3V",
    "+5V",
    "+12V",
    "+1V",
    "+2V",
    "3V3",
    "5V0",
    "1V8",
    "1V2",
    "0V6",
)


def _is_power_or_ground(net_name: str) -> bool:
    u = (net_name or "").strip().upper()
    if not u:
        return True
    if is_ground_net_name(u):
        return True
    if any(u.startswith(p) for p in _POWER_PREFIXES):
        return True
    if "_VCC" in u or "_VDD" in u or "_PWR" in u or "_VREF" in u or "VREF_" in u:
        return True
    return False


# ---------------------------------------------------------------------------
# Public Dataclasses (all serializable via .to_dict())
# ---------------------------------------------------------------------------
@dataclass
class LayerTimingProfile:
    layer_id: int
    layer_name: str
    layer_type: str
    stack_index: int
    is_outer: bool
    mode: str  # "microstrip" | "stripline"
    z_mil: float
    copper_thickness_mil: float
    upper_ref_layer: int | None
    lower_ref_layer: int | None
    h_upper_mil: float | None
    h_lower_mil: float | None
    er: float
    er_eff_nominal: float
    tpd_ps_per_mil_nominal: float
    via_z_tpd_ps_per_mil: float
    total_board_thickness_mil: float

    def er_eff_for_width(self, trace_width_mil: float = 5.0) -> float:
        """Compute layer-specific effective relative permittivity at `trace_width_mil`."""
        er = max(float(self.er), 1.0)
        if not self.is_outer:
            return er
        h_ref = self.h_lower_mil if self.h_lower_mil is not None else self.h_upper_mil
        h = max(float(h_ref if (h_ref is not None and h_ref > 0.0) else 4.0), 1.0)
        w = max(float(trace_width_mil if trace_width_mil > 0.0 else 5.0), 1.0)
        er_eff = 0.5 * (er + 1.0) + 0.5 * (er - 1.0) * ((1.0 + 12.0 * h / w) ** -0.5)
        return min(max(er_eff, 1.0), er)

    def tpd_ps_per_mil(self, trace_width_mil: float = 5.0) -> float:
        """Exact propagation delay in ps/mil for a trace on this copper layer."""
        er_eff = self.er_eff_for_width(trace_width_mil)
        return math.sqrt(er_eff) / C0_MM_PER_NS * 25.4

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class NetTimingMetric:
    net_name: str
    total_length_mil: float
    outer_length_mil: float
    inner_length_mil: float
    length_by_layer_mil: dict[int, float]
    via_count: int
    transition_via_count: int
    via_z_delay_ps: float
    trace_tof_ps: float
    tof_ps: float
    dominant_layer: int
    is_cross_layer: bool
    avg_width_mil: float = 5.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BusGroupSpec:
    group_name: str
    bus_type: str
    nets: list[str]
    max_allowed_skew_ps: float

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BusGroupTimingResult:
    group_name: str
    bus_type: str
    max_allowed_skew_ps: float
    net_count: int
    min_ps: float
    max_ps: float
    skew_ps: float
    min_length_mil: float
    max_length_mil: float
    length_skew_mil: float
    velocity_skew_ps: float
    via_skew_ps: float
    cross_layer_velocity_trap: bool
    shortest_net: str
    longest_net: str
    passed: bool
    nets: list[NetTimingMetric] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ViaStubFinding:
    net_name: str
    protocol_class: str  # "USB3_SERDES" | "PCIE" | "HDMI" | "MIPI" | "LPDDR4"
    severity: str  # "CRITICAL" | "WARNING"
    worst_via_id: str
    location_mil: tuple[float, float]
    connected_layers: list[int]
    stub_mil: float
    stub_mm: float
    f_notch_ghz: float
    f_onset_ghz: float
    affected_via_count: int
    recommended_layer: int | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BusTimingIssue:
    """1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str = "hs_bus_timing"
    message: str = ""
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BusTimingReport:
    project_name: str
    copper_layer_count: int
    total_board_thickness_mil: float
    layer_profiles: dict[int, LayerTimingProfile] = field(default_factory=dict)
    bus_groups: list[BusGroupTimingResult] = field(default_factory=list)
    via_stubs: list[ViaStubFinding] = field(default_factory=list)
    dual_ref_split_count: int = 0
    timing_skew_fail_count: int = 0
    via_stub_issue_count: int = 0
    cross_layer_velocity_trap_count: int = 0
    issues: list[BusTimingIssue] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ---------------------------------------------------------------------------
# 1. Stackup Layer Velocity & Z-Profile
# ---------------------------------------------------------------------------
def build_stackup_layer_profiles(doc: PcbDocument) -> dict[int, LayerTimingProfile]:
    """Compute exact Z-depth (mil), adjacent reference layers, Er, and ps/mil delay for every copper layer."""
    copper_layers = doc.copper_layer_ids() or [1, 2]
    n_layers = len(copper_layers)
    copper_set = set(copper_layers)

    # Copper thickness per layer
    cu_mils: list[float] = []
    for idx, lid in enumerate(copper_layers):
        lp = doc.layer_phys.get(lid)
        if lp is not None and lp.thickness_mil > 0.0:
            cu_mils.append(float(lp.thickness_mil))
        else:
            cu_mils.append(DEFAULT_OUTER_CU_MIL if idx in (0, n_layers - 1) else DEFAULT_INNER_CU_MIL)

    # Extract dielectric gaps & Er strictly between adjacent copper layers using LAYER_PHYS.z_index
    gap_mils: list[float] = []
    gap_ers: list[float] = []
    for idx in range(n_layers - 1):
        la, lb = copper_layers[idx], copper_layers[idx + 1]
        lpa, lpb = doc.layer_phys.get(la), doc.layer_phys.get(lb)
        h_sum = 0.0
        er_weighted_sum = 0.0
        er_weight_h = 0.0
        if lpa is not None and lpb is not None and lpa.z_index > 0 and lpb.z_index > 0 and lpa.z_index != lpb.z_index:
            z_lo, z_hi = min(lpa.z_index, lpb.z_index), max(lpa.z_index, lpb.z_index)
            for pid, plp in doc.layer_phys.items():
                if pid in copper_set:
                    continue
                if z_lo < plp.z_index < z_hi and plp.thickness_mil > 0.0:
                    linfo = doc.layers.get(pid)
                    if linfo is not None and linfo.layer_type.upper() not in ("SUBSTRATE", ""):
                        continue
                    h_sum += float(plp.thickness_mil)
                    if plp.permittivity is not None and plp.permittivity > 1.0:
                        er_weighted_sum += float(plp.permittivity) * float(plp.thickness_mil)
                        er_weight_h += float(plp.thickness_mil)
        gap_mils.append(h_sum)
        gap_ers.append((er_weighted_sum / er_weight_h) if er_weight_h > 0.0 else DEFAULT_FR4_ER)

    # Fill missing dielectric gaps cleanly with standard 62.0 mil board thickness fallback
    if n_layers == 1:
        total_thickness_mil = DEFAULT_BOARD_THICKNESS_MIL
        z_positions = [0.0]
    else:
        have_all_gaps = all(g > 0.0 for g in gap_mils)
        if not have_all_gaps:
            rem_diel = max(DEFAULT_BOARD_THICKNESS_MIL - sum(cu_mils), 12.0)
            if n_layers == 2:
                fallback_gaps = [rem_diel]
            elif n_layers == 4:
                outer_h = min(8.0, rem_diel * 0.2)
                fallback_gaps = [outer_h, max(rem_diel - 2.0 * outer_h, 4.0), outer_h]
            else:
                outer_h = min(4.0, rem_diel / max(n_layers, 4))
                inner_count = max(n_layers - 3, 1)
                inner_h = max((rem_diel - 2.0 * outer_h) / inner_count, 2.0)
                fallback_gaps = [outer_h] + [inner_h] * inner_count + [outer_h]

            for idx in range(len(gap_mils)):
                if gap_mils[idx] <= 0.0:
                    gap_mils[idx] = fallback_gaps[idx]

        total_thickness_mil = sum(cu_mils) + sum(gap_mils)
        if not have_all_gaps and all(lp.thickness_mil <= 0.0 for lp in (doc.layer_phys.get(l) for l in copper_layers) if lp):
            total_thickness_mil = DEFAULT_BOARD_THICKNESS_MIL

        # Z profile: outer top surface = 0.0, inner layers = copper mid-plane (symmetric), outer bottom surface = total
        z_positions = [0.0] * n_layers
        cum = 0.0
        for idx in range(n_layers):
            if idx == 0:
                z_positions[idx] = 0.0
                cum = cu_mils[0]
            elif idx == n_layers - 1:
                z_positions[idx] = total_thickness_mil
            else:
                cum += gap_mils[idx - 1]
                z_positions[idx] = cum + 0.5 * cu_mils[idx]
                cum += cu_mils[idx]

    profiles: dict[int, LayerTimingProfile] = {}
    for idx, lid in enumerate(copper_layers):
        is_outer = (idx == 0) or (idx == n_layers - 1)
        upper_ref = copper_layers[idx - 1] if idx > 0 else None
        lower_ref = copper_layers[idx + 1] if idx < n_layers - 1 else None
        h_upper = gap_mils[idx - 1] if idx > 0 else None
        h_lower = gap_mils[idx] if idx < n_layers - 1 else None

        if n_layers == 1:
            layer_er = DEFAULT_FR4_ER
        elif idx == 0:
            layer_er = gap_ers[0]
        elif idx == n_layers - 1:
            layer_er = gap_ers[-1]
        else:
            # Inverse-distance weighted dielectric permittivity between upper and lower reference planes
            inv_u = 1.0 / max(h_upper or 4.0, 0.5)
            inv_d = 1.0 / max(h_lower or 4.0, 0.5)
            layer_er = (gap_ers[idx - 1] * inv_u + gap_ers[idx] * inv_d) / (inv_u + inv_d)

        linfo = doc.layers.get(lid)
        lname = linfo.layer_name if linfo else f"L{lid}"
        ltype = linfo.layer_type if linfo else ("TOP" if idx == 0 else ("BOTTOM" if idx == n_layers - 1 else "SIGNAL"))
        via_tpd = math.sqrt(max(layer_er, 1.0)) / C0_MM_PER_NS * 25.4

        prof = LayerTimingProfile(
            layer_id=lid,
            layer_name=lname,
            layer_type=ltype,
            stack_index=idx,
            is_outer=is_outer,
            mode="microstrip" if is_outer else "stripline",
            z_mil=round(z_positions[idx], 3),
            copper_thickness_mil=round(cu_mils[idx], 3),
            upper_ref_layer=upper_ref,
            lower_ref_layer=lower_ref,
            h_upper_mil=round(h_upper, 3) if h_upper is not None else None,
            h_lower_mil=round(h_lower, 3) if h_lower is not None else None,
            er=round(layer_er, 3),
            er_eff_nominal=0.0,
            tpd_ps_per_mil_nominal=0.0,
            via_z_tpd_ps_per_mil=round(via_tpd, 6),
            total_board_thickness_mil=round(total_thickness_mil, 3),
        )
        prof.er_eff_nominal = round(prof.er_eff_for_width(5.0), 4)
        prof.tpd_ps_per_mil_nominal = round(prof.tpd_ps_per_mil(5.0), 6)
        profiles[lid] = prof

    return profiles


def layer_propagation_delay_ps_per_mil(
    doc: PcbDocument,
    layer_id: int,
    trace_width_mil: float = 5.0,
    *,
    profiles: dict[int, LayerTimingProfile] | None = None,
) -> float:
    """Shared deterministic propagation delay (ps/mil) helper for both auditing and delay-tuning routers."""
    profs = profiles if profiles is not None else build_stackup_layer_profiles(doc)
    prof = profs.get(layer_id)
    if prof is not None:
        return prof.tpd_ps_per_mil(trace_width_mil)
    # Unknown copper layer fallback: outer if 1/2 else inner stripline FR4
    if layer_id in (1, 2):
        er = DEFAULT_FR4_ER
        w = max(float(trace_width_mil), 1.0)
        er_eff = 0.5 * (er + 1.0) + 0.5 * (er - 1.0) * ((1.0 + 12.0 * 4.0 / w) ** -0.5)
        return math.sqrt(er_eff) / C0_MM_PER_NS * 25.4
    return math.sqrt(DEFAULT_FR4_ER) / C0_MM_PER_NS * 25.4


# ---------------------------------------------------------------------------
# 2. High-Speed Bus Group Discovery (RK3566 + Generic Industry Naming)
# ---------------------------------------------------------------------------
_RE_DDR_PREFIX = re.compile(r"^(?:LP)?DDR[0-9X]*_|^(?:S)?DRAM_|^DDR_", re.IGNORECASE)
_RE_DDR_CH_SUFFIX = re.compile(r"_(?:CH)?([A-D])$", re.IGNORECASE)
_RE_DDR_CH_INFIX = re.compile(r"_CH([A-D0-3])_", re.IGNORECASE)
_RE_DDR_DQ = re.compile(r"(?:^|_)DQ(\d+)(?:_|$)", re.IGNORECASE)
_RE_DDR_DQS = re.compile(r"(?:^|_)DQS(\d+)?(?:_?[PNT C+-]?|_[PN])(?:_|$)", re.IGNORECASE)
_RE_DDR_DQS_ALT = re.compile(r"(?:^|_)DQS_?[PN](\d+)(?:_|$)", re.IGNORECASE)
_RE_DDR_DM = re.compile(r"(?:^|_)(?:DM|DQM|DMI)(\d+)(?:_|$)", re.IGNORECASE)
_RE_DDR_CA = re.compile(
    r"(?:^|_)(?:A\d+|CA\d+|BA\d+|BG\d+|CKE\d*|CS\d*N?|ODT\d*(?:_CA)?|CLK[PN]?|CK_?[PNTC]|RASN?|CASN?|WEN?|ACTN?)(?:_|$)",
    re.IGNORECASE,
)

_RE_EMMC_BUS = re.compile(
    r"^(EMMC\d*)_(?:CLK(?:OUT)?|CMD|D[0-7]|DAT[0-7]|DATA_STROBE|STROBE|DS)(?:$|_|/)",
    re.IGNORECASE,
)

_RE_SDMMC_BUS = re.compile(
    r"^(SDMMC\d*|SDIO\d*|MMC\d*|SD\d+|TF)_(?:CLK|CMD|D[0-7]|DAT[0-7]|DATA[0-7])(?:$|_|/)",
    re.IGNORECASE,
)
_SDMMC_EXCLUDE_TOKENS = ("_DET", "_CD", "_PWR", "_WP", "_RST", "_RESET", "_EN", "_IRQ", "_INT", "_VOL", "_REG")

_RE_MIPI_DSI = re.compile(
    r"^(MIPI_?DSI\d*|DSI\d*)_(?:CLK[PN]?|CLK_?[PN]|D?[0-3][PN]|D[PN][0-3]|TX[0-3][PN]|LANE[0-3][PN]|D[0-3]_[PN])(?:$|_|/)",
    re.IGNORECASE,
)
_RE_MIPI_CSI = re.compile(
    r"^(MIPI_?CSI\d*|CSI\d*)_(?:MC[PN]|CLK[PN]?|CLK_?[PN]|C[PN]|D?[0-3][PN]|D[PN][0-3]|RX[0-3][PN]|LANE[0-3][PN]|D[0-3]_[PN])(?:$|_|/)",
    re.IGNORECASE,
)
_MIPI_EXCLUDE_TOKENS = (
    "RESET",
    "RST",
    "LED",
    "_BL",
    "BL_",
    "PWDN",
    "PDN",
    "I2C",
    "SCL",
    "SDA",
    "MCLK",
    "XCLK",
    "PWM",
    "TE",
    "IRQ",
    "INT",
    "EN",
)

_RE_HDMI_DATA_CLK = re.compile(
    r"^(HDMI\d*_?TX|HDMITX\d*|HDMI\d*)_?(?:TX)?(?:CLK[PN]|CLK_[PN]|D?[0-2][PN]|D[0-2]_[PN]|D[PN][0-2]|TMDS_?(?:CLK|[0-2])[PN])(?:$|_|/)",
    re.IGNORECASE,
)
_HDMI_EXCLUDE_TOKENS = ("CEC", "SCL", "SDA", "DDC", "HPD", "VCC", "VDD", "5V", "HEAC", "ARC", "UTIL", "DET", "RST", "EN")

_RE_RGMII_TX = re.compile(
    r"^(PHY\d*|RGMII\d*|GMAC\d*|ETH\d*|MAC\d*)_(?:TXCLK|TXC|TX_CLK|TXD[0-3]|TX_D[0-3]|TXEN|TX_EN|TXCTL|TX_CTL)(?:$|_|/)",
    re.IGNORECASE,
)
_RE_RGMII_RX = re.compile(
    r"^(PHY\d*|RGMII\d*|GMAC\d*|ETH\d*|MAC\d*)_(?:RXCLK|RXC|RX_CLK|RXD[0-3]|RX_D[0-3]|RXDV|RX_DV|RXCTL|RX_CTL)(?:$|_|/)",
    re.IGNORECASE,
)

_RE_SERDES_PRIMARY = re.compile(
    r"^(?:USB3[A-Z0-9_]*_(?:SS_?[TR]X|SS[TR]X)|PCIE[A-Z0-9_]*_(?:[TR]X|REFCLK|CLK)|SATA\d*[A-Z0-9_]*_[TR]X|SERDES\d*[A-Z0-9_]*_[TR]X)",
    re.IGNORECASE,
)
_RE_SERDES_PAIR_BASE = re.compile(r"^(.+?)(?:_?([PN])|([+-]))$", re.IGNORECASE)


def _extract_ddr_channel(u: str) -> str:
    m_in = _RE_DDR_CH_INFIX.search(u)
    if m_in:
        return m_in.group(1).upper()
    m_suf = _RE_DDR_CH_SUFFIX.search(u)
    if m_suf:
        return m_suf.group(1).upper()
    return ""


def _classify_bus_net(net_name: str) -> tuple[str, str] | None:
    """Return `(group_name, bus_type)` for a routed signal net, or `None` if not a tracked high-speed bus net."""
    if _is_power_or_ground(net_name):
        return None
    u_full = net_name.strip().upper()
    # Many SoC dual-function nets use `PRIMARY/ALT` (e.g. `EMMC_CLKOUT/FLASH_DQS`, `USB3_HOST1_SSTXP/SATA1_TXP`)
    u_primary = u_full.split("/")[0].strip()

    # 1. LPDDR4 / DDR Byte Lanes & Addr/Cmd/Clk
    if _RE_DDR_PREFIX.match(u_primary):
        if any(ex in u_primary for ex in ("RESET", "RST", "ZQ", "VREF", "ALERT", "PAR")):
            return None
        ddr_tag = "LPDDR4" if u_primary.startswith("LPDDR4") else (
            u_primary.split("_")[0] if u_primary.startswith(("LPDDR", "DDR")) else "DDR"
        )
        ch = _extract_ddr_channel(u_primary)
        ch_part = f"_CH_{ch}" if ch else ""

        m_dq = _RE_DDR_DQ.search(u_primary)
        if m_dq:
            byte_idx = int(m_dq.group(1)) // 8
            return (f"{ddr_tag}{ch_part}_BYTE{byte_idx}", "LPDDR4_BYTE")

        m_dqs = _RE_DDR_DQS.search(u_primary)
        if m_dqs:
            byte_idx = int(m_dqs.group(1)) if m_dqs.group(1) is not None else 0
            return (f"{ddr_tag}{ch_part}_BYTE{byte_idx}", "LPDDR4_BYTE")

        m_dqs_alt = _RE_DDR_DQS_ALT.search(u_primary)
        if m_dqs_alt:
            byte_idx = int(m_dqs_alt.group(1))
            return (f"{ddr_tag}{ch_part}_BYTE{byte_idx}", "LPDDR4_BYTE")

        m_dm = _RE_DDR_DM.search(u_primary)
        if m_dm:
            byte_idx = int(m_dm.group(1))
            return (f"{ddr_tag}{ch_part}_BYTE{byte_idx}", "LPDDR4_BYTE")

        if _RE_DDR_CA.search(u_primary):
            return (f"{ddr_tag}{ch_part}_CA", "LPDDR4_CA")
        return None

    # 2. eMMC 8-bit bus
    m_emmc = _RE_EMMC_BUS.match(u_full)
    if m_emmc:
        if "RST" in u_primary or "RESET" in u_primary:
            return None
        prefix = m_emmc.group(1).upper()
        return (f"{prefix}_BUS", "EMMC")

    # 3. SDMMC / SDIO bus
    m_sd = _RE_SDMMC_BUS.match(u_full)
    if m_sd:
        if any(ex in u_primary for ex in _SDMMC_EXCLUDE_TOKENS):
            return None
        prefix = m_sd.group(1).upper()
        return (f"{prefix}_BUS", "SDMMC")

    # 4. MIPI DSI
    m_dsi = _RE_MIPI_DSI.match(u_primary)
    if m_dsi and not any(ex in u_primary for ex in _MIPI_EXCLUDE_TOKENS):
        prefix = m_dsi.group(1).upper().replace("MIPIDSI", "MIPI_DSI")
        return (prefix, "MIPI_DSI")

    # 5. MIPI CSI
    m_csi = _RE_MIPI_CSI.match(u_primary)
    if m_csi and not any(ex in u_primary for ex in _MIPI_EXCLUDE_TOKENS):
        prefix = m_csi.group(1).upper().replace("MIPICSI", "MIPI_CSI")
        return (prefix, "MIPI_CSI")

    # 6. HDMI TX data + clock
    if "HDMI" in u_primary and not any(ex in u_primary for ex in _HDMI_EXCLUDE_TOKENS):
        m_hdmi = _RE_HDMI_DATA_CLK.match(u_primary)
        if m_hdmi:
            raw_pref = m_hdmi.group(1).upper()
            # Normalize `HDMI_TX` / `HDMI0_TX`
            base_grp = raw_pref if "TX" in raw_pref else f"{raw_pref}_TX"
            if u_primary.endswith("_PORT"):
                base_grp = f"{base_grp}_PORT"
            return (base_grp, "HDMI")

    # 7. RGMII Ethernet TX / RX
    m_rtx = _RE_RGMII_TX.match(u_primary)
    if m_rtx:
        pref = m_rtx.group(1).upper()
        grp = f"{pref}_TX" if pref.startswith(("RGMII", "GMAC", "ETH", "MAC")) else f"RGMII_{pref}_TX"
        return (grp, "RGMII_TX")

    m_rrx = _RE_RGMII_RX.match(u_primary)
    if m_rrx:
        pref = m_rrx.group(1).upper()
        grp = f"{pref}_RX" if pref.startswith(("RGMII", "GMAC", "ETH", "MAC")) else f"RGMII_{pref}_RX"
        return (grp, "RGMII_RX")

    # 8. Ultra-High-Speed Serial (USB3 SuperSpeed, PCIe, SATA, SerDes) intra-pair skew
    if _RE_SERDES_PRIMARY.match(u_primary):
        m_pair = _RE_SERDES_PAIR_BASE.match(u_primary)
        if m_pair:
            pair_base = m_pair.group(1).rstrip("_")
            return (pair_base, "USB3_SERDES")

    return None


def _net_total_copper_length_mil(
    lines: list[LinePrimitive],
    arcs: list[ArcPrimitive],
) -> float:
    return sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in lines) + sum(a.length_mil for a in arcs)


def _index_primitives_by_net(
    doc: PcbDocument,
) -> tuple[
    dict[str, list[LinePrimitive]],
    dict[str, list[ArcPrimitive]],
    dict[str, list[ViaPrimitive]],
    dict[str, list[tuple[int, float, float]]],
    dict[str, list[tuple[int, float, float]]],
]:
    lines_by_net: dict[str, list[LinePrimitive]] = defaultdict(list)
    arcs_by_net: dict[str, list[ArcPrimitive]] = defaultdict(list)
    vias_by_net: dict[str, list[ViaPrimitive]] = defaultdict(list)
    pads_by_net: dict[str, list[tuple[int, float, float]]] = defaultdict(list)
    comp_anchors_by_net: dict[str, list[tuple[int, float, float]]] = defaultdict(list)

    for ln in doc.lines.values():
        if ln.net_name:
            lines_by_net[ln.net_name].append(ln)
    for ar in doc.arcs.values():
        if ar.net_name:
            arcs_by_net[ar.net_name].append(ar)
    for v in doc.vias.values():
        if v.net_name:
            vias_by_net[v.net_name].append(v)
    for pad in doc.pads.values():
        if pad.net_name:
            pads_by_net[pad.net_name].append((pad.layer_id, pad.center_x, pad.center_y))
    for cid, pmap in doc.component_pin_nets.items():
        comp = doc.components.get(cid)
        if comp is None:
            continue
        seen_nets: set[str] = set()
        for net in pmap.values():
            if net and net not in seen_nets:
                seen_nets.add(net)
                comp_anchors_by_net[net].append((comp.layer_id, comp.x, comp.y))
    return lines_by_net, arcs_by_net, vias_by_net, pads_by_net, comp_anchors_by_net


def discover_highspeed_bus_groups(
    doc: PcbDocument,
    *,
    max_skew_overrides: dict[str, float] | None = None,
) -> list[BusGroupSpec]:
    """Discover all routed high-speed bus groups on the board (skipping unrouted/stub nets < 15 mil)."""
    lines_by_net, arcs_by_net, _, _, _ = _index_primitives_by_net(doc)
    all_routed_nets = sorted(set(lines_by_net.keys()) | set(arcs_by_net.keys()))
    overrides = max_skew_overrides or {}

    grouped: dict[str, tuple[str, list[str]]] = {}
    for net in all_routed_nets:
        cls = _classify_bus_net(net)
        if cls is None:
            continue
        tot_len = _net_total_copper_length_mil(lines_by_net.get(net, []), arcs_by_net.get(net, []))
        if tot_len < MIN_ROUTED_NET_LENGTH_MIL:
            continue
        gname, btype = cls
        if gname not in grouped:
            grouped[gname] = (btype, [])
        grouped[gname][1].append(net)

    specs: list[BusGroupSpec] = []
    for gname in sorted(grouped.keys()):
        btype, nets = grouped[gname]
        if len(nets) < 2:
            continue
        budget = float(
            overrides.get(gname, overrides.get(btype, BUS_SKEW_BUDGETS_PS.get(btype, 35.0)))
        )
        specs.append(
            BusGroupSpec(
                group_name=gname,
                bus_type=btype,
                nets=sorted(nets),
                max_allowed_skew_ps=budget,
            )
        )
    return specs


# ---------------------------------------------------------------------------
# Per-Net Picosecond Time-of-Flight & Via Z-Span Delay
# ---------------------------------------------------------------------------
def _infer_via_in_pad_surface_layer(
    vx: float,
    vy: float,
    touched_layers: list[int],
    net_pads: list[tuple[int, float, float]],
    net_comp_anchors: list[tuple[int, float, float]],
    profiles: dict[int, LayerTimingProfile],
) -> int | None:
    """When a through-hole via touches only one inner routing layer, infer the surface BGA/SMD pad layer."""
    if len(touched_layers) != 1:
        return None
    inner_prof = profiles.get(touched_layers[0])
    if inner_prof is None or inner_prof.is_outer:
        return None
    # If expanded pads exist on this net, check if an outer pad sits on the via (already checked at 12 mil; allow 20 mil)
    if net_pads:
        for plid, px, py in net_pads:
            pprof = profiles.get(plid)
            if pprof is not None and pprof.is_outer and math.hypot(px - vx, py - vy) <= 22.0:
                return plid
        return None
    # When standalone .epcb2 lacks expanded footprint pads, pick the nearest connected outer-layer component
    outer_anchors = [
        (clid, cx, cy)
        for clid, cx, cy in net_comp_anchors
        if clid in profiles and profiles[clid].is_outer
    ]
    if not outer_anchors:
        return None
    nearest_clid, _, _ = min(outer_anchors, key=lambda it: math.hypot(it[1] - vx, it[2] - vy))
    return nearest_clid


def _compute_net_timing_metric(
    net_name: str,
    nlines: list[LinePrimitive],
    narcs: list[ArcPrimitive],
    nvias: list[ViaPrimitive],
    net_pads: list[tuple[int, float, float]],
    net_comp_anchors: list[tuple[int, float, float]],
    profiles: dict[int, LayerTimingProfile],
    default_via_z_tpd: float,
) -> NetTimingMetric:
    """Compute exact per-layer length, trace ToF (ps), and via Z-delay (ps) for a single net."""
    len_by_layer: dict[int, float] = defaultdict(float)
    outer_len = 0.0
    inner_len = 0.0
    trace_tof_ps = 0.0
    width_len_sum = 0.0
    total_len = 0.0

    # Collect endpoint coordinates by layer for fast via-to-layer attachment detection
    endpoints_by_layer: dict[int, list[tuple[float, float]]] = defaultdict(list)

    for ln in nlines:
        seg_len = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
        if seg_len <= 1e-6:
            continue
        lid = ln.layer_id
        w = ln.width if ln.width > 0.0 else 5.0
        len_by_layer[lid] += seg_len
        total_len += seg_len
        width_len_sum += w * seg_len
        prof = profiles.get(lid)
        if prof is not None:
            tpd = prof.tpd_ps_per_mil(w)
            if prof.is_outer:
                outer_len += seg_len
            else:
                inner_len += seg_len
        else:
            is_out = lid in (1, 2)
            tpd = 0.151 if is_out else 0.1737
            if is_out:
                outer_len += seg_len
            else:
                inner_len += seg_len
        trace_tof_ps += seg_len * tpd
        endpoints_by_layer[lid].append((ln.start_x, ln.start_y))
        endpoints_by_layer[lid].append((ln.end_x, ln.end_y))

    for ar in narcs:
        arc_len = ar.length_mil
        if arc_len <= 1e-6:
            continue
        lid = ar.layer_id
        w = ar.width if ar.width > 0.0 else 5.0
        len_by_layer[lid] += arc_len
        total_len += arc_len
        width_len_sum += w * arc_len
        prof = profiles.get(lid)
        if prof is not None:
            tpd = prof.tpd_ps_per_mil(w)
            if prof.is_outer:
                outer_len += arc_len
            else:
                inner_len += arc_len
        else:
            is_out = lid in (1, 2)
            tpd = 0.151 if is_out else 0.1737
            if is_out:
                outer_len += arc_len
            else:
                inner_len += arc_len
        trace_tof_ps += arc_len * tpd
        endpoints_by_layer[lid].append((ar.start_x, ar.start_y))
        endpoints_by_layer[lid].append((ar.end_x, ar.end_y))

    for plid, px, py in net_pads:
        if plid in profiles:
            endpoints_by_layer[plid].append((px, py))

    # Via Z-delay: inspect copper layers with a line/arc/pad endpoint within 12 mil of each via
    via_z_delay_ps = 0.0
    transition_via_count = 0
    tol2 = VIA_ENDPOINT_TOL_MIL * VIA_ENDPOINT_TOL_MIL
    if nvias and endpoints_by_layer:
        for v in nvias:
            vx, vy = v.center_x, v.center_y
            touched_layers: list[int] = []
            for lid, pts in endpoints_by_layer.items():
                if lid not in profiles:
                    continue
                if any((px - vx) * (px - vx) + (py - vy) * (py - vy) <= tol2 for px, py in pts):
                    touched_layers.append(lid)
            # T-junction fallback: if via lies mid-segment on a copper layer without an endpoint
            if len(touched_layers) < 2:
                vpt = Point(vx, vy)
                for ln in nlines:
                    if ln.layer_id in profiles and ln.layer_id not in touched_layers:
                        if (
                            min(ln.start_x, ln.end_x) - VIA_ENDPOINT_TOL_MIL <= vx <= max(ln.start_x, ln.end_x) + VIA_ENDPOINT_TOL_MIL
                            and min(ln.start_y, ln.end_y) - VIA_ENDPOINT_TOL_MIL <= vy <= max(ln.start_y, ln.end_y) + VIA_ENDPOINT_TOL_MIL
                        ):
                            if LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(vpt) <= VIA_ENDPOINT_TOL_MIL:
                                touched_layers.append(ln.layer_id)
            # BGA via-in-pad fallback when standalone .epcb2 omits expanded footprint pads
            if len(touched_layers) == 1:
                inferred_outer = _infer_via_in_pad_surface_layer(
                    vx, vy, touched_layers, net_pads, net_comp_anchors, profiles
                )
                if inferred_outer is not None and inferred_outer not in touched_layers:
                    touched_layers.append(inferred_outer)
            if len(touched_layers) >= 2:
                zs = [profiles[l].z_mil for l in touched_layers]
                z_span_mil = abs(max(zs) - min(zs))
                if z_span_mil > 0.1:
                    transition_via_count += 1
                    via_z_delay_ps += z_span_mil * default_via_z_tpd + VIA_TRANSITION_CAP_LOAD_PS

    dom_layer = max(len_by_layer.items(), key=lambda kv: kv[1])[0] if len_by_layer else 1
    active_layers = [lid for lid, length in len_by_layer.items() if length > 1e-3]
    avg_w = (width_len_sum / total_len) if total_len > 0.0 else 5.0
    tof_ps = trace_tof_ps + via_z_delay_ps

    return NetTimingMetric(
        net_name=net_name,
        total_length_mil=round(total_len, 2),
        outer_length_mil=round(outer_len, 2),
        inner_length_mil=round(inner_len, 2),
        length_by_layer_mil={lid: round(val, 2) for lid, val in sorted(len_by_layer.items())},
        via_count=len(nvias),
        transition_via_count=transition_via_count,
        via_z_delay_ps=round(via_z_delay_ps, 2),
        trace_tof_ps=round(trace_tof_ps, 2),
        tof_ps=round(tof_ps, 2),
        dominant_layer=dom_layer,
        is_cross_layer=len(active_layers) >= 2,
        avg_width_mil=round(avg_w, 2),
    )


def _evaluate_bus_groups(
    doc: PcbDocument,
    profiles: dict[int, LayerTimingProfile],
    lines_by_net: dict[str, list[LinePrimitive]],
    arcs_by_net: dict[str, list[ArcPrimitive]],
    vias_by_net: dict[str, list[ViaPrimitive]],
    pads_by_net: dict[str, list[tuple[int, float, float]]],
    comp_anchors_by_net: dict[str, list[tuple[int, float, float]]],
    group_specs: list[BusGroupSpec],
) -> tuple[list[BusGroupTimingResult], list[BusTimingIssue]]:
    """Compute picosecond ToF metrics across all discovered bus groups and emit `BUS_GROUP_TIMING_SKEW` issues."""
    results: list[BusGroupTimingResult] = []
    issues: list[BusTimingIssue] = []

    if profiles:
        default_via_z_tpd = sum(p.via_z_tpd_ps_per_mil for p in profiles.values()) / len(profiles)
    else:
        default_via_z_tpd = math.sqrt(DEFAULT_FR4_ER) / C0_MM_PER_NS * 25.4

    for spec in group_specs:
        metrics: list[NetTimingMetric] = []
        for net in spec.nets:
            m = _compute_net_timing_metric(
                net,
                lines_by_net.get(net, []),
                arcs_by_net.get(net, []),
                vias_by_net.get(net, []),
                pads_by_net.get(net, []),
                comp_anchors_by_net.get(net, []),
                profiles,
                default_via_z_tpd,
            )
            if m.total_length_mil >= MIN_ROUTED_NET_LENGTH_MIL:
                metrics.append(m)
        if len(metrics) < 2:
            continue

        fastest = min(metrics, key=lambda m: m.tof_ps)
        slowest = max(metrics, key=lambda m: m.tof_ps)
        min_ps = fastest.tof_ps
        max_ps = slowest.tof_ps
        skew_ps = round(max_ps - min_ps, 2)

        min_len_mil = min(m.total_length_mil for m in metrics)
        max_len_mil = max(m.total_length_mil for m in metrics)
        length_skew_mil = round(max_len_mil - min_len_mil, 2)

        # Exact algebraic decomposition of ToF skew between slowest and fastest net:
        #   skew_ps = len_component_ps + velocity_skew_ps + via_skew_ps
        tot_group_len = sum(m.total_length_mil for m in metrics)
        tot_group_trace_ps = sum(m.trace_tof_ps for m in metrics)
        tpd_group_avg = (tot_group_trace_ps / tot_group_len) if tot_group_len > 0.0 else 0.165
        len_component_ps = (slowest.total_length_mil - fastest.total_length_mil) * tpd_group_avg
        velocity_skew_ps = round((slowest.trace_tof_ps - fastest.trace_tof_ps) - len_component_ps, 2)
        via_skew_ps = round(slowest.via_z_delay_ps - fastest.via_z_delay_ps, 2)

        vel_share = (abs(velocity_skew_ps) / skew_ps) if skew_ps > 1e-6 else 0.0
        cross_layer_velocity_trap = bool(
            (length_skew_mil <= 120.0 and skew_ps > spec.max_allowed_skew_ps)
            or (skew_ps >= 3.0 and abs(velocity_skew_ps) >= 1.5 and vel_share >= 0.25)
        )
        passed = skew_ps <= spec.max_allowed_skew_ps

        res = BusGroupTimingResult(
            group_name=spec.group_name,
            bus_type=spec.bus_type,
            max_allowed_skew_ps=spec.max_allowed_skew_ps,
            net_count=len(metrics),
            min_ps=round(min_ps, 2),
            max_ps=round(max_ps, 2),
            skew_ps=skew_ps,
            min_length_mil=round(min_len_mil, 2),
            max_length_mil=round(max_len_mil, 2),
            length_skew_mil=length_skew_mil,
            velocity_skew_ps=velocity_skew_ps,
            via_skew_ps=via_skew_ps,
            cross_layer_velocity_trap=cross_layer_velocity_trap,
            shortest_net=fastest.net_name,
            longest_net=slowest.net_name,
            passed=passed,
            nets=metrics,
        )
        results.append(res)

        if not passed:
            severity = "CRITICAL" if skew_ps > 2.0 * spec.max_allowed_skew_ps else "WARNING"
            trap_note = (
                f"；触发跨层传播速度陷阱（外层微带 vs 内层带状线波速差贡献 {velocity_skew_ps:+.1f} ps，过孔 Z 延迟差 {via_skew_ps:+.1f} ps，"
                f"物理长度差仅 {length_skew_mil:.1f} mil 却产生 {skew_ps:.1f} ps 时序偏斜）"
                if cross_layer_velocity_trap
                else ""
            )
            # Representative coordinate on the slowest net
            loc: tuple[float, float] | None = None
            sl_lines = lines_by_net.get(slowest.net_name, [])
            if sl_lines:
                mid_l = sl_lines[len(sl_lines) // 2]
                loc = (round(0.5 * (mid_l.start_x + mid_l.end_x), 1), round(0.5 * (mid_l.start_y + mid_l.end_y), 1))

            issues.append(
                BusTimingIssue(
                    code="BUS_GROUP_TIMING_SKEW",
                    severity=severity,
                    confidence="CONFIRMED",
                    category="hs_bus_timing",
                    message=(
                        f"高速总线飞行时间偏斜超标 [{spec.group_name} / {spec.bus_type}]："
                        f"{len(metrics)} 根信号实测时延跨度 {min_ps:.1f}~{max_ps:.1f} ps，"
                        f"总偏斜 {skew_ps:.1f} ps > 规范上限 {spec.max_allowed_skew_ps:.1f} ps "
                        f"（最快 {fastest.net_name} {fastest.total_length_mil:.0f} mil/L{fastest.dominant_layer}，"
                        f"最慢 {slowest.net_name} {slowest.total_length_mil:.0f} mil/L{slowest.dominant_layer}）"
                        f"{trap_note}；建议按皮秒等时（而非仅等长）执行蛇形延时补偿"
                    ),
                    net_name=slowest.net_name,
                    location_mil=loc,
                    metrics={
                        "group_name": spec.group_name,
                        "bus_type": spec.bus_type,
                        "net_count": len(metrics),
                        "min_ps": round(min_ps, 2),
                        "max_ps": round(max_ps, 2),
                        "skew_ps": skew_ps,
                        "max_allowed_skew_ps": spec.max_allowed_skew_ps,
                        "length_skew_mil": length_skew_mil,
                        "velocity_skew_ps": velocity_skew_ps,
                        "via_skew_ps": via_skew_ps,
                        "cross_layer_velocity_trap": cross_layer_velocity_trap,
                        "shortest_net": fastest.net_name,
                        "longest_net": slowest.net_name,
                    },
                )
            )

    return results, issues


# ---------------------------------------------------------------------------
# 3. 8-Layer Stripline Dual-Reference-Plane Split Audit
# ---------------------------------------------------------------------------
def _estimate_board_area_mil2(doc: PcbDocument) -> float:
    """Compute PCB board area in mil^2 from board outline (falling back to routed bbox)."""
    if doc.board_outline:
        xs = [ln.start_x for ln in doc.board_outline] + [ln.end_x for ln in doc.board_outline]
        ys = [ln.start_y for ln in doc.board_outline] + [ln.end_y for ln in doc.board_outline]
        if xs and ys:
            area = (max(xs) - min(xs)) * (max(ys) - min(ys))
            if area > 1000.0:
                return area
    xs = [ln.start_x for ln in doc.lines.values()] + [ln.end_x for ln in doc.lines.values()]
    ys = [ln.start_y for ln in doc.lines.values()] + [ln.end_y for ln in doc.lines.values()]
    if xs and ys:
        return max((max(xs) - min(xs)) * (max(ys) - min(ys)), 1.0)
    return 1.0


def _parse_pour_complex_fast(complex_path: list[Any]) -> BaseGeometry | None:
    """Fast parser for EasyEDA POURED polygons with hundreds of disjoint via-antipad holes.

    Constructs `Polygon(outer_ring, hole_rings)` directly (~10x faster than `outer.difference(unary_union(holes))`)
    and automatically falls back to `parse_complex_polygon` whenever holes overlap or touch the exterior.
    """
    if not complex_path:
        return None
    if not isinstance(complex_path[0], list):
        return parse_single_polygon(complex_path)
    if len(complex_path) == 1:
        return parse_single_polygon(complex_path[0])

    outer = parse_single_polygon(complex_path[0])
    if outer is None or outer.is_empty:
        return None
    hole_rings = []
    for sub in complex_path[1:]:
        hp = parse_single_polygon(sub)
        if hp is not None and not hp.is_empty:
            hole_rings.append(hp.exterior.coords)
    if not hole_rings:
        return outer
    try:
        fast_poly = Polygon(outer.exterior.coords, hole_rings)
        if fast_poly.is_valid and not fast_poly.is_empty:
            return fast_poly
    except (GEOSException, ValueError, TypeError) as exc:
        logging.getLogger(__name__).debug("Fast pour hole polygon assembly fell back to complex parser: %s", exc)
    return parse_complex_polygon(complex_path)


def _build_layer_all_planes_fast(doc: PcbDocument, layer_ids: set[int]) -> dict[int, list[BaseGeometry]]:
    """Parse all pours/poured/fills for the requested layers in ONE single pass over document primitives."""
    pours_by_id: dict[str, tuple[int, Any]] = {}
    pours_by_layer: dict[int, set[str]] = defaultdict(set)
    for pid, pr in doc.pours.items():
        if pr.layer_id in layer_ids:
            pours_by_id[pid] = (pr.layer_id, pr.path)
            pours_by_layer[pr.layer_id].add(pid)

    polys_by_layer: dict[int, list[BaseGeometry]] = defaultdict(list)
    used_pours: set[str] = set()

    for pd in doc.poured.values():
        info = pours_by_id.get(pd.target_pour_id)
        if info is None:
            continue
        lid, parent_path = info
        used_pours.add(pd.target_pour_id)
        parent_poly = parse_complex_polygon(parent_path)
        parent_span = 0.0
        if parent_poly is not None and not parent_poly.is_empty:
            px0, py0, px1, py1 = parent_poly.bounds
            parent_span = max(px1 - px0, py1 - py0)
        for fill in pd.fills:
            if fill.get("fill") is False:
                continue
            g = _parse_pour_complex_fast(fill.get("path") or [])
            if g is None or g.is_empty:
                continue
            if parent_span > 50.0:
                gx0, gy0, gx1, gy1 = g.bounds
                g_span = max(gx1 - gx0, gy1 - gy0)
                if g_span > 1.0 and 6.0 <= (parent_span / g_span) <= 15.0:
                    g = affinity.scale(g, xfact=10.0, yfact=10.0, origin=(0.0, 0.0))
            polys_by_layer[lid].append(g)

    # Fallback for pours without cached POURED fills
    for lid, pids in pours_by_layer.items():
        for pid in pids - used_pours:
            g = _parse_pour_complex_fast(pours_by_id[pid][1])
            if g is not None and not g.is_empty:
                polys_by_layer[lid].append(g)

    # Include solid / grid / internal-plane copper FILLs
    for fl in doc.fills.values():
        if fl.layer_id in layer_ids and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                polys_by_layer[fl.layer_id].append(fg)

    # Flatten MultiPolygons into individual Polygons for crisp STRtree queries
    flat_by_layer: dict[int, list[BaseGeometry]] = {}
    for lid in layer_ids:
        flat: list[BaseGeometry] = []
        for g in polys_by_layer.get(lid, []):
            if g.is_empty:
                continue
            if g.geom_type == "Polygon":
                flat.append(g)
            elif hasattr(g, "geoms"):
                for sub in g.geoms:
                    if not sub.is_empty and sub.geom_type == "Polygon":
                        flat.append(sub)
        flat_by_layer[lid] = flat
    return flat_by_layer


def _clip_plane_to_bbox(poly: BaseGeometry, x0: float, y0: float, x1: float, y1: float) -> BaseGeometry:
    try:
        clipped = clip_by_rect(poly, x0, y0, x1, y1)
        return clipped if not clipped.is_empty else Polygon()
    except Exception:
        return poly.intersection(box(x0, y0, x1, y1))


def _audit_stripline_dual_reference_splits(
    doc: PcbDocument,
    profiles: dict[int, LayerTimingProfile],
    lines_by_net: dict[str, list[LinePrimitive]],
    arcs_by_net: dict[str, list[ArcPrimitive]],
    vias_by_net: dict[str, list[ViaPrimitive]],
    hs_bus_nets: set[str],
) -> list[BusTimingIssue]:
    """Audit inner stripline high-speed bus traces against BOTH upper & lower adjacent reference planes."""
    issues: list[BusTimingIssue] = []
    copper_layers = doc.copper_layer_ids()
    if len(copper_layers) < 5 or not hs_bus_nets:
        return issues

    inner_layers = [lid for lid in copper_layers[1:-1] if lid in profiles]
    if not inner_layers:
        return issues

    # Collect inner-layer high-speed traces first so we only build planes actually adjacent to routed HS nets
    hs_segs_by_net_layer: dict[tuple[str, int], list[LineString]] = defaultdict(list)
    active_inner_layers: set[int] = set()
    for net in sorted(hs_bus_nets):
        for ln in lines_by_net.get(net, []):
            if ln.layer_id in inner_layers:
                ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if ls.length >= 2.0:
                    hs_segs_by_net_layer[(net, ln.layer_id)].append(ls)
                    active_inner_layers.add(ln.layer_id)
        for ar in arcs_by_net.get(net, []):
            if ar.layer_id in inner_layers:
                ls = arc_to_linestring(ar, segments=10)
                if ls.length >= 2.0:
                    hs_segs_by_net_layer[(net, ar.layer_id)].append(ls)
                    active_inner_layers.add(ar.layer_id)

    if not active_inner_layers:
        return issues

    # Determine which layers need pour/fill coverage evaluation (active inner layers + their upper/lower neighbors)
    layers_to_inspect: set[int] = set(active_inner_layers)
    for lid in active_inner_layers:
        prof = profiles[lid]
        if prof.upper_ref_layer is not None:
            layers_to_inspect.add(prof.upper_ref_layer)
        if prof.lower_ref_layer is not None:
            layers_to_inspect.add(prof.lower_ref_layer)

    board_area = _estimate_board_area_mil2(doc)
    polys_by_layer = _build_layer_all_planes_fast(doc, layers_to_inspect)

    # Identify qualifying plane layers (>= 15% board coverage, or declared PLANE with copper)
    plane_coverage: dict[int, float] = {}
    is_plane_layer: dict[int, bool] = {}
    plane_trees: dict[int, STRtree] = {}
    plane_preps: dict[int, list[Any]] = {}
    for lid in layers_to_inspect:
        plist = polys_by_layer.get(lid, [])
        tot_area = sum(p.area for p in plist)
        cov = tot_area / board_area if board_area > 0.0 else 0.0
        plane_coverage[lid] = cov
        linfo = doc.layers.get(lid)
        declared_plane = bool(linfo is not None and linfo.layer_type.upper() == "PLANE" and tot_area > 0.0)
        qualifies = (cov >= PLANE_MIN_BOARD_COVERAGE_RATIO) or declared_plane
        is_plane_layer[lid] = qualifies
        if qualifies and plist:
            plane_trees[lid] = STRtree(plist)
            plane_preps[lid] = [prep(p) for p in plist]

    # Map pads by net for small antipad exemption at endpoints
    pads_by_net: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for pad in doc.pads.values():
        if pad.net_name in hs_bus_nets:
            pads_by_net[pad.net_name].append((pad.center_x, pad.center_y))

    for (net, sig_lid), segs in sorted(hs_segs_by_net_layer.items()):
        # Skip if sig_lid itself is predominantly a solid plane layer (>= 40% poured) rather than a signal layer
        if plane_coverage.get(sig_lid, 0.0) >= 0.40:
            continue

        prof = profiles[sig_lid]
        cand_refs: list[int] = []
        if prof.upper_ref_layer is not None and is_plane_layer.get(prof.upper_ref_layer, False):
            cand_refs.append(prof.upper_ref_layer)
        if prof.lower_ref_layer is not None and is_plane_layer.get(prof.lower_ref_layer, False):
            cand_refs.append(prof.lower_ref_layer)
        if not cand_refs:
            continue

        # Exempt normal pad/via clearance antipads belonging to this net
        exempt_discs = [Point(px, py).buffer(DUAL_REF_ANTIPAD_EXEMPT_MIL) for px, py in pads_by_net.get(net, [])] + [
            Point(v.center_x, v.center_y).buffer(DUAL_REF_ANTIPAD_EXEMPT_MIL) for v in vias_by_net.get(net, [])
        ]
        exempt_union = unary_union(exempt_discs) if exempt_discs else None

        missing_refs: list[int] = []
        uncov_geoms_by_ref: dict[int, BaseGeometry] = {}
        uncov_stats_by_ref: dict[int, dict[str, float]] = {}
        worst_gap_mil = 0.0
        worst_total_mil = 0.0
        worst_mid: tuple[float, float] | None = None

        for rlid in cand_refs:
            plist = polys_by_layer.get(rlid, [])
            if not plist:
                continue
            tree = plane_trees[rlid]
            preps = plane_preps[rlid]

            # Fast pre-filter: pure R-tree bbox query + GEOS PreparedGeometry contains (microseconds!)
            suspect_segs: list[LineString] = []
            for ls in segs:
                cand_idxs = tree.query(ls)
                if len(cand_idxs) == 0:
                    suspect_segs.append(ls)
                    continue
                if any(preps[int(ci)].contains(ls) for ci in cand_idxs):
                    continue
                suspect_segs.append(ls)

            if not suspect_segs:
                continue

            # Clip plane polygons tightly around each suspect segment to avoid dragging hundreds of unrelated antipad holes
            uncov_pieces: list[LineString] = []
            pad_b = 3.0
            for ls in suspect_segs:
                seg_clean: BaseGeometry = ls
                if exempt_union is not None and not exempt_union.is_empty:
                    seg_clean = ls.difference(exempt_union)
                    if seg_clean.is_empty:
                        continue
                sx0, sy0, sx1, sy1 = seg_clean.bounds
                cand_idxs = tree.query(box(sx0 - pad_b, sy0 - pad_b, sx1 + pad_b, sy1 + pad_b))
                if len(cand_idxs) == 0:
                    rem = seg_clean
                else:
                    clipped_polys = []
                    for ci in cand_idxs:
                        cp = _clip_plane_to_bbox(plist[int(ci)], sx0 - pad_b, sy0 - pad_b, sx1 + pad_b, sy1 + pad_b)
                        if not cp.is_empty:
                            clipped_polys.append(cp)
                    if not clipped_polys:
                        rem = seg_clean
                    else:
                        local_plane = clipped_polys[0] if len(clipped_polys) == 1 else unary_union(clipped_polys)
                        rem = seg_clean.difference(local_plane)
                if rem.is_empty:
                    continue
                if isinstance(rem, LineString):
                    uncov_pieces.append(rem)
                elif hasattr(rem, "geoms"):
                    for gpart in rem.geoms:
                        if isinstance(gpart, LineString) and not gpart.is_empty:
                            uncov_pieces.append(gpart)

            if not uncov_pieces:
                continue
            uncov = MultiLineString(uncov_pieces) if len(uncov_pieces) > 1 else uncov_pieces[0]
            if uncov.length < DUAL_REF_MIN_SINGLE_GAP_MIL:
                continue

            # Merge contiguous uncovered pieces so gaps spanning multiple segments/arcs are measured accurately
            merged = linemerge(uncov) if uncov.geom_type == "MultiLineString" else uncov
            parts = [merged] if isinstance(merged, LineString) else list(getattr(merged, "geoms", []))
            tot_u = 0.0
            max_u = 0.0
            side_mid: tuple[float, float] | None = None
            for part in parts:
                if not isinstance(part, LineString):
                    continue
                plen = part.length
                if plen >= DUAL_REF_SLIVER_MIN_MIL:
                    tot_u += plen
                    if plen > max_u:
                        max_u = plen
                        mpt = part.interpolate(0.5, normalized=True)
                        side_mid = (round(mpt.x, 1), round(mpt.y, 1))

            if tot_u >= DUAL_REF_MIN_TOTAL_UNCOV_MIL and max_u >= DUAL_REF_MIN_SINGLE_GAP_MIL:
                missing_refs.append(rlid)
                uncov_geoms_by_ref[rlid] = merged
                uncov_stats_by_ref[rlid] = {
                    "total_uncovered_mil": round(tot_u, 1),
                    "max_gap_mil": round(max_u, 1),
                }
                if max_u > worst_gap_mil:
                    worst_gap_mil = max_u
                    worst_total_mil = tot_u
                    worst_mid = side_mid

        if not missing_refs or worst_mid is None:
            continue

        simultaneous_dual = False
        if len(missing_refs) >= 2:
            g0 = uncov_geoms_by_ref[missing_refs[0]]
            g1 = uncov_geoms_by_ref[missing_refs[1]]
            ov = g0.intersection(g1)
            simultaneous_dual = (not ov.is_empty) and (ov.length >= 25.0)

        severity = (
            "CRITICAL"
            if (simultaneous_dual or len(missing_refs) >= 2 or worst_gap_mil >= DUAL_REF_CRITICAL_GAP_MIL)
            else "WARNING"
        )
        ref_desc = " 与 ".join(
            f"L{r}({doc.layers[r].layer_name if r in doc.layers else r})" for r in missing_refs
        )
        sig_name = doc.layers[sig_lid].layer_name if sig_lid in doc.layers else f"L{sig_lid}"
        dual_note = "（上下双参考平面同时割裂，特征阻抗剧烈突变！）" if simultaneous_dual else ""
        issues.append(
            BusTimingIssue(
                code="STRIPLINE_DUAL_REF_PLANE_SPLIT",
                severity=severity,
                confidence="CONFIRMED",
                category="hs_bus_timing",
                message=(
                    f"多层带状线双参考平面跨分割：高速线 '{net}' 位于内层 L{sig_lid}({sig_name})，"
                    f"其紧邻参考平面 {ref_desc} 出现最大单段 {worst_gap_mil:.1f} mil "
                    f"({worst_gap_mil * MIL_TO_MM:.2f} mm，累计 {worst_total_mil:.1f} mil) 铜皮空洞/电源岛割槽 "
                    f"@ {worst_mid} mil{dual_note}；带状线由上下双平面共同构成回流路径，单侧参考缺失将引发阻抗突变与串扰恶化"
                ),
                net_name=net,
                location_mil=worst_mid,
                metrics={
                    "signal_layer": sig_lid,
                    "missing_ref_layers": missing_refs,
                    "upper_ref_layer": prof.upper_ref_layer,
                    "lower_ref_layer": prof.lower_ref_layer,
                    "gap_mil": round(worst_gap_mil, 1),
                    "total_uncovered_mil": round(worst_total_mil, 1),
                    "simultaneous_dual_split": simultaneous_dual,
                    "uncovered_by_ref_layer": uncov_stats_by_ref,
                },
            )
        )

    return issues


# ---------------------------------------------------------------------------
# 4. High-Speed Via Stub Resonance Audit
# ---------------------------------------------------------------------------
def _classify_via_stub_protocol(net_name: str) -> str | None:
    """Return GHz protocol class for via-stub resonance checking, or `None` for non-GHz nets."""
    if _is_power_or_ground(net_name):
        return None
    u_full = net_name.strip().upper()
    u_prim = u_full.split("/")[0].strip()

    # Ultra-high-speed 5–8+ Gbps serial (USB3 SuperSpeed, PCIe, SATA, SerDes)
    if _RE_SERDES_PRIMARY.match(u_prim):
        if "PCIE" in u_prim:
            return "PCIE"
        return "USB3_SERDES"

    # HDMI TX TMDS data/clock (1.5–6 Gbps)
    if "HDMI" in u_prim and not any(ex in u_prim for ex in _HDMI_EXCLUDE_TOKENS):
        if _RE_HDMI_DATA_CLK.match(u_prim):
            return "HDMI"

    # MIPI DSI / CSI high-speed differential lanes (1–2.5 Gbps)
    if not any(ex in u_prim for ex in _MIPI_EXCLUDE_TOKENS):
        if _RE_MIPI_DSI.match(u_prim) or _RE_MIPI_CSI.match(u_prim):
            return "MIPI"

    # LPDDR4 / DDR4 high-speed data/strobe/clk (1.6–4.2 Gbps)
    if _RE_DDR_PREFIX.match(u_prim):
        if not any(ex in u_prim for ex in ("RESET", "RST", "ZQ", "VREF", "ALERT")):
            return "LPDDR4"

    return None


def _suggest_deeper_signal_layer(
    profiles: dict[int, LayerTimingProfile],
    copper_layers: list[int],
    start_layer: int,
    stub_is_bottom_side: bool,
) -> int | None:
    """Suggest an inner signal layer closer to the opposite outer surface to shrink the unused barrel stub."""
    if len(copper_layers) < 6:
        return None
    inner_cands = [
        lid
        for lid in copper_layers[1:-1]
        if lid != start_layer
        and lid in profiles
        and profiles[lid].layer_type.upper() != "PLANE"
        and not any(tok in profiles[lid].layer_name.upper() for tok in ("GND", "VCC", "VDD", "PWR", "PLANE"))
    ]
    if not inner_cands:
        inner_cands = [lid for lid in copper_layers[1:-1] if lid != start_layer and lid in profiles]
    if not inner_cands:
        return None
    if stub_is_bottom_side:
        return max(inner_cands, key=lambda l: profiles[l].z_mil)
    return min(inner_cands, key=lambda l: profiles[l].z_mil)


def _audit_highspeed_via_stubs(
    doc: PcbDocument,
    profiles: dict[int, LayerTimingProfile],
    lines_by_net: dict[str, list[LinePrimitive]],
    arcs_by_net: dict[str, list[ArcPrimitive]],
    vias_by_net: dict[str, list[ViaPrimitive]],
    pads_by_net: dict[str, list[tuple[int, float, float]]],
    comp_anchors_by_net: dict[str, list[tuple[int, float, float]]],
) -> tuple[list[ViaStubFinding], list[BusTimingIssue]]:
    """Audit through-hole NORMAL vias on GHz nets for hanging copper barrel stub resonances."""
    findings: list[ViaStubFinding] = []
    issues: list[BusTimingIssue] = []

    copper_layers = doc.copper_layer_ids()
    if len(copper_layers) < 4 or not profiles:
        return findings, issues

    z_top = profiles[copper_layers[0]].z_mil
    z_bot = profiles[copper_layers[-1]].z_mil
    board_er = sum(p.er for p in profiles.values()) / len(profiles)

    for net, nvias in sorted(vias_by_net.items()):
        proto = _classify_via_stub_protocol(net)
        if proto is None:
            continue
        normal_vias = [v for v in nvias if str(v.via_type).upper() == "NORMAL"]
        if not normal_vias:
            continue

        # Build an STRtree of this net's routed segments/arcs + SMD pads
        geoms: list[BaseGeometry] = []
        geom_layers: list[int] = []
        for ln in lines_by_net.get(net, []):
            if ln.layer_id in profiles:
                geoms.append(LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]))
                geom_layers.append(ln.layer_id)
        for ar in arcs_by_net.get(net, []):
            if ar.layer_id in profiles:
                geoms.append(arc_to_linestring(ar, segments=10))
                geom_layers.append(ar.layer_id)
        net_pads = pads_by_net.get(net, [])
        for plid, px, py in net_pads:
            if plid in profiles:
                geoms.append(Point(px, py))
                geom_layers.append(plid)

        if not geoms:
            continue
        tree = STRtree(geoms)
        net_comp_anchors = comp_anchors_by_net.get(net, [])

        worst_entry: tuple[float, str, ViaPrimitive, list[int], float, float, bool] | None = None
        affected_count = 0

        for v in normal_vias:
            tol = max(v.via_diameter * 0.6, VIA_ENDPOINT_TOL_MIL)
            query_disc = Point(v.center_x, v.center_y).buffer(tol)
            hit_idxs = tree.query(query_disc, predicate="intersects")
            if len(hit_idxs) == 0:
                continue
            conn_layers = sorted({geom_layers[int(i)] for i in hit_idxs}, key=lambda l: profiles[l].z_mil)
            if len(conn_layers) == 1:
                inferred_outer = _infer_via_in_pad_surface_layer(
                    v.center_x, v.center_y, conn_layers, net_pads, net_comp_anchors, profiles
                )
                if inferred_outer is not None and inferred_outer not in conn_layers:
                    conn_layers = sorted(conn_layers + [inferred_outer], key=lambda l: profiles[l].z_mil)
            if len(conn_layers) < 2:
                continue

            z_a = profiles[conn_layers[0]].z_mil
            z_b = profiles[conn_layers[-1]].z_mil
            stub_top_mil = max(z_a - z_top, 0.0)
            stub_bot_mil = max(z_bot - z_b, 0.0)
            stub_is_bot = stub_bot_mil >= stub_top_mil
            stub_mil = max(stub_top_mil, stub_bot_mil)
            if stub_mil < 25.0:
                continue

            stub_mm = stub_mil * MIL_TO_MM
            # Exact unloaded quarter-wave resonance notch (GHz) and lambda_g/16 SI roll-off onset knee (GHz)
            f_notch_ghz = C0_MM_PER_NS / (4.0 * stub_mm * math.sqrt(max(board_er, 1.0)))
            f_onset_ghz = f_notch_ghz / 4.0

            sev: str | None = None
            if proto in ("USB3_SERDES", "PCIE"):
                if f_notch_ghz < 5.0 or f_onset_ghz < 5.0:
                    sev = "CRITICAL"
                elif f_notch_ghz < 8.0 or f_onset_ghz < 8.0:
                    sev = "WARNING"
            else:  # HDMI / MIPI / LPDDR4 (1.5–3.4 Gbps)
                if stub_mil >= 35.0 and (f_notch_ghz < 4.5 or f_onset_ghz < 4.5):
                    sev = "WARNING"

            if sev is None:
                continue
            affected_count += 1
            if worst_entry is None or stub_mil > worst_entry[0]:
                worst_entry = (stub_mil, sev, v, conn_layers, f_notch_ghz, f_onset_ghz, stub_is_bot)

        if worst_entry is None:
            continue

        stub_mil, sev, wv, conn_layers, f_notch_ghz, f_onset_ghz, stub_is_bot = worst_entry
        stub_mm = stub_mil * MIL_TO_MM
        loc = (round(wv.center_x, 1), round(wv.center_y, 1))
        rec_layer = _suggest_deeper_signal_layer(profiles, copper_layers, conn_layers[0], stub_is_bot)

        vf = ViaStubFinding(
            net_name=net,
            protocol_class=proto,
            severity=sev,
            worst_via_id=wv.id,
            location_mil=loc,
            connected_layers=conn_layers,
            stub_mil=round(stub_mil, 1),
            stub_mm=round(stub_mm, 2),
            f_notch_ghz=round(f_notch_ghz, 2),
            f_onset_ghz=round(f_onset_ghz, 2),
            affected_via_count=affected_count,
            recommended_layer=rec_layer,
        )
        findings.append(vf)

        conn_str = "↔".join(f"L{l}" for l in conn_layers)
        rec_txt = (
            f"建议改走更靠近底层的内层 L{rec_layer}（大幅缩短悬空残桩）或采用背钻 (Backdrill)/盲埋孔工艺"
            if rec_layer is not None
            else "建议改走靠近对侧表层的内层或采用背钻 (Backdrill)/盲埋孔工艺"
        )
        issues.append(
            BusTimingIssue(
                code="HS_VIA_STUB_RESONANCE",
                severity=sev,
                confidence="CONFIRMED",
                category="hs_bus_timing",
                message=(
                    f"高速过孔残桩谐振风险 [{proto}]：'{net}' 在 {loc} mil 等 {affected_count} 处通孔仅连接 {conn_str}，"
                    f"留有 {stub_mil:.1f} mil ({stub_mm:.2f} mm) 悬空镀铜残桩（四分之一波长陷波 f_notch={f_notch_ghz:.1f} GHz，"
                    f"高频反射/插损恶化起算点 f_onset={f_onset_ghz:.1f} GHz），易造成高速眼图闭合；{rec_txt}"
                ),
                net_name=net,
                location_mil=loc,
                metrics={
                    "protocol_class": proto,
                    "connected_layers": conn_layers,
                    "stub_mil": round(stub_mil, 1),
                    "stub_mm": round(stub_mm, 2),
                    "f_notch_ghz": round(f_notch_ghz, 2),
                    "f_onset_ghz": round(f_onset_ghz, 2),
                    "affected_via_count": affected_count,
                    "recommended_layer": rec_layer,
                },
            )
        )

    return findings, issues


# ---------------------------------------------------------------------------
# 5. Public Top-Level Entry Points
# ---------------------------------------------------------------------------
def audit_highspeed_bus_timing(
    doc: PcbDocument,
    *,
    max_skew_overrides: dict[str, float] | None = None,
) -> BusTimingReport:
    """Run complete multilayer high-speed bus timing, dual-reference-plane split, and via-stub resonance audit."""
    profiles = build_stackup_layer_profiles(doc)
    copper_layers = doc.copper_layer_ids() or list(profiles.keys())
    total_thk = (
        profiles[copper_layers[-1]].total_board_thickness_mil
        if (copper_layers and copper_layers[-1] in profiles)
        else DEFAULT_BOARD_THICKNESS_MIL
    )

    lines_by_net, arcs_by_net, vias_by_net, pads_by_net, comp_anchors_by_net = _index_primitives_by_net(doc)
    group_specs = discover_highspeed_bus_groups(doc, max_skew_overrides=max_skew_overrides)

    # 1. Picosecond Time-of-Flight & cross-layer velocity trap audit
    bus_groups, timing_issues = _evaluate_bus_groups(
        doc, profiles, lines_by_net, arcs_by_net, vias_by_net, pads_by_net, comp_anchors_by_net, group_specs
    )

    # 2. 8-layer stripline dual-reference-plane split audit across all discovered HS bus nets
    hs_bus_nets = {net for spec in group_specs for net in spec.nets}
    dual_ref_issues = _audit_stripline_dual_reference_splits(
        doc, profiles, lines_by_net, arcs_by_net, vias_by_net, hs_bus_nets
    )

    # 3. High-speed GHz through-hole via stub resonance audit
    via_stubs, via_stub_issues = _audit_highspeed_via_stubs(
        doc, profiles, lines_by_net, arcs_by_net, vias_by_net, pads_by_net, comp_anchors_by_net
    )

    all_issues = timing_issues + dual_ref_issues + via_stub_issues
    return BusTimingReport(
        project_name=doc.source_path.stem if doc.source_path else "PCB",
        copper_layer_count=len(copper_layers),
        total_board_thickness_mil=round(total_thk, 2),
        layer_profiles=profiles,
        bus_groups=bus_groups,
        via_stubs=via_stubs,
        dual_ref_split_count=len(dual_ref_issues),
        timing_skew_fail_count=len(timing_issues),
        via_stub_issue_count=len(via_stub_issues),
        cross_layer_velocity_trap_count=sum(1 for g in bus_groups if g.cross_layer_velocity_trap),
        issues=all_issues,
    )


def check_highspeed_bus_timing(doc: PcbDocument) -> list[BusTimingIssue]:
    """Convenience entry point returning flat `BusTimingIssue` findings (1:1 compatible with `PreflightFinding`)."""
    return audit_highspeed_bus_timing(doc).issues
