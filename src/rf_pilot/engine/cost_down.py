"""Scenario A: Extended Library -> JLCPCB SMT Basic Library Cost-Down Engine.

Audits populated non-DNP components, classifies part library status (`Basic Part`,
`Extended Part`, `Unset / Missing Supplier Part`), matches verified Basic Parts
preserving SI value, voltage derating, and footprint, while strictly respecting:
1. RF / precision exemptions (RF chains, C0G/NP0, <100pF, <=1% tolerance, RF nH inductors);
2. Package compatibility (larger Basic package fallback flagged as MANUAL_REVIEW);
3. Cross-scenario precedence (`power_upgrade` min voltage & designator ownership).
"""

from __future__ import annotations

import logging
import subprocess
import re
from dataclasses import asdict, dataclass, field
from typing import Any

from rf_pilot.eda.lceda_cli import (
    _OFFLINE_VERIFIED_JLCPCB_CATALOG,
    _norm_part_value_token,
    search_lcsc_components,
)
from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, pad_belongs_to_comp_id
from .rf_chain import RF_NET_KEYWORDS, _build_comp_net_maps, discover_rf_chains
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    classify_component_role,
    format_capacitance,
    format_inductance,
    format_resistance,
    is_component_dnp,
    parse_capacitance_farad,
    parse_capacitor_voltage_rating,
    parse_inductance_henry,
    parse_resistance_ohm,
)

EXTENDED_PART_FEEDER_FEE_CNY = 20.0
FEEDER_FEE_REFERENCE_NOTE = "约 ¥20/款参考值，以嘉立创 SMT 下单实时计价为准"
AUTO_SWAP_SI_REL_TOL = 0.002  # Strict 0.2% nominal SI match required for silent auto-swap (blocks E96->E24 drift!)
APPROX_REVIEW_SI_REL_TOL = 0.025  # 0.2%..2.5% approximate Basic Parts routed to manual_review_rf_precision

_PACKAGE_ORDER = ("0201", "0402", "0603", "0805", "1206", "1210", "2010", "2512")
_STANDARD_2PIN_SMD_PACKAGES = frozenset(_PACKAGE_ORDER)
_CATALOG_BY_LCSC: dict[str, dict[str, Any]] = {
    str(item["lcsc_id"]).upper(): dict(item) for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG
}
_DNP_ATTR_FALSY = frozenset({"NO", "FALSE", "0", "N", "DNP", "NC", "NF", "NM", "DO NOT POPULATE", "NOT MOUNTED"})
_POT_TRIMMER_CJK_MARKERS = ("电位器", "可调电阻", "微调", "排阻", "可变电阻", "压敏电阻", "电阻排")
_POT_TRIMMER_SERIES_RE = re.compile(r"(?<![0-9])(?:3296|3266|3362|3386|3006|3314|3299|3329|3352)(?![0-9])")
_POT_TRIMMER_TOKEN_RE = re.compile(
    r"(?<![A-Z])(?:TRIMPOT|TRIMMER|POTENTIOMETER|VARISTOR|VARIABLE|RPACK|RES[_-]?ADJ|RES[_-]?ARRAY|R[_-]?ARRAY|RES[_-]?NET(?:WORK)?|RN[248])(?![A-Z0-9])"
    r"|(?<![A-Z0-9])(?:POT|TRIM|VR|RV)(?![A-Z])"
    r"|(?:0201|0402|0603|0805|1206)\s*[X×*]\s*[2-8](?![A-Z0-9])"
)
_POT_DESIGNATOR_RE = re.compile(r"^(?:VR|RV|POT|RP|RN)[0-9_]")
_RESISTOR_ARRAY_PKG_RE = re.compile(r"(?:0201|0402|0603|0805|1206)\s*[X×*]\s*[2-8](?![A-Z0-9])")
_NON_SMD_PACKAGE_RE = re.compile(
    r"(?:插件|直插|(?<![A-Z])(?:THT|TH|RADIAL|AXIAL|DIP|SIP|TO-?92|TO-?220|TO-?247|DO-?41|DO-?35|WIREWOUND)(?![A-Z]))"
)


def _is_effective_dnp(comp: ComponentPrimitive) -> bool:
    """Return True if component is DNP/NC via Value/Mount/Supplier or EasyEDA 'Add into BOM'/'Mounted' flags."""
    if is_component_dnp(comp):
        return True
    for key in ("Add into BOM", "BOM", "Mounted", "Mount Type"):
        raw = comp.attrs.get(key)
        if raw is not None and str(raw).strip().upper() in _DNP_ATTR_FALSY:
            return True
    return False


@dataclass
class CostDownCandidate:
    designator: str
    comp_id: str
    role: str
    current_class: str  # "Basic Part" | "Extended Part" | "Unset / Missing Supplier Part"
    current_lcsc_id: str
    current_mpn: str
    current_package: str
    current_value: str
    current_voltage_v: float | None
    attached_rail_max_v: float | None
    required_min_voltage_v: float | None
    action: str  # "keep_basic" | "auto_swap_basic" | "manual_review_package_change" | "manual_review_rf_precision" | "manual_review_protected_passive" | "skip_protected" | "no_basic_match"
    recommended_candidate: dict[str, Any] | None = None
    package_change_required: bool = False
    exempt_reason: str = ""
    plain_summary: str = ""
    risk_note: str = ""
    counts_toward_feeder_savings: bool = False
    guard_reasons: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CostDownReport:
    total_populated: int
    dnp_skipped_count: int
    basic_part_count: int
    extended_part_count: int
    missing_part_count: int
    auto_swappable_count: int
    manual_review_count: int
    skipped_protected_count: int
    entries: list[CostDownCandidate] = field(default_factory=list)
    unique_extended_parts_total: int = 0
    unique_extended_parts_eliminated: int = 0
    eliminated_extended_part_keys: list[str] = field(default_factory=list)
    missing_part_fill_count: int = 0
    feeder_fee_per_part_cny: float = EXTENDED_PART_FEEDER_FEE_CNY
    estimated_feeder_savings_cny: float = 0.0
    feeder_fee_note: str = FEEDER_FEE_REFERENCE_NOTE

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _extract_primary_smd_package(comp: ComponentPrimitive) -> str:
    primary_blobs = [
        str(comp.attrs.get("Supplier Footprint") or ""),
        str(comp.attrs.get("Package") or ""),
        str(comp.attrs.get("FootprintName") or ""),
    ]
    primary_joined = " ".join(primary_blobs).upper()
    if _NON_SMD_PACKAGE_RE.search(primary_joined) or _RESISTOR_ARRAY_PKG_RE.search(primary_joined):
        return ""
    for pkg in _PACKAGE_ORDER:
        if re.search(rf"(?<![0-9]){pkg}(?![0-9])", primary_joined):
            return pkg
    return ""


def _extract_smd_package(comp: ComponentPrimitive) -> str:
    primary_pkg = _extract_primary_smd_package(comp)
    if primary_pkg:
        return primary_pkg
    primary_joined = " ".join(
        str(comp.attrs.get(k) or "") for k in ("Supplier Footprint", "Package", "FootprintName")
    ).upper()
    if _NON_SMD_PACKAGE_RE.search(primary_joined) or _RESISTOR_ARRAY_PKG_RE.search(primary_joined):
        return ""
    secondary_blobs = [
        str(comp.attrs.get("Manufacturer Part") or ""),
        str(comp.attrs.get("LCSC Part Name") or ""),
        str(comp.attrs.get("Description") or ""),
    ]
    secondary_joined = " ".join(secondary_blobs).upper()
    if _RESISTOR_ARRAY_PKG_RE.search(secondary_joined):
        return ""
    for pkg in _PACKAGE_ORDER:
        if re.search(rf"(?<![0-9]){pkg}(?![0-9])", secondary_joined):
            return pkg
    return ""


def _build_comp_pad_map(doc: PcbDocument) -> dict[str, list[PadPrimitive]]:
    """Group board pads by component ID for O(1) pad-count and TH checks."""
    comp_pads: dict[str, list[PadPrimitive]] = {}
    if not doc.pads or not doc.components:
        return comp_pads
    by_p2: dict[str, list[str]] = {}
    short: list[str] = []
    for cid in sorted(doc.components.keys(), key=len, reverse=True):
        (by_p2.setdefault(cid[:2], []) if len(cid) >= 2 else short).append(cid)
    for pid, pad in doc.pads.items():
        cands = (by_p2.get(pid[:2], []) if len(pid) > 2 else []) + short
        matched = next((cid for cid in cands if pad_belongs_to_comp_id(pid, cid)), None)
        if matched is not None:
            comp_pads.setdefault(matched, []).append(pad)
    return comp_pads


def _is_potentiometer_or_variable_resistor(comp: ComponentPrimitive) -> bool:
    """Detect potentiometers, trimmers, varistors, and resistor arrays that must never swap to fixed 2-pin SMD."""
    des_u = (comp.designator or "").strip().upper()
    if _POT_DESIGNATOR_RE.match(des_u):
        return True
    parts: list[str] = [des_u]
    for key in (
        "DeviceName",
        "Manufacturer Part",
        "Value",
        "LCSC Part Name",
        "Description",
        "FootprintName",
        "Supplier Footprint",
        "Package",
    ):
        raw = comp.attrs.get(key)
        if raw is not None:
            s = str(raw).strip()
            if s and not s.startswith("={"):
                parts.append(s)
    tags = comp.attrs.get("DeviceTags")
    if isinstance(tags, (list, tuple)):
        parts.extend(str(t) for t in tags if t is not None)
    elif isinstance(tags, str) and tags.strip():
        parts.append(tags.strip())
    joined = " ".join(parts)
    if any(mk in joined for mk in _POT_TRIMMER_CJK_MARKERS):
        return True
    joined_u = joined.upper()
    if _POT_TRIMMER_SERIES_RE.search(joined_u):
        return True
    if _POT_TRIMMER_TOKEN_RE.search(joined_u):
        return True
    return False


def _evaluate_passive_rigid_gates(
    doc: PcbDocument,
    cid: str,
    comp: ComponentPrimitive,
    pkg: str,
    board_pads: list[PadPrimitive],
    comp_pins_for_cid: dict[str, str],
) -> list[str]:
    """Enforce Rigid Gates A (pad/pin count != 2), B (pot/trimmer/array), and C (explicit standard SMD package)."""
    reasons: list[str] = []

    # Rigid Gate A: physical pad / pin count must be exactly 2
    n_pads = len(board_pads)
    n_pin_meta = len(doc.component_pin_meta.get(cid) or {})
    n_nets_max = max(len(comp_pins_for_cid), len(doc.component_pin_nets.get(cid) or {}))
    if (
        (n_pads > 0 and n_pads != 2)
        or (n_pin_meta > 0 and n_pin_meta != 2)
        or (n_nets_max > 2)
        or (n_pads == 0 and n_pin_meta == 0 and n_nets_max == 1)
    ):
        reasons.append("multi_pin_passive_not_2pin_smd")

    # Rigid Gate B: potentiometer / trimmer / varistor / resistor array protection
    if _is_potentiometer_or_variable_resistor(comp):
        reasons.append("variable_resistor_or_potentiometer_protected")

    # Rigid Gate C: explicit standard 2-pin SMD chip package required (never guess SMD from blank footprint/package)
    has_th_pad = any(p.layer_id == 12 or bool(p.hole) for p in board_pads)
    primary_fp_blob = " ".join(
        str(comp.attrs.get(k) or "") for k in ("Supplier Footprint", "Package", "FootprintName")
    ).upper()
    primary_pkg = _extract_primary_smd_package(comp)
    has_non_smd_fp = bool(
        _NON_SMD_PACKAGE_RE.search(primary_fp_blob) or _RESISTOR_ARRAY_PKG_RE.search(primary_fp_blob)
    )
    if (
        has_th_pad
        or has_non_smd_fp
        or not primary_pkg
        or primary_pkg.upper() not in _STANDARD_2PIN_SMD_PACKAGES
        or not pkg
        or pkg.upper() not in _STANDARD_2PIN_SMD_PACKAGES
    ):
        reasons.append("missing_or_non_smd_source_package")

    return reasons


def _parse_tolerance_pct(comp: ComponentPrimitive) -> float | None:
    candidates = [
        str(comp.attrs.get("Tolerance") or ""),
        str(comp.attrs.get("Value") or ""),
        str(comp.attrs.get("Description") or ""),
        str(comp.attrs.get("LCSC Part Name") or ""),
    ]
    for raw in candidates:
        s = raw.strip()
        if not s or s.startswith("={"):
            continue
        m = re.search(r"(?:±|\+/-|\b)(\d+(?:\.\d+)?)\s*%", s)
        if m:
            val = float(m.group(1))
            if 0.001 <= val <= 50.0:
                return val
    return None


def _parse_dielectric(comp: ComponentPrimitive) -> str:
    blob = " ".join(
        str(comp.attrs.get(k) or "")
        for k in ("Dielectric", "Temperature Coefficient", "Value", "Description", "LCSC Part Name", "Manufacturer Part")
    ).upper()
    for token in ("C0G", "NP0", "NPO", "X7R", "X5R", "X6S", "Y5V", "Z5U"):
        if token in blob:
            return "NP0/C0G" if token in ("C0G", "NP0", "NPO") else token
    return ""


def _classify_part_library(comp: ComponentPrimitive, lcsc_id: str) -> str:
    pcls = str(comp.attrs.get("JLCPCB Part Class") or comp.attrs.get("Part Class") or "").strip()
    if pcls:
        low = pcls.lower()
        if "basic" in low or "基础" in low:
            return "Basic Part"
        if "extended" in low or "扩展" in low:
            return "Extended Part"
    if lcsc_id:
        cat = _CATALOG_BY_LCSC.get(lcsc_id.upper())
        if cat is not None:
            return "Basic Part" if cat.get("is_basic_part") else "Extended Part"
        return "Extended Part"
    return "Unset / Missing Supplier Part"


def _si_rel_diff(target_si: float | None, cand_si: float | None) -> float | None:
    if target_si is None or cand_si is None:
        return None
    if target_si == 0.0 and cand_si == 0.0:
        return 0.0
    if target_si <= 0.0:
        return 1.0
    return abs(cand_si - target_si) / target_si


def _query_basic_parts(
    *,
    role: str,
    value_str: str,
    value_si: float | None,
    package: str,
    min_voltage_v: float | None,
    max_rel_tol: float = AUTO_SWAP_SI_REL_TOL,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> list[dict[str, Any]]:
    """Query JLCPCB Basic Parts matching SI value (within `max_rel_tol`), min voltage, and explicit SMD package."""
    pkg_u = (package or "").strip().upper()
    if not pkg_u or pkg_u not in _STANDARD_2PIN_SMD_PACKAGES:
        return []
    candidates: list[dict[str, Any]] = []
    norm_target = _norm_part_value_token(value_str)

    def _matches_si_or_token(item_val: str) -> tuple[bool, float]:
        item_si = _parse_catalog_si(role, item_val)
        rel = _si_rel_diff(value_si, item_si)
        if rel is not None:
            return (rel <= max_rel_tol, rel)
        if value_si is None and norm_target and _norm_part_value_token(item_val) == norm_target:
            return (True, 0.0)
        return (False, 1.0)

    if allow_live_lookup and live_session_id:
        try:
            res = search_lcsc_components(
                value=value_str,
                package=pkg_u,
                min_voltage_v=min_voltage_v,
                prefer_basic=True,
                limit=8,
                session_id=live_session_id,
            )
            for c in res.get("candidates") or []:
                if c.get("is_basic_part") and pkg_u == str(c.get("package", "")).strip().upper():
                    ok_v, _ = _matches_si_or_token(str(c.get("value") or ""))
                    if ok_v:
                        candidates.append(dict(c))
        except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError) as exc:
            logging.getLogger(__name__).debug(
                "Live LCSC basic-part lookup unavailable for %s %s (%s); using offline catalog.",
                value_str,
                pkg_u,
                exc,
            )

    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if not item.get("is_basic_part"):
            continue
        if pkg_u != str(item.get("package", "")).strip().upper():
            continue
        # Role sanity check
        desc_u = f"{item.get('description', '')} {item.get('value', '')}".upper()
        if role == "capacitor" and "F" not in str(item.get("value", "")).upper():
            continue
        if role == "resistor" and ("Ω" not in str(item.get("value", "")) and "OHM" not in desc_u):
            continue
        if role == "inductor" and "H" not in str(item.get("value", "")).upper():
            continue

        # Voltage constraint
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or float(vv) + 1e-6 < min_voltage_v:
                continue

        # Exact SI value (within max_rel_tol) or normalized token fallback when SI unavailable
        item_val = str(item.get("value") or "")
        matched_val, _ = _matches_si_or_token(item_val)
        if not matched_val:
            continue

        if not any(c.get("lcsc_id") == item["lcsc_id"] for c in candidates):
            candidates.append(dict(item))

    def _cand_sort_key(c: dict[str, Any]) -> tuple[float, float, float, str]:
        csi = _parse_catalog_si(role, str(c.get("value") or ""))
        rel = _si_rel_diff(value_si, csi)
        return (
            round(rel, 6) if rel is not None else 0.0,
            float(c.get("price_usd") or 999.0),
            float(c.get("voltage_v") or 999.0),
            str(c.get("lcsc_id") or ""),
        )

    candidates.sort(key=_cand_sort_key)
    return candidates


def _parse_catalog_si(role: str, val_str: str) -> float | None:
    dummy = ComponentPrimitive(id="_cat", ticket=0, layer_id=1, x=0.0, y=0.0, angle=0.0, attrs={"Value": val_str})
    if role == "resistor":
        return parse_resistance_ohm(dummy)
    if role == "capacitor":
        return parse_capacitance_farad(dummy)
    if role == "inductor":
        return parse_inductance_henry(dummy)
    return None


def analyze_cost_down_basic_bom(
    doc: PcbDocument,
    *,
    protected_min_voltage_by_des: dict[str, float] | None = None,
    protected_designators: set[str] | None = None,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> CostDownReport:
    """Analyze populated non-DNP components for Extended -> JLCPCB Basic Library substitution."""
    comp_pins, _ = _build_comp_net_maps(doc)
    comp_pads = _build_comp_pad_map(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    # Discover RF matching components (must never be silently swapped)
    rf_discovery = discover_rf_chains(doc, max_hops=6)
    rf_protected_cids: set[str] = set()
    rf_protected_des: set[str] = set()
    for ch in rf_discovery.get("chains") or []:
        if ch.get("chain_category") != "rf_high_freq":
            continue
        for item in (
            (ch.get("series_components") or [])
            + (ch.get("shunt_components") or [])
            + (ch.get("bias_feed_components") or [])
        ):
            if isinstance(item, dict):
                if item.get("comp_id"):
                    rf_protected_cids.add(str(item["comp_id"]))
                if item.get("designator"):
                    rf_protected_des.add(str(item["designator"]).strip().upper())

    prot_volt = {k.strip().upper(): float(v) for k, v in (protected_min_voltage_by_des or {}).items()}
    prot_des = {d.strip().upper() for d in (protected_designators or set())}

    from .team_rules import (
        _package_matches_forbidden,
        is_part_forbidden,
        is_part_preferred,
        resolve_team_rules_for_doc,
    )

    active_team_rules = resolve_team_rules_for_doc(doc)

    def _filter_and_rank_cands(
        cands: list[dict[str, Any]],
        *,
        role: str = "",
        target_si: float | None = None,
        max_rel_tol: float = AUTO_SWAP_SI_REL_TOL,
    ) -> list[dict[str, Any]]:
        filtered: list[dict[str, Any]] = []
        for c in cands:
            if target_si is not None and role:
                csi = _parse_catalog_si(role, str(c.get("value") or ""))
                rel = _si_rel_diff(target_si, csi)
                if rel is not None and rel > max_rel_tol:
                    continue
            if active_team_rules is not None:
                if is_part_forbidden(str(c.get("lcsc_id") or ""), str(c.get("mpn") or ""), active_team_rules, str(c.get("value") or "")):
                    continue
                if any(_package_matches_forbidden(str(c.get("package") or ""), fp) for fp in active_team_rules.forbidden_packages):
                    continue
            filtered.append(c)
        if active_team_rules is not None:
            filtered.sort(
                key=lambda c: 0 if is_part_preferred(str(c.get("lcsc_id") or ""), str(c.get("mpn") or ""), active_team_rules) else 1
            )
        return filtered

    entries: list[CostDownCandidate] = []
    total_populated = 0
    dnp_skipped = 0
    basic_cnt = 0
    ext_cnt = 0
    missing_cnt = 0
    auto_cnt = 0
    manual_cnt = 0
    prot_skipped = 0
    missing_fill_cnt = 0
    all_extended_species_to_cids: dict[str, set[str]] = {}
    swapped_extended_species_to_cids: dict[str, set[str]] = {}

    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        des = (comp.designator or "").strip()
        if not des or des.startswith("={"):
            continue
        role = roles.get(cid, "other")
        if role == "testpoint_or_jumper":
            fp_u = str(comp.attrs.get("FootprintName") or "").upper()
            if any(k in fp_u for k in ("TESTPOINT", "TP-", "FIDUCIAL", "HOLE", "MOUNT")) or des.upper().startswith(("TP", "FID", "MH")):
                continue
        if _is_effective_dnp(comp):
            dnp_skipped += 1
            continue

        total_populated += 1
        raw_lcsc = str(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or "").strip().upper()
        lcsc_id = raw_lcsc if re.match(r"^C[1-9]\d{1,8}$", raw_lcsc) else ""
        part_class = _classify_part_library(comp, lcsc_id)
        if part_class == "Basic Part":
            basic_cnt += 1
        elif part_class == "Extended Part":
            ext_cnt += 1
        else:
            missing_cnt += 1

        pkg = _extract_smd_package(comp)
        mpn = str(comp.attrs.get("Manufacturer Part") or "").strip()
        if mpn.startswith("={"):
            mpn = ""
        ext_species_key = ""
        if part_class == "Extended Part":
            ext_species_key = lcsc_id if lcsc_id else (f"MPN:{mpn.upper()}" if mpn else "")
            if ext_species_key:
                all_extended_species_to_cids.setdefault(ext_species_key, set()).add(cid)
        existing_v = parse_capacitor_voltage_rating(comp) if role == "capacitor" else None

        nets = [n for n in comp_pins.get(cid, {}).values() if n]
        rail_vs = [v for n in nets if (v := _infer_nominal_rail_voltage(n)) is not None]
        attached_rail_max_v = max(rail_vs) if rail_vs else None

        des_u = des.upper()
        req_min_v: float | None = None
        if role == "capacitor":
            floors: list[float] = []
            if existing_v is not None and existing_v > 0:
                floors.append(existing_v)
            if attached_rail_max_v is not None and attached_rail_max_v > 0:
                floors.append(round(1.5 * attached_rail_max_v, 3))
            if des_u in prot_volt:
                floors.append(prot_volt[des_u])
            if floors:
                req_min_v = max(floors)

        # Parse SI value
        val_si: float | None = None
        val_fmt = str(comp.attrs.get("Value") or "").strip()
        if val_fmt.startswith("={"):
            val_fmt = ""
        if role == "resistor":
            val_si = parse_resistance_ohm(comp)
            if val_si is not None:
                val_fmt = format_resistance(val_si)
        elif role == "capacitor":
            val_si = parse_capacitance_farad(comp)
            if val_si is not None:
                val_fmt = format_capacitance(val_si)
        elif role == "inductor":
            val_si = parse_inductance_henry(comp)
            if val_si is not None:
                val_fmt = format_inductance(val_si)

        # Already a Basic Part (unless blacklisted by team rules, in which case allow replacement search)
        if part_class == "Basic Part" and not is_part_forbidden(lcsc_id, mpn, active_team_rules, val_fmt):
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="keep_basic",
                    plain_summary=f"{des} 已属于嘉立创 SMT 基础库 ({lcsc_id or 'Basic'})，无需换型。",
                )
            )
            continue

        # Cross-scenario precedence: power_upgrade owns this designator
        if des_u in prot_des:
            prot_skipped += 1
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="skip_protected",
                    plain_summary=f"{des} 已由“供电升规改版”优先处理（保证耐压/功率安全），降本换料不重复覆盖。",
                )
            )
            continue

        # Only passive R/C/L can be automatically matched into standard SMT Basic parts
        if role not in ("resistor", "capacitor", "inductor"):
            continue

        # Rigid Gates A / B / C: block non-2-pin passives, pots/trimmers/arrays, and missing/non-SMD packages
        gate_reasons = _evaluate_passive_rigid_gates(
            doc, cid, comp, pkg, comp_pads.get(cid, []), comp_pins.get(cid, {})
        )
        if gate_reasons:
            manual_cnt += 1
            reason_code_str = "; ".join(gate_reasons)
            human_reasons: list[str] = []
            if "multi_pin_passive_not_2pin_smd" in gate_reasons:
                human_reasons.append(f"物理焊盘/引脚数 != 2（当前 {len(comp_pads.get(cid, [])) or len(doc.component_pin_meta.get(cid) or {}) or len(comp_pins.get(cid, {}))} 引脚）")
            if "variable_resistor_or_potentiometer_protected" in gate_reasons:
                human_reasons.append("属于电位器/可调微调电阻/压敏电阻或排阻，严禁替换为固定贴片电阻")
            if "missing_or_non_smd_source_package" in gate_reasons:
                fp_disp = str(comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "未指定封装")
                human_reasons.append(f"原封装为插件/非标准贴片或缺失（{fp_disp}），严禁猜测替换为标准 2 脚贴片封装")
            detail_zh = "；".join(human_reasons)
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="manual_review_protected_passive",
                    recommended_candidate=None,
                    package_change_required=False,
                    exempt_reason=reason_code_str,
                    guard_reasons=list(gate_reasons),
                    plain_summary=(
                        f"{des} ({mpn or val_fmt or role}) 触发刚性换料保护闸门（{detail_zh}），"
                        f"系统已严禁自动替换为 2 脚贴片基础库器件，已转入人工核查。"
                    ),
                    risk_note=f"刚性保护拦截 [{reason_code_str}]：{detail_zh}。",
                )
            )
            continue

        if not val_fmt:
            continue

        # Check RF / Precision exemptions
        exempt_reasons: list[str] = []
        if cid in rf_protected_cids or des_u in rf_protected_des or any(
            any(kw in n.upper() for kw in RF_NET_KEYWORDS) for n in nets
        ):
            exempt_reasons.append("位于高频射频 (RF) 匹配/传输链路上，寄生参数与 Q 值极敏感")
        dielectric = _parse_dielectric(comp)
        if role == "capacitor" and dielectric == "NP0/C0G":
            exempt_reasons.append("C0G/NP0 温度补偿低损耗介质电容，不可静默降级为普通 X5R/X7R")
        if role == "capacitor" and val_si is not None and val_si < 100e-12:
            exempt_reasons.append(f"容值 {val_fmt} < 100pF（多用于晶振负载或射频匹配），不可静默换为普通 MLCC")
        tol_pct = _parse_tolerance_pct(comp)
        if tol_pct is not None and tol_pct <= 1.0:
            exempt_reasons.append(f"精密容差要求 ±{tol_pct:g}% (≤ 1%)，需人工确认精度与温漂")
        if role == "inductor" and ((val_si is not None and val_si < 1e-6) or "NH" in val_fmt.upper()):
            exempt_reasons.append(f"nH 级高频电感 ({val_fmt})，Q 值与自谐振频率 (SRF) 敏感，不可静默换型")

        same_pkg_cands = _filter_and_rank_cands(
            _query_basic_parts(
                role=role,
                value_str=val_fmt,
                value_si=val_si,
                package=pkg,
                min_voltage_v=req_min_v,
                max_rel_tol=AUTO_SWAP_SI_REL_TOL,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            ),
            role=role,
            target_si=val_si,
            max_rel_tol=AUTO_SWAP_SI_REL_TOL,
        )

        # If exempt, NEVER silently auto-swap; emit MANUAL_REVIEW if a candidate exists
        if exempt_reasons:
            cand = same_pkg_cands[0] if same_pkg_cands else None
            if cand is not None:
                manual_cnt += 1
                warn_txt = "；".join(exempt_reasons)
                entries.append(
                    CostDownCandidate(
                        designator=des,
                        comp_id=cid,
                        role=role,
                        current_class=part_class,
                        current_lcsc_id=lcsc_id,
                        current_mpn=mpn,
                        current_package=pkg,
                        current_value=val_fmt,
                        current_voltage_v=existing_v,
                        attached_rail_max_v=attached_rail_max_v,
                        required_min_voltage_v=req_min_v,
                        action="manual_review_rf_precision",
                        recommended_candidate=cand,
                        exempt_reason=warn_txt,
                        plain_summary=(
                            f"{des} ({pkg} {val_fmt}) 虽在基础库找到候选 {cand['lcsc_id']} ({cand['mpn']})，"
                            f"但因“{warn_txt}”，系统严禁静默自动替换，请工程师核对介质/Q值/精度后手动决定。"
                        ),
                        risk_note=f"高风险豁免：{warn_txt}。",
                    )
                )
            continue

        if same_pkg_cands:
            top = same_pkg_cands[0]
            auto_cnt += 1
            v_txt = f"、耐压 {top.get('voltage_rating')}" if role == "capacitor" and top.get("voltage_rating") else ""
            is_real_extended = part_class == "Extended Part" and bool(ext_species_key)
            if is_real_extended:
                swapped_extended_species_to_cids.setdefault(ext_species_key, set()).add(cid)
                summary_txt = (
                    f"把 {des}（当前 {part_class}: {lcsc_id or mpn} / {pkg} {val_fmt}）"
                    f"替换为同封装嘉立创 SMT 基础库料号 {top['lcsc_id']}（{top['mpn']}，{top['package']} {top['value']}{v_txt}），"
                    f"若该扩展库料号整板清零可免除换料费（{FEEDER_FEE_REFERENCE_NOTE}）。"
                )
                risk_txt = "同封装同容值/阻值且满足耐压降额，原则上可直接替换，建议核对采购库存。"
            else:
                missing_fill_cnt += 1
                summary_txt = (
                    f"推荐补齐基础库料号：{des}（当前 {part_class} / {pkg} {val_fmt}）"
                    f"建议直接选用同封装嘉立创 SMT 基础库料号 {top['lcsc_id']}（{top['mpn']}，{top['package']} {top['value']}{v_txt}）；"
                    f"原位号未绑定扩展库料号，不计入扩展库换料费节省（{FEEDER_FEE_REFERENCE_NOTE}）。"
                )
                risk_txt = "原位号缺少供应商料号，补齐同封装基础库料号可避免人工选料失误，但不计为扩展库换料费节省。"
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="auto_swap_basic",
                    recommended_candidate=top,
                    counts_toward_feeder_savings=is_real_extended,
                    plain_summary=summary_txt,
                    risk_note=risk_txt,
                )
            )
            continue

        # UPG-009: If an approximate (0.2% < |ΔV|/V <= 2.5%) Basic Part exists (e.g. E96 102kΩ -> E24 100kΩ),
        # NEVER silently auto-swap; route to manual_review_rf_precision with exact nominal drift disclosure!
        approx_same_pkg = _filter_and_rank_cands(
            _query_basic_parts(
                role=role,
                value_str=val_fmt,
                value_si=val_si,
                package=pkg,
                min_voltage_v=req_min_v,
                max_rel_tol=APPROX_REVIEW_SI_REL_TOL,
                allow_live_lookup=False,
                live_session_id=None,
            ),
            role=role,
            target_si=val_si,
            max_rel_tol=APPROX_REVIEW_SI_REL_TOL,
        )
        if approx_same_pkg and val_si is not None and val_si > 0.0:
            approx_top = approx_same_pkg[0]
            approx_si = _parse_catalog_si(role, str(approx_top.get("value") or ""))
            signed_pct = ((approx_si - val_si) / val_si * 100.0) if approx_si is not None else 0.0
            drift_reason = (
                f"基础库无精确标称值 ({val_fmt}，严格容差 ≤ 0.2%)，近似料号 {approx_top['lcsc_id']} "
                f"({approx_top['value']}) 标称偏差 {signed_pct:+.2f}%（禁止静默将 E96 精密标称值近似替换为 E24）"
            )
            manual_cnt += 1
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="manual_review_rf_precision",
                    recommended_candidate=approx_top,
                    exempt_reason=drift_reason,
                    counts_toward_feeder_savings=False,
                    plain_summary=(
                        f"{des} ({pkg} {val_fmt}) 在基础库仅存在近似标称值候选 {approx_top['lcsc_id']} "
                        f"({approx_top['mpn']}，{approx_top['value']}，标称偏差 {signed_pct:+.2f}% > 0.2% 严格阈值)，"
                        f"系统已禁止静默自动替换，请评估滤波/分压/增益影响后手动决定。"
                    ),
                    risk_note=f"标称值偏差拦截：{val_fmt} -> {approx_top['value']} ({signed_pct:+.2f}%) 超出 0.2% 精确匹配红线。",
                )
            )
            continue

        # Check larger-package Basic fallback -> MUST flag package_change_required=True and MANUAL_REVIEW!
        larger_cand: dict[str, Any] | None = None
        if pkg in _PACKAGE_ORDER:
            idx_pkg = _PACKAGE_ORDER.index(pkg)
            for alt_pkg in _PACKAGE_ORDER[idx_pkg + 1 :]:
                alt_cands = _filter_and_rank_cands(
                    _query_basic_parts(
                        role=role,
                        value_str=val_fmt,
                        value_si=val_si,
                        package=alt_pkg,
                        min_voltage_v=req_min_v,
                        max_rel_tol=AUTO_SWAP_SI_REL_TOL,
                        allow_live_lookup=allow_live_lookup,
                        live_session_id=live_session_id,
                    ),
                    role=role,
                    target_si=val_si,
                    max_rel_tol=AUTO_SWAP_SI_REL_TOL,
                )
                if alt_cands:
                    larger_cand = alt_cands[0]
                    break

        if larger_cand is not None:
            manual_cnt += 1
            entries.append(
                CostDownCandidate(
                    designator=des,
                    comp_id=cid,
                    role=role,
                    current_class=part_class,
                    current_lcsc_id=lcsc_id,
                    current_mpn=mpn,
                    current_package=pkg,
                    current_value=val_fmt,
                    current_voltage_v=existing_v,
                    attached_rail_max_v=attached_rail_max_v,
                    required_min_voltage_v=req_min_v,
                    action="manual_review_package_change",
                    recommended_candidate=larger_cand,
                    package_change_required=True,
                    plain_summary=(
                        f"{des} 当前封装 {pkg} ({val_fmt}, 需耐压 ≥ {req_min_v or 0:g}V) 在基础库无同封装现货，"
                        f"仅更大封装 {larger_cand['package']} 有基础库料号 {larger_cand['lcsc_id']} ({larger_cand['mpn']})，"
                        f"需修改 PCB 焊盘封装与周边避让，已转入人工确认。"
                    ),
                    risk_note=f"封装变更警示：{pkg} -> {larger_cand['package']} 会改变 PCB 焊盘尺寸，不可静默仅改 BOM。",
                )
            )

    eliminated_keys = sorted(
        sp
        for sp, swapped_cids in swapped_extended_species_to_cids.items()
        if swapped_cids and swapped_cids == all_extended_species_to_cids.get(sp)
    )
    eliminated_keys_set = set(eliminated_keys)
    # Keep per-entry `counts_toward_feeder_savings` 100% consistent with board-wide SKU elimination
    # so downstream `lcsc_pricing` never reports feeder savings for a partially-eliminated Extended SKU.
    for entry in entries:
        if entry.action != "auto_swap_basic":
            continue
        if not entry.counts_toward_feeder_savings:
            continue
        entry_sp = (
            entry.current_lcsc_id
            if entry.current_lcsc_id
            else (f"MPN:{entry.current_mpn.upper()}" if entry.current_mpn else "")
        )
        if entry_sp not in eliminated_keys_set:
            entry.counts_toward_feeder_savings = False
            if "整板未完全清零" not in entry.risk_note:
                extra = "同料号在板上仍有受保护位号保留，整板未完全清零，因此本次替换暂不计入扩展库换料费节省。"
                entry.risk_note = f"{entry.risk_note} {extra}".strip() if entry.risk_note else extra
    unique_ext_eliminated = len(eliminated_keys)
    est_feeder_savings_cny = round(unique_ext_eliminated * EXTENDED_PART_FEEDER_FEE_CNY, 2)

    return CostDownReport(
        total_populated=total_populated,
        dnp_skipped_count=dnp_skipped,
        basic_part_count=basic_cnt,
        extended_part_count=ext_cnt,
        missing_part_count=missing_cnt,
        auto_swappable_count=auto_cnt,
        manual_review_count=manual_cnt,
        skipped_protected_count=prot_skipped,
        entries=entries,
        unique_extended_parts_total=len(all_extended_species_to_cids),
        unique_extended_parts_eliminated=unique_ext_eliminated,
        eliminated_extended_part_keys=eliminated_keys,
        missing_part_fill_count=missing_fill_cnt,
        feeder_fee_per_part_cny=EXTENDED_PART_FEEDER_FEE_CNY,
        estimated_feeder_savings_cny=est_feeder_savings_cny,
        feeder_fee_note=FEEDER_FEE_REFERENCE_NOTE,
    )


def build_cost_down_reshape_items(
    doc: PcbDocument,
    *,
    protected_min_voltage_by_des: dict[str, float] | None = None,
    protected_designators: set[str] | None = None,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> tuple[list[dict[str, Any]], CostDownReport]:
    """Convert CostDownReport entries into ReshapeItem-compatible proposal dicts."""
    report = analyze_cost_down_basic_bom(
        doc,
        protected_min_voltage_by_des=protected_min_voltage_by_des,
        protected_designators=protected_designators,
        allow_live_lookup=allow_live_lookup,
        live_session_id=live_session_id,
    )
    items: list[dict[str, Any]] = []
    for entry in report.entries:
        exact_unset_cand: dict[str, Any] | None = None
        if (
            not entry.current_lcsc_id
            and entry.role == "resistor"
            and entry.current_package
            and entry.current_value
            and entry.action != "manual_review_protected_passive"
        ):
            from .bom_reconcile import find_bom_reconciliation_candidate

            t_si = _parse_catalog_si("resistor", entry.current_value)
            if t_si is not None and t_si > 0.0:
                ec = find_bom_reconciliation_candidate(
                    role="resistor",
                    target_value_si=t_si,
                    package_hint=entry.current_package,
                    mpn_hint=entry.current_mpn,
                )
                if ec is not None and str(ec.get("package") or "").strip().upper() == entry.current_package.upper():
                    ec_si = _parse_catalog_si("resistor", str(ec.get("value") or ""))
                    ec_rel = _si_rel_diff(t_si, ec_si)
                    if ec_rel is not None and ec_rel <= 0.005:
                        exact_unset_cand = ec

        if (entry.action in ("auto_swap_basic", "assign_verified_lcsc") and entry.recommended_candidate) or exact_unset_cand is not None:
            cand = exact_unset_cand if exact_unset_cand is not None else entry.recommended_candidate
            assert cand is not None
            is_ext_swap = entry.counts_toward_feeder_savings if exact_unset_cand is None else False
            is_partial_ext = (entry.current_class == "Extended Part") and (not is_ext_swap)
            if is_ext_swap:
                title_txt = f"基础库降本替换 {entry.designator} -> {cand['lcsc_id']} ({cand['package']} {cand['value']})"
                fcode = "COST_DOWN_EXTENDED_PART"
                reason_txt = f"嘉立创 SMT 基础库换型降本 ({entry.current_class} -> Basic Part，{FEEDER_FEE_REFERENCE_NOTE})"
            elif is_partial_ext:
                title_txt = f"基础库替换 {entry.designator} -> {cand['lcsc_id']} ({cand['package']} {cand['value']}，同SKU未清零)"
                fcode = "COST_DOWN_EXTENDED_PART"
                reason_txt = f"嘉立创 SMT 基础库替换 ({entry.current_class} -> Basic Part，同料号未整板清零，暂不计入换料费节省)"
            else:
                cls_lbl = "Basic Part" if cand.get("is_basic_part") else "Extended Part"
                title_txt = f"推荐补齐已验证料号 {entry.designator} -> {cand['lcsc_id']} ({cand['package']} {cand['value']})"
                fcode = "COST_DOWN_MISSING_PART_BASIC_FILL"
                reason_txt = f"推荐补齐嘉立创 SMT 已验证库料号 ({entry.current_class} -> {cls_lbl}，不计入换料费节省)"
            items.append(
                {
                    "tier": "P2_OPTIMIZE",
                    "domain": "cost_down",
                    "title": title_txt,
                    "plain_summary": entry.plain_summary,
                    "finding_codes": [fcode],
                    "designators": [entry.designator],
                    "nets": [],
                    "automatable": True,
                    "selected_by_default": False,
                    "execution_mode": "bom_3way_sync",
                    "params": {
                        "designator": entry.designator,
                        "lcsc_id": cand.get("lcsc_id", ""),
                        "mpn": cand.get("mpn", ""),
                        "manufacturer": cand.get("manufacturer", ""),
                        "value": cand.get("value", entry.current_value),
                        "voltage_rating": cand.get("voltage_rating", ""),
                        "package": cand.get("package", entry.current_package),
                        "jlcpcb_part_class": "Basic Part" if cand.get("is_basic_part") else "Extended Part",
                        "old_lcsc_id": entry.current_lcsc_id,
                        "old_mpn": entry.current_mpn,
                        "old_jlcpcb_part_class": entry.current_class,
                        "counts_toward_feeder_savings": is_ext_swap,
                        "reason": reason_txt,
                    },
                    "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn", "manufacturer"],
                    "risk_note": entry.risk_note,
                }
            )
        elif entry.action in (
            "manual_review_package_change",
            "manual_review_rf_precision",
            "manual_review_protected_passive",
        ):
            cand = entry.recommended_candidate or {}
            if entry.action == "manual_review_protected_passive":
                code = "COST_DOWN_PASSIVE_SWAP_BLOCKED"
                title = f"刚性保护禁止自动换料 {entry.designator} ({entry.current_mpn or entry.current_value or entry.role})"
            elif entry.package_change_required:
                code = "COST_DOWN_PACKAGE_CHANGE_REQUIRED"
                title = f"需确认封装变更 {entry.designator} ({entry.current_package} -> {cand.get('package', '?')})"
            else:
                code = "COST_DOWN_RF_PRECISION_EXEMPT"
                title = f"射频/精密器件豁免核查 {entry.designator} ({entry.current_value})"
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "cost_down",
                    "title": title,
                    "plain_summary": entry.plain_summary,
                    "finding_codes": [code],
                    "designators": [entry.designator],
                    "nets": [],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {
                        "designator": entry.designator,
                        "package_change_required": entry.package_change_required,
                        "exempt_reason": entry.exempt_reason,
                        "guard_reasons": list(entry.guard_reasons),
                        "candidate": cand or None,
                    },
                    "adjustable_fields": [],
                    "risk_note": entry.risk_note,
                }
            )

    # Also populate any remaining unset-LCSC 2-pin SMD resistors (e.g. E96 0603 without Basic Part)
    covered_bom_des = {str(d).upper() for it in items if it.get("execution_mode") == "bom_3way_sync" for d in (it.get("designators") or [])}
    blocked_des = {e.designator.upper() for e in report.entries if e.action in ("skip_protected", "manual_review_protected_passive")}
    from .bom_reconcile import find_bom_reconciliation_candidate

    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        des = (comp.designator or "").strip()
        if not des or des.upper() in covered_bom_des or des.upper() in blocked_des or _is_effective_dnp(comp):
            continue
        raw_sp = str(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or "").strip().upper()
        if re.match(r"^C[1-9]\d{1,8}$", raw_sp):
            continue
        if classify_component_role(doc, cid) != "resistor":
            continue
        pkg = _extract_smd_package(comp)
        val_si = parse_resistance_ohm(comp)
        if not pkg or val_si is None or val_si <= 0.0:
            continue
        mpn = str(comp.attrs.get("Manufacturer Part") or "").strip()
        ec = find_bom_reconciliation_candidate(role="resistor", target_value_si=val_si, package_hint=pkg, mpn_hint=mpn)
        if ec is None or str(ec.get("package") or "").strip().upper() != pkg.upper():
            continue
        ec_si = _parse_catalog_si("resistor", str(ec.get("value") or ""))
        ec_rel = _si_rel_diff(val_si, ec_si)
        if ec_rel is None or ec_rel > 0.005:
            continue
        cls_lbl = "Basic Part" if ec.get("is_basic_part") else "Extended Part"
        items.append(
            {
                "tier": "P2_OPTIMIZE",
                "domain": "cost_down",
                "title": f"推荐补齐已验证料号 {des} -> {ec['lcsc_id']} ({ec['package']} {ec['value']})",
                "plain_summary": f"为未指定 LCSC 料号的 {des} ({pkg} {format_resistance(val_si)}) 匹配已验证库料号 {ec['lcsc_id']} ({ec['mpn']}，{cls_lbl})。",
                "finding_codes": ["COST_DOWN_MISSING_PART_BASIC_FILL"],
                "designators": [des],
                "nets": [],
                "automatable": True,
                "selected_by_default": False,
                "execution_mode": "bom_3way_sync",
                "params": {
                    "designator": des,
                    "lcsc_id": ec.get("lcsc_id", ""),
                    "mpn": ec.get("mpn", ""),
                    "manufacturer": ec.get("manufacturer", ""),
                    "value": ec.get("value", format_resistance(val_si)),
                    "voltage_rating": ec.get("voltage_rating", ""),
                    "package": ec.get("package", pkg),
                    "jlcpcb_part_class": cls_lbl,
                    "old_lcsc_id": "",
                    "old_mpn": mpn,
                    "old_jlcpcb_part_class": "Unset / Missing Supplier Part",
                    "counts_toward_feeder_savings": False,
                    "reason": f"推荐补齐嘉立创 SMT 已验证库料号 (Unset -> {cls_lbl})",
                },
                "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn", "manufacturer"],
                "risk_note": "",
            }
        )
    return items, report
