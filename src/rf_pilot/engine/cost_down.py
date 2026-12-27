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
from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument
from .rf_chain import RF_NET_KEYWORDS, _build_comp_net_maps, _extract_device_name, discover_rf_chains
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

_PACKAGE_ORDER = ("0201", "0402", "0603", "0805", "1206", "1210")
_CATALOG_BY_LCSC: dict[str, dict[str, Any]] = {
    str(item["lcsc_id"]).upper(): dict(item) for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG
}
_DNP_ATTR_FALSY = frozenset({"NO", "FALSE", "0", "N", "DNP", "NC", "NF", "NM", "DO NOT POPULATE", "NOT MOUNTED"})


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
    action: str  # "keep_basic" | "auto_swap_basic" | "manual_review_package_change" | "manual_review_rf_precision" | "skip_protected" | "no_basic_match"
    recommended_candidate: dict[str, Any] | None = None
    package_change_required: bool = False
    exempt_reason: str = ""
    plain_summary: str = ""
    risk_note: str = ""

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

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _extract_smd_package(comp: ComponentPrimitive) -> str:
    blobs = [
        str(comp.attrs.get("Supplier Footprint") or ""),
        str(comp.attrs.get("Package") or ""),
        str(comp.attrs.get("FootprintName") or ""),
        str(comp.attrs.get("Manufacturer Part") or ""),
        str(comp.attrs.get("LCSC Part Name") or ""),
        str(comp.attrs.get("Description") or ""),
    ]
    joined = " ".join(blobs).upper()
    for pkg in _PACKAGE_ORDER:
        if pkg in joined:
            return pkg
    return ""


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


def _query_basic_parts(
    *,
    role: str,
    value_str: str,
    value_si: float | None,
    package: str,
    min_voltage_v: float | None,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> list[dict[str, Any]]:
    """Query JLCPCB Basic Parts matching SI value, min voltage, and package."""
    candidates: list[dict[str, Any]] = []

    if allow_live_lookup and live_session_id:
        try:
            res = search_lcsc_components(
                value=value_str,
                package=package,
                min_voltage_v=min_voltage_v,
                prefer_basic=True,
                limit=8,
                session_id=live_session_id,
            )
            for c in res.get("candidates") or []:
                if c.get("is_basic_part") and (not package or package.upper() in str(c.get("package", "")).upper()):
                    candidates.append(dict(c))
        except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError) as exc:
            logging.getLogger(__name__).debug(
                "Live LCSC basic-part lookup unavailable for %s %s (%s); using offline catalog.",
                value_str,
                package,
                exc,
            )

    norm_target = _norm_part_value_token(value_str)
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if not item.get("is_basic_part"):
            continue
        if package and package.upper() != str(item.get("package", "")).upper():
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

        # Exact SI value or normalized token match
        item_val = str(item.get("value") or "")
        matched_val = False
        if value_si is not None:
            item_si = _parse_catalog_si(role, item_val)
            if item_si is not None:
                if value_si == 0.0 and item_si == 0.0:
                    matched_val = True
                elif value_si > 0 and abs(item_si - value_si) / value_si <= 0.02:
                    matched_val = True
        if not matched_val and norm_target and _norm_part_value_token(item_val) == norm_target:
            matched_val = True
        if not matched_val:
            continue

        if not any(c.get("lcsc_id") == item["lcsc_id"] for c in candidates):
            candidates.append(dict(item))

    candidates.sort(
        key=lambda c: (
            float(c.get("price_usd") or 999.0),
            float(c.get("voltage_v") or 999.0),
            str(c.get("lcsc_id") or ""),
        )
    )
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
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    # Discover RF matching components (must never be silently swapped)
    rf_discovery = discover_rf_chains(doc, max_hops=6)
    rf_protected_cids: set[str] = set()
    rf_protected_des: set[str] = set()
    for ch in rf_discovery.get("chains") or []:
        if ch.get("chain_category") != "rf_high_freq":
            continue
        for item in (ch.get("series_components") or []) + (ch.get("shunt_components") or []):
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

    def _filter_and_rank_cands(cands: list[dict[str, Any]]) -> list[dict[str, Any]]:
        if active_team_rules is None:
            return cands
        allowed = [
            c for c in cands
            if not is_part_forbidden(str(c.get("lcsc_id") or ""), str(c.get("mpn") or ""), active_team_rules, str(c.get("value") or ""))
            and not any(_package_matches_forbidden(str(c.get("package") or ""), fp) for fp in active_team_rules.forbidden_packages)
        ]
        allowed.sort(
            key=lambda c: 0 if is_part_preferred(str(c.get("lcsc_id") or ""), str(c.get("mpn") or ""), active_team_rules) else 1
        )
        return allowed

    entries: list[CostDownCandidate] = []
    total_populated = 0
    dnp_skipped = 0
    basic_cnt = 0
    ext_cnt = 0
    missing_cnt = 0
    auto_cnt = 0
    manual_cnt = 0
    prot_skipped = 0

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
        if role not in ("resistor", "capacitor", "inductor") or not val_fmt:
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
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            )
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
            # Extra resistor tolerance safety: if current has <=1% it was already exempted; still keep clean
            auto_cnt += 1
            v_txt = f"、耐压 {top.get('voltage_rating')}" if role == "capacitor" and top.get("voltage_rating") else ""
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
                    plain_summary=(
                        f"把 {des}（当前 {part_class}: {lcsc_id or '未填料号'} / {pkg} {val_fmt}）"
                        f"替换为同封装嘉立创 SMT 基础库料号 {top['lcsc_id']}（{top['mpn']}，{top['package']} {top['value']}{v_txt}），"
                        f"可免除 3 元/种扩展库换料费。"
                    ),
                    risk_note="同封装同容值/阻值且满足耐压降额，原则上可直接替换，建议核对采购库存。",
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
                        allow_live_lookup=allow_live_lookup,
                        live_session_id=live_session_id,
                    )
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
        if entry.action == "auto_swap_basic" and entry.recommended_candidate:
            cand = entry.recommended_candidate
            items.append(
                {
                    "tier": "P2_OPTIMIZE",
                    "domain": "cost_down",
                    "title": f"基础库降本替换 {entry.designator} -> {cand['lcsc_id']} ({cand['package']} {cand['value']})",
                    "plain_summary": entry.plain_summary,
                    "finding_codes": ["COST_DOWN_EXTENDED_PART"],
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
                        "jlcpcb_part_class": "Basic Part",
                        "reason": f"嘉立创 SMT 基础库换型降本 ({entry.current_class} -> Basic Part)",
                    },
                    "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn", "manufacturer"],
                    "risk_note": entry.risk_note,
                }
            )
        elif entry.action in ("manual_review_package_change", "manual_review_rf_precision"):
            cand = entry.recommended_candidate or {}
            code = (
                "COST_DOWN_PACKAGE_CHANGE_REQUIRED"
                if entry.package_change_required
                else "COST_DOWN_RF_PRECISION_EXEMPT"
            )
            title = (
                f"需确认封装变更 {entry.designator} ({entry.current_package} -> {cand.get('package', '?')})"
                if entry.package_change_required
                else f"射频/精密器件豁免核查 {entry.designator} ({entry.current_value})"
            )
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
                        "candidate": cand,
                    },
                    "adjustable_fields": [],
                    "risk_note": entry.risk_note,
                }
            )
    return items, report
