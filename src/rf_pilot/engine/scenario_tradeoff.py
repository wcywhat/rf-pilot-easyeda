"""Fast, Deterministic Multi-Scenario Reshape Tradeoff Evaluator (v4.6).

Compares 3 engineering reshape strategies side-by-side in memory (< 1s) directly
from an existing `PcbDocument` and `plan_board_reshape` output (`plan_dict`)
BEFORE any board mutation executes:
  1. `conservative_minimal`   (稳妥最小改动版)
  2. `cost_optimized`         (极限降本版)
  3. `high_reliability_debug` (高可靠/分段调试友好版)
"""

from __future__ import annotations

import math
import re
from typing import Any

from rf_pilot.data.verified_parts import lookup_verified_part
from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument
from .lcsc_pricing import (
    DEFAULT_USD_TO_CNY_RATE,
    normalize_lcsc_id,
    normalize_part_class,
    resolve_tiered_unit_price,
)
from .outline_geom import build_board_outline_polygon
from .rlc_audit import is_component_dnp

__all__ = ["SCENARIO_ORDER", "compare_reshape_scenarios", "format_scenario_tradeoff_markdown"]

SCENARIO_ORDER: tuple[str, str, str] = ("conservative_minimal", "cost_optimized", "high_reliability_debug")

_SCENARIO_META: dict[str, tuple[str, str]] = {
    "conservative_minimal": (
        "稳妥最小改动版",
        "仅执行 P0/CRITICAL 级电气与制造安全红线修复，严守现有板框与器件封装零扩张。",
    ),
    "cost_optimized": (
        "极限降本版",
        "在 P0 安全排雷基础上叠加全部可自动化 SMT 基础库换料与扩展库收敛，最大化省下换料费与批量 BOM 成本。",
    ),
    "high_reliability_debug": (
        "高可靠/分段调试友好版",
        "执行全部可自动化工程加固项（含正/负电源防反接、指示 LED、磁珠滤波、0Ω 分段调试跳线、地孔网格、降额及 RF/SI 优化）。",
    ),
}

_CONSERVATIVE_SAFETY_CODES: frozenset[str] = frozenset({
    "CAP_VOLTAGE_OVERSTRESS", "PTH_PAD_ANNULAR_RING_VIOLATION",
    "MCU_OCTAL_PSRAM_PIN_CONFLICT", "MCU_STRAPPING_PIN_CONFLICT", "SPI_PIN_CONFLICT", "PIN_CONFLICT",
    "SPLIT_GND_BRIDGE_MISSING", "UNCONNECTED_GND_ISLAND", "SPLIT_GND",
    "MODULE_ANTENNA_KEEPOUT_VIOLATION", "RF_KEEPOUT",
    "SOLDER_MASK_OPENING_BRIDGE_RISK", "FLOATING_UNASSIGNED_VIA",
    "TYPEC_CC_WRONG_RESISTOR_VALUE", "TYPEC_CC_RESISTOR_WRONG_VALUE",
    "ANALOG_ADC_FRONTEND_LOGIC_ERROR", "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD",
    "POWER_TRUNK_NECKDOWN", "POWER_VIA_CURRENT_BOTTLENECK", "SCH_POWER_GROUND_SHORT_SAME_WIRE",
})
_CONSERVATIVE_SAFETY_OPS: frozenset[str] = frozenset({
    "fix_broken_mounting_holes", "add_module_antenna_keepout", "widen_power_trunk",
    "add_power_vias", "solder_mask_bridge", "floating_via", "bridge_split_gnd",
})
_EXPANSION_CAPABLE_OPS: frozenset[str] = frozenset({
    "power_rail_protection", "add_power_rail_protection", "neg_power_rail_protection",
    "interface_expansion", "board_expand",
})
_PCB_GEOM_MODES: frozenset[str] = frozenset({"pcb_geometry_fix", "pcb_pour_reshape", "rf_or_diff_fix", "gpio_remap"})
_PURE_SCH_ONLY_OPS: frozenset[str] = frozenset({"clean_sch_orphan_wire_graphic_lines"})
_DNP_FALSY = frozenset({"NO", "FALSE", "0", "N", "DNP", "NC", "NF", "NM", "DO NOT POPULATE", "NOT MOUNTED"})
_LCSC_RE = re.compile(r"^C[1-9]\d{1,8}$")
_FALLBACK_PART_PRICE_CNY: dict[str, float] = {
    "passive": 0.02, "ferrite_bead": 0.05, "led": 0.06, "diode": 0.14, "zener": 0.09, "mosfet": 0.22, "ic": 1.80,
}


def _item_codes(it: dict[str, Any]) -> set[str]:
    return {str(c).strip().upper() for c in (it.get("finding_codes") or []) if str(c).strip()}


def _item_op(it: dict[str, Any]) -> str:
    return str((it.get("params") or {}).get("op") or "").strip().lower()


def _item_is_automatable(it: dict[str, Any]) -> bool:
    if "automatable" in it:
        return bool(it.get("automatable"))
    mode = str(it.get("execution_mode") or "").strip().lower()
    tier = str(it.get("tier") or "").strip().upper()
    return mode != "manual_only" and tier != "MANUAL_REVIEW"


def _is_cost_down_item(it: dict[str, Any]) -> bool:
    if not _item_is_automatable(it):
        return False
    domain = str(it.get("domain") or "").strip().lower()
    tier = str(it.get("tier") or "").strip().upper()
    codes = _item_codes(it)
    params = dict(it.get("params") or {})
    return (
        domain == "cost_down"
        or any(c.startswith("COST_DOWN") for c in codes)
        or params.get("counts_toward_feeder_savings") is not None
        or (tier == "P2_OPTIMIZE" and str(it.get("execution_mode") or "").lower() == "bom_3way_sync")
    )


def _is_conservative_safety_item(it: dict[str, Any]) -> bool:
    """Return True if `it` belongs to `conservative_minimal` (P0/CRITICAL/AUTO_SAFE, zero board expansion)."""
    if not _item_is_automatable(it) or _is_cost_down_item(it):
        return False
    op = _item_op(it)
    if op in _EXPANSION_CAPABLE_OPS or bool((it.get("params") or {}).get("requires_board_expansion")):
        return False
    tier = str(it.get("tier") or "").strip().upper()
    sev = str(it.get("severity") or "").strip().upper()
    if tier in ("P0_CRITICAL", "AUTO_SAFE") or sev == "CRITICAL":
        return True
    if tier in ("P1_RECOMMENDED", "P2_OPTIMIZE", "MANUAL_REVIEW"):
        return op in _CONSERVATIVE_SAFETY_OPS
    return bool(_item_codes(it) & _CONSERVATIVE_SAFETY_CODES) or op in _CONSERVATIVE_SAFETY_OPS


def _is_cost_optimized_extra_item(it: dict[str, Any]) -> bool:
    if not _item_is_automatable(it):
        return False
    return _is_cost_down_item(it) or (
        "BOM_VALUE_MPN_MISMATCH" in _item_codes(it)
        and str(it.get("execution_mode") or "").lower() == "bom_3way_sync"
    )


def _is_lcsc_extended(lcsc_id: str, *, part_class_hint: Any = None) -> bool:
    cls_n, is_basic = normalize_part_class(part_class_hint or "")
    if cls_n:
        return not is_basic
    vp = lookup_verified_part(lcsc_id) if lcsc_id else None
    if vp is not None:
        if isinstance(vp.get("is_basic_part"), bool):
            return not vp["is_basic_part"]
        cls_v, is_b_v = normalize_part_class(vp.get("jlcpcb_part_class") or vp.get("part_class") or "")
        if cls_v:
            return not is_b_v
    return False


def _lookup_ref_price_cny(lcsc_id: str, fallback_kind: str = "passive") -> float:
    if lcsc_id and (vp := lookup_verified_part(lcsc_id)):
        if vp.get("reference_price_cny") is not None:
            return max(0.005, float(vp["reference_price_cny"]))
        if vp.get("price_usd") is not None:
            return max(0.005, round(float(vp["price_usd"]) * DEFAULT_USD_TO_CNY_RATE, 4))
    return _FALLBACK_PART_PRICE_CNY.get(fallback_kind, 0.03)


def _volume_discount_factor(vol: int) -> float:
    return 0.72 if vol >= 1000 else (0.85 if vol >= 100 else 1.0)


def _resolve_item_target_unit_price(it: dict[str, Any], *, qty: int) -> float | None:
    pricing = it.get("pricing") if isinstance(it.get("pricing"), dict) else {}
    tiers = pricing.get("tiered_price") or it.get("tiered_price") or []
    base_p = pricing.get("unit_price_cny") if pricing.get("unit_price_cny") is not None else it.get("unit_price_cny")
    if isinstance(tiers, list) and tiers:
        return resolve_tiered_unit_price(tiers, order_qty=max(1, qty), fallback_price_cny=base_p)
    if isinstance(base_p, (int, float)) and math.isfinite(float(base_p)) and float(base_p) > 0.0:
        return round(float(base_p) * _volume_discount_factor(qty), 6)
    params = dict(it.get("params") or {})
    lcsc = normalize_lcsc_id(params.get("lcsc_id") or params.get("new_lcsc_id") or it.get("lcsc_id") or "")
    return round(_lookup_ref_price_cny(lcsc, "passive") * _volume_discount_factor(qty), 6) if lcsc else None


def _estimate_item_new_parts(it: dict[str, Any]) -> tuple[int, list[tuple[str, float, bool]]]:
    """Return `(new_component_count, [(lcsc_or_kind, ref_unit_cny, is_extended), ...])`."""
    mode = str(it.get("execution_mode") or "").strip().lower()
    params = dict(it.get("params") or {})
    op = _item_op(it)
    if mode in ("bom_3way_sync", "pcb_geometry_fix", "pcb_pour_reshape", "gpio_remap", "rf_or_diff_fix", "manual_only"):
        return 0, []
    if op in _PURE_SCH_ONLY_OPS or op in ("tie_floating_pot_terminal", "rewire_component_pins", "upgrade_resistor_package"):
        return 0, []

    if op in ("power_rail_protection", "add_power_rail_protection", "neg_power_rail_protection"):
        parts: list[tuple[str, float, bool]] = []
        v_max = abs(float(params.get("rail_v_max") or params.get("rail_v_min") or 12.0))
        if op == "neg_power_rail_protection":
            strat = str(params.get("strategy") or "auto").strip().lower()
            use_schottky = strat == "schottky" or (strat == "auto" and v_max < 4.5)
            if use_schottky:
                parts.append(("C8678", _lookup_ref_price_cny("C8678", "diode"), False))
            else:
                parts.append(("C20917", _lookup_ref_price_cny("C20917", "mosfet"), False))
                if v_max > 10.0:
                    parts.append(("C213123", _lookup_ref_price_cny("C213123", "zener"), _is_lcsc_extended("C213123")))
                    parts.append(("C25803", _lookup_ref_price_cny("C25803", "passive"), False))
        else:
            if params.get("include_pmos", True):
                parts.append(("C15127", _lookup_ref_price_cny("C15127", "mosfet"), False))
            need_z = params.get("include_zener_clamp")
            if v_max > 10.0 if need_z is None else bool(need_z):
                parts.append(("C213123", _lookup_ref_price_cny("C213123", "zener"), _is_lcsc_extended("C213123")))
                parts.append(("C25803", _lookup_ref_price_cny("C25803", "passive"), False))
            if params.get("include_led", False):
                parts.append(("C72043", _lookup_ref_price_cny("C72043", "led"), False))
                parts.append(("C25804", _lookup_ref_price_cny("C25804", "passive"), False))
        if params.get("include_ferrite_bead", True):
            parts.append(("C1015", _lookup_ref_price_cny("C1015", "ferrite_bead"), False))
        if params.get("include_debug_0r", True):
            parts.append(("C21189", _lookup_ref_price_cny("C21189", "passive"), False))
        if params.get("include_decoupling", True):
            dec_vals = params.get("decoupling_values")
            n_dec = len(dec_vals) if isinstance(dec_vals, (list, tuple)) else 2
            parts.extend([("C14663", _lookup_ref_price_cny("C14663", "passive"), False)] * max(0, n_dec))
        return len(parts), parts

    if op == "opamp_r_iso":
        parts = [("C22859", _lookup_ref_price_cny("C22859", "passive"), False)]
        if params.get("include_dummy_load"):
            parts.append(("C21190", _lookup_ref_price_cny("C21190", "passive"), False))
        return len(parts), parts

    if op in ("add_passive_component", "trimmer_overvoltage_clamp", "split_net_insert") or mode == "sch_primitive_patch":
        qty = max(1, int(params.get("quantity") or 1))
        lcsc = normalize_lcsc_id(params.get("lcsc_id") or it.get("lcsc_id") or "")
        p_cny = _resolve_item_target_unit_price(it, qty=5) or _lookup_ref_price_cny(lcsc, "passive")
        is_ext = _is_lcsc_extended(lcsc, part_class_hint=params.get("jlcpcb_part_class")) if lcsc else False
        return qty, [(lcsc or "passive", p_cny, is_ext)] * qty
    return 0, []


def _collect_doc_extended_species(doc: PcbDocument) -> tuple[dict[str, set[str]], dict[str, str]]:
    """Map populated Extended Part species key -> set of designators (upper), and designator -> species key."""
    species_to_des: dict[str, set[str]] = {}
    des_to_species: dict[str, str] = {}
    for comp in doc.components.values():
        des = (comp.designator or "").strip().upper()
        if not des or des.startswith("={") or is_component_dnp(comp):
            continue
        if any(str(comp.attrs.get(k) or "").strip().upper() in _DNP_FALSY for k in ("Add into BOM", "BOM", "Mounted")):
            continue
        raw_lcsc = str(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or "").strip().upper()
        lcsc = raw_lcsc if _LCSC_RE.match(raw_lcsc) else ""
        cls_n, is_basic = normalize_part_class(comp.attrs.get("JLCPCB Part Class") or comp.attrs.get("Part Class") or "")
        if not cls_n and lcsc:
            vp = lookup_verified_part(lcsc)
            is_basic = bool(vp.get("is_basic_part")) if vp is not None else False
            cls_n = "Basic Part" if is_basic else "Extended Part"
        if cls_n != "Extended Part" or is_basic:
            continue
        mpn = str(comp.attrs.get("Manufacturer Part") or "").strip().upper()
        skey = lcsc or (f"MPN:{mpn}" if mpn and not mpn.startswith("={") else "")
        if skey:
            species_to_des.setdefault(skey, set()).add(des)
            des_to_species[des] = skey
    return species_to_des, des_to_species


def _board_area_and_dims_mm(doc: PcbDocument) -> tuple[float, float, float]:
    bpoly = build_board_outline_polygon(doc)
    if bpoly is not None and not bpoly.is_empty:
        x0, y0, x1, y1 = bpoly.bounds
        w_mm, h_mm = max(10.0, (x1 - x0) * MIL_TO_MM), max(10.0, (y1 - y0) * MIL_TO_MM)
        return round(max(100.0, float(bpoly.area) * (MIL_TO_MM ** 2)), 2), round(w_mm, 2), round(h_mm, 2)
    xs, ys = [c.x for c in doc.components.values()], [c.y for c in doc.components.values()]
    if xs and ys:
        w_mm, h_mm = max(25.0, (max(xs) - min(xs) + 300.0) * MIL_TO_MM), max(25.0, (max(ys) - min(ys) + 300.0) * MIL_TO_MM)
        return round(w_mm * h_mm, 2), round(w_mm, 2), round(h_mm, 2)
    return 2500.0, 50.0, 50.0


def _compute_risk_score(all_items: list[dict[str, Any]], selected_ids: set[str], pf_summary: dict[str, Any]) -> int:
    score = 0
    for idx, it in enumerate(all_items, start=1):
        if str(it.get("item_id") or f"RSH-{idx:03d}") in selected_ids:
            continue
        tier = str(it.get("tier") or "").strip().upper()
        sev = str(it.get("severity") or "").strip().upper()
        title_u = str(it.get("title") or "").upper()
        codes = _item_codes(it)
        if tier == "P0_CRITICAL" or sev == "CRITICAL":
            score += 22
        elif tier == "MANUAL_REVIEW":
            score += 14 if ("[CRITICAL]" in title_u or bool(codes & {"PACKAGE_PINOUT_MISMATCH", "THERMAL_RUNAWAY_RISK"})) else (1 if "[INFO]" in title_u else 4)
        elif tier == "P1_RECOMMENDED":
            score += 7
        elif tier == "P2_OPTIMIZE":
            score += 1
        else:
            score += 3
    if not all_items:
        score = int(pf_summary.get("confirmed_critical_count") or 0) * 22
    return max(0, min(100, int(score)))


def _build_pros_cons(sc: dict[str, Any]) -> tuple[list[str], list[str]]:
    sid, pros, cons = sc["scenario_id"], [], []
    if sc["critical_findings_resolved"] > 0:
        pros.append(f"消除 {sc['critical_findings_resolved']} 项 P0/CRITICAL 级致命电气与制造隐患")
    if sid == "conservative_minimal":
        pros.append("保持原板框与封装完全不变（板面积变化 0.0%），回归与贴片风险最低")
        if sc["item_count"] == 0:
            pros.append("当前无待自动修复的 P0 阻断项，可直接进入小批验证")
        cons.append("未执行扩展库基础料替换，无法释放 SMT 换料费与批量 BOM 降本红利")
        if sc["remaining_risk_score"] >= 20:
            cons.append(f"未纳入 P1 防护/退耦/射频加固项，剩余工程风险分仍较高（{sc['remaining_risk_score']}/100）")
    elif sid == "cost_optimized":
        if sc["unique_extended_eliminated"] > 0:
            pros.append(f"清零 {sc['unique_extended_eliminated']} 款 SMT 扩展库料号，单批直省换料费 ¥{sc['estimated_feeder_savings_cny']:.2f}")
        if sc["bom_swap_count"] > 0:
            pros.append(f"完成 {sc['bom_swap_count']} 处同封装基础库换料，不增板面积（0.0%）且中大批量单板成本最低")
        else:
            pros.append("在保持零扩板前提下已完成全部可安全替换的基础库物料收敛")
        cons.append("未增补电源防反接、0Ω 分段调试电阻与额外退耦加固，首次上电排障容错率较低")
        if sc["remaining_risk_score"] >= 20:
            cons.append(f"仍保留部分 P1 工程体验/EMC 优化项未处理（剩余风险分 {sc['remaining_risk_score']}/100）")
    else:
        pros.append(
            f"覆盖全部可自动化工程项（共 {sc['item_count']} 项，消缺 P0={sc['critical_findings_resolved']} / P1={sc['warning_findings_resolved']}），"
            f"剩余风险分最低（{sc['remaining_risk_score']}/100）"
        )
        if sc["new_components_added"] > 0:
            pros.append(f"联动补齐 {sc['new_components_added']} 颗防护/退耦/调试器件，显著提升首板上电安全性与分段定位效率")
        if sc["estimated_feeder_savings_cny"] > 0:
            pros.append(f"同时保留净换料费节省 ¥{sc['estimated_feeder_savings_cny']:.2f}")
        if sc["requires_board_expansion"]:
            cons.append(f"新增器件需适度外扩板框（预计面积 +{sc['board_area_delta_pct']:.1f}%），须确认外壳/结构安装干涉")
        elif sc["new_components_added"] > 0:
            cons.append(f"新增 {sc['new_components_added']} 颗器件增加少量贴片与物料成本，执行后需快速复核丝印与 DRC")
        else:
            cons.append("改动覆盖面最广，执行后建议跑完整 DRC 与人工核对 MANUAL_REVIEW 清单")
    return pros, cons


def _evaluate_single_scenario(
    scenario_id: str,
    doc: PcbDocument,
    all_items: list[dict[str, Any]],
    selected_items: list[dict[str, Any]],
    *,
    volumes: tuple[int, ...],
    feeder_fee_cny: float,
    species_to_des: dict[str, set[str]],
    des_to_species: dict[str, str],
    board_area_mm2: float,
    board_w_mm: float,
    board_h_mm: float,
    pf_summary: dict[str, Any],
) -> dict[str, Any]:
    label_zh, desc_zh = _SCENARIO_META[scenario_id]
    selected_ids = [str(it.get("item_id") or "") for it in selected_items]
    new_comp_count = bom_swap_count = pcb_geom_edits = crit_resolved = warn_resolved = 0
    has_expansion_op = False
    added_parts_detail: list[tuple[str, float, bool]] = []
    added_ext_keys: set[str] = set()
    swapped_to_basic_des: set[str] = set()
    synthetic_ext_elim: set[str] = set()

    for it in selected_items:
        tier = str(it.get("tier") or "").strip().upper()
        sev = str(it.get("severity") or "").strip().upper()
        mode = str(it.get("execution_mode") or "").strip().lower()
        params, op, codes = dict(it.get("params") or {}), _item_op(it), _item_codes(it)

        if tier == "P0_CRITICAL" or sev == "CRITICAL" or (tier == "" and bool(codes & _CONSERVATIVE_SAFETY_CODES)):
            crit_resolved += 1
        elif tier in ("P1_RECOMMENDED", "AUTO_SAFE") or sev == "WARNING":
            warn_resolved += 1

        if mode == "bom_3way_sync" or op == "upgrade_resistor_package":
            bom_swap_count += 1
            cls_n, target_basic = normalize_part_class(
                params.get("jlcpcb_part_class") or it.get("jlcpcb_part_class") or "",
                is_basic_hint=True if _is_cost_down_item(it) else None,
            )
            if not cls_n:
                t_lcsc = normalize_lcsc_id(params.get("lcsc_id") or params.get("new_lcsc_id") or it.get("lcsc_id") or "")
                target_basic = (not _is_lcsc_extended(t_lcsc)) if t_lcsc else False
            if target_basic:
                des_list = [str(d).strip().upper() for d in (it.get("designators") or []) if str(d).strip()]
                if not des_list and params.get("designator"):
                    des_list = [str(params["designator"]).strip().upper()]
                matched_doc = False
                for d in des_list:
                    if d in des_to_species:
                        swapped_to_basic_des.add(d)
                        matched_doc = True
                if not matched_doc and (
                    params.get("counts_toward_feeder_savings") is True
                    or "COST_DOWN_EXTENDED_PART" in codes
                    or str(params.get("old_jlcpcb_part_class") or "").strip().lower().startswith("extended")
                ):
                    old_k = (
                        normalize_lcsc_id(params.get("old_lcsc_id") or params.get("current_lcsc_id") or "")
                        or str(params.get("old_mpn") or "").strip().upper()
                        or str(it.get("item_id") or "")
                    )
                    if old_k:
                        synthetic_ext_elim.add(old_k)

        if mode in _PCB_GEOM_MODES or (mode == "sch_primitive_patch" and op not in _PURE_SCH_ONLY_OPS):
            pcb_geom_edits += 1
        if op in _EXPANSION_CAPABLE_OPS or bool(params.get("requires_board_expansion")):
            has_expansion_op = True

        n_new, parts_list = _estimate_item_new_parts(it)
        new_comp_count += n_new
        added_parts_detail.extend(parts_list)
        for p_id, _p_cny, is_ext in parts_list:
            if is_ext and p_id not in species_to_des:
                added_ext_keys.add(p_id)

    elim_keys = [k for k, ds in sorted(species_to_des.items()) if ds and ds.issubset(swapped_to_basic_des)]
    for k in sorted(synthetic_ext_elim):
        if k not in elim_keys:
            elim_keys.append(k)
    unique_ext_elim, added_ext_cnt = len(elim_keys), len(added_ext_keys)
    feeder_savings = round((unique_ext_elim - added_ext_cnt) * float(feeder_fee_cny), 2)

    requires_exp, area_delta_pct = False, 0.0
    if scenario_id not in ("conservative_minimal", "cost_optimized") and new_comp_count > 0:
        existing_pop = sum(1 for c in doc.components.values() if not is_component_dnp(c))
        spare_ratio = max(0.0, (board_area_mm2 - existing_pop * 26.0) / max(board_area_mm2, 1.0))
        added_area_mm2 = sum(32.0 if p[1] >= 0.12 else 18.0 for p in added_parts_detail)
        if has_expansion_op or (new_comp_count >= 4 and (spare_ratio < 0.35 or added_area_mm2 > 0.10 * board_area_mm2)):
            requires_exp = True
            expand_edge = min(board_w_mm, board_h_mm)
            strip_depth = max(4.0, (added_area_mm2 * 1.35) / max(expand_edge, 15.0))
            area_delta_pct = round(min(45.0, max(5.0, (strip_depth * expand_edge) / max(board_area_mm2, 100.0) * 100.0)), 1)

    added_parts_cost = round(sum(p[1] for p in added_parts_detail), 4)
    area_delta_cm2 = (board_area_mm2 * (area_delta_pct / 100.0)) / 100.0
    new_area_mm2 = board_area_mm2 * (1.0 + area_delta_pct / 100.0)

    net_delta_by_vol: dict[int, float] = {}
    for vol in volumes:
        v_int = max(1, int(vol))
        disc = _volume_discount_factor(v_int)
        bom_delta = sum(p[1] * disc * v_int for p in added_parts_detail)
        for it in selected_items:
            if str(it.get("execution_mode") or "").strip().lower() != "bom_3way_sync":
                continue
            q_pb = max(1, len(it.get("designators") or []) or 1)
            pricing = it.get("pricing") if isinstance(it.get("pricing"), dict) else {}
            new_u = _resolve_item_target_unit_price(it, qty=v_int * q_pb) or 0.02
            old_u = pricing.get("old_unit_price_cny")
            if isinstance(old_u, (int, float)) and math.isfinite(float(old_u)) and float(old_u) > 0.0:
                unit_diff = new_u - float(old_u)
            else:
                unit_diff = (-0.30 * new_u) if _is_cost_down_item(it) else (0.25 * new_u)
            bom_delta += unit_diff * q_pb * v_int
        pcb_exp = 0.0
        if requires_exp and area_delta_cm2 > 0.0 and not (v_int <= 10 and new_area_mm2 <= 10000.0):
            pcb_exp = area_delta_cm2 * (0.045 if v_int >= 100 else 0.08) * v_int
        net_delta_by_vol[v_int] = round(bom_delta + pcb_exp - feeder_savings, 2)

    rem_risk = _compute_risk_score(all_items, set(selected_ids), pf_summary)
    effort = (
        "LOW" if (new_comp_count == 0 and not requires_exp and pcb_geom_edits <= 4)
        else ("HIGH" if (requires_exp or new_comp_count >= 5 or pcb_geom_edits >= 8) else "MEDIUM")
    )
    sc: dict[str, Any] = {
        "scenario_id": scenario_id, "label_zh": label_zh, "description_zh": desc_zh,
        "selected_item_ids": selected_ids, "item_count": len(selected_items),
        "new_components_added": new_comp_count, "bom_swap_count": bom_swap_count,
        "pcb_geometry_edits_count": pcb_geom_edits, "requires_board_expansion": requires_exp,
        "board_area_delta_pct": area_delta_pct, "unique_extended_eliminated": unique_ext_elim,
        "eliminated_extended_part_keys": elim_keys, "added_extended_parts_count": added_ext_cnt,
        "estimated_feeder_savings_cny": feeder_savings, "estimated_added_parts_cost_cny": added_parts_cost,
        "net_delta_cny_by_volume": net_delta_by_vol, "critical_findings_resolved": crit_resolved,
        "warning_findings_resolved": warn_resolved, "remaining_risk_score": rem_risk, "rework_effort": effort,
    }
    sc["pros"], sc["cons"] = _build_pros_cons(sc)
    return sc


def _choose_recommendation(scenarios: dict[str, dict[str, Any]], volumes: tuple[int, ...]) -> tuple[str, str]:
    cons, cost, hirel = scenarios["conservative_minimal"], scenarios["cost_optimized"], scenarios["high_reliability_debug"]
    v0 = max(1, int(volumes[0])) if volumes else 5
    risk_drop = cons["remaining_risk_score"] - hirel["remaining_risk_score"]
    extra_proto = hirel["net_delta_cny_by_volume"].get(v0, 0.0) - cost["net_delta_cny_by_volume"].get(v0, 0.0)

    if (
        hirel["item_count"] > cost["item_count"]
        and (risk_drop >= 10 or hirel["warning_findings_resolved"] >= 2)
        and (not hirel["requires_board_expansion"] or hirel["board_area_delta_pct"] <= 35.0)
        and extra_proto <= 80.0
    ):
        return (
            "high_reliability_debug",
            f"推荐首版/工程打样优先采用「高可靠/分段调试友好版」：较最小改动版额外降低 {risk_drop} 分剩余风险"
            f"（剩余风险分 {hirel['remaining_risk_score']}/100，新增 {hirel['new_components_added']} 颗防护/退耦/调试器件），"
            f"且 {v0} 片打样较降本版仅多投入 ¥{max(0.0, extra_proto):.2f}；"
            f"若已定型进入百片以上量产且结构严格限尺寸，可直接选用「极限降本版」（省换料费 ¥{cost['estimated_feeder_savings_cny']:.2f}）。",
        )
    if cost["estimated_feeder_savings_cny"] > cons["estimated_feeder_savings_cny"] and cost["item_count"] > cons["item_count"]:
        return (
            "cost_optimized",
            f"推荐采用「极限降本版」：在完成全部 {cost['critical_findings_resolved']} 项 P0 排雷与零扩板（0.0%）前提下，"
            f"清零 {cost['unique_extended_eliminated']} 款扩展库料号，单批直接节省换料费 ¥{cost['estimated_feeder_savings_cny']:.2f}，"
            f"且在 {v0} 片及大批量下均实现最优净成本。",
        )
    return (
        "conservative_minimal",
        f"推荐采用「稳妥最小改动版」：当前主要集中在 {cons['critical_findings_resolved']} 项 P0 电气/制造安全修复，"
        f"无需扩板（0.0%）且返工量最低（{cons['rework_effort']}），可最快闭环打样验证。",
    )


def format_scenario_tradeoff_markdown(tradeoff: dict[str, Any]) -> str:
    """Render a concise engineering-grade Chinese Markdown side-by-side scenario comparison report."""
    scenarios: dict[str, dict[str, Any]] = dict(tradeoff.get("scenarios") or {})
    order = [k for k in (tradeoff.get("scenario_order") or SCENARIO_ORDER) if k in scenarios]
    vols = [int(v) for v in (tradeoff.get("volumes") or (5, 100, 1000))]
    proj = str(tradeoff.get("project_name") or "PCB")
    rec_id = str(tradeoff.get("recommended_scenario") or "")
    rec_label = scenarios.get(rec_id, {}).get("label_zh", rec_id)
    bl = dict(tradeoff.get("baseline") or {})

    lines = [
        f"# 整板改版多方案权衡评估 (`{proj}`)",
        "",
        f"- **基线概况**: 板面积 `{bl.get('board_area_mm2', 0)} mm²` | 提案总项 `{bl.get('total_plan_items', 0)}`（可自动 `{bl.get('automatable_items', 0)}`，人工核查 `{bl.get('manual_review_items', 0)}`）| 基线风险分 `{bl.get('baseline_risk_score', 0)}/100`",
        f"- **推荐策略**: **`{rec_label}`** (`{rec_id}`)",
        f"- **决策依据**: {tradeoff.get('recommendation_rationale', '')}",
        "",
        "## 三方案核心指标对比表（负值净成本 = 净节省，正值 = 增配投入）",
        "",
    ]
    headers = ["评估维度"] + [f"{scenarios[k]['label_zh']} (`{k}`)" for k in order]
    lines.append("| " + " | ".join(headers) + " |")
    lines.append("|" + "|".join(["---"] * len(headers)) + "|")

    def _row(name: str, vals: list[str]) -> str:
        return "| " + " | ".join([name] + vals) + " |"

    lines.append(_row("入选改版项数", [str(scenarios[k]["item_count"]) for k in order]))
    lines.append(_row("新增器件数", [f"{scenarios[k]['new_components_added']} 颗" for k in order]))
    lines.append(_row("BOM 换料项数", [str(scenarios[k]["bom_swap_count"]) for k in order]))
    lines.append(_row("PCB 几何/布线改动", [str(scenarios[k]["pcb_geometry_edits_count"]) for k in order]))
    lines.append(_row("板框外扩评估", [f"需扩板 (+{scenarios[k]['board_area_delta_pct']:.1f}%)" if scenarios[k]["requires_board_expansion"] else "零扩板 (0.0%)" for k in order]))
    lines.append(_row("扩展库清零 / 换料费节省", [f"{scenarios[k]['unique_extended_eliminated']} 款 / ¥{scenarios[k]['estimated_feeder_savings_cny']:.2f}" for k in order]))
    lines.append(_row("单板新增物料成本", [f"¥{scenarios[k]['estimated_added_parts_cost_cny']:.3f}/片" for k in order]))
    for v in vols:
        lines.append(_row(f"批量净成本变化 ({v} 片)", [f"{scenarios[k]['net_delta_cny_by_volume'].get(v, 0.0):+.2f} 元" for k in order]))
    lines.append(_row("消缺统计 (P0 / P1)", [f"P0={scenarios[k]['critical_findings_resolved']} / P1={scenarios[k]['warning_findings_resolved']}" for k in order]))
    lines.append(_row("剩余风险分 (越低越安全)", [f"{scenarios[k]['remaining_risk_score']} / 100" for k in order]))
    lines.append(_row("返工/验证工作量", [f"`{scenarios[k]['rework_effort']}`" for k in order]))
    lines.append("")

    for k in order:
        sc = scenarios[k]
        lines.append(f"### {sc['label_zh']} (`{k}`){' ★推荐' if k == rec_id else ''}")
        lines.append(f"- 定位：{sc['description_zh']}")
        lines.append(f"- 入选 `approved_item_ids`：`{', '.join(sc['selected_item_ids']) or '（无）'}`")
        lines.extend(f"  - 优势：{p}" for p in (sc.get("pros") or []))
        lines.extend(f"  - 权衡：{c}" for c in (sc.get("cons") or []))
        lines.append("")
    return "\n".join(lines).rstrip() + "\n"


def compare_reshape_scenarios(
    doc: PcbDocument,
    plan_dict: dict[str, Any],
    *,
    volumes: tuple[int, ...] = (5, 100, 1000),
    feeder_fee_cny: float = 20.0,
) -> dict[str, Any]:
    """Compare 3 deterministic reshape strategies side-by-side in memory (< 1s) before execution."""
    norm_volumes = tuple(max(1, int(v)) for v in (volumes or (5, 100, 1000)))
    all_items: list[dict[str, Any]] = []
    for idx, raw in enumerate(plan_dict.get("items") or [], start=1):
        if isinstance(raw, dict):
            it = dict(raw)
            it.setdefault("item_id", f"RSH-{idx:03d}")
            all_items.append(it)

    pf_summary = dict(plan_dict.get("preflight_summary") or {})
    species_to_des, des_to_species = _collect_doc_extended_species(doc)
    board_area_mm2, board_w_mm, board_h_mm = _board_area_and_dims_mm(doc)

    cons_items = [it for it in all_items if _is_conservative_safety_item(it)]
    cons_ids = {str(it["item_id"]) for it in cons_items}
    cost_items = [it for it in all_items if str(it["item_id"]) in cons_ids or _is_cost_optimized_extra_item(it)]
    hirel_items = [it for it in all_items if _item_is_automatable(it)]

    subsets = {"conservative_minimal": cons_items, "cost_optimized": cost_items, "high_reliability_debug": hirel_items}
    scenarios = {
        sid: _evaluate_single_scenario(
            sid, doc, all_items, subsets[sid],
            volumes=norm_volumes, feeder_fee_cny=float(feeder_fee_cny),
            species_to_des=species_to_des, des_to_species=des_to_species,
            board_area_mm2=board_area_mm2, board_w_mm=board_w_mm, board_h_mm=board_h_mm,
            pf_summary=pf_summary,
        )
        for sid in SCENARIO_ORDER
    }
    rec_id, rationale = _choose_recommendation(scenarios, norm_volumes)
    src_path = getattr(doc, "source_path", None)
    result: dict[str, Any] = {
        "ok": True,
        "project_name": str(plan_dict.get("project_name") or (src_path.stem if src_path is not None else "board")),
        "plan_id": str(plan_dict.get("plan_id") or ""),
        "volumes": list(norm_volumes),
        "feeder_fee_cny": float(feeder_fee_cny),
        "baseline": {
            "board_area_mm2": board_area_mm2, "board_width_mm": board_w_mm, "board_height_mm": board_h_mm,
            "total_plan_items": len(all_items), "automatable_items": len(hirel_items),
            "manual_review_items": len(all_items) - len(hirel_items),
            "total_extended_species": len(species_to_des),
            "baseline_risk_score": _compute_risk_score(all_items, set(), pf_summary),
        },
        "scenarios": scenarios,
        "scenario_order": list(SCENARIO_ORDER),
        "recommended_scenario": rec_id,
        "recommendation_rationale": rationale,
    }
    result["comparison_table_markdown"] = format_scenario_tradeoff_markdown(result)
    return result
