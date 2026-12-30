"""Wave-2 Findings → Actionable `reshape_planner` Proposal Bridge.

Closes the detection-to-remediation loop by converting Wave-2 engineering audit
findings into concrete, executable `plan_board_reshape` items (`P0_CRITICAL`,
`P1_RECOMMENDED`, or structured `MANUAL_REVIEW`) without bloating `reshape_planner.py`:
1. `MLCC_DC_BIAS_DERATING_CRITICAL` -> same-package higher-voltage Basic Part `bom_3way_sync`
   (or package-upscale `MANUAL_REVIEW` with exact `C_eff` gain & LCSC part).
2. `ANALOG_ADC_FRONTEND_LOGIC_ERROR` (`adc_divider_overrange`) -> E24 resistor `bom_3way_sync`
   using verified JLCPCB Basic Parts (protecting both divider resistors from cost-down).
3. `THERMAL_RUNAWAY_RISK` -> actionable thermal remedy card referencing `plan_power_topology_swap`
   with measured copper/via metrics and estimated `T_J`.
4. Failing PDN impedance rails (`PDN_ANTI_RESONANCE_SPIKE` / `PDN_TARGET_IMPEDANCE_EXCEEDED`) ->
   bridging decoupling capacitor addition recommendations (`P1_RECOMMENDED` / `MANUAL_REVIEW`).
"""

from __future__ import annotations

import logging
import math
import re
from typing import Any

from shapely.errors import GEOSException

from ..data.verified_parts import lookup_verified_part
from ..eda.lceda_lcsc import _OFFLINE_VERIFIED_JLCPCB_CATALOG
from ..eprj3.parser import PcbDocument
from .pdn_impedance import analyze_pdn_impedance
from .power_topology import _JLC_BASIC_RES_0603
from .preflight import PreflightReport
from .rlc_audit import format_capacitance, format_resistance

logger = logging.getLogger(__name__)


def _parse_ohm_str(raw: str) -> float | None:
    s = (raw or "").strip().upper().replace("Ω", "").replace("OHM", "").replace(" ", "")
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([RKM]?)", s)
    if not m:
        return None
    val = float(m.group(1))
    mult = {"": 1.0, "R": 1.0, "K": 1e3, "M": 1e6}.get(m.group(2), 1.0)
    return val * mult


def _infer_comp_smd_pkg(comp: Any) -> str:
    blob = " ".join(
        str(comp.attrs.get(k) or "")
        for k in ("Supplier Footprint", "Footprint", "FootprintName", "Package")
        if comp.attrs.get(k)
    ).upper()
    for code in ("0402", "0603", "0805", "1206"):
        if code in blob:
            return code
    return "0603"


def _find_verified_basic_resistor(target_ohm: float, package: str) -> dict[str, Any] | None:
    """Find the closest verified JLCPCB Basic Part resistor in `package` within ±5.5% of `target_ohm`."""
    best: tuple[float, dict[str, Any]] | None = None
    pkg_u = package.upper()
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if not item.get("is_basic_part"):
            continue
        if str(item.get("package", "")).upper() != pkg_u:
            continue
        val_s = str(item.get("value") or "")
        if "Ω" not in val_s and "R" not in val_s.upper() and "K" not in val_s.upper() and "M" not in val_s.upper():
            continue
        if any(u in val_s.upper() for u in ("F", "H")):
            continue
        r_ohm = _parse_ohm_str(val_s)
        if r_ohm is None or r_ohm <= 0.0:
            continue
        rel_err = abs(r_ohm - target_ohm) / max(target_ohm, 1.0)
        if rel_err <= 0.055 and (best is None or rel_err < best[0]):
            best = (rel_err, item)
    if pkg_u == "0603":
        for r_ohm_int, (r_lcsc, r_mpn) in _JLC_BASIC_RES_0603.items():
            rel_err = abs(float(r_ohm_int) - target_ohm) / max(target_ohm, 1.0)
            if rel_err <= 0.055 and (best is None or rel_err < best[0]):
                best = (
                    rel_err,
                    {
                        "lcsc_id": r_lcsc,
                        "mpn": r_mpn,
                        "manufacturer": "UNI-ROYAL",
                        "value": format_resistance(float(r_ohm_int)),
                        "package": "0603",
                        "is_basic_part": True,
                    },
                )
    return dict(best[1]) if best is not None else None


def build_wave2_reshape_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    covered_keys: set[tuple[str, str, str]],
    *,
    protected_designators: set[str] | None = None,
    include_pdn_bridge: bool = True,
) -> tuple[list[dict[str, Any]], set[str]]:
    """Convert Wave-2 preflight & PDN findings into actionable reshape proposals."""
    items: list[dict[str, Any]] = []
    extra_protected: set[str] = set()
    already_prot = {d.strip().upper() for d in (protected_designators or set()) if d}
    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}

    for f in preflight_report.findings:
        des0 = f.designators[0] if f.designators else ""
        fkey = (f.code, des0.upper(), (f.net_name or "").upper())
        if fkey in covered_keys:
            continue

        # 1. MLCC DC-Bias Derating -> same-package Basic Part upgrade OR package-upscale MANUAL_REVIEW
        if f.code == "MLCC_DC_BIAS_DERATING_CRITICAL":
            m = f.metrics or {}
            worst_des = str(m.get("worst_cap_designator") or des0).strip()
            worst_pkg = str(m.get("worst_cap_package") or "").strip().upper()
            recs = list(m.get("recommended_replacements") or [])
            if not worst_des:
                continue
            covered_keys.add(fkey)
            extra_protected.add(worst_des.upper())
            for d_all in f.designators:
                extra_protected.add(d_all.upper())

            # Pick a same-package higher-retention Basic Part if available and not already upgraded by overstress
            same_pkg_rec = next(
                (
                    r for r in recs
                    if isinstance(r, dict)
                    and str(r.get("package") or "").upper() == worst_pkg
                    and str(r.get("lcsc_id") or "").upper().startswith("C")
                ),
                None,
            )
            if same_pkg_rec is not None and worst_des.upper() not in already_prot:
                rec_lcsc = str(same_pkg_rec.get("lcsc_id") or "").strip().upper()
                verified_rec = lookup_verified_part(rec_lcsc) or {}
                rec_nom_uf = float(same_pkg_rec.get("nominal_uf") or 0.0)
                rec_val = str(same_pkg_rec.get("value") or verified_rec.get("value") or "").strip()
                if not rec_val and rec_nom_uf > 0.0:
                    rec_val = format_capacitance(rec_nom_uf * 1e-6)
                rec_mfr = str(same_pkg_rec.get("manufacturer") or verified_rec.get("manufacturer") or "").strip()
                rec_pkg = str(same_pkg_rec.get("package") or verified_rec.get("package") or worst_pkg).strip()
                cur_comp = comp_by_des.get(worst_des.upper())
                cur_val = str((cur_comp.attrs.get("Value") if cur_comp is not None else "") or "").strip()
                cap_change_tag = f" ({cur_val} → {rec_val})" if (cur_val and rec_val and cur_val.upper() != rec_val.upper()) else (f" ({rec_val})" if rec_val else "")
                is_auto_mlcc = bool(rec_lcsc and rec_val)
                items.append(
                    {
                        "tier": "P1_RECOMMENDED" if is_auto_mlcc else "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"升级 {worst_des}{cap_change_tag} 抑制 MLCC 直流偏压降容 ({rec_lcsc} {same_pkg_rec.get('voltage_rating', '')})",
                        "plain_summary": (
                            f"{worst_des} ({worst_pkg}) 在 {m.get('rail_voltage_v', '?')}V 直流偏压下有效容值仅剩 "
                            f"{float(m.get('worst_cap_c_eff_uf', 0.0)):.2f}uF（衰减 {float(m.get('worst_cap_loss_pct', 0.0)):.0f}%）；"
                            f"同封装升级为 {same_pkg_rec.get('mpn')} ({rec_lcsc}, {rec_pkg} {rec_val} {same_pkg_rec.get('voltage_rating', '')})"
                            + (f"（标称容值同步由 {cur_val} 调整为 {rec_val}）" if (cur_val and rec_val and cur_val.upper() != rec_val.upper()) else "")
                            + " 可显著恢复有效容值。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [worst_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": is_auto_mlcc,
                        "selected_by_default": False,
                        "execution_mode": "bom_3way_sync" if is_auto_mlcc else "manual_only",
                        "params": {
                            "designator": worst_des,
                            "lcsc_id": rec_lcsc,
                            "value": rec_val,
                            "package": rec_pkg,
                            "voltage_rating": str(same_pkg_rec.get("voltage_rating") or ""),
                            "mpn": str(same_pkg_rec.get("mpn") or ""),
                            "manufacturer": rec_mfr,
                            "jlcpcb_part_class": str(same_pkg_rec.get("part_class") or "Basic Part"),
                        },
                        "adjustable_fields": ["lcsc_id", "value", "voltage_rating"] if is_auto_mlcc else [],
                        "risk_note": "同封装三端同步更新 Value/LCSC/耐压，已自动保护免受降本降压回退。",
                    }
                )
            else:
                best_rec = recs[0] if recs and isinstance(recs[0], dict) else {}
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"MLCC 直流偏压降容需扩封装/并联补容 ({', '.join(f.designators) or worst_des})",
                        "plain_summary": (
                            f"{f.message}"
                            + (
                                f" 推荐替代：{best_rec.get('mpn')} ({best_rec.get('lcsc_id')}, {best_rec.get('package')} {best_rec.get('voltage_rating', '')})，"
                                f"因涉及封装放大需人工核对焊盘。"
                                if best_rec
                                else ""
                            )
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {**dict(m), "package_change_required": True, "recommended_part": best_rec},
                        "adjustable_fields": [],
                        "risk_note": "高耐压/大容量低偏压 MLCC 需要放大封装（如 0402→0603/0805）或并联颗数，绝不静默改焊盘。",
                    }
                )
            continue

        # 2. Cross-Page ADC Divider Over-Range -> Executable E24 Resistor bom_3way_sync
        if f.code == "ANALOG_ADC_FRONTEND_LOGIC_ERROR" and (f.metrics or {}).get("sub_rule") == "adc_divider_overrange":
            m = f.metrics or {}
            rt_rec = float(m.get("recommended_r_top_ohm") or 0.0)
            rb_rec = float(m.get("recommended_r_bot_ohm") or 0.0)
            rt_old = float(m.get("r_top_ohm") or 0.0)
            rb_old = float(m.get("r_bot_ohm") or 0.0)
            if len(f.designators) >= 3 and rt_rec > 0.0 and rb_rec > 0.0:
                adc_des, rt_des, rb_des = f.designators[0], f.designators[1], f.designators[2]
                extra_protected.update({rt_des.upper(), rb_des.upper()})

                # Emit bom_3way_sync ONLY when a verified Basic Part LCSC ID exists; otherwise MANUAL_REVIEW
                changed_pairs: list[tuple[str, float, float]] = []
                if abs(rt_rec - rt_old) / max(rt_old, 1.0) > 0.02:
                    changed_pairs.append((rt_des, rt_old, rt_rec))
                if abs(rb_rec - rb_old) / max(rb_old, 1.0) > 0.02:
                    changed_pairs.append((rb_des, rb_old, rb_rec))
                emitted_any = False
                for r_des, r_old_v, r_new_v in changed_pairs:
                    r_comp = comp_by_des.get(r_des.upper())
                    pkg = _infer_comp_smd_pkg(r_comp) if r_comp is not None else "0603"
                    basic_r = _find_verified_basic_resistor(r_new_v, pkg)
                    val_str = basic_r["value"] if basic_r else format_resistance(r_new_v)
                    if basic_r is not None:
                        items.append(
                            {
                                "tier": "P0_CRITICAL",
                                "domain": "bom_rlc",
                                "title": f"重调 ADC 分压电阻 {r_des}: {format_resistance(r_old_v)} → {val_str} (防烧毁 {adc_des})",
                                "plain_summary": (
                                    f"{adc_des} 采样网络 '{f.net_name}' 当前分压达 {m.get('v_adc_calculated')}V > V_ref ({m.get('v_ref_limit')}V)；"
                                    f"将 {r_des} ({pkg}) 调整为 E24 标准值 {val_str} ({basic_r['lcsc_id']}) 可将满量程压回安全区间 {m.get('recommended_v_adc')}V。"
                                ),
                                "finding_codes": [f.code],
                                "designators": [r_des],
                                "nets": [f.net_name] if f.net_name else [],
                                "automatable": True,
                                "selected_by_default": True,
                                "execution_mode": "bom_3way_sync",
                                "params": {
                                    "designator": r_des,
                                    "value": val_str,
                                    "package": pkg,
                                    "lcsc_id": str(basic_r["lcsc_id"]),
                                    "mpn": str(basic_r["mpn"]),
                                    "manufacturer": str(basic_r.get("manufacturer") or "UNI-ROYAL"),
                                    "jlcpcb_part_class": "Basic Part",
                                },
                                "adjustable_fields": ["lcsc_id", "value"],
                                "risk_note": "同封装三端同步更新分压阻值与 LCSC 料号，同步保护免受基础库降本覆写。",
                            }
                        )
                    else:
                        items.append(
                            {
                                "tier": "MANUAL_REVIEW",
                                "domain": "bom_rlc",
                                "title": f"需人工选型重调 ADC 分压电阻 {r_des}: {format_resistance(r_old_v)} → {val_str} ({pkg})",
                                "plain_summary": (
                                    f"{adc_des} 采样网络 '{f.net_name}' 当前分压达 {m.get('v_adc_calculated')}V > V_ref ({m.get('v_ref_limit')}V)；"
                                    f"需将 {r_des} ({pkg}) 调整为 {val_str}（压回 {m.get('recommended_v_adc')}V），"
                                    f"离线基础库目录未收录 {pkg} 封装的 {val_str} 精确料号，请先调用 `search_lcsc_part` 选定真实 C 编号后再三端替换，绝不留旧料号导致 SMT 错贴。"
                                ),
                                "finding_codes": [f.code],
                                "designators": [r_des],
                                "nets": [f.net_name] if f.net_name else [],
                                "automatable": False,
                                "selected_by_default": False,
                                "execution_mode": "manual_only",
                                "params": {
                                    "designator": r_des,
                                    "recommended_value": val_str,
                                    "package": pkg,
                                    "recommended_tool": "search_lcsc_part",
                                },
                                "adjustable_fields": [],
                                "risk_note": "缺少匹配的立创 C 编号，拒绝无料号改写 Value 以防 SMT 仍贴旧阻值烧毁 ADC。",
                            }
                        )
                    emitted_any = True
                if emitted_any:
                    covered_keys.add(fkey)
                    continue

        # 3. Thermal Runaway -> Targeted Power Topology Swap / Thermal Via Array Recommendation
        if f.code == "THERMAL_RUNAWAY_RISK":
            m = f.metrics or {}
            covered_keys.add(fkey)
            reg_kind = str(m.get("regulator_kind") or "regulator")
            rec_tool = "plan_power_topology_swap" if reg_kind == "ldo" else "apply_dfm_and_thermal_fix"
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "power_upgrade",
                    "title": f"稳态结温超标 {des0} (T_J={float(m.get('tj_c', 0.0)):.1f}°C, P={float(m.get('p_diss_w', 0.0)):.2f}W)",
                    "plain_summary": (
                        f"{f.message}"
                        + (
                            " 建议调用 `plan_power_topology_swap` 将高压差 LDO 升级为同步 Buck 开关电源，或调用 `apply_dfm_and_thermal_fix(actions=['thermal_vias'])` 补打散热过孔阵列。"
                            if reg_kind == "ldo"
                            else " 建议调用 `apply_dfm_and_thermal_fix(actions=['thermal_vias'])` 补打 GND 散热过孔阵列并扩大散热铜皮。"
                        )
                    ),
                    "finding_codes": [f.code],
                    "designators": list(f.designators),
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {**dict(m), "recommended_tool": rec_tool},
                    "adjustable_fields": [],
                    "risk_note": "涉及电源拓扑替换或散热过孔阵列补打，请使用专用工具并经人工确认后复检。",
                }
            )
            continue

        # 3b. Wave-4 Package Pinout Mismatch -> P0_CRITICAL Manual Schematic/Footprint Fix Alert
        if f.code == "PACKAGE_PINOUT_MISMATCH":
            m = f.metrics or {}
            covered_keys.add(fkey)
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "connectivity",
                    "title": f"致命封装脚序错位核查 {des0} ({m.get('package') or m.get('detected_package') or '未知封装'})",
                    "plain_summary": f"{f.message} 请立即核对封装脚位与原理图连线（如 TO-252/DPAK vs TO-220 / SOT-23 vs SOT-89 / CH340E/X/K vs CH340N），避免通电烧毁。",
                    "finding_codes": [f.code],
                    "designators": list(f.designators),
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {**dict(m), "recommended_tool": "highlight_in_easyeda"},
                    "adjustable_fields": [],
                    "risk_note": "封装脚序错位涉及原理图与封装绑定，严禁盲目自动调换铜皮，须人工核对原厂手册后修正。",
                }
            )
            continue

        # 3c. Wave-4 Resistor 50% Power Derating -> Automatable Package+BOM Upgrade when 1206 LCSC match exists
        if f.code == "RESISTOR_POWER_DERATING_EXCEEDED":
            m = f.metrics or {}
            covered_keys.add(fkey)
            rec_pkg = str(m.get("recommended_min_package") or m.get("recommended_package") or "1206")
            from .bom_reconcile import build_power_resistor_upgrade_spec

            up_spec = build_power_resistor_upgrade_spec(doc, m, des0) if des0 else None
            if up_spec is not None:
                extra_protected.add(des0.upper())
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "power_upgrade",
                        "title": f"功率降额电阻升级 {des0} ({up_spec['from_package']} → {up_spec['target_package']} / {up_spec['lcsc_id']})",
                        "plain_summary": f"{f.message} 确认后将三端同步升级为 {up_spec['target_package']} ({up_spec['mpn']} / {up_spec['lcsc_id']}) 并重连走线。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "sch_primitive_patch",
                        "params": up_spec,
                        "adjustable_fields": ["target_package", "lcsc_id", "mpn"],
                    }
                )
            else:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"贴片电阻功率降额超标 {des0} ({m.get('package', '')} → 建议 {rec_pkg})",
                        "plain_summary": f"{f.message} 建议放大封装至 {rec_pkg}（满足 50% 功率降额红线）或增大阻值降低稳态耗散。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {**dict(m), "recommended_package": rec_pkg, "recommended_tool": "search_lcsc_part"},
                        "adjustable_fields": [],
                        "risk_note": "涉及封装焊盘变更，须人工替换封装后复查净距。",
                    }
                )
            continue

        # 3d. Wave-4 Analog Hazards & DFM Beautifier Routing
        if f.code in (
            "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND",
            "UNUSED_OPAMP_PINS_FLOATING",
            "AC_COUPLING_MISSING_DC_BIAS",
            "SMD_THERMAL_RELIEF_MISSING",
            "INTERFACE_POLARITY_SILKSCREEN_MISSING",
            "RF_CASCADE_BUDGET_VIOLATION",
        ):
            m = f.metrics or {}
            covered_keys.add(fkey)
            rec_tool_map = {
                "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND": "execute_interface_expansion",
                "UNUSED_OPAMP_PINS_FLOATING": "apply_dfm_and_thermal_fix",
                "AC_COUPLING_MISSING_DC_BIAS": "execute_interface_expansion",
                "SMD_THERMAL_RELIEF_MISSING": "apply_dfm_and_thermal_fix",
                "INTERFACE_POLARITY_SILKSCREEN_MISSING": "apply_dfm_and_thermal_fix",
                "RF_CASCADE_BUDGET_VIOLATION": "simulate_circuit_bode",
            }
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "rf_si_emc" if "RF" in f.code else ("bom_rlc" if "OPAMP" in f.code or "AC_" in f.code else "power_upgrade"),
                    "title": f"[{f.severity}] {f.code} ({', '.join(f.designators[:3]) or f.net_name or '全板'})",
                    "plain_summary": f"{f.message}",
                    "finding_codes": [f.code],
                    "designators": list(f.designators),
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {**dict(m), "recommended_tool": rec_tool_map.get(f.code, "apply_dfm_and_thermal_fix")},
                    "adjustable_fields": [],
                    "risk_note": f"可通过 `{rec_tool_map.get(f.code, 'apply_dfm_and_thermal_fix')}` 进行定向人工确认补丁处理。",
                }
            )
            continue

    # 4. Fast Offline PDN Impedance Bridge -> Decoupling Addition Proposal for Failing Primary Rail
    if include_pdn_bridge:
        try:
            pdn = analyze_pdn_impedance(doc, num_points=96)
            for r_info in pdn.get("rail_list") or []:
                if r_info.get("meets_target", True):
                    continue
                r_net = str(r_info.get("power_net") or "").strip()
                opt = r_info.get("optimization") or {}
                adds = list(opt.get("recommended_additions") or [])
                if not r_net or not adds:
                    continue
                top_add = adds[0]
                peak_red = float(opt.get("peak_reduction_db") or 0.0)
                if not math.isfinite(peak_red) or peak_red < 1.0:
                    continue
                pdn_key = ("PDN_DECOUPLING_BRIDGE", "", r_net.upper())
                if pdn_key in covered_keys:
                    continue
                covered_keys.add(pdn_key)
                kit_str = ", ".join(
                    f"{a['quantity']}× {a['value_label']} {a['package']} ({a['lcsc_part']})" for a in adds[:3]
                )
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"PDN 反谐振/目标阻抗超标 '{r_net}'：建议补装基础库退耦 ({top_add['value_label']} {top_add['lcsc_part']})",
                        "plain_summary": (
                            f"电源轨 '{r_net}' ({r_info.get('vdd_v')}V) 在 10kHz–{r_info.get('f_pdn_max_mhz')}MHz 内最大阻抗达 "
                            f"{r_info.get('max_z_in_band_ohm')}Ω（超目标 {r_info.get('z_target_mohm')}mΩ）；"
                            f"就近主控电源脚补装 {kit_str} 预计压低峰值 {peak_red:.1f} dB。"
                        ),
                        "finding_codes": ["PDN_TARGET_IMPEDANCE_EXCEEDED"],
                        "designators": list(r_info.get("load_designators") or [])[:4],
                        "nets": [r_net],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {
                            "power_net": r_net,
                            "z_target_mohm": r_info.get("z_target_mohm"),
                            "max_z_in_band_ohm": r_info.get("max_z_in_band_ohm"),
                            "peak_reduction_db": round(peak_red, 2),
                            "recommended_additions": adds[:4],
                            "recommended_tool": "analyze_pdn_impedance",
                        },
                        "adjustable_fields": [],
                        "risk_note": "PDN 退耦电容对安装环路电感极度敏感，须紧贴芯片供电脚 ≤ 60 mil 就近打孔入地；建议先运行 `analyze_pdn_impedance` 查看频域曲线确认。",
                    }
                )
        except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
            logger.warning("PDN bridge skipped during reshape plan: %s", exc)

    return items, extra_protected
