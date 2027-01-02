"""Formal Chinese Markdown (.md) and Dark-Theme HTML (.html) Board Audit Report Exporter.

Writes synchronized engineering audit reports organized into the v4.5 Three-Column
Engineering Verdict Structure (栏一：必改硬伤 / 栏二：物理特征核对 / 栏三：工艺与防呆优化建议)
for both full `audit_board` payloads and standalone `preflight` payloads.
"""

from __future__ import annotations

import html
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

_INTENT_CONFIRM_CODES: frozenset[str] = frozenset({
    "SCH_MULTI_LABEL_SAME_WIRE",
    "SCH_MULTI_LABEL_WIRE",
    "SCH_ORPHAN_WIRE_GRAPHIC_LINE",
    "ISOLATED_GROUND_BOUNDARY_DETECTED",
    "SPLIT_GROUND_ISOLATED_INFO",
    "ISOLATED_GROUND_BOUNDARY_INFO",
    "GROUND_SPLIT_FERRITE_BEAD_TRAP",
    "SPLIT_GROUND_MULTI_POINT_LOOP",
    "OPAMP_HIGH_DC_GAIN_OFFSET_RISK",
    "OUTPUT_PORT_HIGH_SERIES_IMPEDANCE",
    "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND",
    "UNUSED_OPAMP_PINS_FLOATING",
    "RF_CASCADE_BUDGET_VIOLATION",
    "POUR_COVERAGE_ANOMALY",
    "DUPLICATE_OVERLAPPING_POUR",
    "ASYMMETRIC_CUSTOM_RULE_BINDING",
    "LDO_MISSING_CAP",
})

_DFM_COSMETIC_INFO_CODES: frozenset[str] = frozenset({
    "INTERFACE_POLARITY_SILKSCREEN_MISSING",
    "PORT_LABEL_SILKSCREEN_MISPLACED",
    "SILKSCREEN_OVERLAP_PAD",
    "SILKSCREEN_OUTSIDE_BOARD",
    "SMD_THERMAL_RELIEF_MISSING",
    "FINE_PITCH_SOLDER_BRIDGE_RISK",
    "CONNECTOR_MISSING_SILKSCREEN",
    "OUT_OF_BOARD_SILKSCREEN",
})

_DFM_COSMETIC_CATEGORIES: frozenset[str] = frozenset({
    "dfm",
    "dfm_manufacturability",
    "silkscreen",
    "cosmetic",
    "aesthetic",
    "visual",
})

_AUTO_FIX_HINT_BY_CODE: dict[str, str] = {
    "PTH_PAD_ANNULAR_RING_VIOLATION": "plan_board_reshape -> fix_broken_mounting_holes (P0)",
    "GND_PLANES_NO_STITCHING_VIAS": "plan_board_reshape -> gnd_stitching (7.5mm 网格)",
    "SPARSE_GND_STITCHING_VIAS": "plan_board_reshape -> gnd_stitching",
    "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK": "plan_board_reshape -> opamp_r_iso",
    "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND": "plan_board_reshape -> opamp_r_iso (+Class-A 偏置)",
    "CAP_VOLTAGE_OVERSTRESS": "plan_board_reshape -> bom_3way_sync 升压替换",
    "CAP_SAME_RAIL_VOLTAGE_CLIFF": "plan_board_reshape -> bom_3way_sync 统一高耐压等级",
    "MCU_OCTAL_PSRAM_PIN_CONFLICT": "plan_board_reshape -> gpio_remap 自动换脚",
    "MODULE_ANTENNA_KEEPOUT_VIOLATION": "plan_board_reshape -> add_module_antenna_keepout",
    "POWER_TRUNK_NECKDOWN": "plan_board_reshape -> widen_power_trunk",
    "SOLDER_MASK_OPENING_BRIDGE_RISK": "plan_board_reshape -> solder_mask_bridge",
    "FLOATING_UNASSIGNED_VIA": "plan_board_reshape -> floating_via",
    "BOM_VALUE_MPN_MISMATCH": "plan_board_reshape -> bom_3way_sync 自动对账",
    "SMD_THERMAL_RELIEF_MISSING": "apply_dfm_and_thermal_fix(actions=['thermal_relief'])",
    "INTERFACE_POLARITY_SILKSCREEN_MISSING": "apply_dfm_and_thermal_fix(actions=['polarity_silkscreen'])",
    "THERMAL_RUNAWAY_RISK": "apply_dfm_and_thermal_fix(actions=['thermal_vias']) / plan_power_topology_swap",
}


def _normalize_report_stem(report_output_path: str | Path) -> Path:
    """Resolve `<stem>` from a `.md`/`.html` file path, stem path, or output directory."""
    raw = str(report_output_path).strip()
    if not raw:
        raise ValueError("report_output_path must not be empty.")
    p = Path(raw)
    if raw.endswith(("/", "\\")) or (p.exists() and p.is_dir()):
        return p / "audit_report"
    if p.suffix.lower() in (".md", ".markdown", ".html", ".htm"):
        return p.with_suffix("")
    return p


def _as_list(val: Any) -> list[Any]:
    return list(val) if isinstance(val, (list, tuple)) else []


def _as_dict(val: Any) -> dict[str, Any]:
    return dict(val) if isinstance(val, dict) else {}


_VERDICT_ZH: dict[str, str] = {
    "ACTION_REQUIRED": "禁止投板（需整改）",
    "WARNING": "存在告警",
    "PASS": "通过",
    "FAIL": "不通过",
    "EXEMPT": "豁免",
    "CRITICAL": "严重",
    "INFO": "提示",
    "UNKNOWN": "未知",
}

_SEVERITY_ZH: dict[str, str] = {
    "CRITICAL": "严重",
    "WARNING": "告警",
    "INFO": "提示",
    "P0": "P0",
    "P1": "P1",
    "P2": "P2",
    "PASS": "通过",
    "FAIL": "不通过",
    "EXEMPT": "豁免",
}

_CONFIDENCE_ZH: dict[str, str] = {
    "CONFIRMED": "已确认",
    "NEEDS_MANUAL_CHECK": "待人工核对",
    "ESTIMATED": "估算",
    "HEURISTIC": "启发式",
}

_PARITY_STATUS_ZH: dict[str, str] = {
    "matched": "一致 (matched)",
    "pass": "一致 (PASS)",
    "mismatch": "不一致 (mismatch)",
    "no_schematic": "未检测到原理图（仅审 PCB）",
    "skipped_no_schematic": "已跳过（无原理图）",
    "unknown": "未知",
}

_DOMAIN_ZH: dict[str, str] = {
    "rf": "射频 (RF)",
    "analog_if": "模拟 / 中频",
    "power": "电源",
    "mcu_digital": "MCU / 数字",
    "high_speed": "高速数字",
    "mixed": "混合信号",
    "digital": "数字电路",
}

_SPEED_PROFILE_ZH: dict[str, str] = {
    "analog_or_low_speed": "模拟 / 低速信号",
    "mixed_signal": "混合信号",
    "high_speed_digital": "高速数字",
    "rf_microwave": "射频 / 微波",
}

_CHAIN_CAT_ZH: dict[str, str] = {
    "rf_high_freq": "高频射频链路",
    "low_freq_analog": "低频模拟 / 中频链路",
    "digital_or_other": "数字 / 其他链路",
}

_RF_STATUS_ZH: dict[str, str] = {
    "ok": "正常",
    "non_rf_board": "非射频板（无显式射频链路）",
    "no_rf_chains": "未发现高频射频链路",
}


def _zh_verdict(val: Any) -> str:
    s = str(val or "UNKNOWN").strip()
    return _VERDICT_ZH.get(s.upper(), s)


def _zh_sev(val: Any) -> str:
    s = str(val or "INFO").strip()
    return _SEVERITY_ZH.get(s.upper(), _zh_verdict(s))


def _zh_conf(val: Any) -> str:
    s = str(val or "CONFIRMED").strip()
    return _CONFIDENCE_ZH.get(s.upper(), s)


def _zh_parity_status(val: Any) -> str:
    s = str(val or "unknown").strip()
    return _PARITY_STATUS_ZH.get(s.lower(), s)


def _zh_bool(val: Any) -> str:
    return "是" if bool(val) else "否"


def _zh_radar_target(target: str) -> str:
    t = str(target or "-")
    for en, zh in (
        (" connector(s)", " 个接口"),
        (" pad(s)", " 个焊盘"),
        (" track(s)", " 条走线"),
        (" text(s)", " 处丝印文本"),
    ):
        t = t.replace(en, zh)
    return t


def _zh_radar_detail(detail: str) -> str:
    d = str(detail or "")
    repl = (
        ("Connector(s) missing port silkscreen labels.", "板边接口缺少端口丝印标识。"),
        ("unattached pad(s) without parent component.", "个未归属器件的孤立焊盘。"),
        ("copper track(s)/arc(s) missing net assignment.", "条未分配网络的孤立铜线/圆弧。"),
        ("silkscreen text(s) outside board outline.", "处超出板框的丝印文本。"),
        ("Decoupling cap is ", "退耦电容距 "),
        (" mm from ", " mm，目标引脚 "),
        ("Cluster of ", "电容簇（共 "),
        (" caps (", " 颗，容值 "),
        (") >10 mm from header(s) ", "）距入口排针超过 10 mm："),
    )
    for en, zh in repl:
        d = d.replace(en, zh)
    return d


def _fmt_num(val: Any, suffix: str = "", default: str = "-") -> str:
    if val is None or val == "":
        return default
    if isinstance(val, bool):
        return "是" if val else "否"
    if isinstance(val, float):
        return f"{val:.2f}{suffix}".rstrip()
    return f"{val}{suffix}"


def _format_evidence_snippet(finding: dict[str, Any]) -> str:
    """Extract concise deterministic netlist/physics/JLCPCB truth metrics from a finding."""
    m = _as_dict(finding.get("metrics"))
    parts: list[str] = []
    if m.get("layer_tier") and m.get("worst_drill_mm") is not None:
        parts.append(
            f"JLCPCB {m['layer_tier']}: drill={m.get('worst_drill_mm')}mm, "
            f"pad={m.get('worst_pad_mm')}mm, ring={m.get('worst_annular_ring_mm')}mm"
        )
    if m.get("gnd_via_count") is not None and m.get("layer_coverage_pct"):
        cov = ", ".join(f"{k}:{v}%" for k, v in _as_dict(m.get("layer_coverage_pct")).items())
        parts.append(f"GND vias={m['gnd_via_count']} ({cov})")
    if m.get("total_direct_cap_nf") is not None:
        parts.append(f"direct_C={m['total_direct_cap_nf']}nF")
    if m.get("dc_gain") is not None:
        parts.append(f"DC_gain={m['dc_gain']}x")
    if m.get("estimated_power_w") is not None and m.get("rated_power_w") is not None:
        parts.append(f"P={float(m['estimated_power_w']) * 1e3:.1f}mW/{float(m['rated_power_w']) * 1e3:.1f}mW")
    if m.get("tj_c") is not None:
        parts.append(f"T_J={m['tj_c']}°C")
    if m.get("violation_count") is not None and not parts:
        parts.append(f"count={m['violation_count']}")
    return "; ".join(parts)


def _derive_fallback_proactive_recs(profile: dict[str, Any], findings: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Build board-profile proactive recommendations when not pre-populated in payload."""
    recs: list[dict[str, Any]] = []
    codes = {str(f.get("code") or "") for f in findings}
    domains = [str(x) for x in _as_list(profile.get("detected_domains"))]
    rails = [str(x) for x in _as_list(profile.get("primary_power_rails")) if str(x) and not str(x).startswith("$")]

    if "PTH_PAD_ANNULAR_RING_VIOLATION" in codes:
        recs.append({
            "priority": "P0",
            "category": "机械与制造修复",
            "title": "自动修复破损安装孔/通孔焊盘焊环",
            "detail": "调用 `plan_board_reshape` -> `execute_board_reshape` 执行 `fix_broken_mounting_holes`。",
            "suggested_op": "fix_broken_mounting_holes",
        })
    if "GND_PLANES_NO_STITCHING_VIAS" in codes or "SPARSE_GND_STITCHING_VIAS" in codes:
        recs.append({
            "priority": "P1",
            "category": "地平面与 EMC",
            "title": "全板均匀补打防撞 GND 缝合过孔网格",
            "detail": "调用 `plan_board_reshape` 执行 `gnd_stitching (grid_pitch_mm=7.5, min_clearance_mil=7.5)`。",
            "suggested_op": "gnd_stitching",
        })
    for chk in _as_list(profile.get("checklist")):
        if not isinstance(chk, dict):
            continue
        ik, st = str(chk.get("item") or ""), str(chk.get("status") or "")
        if ik == "reverse_polarity_or_esd" and st == "missing" and rails:
            recs.append({
                "priority": "P1",
                "category": "电源入口防呆与可测性",
                "title": f"为电源轨 ({', '.join(rails[:4])}) 增补防反接、滤波磁珠与 0Ω 调试隔离",
                "detail": "通过 `plan_board_reshape` 勾选 `power_rail_protection` / `neg_power_rail_protection` 联动补齐 SCH+PCB。",
                "suggested_op": "power_rail_protection",
            })
        elif ik == "test_points" and st == "missing":
            recs.append({
                "priority": "P2",
                "category": "可测性 (DFT)",
                "title": "关键电源轨与信号节点增补测试点与 GND 接地夹环",
                "detail": f"当前板卡画像 ({', '.join(domains) or 'mixed'}) 缺少专用测试点（{chk.get('detail', '')}）。",
                "suggested_op": "plan_interface_expansion",
            })
        elif ik == "connector_silkscreen" and st == "missing_port_labels":
            recs.append({
                "priority": "P2",
                "category": "端口丝印防呆",
                "title": "补全板边接口极性与功能丝印",
                "detail": f"{chk.get('detail', '')}；可通过 `apply_dfm_and_thermal_fix(actions=['polarity_silkscreen'])` 补齐。",
                "suggested_op": "polarity_silkscreen",
            })
    return recs


def _classify_three_column_verdicts(
    findings: list[dict[str, Any]],
    profile: dict[str, Any],
    proactive_raw: list[dict[str, Any]],
) -> dict[str, list[dict[str, Any]]]:
    """Classify deterministic findings into the 3-column formal engineering verdict structure."""
    col1_hard: list[dict[str, Any]] = []
    col2_intent: list[dict[str, Any]] = []
    col3_opt: list[dict[str, Any]] = []

    for f in findings:
        if not isinstance(f, dict):
            continue
        sev = str(f.get("severity") or "INFO").upper()
        conf = str(f.get("confidence") or "CONFIRMED").upper()
        code = str(f.get("code") or "-")
        des = ", ".join(str(x) for x in _as_list(f.get("designators"))) or "-"
        net = str(f.get("net_name") or "-")
        msg = str(f.get("message") or "").replace("\n", " ").strip()
        row = {
            "severity": sev,
            "confidence": conf,
            "category": str(f.get("category") or "-"),
            "code": code,
            "designators": des,
            "net": net,
            "message": msg,
            "evidence": _format_evidence_snippet(f),
            "fix_hint": _AUTO_FIX_HINT_BY_CODE.get(code, ""),
        }
        cat_l = str(f.get("category") or "").strip().lower()
        is_dfm_cosmetic = (
            code not in _INTENT_CONFIRM_CODES
            and (
                code in _DFM_COSMETIC_INFO_CODES
                or "SILKSCREEN" in code.upper()
                or cat_l in _DFM_COSMETIC_CATEGORIES
            )
        )
        if sev == "CRITICAL" and conf != "NEEDS_MANUAL_CHECK":
            col1_hard.append(row)
        elif code in _INTENT_CONFIRM_CODES or conf == "NEEDS_MANUAL_CHECK":
            col2_intent.append(row)
        elif sev == "INFO":
            if is_dfm_cosmetic:
                col3_opt.append(row)
            else:
                col2_intent.append(row)
        else:
            col3_opt.append(row)

    proactive = [dict(r) for r in proactive_raw if isinstance(r, dict)]
    if not proactive:
        proactive = _derive_fallback_proactive_recs(profile, findings)

    return {
        "col1_hard_defects": col1_hard,
        "col2_confirm_intent": col2_intent,
        "col3_p2_optimize": col3_opt,
        "col3_proactive": proactive,
    }


def _extract_normalized_sections(payload: dict[str, Any]) -> dict[str, Any]:
    """Normalize either an `audit_board` payload or a standalone `preflight` payload."""
    is_unified = "preflight" in payload or "physical_vitals" in payload
    pf = _as_dict(payload.get("preflight")) if is_unified else dict(payload)
    findings = _as_list(pf.get("findings"))
    summary = _as_dict(payload.get("summary"))
    vitals = _as_dict(payload.get("physical_vitals"))
    parity = _as_dict(payload.get("sch_pcb_parity"))
    radar = _as_dict(payload.get("anomaly_radar"))
    packet = _as_dict(payload.get("review_packet"))
    pdn = _as_dict(payload.get("pdn"))
    thermal = _as_dict(payload.get("thermal_mcad"))
    rf = _as_dict(payload.get("rf"))
    profile = _as_dict(payload.get("engineering_profile"))
    proactive_raw = _as_list(payload.get("proactive_recommendations"))

    crit_cnt = int(summary.get("critical_count", sum(1 for f in findings if str(f.get("severity")).upper() == "CRITICAL")))
    warn_cnt = int(summary.get("warning_count", sum(1 for f in findings if str(f.get("severity")).upper() == "WARNING")))
    info_cnt = int(summary.get("info_count", sum(1 for f in findings if str(f.get("severity")).upper() == "INFO")))
    conf_crit = int(pf.get("confirmed_critical_count", summary.get("confirmed_critical_count", 0)))
    manual_cnt = int(pf.get("needs_manual_check_count", summary.get("needs_manual_check_count", 0)))
    bringup_ready = bool(pf.get("bringup_ready", summary.get("bringup_ready", conf_crit == 0)))

    verdict = str(summary.get("verdict") or "")
    if not verdict:
        verdict = "ACTION_REQUIRED" if conf_crit > 0 or crit_cnt > 0 else ("WARNING" if warn_cnt > 0 else "PASS")

    if not vitals:
        vitals = {
            "project_name": pf.get("project_name") or payload.get("project_name") or "Unknown",
            "total_nets_checked": pf.get("total_nets_checked", 0),
            "has_embedded_symbol_pins": pf.get("has_embedded_symbol_pins", False),
            "engineer_profile_applied": pf.get("engineer_profile_applied") or "-",
        }

    three_col = _classify_three_column_verdicts(findings, profile, proactive_raw)
    return {
        "project_name": str(payload.get("project_name") or pf.get("project_name") or vitals.get("project_name") or "PCB_Project"),
        "project_path": str(payload.get("project_path") or payload.get("source_epcb2") or "-"),
        "raw_draft_path": str(payload.get("raw_draft_path") or ""),
        "elapsed_ms": payload.get("elapsed_ms"),
        "verdict": verdict,
        "bringup_ready": bringup_ready,
        "critical_count": crit_cnt,
        "warning_count": warn_cnt,
        "info_count": info_cnt,
        "confirmed_critical_count": conf_crit,
        "needs_manual_check_count": manual_cnt,
        "total_findings": len(findings),
        "findings": findings,
        "three_column": three_col,
        "vitals": vitals,
        "profile": profile,
        "parity": parity,
        "radar": radar,
        "packet": packet,
        "pdn": pdn,
        "thermal": thermal,
        "rf": rf,
        "pf": pf,
    }


def _vitals_rows(sec: dict[str, Any]) -> list[tuple[str, str]]:
    v = sec["vitals"]
    prof = sec["profile"]
    rows: list[tuple[str, str]] = []
    if v.get("board_size_mm") not in (None, ""):
        sz = str(v["board_size_mm"])
        rows.append(("板卡尺寸 (mm)", "未知（无板框）" if sz == "Unknown" else sz))
    if v.get("copper_layer_count") not in (None, ""):
        rows.append(("铜层数", f"{v['copper_layer_count']} 层"))
    if v.get("stackup_label") not in (None, ""):
        rows.append(("叠层预设（来源）", str(v["stackup_label"])))
    if "active_components" in v and "total_components" in v:
        rows.append((
            "器件数量（贴装 / DNP）",
            f"{v.get('active_components', 0)} 贴装 / {v.get('dnp_components', 0)} DNP（共 {v.get('total_components', 0)} 颗）",
        ))
    elif v.get("component_summary") not in (None, ""):
        rows.append(("器件数量（贴装 / DNP）", str(v["component_summary"])))
    if "has_embedded_symbol_pins" in v:
        rows.append(("内嵌符号引脚元数据", _zh_bool(v["has_embedded_symbol_pins"])))
    if "total_nets_checked" in v:
        rows.append(("已检电气网络数", f"{v['total_nets_checked']} 个"))
    elif v.get("nets_summary") not in (None, ""):
        rows.append(("已检电气网络数", str(v["nets_summary"]).replace(" checked", " 个")))
    if v.get("primitives_summary") not in (None, ""):
        ps = str(v["primitives_summary"])
        for en, zh in (
            (" lines", " 导线"),
            (" arcs", " 圆弧"),
            (" vias", " 过孔"),
            (" pads", " 焊盘"),
            (" pours", " 铺铜"),
        ):
            ps = ps.replace(en, zh)
        rows.append(("PCB 图元统计", ps))
    if v.get("lcsc_coverage") not in (None, ""):
        rows.append(("立创 BOM 料号覆盖率", str(v["lcsc_coverage"])))
    if not rows:
        rows.append(("已检电气网络数", f"{v.get('total_nets_checked', 0)} 个"))
        rows.append(("内嵌符号引脚元数据", _zh_bool(v.get("has_embedded_symbol_pins", False))))
    if prof:
        if prof.get("detected_domains"):
            doms = [_DOMAIN_ZH.get(str(x), str(x)) for x in prof["detected_domains"]]
            rows.append(("板卡工程画像", "、".join(doms)))
        if prof.get("board_speed_profile"):
            sp = str(prof["board_speed_profile"])
            rows.append(("板卡速率画像", _SPEED_PROFILE_ZH.get(sp, sp)))
        if prof.get("primary_power_rails"):
            rails_disp = [str(x) for x in prof["primary_power_rails"] if not str(x).startswith("$")][:8]
            if rails_disp:
                rows.append(("主电源轨", "、".join(rails_disp)))
        if prof.get("mcu_or_soc_devices"):
            rows.append(("主控 MCU / SoC", "、".join(str(x) for x in prof["mcu_or_soc_devices"][:6])))
    return rows


def _parity_rows(parity: dict[str, Any]) -> list[tuple[str, str]]:
    if not parity:
        return [("核对状态", "独立预检模式未执行原理图一致性核对")]
    raw_status = str(parity.get("status") or ("PASS" if parity.get("passed", True) else "MISMATCH"))
    rows = [
        ("核对状态", _zh_parity_status(raw_status)),
        ("核对引擎", str(parity.get("source") or "sch_pcb_parity")),
        ("已核对器件数", _fmt_num(parity.get("checked_component_count", parity.get("matched_count", 0)))),
        ("已核对引脚数", _fmt_num(parity.get("checked_pin_count", 0))),
        ("命名网络 / 匿名网络", f"{parity.get('named_net_count', 0)} / {parity.get('anonymous_net_count', 0)}"),
        ("不一致项数", _fmt_num(parity.get("mismatch_count", len(_as_list(parity.get("mismatches")))))),
    ]
    if parity.get("schematic_source"):
        rows.append(("原理图来源", str(parity["schematic_source"])))
    if parity.get("sch_only"):
        rows.append(("仅原理图存在器件", "、".join(_as_list(parity.get("sch_only"))[:12])))
    if parity.get("pcb_only"):
        rows.append(("仅 PCB 存在器件", "、".join(_as_list(parity.get("pcb_only"))[:12])))
    if parity.get("note"):
        note = str(parity["note"])
        if note.startswith("No schematic"):
            note = "未检测到配套原理图文件（.esch2 / .epru / .epro2 SCH_PAGE）。"
        rows.append(("备注", note))
    return rows


def _collect_radar_items(sec: dict[str, Any]) -> list[dict[str, Any]]:
    radar = sec["radar"]
    if radar and _as_list(radar.get("signals")):
        return _as_list(radar.get("signals"))
    items: list[dict[str, Any]] = []
    packet = sec["packet"]
    for h in _as_list(packet.get("pitfall_hints"))[:12]:
        if isinstance(h, dict):
            items.append({
                "severity": h.get("severity", "INFO"),
                "source": "pitfall_hints",
                "code": h.get("id", "PITFALL"),
                "target": ", ".join(_as_list(h.get("designators"))) or h.get("net_name") or "-",
                "detail": h.get("title", ""),
            })
    for row in _as_list(packet.get("spatial_passive_placement_matrix"))[:10]:
        if not isinstance(row, dict):
            continue
        for cl in _as_list(row.get("clusters")):
            if isinstance(cl, dict) and cl.get("distant_headers_over_10mm"):
                items.append({
                    "severity": "WARNING",
                    "source": "spatial_matrix",
                    "code": "CAP_CLUSTER_DISTANT_HEADER",
                    "target": f"{row.get('rail', '')}: {', '.join(_as_list(cl.get('designators'))[:4])}",
                    "detail": f"Cluster of {cl.get('count')} caps ({cl.get('value')}) >10 mm from header(s) {cl.get('distant_headers_over_10mm')}",
                })
    return items


def _md_esc(text: str) -> str:
    return str(text or "").replace("|", "/").replace("\n", " ")


def _render_verdict_table_md(rows: list[dict[str, Any]], empty_msg: str) -> list[str]:
    if not rows:
        return [f"_{empty_msg}_"]
    out = [
        "| 序号 | 严重等级 | 规则码 | 涉及位号 | 涉及网络 | 证据与详细说明 | 建议操作 |",
        "|---|---|---|---|---|---|---|",
    ]
    for idx, r in enumerate(rows, start=1):
        detail = _md_esc(r["message"])
        if r["evidence"]:
            detail = f"{detail}（`{_md_esc(r['evidence'])}`）"
        fix_txt = f"`{r['fix_hint']}`" if r["fix_hint"] else "-"
        out.append(
            f"| #{idx} | {_zh_sev(r['severity'])}（{_zh_conf(r['confidence'])}） | `{r['code']}` | "
            f"{_md_esc(r['designators'])} | `{_md_esc(r['net'])}` | {detail} | {fix_txt} |"
        )
    return out


def _render_markdown(sec: dict[str, Any], generated_utc: str) -> str:
    tc = sec["three_column"]
    col1, col2, col3_opt, col3_pro = (
        tc["col1_hard_defects"],
        tc["col2_confirm_intent"],
        tc["col3_p2_optimize"],
        tc["col3_proactive"],
    )
    lines: list[str] = [
        f"# RF-Pilot 硬件工程审板报告 — {sec['project_name']}",
        "",
        f"- **生成时间 (UTC)**：`{generated_utc}`",
        f"- **工程路径**：`{sec['project_path']}`",
        f"- **综合结论**：**{_zh_verdict(sec['verdict'])}**（具备投板/上电条件：`{_zh_bool(sec['bringup_ready'])}`）",
        f"- **三栏审板汇总**：`栏一 必改硬伤(P0)={len(col1)}`、`栏二 物理特征核对={len(col2)}`、`栏三 工艺防呆优化={len(col3_opt)}` + `主动改版建议={len(col3_pro)}`",
        f"- **问题总计**：共 `{sec['total_findings']}` 项（严重 `{sec['critical_count']}` / 已实锤严重 `{sec['confirmed_critical_count']}` / 告警 `{sec['warning_count']}` / 提示 `{sec['info_count']}` / 待人工核对 `{sec['needs_manual_check_count']}`）",
    ]
    if sec["raw_draft_path"]:
        lines.append(f"- **Track-1 原始数据归档**：`{sec['raw_draft_path']}`")
    if sec["elapsed_ms"] is not None:
        lines.append(f"- **审板耗时**：`{sec['elapsed_ms']} ms`")

    lines.extend(["", "## 1. 物理体检与工程画像", "", "| 指标 | 数值 |", "|---|---|"])
    for k, v in _vitals_rows(sec):
        lines.append(f"| {k} | {v} |")

    lines.extend(["", "## 2. 原理图与 PCB 一致性核对", "", "| 核对项 | 结果 |", "|---|---|"])
    for k, v in _parity_rows(sec["parity"]):
        lines.append(f"| {k} | {v} |")

    radar_items = _collect_radar_items(sec)
    lines.extend(["", f"## 3. 原始异常雷达（共 {len(radar_items)} 条信号）", ""])
    if radar_items:
        lines.extend(["| 等级 | 来源 | 信号码 | 目标对象 | 异常说明 |", "|---|---|---|---|---|"])
        for it in radar_items[:25]:
            lines.append(
                f"| {_zh_sev(it.get('severity', 'INFO'))} | {it.get('source', '-')} | `{it.get('code', '-')}` | "
                f"{_md_esc(_zh_radar_target(str(it.get('target', '-'))))} | {_md_esc(_zh_radar_detail(str(it.get('detail', ''))))} |"
            )
    else:
        lines.append("_未检测到结构性或布局原始异常信号。_")

    lines.extend([
        "",
        f"## 4. 三栏正式审板结论（共 {sec['total_findings']} 项）",
        "",
        f"### 栏一：必改硬伤（P0 实锤阻断缺陷 — {len(col1)} 项）",
        "",
        *_render_verdict_table_md(col1, "未检出确定性 P0 必改硬伤。"),
        "",
        f"### 栏二：物理特征核对（请工程师确认是否刻意设计 — {len(col2)} 项）",
        "",
        *_render_verdict_table_md(col2, "无需人工意图核对的边界物理特征项。"),
        "",
        f"### 栏三：工艺与防呆优化建议（P2 — {len(col3_opt)} 项）+ 贴合板卡画像的主动改版建议（{len(col3_pro)} 项）",
        "",
        *_render_verdict_table_md(col3_opt, "工艺与防呆规则项均已达标。"),
    ])
    if col3_pro:
        lines.extend(["", "#### 贴合板卡画像的主动改版建议（`board_engineering_profile` / `plan_board_reshape`）", "", "| 优先级 | 类别 | 优化建议 | 详细说明 | 对应工具操作 |", "|---|---|---|---|---|"])
        for rec in col3_pro:
            lines.append(
                f"| {rec.get('priority', 'P2')} | {_md_esc(str(rec.get('category', '-')))} | "
                f"**{_md_esc(str(rec.get('title', '-')))}** | {_md_esc(str(rec.get('detail', '-')))} | `{rec.get('suggested_op', '-')}` |"
            )

    pdn = sec["pdn"]
    lines.extend(["", "## 5. PDN 电源完整性阻抗与反谐振汇总", ""])
    if pdn and not pdn.get("skipped"):
        rails = _as_list(pdn.get("rail_list"))
        lines.append(
            f"- **已分析电源轨数**：`{pdn.get('rails_analyzed', len(rails))}` ｜ "
            f"**总体通过**：`{_zh_bool(pdn.get('passed', True))}` ｜ "
            f"**计入直流偏压降额**：`{_zh_bool(pdn.get('apply_dc_bias_derating', True))}`"
        )
        if rails:
            lines.extend(["", "| 电源轨 | 标称电压 (V) | 目标阻抗 Z_target | 带内最大阻抗 | 峰值频率 (MHz) | 反谐振峰 | 状态 |", "|---|---|---|---|---|---|---|"])
            for r in rails:
                pks = _as_list(r.get("anti_resonance_peaks"))
                pk_str = "；".join(f"{p.get('f_peak_mhz', 0):.3g}MHz ({p.get('z_peak_ohm', 0):.3g}Ω)" for p in pks[:3]) or "无"
                st = "豁免" if r.get("pdn_digital_cap_exempt") else ("通过" if r.get("meets_target", True) else "不达标")
                lines.append(f"| `{r.get('power_net', '-')}` | {r.get('vdd_v', '-')} | {r.get('z_target_ohm', '-')}Ω | {r.get('max_z_in_band_ohm', '-')}Ω | {r.get('max_z_freq_mhz', '-')} | {pk_str} | {st} |")
        for pf_item in _as_list(pdn.get("findings"))[:10]:
            lines.append(f"- **[{_zh_sev(pf_item.get('severity', 'INFO'))}]** `{pf_item.get('code', '')}`（`{pf_item.get('net_name', '')}`）：{pf_item.get('message', '')}")
    else:
        lines.append("_已跳过或未启用 PDN 电源阻抗分析。_")

    thm = sec["thermal"]
    lines.extend(["", "## 6. 热分析与 3D 结构 (MCAD) 汇总", ""])
    if thm and not thm.get("skipped"):
        lines.append(
            f"- **最高结温 T_J**：`{thm.get('peak_tj_c', '-')} °C`（`{thm.get('peak_designator', '-') or '无'}`） ｜ "
            f"**总功耗 P_diss**：`{thm.get('total_power_diss_w', 0)} W` ｜ "
            f"**结构锚点数**：`{thm.get('anchor_count', 0)}` ｜ "
            f"**器件最大限高（顶层/底层）**：`{thm.get('max_top_z_actual_mm', 0)} / {thm.get('max_bottom_z_actual_mm', 0)} mm`"
        )
        t_profs = _as_list(thm.get("profiles"))
        if t_profs:
            lines.extend(["", "| 位号 | 型号 | 拓扑类型 | 输入 → 输出 | 功耗 P_diss (W) | 等效热阻 Theta_JA | 结温 T_J (°C) |", "|---|---|---|---|---|---|---|"])
            for tp in t_profs[:15]:
                lines.append(f"| `{tp.get('designator', '-')}` | {tp.get('part_name', '-')} | {tp.get('regulator_kind', '-')} | {tp.get('vin_v', '-')}V -> {tp.get('vout_v', '-')}V | {tp.get('p_diss_w', '-')} | {tp.get('theta_ja_eff_c_per_w', '-')} | {tp.get('tj_c', '-')} |")
        for iss in _as_list(thm.get("issues"))[:10]:
            lines.append(f"- **[{_zh_sev(iss.get('severity', 'INFO'))}]** `{iss.get('code', '')}`：{iss.get('message', '')}")
    else:
        lines.append("_已跳过或未启用热分析与 3D 结构审查。_")

    rf = sec["rf"]
    lines.extend(["", "## 7. 射频链路与走线审查汇总", ""])
    if rf and not rf.get("skipped"):
        rf_st = str(rf.get("status", "ok"))
        lines.append(
            f"- **识别为射频板**：`{_zh_bool(rf.get('is_rf_board', False))}` ｜ "
            f"**高频射频链路数**：`{rf.get('rf_chain_count', 0)}` ｜ "
            f"**状态**：`{_RF_STATUS_ZH.get(rf_st, rf_st)}`"
        )
        for ch in _as_list(rf.get("chains"))[:8]:
            cat = str(ch.get("chain_category", "-"))
            nets_txt = "、".join(str(n.get("net_name") if isinstance(n, dict) else n) for n in _as_list(ch.get("nets")))
            lines.append(f"- 链路 `{ch.get('chain_id', '-')}`（{_CHAIN_CAT_ZH.get(cat, cat)}，跳数={ch.get('hop_count', 0)}）：网络 = {nets_txt}")
    else:
        lines.append("_已跳过或未启用射频链路审查。_")

    lines.append("")
    return "\n".join(lines)


def _sev_badge_html(sev: str, *, is_verdict: bool = False) -> str:
    s = str(sev or "INFO").upper()
    cls = "badge-crit" if s in ("CRITICAL", "FAIL", "ACTION_REQUIRED", "P0") else (
        "badge-warn" if s in ("WARNING", "P1") else ("badge-pass" if s in ("PASS", "EXEMPT") else "badge-info")
    )
    lbl = _zh_verdict(s) if is_verdict else _zh_sev(s)
    return f'<span class="badge {cls}">{html.escape(lbl)}</span>'


def _render_verdict_rows_html(rows: list[dict[str, Any]], empty_msg: str) -> str:
    e = html.escape
    if not rows:
        return f'<tr><td colspan="7" class="muted">{e(empty_msg)}</td></tr>'
    out: list[str] = []
    for idx, r in enumerate(rows, start=1):
        ev = f"<div class='ev-note'>数值证据：<code>{e(r['evidence'])}</code></div>" if r["evidence"] else ""
        fix = f"<code>{e(r['fix_hint'])}</code>" if r["fix_hint"] else '<span class="muted">-</span>'
        out.append(
            f"<tr><td><strong>#{idx}</strong></td>"
            f"<td>{_sev_badge_html(r['severity'])}<div class='ev-note'>{e(_zh_conf(r['confidence']))}</div></td>"
            f"<td><code>{e(r['code'])}</code></td>"
            f"<td>{e(r['designators'])}</td>"
            f"<td><code>{e(r['net'])}</code></td>"
            f"<td>{e(r['message'])}{ev}</td>"
            f"<td>{fix}</td></tr>"
        )
    return "\n".join(out)


def _render_html(sec: dict[str, Any], generated_utc: str) -> str:
    e = html.escape
    tc = sec["three_column"]
    col1, col2, col3_opt, col3_pro = (
        tc["col1_hard_defects"],
        tc["col2_confirm_intent"],
        tc["col3_p2_optimize"],
        tc["col3_proactive"],
    )
    vitals_html = "\n".join(f"<tr><td>{e(k)}</td><td><strong>{e(v)}</strong></td></tr>" for k, v in _vitals_rows(sec))
    parity_html = "\n".join(f"<tr><td>{e(k)}</td><td>{e(v)}</td></tr>" for k, v in _parity_rows(sec["parity"]))

    radar_items = _collect_radar_items(sec)
    radar_rows = "\n".join(
        f"<tr><td>{_sev_badge_html(str(it.get('severity', 'INFO')))}</td><td>{e(str(it.get('source', '-')))}</td>"
        f"<td><code>{e(str(it.get('code', '-')))}</code></td>"
        f"<td>{e(_zh_radar_target(str(it.get('target', '-'))))}</td>"
        f"<td>{e(_zh_radar_detail(str(it.get('detail', ''))))}</td></tr>"
        for it in radar_items[:30]
    ) or '<tr><td colspan="5" class="muted">未检测到结构性或布局原始异常信号。</td></tr>'

    col1_rows = _render_verdict_rows_html(col1, "未检出确定性 P0 必改硬伤。")
    col2_rows = _render_verdict_rows_html(col2, "无需人工意图核对的边界物理特征项。")
    col3_rows = _render_verdict_rows_html(col3_opt, "工艺与防呆规则项均已达标。")
    proactive_rows = "\n".join(
        f"<tr><td>{_sev_badge_html(str(rec.get('priority', 'P2')))}</td>"
        f"<td>{e(str(rec.get('category', '-')))}</td>"
        f"<td><strong>{e(str(rec.get('title', '-')))}</strong></td>"
        f"<td>{e(str(rec.get('detail', '-')))}</td>"
        f"<td><code>{e(str(rec.get('suggested_op', '-')))}</code></td></tr>"
        for rec in col3_pro
    ) or '<tr><td colspan="5" class="muted">当前板卡画像暂无额外主动改版建议。</td></tr>'

    pdn = sec["pdn"]
    if pdn and not pdn.get("skipped") and _as_list(pdn.get("rail_list")):
        pdn_row_list: list[str] = []
        for r in _as_list(pdn.get("rail_list")):
            pks_str = "；".join(
                f"{p.get('f_peak_mhz', 0):.3g}MHz ({p.get('z_peak_ohm', 0):.3g}Ω)"
                for p in _as_list(r.get("anti_resonance_peaks"))[:3]
            ) or "无"
            st_lbl = "EXEMPT" if r.get("pdn_digital_cap_exempt") else ("PASS" if r.get("meets_target", True) else "FAIL")
            pdn_row_list.append(
                "<tr>"
                f"<td><code>{e(str(r.get('power_net', '-')))}</code></td>"
                f"<td>{e(str(r.get('vdd_v', '-')))} V</td>"
                f"<td>{e(str(r.get('z_target_ohm', '-')))} Ω</td>"
                f"<td>{e(str(r.get('max_z_in_band_ohm', '-')))} Ω @ {e(str(r.get('max_z_freq_mhz', '-')))} MHz</td>"
                f"<td>{e(pks_str)}</td>"
                f"<td>{_sev_badge_html(st_lbl)}</td>"
                "</tr>"
            )
        pdn_rows = "\n".join(pdn_row_list)
        pdn_block = f"<table><thead><tr><th>电源轨</th><th>标称电压</th><th>目标阻抗 Z_target</th><th>带内最大阻抗 (频率)</th><th>反谐振峰</th><th>状态</th></tr></thead><tbody>{pdn_rows}</tbody></table>"
    else:
        pdn_block = '<p class="muted">已跳过 PDN 电源阻抗分析，或未检出可分析电源轨。</p>'

    thm = sec["thermal"]
    if thm and not thm.get("skipped"):
        t_rows = "\n".join(
            f"<tr><td><code>{e(str(tp.get('designator', '-')))}</code></td><td>{e(str(tp.get('part_name', '-')))}</td><td>{e(str(tp.get('regulator_kind', '-')).upper())}</td><td>{e(str(tp.get('vin_v', '-')))}V &rarr; {e(str(tp.get('vout_v', '-')))}V</td><td>{e(str(tp.get('p_diss_w', '-')))} W</td><td>{e(str(tp.get('theta_ja_eff_c_per_w', '-')))} &deg;C/W</td><td><strong>{e(str(tp.get('tj_c', '-')))} &deg;C</strong></td></tr>"
            for tp in _as_list(thm.get("profiles"))[:15]
        ) or '<tr><td colspan="7" class="muted">未检出需评估功耗的稳压/功率器件。</td></tr>'
        thm_block = (
            f"<div class='meta'>最高结温 T_J：<code>{e(str(thm.get('peak_tj_c', '-')))} °C</code>（{e(str(thm.get('peak_designator', '-') or '无'))}） ｜ "
            f"总功耗 P_diss：<code>{e(str(thm.get('total_power_diss_w', 0)))} W</code> ｜ 结构锚点数：<code>{e(str(thm.get('anchor_count', 0)))}</code> ｜ "
            f"最大器件限高（顶/底）：<code>{e(str(thm.get('max_top_z_actual_mm', 0)))} / {e(str(thm.get('max_bottom_z_actual_mm', 0)))} mm</code></div>"
            f"<table><thead><tr><th>位号</th><th>型号</th><th>拓扑</th><th>输入 &rarr; 输出</th><th>功耗</th><th>等效热阻 Theta_JA</th><th>结温 T_J</th></tr></thead><tbody>{t_rows}</tbody></table>"
        )
    else:
        thm_block = '<p class="muted">已跳过或未启用热分析与 3D 结构 (MCAD) 审查。</p>'

    rf = sec["rf"]
    if rf and not rf.get("skipped"):
        rf_items = "".join(
            f"<li><code>{e(str(ch.get('chain_id', '-')))}</code>（{e(_CHAIN_CAT_ZH.get(str(ch.get('chain_category', '-')), str(ch.get('chain_category', '-'))))}）：{e('、'.join(str(n.get('net_name') if isinstance(n, dict) else n) for n in _as_list(ch.get('nets'))))}</li>"
            for ch in _as_list(rf.get("chains"))[:8]
        ) or "<li class='muted'>非射频板或未发现显式射频信号链路（非阻断项）。</li>"
        rf_st = str(rf.get("status", "ok"))
        rf_block = (
            f"<div class='meta'>识别为射频板：<code>{_zh_bool(rf.get('is_rf_board', False))}</code> ｜ "
            f"高频射频链路数：<code>{rf.get('rf_chain_count', 0)}</code> ｜ "
            f"状态：<code>{e(_RF_STATUS_ZH.get(rf_st, rf_st))}</code></div><ul>{rf_items}</ul>"
        )
    else:
        rf_block = '<p class="muted">已跳过或未启用射频链路审查。</p>'

    elapsed_txt = f" ｜ 审板耗时：<code>{sec['elapsed_ms']} ms</code>" if sec["elapsed_ms"] is not None else ""
    draft_txt = f" ｜ 原始草稿归档：<code>{e(sec['raw_draft_path'])}</code>" if sec["raw_draft_path"] else ""
    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 硬件审板报告 — {e(sec['project_name'])}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1240px; margin: 0 auto; }}
  h1 {{ margin: 0 0 6px 0; font-size: 23px; color: #38bdf8; display: flex; align-items: center; gap: 12px; flex-wrap: wrap; }}
  h2 {{ margin: 0 0 10px 0; font-size: 15px; color: #f8fafc; }}
  h3 {{ margin: 12px 0 8px 0; font-size: 14px; color: #e2e8f0; }}
  .meta {{ color: #94a3b8; font-size: 12.5px; margin-bottom: 14px; line-height: 1.6; }}
  .kpis {{ display: grid; grid-template-columns: repeat(5, 1fr); gap: 10px; margin-bottom: 18px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 18px; }}
  .card, .kpi {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 14px; margin-bottom: 16px; }}
  .col-hard {{ border-left: 4px solid #ef4444; }}
  .col-intent {{ border-left: 4px solid #a855f7; }}
  .col-opt {{ border-left: 4px solid #38bdf8; }}
  .kpi {{ margin-bottom: 0; }}
  .kpi-lbl {{ color: #94a3b8; font-size: 11.5px; }}
  .kpi-val {{ font-size: 22px; font-weight: 700; margin-top: 4px; color: #f8fafc; }}
  .val-bad {{ color: #f87171; }} .val-warn {{ color: #facc15; }} .val-ok {{ color: #4ade80; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13px; }}
  th, td {{ padding: 8px 10px; border-bottom: 1px solid #1e293b; text-align: left; vertical-align: top; }}
  th {{ color: #94a3b8; font-weight: 600; background: #111827; }}
  code {{ background: #1e293b; padding: 1px 6px; border-radius: 4px; color: #7dd3fc; font-size: 12px; }}
  .badge {{ padding: 2px 8px; border-radius: 999px; font-size: 11.5px; font-weight: 700; display: inline-block; }}
  .badge-pass {{ background: #14532d; color: #86efac; }}
  .badge-crit {{ background: #7f1d1d; color: #fca5a5; }}
  .badge-warn {{ background: #78350f; color: #fde68a; }}
  .badge-info {{ background: #0c4a6e; color: #7dd3fc; }}
  .muted {{ color: #94a3b8; font-size: 13px; }}
  .ev-note {{ color: #94a3b8; font-size: 11.5px; margin-top: 4px; }}
  ul {{ margin: 6px 0 0 18px; line-height: 1.6; font-size: 13px; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot 硬件工程审板报告 — {e(sec['project_name'])} {_sev_badge_html(sec['verdict'], is_verdict=True)}</h1>
  <div class="meta">工程来源：<code>{e(sec['project_path'])}</code> ｜ 生成时间 (UTC)：<code>{e(generated_utc)}</code> ｜ 具备上电/投板条件：<code>{_zh_bool(sec['bringup_ready'])}</code>{elapsed_txt}{draft_txt}</div>
  <div class="kpis">
    <div class="kpi"><div class="kpi-lbl">栏一：必改硬伤 (P0)</div><div class="kpi-val {'val-bad' if col1 else 'val-ok'}">{len(col1)}</div></div>
    <div class="kpi"><div class="kpi-lbl">栏二：物理特征核对</div><div class="kpi-val {'val-warn' if col2 else 'val-ok'}">{len(col2)}</div></div>
    <div class="kpi"><div class="kpi-lbl">栏三：P2 工艺防呆</div><div class="kpi-val {'val-warn' if col3_opt else 'val-ok'}">{len(col3_opt)}</div></div>
    <div class="kpi"><div class="kpi-lbl">主动板卡画像建议</div><div class="kpi-val">{len(col3_pro)}</div></div>
    <div class="kpi"><div class="kpi-lbl">问题总计</div><div class="kpi-val">{sec['total_findings']}</div></div>
  </div>
  <div class="grid2">
    <div class="card"><h2>1. 物理体检与工程画像</h2><table><thead><tr><th>指标</th><th>数值</th></tr></thead><tbody>{vitals_html}</tbody></table></div>
    <div class="card"><h2>2. 原理图与 PCB 一致性核对</h2><table><thead><tr><th>核对项</th><th>结果</th></tr></thead><tbody>{parity_html}</tbody></table></div>
  </div>
  <div class="card"><h2>3. 原始异常雷达（共 {len(radar_items)} 条信号）</h2><table><thead><tr><th>等级</th><th>来源</th><th>信号码</th><th>目标对象</th><th>异常说明</th></tr></thead><tbody>{radar_rows}</tbody></table></div>
  <div class="card col-hard">
    <h2>4A. 栏一：必改硬伤（P0 实锤阻断缺陷 — {len(col1)} 项）</h2>
    <table><thead><tr><th>序号</th><th>严重等级</th><th>规则码</th><th>涉及位号</th><th>涉及网络</th><th>证据与详细说明</th><th>建议操作</th></tr></thead><tbody>{col1_rows}</tbody></table>
  </div>
  <div class="card col-intent">
    <h2>4B. 栏二：物理特征核对（请工程师确认是否刻意设计 — {len(col2)} 项）</h2>
    <table><thead><tr><th>序号</th><th>严重等级</th><th>规则码</th><th>涉及位号</th><th>涉及网络</th><th>证据与详细说明</th><th>建议操作</th></tr></thead><tbody>{col2_rows}</tbody></table>
  </div>
  <div class="card col-opt">
    <h2>4C. 栏三：工艺与防呆优化建议（P2 — {len(col3_opt)} 项）+ 贴合板卡画像的主动改版建议（{len(col3_pro)} 项）</h2>
    <table><thead><tr><th>序号</th><th>严重等级</th><th>规则码</th><th>涉及位号</th><th>涉及网络</th><th>证据与详细说明</th><th>建议操作</th></tr></thead><tbody>{col3_rows}</tbody></table>
    <h3>贴合板卡画像的主动改版建议（board_engineering_profile / plan_board_reshape）</h3>
    <table><thead><tr><th>优先级</th><th>类别</th><th>优化建议</th><th>详细说明</th><th>对应工具操作</th></tr></thead><tbody>{proactive_rows}</tbody></table>
  </div>
  <div class="card"><h2>5. PDN 电源完整性阻抗与反谐振汇总</h2>{pdn_block}</div>
  <div class="card"><h2>6. 热分析与 3D 结构 (MCAD) 汇总</h2>{thm_block}</div>
  <div class="card"><h2>7. 射频链路与走线审查汇总</h2>{rf_block}</div>
</div>
</body>
</html>
"""


def export_audit_reports(
    audit_payload: dict[str, Any],
    report_output_path: str | Path,
) -> dict[str, str]:
    """Export both `<stem>.md` and dark-theme `<stem>.html` audit reports and return their paths."""
    stem = _normalize_report_stem(report_output_path)
    stem.parent.mkdir(parents=True, exist_ok=True)
    md_path = Path(f"{stem}.md")
    html_path = Path(f"{stem}.html")

    sec = _extract_normalized_sections(audit_payload)
    generated_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    md_path.write_text(_render_markdown(sec, generated_utc), encoding="utf-8")
    html_path.write_text(_render_html(sec, generated_utc), encoding="utf-8")
    return {
        "md_path": str(md_path.resolve()),
        "html_path": str(html_path.resolve()),
    }
