"""Interactive HTML & Markdown report generators for Whole-Board Reshape Proposals & Execution Results."""

from __future__ import annotations

import html
import json
from pathlib import Path
from typing import Any


_TIER_META: dict[str, tuple[str, str, str]] = {
    "P0_CRITICAL": (
        "P0 致命排雷（强烈建议优先修复）",
        "直接关系到上电不冒烟、不断路、不误触发烧录或无线天线不被屏蔽的硬伤。",
        "#ef4444",
    ),
    "P1_RECOMMENDED": (
        "P1 工程升规与信号质量优化（默认勾选）",
        "供电余量加固、阻抗/回流地孔优化、扩接口安全引脚分配等，可按需取消。",
        "#f59e0b",
    ),
    "P2_OPTIMIZE": (
        "P2 降本换料与可选优化（默认不自动勾选）",
        "扩展库转嘉立创 SMT 基础库降本换型等可选动作，请按需手动勾选确认。",
        "#38bdf8",
    ),
    "MANUAL_REVIEW": (
        "需工程师人工核对边界项（只给方案，不自动改板）",
        "涉及原理图拓扑重构（如 LDO 改 Buck、封装变更、零空闲 GPIO、复杂反馈分压），系统绝不越权自动修改。",
        "#a855f7",
    ),
}

_MODE_LABELS: dict[str, str] = {
    "bom_3way_sync": "三端器件同步 (SCH+PCB+BOM)",
    "sch_primitive_patch": "原理图加件+PCB联动落位",
    "pcb_geometry_fix": "PCB防撞几何修补",
    "pcb_pour_reshape": "PCB铺铜多边形重塑",
    "gpio_remap": "主控安全GPIO跨端重映射",
    "rf_or_diff_fix": "射频/差分线阻抗调优",
    "manual_only": "仅人工核对（不可自动执行）",
}


def _safe_json_for_script(obj: Any) -> str:
    return json.dumps(obj, ensure_ascii=False).replace("</", "<\\/")


def render_reshape_plan_markdown(plan_dict: dict[str, Any]) -> str:
    """Render a plain-Chinese Markdown summary of a `ReshapePlan` dictionary."""
    project_name = str(plan_dict.get("project_name") or "未知工程")
    plan_id = str(plan_dict.get("plan_id") or "")
    plan_hash = str(plan_dict.get("plan_hash") or "")
    src_fp = str(plan_dict.get("source_fingerprint") or "")
    source_mode = str(plan_dict.get("source_mode") or "offline_project")
    live_sid = plan_dict.get("live_session_id")
    tier_counts = dict(plan_dict.get("tier_counts") or {})
    items = list(plan_dict.get("items") or [])
    confirm_msg = str(
        plan_dict.get("confirmation_instructions")
        or "未收到工程师显式确认前，系统不会对原理图、PCB 或嘉立创EDA画布做任何修改。"
    )

    lines = [
        f"# 整板智能重塑方案提案 (`{project_name}`)",
        "",
        f"- **方案编号 (`plan_id`)**: `{plan_id}`",
        f"- **防篡改校验 (`plan_hash`)**: `{plan_hash}`",
        f"- **工程指纹 (`source_fingerprint`)**: `{src_fp}`",
        f"- **来源模式**: `{source_mode}`" + (f" (`live_session_id={live_sid}`)" if live_sid else ""),
        f"- **分级统计**: `P0_CRITICAL={tier_counts.get('P0_CRITICAL', 0)}`, "
        f"`P1_RECOMMENDED={tier_counts.get('P1_RECOMMENDED', 0)}`, "
        f"`P2_OPTIMIZE={tier_counts.get('P2_OPTIMIZE', 0)}`, "
        f"`MANUAL_REVIEW={tier_counts.get('MANUAL_REVIEW', 0)}`",
        "",
        f"> **人机协同门禁**：{confirm_msg}",
        "",
    ]

    ms = plan_dict.get("mcu_swap_summary")
    if isinstance(ms, dict) and ms:
        phys = dict(ms.get("physics_summary") or {})
        lines.extend(
            [
                "## 数据手册驱动换主控评估摘要 (MCU Swap)",
                "",
                f"- **主控替换**: `{ms.get('mcu_designator', '')}`: `{ms.get('current_mcu', '')}` ({ms.get('current_package', '')}) -> `{ms.get('target_mcu', '')}` ({ms.get('target_package', '')})",
                f"- **封装物理兼容**: `{'是 (同封装 Pin-to-Pin 可自动化)' if ms.get('package_compatible') else '否 (跨异形封装，仅生成映射表与 MANUAL_REVIEW)'}`",
                f"- **高速临界线长变化**: `L_crit`: `{phys.get('l_crit_old_mm', 0)} mm` -> `{phys.get('l_crit_new_mm', 0)} mm`（新晋敏感高速线 `{phys.get('newly_sensitive_hs_net_count', 0)}` 条）",
                f"- **叠层评估**: 当前 `{phys.get('stackup_used', '')}`" + (f"，建议切换 `{phys.get('recommended_stackup')}`" if phys.get("recommended_stackup") else ""),
                f"- **换芯风险数**: `{ms.get('findings_count', len(ms.get('findings') or []))}` 项",
                "",
            ]
        )
        mig_rows = list(ms.get("pin_migration_table") or [])
        if mig_rows:
            lines.append("### 引脚迁移对照亮点（前 12 项）")
            lines.append("")
            lines.append("| 原引脚 | 网络 | 目标引脚 | 状态 |")
            lines.append("|---|---|---|---|")
            for r in mig_rows[:12]:
                lines.append(
                    f"| #{r.get('old_pin_number', '')} ({r.get('old_pin_name', '')}) | `{r.get('net_name', '')}` | "
                    f"#{r.get('target_pin_number', '')} ({r.get('target_pin_name', '')}) | `{r.get('status', '')}` |"
                )
            lines.append("")
        draft_h = str(ms.get("board_pins_draft_h") or "").strip()
        if draft_h:
            lines.extend(["### `board_pins_draft.h` 草案", "", "```c", draft_h, "```", ""])

    for tier_key in ("P0_CRITICAL", "P1_RECOMMENDED", "P2_OPTIMIZE", "MANUAL_REVIEW"):
        title, _, _ = _TIER_META[tier_key]
        group = [it for it in items if it.get("tier") == tier_key]
        lines.append(f"## {title}")
        lines.append("")
        if not group:
            lines.append("- （本级无待处理项）")
            lines.append("")
            continue
        for it in group:
            chk = "x" if it.get("selected_by_default") else " "
            mode = str(it.get("execution_mode") or "")
            auto_tag = f"可自动执行 `{mode}`" if it.get("automatable") else "仅人工确认"
            lines.append(f"- [{chk}] **`{it.get('item_id')}`** {it.get('title')} （{auto_tag}）")
            lines.append(f"  - 大白话说明：{it.get('plain_summary', '')}")
            if it.get("designators"):
                lines.append(f"  - 涉及位号：`{', '.join(str(x) for x in it['designators'])}`")
            if it.get("nets"):
                lines.append(f"  - 涉及网络：`{', '.join(str(x) for x in it['nets'])}`")
            if it.get("adjustable_fields"):
                params = dict(it.get("params") or {})
                fdesc = ", ".join(f"{f}={params.get(f, '')}" for f in it["adjustable_fields"])
                lines.append(f"  - 工程师可调参数：`{fdesc}`")
            if it.get("risk_note"):
                lines.append(f"  - 边界与风险提示：{it.get('risk_note')}")
        lines.append("")
    return "\n".join(lines) + "\n"


def generate_reshape_plan_html_report(plan_dict: dict[str, Any], output_path: str | Path) -> Path:
    """Generate an interactive plain-Chinese HITL reshape checklist HTML page (`report_reshape_plan.html`)."""
    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    project_name = str(plan_dict.get("project_name") or "未知工程")
    project_path = str(plan_dict.get("project_path") or "")
    plan_id = str(plan_dict.get("plan_id") or "")
    plan_hash = str(plan_dict.get("plan_hash") or "")
    source_fp = str(plan_dict.get("source_fingerprint") or "")
    source_mode = str(plan_dict.get("source_mode") or "offline_project")
    live_sid = str(plan_dict.get("live_session_id") or "")
    source_pcb_uuid = str(plan_dict.get("source_pcb_uuid") or "")
    plan_json_hint = str(plan_dict.get("plan_json_path") or (out_path.parent / "reshape_plan.json"))

    preflight_summary = dict(plan_dict.get("preflight_summary") or {})
    cost_summary = dict(preflight_summary.get("cost_down_summary") or {})
    circuit_summary = dict(plan_dict.get("circuit_summary") or {})
    tier_counts = dict(plan_dict.get("tier_counts") or {})
    items = list(plan_dict.get("items") or [])
    confirm_msg = str(
        plan_dict.get("confirmation_instructions")
        or "请先勾选需要执行的条目并核对参数，再复制下方命令行或 JSON 确认执行。未明确确认前不会改动任何文件。"
    )

    total_findings = int(preflight_summary.get("total_findings") or 0)
    critical_cnt = int(preflight_summary.get("confirmed_critical_count") or 0)
    manual_pf_cnt = int(preflight_summary.get("needs_manual_check_count") or 0)
    bringup_ready = bool(preflight_summary.get("bringup_ready", False))
    rail_cnt = int(circuit_summary.get("power_rail_count") or 0)
    rf_cnt = int(circuit_summary.get("rf_chain_count") or 0)

    populated_cnt = int(cost_summary.get("total_populated") or 0)
    basic_cnt = int(cost_summary.get("basic_part_count") or 0)
    ext_cnt = int(cost_summary.get("extended_part_count") or 0)
    miss_cnt = int(cost_summary.get("missing_part_count") or 0)
    auto_swap_cnt = int(cost_summary.get("auto_swappable_count") or 0)
    dnp_cnt = int(cost_summary.get("dnp_skipped_count") or 0)

    mcu_swap_html = ""
    ms = plan_dict.get("mcu_swap_summary")
    if isinstance(ms, dict) and ms:
        phys = dict(ms.get("physics_summary") or {})
        pkg_ok = bool(ms.get("package_compatible"))
        mig_rows = list(ms.get("pin_migration_table") or [])
        mig_html_rows = "".join(
            f"<tr><td>#{html.escape(str(r.get('old_pin_number', '')))} ({html.escape(str(r.get('old_pin_name', '')))})</td>"
            f"<td><code>{html.escape(str(r.get('net_name', '')))}</code></td>"
            f"<td>#{html.escape(str(r.get('target_pin_number', '')))} ({html.escape(str(r.get('target_pin_name', '')))})</td>"
            f"<td><code>{html.escape(str(r.get('status', '')))}</code></td></tr>"
            for r in mig_rows[:12]
        )
        mig_tbl = (
            f'<table style="width:100%;border-collapse:collapse;font-size:12.5px;margin-top:10px;">'
            f'<thead><tr style="color:#94a3b8;text-align:left;border-bottom:1px solid #1e293b;">'
            f'<th>原引脚</th><th>网络</th><th>目标引脚</th><th>状态</th></tr></thead>'
            f'<tbody>{mig_html_rows}</tbody></table>'
            if mig_html_rows
            else ""
        )
        draft_h = str(ms.get("board_pins_draft_h") or "").strip()
        draft_html = (
            f'<div style="margin-top:10px;"><div style="font-size:12px;color:#7dd3fc;font-weight:600;margin-bottom:4px;">board_pins_draft.h 草案</div>'
            f'<pre style="background:#020617;border:1px solid #1e293b;border-radius:8px;padding:10px;">{html.escape(draft_h)}</pre></div>'
            if draft_h
            else ""
        )
        mcu_swap_html = f"""
        <section class="tier-sec" style="border-left: 4px solid #06b6d4;">
          <div class="tier-hdr">
            <h2>🔄 数据手册驱动换主控评估摘要 ({html.escape(str(ms.get('mcu_designator') or ''))})</h2>
            <div class="tier-desc">
              <code>{html.escape(str(ms.get('current_mcu') or ''))}</code> ({html.escape(str(ms.get('current_package') or ''))})
              → <code>{html.escape(str(ms.get('target_mcu') or ''))}</code> ({html.escape(str(ms.get('target_package') or ''))}) ｜
              封装兼容：<code>{'是 (同封装 Pin-to-Pin)' if pkg_ok else '否 (跨异形封装 MANUAL_REVIEW)'}</code> ｜
              临界高速线长 <code>L_crit</code>：<code>{phys.get('l_crit_old_mm', 0)} mm → {phys.get('l_crit_new_mm', 0)} mm</code> ｜
              新晋敏感线：<code>{phys.get('newly_sensitive_hs_net_count', 0)}</code> 条 ｜
              叠层：<code>{html.escape(str(phys.get('stackup_used') or ''))}</code>
              {f" → 建议 <code>{html.escape(str(phys.get('recommended_stackup')))}</code>" if phys.get('recommended_stackup') else ''} ｜
              风险项：<code>{int(ms.get('findings_count') or len(ms.get('findings') or []))}</code>
            </div>
          </div>
          {mig_tbl}
          {draft_html}
        </section>
        """

    tiers_html: list[str] = []
    for tier_key in ("P0_CRITICAL", "P1_RECOMMENDED", "P2_OPTIMIZE", "MANUAL_REVIEW"):
        tier_title, tier_desc, tier_color = _TIER_META[tier_key]
        group = [it for it in items if it.get("tier") == tier_key]
        cards_html: list[str] = []
        if not group:
            cards_html.append('<div class="empty-tier">本级别暂无待处理事项。</div>')
        else:
            for it in group:
                iid = str(it.get("item_id") or "")
                automatable = bool(it.get("automatable"))
                selected_def = bool(it.get("selected_by_default"))
                mode = str(it.get("execution_mode") or "manual_only")
                mode_label = _MODE_LABELS.get(mode, mode)
                domain = str(it.get("domain") or "")
                title = str(it.get("title") or "")
                summary = str(it.get("plain_summary") or "")
                risk = str(it.get("risk_note") or "")
                designators = [str(x) for x in (it.get("designators") or [])]
                nets = [str(x) for x in (it.get("nets") or [])]
                codes = [str(x) for x in (it.get("finding_codes") or [])]
                params = dict(it.get("params") or {})
                adj_fields = [str(x) for x in (it.get("adjustable_fields") or [])]

                chk_attrs = [
                    'type="checkbox"',
                    'class="rsh-chk"',
                    f'data-item-id="{html.escape(iid)}"',
                    f'data-tier="{html.escape(tier_key)}"',
                    f'data-automatable="{"1" if automatable else "0"}"',
                    f'data-default="{"1" if selected_def else "0"}"',
                ]
                if selected_def and automatable:
                    chk_attrs.append("checked")
                if not automatable:
                    chk_attrs.append("disabled")

                meta_chips = [
                    f'<span class="chip chip-id">{html.escape(iid)}</span>',
                    f'<span class="chip chip-mode">{html.escape(mode_label)}</span>',
                    f'<span class="chip chip-domain">{html.escape(domain)}</span>',
                ]
                if designators:
                    meta_chips.append(f'<span class="chip chip-des">位号: {html.escape(", ".join(designators))}</span>')
                if nets:
                    meta_chips.append(f'<span class="chip chip-net">网络: {html.escape(", ".join(nets))}</span>')
                if codes:
                    meta_chips.append(f'<span class="chip chip-code">规则: {html.escape(", ".join(codes))}</span>')

                adj_html = ""
                if adj_fields and automatable:
                    inputs: list[str] = []
                    for fld in adj_fields:
                        val = params.get(fld, "")
                        val_str = "" if val is None else str(val)
                        inputs.append(
                            f'<label class="adj-label">'
                            f'<span>{html.escape(fld)}</span>'
                            f'<input type="text" class="rsh-field" '
                            f'data-item-id="{html.escape(iid)}" '
                            f'data-field="{html.escape(fld)}" '
                            f'data-orig="{html.escape(val_str)}" '
                            f'value="{html.escape(val_str)}"/>'
                            f"</label>"
                        )
                    adj_html = f'<div class="adj-box"><div class="adj-title">工程师可调参数（修改后将自动写入下方确认指令）</div><div class="adj-grid">{"".join(inputs)}</div></div>'

                risk_html = (
                    f'<div class="risk-note">⚠️ 边界与风险提醒：{html.escape(risk)}</div>' if risk else ""
                )

                cards_html.append(
                    f"""
                    <div class="item-card {'item-manual' if not automatable else ''}" data-card-id="{html.escape(iid)}">
                      <div class="item-head">
                        <label class="chk-wrap">
                          <input {' '.join(chk_attrs)}/>
                          <span class="item-title">{html.escape(title)}</span>
                        </label>
                      </div>
                      <div class="chips">{''.join(meta_chips)}</div>
                      <div class="plain-summary">{html.escape(summary)}</div>
                      {adj_html}
                      {risk_html}
                    </div>
                    """
                )

        tiers_html.append(
            f"""
            <section class="tier-sec" style="border-left: 4px solid {tier_color};">
              <div class="tier-hdr">
                <div>
                  <h2>{html.escape(tier_title)} <span class="tier-cnt">({len(group)} 项)</span></h2>
                  <div class="tier-desc">{html.escape(tier_desc)}</div>
                </div>
              </div>
              {''.join(cards_html)}
            </section>
            """
        )

    plan_client_meta = {
        "project_path": project_path,
        "plan_json_path": plan_json_hint,
        "plan_id": plan_id,
        "plan_hash": plan_hash,
        "source_mode": source_mode,
        "live_session_id": live_sid,
        "items": [
            {
                "item_id": it.get("item_id"),
                "tier": it.get("tier"),
                "automatable": bool(it.get("automatable")),
                "selected_by_default": bool(it.get("selected_by_default")),
                "params": dict(it.get("params") or {}),
                "adjustable_fields": list(it.get("adjustable_fields") or []),
            }
            for it in items
        ],
    }

    doc_html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 整板智能重塑人机协同方案 - {html.escape(project_name)}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px 24px 120px 24px; }}
  .container {{ max-width: 1200px; margin: 0 auto; }}
  h1 {{ margin: 0 0 6px 0; font-size: 24px; color: #38bdf8; }}
  h2 {{ margin: 0; font-size: 17px; color: #f8fafc; }}
  .meta {{ color: #94a3b8; font-size: 13px; margin-bottom: 14px; line-height: 1.7; }}
  code {{ background: #1e293b; padding: 2px 6px; border-radius: 4px; color: #7dd3fc; font-family: Consolas, monospace; }}
  .gate-banner {{ background: #172554; border: 1px solid #3b82f6; border-radius: 10px; padding: 12px 16px; margin-bottom: 18px; color: #dbeafe; font-size: 14px; }}
  .kpi-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 10px; margin-bottom: 18px; }}
  .kpi {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px; }}
  .kpi-label {{ color: #94a3b8; font-size: 12px; }}
  .kpi-val {{ font-size: 21px; font-weight: 700; margin-top: 4px; color: #f8fafc; }}
  .kpi-bad {{ color: #f87171; }}
  .kpi-ok {{ color: #4ade80; }}
  .kpi-warn {{ color: #facc15; }}
  .toolbar {{ display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin-bottom: 18px; background: #0f172a; border: 1px solid #1e293b; padding: 12px 14px; border-radius: 10px; }}
  .btn {{ background: #1e293b; color: #e2e8f0; border: 1px solid #334155; border-radius: 7px; padding: 7px 12px; font-size: 13px; cursor: pointer; font-weight: 600; }}
  .btn:hover {{ background: #334155; }}
  .btn-primary {{ background: #0284c7; border-color: #0ea5e9; color: #fff; }}
  .btn-primary:hover {{ background: #0369a1; }}
  .tier-sec {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 12px; padding: 16px; margin-bottom: 18px; }}
  .tier-hdr {{ margin-bottom: 12px; }}
  .tier-cnt {{ color: #94a3b8; font-size: 14px; font-weight: 500; }}
  .tier-desc {{ color: #94a3b8; font-size: 13px; margin-top: 4px; }}
  .empty-tier {{ color: #64748b; font-size: 13px; padding: 6px 0; }}
  .item-card {{ background: #0b1120; border: 1px solid #1e293b; border-radius: 10px; padding: 12px 14px; margin-bottom: 10px; }}
  .item-manual {{ border-style: dashed; border-color: #4c1d95; }}
  .item-head {{ display: flex; align-items: flex-start; gap: 10px; }}
  .chk-wrap {{ display: flex; align-items: flex-start; gap: 10px; cursor: pointer; width: 100%; }}
  .rsh-chk {{ width: 17px; height: 17px; margin-top: 2px; accent-color: #38bdf8; flex-shrink: 0; }}
  .item-title {{ font-size: 15px; font-weight: 600; color: #f8fafc; }}
  .chips {{ display: flex; flex-wrap: wrap; gap: 6px; margin: 8px 0 8px 27px; }}
  .chip {{ font-size: 11.5px; padding: 2px 8px; border-radius: 999px; background: #1e293b; color: #cbd5e1; }}
  .chip-id {{ background: #1e3a8a; color: #93c5fd; font-weight: 700; }}
  .chip-mode {{ background: #064e3b; color: #6ee7b7; }}
  .plain-summary {{ margin-left: 27px; font-size: 13.5px; line-height: 1.65; color: #cbd5e1; }}
  .adj-box {{ margin: 10px 0 4px 27px; background: #111c33; border: 1px solid #1e3a5f; border-radius: 8px; padding: 10px 12px; }}
  .adj-title {{ font-size: 12px; color: #7dd3fc; margin-bottom: 8px; font-weight: 600; }}
  .adj-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 10px; }}
  .adj-label {{ display: flex; flex-direction: column; gap: 4px; font-size: 12px; color: #94a3b8; }}
  .rsh-field {{ background: #020617; border: 1px solid #334155; border-radius: 6px; color: #f8fafc; padding: 6px 8px; font-size: 13px; font-family: Consolas, monospace; }}
  .rsh-field:focus {{ outline: none; border-color: #38bdf8; }}
  .risk-note {{ margin: 8px 0 0 27px; font-size: 12.5px; color: #fbbf24; background: #422006; border: 1px solid #854d0e; padding: 6px 10px; border-radius: 6px; }}
  .snippet-panel {{ background: #0f172a; border: 1px solid #0ea5e9; border-radius: 12px; padding: 16px; margin-top: 22px; }}
  .snippet-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 14px; margin-top: 10px; }}
  @media (max-width: 900px) {{ .snippet-grid {{ grid-template-columns: 1fr; }} }}
  .snippet-box {{ background: #020617; border: 1px solid #1e293b; border-radius: 8px; padding: 10px; }}
  .snippet-hdr {{ display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; font-size: 13px; font-weight: 600; color: #93c5fd; }}
  pre {{ margin: 0; white-space: pre-wrap; word-break: break-all; font-size: 12px; color: #e2e8f0; font-family: Consolas, monospace; max-height: 220px; overflow-y: auto; }}
  .sel-stat {{ margin-left: auto; font-size: 13px; color: #7dd3fc; font-weight: 600; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot 整板智能重塑方案提案（人机协同确认单）</h1>
  <div class="meta">
    工程：<code>{html.escape(project_name)}</code> ｜
    方案编号：<code>{html.escape(plan_id)}</code> ｜
    防篡改哈希 (<code>plan_hash</code>)：<code>{html.escape(plan_hash)}</code> ｜
    工程指纹：<code>{html.escape(source_fp)}</code> ｜
    来源：<code>{html.escape(source_mode)}</code>
    {f' ｜ Live 会话：<code>{html.escape(live_sid)}</code>' if live_sid else ''}
    {f' ｜ PCB UUID：<code>{html.escape(source_pcb_uuid)}</code>' if source_pcb_uuid else ''}
  </div>

  <div class="gate-banner">
    <strong>🔒 人机协同安全门禁（Hard Gate）：</strong> {html.escape(confirm_msg)}
  </div>

  <div class="kpi-grid">
    <div class="kpi"><div class="kpi-label">60+ 体检总问题</div><div class="kpi-val {'kpi-bad' if total_findings else 'kpi-ok'}">{total_findings}</div></div>
    <div class="kpi"><div class="kpi-label">确定致命问题</div><div class="kpi-val {'kpi-bad' if critical_cnt else 'kpi-ok'}">{critical_cnt}</div></div>
    <div class="kpi"><div class="kpi-label">P0 致命排雷项</div><div class="kpi-val {'kpi-bad' if tier_counts.get('P0_CRITICAL') else 'kpi-ok'}">{tier_counts.get('P0_CRITICAL', 0)}</div></div>
    <div class="kpi"><div class="kpi-label">P1 工程升规项</div><div class="kpi-val kpi-warn">{tier_counts.get('P1_RECOMMENDED', 0)}</div></div>
    <div class="kpi"><div class="kpi-label">P2 降本可选项</div><div class="kpi-val">{tier_counts.get('P2_OPTIMIZE', 0)}</div></div>
    <div class="kpi"><div class="kpi-label">人工边界项</div><div class="kpi-val">{tier_counts.get('MANUAL_REVIEW', 0)}</div></div>
    <div class="kpi"><div class="kpi-label">基础库 / 扩展库器件</div><div class="kpi-val">{basic_cnt} / {ext_cnt}</div></div>
    <div class="kpi"><div class="kpi-label">可自动转基础库 / 缺失</div><div class="kpi-val">{auto_swap_cnt} / {miss_cnt}</div></div>
  </div>

  <div class="meta">
    全板摘要：电源轨 <code>{rail_cnt}</code> 路 ｜ 射频链路 <code>{rf_cnt}</code> 条 ｜ 贴片器件 <code>{populated_cnt}</code> 颗（跳过 DNP <code>{dnp_cnt}</code> 颗） ｜
    上电就绪度：<code>{"READY" if bringup_ready else "需先排雷"}</code> ｜ 需结合原理图人工核对项：<code>{manual_pf_cnt}</code>
  </div>

  {mcu_swap_html}

  <div class="toolbar">
    <button type="button" class="btn" onclick="selectPreset('default')">恢复默认勾选 (P0+P1)</button>
    <button type="button" class="btn" onclick="selectPreset('all')">全选所有可执行项</button>
    <button type="button" class="btn" onclick="selectPreset('p0')">仅勾选 P0 致命项</button>
    <button type="button" class="btn" onclick="selectPreset('none')">全部取消</button>
    <span class="sel-stat" id="selStat">已勾选 0 项</span>
  </div>

  {''.join(tiers_html)}

  <div class="snippet-panel" id="confirmPanel">
    <h2>✅ 工程师确认执行指令（随上方勾选与参数修改实时更新）</h2>
    <div class="tier-desc">确认无误后，复制下方 CLI 命令（需带 <code>--confirm</code>）或在 AI Agent / MCP 工具中粘贴 JSON 参数执行：</div>
    <div class="snippet-grid">
      <div class="snippet-box">
        <div class="snippet-hdr">
          <span>CLI 执行命令 (rf-pilot reshape-apply)</span>
          <button type="button" class="btn btn-primary" onclick="copyText('cliSnippet', this)">复制 CLI</button>
        </div>
        <pre id="cliSnippet"></pre>
      </div>
      <div class="snippet-box">
        <div class="snippet-hdr">
          <span>MCP / Agent 确认参数 (execute_board_reshape)</span>
          <button type="button" class="btn btn-primary" onclick="copyText('jsonSnippet', this)">复制 JSON</button>
        </div>
        <pre id="jsonSnippet"></pre>
      </div>
    </div>
  </div>
</div>

<script>
const PLAN_DATA = {_safe_json_for_script(plan_client_meta)};

function quoteArg(v) {{
  const s = String(v || '');
  if (!s || /[\\s"']/g.test(s)) {{
    return '"' + s.replace(/"/g, '\\\\"') + '"';
  }}
  return s;
}}

function coerceLikeOrig(newVal, origTyped) {{
  if (typeof origTyped === 'number') {{
    const n = Number(newVal);
    return Number.isFinite(n) ? n : newVal;
  }}
  if (typeof origTyped === 'boolean') {{
    if (String(newVal).toLowerCase() === 'true') return true;
    if (String(newVal).toLowerCase() === 'false') return false;
  }}
  return newVal;
}}

function updateSnippets() {{
  const itemMeta = {{}};
  for (const it of PLAN_DATA.items) {{
    itemMeta[it.item_id] = it;
  }}

  const approved = [];
  const rejected = [];
  const chks = document.querySelectorAll('.rsh-chk');
  chks.forEach((chk) => {{
    if (chk.dataset.automatable !== '1') return;
    const iid = chk.dataset.itemId;
    if (chk.checked) {{
      approved.push(iid);
    }} else {{
      rejected.push(iid);
    }}
  }});

  const overrides = {{}};
  const setArgs = [];
  const fields = document.querySelectorAll('.rsh-field');
  fields.forEach((inp) => {{
    const iid = inp.dataset.itemId;
    if (!approved.includes(iid)) return;
    const fld = inp.dataset.field;
    const orig = inp.dataset.orig || '';
    const cur = inp.value;
    if (cur !== orig) {{
      const origTyped = itemMeta[iid] && itemMeta[iid].params ? itemMeta[iid].params[fld] : orig;
      if (!overrides[iid]) overrides[iid] = {{}};
      overrides[iid][fld] = coerceLikeOrig(cur, origTyped);
      setArgs.push('--set ' + quoteArg(iid + '.' + fld + '=' + cur));
    }}
  }});

  const statEl = document.getElementById('selStat');
  if (statEl) {{
    statEl.textContent = '已勾选 ' + approved.length + ' 项可执行修改（跳过/未选 ' + rejected.length + ' 项）';
  }}

  const cliParts = [
    'rf-pilot reshape-apply',
    quoteArg(PLAN_DATA.project_path),
    '--plan', quoteArg(PLAN_DATA.plan_json_path),
  ];
  if (approved.length > 0) {{
    cliParts.push('--approve', approved.join(','));
  }} else {{
    cliParts.push('--approve', '""');
  }}
  if (rejected.length > 0) {{
    cliParts.push('--reject', rejected.join(','));
  }}
  if (setArgs.length > 0) {{
    cliParts.push(...setArgs);
  }}
  if (PLAN_DATA.source_mode === 'live_easyeda' && PLAN_DATA.live_session_id) {{
    cliParts.push('--live', '--session-id', quoteArg(PLAN_DATA.live_session_id));
  }}
  cliParts.push('--confirm', '--out', 'output/reshape_applied');
  document.getElementById('cliSnippet').textContent = cliParts.join(' ');

  const payload = {{
    project_path: PLAN_DATA.project_path,
    output_dir: 'output/reshape_applied',
    plan_path: PLAN_DATA.plan_json_path,
    confirmed: true,
    expected_plan_hash: PLAN_DATA.plan_hash,
    approved_item_ids: approved,
    rejected_item_ids: rejected,
    item_overrides: overrides,
  }};
  if (PLAN_DATA.source_mode === 'live_easyeda' && PLAN_DATA.live_session_id) {{
    payload.apply_to_live_easyeda = true;
    payload.live_session_id = PLAN_DATA.live_session_id;
  }}
  document.getElementById('jsonSnippet').textContent = JSON.stringify(payload, null, 2);
}}

function selectPreset(mode) {{
  document.querySelectorAll('.rsh-chk').forEach((chk) => {{
    if (chk.dataset.automatable !== '1') return;
    if (mode === 'all') chk.checked = true;
    else if (mode === 'none') chk.checked = false;
    else if (mode === 'p0') chk.checked = (chk.dataset.tier === 'P0_CRITICAL');
    else chk.checked = (chk.dataset.default === '1');
  }});
  updateSnippets();
}}

function copyText(elId, btn) {{
  const text = document.getElementById(elId).textContent;
  if (navigator.clipboard && navigator.clipboard.writeText) {{
    navigator.clipboard.writeText(text).then(() => {{
      const prev = btn.textContent;
      btn.textContent = '已复制 ✓';
      setTimeout(() => {{ btn.textContent = prev; }}, 1400);
    }});
  }}
}}

document.querySelectorAll('.rsh-chk').forEach((el) => el.addEventListener('change', updateSnippets));
document.querySelectorAll('.rsh-field').forEach((el) => el.addEventListener('input', updateSnippets));
updateSnippets();
</script>
</body>
</html>
"""
    out_path.write_text(doc_html, encoding="utf-8", newline="\n")
    return out_path


def generate_reshape_result_html_report(result_dict: dict[str, Any], output_path: str | Path) -> Path:
    """Generate a clear before/after execution summary HTML page (`report_reshape_result.html`)."""
    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    status = str(result_dict.get("status") or "UNKNOWN")
    executed = bool(result_dict.get("executed"))
    project_name = str(result_dict.get("project_name") or "未知工程")
    plan_id = str(result_dict.get("plan_id") or "")
    plan_hash = str(result_dict.get("plan_hash") or "")

    before_cnt = int(result_dict.get("before_findings_count") or 0)
    after_cnt = int(result_dict.get("after_findings_count") or 0)
    before_crit = int(result_dict.get("before_critical_count") or 0)
    after_crit = int(result_dict.get("after_critical_count") or 0)
    delta_cnt = after_cnt - before_cnt
    delta_crit = after_crit - before_crit

    executed_items = list(result_dict.get("executed_items") or [])
    skipped_items = list(result_dict.get("skipped_items") or [])
    eco_warnings = [str(w) for w in (result_dict.get("eco_warnings") or [])]

    patched_dir = str(result_dict.get("patched_project_dir") or "")
    patched_epcb2 = str(result_dict.get("patched_epcb2") or "")
    patched_schs = [str(p) for p in (result_dict.get("patched_schematic_files") or [])]
    bom_info = dict(result_dict.get("bom_jlcpcb_smt") or {})
    pins_h = str(result_dict.get("board_pins_h_path") or "")
    eco_md = str(result_dict.get("eco_markdown_path") or "")
    preflight_html = str(result_dict.get("report_html") or "")

    fmt_val = dict(result_dict.get("format_validation") or {})
    native_erc = result_dict.get("native_erc")
    native_drc = result_dict.get("native_drc")
    live_sync = result_dict.get("live_easyeda_sync")
    post_swap = result_dict.get("post_swap_verification")

    def _badge(ok: bool | None, ok_txt: str = "PASS", fail_txt: str = "FAIL", na_txt: str = "未运行") -> str:
        if ok is None:
            return f'<span class="na">{na_txt}</span>'
        return f'<span class="pass">{ok_txt}</span>' if ok else f'<span class="fail">{fail_txt}</span>'

    exec_rows = []
    for it in executed_items:
        iid = str(it.get("item_id") or "")
        mode = str(it.get("execution_mode") or "")
        detail_parts = []
        for k in ("designator", "op", "net", "signal_net", "from_pin", "to_pin", "widened_segments", "vias_added", "tuned_segments"):
            if it.get(k) not in (None, "", []):
                detail_parts.append(f"{k}={it.get(k)}")
        exec_rows.append(
            f"<tr><td><code>{html.escape(iid)}</code></td>"
            f"<td><code>{html.escape(mode)}</code></td>"
            f"<td>{html.escape(', '.join(detail_parts) or '-')}</td>"
            f"<td>{_badge(it.get('status') == 'applied', '已应用', str(it.get('status') or 'UNKNOWN'))}</td></tr>"
        )
    if not exec_rows:
        exec_rows.append('<tr><td colspan="4" style="color:#94a3b8;">本次未执行自动修改条目。</td></tr>')

    skip_rows = []
    for it in skipped_items:
        skip_rows.append(
            f"<tr><td><code>{html.escape(str(it.get('item_id') or ''))}</code></td>"
            f"<td>{html.escape(str(it.get('title') or '-'))}</td>"
            f"<td><code>{html.escape(str(it.get('reason') or '-'))}</code></td></tr>"
        )
    if not skip_rows:
        skip_rows.append('<tr><td colspan="3" style="color:#94a3b8;">无跳过条目。</td></tr>')

    warn_html = ""
    if eco_warnings:
        witems = "".join(f"<li>⚠️ {html.escape(w)}</li>" for w in eco_warnings)
        warn_html = f'<div class="card warn-card"><div class="card-title">⚠️ 工程边界与飞线人工提醒 ({len(eco_warnings)} 项)</div><ul>{witems}</ul></div>'

    post_swap_html = ""
    if isinstance(post_swap, dict) and post_swap.get("ran"):
        conv_ok = bool(post_swap.get("converged"))
        vcap_ok = bool(post_swap.get("vcap_resolved"))
        ft5_ok = bool(post_swap.get("non_ft_5v_resolved"))
        rem_codes = [str(c) for c in (post_swap.get("remaining_critical_codes") or [])]
        post_swap_html = (
            f'<div class="card">'
            f'<div class="card-title">🔄 换主控二次迭代复验 (post_swap_verification) {_badge(conv_ok, "已收敛 CONVERGED", "未完全收敛")}</div>'
            f'<ul>'
            f'<li>主控位号：<code>{html.escape(str(post_swap.get("mcu_designator") or ""))}</code> ｜ 目标型号：<code>{html.escape(str(post_swap.get("target_mcu") or ""))}</code></li>'
            f'<li>写入叠层：<code>{html.escape(str(post_swap.get("stackup_written") or "未变更"))}</code> ｜ 复验叠层：<code>{html.escape(str(post_swap.get("after_stackup") or ""))}</code></li>'
            f'<li>高速临界线长 <code>L_crit</code>：<code>{post_swap.get("l_crit_old_mm", 0)} mm → {post_swap.get("l_crit_new_mm", 0)} mm</code></li>'
            f'<li>换芯风险数变化：<code>{post_swap.get("before_findings_count", 0)} → {post_swap.get("after_findings_count", 0)}</code> ｜ '
            f'全板致命项变化：<code>{post_swap.get("before_preflight_critical_count", 0)} → {post_swap.get("after_preflight_critical_count", 0)}</code></li>'
            f'<li>VCAP 核电容闭环：{_badge(vcap_ok, "已解决", "未解决")} ｜ 5V 非 FT 引脚防烧：{_badge(ft5_ok, "已解决", "未解决")}</li>'
            f'<li>剩余 CRITICAL 码：<code>{html.escape(", ".join(rem_codes) if rem_codes else "无")}</code></li>'
            f'</ul>'
            f'</div>'
        )

    bom_csv = str(bom_info.get("bom_csv_path") or "")
    bom_rows = (
        bom_info.get("grouped_bom_rows")
        if bom_info.get("grouped_bom_rows") is not None
        else (bom_info.get("total_bom_rows") or bom_info.get("row_count") or len(bom_info.get("rows") or []))
    )
    bom_parts = bom_info.get("total_populated_parts")
    bom_dnp = bom_info.get("skipped_dnp_designators") or []

    # Format validate / ERC / DRC
    fmt_ok = fmt_val.get("all_ok") if fmt_val.get("available") else None
    erc_ok = bool(native_erc.get("passed")) if isinstance(native_erc, dict) and native_erc.get("ran") else None
    drc_ok = bool(native_drc.get("passed")) if isinstance(native_drc, dict) and native_drc.get("ran") else None

    live_html = '<div class="muted">本次为离线工程输出模式，未请求写入打开的嘉立创EDA 客户端窗口。</div>'
    if isinstance(live_sync, dict):
        sch_ops = live_sync.get("schematic_ops") or {}
        pcb_ops = live_sync.get("pcb_canvas_ops") or {}
        pour_ops = live_sync.get("pcb_pour_sync_ops") or {}
        live_html = (
            f"<ul>"
            f"<li>会话 ID：<code>{html.escape(str(live_sync.get('session_id') or ''))}</code> ｜ 状态：{_badge(bool(live_sync.get('ok')), '同步成功', '同步失败')}</li>"
            f"<li>前置备份快照：<code>{html.escape(str(live_sync.get('backup_snapshot_path') or ''))}</code></li>"
            f"<li>dmt_Board 原理图↔PCB 联动链路：<code>{'已绑定' if live_sync.get('has_dmt_board_link') else '未绑定(独立PCB模式)'}</code></li>"
            f"<li>原理图实时操作：<code>{'已执行' if sch_ops else '无'}</code> ｜ PCB 几何操作：<code>{'已执行' if pcb_ops else '无'}</code> ｜ 铺铜/同步操作：<code>{'已执行' if pour_ops else '无'}</code></li>"
            f"</ul>"
        )

    doc_html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 整板重塑执行结果报告 - {html.escape(project_name)}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1180px; margin: 0 auto; }}
  h1 {{ margin: 0 0 8px 0; font-size: 24px; color: #38bdf8; display: flex; align-items: center; gap: 12px; flex-wrap: wrap; }}
  .meta {{ color: #94a3b8; font-size: 13px; margin-bottom: 18px; }}
  code {{ background: #1e293b; padding: 2px 6px; border-radius: 4px; color: #7dd3fc; font-family: Consolas, monospace; }}
  .kpi-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px; margin-bottom: 18px; }}
  .kpi {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px; }}
  .kpi-label {{ color: #94a3b8; font-size: 12px; }}
  .kpi-val {{ font-size: 22px; font-weight: 700; margin-top: 4px; color: #f8fafc; }}
  .kpi-ok {{ color: #4ade80; }}
  .kpi-bad {{ color: #f87171; }}
  .card {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 12px; padding: 15px; margin-bottom: 16px; }}
  .warn-card {{ border-color: #854d0e; background: #1c1306; }}
  .card-title {{ font-weight: 700; font-size: 15px; margin-bottom: 10px; color: #f8fafc; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.5px; }}
  th, td {{ padding: 9px 10px; border-bottom: 1px solid #1e293b; text-align: left; }}
  th {{ color: #94a3b8; font-weight: 600; }}
  .pass {{ background: #14532d; color: #86efac; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .fail {{ background: #7f1d1d; color: #fca5a5; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .na {{ background: #1e293b; color: #94a3b8; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  ul {{ margin: 6px 0 0 18px; line-height: 1.75; font-size: 13.5px; }}
  .muted {{ color: #94a3b8; font-size: 13.5px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; }}
  @media (max-width: 900px) {{ .grid2 {{ grid-template-columns: 1fr; }} }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot 整板重塑执行结果报告 {_badge(executed, status, status)}</h1>
  <div class="meta">
    工程：<code>{html.escape(project_name)}</code> ｜
    方案编号：<code>{html.escape(plan_id)}</code> ｜
    方案校验哈希：<code>{html.escape(plan_hash)}</code>
  </div>

  <div class="kpi-grid">
    <div class="kpi"><div class="kpi-label">已执行项 / 跳过项</div><div class="kpi-val">{len(executed_items)} / {len(skipped_items)}</div></div>
    <div class="kpi"><div class="kpi-label">体检总数变化 (Before → After)</div><div class="kpi-val {'kpi-ok' if delta_cnt <= 0 else 'kpi-bad'}">{before_cnt} → {after_cnt} ({delta_cnt:+d})</div></div>
    <div class="kpi"><div class="kpi-label">致命问题变化 (Before → After)</div><div class="kpi-val {'kpi-ok' if delta_crit <= 0 else 'kpi-bad'}">{before_crit} → {after_crit} ({delta_crit:+d})</div></div>
    <div class="kpi"><div class="kpi-label">ECO 人工提醒</div><div class="kpi-val">{len(eco_warnings)}</div></div>
  </div>

  {warn_html}

  {post_swap_html}

  <div class="card">
    <div class="card-title">一、已执行改版动作 ({len(executed_items)} 项)</div>
    <table>
      <thead><tr><th>条目编号</th><th>执行通道</th><th>关键参数与变更摘要</th><th>状态</th></tr></thead>
      <tbody>{''.join(exec_rows)}</tbody>
    </table>
  </div>

  <div class="card">
    <div class="card-title">二、跳过与未执行条目 ({len(skipped_items)} 项)</div>
    <table>
      <thead><tr><th>条目编号</th><th>条目名称</th><th>跳过原因</th></tr></thead>
      <tbody>{''.join(skip_rows)}</tbody>
    </table>
  </div>

  <div class="grid2">
    <div class="card">
      <div class="card-title">三、原理图 + PCB + 嘉立创 SMT BOM 三端同步产物</div>
      <ul>
        <li>改版工程目录：<code>{html.escape(patched_dir)}</code></li>
        <li>改版 PCB 文件：<code>{html.escape(patched_epcb2)}</code></li>
        <li>改版原理图文件 ({len(patched_schs)})：<code>{html.escape(', '.join(patched_schs) if patched_schs else '无')}</code></li>
        <li>嘉立创 SMT BOM：<code>{html.escape(bom_csv)}</code>（有效行={bom_rows}{f'，器件总数={bom_parts}' if bom_parts is not None else ''}，跳过 DNP={html.escape(', '.join(str(x) for x in bom_dnp) or '无')}）</li>
        <li>固件引脚头文件：<code>{html.escape(pins_h)}</code></li>
        <li>工程变更单：<code>{html.escape(eco_md)}</code></li>
        <li>重塑后体检定位图：<code>{html.escape(preflight_html)}</code></li>
      </ul>
    </div>

    <div class="card">
      <div class="card-title">四、官方 Format Validate / 原生 ERC / 原生 DRC 验签</div>
      <ul>
        <li>Format Validate：{_badge(fmt_ok, '全部通过', '存在格式错误')}（{html.escape(str(fmt_val.get('pcb_error_count', '-')))} PCB 错误）</li>
        <li>原生原理图 ERC (<code>eda.sch_Drc.check</code>)：{_badge(erc_ok, '通过', '存在报错')}</li>
        <li>原生 PCB DRC + 重铺铜 (<code>eda.pcb_Drc.check</code>)：{_badge(drc_ok, '通过', '存在报错')}
          {f"（间距报错={native_drc.get('clearance_error_count', '-')}，总错误={native_drc.get('total_leaf_errors', '-')}）" if isinstance(native_drc, dict) and native_drc.get('ran') else ''}
        </li>
      </ul>
      <div class="card-title" style="margin-top:14px;">五、嘉立创EDA 客户端实时联动同步</div>
      {live_html}
    </div>
  </div>
</div>
</body>
</html>
"""
    out_path.write_text(doc_html, encoding="utf-8", newline="\n")
    return out_path
