"""Multi-Board Chinese Master Index Report Exporter (.md + dark-theme .html) for `.epro2` / `.epru` archives.

When an EasyEDA Pro project contains >= 2 non-empty `BOARD`/`PCB` documents, `audit_board()`
runs an isolated audit + per-board `.md`/`.html` export on each board and delegates to this
module to write a unified Chinese index linking every sub-board report with per-board elapsed timing.
"""

from __future__ import annotations

import html
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .audit_report_export import _normalize_report_stem, _zh_bool, _zh_parity_status, _zh_verdict


def _rel_href(base_dir: Path, target_path: str | None) -> str:
    if not target_path:
        return ""
    try:
        return Path(target_path).resolve().relative_to(base_dir.resolve()).as_posix()
    except ValueError:
        return Path(target_path).name


def export_multiboard_summary_reports(
    payload: dict[str, Any],
    report_output_path: str | Path,
) -> dict[str, Any]:
    """Write `<stem>.md` and `<stem>.html` summarizing all audited boards in a multi-board archive (Chinese)."""
    stem = _normalize_report_stem(report_output_path)
    stem.parent.mkdir(parents=True, exist_ok=True)
    md_path = Path(f"{stem}.md")
    html_path = Path(f"{stem}.html")

    proj_name = str(payload.get("project_name") or "多板工程")
    proj_path = str(payload.get("project_path") or "-")
    summary = payload.get("summary") or {}
    boards: list[dict[str, Any]] = list(payload.get("boards") or [])
    skipped: list[dict[str, Any]] = list(payload.get("skipped_boards") or [])
    total_ms = payload.get("elapsed_ms", 0.0)
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    verdict_top = str(summary.get("verdict") or "UNKNOWN")
    md_lines: list[str] = [
        f"# RF-Pilot 多板硬件审板总览报告 — {proj_name}",
        "",
        f"- **生成时间 (UTC)**：`{ts}`",
        f"- **工程路径**：`{proj_path}`",
        f"- **总体结论**：**{_zh_verdict(verdict_top)}**（具备投板/上电条件：`{_zh_bool(summary.get('bringup_ready'))}`）",
        f"- **审板数量 / 跳过空板**：已审 `{len(boards)}` 块 / 跳过空板 `{len(skipped)}` 块",
        f"- **全工程问题汇总**：共 `{summary.get('total_findings', 0)}` 项"
        f"（严重 `{summary.get('critical_count', 0)}` / 已实锤严重 `{summary.get('confirmed_critical_count', 0)}` / "
        f"告警 `{summary.get('warning_count', 0)}` / 提示 `{summary.get('info_count', 0)}`）",
        f"- **多板审查总耗时**：**`{total_ms} ms`**",
        "",
        "## 各子板审板矩阵与报告链接",
        "",
        "| 子板名称 | 板卡尺寸 (mm) | 器件 / 导线 / 过孔 | 原理图 ↔ PCB | 综合结论 | 严重 (P0) | 告警 | 提示 | 耗时 (ms) | 详细报告 |",
        "|---|---|---|---|---|---:|---:|---:|---:|---|",
    ]

    html_rows: list[str] = []
    for b in boards:
        bname = str(b.get("board_display_name") or b.get("project_name") or "子板")
        vit = b.get("physical_vitals") or {}
        bsm = b.get("summary") or {}
        brp = b.get("report_paths") or {}
        md_rel = _rel_href(stem.parent, brp.get("md_path"))
        html_rel = _rel_href(stem.parent, brp.get("html_path"))
        verdict = str(bsm.get("verdict") or "UNKNOWN")
        verdict_zh = _zh_verdict(verdict)
        raw_sz = str(vit.get("board_size_mm") or "Unknown")
        size_mm = "未知（无板框）" if raw_sz == "Unknown" else raw_sz
        comp_l_v = f"{vit.get('active_components', 0)} / {b.get('line_count', '-')} / {b.get('via_count', '-')}"
        parity = _zh_parity_status(bsm.get("sch_pcb_parity_status") or "-")
        b_ms = b.get("elapsed_ms", 0.0)
        links_md = " / ".join(
            x for x in (
                f"[Markdown]({md_rel})" if md_rel else "",
                f"[HTML]({html_rel})" if html_rel else "",
            ) if x
        ) or "-"
        md_lines.append(
            f"| `{bname}` | {size_mm} | {comp_l_v} | {parity} | **{verdict_zh}** | "
            f"{bsm.get('critical_count', 0)} | {bsm.get('warning_count', 0)} | {bsm.get('info_count', 0)} | "
            f"{b_ms} | {links_md} |"
        )

        badge_cls = "crit" if verdict == "ACTION_REQUIRED" else ("warn" if verdict == "WARNING" else "ok")
        links_html = " ".join(
            x for x in (
                f"<a href='{html.escape(html_rel)}'>HTML 报告</a>" if html_rel else "",
                f"<a href='{html.escape(md_rel)}'>MD</a>" if md_rel else "",
            ) if x
        ) or "-"
        html_rows.append(
            "<tr>"
            f"<td><code>{html.escape(bname)}</code></td>"
            f"<td>{html.escape(size_mm)}</td>"
            f"<td>{html.escape(comp_l_v)}</td>"
            f"<td>{html.escape(parity)}</td>"
            f"<td><span class='badge {badge_cls}'>{html.escape(verdict_zh)}</span></td>"
            f"<td class='num'>{int(bsm.get('critical_count', 0))}</td>"
            f"<td class='num'>{int(bsm.get('warning_count', 0))}</td>"
            f"<td class='num'>{int(bsm.get('info_count', 0))}</td>"
            f"<td class='num'>{b_ms}</td>"
            f"<td>{links_html}</td>"
            "</tr>"
        )

    if skipped:
        md_lines.extend(["", "## 已跳过的空白子板", ""])
        for sb in skipped:
            md_lines.append(f"- `{sb.get('display_name') or sb.get('pcb_title')}`（`pcb_uuid={sb.get('pcb_uuid')}`）：0 器件、0 导线")

    md_lines.extend(["", "## 各子板 P0 严重问题汇总", ""])
    crit_cards_html: list[str] = []
    for b in boards:
        bname = str(b.get("board_display_name") or b.get("project_name") or "子板")
        findings = (b.get("preflight") or {}).get("findings") or []
        crits = [f for f in findings if str(f.get("severity")).upper() == "CRITICAL"]
        if not crits:
            continue
        md_lines.append(f"### `{bname}`（{len(crits)} 项严重问题）")
        li_html: list[str] = []
        for f in crits[:12]:
            code = str(f.get("code") or "-")
            des = ", ".join(str(x) for x in (f.get("designators") or [])) or "-"
            net = str(f.get("net_name") or "-")
            msg = str(f.get("message") or "").replace("\n", " ").strip()
            md_lines.append(f"- **`{code}`**（`{des}` / `{net}`）：{msg}")
            li_html.append(f"<li><code>{html.escape(code)}</code>（<code>{html.escape(des)}</code> / <code>{html.escape(net)}</code>）：{html.escape(msg)}</li>")
        if len(crits) > 12:
            md_lines.append(f"- _（另有 {len(crits) - 12} 项详见该子板独立报告）_")
            li_html.append(f"<li><em>（另有 {len(crits) - 12} 项详见该子板独立报告）</em></li>")
        md_lines.append("")
        crit_cards_html.append(f"<div class='card'><h3>{html.escape(bname)}（{len(crits)} 项严重问题）</h3><ul>{''.join(li_html)}</ul></div>")

    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8", newline="\n")

    top_cls = "crit" if verdict_top == "ACTION_REQUIRED" else ("warn" if verdict_top == "WARNING" else "ok")
    skipped_html = (
        "<p class='muted'>已跳过空白子板："
        + "、".join(f"<code>{html.escape(str(s.get('display_name') or s.get('pcb_title')))}</code>" for s in skipped)
        + "</p>"
        if skipped
        else ""
    )
    doc_html = (
        "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'/>"
        f"<title>RF-Pilot 多板审板总览 — {html.escape(proj_name)}</title>"
        "<style>"
        ":root{--bg:#0d1117;--card:#161b22;--fg:#e6edf3;--muted:#8b949e;--border:#30363d;--accent:#58a6ff;}"
        "body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI','PingFang SC','Microsoft YaHei',sans-serif;background:var(--bg);color:var(--fg);max-width:1280px;margin:0 auto;padding:28px 24px 60px;line-height:1.6;}"
        "h1{font-size:1.7rem;border-bottom:2px solid var(--accent);padding-bottom:10px;}"
        "h2{font-size:1.25rem;color:var(--accent);margin-top:28px;} h3{margin:0 0 8px;color:#ffa657;font-size:1.02rem;}"
        "a{color:#58a6ff;text-decoration:none;margin-right:8px;} a:hover{text-decoration:underline;}"
        "code{background:#21262d;color:#79c0ff;padding:1px 5px;border-radius:4px;font-family:Consolas,monospace;font-size:0.9em;}"
        "table{width:100%;border-collapse:collapse;background:var(--card);border:1px solid var(--border);font-size:0.92rem;}"
        "th,td{border:1px solid var(--border);padding:8px 10px;text-align:left;} th{background:#1f2937;} td.num{text-align:right;font-variant-numeric:tabular-nums;}"
        ".badge{padding:2px 8px;border-radius:10px;font-weight:600;font-size:0.82rem;}"
        ".badge.crit{background:#490202;color:#ff7b72;border:1px solid #f85149;} .badge.warn{background:#3b2300;color:#e3b341;border:1px solid #d29922;} .badge.ok{background:#0f3d1e;color:#56d364;border:1px solid #3fb950;}"
        ".meta{display:flex;flex-wrap:wrap;gap:14px;background:var(--card);border:1px solid var(--border);padding:12px 16px;border-radius:8px;margin:14px 0;}"
        ".card{background:var(--card);border:1px solid var(--border);border-radius:8px;padding:12px 16px;margin:12px 0;} .muted{color:var(--muted);}"
        "</style></head><body>"
        f"<h1>RF-Pilot 多板硬件审板总览 — {html.escape(proj_name)}</h1>"
        "<div class='meta'>"
        f"<div>总体结论：<span class='badge {top_cls}'>{html.escape(_zh_verdict(verdict_top))}</span></div>"
        f"<div>已审子板：<strong>{len(boards)} 块</strong>（跳过空板：{len(skipped)} 块）</div>"
        f"<div>问题总计：<strong>{int(summary.get('total_findings', 0))} 项</strong>"
        f"（严重={int(summary.get('critical_count', 0))}，告警={int(summary.get('warning_count', 0))}，提示={int(summary.get('info_count', 0))}）</div>"
        f"<div>总耗时：<strong>{total_ms} ms</strong></div>"
        "</div>"
        "<h2>各子板审板矩阵与报告链接</h2>"
        "<table><thead><tr><th>子板名称</th><th>板卡尺寸 (mm)</th><th>器件 / 导线 / 过孔</th><th>原理图 ↔ PCB</th><th>综合结论</th><th>严重 (P0)</th><th>告警</th><th>提示</th><th>耗时 (ms)</th><th>详细报告</th></tr></thead>"
        f"<tbody>{''.join(html_rows)}</tbody></table>"
        f"{skipped_html}"
        "<h2>各子板 P0 严重问题汇总</h2>"
        f"{''.join(crit_cards_html) or '<p class=muted>所有已审子板均未检出严重 (CRITICAL) 问题。</p>'}"
        "</body></html>"
    )
    html_path.write_text(doc_html, encoding="utf-8", newline="\n")
    return {
        "md_path": str(md_path.resolve()),
        "html_path": str(html_path.resolve()),
        "board_reports": {
            str(b.get("board_slug") or b.get("board_display_name") or f"board_{idx}"): b.get("report_paths")
            for idx, b in enumerate(boards)
            if b.get("report_paths")
        },
    }
