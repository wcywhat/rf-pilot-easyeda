"""Multi-Board Master Index Report Exporter (.md + dark-theme .html) for `.epro2` / `.epru` archives.

When an EasyEDA Pro project contains >= 2 non-empty `BOARD`/`PCB` documents, `audit_board()`
runs an isolated audit + per-board `.md`/`.html` export on each board and delegates to this
module to write a unified index linking every sub-board report with per-board elapsed timing.
"""

from __future__ import annotations

import html
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .audit_report_export import _normalize_report_stem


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
    """Write `<stem>.md` and `<stem>.html` summarizing all audited boards in a multi-board archive."""
    stem = _normalize_report_stem(report_output_path)
    stem.parent.mkdir(parents=True, exist_ok=True)
    md_path = Path(f"{stem}.md")
    html_path = Path(f"{stem}.html")

    proj_name = str(payload.get("project_name") or "MultiBoard_Project")
    proj_path = str(payload.get("project_path") or "-")
    summary = payload.get("summary") or {}
    boards: list[dict[str, Any]] = list(payload.get("boards") or [])
    skipped: list[dict[str, Any]] = list(payload.get("skipped_boards") or [])
    total_ms = payload.get("elapsed_ms", 0.0)
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    md_lines: list[str] = [
        f"# RF-Pilot Multi-Board Hardware Audit Summary — {proj_name}",
        "",
        f"- **Generated (UTC)**: `{ts}`",
        f"- **Project Path**: `{proj_path}`",
        f"- **Overall Verdict**: **{summary.get('verdict', 'UNKNOWN')}** (`bringup_ready={summary.get('bringup_ready')}`)",
        f"- **Boards Audited / Skipped Empty**: `{len(boards)}` audited / `{len(skipped)}` empty skipped",
        f"- **Total Findings Across All Boards**: `{summary.get('total_findings', 0)}` "
        f"(`CRITICAL={summary.get('critical_count', 0)}`, `CONFIRMED_CRITICAL={summary.get('confirmed_critical_count', 0)}`, "
        f"`WARNING={summary.get('warning_count', 0)}`, `INFO={summary.get('info_count', 0)}`)",
        f"- **Total Multi-Board Runtime**: **`{total_ms} ms`**",
        "",
        "## Per-Board Audit Matrix & Report Links",
        "",
        "| Board | Size (mm) | Parts / Lines / Vias | Parity | Verdict | CRIT | WARN | INFO | Elapsed (ms) | Reports |",
        "|---|---|---|---|---|---:|---:|---:|---:|---|",
    ]

    html_rows: list[str] = []
    for b in boards:
        bname = str(b.get("board_display_name") or b.get("project_name") or "Board")
        vit = b.get("physical_vitals") or {}
        bsm = b.get("summary") or {}
        brp = b.get("report_paths") or {}
        md_rel = _rel_href(stem.parent, brp.get("md_path"))
        html_rel = _rel_href(stem.parent, brp.get("html_path"))
        verdict = str(bsm.get("verdict") or "UNKNOWN")
        size_mm = str(vit.get("board_size_mm") or "Unknown")
        comp_l_v = f"{vit.get('active_components', 0)} / {b.get('line_count', '-')} / {b.get('via_count', '-')}"
        parity = str(bsm.get("sch_pcb_parity_status") or "-")
        b_ms = b.get("elapsed_ms", 0.0)
        links_md = " / ".join(
            x for x in (
                f"[MD]({md_rel})" if md_rel else "",
                f"[HTML]({html_rel})" if html_rel else "",
            ) if x
        ) or "-"
        md_lines.append(
            f"| `{bname}` | {size_mm} | {comp_l_v} | `{parity}` | **{verdict}** | "
            f"{bsm.get('critical_count', 0)} | {bsm.get('warning_count', 0)} | {bsm.get('info_count', 0)} | "
            f"{b_ms} | {links_md} |"
        )

        badge_cls = "crit" if verdict == "ACTION_REQUIRED" else ("warn" if verdict == "WARNING" else "ok")
        links_html = " ".join(
            x for x in (
                f"<a href='{html.escape(html_rel)}'>HTML</a>" if html_rel else "",
                f"<a href='{html.escape(md_rel)}'>MD</a>" if md_rel else "",
            ) if x
        ) or "-"
        html_rows.append(
            "<tr>"
            f"<td><code>{html.escape(bname)}</code></td>"
            f"<td>{html.escape(size_mm)}</td>"
            f"<td>{html.escape(comp_l_v)}</td>"
            f"<td><code>{html.escape(parity)}</code></td>"
            f"<td><span class='badge {badge_cls}'>{html.escape(verdict)}</span></td>"
            f"<td class='num'>{int(bsm.get('critical_count', 0))}</td>"
            f"<td class='num'>{int(bsm.get('warning_count', 0))}</td>"
            f"<td class='num'>{int(bsm.get('info_count', 0))}</td>"
            f"<td class='num'>{b_ms}</td>"
            f"<td>{links_html}</td>"
            "</tr>"
        )

    if skipped:
        md_lines.extend(["", "## Skipped Empty Boards", ""])
        for sb in skipped:
            md_lines.append(f"- `{sb.get('display_name') or sb.get('pcb_title')}` (`pcb_uuid={sb.get('pcb_uuid')}`): 0 components, 0 lines")

    md_lines.extend(["", "## Top Confirmed Critical Findings by Board", ""])
    crit_cards_html: list[str] = []
    for b in boards:
        bname = str(b.get("board_display_name") or b.get("project_name") or "Board")
        findings = (b.get("preflight") or {}).get("findings") or []
        crits = [f for f in findings if str(f.get("severity")).upper() == "CRITICAL"]
        if not crits:
            continue
        md_lines.append(f"### `{bname}` ({len(crits)} CRITICAL)")
        li_html: list[str] = []
        for f in crits[:12]:
            code = str(f.get("code") or "-")
            des = ", ".join(str(x) for x in (f.get("designators") or [])) or "-"
            net = str(f.get("net_name") or "-")
            msg = str(f.get("message") or "").replace("\n", " ").strip()
            md_lines.append(f"- **`{code}`** (`{des}` / `{net}`): {msg}")
            li_html.append(f"<li><code>{html.escape(code)}</code> (<code>{html.escape(des)}</code> / <code>{html.escape(net)}</code>): {html.escape(msg)}</li>")
        if len(crits) > 12:
            md_lines.append(f"- *(+{len(crits) - 12} more in sub-board report)*")
            li_html.append(f"<li><em>(+{len(crits) - 12} more in sub-board report)</em></li>")
        md_lines.append("")
        crit_cards_html.append(f"<div class='card'><h3>{html.escape(bname)} ({len(crits)} CRITICAL)</h3><ul>{''.join(li_html)}</ul></div>")

    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8", newline="\n")

    verdict_top = str(summary.get("verdict") or "UNKNOWN")
    top_cls = "crit" if verdict_top == "ACTION_REQUIRED" else ("warn" if verdict_top == "WARNING" else "ok")
    skipped_html = (
        "<p class='muted'>Skipped empty boards: "
        + ", ".join(f"<code>{html.escape(str(s.get('display_name') or s.get('pcb_title')))}</code>" for s in skipped)
        + "</p>"
        if skipped
        else ""
    )
    doc_html = (
        "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'/>"
        f"<title>RF-Pilot Multi-Board Audit — {html.escape(proj_name)}</title>"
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
        f"<h1>RF-Pilot Multi-Board Audit — {html.escape(proj_name)}</h1>"
        "<div class='meta'>"
        f"<div>Overall: <span class='badge {top_cls}'>{html.escape(verdict_top)}</span></div>"
        f"<div>Boards Audited: <strong>{len(boards)}</strong> (Empty skipped: {len(skipped)})</div>"
        f"<div>Total Findings: <strong>{int(summary.get('total_findings', 0))}</strong> "
        f"(CRIT={int(summary.get('critical_count', 0))}, WARN={int(summary.get('warning_count', 0))}, INFO={int(summary.get('info_count', 0))})</div>"
        f"<div>Total Elapsed: <strong>{total_ms} ms</strong></div>"
        "</div>"
        "<h2>Per-Board Audit Matrix</h2>"
        "<table><thead><tr><th>Board</th><th>Size (mm)</th><th>Parts / Lines / Vias</th><th>Parity</th><th>Verdict</th><th>CRIT</th><th>WARN</th><th>INFO</th><th>Elapsed (ms)</th><th>Reports</th></tr></thead>"
        f"<tbody>{''.join(html_rows)}</tbody></table>"
        f"{skipped_html}"
        "<h2>Critical Findings by Board</h2>"
        f"{''.join(crit_cards_html) or '<p class=muted>Zero CRITICAL findings across all audited boards.</p>'}"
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
