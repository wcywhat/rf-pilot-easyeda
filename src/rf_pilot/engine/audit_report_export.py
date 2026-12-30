"""Formal Markdown (.md) and Dark-Theme HTML (.html) Board Audit Report Exporter.

Writes synchronized engineering audit reports for both full `audit_board` payloads
and standalone `preflight` payloads, reusing `rf_pilot.report.html_report` dark-mode
visual conventions, severity badges, and structured inspection tables.
"""

from __future__ import annotations

import html
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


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


def _fmt_num(val: Any, suffix: str = "", default: str = "-") -> str:
    if val is None or val == "":
        return default
    if isinstance(val, bool):
        return "YES" if val else "NO"
    if isinstance(val, float):
        return f"{val:.2f}{suffix}".rstrip()
    return f"{val}{suffix}"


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

    return {
        "project_name": str(payload.get("project_name") or pf.get("project_name") or vitals.get("project_name") or "PCB_Project"),
        "project_path": str(payload.get("project_path") or payload.get("source_epcb2") or "-"),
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
    mapping = (
        ("Board Dimensions (mm)", "board_size_mm"),
        ("Copper Layers", "copper_layer_count"),
        ("Stackup Preset (Source)", "stackup_label"),
        ("Components (Active / DNP)", "component_summary"),
        ("Embedded Symbol Pins", "has_embedded_symbol_pins"),
        ("Nets Checked / Total", "nets_summary"),
        ("Lines / Arcs / Vias / Pads / Pours", "primitives_summary"),
        ("LCSC BOM Part Coverage", "lcsc_coverage"),
    )
    for label, key in mapping:
        if key in v and v[key] not in (None, ""):
            rows.append((label, _fmt_num(v[key])))
    if not rows:
        rows.append(("Total Nets Checked", _fmt_num(v.get("total_nets_checked", 0))))
        rows.append(("Embedded Symbol Pins", _fmt_num(v.get("has_embedded_symbol_pins", False))))
    if prof:
        if prof.get("board_speed_profile"):
            rows.append(("Board Speed Profile", str(prof["board_speed_profile"])))
        if prof.get("primary_power_rails"):
            rows.append(("Primary Power Rails", ", ".join(str(x) for x in prof["primary_power_rails"][:8])))
        if prof.get("mcu_or_soc_devices"):
            rows.append(("Primary MCU / SoC", ", ".join(str(x) for x in prof["mcu_or_soc_devices"][:6])))
    return rows


def _parity_rows(parity: dict[str, Any]) -> list[tuple[str, str]]:
    if not parity:
        return [("Status", "Not evaluated in standalone preflight mode")]
    rows = [
        ("Parity Status", str(parity.get("status") or ("PASS" if parity.get("passed", True) else "FAIL"))),
        ("Source Engine", str(parity.get("source") or "sch_pcb_parity")),
        ("Checked Components", _fmt_num(parity.get("checked_component_count", parity.get("matched_count", 0)))),
        ("Checked Pins", _fmt_num(parity.get("checked_pin_count", 0))),
        ("Named / Anonymous Nets", f"{parity.get('named_net_count', 0)} / {parity.get('anonymous_net_count', 0)}"),
        ("Mismatches", _fmt_num(parity.get("mismatch_count", len(_as_list(parity.get("mismatches")))))),
    ]
    if parity.get("schematic_source"):
        rows.append(("Schematic Source", str(parity["schematic_source"])))
    if parity.get("sch_only"):
        rows.append(("Schematic-Only Components", ", ".join(_as_list(parity.get("sch_only"))[:12])))
    if parity.get("pcb_only"):
        rows.append(("PCB-Only Components", ", ".join(_as_list(parity.get("pcb_only"))[:12])))
    if parity.get("note"):
        rows.append(("Notes", str(parity["note"])))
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


def _render_markdown(sec: dict[str, Any], generated_utc: str) -> str:
    lines: list[str] = [
        f"# RF-Pilot Hardware Engineering Audit Report — {sec['project_name']}",
        "",
        f"- **Generated (UTC)**: `{generated_utc}`",
        f"- **Project Path**: `{sec['project_path']}`",
        f"- **Overall Verdict**: **{sec['verdict']}** (`bringup_ready={sec['bringup_ready']}`)",
        f"- **Findings Summary**: `{sec['total_findings']}` total (`CRITICAL={sec['critical_count']}`, `CONFIRMED_CRITICAL={sec['confirmed_critical_count']}`, `WARNING={sec['warning_count']}`, `INFO={sec['info_count']}`, `NEEDS_MANUAL_CHECK={sec['needs_manual_check_count']}`)",
    ]
    if sec["elapsed_ms"] is not None:
        lines.append(f"- **Audit Runtime**: `{sec['elapsed_ms']} ms`")
    lines.extend(["", "## 1. Physical Vitals & Engineering Profile", "", "| Metric | Value |", "|---|---|"])
    for k, v in _vitals_rows(sec):
        lines.append(f"| {k} | {v} |")

    lines.extend(["", "## 2. Schematic <-> PCB Parity", "", "| Check | Result |", "|---|---|"])
    for k, v in _parity_rows(sec["parity"]):
        lines.append(f"| {k} | {v} |")

    radar_items = _collect_radar_items(sec)
    lines.extend(["", f"## 3. Raw Anomaly Radar ({len(radar_items)} signals)", ""])
    if radar_items:
        lines.extend(["| Severity | Source | Code | Target | Signal |", "|---|---|---|---|---|"])
        for it in radar_items[:25]:
            lines.append(
                f"| {it.get('severity', 'INFO')} | {it.get('source', '-')} | `{it.get('code', '-')}` | {it.get('target', '-')} | {str(it.get('detail', '')).replace('|', '/')} |"
            )
    else:
        lines.append("_No raw structural or placement anomalies flagged._")

    lines.extend(["", f"## 4. Preflight / RLC / Layout Findings ({sec['total_findings']} items)", ""])
    if sec["findings"]:
        lines.extend(["| # | Severity | Confidence | Category | Code | Designators | Net | Message |", "|---|---|---|---|---|---|---|---|"])
        for idx, f in enumerate(sec["findings"], start=1):
            des = ", ".join(_as_list(f.get("designators"))) or "-"
            net = str(f.get("net_name") or "-")
            msg = str(f.get("message") or "").replace("|", "/").replace("\n", " ")
            lines.append(f"| #{idx} | {f.get('severity', 'INFO')} | {f.get('confidence', 'CONFIRMED')} | {f.get('category', '-')} | `{f.get('code', '-')}` | {des} | `{net}` | {msg} |")
    else:
        lines.append("_All deterministic preflight & RLC rules passed with 0 findings._")

    pdn = sec["pdn"]
    lines.extend(["", "## 5. PDN Impedance & Anti-Resonance Summary", ""])
    if pdn and not pdn.get("skipped"):
        rails = _as_list(pdn.get("rail_list"))
        lines.append(f"- **Rails Analyzed**: `{pdn.get('rails_analyzed', len(rails))}` | **Passed**: `{pdn.get('passed', True)}` | **DC-Bias Derating**: `{pdn.get('apply_dc_bias_derating', True)}`")
        if rails:
            lines.extend(["", "| Rail | Vdd (V) | Z_target | Max |Z| | Max Freq (MHz) | Peaks | Status |", "|---|---|---|---|---|---|---|"])
            for r in rails:
                pks = _as_list(r.get("anti_resonance_peaks"))
                pk_str = "; ".join(f"{p.get('f_peak_mhz', 0):.3g}MHz ({p.get('z_peak_ohm', 0):.3g}Ω)" for p in pks[:3]) or "None"
                st = "EXEMPT" if r.get("pdn_digital_cap_exempt") else ("PASS" if r.get("meets_target", True) else "FAIL")
                lines.append(f"| `{r.get('power_net', '-')}` | {r.get('vdd_v', '-')} | {r.get('z_target_ohm', '-')}Ω | {r.get('max_z_in_band_ohm', '-')}Ω | {r.get('max_z_freq_mhz', '-')} | {pk_str} | {st} |")
        for pf_item in _as_list(pdn.get("findings"))[:10]:
            lines.append(f"- **[{pf_item.get('severity', 'INFO')}]** `{pf_item.get('code', '')}` (`{pf_item.get('net_name', '')}`): {pf_item.get('message', '')}")
    else:
        lines.append("_PDN impedance analysis skipped or not provided._")

    thm = sec["thermal"]
    lines.extend(["", "## 6. Thermal & 3D MCAD Summary", ""])
    if thm and not thm.get("skipped"):
        lines.append(
            f"- **Peak T_J**: `{thm.get('peak_tj_c', '-')} °C` (`{thm.get('peak_designator', '-') or 'N/A'}`) | **Total P_diss**: `{thm.get('total_power_diss_w', 0)} W` | **Locked Anchors**: `{thm.get('anchor_count', 0)}` | **Max Z (Top/Bot)**: `{thm.get('max_top_z_actual_mm', 0)} / {thm.get('max_bottom_z_actual_mm', 0)} mm`"
        )
        t_profs = _as_list(thm.get("profiles"))
        if t_profs:
            lines.extend(["", "| Ref | Part | Topology | Vin -> Vout | P_diss (W) | Theta_JA,eff | T_J (°C) |", "|---|---|---|---|---|---|---|"])
            for tp in t_profs[:15]:
                lines.append(f"| `{tp.get('designator', '-')}` | {tp.get('part_name', '-')} | {tp.get('regulator_kind', '-')} | {tp.get('vin_v', '-')}V -> {tp.get('vout_v', '-')}V | {tp.get('p_diss_w', '-')} | {tp.get('theta_ja_eff_c_per_w', '-')} | {tp.get('tj_c', '-')} |")
        for iss in _as_list(thm.get("issues"))[:10]:
            lines.append(f"- **[{iss.get('severity', 'INFO')}]** `{iss.get('code', '')}`: {iss.get('message', '')}")
    else:
        lines.append("_Thermal & 3D MCAD audit skipped or not provided._")

    rf = sec["rf"]
    lines.extend(["", "## 7. RF Chain & Trace Audit Summary", ""])
    if rf and not rf.get("skipped"):
        lines.append(f"- **RF Board Detected**: `{rf.get('is_rf_board', False)}` | **RF Chains**: `{rf.get('rf_chain_count', 0)}` | **Status**: `{rf.get('status', 'ok')}`")
        for ch in _as_list(rf.get("chains"))[:8]:
            lines.append(f"- Chain `{ch.get('chain_id', '-')}` ({ch.get('chain_category', '-')}, hops={ch.get('hop_count', 0)}): nets={', '.join(str(n.get('net_name') if isinstance(n, dict) else n) for n in _as_list(ch.get('nets')))}")
    else:
        lines.append("_RF chain audit skipped or not provided._")

    lines.append("")
    return "\n".join(lines)


def _sev_badge_html(sev: str) -> str:
    s = str(sev or "INFO").upper()
    cls = "badge-crit" if s in ("CRITICAL", "FAIL", "ACTION_REQUIRED") else ("badge-warn" if s == "WARNING" else ("badge-pass" if s in ("PASS", "EXEMPT") else "badge-info"))
    return f'<span class="badge {cls}">{html.escape(s)}</span>'


def _render_html(sec: dict[str, Any], generated_utc: str) -> str:
    e = html.escape
    vitals_html = "\n".join(f"<tr><td>{e(k)}</td><td><strong>{e(v)}</strong></td></tr>" for k, v in _vitals_rows(sec))
    parity_html = "\n".join(f"<tr><td>{e(k)}</td><td>{e(v)}</td></tr>" for k, v in _parity_rows(sec["parity"]))

    radar_items = _collect_radar_items(sec)
    radar_rows = "\n".join(
        f"<tr><td>{_sev_badge_html(str(it.get('severity', 'INFO')))}</td><td>{e(str(it.get('source', '-')))}</td><td><code>{e(str(it.get('code', '-')))}</code></td><td>{e(str(it.get('target', '-')))}</td><td>{e(str(it.get('detail', '')))}</td></tr>"
        for it in radar_items[:30]
    ) or '<tr><td colspan="5" class="muted">No raw structural or placement anomalies flagged.</td></tr>'

    finding_rows = "\n".join(
        f"<tr><td><strong>#{idx}</strong></td><td>{_sev_badge_html(str(f.get('severity', 'INFO')))}</td><td><code>{e(str(f.get('confidence', 'CONFIRMED')))}</code></td><td>{e(str(f.get('category', '-')))}</td><td><code>{e(str(f.get('code', '-')))}</code></td><td>{e(', '.join(_as_list(f.get('designators'))) or '-')}</td><td><code>{e(str(f.get('net_name') or '-'))}</code></td><td>{e(str(f.get('message') or ''))}</td></tr>"
        for idx, f in enumerate(sec["findings"], start=1)
    ) or '<tr><td colspan="8" style="color:#86efac;">All deterministic preflight &amp; RLC rules passed (0 findings).</td></tr>'

    pdn = sec["pdn"]
    if pdn and not pdn.get("skipped") and _as_list(pdn.get("rail_list")):
        pdn_row_list: list[str] = []
        for r in _as_list(pdn.get("rail_list")):
            pks_str = "; ".join(
                f"{p.get('f_peak_mhz', 0):.3g}MHz ({p.get('z_peak_ohm', 0):.3g}Ω)"
                for p in _as_list(r.get("anti_resonance_peaks"))[:3]
            ) or "None"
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
        pdn_block = f"<table><thead><tr><th>Rail</th><th>Vdd</th><th>Z_target</th><th>Max |Z| (f)</th><th>Anti-Resonance Peaks</th><th>Status</th></tr></thead><tbody>{pdn_rows}</tbody></table>"
    else:
        pdn_block = '<p class="muted">PDN impedance analysis skipped or no power rails analyzed.</p>'

    thm = sec["thermal"]
    if thm and not thm.get("skipped"):
        t_rows = "\n".join(
            f"<tr><td><code>{e(str(tp.get('designator', '-')))}</code></td><td>{e(str(tp.get('part_name', '-')))}</td><td>{e(str(tp.get('regulator_kind', '-')).upper())}</td><td>{e(str(tp.get('vin_v', '-')))}V &rarr; {e(str(tp.get('vout_v', '-')))}V</td><td>{e(str(tp.get('p_diss_w', '-')))} W</td><td>{e(str(tp.get('theta_ja_eff_c_per_w', '-')))} &deg;C/W</td><td><strong>{e(str(tp.get('tj_c', '-')))} &deg;C</strong></td></tr>"
            for tp in _as_list(thm.get("profiles"))[:15]
        ) or '<tr><td colspan="7" class="muted">No power-dissipating regulators evaluated.</td></tr>'
        thm_block = (
            f"<div class='meta'>Peak T_J: <code>{e(str(thm.get('peak_tj_c', '-')))} °C</code> ({e(str(thm.get('peak_designator', '-') or 'N/A'))}) | "
            f"Total P_diss: <code>{e(str(thm.get('total_power_diss_w', 0)))} W</code> | Anchors: <code>{e(str(thm.get('anchor_count', 0)))}</code> | "
            f"Max Z (Top/Bot): <code>{e(str(thm.get('max_top_z_actual_mm', 0)))} / {e(str(thm.get('max_bottom_z_actual_mm', 0)))} mm</code></div>"
            f"<table><thead><tr><th>Ref</th><th>Part</th><th>Topology</th><th>Vin &rarr; Vout</th><th>P_diss</th><th>Theta_JA,eff</th><th>T_J</th></tr></thead><tbody>{t_rows}</tbody></table>"
        )
    else:
        thm_block = '<p class="muted">Thermal &amp; 3D MCAD audit skipped or not provided.</p>'

    rf = sec["rf"]
    if rf and not rf.get("skipped"):
        rf_items = "".join(
            f"<li><code>{e(str(ch.get('chain_id', '-')))}</code> ({e(str(ch.get('chain_category', '-')))}): {e(', '.join(str(n.get('net_name') if isinstance(n, dict) else n) for n in _as_list(ch.get('nets'))))}</li>"
            for ch in _as_list(rf.get("chains"))[:8]
        ) or "<li class='muted'>Non-RF board or no explicit RF signal chains discovered (non-blocking).</li>"
        rf_block = f"<div class='meta'>RF Board: <code>{rf.get('is_rf_board', False)}</code> | Chains: <code>{rf.get('rf_chain_count', 0)}</code> | Status: <code>{e(str(rf.get('status', 'ok')))}</code></div><ul>{rf_items}</ul>"
    else:
        rf_block = '<p class="muted">RF chain audit skipped or not provided.</p>'

    elapsed_txt = f" | Runtime: <code>{sec['elapsed_ms']} ms</code>" if sec["elapsed_ms"] is not None else ""
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot Audit Report - {e(sec['project_name'])}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1240px; margin: 0 auto; }}
  h1 {{ margin: 0 0 6px 0; font-size: 23px; color: #38bdf8; display: flex; align-items: center; gap: 12px; flex-wrap: wrap; }}
  h2 {{ margin: 0 0 10px 0; font-size: 15px; color: #f8fafc; }}
  .meta {{ color: #94a3b8; font-size: 12.5px; margin-bottom: 14px; }}
  .kpis {{ display: grid; grid-template-columns: repeat(5, 1fr); gap: 10px; margin-bottom: 18px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 18px; }}
  .card, .kpi {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 14px; margin-bottom: 16px; }}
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
  ul {{ margin: 6px 0 0 18px; line-height: 1.6; font-size: 13px; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot Engineering Audit Report — {e(sec['project_name'])} {_sev_badge_html(sec['verdict'])}</h1>
  <div class="meta">Source: <code>{e(sec['project_path'])}</code> | Generated (UTC): <code>{e(generated_utc)}</code> | Bring-Up Ready: <code>{sec['bringup_ready']}</code>{elapsed_txt}</div>
  <div class="kpis">
    <div class="kpi"><div class="kpi-lbl">Critical Findings</div><div class="kpi-val {'val-bad' if sec['critical_count'] else 'val-ok'}">{sec['critical_count']}</div></div>
    <div class="kpi"><div class="kpi-lbl">Confirmed Critical</div><div class="kpi-val {'val-bad' if sec['confirmed_critical_count'] else 'val-ok'}">{sec['confirmed_critical_count']}</div></div>
    <div class="kpi"><div class="kpi-lbl">Warning Findings</div><div class="kpi-val {'val-warn' if sec['warning_count'] else 'val-ok'}">{sec['warning_count']}</div></div>
    <div class="kpi"><div class="kpi-lbl">Needs Manual Check</div><div class="kpi-val">{sec['needs_manual_check_count']}</div></div>
    <div class="kpi"><div class="kpi-lbl">Total Findings</div><div class="kpi-val">{sec['total_findings']}</div></div>
  </div>
  <div class="grid2">
    <div class="card"><h2>1. Physical Vitals &amp; Engineering Profile</h2><table><thead><tr><th>Metric</th><th>Value</th></tr></thead><tbody>{vitals_html}</tbody></table></div>
    <div class="card"><h2>2. Schematic &harr; PCB Parity</h2><table><thead><tr><th>Check</th><th>Result</th></tr></thead><tbody>{parity_html}</tbody></table></div>
  </div>
  <div class="card"><h2>3. Raw Anomaly Radar ({len(radar_items)} signals)</h2><table><thead><tr><th>Severity</th><th>Source</th><th>Code</th><th>Target</th><th>Signal</th></tr></thead><tbody>{radar_rows}</tbody></table></div>
  <div class="card"><h2>4. Preflight / RLC / Layout Findings ({sec['total_findings']})</h2><table><thead><tr><th>#</th><th>Severity</th><th>Confidence</th><th>Category</th><th>Code</th><th>Designators</th><th>Net</th><th>Message</th></tr></thead><tbody>{finding_rows}</tbody></table></div>
  <div class="card"><h2>5. PDN Impedance &amp; Anti-Resonance Summary</h2>{pdn_block}</div>
  <div class="card"><h2>6. Thermal &amp; 3D MCAD Summary</h2>{thm_block}</div>
  <div class="card"><h2>7. RF Chain &amp; Trace Audit Summary</h2>{rf_block}</div>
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
    md_path = stem.with_suffix(".md")
    html_path = stem.with_suffix(".html")

    sec = _extract_normalized_sections(audit_payload)
    generated_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    md_path.write_text(_render_markdown(sec, generated_utc), encoding="utf-8")
    html_path.write_text(_render_html(sec, generated_utc), encoding="utf-8")
    return {
        "md_path": str(md_path.resolve()),
        "html_path": str(html_path.resolve()),
    }
