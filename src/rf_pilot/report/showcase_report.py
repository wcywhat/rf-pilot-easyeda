"""Zero-build offline interactive HTML5 + SVG + CSS + vanilla JS judge showcase generator (Showcase 2.0).

Runs real deterministic RF-Pilot offline engines on the bundled benchmark cases (strictly
never modifying `cases/`) and renders a modern dark-mode 7-tab dashboard:
  1. Overview & Architecture KPIs (live-computed Case 1/2/3/5 + Wave-2 + Pinmux results)
  2. Interactive RF & High-Speed Diff Before ↔ After PCB Copper SVG Comparator
  3. Interactive Frequency-Domain PDN Explorer (rail switcher, toggles, hover crosshair SVG + model transparency)
  4. Steady-State Thermal & 3D MCAD Audit (high-res PNG + IC Tj cards + model transparency)
  5. HITL Whole-Board Reshape Proposals + V1/V2 Diff (tier filter pills, search, checkbox gate preview)
  6. Cross-Page Schematic Semantics (all 4 Wave-2 rules) & `rfpilot.rules.yaml` Team Charter
  7. Hardware ↔ Firmware Bidirectional Pinmux & `git apply` Unified Diff Viewer
"""

from __future__ import annotations

import html
import json
import math
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance, render_pdn_png
from rf_pilot.engine.project_diff import diff_project_versions
from rf_pilot.engine.reshape_planner import execute_board_reshape, plan_board_reshape
from rf_pilot.engine.thermal_mcad import render_thermal_mcad_png, run_thermal_mcad_audit
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.mcp_server import apply_diff_pair_fix_json, apply_rf_fix_json
from rf_pilot.report.showcase_demos import (
    extract_pcb_copper_svg_data,
    run_cross_page_and_team_rules_demo,
    run_firmware_pinmux_demo,
)
from rf_pilot.report.showcase_wave4 import run_wave4_showcase_demo
from rf_pilot.tool_registry import TOOL_REGISTRY


def _sanitize_json_values(obj: Any) -> Any:
    """Recursively replace non-finite floats (NaN/Inf) with None so strict JSON serialization never fails."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: _sanitize_json_values(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_sanitize_json_values(v) for v in obj]
    return obj


def _safe_json_for_script(obj: Any) -> str:
    """Serialize strict finite JSON safely for inline `<script>` embedding (prevent `</script>` & `<!--` breakouts)."""
    return (
        json.dumps(_sanitize_json_values(obj), ensure_ascii=False, allow_nan=False)
        .replace("<", "\\u003c")
        .replace("\u2028", "\\u2028")
        .replace("\u2029", "\\u2029")
    )


def _compact_pdn_payload(pdn_report: dict[str, Any]) -> dict[str, Any]:
    """Extract compact finite curve & KPI arrays for responsive browser-side SVG rendering."""
    rails_out: list[dict[str, Any]] = []
    for r in pdn_report.get("rail_list") or []:
        fc = r.get("frequency_curve") or {}
        raw_f = fc.get("freqs_hz") or []
        raw_zc = fc.get("z_pdn_ohm") or []
        raw_zo = fc.get("z_pdn_opt_ohm") or []
        n_pts = min(len(raw_f), len(raw_zc))
        freqs: list[float] = []
        z_cur: list[float] = []
        z_opt: list[float] = []
        for i in range(n_pts):
            fv = float(raw_f[i])
            zv = float(raw_zc[i])
            ov = float(raw_zo[i]) if i < len(raw_zo) else zv
            if math.isfinite(fv) and fv > 0.0 and math.isfinite(zv) and zv > 0.0:
                freqs.append(round(fv, 2))
                z_cur.append(round(zv, 6))
                z_opt.append(round(ov if (math.isfinite(ov) and ov > 0.0) else zv, 6))
        opt = r.get("optimization") or {}
        nom_uf = float(r.get("total_nominal_capacitance_uf") or 0.0)
        eff_uf = float(r.get("total_effective_capacitance_uf") or 0.0)
        dc_loss = r.get("dc_bias_loss_pct")
        if dc_loss is None:
            dc_loss = round(max(0.0, (1.0 - eff_uf / nom_uf) * 100.0), 1) if nom_uf > 1e-9 else 0.0
        rails_out.append(
            {
                "power_net": str(r.get("power_net") or ""),
                "vdd_v": float(r.get("vdd_v") or 0.0),
                "transient_current_a": float(r.get("transient_current_a") or 0.0),
                "z_target_ohm": float(r.get("z_target_ohm") or 0.1),
                "z_target_mohm": float(r.get("z_target_mohm") or 100.0),
                "f_pdn_max_hz": float(r.get("f_pdn_max_hz") or 100e6),
                "f_pdn_max_mhz": float(r.get("f_pdn_max_mhz") or 100.0),
                "max_z_in_band_ohm": float(r.get("max_z_in_band_ohm") or 0.0),
                "meets_target": bool(r.get("meets_target", False)),
                "capacitor_count": int(r.get("capacitor_count") or 0),
                "total_nominal_capacitance_uf": nom_uf,
                "total_effective_capacitance_uf": eff_uf,
                "dc_bias_loss_pct": float(dc_loss),
                "anti_resonance_peaks": list(r.get("anti_resonance_peaks") or [])[:6],
                "optimized": bool(opt.get("optimized", False)),
                "peak_reduction_db": float(opt.get("peak_reduction_db") or 0.0),
                "recommended_additions": list(opt.get("recommended_additions") or [])[:5],
                "freqs_hz": freqs,
                "z_pdn_ohm": z_cur,
                "z_pdn_opt_ohm": z_opt,
            }
        )
    return {
        "primary_rail": str(pdn_report.get("primary_rail") or ""),
        "stackup_name": str(pdn_report.get("stackup_name") or ""),
        "copper_layer_count": int(pdn_report.get("copper_layer_count") or 2),
        "rails": rails_out,
        "model_transparency": pdn_report.get("model_transparency") or {},
    }


def _render_showcase_html(manifest: dict[str, Any], payload: dict[str, Any]) -> str:
    data_json = _safe_json_for_script(payload)
    gen_ts = html.escape(str(manifest.get("generated_at_utc") or ""))
    tool_count = int(manifest.get("tool_count") or 38)
    cases_ok = sum(1 for c in payload.get("rf_diff_cases", []) if c.get("acceptance_passed"))
    cases_total = len(payload.get("rf_diff_cases", []))
    reshape_items = payload.get("reshape_plan", {}).get("items", [])
    p0_cnt = sum(1 for it in reshape_items if it.get("tier") == "P0_CRITICAL")
    p1_cnt = sum(1 for it in reshape_items if it.get("tier") == "P1_RECOMMENDED")
    manual_cnt = sum(1 for it in reshape_items if it.get("tier") == "MANUAL_REVIEW")

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>RF-Pilot for EasyEDA — Interactive Offline Engineering Showcase</title>
<style>
  :root {{
    --bg: #070d1a;
    --panel: #0f172a;
    --panel-2: #111d35;
    --border: #1e293b;
    --border-hi: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --accent-2: #818cf8;
    --ok: #10b981;
    --warn: #f59e0b;
    --crit: #f43f5e;
    --mono: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
    --sans: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; padding: 0; background: radial-gradient(circle at top right, #132143 0%, var(--bg) 52%);
    color: var(--text); font-family: var(--sans); line-height: 1.55;
  }}
  .wrap {{ max-width: 1320px; margin: 0 auto; padding: 24px 20px 64px; }}
  .hero {{
    background: linear-gradient(135deg, rgba(15,23,42,.95), rgba(17,29,53,.9));
    border: 1px solid var(--border-hi); border-radius: 16px; padding: 24px 28px;
    box-shadow: 0 20px 50px rgba(0,0,0,.35);
  }}
  .hero-top {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 16px; }}
  .badge-row {{ display: flex; flex-wrap: wrap; gap: 8px; margin-bottom: 10px; }}
  .badge {{
    font-size: 12px; font-weight: 600; padding: 4px 10px; border-radius: 999px;
    border: 1px solid rgba(56,189,248,.35); background: rgba(56,189,248,.1); color: #7dd3fc;
  }}
  .badge.ok {{ border-color: rgba(16,185,129,.4); background: rgba(16,185,129,.12); color: #6ee7b7; }}
  .badge.warn {{ border-color: rgba(245,158,11,.4); background: rgba(245,158,11,.12); color: #fcd34d; }}
  .badge.crit {{ border-color: rgba(244,63,94,.45); background: rgba(244,63,94,.14); color: #fda4af; }}
  h1 {{ margin: 0 0 6px; font-size: 26px; letter-spacing: -0.02em; }}
  .subtitle {{ color: var(--muted); font-size: 14px; margin: 0; }}
  .kpi-grid {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(190px, 1fr));
    gap: 14px; margin-top: 20px;
  }}
  .kpi {{
    background: rgba(7,13,26,.65); border: 1px solid var(--border); border-radius: 12px; padding: 14px 16px;
  }}
  .kpi .k-lbl {{ font-size: 12px; color: var(--muted); text-transform: uppercase; letter-spacing: .04em; }}
  .kpi .k-val {{ font-size: 24px; font-weight: 700; margin-top: 4px; font-family: var(--mono); }}
  .kpi .k-sub {{ font-size: 12px; color: var(--muted); margin-top: 2px; }}
  .tabs {{
    display: flex; flex-wrap: wrap; gap: 8px; margin: 22px 0 18px;
    border-bottom: 1px solid var(--border); padding-bottom: 12px;
  }}
  .tab-btn {{
    background: var(--panel); color: var(--muted); border: 1px solid var(--border);
    padding: 9px 16px; border-radius: 10px; font-size: 13.5px; font-weight: 600;
    cursor: pointer; transition: all .15s ease;
  }}
  .tab-btn:hover {{ color: var(--text); border-color: var(--border-hi); }}
  .tab-btn.active {{
    background: linear-gradient(135deg, rgba(56,189,248,.18), rgba(129,140,248,.18));
    color: #fff; border-color: var(--accent);
  }}
  .tab-panel {{ display: none; }}
  .tab-panel.active {{ display: block; }}
  .card {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 14px;
    padding: 20px; margin-bottom: 16px;
  }}
  .card h2 {{ margin: 0 0 10px; font-size: 18px; display: flex; align-items: center; gap: 8px; }}
  .card h3 {{ margin: 0 0 8px; font-size: 15px; color: #cbd5e1; }}
  .grid-2 {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(420px, 1fr)); gap: 16px; }}
  .grid-3 {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 14px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13px; }}
  th, td {{ text-align: left; padding: 9px 10px; border-bottom: 1px solid var(--border); }}
  th {{ color: var(--muted); font-weight: 600; font-size: 12px; text-transform: uppercase; }}
  code, .mono {{ font-family: var(--mono); font-size: 12.5px; }}
  .pill-bar {{ display: flex; flex-wrap: wrap; gap: 8px; align-items: center; margin-bottom: 14px; }}
  .pill {{
    background: var(--panel-2); color: var(--muted); border: 1px solid var(--border-hi);
    padding: 6px 12px; border-radius: 999px; font-size: 12.5px; cursor: pointer; font-weight: 600;
  }}
  .pill.active {{ background: rgba(56,189,248,.2); color: #e0f2fe; border-color: var(--accent); }}
  .toggle-lbl {{
    display: inline-flex; align-items: center; gap: 6px; font-size: 13px; color: #cbd5e1;
    background: var(--panel-2); border: 1px solid var(--border); padding: 5px 10px; border-radius: 8px; cursor: pointer;
  }}
  .svg-stage {{ position: relative; width: 100%; overflow: hidden; border-radius: 12px; border: 1px solid var(--border-hi); background: #090f1d; }}
  .svg-tooltip {{
    position: absolute; pointer-events: none; display: none; z-index: 20;
    background: rgba(15,23,42,.96); border: 1px solid var(--accent); border-radius: 10px;
    padding: 10px 12px; font-size: 12px; font-family: var(--mono); color: #f8fafc;
    box-shadow: 0 10px 28px rgba(0,0,0,.55); min-width: 210px;
  }}
  .img-frame {{
    width: 100%; border-radius: 12px; border: 1px solid var(--border-hi);
    background: #090f1d; display: block;
  }}
  .trans-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; margin-top: 12px; }}
  .trans-box {{
    background: rgba(7,13,26,.65); border: 1px solid var(--border); border-radius: 10px; padding: 12px 14px;
  }}
  .trans-box h4 {{ margin: 0 0 8px; font-size: 12.5px; text-transform: uppercase; letter-spacing: .04em; }}
  .trans-box.measured h4 {{ color: #6ee7b7; }}
  .trans-box.assumed h4 {{ color: #fcd34d; }}
  .trans-box.hints h4 {{ color: #7dd3fc; }}
  .kv-list {{ margin: 0; padding: 0; list-style: none; font-size: 12.5px; }}
  .kv-list li {{ padding: 3px 0; border-bottom: 1px dashed rgba(51,65,85,.45); display: flex; justify-content: space-between; gap: 10px; }}
  .kv-list li:last-child {{ border-bottom: none; }}
  .kv-k {{ color: var(--muted); }}
  .kv-v {{ font-family: var(--mono); color: var(--text); text-align: right; }}
  .search-input {{
    background: #090f1d; color: var(--text); border: 1px solid var(--border-hi);
    border-radius: 8px; padding: 7px 12px; font-size: 13px; min-width: 240px;
  }}
  .proposal-card {{
    background: rgba(7,13,26,.62); border: 1px solid var(--border); border-radius: 10px;
    padding: 13px 15px; margin-bottom: 10px; display: flex; gap: 12px; align-items: flex-start;
  }}
  .proposal-card:hover {{ border-color: var(--border-hi); }}
  .arch-flow {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 12px; margin-top: 12px;
  }}
  .arch-node {{
    background: linear-gradient(180deg, rgba(17,29,53,.95), rgba(11,17,32,.95));
    border: 1px solid var(--border-hi); border-radius: 12px; padding: 14px;
  }}
  .arch-node .step-tag {{ font-size: 11px; color: var(--accent); font-family: var(--mono); font-weight: 700; }}
  .arch-node .node-title {{ font-size: 14.5px; font-weight: 700; margin: 4px 0; }}
  .arch-node p {{ margin: 0; font-size: 12.5px; color: var(--muted); }}
  a.btn-link {{
    display: inline-block; padding: 6px 12px; border-radius: 8px; text-decoration: none;
    background: rgba(56,189,248,.14); border: 1px solid rgba(56,189,248,.4); color: #7dd3fc;
    font-size: 12.5px; font-weight: 600;
  }}
  a.btn-link:hover {{ background: rgba(56,189,248,.25); }}
  .code-block {{
    background: #050a14; border: 1px solid var(--border-hi); border-radius: 10px;
    padding: 12px 14px; font-family: var(--mono); font-size: 12.2px; line-height: 1.55;
    overflow-x: auto; margin: 0; white-space: pre; color: #cbd5e1;
  }}
  .diff-box {{
    background: #050a14; border: 1px solid var(--border-hi); border-radius: 10px;
    font-family: var(--mono); font-size: 12.2px; overflow-x: auto;
  }}
  .diff-line {{ padding: 2px 12px; white-space: pre; border-left: 3px solid transparent; }}
  .diff-line.add {{ background: rgba(16,185,129,.14); color: #6ee7b7; border-left-color: #10b981; }}
  .diff-line.del {{ background: rgba(244,63,94,.14); color: #fda4af; border-left-color: #f43f5e; }}
  .diff-line.hunk {{ background: rgba(56,189,248,.12); color: #7dd3fc; border-left-color: #38bdf8; font-weight: 600; }}
  .diff-line.hdr {{ color: #94a3b8; font-weight: 600; background: rgba(30,41,59,.45); }}
  .pcb-pane {{ background: #070d1a; border: 1px solid var(--border-hi); border-radius: 12px; padding: 10px; }}
  .pcb-pane-hdr {{ display: flex; justify-content: space-between; align-items: center; font-size: 12.5px; color: #cbd5e1; margin-bottom: 8px; font-weight: 600; }}
  .footer {{ margin-top: 28px; text-align: center; color: var(--muted); font-size: 12px; }}
</style>
</head>
<body>
<div class="wrap">
  <section class="hero">
    <div class="hero-top">
      <div>
        <div class="badge-row">
          <span class="badge">RF-Pilot for EasyEDA</span>
          <span class="badge ok">100% Offline Deterministic Run</span>
          <span class="badge ok">{tool_count} MCP/Agent/CLI Tools Aligned</span>
          <span class="badge warn">HITL Gate: CONFIRMATION_REQUIRED</span>
        </div>
        <h1>RF-Pilot Offline Interactive Engineering Showcase</h1>
        <p class="subtitle">Zero-build HTML5 + SVG + CSS + vanilla JS dashboard generated live from bundled <code>cases/</code> · Generated {gen_ts}</p>
      </div>
    </div>
    <div class="kpi-grid">
      <div class="kpi">
        <div class="k-lbl">RF &amp; Diff Acceptance</div>
        <div class="k-val" style="color:{'var(--ok)' if (cases_total > 0 and cases_ok == cases_total) else ('var(--muted)' if cases_total == 0 else 'var(--warn)')}">{f'{cases_ok} / {cases_total} PASS' if cases_total > 0 else '0 Cases'}</div>
        <div class="k-sub">{'Cases 1–3 Offline DRC &amp; Z0/Zdiff' if cases_total > 0 else 'No benchmark cases in cases_dir'}</div>
      </div>
      <div class="kpi">
        <div class="k-lbl">Single Tool Truth</div>
        <div class="k-val" style="color:var(--accent)">{tool_count} / {tool_count}</div>
        <div class="k-sub">MCP · Orchestrator · CLI Parity</div>
      </div>
      <div class="kpi">
        <div class="k-lbl">Case 5 HITL Proposals</div>
        <div class="k-val">{len(reshape_items)} items</div>
        <div class="k-sub">P0: {p0_cnt} · P1: {p1_cnt} · Manual: {manual_cnt}</div>
      </div>
      <div class="kpi">
        <div class="k-lbl">Physics Transparency</div>
        <div class="k-val" style="color:var(--accent-2)">100% Split</div>
        <div class="k-sub">Measured Geometry vs Assumed Model</div>
      </div>
    </div>
  </section>

  <nav class="tabs" role="tablist">
    <button class="tab-btn active" data-tab="overview">1. Overview &amp; Architecture</button>
    <button class="tab-btn" data-tab="rfdiff">2. RF &amp; Diff SVG Comparator</button>
    <button class="tab-btn" data-tab="pdn">3. Interactive PDN Explorer</button>
    <button class="tab-btn" data-tab="thermal">4. Thermal &amp; 3D MCAD</button>
    <button class="tab-btn" data-tab="hitl">5. HITL Reshape &amp; V1/V2 Diff</button>
    <button class="tab-btn" data-tab="semantics">6. Cross-Page Semantics &amp; Team Rules</button>
    <button class="tab-btn" data-tab="pinmux">7. Firmware Pinmux &amp; git-apply Diff</button>
    <button class="tab-btn" data-tab="wave4">8. Wave-4 Bode, VNA, Pitfalls &amp; DFM</button>
  </nav>

  <!-- TAB 1: OVERVIEW -->
  <section id="tab-overview" class="tab-panel active">
    <div class="card">
      <h2>End-to-End Deterministic Hardware Agent Architecture</h2>
      <div class="arch-flow">
        <div class="arch-node">
          <div class="step-tag">LAYER 1 · V3 PARSER</div>
          <div class="node-title">eprj3 / esch2 / epcb2</div>
          <p>Split reader &amp; append-log patcher with world-coordinate pad expansion, FILL copper &amp; external library hydration.</p>
        </div>
        <div class="arch-node">
          <div class="step-tag">LAYER 2 · PHYSICS &amp; RULES</div>
          <div class="node-title">100+ Deterministic Audits</div>
          <p>TXLINE 6-mode solver, 10kHz–500MHz PDN, Thermal/3D MCAD, Cross-Page Semantics, Team Rules YAML.</p>
        </div>
        <div class="arch-node">
          <div class="step-tag">LAYER 3 · HITL &amp; ROUTER</div>
          <div class="node-title">Plan → Confirm → Self-Heal</div>
          <p>Wave-2 proposal bridge, 45° multi-layer A* Steiner router, 3-way SCH+PCB+BOM sync &amp; unified self-heal gate.</p>
        </div>
        <div class="arch-node">
          <div class="step-tag">LAYER 4 · UNIFIED INTERFACES</div>
          <div class="node-title">{tool_count} Tools · 0 Drift</div>
          <p>Single <code>tool_registry.py</code> powers FastMCP, ReAct Orchestrator, {tool_count}/{tool_count} CLI commands &amp; low-token <code>SKILL.md</code>.</p>
        </div>
      </div>
    </div>
    <div class="card">
      <h2>Live-Computed Offline Benchmark Summary (Read-Only on Bundled <code>cases/</code>)</h2>
      <div id="overview-table-host"></div>
    </div>
  </section>

  <!-- TAB 2: RF & DIFF -->
  <section id="tab-rfdiff" class="tab-panel">
    <div class="card">
      <h2>In-Page Interactive PCB Copper Before ↔ After SVG Comparator</h2>
      <div class="pill-bar">
        <span style="font-size:12.5px;color:var(--muted);font-weight:600;">Case:</span>
        <div id="rfdiff-case-pills" style="display:flex;gap:8px;flex-wrap:wrap;"></div>
        <span style="font-size:12.5px;color:var(--muted);font-weight:600;margin-left:8px;">View:</span>
        <div id="rfdiff-mode-pills" style="display:flex;gap:6px;flex-wrap:wrap;">
          <button class="pill active" data-mode="split">Side-by-Side</button>
          <button class="pill" data-mode="before">Before Only</button>
          <button class="pill" data-mode="after">After Only</button>
        </div>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pcb-gnd" checked /> L2 GND Plane</label>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pcb-vias" checked /> GND Vias</label>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pcb-ko" checked /> Keepouts</label>
      </div>
      <div id="rfdiff-svg-stage"></div>
    </div>
    <div class="card">
      <h2>RF &amp; High-Speed Differential Pair Summary Cards</h2>
      <div id="rfdiff-cards" class="grid-3"></div>
    </div>
  </section>

  <!-- TAB 3: PDN -->
  <section id="tab-pdn" class="tab-panel">
    <div class="card">
      <h2>10 kHz – 500 MHz Interactive PDN Impedance Explorer (Case 5)</h2>
      <div class="pill-bar">
        <span style="font-size:12.5px;color:var(--muted);font-weight:600;">Power Rail:</span>
        <div id="pdn-rail-pills" style="display:flex;gap:8px;flex-wrap:wrap;"></div>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pdn-cur" checked /> Baseline |Z_PDN(f)|</label>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pdn-opt" checked /> Optimized Decap Plan</label>
        <label class="toggle-lbl"><input type="checkbox" id="chk-pdn-tgt" checked /> Z_target Envelope</label>
      </div>
      <div class="svg-stage" id="pdn-svg-stage">
        <svg id="pdn-svg" viewBox="0 0 1120 460" style="width:100%;height:auto;display:block;"></svg>
        <div id="pdn-tooltip" class="svg-tooltip"></div>
      </div>
      <div id="pdn-meta-row" class="grid-2" style="margin-top:16px;"></div>
      <div id="pdn-transparency"></div>
    </div>
  </section>

  <!-- TAB 4: THERMAL & MCAD -->
  <section id="tab-thermal" class="tab-panel">
    <div class="card">
      <h2>Steady-State Thermal Physics (T_J) &amp; 3D MCAD Audit (Case 5)</h2>
      <div class="grid-2">
        <div id="thermal-img-host"></div>
        <div>
          <h3>Power IC Junction Temperatures &amp; Locked Mechanical Anchors</h3>
          <div id="thermal-table-host"></div>
          <div id="anchor-list-host" style="margin-top:14px;"></div>
        </div>
      </div>
      <div id="thermal-transparency"></div>
    </div>
  </section>

  <!-- TAB 5: HITL RESHAPE & DIFF -->
  <section id="tab-hitl" class="tab-panel">
    <div class="card">
      <h2>HITL Tiered Reshape Proposals (Includes Wave-2 MLCC / Thermal / PDN Bridge)</h2>
      <div class="pill-bar">
        <div id="tier-pills" style="display:flex;gap:8px;flex-wrap:wrap;">
          <button class="pill active" data-tier="ALL">ALL</button>
          <button class="pill" data-tier="P0_CRITICAL">P0_CRITICAL</button>
          <button class="pill" data-tier="P1_RECOMMENDED">P1_RECOMMENDED</button>
          <button class="pill" data-tier="P2_OPTIMIZE">P2_OPTIMIZE</button>
          <button class="pill" data-tier="MANUAL_REVIEW">MANUAL_REVIEW</button>
        </div>
        <input id="proposal-search" class="search-input" type="search" placeholder="Filter by rule code, designator, net..." />
        <span id="selection-summary" class="badge warn" style="margin-left:auto;"></span>
      </div>
      <div id="proposal-list"></div>
    </div>
    <div class="card">
      <h2>V1 → V2 Engineering Revision Visual Diff (Case 5 Before vs Patched Copy)</h2>
      <div id="diff-summary-host" style="margin-bottom:12px;"></div>
      <div id="diff-img-host"></div>
    </div>
  </section>

  <!-- TAB 6: CROSS-PAGE SCHEMATIC SEMANTICS & TEAM RULES -->
  <section id="tab-semantics" class="tab-panel">
    <div class="card">
      <h2>Cross-Page Schematic Semantics (All 4 Wave-2 Rules) &amp; Team Charter (<code>rfpilot.rules.yaml</code>)</h2>
      <p class="subtitle" style="margin-bottom:12px;">Live deterministic engine run on a self-contained 2-page EasyEDA V3 demo fixture (<code>audit_schematic_semantics</code> + <code>audit_team_rules_for_preflight</code>; never modifies <code>cases/</code>).</p>
      <div class="pill-bar">
        <div id="sem-filter-pills" style="display:flex;gap:8px;flex-wrap:wrap;">
          <button class="pill active" data-sem="ALL">All Live Findings</button>
          <button class="pill" data-sem="SEMANTIC">Cross-Page Semantics (4 Rules)</button>
          <button class="pill" data-sem="TEAM">Team Charter Rules</button>
        </div>
        <span id="sem-summary-badge" class="badge ok" style="margin-left:auto;"></span>
      </div>
      <div id="sem-bridged-nets" class="badge-row"></div>
      <div class="grid-2">
        <div>
          <h3>Live Deterministic Findings</h3>
          <div id="sem-findings-host"></div>
        </div>
        <div>
          <h3>Active Team Charter (<code>rfpilot.rules.yaml</code>)</h3>
          <pre id="team-yaml-host" class="code-block"></pre>
        </div>
      </div>
    </div>
  </section>

  <!-- TAB 7: HARDWARE <-> FIRMWARE PINMUX & GIT APPLY DIFF -->
  <section id="tab-pinmux" class="tab-panel">
    <div class="card">
      <h2>Hardware ↔ Firmware Bidirectional Pinmux Sync &amp; <code>git apply</code> Patch Viewer</h2>
      <p class="subtitle" style="margin-bottom:12px;">Live deterministic engine run on a self-contained STM32F405RGTx CubeMX <code>board.ioc</code> fixture with real AF incompatibility + <code>DMA2_Stream0</code> collision (<code>sync_firmware_pinmux</code>).</p>
      <div id="pinmux-banner" class="badge-row"></div>
      <div class="pill-bar">
        <div id="pinmux-view-pills" style="display:flex;gap:8px;flex-wrap:wrap;">
          <button class="pill active" data-pview="diff">Unified Diff (pinmux_diff.patch)</button>
          <button class="pill" data-pview="header">Generated board_pins.h</button>
          <button class="pill" data-pview="dma">DMA Reallocation &amp; Pre-Sync Audit</button>
        </div>
        <button id="btn-copy-patch" class="pill" style="margin-left:auto;">Copy Diff Patch</button>
      </div>
      <div id="pinmux-stage"></div>
    </div>
  </section>

  <!-- TAB 8: WAVE-4 BODE, VNA, PITFALL MEMORY & DFM/THERMAL -->
  <section id="tab-wave4" class="tab-panel">
    <div class="card">
      <h2>Wave-4 Lab Diagnostics, Pure-Python MNA Bode, Pitfall Memory &amp; Thermal Via Array</h2>
      <p class="subtitle" style="margin-bottom:12px;">Live deterministic offline execution of <code>simulate_circuit_bode</code>, <code>diagnose_lab_symptom</code>, <code>manage_pitfall_memory</code>, and <code>apply_dfm_and_thermal_fix</code>.</p>
      <div class="grid-2">
        <div>
          <h3>Pure-Python MNA Filter Bode Plot (Before vs After Retune)</h3>
          <div id="w4-bode-host"></div>
        </div>
        <div>
          <h3>VNA Touchstone Attribution, Pitfall BM25 &amp; Thermal Via Array</h3>
          <div id="w4-cards-host"></div>
        </div>
      </div>
    </div>
  </section>

  <footer class="footer">
    RF-Pilot for EasyEDA · Pure-Python Deterministic Engine · Zero-Build Offline Interactive Showcase
  </footer>
</div>

<script>
const DATA = {data_json};

function esc(s) {{
  return String(s ?? "").replace(/[&<>"']/g, c => ({{"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}})[c]);
}}
function fmtNum(v, d) {{
  if (v === null || v === undefined || v === "") return "N/A";
  const n = Number(v);
  return Number.isFinite(n) ? n.toFixed(d) : "N/A";
}}
function fmtFreq(f) {{
  if (f === null || f === undefined || f === "") return "N/A";
  const n = Number(f);
  if (!Number.isFinite(n) || n < 0) return "N/A";
  if (n >= 1e9) return (n/1e9).toFixed(2) + " GHz";
  if (n >= 1e6) return (n/1e6 >= 10 ? (n/1e6).toFixed(1) : (n/1e6).toFixed(2)) + " MHz";
  if (n >= 1e3) return (n/1e3).toFixed(0) + " kHz";
  return n.toFixed(0) + " Hz";
}}
function fmtZ(z) {{
  if (z === null || z === undefined || z === "") return "N/A";
  const n = Number(z);
  if (!Number.isFinite(n) || n < 0) return "N/A";
  if (n < 1) {{
    const m = n * 1000;
    return (m >= 10 ? m.toFixed(0) : m.toFixed(1)) + " mΩ";
  }}
  return (n < 10 ? n.toFixed(2) : n.toFixed(1)) + " Ω";
}}
function renderTransparency(hostId, mt) {{
  const host = document.getElementById(hostId);
  if (!host || !mt) return;
  const mg = mt.measured_geometry || {{}};
  const ap = mt.assumed_parameters || {{}};
  const hints = mt.override_hints || [];
  const kvHtml = obj => Object.entries(obj).map(([k, v]) =>
    `<li><span class="kv-k">${{esc(k)}}</span><span class="kv-v">${{esc(typeof v === "object" ? JSON.stringify(v) : v)}}</span></li>`
  ).join("");
  host.innerHTML = `
    <div class="trans-grid">
      <div class="trans-box measured">
        <h4>Measured Geometry (From Real PCB)</h4>
        <ul class="kv-list">${{kvHtml(mg)}}</ul>
      </div>
      <div class="trans-box assumed">
        <h4>Assumed / Analytical Parameters</h4>
        <ul class="kv-list">${{kvHtml(ap)}}</ul>
      </div>
      <div class="trans-box hints">
        <h4>Engineer Override Hints</h4>
        <ul class="kv-list">${{hints.map(h => `<li><span class="kv-k">${{esc(h)}}</span></li>`).join("")}}</ul>
      </div>
    </div>`;
}}

// Tabs
document.querySelectorAll(".tab-btn").forEach(btn => {{
  btn.addEventListener("click", () => {{
    document.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
    document.querySelectorAll(".tab-panel").forEach(p => p.classList.remove("active"));
    btn.classList.add("active");
    const target = document.getElementById("tab-" + btn.dataset.tab);
    if (target) target.classList.add("active");
  }});
}});

// Overview + RF/Diff Cards
(function initOverviewAndRfDiff() {{
  const rows = (DATA.rf_diff_cases || []).map(c => `
    <tr>
      <td><strong>${{esc(c.label)}}</strong></td>
      <td class="mono">${{esc(c.impedance_delta)}}</td>
      <td class="mono">${{esc(c.geometry_delta)}}</td>
      <td class="mono">${{esc(c.score_delta)}}</td>
      <td><span class="badge ${{c.acceptance_passed ? 'ok' : 'crit'}}">${{c.acceptance_passed ? 'PASS' : 'FAIL'}}</span></td>
      <td><a class="btn-link" href="${{esc(c.report_rel_path)}}" target="_blank">Open SVG Report</a></td>
    </tr>`).join("");
  document.getElementById("overview-table-host").innerHTML = rows
    ? `<table>
        <thead><tr><th>Benchmark Case</th><th>Impedance</th><th>Geometry / Vias</th><th>Health Score</th><th>Gate</th><th>Standalone Report</th></tr></thead>
        <tbody>${{rows}}</tbody>
      </table>`
    : `<div class="trans-box"><p class="subtitle">No RF/Diff benchmark cases found in this cases directory. Tabs 6 &amp; 7 below remain live on self-contained demo fixtures.</p></div>`;

  document.getElementById("rfdiff-cards").innerHTML = (DATA.rf_diff_cases || []).map(c => `
    <div class="kpi" style="padding:16px;">
      <div class="badge-row">
        <span class="badge ${{c.acceptance_passed ? 'ok' : 'crit'}}">${{c.acceptance_passed ? 'ACCEPTANCE PASS' : 'CHECK'}}</span>
        <span class="badge">${{esc(c.offline_drc)}}</span>
      </div>
      <h3 style="margin:6px 0 8px;">${{esc(c.label)}}</h3>
      <ul class="kv-list">
        <li><span class="kv-k">Impedance</span><span class="kv-v">${{esc(c.impedance_delta)}}</span></li>
        <li><span class="kv-k">Geometry / Vias</span><span class="kv-v">${{esc(c.geometry_delta)}}</span></li>
        <li><span class="kv-k">Health Score</span><span class="kv-v">${{esc(c.score_delta)}}</span></li>
      </ul>
      <div style="margin-top:12px;"><a class="btn-link" href="${{esc(c.report_rel_path)}}" target="_blank">Inspect Full Before/After SVG →</a></div>
    </div>`).join("") || `<div class="trans-box"><p class="subtitle">No RF/Diff benchmark cases available in this cases directory.</p></div>`;

  // Interactive In-Page Before/After PCB Copper SVG Comparator (Tab 2)
  const cases = DATA.rf_diff_cases || [];
  let activeCaseIdx = 0;
  let viewMode = "split";
  const casePillHost = document.getElementById("rfdiff-case-pills");
  const svgStage = document.getElementById("rfdiff-svg-stage");

  function buildPcbSvgHtml(snap, bbox, label, isAfter) {{
    if (!snap) return `<div class="pcb-pane"><p class="subtitle">No PCB geometry available.</p></div>`;
    const showGnd = document.getElementById("chk-pcb-gnd").checked;
    const showVias = document.getElementById("chk-pcb-vias").checked;
    const showKo = document.getElementById("chk-pcb-ko").checked;
    const W = 540, H = 340, pad = 20;
    const minX = bbox[0], minY = bbox[1], maxX = bbox[2], maxY = bbox[3];
    const spanX = Math.max(maxX - minX, 50), spanY = Math.max(maxY - minY, 50);
    const sc = Math.min((W - 2 * pad) / spanX, (H - 2 * pad) / spanY);
    const ox = (W - spanX * sc) * 0.5, oy = (H - spanY * sc) * 0.5;
    const tx = x => ox + (x - minX) * sc;
    const ty = y => H - (oy + (y - minY) * sc);
    const els = [];
    function shapeToPathD(shape) {{
      const ringD = ring => (!ring || ring.length < 3) ? "" : ("M " + ring.map(p => `${{tx(p[0]).toFixed(1)}},${{ty(p[1]).toFixed(1)}}`).join(" L ") + " Z");
      if (Array.isArray(shape)) return ringD(shape);
      const parts = [ringD(shape.ext)];
      (shape.holes || []).forEach(h => {{ const hd = ringD(h); if (hd) parts.push(hd); }});
      return parts.filter(Boolean).join(" ");
    }}
    if (showGnd) {{
      (snap.gnd_rings || []).forEach(shape => {{
        const d = shapeToPathD(shape);
        if (d) els.push(`<path d="${{d}}" fill="#065f46" fill-opacity="0.34" fill-rule="evenodd" stroke="#10b981" stroke-opacity="0.48" stroke-width="0.9"/>`);
      }});
    }}
    if (showKo) {{
      (snap.keepouts || []).forEach(shape => {{
        const d = shapeToPathD(shape);
        if (d) els.push(`<path d="${{d}}" fill="#f59e0b" fill-opacity="0.18" fill-rule="evenodd" stroke="#fbbf24" stroke-width="1.6" stroke-dasharray="5 3"/>`);
      }});
    }}
    (snap.bg_lines || []).forEach(l => {{
      els.push(`<line x1="${{tx(l[0]).toFixed(1)}}" y1="${{ty(l[1]).toFixed(1)}}" x2="${{tx(l[2]).toFixed(1)}}" y2="${{ty(l[3]).toFixed(1)}}" stroke="#334155" stroke-width="${{Math.max(0.8, l[4]*sc).toFixed(1)}}" stroke-linecap="round"/>`);
    }});
    (snap.pads || []).forEach(p => {{
      const pw = Math.max(2.5, p[2] * sc), ph = Math.max(2.5, p[3] * sc);
      els.push(`<rect x="${{(tx(p[0]) - pw*0.5).toFixed(1)}}" y="${{(ty(p[1]) - ph*0.5).toFixed(1)}}" width="${{pw.toFixed(1)}}" height="${{ph.toFixed(1)}}" rx="1" fill="${{p[4] ? '#fbbf24' : '#475569'}}" fill-opacity="${{p[4] ? '0.9' : '0.65'}}"/>`);
    }});
    (snap.hi_lines || []).forEach(l => {{
      const col = isAfter ? (l.l === 1 ? "#38bdf8" : "#818cf8") : (l.l === 1 ? "#fb7185" : "#f59e0b");
      els.push(`<line x1="${{tx(l.x1).toFixed(1)}}" y1="${{ty(l.y1).toFixed(1)}}" x2="${{tx(l.x2).toFixed(1)}}" y2="${{ty(l.y2).toFixed(1)}}" stroke="${{col}}" stroke-width="${{Math.max(2.0, l.w*sc).toFixed(1)}}" stroke-linecap="round"><title>${{esc(l.n)}} · W=${{fmtNum(l.w,1)}} mil (L${{l.l}})</title></line>`);
    }});
    if (showVias) {{
      (snap.gnd_vias || []).forEach(v => {{
        const r = Math.max(2.2, v[2] * sc);
        els.push(`<circle cx="${{tx(v[0]).toFixed(1)}}" cy="${{ty(v[1]).toFixed(1)}}" r="${{r.toFixed(1)}}" fill="#020617" stroke="#38bdf8" stroke-width="1.4"/>`);
      }});
    }}
    (snap.sig_vias || []).forEach(v => {{
      const r = Math.max(2.0, v[2] * sc);
      els.push(`<circle cx="${{tx(v[0]).toFixed(1)}}" cy="${{ty(v[1]).toFixed(1)}}" r="${{r.toFixed(1)}}" fill="#f59e0b" stroke="#fff" stroke-width="0.9"/>`);
    }});
    (snap.outline || []).forEach(o => {{
      els.push(`<line x1="${{tx(o[0]).toFixed(1)}}" y1="${{ty(o[1]).toFixed(1)}}" x2="${{tx(o[2]).toFixed(1)}}" y2="${{ty(o[3]).toFixed(1)}}" stroke="#eab308" stroke-width="1.6"/>`);
    }});
    const st = snap.stats || {{}};
    return `
      <div class="pcb-pane">
        <div class="pcb-pane-hdr">
          <span>${{esc(label)}}</span>
          <span class="mono" style="font-size:11.5px;color:#94a3b8;">Avg W=${{fmtNum(st.avg_hi_width_mil,1)}}mil · GND Vias=${{st.gnd_vias ?? 0}} · Keepouts=${{st.keepouts ?? 0}}</span>
        </div>
        <svg viewBox="0 0 ${{W}} ${{H}}" style="width:100%;height:auto;display:block;background:#040812;border-radius:8px;">${{els.join("")}}</svg>
      </div>`;
  }}

  function renderPcbComparator() {{
    if (!svgStage) return;
    const c = cases[activeCaseIdx];
    if (!c || !c.pcb_svg) {{
      svgStage.innerHTML = `<div class="trans-box"><p class="subtitle">No RF/Diff benchmark cases available in this cases directory.</p></div>`;
      return;
    }}
    const geo = c.pcb_svg;
    const bbox = geo.shared_bbox || [0, 0, 1200, 800];
    if (viewMode === "before") {{
      svgStage.innerHTML = buildPcbSvgHtml(geo.before, bbox, `${{c.label}} — BEFORE (Original Defects)`, false);
    }} else if (viewMode === "after") {{
      svgStage.innerHTML = buildPcbSvgHtml(geo.after, bbox, `${{c.label}} — AFTER (RF-Pilot Optimized)`, true);
    }} else {{
      svgStage.innerHTML = `<div class="grid-2">${{buildPcbSvgHtml(geo.before, bbox, "BEFORE (Original PCB Copper)", false)}}${{buildPcbSvgHtml(geo.after, bbox, "AFTER (Optimized Width + Stitching Vias + Keepout)", true)}}</div>`;
    }}
  }}

  if (casePillHost) {{
    cases.forEach((c, idx) => {{
      const b = document.createElement("button");
      b.className = "pill" + (idx === 0 ? " active" : "");
      b.textContent = c.label;
      b.addEventListener("click", () => {{
        activeCaseIdx = idx;
        casePillHost.querySelectorAll(".pill").forEach((el, i) => el.classList.toggle("active", i === idx));
        renderPcbComparator();
      }});
      casePillHost.appendChild(b);
    }});
  }}
  document.querySelectorAll("#rfdiff-mode-pills .pill").forEach(b => {{
    b.addEventListener("click", () => {{
      viewMode = b.dataset.mode;
      document.querySelectorAll("#rfdiff-mode-pills .pill").forEach(el => el.classList.toggle("active", el === b));
      renderPcbComparator();
    }});
  }});
  ["chk-pcb-gnd", "chk-pcb-vias", "chk-pcb-ko"].forEach(id => {{
    const el = document.getElementById(id);
    if (el) el.addEventListener("change", renderPcbComparator);
  }});
  renderPcbComparator();
}})();

// Interactive PDN SVG Explorer
let activeRailIdx = 0;
function renderPdnChart() {{
  const pdn = DATA.pdn || {{}};
  const rails = pdn.rails || [];
  const rail = rails[activeRailIdx];
  const svg = document.getElementById("pdn-svg");
  const tip = document.getElementById("pdn-tooltip");
  if (!svg) return;
  if (!rail) {{
    svg.innerHTML = `<text x="560" y="230" fill="#94a3b8" font-size="16" text-anchor="middle">No positive power rails available for PDN frequency-domain sweep.</text>`;
    document.getElementById("pdn-meta-row").innerHTML = `<div class="trans-box"><p class="subtitle">Run on a project with positive power rails to inspect interactive |Z_PDN(f)| curves.</p></div>`;
    return;
  }}

  const showCur = document.getElementById("chk-pdn-cur").checked;
  const showOpt = document.getElementById("chk-pdn-opt").checked;
  const showTgt = document.getElementById("chk-pdn-tgt").checked;

  const rawF = rail.freqs_hz || [];
  const rawZc = rail.z_pdn_ohm || [];
  const rawZo = rail.z_pdn_opt_ohm || [];
  const nCommon = Math.min(rawF.length, rawZc.length);
  const freqs = [], zCur = [], zOpt = [];
  for (let i = 0; i < nCommon; i++) {{
    const fv = Number(rawF[i]), zv = Number(rawZc[i]), ov = i < rawZo.length ? Number(rawZo[i]) : zv;
    if (Number.isFinite(fv) && fv > 0 && Number.isFinite(zv) && zv > 0) {{
      freqs.push(fv);
      zCur.push(zv);
      zOpt.push((Number.isFinite(ov) && ov > 0) ? ov : zv);
    }}
  }}
  if (freqs.length < 2) {{
    svg.innerHTML = `<text x="560" y="230" fill="#94a3b8" font-size="16" text-anchor="middle">Insufficient finite frequency points for this rail.</text>`;
    return;
  }}

  const W = 1120, H = 460, ml = 82, mr = 32, mt = 34, mb = 52;
  const pw = W - ml - mr, ph = H - mt - mb;
  const fMin = Math.min(...freqs), fMax = Math.max(...freqs);
  const zTgtSafe = (Number.isFinite(Number(rail.z_target_ohm)) && Number(rail.z_target_ohm) > 0) ? Number(rail.z_target_ohm) : 0.1;
  const fPdnSafe = (Number.isFinite(Number(rail.f_pdn_max_hz)) && Number(rail.f_pdn_max_hz) > 0) ? Number(rail.f_pdn_max_hz) : fMax;
  const zMaxRaw = Math.max(...zCur, ...zOpt, zTgtSafe * 2);
  const zMin = 1e-3, zMax = Math.pow(10, Math.ceil(Math.log10(Math.min(Math.max(10, zMaxRaw * 1.4), 1000))));
  const lf0 = Math.log10(fMin), lf1 = Math.log10(fMax);
  const lz0 = Math.log10(zMin), lz1 = Math.log10(zMax);
  const mx = f => ml + ((Math.log10(Math.max(fMin, Math.min(fMax, f))) - lf0) / Math.max(lf1 - lf0, 1e-9)) * pw;
  const my = z => mt + ph - ((Math.log10(Math.max(zMin, Math.min(zMax, z))) - lz0) / Math.max(lz1 - lz0, 1e-9)) * ph;

  const parts = [];
  parts.push(`<rect x="${{ml}}" y="${{mt}}" width="${{pw}}" height="${{ph}}" fill="#070d1a" stroke="#334155"/>`);
  const xPdn = mx(fPdnSafe), yTgt = my(zTgtSafe);
  if (showTgt && yTgt > mt) {{
    parts.push(`<rect x="${{ml}}" y="${{mt}}" width="${{Math.max(0, xPdn - ml)}}" height="${{yTgt - mt}}" fill="#f43f5e" fill-opacity="0.08"/>`);
  }}
  for (let d = Math.floor(lf0); d <= Math.ceil(lf1); d++) {{
    const fv = Math.pow(10, d);
    if (fv < fMin * 0.99 || fv > fMax * 1.01) continue;
    const x = mx(fv);
    parts.push(`<line x1="${{x.toFixed(1)}}" y1="${{mt}}" x2="${{x.toFixed(1)}}" y2="${{mt+ph}}" stroke="#263449" stroke-width="1"/>`);
    parts.push(`<text x="${{x.toFixed(1)}}" y="${{mt+ph+22}}" fill="#94a3b8" font-size="12" text-anchor="middle">${{esc(fmtFreq(fv))}}</text>`);
  }}
  for (let d = Math.round(lz0); d <= Math.round(lz1); d++) {{
    const zv = Math.pow(10, d);
    const y = my(zv);
    parts.push(`<line x1="${{ml}}" y1="${{y.toFixed(1)}}" x2="${{ml+pw}}" y2="${{y.toFixed(1)}}" stroke="#263449" stroke-width="1"/>`);
    parts.push(`<text x="${{ml-10}}" y="${{(y+4).toFixed(1)}}" fill="#94a3b8" font-size="12" text-anchor="end">${{esc(fmtZ(zv))}}</text>`);
  }}
  if (showTgt) {{
    parts.push(`<line x1="${{ml}}" y1="${{yTgt.toFixed(1)}}" x2="${{xPdn.toFixed(1)}}" y2="${{yTgt.toFixed(1)}}" stroke="#f59e0b" stroke-width="2.4" stroke-dasharray="8 5"/>`);
    parts.push(`<line x1="${{xPdn.toFixed(1)}}" y1="${{mt}}" x2="${{xPdn.toFixed(1)}}" y2="${{mt+ph}}" stroke="#f59e0b" stroke-width="1.2" stroke-dasharray="4 4" opacity="0.7"/>`);
    parts.push(`<text x="${{ml+10}}" y="${{Math.max(mt+16, yTgt-8).toFixed(1)}}" fill="#fbbf24" font-size="12" font-weight="600">Z_target = ${{esc(fmtZ(zTgtSafe))}} (≤ ${{esc(fmtFreq(fPdnSafe))}})</text>`);
  }}
  if (showOpt && rail.optimized) {{
    const pts = freqs.map((f, i) => `${{mx(f).toFixed(1)}},${{my(zOpt[i]).toFixed(1)}}`).join(" ");
    parts.push(`<polyline points="${{pts}}" fill="none" stroke="#10b981" stroke-width="2.8"/>`);
  }}
  if (showCur) {{
    const pts = freqs.map((f, i) => `${{mx(f).toFixed(1)}},${{my(zCur[i]).toFixed(1)}}`).join(" ");
    parts.push(`<polyline points="${{pts}}" fill="none" stroke="${{rail.meets_target ? '#38bdf8' : '#fb7185'}}" stroke-width="2.8"/>`);
  }}
  parts.push(`<line id="pdn-cross-x" x1="${{ml}}" y1="${{mt}}" x2="${{ml}}" y2="${{mt+ph}}" stroke="#38bdf8" stroke-width="1" stroke-dasharray="3 3" visibility="hidden"/>`);
  parts.push(`<circle id="pdn-dot-cur" r="4.5" fill="#fb7185" stroke="#fff" stroke-width="1.5" visibility="hidden"/>`);
  parts.push(`<circle id="pdn-dot-opt" r="4.5" fill="#10b981" stroke="#fff" stroke-width="1.5" visibility="hidden"/>`);
  parts.push(`<rect id="pdn-hit" x="${{ml}}" y="${{mt}}" width="${{pw}}" height="${{ph}}" fill="transparent" style="cursor:crosshair"/>`);
  svg.innerHTML = parts.join("");

  const hit = document.getElementById("pdn-hit");
  const cxLine = document.getElementById("pdn-cross-x");
  const dCur = document.getElementById("pdn-dot-cur");
  const dOpt = document.getElementById("pdn-dot-opt");
  hit.addEventListener("mousemove", ev => {{
    const rect = svg.getBoundingClientRect();
    if (!rect.width || rect.width <= 0) return;
    const sx = ((ev.clientX - rect.left) / rect.width) * W;
    const t = Math.max(0, Math.min(1, (sx - ml) / pw));
    const targetF = Math.pow(10, lf0 + t * (lf1 - lf0));
    let bestI = 0, bestD = Infinity;
    for (let i = 0; i < freqs.length; i++) {{
      const d = Math.abs(Math.log10(freqs[i]) - Math.log10(targetF));
      if (d < bestD) {{ bestD = d; bestI = i; }}
    }}
    const xf = mx(freqs[bestI]), yc = my(zCur[bestI]), yo = my(zOpt[bestI]);
    cxLine.setAttribute("x1", xf); cxLine.setAttribute("x2", xf); cxLine.setAttribute("visibility", "visible");
    dCur.setAttribute("cx", xf); dCur.setAttribute("cy", yc); dCur.setAttribute("visibility", showCur ? "visible" : "hidden");
    dOpt.setAttribute("cx", xf); dOpt.setAttribute("cy", yo); dOpt.setAttribute("visibility", (showOpt && rail.optimized) ? "visible" : "hidden");
    tip.style.display = "block";
    const stageRect = document.getElementById("pdn-svg-stage").getBoundingClientRect();
    const leftPx = Math.min(stageRect.width - 235, Math.max(12, ev.clientX - stageRect.left + 14));
    tip.style.left = leftPx + "px";
    tip.style.top = "14px";
    tip.innerHTML = `
      <div style="color:#7dd3fc;font-weight:700;margin-bottom:4px;">f = ${{esc(fmtFreq(freqs[bestI]))}}</div>
      <div>Baseline |Z|: <strong style="color:#fda4af">${{esc(fmtZ(zCur[bestI]))}}</strong></div>
      <div>Optimized |Z|: <strong style="color:#6ee7b7">${{esc(fmtZ(zOpt[bestI]))}}</strong></div>
      <div>Target Z_tgt: <strong style="color:#fcd34d">${{esc(fmtZ(zTgtSafe))}}</strong></div>`;
  }});
  hit.addEventListener("mouseleave", () => {{
    tip.style.display = "none";
    cxLine.setAttribute("visibility", "hidden");
    dCur.setAttribute("visibility", "hidden");
    dOpt.setAttribute("visibility", "hidden");
  }});

  const addsHtml = (rail.recommended_additions || []).map(a =>
    `<li><span class="kv-k">${{esc(a.quantity)}}× ${{esc(a.value_label)}} ${{esc(a.package)}} (${{esc(a.lcsc_part)}})</span><span class="kv-v">${{esc(a.rationale || a.reason || 'Basic Part')}}</span></li>`
  ).join("") || `<li><span class="kv-k">Rail meets target impedance envelope</span><span class="kv-v">OK</span></li>`;
  document.getElementById("pdn-meta-row").innerHTML = `
    <div class="trans-box">
      <h4 style="color:#7dd3fc">Rail Summary: ${{esc(rail.power_net)}} (${{fmtNum(rail.vdd_v, 2)}}V)</h4>
      <ul class="kv-list">
        <li><span class="kv-k">Status</span><span class="kv-v">${{rail.meets_target ? 'PASS (≤ Z_target)' : 'EXCEEDS Z_target'}}</span></li>
        <li><span class="kv-k">Max |Z_PDN| in Band</span><span class="kv-v">${{esc(fmtZ(Number(rail.max_z_in_band_ohm) || 0))}} vs ${{esc(fmtZ(zTgtSafe))}}</span></li>
        <li><span class="kv-k">Effective C (after DC-Bias)</span><span class="kv-v">${{fmtNum(rail.total_effective_capacitance_uf, 2)}} µF (loss ${{fmtNum(rail.dc_bias_loss_pct, 1)}}%)</span></li>
        <li><span class="kv-k">Decoupling Optimization Gain</span><span class="kv-v">-${{fmtNum(rail.peak_reduction_db, 1)}} dB</span></li>
      </ul>
    </div>
    <div class="trans-box">
      <h4 style="color:#6ee7b7">Recommended JLCPCB Basic Part Bridging Kit</h4>
      <ul class="kv-list">${{addsHtml}}</ul>
    </div>`;
}}

(function initPdn() {{
  const rails = (DATA.pdn || {{}}).rails || [];
  const host = document.getElementById("pdn-rail-pills");
  rails.forEach((r, idx) => {{
    const btn = document.createElement("button");
    btn.className = "pill" + (idx === 0 ? " active" : "");
    btn.textContent = `${{r.power_net}} (${{fmtNum(r.vdd_v, 1)}}V)`;
    btn.addEventListener("click", () => {{
      activeRailIdx = idx;
      host.querySelectorAll(".pill").forEach((b, i) => b.classList.toggle("active", i === idx));
      renderPdnChart();
    }});
    host.appendChild(btn);
  }});
  ["chk-pdn-cur", "chk-pdn-opt", "chk-pdn-tgt"].forEach(id => {{
    document.getElementById(id).addEventListener("change", renderPdnChart);
  }});
  renderPdnChart();
  renderTransparency("pdn-transparency", (DATA.pdn || {{}}).model_transparency);
}})();

// Thermal & MCAD
(function initThermal() {{
  const tm = DATA.thermal_mcad || {{}};
  const thObj = tm.thermal || {{}};
  const tjMax = Number(thObj.tj_max_c || 125);
  const tjWarn = Number(thObj.tj_warn_c || 100);
  const imgHost = document.getElementById("thermal-img-host");
  imgHost.innerHTML = DATA.assets && DATA.assets.thermal_png
    ? `<img class="img-frame" src="${{esc(DATA.assets.thermal_png)}}" alt="Thermal and 3D MCAD Overview" />`
    : `<div class="trans-box"><p class="subtitle">Thermal &amp; 3D MCAD PNG not generated for this cases directory.</p></div>`;
  const profs = thObj.profiles || [];
  const rows = profs.map(p => `
    <tr>
      <td class="mono"><strong>${{esc(p.designator)}}</strong></td>
      <td>${{esc(p.part_name || p.regulator_kind)}}</td>
      <td class="mono">${{esc(fmtNum(p.p_diss_w, 2))}} W</td>
      <td class="mono">${{esc(fmtNum(p.outer_cu_area_mm2, 1))}} mm² / ${{esc(p.thermal_via_count ?? 0)}} vias</td>
      <td class="mono" style="color:${{Number(p.tj_c) >= tjMax ? '#fda4af' : (Number(p.tj_c) >= tjWarn ? '#fcd34d' : '#6ee7b7')}}"><strong>${{esc(fmtNum(p.tj_c, 1))}} °C</strong></td>
    </tr>`).join("") || `<tr><td colspan="5">No high-power ICs found.</td></tr>`;
  document.getElementById("thermal-table-host").innerHTML = `
    <table>
      <thead><tr><th>RefDes</th><th>Part</th><th>P_diss</th><th>Cu / Vias</th><th>Est. T_J</th></tr></thead>
      <tbody>${{rows}}</tbody>
    </table>`;
  const anchors = tm.mechanical_anchors || [];
  document.getElementById("anchor-list-host").innerHTML = `
    <div class="trans-box">
      <h4 style="color:#7dd3fc">Locked Mechanical Anchors (${{anchors.length}})</h4>
      <div class="badge-row" style="margin-bottom:0">
        ${{anchors.map(a => `<span class="badge">${{esc(a.designator)}} · ${{esc(a.anchor_kind)}}</span>`).join("") || '<span class="subtitle">None detected</span>'}}
      </div>
    </div>`;
  renderTransparency("thermal-transparency", tm.model_transparency);
}})();

// HITL Proposals + Diff
(function initHitl() {{
  const plan = DATA.reshape_plan || {{}};
  const items = plan.items || [];
  let activeTier = "ALL";
  let query = "";
  const selected = new Set(items.filter(it => it.selected_by_default).map(it => it.item_id));

  function updateSummary() {{
    const el = document.getElementById("selection-summary");
    el.textContent = `Selected: ${{selected.size}} / ${{items.length}} · plan_hash=${{String(plan.plan_hash || '').slice(0, 10)}} · Gate: confirmed=false`;
  }}
  function renderList() {{
    const host = document.getElementById("proposal-list");
    const filtered = items.filter(it => {{
      if (activeTier !== "ALL" && it.tier !== activeTier) return false;
      if (!query) return true;
      const hay = `${{it.item_id}} ${{it.title}} ${{it.plain_summary}} ${{(it.finding_codes||[]).join(" ")}} ${{(it.designators||[]).join(" ")}} ${{(it.nets||[]).join(" ")}}`.toLowerCase();
      return hay.includes(query);
    }});
    host.innerHTML = filtered.map(it => {{
      const cls = it.tier === "P0_CRITICAL" ? "crit" : (it.tier === "P1_RECOMMENDED" ? "warn" : (it.tier === "P2_OPTIMIZE" ? "ok" : ""));
      const checked = selected.has(it.item_id) ? "checked" : "";
      const disabled = it.automatable ? "" : "disabled";
      return `
        <div class="proposal-card">
          <input type="checkbox" data-id="${{esc(it.item_id)}}" ${{checked}} ${{disabled}} style="margin-top:4px;transform:scale(1.15);"/>
          <div style="flex:1">
            <div class="badge-row" style="margin-bottom:4px;">
              <span class="badge ${{cls}}">${{esc(it.tier)}}</span>
              <span class="badge">${{esc(it.execution_mode)}}</span>
              ${{(it.finding_codes || []).map(c => `<span class="badge mono">${{esc(c)}}</span>`).join("")}}
            </div>
            <div style="font-weight:700;font-size:14.5px;margin-bottom:4px;">${{esc(it.title)}}</div>
            <div style="font-size:13px;color:#cbd5e1;">${{esc(it.plain_summary)}}</div>
            ${{it.risk_note ? `<div style="font-size:12px;color:#94a3b8;margin-top:4px;">Note: ${{esc(it.risk_note)}}</div>` : ""}}
          </div>
        </div>`;
    }}).join("") || `<p class="subtitle">No proposals match the current filter.</p>`;

    host.querySelectorAll('input[type="checkbox"]').forEach(cb => {{
      cb.addEventListener("change", () => {{
        if (cb.checked) selected.add(cb.dataset.id); else selected.delete(cb.dataset.id);
        updateSummary();
      }});
    }});
    updateSummary();
  }}

  document.querySelectorAll("#tier-pills .pill").forEach(p => {{
    p.addEventListener("click", () => {{
      activeTier = p.dataset.tier;
      document.querySelectorAll("#tier-pills .pill").forEach(b => b.classList.toggle("active", b === p));
      renderList();
    }});
  }});
  document.getElementById("proposal-search").addEventListener("input", e => {{
    query = (e.target.value || "").trim().toLowerCase();
    renderList();
  }});
  renderList();

  const df = DATA.project_diff || {{}};
  const diffImgHost = document.getElementById("diff-img-host");
  diffImgHost.innerHTML = DATA.assets && DATA.assets.diff_png
    ? `<img class="img-frame" src="${{esc(DATA.assets.diff_png)}}" alt="Project V1 vs V2 Visual Diff" />`
    : `<div class="trans-box"><p class="subtitle">V1 vs V2 revision visual diff PNG not generated for this cases directory.</p></div>`;
  document.getElementById("diff-summary-host").innerHTML = `
    <div class="badge-row">
      <span class="badge">BOM Added: ${{df.added_components_count ?? 0}}</span>
      <span class="badge">BOM Modified: ${{df.modified_components_count ?? 0}}</span>
      <span class="badge ok">Preflight Resolved: ${{df.eliminated_findings_count ?? 0}}</span>
      <span class="badge warn">Preflight Remaining: ${{df.after_findings_count ?? 0}}</span>
      <span class="badge">Feeder Fee Delta: ${{esc(fmtNum(df.feeder_fee_delta_cny ?? 0, 0))}} CNY</span>
    </div>`;
}})();

// Tab 6: Cross-Page Schematic Semantics & Team Rules
(function initSemanticsAndTeamRules() {{
  const pack = DATA.semantics_and_team_rules || {{}};
  const sem = pack.schematic_semantics || {{}};
  const tr = pack.team_rules || {{}};
  const semItems = (sem.issues || []).map(x => ({{ ...x, _kind: "SEMANTIC" }}));
  const trItems = (tr.issues || []).map(x => ({{ ...x, _kind: "TEAM" }}));
  const allItems = [...semItems, ...trItems];
  let activeFilter = "ALL";

  const sumEl = document.getElementById("sem-summary-badge");
  if (sumEl) sumEl.textContent = `${{sem.page_count ?? 0}} Schematic Pages · ${{semItems.length}} Semantic Findings · ${{trItems.length}} Team Charter Violations`;
  const brEl = document.getElementById("sem-bridged-nets");
  if (brEl) {{
    brEl.innerHTML = `<span class="badge">Cross-Page Bridged Nets:</span>` +
      ((sem.cross_page_nets_bridged || []).map(n => `<span class="badge mono">${{esc(n)}}</span>`).join("") || `<span class="subtitle">None</span>`);
  }}
  const yamlEl = document.getElementById("team-yaml-host");
  if (yamlEl) yamlEl.textContent = tr.rules_yaml || "# No rfpilot.rules.yaml loaded";

  function renderFindings() {{
    const host = document.getElementById("sem-findings-host");
    if (!host) return;
    const list = allItems.filter(it => activeFilter === "ALL" || it._kind === activeFilter);
    host.innerHTML = list.map(it => {{
      const sevCls = it.severity === "CRITICAL" ? "crit" : "warn";
      const kindLbl = it._kind === "SEMANTIC" ? "Wave-2 Semantic" : "Team Rules YAML";
      return `
        <div class="proposal-card" style="flex-direction:column;gap:6px;">
          <div class="badge-row" style="margin-bottom:0">
            <span class="badge ${{sevCls}}">${{esc(it.severity)}}</span>
            <span class="badge mono">${{esc(it.code)}}</span>
            <span class="badge">${{esc(kindLbl)}}</span>
            ${{(it.designators || []).map(d => `<span class="badge mono">${{esc(d)}}</span>`).join("")}}
          </div>
          <div style="font-size:13px;color:#e2e8f0;">${{esc(it.message)}}</div>
        </div>`;
    }}).join("") || `<p class="subtitle">No findings in this filter.</p>`;
  }}
  document.querySelectorAll("#sem-filter-pills .pill").forEach(p => {{
    p.addEventListener("click", () => {{
      activeFilter = p.dataset.sem;
      document.querySelectorAll("#sem-filter-pills .pill").forEach(b => b.classList.toggle("active", b === p));
      renderFindings();
    }});
  }});
  renderFindings();
}})();

// Tab 7: Hardware <-> Firmware Pinmux & git apply Unified Diff
(function initPinmux() {{
  const fw = DATA.firmware_pinmux || {{}};
  let activeView = "diff";
  const banner = document.getElementById("pinmux-banner");
  if (banner) {{
    banner.innerHTML = `
      <span class="badge">Target: ${{esc(fw.mcu_name || 'STM32F4')}} (${{esc(fw.firmware_file || 'board.ioc')}})</span>
      <span class="badge ${{fw.pre_valid ? 'ok' : 'crit'}}">Pre-Sync: ${{fw.pre_valid ? 'PASS' : 'FAIL (' + (fw.pre_findings || []).length + ' findings)'}}</span>
      <span class="badge ${{fw.post_valid ? 'ok' : 'crit'}}">Post-Sync: ${{fw.post_valid ? 'PASS (0 Critical)' : 'FAIL'}}</span>
      <span class="badge ok">Migrations: ${{(fw.applied_migrations || []).length}} · DMA Fixed: ${{(fw.dma_resolutions || []).length}}</span>`;
  }}

  function renderPatchDiff(patchText) {{
    const lines = String(patchText || "").split(/\\r?\\n/);
    return `<div class="diff-box">` + lines.map(ln => {{
      let cls = "";
      if (ln.startsWith("diff --git") || ln.startsWith("---") || ln.startsWith("+++")) cls = "hdr";
      else if (ln.startsWith("@@")) cls = "hunk";
      else if (ln.startsWith("+")) cls = "add";
      else if (ln.startsWith("-")) cls = "del";
      return `<div class="diff-line ${{cls}}">${{esc(ln || " ")}}</div>`;
    }}).join("") + `</div>`;
  }}

  function renderView() {{
    const stage = document.getElementById("pinmux-stage");
    if (!stage) return;
    if (activeView === "diff") {{
      stage.innerHTML = renderPatchDiff(fw.patch_text || "# No diff generated");
    }} else if (activeView === "header") {{
      stage.innerHTML = `<pre class="code-block">${{esc(fw.board_pins_h || "// Empty")}}</pre>`;
    }} else {{
      const dmaRows = (fw.dma_resolutions || []).map(r => `
        <tr>
          <td class="mono"><strong>${{esc(r.request)}}</strong></td>
          <td class="mono" style="color:#fda4af">${{esc(r.old_stream)}}</td>
          <td class="mono" style="color:#6ee7b7"><strong>${{esc(r.new_stream)}}</strong></td>
          <td class="mono">${{esc(r.new_channel || '')}}</td>
        </tr>`).join("") || `<tr><td colspan="4">No DMA conflicts.</td></tr>`;
      const preRows = (fw.pre_findings || []).map(f => `
        <tr>
          <td><span class="badge ${{f.severity === 'CRITICAL' ? 'crit' : 'warn'}}">${{esc(f.severity)}}</span></td>
          <td class="mono">${{esc(f.code)}}</td>
          <td class="mono">${{esc(f.signal)}} @ ${{esc(f.pin || '-')}}</td>
          <td>${{esc(f.message)}}</td>
        </tr>`).join("") || `<tr><td colspan="4">No pre-sync findings.</td></tr>`;
      stage.innerHTML = `
        <h3 style="margin-top:4px;">Automatic Collision-Free DMA Stream Reallocation</h3>
        <table><thead><tr><th>DMA Request</th><th>Colliding Stream</th><th>Reallocated Stream</th><th>Channel</th></tr></thead><tbody>${{dmaRows}}</tbody></table>
        <h3 style="margin-top:16px;">Pre-Sync Validation Findings Caught</h3>
        <table><thead><tr><th>Severity</th><th>Rule Code</th><th>Signal / Pin</th><th>Diagnosis</th></tr></thead><tbody>${{preRows}}</tbody></table>`;
    }}
  }}

  document.querySelectorAll("#pinmux-view-pills .pill").forEach(p => {{
    p.addEventListener("click", () => {{
      activeView = p.dataset.pview;
      document.querySelectorAll("#pinmux-view-pills .pill").forEach(b => b.classList.toggle("active", b === p));
      renderView();
    }});
  }});
  const copyBtn = document.getElementById("btn-copy-patch");
  function fallbackCopyText(txt) {{
    try {{
      const ta = document.createElement("textarea");
      ta.value = txt;
      ta.setAttribute("readonly", "");
      ta.style.position = "fixed";
      ta.style.opacity = "0";
      document.body.appendChild(ta);
      ta.focus();
      ta.select();
      const ok = document.execCommand && document.execCommand("copy");
      document.body.removeChild(ta);
      return Boolean(ok);
    }} catch (_e) {{
      return false;
    }}
  }}
  function flashCopyStatus(ok) {{
    if (!copyBtn) return;
    copyBtn.textContent = ok ? "Copied!" : "Copy Failed";
    setTimeout(() => {{ copyBtn.textContent = "Copy Diff Patch"; }}, 1400);
  }}
  if (copyBtn) {{
    copyBtn.addEventListener("click", () => {{
      const txt = String(fw.patch_text || "");
      if (navigator.clipboard && navigator.clipboard.writeText) {{
        navigator.clipboard.writeText(txt).then(() => flashCopyStatus(true)).catch(() => flashCopyStatus(fallbackCopyText(txt)));
      }} else {{
        flashCopyStatus(fallbackCopyText(txt));
      }}
    }});
  }}
  renderView();
}})();

// Tab 8: Wave-4 Bode, VNA, Pitfall Memory & Thermal Via Array
(function initWave4Tab() {{
  const w4 = DATA.wave4 || {{}};
  const bode = w4.bode || {{}};
  const vna = w4.lab_vna || {{}};
  const pit = w4.pitfall_and_profiles || {{}};
  const dfm = w4.dfm_thermal || {{}};
  const bodeHost = document.getElementById("w4-bode-host");
  if (bodeHost) {{
    bodeHost.innerHTML = (bode.bode_png_rel
      ? `<img class="img-frame" src="${{esc(bode.bode_png_rel)}}" alt="Wave-4 MNA Bode Plot" />`
      : `<p class="subtitle">Bode chart unavailable.</p>`) +
      `<div class="badge-row" style="margin-top:10px;">
        <span class="badge ok">Engine: ${{esc(bode.engine || 'python_mna_exact')}}</span>
        <span class="badge">f_c: ${{fmtNum(bode.baseline_fc_mhz, 2)}} MHz → ${{fmtNum(bode.modified_fc_mhz, 2)}} MHz</span>
        <span class="badge">Stopband: ${{fmtNum(bode.baseline_stopband_db, 1)}} dB</span>
      </div>`;
  }}
  const cardsHost = document.getElementById("w4-cards-host");
  if (cardsHost) {{
    const pitRows = (pit.top_bm25_hits || []).map(h =>
      `<li><span class="kv-k">${{esc(h.id)}}</span><span class="kv-v">${{esc(h.title)}} (BM25=${{fmtNum(h.score, 2)}})</span></li>`
    ).join("");
    cardsHost.innerHTML = `
      <div class="trans-box measured" style="margin-bottom:12px;">
        <h4>VNA .s2p Resonance Attribution</h4>
        <ul class="kv-list">
          <li><span class="kv-k">Measured f_res / min S11</span><span class="kv-v">${{fmtNum(vna.f_res_ghz, 2)}} GHz / ${{fmtNum(vna.min_s11_db, 1)}} dB</span></li>
          <li><span class="kv-k">Shift vs 2.45 GHz Target</span><span class="kv-v">+${{fmtNum(vna.freq_shift_mhz, 0)}} MHz (S11=${{fmtNum(vna.s11_at_target_db, 1)}} dB)</span></li>
          <li><span class="kv-k">Top Root-Cause Hypothesis</span><span class="kv-v">${{esc(vna.top_hypothesis)}}</span></li>
        </ul>
      </div>
      <div class="trans-box hints" style="margin-bottom:12px;">
        <h4>Pitfall Memory BM25 &amp; Multi-Inheritance Profile (${{esc(pit.composed_profile || 'rf+power')}})</h4>
        <ul class="kv-list">${{pitRows}}</ul>
      </div>
      <div class="trans-box assumed">
        <h4>Case 5 Thermal Via Array &amp; DFM Beautifier (${{esc(dfm.target_ic || 'U2')}})</h4>
        <ul class="kv-list">
          <li><span class="kv-k">GND Thermal Vias Added</span><span class="kv-v">+${{esc(dfm.vias_added ?? 0)}} vias @ 45 mil pitch</span></li>
          <li><span class="kv-k">Theta_JA (Before → After)</span><span class="kv-v">${{fmtNum(dfm.before_theta_ja, 1)}} → ${{fmtNum(dfm.after_theta_ja, 1)}} °C/W</span></li>
          <li><span class="kv-k">Steady-State T_J Drop</span><span class="kv-v">${{fmtNum(dfm.before_tj_c, 1)}}°C → ${{fmtNum(dfm.after_tj_c, 1)}}°C (${{fmtNum(dfm.delta_tj_c, 1)}}°C)</span></li>
          <li><span class="kv-k">SMD Relief &amp; Silkscreen</span><span class="kv-v">DIVERGENCE=${{esc(dfm.relief_updated)}} · +${{esc(dfm.silkscreen_added ?? 0)}} STRING labels</span></li>
        </ul>
      </div>`;
  }}
}})();
</script>
</body>
</html>
"""


def generate_offline_showcase(
    cases_dir: str | Path = "cases",
    output_dir: str | Path = "output/showcase",
) -> dict[str, Any]:
    """Run deterministic offline engines across bundled `cases/` and generate `showcase_index.html`."""
    cases_root = Path(cases_dir).resolve()
    if not cases_root.is_dir():
        raise FileNotFoundError(f"Showcase cases directory does not exist: {cases_root}")
    out_root = Path(output_dir).resolve()
    if out_root == cases_root or cases_root in out_root.parents:
        raise ValueError(
            f"Refusing to write showcase output inside cases_dir ({out_root} is inside {cases_root}); choose a separate --out directory."
        )
    assets_dir = out_root / "assets"
    cases_out = out_root / "cases"
    assets_dir.mkdir(parents=True, exist_ok=True)
    cases_out.mkdir(parents=True, exist_ok=True)

    rf_diff_cases: list[dict[str, Any]] = []

    c1_dir = cases_root / "esp32_2g4_4layer"
    if c1_dir.is_dir():
        c1_out = cases_out / "case1_esp32"
        c1 = apply_rf_fix_json(
            str(c1_dir),
            str(c1_out),
            net_name="RF_ANT",
            freq_ghz=2.45,
            target_z0_ohm=50.0,
            stackup_name="JLC04161H-7628",
        )
        c1_after_epcb = find_epcb2_files(c1_out)[0]
        c1_svg = extract_pcb_copper_svg_data(parse_epcb2(find_epcb2_files(c1_dir)[0]), parse_epcb2(c1_after_epcb), ["RF_ANT"])
        rf_diff_cases.append(
            {
                "id": "case1_esp32",
                "label": "Case 1 · ESP32 2.45 GHz 4-Layer RF",
                "acceptance_passed": bool(c1["acceptance_passed"]),
                "impedance_delta": f"Z0 {c1['before_avg_z0']:.1f}Ω → {c1['after_avg_z0']:.1f}Ω",
                "geometry_delta": f"Corners {c1['corners_before_after'][0]}→{c1['corners_before_after'][1]}, ViaCov {c1['stitching_cov_before_after'][0]:.0f}%→{c1['stitching_cov_before_after'][1]:.0f}%",
                "score_delta": f"{c1['before_score']} → {c1['after_score']}",
                "offline_drc": "Offline DRC PASS" if (c1.get("offline_drc") or {}).get("passed") else "Offline DRC FAIL",
                "report_rel_path": "cases/case1_esp32/report.html",
                "pcb_svg": c1_svg,
            }
        )

    c2_dir = cases_root / "lora_subg_split_gnd"
    if c2_dir.is_dir():
        c2_out = cases_out / "case2_lora"
        c2 = apply_rf_fix_json(
            str(c2_dir),
            str(c2_out),
            net_name="LORA_RF",
            freq_ghz=0.868,
            target_z0_ohm=50.0,
            stackup_name="JLC04161H-7628",
        )
        c2_after_epcb = find_epcb2_files(c2_out)[0]
        c2_svg = extract_pcb_copper_svg_data(parse_epcb2(find_epcb2_files(c2_dir)[0]), parse_epcb2(c2_after_epcb), ["LORA_RF"])
        rf_diff_cases.append(
            {
                "id": "case2_lora",
                "label": "Case 2 · LoRa 868 MHz Split-GND + Stub",
                "acceptance_passed": bool(c2["acceptance_passed"]),
                "impedance_delta": f"Z0 {c2['before_avg_z0']:.1f}Ω → {c2['after_avg_z0']:.1f}Ω",
                "geometry_delta": f"Stubs {c2['stubs_before_after'][0]}→{c2['stubs_before_after'][1]}, Corners {c2['corners_before_after'][0]}→{c2['corners_before_after'][1]}",
                "score_delta": f"{c2['before_score']} → {c2['after_score']}",
                "offline_drc": "Offline DRC PASS" if (c2.get("offline_drc") or {}).get("passed") else "Offline DRC FAIL",
                "report_rel_path": "cases/case2_lora/report.html",
                "pcb_svg": c2_svg,
            }
        )

    c3_dir = cases_root / "usb_hs_diff_4layer"
    if c3_dir.is_dir():
        c3_out = cases_out / "case3_usb_diff"
        c3 = apply_diff_pair_fix_json(
            str(c3_dir),
            str(c3_out),
            pos_net="USB_DP",
            neg_net="USB_DM",
            freq_ghz=0.48,
            target_zdiff_ohm=90.0,
            stackup_name="JLC04161H-7628",
        )
        c3_after_epcb = find_epcb2_files(c3_out)[0]
        c3_svg = extract_pcb_copper_svg_data(
            parse_epcb2(find_epcb2_files(c3_dir)[0]), parse_epcb2(c3_after_epcb), ["USB_DP", "USB_DM"]
        )
        rf_diff_cases.append(
            {
                "id": "case3_usb_diff",
                "label": "Case 3 · USB HS 90Ω Diff Pair",
                "acceptance_passed": bool(c3["acceptance_passed"]),
                "impedance_delta": f"Zdiff {c3['before_zdiff_ohm']:.1f}Ω → {c3['after_zdiff_ohm']:.1f}Ω",
                "geometry_delta": f"Missing RetVia {c3['missing_return_via_before_after'][0]}→{c3['missing_return_via_before_after'][1]}, Skew {c3['length_skew_mil']:.1f} mil",
                "score_delta": f"{c3['before_score']} → {c3['after_score']}",
                "offline_drc": "Offline DRC PASS" if (c3.get("offline_drc") or {}).get("passed") else "Offline DRC FAIL",
                "report_rel_path": "cases/case3_usb_diff/report.html",
                "pcb_svg": c3_svg,
            }
        )

    c5_dir = cases_root / "full_board_reshape_4layer"
    pdn_payload: dict[str, Any] = {}
    thermal_dict: dict[str, Any] = {}
    reshape_plan: dict[str, Any] = {}
    diff_summary: dict[str, Any] = {}
    generated_pngs: list[str] = []
    asset_rel: dict[str, str] = {}

    if c5_dir.is_dir():
        c5_doc = parse_epcb2(find_epcb2_files(c5_dir)[0])
        pdn_rep = analyze_pdn_impedance(c5_doc, num_points=180)
        pdn_png = assets_dir / "pdn_impedance_case5.png"
        render_pdn_png(pdn_rep, output_path=pdn_png)
        generated_pngs.append(str(pdn_png))
        asset_rel["pdn_png"] = "assets/pdn_impedance_case5.png"
        pdn_payload = _compact_pdn_payload(pdn_rep)

        tm_rep = run_thermal_mcad_audit(c5_doc)
        thermal_dict = tm_rep.to_dict()
        tm_png = assets_dir / "thermal_mcad_case5.png"
        render_thermal_mcad_png(c5_doc, tm_rep, output_path=tm_png)
        generated_pngs.append(str(tm_png))
        asset_rel["thermal_png"] = "assets/thermal_mcad_case5.png"

        reshape_plan = plan_board_reshape(c5_dir, output_dir=cases_out / "case5_plan")
        p0_auto_ids = [
            it["item_id"]
            for it in (reshape_plan.get("items") or [])
            if it.get("automatable") and it.get("tier") in ("P0_CRITICAL", "P1_RECOMMENDED")
        ]
        exec_dir = cases_out / "case5_v2"
        exec_res = execute_board_reshape(
            c5_dir,
            output_dir=exec_dir,
            plan_dict=reshape_plan,
            confirmed=True,
            approved_item_ids=p0_auto_ids[:6],
            validate_erc_drc=False,
        )
        v2_proj = Path(exec_res.get("patched_project_dir") or (exec_dir / "patched_project"))
        if v2_proj.is_dir():
            diff_out = cases_out / "case5_diff"
            diff_res = diff_project_versions(
                c5_dir,
                v2_proj,
                output_dir=diff_out,
                run_preflight_diff=True,
                run_bus_timing_diff=False,
            )
            diff_png_src = diff_out / "project_diff_visual.png"
            diff_png_dst = assets_dir / "project_diff_case5.png"
            if diff_png_src.is_file():
                diff_png_dst.write_bytes(diff_png_src.read_bytes())
                generated_pngs.append(str(diff_png_dst))
                asset_rel["diff_png"] = "assets/project_diff_case5.png"
            s_diff = diff_res.get("summary") or {}
            r_diff = diff_res.get("risk_diff") or {}
            b_diff = diff_res.get("bom_diff") or {}
            diff_summary = {
                "added_components_count": int(s_diff.get("added_components_count", len(b_diff.get("added_components") or []))),
                "modified_components_count": int(s_diff.get("modified_components_count", len(b_diff.get("modified_components") or []))),
                "eliminated_findings_count": int(s_diff.get("eliminated_findings_count", len(r_diff.get("eliminated_findings") or []))),
                "after_findings_count": int(
                    r_diff.get("total_after", r_diff.get("persisting_count", len(r_diff.get("persisting_findings") or [])))
                ),
                "feeder_fee_delta_cny": s_diff.get("estimated_feeder_fee_delta_cny", b_diff.get("estimated_feeder_fee_delta_cny", 0)),
            }

    semantics_and_team_demo = run_cross_page_and_team_rules_demo(out_root)
    firmware_pinmux_demo = run_firmware_pinmux_demo(out_root)
    wave4_demo = run_wave4_showcase_demo(cases_root, out_root, assets_dir)
    if (wave4_demo.get("bode") or {}).get("bode_png_rel"):
        generated_pngs.append(str(assets_dir / "wave4_bode_demo.png"))

    manifest = {
        "ok": True,
        "generated_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "tool_count": len(TOOL_REGISTRY),
        "tabs_count": 8,
        "cases_evaluated": len(rf_diff_cases) + (1 if c5_dir.is_dir() else 0),
        "rf_diff_all_passed": all(c.get("acceptance_passed") for c in rf_diff_cases) if rf_diff_cases else False,
        "semantic_rules_triggered": len((semantics_and_team_demo.get("schematic_semantics") or {}).get("issues") or []),
        "team_rules_triggered": len((semantics_and_team_demo.get("team_rules") or {}).get("issues") or []),
        "pinmux_post_sync_valid": bool(firmware_pinmux_demo.get("post_valid")),
        "wave4_demo_ok": bool((wave4_demo.get("dfm_thermal") or {}).get("applied", True)),
        "showcase_html": str(out_root / "showcase_index.html"),
        "manifest_json": str(out_root / "showcase_manifest.json"),
        "generated_pngs": generated_pngs,
    }
    payload = {
        "assets": asset_rel,
        "rf_diff_cases": rf_diff_cases,
        "pdn": pdn_payload,
        "thermal_mcad": thermal_dict,
        "reshape_plan": {
            "plan_hash": reshape_plan.get("plan_hash", ""),
            "items": [
                {
                    "item_id": it.get("item_id"),
                    "tier": it.get("tier"),
                    "domain": it.get("domain"),
                    "title": it.get("title"),
                    "plain_summary": it.get("plain_summary"),
                    "finding_codes": it.get("finding_codes") or [],
                    "designators": it.get("designators") or [],
                    "nets": it.get("nets") or [],
                    "execution_mode": it.get("execution_mode"),
                    "automatable": bool(it.get("automatable")),
                    "selected_by_default": bool(it.get("selected_by_default")),
                    "risk_note": it.get("risk_note") or "",
                }
                for it in (reshape_plan.get("items") or [])
            ],
        },
        "project_diff": diff_summary,
        "semantics_and_team_rules": semantics_and_team_demo,
        "firmware_pinmux": firmware_pinmux_demo,
        "wave4": wave4_demo,
    }
    html_text = _render_showcase_html(manifest, payload)
    (out_root / "showcase_index.html").write_text(html_text, encoding="utf-8", newline="\n")
    (out_root / "showcase_manifest.json").write_text(
        json.dumps(_sanitize_json_values(manifest), indent=2, ensure_ascii=False, allow_nan=False),
        encoding="utf-8",
        newline="\n",
    )
    return manifest
