"""Zero-dependency interactive HTML/SVG before-vs-after RF diagnosis & optimization report."""

from __future__ import annotations

import html
import math
from pathlib import Path
from typing import TYPE_CHECKING

from shapely.geometry import Polygon

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    build_layer_copper_geometry,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import PcbDocument
from rf_pilot.engine.analyzer import DiagnosisReport, _reference_layer_for
from rf_pilot.engine.fixer import FixSummary

if TYPE_CHECKING:
    from rf_pilot.engine.diff_pair import DiffPairDiagnosis, DiffPairFixSummary
    from rf_pilot.engine.preflight import PreflightReport


def _poly_to_svg_paths(geom: object, transform) -> list[str]:
    paths: list[str] = []
    if geom is None or getattr(geom, "is_empty", True):
        return paths
    polys = []
    if isinstance(geom, Polygon):
        polys = [geom]
    elif hasattr(geom, "geoms"):
        polys = [g for g in geom.geoms if isinstance(g, Polygon)]
    for poly in polys:
        pts = [transform(x, y) for x, y in poly.exterior.coords]
        d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts) + " Z"
        for interior in poly.interiors:
            hpts = [transform(x, y) for x, y in interior.coords]
            d += " M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in hpts) + " Z"
        paths.append(d)
    return paths


def _render_pcb_svg(
    doc: PcbDocument,
    report: DiagnosisReport,
    title: str,
    highlight_new_vias: set[tuple[float, float]] | None = None,
) -> str:
    highlight_new_vias = highlight_new_vias or set()
    all_x: list[float] = []
    all_y: list[float] = []
    for ln in list(doc.board_outline) + list(doc.lines.values()):
        all_x.extend([ln.start_x, ln.end_x])
        all_y.extend([ln.start_y, ln.end_y])
    for v in doc.vias.values():
        all_x.append(v.center_x)
        all_y.append(v.center_y)
    if not all_x:
        all_x, all_y = [0.0, 1000.0], [0.0, 800.0]

    min_x, max_x = min(all_x) - 60.0, max(all_x) + 60.0
    min_y, max_y = min(all_y) - 60.0, max(all_y) + 60.0
    w_mil = max(max_x - min_x, 100.0)
    h_mil = max(max_y - min_y, 100.0)

    svg_w, svg_h = 560.0, 390.0
    scale = min((svg_w - 36.0) / w_mil, (svg_h - 36.0) / h_mil)
    pad_x = (svg_w - w_mil * scale) / 2.0
    pad_y = (svg_h - h_mil * scale) / 2.0

    def tx(x: float, y: float) -> tuple[float, float]:
        # Flip Y so PCB coordinates render intuitively
        sx = pad_x + (x - min_x) * scale
        sy = svg_h - (pad_y + (y - min_y) * scale)
        return sx, sy

    els: list[str] = []
    # L2 reference GND plane
    rf_lines = doc.net_lines(report.net_name)
    ref_layer = _reference_layer_for(doc, rf_lines[0].layer_id) if rf_lines else 15
    gnd_poly = build_layer_any_ground_geometry(doc, ref_layer)
    for d in _poly_to_svg_paths(gnd_poly, tx):
        els.append(
            f'<path d="{d}" fill="#0f3d2e" fill-opacity="0.55" fill-rule="evenodd" '
            f'stroke="#1f6f54" stroke-width="1"/>'
        )

    # Board outline
    for ln in doc.board_outline:
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        els.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#d946ef" stroke-width="1.6"/>')

    # Keepout REGIONs
    for rg in doc.regions.values():
        rg_poly = parse_complex_polygon(rg.path)
        for d in _poly_to_svg_paths(rg_poly, tx):
            els.append(
                f'<path d="{d}" fill="url(#keepoutHatch)" stroke="#f59e0b" stroke-width="1.5" stroke-dasharray="4 3"/>'
            )

    # Non-RF lines (obstacles)
    for ln in doc.lines.values():
        if ln.net_name == report.net_name:
            continue
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        sw = max(ln.width * scale, 1.5)
        color = "#3b82f6" if ln.layer_id != 1 else "#64748b"
        els.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{sw:.1f}" stroke-linecap="round" opacity="0.85"/>'
        )

    # Pads
    for pad in doc.pads.values():
        cx, cy = tx(pad.center_x, pad.center_y)
        els.append(
            f'<rect x="{cx-6:.1f}" y="{cy-5:.1f}" width="12" height="10" rx="2" '
            f'fill="#eab308" stroke="#fef08a" stroke-width="0.8"/>'
        )

    # RF trace segments
    for seg in report.segments:
        x1, y1 = tx(*seg.start)
        x2, y2 = tx(*seg.end)
        sw = max(seg.width_mil * scale, 2.5)
        stroke = "#22c55e" if seg.z0_error_pct <= 5.0 else "#ef4444"
        els.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{stroke}" stroke-width="{sw:.1f}" stroke-linecap="round">'
            f"<title>{seg.line_id}: W={seg.width_mil}mil, Z0={seg.z0_ohm}Ω (err {seg.z0_error_pct}%)</title></line>"
        )
        # Highlight split segments on L2 GND
        for s0, s1 in seg.split_segments:
            sx1, sy1 = tx(*s0)
            sx2, sy2 = tx(*s1)
            els.append(
                f'<line x1="{sx1:.1f}" y1="{sy1:.1f}" x2="{sx2:.1f}" y2="{sy2:.1f}" '
                f'stroke="#f97316" stroke-width="{sw + 5:.1f}" stroke-dasharray="5 3" opacity="0.9"/>'
            )

    # Sharp corners highlight
    for c in report.corners:
        cx, cy = tx(*c.vertex)
        els.append(
            f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="9" fill="none" stroke="#facc15" stroke-width="2" stroke-dasharray="3 2"/>'
        )

    # Vias
    for v in doc.vias.values():
        cx, cy = tx(v.center_x, v.center_y)
        r_out = max(v.via_diameter / 2.0 * scale, 3.2)
        r_in = max(v.hole_diameter / 2.0 * scale, 1.4)
        is_new = any(abs(v.center_x - nx) < 0.2 and abs(v.center_y - ny) < 0.2 for nx, ny in highlight_new_vias)
        ring = "#38bdf8" if is_new else ("#a3e635" if v.is_stitching else "#cbd5e1")
        els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out:.1f}" fill="{ring}" stroke="#0f172a" stroke-width="0.6"/>')
        els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_in:.1f}" fill="#0f172a"/>')

    # Component labels
    for comp in doc.components.values():
        cx, cy = tx(comp.x, comp.y)
        label = html.escape(comp.designator or comp.id[:6])
        els.append(
            f'<text x="{cx:.1f}" y="{cy - 10:.1f}" fill="#e2e8f0" font-size="11" font-weight="600" '
            f'text-anchor="middle">{label}</text>'
        )

    return f"""
    <div class="svg-card">
      <div class="svg-title">{html.escape(title)}</div>
      <svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" class="pcb-svg">
        <defs>
          <pattern id="keepoutHatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
            <line x1="0" y1="0" x2="0" y2="8" stroke="#f59e0b" stroke-width="1.5" opacity="0.55"/>
          </pattern>
        </defs>
        <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
        {''.join(els)}
      </svg>
    </div>
    """


def _render_impedance_chart(before: DiagnosisReport, after: DiagnosisReport) -> str:
    w, h = 1140.0, 210.0
    pad_l, pad_r, pad_t, pad_b = 58.0, 24.0, 22.0, 34.0
    plot_w = w - pad_l - pad_r
    plot_h = h - pad_t - pad_b

    z_min, z_max = 30.0, 100.0
    target = before.target_z0_ohm

    def y_of(z: float) -> float:
        zc = max(z_min, min(z_max, z))
        return pad_t + plot_h * (1.0 - (zc - z_min) / (z_max - z_min))

    def build_step_points(rep: DiagnosisReport) -> str:
        total = max(rep.total_rf_length_mil, 1.0)
        pts = []
        acc = 0.0
        for seg in rep.segments:
            x0 = pad_l + (acc / total) * plot_w
            acc += seg.length_mil
            x1 = pad_l + (acc / total) * plot_w
            y = y_of(seg.z0_ohm)
            pts.append(f"{x0:.1f},{y:.1f}")
            pts.append(f"{x1:.1f},{y:.1f}")
        return " ".join(pts)

    y_hi = y_of(target * 1.05)
    y_lo = y_of(target * 0.95)
    y_mid = y_of(target)

    grid_lines = []
    for zv in (40, 50, 60, 70, 80, 90):
        yy = y_of(zv)
        grid_lines.append(
            f'<line x1="{pad_l}" y1="{yy:.1f}" x2="{w - pad_r}" y2="{yy:.1f}" stroke="#1e293b" stroke-width="1"/>'
            f'<text x="{pad_l - 8}" y="{yy + 4:.1f}" fill="#94a3b8" font-size="11" text-anchor="end">{zv}Ω</text>'
        )

    return f"""
    <svg viewBox="0 0 {w:.0f} {h:.0f}" class="chart-svg">
      <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
      {''.join(grid_lines)}
      <rect x="{pad_l}" y="{y_hi:.1f}" width="{plot_w}" height="{y_lo - y_hi:.1f}" fill="#22c55e" opacity="0.16"/>
      <line x1="{pad_l}" y1="{y_mid:.1f}" x2="{w - pad_r}" y2="{y_mid:.1f}" stroke="#22c55e" stroke-dasharray="4 4" opacity="0.6"/>
      <polyline fill="none" stroke="#ef4444" stroke-width="2.5" stroke-dasharray="6 4" points="{build_step_points(before)}"/>
      <polyline fill="none" stroke="#22c55e" stroke-width="3" points="{build_step_points(after)}"/>
      <text x="{pad_l + 8}" y="{pad_t + 14}" fill="#ef4444" font-size="12">--- 优化前平均 Z0 = {before.avg_z0_ohm:.1f}Ω (最大误差 {before.max_z0_error_pct:.1f}%)</text>
      <text x="{pad_l + 330}" y="{pad_t + 14}" fill="#22c55e" font-size="12">━━ 优化后平均 Z0 = {after.avg_z0_ohm:.1f}Ω (最大误差 {after.max_z0_error_pct:.1f}%)</text>
      <text x="{w - pad_r - 6}" y="{y_mid - 4:.1f}" fill="#86efac" font-size="11" text-anchor="end">目标 50Ω ±5% 容差带</text>
      <text x="{w / 2:.0f}" y="{h - 8}" fill="#94a3b8" font-size="11" text-anchor="middle">沿射频传输线归一化位置 (0% → 100%, 总长 {after.total_rf_length_mil:.1f} mil)</text>
    </svg>
    """


def generate_html_report(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    summary: FixSummary,
    output_html_path: str | Path,
) -> Path:
    b = summary.before
    a = summary.after
    out_path = Path(output_html_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    def badge(ok: bool) -> str:
        return '<span class="pass">PASS</span>' if ok else '<span class="fail">FAIL</span>'

    rows = [
        ("目标阻抗偏差 (<= 5%)", f"{b.avg_z0_ohm:.1f}Ω (±{b.max_z0_error_pct:.1f}%)", f"{a.avg_z0_ohm:.1f}Ω (±{a.max_z0_error_pct:.1f}%)", badge(a.max_z0_error_pct <= b.z0_tolerance_pct)),
        ("90° 锐角拐弯数 (= 0)", f"{b.sharp_corner_count} 处", f"{a.sharp_corner_count} 处", badge(a.sharp_corner_count == 0)),
        ("GND 缝合过孔覆盖率 (>= 90%)", f"{b.stitching_coverage_pct:.1f}% ({b.stitching_via_count} 颗)", f"{a.stitching_coverage_pct:.1f}% ({a.stitching_via_count} 颗)", badge(a.stitching_coverage_pct >= 90.0)),
        ("天线净空 REGION 保护", "缺失" if not b.has_antenna_keepout else "已配置", "已自动写入 PROHIBIT" if a.has_antenna_keepout else "缺失", badge(a.has_antenna_keepout)),
        ("参考地平面覆盖率", f"{b.ref_gnd_coverage_pct:.1f}% ({b.split_count} 处跨分割)", f"{a.ref_gnd_coverage_pct:.1f}% ({a.split_count} 处跨分割)", badge(a.split_count == 0)),
        ("3W/3H 邻近串扰告警", f"{b.crosstalk_violation_count} 处", f"{a.crosstalk_violation_count} 处", badge(a.crosstalk_violation_count == 0)),
        ("悬空枝节 (Stub) / 缺回流地孔", f"Stub={b.stub_count} / 缺回流={b.missing_return_via_count}", f"Stub={a.stub_count} / 缺回流={a.missing_return_via_count}", badge(a.stub_count == 0 and a.missing_return_via_count == 0)),
        ("估算插损 / 电长度", f"{b.estimated_total_loss_db:.3f} dB / {b.total_electrical_length_deg:.1f}°", f"{a.estimated_total_loss_db:.3f} dB / {a.total_electrical_length_deg:.1f}°", badge(True)),
        ("几何安全自检 (Offline DRC)", "待检", f"{summary.offline_drc.violation_count} 项冲突", badge(summary.offline_drc.passed)),
        ("综合 RF 健康评分", f"{b.health_score} / 100", f"{a.health_score} / 100", badge(a.health_score >= 85)),
    ]

    table_html = "\n".join(
        f"<tr><td>{k}</td><td>{v1}</td><td><strong>{v2}</strong></td><td>{st}</td></tr>"
        for k, v1, v2, st in rows
    )
    actions_html = "\n".join(
        f"<li><code>{html.escape(act.action)}</code> — {html.escape(act.detail)}</li>"
        for act in summary.actions
    )
    defects_before_html = "\n".join(
        f'<li><span class="sev-{d.severity.lower()}">{d.severity}</span> <code>{d.code}</code>: {html.escape(d.message)}</li>'
        for d in b.defects
    )

    svg_before = _render_pcb_svg(before_doc, b, f"优化前 (Health {b.health_score}/100)")
    svg_after = _render_pcb_svg(
        after_doc,
        a,
        f"优化后 (Health {a.health_score}/100, +{len(summary.added_via_coords)} 颗缝合孔)",
        highlight_new_vias=set(summary.added_via_coords),
    )
    chart_svg = _render_impedance_chart(b, a)

    doc_html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 电磁感知诊断与调优报告 - {html.escape(b.project_name)}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1200px; margin: 0 auto; }}
  h1 {{ margin: 0 0 6px 0; font-size: 24px; color: #38bdf8; }}
  .meta {{ color: #94a3b8; font-size: 13px; margin-bottom: 20px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 18px; }}
  .svg-card, .card {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 12px; padding: 14px; margin-bottom: 18px; }}
  .svg-title {{ font-weight: 600; margin-bottom: 8px; color: #f8fafc; }}
  .pcb-svg, .chart-svg {{ width: 100%; height: auto; display: block; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 14px; }}
  th, td {{ padding: 10px 12px; border-bottom: 1px solid #1e293b; text-align: left; }}
  th {{ color: #94a3b8; font-weight: 600; }}
  .pass {{ background: #14532d; color: #86efac; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .fail {{ background: #7f1d1d; color: #fca5a5; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .sev-critical {{ color: #f87171; font-weight: 700; }}
  .sev-warning {{ color: #facc15; font-weight: 700; }}
  code {{ background: #1e293b; padding: 1px 6px; border-radius: 4px; color: #7dd3fc; }}
  ul {{ margin: 8px 0 0 18px; line-height: 1.7; font-size: 13px; }}
  .legend {{ font-size: 12px; color: #94a3b8; margin-top: 6px; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot for EasyEDA — 射频电磁感知诊断与自动调优报告</h1>
  <div class="meta">
    工程：<code>{html.escape(b.project_name)}</code> ｜ 目标网络：<code>{html.escape(b.net_name)}</code> ｜
    工作频率：<code>{b.freq_ghz} GHz</code> ｜ 叠层：<code>{html.escape(b.stackup_name)}</code> ｜
    推荐 50Ω 线宽：<code>{b.recommended_width_mil} mil ({b.recommended_width_mm} mm, {b.recommended_mode.upper()})</code>
  </div>

  <div class="grid2">
    {svg_before}
    {svg_after}
  </div>
  <div class="legend">图例：绿线=达标 50Ω±5% 射频线 ｜ 红线=阻抗失配射频线 ｜ 橙色虚线=L2 参考地跨分割区 ｜ 青色环=自动新增 viaType=1 GND 缝合过孔 ｜ 黄色斜纹=天线禁铺铜 REGION ｜ 蓝/灰线=异网避让障碍物</div>

  <div class="card" style="margin-top:16px;">
    <div class="svg-title">沿线特性阻抗剖面对比 Z0(x)</div>
    {chart_svg}
  </div>

  <div class="card">
    <div class="svg-title">量化目标验收表 (Before → After)</div>
    <table>
      <thead><tr><th>验收指标</th><th>优化前</th><th>优化后</th><th>判定</th></tr></thead>
      <tbody>{table_html}</tbody>
    </table>
  </div>

  <div class="grid2">
    <div class="card">
      <div class="svg-title">原始检出缺陷 ({len(b.defects)} 项)</div>
      <ul>{defects_before_html}</ul>
    </div>
    <div class="card">
      <div class="svg-title">已执行的确定性安全修复动作 ({len(summary.actions)} 项)</div>
      <ul>{actions_html}</ul>
    </div>
  </div>
</div>
</body>
</html>
"""
    out_path.write_text(doc_html, encoding="utf-8")
    return out_path


def _make_pcb_viewport(doc: PcbDocument, svg_w: float, svg_h: float, margin_mil: float = 60.0):
    """Compute PCB bounding box and mil -> SVG coordinate transform `(tx, scale)`."""
    all_x: list[float] = []
    all_y: list[float] = []
    for ln in list(doc.board_outline) + list(doc.lines.values()):
        all_x.extend([ln.start_x, ln.end_x])
        all_y.extend([ln.start_y, ln.end_y])
    for arc in doc.arcs.values():
        all_x.extend([arc.start_x, arc.end_x])
        all_y.extend([arc.start_y, arc.end_y])
    for pad in doc.pads.values():
        all_x.append(pad.center_x)
        all_y.append(pad.center_y)
    for v in doc.vias.values():
        all_x.append(v.center_x)
        all_y.append(v.center_y)
    for c in doc.components.values():
        all_x.append(c.x)
        all_y.append(c.y)
    if not all_x:
        all_x, all_y = [0.0, 1000.0], [0.0, 800.0]

    min_x, max_x = min(all_x) - margin_mil, max(all_x) + margin_mil
    min_y, max_y = min(all_y) - margin_mil, max(all_y) + margin_mil
    w_mil = max(max_x - min_x, 100.0)
    h_mil = max(max_y - min_y, 100.0)

    scale = min((svg_w - 36.0) / w_mil, (svg_h - 36.0) / h_mil)
    pad_x = (svg_w - w_mil * scale) / 2.0
    pad_y = (svg_h - h_mil * scale) / 2.0

    def tx(x: float, y: float) -> tuple[float, float]:
        sx = pad_x + (x - min_x) * scale
        sy = svg_h - (pad_y + (y - min_y) * scale)
        return sx, sy

    return tx, scale


def _render_diff_pair_svg(
    doc: PcbDocument,
    diag: DiffPairDiagnosis,
    title: str,
    highlight_new_vias: set[tuple[float, float]] | None = None,
) -> str:
    highlight_new_vias = highlight_new_vias or set()
    svg_w, svg_h = 560.0, 390.0
    tx, scale = _make_pcb_viewport(doc, svg_w, svg_h)
    els: list[str] = []

    pair_lines = doc.net_lines(diag.pos_net) + doc.net_lines(diag.neg_net)
    ref_layer = _reference_layer_for(doc, pair_lines[0].layer_id) if pair_lines else 15
    gnd_poly = build_layer_any_ground_geometry(doc, ref_layer)
    for d in _poly_to_svg_paths(gnd_poly, tx):
        els.append(
            f'<path d="{d}" fill="#0f3d2e" fill-opacity="0.55" fill-rule="evenodd" '
            f'stroke="#1f6f54" stroke-width="1"/>'
        )

    for ln in doc.board_outline:
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        els.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#d946ef" stroke-width="1.6"/>')

    pair_nets = {diag.pos_net, diag.neg_net}
    for ln in doc.lines.values():
        if ln.net_name in pair_nets:
            continue
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        sw = max(ln.width * scale, 1.4)
        color = "#3b82f6" if ln.layer_id != 1 else "#64748b"
        els.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{sw:.1f}" stroke-linecap="round" opacity="0.8"/>'
        )

    for pad in doc.pads.values():
        cx, cy = tx(pad.center_x, pad.center_y)
        els.append(
            f'<rect x="{cx-5:.1f}" y="{cy-4:.1f}" width="10" height="8" rx="2" '
            f'fill="#eab308" stroke="#fef08a" stroke-width="0.7"/>'
        )

    z_ok = diag.z_diff_error_pct <= diag.zdiff_tolerance_pct
    pos_color = "#06b6d4" if z_ok else "#ef4444"
    neg_color = "#22c55e" if z_ok else "#fb923c"

    for net_name, stroke in ((diag.pos_net, pos_color), (diag.neg_net, neg_color)):
        for ln in doc.net_lines(net_name):
            x1, y1 = tx(ln.start_x, ln.start_y)
            x2, y2 = tx(ln.end_x, ln.end_y)
            sw = max(ln.width * scale, 2.6)
            dash = ' stroke-dasharray="5 3"' if ln.layer_id != 1 else ""
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="{stroke}" stroke-width="{sw:.1f}" stroke-linecap="round"{dash}>'
                f"<title>{html.escape(net_name)} ({ln.id}): L{ln.layer_id}, W={ln.width:.2f}mil, Zdiff={diag.z_diff_ohm:.1f}Ω</title></line>"
            )
        for arc in doc.net_arcs(net_name):
            ls = arc_to_linestring(arc)
            pts = " ".join(f"{tx(px, py)[0]:.1f},{tx(px, py)[1]:.1f}" for px, py in ls.coords)
            sw = max(arc.width * scale, 2.6)
            els.append(
                f'<polyline fill="none" stroke="{stroke}" stroke-width="{sw:.1f}" stroke-linecap="round" points="{pts}">'
                f"<title>{html.escape(net_name)} ARC ({arc.id}): W={arc.width:.2f}mil</title></polyline>"
            )

    # Highlight defect markers (missing return vias, reference splits, sharp corners)
    for d in diag.defects:
        if d.location_mil is None:
            continue
        dx, dy = tx(*d.location_mil)
        ring_color = "#ef4444" if d.severity == "CRITICAL" else "#facc15"
        els.append(
            f'<circle cx="{dx:.1f}" cy="{dy:.1f}" r="11" fill="none" stroke="{ring_color}" '
            f'stroke-width="2" stroke-dasharray="3 2">'
            f"<title>{html.escape(d.code)}: {html.escape(d.message)}</title></circle>"
        )

    for v in doc.vias.values():
        cx, cy = tx(v.center_x, v.center_y)
        r_out = max(v.via_diameter / 2.0 * scale, 3.2)
        r_in = max(v.hole_diameter / 2.0 * scale, 1.4)
        is_new = any(abs(v.center_x - nx) < 0.25 and abs(v.center_y - ny) < 0.25 for nx, ny in highlight_new_vias)
        if is_new:
            els.append(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out + 4.5:.1f}" fill="none" '
                f'stroke="#38bdf8" stroke-width="1.8" opacity="0.9"/>'
            )
        ring = "#38bdf8" if is_new else ("#f472b6" if v.net_name in pair_nets else "#a3e635" if v.is_stitching else "#cbd5e1")
        els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out:.1f}" fill="{ring}" stroke="#0f172a" stroke-width="0.6"/>')
        els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_in:.1f}" fill="#0f172a"/>')

    for comp in doc.components.values():
        cx, cy = tx(comp.x, comp.y)
        label = html.escape(comp.designator or comp.id[:6])
        els.append(
            f'<text x="{cx:.1f}" y="{cy - 10:.1f}" fill="#e2e8f0" font-size="11" font-weight="600" '
            f'text-anchor="middle">{label}</text>'
        )

    return f"""
    <div class="svg-card">
      <div class="svg-title">{html.escape(title)}</div>
      <svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" class="pcb-svg">
        <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
        {''.join(els)}
      </svg>
    </div>
    """


def _render_diff_impedance_chart(before: DiffPairDiagnosis, after: DiffPairDiagnosis) -> str:
    w, h = 1140.0, 195.0
    pad_l, pad_r, pad_t, pad_b = 64.0, 32.0, 26.0, 34.0
    plot_w = w - pad_l - pad_r
    plot_h = h - pad_t - pad_b
    target = before.target_zdiff_ohm
    z_min = max(40.0, min(target * 0.65, before.z_diff_ohm * 0.85, after.z_diff_ohm * 0.85))
    z_max = max(target * 1.45, before.z_diff_ohm * 1.1, after.z_diff_ohm * 1.1, 130.0)

    def x_of(z: float) -> float:
        zc = max(z_min, min(z_max, z))
        return pad_l + plot_w * ((zc - z_min) / max(z_max - z_min, 1.0))

    tol = before.zdiff_tolerance_pct / 100.0
    x_lo = x_of(target * (1.0 - tol))
    x_hi = x_of(target * (1.0 + tol))
    x_mid = x_of(target)
    xb = x_of(before.z_diff_ohm)
    xa = x_of(after.z_diff_ohm)

    ticks = []
    step = 15 if (z_max - z_min) > 80 else 10
    zv = int(math.ceil(z_min / step) * step)
    while zv <= int(z_max):
        xx = x_of(float(zv))
        ticks.append(
            f'<line x1="{xx:.1f}" y1="{pad_t}" x2="{xx:.1f}" y2="{h - pad_b}" stroke="#1e293b" stroke-width="1"/>'
            f'<text x="{xx:.1f}" y="{h - 12}" fill="#94a3b8" font-size="11" text-anchor="middle">{zv}Ω</text>'
        )
        zv += step

    return f"""
    <svg viewBox="0 0 {w:.0f} {h:.0f}" class="chart-svg">
      <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
      {''.join(ticks)}
      <rect x="{x_lo:.1f}" y="{pad_t}" width="{max(x_hi - x_lo, 2.0):.1f}" height="{plot_h:.1f}" fill="#22c55e" opacity="0.16"/>
      <line x1="{x_mid:.1f}" y1="{pad_t}" x2="{x_mid:.1f}" y2="{h - pad_b}" stroke="#22c55e" stroke-dasharray="4 4" stroke-width="1.5"/>
      <text x="{x_mid:.1f}" y="{pad_t - 7}" fill="#86efac" font-size="11" text-anchor="middle">目标 {target:.0f}Ω ±{before.zdiff_tolerance_pct:.0f}%</text>
      <rect x="{pad_l}" y="{pad_t + 22:.1f}" width="{max(xb - pad_l, 4.0):.1f}" height="28" rx="5" fill="#ef4444" opacity="0.88"/>
      <text x="{min(xb + 10.0, w - 180.0):.1f}" y="{pad_t + 41:.1f}" fill="#fca5a5" font-size="12" font-weight="600">优化前 Zdiff = {before.z_diff_ohm:.2f}Ω (W={before.avg_width_mil:.2f} / S={before.avg_spacing_mil:.2f} mil)</text>
      <rect x="{pad_l}" y="{pad_t + 76:.1f}" width="{max(xa - pad_l, 4.0):.1f}" height="28" rx="5" fill="#22c55e" opacity="0.92"/>
      <text x="{min(xa + 10.0, w - 180.0):.1f}" y="{pad_t + 95:.1f}" fill="#86efac" font-size="12" font-weight="600">优化后 Zdiff = {after.z_diff_ohm:.2f}Ω (W={after.avg_width_mil:.2f} / S={after.avg_spacing_mil:.2f} mil)</text>
    </svg>
    """


def generate_diff_pair_html_report(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    summary: DiffPairFixSummary,
    output_html_path: str | Path,
) -> Path:
    """Generate single-file interactive SVG Before-vs-After report.html for high-speed differential pairs."""
    b = summary.before
    a = summary.after
    out_path = Path(output_html_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    def badge(ok: bool) -> str:
        return '<span class="pass">PASS</span>' if ok else '<span class="fail">FAIL</span>'

    rows = [
        (
            f"差分特性阻抗 Zdiff ({b.target_zdiff_ohm:.0f}Ω ±{b.zdiff_tolerance_pct:.0f}%)",
            f"{b.z_diff_ohm:.2f}Ω (偏差 {b.z_diff_error_pct:.1f}%)",
            f"{a.z_diff_ohm:.2f}Ω (偏差 {a.z_diff_error_pct:.1f}%)",
            badge(a.z_diff_error_pct <= a.zdiff_tolerance_pct),
        ),
        (
            "奇模 / 偶模阻抗 (Z0o / Z0e)",
            f"{b.z0_odd_ohm:.1f}Ω / {b.z0_even_ohm:.1f}Ω",
            f"{a.z0_odd_ohm:.1f}Ω / {a.z0_even_ohm:.1f}Ω",
            badge(True),
        ),
        (
            "线宽 W / 边缘间距 S / 中心距 P",
            f"W={b.avg_width_mil:.2f}, S={b.avg_spacing_mil:.2f}, P={b.center_pitch_mil:.2f} mil",
            f"W={a.avg_width_mil:.2f}, S={a.avg_spacing_mil:.2f}, P={a.center_pitch_mil:.2f} mil",
            badge(True),
        ),
        (
            "换层过孔漏伴随 GND 回流孔 (= 0)",
            f"{b.missing_return_via_count} 处缺失",
            f"{a.missing_return_via_count} 处缺失 (+{len(summary.added_return_via_coords)} 颗对称回流孔)",
            badge(a.missing_return_via_count == 0),
        ),
        (
            "P/N 等长偏斜 (Length Skew)",
            f"{b.length_skew_mil:.1f} mil ({b.length_skew_ps:.2f} ps)",
            f"{a.length_skew_mil:.1f} mil ({a.length_skew_ps:.2f} ps)",
            badge(a.length_skew_mil <= 150.0),
        ),
        (
            "参考地平面覆盖率",
            f"{b.ref_gnd_coverage_pct:.1f}% ({b.split_count} 处跨分割)",
            f"{a.ref_gnd_coverage_pct:.1f}% ({a.split_count} 处跨分割)",
            badge(a.split_count == 0),
        ),
        (
            "90° 锐角拐弯数",
            f"{b.sharp_corner_count} 处",
            f"{a.sharp_corner_count} 处",
            badge(a.sharp_corner_count == 0),
        ),
        (
            "几何安全自检 (Offline DRC)",
            "待检",
            f"{summary.offline_drc.violation_count} 项冲突",
            badge(summary.offline_drc.passed),
        ),
        (
            "综合差分健康评分",
            f"{b.health_score} / 100",
            f"{a.health_score} / 100",
            badge(a.health_score >= 85),
        ),
    ]

    table_html = "\n".join(
        f"<tr><td>{k}</td><td>{v1}</td><td><strong>{v2}</strong></td><td>{st}</td></tr>"
        for k, v1, v2, st in rows
    )
    actions_html = "\n".join(
        f"<li><code>{html.escape(act.action)}</code> — {html.escape(act.detail)}</li>"
        for act in summary.actions
    ) or "<li>无需改动（原始差分走线已满足目标指标）</li>"
    defects_before_html = "\n".join(
        f'<li><span class="sev-{d.severity.lower()}">{d.severity}</span> <code>{d.code}</code>: {html.escape(d.message)}</li>'
        for d in b.defects
    ) or "<li>未检出差分缺陷</li>"

    svg_before = _render_diff_pair_svg(before_doc, b, f"优化前 (Score {b.health_score}/100, Zdiff={b.z_diff_ohm:.1f}Ω)")
    svg_after = _render_diff_pair_svg(
        after_doc,
        a,
        f"优化后 (Score {a.health_score}/100, Zdiff={a.z_diff_ohm:.1f}Ω, +{len(summary.added_return_via_coords)} 颗回流地孔)",
        highlight_new_vias=set(summary.added_return_via_coords),
    )
    chart_svg = _render_diff_impedance_chart(b, a)

    doc_html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 高速差分对诊断与调优报告 - {html.escape(b.project_name)}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1200px; margin: 0 auto; }}
  h1 {{ margin: 0 0 6px 0; font-size: 24px; color: #38bdf8; }}
  .meta {{ color: #94a3b8; font-size: 13px; margin-bottom: 20px; }}
  .grid2 {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 18px; }}
  .svg-card, .card {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 12px; padding: 14px; margin-bottom: 18px; }}
  .svg-title {{ font-weight: 600; margin-bottom: 8px; color: #f8fafc; }}
  .pcb-svg, .chart-svg {{ width: 100%; height: auto; display: block; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 14px; }}
  th, td {{ padding: 10px 12px; border-bottom: 1px solid #1e293b; text-align: left; }}
  th {{ color: #94a3b8; font-weight: 600; }}
  .pass {{ background: #14532d; color: #86efac; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .fail {{ background: #7f1d1d; color: #fca5a5; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .sev-critical {{ color: #f87171; font-weight: 700; }}
  .sev-warning {{ color: #facc15; font-weight: 700; }}
  code {{ background: #1e293b; padding: 1px 6px; border-radius: 4px; color: #7dd3fc; }}
  ul {{ margin: 8px 0 0 18px; line-height: 1.7; font-size: 13px; }}
  .legend {{ font-size: 12px; color: #94a3b8; margin-top: 6px; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot for EasyEDA — 高速差分对诊断与碰撞安全调优报告</h1>
  <div class="meta">
    工程：<code>{html.escape(b.project_name)}</code> ｜ 差分对：<code>{html.escape(b.pos_net)} / {html.escape(b.neg_net)}</code> ｜
    目标差分阻抗：<code>{b.target_zdiff_ohm}Ω</code> ｜ 叠层：<code>{html.escape(b.stackup_name)} ({html.escape(b.stackup_source)})</code> ｜
    推荐耦合线宽/间距：<code>W={b.recommended_width_mil} mil / S={b.recommended_spacing_mil} mil</code>
  </div>

  <div class="grid2">
    {svg_before}
    {svg_after}
  </div>
  <div class="legend">图例：青色/绿线=达标 P/N 耦合差分对（虚线=底层/内层换层段） ｜ 红/橙线=阻抗失配差分线 ｜ 粉色孔=差分换层信号过孔 ｜ 天蓝色双环=自动补打对称 GND 回流地过孔 ｜ 红/黄虚线圈=检出缺陷位置</div>

  <div class="card" style="margin-top:16px;">
    <div class="svg-title">耦合差分阻抗调优对比 Zdiff</div>
    {chart_svg}
  </div>

  <div class="card">
    <div class="svg-title">高速差分对量化验收表 (Before → After)</div>
    <table>
      <thead><tr><th>验收指标</th><th>优化前</th><th>优化后</th><th>判定</th></tr></thead>
      <tbody>{table_html}</tbody>
    </table>
  </div>

  <div class="grid2">
    <div class="card">
      <div class="svg-title">原始检出缺陷 ({len(b.defects)} 项)</div>
      <ul>{defects_before_html}</ul>
    </div>
    <div class="card">
      <div class="svg-title">已执行的确定性安全修复动作 ({len(summary.actions)} 项)</div>
      <ul>{actions_html}</ul>
    </div>
  </div>
</div>
</body>
</html>
"""
    out_path.write_text(doc_html, encoding="utf-8")
    return out_path


def _render_preflight_svg(doc: PcbDocument, report: PreflightReport) -> str:
    """Render full-board SVG diagnostic map with numbered hazard callout pins."""
    svg_w, svg_h = 1120.0, 520.0
    tx, scale = _make_pcb_viewport(doc, svg_w, svg_h, margin_mil=80.0)
    els: list[str] = []

    # Render copper pours on top/inner/bottom layers with subtle transparency
    for lid in doc.copper_layer_ids()[:4]:
        gnd_poly = build_layer_any_ground_geometry(doc, lid)
        fill_c = "#0f3d2e" if lid in (1, 15) else "#172554"
        for d in _poly_to_svg_paths(gnd_poly, tx):
            els.append(
                f'<path d="{d}" fill="{fill_c}" fill-opacity="0.32" fill-rule="evenodd" '
                f'stroke="#1e3a8a" stroke-width="0.6"/>'
            )

    for ln in doc.board_outline:
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        els.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#d946ef" stroke-width="1.8"/>')

    for rg in doc.regions.values():
        rg_poly = parse_complex_polygon(rg.path)
        for d in _poly_to_svg_paths(rg_poly, tx):
            els.append(
                f'<path d="{d}" fill="url(#keepoutHatchPf)" stroke="#f59e0b" stroke-width="1.4" stroke-dasharray="4 3"/>'
            )

    for ln in doc.lines.values():
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        sw = max(min(ln.width * scale, 5.0), 1.2)
        color = "#f43f5e" if ln.layer_id == 1 else ("#38bdf8" if ln.layer_id == 2 else "#a78bfa")
        els.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{sw:.1f}" stroke-linecap="round" opacity="0.65">'
            f"<title>LINE {ln.id}: net={html.escape(ln.net_name)} L{ln.layer_id}</title></line>"
        )

    for arc in doc.arcs.values():
        ls = arc_to_linestring(arc)
        pts = " ".join(f"{tx(px, py)[0]:.1f},{tx(px, py)[1]:.1f}" for px, py in ls.coords)
        sw = max(min(arc.width * scale, 5.0), 1.2)
        color = "#f43f5e" if arc.layer_id == 1 else "#38bdf8"
        els.append(
            f'<polyline fill="none" stroke="{color}" stroke-width="{sw:.1f}" opacity="0.65" points="{pts}"/>'
        )

    for pad in doc.pads.values():
        cx, cy = tx(pad.center_x, pad.center_y)
        els.append(
            f'<rect x="{cx-3.5:.1f}" y="{cy-3.0:.1f}" width="7" height="6" rx="1.5" '
            f'fill="#eab308" opacity="0.85">'
            f"<title>PAD {html.escape(pad.num)}: net={html.escape(pad.net_name)}</title></rect>"
        )

    for v in doc.vias.values():
        cx, cy = tx(v.center_x, v.center_y)
        r_out = max(min(v.via_diameter / 2.0 * scale, 4.5), 2.2)
        els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out:.1f}" fill="#94a3b8" opacity="0.8"/>')

    for comp in doc.components.values():
        cx, cy = tx(comp.x, comp.y)
        label = html.escape(comp.designator or comp.id[:6])
        els.append(
            f'<text x="{cx:.1f}" y="{cy - 6:.1f}" fill="#e2e8f0" font-size="10" font-weight="600" '
            f'text-anchor="middle" opacity="0.9">{label}</text>'
        )

    # Numbered hazard callout markers matching table indices (#1, #2, ...)
    placed_screen_pts: list[tuple[float, float]] = []
    for idx, f in enumerate(report.findings, start=1):
        loc = f.location_mil
        if loc is None and f.designators:
            comp_match = next((c for c in doc.components.values() if c.designator in f.designators), None)
            if comp_match is not None:
                loc = (comp_match.x, comp_match.y)
        if loc is None:
            continue
        sx, sy = tx(loc[0], loc[1])
        # Fan out overlapping badges so co-located findings stay readable
        dup_n = sum(1 for px, py in placed_screen_pts if math.hypot(px - sx, py - sy) < 18.0)
        placed_screen_pts.append((sx, sy))
        bx = sx + (dup_n * 16.0 if dup_n else 0.0)
        by = sy - (dup_n * 12.0 if dup_n else 0.0)

        is_crit = f.severity == "CRITICAL"
        c_fill = "#dc2626" if is_crit else ("#d97706" if f.severity == "WARNING" else "#0284c7")
        c_ring = "#fca5a5" if is_crit else ("#fde047" if f.severity == "WARNING" else "#7dd3fc")
        if dup_n:
            els.append(f'<line x1="{sx:.1f}" y1="{sy:.1f}" x2="{bx:.1f}" y2="{by:.1f}" stroke="{c_ring}" stroke-width="1.4"/>')
        els.append(
            f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="16" fill="none" stroke="{c_fill}" '
            f'stroke-width="2.2" stroke-dasharray="4 2"/>'
        )
        els.append(
            f'<g>'
            f'<circle cx="{bx:.1f}" cy="{by:.1f}" r="10.5" fill="{c_fill}" stroke="{c_ring}" stroke-width="1.6"/>'
            f'<text x="{bx:.1f}" y="{by + 3.8:.1f}" fill="#ffffff" font-size="10.5" font-weight="700" text-anchor="middle">{idx}</text>'
            f"<title>#{idx} [{f.confidence}] {html.escape(f.code)}: {html.escape(f.message)}</title>"
            f"</g>"
        )

    return f"""
    <svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" class="pcb-svg">
      <defs>
        <pattern id="keepoutHatchPf" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
          <line x1="0" y1="0" x2="0" y2="8" stroke="#f59e0b" stroke-width="1.5" opacity="0.55"/>
        </pattern>
      </defs>
      <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
      {''.join(els)}
    </svg>
    """


def generate_preflight_html_report(
    doc: PcbDocument,
    report: PreflightReport,
    output_html_path: str | Path,
) -> Path:
    """Generate single-file SVG-annotated HTML report for Pre-Flight Board Bring-Up & Fatal Routing Audit."""
    out_path = Path(output_html_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    indexed = list(enumerate(report.findings, start=1))
    confirmed = [(i, f) for i, f in indexed if f.confidence == "CONFIRMED"]
    manual = [(i, f) for i, f in indexed if f.confidence != "CONFIRMED"]

    def _render_rows(items) -> str:
        if not items:
            return '<tr><td colspan="6" style="color:#86efac;">无检出项（全部通过）</td></tr>'
        out_rows = []
        for idx, f in items:
            sev_cls = f"sev-{f.severity.lower()}"
            des_str = ", ".join(f.designators) if f.designators else "-"
            loc_str = f"({f.location_mil[0]:.0f}, {f.location_mil[1]:.0f})" if f.location_mil else "-"
            out_rows.append(
                f"<tr>"
                f"<td><strong>#{idx}</strong></td>"
                f'<td><span class="{sev_cls}">{html.escape(f.severity)}</span></td>'
                f"<td><code>{html.escape(f.code)}</code></td>"
                f"<td>{html.escape(des_str)}</td>"
                f"<td><code>{html.escape(f.net_name or '-')}</code><br/><span style='color:#64748b;font-size:11px;'>{loc_str}</span></td>"
                f"<td>{html.escape(f.message)}</td>"
                f"</tr>"
            )
        return "\n".join(out_rows)

    verdict_banner = (
        '<span class="pass" style="font-size:14px;padding:4px 12px;">BRING-UP READY (未发现致命上电/断路隐患)</span>'
        if report.bringup_ready
        else f'<span class="fail" style="font-size:14px;padding:4px 12px;">ACTION REQUIRED (检出 {report.confirmed_critical_count} 项确定致命错误 / 共 {len(report.findings)} 项提醒)</span>'
    )
    svg_map = _render_preflight_svg(doc, report)

    doc_html = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<title>RF-Pilot 上电启动与致命走线前置防呆报告 - {html.escape(report.project_name)}</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif; background: #020617; color: #e2e8f0; margin: 0; padding: 24px; }}
  .container {{ max-width: 1220px; margin: 0 auto; }}
  h1 {{ margin: 0 0 8px 0; font-size: 24px; color: #38bdf8; display: flex; align-items: center; gap: 14px; flex-wrap: wrap; }}
  .meta {{ color: #94a3b8; font-size: 13px; margin-bottom: 18px; }}
  .kpi-grid {{ display: grid; grid-template-columns: repeat(8, 1fr); gap: 8px; margin-bottom: 18px; }}
  .kpi {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 10px; padding: 12px; }}
  .kpi-label {{ color: #94a3b8; font-size: 12px; }}
  .kpi-val {{ font-size: 22px; font-weight: 700; margin-top: 4px; color: #f8fafc; }}
  .kpi-bad {{ color: #f87171; }}
  .kpi-ok {{ color: #4ade80; }}
  .card {{ background: #0f172a; border: 1px solid #1e293b; border-radius: 12px; padding: 14px; margin-bottom: 18px; }}
  .svg-title {{ font-weight: 600; margin-bottom: 10px; color: #f8fafc; font-size: 15px; }}
  .pcb-svg {{ width: 100%; height: auto; display: block; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 13.5px; }}
  th, td {{ padding: 10px 10px; border-bottom: 1px solid #1e293b; text-align: left; vertical-align: top; }}
  th {{ color: #94a3b8; font-weight: 600; }}
  .pass {{ background: #14532d; color: #86efac; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .fail {{ background: #7f1d1d; color: #fca5a5; padding: 2px 8px; border-radius: 999px; font-size: 12px; font-weight: 700; }}
  .sev-critical {{ color: #f87171; font-weight: 700; }}
  .sev-warning {{ color: #facc15; font-weight: 700; }}
  .sev-info {{ color: #38bdf8; font-weight: 700; }}
  code {{ background: #1e293b; padding: 1px 6px; border-radius: 4px; color: #7dd3fc; }}
  .legend {{ font-size: 12px; color: #94a3b8; margin-top: 8px; }}
</style>
</head>
<body>
<div class="container">
  <h1>RF-Pilot 上电启动与致命走线前置防呆报告 {verdict_banner}</h1>
  <div class="meta">
    工程：<code>{html.escape(report.project_name)}</code> ｜ 扫描网络总数：<code>{report.total_nets_checked}</code> ｜
    内嵌官方 SYMBOL 引脚表：<code>{"已解析 (高精度模式)" if report.has_embedded_symbol_pins else "未内嵌 (仅几何/位号模式)"}</code>
  </div>

  <div class="kpi-grid">
    <div class="kpi"><div class="kpi-label">铜皮断路 / 飞线</div><div class="kpi-val {'kpi-bad' if report.unrouted_net_count else 'kpi-ok'}">{report.unrouted_net_count}</div></div>
    <div class="kpi"><div class="kpi-label">电源 / LDO / 去耦</div><div class="kpi-val {'kpi-bad' if report.power_decoupling_issue_count else 'kpi-ok'}">{report.power_decoupling_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">晶振走线与净空</div><div class="kpi-val {'kpi-bad' if report.crystal_issue_count else 'kpi-ok'}">{report.crystal_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">启动 / USB / 串口</div><div class="kpi-val {'kpi-bad' if report.boot_interface_issue_count else 'kpi-ok'}">{report.boot_interface_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">模组板载天线净空</div><div class="kpi-val {'kpi-bad' if report.module_keepout_issue_count else 'kpi-ok'}">{report.module_keepout_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">PI 载流 / EMC 审计</div><div class="kpi-val {'kpi-bad' if report.pi_emc_issue_count else 'kpi-ok'}">{report.pi_emc_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">阻容感参数 R/L/C</div><div class="kpi-val {'kpi-bad' if report.rlc_value_issue_count else 'kpi-ok'}">{report.rlc_value_issue_count}</div></div>
    <div class="kpi"><div class="kpi-label">确定铁证 CRITICAL</div><div class="kpi-val {'kpi-bad' if report.confirmed_critical_count else 'kpi-ok'}">{report.confirmed_critical_count}</div></div>
  </div>

  <div class="card">
    <div class="svg-title">全板风险坐标定位图（标号 #1..#{len(report.findings)} 对应下方审查明细）</div>
    {svg_map}
    <div class="legend">图例：红底圆标=CRITICAL 高危/致命隐患 ｜ 橙黄圆标=WARNING 风险提示 ｜ 粉红线=顶层铜线 ｜ 蓝线=底层铜线 ｜ 紫线=内层铜线 ｜ 黄块=器件焊盘（鼠标悬停标号可查看详情）</div>
  </div>

  <div class="card">
    <div class="svg-title">一、程序 100% 确定查出的铁证 [CONFIRMED] ({len(confirmed)} 项)</div>
    <table>
      <thead><tr><th>标号</th><th>级别</th><th>规则代码</th><th>涉及位号</th><th>网络 / 坐标(mil)</th><th>详细工程证据与修复建议</th></tr></thead>
      <tbody>{_render_rows(confirmed)}</tbody>
    </table>
  </div>

  <div class="card">
    <div class="svg-title">二、需结合原理图人工复核的疑似风险 [NEEDS_MANUAL_CHECK] ({len(manual)} 项)</div>
    <table>
      <thead><tr><th>标号</th><th>级别</th><th>规则代码</th><th>涉及位号</th><th>网络 / 坐标(mil)</th><th>疑似原因与核对要点</th></tr></thead>
      <tbody>{_render_rows(manual)}</tbody>
    </table>
  </div>
</div>
</body>
</html>
"""
    out_path.write_text(doc_html, encoding="utf-8")
    return out_path
