"""Zero-dependency interactive HTML/SVG before-vs-after RF diagnosis & optimization report."""

from __future__ import annotations

import html
from pathlib import Path

from shapely.geometry import Polygon

from rf_pilot.eprj3.geometry import build_layer_copper_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import PcbDocument
from rf_pilot.engine.analyzer import DiagnosisReport, _reference_layer_for
from rf_pilot.engine.fixer import FixSummary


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
    gnd_poly = build_layer_copper_geometry(doc, ref_layer, "GND")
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
