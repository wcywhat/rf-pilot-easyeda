"""Component relocation & multi-net A* routing orchestrator with HTML/ECO reporting.

Split out of `engine/layout_router.py`.
"""

from __future__ import annotations

import html
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli
from ..eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    build_layer_copper_geometry,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    poly_stroke_to_geometry,
)
from ..eprj3.parser import (
    ArcPrimitive,
    ComponentPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    parse_epcb2,
)
from .fixer import _board_bounds_polygon
from .router_astar import (
    _classify_net_routing_spec,
    _collect_keepouts_for_layer,
    _component_footprint_geom,
    _component_pads,
    _connect_orphaned_gnd_pads,
    _detect_ref_gnd_layer,
    _find_orphaned_gnd_pads,
    _find_safe_placement_near,
    _is_pushable_passive,
    _line_to_live_spec,
    _resolve_epcb2_path,
    _rip_up_committed_net,
    move_component_and_clean_stale_lines,
)
from .router_diff_tune import PhysicsAwareAStarRouter


def _tessellate_arcs_to_line_specs(net_results: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Tessellate native ARC records into contiguous chord line specs for live EasyEDA canvas & SVG preview."""
    chords: list[dict[str, Any]] = []
    for nr in net_results:
        net_name = str(nr.get("net") or "")
        for a in nr.get("arcs") or ():
            ap = ArcPrimitive(
                id="live_arc",
                ticket=0,
                net_name=net_name,
                layer_id=int(a["layer"]),
                start_x=float(a["start_x"]),
                start_y=float(a["start_y"]),
                end_x=float(a["end_x"]),
                end_y=float(a["end_y"]),
                angle=float(a["angle"]),
                width=float(a["width_mil"]),
            )
            coords = list(arc_to_linestring(ap, segments=8).coords)
            for (x0, y0), (x1, y1) in zip(coords, coords[1:]):
                chords.append(
                    {
                        "net": net_name,
                        "layer": int(a["layer"]),
                        "start_x": round(float(x0), 4),
                        "start_y": round(float(y0), 4),
                        "end_x": round(float(x1), 4),
                        "end_y": round(float(y1), 4),
                        "width_mil": round(float(a["width_mil"]), 4),
                    }
                )
    return chords


def _render_layout_route_html(
    doc: PcbDocument,
    router: PhysicsAwareAStarRouter,
    before_comps: dict[str, tuple[float, float, float]],
    moves_applied: list[dict[str, Any]],
    pushed_neighbors: list[dict[str, Any]],
    net_results: list[dict[str, Any]],
    gnd_repair: dict[str, Any],
    drc_summary: dict[str, Any] | None,
    total_time_s: float,
) -> str:
    minx, miny, maxx, maxy = router.board_poly.bounds
    pad_m = 45.0
    vx0, vy0 = minx - pad_m, miny - pad_m
    vw, vh = (maxx - minx) + 2 * pad_m, (maxy - miny) + 2 * pad_m

    def _sy(y: float) -> float:
        return (miny + maxy) - y

    svg_parts: list[str] = []
    # Board outline
    b_ext = list(router.board_poly.exterior.coords)
    pts_str = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in b_ext)
    svg_parts.append(f'<polygon points="{pts_str}" fill="#0f172a" stroke="#eab308" stroke-width="4" />')

    # Solid reference GND plane (shows split moats clearly!)
    if not router.gnd_plane_geom.is_empty:
        g_polys = (
            list(router.gnd_plane_geom.geoms)
            if hasattr(router.gnd_plane_geom, "geoms")
            else [router.gnd_plane_geom]
        )
        for gp in g_polys:
            if isinstance(gp, Polygon):
                gpts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in gp.exterior.coords)
                svg_parts.append(f'<polygon points="{gpts}" fill="#14532d" fill-opacity="0.32" stroke="#22c55e" stroke-width="1.5" stroke-dasharray="8,6" />')

    # Keepout regions
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty and isinstance(gp, Polygon):
                kpts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in gp.exterior.coords)
                svg_parts.append(f'<polygon points="{kpts}" fill="#7f1d1d" fill-opacity="0.35" stroke="#ef4444" stroke-width="2" stroke-dasharray="6,4" />')

    # Existing pads
    for p in doc.pads.values():
        svg_parts.append(f'<circle cx="{p.center_x:.1f}" cy="{_sy(p.center_y):.1f}" r="11" fill="#94a3b8" fill-opacity="0.7" />')

    # Routed segments & tessellated ARCs (Bottom L2 first, then Top L1)
    all_segs = (
        [s for nr in net_results for s in nr.get("segments", [])]
        + _tessellate_arcs_to_line_specs(net_results)
        + list(gnd_repair.get("created_lines", []))
    )
    for layer_draw, color in ((2, "#38bdf8"), (1, "#f97316")):
        for s in all_segs:
            if int(s["layer"]) != layer_draw:
                continue
            svg_parts.append(
                f'<line x1="{s["start_x"]:.1f}" y1="{_sy(s["start_y"]):.1f}" '
                f'x2="{s["end_x"]:.1f}" y2="{_sy(s["end_y"]):.1f}" '
                f'stroke="{color}" stroke-width="{max(4.0, float(s["width_mil"]) * 0.75):.1f}" stroke-linecap="round" />'
            )

    # Transition & return-path vias
    for nr in net_results:
        for v in nr.get("vias", []):
            svg_parts.append(f'<circle cx="{v["x"]:.1f}" cy="{_sy(v["y"]):.1f}" r="12" fill="#facc15" stroke="#0f172a" stroke-width="3" />')
        for rv in nr.get("return_gnd_vias", []):
            svg_parts.append(f'<circle cx="{rv["x"]:.1f}" cy="{_sy(rv["y"]):.1f}" r="11" fill="#4ade80" stroke="#0f172a" stroke-width="2.5" />')
    for gv in gnd_repair.get("created_vias", []):
        svg_parts.append(f'<circle cx="{gv["x"]:.1f}" cy="{_sy(gv["y"]):.1f}" r="10" fill="#22c55e" stroke="#0f172a" stroke-width="2" />')

    # Component movement vectors (old ghost -> new location)
    for mv in list(moves_applied) + list(pushed_neighbors):
        ox, oy = mv["old_x"], mv["old_y"]
        nx, ny = mv["new_x"], mv["new_y"]
        svg_parts.append(
            f'<rect x="{ox - 24:.1f}" y="{_sy(oy) - 18:.1f}" width="48" height="36" fill="none" stroke="#94a3b8" stroke-width="2" stroke-dasharray="5,4" />'
        )
        svg_parts.append(
            f'<line x1="{ox:.1f}" y1="{_sy(oy):.1f}" x2="{nx:.1f}" y2="{_sy(ny):.1f}" stroke="#a855f7" stroke-width="3.5" stroke-dasharray="8,5" />'
        )
        svg_parts.append(
            f'<rect x="{nx - 26:.1f}" y="{_sy(ny) - 20:.1f}" width="52" height="40" fill="#a855f7" fill-opacity="0.22" stroke="#c084fc" stroke-width="3" />'
        )
        svg_parts.append(
            f'<text x="{nx:.1f}" y="{_sy(ny) - 26:.1f}" fill="#e9d5ff" font-size="24" font-family="monospace" text-anchor="middle">{html.escape(mv["designator"])}</text>'
        )

    # All component labels
    for c in doc.components.values():
        if c.designator:
            svg_parts.append(
                f'<text x="{c.x:.1f}" y="{_sy(c.y) + 6:.1f}" fill="#f8fafc" font-size="20" font-family="monospace" text-anchor="middle">{html.escape(c.designator)}</text>'
            )

    routed_ok = sum(1 for r in net_results if r["routed"])
    tot_segs = sum(len(r["segments"]) for r in net_results)
    tot_vias = sum(len(r["vias"]) for r in net_results)
    tot_ret_vias = sum(len(r.get("return_gnd_vias", [])) for r in net_results)
    drc_badge = "未执行"
    if drc_summary and drc_summary.get("ran"):
        drc_badge = (
            "PASS (0 错误)"
            if drc_summary.get("passed") and int(drc_summary.get("total_leaf_errors", 0)) == 0
            else f"FAIL ({drc_summary.get('total_leaf_errors')} 错误)"
        )

    rows_html = []
    for nr in net_results:
        badge = '<span style="color:#4ade80">ROUTED</span>' if nr.get("routed") else '<span style="color:#f87171">PARTIAL/FAIL</span>'
        rows_html.append(
            f"<tr><td>{html.escape(str(nr.get('net', '')))}</td><td>{badge}</td>"
            f"<td>{'HS/RF' if nr.get('high_speed') else 'PWR/SIG'}</td>"
            f"<td>{nr.get('width_mil', 0)} mil</td><td>{nr.get('layers_used', [])}</td>"
            f"<td>{len(nr.get('segments', []))}</td><td>{len(nr.get('vias', []))} (+{len(nr.get('return_gnd_vias', []))} GND)</td>"
            f"<td>{nr.get('gnd_coverage_pct', 0)}%</td><td>{nr.get('total_length_mil', 0)} mil</td>"
            f"<td>{float(nr.get('elapsed_s', 0.0)) * 1000:.0f} ms</td></tr>"
        )

    return f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>RF-Pilot 布局调整 + 45° 物理感知 A* 布线报告</title>
<style>
body{{background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:24px;}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin:16px 0;}}
.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:14px;}}
.card .v{{font-size:22px;font-weight:700;color:#38bdf8;margin-top:4px;}}
table{{width:100%;border-collapse:collapse;background:#0f172a;border-radius:10px;overflow:hidden;margin-top:16px;font-size:13px;}}
th,td{{padding:10px 12px;border-bottom:1px solid #1e293b;text-align:left;}}
th{{background:#1e293b;color:#cbd5e1;}}
.canvas{{background:#0b1120;border:1px solid #1e293b;border-radius:12px;padding:12px;margin:16px 0;}}
</style></head><body>
<h1>RF-Pilot 物理约束布局调整 + 45° 多层 A* 布线报告</h1>
<div class="grid">
  <div class="card"><div>移动器件 / 避让微调</div><div class="v">{len(moves_applied)} / {len(pushed_neighbors)}</div></div>
  <div class="card"><div>布通网络</div><div class="v">{routed_ok} / {len(net_results)}</div></div>
  <div class="card"><div>45° 走线段 / 换层孔</div><div class="v">{tot_segs} / {tot_vias}</div></div>
  <div class="card"><div>高速回流地孔 / 补地孔</div><div class="v">{tot_ret_vias} / {len(gnd_repair.get('created_vias', []))}</div></div>
  <div class="card"><div>总布线耗时</div><div class="v">{total_time_s * 1000:.0f} ms</div></div>
  <div class="card"><div>嘉立创原生 DRC</div><div class="v">{html.escape(drc_badge)}</div></div>
</div>
<div class="canvas">
  <div style="font-size:12px;color:#94a3b8;margin-bottom:8px;">
    图例：<span style="color:#f97316">■ Top L1 走线</span> &nbsp;
    <span style="color:#38bdf8">■ Bottom L2 走线</span> &nbsp;
    <span style="color:#facc15">● 换层过孔</span> &nbsp;
    <span style="color:#4ade80">● 高速回流/接地过孔</span> &nbsp;
    <span style="color:#c084fc">□ 器件新位置 (虚线为旧位)</span> &nbsp;
    <span style="color:#22c55e">■ 参考地平面 (缺口即跨分割区)</span> &nbsp;
    <span style="color:#ef4444">■ 禁布区</span>
  </div>
  <svg viewBox="{vx0:.1f} {vy0:.1f} {vw:.1f} {vh:.1f}" style="width:100%;max-height:540px;">{''.join(svg_parts)}</svg>
</div>
<table><thead><tr><th>网络</th><th>状态</th><th>类型</th><th>线宽</th><th>层</th><th>段数</th><th>过孔</th><th>参考地覆盖</th><th>总长</th><th>耗时</th></tr></thead>
<tbody>{''.join(rows_html)}</tbody></table>
</body></html>"""


def _render_layout_route_eco(
    moves_applied: list[dict[str, Any]],
    pushed_neighbors: list[dict[str, Any]],
    net_results: list[dict[str, Any]],
    gnd_repair: dict[str, Any],
    ripup_events: list[dict[str, Any]],
    congestion_pushes: list[dict[str, Any]],
    drc_summary: dict[str, Any] | None,
) -> str:
    lines = ["# RF-Pilot Layout Adjustment & Physics-Aware 45° Routing ECO", ""]
    lines.append("## 1. 器件布局调整记录")
    if not moves_applied and not pushed_neighbors:
        lines.append("- 无器件移动（纯重布线模式）。")
    for mv in moves_applied:
        lines.append(
            f"- **{mv['designator']}**: `({mv['old_x']}, {mv['old_y']}, {mv['old_angle']}°)` → "
            f"`({mv['new_x']}, {mv['new_y']}, {mv['new_angle']}°)`（清理旧线段 {len(mv['deleted_lines'])} 条）"
        )
    for pn in pushed_neighbors:
        lines.append(
            f"- **[自动避让邻居] {pn['designator']}**: `({pn['old_x']}, {pn['old_y']})` → "
            f"`({pn['new_x']}, {pn['new_y']})`（原因：{pn.get('reason', '为目标器件腾出空间')}）"
        )
    for cp in congestion_pushes:
        lines.append(
            f"- **[拥塞自愈避让] {cp['designator']}**: `({cp['old_x']}, {cp['old_y']})` → "
            f"`({cp['new_x']}, {cp['new_y']})`（为受阻网络 `{cp['for_net']}` 腾出走线通道）"
        )

    lines.extend(["", "## 2. 45° 物理感知多线程/多层 A* 重布线结果"])
    for nr in net_results:
        status = "ROUTED" if nr["routed"] else "PARTIAL/FAILED"
        lines.append(
            f"- **{nr['net']}** (`{status}`): 线宽 `{nr['width_mil']} mil`, 层 `{nr['layers_used']}`, "
            f"45° 线段 `{len(nr['segments'])}`, 换层过孔 `{len(nr['vias'])}`, "
            f"伴随回流地孔 `{len(nr.get('return_gnd_vias', []))}`, 参考地覆盖 `{nr['gnd_coverage_pct']}%`, "
            f"长度 `{nr['total_length_mil']} mil`, 耗时 `{nr['elapsed_s'] * 1000:.0f} ms`"
        )
    if ripup_events:
        lines.extend(["", "## 3. Rip-up & Reroute（拆线重布）记录"])
        for ev in ripup_events:
            lines.append(
                f"- 受阻网络 `{ev['blocked_net']}` 拆除了阻挡网络 `{ev['ripped_nets']}` 后重试 → "
                f"`{'成功全部布通' if ev['resolved'] else '部分回退'}`"
            )

    lines.extend(["", "## 4. 孤立 GND 焊盘自动接地闭环"])
    if gnd_repair["reconnected"]:
        for rc in gnd_repair["reconnected"]:
            lines.append(f"- **{rc['designator']} Pin {rc['pad_num']}**: 通过 `{rc['method']}` 自动接入参考地平面。")
    else:
        lines.append("- 无需额外补打地过孔（所有 GND 焊盘均已连通）。")
    if gnd_repair["unconnected"]:
        for uc in gnd_repair["unconnected"]:
            lines.append(f"- **[需人工复核] {uc['designator']} Pin {uc['pad_num']}** @ `{uc['xy']}`：周围无安全空位打地过孔。")

    if drc_summary:
        lines.extend(["", "## 5. 官方嘉立创EDA 验签"])
        lines.append(
            f"- `format_validate`: `{drc_summary.get('format_validate_ok')}` "
            f"(errors={drc_summary.get('format_errors', 0)}, warnings={drc_summary.get('format_warnings', 0)})"
        )
        if drc_summary.get("ran"):
            lines.append(
                f"- 原生 `eda.pcb_Drc.check`: `passed={drc_summary.get('passed')}`, "
                f"`clearance={drc_summary.get('clearance_error_count', 0)}`, "
                f"`total_leaf_errors={drc_summary.get('total_leaf_errors', 0)}`, "
                f"`by_category={drc_summary.get('by_category', {})}`"
            )
    return "\n".join(lines) + "\n"


def _prune_orphaned_signal_vias(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    target_nets_upper: set[str],
) -> list[str]:
    """Delete unlocked non-GND transition vias left floating (zero pad connectivity) after net rip-up/reroute."""
    deleted: list[str] = []
    if not target_nets_upper:
        return deleted
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    for net_u in sorted(target_nets_upper):
        if not net_u or is_ground_net_name(net_u):
            continue
        vias = [v for v in list(doc.vias.values()) if v.net_name.strip().upper() == net_u]
        if not any(not v.locked for v in vias):
            continue
        pads = [p for p in doc.pads.values() if p.net_name.strip().upper() == net_u]
        lines = [l for l in doc.lines.values() if l.layer_id in cu_layers and l.net_name.strip().upper() == net_u]
        arcs = [a for a in doc.arcs.values() if a.layer_id in cu_layers and a.net_name.strip().upper() == net_u]
        area_layers = {
            pr.layer_id for pr in doc.pours.values() if pr.layer_id in cu_layers and pr.net_name.strip().upper() == net_u
        } | {
            fl.layer_id for fl in doc.fills.values()
            if fl.layer_id in cu_layers and fl.fill_style in (0, 1, 2) and fl.net_name.strip().upper() == net_u
        }
        cu_area_nodes: list[tuple[str, Any, Any, set[int]]] = []
        for lid in sorted(area_layers):
            cg = build_layer_copper_geometry(doc, lid, net_u)
            if not cg.is_empty:
                for part in (list(cg.geoms) if hasattr(cg, "geoms") else [cg]):
                    if not part.is_empty:
                        cu_area_nodes.append(("C", None, part, {lid}))
        for rec in doc.compacted_records.values():
            if rec.rec_type == "POLY" and isinstance(rec.data, dict):
                lid = int(rec.data.get("layerId", 0) or 0)
                if lid in cu_layers and str(rec.data.get("netName") or "").strip().upper() == net_u:
                    pg = poly_stroke_to_geometry(list(rec.data.get("path") or []), width_mil=float(rec.data.get("width") or 6.0))
                    if pg is not None and not pg.is_empty:
                        for part in (list(pg.geoms) if hasattr(pg, "geoms") else [pg]):
                            if not part.is_empty:
                                cu_area_nodes.append(("C", None, part, {lid}))
        nodes: list[tuple[str, Any, Any, set[int]]] = (
            [("P", p, pad_to_geometry(p), cu_layers if p.layer_id == 12 else {p.layer_id}) for p in pads]
            + [("L", l, line_to_geometry(l), {l.layer_id}) for l in lines]
            + [("A", a, arc_to_geometry(a), {a.layer_id}) for a in arcs]
            + cu_area_nodes
            + [("V", v, Point(v.center_x, v.center_y).buffer(max(v.via_diameter, 10.0) * 0.5), cu_layers) for v in vias]
        )
        bboxes = [nd[2].bounds for nd in nodes]
        parent = list(range(len(nodes)))

        def _find(i: int) -> int:
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for i in range(len(nodes)):
            gi, li, bi = nodes[i][2], nodes[i][3], bboxes[i]
            for j in range(i + 1, len(nodes)):
                if not (li & nodes[j][3]):
                    continue
                bj = bboxes[j]
                if bi[2] + 1.0 < bj[0] or bj[2] + 1.0 < bi[0] or bi[3] + 1.0 < bj[1] or bj[3] + 1.0 < bi[1]:
                    continue
                if gi.distance(nodes[j][2]) <= 1.0:
                    ri, rj = _find(i), _find(j)
                    if ri != rj:
                        parent[ri] = rj

        pad_roots = {_find(idx) for idx, nd in enumerate(nodes) if nd[0] == "P"}
        for idx, nd in enumerate(nodes):
            if nd[0] == "V" and (not nd[1].locked) and _find(idx) not in pad_roots:
                v = nd[1]
                patcher.delete_via(v.id)
                doc.vias.pop(v.id, None)
                deleted.append(v.id)
    return deleted


def relocate_and_route_pcb(
    project_or_epcb2: str | Path,
    *,
    component_moves: list[dict[str, Any]] | None = None,
    reroute_nets: list[str] | None = None,
    net_rules: dict[str, dict[str, Any]] | None = None,
    locked_designators: list[str] | None = None,
    grid_mil: float | None = None,
    routing_layers: tuple[int, ...] | list[int] | str = (1, 2),
    ref_gnd_layer: int | None = None,
    min_clearance_mil: float = 7.0,
    roi_bbox: tuple[float, float, float, float] | list[float] | None = None,
    auto_lock_core_zones: bool = False,
    lock_mechanical_anchors: bool = True,
    explicit_anchors: list[str] | None = None,
    enable_ripup_and_reroute: bool = True,
    enable_congestion_push: bool = True,
    add_hs_return_gnd_vias: bool = True,
    auto_relocate_misplaced_decaps: bool = False,
    output_dir: str | Path | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
    save_live_after: bool = False,
    corner_style: str = "45",
    declarative_plan: dict[str, Any] | None = None,
    routing_strategy: str = "auto",
    freerouting_cmd: list[str] | None = None,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
) -> dict[str, Any]:
    """Execute (or dry-run preview) constraint-aware PCB layout relocation + custom 45° multi-layer A* routing.

    v4.5 dual track: `declarative_plan` switches to the physics-gated declarative local sketch lane
    (`declarative_sketch.execute_declarative_plan`); `corner_style="arc"` smooths routed corners into native V3 ARCs.

    Safety contract:
    - When `confirmed=False` (default): runs full physics placement & routing simulation purely in memory,
      writes ZERO files and makes ZERO live EasyEDA edits, and returns `status="CONFIRMATION_REQUIRED"`
      with full preview metrics so the engineer can review before committing.
    - When `confirmed=True`: writes patched `.eprj3` project to `output_dir`, emits `report_layout_route.html`
      and `ECO.md`, and optionally runs official `lceda-pro` format validate + native DRC or live canvas sync.
    """
    if declarative_plan:
        from .declarative_sketch import execute_declarative_plan

        epcb2_decl, _ = _resolve_epcb2_path(project_or_epcb2)
        if output_dir:
            eff_out: Path = Path(output_dir)
        else:
            base_parent = epcb2_decl.parent.parent if epcb2_decl.parent.name.lower() == "pcb" else epcb2_decl.parent
            eff_out = base_parent / "output" / "layout_route"
        return execute_declarative_plan(project_or_epcb2, declarative_plan, output_dir=eff_out, confirmed=confirmed)

    epcb2_path, _ = _resolve_epcb2_path(project_or_epcb2)
    doc = parse_epcb2(epcb2_path)
    patcher = SafeEpcb2Patcher(doc)

    locked_set = {d.strip().upper() for d in (locked_designators or []) if d and d.strip()}
    for c in doc.components.values():
        if bool(c.raw.get("locked")) and c.designator:
            locked_set.add(c.designator.upper())

    mech_anchor_set: set[str] = set()
    if lock_mechanical_anchors:
        from .thermal_mcad import detect_mechanical_anchors

        explicit_unlocked_anchors = {
            str(m.get("designator") or "").strip().upper()
            for m in (component_moves or [])
            if isinstance(m, dict) and bool(m.get("allow_move_mechanical_anchor"))
        }
        mech_anchor_set = {
            a.designator.strip().upper()
            for a in detect_mechanical_anchors(doc, explicit_anchors=explicit_anchors)
            if a.designator and a.designator.strip().upper() not in explicit_unlocked_anchors
        }
        locked_set |= mech_anchor_set

    locked_zone_polys: list[Polygon] = []
    locked_zones_meta: list[dict[str, Any]] = []
    if auto_lock_core_zones:
        from .pmic_audit import build_locked_core_union

        l_union, locked_zones_meta = build_locked_core_union(doc)
        for zm in locked_zones_meta:
            zdes = str(zm.get("designator") or "").strip().upper()
            if zdes:
                locked_set.add(zdes)
        if l_union is not None and not l_union.is_empty:
            if l_union.geom_type == "Polygon":
                locked_zone_polys = [l_union]
            elif hasattr(l_union, "geoms"):
                locked_zone_polys = [g for g in l_union.geoms if g.geom_type == "Polygon" and not g.is_empty]
    mcad_spec: Any = None
    router_locked_zones: list[Polygon] = list(locked_zone_polys)
    if mcad_constraints is not None:
        from .mcad_keepout import build_mcad_blocked_geometry, load_mcad_constraints

        mcad_spec = load_mcad_constraints(mcad_constraints)
        for mkind in ("copper", "via"):
            mcad_blk = build_mcad_blocked_geometry(mcad_spec, side="both", for_kind=mkind)
            if mcad_blk is not None and not mcad_blk.is_empty:
                if mcad_blk.geom_type == "Polygon":
                    router_locked_zones.append(mcad_blk)
                elif hasattr(mcad_blk, "geoms"):
                    router_locked_zones.extend(g for g in mcad_blk.geoms if g.geom_type == "Polygon" and not g.is_empty)
    locked_zone_union = unary_union(locked_zone_polys) if locked_zone_polys else Polygon()
    roi_tuple = (
        (float(roi_bbox[0]), float(roi_bbox[1]), float(roi_bbox[2]), float(roi_bbox[3]))
        if roi_bbox is not None and len(roi_bbox) == 4
        else None
    )

    detected_gnd_layer = int(ref_gnd_layer) if ref_gnd_layer is not None else _detect_ref_gnd_layer(doc)
    orig_line_ids = set(doc.lines.keys())
    before_comps = {c.designator.upper(): (c.x, c.y, c.angle) for c in doc.components.values() if c.designator}
    before_orphan_pad_ids = {p.id for _, p in _find_orphaned_gnd_pads(doc, detected_gnd_layer)}

    moves_applied: list[dict[str, Any]] = []
    pushed_neighbors: list[dict[str, Any]] = []
    blocked_moves: list[dict[str, Any]] = []
    all_deleted_line_ids: list[str] = []
    all_deleted_line_specs: list[dict[str, Any]] = []
    affected_non_gnd_nets: set[str] = {n.strip() for n in (reroute_nets or []) if n and n.strip() and not is_ground_net_name(n)}
    moved_designators: set[str] = set()
    effective_moves: list[dict[str, Any]] = list(component_moves or [])
    auto_decap_candidates: list[dict[str, Any]] = []
    if auto_relocate_misplaced_decaps:
        from .decap_relocator import plan_misplaced_decoupling_relocations

        decap_plan = plan_misplaced_decoupling_relocations(
            doc,
            project_or_epcb2=project_or_epcb2,
            locked_designators=locked_set,
            existing_moves=effective_moves,
            locked_zone_union=locked_zone_union,
        )
        auto_decap_candidates = list(decap_plan["candidates"])
        effective_moves.extend(decap_plan["component_moves"])
        for rnet in decap_plan["reroute_nets"]:
            if rnet and not is_ground_net_name(rnet):
                affected_non_gnd_nets.add(rnet)

    # Step 1: Execute component relocations (with optional automatic constraint-guided placement & neighbor push)
    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-15.0) if (bpoly is not None and not bpoly.is_empty) else None

    for raw_mv in effective_moves:
        des = str(raw_mv.get("designator") or "").strip()
        if not des:
            continue
        comp = next((c for c in doc.components.values() if c.designator.upper() == des.upper()), None)
        if comp is None:
            blocked_moves.append({"designator": des, "reason": "component_not_found"})
            continue
        if des.upper() in locked_set:
            reason_l = "mechanical_anchor_locked" if des.upper() in mech_anchor_set else "component_locked"
            blocked_moves.append({"designator": des, "reason": reason_l})
            continue

        new_angle = float(raw_mv["angle"]) if raw_mv.get("angle") is not None else None
        allow_push = bool(raw_mv.get("allow_push_neighbors", True))
        target_xy: tuple[float, float] | None = None

        if raw_mv.get("x") is not None and raw_mv.get("y") is not None:
            target_xy = (float(raw_mv["x"]), float(raw_mv["y"]))
        elif raw_mv.get("near_designator"):
            anchor_des = str(raw_mv["near_designator"]).strip()
            anchor_comp = next((c for c in doc.components.values() if c.designator.upper() == anchor_des.upper()), None)
            if anchor_comp is None:
                blocked_moves.append({"designator": des, "reason": f"anchor_not_found:{anchor_des}"})
                continue
            anchor_xy = (anchor_comp.x, anchor_comp.y)
            tnet = str(raw_mv.get("target_net") or "").strip().upper()
            if tnet:
                apads = [p for p in _component_pads(doc, anchor_comp) if p.net_name.strip().upper() == tnet]
                if apads:
                    anchor_xy = (
                        sum(p.center_x for p in apads) / len(apads),
                        sum(p.center_y for p in apads) / len(apads),
                    )
            pref_d = float(raw_mv.get("preferred_distance_mil", 75.0))
            target_xy = _find_safe_placement_near(
                doc,
                comp,
                anchor_xy,
                angle=new_angle,
                min_dist_mil=max(45.0, pref_d - 20.0),
                max_dist_mil=max(320.0, pref_d + 220.0),
            )
            if target_xy is None:
                blocked_moves.append({"designator": des, "reason": f"no_free_space_near:{anchor_des}"})
                continue
        else:
            blocked_moves.append({"designator": des, "reason": "missing_target_xy_or_near_designator"})
            continue

        cand_env = _component_footprint_geom(doc, comp, at_xy=target_xy, at_angle=new_angle, margin_mil=6.0)
        if safe_board is not None and not safe_board.is_empty and not safe_board.contains(cand_env):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "outside_board_outline"})
            continue
        keepout_u = _collect_keepouts_for_layer(doc, comp.layer_id)
        if not keepout_u.is_empty and cand_env.intersects(keepout_u):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "intersects_prohibit_keepout"})
            continue
        if not locked_zone_union.is_empty and cand_env.intersects(locked_zone_union):
            blocked_moves.append({"designator": des, "target_xy": list(target_xy), "reason": "intersects_locked_core_zone"})
            continue
        if mcad_spec is not None:
            from .mcad_keepout import check_candidate_placement_against_mcad
            from .thermal_mcad import estimate_component_z_height_detail

            comp_side = "bottom" if int(comp.layer_id) == 2 else "top"
            comp_h_mm = float(estimate_component_z_height_detail(comp, doc)[0])
            mcad_ok, mcad_reasons = check_candidate_placement_against_mcad(
                cand_env, side=comp_side, height_mm=comp_h_mm, constraints=mcad_spec
            )
            if not mcad_ok:
                blocked_moves.append(
                    {
                        "designator": des,
                        "target_xy": list(target_xy),
                        "reason": f"mcad_keepout_violation:{mcad_reasons[0]}",
                        "mcad_reasons": mcad_reasons,
                    }
                )
                continue

        # Check overlapping neighbor components & attempt collision-safe push for unlocked small passives
        overlap_ok = True
        overlapping_comps: list[ComponentPrimitive] = []
        for oc in doc.components.values():
            if oc.id == comp.id:
                continue
            oc_pads = _component_pads(doc, oc)
            if oc.layer_id != comp.layer_id and not any(p.layer_id == 12 for p in oc_pads):
                continue
            if cand_env.intersects(_component_footprint_geom(doc, oc, margin_mil=6.0)):
                overlapping_comps.append(oc)

        planned_pushes: list[tuple[ComponentPrimitive, tuple[float, float]]] = []
        if overlapping_comps:
            if not allow_push:
                overlap_ok = False
            else:
                for oc in overlapping_comps:
                    if not _is_pushable_passive(doc, oc, locked_set | moved_designators):
                        overlap_ok = False
                        break
                    push_xy = _find_safe_placement_near(
                        doc,
                        oc,
                        (oc.x, oc.y),
                        exclude_comp_ids={comp.id, oc.id},
                        min_dist_mil=65.0,
                        max_dist_mil=280.0,
                        avoid_line=LineString([target_xy, (target_xy[0] + 1.0, target_xy[1])]),
                        avoid_buffer_mil=55.0,
                    )
                    if push_xy is None:
                        overlap_ok = False
                        break
                    push_env = _component_footprint_geom(doc, oc, at_xy=push_xy, margin_mil=6.0)
                    if cand_env.intersects(push_env) or (not locked_zone_union.is_empty and push_env.intersects(locked_zone_union)):
                        overlap_ok = False
                        break
                    if mcad_spec is not None:
                        from .mcad_keepout import check_candidate_placement_against_mcad
                        from .thermal_mcad import estimate_component_z_height_detail

                        oc_side = "bottom" if int(oc.layer_id) == 2 else "top"
                        oc_h_mm = float(estimate_component_z_height_detail(oc, doc)[0])
                        if not check_candidate_placement_against_mcad(push_env, side=oc_side, height_mm=oc_h_mm, constraints=mcad_spec)[0]:
                            overlap_ok = False
                            break
                    planned_pushes.append((oc, push_xy))

        if not overlap_ok:
            blocked_moves.append(
                {
                    "designator": des,
                    "target_xy": list(target_xy),
                    "reason": "blocked_by_immovable_component",
                    "blockers": [oc.designator for oc in overlapping_comps],
                }
            )
            continue

        for oc, (px, py) in planned_pushes:
            pmv = move_component_and_clean_stale_lines(doc, patcher, oc.designator, px, py)
            pmv["reason"] = f"auto_pushed_for_{des}"
            pushed_neighbors.append(pmv)
            moved_designators.add(oc.designator.upper())
            all_deleted_line_ids.extend(pmv["deleted_lines"])
            all_deleted_line_specs.extend(pmv["deleted_line_specs"])
            for an in pmv["affected_nets"]:
                if not is_ground_net_name(an):
                    affected_non_gnd_nets.add(an)

        mv = move_component_and_clean_stale_lines(doc, patcher, des, target_xy[0], target_xy[1], new_angle=new_angle)
        moves_applied.append(mv)
        moved_designators.add(des.upper())
        all_deleted_line_ids.extend(mv["deleted_lines"])
        all_deleted_line_specs.extend(mv["deleted_line_specs"])
        for an in mv["affected_nets"]:
            if not is_ground_net_name(an):
                affected_non_gnd_nets.add(an)

    # Step 2: Strip unlocked traces of any explicitly requested `reroute_nets` not already stripped
    explicit_upper = {n.strip().upper() for n in (reroute_nets or []) if n and n.strip()}
    for ln in list(doc.lines.values()):
        if not ln.locked and ln.net_name.strip().upper() in explicit_upper:
            all_deleted_line_specs.append(_line_to_live_spec(ln))
            patcher.delete_line(ln.id)
            doc.lines.pop(ln.id, None)
            all_deleted_line_ids.append(ln.id)

    # Prune now-orphaned unlocked non-GND transition vias on ripped-up/affected nets before re-routing
    ripup_nets_upper = explicit_upper | {n.strip().upper() for n in affected_non_gnd_nets if n and n.strip()}
    _prune_orphaned_signal_vias(doc, patcher, ripup_nets_upper)

    # Step 3: Classify and prioritize all nets to route (Tier 1 HS/RF -> Tier 2 Power -> Tier 3 Signal)
    net_specs = [
        _classify_net_routing_spec(doc, net_name, net_rules)
        for net_name in sorted(affected_non_gnd_nets)
    ]
    net_specs.sort(key=lambda s: (s["priority"], -s["width_mil"], s["net"]))

    t_route_start = time.perf_counter()
    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=grid_mil,
        routing_layers=routing_layers,
        ref_gnd_layer=detected_gnd_layer,
        min_clearance_mil=min_clearance_mil,
        roi_bbox=roi_tuple,
        locked_zones=router_locked_zones or None,
    )

    committed_by_net: dict[str, dict[str, Any]] = {}
    spec_by_net: dict[str, dict[str, Any]] = {s["net"]: s for s in net_specs}
    ripup_events: list[dict[str, Any]] = []
    congestion_pushes: list[dict[str, Any]] = []

    def _route_one(spec: dict[str, Any]) -> dict[str, Any]:
        res = router.route_net_steiner(
            spec["net"],
            patcher,
            trace_width_mil=spec["width_mil"],
            high_speed=spec["high_speed"],
            add_hs_return_gnd_vias=add_hs_return_gnd_vias,
        )
        committed_by_net[spec["net"]] = res
        return res

    strat = str(routing_strategy or "auto").strip().lower()
    strategy_meta: dict[str, Any] = {"requested": strat, "used": strat}

    def _index_net_results(raw_nr: Any) -> dict[str, dict[str, Any]]:
        if isinstance(raw_nr, dict):
            return {str(k): v for k, v in raw_nr.items() if isinstance(v, dict)}
        if isinstance(raw_nr, list):
            return {str(item.get("net") or ""): item for item in raw_nr if isinstance(item, dict) and item.get("net")}
        return {}

    def _run_pathfinder_for_specs(specs_list: list[dict[str, Any]]) -> dict[str, Any]:
        from .router_pathfinder import PathFinderNetSpec, route_congested_nets_pathfinder

        pf_specs = [
            PathFinderNetSpec(net=s["net"], width_mil=float(s["width_mil"]), priority=int(s["priority"]), routing_layers=tuple(router.routing_layers))
            for s in specs_list
        ]
        pf_corner = "arc" if str(corner_style).strip().lower() == "arc" else "chamfer_45"
        pf_res = route_congested_nets_pathfinder(
            doc, patcher, pf_specs, grid_mil=float(router.grid_mil),
            min_clearance_mil=float(min_clearance_mil), routing_layers=tuple(router.routing_layers),
            corner_style=pf_corner, commit=True, locked_zones=router_locked_zones or None,
        )
        pf_committed = bool(pf_res.get("committed"))
        nr_map = _index_net_results(pf_res.get("net_results"))
        for s in specs_list:
            nr = nr_map.get(s["net"]) or {}
            net_ok = pf_committed and bool(nr.get("routed")) and bool(nr.get("clearance_ok", True))
            committed_by_net[s["net"]] = {
                "net": s["net"], "routed": net_ok, "high_speed": bool(s["high_speed"]),
                "width_mil": float(s["width_mil"]), "layers_used": list(nr.get("layers_used") or []) if net_ok else [],
                "segments": list(nr.get("segments") or []) if net_ok else [],
                "vias": list(nr.get("vias") or []) if net_ok else [],
                "arcs": list(nr.get("arcs") or []) if net_ok else [],
                "return_gnd_vias": [], "gnd_coverage_pct": 100.0 if net_ok else 0.0,
                "total_length_mil": float(nr.get("total_length_mil") or 0.0) if net_ok else 0.0,
                "elapsed_s": float(pf_res.get("elapsed_s") or 0.0),
                "line_ids": list(nr.get("line_ids") or []) if net_ok else [],
                "via_ids": list(nr.get("via_ids") or []) if net_ok else [],
                "arc_ids": list(nr.get("arc_ids") or []) if net_ok else [],
                "already_arc_smoothed": bool(net_ok and pf_corner == "arc"),
                "failed_pairs": [] if net_ok else list(nr.get("failed_pairs") or []),
            }
        return pf_res

    ran_external = False
    if strat == "freerouting" and net_specs:
        from ..eda.specctra_bridge import route_nets_with_freerouting

        fr_target_set = {s["net"] for s in net_specs}
        fr_tmp_dir = Path(tempfile.mkdtemp(prefix="rf_pilot_freerouting_"))
        try:
            fr_res = route_nets_with_freerouting(
                doc,
                patcher,
                work_dir=fr_tmp_dir,
                target_nets=fr_target_set,
                unlocked_nets=fr_target_set,
                net_rules=net_rules,
                default_clearance_mil=float(min_clearance_mil),
                freerouting_cmd=freerouting_cmd,
            )
        finally:
            shutil.rmtree(fr_tmp_dir, ignore_errors=True)
        strategy_meta["freerouting"] = {k: fr_res.get(k) for k in ("ok", "available", "fallback_recommended", "reason", "imported_nets", "added_lines", "added_vias")}
        fr_nr_map = _index_net_results(fr_res.get("net_results"))
        fr_all_routed = bool(fr_res.get("ok")) and all(
            bool((fr_nr_map.get(s["net"]) or {}).get("segments") or (fr_nr_map.get(s["net"]) or {}).get("vias"))
            for s in net_specs
        )
        if fr_all_routed:
            ran_external = True
            strategy_meta["used"] = "freerouting"
            for s in net_specs:
                nr = fr_nr_map.get(s["net"]) or {}
                segs = list(nr.get("segments") or [])
                vias = list(nr.get("vias") or [])
                committed_by_net[s["net"]] = {
                    "net": s["net"], "routed": True, "high_speed": bool(s["high_speed"]),
                    "width_mil": float(s["width_mil"]), "layers_used": sorted({int(x["layer"]) for x in segs}),
                    "segments": segs, "vias": vias, "return_gnd_vias": [], "gnd_coverage_pct": 100.0,
                    "total_length_mil": round(sum(LineString([(x["start_x"], x["start_y"]), (x["end_x"], x["end_y"])]).length for x in segs), 2),
                    "elapsed_s": float(fr_res.get("elapsed_s") or 0.0),
                    "line_ids": list(nr.get("line_ids") or []), "via_ids": list(nr.get("via_ids") or []), "failed_pairs": [],
                }
        else:
            if fr_res.get("ok"):
                for nr in fr_nr_map.values():
                    for lid in nr.get("line_ids") or ():
                        patcher.delete_line(lid)
                        doc.lines.pop(lid, None)
                    for vid in nr.get("via_ids") or ():
                        patcher.delete_via(vid)
                        doc.vias.pop(vid, None)
            strat = "pathfinder"
            strategy_meta["fallback_from"] = "freerouting"
            if fr_res.get("ok"):
                strategy_meta["fallback_reason"] = "freerouting_incomplete_routing"

    if strat == "pathfinder" and net_specs and not ran_external:
        pf_out = _run_pathfinder_for_specs(net_specs)
        strategy_meta["used"] = "pathfinder"
        strategy_meta["pathfinder_iterations"] = pf_out.get("iterations_run", 0)
        strategy_meta["pathfinder_converged"] = bool(pf_out.get("converged"))
        ran_external = True

    for spec in ([] if ran_external else net_specs):
        res = _route_one(spec)

        # Rip-up & Reroute if blocked by previously routed session net(s)
        if (not res["routed"]) and enable_ripup_and_reroute and res.get("failed_pairs"):
            _rip_up_committed_net(doc, patcher, res)
            corridors_tight = [
                LineString([p1, p2]).buffer(max(65.0, spec["width_mil"] * 3.5))
                for p1, p2 in res["failed_pairs"]
            ]
            corridors_wide = [
                LineString([p1, p2]).buffer(max(180.0, 0.45 * LineString([p1, p2]).length))
                for p1, p2 in res["failed_pairs"]
            ]
            tight_u = unary_union(corridors_tight)
            wide_u = unary_union(corridors_wide)
            # Find previously routed nets intersecting the tight corridor first, then detour envelope
            blockers_tight: list[str] = []
            blockers_wide: list[str] = []
            for prev_net, prev_res in committed_by_net.items():
                if prev_net == spec["net"] or not prev_res.get("segments"):
                    continue
                seg_ls = [
                    LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])])
                    for s in prev_res["segments"]
                ]
                if any(ls.intersects(tight_u) for ls in seg_ls):
                    blockers_tight.append(prev_net)
                elif any(ls.intersects(wide_u) for ls in seg_ls):
                    blockers_wide.append(prev_net)
            blockers_tight.sort(key=lambda bn: (-spec_by_net[bn]["priority"], bn))
            blockers_wide.sort(key=lambda bn: (-spec_by_net[bn]["priority"], bn))
            blockers = blockers_tight + blockers_wide

            resolved = False
            for k_rip in range(1, min(len(blockers), 2) + 1):
                rip_list = blockers[:k_rip]
                for bn in rip_list:
                    _rip_up_committed_net(doc, patcher, committed_by_net[bn])
                retry_main = _route_one(spec)
                if retry_main["routed"]:
                    all_re_ok = True
                    for bn in rip_list:
                        re_b = _route_one(spec_by_net[bn])
                        if not re_b["routed"]:
                            all_re_ok = False
                    if all_re_ok:
                        ripup_events.append({"blocked_net": spec["net"], "ripped_nets": rip_list, "resolved": True})
                        res = retry_main
                        resolved = True
                        break
                # Clean & try wider rip if needed; if last try failed, leave best effort
                if k_rip < min(len(blockers), 2):
                    _rip_up_committed_net(doc, patcher, retry_main)
                    for bn in rip_list:
                        _rip_up_committed_net(doc, patcher, committed_by_net[bn])
            if not resolved and blockers:
                ripup_events.append({"blocked_net": spec["net"], "ripped_nets": blockers[:2], "resolved": False})
                res = committed_by_net[spec["net"]]

        # Congestion-push self-healing if still blocked by an unlocked small passive sitting in the corridor
        if (not res["routed"]) and enable_congestion_push and res.get("failed_pairs"):
            pa, pb = res["failed_pairs"][0]
            corr_line = LineString([pa, pb])
            corr_zone = corr_line.buffer(55.0)
            cand_passives = [
                c
                for c in doc.components.values()
                if _is_pushable_passive(doc, c, locked_set)
                and _component_footprint_geom(doc, c, margin_mil=4.0).intersects(corr_zone)
                and spec["net"].upper() not in {p.net_name.upper() for p in _component_pads(doc, c)}
            ]
            if cand_passives:
                pc = cand_passives[0]
                push_xy = _find_safe_placement_near(
                    doc,
                    pc,
                    (pc.x, pc.y),
                    min_dist_mil=65.0,
                    max_dist_mil=280.0,
                    avoid_line=corr_line,
                    avoid_buffer_mil=55.0,
                )
                if push_xy is not None:
                    cpush_env = _component_footprint_geom(doc, pc, at_xy=push_xy, margin_mil=6.0)
                    cpush_ok = locked_zone_union.is_empty or not cpush_env.intersects(locked_zone_union)
                    if cpush_ok and mcad_spec is not None:
                        from .mcad_keepout import check_candidate_placement_against_mcad
                        from .thermal_mcad import estimate_component_z_height_detail

                        pc_side = "bottom" if int(pc.layer_id) == 2 else "top"
                        pc_h_mm = float(estimate_component_z_height_detail(pc, doc)[0])
                        cpush_ok = check_candidate_placement_against_mcad(cpush_env, side=pc_side, height_mm=pc_h_mm, constraints=mcad_spec)[0]
                    if not cpush_ok:
                        push_xy = None
                if push_xy is not None:
                    _rip_up_committed_net(doc, patcher, res)
                    cmv = move_component_and_clean_stale_lines(doc, patcher, pc.designator, push_xy[0], push_xy[1])
                    cmv["for_net"] = spec["net"]
                    congestion_pushes.append(cmv)
                    all_deleted_line_ids.extend(cmv["deleted_lines"])
                    all_deleted_line_specs.extend(cmv["deleted_line_specs"])
                    res = _route_one(spec)
                    # Re-route any non-GND nets affected by the congestion-pushed passive
                    for pnet in cmv["affected_nets"]:
                        if is_ground_net_name(pnet):
                            continue
                        if pnet in committed_by_net:
                            _rip_up_committed_net(doc, patcher, committed_by_net[pnet])
                        else:
                            spec_by_net[pnet] = _classify_net_routing_spec(doc, pnet, net_rules)
                            net_specs.append(spec_by_net[pnet])
                        _route_one(spec_by_net[pnet])

    # Auto PathFinder negotiated-congestion fallback when greedy A* left >=1 blocked net in a multi-net batch
    if (not ran_external) and strat == "auto" and len(net_specs) >= 2 and any(not committed_by_net[s["net"]]["routed"] for s in net_specs if s["net"] in committed_by_net):
        prev_routed_specs = [s for s in net_specs if committed_by_net.get(s["net"], {}).get("routed")]
        prev_failed_specs = [s for s in net_specs if not committed_by_net.get(s["net"], {}).get("routed")]
        for s in net_specs:
            if s["net"] in committed_by_net:
                _rip_up_committed_net(doc, patcher, committed_by_net[s["net"]])
        pf_auto = _run_pathfinder_for_specs(net_specs)
        pf_routed_cnt = sum(1 for s in net_specs if committed_by_net.get(s["net"], {}).get("routed"))
        if bool(pf_auto.get("committed")) and pf_routed_cnt >= len(prev_routed_specs):
            strategy_meta["used"] = "auto_pathfinder_fallback"
            strategy_meta["pathfinder_iterations"] = pf_auto.get("iterations_run", 0)
            strategy_meta["pathfinder_converged"] = bool(pf_auto.get("converged"))
        else:
            for s in net_specs:
                nr_pf = committed_by_net.get(s["net"])
                if nr_pf:
                    _rip_up_committed_net(doc, patcher, nr_pf)
                    for aid in nr_pf.get("arc_ids") or ():
                        patcher.delete_arc(aid)
                        doc.arcs.pop(aid, None)
            for s in prev_routed_specs + prev_failed_specs:
                _route_one(s)
            strategy_meta["used"] = "astar_restored_after_pathfinder_nonconverged"
            strategy_meta["pathfinder_iterations"] = pf_auto.get("iterations_run", 0)
            strategy_meta["pathfinder_converged"] = False

    # Post-route safety: prune any remaining orphaned non-GND transition vias with zero pad connectivity
    _prune_orphaned_signal_vias(
        doc,
        patcher,
        {n.strip().upper() for n in affected_non_gnd_nets if n and n.strip()} | explicit_upper,
    )

    # Step 4: Detect ALL newly orphaned GND pads (including neighbors whose shared GND trace was removed!)
    after_orphans = _find_orphaned_gnd_pads(doc, detected_gnd_layer)
    target_orphans = [
        (des, pad)
        for des, pad in after_orphans
        if (pad.id not in before_orphan_pad_ids) or (des.upper() in moved_designators)
    ]
    gnd_repair = _connect_orphaned_gnd_pads(doc, patcher, router, target_orphans)
    total_route_s = round(time.perf_counter() - t_route_start, 4)

    ordered_results = [committed_by_net[s["net"]] for s in net_specs if s["net"] in committed_by_net]
    all_routed_ok = all(r["routed"] for r in ordered_results) and len(gnd_repair["unconnected"]) == 0

    # Build clean live EasyEDA canvas operations payload (deduplicated to final position & original deleted lines)
    live_moves_by_des: dict[str, dict[str, Any]] = {}
    for mv in (moves_applied + pushed_neighbors + congestion_pushes):
        live_moves_by_des[mv["designator"].upper()] = {
            "designator": mv["designator"],
            "x": mv["new_x"],
            "y": mv["new_y"],
            "rotation": mv["new_angle"],
        }
    live_moves = list(live_moves_by_des.values())
    live_deleted_line_ids = list(dict.fromkeys(lid for lid in all_deleted_line_ids if lid in orig_line_ids))
    live_deleted_line_specs = [sp for sp in all_deleted_line_specs if sp.get("id") in orig_line_ids]
    live_create_lines = (
        [s for nr in ordered_results for s in nr["segments"]]
        + _tessellate_arcs_to_line_specs(ordered_results)
        + list(gnd_repair["created_lines"])
    )
    live_create_vias = (
        [v for nr in ordered_results for v in nr["vias"]]
        + [rv for nr in ordered_results for rv in nr.get("return_gnd_vias", [])]
        + list(gnd_repair["created_vias"])
    )

    summary = {
        "moved_components": len(moves_applied),
        "auto_pushed_neighbors": len(pushed_neighbors),
        "congestion_pushed_passives": len(congestion_pushes),
        "blocked_moves": len(blocked_moves),
        "nets_targeted": len(ordered_results),
        "nets_routed": sum(1 for r in ordered_results if r["routed"]),
        "all_routed": all_routed_ok,
        "total_segments": sum(len(r["segments"]) for r in ordered_results),
        "total_transition_vias": sum(len(r["vias"]) for r in ordered_results),
        "total_hs_return_gnd_vias": sum(len(r.get("return_gnd_vias", [])) for r in ordered_results),
        "orphaned_gnd_pads_reconnected": len(gnd_repair["reconnected"]),
        "orphaned_gnd_pads_unconnected": len(gnd_repair["unconnected"]),
        "ripup_reroute_count": len(ripup_events),
        "grid_mil": router.grid_mil,
        "ref_gnd_layer": router.ref_gnd_layer,
        "routing_strategy": strategy_meta,
        "routing_time_s": total_route_s,
    }

    # Strict Human-in-the-Loop confirmation gate (zero mutation on confirmed=False!)
    if not confirmed:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "message": (
                "已完成布局移位与 45° 多层 A* 布线内存预演（未修改任何工程文件或嘉立创EDA画布）。"
                "请确认以下预演方案后，携带 confirmed=True 再次调用执行落盘/画布写入。"
            ),
            "source_epcb2": str(epcb2_path),
            "summary": summary,
            "moves_planned": moves_applied,
            "pushed_neighbors_planned": pushed_neighbors,
            "congestion_pushes_planned": congestion_pushes,
            "blocked_moves": blocked_moves,
            "auto_decap_relocations": auto_decap_candidates,
            "routes_preview": [
                {
                    "net": r["net"],
                    "routed": r["routed"],
                    "high_speed": r["high_speed"],
                    "width_mil": r["width_mil"],
                    "layers_used": r["layers_used"],
                    "segment_count": len(r["segments"]),
                    "via_count": len(r["vias"]),
                    "return_gnd_via_count": len(r.get("return_gnd_vias", [])),
                    "gnd_coverage_pct": r["gnd_coverage_pct"],
                    "total_length_mil": r["total_length_mil"],
                    "elapsed_s": r["elapsed_s"],
                }
                for r in ordered_results
            ],
            "ripup_events": ripup_events,
            "gnd_repair_preview": {
                "reconnected": gnd_repair["reconnected"],
                "unconnected": gnd_repair["unconnected"],
            },
        }

    # Confirmed execution: keep moved silkscreen clean, write patched project & run self-healing gate!
    if moves_applied or pushed_neighbors or congestion_pushes:
        from .router_silkscreen import auto_place_clean_silkscreen

        auto_place_clean_silkscreen(doc, patcher, board_margin_mil=12.0, pad_margin_mil=5.5, label_gap_mil=8.5)
    arc_smoothing: list[dict[str, Any]] = []
    if str(corner_style).strip().lower() == "arc":
        from .router_arc_tune import smooth_existing_net_corners_in_doc

        for r in ordered_results:
            if not r.get("routed"):
                continue
            if r.get("already_arc_smoothed"):
                arc_smoothing.append({"net": r["net"], "corners_smoothed": len(r.get("arcs") or []), "source": "pathfinder_native_arc"})
            else:
                arc_smoothing.append({"net": r["net"], **smooth_existing_net_corners_in_doc(doc, patcher, r["net"], clearance_mil=min_clearance_mil)})
        summary["arc_corners_smoothed"] = sum(int(a.get("corners_smoothed") or 0) for a in arc_smoothing)
    out_root = Path(output_dir) if output_dir else (epcb2_path.parent.parent / "output" / "layout_route")
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "routed_project"
    out_epcb2 = patcher.write_to_project(patched_proj_dir)
    out_eprj3_list = sorted(patched_proj_dir.glob("*.eprj3"))
    out_eprj3 = out_eprj3_list[0] if out_eprj3_list else None

    from .self_heal import verify_and_self_heal_pcb

    heal_res = verify_and_self_heal_pcb(
        patched_proj_dir,
        validate_erc_drc=validate_erc_drc,
        max_rounds=2,
        inner_gnd_layer=router.ref_gnd_layer,
    )
    hv = heal_res["validation"]
    drc_summary: dict[str, Any] | None = None
    if validate_erc_drc:
        drc_summary = {
            "format_validate_ok": hv["format_ok"],
            "format_errors": hv["pcb_format_errors"],
            "format_warnings": 0,
            "format_by_code": {},
            "ran": hv["drc_ran"],
            "passed": hv["drc_passed"],
            "clearance_error_count": hv["drc_clearance"],
            "total_leaf_errors": hv["drc_total"],
            "by_category": {},
        }

    live_result: dict[str, Any] | None = None
    if apply_to_live_easyeda:
        cli = LcedaCli()
        live_result = cli.apply_live_canvas_operations(
            {
                "component_moves": live_moves,
                "delete_line_ids": live_deleted_line_ids,
                "delete_line_specs": live_deleted_line_specs,
                "create_lines": live_create_lines,
                "create_vias": live_create_vias,
                "toast_message": (
                    f"RF-Pilot 布局+45°布线完成: 移位={len(live_moves)}, "
                    f"布通={summary['nets_routed']}/{summary['nets_targeted']}, "
                    f"新线={len(live_create_lines)}, 过孔={len(live_create_vias)} (可 Ctrl+Z 撤销)"
                ),
            },
            session_id=live_session_id,
            backup_dir=out_root / "live_backups",
            rebuild_copper=True,
            run_drc=True,
            highlight_after=True,
            save_after=save_live_after,
        )

    report_html_path = out_root / "report_layout_route.html"
    report_html_path.write_text(
        _render_layout_route_html(
            doc,
            router,
            before_comps,
            moves_applied,
            pushed_neighbors + congestion_pushes,
            ordered_results,
            gnd_repair,
            drc_summary,
            total_route_s,
        ),
        encoding="utf-8",
    )
    eco_md_path = out_root / "ECO.md"
    eco_md_path.write_text(
        _render_layout_route_eco(
            moves_applied,
            pushed_neighbors,
            ordered_results,
            gnd_repair,
            ripup_events,
            congestion_pushes,
            drc_summary,
        ),
        encoding="utf-8",
    )

    return {
        "ok": True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "source_epcb2": str(epcb2_path),
        "output_project_dir": str(patched_proj_dir),
        "output_epcb2": str(out_epcb2),
        "output_eprj3": str(out_eprj3) if out_eprj3 else None,
        "report_html": str(report_html_path),
        "eco_md": str(eco_md_path),
        "summary": summary,
        "moves_applied": moves_applied,
        "pushed_neighbors": pushed_neighbors,
        "congestion_pushes": congestion_pushes,
        "blocked_moves": blocked_moves,
        "auto_decap_relocations": auto_decap_candidates,
        "routes": ordered_results,
        "ripup_events": ripup_events,
        "gnd_repair": {
            "reconnected": gnd_repair["reconnected"],
            "unconnected": gnd_repair["unconnected"],
        },
        "self_heal_rounds": heal_res["self_heal_rounds"],
        "preflight": heal_res["preflight"],
        "remaining_findings": heal_res["remaining_findings"],
        "validation": drc_summary,
        "live_easyeda": live_result,
    }
