"""Headless EasyEDA schematic builder, post-import verification & upgrade deliverables writer.

Split out of `engine/cross_pkg_upgrade.py`.
"""

from __future__ import annotations

import csv
import html
import json
import math
import shutil
import time
from pathlib import Path
from typing import Any

from shapely.geometry import Polygon

from ..eda.lceda_cli import LcedaCli
from ..eprj3.geometry import is_ground_net_name, parse_complex_polygon
from ..eprj3.parser import PcbDocument, pad_belongs_to_comp_id, parse_epcb2
from .self_heal import sanitize_v3_schema_files


def _find_template_4layer_project() -> Path:
    repo_root = Path(__file__).resolve().parents[3]
    cand = repo_root / "cases" / "full_board_reshape_4layer"
    if (cand / "full_board_reshape_4layer.eprj3").is_file():
        return cand
    raise FileNotFoundError(f"4-layer .eprj3 project template not found at {cand}")


def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    if p.is_file() and p.suffix.lower() == ".eprj3":
        cands = sorted((p.parent / "pcb").glob("*.epcb2")) or sorted(p.parent.rglob("*.epcb2"))
        if cands:
            return cands[0]
    if p.is_dir():
        cands = sorted((p / "pcb").glob("*.epcb2")) or sorted(p.rglob("*.epcb2")) or sorted(p.rglob("*.epru"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可解析的 PCB/工程文件: {p}")


def _build_schematic_and_import_pcb(
    out_proj_dir: Path,
    proj_name: str,
    sch_specs: list[dict[str, Any]],
) -> dict[str, Any]:
    """Build clean editable Schematic via official headless lceda-pro API, verify ERC, and importChanges() to PCB."""
    tmpl_dir = _find_template_4layer_project()
    if out_proj_dir.exists():
        shutil.rmtree(out_proj_dir)
    shutil.copytree(tmpl_dir, out_proj_dir)

    old_eprj3 = next(out_proj_dir.glob("*.eprj3"))
    new_eprj3 = out_proj_dir / f"{proj_name}.eprj3"
    if old_eprj3 != new_eprj3:
        old_eprj3.rename(new_eprj3)
    stage_warnings: list[str] = []
    try:
        manifest = json.loads(new_eprj3.read_text(encoding="utf-8"))
        manifest["name"] = proj_name
        new_eprj3.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    except Exception as exc:
        stage_warnings.append(f"manifest_rename: {type(exc).__name__}: {exc}")

    cli = LcedaCli()
    time.sleep(0.6)
    sid = ""
    page_uuid = ""
    for _open_try in range(2):
        if _open_try > 0:
            time.sleep(1.8)
        sid = cli.open_project(new_eprj3, headless=True)
        for _ in range(25):
            probe = cli.invoke(
                sid,
                "const p = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) ? (await eda.dmt_Schematic.getAllSchematicPagesInfo()) : []; return { pages: p || [] };",
                timeout=30,
            )
            plist = (probe.get("value") or {}).get("pages") or []
            if plist:
                page_uuid = str(plist[0]["uuid"])
                break
            time.sleep(0.8)
        if page_uuid:
            break
        try:
            cli.close_session(sid, destroy=True)
        except Exception as exc:
            stage_warnings.append(f"close_session_retry: {type(exc).__name__}: {exc}")
        sid = ""
    try:
        if not page_uuid:
            raise RuntimeError("无头会话等待超时：未能在模板工程中加载到原理图页。")

        from .sch_block_layout import (
            generate_framed_schematic_builder_js,
            plan_hierarchical_schematic_blocks,
        )

        # Multi-part symbol sub-unit expansion invariants (subPartList / requiredPinNums / newPinsFound / getState_SubPartName)
        # are enforced directly inside `generate_framed_schematic_builder_js` (zero floating legend stubs!).
        block_plan = plan_hierarchical_schematic_blocks(sch_specs, mode="full_board")
        js = generate_framed_schematic_builder_js(block_plan, page_uuid, clear_page=True)
        res = cli.invoke(sid, js, timeout=180)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok") or int(val.get("pcbCompCount") or 0) < max(1, int(val.get("placedCount") or 0)):
            raise RuntimeError(f"无头原理图构建/导入PCB失败: {val.get('error') or val or res}")
        val["eprj3_path"] = str(new_eprj3)
    finally:
        if sid:
            cli.close_session(sid, destroy=True)

    # Post-save schematic cleanup: move wire NET labels to stub outer tips & nudge all component labels clear of wires/pins!
    _postprocess_schematic_labels_clean(out_proj_dir)
    return val


def _postprocess_schematic_labels_clean(proj_or_sch_path: Path) -> dict[str, int]:
    """Re-anchor wire `NET` `ATTR` labels to outer stub tips (away from symbol pin numbers) and run `_refine_sch_label_aesthetics`."""
    from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2, transform_symbol_pin
    from .visual_review import _refine_sch_label_aesthetics

    sch_files = (
        [proj_or_sch_path]
        if proj_or_sch_path.is_file() and proj_or_sch_path.suffix.lower() == ".esch2"
        else sorted(proj_or_sch_path.rglob("*.esch2"))
    )
    reanchored_wires = 0
    for sf in sch_files:
        sdoc = parse_esch2(sf)
        sp = SafeEschPatcher(sdoc)
        pin_tips: list[tuple[float, float]] = []
        flag_tips: list[tuple[float, float]] = []
        for comp in sdoc.components.values():
            if comp.is_drawing_frame:
                continue
            if comp.is_net_flag:
                flag_tips.append((comp.x, comp.y))
                continue
            for pin in sdoc.symbol_pins.get(comp.symbol_uuid, {}).values():
                pin_tips.append(transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror))

        for wg in sdoc.wires.values():
            nl = (wg.net_name or "").strip()
            if not nl or not wg.net_attr_id or not wg.segments:
                continue
            if wg.net_attr_raw.get("valueVisible") is False:
                continue
            s0 = wg.segments[0]
            ax, ay, bx, by = s0.start_x, s0.start_y, s0.end_x, s0.end_y
            if math.hypot(bx - ax, by - ay) < 12.0:
                continue
            da = min((math.hypot(ax - tx, ay - ty) for tx, ty in pin_tips), default=999.0)
            db = min((math.hypot(bx - tx, by - ty) for tx, ty in pin_tips), default=999.0)
            px, py, ex, ey = (ax, ay, bx, by) if da <= db else (bx, by, ax, ay)
            has_flag_at_tip = any(math.hypot(ex - fx, ey - fy) < 2.5 for fx, fy in flag_tips)
            tw = max(8.0, len(nl) * 5.8)

            if abs(ey - py) <= 1.0:
                # Horizontal stub: place NET label at outer tip away from pin numbers & symbol border
                tip_pad = 16.0 if has_flag_at_tip else 2.0
                if ex < px:
                    nx = round(min(ex + tip_pad, px - tw - 8.0), 2)
                else:
                    nx = round(max(px + 8.0, ex - tw - tip_pad), 2)
                ny = round(ey + 1.5, 2)
            else:
                # Vertical stub: place NET label right at the outer staggered tip
                nx = round(ex + 2.5, 2)
                ny = round(ey - 1.0, 2) if ey > py else round(ey + 8.5, 2)

            updated_attr = dict(wg.net_attr_raw, x=nx, y=ny)
            tpid = wg.page_uuid or sp._default_page_uuid
            sp._queue_line(sp._format_record("ATTR", wg.net_attr_id, sp._alloc_ticket(tpid), updated_attr), tpid)
            reanchored_wires += 1

        if sp.pending_count > 0:
            sp.write_to_file(sf)
            sanitize_v3_schema_files(sf, None)

    comp_actions = _refine_sch_label_aesthetics(sch_files) if sch_files else []
    for sf in sch_files:
        sanitize_v3_schema_files(sf, None)
    return {"wire_net_labels_reanchored": reanchored_wires, "component_labels_refined": len(comp_actions)}


def _assert_imported_mcu_power_ground_nets(
    pcb_source: Path | PcbDocument,
    sch_specs: list[dict[str, Any]],
) -> dict[str, str]:
    """Hard post-`importChanges` verification guard (`RT-001a`): assert every MCU power/ground pin has its PCB net."""
    doc = parse_epcb2(pcb_source) if not isinstance(pcb_source, PcbDocument) else pcb_source
    mcu_spec = next((s for s in sch_specs if s.get("role") == "mcu"), None)
    if mcu_spec is None:
        return {}
    mcu_des = str(mcu_spec.get("des") or "").strip().upper()
    mcu_comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == mcu_des), None)
    if mcu_comp is None:
        raise RuntimeError(f"导入 PCB 校验失败：未在 PCB 中找到目标主控器件 {mcu_des}。")

    pad_nets_by_num: dict[str, str] = {}
    for p in doc.pads.values():
        if pad_belongs_to_comp_id(p.id, mcu_comp.id):
            pnum_u = str(p.num).strip().upper()
            if pnum_u and (pnum_u not in pad_nets_by_num or not pad_nets_by_num[pnum_u]):
                pad_nets_by_num[pnum_u] = (p.net_name or "").strip()

    def _is_pwr_or_gnd_net(net_s: str) -> bool:
        nu = (net_s or "").strip().upper()
        if not nu:
            return False
        if is_ground_net_name(nu):
            return True
        return nu in ("3V3", "+3V3", "3.3V", "5V", "+5V", "1V8", "2V5", "1V2", "VDD", "VCC", "VDDA", "VBAT", "VBUS") or nu.startswith(
            ("VDD", "VCC", "3V3", "5V")
        )

    expected_pwr_gnd = {
        str(pnum).strip().upper(): str(net_nm).strip()
        for pnum, net_nm in (mcu_spec.get("nets") or {}).items()
        if _is_pwr_or_gnd_net(str(net_nm))
    }
    verified: dict[str, str] = {}
    missing_or_empty: list[str] = []
    for pnum_u, exp_net in sorted(expected_pwr_gnd.items(), key=lambda kv: (int(kv[0]) if kv[0].isdigit() else 9999, kv[0])):
        if pnum_u not in pad_nets_by_num:
            missing_or_empty.append(f"Pin {pnum_u}: missing pad (expected {exp_net!r})")
            continue
        actual_net = pad_nets_by_num[pnum_u]
        if actual_net.upper() != exp_net.upper():
            missing_or_empty.append(f"Pin {pnum_u}: expected {exp_net!r}, got {actual_net!r}")
        else:
            verified[pnum_u] = actual_net

    if missing_or_empty:
        raise RuntimeError(
            f"导入 PCB 主控电源/地引脚网络校验失败 ({mcu_des})：发现 {len(missing_or_empty)} 个未连通电源/地焊盘 "
            f"[{'; '.join(missing_or_empty)}]（请检查多子部件符号 .1/.2 是否完整放置并同步）。"
        )
    return verified


def _write_upgrade_deliverables(
    out_root: Path,
    plan: dict[str, Any],
    sch_res: dict[str, Any],
    pcb_res: dict[str, Any],
    validation: dict[str, Any],
    preflight_summary: dict[str, Any],
) -> dict[str, str]:
    # 1. JLCPCB SMT BOM CSV
    bom_path = out_root / "bom_jlcpcb_smt.csv"
    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "JLCPCB Part Class", "Manufacturer Part"])
        for row in sch_res.get("bomRows") or []:
            w.writerow([row["value"], row["designator"], row["footprint"], row["lcsc_id"], row["part_class"], row["mpn"]])

    # 2. board_pins.h
    pins_h_path = out_root / "board_pins.h"
    pins_h_path.write_text(plan["board_pins_h_text"], encoding="utf-8")

    # 3. ECO.md
    eco_lines = [
        "# RF-Pilot 跨架构/跨封装主控升级工程变更单 (ECO)",
        "",
        f"- **原主控**：`{plan['old_mcu_designator']} {plan['old_mcu_part']}` (`{plan['old_mcu_package']}`)",
        f"- **新主控**：`{plan['old_mcu_designator']} {plan['target_mcu_part']}` (`{plan['target_mcu_package']}`, LCSC `{plan['target_mcu_lcsc']}`)",
        f"- **升级后板框**：`{pcb_res['board_size_mm'][0]} × {pcb_res['board_size_mm'][1]} mm`（4 层板 `L1 / L{pcb_res['inner_gnd_layer']} GND / L{pcb_res['inner_pwr_layer']} 3V3 / L2`）",
        f"- **自研 45° 多层 A* 布通率**：`{pcb_res['nets_routed']} / {pcb_res['nets_total']} ({pcb_res['routability_pct']}%)`，耗时 `{pcb_res['routing_time_s']}s`，地/电源内层过孔 `{pcb_res['gnd_plane_vias']} / {pcb_res['v33_plane_vias']}`",
        f"- **嘉立创官方验签**：`format_validate={validation.get('format_ok')}` | 原生原理图 `ERC passed={validation.get('erc_passed')}` (`errors={validation.get('erc_errors')}`) | 原生 PCB `DRC passed={validation.get('drc_passed')}` (`clearance={validation.get('drc_clearance')}`, `total={validation.get('drc_total')}`, `byCat={validation.get('drc_by_category')}`)",
        f"- **86 项物理体检复审**：`CRITICAL={preflight_summary.get('critical_count')}`, `WARNING={preflight_summary.get('warning_count')}`",
        "",
        "## 1. 移除的旧架构专用器件",
    ]
    for r in plan["removed_components"]:
        eco_lines.append(f"- **{r['designator']}** (`{r['part']}`)：{r['reason']}")
    eco_lines.extend(["", "## 2. 电源与外围升规替换"])
    for u in plan["upgraded_components"]:
        eco_lines.append(f"- **{u['designator']}**：`{u['from']}` → `{u['to']}`（{u['reason']}）")
    for a in plan["added_components"]:
        eco_lines.append(f"- **[新增] {a['designator']}** (`{a['part']}`)：{a['reason']}")
    eco_lines.extend(["", "## 3. 零交叉引脚迁移对照表"])
    for m in plan["pin_migration_table"]:
        eco_lines.append(f"- `{m['old_function']}` → **`{m['new_pin']}`** (`{m['new_net']}`) — {m['note']}")
    dropped_periphs = list(plan.get("dropped_unmodeled_peripherals") or [])
    if dropped_periphs:
        eco_lines.extend(
            [
                "",
                "## 4. 未自动迁移的原板非标外围器件声明 (Dropped Unmodeled Peripherals)",
                "> 以下原板外围器件未包含在标准最小系统/通用双排针开发板拓扑模型中，本次自动重构未将其迁入新原理图与新 PCB，请人工复核是否需要补回：",
            ]
        )
        for dp_it in dropped_periphs:
            eco_lines.append(
                f"- **{dp_it['designator']}** (`{dp_it['value']}`, 封装 `{dp_it['package']}`)：{dp_it['reason']}"
            )
    if pcb_res["unrouted_nets"]:
        unrouted_sec_no = 5 if dropped_periphs else 4
        eco_lines.extend(["", f"## {unrouted_sec_no}. 残留未布通网络（需人工微调收尾）"])
        for un in pcb_res["unrouted_nets"]:
            eco_lines.append(f"- `{un}`")
    eco_path = out_root / "ECO.md"
    eco_path.write_text("\n".join(eco_lines) + "\n", encoding="utf-8")

    # 4. Visual SVG HTML Report
    doc_a: PcbDocument = pcb_res["doc_after"]
    bw, bh = pcb_res["board_size_mil"]
    pad_m = 60.0

    def _sy(y: float) -> float:
        return bh - y

    svg = [f'<rect x="0" y="0" width="{bw:.1f}" height="{bh:.1f}" rx="25" fill="#0f172a" stroke="#eab308" stroke-width="6" />']
    for pr in doc_a.pours.values():
        g = parse_complex_polygon(pr.path)
        if g is not None and not g.is_empty and isinstance(g, Polygon):
            pts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in g.exterior.coords)
            col = "#14532d" if pr.net_name.upper() == "GND" else "#1e3a8a"
            svg.append(f'<polygon points="{pts}" fill="{col}" fill-opacity="0.22" stroke="{col}" stroke-width="2" />')
    for rg in doc_a.regions.values():
        g = parse_complex_polygon(rg.path)
        if g is not None and not g.is_empty and isinstance(g, Polygon):
            pts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in g.exterior.coords)
            svg.append(f'<polygon points="{pts}" fill="#7f1d1d" fill-opacity="0.4" stroke="#ef4444" stroke-width="4" stroke-dasharray="12,8" />')
    for lid_draw, col in ((2, "#38bdf8"), (1, "#f97316")):
        for ln in doc_a.lines.values():
            if ln.layer_id != lid_draw:
                continue
            svg.append(
                f'<line x1="{ln.start_x:.1f}" y1="{_sy(ln.start_y):.1f}" '
                f'x2="{ln.end_x:.1f}" y2="{_sy(ln.end_y):.1f}" '
                f'stroke="{col}" stroke-width="{max(4.0, ln.width * 0.85):.1f}" stroke-linecap="round" />'
            )
    for v in doc_a.vias.values():
        vc = "#4ade80" if is_ground_net_name(v.net_name) else ("#f43f5e" if v.net_name == "3V3" else "#facc15")
        svg.append(f'<circle cx="{v.center_x:.1f}" cy="{_sy(v.center_y):.1f}" r="9" fill="{vc}" stroke="#020617" stroke-width="2" />')
    for p in doc_a.pads.values():
        svg.append(f'<circle cx="{p.center_x:.1f}" cy="{_sy(p.center_y):.1f}" r="10" fill="#cbd5e1" fill-opacity="0.78" />')
    for c in doc_a.components.values():
        if c.designator:
            svg.append(f'<text x="{c.x:.1f}" y="{_sy(c.y) + 8:.1f}" fill="#ffffff" font-size="32" font-family="monospace" text-anchor="middle">{html.escape(c.designator)}</text>')

    html_doc = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>RF-Pilot 跨架构主控升级报告 ({html.escape(plan['target_mcu_part'])})</title>
<style>body{{background:#020617;color:#e2e8f0;font-family:system-ui,sans-serif;padding:24px;}}.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px;margin:16px 0;}}.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:12px;}}.v{{font-size:20px;font-weight:700;color:#38bdf8;margin-top:4px;}}</style>
</head><body>
<h1>RF-Pilot 跨封装/跨架构主控升级报告：{html.escape(plan['old_mcu_part'])} → {html.escape(plan['target_mcu_part'])}</h1>
<div class="grid">
  <div class="card"><div>升级后 4 层板尺寸</div><div class="v">{pcb_res['board_size_mm'][0]}×{pcb_res['board_size_mm'][1]} mm</div></div>
  <div class="card"><div>45° A* 信号布通率</div><div class="v">{pcb_res['nets_routed']}/{pcb_res['nets_total']} ({pcb_res['routability_pct']}%)</div></div>
  <div class="card"><div>内层 GND / 3V3 过孔</div><div class="v">{pcb_res['gnd_plane_vias']} / {pcb_res['v33_plane_vias']}</div></div>
  <div class="card"><div>原理图原生 ERC</div><div class="v">{'PASS (0)' if validation.get('erc_passed') else validation.get('erc_errors')}</div></div>
  <div class="card"><div>PCB 原生 DRC</div><div class="v">{'PASS (0)' if validation.get('drc_passed') and validation.get('drc_total', 0) == 0 else str(validation.get('drc_total')) + ' 项'}</div></div>
  <div class="card"><div>布线总耗时</div><div class="v">{pcb_res['routing_time_s']} s</div></div>
</div>
<div style="background:#0b1120;border:1px solid #1e293b;border-radius:12px;padding:12px;">
  <svg viewBox="{-pad_m:.1f} {-pad_m:.1f} {bw + 2*pad_m:.1f} {bh + 2*pad_m:.1f}" style="width:100%;max-height:760px;">{''.join(svg)}</svg>
</div>
</body></html>"""
    report_html = out_root / "report_upgrade.html"
    report_html.write_text(html_doc, encoding="utf-8")

    return {
        "bom_csv": str(bom_path),
        "board_pins_h": str(pins_h_path),
        "eco_md": str(eco_path),
        "report_html": str(report_html),
    }
