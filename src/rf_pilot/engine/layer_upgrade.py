"""2-Layer Dense PCB -> 4-Layer Reference-Plane & Stackup Upgrade Engine.

Transforms a congested 2-layer EasyEDA Pro project into a production-ready 4-layer board:
1. Adds native EasyEDA V3 inner layers `L15 (Inner1_GND)` and `L17 (Inner2_PWR)` + full 4-layer `LAYER_PHYS`
   (`JLC04161H-3313` thin prepreg `H=3.913 mil`, `er=4.1`);
2. Adds full-board `INNER_GND_PLANE (L15)` & `INNER_PWR_PLANE (L17)` pours (clipping out all `PROHIBIT` antenna keepouts);
3. Connects every SMD GND pad cleanly to `L15` via collision-free `NORMAL GND` vias, then safely strips redundant
   fragmented outer-layer GND tracks (verifying 0 orphaned GND pads!);
4. Slims RF (50Ω) and auto-discovered differential-pair (90Ω/100Ω) traces to their 4-layer target widths using
   `BoardConstraintSet` + collision checks, and adds board-edge `SUTURE` GND shielding vias;
5. Signs off with official `lceda-pro` `format validate` + headless repour + native `DRC`.
"""

from __future__ import annotations

import hashlib
import html
import json
import math
import shutil
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import build_layer_any_ground_geometry, is_ground_net_name, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import PcbDocument, SafeEpcb2Patcher, parse_epcb2
from ..physics.impedance import solve_width_for_impedance_mil
from ..physics.stackups import JLCPCB_STACKUPS
from .constraints import extract_board_constraints
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    _find_orphaned_gnd_pads,
    commit_route_to_doc_and_patcher,
    solve_coupled_diff_pair_width,
)
from .pi_emc import _is_power_net
from .preflight import run_preflight_audit


def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    if p.is_file() and p.suffix.lower() == ".eprj3":
        p = p.parent
    if p.is_dir():
        cands = sorted(p.rglob("*.epcb2"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可用 PCB 文件: {project_path}")


def _solve_single_ended_50ohm_width(stk: Any, target_z0: float = 50.0, freq_ghz: float = 2.45) -> float:
    res = solve_width_for_impedance_mil(target_z0, stk, mode="microstrip", freq_ghz=freq_ghz)
    return round(res.width_mil, 2)


def _detect_primary_power_net(doc: PcbDocument, explicit_net: str = "") -> str:
    if explicit_net:
        return explicit_net
    counts: dict[str, int] = {}
    disp: dict[str, str] = {}
    for p in doc.pads.values():
        if p.net_name and _is_power_net(p.net_name):
            u = p.net_name.strip().upper()
            counts[u] = counts.get(u, 0) + 1
            disp.setdefault(u, p.net_name.strip())
    if not counts:
        return "GND"
    # Prefer 3V3/VCC/5V rail with highest pad fanout
    best_u = max(counts.keys(), key=lambda u: (counts[u], 1 if ("3V3" in u or "3.3V" in u) else 0))
    return disp[best_u]


def _measure_hs_gnd_ref_coverage(doc: PcbDocument, hs_nets: set[str]) -> float:
    if not hs_nets:
        return 100.0
    cu = doc.copper_layer_ids()
    ref_l = next((l for l in cu if l not in (1, 2)), 2)
    ref_gnd = build_layer_any_ground_geometry(doc, ref_l)
    tot, cov = 0.0, 0.0
    for ln in doc.lines.values():
        if ln.net_name.upper() in hs_nets and ln.layer_id == 1:
            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            tot += ls.length
            if not ref_gnd.is_empty:
                cov += ls.intersection(ref_gnd).length
    return round(100.0 * cov / max(tot, 1e-3), 1) if tot > 0 else 100.0


def plan_2layer_to_4layer_upgrade(
    project_path: str | Path,
    *,
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
) -> dict[str, Any]:
    """Strictly read-only planner comparing 2-layer baseline vs 4-layer upgraded stackup & impedance geometry."""
    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    cu_layers = doc.copper_layer_ids()
    if len(cu_layers) >= 4:
        return {
            "ok": False,
            "status": "ALREADY_MULTILAYER",
            "applied": False,
            "current_copper_layers": len(cu_layers),
            "message": f"当前板子已经是 {len(cu_layers)} 层板（铜层 {cu_layers}），无需执行 2 层升 4 层重构。",
        }

    stk4 = JLCPCB_STACKUPS.get(stackup_name) or JLCPCB_STACKUPS["JLC04161H-3313"]
    stk2 = JLCPCB_STACKUPS["JLC02161H-FR4"]
    pwr_net = _detect_primary_power_net(doc, explicit_net=inner_pwr_net)
    cset = extract_board_constraints(doc)
    hs_upper = {h.upper() for h in cset.high_speed_nets} | cset.diff_net_names_upper()

    w50_2l = _solve_single_ended_50ohm_width(stk2, 50.0, 2.45)
    w50_4l = _solve_single_ended_50ohm_width(stk4, 50.0, 2.45)
    gnd_lines_outer = [l for l in doc.lines.values() if is_ground_net_name(l.net_name) and l.layer_id in (1, 2)]
    smd_gnd_pads = [p for p in doc.pads.values() if is_ground_net_name(p.net_name) and p.layer_id in (1, 2)]
    ref_cov_before = _measure_hs_gnd_ref_coverage(doc, hs_upper)

    plan_payload = {
        "current_copper_layers": len(cu_layers),
        "target_copper_layers": 4,
        "target_stackup": stk4.name,
        "inner_gnd_layer": 15,
        "inner_pwr_layer": 17,
        "inner_pwr_net": pwr_net,
        "rf_50ohm_width_2l_mil": w50_2l,
        "rf_50ohm_width_4l_mil": w50_4l,
        "hs_ref_gnd_coverage_before_pct": ref_cov_before,
        "hs_ref_gnd_coverage_target_pct": 100.0,
        "outer_gnd_tracks_replaceable": len(gnd_lines_outer),
        "smd_gnd_pads_to_via_attach": len(smd_gnd_pads),
        "detected_diff_pairs": [d.to_dict() for d in cset.diff_pairs],
        "detected_hs_nets": cset.high_speed_nets,
    }
    plan_hash = hashlib.sha256(json.dumps(plan_payload, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()[:12]
    return {"ok": True, "status": "PLAN_READY", "applied": False, "plan_hash": plan_hash, "upgrade_plan": plan_payload}


def execute_2layer_to_4layer_upgrade(
    project_path: str | Path,
    output_dir: str | Path = "output/upgrade_2l_to_4l",
    *,
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
    strip_redundant_outer_gnd_traces: bool = True,
    retune_rf_and_diff_widths: bool = True,
    add_edge_shield_vias: bool = True,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated 2-layer -> 4-layer stackup, reference-plane, GND via, and impedance upgrade."""
    plan_res = plan_2layer_to_4layer_upgrade(project_path, stackup_name=stackup_name, inner_pwr_net=inner_pwr_net)
    if not plan_res.get("ok"):
        return plan_res
    if confirmed is not True:
        up = plan_res["upgrade_plan"]
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "plan_hash": plan_res["plan_hash"],
            "message": (
                f"已完成 2 层板升 4 层板只读评估（目标叠层 {up['target_stackup']}，50Ω 线宽 {up['rf_50ohm_width_2l_mil']}→{up['rf_50ohm_width_4l_mil']} mil，"
                f"内层 L15=GND / L17={up['inner_pwr_net']}），未改动任何文件。确认后请传入 confirmed=True 执行。"
            ),
            "upgrade_plan": up,
        }

    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    stk4 = JLCPCB_STACKUPS.get(stackup_name) or JLCPCB_STACKUPS["JLC04161H-3313"]
    up = plan_res["upgrade_plan"]
    pwr_net = up["inner_pwr_net"]

    # 1. Add native V3 inner copper layers L15 + L17 & write 4-layer LAYER_PHYS!
    l_gnd, l_pwr = patcher.ensure_4layer_inner_layers("Inner1_GND", f"Inner2_{pwr_net}")
    patcher.write_stackup_layer_phys(stk4.prepreg_h_mil, stk4.er, stk4.loss_tangent, stk4.name)

    # 2. Add full-board inner GND (L15) & PWR (L17) plane pours (automatically clips PROHIBIT antenna keepouts!)
    bpoly = _board_bounds_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        raise ValueError("缺少板框轮廓，无法自动生成 4 层内电层铺铜。")
    bx0, by0, bx1, by1 = bpoly.bounds
    plane_rect = [(bx0 + 18.0, by0 + 18.0), (bx1 - 18.0, by0 + 18.0), (bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
    patcher.add_pour("GND", l_gnd, plane_rect, name="INNER_GND_PLANE", order=0, outline_inset_mil=18.0)
    patcher.add_pour(pwr_net, l_pwr, plane_rect, name=f"INNER_{pwr_net}_PLANE", order=0, outline_inset_mil=18.0)

    plane_poly = parse_complex_polygon(next((p.path for p in doc.pours.values() if p.layer_id == l_gnd and p.net_name.upper() == "GND"), []))
    plane_safe = plane_poly.buffer(-16.0) if (plane_poly is not None and not plane_poly.is_empty) else bpoly.buffer(-22.0)

    # 3. Attach every SMD GND pad cleanly to L15 GND via short stub + NORMAL via
    gnd_vias_added = 0
    grounded_pad_ids: set[str] = set()
    f_obs_all = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2, l_gnd, l_pwr)]
    for pad in list(doc.pads.values()):
        if not is_ground_net_name(pad.net_name) or pad.layer_id not in (1, 2):
            continue
        f_obs_p = _build_foreign_obstacles(doc, {"GND"}, pad.layer_id)
        placed = False
        for dist in (38.0, 50.0, 64.0, 82.0):
            for deg in range(0, 360, 30):
                vx = round(pad.center_x + dist * math.cos(math.radians(deg)), 2)
                vy = round(pad.center_y + dist * math.sin(math.radians(deg)), 2)
                pt = Point(vx, vy)
                if not plane_safe.contains(pt):
                    continue
                if any(pad_to_geometry(op).buffer(21.0).contains(pt) for op in doc.pads.values()):
                    continue
                stub = LineString([(pad.center_x, pad.center_y), (vx, vy)]).buffer(14.0)
                if f_obs_p is not None and not f_obs_p.is_empty and stub.intersects(f_obs_p):
                    continue
                vdisc = pt.buffer(20.0)
                if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                    continue
                if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                    continue
                commit_route_to_doc_and_patcher(
                    doc,
                    patcher,
                    {
                        "segments": [{"net": "GND", "layer": pad.layer_id, "start_x": pad.center_x, "start_y": pad.center_y, "end_x": vx, "end_y": vy, "width_mil": 10.0}],
                        "vias": [{"net": "GND", "x": vx, "y": vy, "hole_mil": 12.0, "diameter_mil": 22.0}],
                    },
                )
                gnd_vias_added += 1
                grounded_pad_ids.add(pad.id)
                placed = True
                break
            if placed:
                break

    # Safely strip redundant fragmented outer-layer GND traces ONLY when endpoints stay grounded (0 orphans!)
    stripped_gnd_lines = 0
    if strip_redundant_outer_gnd_traces:
        # Identify old GND line IDs (before our newly added short stubs!)
        new_stub_vias = {(round(v.center_x, 1), round(v.center_y, 1)) for v in doc.vias.values() if is_ground_net_name(v.net_name)}
        for lid, ln in list(doc.lines.items()):
            if not is_ground_net_name(ln.net_name) or ln.layer_id not in (1, 2):
                continue
            # Keep our brand-new short pad-to-via stubs
            if (round(ln.end_x, 1), round(ln.end_y, 1)) in new_stub_vias and math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) <= 90.0:
                continue
            # Check if removing this line would orphan any ungrounded SMD GND pad
            doc.lines.pop(lid)
            if _find_orphaned_gnd_pads(doc, l_gnd):
                doc.lines[lid] = ln  # Keep to preserve connectivity!
            else:
                patcher.delete_line(lid)
                stripped_gnd_lines += 1

    # 4. Slim/retune RF (50Ω) and auto-discovered differential-pair (90Ω/100Ω) widths to 4-layer stackup!
    retuned_segments = 0
    if retune_rf_and_diff_widths:
        cset4 = extract_board_constraints(doc, preferred_diff_layer=1)
        w50_4l = _solve_single_ended_50ohm_width(stk4, 50.0, 2.45)
        diff_w_by_net: dict[str, float] = {}
        for dp in cset4.diff_pairs:
            w_d, _, _ = solve_coupled_diff_pair_width(doc, layer_id=1, target_zdiff_ohm=dp.target_zdiff_ohm, gap_mil=dp.spacing_mil, freq_ghz=dp.freq_ghz)
            diff_w_by_net[dp.pos_net.upper()] = w_d
            diff_w_by_net[dp.neg_net.upper()] = w_d
        rf_nets = {h.upper() for h in cset4.high_speed_nets if any(k in h.upper() for k in ("RF", "ANT", "LORA", "WIFI"))}
        for ln in list(doc.lines.values()):
            u = ln.net_name.strip().upper()
            target_w: float | None = None
            if u in diff_w_by_net:
                target_w = diff_w_by_net[u]
            elif u in rf_nets:
                target_w = w50_4l
            if target_w is not None and abs(ln.width - target_w) > 0.35:
                f_obs_t = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if f_obs_t is None or f_obs_t.is_empty or not ls.buffer(target_w / 2.0 + 6.0).intersects(f_obs_t):
                    patcher.update_line(ln, width=target_w)
                    ln.width = target_w
                    retuned_segments += 1

    # 5. Perimeter SUTURE GND shielding fence
    edge_vias_added = 0
    if add_edge_shield_vias:
        cands: list[tuple[float, float]] = []
        for y in range(int(by0 + 120), int(by1 - 100), 220):
            cands.append((round(bx0 + 42.0, 1), float(y)))
            cands.append((round(bx1 - 42.0, 1), float(y)))
        for x in range(int(bx0 + 140), int(bx1 - 120), 220):
            cands.append((float(x), round(by0 + 42.0, 1)))
            cands.append((float(x), round(by1 - 42.0, 1)))
        f_obs_e = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2, l_gnd, l_pwr)]
        for sx, sy in cands:
            pt = Point(sx, sy)
            if not plane_safe.contains(pt):
                continue
            if any(pad_to_geometry(p).buffer(18.0).contains(pt) for p in doc.pads.values()):
                continue
            if any(not o.is_empty and pt.buffer(20.0).intersects(o) for o in f_obs_e):
                continue
            if any(math.hypot(sx - ev.center_x, sy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                continue
            patcher.add_via(sx, sy, net_name="GND", hole_diameter=12.0, via_diameter=22.0, via_type="SUTURE")
            edge_vias_added += 1

    # 6. Write patched 4-layer project & validate with official lceda-pro!
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj = out_root / "patched_project"
    if patched_proj.exists():
        shutil.rmtree(patched_proj)
    out_epcb2 = patcher.write_to_project(patched_proj)
    out_eprj3 = next(patched_proj.glob("*.eprj3"), None)
    from .cross_pkg_upgrade import _sanitize_v3_schema_files

    _sanitize_v3_schema_files(Path("__none__"), out_epcb2)

    validation: dict[str, Any] = {"format_ok": False, "pcb_format_errors": 0, "drc_ran": False, "drc_passed": False, "drc_clearance": 0, "drc_total": 0}
    if validate_erc_drc and detect_lceda_executable() is not None:
        cli = LcedaCli()
        fv = cli.format_validate(out_epcb2)
        validation["pcb_format_errors"] = fv.error_count
        validation["format_ok"] = fv.ok
        if fv.ok and out_eprj3 is not None:
            drc = cli.run_native_drc(out_eprj3, headless=True, rebuild_copper=True, save_after_rebuild=True)
            validation.update({"drc_ran": drc.ran, "drc_passed": drc.passed, "drc_clearance": drc.clearance_error_count, "drc_total": drc.total_leaf_errors})

    final_doc = parse_epcb2(out_epcb2)
    cset_final = extract_board_constraints(final_doc)
    hs_upper = {h.upper() for h in cset_final.high_speed_nets} | cset_final.diff_net_names_upper()
    ref_cov_after = _measure_hs_gnd_ref_coverage(final_doc, hs_upper)
    pf_after = run_preflight_audit(final_doc)

    eco_path = out_root / "ECO.md"
    eco_path.write_text(
        f"# 2 层板升 4 层板工程变更单 (ECO)\n\n"
        f"- **叠层升级**：2 层 FR4 → 4 层 `{stk4.name}`（`L1 / L{l_gnd} GND / L{l_pwr} {pwr_net} / L2`）\n"
        f"- **50Ω 射频线宽瘦身**：`{up['rf_50ohm_width_2l_mil']} mil` → `{up['rf_50ohm_width_4l_mil']} mil`\n"
        f"- **参考地覆盖率**：`{up['hs_ref_gnd_coverage_before_pct']}%` → **`{ref_cov_after}%`**\n"
        f"- **施工统计**：新增内层 GND 过孔 `{gnd_vias_added}`、清理外层冗余地线 `{stripped_gnd_lines}`、调准阻抗线段 `{retuned_segments}`、板边屏蔽地孔 `{edge_vias_added}`\n"
        f"- **官方校验**：`format_ok={validation['format_ok']}` | `drc_clearance={validation['drc_clearance']}` | `drc_total={validation['drc_total']}`\n",
        encoding="utf-8",
    )

    rep_path = out_root / "report_4layer_upgrade.html"
    rep_path.write_text(
        f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>2L to 4L Upgrade Report</title></head>"
        f"<body style='font-family:sans-serif;background:#0f172a;color:#e2e8f0;padding:24px'>"
        f"<h1>RF-Pilot 2 层板一键升 4 层板报告 ({html.escape(stk4.name)})</h1>"
        f"<p>参考地覆盖率: <b>{up['hs_ref_gnd_coverage_before_pct']}% → {ref_cov_after}%</b> | "
        f"50Ω 线宽: <b>{up['rf_50ohm_width_2l_mil']} → {up['rf_50ohm_width_4l_mil']} mil</b> | "
        f"Format OK: <b>{validation['format_ok']}</b> | Native DRC: <b>{validation['drc_total']}</b></p>"
        f"</body></html>",
        encoding="utf-8",
    )

    return {
        "ok": True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "output_project_dir": str(patched_proj),
        "output_epcb2": str(out_epcb2),
        "deliverables": {"eco_md": str(eco_path), "report_html": str(rep_path)},
        "summary": {
            "copper_layers_before": 2,
            "copper_layers_after": len(final_doc.copper_layer_ids()),
            "stackup_name": stk4.name,
            "inner_gnd_layer": l_gnd,
            "inner_pwr_layer": l_pwr,
            "inner_pwr_net": pwr_net,
            "rf_50ohm_width_before_mil": up["rf_50ohm_width_2l_mil"],
            "rf_50ohm_width_after_mil": up["rf_50ohm_width_4l_mil"],
            "hs_ref_gnd_coverage_before_pct": up["hs_ref_gnd_coverage_before_pct"],
            "hs_ref_gnd_coverage_after_pct": ref_cov_after,
            "gnd_plane_vias_added": gnd_vias_added,
            "outer_gnd_tracks_stripped": stripped_gnd_lines,
            "impedance_segments_retuned": retuned_segments,
            "edge_shield_vias_added": edge_vias_added,
            "preflight_critical_after": pf_after.confirmed_critical_count,
        },
        "validation": validation,
    }
