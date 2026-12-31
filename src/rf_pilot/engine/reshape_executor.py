"""Whole-Board Reshape Confirmation-Gated Executor (`execute_board_reshape`).

Split cleanly from `reshape_planner.py` so planning (`plan_board_reshape`) and
execution (`execute_board_reshape`) each remain modular and easy to audit.

Monkeypatch compatibility invariant:
- Hookable helpers (`plan_added_passive_auto_connections`, `detect_lceda_executable`,
  `LcedaCli`, `search_lcsc_components`, `plan_board_reshape`,
  `compute_source_fingerprint`, `_try_parse_sch`, `_sch_spot_collides_with_pins_or_wires`)
  are resolved dynamically through `reshape_planner` so existing test monkeypatches on
  `rf_pilot.engine.reshape_planner.*` keep intercepting execution transparently.
"""

from __future__ import annotations

import json
import logging
import re
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point

from rf_pilot.eprj3.parser import PcbDocument, SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher
from rf_pilot.physics.impedance import max_stitching_via_pitch_mil, solve_width_for_impedance_mil
from rf_pilot.physics.stackups import resolve_stackup
from rf_pilot.report.html_report import generate_preflight_html_report
from .analyzer import analyze_rf_pcb, detect_antenna_zone
from .board_expansion import execute_pcb_geometry_fix_op
from .board_surgery import (
    _render_eco_markdown,
    export_jlcpcb_smt_bom_csv,
    generate_firmware_pin_header,
)
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .gpio_remap import apply_gpio_remap_item
from .mcu_swap import verify_post_mcu_swap_convergence
from .mutation_guard import evaluate_reshape_mutation_guard, precheck_bom_swap_pad_geometry, snapshot_pad_nets
from .power_upgrade import _pick_free_sch_spot
from .preflight import run_preflight_audit


def _apply_rf_or_diff_to_patcher(
    doc: PcbDocument,
    pcb_patcher: SafeEpcb2Patcher,
    params: dict[str, Any],
    live_pcb_ops: dict[str, list[Any]],
) -> tuple[str, dict[str, Any]]:
    """Apply collision-safe RF or differential pair optimizations directly onto `pcb_patcher`."""
    kind = str(params.get("kind") or "rf").lower()
    if kind == "diff_pair":
        pos_net = str(params.get("pos_net") or "USB_DP")
        neg_net = str(params.get("neg_net") or "USB_DM")
        target_z = float(params.get("target_zdiff_ohm") or 90.0)
        min_clr = float(params.get("min_clearance_mil") or 5.5)
        diag = analyze_diff_pair(doc, pos_net=pos_net, neg_net=neg_net, target_zdiff_ohm=target_z)
        target_w = diag.recommended_width_mil
        updated = 0
        for net_n in (pos_net, neg_net):
            for ln in doc.net_lines(net_n):
                if ln.locked:
                    continue
                f_obs = _build_foreign_obstacles(doc, {pos_net, neg_net}, ln.layer_id)
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                safe_w = target_w
                if not f_obs.is_empty:
                    max_w = 2.0 * (seg_ls.distance(f_obs) - min_clr)
                    if max_w < safe_w:
                        safe_w = max(ln.width, round(max(4.0, max_w), 2))
                if abs(ln.width - safe_w) > 0.2:
                    pcb_patcher.update_line(ln, width=round(safe_w, 4))
                    live_pcb_ops["line_width_updates"].append(
                        {
                            "id": ln.id,
                            "net": ln.net_name,
                            "layer": ln.layer_id,
                            "start_x": ln.start_x,
                            "start_y": ln.start_y,
                            "end_x": ln.end_x,
                            "end_y": ln.end_y,
                            "width_mil": round(safe_w, 4),
                        }
                    )
                    updated += 1
        return f"差分对 ({pos_net}/{neg_net}) 调宽 {updated} 段至目标 {target_z:g}Ω", {"updated_segments": updated}

    import math
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from rf_pilot.eprj3.geometry import pad_to_geometry
    from .rf_board_polish import polish_rf_net_cpwg_and_geometry

    net_name = str(params.get("net_name") or "RF_ANT")
    freq_ghz = float(params.get("freq_ghz") or 2.45)
    target_z0 = float(params.get("target_z0_ohm") or 50.0)
    min_clr = float(params.get("min_clearance_mil") or 6.0)
    coplanar_gap = params.get("coplanar_gap_mil")
    use_gap_in = float(coplanar_gap) if coplanar_gap is not None else 8.0
    polish_res = polish_rf_net_cpwg_and_geometry(
        doc,
        pcb_patcher,
        net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0,
        coplanar_gap_mil=use_gap_in,
        min_clearance_mil=min_clr,
    )
    target_w = float(polish_res.get("target_width_mil") or 10.0)
    tuned = int(polish_res.get("tuned_segments") or 0)
    rf_lines = doc.net_lines(net_name)
    primary_layer = rf_lines[0].layer_id if rf_lines else 1
    rep = analyze_rf_pcb(doc, net_name=net_name, freq_ghz=freq_ghz, target_z0_ohm=target_z0, coplanar_gap_mil=polish_res.get("coplanar_gap_mil"))

    # Add antenna keepout if missing (skip for digital HS single-ended `rf_single` mode)
    ant_added = 0
    if str(params.get("mode") or "").strip().lower() != "rf_single" and not rep.has_antenna_keepout:
        ant_rect = detect_antenna_zone(doc)
        if ant_rect is not None:
            pcb_patcher.add_keepout_region(layer_id=primary_layer, rect_xywh=ant_rect, name="RF_ANT_KEEPOUT")
            ax, ay, aw, ah = ant_rect
            live_pcb_ops["create_keepout_regions"].append(
                {"name": "RF_ANT_KEEPOUT", "layers": [primary_layer], "coords": [[ax, ay], [ax + aw, ay], [ax + aw, ay + ah], [ax, ay + ah]]}
            )
            ant_added = 1

    # Add stitching vias if missing (check foreign obstacles across ALL copper layers + ALL pad annular rings)
    stackup = resolve_stackup(doc, None)
    imp = solve_width_for_impedance_mil(target_z0, stackup, freq_ghz=freq_ghz)
    pitch = min(max_stitching_via_pitch_mil(freq_ghz, imp.er_eff, fraction=20.0) * 0.72, 85.0)
    board_poly = _board_bounds_polygon(doc)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    gnd_all_layer_obs = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in copper_layers]
    all_pads_clr = unary_union(
        [
            Point(p.center_x, p.center_y).buffer(0.5 * math.hypot(pg.bounds[2] - pg.bounds[0], pg.bounds[3] - pg.bounds[1]) + 12.0 + 8.0)
            for p in doc.pads.values()
            for pg in (pad_to_geometry(p),)
        ]
    ) if doc.pads else Polygon()
    existing_gnd = [Point(v.center_x, v.center_y) for v in doc.net_vias("GND")]
    vias_added = 0
    for ln in rf_lines:
        ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if ls.length < 30.0:
            continue
        for k in range(max(1, int(ls.length / pitch)) + 1):
            d = min(18.0 + k * pitch, ls.length - 12.0)
            if d <= 0 or d >= ls.length:
                continue
            pt = ls.interpolate(d)
            dx = (ln.end_x - ln.start_x) / ls.length
            dy = (ln.end_y - ln.start_y) / ls.length
            nx, ny = -dy, dx
            offset = max(target_w, ln.width) / 2.0 + 8.0 + 11.811 + 2.0
            for side in (-1.0, 1.0):
                cx, cy = pt.x + side * offset * nx, pt.y + side * offset * ny
                cand = Point(cx, cy)
                if board_poly is not None and not board_poly.buffer(-15.0).contains(cand.buffer(12.0)):
                    continue
                if not all_pads_clr.is_empty and all_pads_clr.contains(cand):
                    continue
                if any((not obs.is_empty and cand.buffer(12.0).distance(obs) < min_clr) for obs in gnd_all_layer_obs):
                    continue
                if any(cand.distance(ep) < 35.0 for ep in existing_gnd):
                    continue
                pcb_patcher.add_stitching_via(cx, cy, net_name="GND")
                existing_gnd.append(cand)
                live_pcb_ops["create_vias"].append({"net": "GND", "x": round(cx, 2), "y": round(cy, 2), "suture": True})
                vias_added += 1

    return (
        f"射频网络 '{net_name}' 优化: 调宽 {tuned} 段 -> {target_w} mil, 缝合过孔 +{vias_added}, 天线禁区 +{ant_added}",
        {"tuned_segments": tuned, "vias_added": vias_added, "antenna_keepouts_added": ant_added, **polish_res},
    )


_RK_PIN_RE = re.compile(r"(?:^|[^A-Z0-9])(GPIO\d+_[A-D][0-7])(?=$|[^A-Z0-9]|_[UDZ](?:$|[^A-Z0-9])|_)", re.IGNORECASE)
_STM32_PIN_RE = re.compile(r"(?:^|[^A-Z0-9])(P[A-K](?:1[0-5]|[0-9]))(?=$|[^A-Z0-9]|_)", re.IGNORECASE)
_GPIO_EXPLICIT_RE = re.compile(r"(?:^|[^A-Z0-9])(GPIO\d{1,2})(?=$|[^A-Z0-9])", re.IGNORECASE)
_IO_SHORTHAND_RE = re.compile(r"(?:^|[^A-Z0-9_])(IO\d{1,2})(?=$|[^A-Z0-9])", re.IGNORECASE)
_MCU_HINT_RE = re.compile(r"\b(?:STM32|ESP32|RP2040|NRF52|CH32|GD32|RK35\d{2}|ATMEGA)", re.IGNORECASE)


def _extract_logical_pin_token(raw_text: str) -> str:
    """Extract canonical logical MCU pin token (`GPIO1_B2`, `PA7`, `GPIO35`) with family priority."""
    s = str(raw_text or "").strip()
    if not s:
        return ""
    if m_rk := _RK_PIN_RE.search(s):
        return m_rk.group(1).upper()
    if m_st := _STM32_PIN_RE.search(s):
        return m_st.group(1).upper()
    if m_gp := _GPIO_EXPLICIT_RE.search(s):
        return m_gp.group(1).upper()
    if m_io := _IO_SHORTHAND_RE.search(s):
        return f"GPIO{m_io.group(1)[2:]}"
    return ""


def _resolve_logical_mcu_pin(
    doc: PcbDocument,
    mcu_des: str,
    pad_num: str,
    *,
    sch_doc: Any | None = None,
    explicit_name: str = "",
    explicit_gpio: Any = None,
    pad_overridden: bool = False,
) -> str:
    """Resolve logical MCU pin (`PA9`, `GPIO11`, `GPIO1_B2`) from real board/schematic pinout first."""
    mcu_u = str(mcu_des or "").strip().upper()
    pad_s = str(pad_num or "").strip()

    # 1. Ground truth from actual PCB `component_pin_meta` for `pad_num` (never stale under `--set to_pin=...`)
    if mcu_u and pad_s:
        mcu_cid = next(
            (cid for cid, c in doc.components.items() if (c.designator or "").strip().upper() == mcu_u),
            None,
        )
        if mcu_cid is not None:
            meta = doc.component_pin_meta.get(mcu_cid, {}).get(pad_s)
            raw_nm = str(meta.get("name") or meta.get("pinName") or "") if isinstance(meta, dict) else str(meta or "")
            if tok := _extract_logical_pin_token(raw_nm):
                return tok

    # 2. Fallback to schematic symbol pin name when `.epcb2` has no `component_pin_meta`
    if sch_doc is not None and mcu_u and pad_s:
        try:
            pin_obj, _ = sch_doc.get_component_pin_info(mcu_des, pad_s)
            if pin_obj is not None:
                if tok := _extract_logical_pin_token(getattr(pin_obj, "pin_name", "") or ""):
                    return tok
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            logging.getLogger(__name__).debug("Schematic pin lookup failed for %s.%s: %s", mcu_des, pad_s, exc)

    # 3. Planner-supplied hints ONLY when the user did NOT override `to_pin`
    if not pad_overridden:
        if tok := _extract_logical_pin_token(explicit_name):
            return tok
        if explicit_gpio is not None and str(explicit_gpio).strip().isdigit():
            return f"GPIO{int(str(explicit_gpio).strip())}"

    # 4. Physical pad token itself if already named like `PA9` / `GPIO10`
    return _extract_logical_pin_token(pad_s)


def _infer_board_target_mcu(
    after_doc: PcbDocument,
    plan: dict[str, Any],
    remapped_mcus: list[str],
) -> str:
    """Infer concrete MCU part number (e.g. `ESP32-S3-WROOM-1-N16R8`) from swap summary or PCB components."""
    ms = plan.get("mcu_swap_summary") or {}
    for k in ("target_mcu", "current_mcu"):
        val = str(ms.get(k) or "").strip()
        if val:
            return val
    des_map = {(c.designator or "").strip().upper(): c for c in after_doc.components.values() if c.designator}
    cand_comps = [des_map[d.upper()] for d in remapped_mcus if d.upper() in des_map]
    cand_comps.extend(c for c in after_doc.components.values() if c not in cand_comps)
    for comp in cand_comps:
        for ak in ("Manufacturer Part", "DeviceName", "Value", "Name", "Device"):
            raw = str(comp.attrs.get(ak) or "").strip()
            if raw.startswith("{"):
                try:
                    raw = str(json.loads(raw).get("name") or "").strip()
                except (ValueError, TypeError, AttributeError):
                    pass
            if raw and _MCU_HINT_RE.search(raw):
                return raw
    return ""


def _sync_firmware_after_reshape(
    firmware_path: str | Path,
    patched_proj_dir: Path,
    before_proj_path: Path,
    fw_pin_migrations: list[dict[str, str]],
    out_root: Path,
    *,
    gpio_remaps_executed: int = 0,
    target_mcu: str = "",
    force_target_mcu: bool = False,
) -> dict[str, Any]:
    """Run non-destructive `sync_firmware_pinmux` after reshape GPIO remaps, emitting `pinmux_diff.patch`."""
    from .fw_pinmux_sync import parse_firmware_pinmux, sync_firmware_pinmux, validate_pinmux_and_dma

    fw_src = Path(firmware_path)
    try:
        if not fw_src.is_file():
            raise FileNotFoundError(f"Firmware pinmux file not found: {fw_src}")
        pre_peek = parse_firmware_pinmux(fw_src)
        eff_target = target_mcu if (force_target_mcu or not pre_peek.mcu_name) else ""

        # If no `gpio_remap` item executed in this reshape run, perform read-only validation without
        # forcibly patching firmware against un-remapped/rejected PCB pins or emitting 0-byte patches.
        if gpio_remaps_executed == 0 and not fw_pin_migrations:
            v_rep = validate_pinmux_and_dma(pre_peek, target_mcu=eff_target or pre_peek.mcu_name)
            compact_f = [
                {"code": f.code, "severity": f.severity, "signal": f.signal, "pin": f.pin, "message": f.message}
                for f in v_rep.findings
            ]
            return {
                "ok": True,
                "firmware_path": str(fw_src),
                "format_kind": pre_peek.format_kind,
                "mcu_name": v_rep.mcu_name or eff_target or pre_peek.mcu_name,
                "mcu_family": v_rep.mcu_family or pre_peek.mcu_family,
                "valid": bool(v_rep.valid),
                "changed": False,
                "applied_in_place": False,
                "gpio_remaps_applied": 0,
                "skipped_reason": "no_gpio_remap_executed",
                "critical_count": sum(1 for f in v_rep.findings if f.severity == "CRITICAL"),
                "applied_migrations": [],
                "dma_resolutions": list(v_rep.dma_resolutions),
                "skipped_locked_migrations": [],
                "post_validation_findings": compact_f,
                "artifacts": {},
                "patch_line_count": 0,
            }

        res = sync_firmware_pinmux(
            firmware_path=fw_src,
            project_path=patched_proj_dir,
            before_project_path=before_proj_path if before_proj_path.exists() else None,
            pin_migrations=fw_pin_migrations or None,
            target_mcu=eff_target,
            output_dir=out_root / "firmware_sync",
            apply_in_place=False,
        )
        patch_lines = str(res.get("patch_text") or "").splitlines()
        post_findings = [
            {k: str(f.get(k) or "") for k in ("code", "severity", "signal", "pin", "message")}
            for f in ((res.get("post_validation") or {}).get("findings") or [])
        ]
        return {
            "ok": True,
            "firmware_path": str(fw_src),
            "format_kind": res.get("format_kind"),
            "mcu_name": res.get("mcu_name"),
            "mcu_family": res.get("mcu_family"),
            "valid": bool(res.get("valid")),
            "changed": bool(res.get("changed")),
            "applied_in_place": False,
            "gpio_remaps_applied": max(int(gpio_remaps_executed), len(fw_pin_migrations)),
            "critical_count": int(res.get("critical_count") or 0),
            "applied_migrations": list(res.get("applied_migrations") or []),
            "dma_resolutions": list(res.get("dma_resolutions") or []),
            "skipped_locked_migrations": list(res.get("skipped_locked_migrations") or []),
            "post_validation_findings": post_findings,
            "artifacts": dict(res.get("artifacts") or {}),
            "patch_line_count": len(patch_lines),
        }
    except (FileNotFoundError, ValueError, OSError) as exc:
        logging.getLogger(__name__).warning("Post-reshape firmware pinmux sync failed for %s: %s", fw_src, exc)
        return {
            "ok": False,
            "firmware_path": str(fw_src),
            "error": str(exc),
            "applied_in_place": False,
        }


def execute_board_reshape(
    project_path: str | Path,
    output_dir: str | Path,
    plan_path: str | Path | None = None,
    plan_dict: dict[str, Any] | None = None,
    confirmed: bool = False,
    approved_item_ids: list[str] | None = None,
    rejected_item_ids: list[str] | None = None,
    item_overrides: dict[str, dict[str, Any]] | None = None,
    expected_plan_hash: str | None = None,
    allow_session_mismatch: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
    firmware_path: str | Path | None = None,
) -> dict[str, Any]:
    """Execute engineer-confirmed reshape items across SCH + PCB + BOM with strict safety gates."""
    from . import reshape_planner as _rp

    # Load plan (read-only) so CONFIRMATION_REQUIRED can return pending_items & plan_hash
    if plan_dict is not None:
        plan = dict(plan_dict)
    elif plan_path is not None:
        plan = json.loads(Path(plan_path).read_text(encoding="utf-8"))
    else:
        plan = _rp.plan_board_reshape(project_path, live_session_id=live_session_id)

    items_list: list[dict[str, Any]] = [dict(it) for it in (plan.get("items") or [])]

    # 1. MANDATORY STRICT CONFIRMATION GATE (must be literal bool True!)
    if confirmed is not True:
        pending = [
            {
                "item_id": it.get("item_id"),
                "tier": it.get("tier"),
                "title": it.get("title"),
                "automatable": it.get("automatable"),
                "selected_by_default": it.get("selected_by_default"),
            }
            for it in items_list
        ]
        return {
            "status": "CONFIRMATION_REQUIRED",
            "executed": False,
            "message": (
                "未检测到工程师显式确认（confirmed 必须为布尔值 True）。"
                "系统已拦截本次执行，未对工程文件或嘉立创EDA画布做任何修改。"
            ),
            "plan_id": plan.get("plan_id"),
            "plan_hash": plan.get("plan_hash"),
            "pending_items": pending,
        }

    # 2. Plan hash guard
    actual_hash = str(plan.get("plan_hash") or "").strip()
    if expected_plan_hash is not None and str(expected_plan_hash).strip() != actual_hash:
        return {
            "status": "PLAN_HASH_MISMATCH",
            "executed": False,
            "message": f"方案校验哈希不一致（期望 {expected_plan_hash} != 方案 {actual_hash}），请重新生成或核对重塑方案。",
            "expected_plan_hash": expected_plan_hash,
            "actual_plan_hash": actual_hash,
        }

    # 3. Source fingerprint freshness guard
    proj_p = Path(project_path)
    expected_fp = str(plan.get("source_fingerprint") or "").strip()
    if plan.get("source_mode", "offline_project") == "offline_project" and expected_fp and proj_p.exists():
        current_fp = _rp.compute_source_fingerprint(proj_p)
        if current_fp and current_fp != expected_fp:
            return {
                "status": "STALE_SOURCE_MISMATCH",
                "executed": False,
                "message": (
                    f"源工程文件在生成方案后发生了变更（规划时指纹 {expected_fp} != 当前指纹 {current_fp}），"
                    f"请重新运行 plan_board_reshape 以防覆盖最新改动。"
                ),
                "expected_source_fingerprint": expected_fp,
                "current_source_fingerprint": current_fp,
            }

    # 4. Live session & tab mismatch guard
    target_sid = live_session_id or plan.get("live_session_id")
    if apply_to_live_easyeda and not allow_session_mismatch:
        plan_sid = plan.get("live_session_id")
        plan_pcb_uuid = str(plan.get("source_pcb_uuid") or "").strip()
        if not target_sid:
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": "开启 apply_to_live_easyeda=True 时必须指定明确的 live_session_id（或使用 allow_session_mismatch=True）。",
            }
        if plan_sid and str(target_sid) != str(plan_sid):
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": f"实机目标会话不匹配：方案绑定会话 '{plan_sid}'，但请求写入 '{target_sid}'，已拒绝跨窗口修改。",
                "plan_live_session_id": plan_sid,
                "requested_live_session_id": target_sid,
            }
        try:
            cli_chk = _rp.LcedaCli()
            alive = [s for s in cli_chk.list_sessions() if s.get("status") == "alive"]
            matched_sess = next((s for s in alive if str(s.get("sessionId")) == str(target_sid)), None)
            if matched_sess is None:
                return {
                    "status": "LIVE_SESSION_MISMATCH",
                    "executed": False,
                    "message": f"目标嘉立创EDA会话 '{target_sid}' 未处于运行状态。",
                    "requested_live_session_id": target_sid,
                }
            if plan_pcb_uuid:
                probe = cli_chk.invoke(
                    str(target_sid),
                    "const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) ? await eda.dmt_Pcb.getAllPcbsInfo() : []; "
                    "const cur = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo) ? await eda.dmt_SelectControl.getCurrentDocumentInfo() : null; "
                    "return { pcbs: (pcbs||[]).map(p=>p.uuid), curUuid: cur ? cur.uuid : '' };",
                    timeout=20,
                )
                pval = probe.get("value") or {}
                pcb_uuids = [str(u) for u in (pval.get("pcbs") or [])]
                if pcb_uuids and plan_pcb_uuid not in pcb_uuids:
                    return {
                        "status": "LIVE_SESSION_MISMATCH",
                        "executed": False,
                        "message": f"活跃会话 '{target_sid}' 打开的工程 PCB UUID ({pcb_uuids}) 与方案记录 ({plan_pcb_uuid}) 不一致，已阻止误改其他页签！",
                        "plan_pcb_uuid": plan_pcb_uuid,
                        "active_pcb_uuids": pcb_uuids,
                    }
        except Exception as exc:
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": f"无法校验目标嘉立创EDA会话 '{target_sid}': {exc}",
            }

    # 5. Item selection & parameter override validation (before any mutation)
    items_by_id = {str(it.get("item_id")): it for it in items_list}
    rejected_set = {str(x).strip() for x in (rejected_item_ids or [])}
    skipped_items: list[dict[str, Any]] = []

    if approved_item_ids is not None:
        approved_order = [str(x).strip() for x in approved_item_ids]
        candidate_items: list[dict[str, Any]] = []
        for aid in approved_order:
            if aid not in items_by_id:
                skipped_items.append({"item_id": aid, "reason": "item_id_not_found"})
                continue
            if aid in rejected_set:
                skipped_items.append({"item_id": aid, "reason": "explicitly_rejected"})
                continue
            candidate_items.append(dict(items_by_id[aid]))
    else:
        candidate_items = []
        for it in items_list:
            iid = str(it.get("item_id"))
            if iid in rejected_set:
                skipped_items.append({"item_id": iid, "reason": "explicitly_rejected"})
                continue
            if it.get("selected_by_default"):
                candidate_items.append(dict(it))

    selected_items: list[dict[str, Any]] = []
    for it in candidate_items:
        if not it.get("automatable") or it.get("execution_mode") == "manual_only":
            skipped_items.append(
                {
                    "item_id": it.get("item_id"),
                    "title": it.get("title"),
                    "reason": "manual_only_not_automatable",
                }
            )
            continue
        selected_items.append(it)

    # Validate item_overrides strictly against each item's adjustable_fields
    if item_overrides:
        selected_by_id = {str(it["item_id"]): it for it in selected_items}
        for ov_id, ov_vals in item_overrides.items():
            if ov_id not in items_by_id:
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"参数覆盖目标条目 '{ov_id}' 不存在。",
                    "item_id": ov_id,
                }
            target_it = selected_by_id.get(ov_id) or items_by_id[ov_id]
            allowed = set(target_it.get("adjustable_fields") or [])
            if not isinstance(ov_vals, dict):
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"条目 '{ov_id}' 的覆盖参数必须为字典。",
                    "item_id": ov_id,
                }
            bad_keys = [k for k in ov_vals.keys() if k not in allowed]
            if bad_keys:
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"条目 '{ov_id}' 不允许覆盖参数 {bad_keys}（仅允许：{sorted(allowed)}）。",
                    "item_id": ov_id,
                    "invalid_keys": bad_keys,
                    "allowed_fields": sorted(allowed),
                }
            orig_params = dict(target_it.get("params") or {})
            new_params = dict(orig_params)
            new_params.update(ov_vals)
            # If engineer overrode lcsc_id on bom_3way_sync, refresh catalog specs when not explicitly overridden
            if "lcsc_id" in ov_vals and target_it.get("execution_mode") == "bom_3way_sync":
                cid_over = str(ov_vals["lcsc_id"]).strip().upper()
                srch = _rp.search_lcsc_components(keyword=cid_over, limit=3)
                hit = next((c for c in (srch.get("candidates") or []) if str(c.get("lcsc_id", "")).upper() == cid_over), None)
                if hit:
                    for k_src, k_dst in (
                        ("mpn", "mpn"),
                        ("manufacturer", "manufacturer"),
                        ("value", "value"),
                        ("voltage_rating", "voltage_rating"),
                        ("jlcpcb_part_class", "jlcpcb_part_class"),
                    ):
                        if k_dst not in ov_vals and hit.get(k_src):
                            new_params[k_dst] = hit[k_src]
            changed_keys = {k for k in ov_vals.keys() if new_params.get(k) != orig_params.get(k)}
            target_it["_changed_override_fields"] = sorted(
                set(target_it.get("_changed_override_fields") or []) | changed_keys
            )
            target_it["params"] = new_params

    # 6. Execute offline deterministic patching pipeline
    epcb2_src = find_epcb2_files(proj_p)[0]
    doc = parse_epcb2(epcb2_src)
    sch_doc = _rp._try_parse_sch(proj_p)
    before_rep = run_preflight_audit(doc)
    before_pad_snap = snapshot_pad_nets(doc)

    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc) if sch_doc is not None else None

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    des_to_comp = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}
    sch_replacements_by_des: dict[str, dict[str, str]] = {}

    live_sch_ops: dict[str, list[Any]] = {
        "update_component_attrs": [],
        "add_components": [],
        "add_wires": [],
        "remap_component_pins": [],
    }
    live_pcb_ops: dict[str, list[Any]] = {
        "line_width_updates": [],
        "delete_line_ids": [],
        "delete_line_specs": [],
        "create_lines": [],
        "create_vias": [],
        "create_keepout_regions": [],
    }
    live_pour_sync_ops: dict[str, Any] = {
        "pour_updates": [],
        "create_pours": [],
        "pad_net_updates": [],
        "import_changes_from_sch": False,
    }

    executed_items: list[dict[str, Any]] = []
    eco_actions: list[dict[str, Any]] = []
    eco_warnings: list[str] = []
    bom_recs: list[dict[str, Any]] = []
    fw_pin_migrations: list[dict[str, str]] = []
    gpio_remaps_executed = 0
    remapped_mcus: list[str] = []
    stackup_written: str | None = None

    # Sort execution order: bom_3way_sync -> gpio_remap -> sch_primitive_patch -> pcb_geometry_fix -> pcb_pour_reshape -> rf_or_diff_fix
    exec_order = {
        "bom_3way_sync": 0,
        "gpio_remap": 1,
        "sch_primitive_patch": 2,
        "pcb_geometry_fix": 3,
        "pcb_pour_reshape": 4,
        "rf_or_diff_fix": 5,
    }
    selected_sorted = sorted(selected_items, key=lambda it: exec_order.get(str(it.get("execution_mode")), 9))
    batch_frame_rects: list[tuple[float, float, float, float]] = []

    for it in selected_sorted:
        mode = str(it.get("execution_mode"))
        params = dict(it.get("params") or {})
        iid = str(it.get("item_id"))

        if mode == "bom_3way_sync":
            des = str(params.get("designator") or "").strip()
            if not des:
                skipped_items.append({"item_id": iid, "reason": "missing_designator"})
                continue
            comp = des_to_comp.get(des.upper())
            pad_chk = precheck_bom_swap_pad_geometry(doc, des, params.get("target_footprint_pads"))
            if pad_chk is not None and not pad_chk["compatible"]:
                skipped_items.append({"item_id": iid, "reason": pad_chk["reason"], "pad_geometry_check": pad_chk})
                eco_warnings.append(f"[{iid}] 拦截 {des} 同封装换料：{pad_chk['summary']}")
                continue
            new_val = str(params.get("value") or "").strip()
            new_lcsc = str(params.get("lcsc_id") or "").strip()
            cur_val = str((comp.attrs.get("Value") if comp is not None else "") or "").strip()
            cur_lcsc = str(
                (comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or comp.attrs.get("LCSC") or "")
                if comp is not None
                else ""
            ).strip()
            if new_val and cur_val and new_val.upper() != cur_val.upper() and not new_lcsc and cur_lcsc:
                skipped_items.append({"item_id": iid, "reason": "value_change_requires_matching_lcsc_id"})
                eco_warnings.append(
                    f"[{iid}] 拒绝无匹配 LCSC 料号直接改写 {des} Value ({cur_val} → {new_val})，防止保留旧料号 {cur_lcsc} 导致 SMT 错贴。"
                )
                continue
            attr_updates: dict[str, str] = {}
            if new_val:
                attr_updates["Value"] = new_val
            if params.get("voltage_rating"):
                attr_updates["Voltage Rating"] = str(params["voltage_rating"])
            if new_lcsc:
                attr_updates["Supplier Part"] = new_lcsc
                attr_updates["Supplier"] = "LCSC"
            new_mpn = str(params.get("mpn") or "").strip()
            if new_mpn:
                attr_updates["Manufacturer Part"] = new_mpn
            cur_lpn = str((comp.attrs.get("LCSC Part Name") if comp is not None else "") or "").strip()
            if params.get("lcsc_part_name"):
                attr_updates["LCSC Part Name"] = str(params["lcsc_part_name"]).strip()
            elif (new_val or new_mpn) and (cur_lpn or new_mpn):
                eff_v = new_val or cur_val
                attr_updates["LCSC Part Name"] = f"{eff_v} {new_mpn}".strip() if (eff_v and new_mpn and eff_v.upper() not in new_mpn.upper()) else (new_mpn or eff_v)
            if params.get("manufacturer"):
                attr_updates["Manufacturer"] = str(params["manufacturer"])
            if params.get("jlcpcb_part_class"):
                attr_updates["JLCPCB Part Class"] = str(params["jlcpcb_part_class"])

            if comp is not None and attr_updates:
                pcb_patcher.update_component_attrs(comp, attr_updates)
                for ak, av in attr_updates.items():
                    comp.attrs[ak] = av

            if sch_patcher is not None and sch_patcher.doc.get_component(des) is not None:
                sch_patcher.update_component_attrs(des, attr_updates)
            elif attr_updates:
                sch_replacements_by_des[des] = attr_updates

            live_sch_ops["update_component_attrs"].append(
                {
                    "designator": des,
                    "value": params.get("value", ""),
                    "voltage_rating": params.get("voltage_rating", ""),
                    "lcsc_id": params.get("lcsc_id", ""),
                    "mpn": params.get("mpn", ""),
                    "manufacturer": params.get("manufacturer", ""),
                    "jlcpcb_part_class": params.get("jlcpcb_part_class", ""),
                }
            )
            if params.get("lcsc_id"):
                bom_recs.append(
                    {
                        "finding_code": (it.get("finding_codes") or ["THREE_WAY_BOM_SYNC"])[0],
                        "designator": des,
                        "net_name": (it.get("nets") or [""])[0],
                        "reason": str(params.get("reason") or it.get("title")),
                        "candidates": [
                            {
                                "lcsc_id": params.get("lcsc_id", ""),
                                "mpn": params.get("mpn", "-"),
                                "package": params.get("package", ""),
                                "value": params.get("value", ""),
                                "voltage_rating": params.get("voltage_rating", ""),
                                "is_basic_part": "BASIC" in str(params.get("jlcpcb_part_class", "")).upper(),
                            }
                        ],
                    }
                )
            eco_actions.append(
                {
                    "action": "BOM_3WAY_SYNC",
                    "detail": f"[{iid}] 器件 {des} 三端同步更新: {', '.join(f'{k}={v}' for k, v in attr_updates.items() if k != 'Supplier')}",
                }
            )
            executed_items.append({"item_id": iid, "execution_mode": mode, "designator": des, "status": "applied"})

        elif mode == "sch_primitive_patch":
            op = str(params.get("op") or "add_passive_component")
            if op == "add_passive_component":
                prefix = str(params.get("prefix") or "C").strip() or "C"
                net_a_val = str(params.get("net_a") or "3V3")
                net_b_val = str(params.get("net_b") or "GND")
                pkg_val = str(params.get("package") or "0402")
                layer_id_val = int(params["layer_id"]) if params.get("layer_id") is not None else 1
                anchor_des = str(params.get("anchor_designator") or "").strip()

                # VCAP pin net binding prerequisite (PCB + SCH) BEFORE auto-connection placement
                if anchor_des:
                    m_vcap = re.match(rf"^{re.escape(anchor_des)}_VCAP_(.+)$", net_a_val.strip(), re.IGNORECASE)
                    if m_vcap:
                        vpin = m_vcap.group(1).strip()
                        mcu_comp = des_to_comp.get(anchor_des.upper())
                        if vpin and mcu_comp is not None:
                            cur_pcb_net = (doc.component_pin_nets.get(mcu_comp.id, {}).get(vpin) or "").strip()
                            if not cur_pcb_net:
                                from ..eprj3.parser import pad_belongs_to_comp_id

                                for p_obj in doc.pads.values():
                                    if pad_belongs_to_comp_id(p_obj.id, mcu_comp.id) and str(p_obj.num).strip() == vpin:
                                        cur_pcb_net = (p_obj.net_name or "").strip()
                                        break
                            if cur_pcb_net == "":
                                pcb_patcher.update_pad_net(mcu_comp.id, vpin, pad_eid="", new_net=net_a_val)
                                live_pour_sync_ops["pad_net_updates"].append(
                                    {"designator": anchor_des, "pad_number": vpin, "net": net_a_val}
                                )
                            if sch_patcher is not None and sch_patcher.doc.get_component_pin_info(anchor_des, vpin)[0] is not None:
                                sch_patcher.remap_pin_net(anchor_des, vpin, "", net_a_val)
                                live_sch_ops["remap_component_pins"].append(
                                    {
                                        "designator": anchor_des,
                                        "from_pin": "",
                                        "pin_number": vpin,
                                        "signal_net": net_a_val,
                                        "new_net": net_a_val,
                                    }
                                )

                changed_ov = set(it.get("_changed_override_fields") or [])
                # Schematic coordinates (preserve explicit 0.0 via `is not None`)
                sch_x_raw = params.get("sch_x")
                sch_y_raw = params.get("sch_y")
                if sch_x_raw is None or sch_y_raw is None:
                    picked_sx, picked_sy = (
                        _pick_free_sch_spot(sch_patcher.doc, anchor_des=anchor_des)
                        if sch_patcher is not None
                        else (260.0, -220.0)
                    )
                    sch_x = float(sch_x_raw) if sch_x_raw is not None else float(picked_sx)
                    sch_y = float(sch_y_raw) if sch_y_raw is not None else float(picked_sy)
                else:
                    sch_x = float(sch_x_raw)
                    sch_y = float(sch_y_raw)

                if sch_patcher is not None and not (changed_ov & {"sch_x", "sch_y"}):
                    target_sch_pg = sch_patcher._target_page(None)
                    if _rp._sch_spot_collides_with_pins_or_wires(
                        sch_patcher.doc, sch_x, sch_y, page_uuid=target_sch_pg
                    ):
                        found_safe: tuple[float, float] | None = None
                        for dy in (0.0, -60.0, 60.0, -120.0, 120.0, -180.0, 180.0):
                            for dx in (0.0, 60.0, 120.0, 180.0, -60.0, -120.0):
                                cand_x = round(sch_x + dx, 2)
                                cand_y = round(sch_y + dy, 2)
                                if not _rp._sch_spot_collides_with_pins_or_wires(
                                    sch_patcher.doc, cand_x, cand_y, page_uuid=target_sch_pg
                                ):
                                    found_safe = (cand_x, cand_y)
                                    break
                            if found_safe is not None:
                                break
                        if found_safe is None:
                            max_x = max(
                                [c.x for c in sch_patcher.doc.components.values() if not c.is_drawing_frame]
                                + [
                                    max(s.start_x, s.end_x)
                                    for wg in sch_patcher.doc.wires.values()
                                    for s in wg.segments
                                ],
                                default=sch_x,
                            )
                            found_safe = (round(max_x + 120.0, 2), round(sch_y, 2))
                        sch_x, sch_y = found_safe

                # Dynamic auto-connection calculation when missing or overridden
                ov_triggers_recalc = bool(
                    changed_ov & {"package", "net_a", "net_b", "anchor_designator", "preferred_xy"}
                )
                missing_auto_fields = (
                    params.get("auto_lines") is None
                    or params.get("auto_vias") is None
                    or params.get("pcb_x") is None
                    or params.get("pcb_y") is None
                )
                auto_conn: dict[str, Any] | None = None
                if missing_auto_fields or ov_triggers_recalc:
                    if (changed_ov & {"package", "net_a", "net_b", "anchor_designator"}) and (
                        "preferred_xy" not in changed_ov
                    ):
                        pref_xy = None
                    elif params.get("preferred_xy") is not None:
                        pxy = params["preferred_xy"]
                        pref_xy = (float(pxy[0]), float(pxy[1]))
                    elif params.get("pcb_x") is not None and params.get("pcb_y") is not None:
                        pref_xy = (float(params["pcb_x"]), float(params["pcb_y"]))
                    else:
                        pref_xy = None

                    auto_conn = _rp.plan_added_passive_auto_connections(
                        doc,
                        anchor_designator=anchor_des,
                        package=pkg_val,
                        layer_id=layer_id_val,
                        net_a=net_a_val,
                        net_b=net_b_val,
                        preferred_xy=pref_xy,
                        min_clearance_mil=float(params["min_clearance_mil"])
                        if params.get("min_clearance_mil") is not None
                        else 6.5,
                        trace_width_mil=float(params["trace_width_mil"])
                        if params.get("trace_width_mil") is not None
                        else 12.0,
                    )
                    pcb_x = float(auto_conn["pcb_x"])
                    pcb_y = float(auto_conn["pcb_y"])
                    angle = float(auto_conn["angle"])
                    layer_id_val = int(auto_conn["layer_id"])
                    pad1_xy = list(auto_conn["pad1_xy"]) if auto_conn.get("pad1_xy") is not None else None
                    pad2_xy = list(auto_conn["pad2_xy"]) if auto_conn.get("pad2_xy") is not None else None
                    auto_lines = list(auto_conn.get("auto_lines") or [])
                    auto_vias = list(auto_conn.get("auto_vias") or [])
                    fully_connected = bool(auto_conn.get("fully_connected", True))
                    fallback_note = str(auto_conn.get("fallback_ratline_note") or "")
                else:
                    pcb_x = float(params["pcb_x"])
                    pcb_y = float(params["pcb_y"])
                    angle = float(params["angle"]) if params.get("angle") is not None else 0.0
                    pad1_xy = list(params["pad1_xy"]) if params.get("pad1_xy") is not None else None
                    pad2_xy = list(params["pad2_xy"]) if params.get("pad2_xy") is not None else None
                    auto_lines = list(params.get("auto_lines") or [])
                    auto_vias = list(params.get("auto_vias") or [])
                    fully_connected = bool(params.get("fully_connected", True))
                    fallback_note = str(params.get("fallback_ratline_note") or "")

                pcb_des_set = {c.designator for c in doc.components.values() if c.designator}
                if sch_patcher is not None:
                    new_des = sch_patcher.next_designator(prefix, pcb_des_set)
                    sch_res = sch_patcher.add_passive_component(
                        designator=new_des,
                        value=str(params.get("value") or "100nF"),
                        package=pkg_val,
                        lcsc_id=str(params.get("lcsc_id") or ""),
                        mpn=str(params.get("mpn") or ""),
                        x=sch_x,
                        y=sch_y,
                        net_a=net_a_val,
                        net_b=net_b_val,
                        role=str(params.get("role") or "capacitor"),
                        voltage_rating=str(params.get("voltage_rating") or ""),
                        manufacturer=str(params.get("manufacturer") or ""),
                    )
                    uid_val = sch_res["unique_id"]
                    dev_uuid = sch_res["device_uuid"]
                else:
                    # PCB-only fallback designator allocation
                    max_n = 0
                    for d in pcb_des_set:
                        if d.upper().startswith(prefix.upper()) and d[len(prefix):].isdigit():
                            max_n = max(max_n, int(d[len(prefix):]))
                    new_des = f"{prefix.upper()}{max_n + 1}"
                    uid_val = ""
                    dev_uuid = None

                pcb_res = pcb_patcher.add_passive_component_pcb(
                    designator=new_des,
                    value=str(params.get("value") or "100nF"),
                    package=pkg_val,
                    lcsc_id=str(params.get("lcsc_id") or ""),
                    mpn=str(params.get("mpn") or ""),
                    x=pcb_x,
                    y=pcb_y,
                    net_a=net_a_val,
                    net_b=net_b_val,
                    voltage_rating=str(params.get("voltage_rating") or ""),
                    unique_id=uid_val,
                    device_uuid=dev_uuid,
                    angle=angle,
                    layer_id=layer_id_val,
                    manufacturer=str(params.get("manufacturer") or ""),
                )
                des_to_comp[new_des.upper()] = doc.components[pcb_res["component_id"]]

                added_line_ids: list[str] = []
                for ln in auto_lines:
                    ln_net = str(ln["net"])
                    ln_layer = int(ln["layer"])
                    sx = float(ln["start_x"])
                    sy = float(ln["start_y"])
                    ex = float(ln["end_x"])
                    ey = float(ln["end_y"])
                    w_mil = float(ln["width_mil"])
                    lid = pcb_patcher.add_line(
                        net_name=ln_net,
                        layer_id=ln_layer,
                        start_x=sx,
                        start_y=sy,
                        end_x=ex,
                        end_y=ey,
                        width=w_mil,
                    )
                    added_line_ids.append(lid)
                    live_pcb_ops["create_lines"].append(
                        {
                            "net": ln_net,
                            "layer": ln_layer,
                            "start_x": sx,
                            "start_y": sy,
                            "end_x": ex,
                            "end_y": ey,
                            "width_mil": w_mil,
                        }
                    )

                added_via_ids: list[str] = []
                for v in auto_vias:
                    v_net = str(v["net"])
                    vx = float(v["x"])
                    vy = float(v["y"])
                    hole_mil = float(v.get("hole_mil", 11.811))
                    dia_mil = float(v.get("diameter_mil", 23.622))
                    is_suture = bool(v.get("suture", False))
                    vid = pcb_patcher.add_via(
                        center_x=vx,
                        center_y=vy,
                        net_name=v_net,
                        hole_diameter=hole_mil,
                        via_diameter=dia_mil,
                        via_type="SUTURE" if is_suture else "NORMAL",
                    )
                    added_via_ids.append(vid)
                    live_pcb_ops["create_vias"].append(
                        {
                            "net": v_net,
                            "x": vx,
                            "y": vy,
                            "hole_mil": hole_mil,
                            "diameter_mil": dia_mil,
                            "suture": is_suture,
                        }
                    )

                if (not fully_connected) and fallback_note.strip():
                    eco_warnings.append(fallback_note.strip())

                live_add_entry: dict[str, Any] = {
                    "designator": new_des,
                    "value": str(params.get("value") or "100nF"),
                    "voltage_rating": str(params.get("voltage_rating") or ""),
                    "lcsc_id": str(params.get("lcsc_id") or ""),
                    "mpn": str(params.get("mpn") or ""),
                    "manufacturer": str(params.get("manufacturer") or ""),
                    "x": sch_x,
                    "y": sch_y,
                    "pcb_x": pcb_x,
                    "pcb_y": pcb_y,
                    "angle": float(angle),
                    "layer_id": int(layer_id_val),
                    "connect_pins": [
                        {"pin": "1", "net": net_a_val},
                        {"pin": "2", "net": net_b_val},
                    ],
                }
                if pad1_xy is not None:
                    live_add_entry["pad1_xy"] = pad1_xy
                if pad2_xy is not None:
                    live_add_entry["pad2_xy"] = pad2_xy
                live_sch_ops["add_components"].append(live_add_entry)

                eco_actions.append(
                    {
                        "action": "ADD_SYNCHRONIZED_PASSIVE",
                        "detail": (
                            f"[{iid}] 三端同步新增器件 {new_des} ({pkg_val} {params.get('value')} "
                            f"{params.get('voltage_rating', '')}, LCSC={params.get('lcsc_id')}), 连接 {net_a_val}↔{net_b_val}, "
                            f"PCB 放置于 ({pcb_res['x']:.1f}, {pcb_res['y']:.1f}) mil (angle={angle:g}°, L{layer_id_val}), "
                            f"自动连线 {len(added_line_ids)} 段 / 过孔 {len(added_via_ids)} 颗"
                        ),
                    }
                )
                executed_items.append(
                    {
                        "item_id": iid,
                        "execution_mode": mode,
                        "designator": new_des,
                        "unique_id": pcb_res["unique_id"],
                        "pcb_xy": [pcb_res["x"], pcb_res["y"]],
                        "angle": float(angle),
                        "layer_id": int(layer_id_val),
                        "auto_lines_count": len(added_line_ids),
                        "auto_vias_count": len(added_via_ids),
                        "fully_connected": fully_connected,
                        "status": "applied",
                    }
                )
            elif op in (
                "split_net_insert", "add_power_rail_protection", "power_rail_protection",
                "neg_power_rail_protection", "trimmer_overvoltage_clamp", "opamp_r_iso",
                "tie_floating_pot_terminal", "rewire_component_pins",
            ):
                from .net_split_surgery import (
                    apply_opamp_r_iso_fix, apply_power_rail_protection,
                    apply_tie_floating_pot_terminal, apply_trimmer_overvoltage_fix, execute_split_net_insert_action,
                )
                if op == "split_net_insert":
                    s_res = execute_split_net_insert_action(doc, pcb_patcher, sch_patcher, params, extra_frame_rects=batch_frame_rects)
                elif op in ("add_power_rail_protection", "power_rail_protection", "neg_power_rail_protection"):
                    p_eff = dict(params)
                    if not p_eff.get("vin_raw_net") and p_eff.get("rail_net"):
                        p_eff["vin_raw_net"] = p_eff["rail_net"]
                    s_res = apply_power_rail_protection(doc, pcb_patcher, sch_patcher, p_eff, extra_frame_rects=batch_frame_rects)
                elif op == "rewire_component_pins":
                    from .pin_rewire_surgery import apply_pin_rewire_ops
                    s_res = apply_pin_rewire_ops(doc, pcb_patcher, sch_patcher, params.get("operations") or params.get("rewires") or [], trace_width_mil=params.get("trace_width_mil"))
                elif op == "trimmer_overvoltage_clamp":
                    s_res = apply_trimmer_overvoltage_fix(doc, pcb_patcher, sch_patcher, params, extra_frame_rects=batch_frame_rects)
                elif op == "opamp_r_iso":
                    s_res = apply_opamp_r_iso_fix(doc, pcb_patcher, sch_patcher, params, extra_frame_rects=batch_frame_rects)
                else:
                    s_res = apply_tie_floating_pot_terminal(doc, pcb_patcher, sch_patcher, params)
                for ic in s_res.get("inserted_components") or []:
                    des_to_comp[ic["designator"].upper()] = doc.components[ic["component_id"]]
                if s_res.get("inserted_component"):
                    ic = s_res["inserted_component"]
                    des_to_comp[ic["designator"].upper()] = doc.components[ic["component_id"]]
                if s_res.get("ok") is False:
                    eco_warnings.append(f"[{iid}] {op} 未执行: {s_res.get('errors') or s_res.get('violation') or s_res}")
                    executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, **s_res, "status": "failed"})
                else:
                    eco_actions.append({"action": op.upper(), "detail": f"[{iid}] {it.get('title')}"})
                    executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, **s_res, "status": "applied"})
            elif op == "clean_sch_orphans_and_erc" and sch_patcher is not None:
                from .sch_erc_cleaner import clean_schematic_erc_in_patcher

                erc_res = clean_schematic_erc_in_patcher(sch_patcher.doc, sch_patcher, pcb_doc=doc)
                eco_actions.append({"action": "CLEAN_SCH_ORPHANS_AND_ERC", "detail": f"[{iid}] 清理原理图孤立线/单脚匿名网络与器件属性同步"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, **erc_res, "status": "applied"})
            elif op == "clean_sch_orphan_wire_graphic_lines" and sch_patcher is not None:
                from .sch_erc_cleaner import clean_orphan_wire_graphic_lines_in_patcher

                og_res = clean_orphan_wire_graphic_lines_in_patcher(
                    sch_patcher.doc, sch_patcher, target_line_ids=set(params.get("line_ids") or ()) or None
                )
                eco_actions.append({"action": "CLEAN_SCH_ORPHAN_WIRE_GRAPHIC_LINES", "detail": f"[{iid}] 清理 {len(og_res)} 条非电气孤立图元导线"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "removed_count": len(og_res), "removed_ids": og_res, "status": "applied"})
            elif op == "upgrade_resistor_package_and_bom":
                from .rf_board_polish import upgrade_resistor_package_and_bom

                up_res = upgrade_resistor_package_and_bom(doc, pcb_patcher, sch_patcher, params)
                for udes in up_res.get("upgraded_designators") or []:
                    for cid_u, comp_u in doc.components.items():
                        if comp_u.designator.upper() == udes.upper():
                            des_to_comp[udes.upper()] = comp_u
                eco_actions.append({"action": "UPGRADE_RESISTOR_PACKAGE_AND_BOM", "detail": f"[{iid}] 电阻升级封装 {up_res}"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, **up_res, "status": "applied"})

        elif mode == "gpio_remap":
            norm_params = dict(params)
            if not norm_params.get("mcu") and norm_params.get("mcu_designator"):
                norm_params["mcu"] = norm_params["mcu_designator"]
            pre_lines_snap = {
                lid: {
                    "id": ln.id,
                    "net": ln.net_name,
                    "layer": ln.layer_id,
                    "start_x": ln.start_x,
                    "start_y": ln.start_y,
                    "end_x": ln.end_x,
                    "end_y": ln.end_y,
                }
                for lid, ln in doc.lines.items()
            }
            g_res = apply_gpio_remap_item(doc, sch_doc, pcb_patcher, sch_patcher, norm_params)
            if g_res.get("ratline_warning"):
                eco_warnings.append(g_res["ratline_warning"])
            live_sch_ops["remap_component_pins"].append(
                {
                    "designator": g_res["mcu"],
                    "from_pin": g_res["from_pin"],
                    "to_pin": g_res["to_pin"],
                    "signal_net": g_res["signal_net"],
                    "new_net": g_res["signal_net"],
                }
            )
            if g_res["deleted_line_ids"]:
                live_pcb_ops["delete_line_ids"].extend(g_res["deleted_line_ids"])
                for dlid in g_res["deleted_line_ids"]:
                    if dlid in pre_lines_snap:
                        live_pcb_ops["delete_line_specs"].append(pre_lines_snap[dlid])
            for lid in g_res["created_line_ids"]:
                ln_obj = doc.lines.get(lid)
                if ln_obj is not None:
                    live_pcb_ops["create_lines"].append(
                        {
                            "net": ln_obj.net_name,
                            "layer": ln_obj.layer_id,
                            "start_x": ln_obj.start_x,
                            "start_y": ln_obj.start_y,
                            "end_x": ln_obj.end_x,
                            "end_y": ln_obj.end_y,
                            "width_mil": ln_obj.width,
                        }
                    )
            for vid in g_res.get("created_via_ids") or []:
                v_obj = doc.vias.get(vid)
                if v_obj is not None:
                    live_pcb_ops["create_vias"].append(
                        {
                            "net": v_obj.net_name,
                            "x": v_obj.center_x,
                            "y": v_obj.center_y,
                            "hole_mil": v_obj.hole_diameter,
                            "diameter_mil": v_obj.via_diameter,
                            "via_type": v_obj.via_type,
                        }
                    )
            if g_res["from_pin"]:
                live_pour_sync_ops["pad_net_updates"].append(
                    {"designator": g_res["mcu"], "pad_number": g_res["from_pin"], "net": ""}
                )
            live_pour_sync_ops["pad_net_updates"].append(
                {"designator": g_res["mcu"], "pad_number": g_res["to_pin"], "net": g_res["signal_net"]}
            )
            eco_actions.append(
                {
                    "action": "GPIO_AUTO_REMAP",
                    "detail": (
                        f"[{iid}] 主控 {g_res['mcu']} 引脚重映射: "
                        f"{'#' + g_res['from_pin'] + ' -> ' if g_res['from_pin'] else ''}#{g_res['to_pin']} "
                        f"[{g_res['signal_net']}]（删除旧线 {len(g_res['deleted_line_ids'])} 段，新建安全走线 {len(g_res['created_line_ids'])} 段）"
                    ),
                }
            )
            executed_items.append({"item_id": iid, "execution_mode": mode, **g_res, "status": "applied"})
            gpio_remaps_executed += 1
            if g_res.get("mcu"):
                remapped_mcus.append(str(g_res["mcu"]))
            changed_ov = set(it.get("_changed_override_fields") or [])
            old_lpin = _resolve_logical_mcu_pin(
                doc,
                g_res["mcu"],
                g_res["from_pin"],
                sch_doc=sch_doc,
                explicit_name=str(norm_params.get("from_pin_name") or ""),
                explicit_gpio=norm_params.get("from_gpio"),
                pad_overridden=("from_pin" in changed_ov),
            )
            new_lpin = _resolve_logical_mcu_pin(
                doc,
                g_res["mcu"],
                g_res["to_pin"],
                sch_doc=sch_doc,
                explicit_name=str(norm_params.get("to_pin_name") or ""),
                explicit_gpio=norm_params.get("to_gpio"),
                pad_overridden=("to_pin" in changed_ov),
            )
            if new_lpin:
                mig_rec: dict[str, str] = {"signal": str(g_res["signal_net"]), "new_pin": new_lpin}
                if old_lpin:
                    mig_rec["old_pin"] = old_lpin
                fw_pin_migrations.append(mig_rec)

        elif mode == "pcb_geometry_fix":
            eco_act, ex_it, stk_w, eco_w = execute_pcb_geometry_fix_op(doc, pcb_patcher, iid, params, live_pcb_ops)
            if eco_act is not None:
                eco_actions.append(eco_act)
            if ex_it is not None:
                executed_items.append(ex_it)
            if stk_w is not None:
                stackup_written = stk_w
            if eco_w is not None:
                eco_warnings.append(eco_w)
                skipped_items.append({"item_id": iid, "title": it.get("title"), "reason": "unknown_stackup"})

        elif mode == "pcb_pour_reshape":
            op = str(params.get("op") or "reshape_pour")
            if op == "deduplicate_pours":
                from .pour_cleanup import deduplicate_and_clip_pours

                d_res = deduplicate_and_clip_pours(doc, pcb_patcher)
                eco_actions.append({"action": "DEDUPLICATE_POURS", "detail": f"[{iid}] 清理重复铺铜 {d_res['removed_pour_count']} 个，裁剪规范铺铜 {d_res['clipped_pour_count']} 个"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, **d_res, "status": "applied"})
                continue
            net = str(params.get("net") or "3V3")
            lid = int(params.get("layer_id") or 2)
            coords = [(float(p[0]), float(p[1])) for p in (params.get("coords") or [])]
            base_exp = float(params.get("base_expand_mil") or 0.0)
            exp = float(params.get("expand_mil") if params.get("expand_mil") is not None else base_exp)
            base_coords_raw = params.get("base_coords")
            has_base = isinstance(base_coords_raw, list) and len(base_coords_raw) >= 3
            if abs(exp - base_exp) > 1e-6:
                src_pts = [(float(p[0]), float(p[1])) for p in base_coords_raw] if has_base else coords
                expand_amt = exp if has_base else (exp - base_exp)
                if src_pts:
                    if abs(expand_amt) > 1e-6:
                        xs = [p[0] for p in src_pts]
                        ys = [p[1] for p in src_pts]
                        coords = [
                            (min(xs) - expand_amt, min(ys) - expand_amt),
                            (max(xs) + expand_amt, min(ys) - expand_amt),
                            (max(xs) + expand_amt, max(ys) + expand_amt),
                            (min(xs) - expand_amt, max(ys) + expand_amt),
                        ]
                    elif has_base:
                        coords = src_pts
            if op == "reshape_pour" and params.get("pour_id") in doc.pours:
                pour_obj = doc.pours[str(params["pour_id"])]
                pcb_patcher.reshape_pour(pour_obj, coords, net_name=net)
                live_pour_sync_ops["pour_updates"].append(
                    {"id": pour_obj.id, "net": net, "layer": lid, "coords_mil": [[x, y] for x, y in coords]}
                )
                eco_actions.append({"action": "RESHAPE_POWER_POUR", "detail": f"[{iid}] 重塑电源铺铜 '{net}' (L{lid}, pour_id={pour_obj.id}) 并清除旧 POURED 缓存"})
            else:
                new_pid = pcb_patcher.add_pour(net, lid, coords, name=f"PWR_{net}_L{lid}")
                live_pour_sync_ops["create_pours"].append(
                    {"net": net, "layer": lid, "coords_mil": [[x, y] for x, y in coords], "pour_name": f"PWR_{net}_L{lid}"}
                )
                eco_actions.append({"action": "ADD_POWER_POUR", "detail": f"[{iid}] 新增电源铺铜 '{net}' (L{lid}, id={new_pid})"})
            executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "net": net, "layer_id": lid, "status": "applied"})

        elif mode == "rf_or_diff_fix":
            detail_msg, metrics = _rp._apply_rf_or_diff_to_patcher(doc, pcb_patcher, params, live_pcb_ops)
            eco_actions.append({"action": "RF_OR_DIFF_FIX", "detail": f"[{iid}] {detail_msg}"})
            executed_items.append({"item_id": iid, "execution_mode": mode, **metrics, "status": "applied"})

    if any(ex.get("execution_mode") in ("pcb_geometry_fix", "rf_or_diff_fix", "sch_primitive_patch", "dfm_thermal_fix") for ex in executed_items):
        from .rf_board_polish import prune_dangling_copper_stubs
        from .router_astar import chamfer_90deg_bends

        chamfer_90deg_bends(doc, pcb_patcher)
        prune_dangling_copper_stubs(doc, pcb_patcher)

    if any(ex.get("execution_mode") in ("sch_primitive_patch", "bom_3way_sync") for ex in executed_items):
        from .router_silkscreen import auto_place_clean_silkscreen

        auto_place_clean_silkscreen(doc, pcb_patcher)

    # Write patched project
    out_epcb2 = pcb_patcher.write_to_project(
        patched_proj_dir,
        sch_replacements_by_des=sch_replacements_by_des or None,
        sch_patchers=sch_patcher,
    )
    patched_esch_files = sorted(patched_proj_dir.rglob("*.esch2"))
    from .self_heal import sanitize_v3_schema_files

    for esch_f in patched_esch_files:
        sanitize_v3_schema_files(esch_f, None)
    sanitize_v3_schema_files(None, out_epcb2)
    if any(
        ex.get("op") == "clean_sch_orphans_and_erc"
        or ex.get("execution_mode") in ("bom_3way_sync", "sch_primitive_patch")
        for ex in executed_items
    ):
        from .sch_erc_cleaner import clean_schematic_erc_issues, sync_pcb_bom_device_meta

        pcb_for_erc = parse_epcb2(out_epcb2)
        for esch_f in patched_esch_files:
            clean_schematic_erc_issues(
                esch_f,
                pcb_doc=pcb_for_erc,
                clean_onenetname=any(ex.get("op") in ("clean_sch_orphans_and_erc", "clean_sch_orphan_wire_graphic_lines") for ex in executed_items),
                clean_orphan_wires=any(ex.get("op") in ("clean_sch_orphans_and_erc", "clean_sch_orphan_wire_graphic_lines") for ex in executed_items),
                clean_attrmatchcode=True,
            )
        sync_pcb_bom_device_meta(out_epcb2, patched_esch_files)
        sanitize_v3_schema_files(None, out_epcb2)

    # Re-parse & post-audit
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    bom_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    fw_text = generate_firmware_pin_header(after_doc)
    fw_path = out_root / "board_pins.h"
    fw_path.write_text(fw_text, encoding="utf-8", newline="\n")
    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")

    # Optional non-destructive hardware -> firmware pinmux synchronization (`pinmux_diff.patch`)
    firmware_sync: dict[str, Any] | None = None
    if firmware_path is not None and str(firmware_path).strip():
        inferred_mcu = _infer_board_target_mcu(after_doc, plan, remapped_mcus)
        is_swap_plan = (plan.get("mcu_swap_summary") is not None) or any(
            str(it.get("domain") or "") == "mcu_swap" for it in items_list
        )
        firmware_sync = _sync_firmware_after_reshape(
            firmware_path=firmware_path,
            patched_proj_dir=patched_proj_dir,
            before_proj_path=proj_p,
            fw_pin_migrations=fw_pin_migrations,
            out_root=out_root,
            gpio_remaps_executed=gpio_remaps_executed,
            target_mcu=inferred_mcu,
            force_target_mcu=is_swap_plan,
        )
        if not firmware_sync.get("ok"):
            eco_warnings.append(f"固件引脚同步失败 ({firmware_sync.get('firmware_path')}): {firmware_sync.get('error')}")
        elif not firmware_sync.get("valid"):
            f_codes = [str(f.get("code") or "") for f in (firmware_sync.get("post_validation_findings") or []) if f.get("code")]
            eco_warnings.append(
                f"固件引脚同步后校验未通过 ({firmware_sync.get('firmware_path')}, critical={firmware_sync.get('critical_count')}): "
                f"{', '.join(f_codes[:6]) or '见 firmware_sync.post_validation_findings'}"
            )

    # Optional format validate + native ERC/DRC
    format_validation: dict[str, Any] = {"available": False}
    native_erc_dict: dict[str, Any] | None = None
    native_drc_dict: dict[str, Any] | None = None

    if validate_erc_drc and _rp.detect_lceda_executable() is not None:
        cli = _rp.LcedaCli()
        pcb_fv = cli.format_validate(out_epcb2)
        sch_fvs: dict[str, Any] = {}
        for esch in patched_esch_files:
            sfv = cli.format_validate(esch)
            sch_fvs[esch.name] = {"ok": sfv.ok, "error_count": sfv.error_count, "warning_count": sfv.warning_count}
        format_validation = {
            "available": True,
            "pcb_ok": pcb_fv.ok,
            "pcb_error_count": pcb_fv.error_count,
            "schematic_files": sch_fvs,
            "all_ok": pcb_fv.ok and all(v["ok"] for v in sch_fvs.values()),
        }
        open_candidates = (
            sorted(patched_proj_dir.glob("*.eprj3"))
            or sorted(patched_proj_dir.glob("*.epru"))
            or sorted(patched_proj_dir.glob("*.epro2"))
        )
        if open_candidates:
            erc_res = cli.run_native_erc(open_candidates[0], headless=True)
            if not erc_res.ran and patched_esch_files:
                import time as _t_erc
                _t_erc.sleep(2.0)
                erc_res = cli.run_native_erc(open_candidates[0], headless=True)
            if erc_res.ran and (erc_res.error_count > 0 or erc_res.warning_count > 0) and patched_esch_files:
                from .sch_erc_cleaner import repair_schematic_erc_with_cli

                erc_res = repair_schematic_erc_with_cli(
                    cli, open_candidates[0], patched_esch_files, out_epcb2, erc_res
                )
            native_erc_dict = erc_res.to_dict()
            has_sch_mutations = bool(patched_esch_files) and any(
                it.get("execution_mode") in ("sch_primitive_patch", "gpio_remap", "bom_3way_sync")
                for it in executed_items
            )
            drc_res = cli.run_native_drc(
                open_candidates[0],
                headless=True,
                rebuild_copper=True,
                save_after_rebuild=True,
                sync_from_sch=has_sch_mutations,
            )
            for esch_f in patched_esch_files:
                sanitize_v3_schema_files(esch_f, None)
            sanitize_v3_schema_files(None, out_epcb2)
            native_drc_dict = {
                "ran": drc_res.ran,
                "passed": drc_res.passed,
                "clearance_error_count": drc_res.clearance_error_count,
                "total_leaf_errors": drc_res.total_leaf_errors,
                "by_category": drc_res.by_category,
                "summary": drc_res.summary,
            }

    # Post-mutation full-board pad-net blast-radius & signature-diff guard (offline patch + EasyEDA importChanges)
    guard_doc = parse_epcb2(out_epcb2) if (native_drc_dict and native_drc_dict.get("ran") and out_epcb2.is_file()) else after_doc
    mutation_guard = evaluate_reshape_mutation_guard(before_pad_snap, guard_doc, executed_items, selected_sorted, before_rep.findings, after_rep.findings, patched_proj_dir=patched_proj_dir, backup_proj_dir=proj_p, auto_rollback=True)
    if not mutation_guard["passed"]:
        eco_warnings.append(f"安全防误伤门禁拦截并回滚：{mutation_guard['blast_radius']['summary']}")
    live_res: dict[str, Any] | None = None
    has_live_sch = any(bool(live_sch_ops[k]) for k in live_sch_ops)
    has_live_pcb = any(bool(live_pcb_ops[k]) for k in live_pcb_ops)
    has_live_pour = bool(live_pour_sync_ops["pour_updates"] or live_pour_sync_ops["create_pours"] or live_pour_sync_ops["pad_net_updates"])
    if apply_to_live_easyeda and mutation_guard["passed"] and (has_live_sch or has_live_pcb or has_live_pour):
        cli = _rp.LcedaCli()
        backup_dir = out_root / "live_backup"
        pre_snap = cli.export_active_project_snapshot(backup_dir, session_id=str(target_sid))
        has_board_link = any(
            isinstance(b, dict) and b.get("schematicUuid") and b.get("pcbUuid")
            for b in (pre_snap.boards or [])
        )
        # Single-source-of-truth: only apply standalone pad_net_updates if NO dmt_Board link exists!
        pour_ops_filtered = dict(live_pour_sync_ops)
        if has_board_link:
            pour_ops_filtered["pad_net_updates"] = []
        will_run_live_pour = bool(
            pour_ops_filtered.get("pour_updates")
            or pour_ops_filtered.get("create_pours")
            or pour_ops_filtered.get("pad_net_updates")
        )
        live_sch_res: dict[str, Any] | None = None
        live_pcb_res: dict[str, Any] | None = None
        live_pour_res: dict[str, Any] | None = None

        if has_live_sch and pre_snap.schematic_pages:
            # Single-source-of-truth: if dmt_Board link exists and we added/remapped SCH items, importChanges handles PCB pads
            need_import = has_board_link and bool(live_sch_ops["add_components"] or live_sch_ops["remap_component_pins"])
            try:
                live_sch_res = cli.apply_live_schematic_operations(
                    live_sch_ops,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    run_erc=True,
                    import_to_pcb=need_import,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": f"修改前工程快照已备份至 {pre_snap.snapshot_path}；原理图实时操作异常已中止且未调用 save()。",
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }
            if not live_sch_res.get("ok"):
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": live_sch_res.get("backup_snapshot_path") or pre_snap.snapshot_path,
                    "undo_hint": live_sch_res.get("undo_hint"),
                    "errors": live_sch_res.get("errors"),
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        if has_live_pcb:
            try:
                live_pcb_res = cli.apply_live_canvas_operations(
                    live_pcb_ops,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    rebuild_copper=not will_run_live_pour,
                    run_drc=not will_run_live_pour,
                    highlight_after=True,
                    save_after=not will_run_live_pour,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": (
                        f"修改前工程快照已备份至 {pre_snap.snapshot_path}；"
                        "PCB 实时画布修改失败已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                    ),
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        if will_run_live_pour:
            try:
                live_pour_res = cli.apply_live_pcb_pour_and_sync_operations(
                    pour_ops_filtered,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    rebuild_copper=True,
                    run_drc=True,
                    save_after=True,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": (
                        f"修改前工程快照已备份至 {pre_snap.snapshot_path}；"
                        "PCB 铺铜/同步修改失败已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                    ),
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }
            if not live_pour_res.get("ok"):
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": live_pour_res.get("backup_snapshot_path") or pre_snap.snapshot_path,
                    "undo_hint": live_pour_res.get("undo_hint"),
                    "errors": live_pour_res.get("errors"),
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        live_res = {
            "ok": True,
            "session_id": pre_snap.session_id,
            "backup_snapshot_path": pre_snap.snapshot_path,
            "has_dmt_board_link": has_board_link,
            "schematic_ops": live_sch_res,
            "pcb_canvas_ops": live_pcb_res,
            "pcb_pour_sync_ops": live_pour_res,
            "native_erc": (live_sch_res or {}).get("native_erc"),
            "native_drc": (live_pour_res or live_pcb_res or {}).get("native_drc"),
        }

    # Second-pass MCU swap verification (post_swap_verification — lazy schematic parse)
    is_mcu_swap_run = (plan.get("mcu_swap_summary") is not None) or any(
        str(it.get("domain") or "") == "mcu_swap" for it in items_list
    )
    post_swap_verification = (
        verify_post_mcu_swap_convergence(
            after_doc,
            _rp._try_parse_sch(patched_proj_dir),
            plan,
            items_list,
            stackup_written=stackup_written,
            before_preflight_critical_count=int(before_rep.confirmed_critical_count),
            after_preflight_critical_count=int(after_rep.confirmed_critical_count),
            evaluate_fn=_rp.evaluate_mcu_swap,
        )
        if is_mcu_swap_run
        else None
    )

    # Render ECO.md (including any GPIO/cap ratline warnings & post-swap second-pass verification)
    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=eco_actions,
        bom_recs=bom_recs,
        out_epcb2=out_epcb2,
        fw_header_path=fw_path,
        bom_csv_path=Path(bom_info["bom_csv_path"]),
        live_res=live_res,
        native_erc=native_erc_dict,
        native_drc=native_drc_dict,
    )
    if eco_warnings:
        eco_md += "\n## 四、GPIO / 补容飞线与布线受阻人工提醒\n\n" + "\n".join(f"- ⚠️ {w}" for w in eco_warnings) + "\n"
    if post_swap_verification is not None:
        eco_md += (
            "\n## 五、换主控二次迭代复验 (`post_swap_verification`)\n\n"
            f"- **主控位号**: `{post_swap_verification['mcu_designator']}` -> `{post_swap_verification['target_mcu']}`\n"
            f"- **写入叠层 / 复验叠层**: `{post_swap_verification['stackup_written'] or '未变更'}` / `{post_swap_verification['after_stackup']}`\n"
            f"- **高速临界线长变化 (`L_crit`)**: `{post_swap_verification['l_crit_old_mm']} mm` -> `{post_swap_verification['l_crit_new_mm']} mm`\n"
            f"- **换芯风险数收敛**: `{post_swap_verification['before_findings_count']}` -> `{post_swap_verification['after_findings_count']}`\n"
            f"- **全板致命项收敛**: `{post_swap_verification['before_preflight_critical_count']}` -> `{post_swap_verification['after_preflight_critical_count']}`\n"
            f"- **VCAP 核电容闭环**: `{post_swap_verification['vcap_resolved']}` ｜ **5V 非 FT 防烧闭环**: `{post_swap_verification['non_ft_5v_resolved']}`\n"
            f"- **剩余 CRITICAL 码**: `{post_swap_verification['remaining_critical_codes']}`\n"
            f"- **二次迭代收敛状态 (`converged`)**: `{post_swap_verification['converged']}`\n"
        )
    if firmware_sync is not None:
        fw_arts = firmware_sync.get("artifacts") or {}
        if firmware_sync.get("ok"):
            eco_md += (
                "\n## 六、硬件-固件引脚双向同步 (`firmware_sync`)\n\n"
                f"- **源固件文件**: `{firmware_sync.get('firmware_path')}` (`{firmware_sync.get('format_kind') or 'unknown'}`，未改动原文件)\n"
                f"- **目标芯片 / 家族**: `{firmware_sync.get('mcu_name') or 'auto'}` (`{firmware_sync.get('mcu_family') or 'unknown'}`)\n"
                f"- **同步状态**: `OK` ｜ **校验通过**: `{firmware_sync.get('valid')}` ｜ **已迁移引脚数**: `{len(firmware_sync.get('applied_migrations') or [])}`\n"
                f"- **统一 Diff 补丁 (`git apply`)**: `{fw_arts.get('patch_path', 'N/A')}`\n"
                f"- **固件引脚头文件**: `{fw_arts.get('board_pins_h_path', 'N/A')}`\n"
            )
        else:
            eco_md += (
                "\n## 六、硬件-固件引脚双向同步 (`firmware_sync`)\n\n"
                f"- **源固件文件**: `{firmware_sync.get('firmware_path')}`\n"
                f"- **同步状态**: `FAILED` ｜ **错误原因**: `{firmware_sync.get('error')}`\n"
            )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    result: dict[str, Any] = {
        "status": "EXECUTED" if mutation_guard["passed"] else "ROLLED_BACK_BLAST_RADIUS",
        "executed": bool(mutation_guard["passed"]),
        "plan_id": plan.get("plan_id"),
        "plan_hash": actual_hash,
        "project_name": before_rep.project_name,
        "applied_count": len(executed_items),
        "executed_count": len(executed_items),
        "executed_item_ids": [it["item_id"] for it in executed_items],
        "executed_items": executed_items,
        "skipped_items": skipped_items,
        "eco_warnings": eco_warnings,
        "patched_project_dir": str(patched_proj_dir),
        "patched_epcb2": str(out_epcb2),
        "patched_schematic_files": [str(p) for p in patched_esch_files],
        "bom_jlcpcb_smt": bom_info,
        "board_pins_h_path": str(fw_path),
        "eco_markdown_path": str(eco_path),
        "report_html": str(report_html),
        "before_findings_count": len(before_rep.findings),
        "after_findings_count": len(after_rep.findings),
        "before_critical_count": before_rep.confirmed_critical_count,
        "after_critical_count": after_rep.confirmed_critical_count,
        "format_validation": format_validation,
        "native_erc": native_erc_dict,
        "native_drc": native_drc_dict,
        "live_easyeda_sync": live_res,
        "post_swap_verification": post_swap_verification,
        "firmware_sync": firmware_sync,
        "mutation_guard": mutation_guard,
    }

    res_json_path = out_root / "reshape_result.json"
    res_json_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
    result["result_json_path"] = str(res_json_path)

    # Optional rich result HTML hook (implemented in Milestone M4)
    try:
        from rf_pilot.report.reshape_report import generate_reshape_result_html_report  # type: ignore

        rhtml = generate_reshape_result_html_report(result, out_root / "report_reshape_result.html")
        result["result_html_path"] = str(rhtml)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        logging.getLogger(__name__).warning("Failed generating reshape result HTML report: %s", exc)
        result.setdefault("warnings", []).append(f"result_html_report_failed: {type(exc).__name__}: {exc}")

    return result
