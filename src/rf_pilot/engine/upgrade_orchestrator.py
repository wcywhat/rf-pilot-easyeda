"""Cross-package MCU upgrade orchestrator (dual-mode Frozen-Island vs 5-Domain Dev-Board).

Split out of `engine/cross_pkg_upgrade.py` and deduplicated against `self_heal.py`
(`verify_and_self_heal_pcb` handles the Stage-3 post-repour self-healing loop).
"""

from __future__ import annotations

import re
import shutil
from pathlib import Path
from typing import Any

from ..eda.lceda_cli import detect_lceda_executable
from ..eprj3.geometry import is_ground_net_name
from ..eprj3.parser import (
    PcbDocument,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from .datasheet_ingest import ingest_mcu_datasheet
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon
from .mcu_contract import (
    extract_mcu_hardware_contract,
    generate_universal_board_pins_h,
    synthesize_universal_upgrade_plan,
)
from .self_heal import sanitize_v3_schema_files, verify_and_self_heal_pcb
from .upgrade_pcb_layout import _layout_and_route_upgraded_4layer_pcb
from .upgrade_sch_builder import (
    _assert_imported_mcu_power_ground_nets,
    _build_schematic_and_import_pcb,
    _resolve_input_epcb2,
    _write_upgrade_deliverables,
)


def _should_use_island_preserving_mode(
    src_epcb2: Path,
    doc: PcbDocument,
    dropped_periphs: list[dict[str, str]],
    preserve_peripheral_islands: str | bool,
    engineer_requirements: dict[str, Any] | None,
) -> bool:
    """Decide whether to invoke Frozen-Island incremental MCU surgery vs blank dev-board skeleton synthesis."""
    if isinstance(preserve_peripheral_islands, bool):
        return preserve_peripheral_islands
    mode_s = str(preserve_peripheral_islands or "auto").strip().lower()
    if mode_s in ("true", "1", "yes", "force", "islands", "preserve"):
        return True
    if mode_s in ("false", "0", "no", "devboard", "skeleton"):
        return False
    if engineer_requirements:
        return True
    # "auto": in-place Frozen-Island surgery requires an existing schematic (.esch2) + routed copper traces (.epcb2),
    # plus at least one multi-pin (>=4 pads) non-passive custom peripheral IC/module/interface carrying >=2 signal nets.
    if not doc.lines:
        return False
    from ..eprj3.sch_parser import find_esch2_files

    proj_root = src_epcb2.parent.parent if src_epcb2.parent.name.lower() == "pcb" else src_epcb2.parent
    try:
        if not find_esch2_files(proj_root):
            return False
    except FileNotFoundError:
        return False
    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values()}
    pwr_re = re.compile(r"^([+\-]?\d+V\d*|VCC.*|VDD.*|VBUS.*|VIN.*|VBAT.*|AVDD.*|DVDD.*)$", re.IGNORECASE)
    for dp_it in dropped_periphs:
        des = str(dp_it.get("designator") or "").strip().upper()
        if re.match(r"^(R|C|L|FB|D|LED|F|TP|MH|FID|DC|BAT|PWR)\d+", des):
            continue
        c = comp_by_des.get(des)
        if c is None:
            continue
        c_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id)]
        sig_nets = {
            p.net_name.strip().upper()
            for p in c_pads
            if (p.net_name or "").strip()
            and not is_ground_net_name(p.net_name)
            and not pwr_re.match(p.net_name.strip())
        }
        if len(c_pads) >= 4 and len(sig_nets) >= 2:
            return True
    return False


def upgrade_mcu_cross_package(
    project_path: str | Path,
    target_mcu: str,
    *,
    output_dir: str | Path = "output/mcu_cross_upgrade",
    mcu_designator: str = "",
    allow_board_expand: bool = True,
    stackup_name: str = "JLC04161H-3313",
    preserve_peripheral_islands: str | bool = "auto",
    engineer_requirements: dict[str, Any] | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """Reusable end-to-end cross-package / cross-architecture MCU upgrade engine (Schematic + 4-Layer PCB + BOM + ERC/DRC).

    Safety contract:
    - Always backs up source intact (never mutates source project!).
    - Automatically detects custom peripheral islands (`preserve_peripheral_islands="auto"` / `True`) and runs
      topology-preserving Frozen-Island incremental MCU surgery (+ optional `engineer_requirements`) so real product
      boards retain 100% of their business peripherals and internal copper traces!
    - When `confirmed=False`: runs pure read-only topology analysis & returns `status="CONFIRMATION_REQUIRED"`.
    - When `confirmed=True`: builds framed directly-wired `.eprj3` Schematic + River-Routed/Glossed 4-layer PCB,
      verifies official `ERC + DRC` + 87-rule `preflight_check`, and exports deliverables.
    """
    src_epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(src_epcb2)
    bpoly = _board_bounds_polygon(doc)
    old_size_mm = (
        (round((bpoly.bounds[2] - bpoly.bounds[0]) * 0.0254, 1), round((bpoly.bounds[3] - bpoly.bounds[1]) * 0.0254, 1))
        if bpoly is not None and not bpoly.is_empty
        else None
    )

    target_profile = ingest_mcu_datasheet(target_mcu, allow_live_lcsc=True)
    contract = extract_mcu_hardware_contract(target_profile)
    plan = synthesize_universal_upgrade_plan(doc, target_profile, contract, explicit_mcu_des=mcu_designator)
    dropped_periphs = list(plan.get("dropped_unmodeled_peripherals") or [])

    if _should_use_island_preserving_mode(src_epcb2, doc, dropped_periphs, preserve_peripheral_islands, engineer_requirements):
        from .circuit_islands import execute_island_preserving_mcu_upgrade

        eff_reqs = dict(engineer_requirements or {})
        eff_reqs.setdefault("allow_board_expansion", bool(allow_board_expand))
        return execute_island_preserving_mcu_upgrade(
            project_path,
            target_mcu,
            output_dir=output_dir,
            mcu_designator=mcu_designator,
            engineer_requirements=eff_reqs,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
            allow_live_lcsc=True,
        )
    rec_w_mm = round(plan["recommended_board_mil"][0] * 0.0254, 1)
    rec_h_mm = round(plan["recommended_board_mil"][1] * 0.0254, 1)

    if not allow_board_expand and old_size_mm is not None and (old_size_mm[0] + 1.0 < rec_w_mm):
        return {
            "ok": False,
            "status": "BOARD_TOO_SMALL_REQUIRES_EXPANSION",
            "applied": False,
            "message": (
                f"原板尺寸 {old_size_mm[0]}×{old_size_mm[1]} mm 物理上无法容纳 {target_profile.part_number} "
                f"({target_profile.package}) + 外围最小系统与双排针（至少需 {rec_w_mm}×{rec_h_mm} mm）。"
                f"请传入 allow_board_expand=True 允许自动扩板。"
            ),
        }

    pins_h_draft = generate_universal_board_pins_h(plan, target_profile)
    plan["board_pins_h_text"] = pins_h_draft
    dropped_periphs = list(plan.get("dropped_unmodeled_peripherals") or [])
    dropped_msg = (
        f" 注意：原板有 {len(dropped_periphs)} 个非标外围器件（{', '.join(d['designator'] for d in dropped_periphs[:6])}）"
        f"未自动建模迁入新原理图，详见 upgrade_plan.dropped_unmodeled_peripherals。"
        if dropped_periphs
        else ""
    )

    if not confirmed:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "message": (
                f"已完成 {plan['old_mcu_part']} → {target_profile.part_number} 跨封装/跨架构整板重塑方案规划（只读预演，未修改任何文件）。"
                f"{dropped_msg}"
                f"确认后请携带 confirmed=True 执行原理图重绘、4层扩板重摆、自研 45° 多层 A* 布线与官方 ERC/DRC 终审。"
            ),
            "source_board": {
                "path": str(src_epcb2),
                "size_mm": old_size_mm,
                "components": len(doc.components),
                "old_mcu": f"{plan['old_mcu_designator']} {plan['old_mcu_part']} ({plan['old_mcu_package']})",
            },
            "hardware_contract": contract.to_dict(),
            "upgrade_plan": {
                "target_mcu": f"{target_profile.part_number} ({target_profile.package}, {target_profile.lcsc_id})",
                "expanded_board_mm": (rec_w_mm, rec_h_mm),
                "stackup_4layer": stackup_name,
                "new_component_count": len(plan["sch_specs"]),
                "has_onboard_antenna": plan["has_onboard_antenna"],
                "removed_components": plan["removed_components"],
                "upgraded_components": plan["upgraded_components"],
                "added_components": plan["added_components"],
                "dropped_unmodeled_peripherals": dropped_periphs,
                "pin_migration_table": plan["pin_migration_table"],
                "sch_specs": plan["sch_specs"],
            },
            "board_pins_draft_h": pins_h_draft,
        }

    if detect_lceda_executable() is None:
        raise RuntimeError("执行跨封装原理图重建与 LCSC 封装导入需要本机安装嘉立创EDA专业版 (lceda-pro v4.1.70+)。")

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    staging_dir = out_root / "_staging_imported"
    proj_dir = out_root / "upgraded_project"
    stem_ascii = re.sub(r"[^A-Za-z0-9]+", "_", src_epcb2.stem).strip("_") or "Board"
    tgt_ascii = re.sub(r"[^A-Za-z0-9_\-]+", "_", target_profile.part_number).strip("_")
    safe_proj_name = f"{stem_ascii}_to_{tgt_ascii}"[:48]

    # Step A: Build real Schematic + native ERC + importChanges() into 4-layer PCB (isolated staging dir)
    sch_res = _build_schematic_and_import_pcb(staging_dir, safe_proj_name, plan["sch_specs"])
    staging_pcb_file = next(staging_dir.rglob("*.epcb2"))
    # Hard RT-001a assertion: verify EVERY power & ground pin on the target MCU received its PCB net across all symbol sub-parts!
    _assert_imported_mcu_power_ground_nets(staging_pcb_file, plan["sch_specs"])

    # Step B: Expand 4-layer PCB, modular placement, antenna keepout, GND/3V3 planes, & 45° A* route ALL nets
    #         driven by shared `BoardConstraintSet` + Stage 1/Stage 2 self-healing gates!
    pcb_res = _layout_and_route_upgraded_4layer_pcb(
        staging_pcb_file,
        proj_dir,
        plan,
        stackup_name=stackup_name,
        target_mcu_profile=target_profile,
    )
    eprj3_path = next(proj_dir.glob("*.eprj3"))
    pcb_file = Path(pcb_res["output_epcb2"])
    sch_file = next(proj_dir.rglob("*.esch2"))
    shutil.rmtree(staging_dir, ignore_errors=True)

    # Step C + Step D: STAGE 3 SELF-HEALING GATE — delegated directly to the global unified
    # `self_heal.verify_and_self_heal_pcb` (eliminating duplicated silkscreen/pour/fence/power/DRC loops!).
    sanitize_v3_schema_files(sch_file, pcb_file)
    erc_err_cnt = 0
    erc_issues: list[str] = []
    for item in (sch_res.get("ercDetail") or []):
        if isinstance(item, dict):
            typ = str(item.get("type") or "")
            name = str(item.get("name") or item.get("ruleName") or typ)
            cnt = max(1, len(item.get("primitives") or []))
            erc_issues.append(f"{typ}:{name}({cnt})")
            if "err" in typ.lower():
                erc_err_cnt += cnt

    exec_stage_warnings: list[str] = []
    heal_res = verify_and_self_heal_pcb(
        proj_dir,
        validate_erc_drc=validate_erc_drc,
        run_erc=False,
        max_rounds=2,
        inner_gnd_layer=pcb_res["inner_gnd_layer"],
        inner_pwr_layer=pcb_res["inner_pwr_layer"],
        min_clearance_mil=7.5,
        auto_heal_pour=True,
    )
    exec_stage_warnings.extend(heal_res.get("audit_warnings") or [])

    eprj3_path = next(proj_dir.glob("*.eprj3"))
    pcb_file = next(proj_dir.rglob("*.epcb2"))
    sch_file = next(proj_dir.rglob("*.esch2"))
    final_doc = parse_epcb2(pcb_file)

    validation: dict[str, Any] = dict(heal_res.get("validation") or {})
    if not validate_erc_drc:
        validation["format_ok"] = False
    else:
        validation.setdefault("format_ok", False)
    validation.setdefault("sch_format_errors", 0)
    validation.setdefault("pcb_format_errors", 0)
    validation["erc_passed"] = bool(sch_res.get("ercPassed")) and erc_err_cnt == 0
    validation["erc_errors"] = erc_err_cnt
    validation["erc_issues"] = erc_issues[:10]
    validation.setdefault("drc_ran", False)
    validation.setdefault("drc_passed", False)
    validation.setdefault("drc_clearance", 0)
    validation.setdefault("drc_total", 0)
    validation.setdefault("drc_by_category", {})

    diff_pair_audit: list[dict[str, Any]] = []
    for dp_item in (pcb_res.get("constraints", {}).get("diff_pairs") or []):
        pn = dp_item["pos_net"]
        nn = dp_item["neg_net"]
        tz = float(dp_item.get("target_zdiff_ohm", 90.0))
        fg = float(dp_item.get("freq_ghz", 0.48))
        try:
            dr = analyze_diff_pair(final_doc, pn, nn, target_zdiff_ohm=tz, freq_ghz=fg)
            diff_pair_audit.append(
                {
                    "pair": f"{pn}/{nn}",
                    "health_score": dr.health_score,
                    "zdiff_ohm": dr.z_diff_ohm,
                    "zdiff_error_pct": dr.z_diff_error_pct,
                    "pos_length_mil": dr.pos_length_mil,
                    "neg_length_mil": dr.neg_length_mil,
                    "skew_mil": dr.length_skew_mil,
                    "missing_return_vias": sum(1 for d in dr.defects if d.code == "MISSING_RETURN_VIA"),
                    "sharp_corners": sum(1 for d in dr.defects if d.code == "SHARP_CORNER_90"),
                    "ref_gnd_splits": sum(1 for d in dr.defects if d.code == "REF_GND_SPLIT"),
                }
            )
        except Exception as exc:
            exec_stage_warnings.append(f"audit_diff_pairs_live({pn}/{nn}): {type(exc).__name__}: {exc}")

    self_heal_rounds: list[dict[str, Any]] = [
        pcb_res["stage1_gate"],
        pcb_res["stage2_gate"],
        *list(heal_res.get("self_heal_rounds") or []),
    ]
    raw_pf = heal_res.get("preflight") or {}
    pf_summary = {
        "critical_count": int(raw_pf.get("critical_count", 0)),
        "warning_count": int(raw_pf.get("warning_count", 0)),
        "top_findings": [
            {
                "severity": f.get("severity"),
                "code": f.get("code"),
                "summary": f.get("summary") or str(f.get("message") or "")[:100],
            }
            for f in (raw_pf.get("top_findings") or [])[:10]
        ],
    }

    # Step E: Export BOM, board_pins.h, ECO.md, and SVG report_upgrade.html
    deliverables = _write_upgrade_deliverables(out_root, plan, sch_res, pcb_res, validation, pf_summary)
    aesthetic_score: dict[str, Any] = {}
    try:
        from ..eprj3.sch_parser import parse_esch2
        from .open_pattern_distill import compute_board_aesthetic_score

        aesthetic_score = compute_board_aesthetic_score(pcb_doc=final_doc, sch_doc=parse_esch2(sch_file))
    except Exception as exc:
        exec_stage_warnings.append(f"compute_board_aesthetic_score: {type(exc).__name__}: {exc}")
        aesthetic_score = {}

    return {
        "stage_warnings": list(pcb_res.get("stage_warnings") or []) + exec_stage_warnings,
        "ok": True,
        "status": "APPLIED",
        "mode": "full_board_framed_reconstruction",
        "applied": True,
        "needs_confirmation": False,
        "output_project_dir": str(proj_dir),
        "output_eprj3": str(eprj3_path),
        "output_esch2": str(sch_file),
        "output_epcb2": str(pcb_file),
        "deliverables": deliverables,
        "hardware_contract": contract.to_dict(),
        "aesthetic_score": aesthetic_score,
        "summary": {
            "old_mcu": f"{plan['old_mcu_designator']} {plan['old_mcu_part']} ({plan['old_mcu_package']})",
            "target_mcu": f"{target_profile.part_number} ({target_profile.package}, {target_profile.lcsc_id})",
            "old_board_mm": old_size_mm,
            "new_board_mm": pcb_res["board_size_mm"],
            "components_placed": sch_res["placedCount"],
            "pcb_components_imported": sch_res["pcbCompCount"],
            "nets_routed": pcb_res["nets_routed"],
            "nets_total": pcb_res["nets_total"],
            "routability_pct": pcb_res["routability_pct"],
            "unrouted_nets": pcb_res["unrouted_nets"],
            "gnd_plane_vias": pcb_res["gnd_plane_vias"],
            "v33_plane_vias": pcb_res["v33_plane_vias"],
            "total_segments": pcb_res["total_segments"],
            "total_transition_vias": pcb_res["total_transition_vias"],
            "ripup_reroute_resolved": pcb_res["ripup_reroute_resolved"],
            "constraints": pcb_res.get("constraints") or {},
            "silkscreen": {
                k: v
                for k, v in (pcb_res.get("silkscreen") or {}).items()
                if k != "relocated"
            },
            "diff_pairs": pcb_res.get("diff_pairs") or [],
            "diff_pair_audit": diff_pair_audit,
            "dropped_unmodeled_peripherals": dropped_periphs,
            "routing_time_s": pcb_res["routing_time_s"],
        },
        "dropped_unmodeled_peripherals": dropped_periphs,
        "self_heal_rounds": self_heal_rounds,
        "validation": validation,
        "preflight": pf_summary,
        "pin_migration_table": plan["pin_migration_table"],
    }
