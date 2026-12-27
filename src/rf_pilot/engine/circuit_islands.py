"""Circuit Island Incremental MCU Surgery Planner, Schematic/PCB Executor & Audit Engine.
Slimmed orchestrator (<= 1,500 lines) layered over `island_partition.py` & `island_pinmux.py`.
"""
from __future__ import annotations

import csv, hashlib, json, math, re, shutil, time
from collections import defaultdict
from pathlib import Path
from typing import Any
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli
from ..eprj3.geometry import component_body_box, is_ground_net_name, line_to_geometry, pad_to_geometry, via_to_geometry
from ..eprj3.parser import ComponentPrimitive, LinePrimitive, PcbDocument, SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2, parse_epcb2_line
from ..eprj3.sch_parser import SafeEschPatcher, SchematicDocument, _point_on_segment, find_esch2_files, parse_esch2
from ..physics.stackups import JLCPCB_STACKUPS
from .constraints import BoardConstraintSet, extract_board_constraints
from .datasheet_ingest import McuDatasheetProfile, ingest_mcu_datasheet
from .fixer import _board_bounds_polygon
from .island_partition import (
    BoardIslandPartition, BoundaryPort, CircuitIsland, _classify_island_category, _clean_attr_str, _comp_blob_upper,
    _comp_display_name, _comp_package_name, _comp_pads_map, _compute_drc_clearance_attribution, _infer_port_capability_and_group,
    _is_crystal_component, _is_passive_designator, _is_power_rail_net, _is_rail_net, _is_regulator_component,
    _prune_copper_graph_for_surgery, _reheal_excised_cavity_nets, _ripup_reroute_failed_nets, _safe_comp_bbox,
    detect_primary_mcu_or_carrier, partition_board_islands,
)
from .island_pinmux import (
    PinAssignment, PinmuxSolveResult, _angle_diff_deg, _apply_schematic_net_aliases, _enrich_pin_capabilities,
    _estimate_package_size_mil, _extract_poly_stroke_geoms, _generate_island_board_pins_h, _needs_digital_ldo_synthesis,
    _pad_has_explicit_copper_tie, _solve_min_cost_bipartite, _synthesize_incremental_min_system_specs,
    _tie_deferred_fine_pitch_vdd_pads, _transformed_pin_angle_and_side, match_island_ports_to_mcu_contract,
)
from .layout_router import PhysicsAwareAStarRouter, _find_orphaned_gnd_pads, _rip_up_committed_net, auto_place_clean_silkscreen, commit_route_to_doc_and_patcher, discover_signal_routing_layers
from .mcu_contract import McuHardwareContract, extract_mcu_hardware_contract
from .self_heal import _offline_clearance_violation_points, sanitize_v3_schema_files, verify_and_self_heal_pcb

__all__ = ["CircuitIsland", "BoundaryPort", "BoardIslandPartition", "PinAssignment", "PinmuxSolveResult", "detect_primary_mcu_or_carrier", "partition_board_islands", "match_island_ports_to_mcu_contract", "plan_island_preserving_mcu_upgrade", "execute_island_preserving_mcu_upgrade"]


# ---------------------------------------------------------------------------
# 1. Incremental MCU Surgery Planner (`plan_island_preserving_mcu_upgrade`)
# ---------------------------------------------------------------------------
def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    root = p.parent if (p.is_file() and p.suffix.lower() == ".eprj3") else (p if p.is_dir() else None)
    if root is not None:
        cands = sorted((root / "pcb").glob("*.epcb2")) or sorted(root.rglob("*.epcb2")) or sorted(root.rglob("*.epru"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可解析的 PCB/工程文件: {p}")


def plan_island_preserving_mcu_upgrade(
    project_path: str | Path, target_mcu: str, *, mcu_designator: str = "",
    engineer_requirements: dict[str, Any] | None = None, allow_live_lcsc: bool = True,
) -> dict[str, Any]:
    """Strictly read-only planner for topology-preserving Frozen-Island incremental MCU replacement."""
    stage_warnings: list[str] = []
    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    proj_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    try: esch_list = find_esch2_files(proj_root)
    except FileNotFoundError: esch_list = []
    sch_docs: list[SchematicDocument] = []
    for sf in esch_list:
        try: sch_docs.append(parse_esch2(sf))
        except Exception as exc: stage_warnings.append(f"parse_esch2({sf.name}): {type(exc).__name__}: {exc}")

    req = dict(engineer_requirements or {})
    partition = partition_board_islands(doc, sch_docs or None, mcu_designator=mcu_designator, preserve_regulator=True)
    target_profile = ingest_mcu_datasheet(target_mcu, allow_live_lcsc=allow_live_lcsc)
    contract = extract_mcu_hardware_contract(target_profile)

    cu_layers = doc.copper_layer_ids()
    upgrade_to_4layer = bool(req["upgrade_to_4layer"]) if "upgrade_to_4layer" in req else (len(cu_layers) < 4 and contract.pin_count >= 48)
    has_existing_swd = any(
        any(k in (p.net_name or "").upper() for k in ("SWDIO", "SWCLK"))
        for cid in partition.frozen_component_ids for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid)
    )
    dbg = contract.boot_reset_debug.debug_interface
    add_swd_header = (
        bool(req["add_swd_debug_header"]) if "add_swd_debug_header" in req
        else (not has_existing_swd and bool((dbg.swd_dio_pin and dbg.swd_clk_pin) or dbg.single_wire_debug_pin))
    )
    synth_pwr_flag = bool(req.get("synthesize_power_regulator_if_needed", True))
    needs_ldo, mcu_vdd_net, ldo_reason = _needs_digital_ldo_synthesis(doc, partition, contract)
    add_digital_ldo = bool(synth_pwr_flag and needs_ldo)
    if not add_digital_ldo:
        mcu_vdd_net = partition.board_rails.get("LOGIC_3V3") or partition.board_rails.get("MCU_VDD") or "3V3"
    allow_board_expansion = bool(req.get("allow_board_expansion", True))

    cav_w = partition.surgery_cavity_mil[2] - partition.surgery_cavity_mil[0]
    cav_h = partition.surgery_cavity_mil[3] - partition.surgery_cavity_mil[1]
    est_w, est_h = _estimate_package_size_mil(contract.package, contract.pin_count)
    fits_0 = (est_w <= cav_w + 40.0 and est_h <= cav_h + 40.0)
    fits_90 = (est_h <= cav_w + 40.0 and est_w <= cav_h + 40.0)
    target_layer = partition.old_mcu_layer_id
    best_angle = 0.0 if fits_0 else (90.0 if fits_90 else 0.0)

    pinmux = match_island_ports_to_mcu_contract(partition, target_profile, contract, target_layer=target_layer, mcu_angle_deg=best_angle)
    sch_specs, bom_added = _synthesize_incremental_min_system_specs(
        doc, partition, contract, pinmux,
        add_swd_header=add_swd_header, add_digital_ldo=add_digital_ldo,
        mcu_vdd_net=mcu_vdd_net, gnd_net=partition.board_rails.get("GND", "GND"),
        pwr_5v_net=partition.board_rails.get("PWR_5V", ""),
    )

    plan_payload = {
        "source_epcb2": str(epcb2), "old_mcu_designator": partition.old_mcu_designator,
        "old_mcu_part": partition.old_mcu_part, "old_mcu_package": partition.old_mcu_package,
        "old_mcu_layer_id": partition.old_mcu_layer_id, "target_mcu_part": contract.part_number,
        "target_mcu_package": contract.package, "target_mcu_lcsc": contract.lcsc_id,
        "target_mcu_designator": sch_specs[0]["des"], "target_layer_id": target_layer,
        "target_mcu_angle_deg": best_angle, "fits_in_surgery_cavity": bool(fits_0 or fits_90),
        "surgery_cavity_size_mil": [round(cav_w, 1), round(cav_h, 1)],
        "estimated_target_mcu_size_mil": [est_w, est_h],
        "engineer_requirements_resolved": {
            "upgrade_to_4layer": upgrade_to_4layer, "add_swd_debug_header": add_swd_header,
            "synthesize_power_regulator_if_needed": synth_pwr_flag, "will_add_digital_ldo": add_digital_ldo,
            "digital_ldo_reason": ldo_reason, "mcu_vdd_net": mcu_vdd_net,
            "allow_board_expansion": allow_board_expansion, "power_swap": req.get("power_swap"),
            "add_subcircuits_count": len(req.get("add_subcircuits") or []),
        },
        "island_partition": partition.to_dict(), "pinmux_solution": pinmux.to_dict(),
        "added_min_system_bom": bom_added, "removed_surgery_designators": list(partition.surgery_designators),
        "frozen_component_count": len(partition.frozen_component_ids),
        "preserved_copper_line_count": len(partition.preserved_line_ids),
        "stripped_copper_line_count": len(partition.stripped_line_ids),
    }
    plan_hash = hashlib.sha256(json.dumps(plan_payload, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()[:12]
    return {
        "ok": True, "status": "PLAN_READY", "applied": False, "plan_hash": plan_hash,
        "upgrade_plan": plan_payload, "stage_warnings": stage_warnings,
        "_internal": {
            "partition": partition, "target_profile": target_profile, "contract": contract,
            "pinmux": pinmux, "sch_specs": sch_specs, "bom_added": bom_added, "stage_warnings": stage_warnings,
        },
    }


# ---------------------------------------------------------------------------
# 2. Deterministic Schematic Ghost-Wire/NetFlag Cleanup & Empty-Page Reuse ([B4])
# ---------------------------------------------------------------------------
def _strip_default_drawing_frame_from_esch2(esch2_path: Path, *, stage_warnings: list[str] | None = None) -> int:
    """Remove default empty drawing-frame COMPONENT records from an `.esch2` page without modal GUI dialogs."""
    try:
        sdoc = parse_esch2(esch2_path)
    except Exception as exc:
        if stage_warnings is not None: stage_warnings.append(f"strip_drawing_frame({esch2_path.name}): {type(exc).__name__}: {exc}")
        return 0
    frame_cids = {cid for cid, c in sdoc.components.items() if c.is_drawing_frame}
    if not frame_cids:
        return 0
    kept_lines, removed = [], 0
    for ln in esch2_path.read_text(encoding="utf-8", errors="replace").splitlines():
        s = ln.strip()
        if not s: continue
        parsed = parse_epcb2_line(s)
        if parsed is not None:
            outer, inner = parsed
            rtype, rec_id = str(outer.get("type", "")), str(outer.get("id", ""))
            if (rtype == "COMPONENT" and rec_id in frame_cids) or (
                rtype == "ATTR" and isinstance(inner, dict)
                and (str(inner.get("parentId") or "") in frame_cids or any(str(inner.get("parentId") or "").startswith(f"{fc}-") for fc in frame_cids))
            ):
                removed += 1; continue
        kept_lines.append(s)
    if removed > 0:
        esch2_path.write_text("\n".join(kept_lines) + "\n", encoding="utf-8")
        sanitize_v3_schema_files(esch2_path, None)
    return removed


def _cleanup_surgery_schematic_pages(
    project_dir: Path, surgery_designators: list[str], pcb_doc: PcbDocument | None = None,
    *, only_touched_pages: bool = True, stage_warnings: list[str] | None = None,
) -> dict[str, Any]:
    """Deterministically clean deleted-surgery `.esch2` sheets & flag 0-real-component pages for in-place reuse."""
    surg_set = {d.strip().upper() for d in surgery_designators if d and d.strip()}
    pcb_pin_nets: dict[tuple[str, str], str] = {}
    if pcb_doc is not None:
        comp_des_map = {cid: (c.designator or "").strip().upper() for cid, c in pcb_doc.components.items()}
        for pad in pcb_doc.pads.values():
            if not pad.net_name:
                continue
            for cid, des_u in comp_des_map.items():
                if des_u and pad_belongs_to_comp_id(pad.id, cid):
                    pcb_pin_nets[(des_u, str(pad.num).strip().upper())] = pad.net_name.strip()
                    break
    try:
        esch_files = find_esch2_files(project_dir)
    except FileNotFoundError:
        return {"touched_pages": [], "reusable_empty_pages": [], "removed_components": 0, "removed_wires": 0, "removed_net_flags": 0, "restored_net_labels": 0}

    touched_pages: list[str] = []
    reusable_empty_pages: list[dict[str, str]] = []
    bridged_name_sets: list[set[str]] = []
    tot_rm_comps = tot_rm_wires = tot_rm_nflags = tot_restored_nets = 0

    for sf in esch_files:
        try:
            sdoc = parse_esch2(sf)
        except Exception as exc:
            if stage_warnings is not None:
                stage_warnings.append(f"cleanup_sch_parse({sf.name}): {type(exc).__name__}: {exc}")
            continue
        surg_comp_ids = [cid for cid, c in sdoc.components.items() if (c.designator or "").strip().upper() in surg_set]
        if only_touched_pages and not surg_comp_ids:
            continue

        # 1. Snapshot pre-surgery net names for all surviving real BOM components BEFORE deleting surgery parts
        is_real_bom = lambda comp: bool((comp.designator or "").strip()) and not comp.is_net_flag and not comp.is_drawing_frame
        deleted_surg_pts = [
            (px, py, sdoc.components[cid].page_uuid)
            for cid in surg_comp_ids if cid in sdoc.components
            for px, py in (list(sdoc.get_component_pin_tips(cid).values()) or [(sdoc.components[cid].x, sdoc.components[cid].y)])
        ]
        pre_pin_nets: dict[tuple[str, str], str] = {}
        for cid, c in sdoc.components.items():
            if cid in surg_comp_ids or not is_real_bom(c):
                continue
            des_u = (c.designator or "").strip().upper()
            try:
                p_nets = sdoc.get_component_pin_nets(cid)
            except Exception as exc:
                p_nets = {}
                if stage_warnings is not None:
                    stage_warnings.append(f"pre_pin_nets({sf.name}:{des_u}): {type(exc).__name__}: {exc}")
            for pnum in set(p_nets.keys()) | set(sdoc.get_component_pin_tips(cid).keys()):
                pnum_u = str(pnum).strip().upper()
                resolved = (p_nets.get(pnum) or "").strip() or pcb_pin_nets.get((des_u, pnum_u), "")
                if resolved:
                    pre_pin_nets[(cid, pnum_u)] = resolved

        # Snapshot multi-label schematic bridge wires BEFORE `spatcher.delete_component` pops wires touching surgery parts!
        pre_nfs = [c for c in sdoc.components.values() if not c.is_drawing_frame and not is_real_bom(c)]
        pre_nf_pts = {nf.id: (list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]) for nf in pre_nfs}
        for wg_pre in sdoc.wires.values():
            nms_pre = {
                n for n in (
                    {(wg_pre.net_name or "").strip(), (wg_pre.resolved_net or "").strip()}
                    | {
                        (nf.global_net_name or nf.name or "").strip() for nf in pre_nfs
                        if (not wg_pre.page_uuid or not nf.page_uuid or wg_pre.page_uuid == nf.page_uuid)
                        and any(_point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.2) for nx, ny in pre_nf_pts[nf.id] for s in wg_pre.segments)
                    }
                ) if n and not n.startswith("$") and not _is_rail_net(n)
            }
            if len(nms_pre) >= 2:
                bridged_name_sets.append(nms_pre)

        spatcher = SafeEschPatcher(sdoc)
        for cid in surg_comp_ids:
            if cid in sdoc.components:
                spatcher.delete_component(cid)
                tot_rm_comps += 1

        # 2. Surviving real business BOM components (non-empty designator!) & their pin tip coordinates
        surviving_real_comps = [c for c in sdoc.components.values() if is_real_bom(c)]
        surviving_real_pins: list[tuple[float, float, str, str, str]] = []
        for c in surviving_real_comps:
            tips_c = sdoc.get_component_pin_tips(c.id)
            if tips_c:
                for pnum, (px, py) in tips_c.items():
                    surviving_real_pins.append((px, py, c.page_uuid, c.id, pre_pin_nets.get((c.id, str(pnum).strip().upper()), "")))
            else:
                for wg_fb in sdoc.wires.values():
                    if c.page_uuid and wg_fb.page_uuid and c.page_uuid != wg_fb.page_uuid:
                        continue
                    for seg_fb in wg_fb.segments:
                        for ex_fb, ey_fb in ((seg_fb.start_x, seg_fb.start_y), (seg_fb.end_x, seg_fb.end_y)):
                            if math.hypot(ex_fb - c.x, ey_fb - c.y) <= 95.0:
                                surviving_real_pins.append((ex_fb, ey_fb, c.page_uuid, c.id, wg_fb.resolved_net or wg_fb.net_name or ""))

        # 3. Connected wire-group networks (Union-Find on touching segments per page)
        wids = list(sdoc.wires.keys())
        uf = {w: w for w in wids}

        def _find(x: str) -> str:
            while uf[x] != x:
                uf[x] = uf[uf[x]]
                x = uf[x]
            return x

        for i in range(len(wids)):
            w1 = sdoc.wires[wids[i]]
            for j in range(i + 1, len(wids)):
                w2 = sdoc.wires[wids[j]]
                if w1.page_uuid and w2.page_uuid and w1.page_uuid != w2.page_uuid:
                    continue
                if any(
                    _point_on_segment(s1.start_x, s1.start_y, s2.start_x, s2.start_y, s2.end_x, s2.end_y, tol=1.0)
                    or _point_on_segment(s1.end_x, s1.end_y, s2.start_x, s2.start_y, s2.end_x, s2.end_y, tol=1.0)
                    or _point_on_segment(s2.start_x, s2.start_y, s1.start_x, s1.start_y, s1.end_x, s1.end_y, tol=1.0)
                    or _point_on_segment(s2.end_x, s2.end_y, s1.start_x, s1.start_y, s1.end_x, s1.end_y, tol=1.0)
                    for s1 in w1.segments for s2 in w2.segments
                ):
                    ra, rb = _find(wids[i]), _find(wids[j])
                    if ra != rb:
                        uf[rb] = ra

        wire_clusters: dict[str, list[str]] = defaultdict(list)
        for wid in wids:
            wire_clusters[_find(wid)].append(wid)

        # Include both `is_net_flag` AND empty-designator NetPort/NetLabel symbols so floating CAM_* ports around deleted U7 are stripped
        net_flags = [c for c in sdoc.components.values() if not c.is_drawing_frame and not is_real_bom(c)]
        nf_pts_map = {nf.id: (list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]) for nf in net_flags}

        for cl_wids in wire_clusters.values():
            cl_segs = [seg for wid in cl_wids for seg in sdoc.wires[wid].segments]
            cl_page = sdoc.wires[cl_wids[0]].page_uuid
            hit_pins = [
                pnet for px, py, p_pg, _, pnet in surviving_real_pins
                if (not cl_page or not p_pg or cl_page == p_pg)
                and any(_point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.0) for s in cl_segs)
            ]
            if not hit_pins:
                cl_names = {
                    n for n in (
                        {(sdoc.wires[w].net_name or "").strip() for w in cl_wids}
                        | {(sdoc.wires[w].resolved_net or "").strip() for w in cl_wids}
                        | {
                            (nf.global_net_name or nf.name or "").strip() for nf in net_flags
                            if (not cl_page or not nf.page_uuid or cl_page == nf.page_uuid)
                            and any(_point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.2) for nx, ny in nf_pts_map[nf.id] for s in cl_segs)
                        }
                    ) if n and not n.startswith("$") and not _is_rail_net(n)
                }
                if len(cl_names) >= 2:
                    bridged_name_sets.append(cl_names)
                for wid in cl_wids: spatcher.delete_wire(wid); tot_rm_wires += 1
            else:
                has_net = any((sdoc.wires[wid].net_name or "").strip() for wid in cl_wids) or any(
                    (nf.global_net_name or nf.name) and (not cl_page or not nf.page_uuid or cl_page == nf.page_uuid)
                    and _point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.0)
                    for nf in net_flags for nx, ny in nf_pts_map[nf.id] for s in cl_segs
                )
                valid_hit_nets = [n for n in hit_pins if n]
                if not has_net and valid_hit_nets:
                    spatcher.rename_wire_or_netflag(cl_wids[0], valid_hit_nets[0]); tot_restored_nets += 1

        # 4. Strip orphan `is_net_flag` / `NetPort` symbols & peel open-ended wire branches pointing to deleted surgery pins
        surviving_segs = [(wg.page_uuid, seg) for wg in sdoc.wires.values() for seg in wg.segments]
        for nf in list(net_flags):
            if nf.id not in sdoc.components:
                continue
            nf_pts = nf_pts_map[nf.id]
            alive = any(
                (not nf.page_uuid or not wpg or nf.page_uuid == wpg)
                and _point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.0)
                for nx, ny in nf_pts for wpg, s in surviving_segs
            ) or any(
                (not nf.page_uuid or not ppg or nf.page_uuid == ppg) and math.hypot(nx - px, ny - py) <= 1.0
                for nx, ny in nf_pts for px, py, ppg, _, _ in surviving_real_pins
            )
            if not alive:
                for nx, ny in nf_pts:
                    deleted_surg_pts.append((nx, ny, nf.page_uuid))
                spatcher.delete_component(nf.id)
                tot_rm_nflags += 1

        if deleted_surg_pts:
            live_nf_pts = [(nx, ny, nf.page_uuid) for nf in net_flags if nf.id in sdoc.components for nx, ny in nf_pts_map[nf.id]]
            for wg_p in list(sdoc.wires.values()):
                if len(wg_p.segments) <= 1:
                    continue
                for _ in range(len(wg_p.segments) - 1):
                    if len(wg_p.segments) <= 1:
                        break
                    peeled = False
                    for seg_p in list(wg_p.segments):
                        others = [s for s in wg_p.segments if s.id != seg_p.id]
                        for ex, ey in ((seg_p.start_x, seg_p.start_y), (seg_p.end_x, seg_p.end_y)):
                            if any(_point_on_segment(ex, ey, o.start_x, o.start_y, o.end_x, o.end_y, tol=0.8) for o in others):
                                continue
                            if any(math.hypot(ex - px, ey - py) <= 1.5 for px, py, ppg, _, _ in surviving_real_pins if not wg_p.page_uuid or not ppg or wg_p.page_uuid == ppg):
                                continue
                            if any(math.hypot(ex - nx, ey - ny) <= 1.5 for nx, ny, npg in live_nf_pts if not wg_p.page_uuid or not npg or wg_p.page_uuid == npg):
                                continue
                            if (
                                any(math.hypot(ex - dx, ey - dy) <= 2.5 for dx, dy, dpg in deleted_surg_pts if not wg_p.page_uuid or not dpg or wg_p.page_uuid == dpg)
                                or any(math.hypot(o.start_x - nx, o.start_y - ny) <= 1.5 or math.hypot(o.end_x - nx, o.end_y - ny) <= 1.5 for o in others for nx, ny, npg in live_nf_pts if not wg_p.page_uuid or not npg or wg_p.page_uuid == npg)
                            ):
                                spatcher.delete_wire_segment(seg_p.id, page_uuid=wg_p.page_uuid)
                                tot_rm_wires += 1
                                peeled = True
                                break
                        if peeled:
                            break
                    if not peeled:
                        break

        if spatcher.pending_count > 0:
            spatcher.write_to_file(sf)
            sanitize_v3_schema_files(sf, None)
            touched_pages.append(sf.name)

        # 5. Detect 0-real-component empty carrier pages (e.g. AD9833 core.esch2) for direct in-place reuse
        if len(surviving_real_comps) == 0:
            _strip_default_drawing_frame_from_esch2(sf, stage_warnings=stage_warnings)
            reusable_empty_pages.append({"path": str(sf), "name": sf.name, "doc_uuid": sdoc.doc_uuid})

    net_alias_map: dict[str, str] = {}
    if bridged_name_sets:
        surviving_sch_nets: set[str] = set()
        for sf_chk in esch_files:
            try:
                sd_chk = parse_esch2(sf_chk)
                surviving_sch_nets.update((w.net_name or "").strip() for w in sd_chk.wires.values() if (w.net_name or "").strip())
                surviving_sch_nets.update((w.resolved_net or "").strip() for w in sd_chk.wires.values() if (w.resolved_net or "").strip())
                for c_chk in sd_chk.components.values():
                    if not c_chk.is_drawing_frame and not (bool((c_chk.designator or "").strip()) and not c_chk.is_net_flag):
                        nm = (c_chk.global_net_name or c_chk.name or "").strip()
                        if nm: surviving_sch_nets.add(nm)
            except Exception as exc:
                if stage_warnings is not None: stage_warnings.append(f"alias_scan({sf_chk.name}): {type(exc).__name__}: {exc}")
        for cset_n in bridged_name_sets:
            surv = [n for n in sorted(cset_n) if n in surviving_sch_nets]
            if len(surv) == 1:
                net_alias_map.update({old_n: surv[0] for old_n in sorted(cset_n) if old_n not in surviving_sch_nets})

    return {
        "touched_pages": touched_pages, "reusable_empty_pages": reusable_empty_pages,
        "removed_components": tot_rm_comps, "removed_wires": tot_rm_wires,
        "removed_net_flags": tot_rm_nflags, "restored_net_labels": tot_restored_nets,
        "net_alias_map": net_alias_map,
    }


# ---------------------------------------------------------------------------
# 3. Headless EasyEDA Pro Incremental Schematic + PCB Sync
# ---------------------------------------------------------------------------
def _clone_or_stage_project(project_path: str | Path, dest_dir: Path) -> Path:
    epcb2 = _resolve_input_epcb2(project_path)
    src_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    if dest_dir.exists(): shutil.rmtree(dest_dir)
    if list(src_root.glob("*.eprj3")):
        shutil.copytree(src_root, dest_dir); return next(dest_dir.glob("*.eprj3"))
    dest_dir.mkdir(parents=True, exist_ok=True); (dest_dir / "pcb").mkdir(exist_ok=True)
    shutil.copy2(epcb2, dest_dir / "pcb" / epcb2.name)
    eprj3 = dest_dir / f"{epcb2.stem}.eprj3"
    eprj3.write_text(json.dumps({"name": epcb2.stem, "version": "3.0"}, indent=2) + "\n", encoding="utf-8")
    return eprj3


def _build_builtin_framed_schematic_js(sch_specs: list[dict[str, Any]], page_title: str = "MCU_Core_Upgrade") -> str:
    return f"const specs={json.dumps(sch_specs, ensure_ascii=False)}; return {{ok:false, error:'sch_block_layout required', page:{json.dumps(page_title)}, count:specs.length}};"


def _sync_incremental_mcu_schematic_and_pcb(
    eprj3_path: Path, surgery_designators: list[str], sch_specs: list[dict[str, Any]],
    *, target_layer_id: int = 1, reuse_page_uuid: str = "", stage_warnings: list[str] | None = None,
) -> dict[str, Any]:
    """Build new MCU min-system on reused empty carrier sheet or new `"MCU_Core_Upgrade"` sheet and sync to PCB."""
    cli = LcedaCli()
    sid = cli.open_project(eprj3_path, headless=True)
    try:
        pages: list[dict[str, Any]] = []
        for _ in range(25):
            probe = cli.invoke(sid, "const p = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) ? (await eda.dmt_Schematic.getAllSchematicPagesInfo()) : []; return { pages: p || [] };", timeout=30)
            pages = (probe.get("value") or {}).get("pages") or []
            if pages: break
            time.sleep(0.8)
        if not pages:
            raise RuntimeError("无头 EasyEDA 会话未能加载原理图页面。")

        existing_max_x = 0.0
        try: esch_for_bounds = find_esch2_files(eprj3_path.parent)
        except FileNotFoundError: esch_for_bounds = []
        for esf in esch_for_bounds:
            try:
                esd = parse_esch2(esf)
                existing_max_x = max([existing_max_x, *(float(ec.x) for ec in esd.components.values() if not ec.is_drawing_frame)])
            except Exception as exc:
                if stage_warnings is not None: stage_warnings.append(f"sch_bounds({esf.name}): {type(exc).__name__}: {exc}")

        new_page_js_body = shared_page_js_body = ""
        try:
            from . import sch_block_layout  # type: ignore

            plan_new = sch_block_layout.plan_hierarchical_schematic_blocks(sch_specs, mode="circuit_islands", title_prefix="MCU Core Upgrade")
            plan_new["run_import_changes"], plan_new["draw_sheet_frame"] = False, True
            new_page_js_body = sch_block_layout.generate_framed_schematic_builder_js(plan_new, "__TARGET_PAGE_UUID__", clear_page=False, run_import_changes=False).replace('"__TARGET_PAGE_UUID__"', "targetPageUuid")
            plan_shared = json.loads(json.dumps(plan_new))
            plan_shared["draw_sheet_frame"] = False
            x_shift = int(round((existing_max_x + 520.0) / 10.0) * 10)
            for blk in plan_shared.get("blocks") or []:
                if isinstance(blk.get("bbox"), list) and len(blk["bbox"]) >= 4: blk["bbox"][0] += x_shift; blk["bbox"][2] += x_shift
                for mf_b in blk.get("motifs") or []:
                    for kx in ("x", "bus_x", "x_left", "x_right"):
                        if isinstance(mf_b.get(kx), (int, float)): mf_b[kx] += x_shift
            for sp_it in plan_shared.get("specs") or []:
                if "x" in sp_it: sp_it["x"] = int(sp_it["x"]) + x_shift
            for mf in plan_shared.get("motifs") or plan_shared.get("wiring_motifs") or []:
                for kx in ("x", "bus_x", "x_left", "x_right"):
                    if isinstance(mf.get(kx), (int, float)): mf[kx] += x_shift
            shared_page_js_body = sch_block_layout.generate_framed_schematic_builder_js(plan_shared, "__TARGET_PAGE_UUID__", clear_page=False, run_import_changes=False).replace('"__TARGET_PAGE_UUID__"', "targetPageUuid")
        except ImportError as exc:
            if stage_warnings is not None: stage_warnings.append(f"sch_block_layout_import: {type(exc).__name__}: {exc}")

        if not new_page_js_body:
            new_page_js_body = shared_page_js_body = _build_builtin_framed_schematic_js(sch_specs, page_title="MCU_Core_Upgrade")

        surg_des_u = sorted({d.strip().upper() for d in surgery_designators if d})
        pcb_specs_js = json.dumps([{"des": s["des"], "cid": s.get("cid", ""), "pkg": s.get("pkg", "")} for s in sch_specs], ensure_ascii=False)
        js_delete_and_build = f"""
        const surgSet = new Set({json.dumps(surg_des_u)}), reusePageUuid = {json.dumps(reuse_page_uuid or "")};
        const pages = (await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [];
        const schList = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicsInfo) ? ((await eda.dmt_Schematic.getAllSchematicsInfo()) || []) : [];
        let deletedCount = 0, firstSchUuid = (schList[0] && schList[0].uuid) ? String(schList[0].uuid) : '';
        for (const pg of pages) {{
          if (!firstSchUuid && (pg.parentSchematicUuid || pg.schematicUuid)) firstSchUuid = String(pg.parentSchematicUuid || pg.schematicUuid);
          await eda.dmt_EditorControl.openDocument(String(pg.uuid)); await new Promise(r => setTimeout(r, 250));
          const toDel = ((await eda.sch_PrimitiveComponent.getAll()) || []).filter(c => surgSet.has(String((c.getState_Designator && c.getState_Designator()) || '').trim().toUpperCase())).map(c => c.getState_PrimitiveId());
          if (toDel.length) {{ await eda.sch_PrimitiveComponent.delete(toDel); deletedCount += toDel.length; }}
          if (eda.sch_Document && eda.sch_Document.save) await eda.sch_Document.save();
        }}
        let targetPageUuid = String(pages[0].uuid), createdNewPage = false, reusedEmptyPage = false;
        const matchedReuse = reusePageUuid ? pages.find(pg => String(pg.uuid) === reusePageUuid) : null;
        if (matchedReuse) {{
          targetPageUuid = String(matchedReuse.uuid); reusedEmptyPage = true;
          try {{ if (eda.dmt_Schematic && eda.dmt_Schematic.modifySchematicPageName) await eda.dmt_Schematic.modifySchematicPageName(targetPageUuid, 'MCU_Core_Upgrade'); }} catch (_rn) {{}}
        }} else {{
          try {{
            if (eda.dmt_Schematic && eda.dmt_Schematic.createSchematicPage && firstSchUuid) {{
              const np = await eda.dmt_Schematic.createSchematicPage(firstSchUuid, 'MCU_Core_Upgrade');
              if (np) {{ targetPageUuid = typeof np === 'string' ? np : String(np.uuid || targetPageUuid); createdNewPage = true; }}
            }}
          }} catch (_e) {{}}
        }}
        await eda.dmt_EditorControl.openDocument(targetPageUuid); await new Promise(r => setTimeout(r, 400));
        const buildRes = (createdNewPage || reusedEmptyPage) ? await (async () => {{ {new_page_js_body} }})() : await (async () => {{ {shared_page_js_body} }})();
        if (eda.sch_Document && eda.sch_Document.save) await eda.sch_Document.save();
        await new Promise(r => setTimeout(r, 500));

        const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || []) : [];
        let imported = false, deletedPcbSurgCount = 0; const directCreatedPcb = [], directCreateErrors = [], pcbSpecs = {pcb_specs_js};
        if (pcbs.length) {{
          await eda.dmt_EditorControl.openDocument(String(pcbs[0].uuid)); await new Promise(r => setTimeout(r, 650));
          const pcbToDel = ((await eda.pcb_PrimitiveComponent.getAll()) || []).filter(pc => surgSet.has(String((pc.getState_Designator && pc.getState_Designator()) || '').trim().toUpperCase())).map(pc => pc.getState_PrimitiveId());
          if (pcbToDel.length) {{ await eda.pcb_PrimitiveComponent.delete(pcbToDel); deletedPcbSurgCount = pcbToDel.length; await new Promise(r => setTimeout(r, 400)); }}
          try {{ const bList = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo) ? ((await eda.dmt_Board.getAllBoardsInfo()) || []) : []; if (!bList.length && firstSchUuid && eda.dmt_Board && eda.dmt_Board.createBoard) {{ await eda.dmt_Board.createBoard(firstSchUuid, String(pcbs[0].uuid)); await new Promise(r => setTimeout(r, 500)); }} }} catch (_be) {{}}
          if (eda.pcb_Document && eda.pcb_Document.importChanges) {{
            for (let impPass = 0; impPass < 2; impPass++) {{
              try {{ imported = Boolean(await eda.pcb_Document.importChanges(firstSchUuid || undefined, true)) || imported; }} catch (_ie) {{ try {{ imported = Boolean(await eda.pcb_Document.importChanges(firstSchUuid || undefined)) || imported; }} catch (_ie2) {{}} }}
              let prevNetPads = -1, stableTicks = 0;
              for (let w = 0; w < 12; w++) {{
                await new Promise(r => setTimeout(r, 350));
                const netPads = ((eda.pcb_PrimitivePad && eda.pcb_PrimitivePad.getAll) ? ((await eda.pcb_PrimitivePad.getAll()) || []) : []).filter(pd => pd && pd.getState_Net && String(pd.getState_Net() || '').trim()).length;
                if (netPads > 0 && netPads === prevNetPads) {{ if (++stableTicks >= 2) break; }} else {{ stableTicks = 0; }}
                prevNetPads = netPads;
              }}
              if (!imported) break;
            }}
          }}
          const presentDes = new Set(((await eda.pcb_PrimitiveComponent.getAll()) || []).map(pc => String((pc.getState_Designator && pc.getState_Designator()) || '').trim().toUpperCase()).filter(Boolean));
          const missingSpecs = pcbSpecs.filter(sp => !presentDes.has(String(sp.des || '').trim().toUpperCase()));
          if (missingSpecs.length) {{
            const sysLibId = (eda.lib_LibrariesList && eda.lib_LibrariesList.getSystemLibraryUuid) ? await eda.lib_LibrariesList.getSystemLibraryUuid() : undefined;
            const mCids = Array.from(new Set(missingSpecs.map(s => String(s.cid || '').trim().toUpperCase()).filter(Boolean)));
            const mDevByCid = {{}};
            for (const d of (mCids.length ? ((await eda.lib_Device.getByLcscIds(mCids, sysLibId)) || []) : [])) {{ const op = d.otherProperty || {{}}; const cid = String(d.supplierId || op['Supplier Part'] || '').trim().toUpperCase(); if (cid && !mDevByCid[cid]) mDevByCid[cid] = d; }}
            for (let mi = 0; mi < missingSpecs.length; mi++) {{
              const sp = missingSpecs[mi], cidU = String(sp.cid || '').trim().toUpperCase();
              let dev = mDevByCid[cidU];
              if (!dev && cidU && eda.lib_Device && eda.lib_Device.searchByProperties) {{ try {{ const sl = (await eda.lib_Device.searchByProperties({{ supplierId: cidU }}, sysLibId, undefined, undefined, 5, 1)) || []; if (sl.length) dev = sl[0]; }} catch (_se) {{}} }}
              if (!dev && sp.pkg && eda.lib_Device && eda.lib_Device.search) {{ try {{ const sl = (await eda.lib_Device.search(String(sp.pkg), sysLibId, undefined, undefined, 15, 1)) || []; dev = sl.find(it => it && it.uuid && (it.footprintUuid || it.footprint)) || sl[0]; }} catch (_se2) {{}} }}
              if (!dev) {{ directCreateErrors.push(sp.des + ':device_not_found(' + cidU + ')'); continue; }}
              try {{
                const pComp = await eda.pcb_PrimitiveComponent.create({{ libraryUuid: dev.libraryUuid || sysLibId, uuid: dev.uuid }}, {1 if int(target_layer_id) != 2 else 2}, 200 + (mi % 6) * 180, 200 + Math.floor(mi / 6) * 180, 0, false);
                if (pComp) {{ await eda.pcb_PrimitiveComponent.modify(pComp.getState_PrimitiveId(), {{ designator: sp.des }}); directCreatedPcb.push(sp.des); }}
                else directCreateErrors.push(sp.des + ':create_returned_empty');
              }} catch (ce) {{ directCreateErrors.push(sp.des + ':' + String(ce)); }}
            }}
            await new Promise(r => setTimeout(r, 600));
          }}
          if (eda.pcb_Document && eda.pcb_Document.save) await eda.pcb_Document.save();
          await new Promise(r => setTimeout(r, 700));
        }}
        return {{ ok: true, deletedCount, deletedPcbSurgCount, createdNewPage, reusedEmptyPage, targetPageUuid, imported, directCreatedPcb, directCreateErrors, buildRes }};
        """
        res = cli.invoke(sid, js_delete_and_build, timeout=180)
        return res.get("value") or {"ok": False, "raw": res}
    finally:
        try:
            cli.close_session(sid, destroy=True)
        except Exception as exc:
            if stage_warnings is not None:
                stage_warnings.append(f"close_sync_session: {type(exc).__name__}: {exc}")


# ---------------------------------------------------------------------------
# 4. Cavity Placement, LDO-Cap Anchoring, H_SWD Silkscreen Avoidance & Dual-Side Silkscreen ([B6])
# ---------------------------------------------------------------------------
def _move_component_with_layer(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, comp: ComponentPrimitive,
    new_x: float, new_y: float, new_angle: float, target_layer_id: int,
) -> dict[str, Any]:
    """Move/rotate `comp`, handling `L1 <-> L2` flip including pad mirror AND silkscreen ATTR layer (L3 <-> L4)."""
    if (comp.layer_id != target_layer_id) and (target_layer_id in (1, 2)):
        if abs(comp.angle % 360.0) > 1e-4:
            patcher.move_component(comp, comp.x, comp.y, new_angle=0.0)
        comp.layer_id = target_layer_id
        comp.raw["layerId"] = target_layer_id
        silk_lid = 4 if target_layer_id == 2 else 3
        for arec in doc.compacted_records.values():
            if arec.rec_type == "ATTR" and isinstance(arec.data, dict) and str(arec.data.get("parentId") or "") == comp.id and int(arec.data.get("layerId") or 0) in (3, 4):
                na = dict(arec.data, layerId=silk_lid)
                arec.data = na
                patcher._pending_lines.append(patcher._format_record("ATTR", arec.rec_id, patcher._alloc_ticket(), na))
        for pad in doc.pads.values():
            if pad_belongs_to_comp_id(pad.id, comp.id):
                pad.center_y = round(2.0 * comp.y - pad.center_y, 4)
                pad.pad_angle = round((-pad.pad_angle) % 360.0, 4)
                if pad.layer_id in (1, 2):
                    pad.layer_id = target_layer_id
    return patcher.move_component(comp, new_x, new_y, new_angle=new_angle)


def _sync_new_components_silkscreen_layers(doc: PcbDocument, patcher: SafeEpcb2Patcher, new_comp_ids: set[str]) -> int:
    """Guarantee every newly added component's Designator ATTR lives on L3 (Top) or L4 (Bottom) matching `comp.layer_id`."""
    synced = 0
    for arec in doc.compacted_records.values():
        if arec.rec_type != "ATTR" or not isinstance(arec.data, dict): continue
        pid = str(arec.data.get("parentId") or "")
        if pid not in new_comp_ids or str(arec.data.get("key") or "") != "Designator": continue
        comp = doc.components.get(pid)
        if comp is None: continue
        want_lid = 4 if comp.layer_id == 2 else 3
        if int(arec.data.get("layerId") or 0) != want_lid:
            na = dict(arec.data, layerId=want_lid); arec.data = na
            patcher._pending_lines.append(patcher._format_record("ATTR", arec.rec_id, patcher._alloc_ticket(), na))
            synced += 1
    return synced


def _delete_region_record(doc: PcbDocument, patcher: SafeEpcb2Patcher, region_id: str) -> None:
    patcher._pending_lines.append(patcher._format_record("REGION", region_id, patcher._alloc_ticket(), None))
    doc.regions.pop(region_id, None)


def _expand_board_if_needed(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, mcu_comp: ComponentPrimitive, frozen_occ_poly: Any,
    *, allow_expansion: bool, preferred_xy: tuple[float, float] | None = None, stage_warnings: list[str] | None = None,
) -> Polygon:
    bpoly = _board_bounds_polygon(doc)
    if bpoly is None or bpoly.is_empty:
        return Polygon([(0, 0), (2000, 0), (2000, 2000), (0, 2000)])
    if not allow_expansion:
        return bpoly
    bx0, by0, bx1, by1 = bpoly.bounds
    mb = _safe_comp_bbox(doc, mcu_comp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id)])
    mw, mh = max(200.0, (mb[2] - mb[0]) + 150.0), max(200.0, (mb[3] - mb[1]) + 150.0)
    safe_b = bpoly.buffer(-26.0)
    probe_xs = [bx0 + mw * 0.52 + f * max(0.0, (bx1 - bx0 - mw * 1.04)) for f in (0.5, 0.35, 0.65, 0.2, 0.8, 0.05, 0.95)]
    probe_ys = [by0 + mh * 0.52 + f * max(0.0, (by1 - by0 - mh * 1.04)) for f in (0.5, 0.35, 0.65, 0.2, 0.8)]
    for tx, ty in ([preferred_xy] if preferred_xy is not None else []) + [(x, y) for x in probe_xs for y in probe_ys]:
        cand = shapely_box(tx - mw * 0.5, ty - mh * 0.5, tx + mw * 0.5, ty + mh * 0.5)
        if safe_b.contains(cand) and (frozen_occ_poly.is_empty or not cand.intersects(frozen_occ_poly)):
            return bpoly
    new_bx1 = round(bx1 + mw + 120.0, 1)
    patcher.set_board_outline_rect(bx0, by0, new_bx1, by1, corner_radius_mil=30.0)
    new_rect = [(bx0 + 18.0, by0 + 18.0), (new_bx1 - 18.0, by0 + 18.0), (new_bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
    for pr in list(doc.pours.values()):
        try:
            patcher.reshape_pour(pr, new_rect, outline_inset_mil=18.0)
        except Exception as exc:
            if stage_warnings is not None:
                stage_warnings.append(f"reshape_pour_expand(L{pr.layer_id}): {type(exc).__name__}: {exc}")
    return _board_bounds_polygon(doc) or shapely_box(bx0, by0, new_bx1, by1)


def _collect_existing_silkscreen_boxes(doc: PcbDocument, exclude_comp_ids: set[str]) -> Any:
    """Collect Top/Bottom (L3/L4) existing silkscreen text/logo/frame boxes for `H_SWD` soft avoidance."""
    from .preflight import designator_text_polygon

    geoms: list[Any] = []
    for rec in doc.compacted_records.values():
        if not isinstance(rec.data, dict):
            continue
        d = rec.data
        if int(d.get("layerId") or 0) not in (3, 4):
            continue
        pid = str(d.get("parentId") or "")
        if pid and pid in exclude_comp_ids:
            continue
        if rec.rec_type in ("STRING", "TEXT"):
            txt = str(d.get("text") or d.get("value") or "").strip()
            if txt and "x" in d and "y" in d:
                try:
                    tx, ty, fs = float(d["x"]), float(d["y"]), max(30.0, float(d.get("fontSize") or 60.0))
                    geoms.append(shapely_box(tx - 8.0, ty - 8.0, tx + max(fs, len(txt) * fs * 0.82) + 8.0, ty + fs * 1.1 + 8.0))
                except (KeyError, TypeError, ValueError):
                    continue
        elif rec.rec_type == "ATTR" and d.get("valueVisible") is not False:
            p_lbl = designator_text_polygon(d)
            if p_lbl is not None and not p_lbl.is_empty:
                geoms.append(p_lbl.buffer(6.0))
        elif rec.rec_type == "LINE" and not pid:
            try:
                ls = LineString([(float(d["startX"]), float(d["startY"])), (float(d["endX"]), float(d["endY"]))])
                if ls.length >= 25.0:
                    geoms.append(ls.buffer(6.0))
            except (KeyError, TypeError, ValueError):
                continue
        elif rec.rec_type == "POLY" and not pid:
            geoms.extend(_extract_poly_stroke_geoms(d.get("path"), buf_mil=7.0))
    return unary_union(geoms) if geoms else Polygon()


def _place_new_mcu_and_passives_in_cavity(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, partition: BoardIslandPartition, sch_specs: list[dict[str, Any]],
    *, target_layer: int, preferred_angle: float, allow_board_expansion: bool,
    inner_gnd_layer: int | None, inner_pwr_layer: int | None, mcu_vdd_net: str,
    stage_warnings: list[str] | None = None,
) -> dict[str, Any]:
    """Place new MCU in roomy 4-sided cavity center, keep crystal<=180mil & VCAP/caps<=230mil, anchor
    `pwr_in`/`pwr_out` <=150mil from `U_LDO`, and place `H_SWD` avoiding original Top/Bottom silkscreen."""
    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values()}
    mcu_des = str(sch_specs[0]["des"]).strip().upper()
    mcu_comp = comp_by_des.get(mcu_des)
    if mcu_comp is None:
        return {"placed_mcu": False, "error": f"未在导入后的 PCB 中找到新主控 {mcu_des}"}

    frozen_set = {d.upper() for d in partition.frozen_designators}
    frozen_geoms: list[Any] = []
    for c in doc.components.values():
        if (c.designator or "").strip().upper() not in frozen_set:
            continue
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c.id)]
        if c.layer_id == target_layer:
            frozen_geoms.append(shapely_box(*_safe_comp_bbox(doc, c, cpads)).buffer(14.0))
        else:
            frozen_geoms.extend(pad_to_geometry(p).buffer(16.0) for p in cpads if p.layer_id == 12)
    frozen_occ = unary_union(frozen_geoms) if frozen_geoms else Polygon()

    bpoly0 = _board_bounds_polygon(doc)
    mb0 = _safe_comp_bbox(doc, mcu_comp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id)])
    hw0, hh0 = 0.5 * (mb0[2] - mb0[0]), 0.5 * (mb0[3] - mb0[1])
    raw_cx = 0.5 * (partition.surgery_cavity_mil[0] + partition.surgery_cavity_mil[2])
    raw_cy = 0.5 * (partition.surgery_cavity_mil[1] + partition.surgery_cavity_mil[3])
    if bpoly0 is not None and not bpoly0.is_empty:
        bx0_i, by0_i, bx1_i, by1_i = bpoly0.bounds
        edge_cx, edge_cy = min(hw0 + 185.0, 0.45 * (bx1_i - bx0_i)), min(hh0 + 185.0, 0.45 * (by1_i - by0_i))
        cav_cx = round(max(bx0_i + edge_cx, min(bx1_i - edge_cx, raw_cx)) / 10.0) * 10.0
        cav_cy = round(max(by0_i + edge_cy, min(by1_i - edge_cy, raw_cy)) / 10.0) * 10.0
    else:
        cav_cx, cav_cy = round(raw_cx, 1), round(raw_cy, 1)

    bpoly = _expand_board_if_needed(doc, patcher, mcu_comp, frozen_occ, allow_expansion=allow_board_expansion, preferred_xy=(cav_cx, cav_cy), stage_warnings=stage_warnings)
    safe_b = bpoly.buffer(-28.0)
    collar_b = bpoly.buffer(-165.0) if not bpoly.buffer(-165.0).is_empty else safe_b

    placed_mcu_xy, chosen_angle, found_mcu = (cav_cx, cav_cy), preferred_angle, False
    angles_try = [preferred_angle] + [a for a in (0.0, 90.0, 180.0, 270.0) if a != preferred_angle]
    for prefer_collar in (collar_b, safe_b):
        best_mcu_cand: tuple[float, float, float, float] | None = None
        for ang_idx, ang in enumerate(angles_try):
            _move_component_with_layer(doc, patcher, mcu_comp, cav_cx, cav_cy, ang, target_layer)
            mb = _safe_comp_bbox(doc, mcu_comp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id)])
            hw, hh = 0.5 * (mb[2] - mb[0]) + 14.0, 0.5 * (mb[3] - mb[1]) + 14.0
            for dist in (0, 40, 80, 130, 190, 260, 350, 460):
                for deg in ((0,) if dist == 0 else range(0, 360, 30)):
                    cx = round((cav_cx + dist * math.cos(math.radians(deg))) / 10.0) * 10.0
                    cy = round((cav_cy + dist * math.sin(math.radians(deg))) / 10.0) * 10.0
                    cand = shapely_box(cx - hw, cy - hh, cx + hw, cy + hh)
                    if not (prefer_collar.contains(cand) and (frozen_occ.is_empty or not cand.intersects(frozen_occ))):
                        continue
                    halo = shapely_box(cx - hw - 155.0, cy - hh - 155.0, cx + hw + 155.0, cy + hh + 155.0)
                    usable = halo.intersection(safe_b)
                    if not frozen_occ.is_empty:
                        usable = usable.difference(frozen_occ)
                    score = -(usable.area / max(halo.area, 1.0)) * 100.0 + dist * 0.045 + ang_idx * 3.5
                    if best_mcu_cand is None or score < best_mcu_cand[0]:
                        best_mcu_cand = (score, cx, cy, ang)
        if best_mcu_cand is not None:
            _, cx, cy, ang = best_mcu_cand
            _move_component_with_layer(doc, patcher, mcu_comp, cx, cy, ang, target_layer)
            placed_mcu_xy, chosen_angle, found_mcu = (cx, cy), ang, True
            break

    mcu_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id)]
    mcu_pad_by_num = {str(p.num): p for p in mcu_pads}

    # 3 buckets: MCU-local macrocell passives, bulky aux (U_LDO / H_SWD), and LDO caps (pwr_in / pwr_out)!
    new_passive_specs = [sp for sp in sch_specs[1:] if str(sp["des"]).strip().upper() in comp_by_des]
    _BULKY_ROLES = {"hdr_dbg", "debug", "ldo", "dcdc", "regulator", "connector"}
    _LDO_CAP_ROLES = {"pwr_in", "pwr_out"}
    macrocell_specs = [sp for sp in new_passive_specs if str(sp.get("role") or "").lower() not in (_BULKY_ROLES | _LDO_CAP_ROLES)]
    bulky_aux_specs = [sp for sp in new_passive_specs if str(sp.get("role") or "").lower() in _BULKY_ROLES]
    ldo_cap_specs = [sp for sp in new_passive_specs if str(sp.get("role") or "").lower() in _LDO_CAP_ROLES]

    for sp in macrocell_specs:
        pcomp = comp_by_des[str(sp["des"]).strip().upper()]
        if pcomp.layer_id != target_layer:
            _move_component_with_layer(doc, patcher, pcomp, pcomp.x, pcomp.y, pcomp.angle, target_layer)
    for idx_b, sp_b in enumerate(bulky_aux_specs + ldo_cap_specs):
        bcomp = comp_by_des[str(sp_b["des"]).strip().upper()]
        has_th_b = any(p.layer_id == 12 for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, bcomp.id))
        _move_component_with_layer(doc, patcher, bcomp, -5000.0 - idx_b * 500.0, -5000.0, 0.0, 1 if has_th_b else target_layer)

    used_gloss_macrocell = False
    mcu_bbox_cur = _safe_comp_bbox(doc, mcu_comp, mcu_pads)
    try:
        from . import pcb_gloss_river  # type: ignore

        if hasattr(pcb_gloss_river, "place_mcu_tight_passive_macrocell"):
            passive_groups = [
                {"comp": comp_by_des[str(sp["des"]).strip().upper()], "role": str(sp.get("role") or "mcu_cap"), "anchor_mcu_pins": [str(sp[k]) for k in ("anchor_mcu_pin", "anchor_mcu_pin_b") if sp.get(k)]}
                for sp in macrocell_specs
            ]
            mc_res = pcb_gloss_river.place_mcu_tight_passive_macrocell(doc, patcher, mcu_comp, passive_groups, standoff_mil=65.0, row_pitch_mil=74.0)
            used_gloss_macrocell = bool(mc_res.get("placed_count", 0) >= max(1, len(passive_groups)))
        if hasattr(pcb_gloss_river, "place_aligned_fanout_vias") and inner_gnd_layer is not None and len(mcu_pads) < 44:
            new_cids = {mcu_comp.id} | {comp_by_des[str(sp["des"]).strip().upper()].id for sp in macrocell_specs}
            new_gnd_pads = [p for p in doc.pads.values() if p.layer_id in (1, 2) and is_ground_net_name(p.net_name) and any(pad_belongs_to_comp_id(p.id, cid) for cid in new_cids)]
            if new_gnd_pads:
                pcb_gloss_river.place_aligned_fanout_vias(doc, patcher, new_gnd_pads, partition.board_rails.get("GND", "GND"), mcu_bbox=mcu_bbox_cur)
            if any(pr.layer_id not in (1, 2) and pr.net_name.strip().upper() == mcu_vdd_net.strip().upper() for pr in doc.pours.values()):
                new_vdd_pads = [p for p in doc.pads.values() if p.layer_id in (1, 2) and p.net_name.strip().upper() == mcu_vdd_net.strip().upper() and any(pad_belongs_to_comp_id(p.id, cid) for cid in new_cids) and not pad_belongs_to_comp_id(p.id, mcu_comp.id)]
                if new_vdd_pads:
                    pcb_gloss_river.place_aligned_fanout_vias(doc, patcher, new_vdd_pads, mcu_vdd_net, mcu_bbox=mcu_bbox_cur)
    except Exception as exc:
        used_gloss_macrocell = False
        if stage_warnings is not None:
            stage_warnings.append(f"pcb_gloss_macrocell: {type(exc).__name__}: {exc}")

    def _build_local_obs(exclude_cid: str, layer_chk: int, check_th: bool = False) -> Any:
        gs = [Point(vv.center_x, vv.center_y).buffer(vv.via_diameter * 0.5 + 8.0) for vv in doc.vias.values()]
        gs.extend(line_to_geometry(ln_o).buffer(8.0) for ln_o in doc.lines.values() if ln_o.layer_id == layer_chk and not is_ground_net_name(ln_o.net_name))
        for oc in doc.components.values():
            if oc.id == exclude_cid or oc.x < -3000.0:
                continue
            oc_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, oc.id)]
            if check_th or any(p.layer_id == 12 for p in oc_pads) or oc.layer_id == layer_chk:
                gs.append(shapely_box(*component_body_box(doc, oc)).buffer(12.0))
                gs.append(shapely_box(*_safe_comp_bbox(doc, oc, oc_pads)).buffer(12.0))
        return unary_union(gs) if gs else Polygon()

    def _pull_passive_to_anchor(pcomp: ComponentPrimitive, anc_xy: tuple[float, float], max_dist: float, layer_t: int) -> None:
        obs_u = _build_local_obs(pcomp.id, layer_t, check_th=False)
        best_pt: tuple[float, float, float, float] | None = None
        for ang_p in (0.0, 90.0):
            _move_component_with_layer(doc, patcher, pcomp, anc_xy[0], anc_xy[1], ang_p, layer_t)
            bb_p, pb = component_body_box(doc, pcomp), _safe_comp_bbox(doc, pcomp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, pcomp.id)])
            dx0, dx1 = min(bb_p[0], pb[0]) - pcomp.x - 10.0, max(bb_p[2], pb[2]) - pcomp.x + 10.0
            dy0, dy1 = min(bb_p[1], pb[1]) - pcomp.y - 10.0, max(bb_p[3], pb[3]) - pcomp.y + 10.0
            for dist in range(45, int(max_dist) + 120, 15):
                for deg in range(0, 360, 20):
                    cx = round((anc_xy[0] + dist * math.cos(math.radians(deg))) / 10.0) * 10.0
                    cy = round((anc_xy[1] + dist * math.sin(math.radians(deg))) / 10.0) * 10.0
                    cand = shapely_box(cx + dx0, cy + dy0, cx + dx1, cy + dy1)
                    if safe_b.contains(cand) and (obs_u.is_empty or not cand.intersects(obs_u)):
                        d_real = math.hypot(cx - anc_xy[0], cy - anc_xy[1])
                        if best_pt is None or d_real < best_pt[0]:
                            best_pt = (d_real, cx, cy, ang_p)
                if best_pt is not None and best_pt[0] <= max_dist:
                    break
        if best_pt is not None:
            _move_component_with_layer(doc, patcher, pcomp, best_pt[1], best_pt[2], best_pt[3], layer_t)

    if not used_gloss_macrocell:
        for idx_p, sp in enumerate(macrocell_specs):
            pcomp = comp_by_des[str(sp["des"]).strip().upper()]
            anc_pad = mcu_pad_by_num.get(str(sp.get("anchor_mcu_pin") or ""))
            anc_xy = (anc_pad.center_x, anc_pad.center_y) if anc_pad is not None else (mcu_comp.x + 220.0 * math.cos(math.radians(idx_p * 42.0)), mcu_comp.y + 220.0 * math.sin(math.radians(idx_p * 42.0)))
            _pull_passive_to_anchor(pcomp, anc_xy, 175.0 if sp.get("role") == "mcu_crystal" else 225.0, target_layer)
    else:
        for sp in macrocell_specs:
            role_l = str(sp.get("role") or "").lower()
            if role_l not in ("mcu_crystal", "mcu_crystal_cap", "mcu_special_passive", "mcu_cap"): continue
            pcomp = comp_by_des[str(sp["des"]).strip().upper()]
            anc_pads = [mcu_pad_by_num[str(sp[k])] for k in ("anchor_mcu_pin", "anchor_mcu_pin_b") if sp.get(k) and str(sp[k]) in mcu_pad_by_num]
            if not anc_pads: continue
            ax, ay = sum(p.center_x for p in anc_pads) / len(anc_pads), sum(p.center_y for p in anc_pads) / len(anc_pads)
            limit_d = 215.0 if role_l == "mcu_crystal" else 235.0
            if math.hypot(pcomp.x - ax, pcomp.y - ay) > limit_d: _pull_passive_to_anchor(pcomp, (ax, ay), limit_d, target_layer)

    # Step B: Place bulky auxiliary parts (U_LDO first, then H_SWD avoiding existing Top/Bottom silkscreen!)
    new_all_cids = {comp_by_des[str(sp["des"]).strip().upper()].id for sp in sch_specs if str(sp["des"]).strip().upper() in comp_by_des}
    silk_soft_union = _collect_existing_silkscreen_boxes(doc, exclude_comp_ids=new_all_cids)
    bulky_ordered = sorted(bulky_aux_specs, key=lambda sp: (0 if str(sp.get("role") or "").lower() in ("ldo", "dcdc", "regulator") else 1, sp["des"]))
    bulky_ids = {comp_by_des[str(sp_b["des"]).strip().upper()].id for sp_b in bulky_ordered}
    for sp_b in bulky_ordered:
        bcomp = comp_by_des[str(sp_b["des"]).strip().upper()]
        has_th_b = any(p.layer_id == 12 for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, bcomp.id))
        b_layer, is_swd_hdr = (1 if has_th_b else target_layer), str(sp_b.get("role") or "").lower() in ("hdr_dbg", "debug")
        b_obs_geoms = [Point(vv.center_x, vv.center_y).buffer(vv.via_diameter * 0.5 + 10.0) for vv in doc.vias.values()]
        for oc in doc.components.values():
            if oc.id == bcomp.id or oc.id in bulky_ids or oc.x < -3000.0: continue
            oc_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, oc.id)]
            if has_th_b or any(p.layer_id == 12 for p in oc_pads) or oc.layer_id == b_layer:
                b_obs_geoms.extend([shapely_box(*component_body_box(doc, oc)).buffer(16.0), shapely_box(*_safe_comp_bbox(doc, oc, oc_pads)).buffer(16.0)])
        if has_th_b: b_obs_geoms.extend(line_to_geometry(ln_o).buffer(10.0) for ln_o in doc.lines.values() if ln_o.layer_id in (1, 2))
        b_obs_union = unary_union(b_obs_geoms) if b_obs_geoms else Polygon()
        bulky_safe_b = bpoly.buffer(-36.0) if not bpoly.buffer(-36.0).is_empty else safe_b
        bx0_b, by0_b, bx1_b, by1_b = bpoly.bounds
        best_bulky: tuple[float, float, float, float] | None = None
        for b_ang in (0.0, 90.0):
            _move_component_with_layer(doc, patcher, bcomp, placed_mcu_xy[0], placed_mcu_xy[1], b_ang, b_layer)
            bb1, bb2 = component_body_box(doc, bcomp), _safe_comp_bbox(doc, bcomp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, bcomp.id)])
            dx0, dx1, dy0, dy1 = min(bb1[0], bb2[0]) - bcomp.x - 12.0, max(bb1[2], bb2[2]) - bcomp.x + 12.0, min(bb1[1], bb2[1]) - bcomp.y - 12.0, max(bb1[3], bb2[3]) - bcomp.y + 12.0
            for dist in range(180, 1500, 45):
                for deg in range(0, 360, 18):
                    cx, cy = round((placed_mcu_xy[0] + dist * math.cos(math.radians(deg))) / 10.0) * 10.0, round((placed_mcu_xy[1] + dist * math.sin(math.radians(deg))) / 10.0) * 10.0
                    cand = shapely_box(cx + dx0, cy + dy0, cx + dx1, cy + dy1)
                    if not (bulky_safe_b.contains(cand) and (b_obs_union.is_empty or not cand.intersects(b_obs_union))): continue
                    silk_ov = cand.intersection(silk_soft_union).area if (not silk_soft_union.is_empty and cand.intersects(silk_soft_union)) else 0.0
                    edge_d = min(abs(cx - bx0_b), abs(bx1_b - cx), abs(cy - by0_b), abs(by1_b - cy))
                    cost = silk_ov * 25.0 + dist * 0.4 + ((edge_d * 0.12) if is_swd_hdr else 0.0)
                    if best_bulky is None or cost < best_bulky[0]: best_bulky = (cost, cx, cy, b_ang)
                if best_bulky is not None and best_bulky[0] < 300.0 and dist >= 540: break
        if best_bulky is not None:
            _move_component_with_layer(doc, patcher, bcomp, best_bulky[1], best_bulky[2], best_bulky[3], b_layer)
        else:
            bpoly = _expand_board_if_needed(doc, patcher, bcomp, b_obs_union, allow_expansion=True, stage_warnings=stage_warnings)
            _move_component_with_layer(doc, patcher, bcomp, placed_mcu_xy[0], placed_mcu_xy[1], 90.0, b_layer)
            bb1_e, bb2_e = component_body_box(doc, bcomp), _safe_comp_bbox(doc, bcomp, [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, bcomp.id)])
            bx0_e, by0_e, bx1_e, by1_e = bpoly.bounds
            _move_component_with_layer(doc, patcher, bcomp, round(bx1_e - (max(bb1_e[2], bb2_e[2]) - bcomp.x) - 55.0, 1), round(0.5 * (by0_e + by1_e) - 0.5 * ((min(bb1_e[1], bb2_e[1]) - bcomp.y) + (max(bb1_e[3], bb2_e[3]) - bcomp.y)), 1), 90.0, b_layer)
        bulky_ids.discard(bcomp.id)

    # Step C: Anchor `pwr_in` & `pwr_out` LDO caps tightly (<= 150 mil) to their parent `U_LDO` input/output pads!
    ldo_comps = [comp_by_des[str(sp["des"]).strip().upper()] for sp in bulky_ordered if str(sp.get("role") or "").lower() in ("ldo", "dcdc", "regulator")]
    for sp_lc in ldo_cap_specs:
        ccomp = comp_by_des[str(sp_lc["des"]).strip().upper()]
        parent_ldo = comp_by_des.get(str(sp_lc.get("parent_ldo_des") or "").strip().upper()) or (ldo_comps[0] if ldo_comps else mcu_comp)
        ldo_layer = parent_ldo.layer_id if parent_ldo.layer_id in (1, 2) else target_layer
        cap_rail_nets = {str(v).strip().upper() for v in (sp_lc.get("nets") or {}).values() if v and not is_ground_net_name(str(v))}
        match_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, parent_ldo.id) and (p.net_name or "").strip().upper() in cap_rail_nets]
        anc_ldo_xy = (sum(p.center_x for p in match_pads) / len(match_pads), sum(p.center_y for p in match_pads) / len(match_pads)) if match_pads else (parent_ldo.x, parent_ldo.y)
        _pull_passive_to_anchor(ccomp, anc_ldo_xy, 145.0, ldo_layer)

    return {
        "placed_mcu": found_mcu, "mcu_designator": mcu_des, "mcu_xy": placed_mcu_xy, "mcu_angle": chosen_angle,
        "mcu_layer": target_layer, "used_gloss_macrocell": used_gloss_macrocell, "passive_count": len(new_passive_specs),
    }


# ---------------------------------------------------------------------------
# 5. Incremental In-Place Schematic + PCB Surgery Executor
# ---------------------------------------------------------------------------
def execute_island_preserving_mcu_upgrade(
    project_path: str | Path, target_mcu: str, output_dir: str | Path = "output/island_mcu_upgrade",
    *, mcu_designator: str = "", engineer_requirements: dict[str, Any] | None = None,
    confirmed: bool = False, validate_erc_drc: bool = True, allow_live_lcsc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated executor for topology-preserving Frozen-Island incremental MCU surgery."""
    plan_res = plan_island_preserving_mcu_upgrade(project_path, target_mcu, mcu_designator=mcu_designator, engineer_requirements=engineer_requirements, allow_live_lcsc=allow_live_lcsc)
    if not plan_res.get("ok"):
        return plan_res
    up = plan_res["upgrade_plan"]
    if confirmed is not True:
        return {
            "ok": True, "status": "CONFIRMATION_REQUIRED", "applied": False, "needs_confirmation": True,
            "plan_hash": plan_res["plan_hash"], "upgrade_plan": up,
            "message": f"已完成冻岛增量主控升级规划（{up['old_mcu_designator']} {up['old_mcu_part']} -> {up['target_mcu_designator']} {up['target_mcu_part']}），冻结 {up['frozen_component_count']} 个外围器件与 {up['preserved_copper_line_count']} 段既有铜线，未改动任何文件。确认后请传入 confirmed=True 执行。",
        }

    internal = plan_res["_internal"]
    partition, target_profile, contract, pinmux = internal["partition"], internal["target_profile"], internal["contract"], internal["pinmux"]
    sch_specs, bom_added = internal["sch_specs"], internal["bom_added"]
    stage_warnings, eng_req = list(internal.get("stage_warnings") or []), up["engineer_requirements_resolved"]

    out_root = Path(output_dir); out_root.mkdir(parents=True, exist_ok=True)
    upgraded_proj = out_root / "upgraded_project"
    eprj3_path = _clone_or_stage_project(project_path, upgraded_proj)

    before_doc = parse_epcb2(_resolve_input_epcb2(upgraded_proj))
    frozen_cid_set = set(partition.frozen_component_ids)
    frozen_before_xy = {(c.designator or cid).strip().upper(): (float(c.x), float(c.y), int(c.layer_id)) for cid, c in before_doc.components.items() if cid in frozen_cid_set}
    locked_line_ids = set(partition.preserved_line_ids)

    # 1. Deterministic Python schematic surgery cleanup ([B4]) + Headless EasyEDA sync
    pre_sch_set = {p.resolve() for p in find_esch2_files(upgraded_proj)} if list(upgraded_proj.rglob("*.esch2")) else set()
    sch_cleanup_res = _cleanup_surgery_schematic_pages(
        upgraded_proj, partition.surgery_designators, pcb_doc=before_doc, only_touched_pages=True, stage_warnings=stage_warnings
    )
    net_alias_map = dict(sch_cleanup_res.get("net_alias_map") or {})
    _apply_schematic_net_aliases(net_alias_map, sch_specs=sch_specs, pinmux=pinmux, before_doc=before_doc)
    reusable_pages = sch_cleanup_res.get("reusable_empty_pages") or []
    reuse_page_uuid = str(reusable_pages[0]["doc_uuid"]) if reusable_pages else ""
    reuse_page_paths = {Path(rp["path"]).resolve() for rp in reusable_pages}

    sync_res = _sync_incremental_mcu_schematic_and_pcb(
        eprj3_path, partition.surgery_designators, sch_specs,
        target_layer_id=int(up["target_layer_id"]), reuse_page_uuid=reuse_page_uuid, stage_warnings=stage_warnings,
    )
    epcb2_after_sync = _resolve_input_epcb2(upgraded_proj)
    for sf_s in find_esch2_files(upgraded_proj):
        if sf_s.resolve() not in pre_sch_set or sf_s.resolve() in reuse_page_paths:
            _strip_default_drawing_frame_from_esch2(sf_s, stage_warnings=stage_warnings)
        sanitize_v3_schema_files(sf_s, None)
    sanitize_v3_schema_files(None, epcb2_after_sync)

    # 2. Parse updated PCB, remove residual surgery components, bind PAD_NETs, strip surgery copper/keepouts
    doc = parse_epcb2(epcb2_after_sync)
    patcher = SafeEpcb2Patcher(doc)
    _apply_schematic_net_aliases(net_alias_map, doc=doc, patcher=patcher)
    for old_surg_cid in list(partition.surgery_component_ids):
        if old_surg_cid in doc.components:
            patcher.delete_component_pcb(doc.components[old_surg_cid])
    # Preserve 100% Frozen component PAD_NET immutability across EasyEDA schematic sync
    for cid_f in frozen_cid_set:
        if cid_f not in doc.components:
            continue
        for pad_f in [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_f)]:
            orig_p = before_doc.pads.get(pad_f.id)
            if orig_p is not None and orig_p.net_name and pad_f.net_name != orig_p.net_name:
                patcher.update_pad_net(cid_f, str(pad_f.num).strip(), new_net=orig_p.net_name)
    new_comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.id not in frozen_cid_set}
    for sp_bind in sch_specs:
        c_new = new_comp_by_des.get(str(sp_bind["des"]).strip().upper())
        if c_new is None:
            continue
        sp_nets = {str(k).strip().upper(): str(v).strip() for k, v in (sp_bind.get("nets") or {}).items() if str(v).strip()}
        for pad_b in [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c_new.id)]:
            exp_net = sp_nets.get(str(pad_b.num).strip().upper(), "")
            if exp_net and pad_b.net_name != exp_net:
                patcher.update_pad_net(c_new.id, str(pad_b.num).strip(), new_net=exp_net)
    for lid in partition.stripped_line_ids:
        if lid in doc.lines: patcher.delete_line(lid); doc.lines.pop(lid, None)
    for aid in partition.stripped_arc_ids:
        if aid in doc.arcs: patcher.delete_arc(aid); doc.arcs.pop(aid, None)
    for vid in partition.stripped_via_ids:
        if vid in doc.vias: patcher.delete_via(vid); doc.vias.pop(vid, None)
    for rid in partition.stripped_region_ids:
        if rid in doc.regions: _delete_region_record(doc, patcher, rid)

    # 3. Optional 2-layer -> 4-layer stackup upgrade (native L15 GND + L17 PWR + LAYER_PHYS)
    cu_layers = doc.copper_layer_ids()
    inner_gnd_layer = next((l for l in cu_layers if l not in (1, 2)), None)
    inner_pwr_layer = next((l for l in cu_layers if l not in (1, 2, inner_gnd_layer)), None)
    mcu_vdd_net, gnd_net = str(eng_req["mcu_vdd_net"]), partition.board_rails.get("GND", "GND")
    stk4 = JLCPCB_STACKUPS["JLC04161H-3313"]
    if eng_req["upgrade_to_4layer"] and len(cu_layers) < 4:
        l_gnd, l_pwr = patcher.ensure_4layer_inner_layers("Inner1_GND", f"Inner2_{mcu_vdd_net}")
        patcher.write_stackup_layer_phys(stk4.prepreg_h_mil, stk4.er, stk4.loss_tangent, stk4.name)
        bpoly4 = _board_bounds_polygon(doc)
        if bpoly4 is not None and not bpoly4.is_empty:
            bx0, by0, bx1, by1 = bpoly4.bounds
            rect4 = [(bx0 + 18.0, by0 + 18.0), (bx1 - 18.0, by0 + 18.0), (bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
            patcher.add_pour(gnd_net, l_gnd, rect4, name="INNER_GND_PLANE", order=0, outline_inset_mil=18.0)
            patcher.add_pour(mcu_vdd_net, l_pwr, rect4, name=f"INNER_{mcu_vdd_net}_PLANE", order=0, outline_inset_mil=18.0)
        inner_gnd_layer, inner_pwr_layer = l_gnd, l_pwr
    elif len(cu_layers) == 4:
        patcher.write_stackup_layer_phys(stk4.prepreg_h_mil, stk4.er, stk4.loss_tangent, stk4.name)
        if (
            eng_req["upgrade_to_4layer"] and inner_gnd_layer is not None and inner_pwr_layer is not None
            and any(pr.layer_id == inner_gnd_layer and is_ground_net_name(pr.net_name) for pr in doc.pours.values())
            and not any(pr.layer_id == inner_pwr_layer and not is_ground_net_name(pr.net_name) for pr in doc.pours.values())
        ):
            bpoly4_ex = _board_bounds_polygon(doc)
            if bpoly4_ex is not None and not bpoly4_ex.is_empty:
                bx0, by0, bx1, by1 = bpoly4_ex.bounds
                rect4_ex = [(bx0 + 18.0, by0 + 18.0), (bx1 - 18.0, by0 + 18.0), (bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
                pours_l_pwr = [pr for pr in list(doc.pours.values()) if pr.layer_id == inner_pwr_layer]
                if pours_l_pwr:
                    for pr_e in pours_l_pwr:
                        patcher.reshape_pour(pr_e, rect4_ex, net_name=mcu_vdd_net, outline_inset_mil=18.0)
                else:
                    patcher.add_pour(mcu_vdd_net, inner_pwr_layer, rect4_ex, name=f"INNER_{mcu_vdd_net}_PLANE", order=0, outline_inset_mil=18.0)

    # 4. Place new MCU + minimum-system passives + U_LDO caps + H_SWD cleanly inside surgery cavity
    place_res = _place_new_mcu_and_passives_in_cavity(
        doc, patcher, partition, sch_specs, target_layer=int(up["target_layer_id"]),
        preferred_angle=float(up["target_mcu_angle_deg"]), allow_board_expansion=bool(eng_req["allow_board_expansion"]),
        inner_gnd_layer=inner_gnd_layer, inner_pwr_layer=inner_pwr_layer, mcu_vdd_net=mcu_vdd_net, stage_warnings=stage_warnings,
    )

    # 4b. Excise ONLY pre-existing cavity copper physically intruding (< 7.0 mil) into newly placed surgery pads
    cavity_reheal_nets: set[str] = set()
    new_surg_pads = [p for cid_s, c_s in doc.components.items() if cid_s not in frozen_cid_set and c_s.x > -3000.0 for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_s)]
    for sp_pad in new_surg_pads:
        sp_halo, sp_net_u = pad_to_geometry(sp_pad).buffer(7.0), (sp_pad.net_name or "").strip().upper()
        for ln_c in list(doc.lines.values()):
            if sp_pad.layer_id in (12, ln_c.layer_id) and (not ln_c.net_name or ln_c.net_name.strip().upper() != sp_net_u) and line_to_geometry(ln_c).intersects(sp_halo):
                patcher.delete_line(ln_c.id); doc.lines.pop(ln_c.id, None); locked_line_ids.discard(ln_c.id)
                if ln_c.net_name and not is_ground_net_name(ln_c.net_name):
                    cavity_reheal_nets.add(ln_c.net_name)
        for vv_c in list(doc.vias.values()):
            if (not vv_c.net_name or vv_c.net_name.strip().upper() != sp_net_u) and via_to_geometry(vv_c).intersects(sp_halo):
                patcher.delete_via(vv_c.id); doc.vias.pop(vv_c.id, None)
                if vv_c.net_name and not is_ground_net_name(vv_c.net_name):
                    cavity_reheal_nets.add(vv_c.net_name)

    # 5. Route ONLY boundary nets + new minimum-system nets (NEVER invading Frozen islands!)
    base_rl = list(discover_signal_routing_layers(doc) or [1, 2])
    has_dedicated_inner_pwr = inner_pwr_layer is not None and any(pr.layer_id == inner_pwr_layer and pr.net_name.strip().upper() == mcu_vdd_net.strip().upper() for pr in doc.pours.values())
    if has_dedicated_inner_pwr:
        base_rl = [l for l in base_rl if l not in (inner_gnd_layer, inner_pwr_layer)] or [1, 2]
    elif len(cu_layers) >= 4 and len(base_rl) < 3 and inner_pwr_layer is not None and inner_pwr_layer not in base_rl:
        base_rl.append(inner_pwr_layer)
    routing_layers = tuple(base_rl)
    cset: BoardConstraintSet = extract_board_constraints(doc, target_mcu_profile=target_profile)
    router_8 = PhysicsAwareAStarRouter(doc, grid_mil=8.0, routing_layers=routing_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.3, via_hole_mil=12.0, via_dia_mil=22.0)
    router_5 = PhysicsAwareAStarRouter(doc, grid_mil=5.0, routing_layers=routing_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.1, via_hole_mil=12.0, via_dia_mil=22.0)
    router_25 = PhysicsAwareAStarRouter(doc, grid_mil=2.5, routing_layers=routing_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.05, via_hole_mil=12.0, via_dia_mil=22.0)

    new_surg_cid_set = {cid_s for cid_s, c_s in doc.components.items() if cid_s not in frozen_cid_set and c_s.x > -3000.0}
    new_mcu_comp = next((c for c in doc.components.values() if c.id not in frozen_cid_set and (c.designator or "").strip().upper() == str(sch_specs[0]["des"]).strip().upper()), None)
    new_mcu_pad_ids = {p.id for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, new_mcu_comp.id)} if new_mcu_comp is not None else set()
    new_mcu_nets_set = set(sch_specs[0]["nets"].values()) | {n for sp in sch_specs[1:] for n in sp.get("nets", {}).values() if n} | cavity_reheal_nets
    pre_plane_vias = set(doc.vias.keys())

    # Build fine-pitch LQFP escape reservations BEFORE GND/VDD plane via fanout so passive GND vias (like C6) never cork MCU pins!
    bpoly_route = _board_bounds_polygon(doc)
    escape_objs_by_net: dict[str, list[tuple[str, Any]]] = {}
    if new_mcu_pad_ids and bpoly_route is not None and not bpoly_route.is_empty:
        try:
            from .cross_pkg_upgrade import _build_fine_pitch_escape_reservations

            res_nets_u = {n.strip().upper() for n in new_mcu_nets_set if n} | {gnd_net.strip().upper(), mcu_vdd_net.strip().upper()}
            raw_esc = _build_fine_pitch_escape_reservations(doc, bpoly_route, res_nets_u, only_pad_ids=new_mcu_pad_ids, reach_past_tip_mil=42.0, reserve_opposite_via_portal=True)
            escape_objs_by_net = {nu: [(rid, doc.lines[rid]) for rid in rids if rid in doc.lines] for nu, rids in raw_esc.items()}
        except Exception as exc:
            stage_warnings.append(f"escape_reservations: {type(exc).__name__}: {exc}")

    def _release_esc(n_name: str) -> None:
        for rid_e, _ in escape_objs_by_net.get(n_name.strip().upper(), []):
            doc.lines.pop(rid_e, None)

    def _restore_esc(n_name: str) -> None:
        for rid_e, lobj in escape_objs_by_net.get(n_name.strip().upper(), []):
            doc.lines[rid_e] = lobj

    if inner_gnd_layer is not None and any(pr.layer_id == inner_gnd_layer and is_ground_net_name(pr.net_name) for pr in doc.pours.values()):
        try:
            from .cross_pkg_upgrade import _attach_smd_pads_to_inner_plane

            gnd_pre_cids = new_surg_cid_set - ({new_mcu_comp.id} if (new_mcu_comp is not None and len(new_mcu_pad_ids) >= 44) else set())
            _attach_smd_pads_to_inner_plane(doc, patcher, router_5, gnd_net, inner_gnd_layer, stub_width_mil=8.0, min_pad_clr_mil=6.2, only_comp_ids=gnd_pre_cids)
        except Exception as exc:
            stage_warnings.append(f"attach_gnd_plane_vias: {type(exc).__name__}: {exc}")

    routed_nets: list[str] = []
    failed_nets: list[str] = []
    newly_committed: dict[str, dict[str, Any]] = {}
    already_routed_set: set[str] = set()
    diff_locked_nets: set[str] = set()

    # 5-pre: Reheal any Frozen traces whose short cavity segment was excised under new MCU/passives
    if has_dedicated_inner_pwr:
        cavity_reheal_nets = {cn for cn in cavity_reheal_nets if cn.strip().upper() != mcu_vdd_net.strip().upper()}
    if cavity_reheal_nets:
        healed_cav = _reheal_excised_cavity_nets(doc, patcher, cavity_reheal_nets, [router_5, router_25], cset.power_min_widths_mil, commit_route_to_doc_and_patcher)
        already_routed_set.update(healed_cav)
        routed_nets.extend(sorted(healed_cav))

    # [B6 + R2-B2]: Short local passive VDD vias only pre-signal; never route long VDD/GND traces across MCU courtyard before signal escape!
    if has_dedicated_inner_pwr and inner_pwr_layer is not None:
        try:
            from .cross_pkg_upgrade import _attach_smd_pads_to_inner_plane

            vdd_pre_cids = new_surg_cid_set - ({new_mcu_comp.id} if (new_mcu_comp is not None and len(new_mcu_pad_ids) >= 44) else set())
            _attach_smd_pads_to_inner_plane(doc, patcher, router_5, mcu_vdd_net, inner_pwr_layer, stub_width_mil=8.0, min_pad_clr_mil=6.2, only_comp_ids=vdd_pre_cids)
            mcu_vdd_u = mcu_vdd_net.strip().upper()
            frozen_vdd_pads = [p for cid_f in frozen_cid_set for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_f) and (p.net_name or "").strip().upper() == mcu_vdd_u]
            frozen_has_th_vdd = any((v.net_name or "").strip().upper() == mcu_vdd_u for vid, v in doc.vias.items() if vid in pre_plane_vias) or any(p.layer_id == 12 for p in frozen_vdd_pads)
            new_vdd_vias = [(v.center_x, v.center_y, 12) for vid, v in doc.vias.items() if vid not in pre_plane_vias and (v.net_name or "").strip().upper() == mcu_vdd_u]
            vdd_bridge_ok = bool((not frozen_vdd_pads) or frozen_has_th_vdd)
            if not vdd_bridge_ok and new_vdd_vias and frozen_vdd_pads:
                best_pair = min(((math.hypot(ax - fp.center_x, ay - fp.center_y), (ax, ay, al), fp) for ax, ay, al in new_vdd_vias for fp in frozen_vdd_pads), key=lambda t: t[0])
                router_5._spatial_rev = (-1, -1, -1, -1)
                br_vdd = router_5.route_two_points(mcu_vdd_net, (best_pair[1][0], best_pair[1][1]), best_pair[1][2], (best_pair[2].center_x, best_pair[2].center_y), best_pair[2].layer_id, trace_width_mil=12.0, allow_vias=True)
                if br_vdd.get("routed"):
                    commit_route_to_doc_and_patcher(doc, patcher, br_vdd); vdd_bridge_ok = True
            if vdd_bridge_ok and new_vdd_vias:
                already_routed_set.add(mcu_vdd_net)
                if len(new_mcu_pad_ids) < 44: routed_nets.append(mcu_vdd_net)
        except Exception as exc:
            stage_warnings.append(f"attach_vdd_plane_vias: {type(exc).__name__}: {exc}")

    # 5a. Coupled differential pairs touching new MCU
    for dp in cset.diff_pairs:
        if dp.pos_net not in new_mcu_nets_set and dp.neg_net not in new_mcu_nets_set:
            continue
        try:
            _release_esc(dp.pos_net); _release_esc(dp.neg_net)
            dp_r = router_5.route_diff_pair_coupled(dp.pos_net, dp.neg_net, patcher, target_zdiff_ohm=dp.target_zdiff_ohm, desired_gap_mil=dp.spacing_mil, freq_ghz=dp.freq_ghz, layer_id=int(up["target_layer_id"]), max_skew_mil=20.0, allow_serpentine=True)
            if dp_r.get("routed"):
                already_routed_set.update({dp.pos_net, dp.neg_net}); diff_locked_nets.update({dp.pos_net, dp.neg_net}); routed_nets.extend([dp.pos_net, dp.neg_net])
            else:
                _restore_esc(dp.pos_net); _restore_esc(dp.neg_net)
        except Exception as exc:
            stage_warnings.append(f"route_diff_pair({dp.pos_net}/{dp.neg_net}): {type(exc).__name__}: {exc}")

    # 5b. Multi-bit ordered peripheral buses via pcb_gloss_river
    bus_groups_to_route: dict[str, list[str]] = defaultdict(list)
    for a in pinmux.assignments:
        if a.bus_group and a.net_name not in already_routed_set:
            bus_groups_to_route[a.bus_group].append(a.net_name)
    frozen_zone_dicts = [{"bbox": list(isl.bbox_mil)} for isl in partition.frozen_islands if int(up["target_layer_id"]) in isl.layers]
    try:
        from . import pcb_gloss_river  # type: ignore

        if hasattr(pcb_gloss_river, "route_bus_river_bundle"):
            for bg, bnets in sorted(bus_groups_to_route.items()):
                if len(bnets) >= 3:
                    for bn_r in bnets:
                        _release_esc(bn_r)
                    br = pcb_gloss_river.route_bus_river_bundle(doc, patcher, bnets, layer_id=int(up["target_layer_id"]), trace_width_mil=6.0, lane_gap_mil=7.2, min_clearance_mil=6.1, ref_gnd_layer=inner_gnd_layer, locked_zones=frozen_zone_dicts)
                    routed_in_bg = set(br.get("routed_nets") or [])
                    for rn in br.get("routed_nets") or []:
                        already_routed_set.add(rn); routed_nets.append(rn)
                    for bn_r in bnets:
                        if bn_r not in routed_in_bg:
                            _restore_esc(bn_r)
    except Exception as exc:
        stage_warnings.append(f"route_bus_river_bundle: {type(exc).__name__}: {exc}")

    # 5c. Remaining boundary & min-system nets via adaptive 8 -> 5 -> 2.5 mil A* + transactional rip-up/reroute
    local_short_nets = {n for sp in sch_specs[1:] if sp.get("role") in ("mcu_crystal", "mcu_crystal_cap", "mcu_special_passive", "rst_pull", "rst_cap", "boot") for n in (sp.get("nets") or {}).values() if n and not _is_rail_net(n)}
    hs_nets_u = {h.upper() for h in cset.high_speed_nets}
    has_l1_ref = inner_gnd_layer is not None and 1 in routing_layers
    router_l1_hs = PhysicsAwareAStarRouter(doc, grid_mil=5.0, routing_layers=(1,), ref_gnd_layer=inner_gnd_layer, min_clearance_mil=6.1, via_hole_mil=12.0, via_dia_mil=22.0) if has_l1_ref else None
    router_l1_hs25 = PhysicsAwareAStarRouter(doc, grid_mil=2.5, routing_layers=(1,), ref_gnd_layer=inner_gnd_layer, min_clearance_mil=6.05, via_hole_mil=12.0, via_dia_mil=22.0) if has_l1_ref else None
    nets_to_route = sorted(
        (n for n in new_mcu_nets_set if n and not is_ground_net_name(n) and n not in already_routed_set),
        key=lambda n: (0 if n in local_short_nets else (1 if n.upper() in hs_nets_u else (3 if _is_power_rail_net(n) else 2)), len([p for p in doc.pads.values() if p.net_name == n]), n),
    )

    def _route_single_incremental_net(net: str, *, force_fine: bool = False) -> dict[str, Any]:
        is_pwr, is_hs = _is_power_rail_net(net), net.upper() in hs_nets_u
        all_l1_th = all(p.layer_id in (1, 12) for p in doc.pads.values() if p.net_name == net)
        has_fine = any(p.net_name == net and p.layer_id in (1, 2) and min(float((p.default_pad or {}).get("width", 20.0) or 20.0), float((p.default_pad or {}).get("height", 20.0) or 20.0)) <= 13.5 for p in doc.pads.values())
        base_tw = (5.8 if has_fine else float(cset.power_min_widths_mil.get(net, 15.0))) if is_pwr else (5.8 if has_fine else 6.5)
        for rtr, tw, exp, cond in (
            (router_l1_hs, min(base_tw, 6.0), 220000, is_hs and all_l1_th and router_l1_hs is not None),
            (router_l1_hs25, 5.5, 320000, is_hs and all_l1_th and router_l1_hs25 is not None),
            (router_8, base_tw, 220000, not force_fine and not has_fine and not is_hs),
            (router_5, min(base_tw, 6.0), 260000, True),
        ):
            if cond and rtr is not None:
                rtr._spatial_rev = (-1, -1, -1, -1)
                rr_t = rtr.route_net_steiner(net, patcher, trace_width_mil=tw, high_speed=is_hs, max_expansions=exp)
                if rr_t.get("routed"):
                    return rr_t
                _rip_up_committed_net(doc, patcher, rr_t)
        router_25._spatial_rev = (-1, -1, -1, -1)
        return router_25.route_net_steiner(net, patcher, trace_width_mil=5.5 if not is_pwr else 5.8, high_speed=is_hs, max_expansions=320000)

    try:
        for net in nets_to_route:
            _release_esc(net)
            rr = _route_single_incremental_net(net)
            if rr.get("routed"):
                newly_committed[net] = rr; routed_nets.append(net)
            else:
                _rip_up_committed_net(doc, patcher, rr)
                _restore_esc(net)
                failed_nets.append(net)

        failed_nets = _ripup_reroute_failed_nets(
            doc, patcher, failed_nets, newly_committed, routed_nets, diff_locked_nets,
            lambda n: _route_single_incremental_net(n, force_fine=True), _rip_up_committed_net,
            commit_fn=commit_route_to_doc_and_patcher, on_net_unrouted=_restore_esc, on_net_routed=_release_esc,
            rounds=3, focus_radius_mil=75.0, max_blockers=4,
        )

        if failed_nets:
            hs_failed = [fn for fn in failed_nets if fn.upper() in hs_nets_u]
            if hs_failed:
                router_hs20 = PhysicsAwareAStarRouter(doc, grid_mil=2.0, routing_layers=routing_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.02, via_hole_mil=12.0, via_dia_mil=21.0)
                def _route_hs20(n_hs: str) -> dict[str, Any]:
                    if router_l1_hs25 is not None and all(p.layer_id in (1, 12) for p in doc.pads.values() if p.net_name == n_hs):
                        router_l1_hs25._spatial_rev = (-1, -1, -1, -1)
                        r1 = router_l1_hs25.route_net_steiner(n_hs, patcher, trace_width_mil=5.3, high_speed=True, max_expansions=450000)
                        if r1.get("routed"): return r1
                        _rip_up_committed_net(doc, patcher, r1)
                    router_hs20._spatial_rev = (-1, -1, -1, -1)
                    return router_hs20.route_net_steiner(n_hs, patcher, trace_width_mil=5.3, high_speed=True, max_expansions=550000)
                still_hs = _ripup_reroute_failed_nets(
                    doc, patcher, hs_failed, newly_committed, routed_nets, diff_locked_nets,
                    _route_hs20, _rip_up_committed_net,
                    commit_fn=commit_route_to_doc_and_patcher, on_net_unrouted=_restore_esc, on_net_routed=_release_esc,
                    rounds=2, focus_radius_mil=125.0, max_blockers=6,
                )
                failed_nets = [fn for fn in failed_nets if fn.upper() not in hs_nets_u] + still_hs

        if failed_nets and inner_pwr_layer is not None and inner_pwr_layer not in routing_layers:
            # Shield `inner_pwr_layer` directly beneath L2 high-speed clock segments (> 70 mil) so overflow traces never carve colinear ref-plane slots!
            for idx_sh, ln_sh in enumerate([l for l in doc.lines.values() if l.layer_id == 2 and (l.net_name or "").upper() in hs_nets_u and math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) >= 70.0]):
                sh_id = f"__RESERVE_ESCAPE_L2HS_{idx_sh}"
                sh_obj = LinePrimitive(id=sh_id, ticket=0, net_name="__RESERVE_L2HS__", layer_id=inner_pwr_layer, start_x=ln_sh.start_x, start_y=ln_sh.start_y, end_x=ln_sh.end_x, end_y=ln_sh.end_y, width=22.0)
                doc.lines[sh_id] = sh_obj
                escape_objs_by_net.setdefault("__RESERVE_L2HS__", []).append((sh_id, sh_obj))
            ov_layers = tuple(list(routing_layers) + [inner_pwr_layer])
            router_ov = PhysicsAwareAStarRouter(doc, grid_mil=3.5, routing_layers=ov_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.08, via_hole_mil=12.0, via_dia_mil=22.0)
            rem_after_ov: list[str] = []
            for fn in sorted(failed_nets, key=lambda n: min((p.center_x for p in doc.pads.values() if p.net_name == n), default=9999.0)):
                if fn.upper() in hs_nets_u:
                    rem_after_ov.append(fn)
                    continue
                _release_esc(fn)
                router_ov._spatial_rev = (-1, -1, -1, -1)
                rr_ov = router_ov.route_net_steiner(fn, patcher, trace_width_mil=5.5, max_expansions=600000)
                if rr_ov.get("routed"):
                    newly_committed[fn] = rr_ov; routed_nets.append(fn)
                else:
                    _rip_up_committed_net(doc, patcher, rr_ov); _restore_esc(fn); rem_after_ov.append(fn)
            if rem_after_ov:
                router_ov25 = PhysicsAwareAStarRouter(doc, grid_mil=2.5, routing_layers=ov_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.05, via_hole_mil=12.0, via_dia_mil=22.0)
                def _route_ov25(n_ov: str) -> dict[str, Any]:
                    if n_ov.upper() in hs_nets_u:
                        return _route_single_incremental_net(n_ov, force_fine=True)
                    router_ov25._spatial_rev = (-1, -1, -1, -1)
                    return router_ov25.route_net_steiner(n_ov, patcher, trace_width_mil=5.3, max_expansions=750000)
                still_ov: list[str] = []
                for fn in rem_after_ov:
                    if fn.upper() in hs_nets_u:
                        still_ov.append(fn)
                        continue
                    _release_esc(fn)
                    rr_t = _route_ov25(fn)
                    if rr_t.get("routed"):
                        newly_committed[fn] = rr_t; routed_nets.append(fn)
                    else:
                        _rip_up_committed_net(doc, patcher, rr_t); _restore_esc(fn); still_ov.append(fn)
                ov_locked = diff_locked_nets | {n_c for n_c in newly_committed if n_c.upper() in hs_nets_u}
                rem_after_ov = _ripup_reroute_failed_nets(
                    doc, patcher, still_ov, newly_committed, routed_nets, ov_locked,
                    _route_ov25, _rip_up_committed_net,
                    commit_fn=commit_route_to_doc_and_patcher, on_net_unrouted=_restore_esc, on_net_routed=_release_esc,
                    rounds=2, focus_radius_mil=125.0, max_blockers=5,
                )
            failed_nets = rem_after_ov

        if 1 <= len(failed_nets) <= 5:
            fin_layers = tuple(list(routing_layers) + ([inner_pwr_layer] if (inner_pwr_layer is not None and inner_pwr_layer not in routing_layers) else []))
            r_fin_hs = PhysicsAwareAStarRouter(doc, grid_mil=2.0, routing_layers=(1,) if has_l1_ref else routing_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.02, via_hole_mil=12.0, via_dia_mil=21.0)
            r_fin_any = PhysicsAwareAStarRouter(doc, grid_mil=2.0, routing_layers=fin_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.02, via_hole_mil=12.0, via_dia_mil=21.0)
            def _route_fin20(n_f: str) -> dict[str, Any]:
                use_l1_only = (n_f.upper() in hs_nets_u) and all(p.layer_id in (1, 12) for p in doc.pads.values() if p.net_name == n_f)
                r_use = r_fin_hs if use_l1_only else r_fin_any
                r_use._spatial_rev = (-1, -1, -1, -1)
                return r_use.route_net_steiner(n_f, patcher, trace_width_mil=5.2, high_speed=(n_f.upper() in hs_nets_u), max_expansions=800000)
            failed_nets = _ripup_reroute_failed_nets(
                doc, patcher, failed_nets, newly_committed, routed_nets, diff_locked_nets,
                _route_fin20, _rip_up_committed_net,
                commit_fn=commit_route_to_doc_and_patcher, on_net_unrouted=_restore_esc, on_net_routed=_release_esc,
                rounds=2, focus_radius_mil=135.0, max_blockers=6,
            )
    finally:
        for items_e in list(escape_objs_by_net.values()):
            for rid_l, _ in items_e:
                doc.lines.pop(rid_l, None)
        escape_objs_by_net.clear()

    # [R2-B2]: Explicitly tie ALL newly placed SMD VDD & GND pads (single-blocker-first + overflow reroute fallback; never rip up power-plane nets!)
    mcu_vdd_u = mcu_vdd_net.strip().upper()
    tie_locked = diff_locked_nets | ({mcu_vdd_net} if has_dedicated_inner_pwr else set())
    tie_ov_layers = tuple(list(routing_layers) + ([inner_pwr_layer] if (inner_pwr_layer is not None and inner_pwr_layer not in routing_layers) else []))
    r_tie_ov = PhysicsAwareAStarRouter(doc, grid_mil=2.5, routing_layers=tie_ov_layers, ref_gnd_layer=inner_gnd_layer or 2, min_clearance_mil=6.05, via_hole_mil=12.0, via_dia_mil=22.0)

    def _reroute_for_tie(n_t: str) -> dict[str, Any]:
        r0 = _route_single_incremental_net(n_t, force_fine=True)
        if r0.get("routed") or n_t.upper() in hs_nets_u or tie_ov_layers == routing_layers:
            return r0
        _rip_up_committed_net(doc, patcher, r0)
        r_tie_ov._spatial_rev = (-1, -1, -1, -1)
        return r_tie_ov.route_net_steiner(n_t, patcher, trace_width_mil=5.3, max_expansions=500000)

    untied_vdd_ids = [p.id for cid_s in new_surg_cid_set for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_s) and (p.net_name or "").strip().upper() == mcu_vdd_u and not _pad_has_explicit_copper_tie(doc, p, pad_to_geometry)]
    if untied_vdd_ids:
        unconn_vdd = _tie_deferred_fine_pitch_vdd_pads(doc, patcher, router_25, untied_vdd_ids, mcu_vdd_net, new_mcu_comp, inner_pwr_layer, pad_to_geometry, commit_route_to_doc_and_patcher, newly_committed=newly_committed, rip_up_fn=_rip_up_committed_net, reroute_fn=_reroute_for_tie, routed_nets=routed_nets, diff_locked_nets=tie_locked, locked_line_ids=locked_line_ids)
        if not unconn_vdd and mcu_vdd_net not in routed_nets and mcu_vdd_net not in failed_nets: routed_nets.append(mcu_vdd_net)
        elif unconn_vdd and mcu_vdd_net not in failed_nets: failed_nets.append(mcu_vdd_net)

    if inner_gnd_layer is not None:
        orph_ids = {op.id for _, op in _find_orphaned_gnd_pads(doc, inner_gnd_layer) if op.layer_id != 12}
        untied_gnd_ids = list(dict.fromkeys([p.id for cid_s in new_surg_cid_set for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_s) and is_ground_net_name(p.net_name) and not _pad_has_explicit_copper_tie(doc, p, pad_to_geometry)] + sorted(orph_ids)))
        if untied_gnd_ids:
            _tie_deferred_fine_pitch_vdd_pads(doc, patcher, router_25, untied_gnd_ids, gnd_net, new_mcu_comp, inner_gnd_layer, pad_to_geometry, commit_route_to_doc_and_patcher, newly_committed=newly_committed, rip_up_fn=_rip_up_committed_net, reroute_fn=_reroute_for_tie, routed_nets=routed_nets, diff_locked_nets=tie_locked, force_explicit_ids=orph_ids, locked_line_ids=locked_line_ids)

    # 5d. Post-route glossing + Dual-side L3/L4 clean silkscreen placement
    gloss_res: dict[str, Any] = {"applied": False}
    try:
        from . import pcb_gloss_river  # type: ignore
        if hasattr(pcb_gloss_river, "gloss_pcb_routes"):
            gloss_res = pcb_gloss_river.gloss_pcb_routes(doc, patcher, locked_line_ids=locked_line_ids, protected_nets=diff_locked_nets, min_clearance_mil=6.0, ref_gnd_layer=inner_gnd_layer)
    except Exception as exc:
        stage_warnings.append(f"gloss_pcb_routes: {type(exc).__name__}: {exc}")

    _sync_new_components_silkscreen_layers(doc, patcher, new_surg_cid_set)
    auto_place_clean_silkscreen(doc, patcher, board_margin_mil=10.0, pad_margin_mil=4.0, label_gap_mil=8.5)
    patch_tmp = out_root / "_upgraded_patch_tmp"
    if patch_tmp.exists(): shutil.rmtree(patch_tmp)
    patcher.write_to_project(patch_tmp); shutil.rmtree(upgraded_proj); shutil.move(str(patch_tmp), str(upgraded_proj))

    # 6. Unified Self-Heal & Native DRC Gate
    frozen_only_nets = {ln.net_name for ln in before_doc.lines.values() if ln.id in locked_line_ids and ln.net_name and ln.net_name not in new_mcu_nets_set}
    heal_res = verify_and_self_heal_pcb(upgraded_proj, validate_erc_drc=validate_erc_drc, run_erc=validate_erc_drc, max_rounds=2, inner_gnd_layer=inner_gnd_layer, inner_pwr_layer=inner_pwr_layer, protected_nets=frozen_only_nets, protected_line_ids=locked_line_ids)
    stage_warnings.extend(heal_res.get("audit_warnings") or [])
    still_unrouted_u = {str(f.get("net_name") or "").strip().upper() for f in (heal_res.get("remaining_findings") or []) if f.get("code") == "UNROUTED_NET"}
    for fn_h in [f for f in list(failed_nets) if f.strip().upper() not in still_unrouted_u and not any(f in str(rf.get("message") or "") for rf in (heal_res.get("remaining_findings") or []) if rf.get("code") == "UNROUTED_NET")]:
        failed_nets.remove(fn_h); routed_nets.append(fn_h)

    # 7. Optional Engineer Requirement Delegations (`power_swap` & `add_subcircuits`)
    delegation_logs: list[dict[str, Any]] = []
    for step_name, cfg_obj in (("power_swap", eng_req.get("power_swap")), ("add_subcircuits", (engineer_requirements or {}).get("add_subcircuits"))):
        if not cfg_obj: continue
        try:
            if step_name == "power_swap" and isinstance(cfg_obj, dict):
                from .power_topology import execute_power_topology_swap
                d_res = execute_power_topology_swap(upgraded_proj, output_dir=out_root / "power_swap_stage", confirmed=True, validate_erc_drc=validate_erc_drc, **{k: v for k, v in cfg_obj.items() if k not in ("project_path", "output_dir", "confirmed", "validate_erc_drc")})
            elif step_name == "add_subcircuits" and isinstance(cfg_obj, list):
                from .interface_expansion import execute_interface_expansion
                d_res = execute_interface_expansion(upgraded_proj, output_dir=out_root / "subcircuits_stage", actions=cfg_obj, confirmed=True, validate_erc_drc=validate_erc_drc)
            else: continue
            delegation_logs.append({"step": step_name, "ok": bool(d_res.get("ok")), "status": d_res.get("status")})
            if d_res.get("output_project_dir") and Path(d_res["output_project_dir"]).is_dir():
                shutil.rmtree(upgraded_proj); shutil.copytree(d_res["output_project_dir"], upgraded_proj)
        except Exception as exc:
            delegation_logs.append({"step": step_name, "ok": False, "error": str(exc)}); stage_warnings.append(f"{step_name}_delegation: {type(exc).__name__}: {exc}")

    # 8. Frozen Integrity Audit & Baseline vs New-Surgery DRC Clearance Attribution ([B9])
    final_epcb2 = _resolve_input_epcb2(upgraded_proj)
    final_doc = parse_epcb2(final_epcb2)
    for cid_chk in [cid for cid, c in final_doc.components.items() if cid not in frozen_cid_set and c.x > -3000.0]:
        for p_chk in final_doc.pads.values():
            if pad_belongs_to_comp_id(p_chk.id, cid_chk) and (p_chk.net_name or "").strip() and not _pad_has_explicit_copper_tie(final_doc, p_chk, pad_to_geometry, check_poured=True):
                if p_chk.net_name not in failed_nets: failed_nets.append(p_chk.net_name)
                if p_chk.net_name in routed_nets: routed_nets.remove(p_chk.net_name)
    final_by_des = {(c.designator or "").strip().upper(): c for c in final_doc.components.values()}
    intact_frozen, missing_frozen, shifted_frozen, max_disp = 0, [], [], 0.0
    for fdes, (bx, by, blayer) in sorted(frozen_before_xy.items()):
        fc = final_by_des.get(fdes)
        if fc is None: missing_frozen.append(fdes); continue
        disp = math.hypot(fc.x - bx, fc.y - by)
        max_disp = max(max_disp, disp)
        if disp >= 0.5 or fc.layer_id != blayer: shifted_frozen.append({"designator": fdes, "delta_mil": round(disp, 3), "layer_before": blayer, "layer_after": fc.layer_id})
        else: intact_frozen += 1

    from .thermal_mcad import audit_z_height_limits, verify_mechanical_anchors_preserved
    anchor_issues = verify_mechanical_anchors_preserved(before_doc, final_doc, explicit_anchors=eng_req.get("mechanical_anchors"))
    _, z_issues = audit_z_height_limits(final_doc, max_top_z_mm=eng_req.get("max_top_z_mm"), max_bottom_z_mm=eng_req.get("max_bottom_z_mm"), height_zones=eng_req.get("height_zones"))
    retained_lines = sum(1 for lid in locked_line_ids if lid in final_doc.lines)
    frozen_integrity_audit = {
        "frozen_component_total": len(frozen_before_xy), "frozen_component_intact": intact_frozen,
        "frozen_component_retention_pct": round(100.0 * intact_frozen / max(len(frozen_before_xy), 1), 2),
        "max_frozen_displacement_mil": round(max_disp, 4), "missing_frozen_designators": missing_frozen, "shifted_frozen_components": shifted_frozen,
        "mechanical_anchor_violations": [i.to_dict() for i in anchor_issues], "z_height_violations": [i.to_dict() for i in z_issues],
        "preserved_line_total": len(locked_line_ids), "preserved_line_retained": retained_lines,
        "preserved_copper_retention_pct": round(100.0 * retained_lines / max(len(locked_line_ids), 1), 2) if locked_line_ids else 100.0,
        "passed": (
            len(missing_frozen) == 0
            and len(shifted_frozen) == 0
            and len(anchor_issues) == 0
            and not any(i.severity == "CRITICAL" for i in z_issues)
            and retained_lines == len(locked_line_ids)
        ),
    }
    validation = dict(heal_res["validation"])
    validation.update(_compute_drc_clearance_attribution(before_doc, final_doc, frozen_cid_set, locked_line_ids, validation, _offline_clearance_violation_points))

    # 9. Deliverables: ECO.md, bom_jlcpcb_smt.csv, board_pins.h
    eco_path, bom_path, pins_h_path = out_root / "ECO.md", out_root / "bom_jlcpcb_smt.csv", out_root / "board_pins.h"
    eco_lines = [
        "# 冻岛保留式跨封装主控升级工程变更单 (ECO)", "",
        f"- **替换主控**：`{partition.old_mcu_designator}` (`{partition.old_mcu_part}`, `{partition.old_mcu_package}`, L{partition.old_mcu_layer_id}) → **`{up['target_mcu_designator']}`** (`{contract.part_number}`, `{contract.package}`, `{contract.lcsc_id}`, L{up['target_layer_id']})",
        f"- **冻结外围完整性**：`{intact_frozen}/{len(frozen_before_xy)}` ({frozen_integrity_audit['frozen_component_retention_pct']}%, max Δxy=`{frozen_integrity_audit['max_frozen_displacement_mil']} mil`) | 既有铜线保留率=`{frozen_integrity_audit['preserved_copper_retention_pct']}%` (`{retained_lines}/{len(locked_line_ids)}`)",
        f"- **清理旧主控手术岛**：`{', '.join(partition.surgery_designators)}` (原理图幽灵线清理=`{sch_cleanup_res['removed_wires']}`, 孤立电源地符=`{sch_cleanup_res['removed_net_flags']}`, 空页原地复用=`{bool(reusable_pages)}`)",
        f"- **边界信号映射**：已映射 `{len(pinmux.assignments)}` 路，溢出 `{len(pinmux.unmatched_ports)}` 路 | **增量布线**：成功 `{len(routed_nets)}` 路，未通 `{len(failed_nets)}` 路",
        f"- **DRC 间距归属拆分**：原板既有冻结区间距 (`baseline_frozen_drc_clearance`) = `{validation['baseline_frozen_drc_clearance']}` | 本次手术新增间距 (`new_surgery_drc_clearance`) = **`{validation['new_surgery_drc_clearance']}`**",
        "", "## 引脚映射表", "| 源板网络 | 所属冻结岛 | 需求外设能力 | 目标引脚 | 匹配能力 | 外设实例 |", "|---|---|---|---|---|---|",
        *[f"| `{a.net_name}` | {a.island_id} | `{a.required_capability}` | Pin {a.target_pin_number} (`{a.target_pin_name}`) | `{a.matched_capability}` | `{a.peripheral_instance or '-'}` |" for a in pinmux.assignments],
        *(["", "## 阶段执行警告 (`stage_warnings`)", *[f"- {sw}" for sw in stage_warnings]] if stage_warnings else []),
    ]
    eco_path.write_text("\n".join(eco_lines) + "\n", encoding="utf-8")
    with bom_path.open("w", newline="", encoding="utf-8") as bf:
        w = csv.DictWriter(bf, fieldnames=["Designator", "Part", "Package", "LCSC_Part", "Role", "Note"]); w.writeheader()
        w.writerows({"Designator": r["designator"], "Part": r["part"], "Package": r["package"], "LCSC_Part": r["lcsc_id"], "Role": r["role"], "Note": r["reason"]} for r in bom_added)
    pins_h_path.write_text(_generate_island_board_pins_h(contract.part_number, contract.package, pinmux, partition), encoding="utf-8")

    aesthetic_summary: dict[str, Any] = {}
    try:
        from .open_pattern_distill import compute_board_aesthetic_score
        parsed_sch_docs = [parse_esch2(sf) for sf in find_esch2_files(upgraded_proj)]
        final_sch_doc = max(parsed_sch_docs, key=lambda sd: (sum(1 for (rt, _) in sd.compacted_records if rt in ("RECT", "RECTANGLE")), len(sd.wires))) if parsed_sch_docs else None
        aesthetic_summary = {"before": compute_board_aesthetic_score(pcb_doc=before_doc), "after": compute_board_aesthetic_score(pcb_doc=final_doc, sch_doc=final_sch_doc)}
    except Exception as exc:
        stage_warnings.append(f"compute_board_aesthetic_score: {type(exc).__name__}: {exc}")

    final_eprj3 = next(upgraded_proj.glob("*.eprj3"), final_epcb2)
    return {
        "ok": True, "status": "APPLIED", "mode": "island_preserving_incremental_surgery", "applied": True, "needs_confirmation": False,
        "output_project_dir": str(upgraded_proj), "output_eprj3": str(final_eprj3), "output_epcb2": str(final_epcb2),
        "deliverables": {"eco_md": str(eco_path), "bom_csv": str(bom_path), "board_pins_h": str(pins_h_path)},
        "schematic_cleanup": sch_cleanup_res, "sync_result": sync_res, "placement_result": place_res,
        "routing_summary": {"routed_count": len(routed_nets), "failed_count": len(failed_nets), "failed_nets": failed_nets, "gloss_result": gloss_res},
        "aesthetic_score": aesthetic_summary, "delegation_logs": delegation_logs, "frozen_integrity_audit": frozen_integrity_audit,
        "pinmux_solution": pinmux.to_dict(), "validation": validation, "stage_warnings": stage_warnings,
        "self_heal_rounds": heal_res["self_heal_rounds"], "remaining_findings": heal_res["remaining_findings"],
    }
