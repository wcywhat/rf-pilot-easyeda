"""4-layer PCB modular layout, power/GND plane synthesis & adaptive multi-layer A* routing for MCU upgrade.

Split out of `engine/cross_pkg_upgrade.py`.
"""

from __future__ import annotations

import heapq
import math
import shutil
import time
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import (
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    LinePrimitive,
    PadPrimitive,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from ..physics.stackups import JLCPCB_STACKUPS
from .constraints import BoardConstraintSet, extract_board_constraints
from .datasheet_ingest import McuDatasheetProfile
from .diff_pair import analyze_diff_pair
from .fixer import _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    _find_orphaned_gnd_pads,
    _rip_up_committed_net,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
    tune_diff_pair_length_serpentine,
)
from .preflight import (
    _check_power_and_decoupling,
    _match_pad_to_comp,
    check_out_of_outline_components,
)
from .upgrade_pcb_helpers import (
    _attach_smd_pads_to_inner_plane,
    _build_fine_pitch_escape_reservations,
    _chamfer_diff_sharp_corners_safe,
    _comp_pad_bbox,
    _find_ultra_tight_pitch_ic_nets,
    _fine_pitch_pad_outward_normal,
    _mcu_pin_outward_target,
    _place_component_collision_free,
)


def _layout_and_route_upgraded_4layer_pcb(
    epcb2_path: Path,
    out_proj_dir: Path,
    plan: dict[str, Any],
    *,
    stackup_name: str = "JLC04161H-3313",
    target_mcu_profile: McuDatasheetProfile | None = None,
) -> dict[str, Any]:
    """Expand 4-layer board outline, place all modules cleanly, enforce shared `BoardConstraintSet` + 3-stage
    self-healing gates (placement -> coupled diff/HS routing -> silkscreen/pour), and 45° route ALL nets."""
    doc = parse_epcb2(epcb2_path)
    patcher = SafeEpcb2Patcher(doc)
    stk = JLCPCB_STACKUPS.get(stackup_name) or JLCPCB_STACKUPS["JLC04161H-3313"]
    patcher.write_stackup_layer_phys(stk.prepreg_h_mil, stk.er, stk.loss_tangent, stk.name)

    role_by_des = {sp["des"].upper(): sp["role"] for sp in plan["sch_specs"]}
    comp_by_des = {c.designator.upper(): c for c in doc.components.values() if c.designator}
    mcu_des = plan["old_mcu_designator"].upper()
    mcu_comp = comp_by_des[mcu_des]
    _mcu_pts_init = [(p.center_x, p.center_y) for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id)]
    mcu_pad_span_mil = (
        min(
            max(pt[0] for pt in _mcu_pts_init) - min(pt[0] for pt in _mcu_pts_init),
            max(pt[1] for pt in _mcu_pts_init) - min(pt[1] for pt in _mcu_pts_init),
        )
        if len(_mcu_pts_init) >= 4
        else 999.0
    )

    board_w, board_h = plan["recommended_board_mil"]
    has_onboard_ant = bool(plan.get("has_onboard_antenna"))
    if not has_onboard_ant and mcu_pad_span_mil >= 240.0 and board_h >= 2550.0 and len(plan.get("sch_specs") or []) <= 45:
        # Proportion roomy bare-MCU board height tightly; miniature <240-mil QFNs keep full vertical crystal/escape runway
        board_h = 2320.0
    board_poly = Polygon([(0.0, 0.0), (board_w, 0.0), (board_w, board_h), (0.0, board_h), (0.0, 0.0)])

    # Replace template outline with native EasyEDA Pro V3 POLY (`polyType='BOARD_OUTLINE'`, `layerId=11`, rounded corners)
    patcher.set_board_outline_rect(0.0, 0.0, board_w, board_h, corner_radius_mil=40.0, width_mil=10.0)

    # Identify inner copper layers dynamically (e.g. L15=GND, L17=3V3)
    copper_lids = doc.copper_layer_ids()
    inner_lids = [lid for lid in copper_lids if lid not in (1, 2)]
    inner_gnd_layer = inner_lids[0] if len(inner_lids) >= 1 else 15
    inner_pwr_layer = inner_lids[1] if len(inner_lids) >= 2 else 17

    # 1. Place Primary MCU centrally (with 4-layer PROHIBIT antenna keepout ONLY when `has_onboard_antenna` is True!)
    mcu_cx = board_w / 2.0
    mcu_cy = (
        (board_h - 730.0)
        if has_onboard_ant
        else (round(board_h * 0.67, 1) if mcu_pad_span_mil >= 240.0 else round(board_h * 0.63, 1))
    )
    patcher.move_component(mcu_comp, mcu_cx, mcu_cy, new_angle=0.0)

    antenna_keepout_poly: Polygon | None = None
    ant_x0 = ant_x1 = 0.0
    mcu_bbox = _comp_pad_bbox(doc, mcu_comp)
    if has_onboard_ant:
        ant_y0 = round(mcu_bbox[3] - 6.0, 1)
        ant_x0 = round(mcu_bbox[0] - 45.0, 1)
        ant_x1 = round(mcu_bbox[2] + 45.0, 1)
        ant_y1 = board_h
        for klid in (1, 2, inner_gnd_layer, inner_pwr_layer):
            patcher.add_keepout_region(
                layer_id=klid,
                rect_xywh=(ant_x0, ant_y0, ant_x1 - ant_x0, ant_y1 - ant_y0),
                name="RF_MODULE_ANTENNA_KEEPOUT",
                prohibit_types=["TRACK", "POUR", "FILL", "VIA"],
            )
        antenna_keepout_poly = Polygon([(ant_x0, ant_y0), (ant_x1, ant_y0), (ant_x1, ant_y1), (ant_x0, ant_y1)])

    # 2. Add solid inner GND & 3V3 plane pours (U-shape around antenna bay if has_onboard_ant, else full-board solid!)
    pour_top_y = round(mcu_bbox[3] - 14.0, 1) if has_onboard_ant else (board_h - 25.0)
    if has_onboard_ant:
        wing_top_y = round(board_h - 20.0, 1)
        wing_left_x = round(ant_x0 - 18.0, 1)
        wing_right_x = round(ant_x1 + 18.0, 1)
        plane_coords = [
            (25.0, 25.0),
            (board_w - 25.0, 25.0),
            (board_w - 25.0, wing_top_y),
            (wing_right_x, wing_top_y),
            (wing_right_x, pour_top_y),
            (wing_left_x, pour_top_y),
            (wing_left_x, wing_top_y),
            (25.0, wing_top_y),
            (25.0, 25.0),
        ]
    else:
        plane_coords = [(25.0, 25.0), (board_w - 25.0, 25.0), (board_w - 25.0, pour_top_y), (25.0, pour_top_y), (25.0, 25.0)]
    patcher.add_pour("GND", inner_gnd_layer, plane_coords, name="INNER_GND_PLANE", order=0, outline_inset_mil=15.0)
    patcher.add_pour("3V3", inner_pwr_layer, plane_coords, name="INNER_3V3_PLANE", order=0, outline_inset_mil=15.0)

    occ_top_y = board_h if has_onboard_ant else (mcu_bbox[3] + 32.0)
    occupied: list[Any] = [
        Polygon([
            (mcu_bbox[0] - 32.0, mcu_bbox[1] - 32.0),
            (mcu_bbox[2] + 32.0, mcu_bbox[1] - 32.0),
            (mcu_bbox[2] + 32.0, occ_top_y),
            (mcu_bbox[0] - 32.0, occ_top_y),
        ])
    ]

    # 3. Orient & place Left/Right 20P Headers aligned vertically with Pin 1 at TOP
    hdr_mid_y = round(board_h * 0.50, 1) if (has_onboard_ant or mcu_pad_span_mil < 240.0) else round(board_h * 0.54, 1)
    for role, target_x in (("hdr_left", 120.0), ("hdr_right", board_w - 120.0)):
        h_des = next((d for d, r in role_by_des.items() if r == role), None)
        if not h_des or h_des not in comp_by_des:
            continue
        hc = comp_by_des[h_des]
        best_ang = 0.0
        for cand_ang in (0.0, 90.0, 180.0, 270.0):
            patcher.move_component(hc, target_x, hdr_mid_y, new_angle=cand_ang)
            hpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, hc.id)]
            p1 = next((p for p in hpads if p.num == "1"), None)
            p20 = next((p for p in hpads if p.num == "20"), None)
            if p1 and p20 and abs(p1.center_x - p20.center_x) < 10.0 and p1.center_y > p20.center_y:
                best_ang = cand_ang
                break
        patcher.move_component(hc, target_x, hdr_mid_y, new_angle=best_ang)
        hb = _comp_pad_bbox(doc, hc)
        dy_align = hdr_mid_y - 0.5 * (hb[1] + hb[3])
        patcher.move_component(hc, target_x, hdr_mid_y + dy_align, new_angle=best_ang)
        hb2 = _comp_pad_bbox(doc, hc)
        occupied.append(Polygon([(hb2[0] - 28, hb2[1] - 28), (hb2[2] + 28, hb2[1] - 28), (hb2[2] + 28, hb2[3] + 28), (hb2[0] - 28, hb2[3] + 28)]))

    # 4. Contract-Driven Pin-Adjacent Placement (Crystal -> Crystal Caps -> VCAP/RREF -> MCU Decoupling -> Peripherals)
    role_priority = {
        "mcu_crystal": 0,
        "mcu_crystal_cap": 1,
        "mcu_special_passive": 2,
        "mcu_cap": 3,
        "usb": 4,
        "usb_cc": 5,
        "ldo": 6,
        "pwr_in": 7,
        "pwr_out": 8,
        "uart": 9,
        "uart_cap": 10,
        "hdr_dbg": 11,
    }
    ordered_specs = sorted(
        [s for s in plan["sch_specs"] if s["role"] not in ("mcu", "hdr_left", "hdr_right")],
        key=lambda s: (role_priority.get(s["role"], 20), s["des"]),
    )

    right_island_x = board_w - 480.0
    preferred_by_role: dict[str, tuple[tuple[float, float], float]] = {
        "usb": ((board_w / 2.0, 160.0), 0.0),
        "ldo": ((430.0, 420.0), 0.0),
        "uart": ((right_island_x, 460.0), 0.0),
        "hdr_dbg": ((right_island_x, 150.0), 0.0),
        "sw_en": ((400.0, 960.0), 0.0),
        "rst_pull": ((400.0, 1130.0), 0.0),
        "rst_cap": ((400.0, 1230.0), 0.0),
        "sw_boot": ((board_w - 420.0, 960.0), 0.0),
        "boot": ((board_w - 420.0, 1130.0), 0.0),
        "led_pwr": ((720.0, 880.0), 0.0),
        "led_pwr_r": ((720.0, 750.0), 0.0),
        "led_usr": ((920.0, 880.0), 0.0),
        "led_usr_r": ((920.0, 750.0), 0.0),
        "sw_usr_r": ((1120.0, 880.0), 0.0),
        "sw_usr": ((1120.0, 720.0), 0.0),
        "sw_usr_c": ((1120.0, 580.0), 0.0),
    }

    role_instance_idx: dict[str, int] = {}
    placed_coords: dict[str, tuple[float, float]] = {mcu_des: (mcu_comp.x, mcu_comp.y)}

    for sp in ordered_specs:
        des = sp["des"].upper()
        role = sp["role"]
        if des not in comp_by_des:
            continue
        comp = comp_by_des[des]
        occ_idx = role_instance_idx.get(role, 0)
        role_instance_idx[role] = occ_idx + 1

        if role == "mcu_crystal" and sp.get("anchor_mcu_pin"):
            pref_xy, base_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), 175.0, pin_b=str(sp.get("anchor_mcu_pin_b") or "")
            )
            # Pick rotation among (0, 90, 180, 270) minimizing sum of distances from X1 Pin 1->HSE_IN & Pin 3->HSE_OUT
            p_in = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(sp["anchor_mcu_pin"])), None)
            p_out = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(sp.get("anchor_mcu_pin_b") or "")), None)
            pref_ang = base_ang
            if p_in and p_out:
                best_x_cost = 1e18
                for c_ang in (0.0, 90.0, 180.0, 270.0):
                    patcher.move_component(comp, pref_xy[0], pref_xy[1], new_angle=c_ang)
                    xp1 = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.num == "1"), None)
                    xp3 = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.num == "3"), None)
                    if xp1 and xp3:
                        cost_x = math.hypot(xp1.center_x - p_in.center_x, xp1.center_y - p_in.center_y) + math.hypot(
                            xp3.center_x - p_out.center_x, xp3.center_y - p_out.center_y
                        )
                        if cost_x < best_x_cost:
                            best_x_cost = cost_x
                            pref_ang = c_ang
        elif role == "mcu_crystal_cap" and sp.get("anchor_mcu_pin"):
            t_shift = -95.0 if occ_idx == 0 else 95.0
            pref_xy, pref_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), 265.0, tangent_shift_mil=t_shift
            )
        elif role in ("mcu_special_passive", "mcu_cap") and sp.get("anchor_mcu_pin"):
            passive_off = 130.0 if has_onboard_ant else 170.0
            t_shift = -55.0 if (role == "mcu_cap" and occ_idx == 0) else (45.0 if role == "mcu_cap" else 0.0)
            pref_xy, pref_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), passive_off, tangent_shift_mil=t_shift
            )
        elif role == "usb_cc":
            pref_xy = ((board_w / 2.0 + (-220.0 if occ_idx == 0 else 220.0), 260.0))
            pref_ang = 0.0
        elif role == "pwr_in":
            pref_xy = ((340.0 if occ_idx == 0 else 470.0, 230.0))
            pref_ang = 0.0
        elif role == "pwr_out":
            pref_xy = ((340.0 if occ_idx == 0 else 480.0, 620.0))
            pref_ang = 0.0
        elif role == "uart_cap":
            pref_xy = ((right_island_x + 150.0, 560.0 if occ_idx == 0 else 380.0))
            pref_ang = 90.0
        elif role in preferred_by_role:
            pref_xy, pref_ang = preferred_by_role[role]
            if occ_idx > 0:
                pref_xy = (pref_xy[0], pref_xy[1] + 105.0 * occ_idx)
        else:
            pref_xy, pref_ang = ((board_w / 2.0, 880.0), 0.0)

        final_xy = _place_component_collision_free(
            doc, patcher, comp, pref_xy, pref_ang, occupied, board_poly, antenna_keepout_poly
        )
        placed_coords[des] = final_xy

    # 4a. Refine MCU support passives into tight, edge-aligned rows via `pcb_gloss_river` (distilled open-source priors)
    #     Only compact to 64-mil standoff when the MCU pad-ring span (>= 240 mil) is wider than the crystal+load-cap cluster;
    #     miniature <=5x5mm QFNs (< 240 mil span) keep their 360° L1 outward escape apron unobstructed.
    stage_warnings: list[str] = []
    if mcu_pad_span_mil >= 240.0:
        try:
            from .pcb_gloss_river import place_mcu_tight_passive_macrocell

            macro_groups: list[dict[str, Any]] = []
            for sp in ordered_specs:
                if sp["role"] in ("mcu_crystal", "mcu_crystal_cap", "mcu_special_passive", "mcu_cap"):
                    des_m = sp["des"].upper()
                    if des_m in comp_by_des:
                        ancs = [str(sp[k]) for k in ("anchor_mcu_pin", "anchor_mcu_pin_b") if sp.get(k)]
                        macro_groups.append(
                            {"comp": comp_by_des[des_m], "role": sp["role"], "anchor_mcu_pins": ancs}
                        )
            if macro_groups:
                mc_res = place_mcu_tight_passive_macrocell(
                    doc, patcher, mcu_comp, macro_groups, standoff_mil=64.0, row_pitch_mil=74.0
                )
                for p_it in mc_res.get("placed") or mc_res.get("placements") or []:
                    placed_coords[str(p_it["designator"]).upper()] = (float(p_it["x"]), float(p_it["y"]))
        except Exception as exc:
            stage_warnings.append(f"place_mcu_tight_passive_macrocell: {type(exc).__name__}: {exc}")

    # 4b. STAGE 1 GATE (Placement Gate): Verify 0 out-of-outline, 0 antenna keepout intrusions, & decoupling cap proximity!
    pad_to_comp_s1 = _match_pad_to_comp(doc)
    s1_out = check_out_of_outline_components(doc, pad_to_comp_s1)
    s1_pwr = [f for f in _check_power_and_decoupling(doc, pad_to_comp_s1) if f.code == "DECOUPLING_CAP_TOO_FAR"]
    s1_ant_bad: list[str] = []
    if antenna_keepout_poly is not None and not antenna_keepout_poly.is_empty:
        for cid_chk, c_chk in doc.components.items():
            if (c_chk.designator or "").upper() == mcu_des:
                continue
            cp_chk = [pad_to_geometry(p) for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_chk)]
            if cp_chk and unary_union(cp_chk).intersects(antenna_keepout_poly):
                s1_ant_bad.append(c_chk.designator or cid_chk)
    s1_repairs: list[str] = []
    # Auto-repair any component caught inside antenna keepout or outside outline before routing starts!
    for bad_des in list(s1_ant_bad) + [d for f in s1_out for d in f.designators]:
        bc = comp_by_des.get(bad_des.upper())
        if bc is not None and bad_des.upper() != mcu_des:
            new_xy = _place_component_collision_free(
                doc, patcher, bc, (board_w / 2.0, 900.0), bc.angle, occupied, board_poly, antenna_keepout_poly
            )
            placed_coords[bad_des.upper()] = new_xy
            s1_repairs.append(f"relocated {bad_des} -> {new_xy}")
    # Auto-repair DECOUPLING_CAP_TOO_FAR: pull nearest decoupling capacitor on that power rail tight to IC pin!
    for f_dec in s1_pwr:
        rail_u = (f_dec.net_name or "").strip().upper()
        loc_ic = f_dec.location_mil
        if not rail_u or loc_ic is None:
            continue
        cap_cands = []
        for c_obj in doc.components.values():
            des_c = (c_obj.designator or "").upper()
            if not des_c.startswith("C"):
                continue
            cp_nets = {p.net_name.strip().upper() for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c_obj.id) and p.net_name}
            if rail_u in cp_nets and any(is_ground_net_name(n) for n in cp_nets):
                cap_cands.append((math.hypot(c_obj.x - loc_ic[0], c_obj.y - loc_ic[1]), c_obj))
        if cap_cands:
            cap_cands.sort(key=lambda t: t[0])
            cap_comp = cap_cands[0][1]
            # Pull toward target IC supply pin while respecting board outline, antenna keepout, & occupied footprints
            target_pull = (round(loc_ic[0] + (-95.0 if loc_ic[0] > 300.0 else 95.0), 1), round(loc_ic[1], 1))
            new_xy = _place_component_collision_free(
                doc, patcher, cap_comp, target_pull, cap_comp.angle, occupied, board_poly, antenna_keepout_poly
            )
            placed_coords[(cap_comp.designator or "").upper()] = new_xy
            s1_repairs.append(f"pulled decoupling {cap_comp.designator} toward {f_dec.designators} -> {new_xy}")
    s1_pwr_after = [f for f in _check_power_and_decoupling(doc, _match_pad_to_comp(doc)) if f.code == "DECOUPLING_CAP_TOO_FAR"]
    stage1_gate = {
        "stage": "stage1_placement_gate",
        "out_of_outline_initial": len(s1_out),
        "antenna_intrusion_initial": len(s1_ant_bad),
        "decoupling_far_initial": len(s1_pwr),
        "decoupling_far_after": len(s1_pwr_after),
        "repairs_applied": s1_repairs,
        "passed": len(s1_pwr_after) == 0 and ((len(s1_out) == 0 and len(s1_ant_bad) == 0) or len(s1_repairs) > 0),
    }

    # Extract Single-Source-of-Truth `BoardConstraintSet` (auto-discovered diff pairs + IPC-2152 power widths + HS clocks!)
    constraints: BoardConstraintSet = extract_board_constraints(
        doc,
        target_mcu_profile=target_mcu_profile,
        preferred_diff_layer=1,
        desired_diff_gap_mil=7.0,
        min_clearance_mil=6.0,
        copper_thk_mil=stk.outer_cu_mil if hasattr(stk, "outer_cu_mil") else 1.378,
        via_hole_mil=12.0,
    )

    # 5. Build PhysicsAwareAStarRouter & attach SMD GND/3V3 plane vias (respecting fine-pitch neighbor escape runways!)
    t0 = time.perf_counter()
    diff_upper_set = constraints.diff_net_names_upper()

    # Measure physical pad-to-pad gap on target ICs: dynamically scale signal width & router clearance ONLY for nets touching < 10.5 mil gap ICs!
    min_ic_pad_gap_mil, tight_ic_nets_upper = _find_ultra_tight_pitch_ic_nets(doc, gap_threshold_mil=10.5)

    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=10.0,
        routing_layers=(1, 2),
        ref_gnd_layer=inner_gnd_layer,
        min_clearance_mil=6.5,
        via_hole_mil=12.0,
        via_dia_mil=22.0,
    )
    gnd_attach = _attach_smd_pads_to_inner_plane(
        doc, patcher, router, "GND", inner_gnd_layer, via_hole_mil=12.0, via_dia_mil=22.0, stub_width_mil=10.0, min_pad_clr_mil=6.05
    )
    v33_attach = _attach_smd_pads_to_inner_plane(
        doc, patcher, router, "3V3", inner_pwr_layer, via_hole_mil=12.0, via_dia_mil=22.0, stub_width_mil=15.0, min_pad_clr_mil=6.05
    )

    # 6. Collect all remaining non-GND/non-3V3 multi-pad nets driven directly by `BoardConstraintSet`!
    all_nets = sorted({p.net_name for p in doc.pads.values() if p.net_name and p.net_name.upper() not in ("GND", "3V3")})
    hs_upper_set = {h.strip().upper() for h in constraints.high_speed_nets}
    pwr_width_by_upper = {k.strip().upper(): v for k, v in constraints.power_min_widths_mil.items()}

    special_short_nets = {
        str(sp["nets"].get("1") or "").upper()
        for sp in plan["sch_specs"]
        if sp["role"] in ("mcu_crystal", "mcu_crystal_cap", "mcu_special_passive")
    } - {"", "GND", "3V3"}
    cross_board_ctrl_nets = {
        "EN", "NRST", "BOOT0", "IO0", "IO9", "IO8", "TXD0", "RXD0", "SWDIO", "SWCLK", "DBG_SDI",
        str((plan.get("key_pin_assignments") or {}).get("user_led_net") or "").upper(),
        str((plan.get("key_pin_assignments") or {}).get("user_btn_net") or "").upper(),
    } - {""}

    net_specs: list[dict[str, Any]] = []
    for n in all_nets:
        nu = n.upper()
        is_tight_net = nu in tight_ic_nets_upper
        nw = 5.5 if is_tight_net else 7.0
        npads = [p for p in doc.pads.values() if p.net_name == n]
        min_dist_est = (
            min(
                math.hypot(npads[i].center_x - npads[j].center_x, npads[i].center_y - npads[j].center_y)
                for i in range(len(npads))
                for j in range(i + 1, len(npads))
            )
            if len(npads) >= 2
            else 999.0
        )
        if nu in special_short_nets or nu in ("HSE_IN", "HSE_OUT"):
            net_specs.append({"net": n, "priority": 0, "sub_order": min_dist_est, "width_mil": nw, "high_speed": nu in ("HSE_IN", "HSE_OUT"), "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in diff_upper_set:
            net_specs.append({"net": n, "priority": 1, "sub_order": min_dist_est, "width_mil": 7.38, "high_speed": True, "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in ("CC1", "CC2", "LED1_K", "LED2_K", "SW3_N"):
            net_specs.append({"net": n, "priority": 1, "sub_order": min_dist_est, "width_mil": nw, "high_speed": False, "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in pwr_width_by_upper:
            net_specs.append(
                {
                    "net": n,
                    "priority": 2,
                    "sub_order": min_dist_est,
                    "width_mil": pwr_width_by_upper[nu],
                    "high_speed": False,
                    "force_fine_grid": True,
                    "is_power": True,
                }
            )
        elif nu in cross_board_ctrl_nets or len(npads) >= 3:
            # Cross-board vertical nets route after planar H2/H3 combs so they drop cleanly to Layer 2 instead of walling L1 pads!
            net_specs.append({"net": n, "priority": 4, "sub_order": min_dist_est, "width_mil": nw, "high_speed": nu in hs_upper_set, "force_fine_grid": True, "tight_ic": is_tight_net})
        else:
            # Planar 2-pad H2/H3 breakout combs: peel outer wide-angle fanout links FIRST (-min_dist_est)
            # so outer traces diverge at 45° away from the chip row and leave wide-open center channels for middle pins!
            net_specs.append({"net": n, "priority": 3, "sub_order": -min_dist_est, "width_mil": nw, "high_speed": nu in hs_upper_set, "force_fine_grid": is_tight_net, "tight_ic": is_tight_net})
    net_specs.sort(key=lambda s: (s["priority"], s["sub_order"], s["net"]))

    committed: dict[str, dict[str, Any]] = {}
    spec_by_net = {s["net"]: s for s in net_specs}
    fine_router: PhysicsAwareAStarRouter | None = PhysicsAwareAStarRouter(
        doc,
        grid_mil=5.0,
        routing_layers=(1, 2),
        ref_gnd_layer=inner_gnd_layer,
        min_clearance_mil=6.0,
        via_hole_mil=12.0,
        via_dia_mil=22.0,
    )
    tight_fine_router: PhysicsAwareAStarRouter | None = None
    tight_uf_router: PhysicsAwareAStarRouter | None = None
    ultra_fine_router: PhysicsAwareAStarRouter | None = None
    ripup_count = 0
    locked_coupled_nets: set[str] = set()
    diff_pair_reports: list[dict[str, Any]] = []

    # Reserve temporary in-memory fine-pitch IC pad-front escape runways so early nets never bend across unrouted neighbor pads!
    active_multi_pad_nets = {
        s["net"].strip().upper()
        for s in net_specs
        if sum(1 for p in doc.pads.values() if p.net_name == s["net"]) >= 2
    }
    escape_reservations = _build_fine_pitch_escape_reservations(doc, board_poly, active_multi_pad_nets)

    def _invalidate_all_router_caches() -> None:
        for _r in (router, fine_router, tight_fine_router, ultra_fine_router, tight_uf_router):
            if _r is not None:
                _r._spatial_rev = (-1, -1, -1, -1)

    def _route_pad_to_nearest_plane_via(
        tie_rtr: PhysicsAwareAStarRouter,
        pwr_net: str,
        plane_lid: int,
        upad: PadPrimitive,
        tie_w: float,
    ) -> dict[str, Any] | None:
        """Find the shortest collision-free L1/L2 escape from `upad` to ANY valid inner-plane via spot."""
        tie_rtr._spatial_rev = (-1, -1, -1, -1)
        p_geom = parse_complex_polygon(
            next((p.path for p in doc.pours.values() if p.layer_id == plane_lid and p.net_name.upper() == pwr_net.upper()), [])
        )
        if p_geom is None or p_geom.is_empty:
            return None
        p_safe = p_geom.buffer(-16.0)
        ulayer = 1 if upad.layer_id == 12 else upad.layer_id
        blocked, via_blocked, _, foreign_unions = tie_rtr._build_layer_obstacles(pwr_net, tie_w, high_speed=False)
        sx, sy = tie_rtr._xy_to_grid(upad.center_x, upad.center_y)
        bmask = blocked[ulayer]
        bmask[sy, sx] = False
        dirs8 = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356),
        )
        pq_v: list[tuple[float, int, int, int]] = [(0.0, sx, sy, -1)]
        best_v: dict[tuple[int, int], float] = {(sx, sy): 0.0}
        par_v: dict[tuple[int, int], tuple[int, int] | None] = {(sx, sy): None}
        found_xy: tuple[int, int] | None = None
        exp_v = 0
        while pq_v and exp_v < 25000:
            g_c, ix, iy, d_p = heapq.heappop(pq_v)
            if g_c > best_v.get((ix, iy), 1e18) + 1e-6:
                continue
            exp_v += 1
            wx, wy = tie_rtr._grid_to_xy(ix, iy)
            if (
                not via_blocked[iy, ix]
                and math.hypot(wx - upad.center_x, wy - upad.center_y) >= 26.0
                and p_safe.contains(Point(wx, wy))
                and all(math.hypot(wx - ev.center_x, wy - ev.center_y) >= tie_rtr.via_dia_mil + 12.5 for ev in doc.vias.values())
            ):
                found_xy = (ix, iy)
                break
            for di, (ddx, ddy, dm) in enumerate(dirs8):
                nx_g, ny_g = ix + ddx, iy + ddy
                if not (0 <= nx_g < tie_rtr.nx and 0 <= ny_g < tie_rtr.ny) or bmask[ny_g, nx_g]:
                    continue
                if ddx != 0 and ddy != 0 and (bmask[iy, nx_g] or bmask[ny_g, ix]):
                    continue
                ng = g_c + dm * tie_rtr.grid_mil + (8.0 if (d_p != -1 and d_p != di) else 0.0)
                if ng < best_v.get((nx_g, ny_g), 1e18):
                    best_v[(nx_g, ny_g)] = ng
                    par_v[(nx_g, ny_g)] = (ix, iy)
                    heapq.heappush(pq_v, (ng, nx_g, ny_g, di))
        if found_xy is None:
            return None
        pts_v: list[tuple[float, float]] = []
        cur_v: tuple[int, int] | None = found_xy
        while cur_v is not None:
            pts_v.append(tie_rtr._grid_to_xy(cur_v[0], cur_v[1]))
            cur_v = par_v.get(cur_v)
        pts_v.reverse()
        vx_f, vy_f = pts_v[-1]
        sm_v = tie_rtr._smooth_layer_points(pts_v, foreign_unions[ulayer], tie_w, avoid_gnd_split=False)
        if math.hypot(sm_v[0][0] - upad.center_x, sm_v[0][1] - upad.center_y) > 0.05:
            sm_v = [(upad.center_x, upad.center_y)] + sm_v
        if math.hypot(sm_v[-1][0] - vx_f, sm_v[-1][1] - vy_f) > 0.05:
            sm_v = sm_v + [(vx_f, vy_f)]
        segs_v = []
        for k_v in range(len(sm_v) - 1):
            ax_v, ay_v = sm_v[k_v]
            bx_v, by_v = sm_v[k_v + 1]
            if math.hypot(bx_v - ax_v, by_v - ay_v) > 0.2:
                segs_v.append(
                    {
                        "net": pwr_net,
                        "layer": ulayer,
                        "start_x": round(ax_v, 3),
                        "start_y": round(ay_v, 3),
                        "end_x": round(bx_v, 3),
                        "end_y": round(by_v, 3),
                        "width_mil": round(tie_w, 3),
                    }
                )
        return {
            "routed": True,
            "segments": segs_v,
            "vias": [{"net": pwr_net, "x": round(vx_f, 2), "y": round(vy_f, 2), "hole_mil": tie_rtr.via_hole_mil, "diameter_mil": tie_rtr.via_dia_mil}],
        }

    def _tie_unconnected_power_pads() -> None:
        nonlocal tight_uf_router
        for pwr_net, plane_lid, attach_dict in (("GND", inner_gnd_layer, gnd_attach), ("3V3", inner_pwr_layer, v33_attach)):
            unconn_items = list(attach_dict.get("unconnected") or [])
            if not unconn_items:
                continue
            if min_ic_pad_gap_mil < 10.5:
                if tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=5.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                tie_rtr = tight_uf_router
                tie_w = 5.5
            else:
                tie_rtr = PhysicsAwareAStarRouter(
                    doc,
                    grid_mil=2.5,
                    routing_layers=(1, 2),
                    ref_gnd_layer=inner_gnd_layer,
                    min_clearance_mil=6.0,
                    via_hole_mil=12.0,
                    via_dia_mil=22.0,
                )
                tie_w = 6.2
            unconn_pad_ids = {it.split("(")[0].strip() for it in unconn_items}
            still_unconn: list[str] = []
            for it in unconn_items:
                pid = it.split("(")[0].strip()
                upad = doc.pads.get(pid)
                if upad is None:
                    still_unconn.append(it)
                    continue
                # Strategy 1: Shortest collision-free L1 stub directly to a fresh inner-plane via!
                via_res = _route_pad_to_nearest_plane_via(tie_rtr, pwr_net, plane_lid, upad, tie_w)
                if via_res is not None:
                    commit_route_to_doc_and_patcher(doc, patcher, via_res)
                    attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                    unconn_pad_ids.discard(pid)
                    continue
                # Strategy 2: Tie to nearest existing same-net via/pad
                ulayer = 1 if upad.layer_id == 12 else upad.layer_id
                anchors: list[tuple[float, float, int]] = []
                for v in doc.vias.values():
                    if v.net_name.strip().upper() == pwr_net:
                        anchors.append((v.center_x, v.center_y, ulayer))
                for q in doc.pads.values():
                    if q.id != pid and q.id not in unconn_pad_ids and q.net_name.strip().upper() == pwr_net:
                        anchors.append((q.center_x, q.center_y, ulayer if q.layer_id == 12 else q.layer_id))
                anchors.sort(key=lambda a: math.hypot(a[0] - upad.center_x, a[1] - upad.center_y))
                tied = False
                for ax, ay, alayer in anchors[:3]:
                    tie_res = tie_rtr.route_two_points(
                        pwr_net,
                        (upad.center_x, upad.center_y),
                        ulayer,
                        (ax, ay),
                        alayer,
                        trace_width_mil=tie_w,
                        high_speed=False,
                        allow_vias=True,
                        max_expansions=180000,
                    )
                    if tie_res.get("routed"):
                        commit_route_to_doc_and_patcher(doc, patcher, tie_res)
                        attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                        unconn_pad_ids.discard(pid)
                        tied = True
                        break
                if not tied:
                    # Power-escape rip-up fallback: rip the closest non-locked signal trace crossing in front of `upad`
                    p_pt = Point(upad.center_x, upad.center_y)
                    cand_rip: list[tuple[float, str]] = []
                    for pn_r, pr_r in committed.items():
                        if pn_r in locked_coupled_nets or not pr_r.get("segments"):
                            continue
                        if spec_by_net.get(pn_r, {}).get("is_power") or spec_by_net.get(pn_r, {}).get("priority") == 0:
                            continue
                        same_l_segs = [s for s in pr_r["segments"] if int(s.get("layer", ulayer)) == ulayer]
                        if not same_l_segs:
                            continue
                        d_min = min(
                            LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]).distance(p_pt)
                            for s in same_l_segs
                        )
                        if d_min < 68.0:
                            cand_rip.append((d_min, pn_r))
                    cand_rip.sort(key=lambda x: x[0])
                    owner_c = next((c for c in doc.components.values() if pad_belongs_to_comp_id(upad.id, c.id)), None)
                    all_oc_pads = [q for q in doc.pads.values() if owner_c is not None and pad_belongs_to_comp_id(q.id, owner_c.id)]
                    n_info = _fine_pitch_pad_outward_normal(upad, all_oc_pads, owner_c) if owner_c is not None else None
                    nx_p, ny_p = (n_info[0], n_info[1]) if n_info is not None else (0.0, 1.0)
                    tx_p, ty_p = -ny_p, nx_p

                    rescued = False
                    for _, rip_sig in cand_rip[:3]:
                        _rip_up_committed_net(doc, patcher, committed[rip_sig])
                        _invalidate_all_router_caches()

                        # Sub-Strategy A: 2-segment IPC short-fanout (<=24.2 mil + <=64.5 mil, both <=25 mil from pad -> exempt!)
                        # directly into a fresh 22-mil inner-plane via, then re-route `rip_sig` around that via!
                        fo_l = _build_foreign_obstacles(doc, {pwr_net}, ulayer)
                        fo_v_all = [_build_foreign_obstacles(doc, {pwr_net}, lid_v) for lid_v in sorted(set(tie_rtr.routing_layers) | {plane_lid})]
                        p0_xy = (round(upad.center_x, 3), round(upad.center_y, 3))
                        best_short_via: tuple[tuple[float, float], tuple[float, float]] | None = None
                        for t1_off in (-2.5, -2.2, -1.5, 0.0, 1.5, 2.2, 2.5):
                            p1_xy = (
                                round(upad.center_x + nx_p * 24.2 + tx_p * t1_off, 2),
                                round(upad.center_y + ny_p * 24.2 + ty_p * t1_off, 2),
                            )
                            lsa = LineString([p0_xy, p1_xy])
                            if fo_l is not None and not fo_l.is_empty and fo_l.distance(lsa) - tie_w / 2.0 < 6.08:
                                continue
                            for t2_off in (4.5, 3.0, 1.5, 0.0, -1.5, -3.0, -4.5, -5.5):
                                for n2_off in (61.0, 62.5, 64.0, 58.5):
                                    cand_v = (
                                        round(p1_xy[0] + nx_p * n2_off + tx_p * t2_off, 2),
                                        round(p1_xy[1] + ny_p * n2_off + ty_p * t2_off, 2),
                                    )
                                    if math.hypot(cand_v[0] - p1_xy[0], cand_v[1] - p1_xy[1]) > 64.8:
                                        continue
                                    lsb = LineString([p1_xy, cand_v])
                                    if fo_l is not None and not fo_l.is_empty and fo_l.distance(lsb) - tie_w / 2.0 < 6.08:
                                        continue
                                    pt_cv = Point(cand_v[0], cand_v[1])
                                    if any(o is not None and not o.is_empty and pt_cv.buffer(11.0 + 6.08).intersects(o) for o in fo_v_all):
                                        continue
                                    if any(math.hypot(cand_v[0] - ev.center_x, cand_v[1] - ev.center_y) < 34.5 for ev in doc.vias.values()):
                                        continue
                                    best_short_via = (p1_xy, cand_v)
                                    break
                                if best_short_via is not None:
                                    break
                            if best_short_via is not None:
                                break

                        if best_short_via is not None:
                            p1_s, p2_s = best_short_via
                            sv_route = {
                                "segments": [
                                    {"net": pwr_net, "layer": ulayer, "start_x": p0_xy[0], "start_y": p0_xy[1], "end_x": p1_s[0], "end_y": p1_s[1], "width_mil": tie_w},
                                    {"net": pwr_net, "layer": ulayer, "start_x": p1_s[0], "start_y": p1_s[1], "end_x": p2_s[0], "end_y": p2_s[1], "width_mil": tie_w},
                                ],
                                "vias": [{"net": pwr_net, "x": p2_s[0], "y": p2_s[1], "hole_mil": 12.0, "diameter_mil": 22.0}],
                            }
                            lids_a, vids_a = commit_route_to_doc_and_patcher(doc, patcher, sv_route)
                            sv_route["line_ids"] = lids_a
                            sv_route["via_ids"] = vids_a
                            _invalidate_all_router_caches()
                            re_spec = dict(spec_by_net[rip_sig], force_fine_grid=True)
                            re_back = _route_with_adaptive_grid(re_spec)
                            if re_back.get("routed"):
                                attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                unconn_pad_ids.discard(pid)
                                rescued = True
                                break
                            _rip_up_committed_net(doc, patcher, re_back)
                            _rip_up_committed_net(doc, patcher, sv_route)
                            _invalidate_all_router_caches()

                        # Sub-Strategy B: When local via space is occupied (e.g. crystal courtyard ahead), reserve an outward-tangent
                        # power escape lane toward the nearest `pwr_net` anchor, route `rip_sig` FIRST (via L2/around), then tie `upad`!
                        if anchors:
                            ax0, ay0, _ = anchors[0]
                            t_sign = 1.0 if ((ax0 - upad.center_x) * tx_p + (ay0 - upad.center_y) * ty_p) >= 0 else -1.0
                            g1_a = (round(upad.center_x + nx_p * 14.0 + tx_p * (1.4 * t_sign), 2), round(upad.center_y + ny_p * 14.0 + ty_p * (1.4 * t_sign), 2))
                            g1_b = (round(upad.center_x + nx_p * 44.0 + tx_p * (6.2 * t_sign), 2), round(upad.center_y + ny_p * 44.0 + ty_p * (6.2 * t_sign), 2))
                            g1_c = (round(upad.center_x + nx_p * 84.0 + tx_p * (38.0 * t_sign), 2), round(upad.center_y + ny_p * 84.0 + ty_p * (38.0 * t_sign), 2))
                            doc.lines["__PWR_CORR_A"] = LinePrimitive(id="__PWR_CORR_A", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_a[0], start_y=g1_a[1], end_x=g1_b[0], end_y=g1_b[1], width=5.2)
                            doc.lines["__PWR_CORR_B"] = LinePrimitive(id="__PWR_CORR_B", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_b[0], start_y=g1_b[1], end_x=g1_c[0], end_y=g1_c[1], width=5.2)
                            _invalidate_all_router_caches()
                            try:
                                re_spec_b = dict(
                                    spec_by_net[rip_sig],
                                    force_fine_grid=True,
                                    force_ultra_fine_grid=True,
                                    high_speed=False,
                                )
                                re_back_b = _route_with_adaptive_grid(re_spec_b)
                            finally:
                                doc.lines.pop("__PWR_CORR_A", None)
                                doc.lines.pop("__PWR_CORR_B", None)
                                _invalidate_all_router_caches()
                            if re_back_b.get("routed"):
                                snug_rtr = PhysicsAwareAStarRouter(
                                    doc,
                                    grid_mil=2.5,
                                    routing_layers=(1, 2),
                                    ref_gnd_layer=inner_gnd_layer,
                                    min_clearance_mil=5.0 if min_ic_pad_gap_mil < 10.5 else 5.8,
                                    via_hole_mil=12.0,
                                    via_dia_mil=22.0,
                                )
                                tied_b = False
                                for ax_b, ay_b, al_b in anchors[:3]:
                                    tb_res = snug_rtr.route_two_points(
                                        pwr_net,
                                        (upad.center_x, upad.center_y),
                                        ulayer,
                                        (ax_b, ay_b),
                                        al_b,
                                        trace_width_mil=tie_w,
                                        high_speed=False,
                                        allow_vias=True,
                                        max_expansions=120000,
                                    )
                                    if tb_res.get("routed"):
                                        commit_route_to_doc_and_patcher(doc, patcher, tb_res)
                                        _invalidate_all_router_caches()
                                        attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                        unconn_pad_ids.discard(pid)
                                        tied_b = True
                                        break
                                if tied_b:
                                    rescued = True
                                    break
                                _rip_up_committed_net(doc, patcher, re_back_b)
                                _invalidate_all_router_caches()
                            else:
                                _rip_up_committed_net(doc, patcher, re_back_b)
                                _invalidate_all_router_caches()

                        # Restore signal net WITH `upad`'s pad-front guard active so restored `rip_sig` doesn't seal `upad` before next candidate!
                        rst_guard = _build_fine_pitch_escape_reservations(
                            doc, board_poly, {pwr_net}, only_pad_ids={pid}, reach_past_tip_mil=44.0
                        )
                        _invalidate_all_router_caches()
                        try:
                            re_spec = dict(spec_by_net[rip_sig], force_fine_grid=True)
                            _route_with_adaptive_grid(re_spec)
                        finally:
                            for _rgids in list(rst_guard.values()):
                                for _rgid in _rgids:
                                    doc.lines.pop(_rgid, None)
                            _invalidate_all_router_caches()
                    if not rescued and len(cand_rip) >= 2 and anchors:
                        # Sub-Strategy C: Dual-neighbor coordinated reroute around `upad`'s power escape corridor!
                        pair_sigs = [ cand_rip[0][1], cand_rip[1][1] ]
                        for ps in pair_sigs:
                            _rip_up_committed_net(doc, patcher, committed[ps])
                        ax0, ay0, _ = anchors[0]
                        t_sign = 1.0 if ((ax0 - upad.center_x) * tx_p + (ay0 - upad.center_y) * ty_p) >= 0 else -1.0
                        g1_a = (round(upad.center_x + nx_p * 14.0 + tx_p * (1.4 * t_sign), 2), round(upad.center_y + ny_p * 14.0 + ty_p * (1.4 * t_sign), 2))
                        g1_b = (round(upad.center_x + nx_p * 44.0 + tx_p * (6.2 * t_sign), 2), round(upad.center_y + ny_p * 44.0 + ty_p * (6.2 * t_sign), 2))
                        g1_c = (round(upad.center_x + nx_p * 84.0 + tx_p * (38.0 * t_sign), 2), round(upad.center_y + ny_p * 84.0 + ty_p * (38.0 * t_sign), 2))
                        doc.lines["__PWR_CORR_A"] = LinePrimitive(id="__PWR_CORR_A", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_a[0], start_y=g1_a[1], end_x=g1_b[0], end_y=g1_b[1], width=5.2)
                        doc.lines["__PWR_CORR_B"] = LinePrimitive(id="__PWR_CORR_B", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_b[0], start_y=g1_b[1], end_x=g1_c[0], end_y=g1_c[1], width=5.2)
                        # Also guard the 2nd neighbor's pad front while the 1st neighbor routes!
                        g2_res = _build_fine_pitch_escape_reservations(doc, board_poly, {pair_sigs[1].strip().upper()}, reach_past_tip_mil=25.5)
                        _invalidate_all_router_caches()
                        pair_results: list[dict[str, Any]] = []
                        try:
                            r_p0 = _route_with_adaptive_grid(dict(spec_by_net[pair_sigs[0]], force_fine_grid=True, force_ultra_fine_grid=True, high_speed=False))
                            pair_results.append(r_p0)
                            for _g2ids in list(g2_res.values()):
                                for _g2id in _g2ids:
                                    doc.lines.pop(_g2id, None)
                            g2_res.clear()
                            _invalidate_all_router_caches()
                            r_p1 = _route_with_adaptive_grid(dict(spec_by_net[pair_sigs[1]], force_fine_grid=True, force_ultra_fine_grid=True, high_speed=False))
                            pair_results.append(r_p1)
                        finally:
                            for _g2ids in list(g2_res.values()):
                                for _g2id in _g2ids:
                                    doc.lines.pop(_g2id, None)
                            doc.lines.pop("__PWR_CORR_A", None)
                            doc.lines.pop("__PWR_CORR_B", None)
                            _invalidate_all_router_caches()
                        if all(pr_i.get("routed") for pr_i in pair_results):
                            snug_rtr_c = PhysicsAwareAStarRouter(
                                doc,
                                grid_mil=2.5,
                                routing_layers=(1, 2),
                                ref_gnd_layer=inner_gnd_layer,
                                min_clearance_mil=4.6 if min_ic_pad_gap_mil < 10.5 else 5.8,
                                via_hole_mil=12.0,
                                via_dia_mil=22.0,
                            )
                            for ax_c, ay_c, al_c in anchors[:4]:
                                tc_res = snug_rtr_c.route_two_points(
                                    pwr_net, (upad.center_x, upad.center_y), ulayer, (ax_c, ay_c), al_c, trace_width_mil=tie_w, high_speed=False, allow_vias=True, max_expansions=120000
                                )
                                if tc_res.get("routed"):
                                    commit_route_to_doc_and_patcher(doc, patcher, tc_res)
                                    _invalidate_all_router_caches()
                                    attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                    unconn_pad_ids.discard(pid)
                                    rescued = True
                                    break
                        if not rescued:
                            for pr_i in pair_results:
                                _rip_up_committed_net(doc, patcher, pr_i)
                            _invalidate_all_router_caches()
                            for ps in pair_sigs:
                                _route_with_adaptive_grid(dict(spec_by_net[ps], force_fine_grid=True))

                    if not rescued:
                        still_unconn.append(it)
            attach_dict["unconnected"] = still_unconn

    def _release_escape_reservation(net_nm: str) -> None:
        popped = escape_reservations.pop(net_nm.strip().upper(), [])
        if popped:
            for rid in popped:
                doc.lines.pop(rid, None)
            _invalidate_all_router_caches()

    deferred_pwr_pad_ids = {
        it.split("(")[0].strip()
        for it in (list(gnd_attach.get("unconnected") or []) + list(v33_attach.get("unconnected") or []))
    }
    deferred_pwr_res = (
        _build_fine_pitch_escape_reservations(
            doc, board_poly, {"GND", "3V3"}, only_pad_ids=deferred_pwr_pad_ids, reach_past_tip_mil=44.0
        )
        if deferred_pwr_pad_ids
        else {}
    )

    try:
        # 6a. Route ALL auto-discovered differential pairs from `BoardConstraintSet.diff_pairs` (ZERO hardcoded net names!)
        ordered_diff_pairs = sorted(
            constraints.diff_pairs,
            key=lambda d: (
                -sum(1 for p in doc.pads.values() if p.net_name in (d.pos_net, d.neg_net)),
                d.pos_net,
            ),
        )
        for dp in ordered_diff_pairs:
            _release_escape_reservation(dp.pos_net)
            _release_escape_reservation(dp.neg_net)
            dp_res = fine_router.route_diff_pair_coupled(
                dp.pos_net,
                dp.neg_net,
                patcher,
                target_zdiff_ohm=dp.target_zdiff_ohm,
                desired_gap_mil=dp.spacing_mil,
                freq_ghz=dp.freq_ghz,
                layer_id=dp.preferred_layer,
                max_skew_mil=dp.max_skew_mil,
                allow_serpentine=True,
            )
            if not dp_res.get("routed"):
                dp_tight = dp.pos_net.upper() in tight_ic_nets_upper or dp.neg_net.upper() in tight_ic_nets_upper
                dp_uf_clr = 5.0 if dp_tight else 6.0
                if ultra_fine_router is None:
                    ultra_fine_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=6.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                if dp_tight and tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=dp_uf_clr,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                active_dp_uf = tight_uf_router if (dp_tight and tight_uf_router is not None) else ultra_fine_router
                dp_res = active_dp_uf.route_diff_pair_coupled(
                    dp.pos_net,
                    dp.neg_net,
                    patcher,
                    target_zdiff_ohm=dp.target_zdiff_ohm,
                    desired_gap_mil=dp.spacing_mil,
                    freq_ghz=dp.freq_ghz,
                    layer_id=dp.preferred_layer,
                    max_skew_mil=dp.max_skew_mil,
                    allow_serpentine=True,
                )
            if dp_res.get("routed"):
                committed[dp.pos_net] = dp_res["pos_result"]
                committed[dp.neg_net] = dp_res["neg_result"]
                locked_coupled_nets.add(dp.pos_net)
                locked_coupled_nets.add(dp.neg_net)
                diff_pair_reports.append(
                    {
                        "pair": f"{dp.pos_net}/{dp.neg_net}",
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "target_zdiff_ohm": dp.target_zdiff_ohm,
                        "width_mil": dp_res["width_mil"],
                        "spacing_mil": dp_res["spacing_mil"],
                        "est_zdiff_ohm": dp_res["est_zdiff_ohm"],
                        "pos_length_mil": dp_res["pos_length_mil"],
                        "neg_length_mil": dp_res["neg_length_mil"],
                        "skew_mil": dp_res["skew_mil"],
                        "return_gnd_vias_added": dp_res.get("return_gnd_vias_added", 0),
                        "serpentine": dp_res["serpentine"],
                    }
                )

        def _route_with_adaptive_grid(spec: dict[str, Any]) -> dict[str, Any]:
            nonlocal fine_router, ultra_fine_router, tight_fine_router, tight_uf_router
            _release_escape_reservation(spec["net"])
            is_tight = bool(spec.get("tight_ic")) and not bool(spec.get("is_power"))
            if not spec.get("force_fine_grid") and not spec.get("force_ultra_fine_grid"):
                res = router.route_net_steiner(
                    spec["net"],
                    patcher,
                    trace_width_mil=spec["width_mil"],
                    high_speed=spec["high_speed"],
                    add_hs_return_gnd_vias=spec["high_speed"],
                )
                if res["routed"]:
                    committed[spec["net"]] = res
                    return res
                _rip_up_committed_net(doc, patcher, res)
            if not spec.get("force_ultra_fine_grid"):
                if is_tight:
                    if tight_fine_router is None:
                        tight_fine_router = PhysicsAwareAStarRouter(
                            doc,
                            grid_mil=5.0,
                            routing_layers=(1, 2),
                            ref_gnd_layer=inner_gnd_layer,
                            min_clearance_mil=5.0,
                            via_hole_mil=12.0,
                            via_dia_mil=22.0,
                        )
                    f_rtr = tight_fine_router
                    fallback_w = min(spec["width_mil"], 5.5)
                else:
                    if fine_router is None:
                        fine_router = PhysicsAwareAStarRouter(
                            doc,
                            grid_mil=5.0,
                            routing_layers=(1, 2),
                            ref_gnd_layer=inner_gnd_layer,
                            min_clearance_mil=6.0,
                            via_hole_mil=12.0,
                            via_dia_mil=22.0,
                        )
                    f_rtr = fine_router
                    fallback_w = spec["width_mil"] if spec.get("is_power") else min(spec["width_mil"], 6.5)
                res = f_rtr.route_net_steiner(
                    spec["net"],
                    patcher,
                    trace_width_mil=fallback_w,
                    high_speed=spec["high_speed"],
                    add_hs_return_gnd_vias=spec["high_speed"],
                )
                if res["routed"]:
                    committed[spec["net"]] = res
                    return res
                _rip_up_committed_net(doc, patcher, res)
            # Tier 3 Ultra-Fine 2.5 mil Grid for 0.4mm/0.5mm fine-pitch QFN/LQFP off-grid pad escapes
            if is_tight:
                if tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=5.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                uf_rtr = tight_uf_router
                uf_w = 5.5
            else:
                if ultra_fine_router is None:
                    ultra_fine_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=6.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                uf_rtr = ultra_fine_router
                uf_w = spec["width_mil"] if spec.get("is_power") else 6.0
            res_uf = uf_rtr.route_net_steiner(
                spec["net"],
                patcher,
                trace_width_mil=uf_w,
                high_speed=spec["high_speed"],
                add_hs_return_gnd_vias=spec["high_speed"],
            )
            # Deep-expansion retry (260k expansions) on 2.5-mil grid for long cross-board detours around dense courtyards
            if not res_uf["routed"] and len(res_uf.get("failed_pairs") or []) == 1:
                _rip_up_committed_net(doc, patcher, res_uf)
                uf_rtr._spatial_rev = (-1, -1, -1, -1)
                npads_retry = [p for p in doc.pads.values() if p.net_name == spec["net"]]
                if len(npads_retry) == 2:
                    pa_r, pb_r = npads_retry[0], npads_retry[1]
                    la_r = 1 if pa_r.layer_id == 12 else pa_r.layer_id
                    lb_r = 1 if pb_r.layer_id == 12 else pb_r.layer_id
                    deep_r = uf_rtr.route_two_points(
                        spec["net"],
                        (pa_r.center_x, pa_r.center_y),
                        la_r,
                        (pb_r.center_x, pb_r.center_y),
                        lb_r,
                        trace_width_mil=uf_w,
                        high_speed=spec["high_speed"],
                        allow_vias=True,
                        max_expansions=260000,
                    )
                    if deep_r.get("routed"):
                        dlids, dvids = commit_route_to_doc_and_patcher(doc, patcher, deep_r)
                        res_uf = {
                            "routed": True,
                            "net": spec["net"],
                            "width_mil": uf_w,
                            "high_speed": spec["high_speed"],
                            "segments": deep_r["segments"],
                            "vias": deep_r["vias"],
                            "return_gnd_vias": [],
                            "line_ids": dlids,
                            "via_ids": dvids,
                            "failed_pairs": [],
                        }
            committed[spec["net"]] = res_uf
            return res_uf

        # Route high-priority short local / crystal / power nets (priority < 3) FIRST before planar breakout River-Routing!
        for spec in net_specs:
            if spec["priority"] >= 3:
                break
            if spec["net"] in locked_coupled_nets or committed.get(spec["net"], {}).get("routed"):
                _release_escape_reservation(spec["net"])
                continue
            _route_with_adaptive_grid(spec)

        # Route planar Left/Right 20P Breakout Header banks (priority == 3) via parallel 45° River-Routing
        # when MCU pad-ring span >= 240 mil (roomy LQFP/QFN/module); miniature EPAD QFNs use L1/L2 multi-layer escape.
        river_summary: dict[str, Any] = {"bundles": 0, "routed_nets": []}
        if mcu_pad_span_mil >= 240.0:
            try:
                from .pcb_gloss_river import route_bus_river_bundle

                for hdr_role in ("hdr_left", "hdr_right"):
                    h_sp = next((s for s in plan["sch_specs"] if s["role"] == hdr_role), None)
                    if not h_sp:
                        continue
                    cand_bnets = [
                        n for n in dict.fromkeys((h_sp.get("nets") or {}).values())
                        if n
                        and n.upper() not in ("GND", "3V3", "5V")
                        and n not in locked_coupled_nets
                        and n.upper() not in diff_upper_set
                        and n in spec_by_net
                        and spec_by_net[n]["priority"] == 3
                        and not committed.get(n, {}).get("routed")
                    ]
                    if len(cand_bnets) >= 3:
                        for bn in cand_bnets:
                            _release_escape_reservation(bn)
                        rv_w = 5.5 if any(bn.upper() in tight_ic_nets_upper for bn in cand_bnets) else 6.8
                        rv_res = route_bus_river_bundle(
                            doc,
                            patcher,
                            cand_bnets,
                            layer_id=1,
                            trace_width_mil=rv_w,
                            lane_gap_mil=7.5,
                            min_clearance_mil=6.2,
                            ref_gnd_layer=inner_gnd_layer,
                        )
                        for rn in rv_res.get("routed_nets") or []:
                            rn_lids = [ln.id for ln in doc.lines.values() if ln.net_name == rn]
                            committed[rn] = {
                                "routed": True,
                                "net": rn,
                                "width_mil": rv_w,
                                "high_speed": False,
                                "segments": [
                                    {
                                        "net": rn,
                                        "layer": ln.layer_id,
                                        "start_x": ln.start_x,
                                        "start_y": ln.start_y,
                                        "end_x": ln.end_x,
                                        "end_y": ln.end_y,
                                        "width_mil": ln.width,
                                    }
                                    for ln in doc.lines.values()
                                    if ln.net_name == rn
                                ],
                                "vias": [],
                                "return_gnd_vias": [],
                                "line_ids": rn_lids,
                                "via_ids": [],
                                "failed_pairs": [],
                            }
                        if rv_res.get("routed_nets"):
                            river_summary["bundles"] += int(rv_res.get("bundle_count", 1))
                            river_summary["routed_nets"].extend(rv_res["routed_nets"])
                if river_summary["routed_nets"]:
                    _invalidate_all_router_caches()
            except Exception as exc:
                stage_warnings.append(f"route_bus_river_bundle: {type(exc).__name__}: {exc}")

        for spec in net_specs:
            if spec["net"] in locked_coupled_nets or committed.get(spec["net"], {}).get("routed"):
                _release_escape_reservation(spec["net"])
                continue
            _route_with_adaptive_grid(spec)
    finally:
        for rids in list(escape_reservations.values()):
            for rid in rids:
                doc.lines.pop(rid, None)
        escape_reservations.clear()

    # Multi-round Pad-Escape Rip-Up & Reroute convergence loop (resolves fine-pitch QFP/QFN pad-front congestion)
    for _rip_round in range(6):
        failed_nets = [s["net"] for s in net_specs if s["net"] not in locked_coupled_nets and not committed.get(s["net"], {}).get("routed")]
        if not failed_nets:
            break
        progress = False
        for fn in failed_nets:
            f_res = committed.get(fn) or {}
            if f_res.get("routed"):
                continue
            _rip_up_committed_net(doc, patcher, f_res)
            # Focus rip-up strictly on the blocked pad endpoints (primarily `pair[1]`, the target pad that failed to connect!)
            failed_pairs_list = list(f_res.get("failed_pairs") or [])
            if failed_pairs_list:
                focus_pts = [pair[1] for pair in failed_pairs_list]
                # Include `pair[0]` only if `pair[0]` is itself close to a pad of `fn`
                for pair in failed_pairs_list:
                    if any(math.hypot(pair[0][0] - p.center_x, pair[0][1] - p.center_y) < 25.0 for p in doc.pads.values() if p.net_name == fn):
                        focus_pts.append(pair[0])
            else:
                focus_pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name == fn]
            fpads = [Point(pt[0], pt[1]).buffer(58.0) for pt in focus_pts]
            fcorrs = [LineString([p1, p2]).buffer(75.0) for p1, p2 in failed_pairs_list]
            pad_zone = unary_union(fpads) if fpads else Polygon()
            corr_zone = unary_union(fpads + fcorrs) if (fpads + fcorrs) else Polygon()

            # Prefer ripping nets whose traces/vias pass CLOSEST to the blocked pad endpoint!
            pad_blockers_scored: list[tuple[float, int, str]] = []
            corr_blockers: list[str] = []
            focus_sh = [Point(pt[0], pt[1]) for pt in focus_pts]
            for pn, pr in committed.items():
                if pn == fn or pn in locked_coupled_nets or not pr.get("segments"):
                    continue
                if spec_by_net[pn].get("is_power") or (mcu_pad_span_mil < 240.0 and spec_by_net[pn]["priority"] == 0):
                    continue
                segs_ls = [LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]) for s in pr["segments"]]
                vias_pts = [Point(v["x"], v["y"]).buffer(11.0) for v in (pr.get("vias") or [])]
                geoms_pn = segs_ls + vias_pts
                if not pad_zone.is_empty and any(g.intersects(pad_zone) for g in geoms_pn):
                    md = min(g.distance(fp) for g in geoms_pn for fp in focus_sh) if focus_sh else 99.0
                    pad_blockers_scored.append((md, -spec_by_net[pn]["priority"], pn))
                elif not corr_zone.is_empty and any(g.intersects(corr_zone) for g in geoms_pn):
                    corr_blockers.append(pn)

            pad_blockers_scored.sort(key=lambda t: (round(t[0], 1), t[1], len(committed[t[2]].get("segments") or [])))
            pad_blockers = [t[2] for t in pad_blockers_scored]
            corr_blockers.sort(key=lambda bn: (-spec_by_net[bn]["priority"], len(committed[bn].get("segments") or [])))
            rip_batch = (pad_blockers + [b for b in corr_blockers if b not in pad_blockers])[:5]
            if not rip_batch:
                continue

            for rb in rip_batch:
                _rip_up_committed_net(doc, patcher, committed[rb])
            # Guard ripped neighbors' fine-pitch pad fronts while `fn` routes so `fn` never seals `rb` shut (eliminates ping-pong!)
            rip_res_map = _build_fine_pitch_escape_reservations(doc, board_poly, {rb.strip().upper() for rb in rip_batch})
            try:
                f_spec = dict(spec_by_net[fn], force_fine_grid=True)
                r_main = _route_with_adaptive_grid(f_spec)
                all_back_ok = True
                for rb in rip_batch:
                    for rid in rip_res_map.pop(rb.strip().upper(), []):
                        doc.lines.pop(rid, None)
                    rb_spec = dict(spec_by_net[rb], force_fine_grid=True)
                    r_back = _route_with_adaptive_grid(rb_spec)
                    if not r_back["routed"]:
                        all_back_ok = False
            finally:
                for rids in list(rip_res_map.values()):
                    for rid in rids:
                        doc.lines.pop(rid, None)
            if r_main["routed"]:
                progress = True
                if all_back_ok:
                    ripup_count += 1
        if not progress:
            break

    # Release deferred power pad reservations and attach any remaining SMD 3V3 or GND pads via shortest-path plane-via Dijkstra!
    for rids_dp in list(deferred_pwr_res.values()):
        for rid_dp in rids_dp:
            doc.lines.pop(rid_dp, None)
    deferred_pwr_res.clear()
    _invalidate_all_router_caches()
    _tie_unconnected_power_pads()

    # Post-route Glossing: collapse residual A* staircase jogs & chamfer unobstructed 90° turns (protecting coupled diff pairs!)
    try:
        from .pcb_gloss_river import gloss_pcb_routes

        gloss_pcb_routes(
            doc,
            patcher,
            protected_nets=set(locked_coupled_nets) | {"GND", "3V3"},
            min_clearance_mil=6.3,
            ref_gnd_layer=inner_gnd_layer,
        )
    except Exception as exc:
        stage_warnings.append(f"gloss_pcb_routes: {type(exc).__name__}: {exc}")

    # Post-routing IPC-2152 3V3 widening pass (runs after all temporary escape sentinels are removed so open-space 3V3 segments widen to 15 mil!)
    v33_pad_pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name.strip().upper() == "3V3"]
    for ln_3v3 in list(doc.lines.values()):
        if ln_3v3.net_name.strip().upper() != "3V3" or ln_3v3.locked or ln_3v3.width >= 14.9:
            continue
        f_obs_3v = _build_foreign_obstacles(doc, {"3V3"}, ln_3v3.layer_id)
        ls_full = LineString([(ln_3v3.start_x, ln_3v3.start_y), (ln_3v3.end_x, ln_3v3.end_y)])
        clr_req = 15.0 / 2.0 + 6.4
        if f_obs_3v is None or f_obs_3v.is_empty or not ls_full.buffer(clr_req).intersects(f_obs_3v):
            patcher.delete_line(ln_3v3.id)
            doc.lines.pop(ln_3v3.id, None)
            commit_route_to_doc_and_patcher(
                doc,
                patcher,
                {
                    "segments": [
                        {
                            "net": "3V3",
                            "layer": ln_3v3.layer_id,
                            "start_x": ln_3v3.start_x,
                            "start_y": ln_3v3.start_y,
                            "end_x": ln_3v3.end_x,
                            "end_y": ln_3v3.end_y,
                            "width_mil": 15.0,
                        }
                    ],
                    "vias": [],
                },
            )
        elif ls_full.length > 26.0 and v33_pad_pts:
            # Split past fine-pitch pad tips (trying 21 -> 33 -> 43 mil) so pad exit keeps >= 6mil DRC clearance and open trunk widens to 15 mil!
            d_start = min(math.hypot(ln_3v3.start_x - px, ln_3v3.start_y - py) for px, py in v33_pad_pts)
            d_end = min(math.hypot(ln_3v3.end_x - px, ln_3v3.end_y - py) for px, py in v33_pad_pts)
            ax_s, ay_s, bx_s, by_s = (
                (ln_3v3.start_x, ln_3v3.start_y, ln_3v3.end_x, ln_3v3.end_y)
                if d_start <= d_end
                else (ln_3v3.end_x, ln_3v3.end_y, ln_3v3.start_x, ln_3v3.start_y)
            )
            slen = math.hypot(bx_s - ax_s, by_s - ay_s)
            for neck_keep in (21.0, 33.0, 43.0):
                if slen <= neck_keep + 5.0:
                    continue
                frac = neck_keep / slen
                mx_s = round(ax_s + (bx_s - ax_s) * frac, 3)
                my_s = round(ay_s + (by_s - ay_s) * frac, 3)
                ls_outer = LineString([(mx_s, my_s), (bx_s, by_s)])
                if f_obs_3v is None or f_obs_3v.is_empty or not ls_outer.buffer(clr_req).intersects(f_obs_3v):
                    patcher.delete_line(ln_3v3.id)
                    doc.lines.pop(ln_3v3.id, None)
                    commit_route_to_doc_and_patcher(
                        doc,
                        patcher,
                        {
                            "segments": [
                                {"net": "3V3", "layer": ln_3v3.layer_id, "start_x": ax_s, "start_y": ay_s, "end_x": mx_s, "end_y": my_s, "width_mil": ln_3v3.width},
                                {"net": "3V3", "layer": ln_3v3.layer_id, "start_x": mx_s, "start_y": my_s, "end_x": bx_s, "end_y": by_s, "width_mil": 15.0},
                            ],
                            "vias": [],
                        },
                    )
                    break

    # 6b. STAGE 2 GATE (Routing & Diff-Pair Physics Self-Healing Gate):
    #     Audit EVERY auto-discovered differential pair right after routing: fix any missing return GND vias (<= 54 mil),
    #     chamfer any unobstructed 90° bends on diff rails, and re-tune serpentine if skew > max_skew_mil!
    s2_repairs: list[str] = []
    s2_diff_before: dict[str, dict[str, Any]] = {}
    s2_diff_after: dict[str, dict[str, Any]] = {}
    for dp in ordered_diff_pairs:
        pk = f"{dp.pos_net}/{dp.neg_net}"
        try:
            dr0 = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            s2_diff_before[pk] = {
                "health_score": dr0.health_score,
                "zdiff_ohm": dr0.z_diff_ohm,
                "skew_mil": dr0.length_skew_mil,
                "missing_return_vias": sum(1 for d in dr0.defects if d.code == "MISSING_RETURN_VIA"),
                "sharp_corners": sum(1 for d in dr0.defects if d.code == "SHARP_CORNER_90"),
            }
            # Repair 1: Missing companion return GND vias within <= 55 mil
            ret_via_router = fine_router or ultra_fine_router or router
            for d_it in dr0.defects:
                if d_it.code == "MISSING_RETURN_VIA" and d_it.location_mil is not None:
                    rv = ret_via_router.place_companion_return_gnd_via(patcher, d_it.location_mil, max_dist_mil=54.0)
                    if rv is not None:
                        s2_repairs.append(f"{pk}: added return GND via @({rv['x']},{rv['y']}) dist={rv['distance_mil']}mil")
            # Repair 2: Unobstructed 90° corners on diff rails
            if s2_diff_before[pk]["sharp_corners"] > 0:
                ch_cnt = _chamfer_diff_sharp_corners_safe(doc, patcher, [dp.pos_net, dp.neg_net], chamfer_mil=7.5, min_clearance_mil=6.0)
                if ch_cnt > 0:
                    s2_repairs.append(f"{pk}: chamfered {ch_cnt} sharp 90° bend(s)")
            # Repair 3: Re-tune serpentine if skew exceeded max_skew_mil after chamfering
            dr_mid = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            if dr_mid.length_skew_mil > dp.max_skew_mil:
                st2 = tune_diff_pair_length_serpentine(
                    doc, patcher, dp.pos_net, dp.neg_net, max_skew_mil=dp.max_skew_mil, min_clearance_mil=6.0, pair_gap_mil=dp.spacing_mil
                )
                if st2.get("applied"):
                    s2_repairs.append(f"{pk}: serpentine retuned skew {st2['skew_before_mil']}->{st2['skew_after_mil']}mil")
            dr1 = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            s2_diff_after[pk] = {
                "health_score": dr1.health_score,
                "zdiff_ohm": dr1.z_diff_ohm,
                "skew_mil": dr1.length_skew_mil,
                "missing_return_vias": sum(1 for d in dr1.defects if d.code == "MISSING_RETURN_VIA"),
                "sharp_corners": sum(1 for d in dr1.defects if d.code == "SHARP_CORNER_90"),
            }
            # Refresh diff_pair_reports lengths & skew after Stage 2 repairs
            for rpt in diff_pair_reports:
                if rpt["pair"] == pk:
                    rpt["pos_length_mil"] = dr1.pos_length_mil
                    rpt["neg_length_mil"] = dr1.neg_length_mil
                    rpt["skew_mil"] = dr1.length_skew_mil
                    rpt["missing_return_vias"] = s2_diff_after[pk]["missing_return_vias"]
        except Exception as exc:
            stage_warnings.append(f"stage2_diff_pair_gate({pk}): {type(exc).__name__}: {exc}")

    stage2_gate = {
        "stage": "stage2_routing_diff_gate",
        "diff_before": s2_diff_before,
        "diff_after": s2_diff_after,
        "repairs_applied": s2_repairs,
        "passed": all(v.get("missing_return_vias", 0) == 0 and v.get("skew_mil", 999) <= 20.0 for v in s2_diff_after.values()),
    }

    # 7. Add Top (L1) & Bottom (L2) outer-layer GND copper pours (DevKitC U-shape: 0% in antenna bay, keepIsland=False!)
    #    plus collision-safe perimeter & antenna-edge SUTURE GND stitching vias tying L1 <-> L15 <-> L2 together!
    patcher.add_pour("GND", 1, plane_coords, name="TOP_GND_POUR", order=1, outline_inset_mil=18.0)
    patcher.add_pour("GND", 2, plane_coords, name="BOTTOM_GND_POUR", order=1, outline_inset_mil=18.0)

    stitch_vias_added = 0
    stitch_candidates: list[tuple[float, float]] = []
    # Antenna-edge ground fence just below PCB antenna keepout line + top-left/top-right corner grounding vias!
    if has_onboard_ant:
        fy = round(pour_top_y - 32.0, 1)
        for fx in range(int(ant_x0 + 40), int(ant_x1 - 30), 110):
            stitch_candidates.append((float(fx), fy))
        top_vy = round(board_h - 110.0, 1)
        stitch_candidates.extend(
            [
                (120.0, top_vy),
                (300.0, top_vy),
                (round(board_w - 300.0, 1), top_vy),
                (round(board_w - 120.0, 1), top_vy),
            ]
        )
    # Board perimeter GND shielding fence (left/right/bottom/top-wings)
    for py in range(180, int(pour_top_y) - 40, 220):
        stitch_candidates.append((42.0, float(py)))
        stitch_candidates.append((board_w - 42.0, float(py)))
    for px in range(220, int(board_w) - 180, 220):
        stitch_candidates.append((float(px), 42.0))

    if stitch_candidates:
        f_obs_stitch = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2, inner_gnd_layer, inner_pwr_layer)]
        all_pad_nogo = unary_union(
            [
                pad_to_geometry(p).buffer(11.0 + (15.0 if p.layer_id == 12 else 6.0))
                for p in doc.pads.values()
            ]
        ) if doc.pads else Polygon()
        slot_nogo = unary_union(
            [
                parse_complex_polygon(fl.path).buffer(25.0)
                for fl in doc.fills.values()
                if fl.layer_id == 12 and parse_complex_polygon(fl.path) is not None
            ]
        ) if any(fl.layer_id == 12 for fl in doc.fills.values()) else Polygon()
        pour_poly = parse_complex_polygon(
            next((p.path for p in doc.pours.values() if p.layer_id == 1 and p.net_name.upper() == "GND"), [])
        )
        pour_safe = pour_poly.buffer(-22.0) if (pour_poly is not None and not pour_poly.is_empty) else Polygon()

        for sx, sy in stitch_candidates:
            pt = Point(sx, sy)
            if pour_safe.is_empty or not pour_safe.contains(pt):
                continue
            if antenna_keepout_poly is not None and pt.buffer(24.0).intersects(antenna_keepout_poly):
                continue
            if not all_pad_nogo.is_empty and pt.intersects(all_pad_nogo):
                continue
            if not slot_nogo.is_empty and pt.intersects(slot_nogo):
                continue
            vdisc = pt.buffer(11.0 + 9.0)
            if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_stitch):
                continue
            if any(math.hypot(sx - ev.center_x, sy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                continue
            patcher.add_via(sx, sy, net_name="GND", hole_diameter=12.0, via_diameter=22.0, via_type="SUTURE")
            stitch_vias_added += 1

    # 7b. Online Silkscreen Collision-Avoidance Placement (after ALL pads, traces & vias are final!)
    silkscreen_res = auto_place_clean_silkscreen(doc, patcher, board_margin_mil=10.0, pad_margin_mil=4.0, label_gap_mil=9.0)

    # Re-check any remaining orphaned GND pads after all routing
    rem_gnd_orphans = _find_orphaned_gnd_pads(doc, inner_gnd_layer)
    route_elapsed_s = round(time.perf_counter() - t0, 3)

    ordered_routes = [committed[s["net"]] for s in net_specs if s["net"] in committed]
    routed_nets = sum(1 for r in ordered_routes if r["routed"])
    total_nets = len(ordered_routes)

    # Write patched PCB into clean final project directory & polish any residual silk-on-via overlaps!
    if out_proj_dir.exists():
        shutil.rmtree(out_proj_dir)
    out_epcb2 = patcher.write_to_project(out_proj_dir)
    try:
        from .visual_review import _refine_pcb_silkscreen_aesthetics

        _refine_pcb_silkscreen_aesthetics(out_epcb2)
        doc = parse_epcb2(out_epcb2)
    except Exception as exc:
        stage_warnings.append(f"refine_pcb_silkscreen_aesthetics: {type(exc).__name__}: {exc}")

    return {
        "stage_warnings": stage_warnings,
        "output_epcb2": str(out_epcb2),
        "board_size_mm": (round(board_w * 0.0254, 1), round(board_h * 0.0254, 1)),
        "board_size_mil": (board_w, board_h),
        "inner_gnd_layer": inner_gnd_layer,
        "inner_pwr_layer": inner_pwr_layer,
        "gnd_plane_vias": gnd_attach["connected"],
        "v33_plane_vias": v33_attach["connected"],
        "outer_gnd_pours_added": 2,
        "stitching_vias_added": stitch_vias_added,
        "diff_pairs": diff_pair_reports,
        "constraints": constraints.to_summary_dict(),
        "silkscreen": silkscreen_res,
        "stage1_gate": stage1_gate,
        "stage2_gate": stage2_gate,
        "gnd_unconnected": gnd_attach["unconnected"],
        "v33_unconnected": v33_attach["unconnected"],
        "remaining_gnd_orphans": len(rem_gnd_orphans),
        "nets_routed": routed_nets,
        "nets_total": total_nets,
        "routability_pct": round(100.0 * routed_nets / max(total_nets, 1), 1),
        "unrouted_nets": [r["net"] for r in ordered_routes if not r["routed"]],
        "ripup_reroute_resolved": ripup_count,
        "total_segments": sum(len(r["segments"]) for r in ordered_routes),
        "total_transition_vias": sum(len(r["vias"]) for r in ordered_routes),
        "routing_time_s": route_elapsed_s,
        "routes": ordered_routes,
        "placed_coords": placed_coords,
        "doc_after": doc,
        "router": router,
    }
