"""Communication Interface Expansion, Inline ESD/TVS Insertion & Approved Quick Surgery Engine.

Completes the official 《AI 辅助工程改版》 "扩展接口" (Interface Expansion) & EMC protection pillar:
1. `insert_esd_tvs`: Inline insertion of verified LCSC ESD arrays (`USBLC6-2SC6 C7519`, `SRV05-4 C85364`,
   `SM712 C129269`) strictly BETWEEN connector pads and IC pads (zero T-stub), verified by `check_esd_tvs_routing_order == 0`;
2. `expand_bus_interface`: Standard `RS485` (`SIT3088E` + `120Ω` + `SM712` + `HDR_3P`) or `CAN` (`TJA1050T` + `120Ω` + `HDR_3P`)
   bus synthesis on SCH + PCB, automatically routed as a coupled `120Ω` differential pair via `BoardConstraintSet` + `route_diff_pair_coupled`;
3. Approved quick surgeries: `swap_net_pair` (`UART TX-TX` / `USB D+/D-` polarity swap on SCH + PCB + reroute)
   and `ferrite_bead_to_0ohm` (`AGND/DGND` ferrite bead -> JLCPCB Basic Part `0Ω` jumper clearing `SPLIT_GROUND_FERRITE_BEAD`).
"""

from __future__ import annotations

import csv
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
from ..eprj3.geometry import is_ground_net_name, pad_to_geometry
from ..eprj3.parser import PcbDocument, SafeEpcb2Patcher, parse_epcb2
from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2
from .constraints import extract_board_constraints
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
)
from .pi_emc import check_esd_tvs_routing_order
from .preflight import _match_pad_to_comp, run_preflight_audit


_ESD_CATALOG: dict[str, dict[str, Any]] = {
    "USBLC6-2SC6": {
        "mpn": "USBLC6-2SC6", "lcsc_id": "C7519", "package": "SOT-23-6",
        "part_class": "Basic Part", "io_pairs": [("1", "6"), ("3", "4")], "gnd_pin": "2", "vbus_pin": "5",
    },
    "SRV05-4": {
        "mpn": "SRV05-4", "lcsc_id": "C85364", "package": "SOT-23-6",
        "part_class": "Basic Part", "io_pairs": [("1", "1"), ("3", "3")], "gnd_pin": "2", "vbus_pin": "5",
    },
    "SM712": {
        "mpn": "SM712-02HTG", "lcsc_id": "C129269", "package": "SOT-23-3",
        "part_class": "Basic Part", "io_pairs": [("1", "1"), ("2", "2")], "gnd_pin": "3", "vbus_pin": "",
    },
}

_ZERO_OHM_BASIC: dict[str, tuple[str, str]] = {
    "0402": ("C17168", "0402WGF0000TCE"),
    "0603": ("C21189", "0603WAF0000T5E"),
    "0805": ("C17477", "0805W8F0000T5E"),
}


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


def _next_des(doc: PcbDocument, prefix: str, alloc: set[str]) -> str:
    used = {(c.designator or "").strip().upper() for c in doc.components.values()} | alloc
    n = 1
    while f"{prefix}{n}".upper() in used:
        n += 1
    d = f"{prefix}{n}"
    alloc.add(d.upper())
    return d


def plan_interface_expansion(
    project_path: str | Path,
    *,
    actions: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Strictly read-only planner for interface ESD insertion, RS485/CAN expansion, and approved interface surgeries."""
    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    cset = extract_board_constraints(doc)
    pf = run_preflight_audit(doc)

    suggested: list[dict[str, Any]] = list(actions or [])
    if not suggested:
        # Auto-suggest fixes from preflight findings & exposed USB/CAN connectors
        for f in pf.findings:
            if f.code in ("GROUND_SPLIT_FERRITE_BEAD_TRAP", "SPLIT_GROUND_FERRITE_BEAD") and f.designators:
                suggested.append({"type": "ferrite_bead_to_0ohm", "designator": f.designators[0], "reason": f.message})
            elif f.code in ("USB_POLARITY_SWAP", "UART_TX_TX_CONFLICT") and f.designators:
                suggested.append({"type": "swap_net_pair", "designator": f.designators[0], "reason": f.message})
        if cset.diff_pairs:
            dp0 = cset.diff_pairs[0]
            suggested.append(
                {
                    "type": "insert_esd_tvs",
                    "protected_nets": [dp0.pos_net, dp0.neg_net],
                    "tvs_part": "USBLC6-2SC6" if "USB" in dp0.pos_net.upper() else "SM712",
                    "reason": f"为高速差分接口 {dp0.pos_net}/{dp0.neg_net} 内联补齐低电容 ESD/TVS 静电防护",
                }
            )

    plan_hash = hashlib.sha256(json.dumps(suggested, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()[:12]
    return {
        "ok": True,
        "status": "PLAN_READY",
        "applied": False,
        "plan_hash": plan_hash,
        "detected_diff_pairs": [d.to_dict() for d in cset.diff_pairs],
        "planned_actions": suggested,
    }


def execute_interface_expansion(
    project_path: str | Path,
    output_dir: str | Path = "output/interface_expansion",
    *,
    actions: list[dict[str, Any]],
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated executor for inline ESD/TVS insertion, RS485/CAN bus expansion,
    and approved `swap_net_pair` / `ferrite_bead_to_0ohm` surgeries."""
    plan_res = plan_interface_expansion(project_path, actions=actions)
    if confirmed is not True:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "plan_hash": plan_res["plan_hash"],
            "message": f"已完成 {len(actions)} 项接口扩展/防护/手术规划（只读预演，未改文件），确认后请传入 confirmed=True 执行。",
            "planned_actions": actions,
        }

    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    proj_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    esch_files = sorted(proj_root.rglob("*.esch2"))
    sch_patcher: SafeEschPatcher | None = None
    if esch_files:
        try:
            sch_patcher = SafeEschPatcher(parse_esch2(esch_files[0]))
        except Exception:
            sch_patcher = None

    bpoly = _board_bounds_polygon(doc)
    cu_lids = doc.copper_layer_ids()
    inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
    alloc_des: set[str] = set()
    added_bom: list[dict[str, str]] = []
    action_logs: list[dict[str, Any]] = []

    def _ground_new_pad(pad_xy: tuple[float, float]) -> None:
        if inner_gnd is None:
            return
        f_obs = _build_foreign_obstacles(doc, {"GND"}, 1)
        f_obs_all = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2)]
        for dist in (42.0, 54.0, 68.0, 84.0):
            for deg in (270, 90, 180, 0, 225, 315, 135, 45):
                vx = round(pad_xy[0] + dist * math.cos(math.radians(deg)), 2)
                vy = round(pad_xy[1] + dist * math.sin(math.radians(deg)), 2)
                pt = Point(vx, vy)
                if bpoly is not None and not bpoly.buffer(-26.0).contains(pt):
                    continue
                if any(pad_to_geometry(op).buffer(21.0).contains(pt) for op in doc.pads.values()):
                    continue
                if f_obs is not None and not f_obs.is_empty and LineString([pad_xy, (vx, vy)]).buffer(14.0).intersects(f_obs):
                    continue
                if any(o is not None and not o.is_empty and pt.buffer(20.0).intersects(o) for o in f_obs_all):
                    continue
                if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                    continue
                commit_route_to_doc_and_patcher(
                    doc,
                    patcher,
                    {
                        "segments": [{"net": "GND", "layer": 1, "start_x": pad_xy[0], "start_y": pad_xy[1], "end_x": vx, "end_y": vy, "width_mil": 10.0}],
                        "vias": [{"net": "GND", "x": vx, "y": vy, "hole_mil": 12.0, "diameter_mil": 22.0}],
                    },
                )
                return

    for act in actions:
        atype = str(act.get("type") or "").strip().lower()

        # ------------------------------------------------------------------
        # Action 1: Inline ESD/TVS Insertion (strict Connector -> TVS -> IC!)
        # ------------------------------------------------------------------
        if atype == "insert_esd_tvs":
            tvs_key = str(act.get("tvs_part") or "USBLC6-2SC6").strip().upper()
            tvs_spec = _ESD_CATALOG.get(tvs_key) or _ESD_CATALOG["USBLC6-2SC6"]
            prot_nets = [str(n).strip() for n in (act.get("protected_nets") or []) if str(n).strip()]
            if not prot_nets:
                cs = extract_board_constraints(doc)
                if cs.diff_pairs:
                    prot_nets = [cs.diff_pairs[0].pos_net, cs.diff_pairs[0].neg_net]
            if len(prot_nets) < 1:
                action_logs.append({"type": atype, "ok": False, "error": "未指定或未发现待保护接口网络"})
                continue

            # Find connector & IC endpoints of protected nets
            pad_to_comp = _match_pad_to_comp(doc)
            conn_pads: list[Any] = []
            ic_pads: list[Any] = []
            conn_des_hint = str(act.get("connector") or "").strip().upper()
            for pn in prot_nets[:2]:
                npads = [p for p in doc.pads.values() if p.net_name.strip().upper() == pn.upper()]
                if len(npads) < 2:
                    continue
                # Pick connector pad vs IC pad
                def _is_conn(pad_obj: Any) -> bool:
                    cid = pad_to_comp.get(pad_obj.id, "")
                    c = doc.components.get(cid)
                    if c is None:
                        return False
                    du = (c.designator or "").upper()
                    if conn_des_hint and du == conn_des_hint:
                        return True
                    return du.startswith(("USB", "J", "CON", "CN", "P", "HDMI"))

                c_ps = [p for p in npads if _is_conn(p)]
                i_ps = [p for p in npads if p not in c_ps]
                if not c_ps:
                    c_ps, i_ps = [npads[0]], npads[1:]
                if c_ps and i_ps:
                    conn_pads.append(c_ps[0])
                    ic_pads.append(i_ps[0])

            if not conn_pads or not ic_pads:
                action_logs.append({"type": atype, "ok": False, "error": f"网络 {prot_nets} 缺少完整连接器-芯片两端焊盘"})
                continue

            # Place TVS strictly INLINE at ~30% of the way from connector toward IC (zero T-stub!)
            cx_c = sum(p.center_x for p in conn_pads) / len(conn_pads)
            cy_c = sum(p.center_y for p in conn_pads) / len(conn_pads)
            cx_i = sum(p.center_x for p in ic_pads) / len(ic_pads)
            cy_i = sum(p.center_y for p in ic_pads) / len(ic_pads)
            tx = round(cx_c + 0.30 * (cx_i - cx_c), 1)
            ty = round(cy_c + 0.30 * (cy_i - cy_c), 1)

            # Rip up existing direct tracks on protected_nets so signals flow strictly Connector -> TVS -> IC!
            prot_upper = {n.upper() for n in prot_nets[:2]}
            for lid, ln in list(doc.lines.items()):
                if ln.net_name.strip().upper() in prot_upper:
                    patcher.delete_line(lid)
                    doc.lines.pop(lid, None)

            tvs_des = _next_des(doc, "D", alloc_des)
            tvs_pin_nets: dict[str, str] = {}
            tvs_sch_pins: list[dict[str, str]] = []
            if tvs_spec["gnd_pin"]:
                tvs_pin_nets[tvs_spec["gnd_pin"]] = "GND"
                tvs_sch_pins.append({"num": tvs_spec["gnd_pin"], "name": "GND", "net": "GND", "side": "left"})
            if tvs_spec["vbus_pin"]:
                vbus_net = next((p.net_name for p in doc.pads.values() if p.net_name.upper() in ("5V", "VBUS", "3V3")), "5V")
                tvs_pin_nets[tvs_spec["vbus_pin"]] = vbus_net
                tvs_sch_pins.append({"num": tvs_spec["vbus_pin"], "name": "VBUS", "net": vbus_net, "side": "right"})

            for idx_n, pn in enumerate(prot_nets[:2]):
                p_in, p_out = tvs_spec["io_pairs"][idx_n]
                tvs_pin_nets[p_in] = pn
                tvs_pin_nets[p_out] = pn
                tvs_sch_pins.append({"num": p_in, "name": f"IO{idx_n+1}_IN", "net": pn, "side": "left"})
                if p_out != p_in:
                    tvs_sch_pins.append({"num": p_out, "name": f"IO{idx_n+1}_OUT", "net": pn, "side": "right"})

            # Ensure clearance from existing pads around (tx, ty)
            other_u = unary_union([pad_to_geometry(p) for p in doc.pads.values()]) if doc.pads else Polygon()
            if not other_u.is_empty and Point(tx, ty).buffer(75.0).intersects(other_u):
                for frac in (0.35, 0.25, 0.42, 0.20, 0.50):
                    cand_x = round(cx_c + frac * (cx_i - cx_c), 1)
                    cand_y = round(cy_c + frac * (cy_i - cy_c), 1)
                    if not Point(cand_x, cand_y).buffer(70.0).intersects(other_u):
                        tx, ty = cand_x, cand_y
                        break

            # Orient SOT-23-6 TVS inline with connector -> IC flow so IO_IN faces connector and IO_OUT faces IC!
            tvs_angle = 0.0
            if abs(cx_i - cx_c) >= abs(cy_i - cy_c):
                tvs_angle = 90.0 if cx_i < cx_c else 270.0
            elif cy_i < cy_c:
                tvs_angle = 180.0

            tvs_pcb = patcher.add_ic_component_pcb(
                designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                x=tx, y=ty, pin_nets=tvs_pin_nets, angle=tvs_angle,
            )
            if sch_patcher is not None:
                sch_patcher.add_ic_component(
                    designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                    lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                    x=400.0, y=500.0, pin_defs=tvs_sch_pins,
                    unique_id=tvs_pcb["unique_id"],
                )
            added_bom.append({"designator": tvs_des, "value": tvs_spec["mpn"], "package": tvs_spec["package"], "lcsc_id": tvs_spec["lcsc_id"], "part_class": tvs_spec["part_class"], "mpn": tvs_spec["mpn"]})

            # Ground TVS GND pad
            gnd_pad = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == tvs_spec["gnd_pin"]), None)
            if gnd_pad is not None:
                _ground_new_pad((gnd_pad.center_x, gnd_pad.center_y))

            # Route strictly INLINE: Connector -> TVS_in -> TVS_out -> IC (ZERO T-branch stub, strict 7.5 mil clearance!)
            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            routed_ok = True
            for idx_n, pn in enumerate(prot_nets[:2]):
                cp = conn_pads[idx_n]
                ip = ic_pads[idx_n]
                p_in_num, p_out_num = tvs_spec["io_pairs"][idx_n]
                tvs_in = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == p_in_num), None)
                tvs_out = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == p_out_num), None)
                if tvs_in is None or tvs_out is None:
                    routed_ok = False
                    continue
                if math.hypot(cp.center_x - tvs_out.center_x, cp.center_y - tvs_out.center_y) < math.hypot(cp.center_x - tvs_in.center_x, cp.center_y - tvs_in.center_y):
                    tvs_in, tvs_out = tvs_out, tvs_in
                r1 = router.route_two_points(pn, (cp.center_x, cp.center_y), 1, (tvs_in.center_x, tvs_in.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                if r1["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, r1)
                else:
                    routed_ok = False
                if tvs_out.id != tvs_in.id:
                    bridge = LineString([(tvs_in.center_x, tvs_in.center_y), (tvs_out.center_x, tvs_out.center_y)])
                    f_obs_pn = _build_foreign_obstacles(doc, {pn}, 1)
                    if f_obs_pn is None or f_obs_pn.is_empty or not bridge.buffer(3.75 + 7.0).intersects(f_obs_pn):
                        commit_route_to_doc_and_patcher(doc, patcher, {"segments": [{"net": pn, "layer": 1, "start_x": tvs_in.center_x, "start_y": tvs_in.center_y, "end_x": tvs_out.center_x, "end_y": tvs_out.center_y, "width_mil": 7.5}], "vias": []})
                    else:
                        rb = router.route_two_points(pn, (tvs_in.center_x, tvs_in.center_y), 1, (tvs_out.center_x, tvs_out.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                        if rb["routed"]:
                            commit_route_to_doc_and_patcher(doc, patcher, rb)
                r2 = router.route_two_points(pn, (tvs_out.center_x, tvs_out.center_y), 1, (ip.center_x, ip.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                if r2["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, r2)
                else:
                    routed_ok = False
            action_logs.append({"type": atype, "ok": routed_ok, "tvs_designator": tvs_des, "tvs_part": tvs_spec["mpn"], "protected_nets": prot_nets[:2]})

        # ------------------------------------------------------------------
        # Action 2: Standard Bus Interface Expansion (RS485 / CAN, 120Ω coupled diff pair!)
        # ------------------------------------------------------------------
        elif atype == "expand_bus_interface":
            bus = str(act.get("bus") or "CAN").strip().upper()
            tx_net = str(act.get("tx_net") or ("CAN_TX" if bus == "CAN" else "UART_TX")).strip()
            rx_net = str(act.get("rx_net") or ("CAN_RX" if bus == "CAN" else "UART_RX")).strip()
            pwr_net = next((p.net_name for p in doc.pads.values() if p.net_name.upper() in ("5V", "3V3", "+5V", "+3V3")), "3V3")

            if bus == "RS485":
                ic_mpn, ic_lcsc, p_pos, p_neg = "SIT3088E", "C131144", "RS485_A", "RS485_B"
                ic_pins = {"1": rx_net, "2": "GND", "3": "GND", "4": tx_net, "5": "GND", "6": p_pos, "7": p_neg, "8": pwr_net}
                ic_sch_pins = [
                    {"num": "1", "name": "RO", "net": rx_net, "side": "left"},
                    {"num": "2", "name": "RE", "net": "GND", "side": "left"},
                    {"num": "3", "name": "DE", "net": "GND", "side": "left"},
                    {"num": "4", "name": "DI", "net": tx_net, "side": "left"},
                    {"num": "5", "name": "GND", "net": "GND", "side": "right"},
                    {"num": "6", "name": "A", "net": p_pos, "side": "right"},
                    {"num": "7", "name": "B", "net": p_neg, "side": "right"},
                    {"num": "8", "name": "VCC", "net": pwr_net, "side": "right"},
                ]
            else:
                ic_mpn, ic_lcsc, p_pos, p_neg = "TJA1050T", "C36654", "CAN_H", "CAN_L"
                ic_pins = {"1": tx_net, "2": "GND", "3": pwr_net, "4": rx_net, "5": "", "6": p_neg, "7": p_pos, "8": "GND"}
                ic_sch_pins = [
                    {"num": "1", "name": "TXD", "net": tx_net, "side": "left"},
                    {"num": "2", "name": "GND", "net": "GND", "side": "left"},
                    {"num": "3", "name": "VCC", "net": pwr_net, "side": "left"},
                    {"num": "4", "name": "RXD", "net": rx_net, "side": "left"},
                    {"num": "5", "name": "VREF", "net": "", "side": "right"},
                    {"num": "6", "name": "CANL", "net": p_neg, "side": "right"},
                    {"num": "7", "name": "CANH", "net": p_pos, "side": "right"},
                    {"num": "8", "name": "S", "net": "GND", "side": "right"},
                ]

            # Find clear placement zone for transceiver + 120Ω termination + 3P bus terminal
            bx, by = patcher.find_free_placement(clearance_radius_mil=160.0)
            b_bounds = bpoly.bounds if (bpoly is not None and not bpoly.is_empty) else (0.0, 0.0, 1200.0, 800.0)
            term_x = min(b_bounds[2] - 160.0, bx + 360.0)
            if abs(term_x - bx) < 220.0:
                bx = max(b_bounds[0] + 180.0, term_x - 360.0)
            term_y = by

            ic_des = _next_des(doc, "U", alloc_des)
            ic_pcb = patcher.add_ic_component_pcb(ic_des, ic_mpn, "SOIC-8", ic_lcsc, ic_mpn, bx, by, ic_pins)
            if sch_patcher is not None:
                sch_patcher.add_ic_component(ic_des, ic_mpn, "SOIC-8", ic_lcsc, ic_mpn, 700.0, 620.0, ic_sch_pins, unique_id=ic_pcb["unique_id"], footprint_uuid=ic_pcb["footprint_uuid"])
            added_bom.append({"designator": ic_des, "value": ic_mpn, "package": "SOIC-8", "lcsc_id": ic_lcsc, "part_class": "Basic Part", "mpn": ic_mpn})

            # Decoupling cap 100nF beside transceiver
            cap_des = _next_des(doc, "C", alloc_des)
            cap_pcb = patcher.add_passive_component_pcb(cap_des, "100nF 50V", "0603", "C14663", "CL10B104KB8NNNC", bx - 150.0, by, pwr_net, "GND", voltage_rating="50V", angle=90.0)
            if sch_patcher is not None:
                sch_patcher.add_passive_component(cap_des, "100nF 50V", "0603", "C14663", "CL10B104KB8NNNC", 600.0, 620.0, pwr_net, "GND", role="capacitor", voltage_rating="50V", unique_id=cap_pcb["unique_id"], footprint_uuid=cap_pcb["footprint_uuid"])
            added_bom.append({"designator": cap_des, "value": "100nF 50V", "package": "0603", "lcsc_id": "C14663", "part_class": "Basic Part", "mpn": "CL10B104KB8NNNC"})

            # 120Ω termination resistor right beside bus connector
            rt_des = _next_des(doc, "R", alloc_des)
            rt_pcb = patcher.add_passive_component_pcb(rt_des, "120R", "0603", "C22787", "0603WAF1200T5E", term_x - 125.0, term_y + 120.0, p_pos, p_neg, angle=0.0)
            if sch_patcher is not None:
                sch_patcher.add_passive_component(rt_des, "120R", "0603", "C22787", "0603WAF1200T5E", 820.0, 620.0, p_pos, p_neg, role="resistor", unique_id=rt_pcb["unique_id"], footprint_uuid=rt_pcb["footprint_uuid"])
            added_bom.append({"designator": rt_des, "value": "120R", "package": "0603", "lcsc_id": "C22787", "part_class": "Basic Part", "mpn": "0603WAF1200T5E"})

            # 3-pin bus terminal connector
            j_des = _next_des(doc, "J", alloc_des)
            j_pcb = patcher.add_ic_component_pcb(j_des, f"{bus}_BUS", "HDR_3P", "C124376", f"{bus}_3P", term_x, term_y, {"1": p_pos, "2": p_neg, "3": "GND"}, angle=90.0)
            if sch_patcher is not None:
                sch_patcher.add_ic_component(
                    j_des, f"{bus}_BUS", "HDR_3P", "C124376", f"{bus}_3P", 920.0, 620.0,
                    [{"num": "1", "name": p_pos, "net": p_pos, "side": "left"}, {"num": "2", "name": p_neg, "net": p_neg, "side": "left"}, {"num": "3", "name": "GND", "net": "GND", "side": "left"}],
                    unique_id=j_pcb["unique_id"], footprint_uuid=j_pcb["footprint_uuid"],
                )
            added_bom.append({"designator": j_des, "value": f"{bus}_BUS", "package": "HDR_3P", "lcsc_id": "C124376", "part_class": "Extended Part", "mpn": f"{bus}_3P"})

            # Ground new GND pads
            for p in list(doc.pads.values()):
                if is_ground_net_name(p.net_name) and any(p.id.startswith(cid) for cid in (ic_pcb["component_id"], cap_pcb["component_id"])):
                    _ground_new_pad((p.center_x, p.center_y))

            # Use SHARED BoardConstraintSet to auto-discover CAN_H/CAN_L or RS485_A/RS485_B (120Ω) & route coupled!
            cset_bus = extract_board_constraints(doc)
            dp_bus = next((d for d in cset_bus.diff_pairs if {d.pos_net, d.neg_net} == {p_pos, p_neg}), None)
            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            dp_routed: dict[str, Any] = {"routed": False}
            if dp_bus is not None:
                dp_routed = router.route_diff_pair_coupled(
                    dp_bus.pos_net, dp_bus.neg_net, patcher,
                    target_zdiff_ohm=dp_bus.target_zdiff_ohm, desired_gap_mil=dp_bus.spacing_mil,
                    freq_ghz=dp_bus.freq_ghz, layer_id=1, max_skew_mil=20.0, allow_serpentine=True,
                )
            if not dp_routed.get("routed"):
                r_p = router.route_net_steiner(p_pos, patcher, trace_width_mil=7.5, high_speed=True)
                r_n = router.route_net_steiner(p_neg, patcher, trace_width_mil=7.5, high_speed=True)
                dp_routed = {"routed": r_p["routed"] and r_n["routed"], "fallback_steiner": True}
            # Route remaining bus logic/power nets if multi-pad
            for logic_n in (tx_net, rx_net, pwr_net):
                if len([p for p in doc.pads.values() if p.net_name == logic_n]) >= 2:
                    router.route_net_steiner(logic_n, patcher, trace_width_mil=10.0 if logic_n == pwr_net else 8.0)

            action_logs.append(
                {
                    "type": atype,
                    "bus": bus,
                    "ok": bool(dp_routed.get("routed")),
                    "transceiver": ic_des,
                    "termination_res": rt_des,
                    "connector": j_des,
                    "constraint_discovered_zdiff_ohm": dp_bus.target_zdiff_ohm if dp_bus else None,
                    "coupled_diff_result": {k: v for k, v in dp_routed.items() if k not in ("pos_result", "neg_result")},
                }
            )

        # ------------------------------------------------------------------
        # Action 3: Approved Net-Pair Swap (UART TX-TX or USB D+/D- polarity fix)
        # ------------------------------------------------------------------
        elif atype == "swap_net_pair":
            des_t = str(act.get("designator") or "").strip().upper()
            pin_a = str(act.get("pin_a") or "").strip()
            pin_b = str(act.get("pin_b") or "").strip()
            comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des_t), None)
            if comp is None or not pin_a or not pin_b:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到器件 {des_t} 或引脚 {pin_a}/{pin_b}"})
                continue
            pad_to_comp = _match_pad_to_comp(doc)
            pad_a = next((p for p in doc.pads.values() if (p.id.startswith(comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_a), None)
            pad_b = next((p for p in doc.pads.values() if (p.id.startswith(comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_b), None)
            if pad_a is None or pad_b is None:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到 {des_t} 引脚焊盘 {pin_a}/{pin_b}"})
                continue
            net_a, net_b = pad_a.net_name, pad_b.net_name
            # Rip up stale copper on both swapped nets
            for lid, ln in list(doc.lines.items()):
                if ln.net_name in (net_a, net_b):
                    patcher.delete_line(lid)
                    doc.lines.pop(lid, None)
            eid_a = pad_a.id if ("PAD", pad_a.id) in doc.compacted_records else ""
            eid_b = pad_b.id if ("PAD", pad_b.id) in doc.compacted_records else ""
            patcher.update_pad_net(comp.id, pin_a, pad_eid=eid_a, new_net=net_b)
            patcher.update_pad_net(comp.id, pin_b, pad_eid=eid_b, new_net=net_a)
            if sch_patcher is not None:
                try:
                    sch_patcher.remap_pin_net(comp.designator or des_t, pin_a, net_a, net_b)
                    sch_patcher.remap_pin_net(comp.designator or des_t, pin_b, net_b, net_a)
                except Exception:
                    pass
            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            ra = router.route_net_steiner(net_a, patcher, trace_width_mil=8.0, high_speed=True)
            rb = router.route_net_steiner(net_b, patcher, trace_width_mil=8.0, high_speed=True)
            action_logs.append({"type": atype, "ok": ra["routed"] and rb["routed"], "designator": comp.designator, "swapped": [f"{pin_a}:{net_a}->{net_b}", f"{pin_b}:{net_b}->{net_a}"]})

        # ------------------------------------------------------------------
        # Action 4: Approved Ferrite Bead -> 0Ω Basic Part Jumper (clears SPLIT_GROUND_FERRITE_BEAD!)
        # ------------------------------------------------------------------
        elif atype == "ferrite_bead_to_0ohm":
            des_fb = str(act.get("designator") or "").strip().upper()
            comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des_fb), None)
            if comp is None:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到磁珠器件 {des_fb}"})
                continue
            pkg_txt = str(comp.attrs.get("Supplier Footprint") or comp.attrs.get("Footprint") or "0603").upper()
            pkg_code = next((k for k in ("0402", "0603", "0805") if k in pkg_txt), "0603")
            z_lcsc, z_mpn = _ZERO_OHM_BASIC[pkg_code]
            updates = {
                "Value": "0R",
                "Name": "0R",
                "Supplier Part": z_lcsc,
                "Manufacturer Part": z_mpn,
                "JLCPCB Part Class": "Basic Part",
                "Description": "0Ω Star-Ground Bridge Resistor (Replaced Ferrite Bead)",
            }
            patcher.update_component_attrs(comp, updates)
            if sch_patcher is not None:
                try:
                    sch_patcher.update_component_attrs(comp.designator or des_fb, updates)
                except Exception:
                    pass
            added_bom.append({"designator": comp.designator or des_fb, "value": "0R", "package": pkg_code, "lcsc_id": z_lcsc, "part_class": "Basic Part", "mpn": z_mpn})
            action_logs.append({"type": atype, "ok": True, "designator": comp.designator or des_fb, "new_lcsc": z_lcsc, "new_value": "0R", "package": pkg_code})

    silk_res = auto_place_clean_silkscreen(doc, patcher)

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj = out_root / "patched_project"
    if patched_proj.exists():
        shutil.rmtree(patched_proj)
    out_epcb2 = patcher.write_to_project(patched_proj, sch_patchers=sch_patcher)
    out_eprj3 = next(patched_proj.glob("*.eprj3"), None)
    out_esch2 = next(patched_proj.rglob("*.esch2"), None)
    from .cross_pkg_upgrade import _sanitize_v3_schema_files

    _sanitize_v3_schema_files(out_esch2 or Path("__none__"), out_epcb2)

    validation: dict[str, Any] = {"format_ok": False, "sch_format_errors": 0, "pcb_format_errors": 0, "drc_ran": False, "drc_passed": False, "drc_clearance": 0, "drc_total": 0}
    if validate_erc_drc and detect_lceda_executable() is not None:
        cli = LcedaCli()
        fv_pcb = cli.format_validate(out_epcb2)
        fv_sch = cli.format_validate(out_esch2) if out_esch2 else None
        validation["pcb_format_errors"] = fv_pcb.error_count
        validation["sch_format_errors"] = fv_sch.error_count if fv_sch else 0
        validation["format_ok"] = fv_pcb.ok and (fv_sch.ok if fv_sch else True)
        if fv_pcb.ok and out_eprj3 is not None:
            drc = cli.run_native_drc(out_eprj3, headless=True, rebuild_copper=True, save_after_rebuild=True)
            validation.update({"drc_ran": drc.ran, "drc_passed": drc.passed, "drc_clearance": drc.clearance_error_count, "drc_total": drc.total_leaf_errors})

    final_doc = parse_epcb2(out_epcb2)
    esd_issues = check_esd_tvs_routing_order(final_doc, _match_pad_to_comp(final_doc))
    pf_after = run_preflight_audit(final_doc)

    bom_path = out_root / "bom_jlcpcb_smt.csv"
    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "JLCPCB Part Class", "Manufacturer Part"])
        for r in added_bom:
            w.writerow([r["value"], r["designator"], r["package"], r["lcsc_id"], r["part_class"], r["mpn"]])

    eco_path = out_root / "ECO.md"
    eco_path.write_text(
        "# 接口扩展与防护工程变更单 (ECO)\n\n"
        + "\n".join(f"- `{a.get('type')}`: `{json.dumps(a, ensure_ascii=False)}`" for a in action_logs)
        + f"\n\n- ESD 顺序检查问题数: `{len(esd_issues)}` | `format_ok={validation['format_ok']}` | `drc_clearance={validation['drc_clearance']}`\n",
        encoding="utf-8",
    )

    rep_path = out_root / "report_interface_expansion.html"
    rep_path.write_text(
        f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>Interface Expansion Report</title></head>"
        f"<body style='font-family:sans-serif;background:#0f172a;color:#e2e8f0;padding:24px'>"
        f"<h1>RF-Pilot 接口扩展与 ESD 防护报告</h1>"
        f"<pre>{html.escape(json.dumps({'actions': action_logs, 'esd_order_issues': len(esd_issues), 'validation': validation}, indent=2, ensure_ascii=False))}</pre>"
        f"</body></html>",
        encoding="utf-8",
    )

    return {
        "ok": all(a.get("ok") for a in action_logs) if action_logs else True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "output_project_dir": str(patched_proj),
        "output_epcb2": str(out_epcb2),
        "output_esch2": str(out_esch2) if out_esch2 else None,
        "deliverables": {"bom_csv": str(bom_path), "eco_md": str(eco_path), "report_html": str(rep_path)},
        "actions_executed": action_logs,
        "esd_order_issues": len(esd_issues),
        "preflight_critical_after": pf_after.confirmed_critical_count,
        "silkscreen": {k: v for k, v in silk_res.items() if k != "relocated"},
        "validation": validation,
    }
