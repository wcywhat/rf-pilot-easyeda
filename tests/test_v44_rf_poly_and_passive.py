"""Synthetic non-board-specific unit tests for Milestone M3:
- SOLDER_MASK_OPENING_BRIDGE_RISK cleanup (clean_bridging_solder_mask_openings)
- FLOATING_UNASSIGNED_VIA cleanup/binding (clean_or_assign_floating_vias)
- ASYMMETRIC_CUSTOM_RULE_BINDING reconciliation (reconcile_asymmetric_custom_rules)
- RESISTOR_POWER_DERATING_EXCEEDED automatable 0603 -> 1206 BOM & package upgrade
- PORT_LABEL_SILKSCREEN_MISPLACED upright relocation near matching connectors
- RF POLY -> LINE/ARC conversion & REF_GND_SPLIT bridging in apply_rf_optimization
- Purely passive RF board guard (suppressing spurious DC power circuit proposals)
- Verified 1206 resistor catalog integrity
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from rf_pilot.data.verified_parts import audit_parts_catalog_integrity, lookup_verified_part
from rf_pilot.engine.analog_dfm_audit import _build_pad_to_comp
from rf_pilot.engine.bom_reconcile import build_power_resistor_upgrade_spec
from rf_pilot.engine.cad_dfm_rules import (
    _collect_rf_signal_nets,
    _parse_safe_rules_and_selectors,
    check_asymmetric_custom_rule_binding,
    check_floating_unassigned_vias,
    check_port_label_silkscreen_and_bom_footprint,
    check_solder_mask_opening_bridge_risk,
)
from rf_pilot.engine.dfm_thermal_fixer import apply_dfm_and_thermal_fix
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.outline_geom import build_board_outline_polygon
from rf_pilot.engine.preflight import PreflightFinding, run_preflight_audit
from rf_pilot.engine.reshape_executor import execute_board_reshape
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.engine.wave2_reshape_bridge import build_wave2_reshape_items
from rf_pilot.engine.rf_board_polish import (
    _build_comp_pins_map,
    _pad_geoms_map,
    bridge_ref_gnd_splits,
    clean_bridging_solder_mask_openings,
    clean_or_assign_floating_vias,
    convert_rf_polys_to_lines_and_arcs,
    is_purely_passive_rf_board,
    reconcile_asymmetric_custom_rules,
    relocate_misplaced_port_strings,
)
from rf_pilot.engine.rlc_audit import classify_component_role
from rf_pilot.engine.self_heal import verify_and_self_heal_pcb
from rf_pilot.eprj3.geometry import pad_to_geometry
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _make_passive_rf_project(
    root: Path,
    *,
    board_w_mil: float = 1800.0,
    board_h_mil: float = 1200.0,
    with_mask_bridge: bool = False,
    with_floating_vias: bool = False,
    with_asymmetric_rule: bool = False,
    with_misplaced_ports: bool = False,
    with_rf_poly: bool = False,
    with_split_gnd_pour: bool = False,
    with_51r1_attenuator_res: bool = False,
) -> tuple[Path, Path, Path]:
    pcb_dir = root / "pcb"
    sch_dir = root / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid = "b44m300000000001"
    sch_uuid = "e44m300000000001"
    sheet_uuid = "ea44m30000000001"
    pcb_uuid = "p44m300000000001"

    eprj3 = root / "synth_m3_rf.eprj3"
    eprj3.write_text(
        json.dumps(
            {
                "name": "synth_m3_rf",
                "pcb_count": 1,
                "format": "folder",
                "profile": {
                    "boards": {board_uuid: {"uuid": board_uuid, "title": "Board1", "zIndex": 1}},
                    "schematics": {sch_uuid: {"uuid": sch_uuid, "name": "Schematic1", "board": board_uuid}},
                    "sheets": {sheet_uuid: {"uuid": sheet_uuid, "title": "P1", "schematic_uuid": sch_uuid, "zIndex": 1}},
                    "pcbs": {pcb_uuid: {"uuid": pcb_uuid, "title": "PCB1", "board": board_uuid}},
                },
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
        newline="\n",
    )
    (sch_dir / "Schematic1.ecfg").write_text(
        "\n".join(
            [
                _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_CONFIG", "uuid": sch_uuid}),
                _rec("ATTR", "cfg1", 2, {"key": "Default Sheet", "value": sheet_uuid}),
            ]
        )
        + "\n",
        encoding="utf-8",
        newline="\n",
    )

    sym_2p_uuid = "sym2pm3000000001"
    dev_conn_uuid = "devconm300000001"
    dev_res_uuid = "devresm300000001"

    def _sym_pin(pid: str, tk_s: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk_s, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk_s + 1, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s + 1, "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "align": "LEFT_BOTTOM"}),
            _rec("ATTR", f"{pid}p", tk_s + 2, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s + 2, "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "align": "LEFT_BOTTOM"}),
        ]

    sch_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_2p_uuid}),
        _rec("META", "META", 2, {"title": "TWO_PIN", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 4, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_sym_pin("sp2_1", 5, -20.0, 0.0, 180, "1", "1"),
        *_sym_pin("sp2_2", 8, 20.0, 0.0, 0, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_conn_uuid}),
        _rec("META", "META", 11, {"title": "SMA", "source": "lcsc", "attributes": {"Symbol": sym_2p_uuid, "Value": "SMA", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": dev_res_uuid}),
        _rec("META", "META", 13, {"title": "R0603_51R1", "source": "lcsc", "attributes": {"Symbol": sym_2p_uuid, "Value": "51.1Ω", "Footprint": "C0603", "Supplier Part": "C22859", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "SCH_PAGE", "uuid": sheet_uuid}),
        _rec("META", "META", 15, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 16, {"viewBox": [0, 0, 1200, 900], "scale": 1, "layerBrightness": "NORMAL"}),
    ]
    tk = 20

    def _add_sch_comp(cid: str, des: str, x: float, y: float, dev: str, extra: dict[str, str] | None = None) -> None:
        nonlocal tk
        sch_lines.append(_rec("COMPONENT", cid, tk, {"partId": "pid1", "x": x, "y": y, "rotation": 0, "isMirror": False, "yAxisUp": True}))
        tk += 1
        attrs = {"Designator": des, "Unique ID": f"uid_{des.lower()}", "Device": dev, "Symbol": sym_2p_uuid}
        if extra:
            attrs.update(extra)
        for ak, av in attrs.items():
            sch_lines.append(_rec("ATTR", f"sa_{cid}_{ak.replace(' ', '_')}", tk, {"parentId": cid, "key": ak, "value": av, "valueVisible": ak == "Designator"}))
            tk += 1

    def _add_sch_wire(wid: str, net: str, x1: float, y1: float, x2: float, y2: float) -> None:
        nonlocal tk
        lid = f"ln_{wid}"
        sch_lines.append(_rec("WIRE", wid, tk, {"line": [lid]}))
        tk += 1
        sch_lines.append(_rec("LINE", lid, tk, {"lineGroup": wid, "startX": x1, "startY": y1, "endX": x2, "endY": y2}))
        tk += 1
        sch_lines.append(_rec("ATTR", f"at_{wid}", tk, {"parentId": wid, "key": "NET", "value": net, "valueVisible": True}))
        tk += 1

    _add_sch_comp("sc_j1", "J1", 200.0, 400.0, dev_conn_uuid, {"Value": "SMA_IN", "Footprint": "SMA_EDGE"})
    _add_sch_comp("sc_r1", "R1", 400.0, 400.0, dev_res_uuid, {"Value": "51.1Ω", "Footprint": "C0603", "Supplier Part": "C22859"})
    _add_sch_comp("sc_r2", "R2", 600.0, 400.0, dev_res_uuid, {"Value": "50Ω", "Footprint": "C0603", "Supplier Part": "C22859"})
    _add_sch_comp("sc_j2", "J2", 800.0, 400.0, dev_conn_uuid, {"Value": "SMA_OUT", "Footprint": "SMA_EDGE"})

    _add_sch_wire("w_rf", "SIG_RF_A", 180.0, 400.0, 380.0, 400.0)
    _add_sch_wire("w_r1_2", "GND" if with_51r1_attenuator_res else "SIG_MID", 420.0, 400.0, 520.0, 400.0)
    if not with_51r1_attenuator_res:
        _add_sch_wire("w_mid_r2", "SIG_MID", 520.0, 400.0, 580.0, 400.0)
    _add_sch_wire("w_if", "SIG_IF_B", 620.0, 400.0, 780.0, 400.0)
    _add_sch_wire("w_gnd_j1", "GND", 220.0, 400.0, 260.0, 400.0)
    _add_sch_wire("w_gnd_j2", "GND", 820.0, 400.0, 860.0, 400.0)

    esch = sch_dir / "P1.esch2"
    esch.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": pcb_uuid, "client": "lceda-pro"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("CANVAS", "CANVAS", 3, {"layerBrightness": "NORMAL"}),
        _rec("LAYER", "1", 4, {"id": 1, "name": "TOP", "type": "TOP", "visible": True, "color": "#ff0000"}),
        _rec("LAYER", "2", 5, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True, "color": "#0000ff"}),
        _rec("LAYER", "3", 6, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True, "color": "#ffff00"}),
        _rec("LAYER", "4", 7, {"id": 4, "name": "BOTTOM_SILK", "type": "BOTTOM_SILK", "visible": True, "color": "#808000"}),
        _rec("LAYER", "5", 8, {"id": 5, "name": "TOP_SOLDER_MASK", "type": "TOP_SOLDER_MASK", "visible": True, "color": "#ff00ff"}),
        _rec("LAYER", "11", 9, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True, "color": "#ff00ff"}),
        _rec("NET", "n_gnd", 10, {"name": "GND"}),
        _rec("NET", "n_rf", 11, {"name": "SIG_RF_A"}),
        _rec("NET", "n_if", 12, {"name": "SIG_IF_B"}),
        _rec("NET", "n_mid", 13, {"name": "SIG_MID"}),
        _rec(
            "POLY",
            "outline_1",
            14,
            {
                "partitionId": "",
                "groupId": 0,
                "layerId": 11,
                "netName": "",
                "width": 10,
                "path": ["R", 0, board_h_mil, board_w_mil, board_h_mil, 0, 20],
                "locked": False,
                "zIndex": -1,
                "polyType": "BOARD_OUTLINE",
            },
        ),
    ]
    ptk = 20

    def _add_pcb_comp(cid: str, des: str, x: float, y: float, attrs: dict[str, str], pads: list[tuple[str, float, float, str, float, int]]) -> None:
        nonlocal ptk
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"layerId": 1, "x": x, "y": y, "angle": 0.0, "footprintName": attrs.get("Footprint", "C0603"), "attrs": attrs}))
        ptk += 1
        pcb_lines.append(_rec("ATTR", f"pa_{cid}_des", ptk, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": x - 20.0, "y": y + 40.0, "fontSize": 36.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        ptk += 1
        for pnum, px, py, pnet, pdia, plid in pads:
            pcb_lines.append(
                _rec(
                    "PAD",
                    f"{cid}_p{pnum}",
                    ptk,
                    {"layerId": plid, "num": pnum, "netName": pnet, "centerX": px, "centerY": py, "shapeType": "RECT", "width": 36.0, "height": 36.0, "holeDiameter": pdia, "angle": 0.0},
                )
            )
            ptk += 1

    _add_pcb_comp(
        "pc_j1", "J1", 250.0, 600.0,
        {"Designator": "J1", "Unique ID": "uid_j1", "Value": "SMA_IN", "Footprint": "SMA_EDGE"},
        [("1", 250.0, 600.0, "SIG_RF_A", 0.0, 1), ("2", 180.0, 670.0, "GND", 30.0, 12), ("3", 180.0, 530.0, "GND", 30.0, 12)],
    )
    _add_pcb_comp(
        "pc_r1", "R1", 650.0, 600.0,
        {"Designator": "R1", "Unique ID": "uid_r1", "Value": "51.1Ω", "Footprint": "C0603", "Supplier Part": "C22859"},
        [("1", 618.0, 600.0, "SIG_RF_A", 0.0, 1), ("2", 682.0, 600.0, "GND" if with_51r1_attenuator_res else "SIG_MID", 0.0, 1)],
    )
    _add_pcb_comp(
        "pc_r2", "R2", 950.0, 600.0,
        {"Designator": "R2", "Unique ID": "uid_r2", "Value": "50Ω", "Footprint": "C0603", "Supplier Part": "C22859"},
        [("1", 918.0, 600.0, "SIG_MID", 0.0, 1), ("2", 982.0, 600.0, "SIG_IF_B", 0.0, 1)],
    )
    _add_pcb_comp(
        "pc_j2", "J2", 1500.0, 600.0,
        {"Designator": "J2", "Unique ID": "uid_j2", "Value": "SMA_OUT", "Footprint": "SMA_EDGE"},
        [("1", 1500.0, 600.0, "SIG_IF_B", 0.0, 1), ("2", 1570.0, 670.0, "GND", 30.0, 12)],
    )

    if not with_51r1_attenuator_res:
        pcb_lines.append(_rec("LINE", "tr_mid", ptk, {"layerId": 1, "netName": "SIG_MID", "width": 10.0, "startX": 682.0, "startY": 600.0, "endX": 918.0, "endY": 600.0}))
        ptk += 1
    pcb_lines.append(_rec("LINE", "tr_if", ptk, {"layerId": 1, "netName": "SIG_IF_B", "width": 10.0, "startX": 982.0, "startY": 600.0, "endX": 1500.0, "endY": 600.0}))
    ptk += 1

    # Bottom GND pour (with optional vertical split slot under SIG_RF_A around x=390..460)
    inset = 25.0
    if with_split_gnd_pour:
        left_ring = [inset, inset, "L", 390.0, inset, "L", 390.0, board_h_mil - inset, "L", inset, board_h_mil - inset]
        right_ring = [460.0, inset, "L", board_w_mil - inset, inset, "L", board_w_mil - inset, board_h_mil - inset, "L", 460.0, board_h_mil - inset]
        pcb_lines.append(_rec("POUR", "pour_bot_l", ptk, {"layerId": 2, "netName": "GND", "name": "BOT_GND_L", "width": 1, "order": 0, "path": [left_ring], "pourType": {"pourType": "SOLID", "fineness": 8}}))
        ptk += 1
        pcb_lines.append(_rec("POUR", "pour_bot_r", ptk, {"layerId": 2, "netName": "GND", "name": "BOT_GND_R", "width": 1, "order": 1, "path": [right_ring], "pourType": {"pourType": "SOLID", "fineness": 8}}))
        ptk += 1
    else:
        full_ring = [inset, inset, "L", board_w_mil - inset, inset, "L", board_w_mil - inset, board_h_mil - inset, "L", inset, board_h_mil - inset]
        pcb_lines.append(_rec("POUR", "pour_bot_gnd", ptk, {"layerId": 2, "netName": "GND", "name": "BOT_GND", "width": 1, "order": 0, "path": [full_ring], "pourType": {"pourType": "SOLID", "fineness": 8}}))
        ptk += 1

    if with_rf_poly:
        pcb_lines.append(
            _rec(
                "POLY",
                "rf_poly_1",
                ptk,
                {"layerId": 1, "netName": "SIG_RF_A", "width": 6.0, "path": [250.0, 600.0, "L", 450.0, 600.0, "L", 618.0, 600.0]},
            )
        )
        ptk += 1
    else:
        pcb_lines.append(_rec("LINE", "tr_rf", ptk, {"layerId": 1, "netName": "SIG_RF_A", "width": 10.0, "startX": 250.0, "startY": 600.0, "endX": 618.0, "endY": 600.0}))
        ptk += 1

    if with_mask_bridge:
        pcb_lines.append(_rec("LINE", "tr_bridge_rf", ptk, {"layerId": 1, "netName": "SIG_RF_A", "width": 12.0, "startX": 400.0, "startY": 880.0, "endX": 420.0, "endY": 880.0}))
        ptk += 1
        pcb_lines.append(_rec("LINE", "tr_bridge_if", ptk, {"layerId": 1, "netName": "SIG_IF_B", "width": 12.0, "startX": 430.0, "startY": 880.0, "endX": 460.0, "endY": 880.0}))
        ptk += 1
        pcb_lines.append(
            _rec(
                "FILL",
                "sm_bridge_bad",
                ptk,
                {"layerId": 5, "path": [[395.0, 865.0, "L", 465.0, 865.0, "L", 465.0, 895.0, "L", 395.0, 895.0]]},
            )
        )
        ptk += 1
        pcb_lines.append(
            _rec(
                "FILL",
                "sm_single_ok",
                ptk,
                {"layerId": 5, "path": [[610.0, 592.0, "L", 626.0, 592.0, "L", 626.0, 608.0, "L", 610.0, 608.0]]},
            )
        )
        ptk += 1

    if with_floating_vias:
        pcb_lines.append(_rec("VIA", "via_float_clean", ptk, {"netName": "", "centerX": 1200.0, "centerY": 250.0, "viaDiameter": 24.0, "holeDiameter": 12.0, "viaType": "SUTURE"}))
        ptk += 1
        pcb_lines.append(_rec("VIA", "via_float_collide", ptk, {"netName": "", "centerX": 1200.0, "centerY": 608.0, "viaDiameter": 24.0, "holeDiameter": 12.0, "viaType": "SUTURE"}))
        ptk += 1

    if with_asymmetric_rule:
        pcb_lines.append(
            _rec(
                "RULE",
                json.dumps(["RULE", "SAFE", "DEFAULT_SAFE"], separators=(",", ":")),
                ptk,
                {"ruleType": "SAFE", "ruleState": "DEFAULT", "ruleContext": {"safeSpacing": [{"layerId": 1, "isOpen": True, "content": [[10.0], [10.0], [10.0], [10.0], [10.0], [10.0], [10.0], [10.0]]}]}},
            )
        )
        ptk += 1
        pcb_lines.append(
            _rec(
                "RULE",
                json.dumps(["RULE", "SAFE", "RF_SAFE_CLR"], separators=(",", ":")),
                ptk,
                {"ruleType": "SAFE", "ruleState": "ENABLE", "ruleContext": {"safeSpacing": [{"layerId": 1, "isOpen": True, "content": [[5.0], [5.0], [5.0], [5.0], [5.0], [5.0], [5.0], [5.0]]}]}},
            )
        )
        ptk += 1
        pcb_lines.append(
            _rec(
                "RULE_SELECTOR",
                json.dumps(["RULE_SELECTOR", ["NET", "GND"]], separators=(",", ":")),
                ptk,
                {"ruleSelect": ["NET", "GND"], "ruleKeyValue": {"SAFE": "RF_SAFE_CLR"}},
            )
        )
        ptk += 1

    if with_misplaced_ports:
        pcb_lines.append(_rec("STRING", "str_port_in", ptk, {"layerId": 3, "text": "INPUT", "x": 235.0, "y": 585.0, "angle": 180.0, "fontSize": 42.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM"}))
        ptk += 1
        pcb_lines.append(_rec("STRING", "str_port_out", ptk, {"layerId": 3, "text": "OUTPUT", "x": 1000.0, "y": 1195.0, "angle": 90.0, "fontSize": 42.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM"}))
        ptk += 1

    epcb = pcb_dir / "PCB1.epcb2"
    epcb.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3, esch, epcb


def _port_issues_for(doc: Any) -> list[Any]:
    p2c, cpads = _build_pad_to_comp(doc)
    cpins = _build_comp_pins_map(doc, cpads)
    roles = {cid: classify_component_role(doc, cid, cpins) for cid in doc.components}
    bpoly = build_board_outline_polygon(doc)
    return [i for i in check_port_label_silkscreen_and_bom_footprint(doc, bpoly, cpins, cpads, _pad_geoms_map(doc), roles) if i.code == "PORT_LABEL_SILKSCREEN_MISPLACED"]


def _mask_issues_for(doc: Any) -> list[Any]:
    p2c, _ = _build_pad_to_comp(doc)
    return check_solder_mask_opening_bridge_risk(doc, p2c, _pad_geoms_map(doc))


def _rule_issues_for(doc: Any) -> list[Any]:
    _, cpads = _build_pad_to_comp(doc)
    cpins = _build_comp_pins_map(doc, cpads)
    rf_nets = _collect_rf_signal_nets(doc, cpins)
    return check_asymmetric_custom_rule_binding(_parse_safe_rules_and_selectors(doc), rf_nets)


def test_clean_bridging_solder_mask_openings_clears_bridge_preserves_single(tmp_path: Path) -> None:
    _, _, epcb = _make_passive_rf_project(tmp_path / "src", with_mask_bridge=True)
    doc = parse_epcb2(epcb)
    assert any(f.code == "SOLDER_MASK_OPENING_BRIDGE_RISK" for f in _mask_issues_for(doc))

    patcher = SafeEpcb2Patcher(doc)
    res = clean_bridging_solder_mask_openings(doc, patcher)
    assert res["removed_count"] == 1
    assert "sm_bridge_bad" in res["removed_ids"]
    out_dir = tmp_path / "out"
    patcher.write_to_project(out_dir)

    doc2 = parse_epcb2(next(out_dir.rglob("*.epcb2")))
    assert _mask_issues_for(doc2) == []
    assert "sm_single_ok" in doc2.fills


def test_clean_or_assign_floating_vias_binds_gnd_and_deletes_colliding(tmp_path: Path) -> None:
    _, _, epcb = _make_passive_rf_project(tmp_path / "src", with_floating_vias=True)
    doc = parse_epcb2(epcb)
    assert any(f.code == "FLOATING_UNASSIGNED_VIA" for f in check_floating_unassigned_vias(doc, {"SIG_RF_A", "SIG_IF_B"}))

    patcher = SafeEpcb2Patcher(doc)
    res = clean_or_assign_floating_vias(doc, patcher, min_clearance_mil=7.0)
    assert res["assigned_gnd_count"] == 1
    assert res["removed_count"] == 1
    assert "via_float_clean" in res["assigned_ids"]
    assert "via_float_collide" in res["removed_ids"]
    out_dir = tmp_path / "out"
    patcher.write_to_project(out_dir)

    doc2 = parse_epcb2(next(out_dir.rglob("*.epcb2")))
    assert check_floating_unassigned_vias(doc2, {"SIG_RF_A", "SIG_IF_B"}) == []
    assert doc2.vias["via_float_clean"].net_name == "GND"
    assert "via_float_collide" not in doc2.vias


def test_reconcile_asymmetric_custom_rules_adds_missing_rf_nets(tmp_path: Path) -> None:
    _, _, epcb = _make_passive_rf_project(tmp_path / "src", with_asymmetric_rule=True)
    doc = parse_epcb2(epcb)
    assert any(f.code == "ASYMMETRIC_CUSTOM_RULE_BINDING" for f in _rule_issues_for(doc))

    patcher = SafeEpcb2Patcher(doc)
    res = reconcile_asymmetric_custom_rules(doc, patcher)
    assert res["updated_count"] >= 1
    assert "SIG_RF_A" in res["added_nets"] or "SIG_IF_B" in res["added_nets"]
    out_dir = tmp_path / "out"
    patcher.write_to_project(out_dir)

    doc2 = parse_epcb2(next(out_dir.rglob("*.epcb2")))
    assert _rule_issues_for(doc2) == []


def test_relocate_misplaced_port_strings_upright_near_connector(tmp_path: Path) -> None:
    _, _, epcb = _make_passive_rf_project(tmp_path / "src", with_misplaced_ports=True)
    doc = parse_epcb2(epcb)
    assert len(_port_issues_for(doc)) >= 1

    patcher = SafeEpcb2Patcher(doc)
    res = relocate_misplaced_port_strings(doc, patcher, max_connector_dist_mil=220.0)
    assert res["relocated_count"] == 2
    out_dir = tmp_path / "out"
    patcher.write_to_project(out_dir)

    doc2 = parse_epcb2(next(out_dir.rglob("*.epcb2")))
    assert _port_issues_for(doc2) == []
    for rid in ("str_port_in", "str_port_out"):
        rec = doc2.compacted_records[("STRING", rid)]
        assert abs(float(rec.data.get("angle", 0.0)) % 360.0) < 1e-3
        assert 15.0 <= float(rec.data["x"]) <= 1785.0
        assert 15.0 <= float(rec.data["y"]) <= 1185.0


def test_upgrade_resistor_package_and_bom_0603_to_1206_e2e(tmp_path: Path) -> None:
    eprj3, _, epcb = _make_passive_rf_project(tmp_path / "src", with_51r1_attenuator_res=True)
    doc = parse_epcb2(epcb)

    spec = build_power_resistor_upgrade_spec(
        doc,
        {"resistance_ohm": 51.1, "package": "0603", "recommended_min_package": "1206", "nets": ["SIG_RF_A", "GND"]},
        "R1",
    )
    assert spec is not None
    assert spec["lcsc_id"] == "C17989"
    assert spec["target_package"] == "1206"

    pf = run_preflight_audit(doc)
    pf.findings.append(
        PreflightFinding(
            code="RESISTOR_POWER_DERATING_EXCEEDED",
            severity="WARNING",
            confidence="CONFIRMED",
            category="analog",
            message="R1 0603 51.1 ohm exceeds 50% derating",
            designators=["R1"],
            net_name="SIG_RF_A",
            metrics={"resistance_ohm": 51.1, "package": "0603", "recommended_min_package": "1206", "nets": ["SIG_RF_A", "GND"]},
        )
    )
    w2_items, _ = build_wave2_reshape_items(doc, pf, set())
    up_items = [it for it in w2_items if (it.get("params") or {}).get("op") == "upgrade_resistor_package_and_bom"]
    assert len(up_items) == 1
    assert up_items[0]["automatable"] is True
    up_items[0]["item_id"] = "RSH-RES-1"

    out_dir = tmp_path / "out_upgrade"
    exec_res = execute_board_reshape(
        eprj3.parent,
        out_dir,
        plan_dict={"items": up_items},
        approved_item_ids=["RSH-RES-1"],
        confirmed=True,
        validate_erc_drc=False,
    )
    assert exec_res["executed_items"]

    out_epcb = next(out_dir.rglob("*.epcb2"))
    out_esch = next(out_dir.rglob("*.esch2"))
    pcb2 = parse_epcb2(out_epcb)
    sch2 = parse_esch2(out_esch)

    r1_pcb = next(c for c in pcb2.components.values() if c.designator == "R1")
    assert r1_pcb.attrs.get("Supplier Part") == "C17989"
    assert "1206" in (r1_pcb.attrs.get("FootprintName") or r1_pcb.attrs.get("Supplier Footprint") or r1_pcb.attrs.get("Footprint") or "")
    r1_pads = [p for p in pcb2.pads.values() if pad_belongs_to_comp_id(p.id, r1_pcb.id)]
    assert len(r1_pads) == 2
    assert {p.num: p.net_name for p in r1_pads} == {"1": "SIG_RF_A", "2": "GND"}
    dx = abs(r1_pads[0].center_x - r1_pads[1].center_x)
    dy = abs(r1_pads[0].center_y - r1_pads[1].center_y)
    assert max(dx, dy) >= 110.0

    r1_sch = next(c for c in sch2.components.values() if c.designator == "R1")
    assert r1_sch.attrs.get("Supplier Part") == "C17989"
    assert "1206" in (r1_sch.attrs.get("FootprintName") or r1_sch.attrs.get("Supplier Footprint") or r1_sch.attrs.get("Footprint") or "")
    assert sch2.get_component_pin_nets("R1") == {"1": "SIG_RF_A", "2": "GND"}


def test_rf_poly_conversion_and_ref_gnd_split_bridging(tmp_path: Path) -> None:
    _, _, epcb = _make_passive_rf_project(tmp_path / "src", with_rf_poly=True, with_split_gnd_pour=True)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)

    poly_res = convert_rf_polys_to_lines_and_arcs(doc, patcher, "SIG_RF_A")
    assert poly_res["converted_poly_count"] == 1
    assert len(poly_res["added_line_ids"]) >= 2

    bridge_res = bridge_ref_gnd_splits(doc, patcher, "SIG_RF_A")
    assert bridge_res["added_vias"] >= 2

    out_dir = tmp_path / "out_poly"
    patcher.write_to_project(out_dir)
    doc2 = parse_epcb2(next(out_dir.rglob("*.epcb2")))
    assert not any(
        rtype == "POLY" and isinstance(rec.data, dict) and str(rec.data.get("netName") or "").upper() == "SIG_RF_A"
        for (rtype, _), rec in doc2.compacted_records.items()
    )
    rf_lines = doc2.net_lines("SIG_RF_A")
    assert len(rf_lines) >= 2
    rf_geom = pad_to_geometry(next(p for p in doc2.pads.values() if p.net_name == "SIG_RF_A"))
    assert len(doc2.vias) >= 2
    for v in doc2.vias.values():
        if v.net_name == "GND":
            assert not any(math.hypot(v.center_x - l.start_x, v.center_y - l.start_y) < 5.0 for l in rf_lines)
            assert math.hypot(v.center_x - rf_geom.centroid.x, v.center_y - rf_geom.centroid.y) > 5.0

    _, _, epcb_opt = _make_passive_rf_project(tmp_path / "opt", with_rf_poly=True, with_split_gnd_pour=True)
    doc_opt_in = parse_epcb2(epcb_opt)
    opt_out_dir = tmp_path / "opt_out"
    opt_res = apply_rf_optimization(doc_opt_in, opt_out_dir, net_name="SIG_RF_A", target_z0_ohm=50.0)
    assert opt_res.actions
    doc_opt = parse_epcb2(next(opt_out_dir.rglob("*.epcb2")))
    assert not any(
        rtype == "POLY" and isinstance(rec.data, dict) and str(rec.data.get("netName") or "").upper() == "SIG_RF_A"
        for (rtype, _), rec in doc_opt.compacted_records.items()
    )


def test_passive_rf_board_guard_suppresses_dc_power_proposals(tmp_path: Path) -> None:
    eprj3, _, epcb = _make_passive_rf_project(
        tmp_path / "src",
        with_mask_bridge=True,
        with_floating_vias=True,
        with_misplaced_ports=True,
    )
    doc = parse_epcb2(epcb)
    assert is_purely_passive_rf_board(doc) is True

    plan = plan_board_reshape(eprj3.parent, run_drc=False)
    ops = [str((it.get("params") or {}).get("op") or "") for it in plan["items"]]
    domains = [str(it.get("domain") or "") for it in plan["items"]]

    assert "add_power_rail_protection" not in ops
    assert "power_upgrade" not in domains
    assert "solder_mask_bridge" in ops
    assert "floating_via" in ops
    assert "port_silkscreen" in ops


def test_self_heal_and_dfm_actions_heal_m3_findings(tmp_path: Path) -> None:
    sh_dir = tmp_path / "sh"
    _, _, _ = _make_passive_rf_project(
        sh_dir,
        with_mask_bridge=True,
        with_floating_vias=True,
        with_misplaced_ports=True,
    )
    res_sh = verify_and_self_heal_pcb(sh_dir, validate_erc_drc=False)
    assert res_sh["self_heal_rounds"]
    doc_sh = parse_epcb2(next(sh_dir.rglob("*.epcb2")))
    assert _mask_issues_for(doc_sh) == []
    assert check_floating_unassigned_vias(doc_sh, {"SIG_RF_A", "SIG_IF_B"}) == []
    assert _port_issues_for(doc_sh) == []

    eprj3_dfm, _, _ = _make_passive_rf_project(
        tmp_path / "dfm",
        with_mask_bridge=True,
        with_floating_vias=True,
        with_asymmetric_rule=True,
        with_misplaced_ports=True,
    )
    dfm_out = tmp_path / "dfm_out"
    res_dfm = apply_dfm_and_thermal_fix(
        eprj3_dfm,
        actions=["solder_mask_bridge", "floating_via", "custom_rule_binding", "port_silkscreen"],
        out_dir=dfm_out,
        confirmed=True,
        run_self_heal=True,
        run_lceda_validation=False,
    )
    assert res_dfm["status"] == "APPLIED"
    doc_dfm = parse_epcb2(next(dfm_out.rglob("*.epcb2")))
    assert _mask_issues_for(doc_dfm) == []
    assert check_floating_unassigned_vias(doc_dfm, {"SIG_RF_A", "SIG_IF_B"}) == []
    assert _rule_issues_for(doc_dfm) == []
    assert _port_issues_for(doc_dfm) == []


def test_m3_1206_resistor_catalog_integrity() -> None:
    assert audit_parts_catalog_integrity() == []
    part = lookup_verified_part("C17989")
    assert isinstance(part, dict)
    assert part["package"] == "1206"
    assert "51.1" in str(part.get("value") or "")
    assert "1206W4F511JT5E" in str(part.get("mpn") or "")


def test_edge_connector_hard_blocks_x_expansion_and_expands_y(tmp_path: Path) -> None:
    """Edge-mounted RF/SMA connectors on -X and +X hard-block X expansion so board expands cleanly along Y."""
    from rf_pilot.engine.board_expansion import compute_edge_obstruction_scores, expand_board_outline_for_fit

    eprj3, _, epcb = _make_passive_rf_project(tmp_path / "edge_src")
    doc = parse_epcb2(epcb)
    # Attach rotated footprint_body_bboxes protruding past -X (x=0) and +X (x=1800) on existing SMAs
    for c in doc.components.values():
        if (c.designator or "").upper().startswith("J"):
            fp_id = f"fp_sma_{c.id}"
            c.attrs["Footprint"] = fp_id
            c.attrs["FootprintName"] = "SMA-KE-EDGE"
            doc.footprint_body_bboxes[fp_id] = (-260.0, -100.0, 310.0, 100.0)

    scores = compute_edge_obstruction_scores(doc)
    assert scores["-X"] >= 1000.0
    assert scores["+X"] >= 1000.0
    assert scores["-Y"] < 1000.0 and scores["+Y"] < 1000.0

    patcher = SafeEpcb2Patcher(doc)
    exp = expand_board_outline_for_fit(doc, patcher, 150.0, preferred_edges=("+X", "-X", "-Y", "+Y"))
    assert exp["expanded"] is True
    assert set(exp["edges_expanded"].keys()).issubset({"-Y", "+Y"})


def test_rule_selector_required_fields_and_tombstone_triple_pipe(tmp_path: Path) -> None:
    """reconcile_asymmetric_custom_rules writes ruleOrder/copperValue/innerPlaneValue; _join_v3_records_clean preserves |||."""
    from rf_pilot.engine.rf_board_polish import reconcile_asymmetric_custom_rules
    from rf_pilot.engine.self_heal import _join_v3_records_clean

    _, _, epcb = _make_passive_rf_project(tmp_path / "rule_src", with_asymmetric_rule=True)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = reconcile_asymmetric_custom_rules(doc, patcher)
    assert res["applied"] is True
    selectors = [rec.data for (rt, _), rec in doc.compacted_records.items() if rt == "RULE_SELECTOR" and isinstance(rec.data, dict)]
    assert selectors
    for sel in selectors:
        assert "ruleOrder" in sel
        assert isinstance(sel.get("copperValue"), dict)
        assert isinstance(sel.get("innerPlaneValue"), dict)

    # _join_v3_records_clean must NEVER strip the 3rd pipe of a tombstone `|||` and must normalize `||` -> `|||`
    raw_bytes = _join_v3_records_clean([
        '{"type":"DOCHEAD","ticket":1}||{"docType":"PCB","uuid":"p1"}|',
        '{"type":"STRING","ticket":9,"id":"s_dup"}||',
        '{"type":"STRING","ticket":10,"id":"s_last"}|||',
    ])
    out_lines = raw_bytes.decode("utf-8").splitlines()
    assert out_lines[1].endswith("|||")
    assert out_lines[2].endswith("|||")


def test_edge_sma_circular_fp_body_does_not_tie_all_four_edges(tmp_path: Path) -> None:
    """Large circular fp_body on -X/+X SMAs must hard-block ONLY -X/+X, freeing -Y/+Y for expansion."""
    from rf_pilot.engine.board_expansion import compute_edge_obstruction_scores, expand_board_outline_for_fit

    _, _, epcb = _make_passive_rf_project(tmp_path / "circ_sma")
    doc = parse_epcb2(epcb)
    # Give J1 (left, angle=0) and J2 (right, angle=180) huge circular fp_body spanning vertically & horizontally
    for c in doc.components.values():
        if (c.designator or "").upper().startswith("J"):
            fp_id = f"fp_circ_{c.id}"
            c.attrs["Footprint"] = fp_id
            c.attrs["FootprintName"] = "SMA-KWE"
            if c.x > 900.0:
                c.angle = 180.0
            doc.footprint_body_bboxes[fp_id] = (-464.0, -464.0, 120.0, 124.0)

    scores = compute_edge_obstruction_scores(doc)
    assert scores["-X"] >= 1000.0
    assert scores["+X"] >= 1000.0
    assert scores["-Y"] < 1000.0 and scores["+Y"] < 1000.0

    patcher = SafeEpcb2Patcher(doc)
    exp = expand_board_outline_for_fit(doc, patcher, 150.0, preferred_edges=("+X", "-X", "-Y", "+Y"))
    assert exp["expanded"] is True
    assert set(exp["edges_expanded"].keys()).issubset({"-Y", "+Y"})


def test_rf_cpwg_poly_bias_stem_track_pour_and_dangling_stub_pruner(tmp_path: Path) -> None:
    """polish_rf_net_cpwg_and_geometry converts POLY->LINE, syncs track_pour, tunes Bias stem, and prunes dangling stubs."""
    from rf_pilot.engine.analyzer import analyze_rf_pcb
    from rf_pilot.engine.rf_board_polish import polish_rf_net_cpwg_and_geometry

    _, _, epcb = _make_passive_rf_project(tmp_path / "rf_cpwg_polish", with_asymmetric_rule=True)
    raw = epcb.read_text(encoding="utf-8").splitlines()
    # Add Top GND pour + RF POLY + Bias-Tee inductor + 90-deg Bias stem + dangling non-ANT stub
    raw.extend([
        _rec("POUR", "pour_top_gnd", 200, {"layerId": 1, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("POUR", "pour_bot_gnd", 201, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("POLY", "rf_poly_1", 202, {"layerId": 1, "netName": "RF_ANT", "width": 14.0, "path": ["L", 450.0, 300.0, 850.0, 300.0], "polyType": "COPPER"}),
        # Bias-Tee 2-pin component off RF_ANT -> $1N_BIAS (clear of y=600 components)
        _rec("COMPONENT", "c_l1", 203, {"layerId": 1, "x": 450.0, "y": 260.0, "angle": 0.0, "attrs": {"Designator": "L1", "Value": "100nH"}}),
        _rec("PAD", "p_l1_1", 204, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 450.0, "centerY": 300.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_l1_2", 205, {"layerId": 1, "num": "2", "netName": "$1N_BIAS", "centerX": 450.0, "centerY": 220.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_bias_end", 206, {"layerId": 1, "num": "1", "netName": "$1N_BIAS", "centerX": 550.0, "centerY": 140.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("LINE", "l_bias_1", 207, {"layerId": 1, "netName": "$1N_BIAS", "width": 10.0, "startX": 450.0, "startY": 220.0, "endX": 450.0, "endY": 140.0}),
        _rec("LINE", "l_bias_2", 208, {"layerId": 1, "netName": "$1N_BIAS", "width": 10.0, "startX": 450.0, "startY": 140.0, "endX": 550.0, "endY": 140.0}),
        # Dangling open stub (must be pruned) vs ANT trace (must be preserved)
        _rec("LINE", "l_dangling", 209, {"layerId": 1, "netName": "$1N_BIAS", "width": 10.0, "startX": 550.0, "startY": 140.0, "endX": 610.0, "endY": 140.0}),
        _rec("LINE", "l_ant_keep", 210, {"layerId": 1, "netName": "ANT_FEED", "width": 20.0, "startX": 1400.0, "startY": 600.0, "endX": 1520.0, "endY": 600.0}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = polish_rf_net_cpwg_and_geometry(doc, patcher, "RF_ANT", freq_ghz=2.45, target_z0_ohm=50.0, coplanar_gap_mil=8.0)
    assert res["converted_poly_count"] >= 1
    assert res["pruned_stubs"] >= 1
    assert "l_dangling" not in doc.lines
    assert "l_ant_keep" in doc.lines
    # Both RF_ANT and Bias-Tee stem $1N_BIAS tuned to ~50 ohm target width (~39 mil on 1.6mm 2L CPWG S=8mil)
    stem_lines = [ln for ln in doc.lines.values() if ln.net_name == "$1N_BIAS"]
    assert stem_lines and all(ln.width > 25.0 for ln in stem_lines)
    # RULE track_pour synced to 8.0 mil and analyze_rf_pcb converges within 5% of 50 ohm
    rep_after = analyze_rf_pcb(doc, net_name="RF_ANT", freq_ghz=2.45, target_z0_ohm=50.0, coplanar_gap_mil=8.0)
    assert abs(rep_after.avg_z0_ohm - 50.0) / 50.0 <= 0.05


def test_2layer_bottom_gnd_pour_router_keeps_signal_on_top_layer(tmp_path: Path) -> None:
    """On a 2L board with Bottom GND pour, PhysicsAwareAStarRouter keeps non-GND signals on L1 instead of cutting L2."""
    from rf_pilot.engine.layout_router import PhysicsAwareAStarRouter

    _, _, epcb = _make_passive_rf_project(tmp_path / "l2_gnd_pen")
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("POUR", "pour_l2_gnd", 220, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("PAD", "sig_a", 221, {"layerId": 1, "num": "1", "netName": "BIAS_5V", "centerX": 400.0, "centerY": 300.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "sig_b", 222, {"layerId": 1, "num": "2", "netName": "BIAS_5V", "centerX": 900.0, "centerY": 300.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), min_clearance_mil=6.5, outline_clearance_mil=15.0)
    res = router.route_two_points("BIAS_5V", (400.0, 300.0), 1, (900.0, 300.0), 1, trace_width_mil=10.0, allow_vias=True)
    assert res["routed"] is True
    assert all(seg["layer"] == 1 for seg in res["segments"])
    assert len(res["vias"]) == 0


def test_prune_dangling_copper_stubs_preserves_short_tie_and_200mil_trace(tmp_path: Path) -> None:
    """prune_dangling_copper_stubs must see < 5 mil chamfer/tie segments so a 3 mil + 200 mil pad-to-pad trace is NEVER pruned."""
    from rf_pilot.engine.rf_board_polish import prune_dangling_copper_stubs

    _, _, epcb = _make_passive_rf_project(tmp_path / "short_tie_keep")
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("PAD", "p_out_a", 230, {"layerId": 1, "num": "1", "netName": "OUT_SIG", "centerX": 300.0, "centerY": 800.0, "defaultPad": {"type": "RECT", "width": 20.0, "height": 20.0}}),
        _rec("PAD", "p_out_b", 231, {"layerId": 1, "num": "2", "netName": "OUT_SIG", "centerX": 503.0, "centerY": 800.0, "defaultPad": {"type": "RECT", "width": 20.0, "height": 20.0}}),
        # 3 mil tie segment at pad_a + 200 mil main segment to pad_b
        _rec("LINE", "l_tie_3mil", 232, {"layerId": 1, "netName": "OUT_SIG", "width": 8.0, "startX": 300.0, "startY": 800.0, "endX": 303.0, "endY": 800.0}),
        _rec("LINE", "l_main_200mil", 233, {"layerId": 1, "netName": "OUT_SIG", "width": 8.0, "startX": 303.0, "startY": 800.0, "endX": 503.0, "endY": 800.0}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = prune_dangling_copper_stubs(doc, patcher)
    assert res["pruned_count"] == 0
    assert "l_tie_3mil" in doc.lines and "l_main_200mil" in doc.lines


def test_skip_duplicate_rf_in_out_when_input_output_exist_within_300mil(tmp_path: Path) -> None:
    """Existing INPUT/OUTPUT within 320 mil suppresses duplicate RF IN/RF OUT and stays <= 180 mil on relocate."""
    from shapely.geometry import Point
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.dfm_thermal_fixer import apply_interface_polarity_silkscreen
    from rf_pilot.engine.rf_board_polish import relocate_misplaced_port_strings

    _, _, epcb = _make_passive_rf_project(tmp_path / "in_out_exist")
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("PAD", "j1_in", 240, {"layerId": 1, "num": "1", "netName": "RF_IN", "centerX": 250.0, "centerY": 600.0, "defaultPad": {"type": "RECT", "width": 36.0, "height": 36.0}}),
        _rec("PAD", "j2_out", 241, {"layerId": 1, "num": "1", "netName": "RF_OUT", "centerX": 1550.0, "centerY": 600.0, "defaultPad": {"type": "RECT", "width": 36.0, "height": 36.0}}),
        # Existing INPUT (280 mil from J1) and OUTPUT (260 mil from J2)
        _rec("STRING", "s_in_ex", 242, {"layerId": 3, "text": "INPUT", "x": 250.0, "y": 890.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_out_ex", 243, {"layerId": 3, "text": "OUTPUT", "x": 1550.0, "y": 870.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    pol = apply_interface_polarity_silkscreen(doc, patcher, target_designators=["J1", "J2"])
    added_txts = [lb["text"] for lb in pol["labels"]]
    assert "RF IN" not in added_txts and "RF OUT" not in added_txts

    relocate_misplaced_port_strings(doc, patcher)
    in_p = _string_text_polygon(doc.compacted_records[("STRING", "s_in_ex")].data)
    out_p = _string_text_polygon(doc.compacted_records[("STRING", "s_out_ex")].data)
    assert in_p is not None and in_p.distance(Point(250.0, 600.0)) <= 180.0
    assert out_p is not None and out_p.distance(Point(1550.0, 600.0)) <= 180.0


def test_2layer_boxed_in_signal_falls_back_to_l2_in_route_net_steiner(tmp_path: Path) -> None:
    """When L1 is boxed in around a pad on a 2L board with Bottom GND pour, route_net_steiner falls back cleanly via L2."""
    from rf_pilot.engine.layout_router import PhysicsAwareAStarRouter

    _, _, epcb = _make_passive_rf_project(tmp_path / "l2_fallback")
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("POUR", "pour_l2_gnd", 250, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("PAD", "bx_1", 251, {"layerId": 1, "num": "1", "netName": "SHDN_5V", "centerX": 450.0, "centerY": 850.0, "defaultPad": {"type": "RECT", "width": 24.0, "height": 24.0}}),
        _rec("PAD", "bx_2", 252, {"layerId": 1, "num": "2", "netName": "SHDN_5V", "centerX": 850.0, "centerY": 850.0, "defaultPad": {"type": "RECT", "width": 24.0, "height": 24.0}}),
        # Box in bx_1 completely on L1 with foreign copper ring so L1-only cannot escape without via->L2
        _rec("LINE", "wall_t", 253, {"layerId": 1, "netName": "GND", "width": 12.0, "startX": 390.0, "startY": 910.0, "endX": 510.0, "endY": 910.0}),
        _rec("LINE", "wall_b", 254, {"layerId": 1, "netName": "GND", "width": 12.0, "startX": 390.0, "startY": 790.0, "endX": 510.0, "endY": 790.0}),
        _rec("LINE", "wall_l", 255, {"layerId": 1, "netName": "GND", "width": 12.0, "startX": 390.0, "startY": 790.0, "endX": 390.0, "endY": 910.0}),
        _rec("LINE", "wall_r", 256, {"layerId": 1, "netName": "GND", "width": 12.0, "startX": 510.0, "startY": 790.0, "endX": 510.0, "endY": 910.0}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), min_clearance_mil=6.5, outline_clearance_mil=15.0)
    res = router.route_net_steiner("SHDN_5V", patcher, trace_width_mil=8.0, high_speed=False)
    assert res["routed"] is True
    assert any(seg["layer"] == 2 for seg in res["segments"])
    assert len(res["vias"]) >= 2


def test_rf_trunk_split_at_pinched_ic_pin_escape_reaches_50ohm(tmp_path: Path) -> None:
    """polish_rf_net_cpwg_and_geometry splits off ~20 mil escape at pinched IC pin, widens trunk to 50 ohm, and syncs rows 7 & 11."""
    from rf_pilot.engine.rf_board_polish import polish_rf_net_cpwg_and_geometry

    _, _, epcb = _make_passive_rf_project(tmp_path / "rf_split_pinch", with_asymmetric_rule=True)
    raw = epcb.read_text(encoding="utf-8").splitlines()
    # Add row 11 to RULE and an RF trace starting pinched near MSOP-8 neighbor pad at (450, 326) -> open trunk to (680, 300)
    updated_raw: list[str] = []
    for ln in raw:
        if "safeSpacing" in ln and "ENABLE" in ln:
            d = json.loads(ln.split("||")[1].rstrip("|"))
            ct = d["ruleContext"]["safeSpacing"][0]["content"]
            while len(ct) <= 11:
                ct.append([5.0])
            updated_raw.append(ln.split("||")[0] + "||" + json.dumps(d, separators=(",", ":"), ensure_ascii=False) + "|")
        else:
            updated_raw.append(ln)
    updated_raw.extend([
        _rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","RF_ANT"]]', 259, {"partitionId": "", "ruleSelect": ["NET", "RF_ANT"], "ruleKeyValue": {"SAFE": "RF_SAFE_CLR"}, "ruleOrder": 1, "copperValue": {}, "innerPlaneValue": {}}),
        _rec("POUR", "pour_top_gnd", 260, {"layerId": 1, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("POUR", "pour_bot_gnd", 261, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("PAD", "p_msop_rf", 262, {"layerId": 1, "num": "7", "netName": "RF_ANT", "centerX": 450.0, "centerY": 300.0, "defaultPad": {"type": "RECT", "width": 16.0, "height": 22.0}}),
        _rec("PAD", "p_msop_adj", 263, {"layerId": 1, "num": "8", "netName": "GND", "centerX": 450.0, "centerY": 325.0, "defaultPad": {"type": "RECT", "width": 16.0, "height": 14.0}}),
        _rec("PAD", "p_rf_far", 264, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 680.0, "centerY": 300.0, "defaultPad": {"type": "RECT", "width": 40.0, "height": 40.0}}),
        _rec("LINE", "rf_pinched", 265, {"layerId": 1, "netName": "RF_ANT", "width": 10.0, "startX": 450.0, "startY": 300.0, "endX": 680.0, "endY": 300.0}),
    ])
    epcb.write_text("\n".join(updated_raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = polish_rf_net_cpwg_and_geometry(doc, patcher, "RF_ANT", freq_ghz=2.45, target_z0_ohm=50.0, coplanar_gap_mil=8.0)
    assert res["tuned_segments"] >= 1
    rf_lns = sorted(doc.net_lines("RF_ANT"), key=lambda l: math.hypot(l.end_x - l.start_x, l.end_y - l.start_y))
    assert len(rf_lns) >= 2
    assert rf_lns[0].width < 25.0 and rf_lns[-1].width > 34.0
    # Verify RULE row 7 & row 11 both synced to 8.0 mil
    for (rt, _), rec in doc.compacted_records.items():
        if rt == "RULE" and isinstance(rec.data, dict) and rec.data.get("ruleState") == "ENABLE":
            ct_a = rec.data["ruleContext"]["safeSpacing"][0]["content"]
            assert ct_a[7][0] == 8.0 and ct_a[11][0] == 8.0


def test_upgrade_resistor_embeds_footprint_and_polish_avoids_foreign_vias(tmp_path: Path) -> None:
    """upgrade_resistor_package_and_bom embeds FOOTPRINT into .esch2; RF polish avoids foreign vias & nudges rule-violating GND vias."""
    from rf_pilot.engine.rf_board_polish import polish_rf_net_cpwg_and_geometry, upgrade_resistor_package_and_bom
    from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2

    _, esch, epcb = _make_passive_rf_project(tmp_path / "upg_emb_via", with_asymmetric_rule=True)
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","RF_ANT"]]', 268, {"partitionId": "", "ruleSelect": ["NET", "RF_ANT"], "ruleKeyValue": {"SAFE": "RF_SAFE_CLR"}, "ruleOrder": 1, "copperValue": {}, "innerPlaneValue": {}}),
        _rec("POUR", "pour_top_gnd", 270, {"layerId": 1, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("POUR", "pour_bot_gnd", 271, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("PAD", "p_rf1", 272, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 400.0, "centerY": 800.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 30.0}}),
        _rec("PAD", "p_rf2", 273, {"layerId": 1, "num": "2", "netName": "RF_ANT", "centerX": 800.0, "centerY": 800.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 30.0}}),
        _rec("LINE", "rf_near_via", 274, {"layerId": 1, "netName": "RF_ANT", "width": 10.0, "startX": 400.0, "startY": 800.0, "endX": 800.0, "endY": 800.0}),
        # Foreign GND via 18 mil from rf_near_via centerline (dia=24, r=12 -> edge-to-center=6 mil -> clamps width below 39 mil)
        _rec("VIA", "v_close_rf", 275, {"centerX": 600.0, "centerY": 825.0, "netName": "GND", "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        # Rule-violating isolated GND via 6 mil from p_rf1 edge
        _rec("VIA", "v_bad_pad", 276, {"centerX": 400.0, "centerY": 833.0, "netName": "GND", "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    sdoc = parse_esch2(esch)
    patcher = SafeEpcb2Patcher(doc)
    spatcher = SafeEschPatcher(sdoc)

    res_p = polish_rf_net_cpwg_and_geometry(doc, patcher, "RF_ANT", freq_ghz=2.45, target_z0_ohm=50.0, coplanar_gap_mil=8.0)
    assert res_p["converted_poly_count"] >= 0
    # v_bad_pad must be nudged clear of p_rf1
    assert math.hypot(doc.vias["v_bad_pad"].center_x - 400.0, doc.vias["v_bad_pad"].center_y - 800.0) >= 35.0
    # RF lines stay clear of v_close_rf
    for ln in doc.net_lines("RF_ANT"):
        from shapely.geometry import LineString, Point
        d_edge = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(Point(doc.vias["v_close_rf"].center_x, doc.vias["v_close_rf"].center_y))
        assert d_edge >= 0.5 * ln.width + 12.0 + 5.9

    upg = upgrade_resistor_package_and_bom(doc, patcher, spatcher, {"designator": "R1", "target_package": "1206", "lcsc_id": "C17989", "mpn": "1206W4F511JT5E", "value": "51.1Ω"})
    assert upg["applied"] is True
    out_dir = tmp_path / "upg_out"
    patcher.write_to_project(out_dir, sch_patchers=spatcher)
    sdoc_after = parse_esch2(out_dir / "sch" / "Schematic1" / "P1.esch2")
    assert upg["footprint_uuid"] in sdoc_after.footprint_uuids


def test_pcb_patcher_avoids_trailing_tombstone_eof_and_multi_branch_split_anchors(tmp_path: Path) -> None:
    """SafeEpcb2Patcher never writes trailing ||| at EOF; multi-branch split anchors each 0R near its own centroid."""
    from rf_pilot.engine.net_split_surgery import SeriesBranchSpec, SeriesSplitSpec, split_net_insert

    _, _, epcb = _make_passive_rf_project(tmp_path / "eof_and_branch", board_w_mil=2000.0, board_h_mil=1400.0)
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.append(_rec("STRING", "s_eof_del", 280, {"layerId": 3, "text": "DEL", "x": 300.0, "y": 300.0, "fontSize": 36.0, "strokeWidth": 5.0}))
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    patcher._pending_lines.append(patcher._format_record("STRING", "s_eof_del", patcher._alloc_ticket(), None))
    out_pcb = patcher.write_to_project(tmp_path / "eof_out")
    out_lines = out_pcb.read_text(encoding="utf-8").splitlines()
    assert not out_lines[-1].rstrip().endswith("|||")
    assert out_lines[-1].rstrip().endswith("|")

    # Multi-branch split across two distant downstream destinations (> 500 mil apart)
    raw_b = epcb.read_text(encoding="utf-8").splitlines()
    raw_b.extend([
        _rec("PAD", "j1_src", 290, {"layerId": 1, "num": "1", "netName": "5V_BUS", "centerX": 300.0, "centerY": 900.0, "defaultPad": {"type": "RECT", "width": 32.0, "height": 32.0}}),
        _rec("COMPONENT", "c_ua", 291, {"layerId": 1, "x": 450.0, "y": 300.0, "angle": 0.0, "attrs": {"Designator": "U_A"}}),
        _rec("PAD", "c_ua_p1", 292, {"layerId": 1, "num": "1", "netName": "5V_BUS", "centerX": 450.0, "centerY": 300.0, "defaultPad": {"type": "RECT", "width": 32.0, "height": 32.0}}),
        _rec("COMPONENT", "c_ub", 293, {"layerId": 1, "x": 1450.0, "y": 300.0, "angle": 0.0, "attrs": {"Designator": "U_B"}}),
        _rec("PAD", "c_ub_p1", 294, {"layerId": 1, "num": "1", "netName": "5V_BUS", "centerX": 1450.0, "centerY": 300.0, "defaultPad": {"type": "RECT", "width": 32.0, "height": 32.0}}),
    ])
    epcb.write_text("\n".join(raw_b) + "\n", encoding="utf-8", newline="\n")
    doc_b = parse_epcb2(epcb)
    p_b = SafeEpcb2Patcher(doc_b)
    spec = SeriesSplitSpec(
        source_net="5V_BUS",
        new_upstream_net="5V_BUS",
        anchor_pins=[("J1", "1")],
        branches=[
            SeriesBranchSpec(new_downstream_net="5V_BR_A", downstream_pins=[("U_A", "1")], insert_components=[{"role": "resistor", "value": "0Ω", "package": "0603", "lcsc_id": "C21189"}]),
            SeriesBranchSpec(new_downstream_net="5V_BR_B", downstream_pins=[("U_B", "1")], insert_components=[{"role": "resistor", "value": "0Ω", "package": "0603", "lcsc_id": "C21189"}]),
        ],
    )
    res_s = split_net_insert(doc_b, p_b, None, spec, route_after=True)
    assert res_s["ok"] is True
    assert len(res_s["inserted_components"]) == 2
    assert abs(res_s["inserted_components"][0]["x"] - res_s["inserted_components"][1]["x"]) >= 400.0
    assert all(res_s["routed_nets"].values())


def test_gnd_via_th_hole_clearance_nudged_and_new_stitching_never_violates(tmp_path: Path) -> None:
    """GND via inside a same-net GND TH pad holeClearance keepout is nudged/pruned; new stitching vias stay outside TH drill keepout."""
    from rf_pilot.engine.fixer import apply_rf_optimization
    from rf_pilot.engine.rf_board_polish import nudge_rule_violating_gnd_vias, resolve_hole_clearance_mil

    _, _, epcb = _make_passive_rf_project(tmp_path / "th_hole_clr")
    raw = epcb.read_text(encoding="utf-8").splitlines()
    raw.extend([
        _rec("RULE", '["RULE","OTHER","otherClearance"]', 300, {"ruleState": "DEFAULT", "ruleContext": {"unit": "mm", "deviceClearance": 0, "thru2SmdClearance": 0, "holeClearance": 11.811}}),
        _rec("POUR", "p_l2_g", 301, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1780, 20, 1780, 1180, 20, 1180, 20, 20]]}),
        _rec("PAD", "th_sma_gnd", 302, {"layerId": 12, "num": "3", "netName": "GND", "centerX": 400.0, "centerY": 800.0, "defaultPad": {"type": "ELLIPSE", "width": 98.4, "height": 98.4}, "hole": {"type": "ELLIPSE", "width": 59.056, "height": 59.056}}),
        _rec("PAD", "rf_a", 303, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 460.0, "centerY": 720.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 30.0}}),
        _rec("PAD", "rf_b", 304, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 760.0, "centerY": 720.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 30.0}}),
        _rec("LINE", "rf_ln", 305, {"layerId": 1, "netName": "RF_ANT", "width": 14.0, "startX": 460.0, "startY": 720.0, "endX": 760.0, "endY": 720.0}),
        # Offending NORMAL GND via inside TH pad outer rim (dist=42 mil < 29.528 + 6.0 + 11.811 = 47.34 mil!)
        _rec("VIA", "v_in_th_rim", 306, {"centerX": 442.0, "centerY": 800.0, "netName": "GND", "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
    ])
    epcb.write_text("\n".join(raw) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res_n = nudge_rule_violating_gnd_vias(doc, patcher)
    assert res_n["nudged_count"] + res_n["deleted_count"] >= 1
    eff_hc = resolve_hole_clearance_mil(doc)
    for v in doc.vias.values():
        assert math.hypot(v.center_x - 400.0, v.center_y - 800.0) >= 29.528 + 0.5 * v.hole_diameter + eff_hc - 0.1

    fix_res = apply_rf_optimization(parse_epcb2(epcb), tmp_path / "th_hole_out", net_name="RF_ANT", freq_ghz=2.45)
    patched_doc = parse_epcb2(fix_res.output_epcb2)
    for v in patched_doc.vias.values():
        assert math.hypot(v.center_x - 400.0, v.center_y - 800.0) >= 29.528 + 0.5 * v.hole_diameter + eff_hc - 0.1
