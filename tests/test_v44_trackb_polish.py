"""Dedicated non-LAB synthetic unit tests for Track B final upstream convergence fixes:
1. `apply_tie_floating_pot_terminal` removes orphan `NO_CONNECT` (`X`) records on wired pins.
2. `add_subcircuit` auto-labels anonymous `$*` core wires so SCH & PCB parity is 100%.
3. `5.0 mil` SCH grid snapping on new parts/flags/labels while preserving off-grid existing pin connectivity.
4. `_find_free_pcb_site_with_angle` guarantees 0% body overlap (`>= 12 mil` courtyard) and triggers board expansion.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from shapely.geometry import box as shapely_box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.interface_expansion import execute_interface_expansion
from rf_pilot.engine.net_split_surgery import (
    SeriesBranchSpec,
    SeriesSplitSpec,
    _find_free_pcb_site_with_angle,
    apply_tie_floating_pot_terminal,
    split_net_insert,
)
from rf_pilot.eprj3.geometry import component_body_box
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def test_tie_floating_pot_removes_no_connect_x(tmp_path: Path) -> None:
    """apply_tie_floating_pot_terminal deletes/tombstones NO_CONNECT (X) on Pin 3 and ties Pin 3->2 solidly."""
    sch_p, pcb_p = tmp_path / "pot_nc.esch2", tmp_path / "pot_nc.epcb2"
    sym_pot, dev_pot = "sym_pot_nc", "dev_pot_nc"

    def _pin(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10.0, "rotation": rot, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "p_root", "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False}),
            _rec("ATTR", f"{pid}k", tk + 2, {"partId": "p_root", "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False}),
        ]

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_pot}),
        _rec("META", "META", 2, {"title": "POT3", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 4, {"BBOX": [-15, -20, 15, 20], "title": ""}),
        *_pin("pp1", 5, -25.0, -10.0, 180, "1", "1"),
        *_pin("pp2", 8, 25.0, 0.0, 0, "2", "2"),
        *_pin("pp3", 11, -25.0, 10.0, 180, "3", "3"),
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "DEVICE", "uuid": dev_pot}),
        _rec("META", "META", 16, {"title": "POT3", "source": "lcsc", "attributes": {"Symbol": sym_pot}}),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_nc"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_r3", 25, {"partId": "p_root", "x": 300.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_r3d", 26, {"parentId": "c_r3", "key": "Device", "value": dev_pot, "valueVisible": False}),
        _rec("ATTR", "a_r3s", 27, {"parentId": "c_r3", "key": "Symbol", "value": sym_pot, "valueVisible": False}),
        _rec("ATTR", "a_r3n", 28, {"parentId": "c_r3", "key": "Designator", "value": "R3", "valueVisible": True, "x": 290.0, "y": -430.0, "fontSize": 10.0}),
        _rec("ATTR", "nc_p3", 29, {"parentId": "c_r3-pp3", "key": "NO_CONNECT", "value": "yes", "x": 275.0, "y": -390.0, "valueVisible": False}),
        _rec("WIRE", "w_wip", 30, {"line": ["ln_wip"]}),
        _rec("LINE", "ln_wip", 31, {"lineGroup": "w_wip", "startX": 325.0, "startY": -400.0, "endX": 380.0, "endY": -400.0}),
        _rec("ATTR", "aw_wip", 32, {"parentId": "w_wip", "key": "NET", "value": "ADJ_WIPER", "valueVisible": True, "x": 345.0, "y": -412.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_pot_nc"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 4, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "e_bo", 5, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "p_r3", 10, {"layerId": 1, "x": 400.0, "y": 400.0, "angle": 0.0, "footprintName": "POT3", "attrs": {"Designator": "R3"}}),
        _rec("PAD", "p_r3.1", 11, {"layerId": 1, "num": "1", "netName": "VCC", "centerX": 350.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_r3.2", 12, {"layerId": 1, "num": "2", "netName": "ADJ_WIPER", "centerX": 400.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_r3.3", 13, {"layerId": 1, "num": "3", "netName": "$1N13", "centerX": 450.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    doc, sdoc = parse_epcb2(pcb_p), parse_esch2(sch_p)
    patcher, sp = SafeEpcb2Patcher(doc), SafeEschPatcher(sdoc)
    res = apply_tie_floating_pot_terminal(doc, patcher, sp, {"designator": "R3", "floating_pin": "3", "wiper_pin": "2"})
    assert res["ok"] is True

    out_sch = tmp_path / "pot_nc_out.esch2"
    sp.write_to_file(out_sch)
    re_sdoc = parse_esch2(out_sch)
    nc_left = [
        r for pinfo in re_sdoc.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("key") == "NO_CONNECT"
    ]
    assert nc_left == []
    pn = re_sdoc.get_component_pin_nets("R3")
    assert pn.get("2") == "ADJ_WIPER" and pn.get("3") == "ADJ_WIPER"


def test_add_subcircuit_labels_anonymous_core_wire(tmp_path: Path) -> None:
    """add_subcircuit attaching to an anonymous $1N11 net labels the core L1.2-R1.1 WIRE so SCH & PCB match."""
    proj_dir = tmp_path / "anon_proj"
    (proj_dir / "sch" / "Schematic1").mkdir(parents=True)
    (proj_dir / "pcb").mkdir(parents=True)
    eprj3 = proj_dir / "project.eprj3"
    esch = proj_dir / "sch" / "Schematic1" / "P1.esch2"
    epcb = proj_dir / "pcb" / "PCB1.epcb2"
    eprj3.write_text(json.dumps({"schematics": ["sch/Schematic1/P1.esch2"], "pcbs": ["pcb/PCB1.epcb2"]}), encoding="utf-8")

    sym_2p, dev_l, dev_r, fp_0603 = "sym_2p_an", "dev_l_an", "dev_r_an", "fp_0603_an"
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_2p}),
        _rec("META", "META", 2, {"title": "TWO_P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 4, {"BBOX": [-15, -10, 15, 10], "title": ""}),
        _rec("PIN", "p1", 5, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 5, "display": True, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 180, "pinShape": "NONE"}),
        _rec("ATTR", "p1n", 6, {"partId": "p_root", "parentId": "p1", "key": "Pin Name", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "p1k", 7, {"partId": "p_root", "parentId": "p1", "key": "Pin Number", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("PIN", "p2", 8, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 8, "display": True, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("ATTR", "p2n", 9, {"partId": "p_root", "parentId": "p2", "key": "Pin Name", "value": "2", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "p2k", 10, {"partId": "p_root", "parentId": "p2", "key": "Pin Number", "value": "2", "keyVisible": False, "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": dev_l}),
        _rec("META", "META", 13, {"title": "L1", "source": "lcsc", "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "DEVICE", "uuid": dev_r}),
        _rec("META", "META", 15, {"title": "R1", "source": "lcsc", "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 16, {"docType": "FOOTPRINT", "uuid": fp_0603}),
        _rec("META", "META", 17, {"title": "0603"}),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_anon"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_l1", 25, {"partId": "p_root", "x": 200.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "al1d", 26, {"parentId": "c_l1", "key": "Device", "value": dev_l, "valueVisible": False}),
        _rec("ATTR", "al1s", 27, {"parentId": "c_l1", "key": "Symbol", "value": sym_2p, "valueVisible": False}),
        _rec("ATTR", "al1n", 28, {"parentId": "c_l1", "key": "Designator", "value": "L1", "valueVisible": True, "x": 190.0, "y": -415.0, "fontSize": 10.0}),
        _rec("COMPONENT", "c_r1", 29, {"partId": "p_root", "x": 340.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ar1d", 30, {"parentId": "c_r1", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "ar1s", 31, {"parentId": "c_r1", "key": "Symbol", "value": sym_2p, "valueVisible": False}),
        _rec("ATTR", "ar1n", 32, {"parentId": "c_r1", "key": "Designator", "value": "R1", "valueVisible": True, "x": 330.0, "y": -415.0, "fontSize": 10.0}),
        # Anonymous core wire connecting L1.2 (220, -400) to R1.1 (320, -400) with NO NET attr!
        _rec("WIRE", "w_anon", 33, {"line": ["ln_anon"]}),
        _rec("LINE", "ln_anon", 34, {"lineGroup": "w_anon", "startX": 220.0, "startY": -400.0, "endX": 320.0, "endY": -400.0}),
    ]
    esch.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_anon"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 4, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "e_bo", 5, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1200.0, 1600.0, 1200.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "p_l1", 10, {"layerId": 1, "x": 300.0, "y": 400.0, "angle": 0.0, "footprintName": "0603", "attrs": {"Designator": "L1", "Footprint": fp_0603}}),
        _rec("PAD", "p_l1.1", 11, {"layerId": 1, "num": "1", "netName": "VIN", "centerX": 280.0, "centerY": 400.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_l1.2", 12, {"layerId": 1, "num": "2", "netName": "$1N11", "centerX": 320.0, "centerY": 400.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "p_r1", 13, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "footprintName": "0603", "attrs": {"Designator": "R1", "Footprint": fp_0603}}),
        _rec("PAD", "p_r1.1", 14, {"layerId": 1, "num": "1", "netName": "$1N11", "centerX": 480.0, "centerY": 400.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
        _rec("PAD", "p_r1.2", 15, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 520.0, "centerY": 400.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
    ]
    epcb.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    res = execute_interface_expansion(
        eprj3,
        output_dir=tmp_path / "anon_out",
        confirmed=True,
        validate_erc_drc=False,
        actions=[
            {
                "type": "add_subcircuit",
                "name": "HF_BYPASS",
                "components": [
                    {"role": "capacitor", "prefix": "C", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "pins": {"1": "$1N11", "2": "GND"}}
                ],
            }
        ],
    )
    assert res["ok"] is True
    re_sch = parse_esch2(Path(res["output_esch2"]))
    assert re_sch.wires["w_anon"].net_name == "$1N11"
    assert re_sch.wires["w_anon"].net_attr_raw is not None
    assert re_sch.get_component_pin_nets("L1").get("2") == "$1N11"
    assert re_sch.get_component_pin_nets("R1").get("1") == "$1N11"
    added_c = next(c for c in re_sch.components.values() if (c.designator or "").startswith("C"))
    assert "$1N11" in re_sch.get_component_pin_nets(added_c.id).values()


def test_sch_5mil_grid_snap_preserves_wire_connectivity(tmp_path: Path) -> None:
    """New SCH parts/flags/labels snap to 5-mil grid while preserving off-grid existing user pin connections."""
    sch_p = tmp_path / "grid5.esch2"
    sym_1p, dev_1p = "sym_1p_g5", "dev_1p_g5"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_1p}),
        _rec("META", "META", 2, {"title": "PIN1", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 4, {"BBOX": [-5, -5, 5, 5], "title": ""}),
        _rec("PIN", "p1", 5, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 5, "display": True, "x": 0.0, "y": 0.0, "length": 0.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("ATTR", "p1n", 6, {"partId": "p_root", "parentId": "p1", "key": "Pin Name", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "p1k", 7, {"partId": "p_root", "parentId": "p1", "key": "Pin Number", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_1p}),
        _rec("META", "META", 11, {"title": "PIN1", "source": "lcsc", "attributes": {"Symbol": sym_1p}}),
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "SCH_PAGE", "uuid": "sh_g5"}),
        _rec("META", "META", 16, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 17, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # Intentionally off-5-mil existing component pin at (312.0, -403.0)
        _rec("COMPONENT", "c_off", 20, {"partId": "p_root", "x": 312.0, "y": -403.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_off_d", 21, {"parentId": "c_off", "key": "Device", "value": dev_1p, "valueVisible": False}),
        _rec("ATTR", "a_off_s", 22, {"parentId": "c_off", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
        _rec("ATTR", "a_off_n", 23, {"parentId": "c_off", "key": "Designator", "value": "U1", "valueVisible": True, "x": 300.0, "y": -420.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.add_passive_component("R9", "10k", "0603", "C25804", "0603WAF1002T5E", 513.0, -307.0, "VIN_G5", "GND")
    sp.add_power_rail_flag(612.0, -214.0, "VIN_G5", is_gnd=False)
    sp.add_wire([(312.0, -403.0), (342.0, -403.0)], net_name="CORE_SIG")

    out_p = tmp_path / "grid5_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    r9 = re_sdoc.get_component("R9")
    assert r9 is not None and abs(r9.x % 5.0) < 1e-6 and abs(r9.y % 5.0) < 1e-6
    assert re_sdoc.get_component_pin_nets("U1").get("1") == "CORE_SIG"
    for w in re_sdoc.wires.values():
        if w.net_attr_raw and w.net_attr_raw.get("x") is not None and w.net_attr_raw.get("y") is not None:
            assert abs(float(w.net_attr_raw["x"]) % 5.0) < 1e-6
            assert abs(float(w.net_attr_raw["y"]) % 5.0) < 1e-6


def test_find_free_pcb_site_zero_body_overlap_triggers_board_expand(tmp_path: Path) -> None:
    """Packed PCB triggers expand_board_outline_for_fit and guarantees 0% body overlap (>= 12 mil courtyard)."""
    pcb_p = tmp_path / "packed.epcb2"
    fp_u = "fp_packed_u1"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": fp_u}),
        _rec("META", "META", 2, {"title": "BIG_MOD"}),
        _rec("PAD", "p1", 3, {"layerId": 1, "num": "1", "centerX": -100, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("PAD", "p2", 4, {"layerId": 1, "num": "2", "centerX": 100, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("POLY", "s1", 5, {"layerId": 3, "width": 6, "path": [-140, -140, "L", -140, 140, 140, 140, 140, -140, -140, -140]}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_packed"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 12, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 13, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo1", 14, {"layerId": 11, "width": 10, "path": ["R", 0, 400.0, 400.0, 400.0, 0, 0]}),
        _rec("COMPONENT", "u_big", 15, {"layerId": 1, "x": 200.0, "y": 200.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": fp_u}}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    px, py, ang, exp_info = _find_free_pcb_site_with_angle(
        doc, patcher, (200.0, 200.0), half_w_mil=55.0, half_h_mil=35.0, allow_board_expand=True
    )
    assert exp_info is not None
    hw, hh = (35.0, 55.0) if ang in (90.0, 270.0) else (55.0, 35.0)
    placed_box = shapely_box(px - hw, py - hh, px + hw, py + hh)
    for c in doc.components.values():
        cbox = shapely_box(*component_body_box(doc, c)).buffer(11.9)
        assert not placed_box.intersects(cbox)


def _mk_2pin_sym_dev(sym_u: str, dev_u: str, title: str, fp_u: str, tk0: int) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", tk0, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", tk0 + 1, {"title": title, "source": "lcsc", "docType": 2}),
        _rec("CANVAS", "CANVAS", tk0 + 2, {"originX": 0, "originY": 0}),
        _rec("PART", f"pr_{sym_u}", tk0 + 3, {"BBOX": [-10, -8, 10, 8], "title": ""}),
        _rec("PIN", "p1", tk0 + 4, {"partId": f"pr_{sym_u}", "groupId": "", "locked": False, "zIndex": 5, "display": True, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("ATTR", "p1n", tk0 + 5, {"partId": f"pr_{sym_u}", "parentId": "p1", "key": "Pin Name", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "p1k", tk0 + 6, {"partId": f"pr_{sym_u}", "parentId": "p1", "key": "Pin Number", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("PIN", "p2", tk0 + 7, {"partId": f"pr_{sym_u}", "groupId": "", "locked": False, "zIndex": 8, "display": True, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 180, "pinShape": "NONE"}),
        _rec("ATTR", "p2n", tk0 + 8, {"partId": f"pr_{sym_u}", "parentId": "p2", "key": "Pin Name", "value": "2", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "p2k", tk0 + 9, {"partId": f"pr_{sym_u}", "parentId": "p2", "key": "Pin Number", "value": "2", "keyVisible": False, "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", tk0 + 10, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", tk0 + 11, {"title": title, "source": "lcsc", "attributes": {"Symbol": sym_u, "Footprint": fp_u}}),
    ]


def _mk_2pin_fp(fp_u: str, tk0: int) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", tk0, {"docType": "FOOTPRINT", "uuid": fp_u}),
        _rec("META", "META", tk0 + 1, {"title": "0603"}),
        _rec("PAD", "pad1", tk0 + 2, {"layerId": 1, "num": "1", "centerX": -25, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "pad2", tk0 + 3, {"layerId": 1, "num": "2", "centerX": 25, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]


def test_nudge_component_rewire_strictly_orthogonal_no_diagonals(tmp_path: Path) -> None:
    """Overlappin nudge re-wire emits 2-segment orthogonal L-wires instead of diagonal segments."""
    sch_p, pcb_p = tmp_path / "ortho.esch2", tmp_path / "ortho.epcb2"
    sym_u, dev_u, fp_u = "sym_or_1", "dev_or_1", "fp_or_1"
    pcb_lines = _mk_2pin_fp(fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_ortho"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 12, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo", 13, {"layerId": 11, "width": 10, "path": ["R", 0, 800.0, 800.0, 800.0, 0, 0]}),
        _rec("COMPONENT", "cp1", 14, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "P1", "Footprint": fp_u}}),
        _rec("NET", '["NET","5V"]', 15, {}),
        _rec("NET", '["NET","GND"]', 16, {}),
        _rec("PAD", "cp1_p1", 17, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 175.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cp1_p2", 18, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 225.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cc5", 19, {"layerId": 1, "x": 450.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "C5", "Footprint": fp_u}}),
        _rec("PAD", "cc5_p1", 20, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 425.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cc5_p2", 21, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 475.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]
    # Place P1.2 (280+20=300, -400) and C5.2 (280+20=300, -400) at exact overlapping XY!
    sch_lines = _mk_2pin_sym_dev(sym_u, dev_u, "P2", fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_or"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "sc_p1", 23, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 24, {"parentId": "sc_p1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 25, {"parentId": "sc_p1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1n", 26, {"parentId": "sc_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 270.0, "y": -420.0, "fontSize": 10.0}),
        _rec("COMPONENT", "sc_c5", 27, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac5d", 28, {"parentId": "sc_c5", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac5s", 29, {"parentId": "sc_c5", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac5n", 30, {"parentId": "sc_c5", "key": "Designator", "value": "C5", "valueVisible": True, "x": 270.0, "y": -380.0, "fontSize": 10.0}),
        _rec("WIRE", "w_gnd", 31, {"zIndex": 12}),
        _rec("LINE", "lg1", 32, {"startX": 260.0, "startY": -400.0, "endX": 220.0, "endY": -400.0, "lineGroup": "w_gnd"}),
        _rec("ATTR", "ag1", 33, {"parentId": "w_gnd", "key": "NET", "value": "GND", "valueVisible": True, "x": 240.0, "y": -412.0}),
        _rec("WIRE", "w_5v", 34, {"zIndex": 12}),
        _rec("LINE", "l51", 35, {"startX": 300.0, "startY": -400.0, "endX": 340.0, "endY": -400.0, "lineGroup": "w_5v"}),
        _rec("ATTR", "a51", 36, {"parentId": "w_5v", "key": "NET", "value": "5V", "valueVisible": True, "x": 320.0, "y": -412.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    sdoc = parse_esch2(sch_p)
    patcher = SafeEpcb2Patcher(doc)
    sp = SafeEschPatcher(sdoc)
    spec = SeriesSplitSpec(
        source_net="5V", new_upstream_net="5V",
        branches=[SeriesBranchSpec(new_downstream_net="5V_OUT", downstream_pins=[("C5", "2")], insert_components=[{
            "role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E",
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
        }], shunt_components=[])],
        include_led=False, anchor_pins=[("P1", "2")],
    )
    split_net_insert(doc, patcher, sp, spec, route_after=False)
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)
    for wg in re_sdoc.wires.values():
        for seg in wg.segments:
            assert abs(seg.start_x - seg.end_x) <= 1e-4 or abs(seg.start_y - seg.end_y) <= 1e-4, f"Diagonal wire found: {seg}"
    assert re_sdoc.get_component_pin_nets("C5").get("1") == "GND"
    assert re_sdoc.get_component_pin_nets("C5").get("2") == "5V_OUT"


def test_power_rail_flag_emits_netflag_component_zero_open_wires(tmp_path: Path) -> None:
    """add_power_rail_flag emits a 1-pin non-BOM NetFlag COMPONENT (no floating wire) & resolves nets cleanly."""
    reshape_sch = Path(__file__).resolve().parents[1] / "cases" / "full_board_reshape_4layer" / "sch" / "Schematic1" / "P1.esch2"
    sdoc = parse_esch2(reshape_sch)
    orig_wires = set(sdoc.wires.keys())
    sp = SafeEschPatcher(sdoc)
    f_vcc = sp.add_power_rail_flag(520.0, 560.0, "3V3", is_gnd=False)
    f_gnd = sp.add_power_rail_flag(640.0, 520.0, "GND", is_gnd=True)
    out_sch = sp.write_to_file(tmp_path / "nf_out.esch2")
    re_sdoc = parse_esch2(out_sch)
    assert set(re_sdoc.wires.keys()) == orig_wires
    for res, net in ((f_vcc, "3V3"), (f_gnd, "GND")):
        comp = re_sdoc.components.get(res["component_id"])
        assert comp is not None and comp.is_net_flag and comp.global_net_name == net
        dmeta = (re_sdoc.device_meta.get(comp.device_uuid) or {}).get("attributes") or {}
        assert dmeta.get("Add into BOM") == "no" and dmeta.get("Convert to PCB") == "no"
        assert re_sdoc.resolve_net_at_point(*res["origin"]) == net
    if detect_lceda_executable() is not None:
        fv = LcedaCli().format_validate(out_sch)
        assert fv.ok and fv.error_count == 0, fv.problems


def test_unnamed_anon_pcb_net_core_wire_auto_labeled(tmp_path: Path) -> None:
    """Unnamed core wire touching PCB `$1N15` pads (`C1.2 / U1.1`) gets auto-labeled during split_net_insert."""
    sch_p, pcb_p = tmp_path / "anon_core.esch2", tmp_path / "anon_core.epcb2"
    sym_u, dev_u, fp_u = "sym_ac_1", "dev_ac_1", "fp_ac_1"
    pcb_lines = _mk_2pin_fp(fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_ac"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 12, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo", 13, {"layerId": 11, "width": 10, "path": ["R", 0, 800.0, 800.0, 800.0, 0, 0]}),
        _rec("COMPONENT", "cp1", 14, {"layerId": 1, "x": 150.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "P1", "Footprint": fp_u}}),
        _rec("PAD", "cp1_p1", 15, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 125.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cp1_p2", 16, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 175.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cc1", 17, {"layerId": 1, "x": 350.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "C1", "Footprint": fp_u}}),
        _rec("PAD", "cc1_p1", 18, {"layerId": 1, "num": "1", "netName": "5V", "centerX": 325.0, "centerY": 400.0, "parentId": "cc1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cc1_p2", 19, {"layerId": 1, "num": "2", "netName": "$1N15", "centerX": 375.0, "centerY": 400.0, "parentId": "cc1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cu1", 20, {"layerId": 1, "x": 550.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": fp_u}}),
        _rec("PAD", "cu1_p1", 21, {"layerId": 1, "num": "1", "netName": "$1N15", "centerX": 525.0, "centerY": 400.0, "parentId": "cu1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cu1_p2", 22, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 575.0, "centerY": 400.0, "parentId": "cu1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]
    sch_lines = _mk_2pin_sym_dev(sym_u, dev_u, "P2", fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_ac"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "sp1", 23, {"partId": f"pr_{sym_u}", "x": 160.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 24, {"parentId": "sp1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 25, {"parentId": "sp1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1n", 26, {"parentId": "sp1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 150.0, "y": -420.0, "fontSize": 10.0}),
        _rec("COMPONENT", "sc1", 27, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac1d", 28, {"parentId": "sc1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac1s", 29, {"parentId": "sc1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac1n", 30, {"parentId": "sc1", "key": "Designator", "value": "C1", "valueVisible": True, "x": 270.0, "y": -420.0, "fontSize": 10.0}),
        _rec("COMPONENT", "su1", 31, {"partId": f"pr_{sym_u}", "x": 400.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au1d", 32, {"parentId": "su1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "au1s", 33, {"parentId": "su1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "au1n", 34, {"parentId": "su1", "key": "Designator", "value": "U1", "valueVisible": True, "x": 390.0, "y": -420.0, "fontSize": 10.0}),
        _rec("WIRE", "w5v", 35, {"zIndex": 12}),
        _rec("LINE", "l5", 36, {"startX": 180.0, "startY": -400.0, "endX": 260.0, "endY": -400.0, "lineGroup": "w5v"}),
        _rec("ATTR", "a5", 37, {"parentId": "w5v", "key": "NET", "value": "5V", "valueVisible": True, "x": 220.0, "y": -412.0}),
        # Unnamed core wire connecting C1.2 (300, -400) and U1.1 (380, -400)
        _rec("WIRE", "w_anon15", 38, {"zIndex": 12}),
        _rec("LINE", "la15", 39, {"startX": 300.0, "startY": -400.0, "endX": 380.0, "endY": -400.0, "lineGroup": "w_anon15"}),
        _rec("ATTR", "aa15", 40, {"parentId": "w_anon15", "key": "NET", "value": "", "valueVisible": True, "x": 340.0, "y": -400.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    doc, sdoc = parse_epcb2(pcb_p), parse_esch2(sch_p)
    spec = SeriesSplitSpec(
        source_net="5V", new_upstream_net="5V",
        branches=[SeriesBranchSpec(new_downstream_net="5V_OUT", downstream_pins=[("C1", "1")], insert_components=[{
            "role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E",
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
        }], shunt_components=[])],
        include_led=False, anchor_pins=[("P1", "2")],
    )
    sp = SafeEschPatcher(sdoc)
    split_net_insert(doc, SafeEpcb2Patcher(doc), sp, spec, route_after=False)
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)
    assert re_sdoc.get_component_pin_nets("C1").get("2") == "$1N15"
    assert re_sdoc.get_component_pin_nets("U1").get("1") == "$1N15"


def test_nudged_capacitor_translates_exclusive_gnd_symbol_and_ports_stubs(tmp_path: Path) -> None:
    """Nudging overlapping C5 shifts its exclusive GND NetFlag by (+50,+40) with 0 bent re-wire & ports split stubs."""
    sch_p, pcb_p = tmp_path / "gnd_nudge.esch2", tmp_path / "gnd_nudge.epcb2"
    sym_u, dev_u, fp_u = "sym_gn_1", "dev_gn_1", "fp_gn_1"
    pcb_lines = _mk_2pin_fp(fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_gn"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 12, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo", 13, {"layerId": 11, "width": 10, "path": ["R", 0, 800.0, 800.0, 800.0, 0, 0]}),
        _rec("COMPONENT", "cp1", 14, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "P1", "Footprint": fp_u}}),
        _rec("PAD", "cp1_p1", 15, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 175.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cp1_p2", 16, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 225.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cc5", 17, {"layerId": 1, "x": 450.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "C5", "Footprint": fp_u}}),
        _rec("PAD", "cc5_p1", 18, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 425.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cc5_p2", 19, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 475.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]
    sch_lines = _mk_2pin_sym_dev(sym_u, dev_u, "C2", fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SYMBOL", "uuid": "sym_gnd_ex"}),
        _rec("META", "META", 21, {"title": "Ground-GND", "docType": 18}),
        _rec("CANVAS", "CANVAS", 22, {"originX": 0, "originY": 0}),
        _rec("PART", "pgnd", 23, {"BBOX": [-10, -19, 10, 0], "title": ""}),
        _rec("PIN", "eg1", 24, {"partId": "pgnd", "x": 0.0, "y": 0.0, "length": 10.0, "rotation": 270}),
        _rec("ATTR", "eg1n", 25, {"partId": "pgnd", "parentId": "eg1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 26, {"docType": "DEVICE", "uuid": "dev_gnd_ex"}),
        _rec("META", "META", 27, {"title": "Ground-GND", "attributes": {"Symbol": "sym_gnd_ex", "Global Net Name": "GND", "Name": "GND"}}),
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "sh_gn"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "sc_p1", 33, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -420.0, "rotation": 270, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 34, {"parentId": "sc_p1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 35, {"parentId": "sc_p1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1n", 36, {"parentId": "sc_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 310.0, "y": -440.0, "fontSize": 10.0}),
        _rec("COMPONENT", "sc_c5", 37, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac5d", 38, {"parentId": "sc_c5", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac5s", 39, {"parentId": "sc_c5", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac5n", 40, {"parentId": "sc_c5", "key": "Designator", "value": "C5", "valueVisible": True, "x": 270.0, "y": -380.0, "fontSize": 10.0}),
        # P1.1 (300,-440) has its own GND wire, while nf_gnd_ex is exclusively on C5.1 (260,-400) -> (240,-400)
        _rec("WIRE", "w_gnd_p1", 400, {"zIndex": 12}),
        _rec("LINE", "lg_p1", 401, {"startX": 300.0, "startY": -440.0, "endX": 300.0, "endY": -460.0, "lineGroup": "w_gnd_p1"}),
        _rec("ATTR", "ag_p1", 402, {"parentId": "w_gnd_p1", "key": "NET", "value": "GND", "valueVisible": True, "x": 300.0, "y": -472.0}),
        # Exclusive GND NetFlag attached ONLY to C5.1 (260, -400) -> (240, -400)
        _rec("COMPONENT", "nf_gnd_ex", 41, {"partId": "pgnd", "x": 240.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "anfd", 42, {"parentId": "nf_gnd_ex", "key": "Device", "value": "dev_gnd_ex", "valueVisible": False}),
        _rec("ATTR", "anfs", 43, {"parentId": "nf_gnd_ex", "key": "Symbol", "value": "sym_gnd_ex", "valueVisible": False}),
        _rec("ATTR", "anfg", 44, {"parentId": "nf_gnd_ex", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
        _rec("ATTR", "anfn", 45, {"parentId": "nf_gnd_ex", "key": "Name", "value": "GND", "valueVisible": True, "x": 240.0, "y": -375.0}),
        _rec("WIRE", "w_gnd_ex", 46, {"zIndex": 12}),
        _rec("LINE", "lg_ex", 47, {"startX": 260.0, "startY": -400.0, "endX": 240.0, "endY": -400.0, "lineGroup": "w_gnd_ex"}),
        _rec("ATTR", "ag_ex", 48, {"parentId": "w_gnd_ex", "key": "NET", "value": "", "valueVisible": False}),
        _rec("WIRE", "w_5v_sh", 49, {"zIndex": 12}),
        _rec("LINE", "l5v_sh", 50, {"startX": 300.0, "startY": -400.0, "endX": 340.0, "endY": -400.0, "lineGroup": "w_5v_sh"}),
        _rec("ATTR", "a5v_sh", 51, {"parentId": "w_5v_sh", "key": "NET", "value": "5V", "valueVisible": True, "x": 320.0, "y": -412.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    doc, sdoc = parse_epcb2(pcb_p), parse_esch2(sch_p)
    spec = SeriesSplitSpec(
        source_net="5V", new_upstream_net="5V",
        branches=[SeriesBranchSpec(new_downstream_net="5V_VCO", downstream_pins=[("C5", "2")], insert_components=[{
            "role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E",
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
        }], shunt_components=[])],
        include_led=False, anchor_pins=[("P1", "2")],
    )
    sp = SafeEschPatcher(sdoc)
    split_net_insert(doc, SafeEpcb2Patcher(doc), sp, spec, route_after=False)
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)

    c5, gnd_nf = re_sdoc.get_component("C5"), re_sdoc.components.get("nf_gnd_ex")
    assert c5 is not None and gnd_nf is not None
    assert (c5.x, c5.y) == (330.0, -360.0)
    assert (gnd_nf.x, gnd_nf.y) == (290.0, -360.0)  # Shifted by exact (+50, +40), 0 bent re-wire!
    gnd_wires = [w for w in re_sdoc.wires.values() if any(abs(s.start_y + 360.0) < 0.5 and abs(s.end_y + 360.0) < 0.5 and min(s.start_x, s.end_x) <= 290.1 for s in w.segments)]
    assert len(gnd_wires) == 1 and len(gnd_wires[0].segments) == 1
    # Split stubs on P1.2 (5V) & C5.2 (5V_VCO) terminate in NetFlag COMPONENTs (no dangling gray wire ends)
    nf_nets = {c.global_net_name for c in re_sdoc.components.values() if c.is_net_flag}
    assert {"5V", "5V_VCO"}.issubset(nf_nets)


def test_nudged_capacitor_translates_abutting_gnd_15mil_wire_zero_overlappin(tmp_path: Path) -> None:
    """Directly abutting GND NetFlag on nudged C5.1 moves 15 mil outward with a 15-mil straight WIRE (0 OVERLAPPIN)."""
    sch_p, pcb_p = tmp_path / "gnd_abut.esch2", tmp_path / "gnd_abut.epcb2"
    sym_u, dev_u, fp_u = "sym_ga_1", "dev_ga_1", "fp_ga_1"
    pcb_lines = _mk_2pin_fp(fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_ga"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 12, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo", 13, {"layerId": 11, "width": 10, "path": ["R", 0, 800.0, 800.0, 800.0, 0, 0]}),
        _rec("COMPONENT", "cp1", 14, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "P1", "Footprint": fp_u}}),
        _rec("PAD", "cp1_p1", 15, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 175.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cp1_p2", 16, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 225.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cc5", 17, {"layerId": 1, "x": 450.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "C5", "Footprint": fp_u}}),
        _rec("PAD", "cc5_p1", 18, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 425.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cc5_p2", 19, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 475.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]
    sch_lines = _mk_2pin_sym_dev(sym_u, dev_u, "C2", fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SYMBOL", "uuid": "sym_gnd_ab"}),
        _rec("META", "META", 21, {"title": "Ground-GND", "docType": 18}),
        _rec("CANVAS", "CANVAS", 22, {"originX": 0, "originY": 0}),
        _rec("PART", "pgnd", 23, {"BBOX": [-10, -19, 10, 0], "title": ""}),
        _rec("PIN", "eg1", 24, {"partId": "pgnd", "x": 0.0, "y": 0.0, "length": 10.0, "rotation": 270}),
        _rec("ATTR", "eg1n", 25, {"partId": "pgnd", "parentId": "eg1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 26, {"docType": "DEVICE", "uuid": "dev_gnd_ab"}),
        _rec("META", "META", 27, {"title": "Ground-GND", "attributes": {"Symbol": "sym_gnd_ab", "Global Net Name": "GND", "Name": "GND"}}),
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "sh_ga"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "sc_p1", 33, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -420.0, "rotation": 270, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 34, {"parentId": "sc_p1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 35, {"parentId": "sc_p1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1n", 36, {"parentId": "sc_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 310.0, "y": -440.0, "fontSize": 10.0}),
        _rec("COMPONENT", "sc_c5", 37, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac5d", 38, {"parentId": "sc_c5", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac5s", 39, {"parentId": "sc_c5", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac5n", 40, {"parentId": "sc_c5", "key": "Designator", "value": "C5", "valueVisible": True, "x": 270.0, "y": -380.0, "fontSize": 10.0}),
        _rec("WIRE", "w_gnd_p1", 41, {"zIndex": 12}),
        _rec("LINE", "lg_p1", 42, {"startX": 300.0, "startY": -440.0, "endX": 300.0, "endY": -460.0, "lineGroup": "w_gnd_p1"}),
        _rec("ATTR", "ag_p1", 43, {"parentId": "w_gnd_p1", "key": "NET", "value": "GND", "valueVisible": True, "x": 300.0, "y": -472.0}),
        # Directly abutting GND NetFlag on C5.1 (260, -400) with NO wire!
        _rec("COMPONENT", "nf_gnd_ab", 44, {"partId": "pgnd", "x": 260.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "anfd", 45, {"parentId": "nf_gnd_ab", "key": "Device", "value": "dev_gnd_ab", "valueVisible": False}),
        _rec("ATTR", "anfs", 46, {"parentId": "nf_gnd_ab", "key": "Symbol", "value": "sym_gnd_ab", "valueVisible": False}),
        _rec("ATTR", "anfg", 47, {"parentId": "nf_gnd_ab", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
        _rec("ATTR", "anfn", 48, {"parentId": "nf_gnd_ab", "key": "Name", "value": "GND", "valueVisible": True, "x": 260.0, "y": -375.0}),
        _rec("WIRE", "w_5v_sh", 49, {"zIndex": 12}),
        _rec("LINE", "l5v_sh", 50, {"startX": 300.0, "startY": -400.0, "endX": 340.0, "endY": -400.0, "lineGroup": "w_5v_sh"}),
        _rec("ATTR", "a5v_sh", 51, {"parentId": "w_5v_sh", "key": "NET", "value": "5V", "valueVisible": True, "x": 320.0, "y": -412.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    doc, sdoc = parse_epcb2(pcb_p), parse_esch2(sch_p)
    spec = SeriesSplitSpec(
        source_net="5V", new_upstream_net="5V",
        branches=[SeriesBranchSpec(new_downstream_net="5V_VCO", downstream_pins=[("C5", "2")], insert_components=[{
            "role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E",
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
        }], shunt_components=[])],
        include_led=False, anchor_pins=[("P1", "2")],
    )
    sp = SafeEschPatcher(sdoc)
    split_net_insert(doc, SafeEpcb2Patcher(doc), sp, spec, route_after=False)
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)

    c5, gnd_nf = re_sdoc.get_component("C5"), re_sdoc.components.get("nf_gnd_ab")
    assert c5 is not None and gnd_nf is not None
    c5_p1 = re_sdoc.get_component_pin_tips("C5")["1"]
    assert c5_p1 == (310.0, -360.0)
    assert (gnd_nf.x, gnd_nf.y) == (295.0, -360.0)  # 15 mil outward, NOT overlapping C5.1!
    assert any(
        abs(s.start_x - 310.0) < 0.5 and abs(s.end_x - 295.0) < 0.5 and abs(s.start_y + 360.0) < 0.5
        for w in re_sdoc.wires.values() for s in w.segments
    ) or any(
        abs(s.end_x - 310.0) < 0.5 and abs(s.start_x - 295.0) < 0.5 and abs(s.start_y + 360.0) < 0.5
        for w in re_sdoc.wires.values() for s in w.segments
    )
    assert re_sdoc.get_component_pin_nets("C5").get("1") == "GND"


def test_nudged_capacitor_zero_len_wire_gnd_pushes_15mil_outward(tmp_path: Path) -> None:
    """0-length wire connecting C5.1 & GND NetFlag (len(wgs)==1) still pushes GND 15 mil outward with 15-mil WIRE."""
    sch_p, pcb_p = tmp_path / "gnd_zlen.esch2", tmp_path / "gnd_zlen.epcb2"
    sym_u, dev_u, fp_u = "sym_gz_1", "dev_gz_1", "fp_gz_1"
    pcb_lines = _mk_2pin_fp(fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_gz"}),
        _rec("LAYER", "1", 11, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 12, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo", 13, {"layerId": 11, "width": 10, "path": ["R", 0, 800.0, 800.0, 800.0, 0, 0]}),
        _rec("COMPONENT", "cp1", 14, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "P1", "Footprint": fp_u}}),
        _rec("PAD", "cp1_p1", 15, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 175.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cp1_p2", 16, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 225.0, "centerY": 400.0, "parentId": "cp1", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("COMPONENT", "cc5", 17, {"layerId": 1, "x": 450.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "C5", "Footprint": fp_u}}),
        _rec("PAD", "cc5_p1", 18, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 425.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "cc5_p2", 19, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 475.0, "centerY": 400.0, "parentId": "cc5", "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
    ]
    sch_lines = _mk_2pin_sym_dev(sym_u, dev_u, "C2", fp_u, 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SYMBOL", "uuid": "sym_gnd_zl"}),
        _rec("META", "META", 21, {"title": "Ground-GND", "docType": 18}),
        _rec("CANVAS", "CANVAS", 22, {"originX": 0, "originY": 0}),
        _rec("PART", "pgnd", 23, {"BBOX": [-10, -19, 10, 0], "title": ""}),
        _rec("PIN", "eg1", 24, {"partId": "pgnd", "x": 0.0, "y": 0.0, "length": 10.0, "rotation": 270}),
        _rec("ATTR", "eg1n", 25, {"partId": "pgnd", "parentId": "eg1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 26, {"docType": "DEVICE", "uuid": "dev_gnd_zl"}),
        _rec("META", "META", 27, {"title": "Ground-GND", "attributes": {"Symbol": "sym_gnd_zl", "Global Net Name": "GND", "Name": "GND"}}),
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "sh_gz"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "sc_p1", 33, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -420.0, "rotation": 270, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 34, {"parentId": "sc_p1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 35, {"parentId": "sc_p1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1n", 36, {"parentId": "sc_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 310.0, "y": -440.0, "fontSize": 10.0}),
        _rec("COMPONENT", "sc_c5", 37, {"partId": f"pr_{sym_u}", "x": 280.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac5d", 38, {"parentId": "sc_c5", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac5s", 39, {"parentId": "sc_c5", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac5n", 40, {"parentId": "sc_c5", "key": "Designator", "value": "C5", "valueVisible": True, "x": 270.0, "y": -380.0, "fontSize": 10.0}),
        _rec("WIRE", "w_gnd_p1", 41, {"zIndex": 12}),
        _rec("LINE", "lg_p1", 42, {"startX": 300.0, "startY": -440.0, "endX": 300.0, "endY": -460.0, "lineGroup": "w_gnd_p1"}),
        _rec("ATTR", "ag_p1", 43, {"parentId": "w_gnd_p1", "key": "NET", "value": "GND", "valueVisible": True, "x": 300.0, "y": -472.0}),
        _rec("COMPONENT", "nf_gnd_zl", 44, {"partId": "pgnd", "x": 260.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "anfd", 45, {"parentId": "nf_gnd_zl", "key": "Device", "value": "dev_gnd_zl", "valueVisible": False}),
        _rec("ATTR", "anfs", 46, {"parentId": "nf_gnd_zl", "key": "Symbol", "value": "sym_gnd_zl", "valueVisible": False}),
        _rec("ATTR", "anfg", 47, {"parentId": "nf_gnd_zl", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
        _rec("ATTR", "anfn", 48, {"parentId": "nf_gnd_zl", "key": "Name", "value": "GND", "valueVisible": True, "x": 260.0, "y": -375.0}),
        # Zero-length wire at (260, -400) -> (260, -400) so len(wgs) == 1!
        _rec("WIRE", "w_gnd_zl", 49, {"zIndex": 12}),
        _rec("LINE", "lg_zl", 50, {"startX": 260.0, "startY": -400.0, "endX": 260.0, "endY": -400.0, "lineGroup": "w_gnd_zl"}),
        _rec("ATTR", "ag_zl", 51, {"parentId": "w_gnd_zl", "key": "NET", "value": "", "valueVisible": False}),
        _rec("WIRE", "w_5v_sh", 52, {"zIndex": 12}),
        _rec("LINE", "l5v_sh", 53, {"startX": 300.0, "startY": -400.0, "endX": 340.0, "endY": -400.0, "lineGroup": "w_5v_sh"}),
        _rec("ATTR", "a5v_sh", 54, {"parentId": "w_5v_sh", "key": "NET", "value": "5V", "valueVisible": True, "x": 320.0, "y": -412.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    doc, sdoc = parse_epcb2(pcb_p), parse_esch2(sch_p)
    spec = SeriesSplitSpec(
        source_net="5V", new_upstream_net="5V",
        branches=[SeriesBranchSpec(new_downstream_net="5V_VCO", downstream_pins=[("C5", "2")], insert_components=[{
            "role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E",
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
        }], shunt_components=[])],
        include_led=False, anchor_pins=[("P1", "2")],
    )
    sp = SafeEschPatcher(sdoc)
    split_net_insert(doc, SafeEpcb2Patcher(doc), sp, spec, route_after=False)
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)

    gnd_nf = re_sdoc.components.get("nf_gnd_zl")
    assert gnd_nf is not None and (gnd_nf.x, gnd_nf.y) == (295.0, -360.0)
    assert any(
        abs(min(s.start_x, s.end_x) - 295.0) < 0.5 and abs(max(s.start_x, s.end_x) - 310.0) < 0.5 and abs(s.start_y + 360.0) < 0.5
        for w in re_sdoc.wires.values() for s in w.segments
    )
    assert re_sdoc.get_component_pin_nets("C5").get("1") == "GND"


def test_left_stub_ic_netflag_aligns_leftward_clear_of_pins(tmp_path: Path) -> None:
    """Left-going split stub from a multi-pin IC pin places NetFlag Name leftward (`RIGHT_MIDDLE`) clear of IC pins."""
    sch_p = tmp_path / "ic_left_stub.esch2"
    sym_ic, dev_ic = "sym_ic_ls", "dev_ic_ls"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_ic}),
        _rec("META", "META", 2, {"title": "IC4", "docType": 2}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pic", 4, {"BBOX": [-25, -30, 25, 30], "title": ""}),
        _rec("PIN", "p1", 5, {"partId": "pic", "x": -40.0, "y": -20.0, "length": 15.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("ATTR", "p1n", 6, {"partId": "pic", "parentId": "p1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("PIN", "p2", 7, {"partId": "pic", "x": -40.0, "y": 20.0, "length": 15.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("ATTR", "p2n", 8, {"partId": "pic", "parentId": "p2", "key": "Pin Number", "value": "2", "valueVisible": False}),
        _rec("PIN", "p3", 9, {"partId": "pic", "x": 40.0, "y": 0.0, "length": 15.0, "rotation": 180, "pinShape": "NONE"}),
        _rec("ATTR", "p3n", 10, {"partId": "pic", "parentId": "p3", "key": "Pin Number", "value": "3", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 11, {"docType": "DEVICE", "uuid": dev_ic}),
        _rec("META", "META", 12, {"title": "IC4", "attributes": {"Symbol": sym_ic}}),
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "SCH_PAGE", "uuid": "sh_ls"}),
        _rec("META", "META", 16, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 17, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_u1", 18, {"partId": "pic", "x": 600.0, "y": -500.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au1d", 19, {"parentId": "c_u1", "key": "Device", "value": dev_ic, "valueVisible": False}),
        _rec("ATTR", "au1s", 20, {"parentId": "c_u1", "key": "Symbol", "value": sym_ic, "valueVisible": False}),
        _rec("ATTR", "au1n", 21, {"parentId": "c_u1", "key": "Designator", "value": "U1", "valueVisible": True, "x": 585.0, "y": -540.0}),
        _rec("WIRE", "w5v", 22, {"zIndex": 12}),
        _rec("LINE", "l5v", 23, {"startX": 560.0, "startY": -520.0, "endX": 500.0, "endY": -520.0, "lineGroup": "w5v"}),
        _rec("ATTR", "a5v", 24, {"parentId": "w5v", "key": "NET", "value": "5V", "valueVisible": True, "x": 520.0, "y": -532.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("5V", {"5V_SHDN": {("U1", "1")}}, upstream_net="5V")
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)
    shdn_nf = next(c for c in re_sdoc.components.values() if c.is_net_flag and c.global_net_name == "5V_SHDN")
    _, _, name_d = shdn_nf.child_attrs["Name"]
    assert name_d["align"] == "RIGHT_MIDDLE"
    assert float(name_d["x"]) <= shdn_nf.x - 10.0  # Extends leftward away from U1 pins at x=560


def test_optimize_labels_separates_component_name_from_netflag_name(tmp_path: Path) -> None:
    """optimize_schematic_labels relocates P1 component Name (`2.54-1*2P母`) clear of overlapping 5V_VCO NetFlag Name."""
    from rf_pilot.engine.sch_label_layout import compute_sch_overlap_count, optimize_schematic_labels

    sch_p = tmp_path / "nf_vs_name.esch2"
    sym_u, dev_u = "sym_nn_p", "dev_nn_p"
    lines = _mk_2pin_sym_dev(sym_u, dev_u, "HDR2", "fp_nn", 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_nn"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_p1", 23, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ap1d", 24, {"parentId": "c_p1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ap1s", 25, {"parentId": "c_p1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ap1des", 26, {"parentId": "c_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 290.0, "y": -425.0}),
        # P1 Name intentionally overlapping NetFlag 5V_VCO at (350, -400) in y_down coords
        _rec("ATTR", "ap1nam", 27, {"parentId": "c_p1", "key": "Name", "value": "2.54-1*2P母", "valueVisible": True, "x": 335.0, "y": -405.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.add_power_rail_flag(350.0, -400.0, "5V_VCO", is_gnd=False, label_dir="right")
    sp.write_to_file(sch_p)

    sdoc2 = parse_esch2(sch_p)
    assert compute_sch_overlap_count(sdoc2) > 0
    sp2 = SafeEschPatcher(sdoc2)
    res = optimize_schematic_labels(sdoc2, sp2)
    assert res["after_overlap_count"] == 0


def test_multi_pin_upstream_wire_preserves_net_attrs_across_split_and_erc_clean(tmp_path: Path) -> None:
    """Closely spaced split/retained stubs (<=20 mil) keep electrical NET attrs across optimize_schematic_labels + ERC clean."""
    from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues
    from rf_pilot.engine.sch_label_layout import optimize_schematic_labels

    sch_p = tmp_path / "multi_pin_up.esch2"
    sym_u, dev_u = "sym_mpu_1", "dev_mpu_1"
    lines = _mk_2pin_sym_dev(sym_u, dev_u, "R2", "fp_mpu", 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_mpu"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -1200, 1200, 1200], "scale": 1}),
        # U2 (pin2 at 320,-865), R1 (pin2 at 350,-860), D1 (pin2 at 295,-930), C2 (pin2 at 380,-865)
        _rec("COMPONENT", "c_u2", 23, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -865.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au2d", 24, {"parentId": "c_u2", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "au2s", 25, {"parentId": "c_u2", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "au2n", 26, {"parentId": "c_u2", "key": "Designator", "value": "U2", "valueVisible": True, "x": 290.0, "y": -885.0}),
        _rec("COMPONENT", "c_r1", 27, {"partId": f"pr_{sym_u}", "x": 330.0, "y": -860.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ar1d", 28, {"parentId": "c_r1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ar1s", 29, {"parentId": "c_r1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ar1n", 30, {"parentId": "c_r1", "key": "Designator", "value": "R1", "valueVisible": True, "x": 320.0, "y": -840.0}),
        _rec("COMPONENT", "c_d1", 31, {"partId": f"pr_{sym_u}", "x": 275.0, "y": -930.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ad1d", 32, {"parentId": "c_d1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ad1s", 33, {"parentId": "c_d1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ad1n", 34, {"parentId": "c_d1", "key": "Designator", "value": "D1", "valueVisible": True, "x": 265.0, "y": -950.0}),
        _rec("COMPONENT", "c_c2", 35, {"partId": f"pr_{sym_u}", "x": 400.0, "y": -865.0, "rotation": 180, "yAxisUp": False}),
        _rec("ATTR", "ac2d", 36, {"parentId": "c_c2", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac2s", 37, {"parentId": "c_c2", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac2n", 38, {"parentId": "c_c2", "key": "Designator", "value": "C2", "valueVisible": True, "x": 400.0, "y": -885.0}),
        # Multi-segment 5VOUT bus connecting U2.2 (320,-865), R1.2 (350,-860), D1.2 (295,-930), C2.2 (380,-865)
        _rec("WIRE", "w_bus", 39, {"zIndex": 12}),
        _rec("LINE", "lb1", 40, {"startX": 320.0, "startY": -865.0, "endX": 350.0, "endY": -865.0, "lineGroup": "w_bus"}),
        _rec("LINE", "lb2", 41, {"startX": 350.0, "startY": -865.0, "endX": 350.0, "endY": -860.0, "lineGroup": "w_bus"}),
        _rec("LINE", "lb3", 42, {"startX": 350.0, "startY": -865.0, "endX": 380.0, "endY": -865.0, "lineGroup": "w_bus"}),
        _rec("LINE", "lb4", 43, {"startX": 350.0, "startY": -865.0, "endX": 350.0, "endY": -930.0, "lineGroup": "w_bus"}),
        _rec("LINE", "lb5", 44, {"startX": 350.0, "startY": -930.0, "endX": 295.0, "endY": -930.0, "lineGroup": "w_bus"}),
        _rec("ATTR", "ab_n", 45, {"parentId": "w_bus", "key": "NET", "value": "5VOUT", "valueVisible": True, "x": 360.0, "y": -880.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    for des in ("U2", "R1", "D1"):
        sp.remap_pin_net(des, "2", "5VOUT", "5VOUT_LDO")
    sp.split_sch_net_pins("5VOUT", {"5VOUT_ANA": {("C2", "2")}}, upstream_net="5VOUT")
    sp.write_to_file(sch_p)

    # Also run optimize_schematic_labels (dedup <=20mil) + clean_schematic_erc_issues
    sdoc2 = parse_esch2(sch_p)
    sp2 = SafeEschPatcher(sdoc2)
    optimize_schematic_labels(sdoc2, sp2, deduplicate_net_attrs=True)
    sp2.write_to_file(sch_p)
    clean_schematic_erc_issues(sch_p, clean_attrmatchcode=False)

    re_sdoc = parse_esch2(sch_p)
    for des in ("U2", "R1", "D1"):
        assert re_sdoc.get_component_pin_nets(des).get("2") == "5VOUT_LDO"
    assert re_sdoc.get_component_pin_nets("C2").get("2") == "5VOUT_ANA"


def test_else_block_stacks_vertically_zero_shared_flags_and_pmos_arrow_outward(tmp_path: Path) -> None:
    """Multi-part 2-pin `else` block stacks vertically with zero shared NetFlag coordinates, and PMOS arrow points outward."""
    import json as _json
    from rf_pilot.engine.sch_functional_frames import synthesize_functional_sch_block
    from rf_pilot.engine.sch_symbol_art import build_pmos_symbol_body_records

    # (c) PMOS e_parrow points outward toward source/bulk (tip x=-4 > base x=-10)
    recs, _ = build_pmos_symbol_body_records("p_pmos", lambda rt, rid, tk, inner: _json.dumps({"type": rt, "id": rid, "ticket": tk}) + "||" + _json.dumps(inner) + "|")
    parrow_line = next(r for r in recs if '"e_parrow"' in r)
    parrow_pts = _json.loads(parrow_line.split("||", 1)[1].rstrip("|"))["points"]
    assert parrow_pts[0]["x"] == -4.0 and max(p["x"] for p in parrow_pts) == parrow_pts[0]["x"]

    # (a) Multi-part 2-pin `else` block (`R5` 2.5VOUT->2.5VOUT_ISO & `R6` 2.5VOUT->GND) stacks vertically
    sch_p = tmp_path / "else_vert.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "sh_ev"}),
        _rec("META", "META", 2, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 3, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    items = [
        {"designator": "R5", "cspec": {"role": "resistor", "value": "10Ω", "package": "0603", "lcsc_id": "C22859", "mpn": "0603WAF100JT5E"}, "pin_nets": {"1": "2.5VOUT", "2": "2.5VOUT_ISO"}, "unique_id": "gge1"},
        {"designator": "R6", "cspec": {"role": "resistor", "value": "2.4kΩ", "package": "0603", "lcsc_id": "C25882", "mpn": "0603WAF2401T5E"}, "pin_nets": {"1": "2.5VOUT", "2": "GND"}, "unique_id": "gge2"},
    ]
    res = synthesize_functional_sch_block(sp, "repair_patch", items, rail_label="2.5V")
    assert res["title"] == "运放隔离与偏置电路"
    sp.write_to_file(sch_p)
    re_sdoc = parse_esch2(sch_p)
    nf_origins = [(round(c.x, 1), round(c.y, 1), c.global_net_name) for c in re_sdoc.components.values() if c.is_net_flag]
    assert len(nf_origins) == 4
    assert len({(x, y) for x, y, _ in nf_origins}) == 4  # Zero shared NetFlag XY coordinates!
    assert re_sdoc.get_component_pin_nets("R5") == {"1": "2.5VOUT", "2": "2.5VOUT_ISO"}
    assert re_sdoc.get_component_pin_nets("R6") == {"1": "2.5VOUT", "2": "GND"}


def test_two_stage_split_removes_old_net_flag_zero_globalnetshorted(tmp_path: Path) -> None:
    """Two-stage split on a pin with an intermediate NetFlag deletes the obsolete old_net NetFlag cleanly."""
    sch_p = tmp_path / "two_stage_nf.esch2"
    sym_u, dev_u = "sym_ts_1", "dev_ts_1"
    lines = _mk_2pin_sym_dev(sym_u, dev_u, "C2", "fp_ts", 1) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "sh_ts"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_u2", 23, {"partId": f"pr_{sym_u}", "x": 200.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au2d", 24, {"parentId": "c_u2", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "au2s", 25, {"parentId": "c_u2", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "au2n", 26, {"parentId": "c_u2", "key": "Designator", "value": "U2", "valueVisible": True, "x": 190.0, "y": -420.0}),
        _rec("COMPONENT", "c_c2", 27, {"partId": f"pr_{sym_u}", "x": 300.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac2d", 28, {"parentId": "c_c2", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac2s", 29, {"parentId": "c_c2", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac2n", 30, {"parentId": "c_c2", "key": "Designator", "value": "C2", "valueVisible": True, "x": 290.0, "y": -420.0}),
        _rec("WIRE", "w_5v", 31, {"zIndex": 12}),
        _rec("LINE", "l5", 32, {"startX": 220.0, "startY": -400.0, "endX": 280.0, "endY": -400.0, "lineGroup": "w_5v"}),
        _rec("ATTR", "a5", 33, {"parentId": "w_5v", "key": "NET", "value": "5VOUT", "valueVisible": True, "x": 250.0, "y": -412.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    # Stage 1: U2.2 -> 5VOUT_LDO, C2.1 stays 5VOUT (emits a 5VOUT stub + 5VOUT NetFlag on C2.1)
    sdoc1 = parse_esch2(sch_p)
    sp1 = SafeEschPatcher(sdoc1)
    sp1.split_sch_net_pins("5VOUT", {"5VOUT_LDO": {("U2", "2")}}, upstream_net="5VOUT")
    sp1.write_to_file(sch_p)

    # Stage 2: migrate C2.1 from 5VOUT -> 5VOUT_ANA
    sdoc2 = parse_esch2(sch_p)
    assert any(c.is_net_flag and c.global_net_name == "5VOUT" for c in sdoc2.components.values())
    sp2 = SafeEschPatcher(sdoc2)
    sp2.split_sch_net_pins("5VOUT", {"5VOUT_ANA": {("C2", "1")}}, upstream_net="5VOUT")
    sp2.write_to_file(sch_p)

    re_sdoc = parse_esch2(sch_p)
    assert re_sdoc.get_component_pin_nets("C2").get("1") == "5VOUT_ANA"
    assert not any(c.is_net_flag and c.global_net_name == "5VOUT" for c in re_sdoc.components.values())
    assert any(c.is_net_flag and c.global_net_name == "5VOUT_ANA" for c in re_sdoc.components.values())
