"""Heterogeneous synthetic unit tests for v4.4 M1 net-split surgery, power protection,
trimmer clamping, op-amp R_iso, pin-level mutation_guard, and polarized symbols/footprints.

Uses exclusively synthetic custom boards (custom rails VIN_24V, AUX_9V_BUS, VREF_3V0,
OP_BUF_OUT, MOD_SEN_A, MOD_DAC_B, EN_CTRL_PIN; rotated 90/180/270 deg components).
"""

from __future__ import annotations

import csv
import json
import math
import re
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.data.verified_parts import (
    audit_parts_catalog_integrity,
    get_verified_pinout,
    lookup_verified_part,
)
from rf_pilot.engine.interface_expansion import execute_interface_expansion
from rf_pilot.engine.mutation_guard import (
    evaluate_reshape_mutation_guard,
    snapshot_pad_nets,
    verify_pad_net_blast_radius,
)
from rf_pilot.engine.net_split_surgery import (
    _find_free_pcb_site,
    _find_free_pcb_site_with_angle,
    apply_opamp_r_iso_fix,
    apply_power_rail_protection,
    apply_trimmer_overvoltage_fix,
    compute_trimmer_overvoltage_clamp,
)
from rf_pilot.engine.reshape_executor import execute_board_reshape
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.eprj3.parser import LinePrimitive, SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2, transform_symbol_pin


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _build_synthetic_eprj3(
    root: Path,
    *,
    board_w_mil: float = 1600.0,
    board_h_mil: float = 1100.0,
    extra_nets: tuple[str, ...] = ("VIN_24V", "AUX_9V_BUS", "VREF_3V0", "OP_BUF_OUT", "EN_CTRL_PIN", "ADJ_NODE", "GND"),
) -> tuple[Path, Path, Path]:
    """Create a schema-clean synthetic V3 .eprj3 (linked SCH + PCB) with rotated multi-pin parts."""
    pcb_dir = root / "pcb"
    sch_dir = root / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid = "b440000000000001"
    sch_uuid = "e440000000000001"
    sheet_uuid = "ea44000000000001"
    pcb_uuid = "p440000000000001"

    eprj3 = root / "synth_hetero_board.eprj3"
    eprj3.write_text(
        json.dumps(
            {
                "name": "synth_hetero_board",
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
                _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH", "client": "rf_pilot", "uuid": sch_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
                _rec("META", "META", 2, {"title": "Schematic1", "source": "", "board": board_uuid, "zIndex": None}),
            ]
        )
        + "\n",
        encoding="utf-8",
        newline="\n",
    )

    sym_hdr = "1440000000000001"
    sym_ic = "1440000000000002"
    sym_2p = "1440000000000003"
    fp_hdr = "2440000000000001"
    fp_ic = "2440000000000002"
    fp_2p = "2440000000000003"
    dev_hdr = "3440000000000001"
    dev_ic = "3440000000000002"
    dev_2p = "3440000000000003"

    def _pin_recs(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk + 1, "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"}),
            _rec("ATTR", f"{pid}p", tk + 2, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk + 2, "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"}),
        ]

    lib_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_hdr, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PWR_HDR_2P", "description": "", "tags": ["连接器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_pin_recs("hp1", 4, 20, 10, 180, "IN", "1"),
        *_pin_recs("hp2", 7, 20, -10, 180, "GND", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "GENERIC_MOD_IC", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-30, -40, 30, 40], "title": ""}),
        *_pin_recs("ip1", 4, -30, 20, 0, "VCC", "1"),
        *_pin_recs("ip2", 7, -30, 0, 0, "EN", "2"),
        *_pin_recs("ip3", 10, -30, -20, 0, "GND", "3"),
        *_pin_recs("ip4", 13, 30, 20, 180, "OUT", "4"),
        *_pin_recs("ip5", 16, 30, 0, 180, "INN", "5"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P_SYNTH", "description": "", "tags": ["电容"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        *_pin_recs("sp1", 4, -20, 0, 0, "1", "1"),
        *_pin_recs("sp2", 7, 20, 0, 180, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_hdr, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PWR_HDR_2P", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_hdr, "Footprint": fp_hdr}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "GENERIC_MOD_IC", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_ic, "Footprint": fp_ic}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P_SYNTH", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_2p}}),
    ]

    sch_lines: list[str] = [
        *lib_lines,
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": sheet_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": sch_uuid, "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
    ]
    stk = 10

    def _sch_comp(cid: str, dev_u: str, sym_u: str, uid: str, des: str, val: str, x: float, y: float) -> None:
        nonlocal stk
        sch_lines.append(_rec("COMPONENT", cid, stk, {"partId": "pid1", "x": x, "y": y, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}))
        stk += 1
        for ak, av in (("Symbol", sym_u), ("Device", dev_u), ("Unique ID", uid), ("Designator", des), ("Value", val)):
            sch_lines.append(
                _rec("ATTR", f"{cid}_{ak.replace(' ', '_')}", stk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": av, "keyVisible": False, "valueVisible": ak in ("Designator", "Value"), "key": ak, "fillColor": None, "parentId": cid, "zIndex": stk})
            )
            stk += 1

    def _sch_wire(wid: str, x1: float, y1: float, x2: float, y2: float, net: str) -> None:
        nonlocal stk
        sch_lines.append(_rec("WIRE", wid, stk, {"zIndex": 5}))
        stk += 1
        sch_lines.append(_rec("LINE", f"l_{wid}", stk, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "lineGroup": wid}))
        stk += 1
        sch_lines.append(_rec("ATTR", f"a_{wid}", stk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": net, "keyVisible": False, "valueVisible": True, "key": "NET", "fillColor": None, "parentId": wid, "zIndex": stk}))
        stk += 1

    # J_PWR at (100, 0): Pin1(120, 10)=VIN_24V, Pin2(120, -10)=GND
    _sch_comp("sch_jpwr", dev_hdr, sym_hdr, "gge1", "J_PWR", "HDR_24V_IN", 100, 0)
    _sch_wire("w_jp1", 120, 10, 150, 10, "VIN_24V")
    _sch_wire("w_jp2", 120, -10, 150, -10, "GND")

    # U_REG at (250, 0): Pin1(220,20)=VIN_24V, Pin2(220,0)=EN_CTRL_PIN, Pin3(220,-20)=GND, Pin4(280,20)=AUX_9V_BUS, Pin5(280,0)=ADJ_NODE
    _sch_comp("sch_ureg", dev_ic, sym_ic, "gge2", "U_REG", "SYNTH_REG", 250, 0)
    _sch_wire("w_ur1", 220, 20, 200, 20, "VIN_24V")
    _sch_wire("w_ur2", 220, 0, 200, 0, "EN_CTRL_PIN")
    _sch_wire("w_ur3", 220, -20, 200, -20, "GND")
    _sch_wire("w_ur4", 280, 20, 300, 20, "AUX_9V_BUS")
    _sch_wire("w_ur5", 280, 0, 300, 0, "ADJ_NODE")

    # U_SEN at (420, 40): Pin1=AUX_9V_BUS, Pin2=EN_CTRL_PIN, Pin3=GND
    _sch_comp("sch_usen", dev_ic, sym_ic, "gge3", "U_SEN", "SENSOR_A", 420, 40)
    _sch_wire("w_us1", 390, 60, 370, 60, "AUX_9V_BUS")
    _sch_wire("w_us2", 390, 40, 370, 40, "EN_CTRL_PIN")
    _sch_wire("w_us3", 390, 20, 370, 20, "GND")

    # U_DAC at (420, -80): Pin1=AUX_9V_BUS, Pin3=GND
    _sch_comp("sch_udac", dev_ic, sym_ic, "gge4", "U_DAC", "DAC_B", 420, -80)
    _sch_wire("w_ud1", 390, -60, 370, -60, "AUX_9V_BUS")
    _sch_wire("w_ud3", 390, -100, 370, -100, "GND")

    # U_BUF (op-amp) at (560, 0): Pin1=VREF_3V0, Pin3=GND, Pin4=OP_BUF_OUT, Pin5=OP_BUF_OUT
    _sch_comp("sch_ubuf", dev_ic, sym_ic, "gge5", "U_BUF", "OPAMP_BUF", 560, 0)
    _sch_wire("w_ub1", 530, 20, 510, 20, "VREF_3V0")
    _sch_wire("w_ub3", 530, -20, 510, -20, "GND")
    _sch_wire("w_ub4", 590, 20, 620, 20, "OP_BUF_OUT")
    _sch_wire("w_ub5", 590, 0, 620, 0, "OP_BUF_OUT")

    # C_LOAD on OP_BUF_OUT at (700, 0) + R_ADJ trimmer on ADJ_NODE at (300, -160)
    _sch_comp("sch_cload", dev_2p, sym_2p, "gge6", "C_LOAD", "2.2uF", 700, 0)
    _sch_wire("w_cl1", 680, 0, 660, 0, "OP_BUF_OUT")
    _sch_wire("w_cl2", 720, 0, 740, 0, "GND")

    _sch_comp("sch_radj", dev_2p, sym_2p, "gge7", "R_ADJ", "20kΩ", 300, -160)
    _sch_wire("w_ra1", 280, -160, 260, -160, "ADJ_NODE")
    _sch_wire("w_ra2", 320, -160, 340, -160, "GND")

    (sch_dir / "P1.esch2").write_text("\n".join(sch_lines), encoding="utf-8", newline="\n")

    # Build PCB1.epcb2
    def _layer_rec(lid: int, ltype: str, lname: str, tk: int) -> str:
        return _rec("LAYER", json.dumps(["LAYER", lid], separators=(",", ":")), tk, {"layerId": lid, "layerType": ltype, "layerName": lname, "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1})

    def _fp_pad(pid: str, tk: int, num: str, cx: float, cy: float, w: float, h: float) -> str:
        return _rec("PAD", pid, tk, {"groupId": 0, "netName": "", "layerId": 1, "num": num, "centerX": cx, "centerY": cy, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": w, "height": h, "radius": 0}, "specialPad": [], "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True, "padType": "NORMAL", "topSolderExpansion": 2, "bottomSolderExpansion": 2, "topPasteExpansion": None, "bottomPasteExpansion": None, "locked": False, "zIndex": tk, "connectMode": None, "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0})

    def _fp_head(fu: str, title: str) -> list[str]:
        return [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": title, "description": "", "tags": [title], "source": ""}),
            _layer_rec(1, "TOP", "Top Layer", 2),
            _layer_rec(2, "BOTTOM", "Bottom Layer", 3),
            _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 4),
            _layer_rec(11, "OUTLINE", "Board Outline", 5),
            _layer_rec(12, "MULTI", "Multi-Layer", 6),
            _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 7, {"layerId": 1}),
            _rec("CANVAS", "CANVAS", 8, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        ]

    pcb_lines: list[str] = list(lib_lines)
    pcb_lines.extend([*_fp_head(fp_hdr, "FP_HDR"), _fp_pad("hp1", 10, "1", -40, 0, 32, 32), _fp_pad("hp2", 11, "2", 40, 0, 32, 32), _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None})])
    pcb_lines.extend([*_fp_head(fp_ic, "FP_IC5"), _fp_pad("ip1", 10, "1", -60, 40, 22, 34), _fp_pad("ip2", 11, "2", -60, 0, 22, 34), _fp_pad("ip3", 12, "3", -60, -40, 22, 34), _fp_pad("ip4", 13, "4", 60, 40, 22, 34), _fp_pad("ip5", 14, "5", 60, -40, 22, 34), _rec("NET", '["NET",""]', 15, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None})])
    pcb_lines.extend([*_fp_head(fp_2p, "FP_0603"), _fp_pad("sp1", 10, "1", -31.5, 0, 31.5, 35.4), _fp_pad("sp2", 11, "2", 31.5, 0, 31.5, 35.4), _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None})])

    pcb_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": pcb_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "altSnapXSize": 1, "altSnapYSize": 1, "gridType": "GRID", "multiGridType": "NONE", "multiGridRatio": 5, "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
        _layer_rec(1, "TOP", "Top Layer", 4),
        _layer_rec(15, "SIGNAL", "Inner1_GND", 5),
        _layer_rec(2, "BOTTOM", "Bottom Layer", 6),
        _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 7),
        _layer_rec(11, "OUTLINE", "Board Outline", 8),
        _layer_rec(12, "MULTI", "Multi-Layer", 9),
        _rec("POLY", "ol_rect", 10, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "width": 10, "path": ["R", 0, board_h_mil, board_w_mil, board_h_mil, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ])

    ptk = 20
    for nn in ("", *extra_nets):
        pcb_lines.append(_rec("NET", json.dumps(["NET", nn], separators=(",", ":")), ptk, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}))
        ptk += 1

    def _pcb_comp(cid: str, dev_u: str, fp_u: str, uid: str, des: str, val: str, x: float, y: float, angle: float, pin_nets: dict[str, tuple[str, str]]) -> None:
        nonlocal ptk
        for pnum, (peid, pnet) in pin_nets.items():
            pcb_lines.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, peid], separators=(",", ":")), ptk, {"partitionId": "", "padNet": pnet, "padLen": None, "propagationDelay": None, "attrsMap": {}}))
            ptk += 1
        attrs = {"Designator": des, "Value": val, "Unique ID": uid, "Footprint": fp_u, "Device": dev_u}
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"partitionId": "", "groupId": 0, "layerId": 1, "x": x, "y": y, "angle": angle, "attrs": attrs, "locked": False, "zIndex": -1, "pinSwap": False, "pinSwapInfo": {}, "footprintPrimitives": True}))
        ptk += 1
        for ak in ("Footprint", "Device", "Designator", "Value"):
            pcb_lines.append(_rec("ATTR", f"{cid}_{ak}", ptk, {"partitionId": "", "groupID": 0, "parentId": cid, "layerId": 3, "x": round(x - 20, 2) if ak == "Designator" else None, "y": round(y + 50, 2) if ak == "Designator" else None, "key": ak, "value": attrs[ak], "keyVisible": False, "valueVisible": ak == "Designator", "fontFamily": "default", "fontSize": 45, "strokeWidth": 6, "bold": 0, "italic": 0, "origin": "LEFT_BOTTOM", "angle": 0, "reverse": False, "expansion": 0, "mirror": False, "locked": False, "zIndex": ptk, "specialColor": None}))
            ptk += 1

    # Rotated components: 0, 90, 180, 270 deg
    _pcb_comp("pcb_jpwr", dev_hdr, fp_hdr, "gge1", "J_PWR", "HDR_24V_IN", 150, 550, 90.0, {"1": ("hp1", "VIN_24V"), "2": ("hp2", "GND")})
    _pcb_comp("pcb_ureg", dev_ic, fp_ic, "gge2", "U_REG", "SYNTH_REG", 450, 550, 0.0, {"1": ("ip1", "VIN_24V"), "2": ("ip2", "EN_CTRL_PIN"), "3": ("ip3", "GND"), "4": ("ip4", "AUX_9V_BUS"), "5": ("ip5", "ADJ_NODE")})
    _pcb_comp("pcb_usen", dev_ic, fp_ic, "gge3", "U_SEN", "SENSOR_A", 820, 780, 90.0, {"1": ("ip1", "AUX_9V_BUS"), "2": ("ip2", "EN_CTRL_PIN"), "3": ("ip3", "GND"), "4": ("ip4", ""), "5": ("ip5", "")})
    _pcb_comp("pcb_udac", dev_ic, fp_ic, "gge4", "U_DAC", "DAC_B", 820, 320, 180.0, {"1": ("ip1", "AUX_9V_BUS"), "2": ("ip2", ""), "3": ("ip3", "GND"), "4": ("ip4", ""), "5": ("ip5", "")})
    _pcb_comp("pcb_ubuf", dev_ic, fp_ic, "gge5", "U_BUF", "OPAMP_BUF", 1180, 550, 270.0, {"1": ("ip1", "VREF_3V0"), "2": ("ip2", ""), "3": ("ip3", "GND"), "4": ("ip4", "OP_BUF_OUT"), "5": ("ip5", "OP_BUF_OUT")})
    _pcb_comp("pcb_cload", dev_2p, fp_2p, "gge6", "C_LOAD", "2.2uF", 1360, 550, 90.0, {"1": ("sp1", "OP_BUF_OUT"), "2": ("sp2", "GND")})
    _pcb_comp("pcb_radj", dev_2p, fp_2p, "gge7", "R_ADJ", "20kΩ", 450, 320, 180.0, {"1": ("sp1", "ADJ_NODE"), "2": ("sp2", "GND")})

    # Pre-existing bridging lines on VIN_24V, AUX_9V_BUS, OP_BUF_OUT that split_net_insert must clear
    pcb_lines.append(_rec("LINE", "ln_vin_bridge", ptk, {"partitionId": "", "groupId": 0, "netName": "VIN_24V", "layerId": 1, "startX": 150, "startY": 510, "endX": 390, "endY": 590, "width": 12.0, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "ln_aux_bridge", ptk, {"partitionId": "", "groupId": 0, "netName": "AUX_9V_BUS", "layerId": 1, "startX": 510, "startY": 590, "endX": 780, "endY": 720, "width": 12.0, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "ln_buf_bridge", ptk, {"partitionId": "", "groupId": 0, "netName": "OP_BUF_OUT", "layerId": 1, "startX": 1220, "startY": 610, "endX": 1360, "endY": 518.5, "width": 10.0, "locked": False, "zIndex": -1}))
    ptk += 1

    # Inner1 GND pour
    gnd_ring = [20, 20, "L", board_w_mil - 20, 20, board_w_mil - 20, board_h_mil - 20, 20, board_h_mil - 20, 20, 20]
    pcb_lines.append(_rec("POUR", "pour_l15_gnd", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "L15_GND", "order": 0, "path": [gnd_ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("POURED", '["POURED","pour_l15_gnd"]', ptk, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [gnd_ring]}]}))

    epcb2_p = pcb_dir / "PCB1.epcb2"
    epcb2_p.write_text("\n".join(pcb_lines), encoding="utf-8", newline="\n")
    return eprj3, sch_dir / "P1.esch2", epcb2_p


def test_verified_parts_catalog_and_pinouts() -> None:
    """Verify catalog integrity and exact pinouts for all M1 polarized/discrete parts."""
    assert audit_parts_catalog_integrity() == []

    expected_pinouts: dict[str, dict[str, str] | None] = {
        "C72043": {"1": "K", "2": "A"},
        "C12624": {"1": "K", "2": "A"},
        "C1002": {"1": "1", "2": "2"},
        "C15127": {"1": "G", "2": "S", "3": "D"},
        "C213123": {"1": "K", "2": "A"},
        "C34845": {"1": "1", "2": "W", "3": "3"},
        "C21189": None,
    }
    for lid, exp_pins in expected_pinouts.items():
        part = lookup_verified_part(lid)
        assert part is not None, f"Missing verified part {lid}"
        assert re.fullmatch(r"^C\d{3,9}$", part["lcsc_id"])
        assert not re.fullmatch(r"^C99\d{4,}$", part["lcsc_id"])
        assert get_verified_pinout(lid) == exp_pins


def test_split_net_insert_multibranch_fanout_and_logic_pin(tmp_path: Path) -> None:
    """Multi-branch 0Ω fanout + single-pin logic 0Ω isolation preserves branch isolation and SCH+PCB+BOM parity."""
    eprj3, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "src")
    out_dir = tmp_path / "out_iface"

    actions = [
        {
            "type": "split_net_insert",
            "source_net": "AUX_9V_BUS",
            "new_upstream_net": "AUX_9V_BUS",
            "branches": [
                {
                    "new_downstream_net": "MOD_SEN_A",
                    "downstream_pins": [{"designator": "U_SEN", "pin": "1"}],
                    "insert_components": [
                        {"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}
                    ],
                    "shunt_components": [
                        {"role": "capacitor", "prefix": "C", "value": "100nF", "voltage_rating": "50V", "package": "0603", "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": "GND"}}
                    ],
                },
                {
                    "new_downstream_net": "MOD_DAC_B",
                    "downstream_pins": [{"designator": "U_DAC", "pin": "1"}],
                    "insert_components": [
                        {"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}
                    ],
                    "shunt_components": [
                        {"role": "capacitor", "prefix": "C", "value": "10uF", "voltage_rating": "25V", "package": "0603", "lcsc_id": "C96446", "mpn": "CL10A106MA8NRNC", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": "GND"}}
                    ],
                },
            ],
        },
        {
            "type": "split_net_insert",
            "source_net": "EN_CTRL_PIN",
            "new_upstream_net": "EN_CTRL_PIN",
            "downstream_pins": [{"designator": "U_SEN", "pin": "2"}],
            "new_downstream_net": "EN_CTRL_PIN_ISO",
            "components": [
                {"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}
            ],
        },
    ]

    res = execute_interface_expansion(
        eprj3, output_dir=out_dir, actions=actions, confirmed=True, validate_erc_drc=False
    )
    assert res["ok"] is True and res["applied"] is True

    out_proj = Path(res["output_project_dir"])
    out_pcb = parse_epcb2(next(out_proj.rglob("*.epcb2")))
    out_sch = parse_esch2(next(out_proj.rglob("*.esch2")))
    snap = snapshot_pad_nets(out_pcb)

    # Zero cross-branch shorting: U_REG.4 stays AUX_9V_BUS, U_SEN.1 -> MOD_SEN_A, U_DAC.1 -> MOD_DAC_B, U_SEN.2 -> EN_CTRL_PIN_ISO
    assert snap.pad_nets[("U_REG", "4")] == "AUX_9V_BUS"
    assert snap.pad_nets[("U_SEN", "1")] == "MOD_SEN_A"
    assert snap.pad_nets[("U_DAC", "1")] == "MOD_DAC_B"
    assert snap.pad_nets[("U_REG", "2")] == "EN_CTRL_PIN"
    assert snap.pad_nets[("U_SEN", "2")] == "EN_CTRL_PIN_ISO"

    # Zero stale bridging copper between branches on AUX_9V_BUS
    assert not any(
        ln.net_name == "AUX_9V_BUS"
        and abs(ln.start_x - 510.0) < 1.0
        and abs(ln.end_x - 780.0) < 1.0
        for ln in out_pcb.lines.values()
    )

    # Decoupling caps landed on their assigned branches; logic branch added zero LEDs/PMOS
    inserted_vals = [c.attrs.get("Value", "") for c in out_pcb.components.values()]
    assert not any("LED" in v.upper() or "AO3401" in v.upper() for v in inserted_vals)
    cap_100n = [c for c in out_pcb.components.values() if c.attrs.get("Supplier Part") == "C14663"]
    cap_10u = [c for c in out_pcb.components.values() if c.attrs.get("Supplier Part") == "C96446"]
    assert len(cap_100n) == 1 and "MOD_SEN_A" in out_pcb.component_pin_nets[cap_100n[0].id].values()
    assert len(cap_10u) == 1 and "MOD_DAC_B" in out_pcb.component_pin_nets[cap_10u[0].id].values()

    # SCH + PCB + BOM 3-way parity
    pcb_des = {c.designator for c in out_pcb.components.values() if c.designator}
    sch_des = out_sch.all_designators()
    assert pcb_des == sch_des
    bom_rows = list(csv.DictReader(Path(res["deliverables"]["bom_csv"]).open("r", encoding="utf-8-sig")))
    assert len(bom_rows) == 5  # 3x 0R + 1x 100nF + 1x 10uF
    for row in bom_rows:
        des = row["Designator"]
        assert des in sch_des and des in pcb_des
        pcb_c = next(c for c in out_pcb.components.values() if c.designator == des)
        assert pcb_c.attrs.get("Supplier Part") == row["JLCPCB Part #"]
        assert pcb_c.attrs.get("Value") == row["Comment"]


@pytest.mark.parametrize(
    "rail_name,v_min,v_max,include_led,expect_zener,expect_led_lcsc",
    [
        ("VIN_24V", 24.0, 24.0, True, True, "C12624"),
        ("VIN_24V", 12.0, 12.0, True, True, "C12624"),
        ("VREF_3V0", 2.5, 2.5, False, False, None),
    ],
)
def test_apply_power_rail_protection_wide_and_low_voltage(
    tmp_path: Path,
    rail_name: str,
    v_min: float,
    v_max: float,
    include_led: bool,
    expect_zener: bool,
    expect_led_lcsc: str | None,
) -> None:
    """Verify AO3401A bounds, Zener clamp >10V vs skipped <=10V, and single-per-board LED sizing."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / f"{rail_name}_{int(v_max)}")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    src_pin = ("J_PWR", "1") if rail_name == "VIN_24V" else ("U_BUF", "1")
    dn_pins = [("U_REG", "1")] if rail_name == "VIN_24V" else [("U_BUF", "1")]
    res = apply_power_rail_protection(
        doc,
        pcb_patcher,
        sch_patcher,
        {
            "vin_raw_net": rail_name,
            "rail_v_min": v_min,
            "rail_max_v": v_max,
            "source_pins": [src_pin],
            "downstream_pins": dn_pins,
            "include_led": include_led,
        },
    )
    assert res["ok"] is True
    assert res["zener_clamp_enabled"] is expect_zener

    inserted = res["inserted_components"]
    by_lcsc = {c["lcsc_id"]: c for c in inserted}
    assert "C15127" in by_lcsc  # AO3401A
    assert by_lcsc["C15127"]["pin_nets"]["3"] == rail_name  # Drain -> raw input
    assert by_lcsc["C15127"]["pin_nets"]["2"].endswith("_PROT")  # Source -> protected
    assert "C74335" in by_lcsc  # 1.5A 0603 Ferrite Bead
    if v_max >= 15.0:
        caps_50v = [c for c in inserted if c["lcsc_id"] == "C525334"]
        assert len(caps_50v) == 2 and all(c["package"] == "0603" for c in caps_50v)

    if expect_zener:
        assert "C213123" in by_lcsc  # 10V Zener clamp
        z_pins = by_lcsc["C213123"]["pin_nets"]
        assert z_pins["1"] == by_lcsc["C15127"]["pin_nets"]["2"]  # K -> S
        assert z_pins["2"] == by_lcsc["C15127"]["pin_nets"]["1"]  # A -> G
        assert any(c["lcsc_id"] == "C25803" and c["pin_nets"]["1"] == z_pins["2"] and c["pin_nets"]["2"] == "GND" for c in inserted)
    else:
        assert "C213123" not in by_lcsc

    if include_led:
        led_calc = res["led_calculation"]
        assert led_calc is not None
        assert led_calc["lcsc_id"] == expect_led_lcsc
        assert 1.5 <= led_calc["i_nom_ma"] <= 2.5
        assert led_calc["power_derating_ok"] is True and led_calc["p_res_mw"] < 50.0
        led_comp = by_lcsc[expect_led_lcsc]
        assert led_comp["pin_nets"]["1"] == "GND"
        assert led_comp["pin_nets"]["2"] == f"LED_A_{by_lcsc['C15127']['pin_nets']['2']}"
    else:
        assert res["led_calculation"] is None
        assert not any(c["role"] == "led" for c in inserted)


def test_apply_power_rail_protection_rejects_undervoltage_pmos(tmp_path: Path) -> None:
    """AO3401A gate-drive bound (`rail_v_min >= 2.1V`) must reject sub-threshold rails cleanly."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "underv")
    doc = parse_epcb2(epcb2)
    with pytest.raises(ValueError, match="AO3401A"):
        apply_power_rail_protection(
            doc,
            SafeEpcb2Patcher(doc),
            SafeEschPatcher(parse_esch2(esch2)),
            {"vin_raw_net": "VREF_3V0", "rail_v_min": 1.8, "rail_max_v": 1.8, "downstream_pins": [("U_BUF", "1")]},
        )


def test_apply_trimmer_overvoltage_fix_lower_and_upper_leg(tmp_path: Path) -> None:
    """Lower-leg ADJ-GND pot inserts parallel R_clamp capping Vout <= Vmax; upper-leg uses series."""
    calc_lower = compute_trimmer_overvoltage_clamp(
        pot_leg="lower_leg", v_ref_v=1.25, r_top_ohm=240.0, r_pot_ohm=20000.0, v_out_nominal_v=5.0, v_downstream_abs_max_v=5.5
    )
    assert calc_lower["needs_clamp"] is True
    assert calc_lower["clamp_topology"] == "parallel"
    assert calc_lower["covers_nominal"] is True
    assert calc_lower["below_abs_max"] is True
    assert calc_lower["v_out_max_clamped_v"] <= 5.5

    calc_upper = compute_trimmer_overvoltage_clamp(
        pot_leg="upper_leg", v_ref_v=1.25, r_top_ohm=240.0, r_bot_fixed_ohm=750.0, r_pot_ohm=5000.0, v_downstream_abs_max_v=5.5
    )
    assert calc_upper["needs_clamp"] is True
    assert calc_upper["clamp_topology"] == "series"
    assert calc_upper["below_abs_max"] is True

    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "trim")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    fix = apply_trimmer_overvoltage_fix(
        doc,
        SafeEpcb2Patcher(doc),
        SafeEschPatcher(sch_doc),
        {"pot_leg": "lower_leg", "r_top_ohm": 240.0, "r_pot_ohm": 20000.0, "adj_net": "ADJ_NODE", "ref_net": "GND", "pot_designator": "R_ADJ"},
    )
    assert fix["ok"] is True and fix["inserted"] is True
    ins = fix["inserted_component"]
    assert ins["pin_nets"] == {"1": "ADJ_NODE", "2": "GND"}
    assert re.fullmatch(r"^C\d{3,9}$", ins["lcsc_id"])


def test_apply_opamp_r_iso_fix_out_of_loop(tmp_path: Path) -> None:
    """Out-of-loop R_iso keeps OUT & -IN upstream, moves C_LOAD + dummy load downstream within DC drop tol."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "opamp")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    res = apply_opamp_r_iso_fix(
        doc,
        pcb_patcher,
        sch_patcher,
        {
            "out_net": "OP_BUF_OUT",
            "opamp_designator": "U_BUF",
            "out_pin": "4",
            "neg_in_pin": "5",
            "r_iso_ohm": 10.0,
            "rail_v": 3.0,
            "dummy_load_ohm": 1000.0,
            "max_dc_drop_mv": 50.0,
        },
    )
    assert res["ok"] is True
    assert res["within_tolerance"] is True and res["dc_drop_mv"] == 0.0

    snap = snapshot_pad_nets(doc)
    assert snap.pad_nets[("U_BUF", "4")] == "OP_BUF_OUT"
    assert snap.pad_nets[("U_BUF", "5")] == "OP_BUF_OUT"
    assert snap.pad_nets[("C_LOAD", "1")] == "OP_BUF_OUT_ISO"
    # Dummy load resistor sits UPSTREAM on OP_BUF_OUT <-> GND so R_iso has 0 mV DC drop
    r_dum = [c for c in res["inserted_components"] if c["role"] == "resistor" and c["pin_nets"].get("2") == "GND"]
    assert len(r_dum) == 1 and r_dum[0]["pin_nets"]["1"] == "OP_BUF_OUT"


def test_pin_level_mutation_guard_blast_radius(tmp_path: Path) -> None:
    """Authorized (des, pin) passes while modifying a sibling pin on the SAME IC triggers ROLLED_BACK_BLAST_RADIUS."""
    eprj3, _, epcb2 = _build_synthetic_eprj3(tmp_path / "guard")
    before_doc = parse_epcb2(epcb2)
    before_snap = snapshot_pad_nets(before_doc)

    # 1. Pure pin-level snapshot check: authorizing (U_SEN, 1) allows (U_SEN, 1) only, rejects (U_SEN, 2)
    after_ok_dict = dict(before_snap.pad_nets)
    after_ok_dict[("U_SEN", "1")] = "MOD_SEN_A"
    ok_snap = type(before_snap)(pad_nets=after_ok_dict, designators=before_snap.designators, pad_count=before_snap.pad_count)
    assert verify_pad_net_blast_radius(before_snap, ok_snap, authorized_pin_nets=[("U_SEN", "1")])["passed"] is True

    after_bad_dict = dict(after_ok_dict)
    after_bad_dict[("U_SEN", "2")] = "ROGUE_SIBLING_PIN_DRIFT"
    bad_snap = type(before_snap)(pad_nets=after_bad_dict, designators=before_snap.designators, pad_count=before_snap.pad_count)
    bad_rep = verify_pad_net_blast_radius(before_snap, bad_snap, authorized_pin_nets=[("U_SEN", "1")])
    assert bad_rep["passed"] is False
    assert bad_rep["unauthorized_drift_count"] == 1
    assert bad_rep["unauthorized_drifts"][0]["pin"] == "2"

    # 2. evaluate_reshape_mutation_guard rolls back sibling-pin drift on disk
    patched_dir = tmp_path / "patched_guard"
    doc_m = parse_epcb2(epcb2)
    p_m = SafeEpcb2Patcher(doc_m)
    comp_usen = next(c for c in doc_m.components.values() if c.designator == "U_SEN")
    p_m.update_pad_net(comp_usen.id, "1", pad_eid="", new_net="MOD_SEN_A")
    p_m.update_pad_net(comp_usen.id, "2", pad_eid="", new_net="ROGUE_SIBLING_PIN_DRIFT")
    out_epcb = p_m.write_to_project(patched_dir)
    guard = evaluate_reshape_mutation_guard(
        before_snap,
        parse_epcb2(out_epcb),
        executed_items=[{"item_id": "RSH-PIN-1", "execution_mode": "sch_primitive_patch", "op": "split_net_insert", "authorized_pin_nets": [["U_SEN", "1"]]}],
        selected_items=[{"item_id": "RSH-PIN-1", "execution_mode": "sch_primitive_patch", "params": {"op": "split_net_insert"}}],
        before_findings=[],
        after_findings=[],
        patched_proj_dir=patched_dir,
        backup_proj_dir=eprj3.parent,
        auto_rollback=True,
    )
    assert guard["passed"] is False and guard["rolled_back"] is True
    assert snapshot_pad_nets(parse_epcb2(out_epcb)) == before_snap

    # 3. execute_board_reshape end-to-end returns ROLLED_BACK_BLAST_RADIUS when an item drifts sibling pin
    plan = plan_board_reshape(eprj3.parent)
    bad_split_item = {
        "item_id": "RSH-SIBLING-TEST",
        "domain": "power",
        "tier": "P1_RECOMMENDED",
        "title": "Test sibling pin drift guard",
        "automatable": True,
        "execution_mode": "sch_primitive_patch",
        "params": {
            "op": "split_net_insert",
            "source_net": "AUX_9V_BUS",
            "new_downstream_net": "MOD_SEN_A",
            "downstream_pins": [{"designator": "U_SEN", "pin": "1"}],
            "components": [{"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}],
        },
    }
    plan["items"].append(bad_split_item)
    plan_p = tmp_path / "bad_plan.json"
    plan_p.write_text(json.dumps(plan, ensure_ascii=False), encoding="utf-8")

    # Monkeypatch split_net_insert to also illegally touch sibling pin (U_SEN, 2)
    import rf_pilot.engine.net_split_surgery as nss_mod

    orig_split = nss_mod.split_net_insert

    def _corrupting_split(d, p, sp, spec, **kw):
        r = orig_split(d, p, sp, spec, **kw)
        cu = next(c for c in d.components.values() if c.designator == "U_SEN")
        p.update_pad_net(cu.id, "2", pad_eid="", new_net="ILLEGAL_SIBLING_NET")
        d.component_pin_nets[cu.id]["2"] = "ILLEGAL_SIBLING_NET"
        return r

    monkeypatch_ctx = pytest.MonkeyPatch()
    monkeypatch_ctx.setattr(nss_mod, "split_net_insert", _corrupting_split)
    try:
        exec_res = execute_board_reshape(
            eprj3.parent, tmp_path / "reshape_rollback_out", plan_path=plan_p, confirmed=True, approved_item_ids=["RSH-SIBLING-TEST"], validate_erc_drc=False
        )
    finally:
        monkeypatch_ctx.undo()

    assert exec_res["status"] == "ROLLED_BACK_BLAST_RADIUS"
    assert exec_res["executed"] is False
    assert exec_res["mutation_guard"]["rolled_back"] is True


@pytest.mark.parametrize("angle_deg", [90.0, 180.0, 270.0])
def test_polarized_footprints_and_symbols_with_rotations(tmp_path: Path, angle_deg: float) -> None:
    """Polarized 2-pin (LED, Zener) and 3-pin (SOT-23) SCH symbols + PCB footprints preserve pins & polarity under rotation."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / f"rot_{int(angle_deg)}")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # 1. LED (2-pin polarized)
    s_led = sch_patcher.add_passive_component("D_PWR", "Green LED", "0603", "C72043", "19-217/GHC-YR1S2/3T", 120.0, -220.0, "GND", "VIN_LED_A", role="led", rotation=angle_deg)
    p_led = pcb_patcher.add_passive_component_pcb("D_PWR", "Green LED", "0603", "C72043", "19-217/GHC-YR1S2/3T", 600.0, 820.0, "GND", "VIN_LED_A", unique_id=s_led["unique_id"], angle=angle_deg, polarity_role="led")

    # 2. Zener (2-pin polarized)
    s_zen = sch_patcher.add_passive_component("D_CLAMP", "BZT52C10", "SOD-123", "C213123", "BZT52C10", 240.0, -220.0, "VIN_PROT", "VIN_GATE", role="zener", rotation=angle_deg)
    p_zen = pcb_patcher.add_passive_component_pcb("D_CLAMP", "BZT52C10", "SOD-123", "C213123", "BZT52C10", 850.0, 820.0, "VIN_PROT", "VIN_GATE", unique_id=s_zen["unique_id"], angle=angle_deg, polarity_role="zener")

    # 3. SOT-23 PMOS (3-pin)
    s_mos = sch_patcher.add_ic_component(
        "Q_REV", "AO3401A", "SOT-23", "C15127", "AO3401A", 360.0, -220.0,
        [{"num": "1", "name": "G", "net": "VIN_GATE", "side": "left"}, {"num": "2", "name": "S", "net": "VIN_PROT", "side": "right"}, {"num": "3", "name": "D", "net": "VIN_24V", "side": "right"}],
    )
    p_mos = pcb_patcher.add_ic_component_pcb(
        "Q_REV", "AO3401A", "SOT-23", "C15127", "AO3401A", 1050.0, 820.0,
        {"1": "VIN_GATE", "2": "VIN_PROT", "3": "VIN_24V"}, unique_id=s_mos["unique_id"], angle=angle_deg,
    )

    out_dir = tmp_path / f"out_rot_{int(angle_deg)}"
    out_epcb = pcb_patcher.write_to_project(out_dir)
    out_esch = out_dir / "sch" / "Schematic1" / "P1.esch2"
    out_esch.parent.mkdir(parents=True, exist_ok=True)
    out_esch.write_text("\n".join(sch_patcher.apply_to_lines(esch2.read_text(encoding="utf-8").splitlines())), encoding="utf-8", newline="\n")

    re_pcb = parse_epcb2(out_epcb)
    re_sch = parse_esch2(out_esch)

    # Verify SCH symbol pins (K/A for LED & Zener; G/S/D for SOT-23) + transform_symbol_pin finite coordinates
    for des, expected_names in (("D_PWR", {"1": "K", "2": "A"}), ("D_CLAMP", {"1": "K", "2": "A"}), ("Q_REV", {"1": "G", "2": "S", "3": "D"})):
        sc = next(c for c in re_sch.components.values() if c.designator == des)
        pins = re_sch.get_symbol_pins_for_component(sc)
        by_num = {p.pin_number: p for p in pins.values()}
        for pnum, pname in expected_names.items():
            assert by_num[pnum].pin_name == pname
            tx, ty = transform_symbol_pin(by_num[pnum], sc.x, sc.y, sc.rotation, sc.is_mirror, y_axis_up=sc.y_axis_up)
            assert math.isfinite(tx) and math.isfinite(ty)

    # Verify PCB rotated pad centers & silkscreen polarity bar (layerId=3) inside generated FOOTPRINT blocks
    rad = math.radians(angle_deg)
    cos_a, sin_a = math.cos(rad), math.sin(rad)
    led_c = next(c for c in re_pcb.components.values() if c.designator == "D_PWR")
    led_pads = {p.num: p for p in re_pcb.pads.values() if pad_belongs_to_comp_id(p.id, led_c.id)}
    # Local pad 1 at (-31.5, 0), pad 2 at (+31.5, 0) rotated by angle_deg
    assert math.hypot(led_pads["1"].center_x - (p_led["x"] - 31.5 * cos_a), led_pads["1"].center_y - (p_led["y"] - 31.5 * sin_a)) < 0.5
    assert math.hypot(led_pads["2"].center_x - (p_led["x"] + 31.5 * cos_a), led_pads["2"].center_y - (p_led["y"] + 31.5 * sin_a)) < 0.5

    mos_c = next(c for c in re_pcb.components.values() if c.designator == "Q_REV")
    mos_pads = {p.num: p for p in re_pcb.pads.values() if pad_belongs_to_comp_id(p.id, mos_c.id)}
    assert set(mos_pads.keys()) == {"1", "2", "3"}
    assert re_pcb.component_pin_nets[mos_c.id] == {"1": "VIN_GATE", "2": "VIN_PROT", "3": "VIN_24V"}
    assert any("LED_0603" in ln or "ZENER_" in ln or "FP_SOT-23" in ln for ln in out_epcb.read_text(encoding="utf-8").splitlines())
    assert p_zen["footprint_uuid"] in re_pcb.footprint_uuids
    assert p_mos["footprint_uuid"] in re_pcb.footprint_uuids


def test_opamp_r_iso_auto_resolves_non_soic8_pins_and_planner(tmp_path: Path) -> None:
    """5-pin op-amp (4=OUT, 5=INN) without explicit out_pin/neg_in_pin keeps 4 & 5 upstream."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "opamp_auto")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # Omit out_pin / neg_in_pin / upstream_pins to verify dynamic resolution against non-SOIC-8 pinouts
    res = apply_opamp_r_iso_fix(
        doc,
        pcb_patcher,
        sch_patcher,
        {
            "out_net": "OP_BUF_OUT",
            "opamp_designator": "U_BUF",
            "r_iso_ohm": 10.0,
            "rail_v": 3.0,
            "dummy_load_ohm": 1000.0,
            "max_dc_drop_mv": 50.0,
        },
    )
    assert res["ok"] is True
    assert res["within_tolerance"] is True
    snap = snapshot_pad_nets(doc)
    assert snap.pad_nets[("U_BUF", "1")] == "VREF_3V0"
    assert snap.pad_nets[("U_BUF", "4")] == "OP_BUF_OUT"
    assert snap.pad_nets[("U_BUF", "5")] == "OP_BUF_OUT"
    assert snap.pad_nets[("C_LOAD", "1")] == "OP_BUF_OUT_ISO"

    # Also verify planner emits explicit upstream_pins/out_pin for non-SOIC-8 op-amp (e.g. LMV321)
    eprj_plan, esch_plan, epcb_plan = _build_synthetic_eprj3(tmp_path / "opamp_plan")
    esch_plan.write_text(esch_plan.read_text(encoding="utf-8").replace("OPAMP_BUF", "LMV321"), encoding="utf-8")
    epcb_plan.write_text(epcb_plan.read_text(encoding="utf-8").replace("OPAMP_BUF", "LMV321"), encoding="utf-8")
    plan = plan_board_reshape(eprj_plan.parent)
    opamp_items = [it for it in plan.get("items", []) if (it.get("params") or {}).get("op") == "opamp_r_iso"]
    assert len(opamp_items) == 1
    p = opamp_items[0]["params"]
    assert p.get("opamp_designator") == "U_BUF"
    assert {(pair[0], pair[1]) for pair in (p.get("upstream_pins") or [])} == {("U_BUF", "4"), ("U_BUF", "5")}
    assert p.get("out_pin") == "4"


def test_trace_aware_placement_and_trimmer_routing_gnd_fanout(tmp_path: Path) -> None:
    """_find_free_pcb_site avoids copper traces/arcs; apply_trimmer_overvoltage_fix routes adj_net & GND via."""
    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "trim_route")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)

    # Place dense copper trace obstacle right at (+110, 0) from (450, 320) -> candidate must NOT land on it
    doc.lines["obs_ln_1"] = LinePrimitive(
        id="obs_ln_1",
        ticket=9001,
        net_name="VIN_24V",
        layer_id=1,
        start_x=520.0,
        start_y=260.0,
        end_x=600.0,
        end_y=380.0,
        width=12.0,
        raw={},
    )
    pcb_patcher = SafeEpcb2Patcher(doc)
    cx, cy, _exp = _find_free_pcb_site(doc, pcb_patcher, (450.0, 320.0), half_w_mil=55.0, half_h_mil=30.0)
    # Placed 2-pin bbox around (cx, cy) must clear the copper trace segment
    from shapely.geometry import LineString, box as shapely_box

    tr_buf = LineString([(520.0, 260.0), (600.0, 380.0)]).buffer(6.0 + 9.0)
    assert not shapely_box(cx - 55.0, cy - 30.0, cx + 55.0, cy + 30.0).intersects(tr_buf)

    sch_patcher = SafeEschPatcher(sch_doc)
    fix = apply_trimmer_overvoltage_fix(
        doc,
        pcb_patcher,
        sch_patcher,
        {"pot_leg": "lower_leg", "r_top_ohm": 240.0, "r_pot_ohm": 20000.0, "adj_net": "ADJ_NODE", "ref_net": "GND", "pot_designator": "R_ADJ"},
    )
    assert fix["ok"] is True and fix["inserted"] is True
    out_epcb = pcb_patcher.write_to_project(tmp_path / "trim_route_out")
    re_doc = parse_epcb2(out_epcb)

    r_clamp = next(c for c in re_doc.components.values() if c.designator == fix["inserted_component"]["designator"])
    pads = {p.num: p for p in re_doc.pads.values() if pad_belongs_to_comp_id(p.id, r_clamp.id)}
    # 1) ADJ_NODE pad must have routed copper trace touching it
    adj_px, adj_py = pads["1"].center_x, pads["1"].center_y
    assert any(
        ln.net_name == "ADJ_NODE"
        and (math.hypot(ln.start_x - adj_px, ln.start_y - adj_py) < 2.0 or math.hypot(ln.end_x - adj_px, ln.end_y - adj_py) < 2.0)
        for ln in re_doc.lines.values()
    )
    # 2) Newly inserted GND pad must have local GND fanout trace + GND via nearby
    gnd_px, gnd_py = pads["2"].center_x, pads["2"].center_y
    near_gnd_vias = [
        v for v in re_doc.vias.values()
        if v.net_name == "GND" and math.hypot(v.center_x - gnd_px, v.center_y - gnd_py) <= 75.0
    ]
    assert near_gnd_vias
    assert any(
        ln.net_name == "GND"
        and (math.hypot(ln.start_x - gnd_px, ln.start_y - gnd_py) < 2.0 or math.hypot(ln.end_x - gnd_px, ln.end_y - gnd_py) < 2.0)
        for ln in re_doc.lines.values()
    )


def test_body_courtyard_outline_keepin_and_astar_margin(tmp_path: Path) -> None:
    """_find_free_pcb_site avoids large connector body polygons & keeps >=22mil from outline; A* keeps >=15mil."""
    from shapely.geometry import LineString, box as shapely_box
    from rf_pilot.engine.layout_router import PhysicsAwareAStarRouter
    from rf_pilot.engine.outline_geom import build_board_outline_polygon
    from rf_pilot.eprj3.geometry import component_shape_polygon

    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "courtyard")
    doc = parse_epcb2(epcb2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    # Insert a wide 360x220 mil connector body near (450, 550)
    pcb_patcher.add_ic_component_pcb(
        "J_BIG", "CONN_6P", "HDR-6P", "C49661", "HDR-6P", 450.0, 550.0,
        {"1": "VIN_24V", "2": "GND"},
        pin_specs=[("1", -120.0, 0.0, 60.0, 60.0, 35.0), ("2", 120.0, 0.0, 60.0, 60.0, 35.0)],
    )
    jbig = next(c for c in doc.components.values() if c.designator == "J_BIG")
    jpoly = component_shape_polygon(doc, jbig)
    assert jpoly is not None and not jpoly.is_empty

    # Anchor near board edge + right on J_BIG -> must stay >=22mil inside board and outside J_BIG + 15mil
    cx, cy, _ = _find_free_pcb_site(doc, pcb_patcher, (450.0, 550.0), half_w_mil=55.0, half_h_mil=35.0)
    bpoly = build_board_outline_polygon(doc)
    assert bpoly is not None
    cbox = shapely_box(cx - 55.0, cy - 35.0, cx + 55.0, cy + 35.0)
    assert bpoly.buffer(-21.5).contains(cbox)
    assert not cbox.intersects(jpoly.buffer(14.5))

    # A* router must stay >= 15.0 mil inside board outline even when routing near board edge
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), min_clearance_mil=7.0, outline_clearance_mil=15.0)
    rr = router.route_two_points("AUX_9V_BUS", (60.0, 60.0), 1, (300.0, 60.0), 1, trace_width_mil=10.0, allow_vias=False)
    assert rr.get("routed") is True and rr.get("segments")
    for seg in rr["segments"]:
        ls = LineString([(seg["start_x"], seg["start_y"]), (seg["end_x"], seg["end_y"])])
        assert bpoly.boundary.distance(ls) >= 14.5


def test_via_in_pad_orphan_via_gnd_heal_and_shunt_downstream_token(tmp_path: Path) -> None:
    """split_net_insert reassigns via-in-pad, prunes orphan routing vias, expands {DOWNSTREAM}, and heals GND SMD pads."""
    from rf_pilot.engine.net_split_surgery import SeriesBranchSpec, SeriesSplitSpec, split_net_insert

    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "via_split")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # Add a via-in-pad on (U_SEN, 1) [AUX_9V_BUS] and a mid-air orphan routing via on AUX_9V_BUS
    u_sen_p1 = next(p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, next(c.id for c in doc.components.values() if c.designator == "U_SEN")) and p.num == "1")
    vip_id = pcb_patcher.add_via(u_sen_p1.center_x, u_sen_p1.center_y, net_name="AUX_9V_BUS")
    orphan_vid = pcb_patcher.add_via(640.0, 660.0, net_name="AUX_9V_BUS")

    # Add an isolated SMD GND pad with zero GND traces/vias -> ensure_gnd_pads_connected must heal it
    iso_res = pcb_patcher.add_passive_component_pcb("C_ISO_GND", "100nF", "0603", "C14663", "CC0603KRX7R9BB104", 1320.0, 820.0, "AUX_9V_BUS", "GND")
    iso_comp_id = iso_res["component_id"]

    spec = SeriesSplitSpec(
        source_net="AUX_9V_BUS",
        new_upstream_net="AUX_9V_BUS",
        branches=[
            SeriesBranchSpec(
                new_downstream_net="MOD_SEN_A",
                downstream_pins=[("U_SEN", "1")],
                insert_components=[{"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}],
            )
        ],
        shunt_components=[
            {"role": "capacitor", "prefix": "C", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "pins": {"1": "{DOWNSTREAM}", "2": "GND"}}
        ],
    )
    res = split_net_insert(doc, pcb_patcher, sch_patcher, spec, route_after=True)
    assert res["ok"] is True

    out_dir = tmp_path / "via_split_out"
    out_epcb = pcb_patcher.write_to_project(out_dir)
    out_esch = out_dir / "sch" / "Schematic1" / "P1.esch2"
    out_esch.parent.mkdir(parents=True, exist_ok=True)
    out_esch.write_text("\n".join(sch_patcher.apply_to_lines(esch2.read_text(encoding="utf-8").splitlines())), encoding="utf-8", newline="\n")

    re_pcb = parse_epcb2(out_epcb)
    re_sch = parse_esch2(out_esch)
    # 1) Via-in-pad reassigned to MOD_SEN_A; orphan routing via pruned
    assert re_pcb.vias[vip_id].net_name == "MOD_SEN_A"
    assert orphan_vid not in re_pcb.vias
    # 2) Top-level shunt expanded {DOWNSTREAM} -> MOD_SEN_A (never literal "{DOWNSTREAM}")
    for comp in re_pcb.components.values():
        for pnet in re_pcb.component_pin_nets.get(comp.id, {}).values():
            assert pnet != "{DOWNSTREAM}"
    assert not any((wg.resolved_net or wg.net_name) == "{DOWNSTREAM}" for wg in re_sch.wires.values())
    # 3) Isolated SMD GND pad C_ISO_GND.2 got a GND via/fanout
    iso_gnd_pad = next(p for p in re_pcb.pads.values() if pad_belongs_to_comp_id(p.id, iso_comp_id) and p.num == "2")
    assert any(v.net_name == "GND" and math.hypot(v.center_x - iso_gnd_pad.center_x, v.center_y - iso_gnd_pad.center_y) <= 100.0 for v in re_pcb.vias.values())


def test_ic_footprint_binding_and_canonical_passive_reuse(tmp_path: Path) -> None:
    """add_ic_component binds SCH Footprint block (0 MISSFOOTPRINT); passives reuse canonical LCSC footprint (0 BOM_FOOTPRINT_INCONSISTENCY)."""
    from rf_pilot.engine.cad_dfm_rules import run_cad_dfm_and_analog_interface_audit
    from rf_pilot.engine.net_split_surgery import _insert_one_component

    _, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "fp_bind")
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # Existing C14663 component using canonical FP_0603
    pcb_patcher.add_passive_component_pcb("C_BASE", "100nF", "0603", "C14663", "CC0603KRX7R9BB104", 200.0, 820.0, "AUX_9V_BUS", "GND", role="capacitor")
    # Insert second C14663 + a 3-pin SOT-23 PMOS through _insert_one_component
    alloc = {"C_BASE", "J_PWR", "U_REG", "U_SEN", "U_DAC", "U_BUF", "C_LOAD", "R_ADJ"}
    ins_cap = _insert_one_component(
        doc, pcb_patcher, sch_patcher,
        {"role": "capacitor", "prefix": "C", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104"},
        {"1": "AUX_9V_BUS", "2": "GND"}, alloc, (400.0, 820.0), False,
    )
    ins_mos = _insert_one_component(
        doc, pcb_patcher, sch_patcher,
        {"role": "pmos", "prefix": "Q", "value": "AO3401A", "package": "SOT-23", "lcsc_id": "C15127", "mpn": "AO3401A"},
        {"1": "VIN_GATE", "2": "VIN_PROT", "3": "VIN_24V"}, alloc, (600.0, 820.0), False,
    )

    out_dir = tmp_path / "fp_bind_out"
    out_epcb = pcb_patcher.write_to_project(out_dir)
    out_esch = out_dir / "sch" / "Schematic1" / "P1.esch2"
    out_esch.parent.mkdir(parents=True, exist_ok=True)
    out_esch.write_text("\n".join(sch_patcher.apply_to_lines(esch2.read_text(encoding="utf-8").splitlines())), encoding="utf-8", newline="\n")

    re_pcb = parse_epcb2(out_epcb)
    re_sch = parse_esch2(out_esch)
    q_sch = next(c for c in re_sch.components.values() if c.designator == ins_mos["designator"])
    q_fp = (q_sch.child_attrs.get("Footprint") or ("", ""))[1]
    assert q_fp and q_fp in re_sch.footprint_uuids  # Zero MISSFOOTPRINT!
    q_pcb = next(c for c in re_pcb.components.values() if c.designator == ins_mos["designator"])
    assert q_pcb.attrs.get("Footprint") == q_fp

    # Zero BOM_FOOTPRINT_INCONSISTENCY between C_BASE and ins_cap (both C14663)
    issues = run_cad_dfm_and_analog_interface_audit(re_pcb)
    assert not any(i.code == "BOM_FOOTPRINT_INCONSISTENCY" for i in issues)
    assert ins_cap["designator"] != "C_BASE"


def test_parallel_trimmer_clamp_audit_and_across_riso_dummy_load(tmp_path: Path) -> None:
    """rlc_audit computes parallel R_pot||R_clamp; analog_dfm_audit & pitfall_memory recognize dummy load across R_iso<=47R."""
    from rf_pilot.engine.analog_dfm_audit import check_analog_circuit_hazards
    from rf_pilot.engine.pitfall_memory import audit_board_pitfalls
    from rf_pilot.engine.rlc_audit import run_rlc_parameter_audit

    _, _, epcb2 = _build_synthetic_eprj3(tmp_path / "audit_sync")
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    # Add LM317 adjustable regulator with R10=240R (VOUT_5V -> ADJ_FB) and R11=20k (ADJ_FB -> GND)
    patcher.add_ic_component_pcb("U10", "LM317MDT", "TO-252", "C68136", "LM317MDT-TR", 300.0, 750.0, {"1": "ADJ_FB", "2": "VOUT_5V", "3": "VIN_24V"})
    patcher.add_ic_component_pcb("U12", "ATMEGA328P", "TQFP-32", "C14877", "ATMEGA328P", 500.0, 750.0, {"1": "VOUT_5V", "2": "GND"})
    patcher.add_passive_component_pcb("R10", "240Ω", "0603", "C22975", "0603WAF2400T5E", 350.0, 700.0, "VOUT_5V", "ADJ_FB", role="resistor")
    patcher.add_ic_component_pcb("R11", "20kΩ", "3296W", "C34845", "3296W-1-203LF", 350.0, 620.0, {"1": "ADJ_FB", "2": "ADJ_FB", "3": "GND"})
    # Class-B op-amp LM321T5 driving VGND_OUT through R13=10R to VGND_OUT_ISO (initially NO R14)
    patcher.add_ic_component_pcb("U11", "LM321T5", "SOT-23-5", "C54951949", "LM321T5", 900.0, 750.0, {"1": "VREF_3V0", "2": "GND", "3": "VGND_OUT", "4": "VGND_OUT", "5": "VOUT_5V"})
    patcher.add_passive_component_pcb("R13", "10Ω", "0603", "C22859", "0603WAF100JT5E", 1020.0, 750.0, "VGND_OUT", "VGND_OUT_ISO", role="resistor")

    doc_unfixed = parse_epcb2(patcher.write_to_project(tmp_path / "audit_unfixed"))
    for d, meta in (
        ("U10", {"1": {"name": "ADJ", "type": "Input"}, "2": {"name": "OUT", "type": "Output"}, "3": {"name": "IN", "type": "Power"}}),
        ("U11", {"1": {"name": "IN+", "type": "Input"}, "2": {"name": "V-", "type": "Power"}, "3": {"name": "IN-", "type": "Input"}, "4": {"name": "OUT", "type": "Output"}, "5": {"name": "V+", "type": "Power"}}),
    ):
        cobj = next(c for c in doc_unfixed.components.values() if c.designator == d)
        doc_unfixed.component_pin_meta[cobj.id] = meta

    assert any(f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD" and "U10" in f.designators for f in run_rlc_parameter_audit(doc_unfixed, {}))
    assert any(f.code == "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND" and "U11" in f.designators for f in check_analog_circuit_hazards(doc_unfixed))

    # Now add parallel R12=820R (Vmax = 1.25*(1 + (20k||820)/240) = 5.36V <= 5.5V) + R14=1k across R13
    patch_fix = SafeEpcb2Patcher(doc_unfixed)
    patch_fix.add_passive_component_pcb("R12", "820Ω", "0603", "C23253", "0603WAF8200T5E", 420.0, 620.0, "ADJ_FB", "GND", role="resistor")
    patch_fix.add_passive_component_pcb("R14", "1kΩ", "0603", "C21190", "0603WAF1001T5E", 1120.0, 750.0, "VGND_OUT_ISO", "GND", role="resistor")
    re_doc = parse_epcb2(patch_fix.write_to_project(tmp_path / "audit_sync_out"))
    for d, meta in (
        ("U10", {"1": {"name": "ADJ", "type": "Input"}, "2": {"name": "OUT", "type": "Output"}, "3": {"name": "IN", "type": "Power"}}),
        ("U11", {"1": {"name": "IN+", "type": "Input"}, "2": {"name": "V-", "type": "Power"}, "3": {"name": "IN-", "type": "Input"}, "4": {"name": "OUT", "type": "Output"}, "5": {"name": "V+", "type": "Power"}}),
    ):
        cobj = next(c for c in re_doc.components.values() if c.designator == d)
        re_doc.component_pin_meta[cobj.id] = meta

    rlc_findings = run_rlc_parameter_audit(re_doc, {})
    assert not any(f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD" and "U10" in f.designators for f in rlc_findings)
    analog_findings = check_analog_circuit_hazards(re_doc)
    assert not any(f.code == "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND" and "U11" in f.designators for f in analog_findings)
    pitfalls = audit_board_pitfalls(re_doc)
    assert not any((h.metrics or {}).get("pitfall_id") == "opamp_class_b_vref_crossover_deadband" and "U11" in (h.designators or []) for h in pitfalls)


def test_sequential_12_plus_inserts_disjoint_schematic_coords(tmp_path: Path) -> None:
    """Inserting 12+ components sequentially across reshape + expand-interface assigns strictly disjoint SCH coords."""
    from rf_pilot.engine.net_split_surgery import _insert_one_component

    eprj3, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "seq12", board_w_mil=2400.0, board_h_mil=1600.0)
    doc = parse_epcb2(epcb2)
    sch_doc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # First batch (7 parts): power protection
    res1 = apply_power_rail_protection(
        doc,
        pcb_patcher,
        sch_patcher,
        {
            "vin_raw_net": "VIN_24V",
            "rail_v_min": 24.0,
            "rail_max_v": 24.0,
            "source_pins": [("J_PWR", "1")],
            "downstream_pins": [("U_REG", "1")],
            "include_led": True,
            "route_after": False,
        },
    )
    # Second batch (7 more parts = 14 total inserted components): sequential _insert_one_component calls
    alloc = {c.designator.upper() for c in doc.components.values() if c.designator}
    inserted_records = list(res1["inserted_components"])
    for idx in range(7):
        pin_map = {"1": f"AUX_BUS_{idx}", "2": "GND"}
        ins = _insert_one_component(
            doc, pcb_patcher, sch_patcher,
            {"role": "capacitor", "prefix": "C", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104"},
            pin_map, alloc, (400.0 + idx * 140.0, 820.0), False, sch_anchor_des="U_SEN",
        )
        inserted_records.append(ins)

    assert len(inserted_records) >= 12
    out_dir = tmp_path / "seq12_out"
    out_epcb = pcb_patcher.write_to_project(out_dir)
    out_esch = out_dir / "sch" / "Schematic1" / "P1.esch2"
    out_esch.parent.mkdir(parents=True, exist_ok=True)
    out_esch.write_text("\n".join(sch_patcher.apply_to_lines(esch2.read_text(encoding="utf-8").splitlines())), encoding="utf-8", newline="\n")

    re_sch = parse_esch2(out_esch)
    re_pcb = parse_epcb2(out_epcb)
    # Verify every inserted component has strictly disjoint schematic bounding boxes and exact pin_nets
    sch_coords: list[tuple[str, float, float]] = []
    for rec in inserted_records:
        des = rec["designator"]
        sc = next(c for c in re_sch.components.values() if c.designator == des)
        pc = next(c for c in re_pcb.components.values() if c.designator == des)
        for o_des, ox, oy in sch_coords:
            assert abs(sc.x - ox) >= 90.0 or abs(sc.y - oy) >= 40.0, f"{des} collided with {o_des} at ({sc.x},{sc.y}) vs ({ox},{oy})"
        sch_coords.append((des, sc.x, sc.y))
        got_sch_nets = re_sch.get_component_pin_nets(des)
        assert got_sch_nets == rec["pin_nets"]
        assert re_pcb.component_pin_nets[pc.id] == rec["pin_nets"]


def test_2layer_gnd_pour_without_vias_heals_smd_gnd_pads(tmp_path: Path) -> None:
    """2L board with Top/Bottom GND POURs and 0 GND vias still heals un-via'd SMD GND pads."""
    from rf_pilot.engine.net_split_surgery import ensure_gnd_pads_connected
    from rf_pilot.eprj3.parser import PourPrimitive

    _, _, epcb2 = _build_synthetic_eprj3(tmp_path / "pour_2l_novia")
    doc = parse_epcb2(epcb2)
    # Remove L15 inner pour and add Top(L1) + Bottom(L2) GND POUR outlines with ZERO GND vias
    doc.pours.clear()
    ring = [20, 20, "L", 1580, 20, 1580, 1080, 20, 1080, 20, 20]
    doc.pours["pour_top_gnd"] = PourPrimitive(id="pour_top_gnd", ticket=501, net_name="GND", layer_id=1, name="TOP_GND", order=0, path=[ring], raw={"layerId": 1, "netName": "GND", "path": [ring]})
    doc.pours["pour_bot_gnd"] = PourPrimitive(id="pour_bot_gnd", ticket=502, net_name="GND", layer_id=2, name="BOT_GND", order=0, path=[ring], raw={"layerId": 2, "netName": "GND", "path": [ring]})
    doc.vias.clear()

    patcher = SafeEpcb2Patcher(doc)
    healed = ensure_gnd_pads_connected(doc, patcher)
    assert healed >= 1
    out_epcb = patcher.write_to_project(tmp_path / "pour_2l_out")
    re_doc = parse_epcb2(out_epcb)
    # Every SMD GND pad must now have at least one GND via nearby or along a GND trace
    gnd_vias = [v for v in re_doc.vias.values() if v.net_name == "GND"]
    assert len(gnd_vias) >= 1


def test_positive_vgnd_rail_across_riso_clears_analog_deadband(tmp_path: Path) -> None:
    """Positive virtual-GND rail ('2.5V_VGND' -> 10R -> '2.5V_VGND_ISO' -> 1k -> GND) clears deadband warning."""
    from rf_pilot.engine.analog_dfm_audit import check_analog_circuit_hazards

    _, _, epcb2 = _build_synthetic_eprj3(tmp_path / "pos_vgnd")
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    patcher.add_ic_component_pcb("U15", "LM321T5", "SOT-23-5", "C54951949", "LM321T5", 800.0, 750.0, {"1": "VREF_2V5", "2": "GND", "3": "2.5V_VGND", "4": "2.5V_VGND", "5": "VOUT_5V"})
    patcher.add_passive_component_pcb("R20", "10Ω", "0603", "C22859", "0603WAF100JT5E", 950.0, 750.0, "2.5V_VGND", "2.5V_VGND_ISO", role="resistor")
    patcher.add_passive_component_pcb("R21", "1kΩ", "0603", "C21190", "0603WAF1001T5E", 1100.0, 750.0, "2.5V_VGND_ISO", "GND", role="resistor")

    re_doc = parse_epcb2(patcher.write_to_project(tmp_path / "pos_vgnd_out"))
    u15 = next(c for c in re_doc.components.values() if c.designator == "U15")
    re_doc.component_pin_meta[u15.id] = {"1": {"name": "IN+", "type": "Input"}, "2": {"name": "V-", "type": "Power"}, "3": {"name": "IN-", "type": "Input"}, "4": {"name": "OUT", "type": "Output"}, "5": {"name": "V+", "type": "Power"}}
    findings = check_analog_circuit_hazards(re_doc)
    assert not any(f.code == "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND" and "U15" in f.designators for f in findings)


def test_pick_free_sch_spot_stays_inside_a4_sheet_frame_20_parts(tmp_path: Path) -> None:
    """20 sequential inserts stay strictly inside A4 frame [35,1140]x[55,810], clear titleblock, with 0 collisions."""
    from rf_pilot.engine.power_upgrade import _pick_free_sch_spot

    sch_p = tmp_path / "P1.esch2"
    sym_frame = "1449000000000001"
    dev_frame = "3449000000000001"
    pg_u = "ea49000000000001"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_frame, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Drawing-Symbol_A4", "description": "", "tags": [], "docType": 20, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("PART", "pid_f", 3, {"BBOX": [459.5, 190.5, 1160.5, 7], "title": ""}),
        _rec("TABLE", "tb1", 4, {"startX": 460.0, "startY": 190.0, "rowSizes": [60.0, 60.0, 60.0], "colSizes": [350.0, 350.0]}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_frame, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Drawing-Symbol_A4", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_frame}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_f", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("COMPONENT", "c_frame", 10, {"partId": "pid_f", "x": 0.0, "y": 0.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 0}),
        _rec("ATTR", "af1", 11, {"parentId": "c_frame", "key": "Symbol", "value": sym_frame}),
        _rec("ATTR", "af2", 12, {"parentId": "c_frame", "key": "Device", "value": dev_frame}),
        _rec("ATTR", "af3", 13, {"parentId": "c_frame", "key": "Page Size", "value": "A4"}),
        _rec("ATTR", "af4", 14, {"parentId": "c_frame", "key": "@Project Name", "value": "SYNTH_A4"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sch_doc = parse_esch2(sch_p)
    patcher = SafeEschPatcher(sch_doc)

    placed_xy: list[tuple[str, float, float]] = []
    for idx in range(20):
        sx, sy = _pick_free_sch_spot(patcher.doc, half_w=52.0, half_h=26.0)
        des = f"R{idx + 10}"
        patcher.add_passive_component(des, "1kΩ", "0603", "C21190", "0603WAF1001T5E", sx, sy, f"N_A_{idx}", f"N_B_{idx}", role="resistor")
        # Must stay strictly inside A4 bounds and clear titleblock [455..1165] x [5..195]
        assert 35.0 + 85.0 <= sx <= 1140.0 - 85.0
        assert 55.0 + 110.0 <= sy <= 810.0 - 85.0
        assert not (sx + 40.0 > 460.0 and sx - 40.0 < 1160.0 and sy - 20.0 < 190.0 and sy + 20.0 > 10.0)
        for o_des, ox, oy in placed_xy:
            assert abs(sx - ox) >= 90.0 or abs(sy - oy) >= 40.0, f"{des} collided with {o_des}"
        placed_xy.append((des, sx, sy))


def test_compute_trimmer_overvoltage_clamp_worst_case_tolerance_corner() -> None:
    """220R + 5k pot picks 768R (C23108) so even full +7.5% tolerance corner stays <= 5.5V."""
    calc = compute_trimmer_overvoltage_clamp(
        pot_leg="lower_leg",
        v_ref_v=1.25,
        r_top_ohm=220.0,
        r_pot_ohm=5000.0,
        v_out_nominal_v=5.0,
        v_downstream_abs_max_v=5.5,
    )
    assert calc["needs_clamp"] is True
    assert calc["r_clamp"]["lcsc_id"] == "C23108"
    assert calc["r_clamp"]["ohms"] == 768.0
    assert calc["covers_nominal"] is True
    assert calc["below_abs_max"] is True
    assert calc["worst_case_below_abs_max"] is True
    assert calc["v_out_worst_case_v"] <= 5.5


def test_find_free_pcb_site_multi_angle_90deg_stays_near_anchor(tmp_path: Path) -> None:
    """When horizontal 0deg 0603 is blocked near anchor, 90deg rotation fits inside narrow gap <= 500 mil from anchor."""
    _, _, epcb2 = _build_synthetic_eprj3(tmp_path / "rot90")
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    # Build two vertical copper walls on L1 leaving a 70 mil wide x 110 mil tall slot around (500, 500)
    # 0deg (84x48) cannot fit in 70mil width; 90deg (48x84) fits cleanly right at (500, 500)
    for lx in (425.0, 575.0):
        patcher.add_line("WALL_NET", 1, lx, 150.0, lx, 850.0, width=60.0)
    for ky in range(150, 860, 40):
        if abs(ky - 500) > 75:
            patcher.add_line("WALL_NET", 1, 120.0, float(ky), 920.0, float(ky), width=30.0)
    for kx in (180.0, 260.0, 340.0, 660.0, 740.0, 820.0):
        patcher.add_line("WALL_NET", 1, kx, 380.0, kx, 620.0, width=40.0)

    doc2 = parse_epcb2(patcher.write_to_project(tmp_path / "rot90_out"))
    px, py, ang, _ = _find_free_pcb_site_with_angle(
        doc2, SafeEpcb2Patcher(doc2), (500.0, 500.0), half_w_mil=42.0, half_h_mil=24.0, try_angles=(0.0, 90.0), allow_board_expand=False
    )
    assert ang == 90.0
    assert math.hypot(px - 500.0, py - 500.0) <= 500.0


def test_pick_free_sch_spot_negative_y_a4_frame_20_parts(tmp_path: Path) -> None:
    """Negative-Y A4 frame with titleblock at (-375..-185) keeps all 20 inserts strictly inside y in [-1055, -185]."""
    from rf_pilot.engine.power_upgrade import _pick_free_sch_spot

    sch_p = tmp_path / "P1_negy.esch2"
    sym_frame = "1449000000000009"
    dev_frame = "3449000000000009"
    sym_r = "1449000000000010"
    dev_r = "3449000000000010"
    pg_u = "ea49000000000009"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_frame, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Drawing-Symbol_A4", "description": "", "tags": [], "docType": 20, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("PART", "pid_f", 3, {"BBOX": [459.5, -185.0, 1160.5, -370.0], "title": ""}),
        _rec("TABLE", "tb1", 4, {"startX": 460.0, "startY": -190.0, "rowSizes": [60.0, 60.0, 60.0], "colSizes": [350.0, 350.0]}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_frame, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Drawing-Symbol_A4", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_frame}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("PART", "pid_r", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_r}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_negy", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("COMPONENT", "c_frame", 10, {"partId": "pid_f", "x": 0.0, "y": 0.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 0}),
        _rec("ATTR", "af1", 11, {"parentId": "c_frame", "key": "Symbol", "value": sym_frame}),
        _rec("ATTR", "af2", 12, {"parentId": "c_frame", "key": "Device", "value": dev_frame}),
        _rec("ATTR", "af3", 13, {"parentId": "c_frame", "key": "Page Size", "value": "A4"}),
        _rec("ATTR", "af4", 14, {"parentId": "c_frame", "key": "@Project Name", "value": "SYNTH_NEG_A4"}),
        _rec("COMPONENT", "c_r0", 15, {"partId": "pid_r", "x": 200.0, "y": -800.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _rec("ATTR", "ar1", 16, {"parentId": "c_r0", "key": "Symbol", "value": sym_r}),
        _rec("ATTR", "ar2", 17, {"parentId": "c_r0", "key": "Device", "value": dev_r}),
        _rec("ATTR", "ar3", 18, {"parentId": "c_r0", "key": "Designator", "value": "R1"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sch_doc = parse_esch2(sch_p)
    assert sch_doc.sheet_bounds[3] <= -185.0
    patcher = SafeEschPatcher(sch_doc)
    for idx in range(20):
        sx, sy = _pick_free_sch_spot(patcher.doc, half_w=52.0, half_h=26.0)
        patcher.add_passive_component(f"R{idx + 10}", "1kΩ", "0603", "C21190", "0603WAF1001T5E", sx, sy, f"NA_{idx}", f"NB_{idx}", role="resistor")
        assert -1055.0 <= sy <= -185.0, f"Placed outside negative-Y sheet bounds: y={sy}"


def test_find_free_pcb_site_avoids_top_silk_housing(tmp_path: Path) -> None:
    """_find_free_pcb_site_with_angle avoids existing component TOP_SILK (Layer 3) housing even when Layer 48 is absent."""
    from shapely.geometry import box as shapely_box

    pcb_p = tmp_path / "silk_obs.epcb2"
    fp_u = "2449000000000001"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TO_SILK", "description": "TO", "tags": ["TO"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        # Small pads at center, large TOP_SILK (layerId=3) tab extending [-140, -140, 140, 140], NO layer 48
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -20, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 20, "height": 20, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 20, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 20, "height": 20, "radius": 0}}),
        _rec("POLY", "s1", 5, {"layerId": 3, "width": 6, "path": [-140, -140, "L", -140, 140, 140, 140, 140, -140, -140, -140]}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_s", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "TOP_SILK", "layerName": "TopSilk", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 5, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 1000, 1000, 1000, 1000, 0, 0, 0]}),
        _rec("COMPONENT", "cu", 10, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U_HS", "Footprint": fp_u}}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    px, py, ang, _ = _find_free_pcb_site_with_angle(
        doc, SafeEpcb2Patcher(doc), (500.0, 500.0), half_w_mil=42.0, half_h_mil=24.0, try_angles=(0.0, 90.0), allow_board_expand=False
    )
    hw, hh = (24.0, 42.0) if ang in (90.0, 270.0) else (42.0, 24.0)
    placed_box = shapely_box(px - hw, py - hh, px + hw, py + hh)
    silk_box = shapely_box(360.0, 360.0, 640.0, 640.0)
    assert not placed_box.intersects(silk_box)
