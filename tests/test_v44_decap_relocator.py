"""Heterogeneous synthetic unit tests for universal decoupling capacitor relocation.

Verifies:
1. Schematic-guided 1-to-1 pairing (short wire & NetFlag proximity) across mixed header/cap rotations
   and swapped cap pin polarities on a synthetic `.eprj3` (`.esch2` + `.epcb2`) project.
2. Strict HITL confirmation gate (`confirmed=False` -> `CONFIRMATION_REQUIRED`, zero disk mutation).
3. Confirmed execution via `relocate_and_route_pcb(..., auto_relocate_misplaced_decaps=True)`:
   <= 160 mil target distance, aligned pad polarity, zero footprint overlap, clean upright silkscreen,
   `all_routed=True`, and 0 orphaned GND pads.
4. PCB-only fallback (no schematic) via standalone `relocate_misplaced_decoupling_caps` relocating
   clustered excess caps to unserved headers while preserving already-served targets & locked caps.
5. Keepout avoidance, `locked_designators` respect, and default `auto_relocate_misplaced_decaps=False`
   backward compatibility.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, box as shapely_box

from rf_pilot.engine.decap_relocator import (
    detect_misplaced_decoupling_caps,
    relocate_misplaced_decoupling_caps,
)
from rf_pilot.engine.layout_router import relocate_and_route_pcb
from rf_pilot.engine.preflight import designator_text_polygon
from rf_pilot.engine.router_astar import (
    _component_footprint_geom,
    _component_pads,
    _find_orphaned_gnd_pads,
)
from rf_pilot.engine.router_orchestrator import _prune_orphaned_signal_vias
from rf_pilot.eprj3.geometry import component_body_box, is_ground_net_name
from rf_pilot.eprj3.parser import PcbDocument, SafeEpcb2Patcher, parse_epcb2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _layer_rec(lid: int, ltype: str, lname: str, tk: int) -> str:
    return _rec(
        "LAYER",
        json.dumps(["LAYER", lid], separators=(",", ":")),
        tk,
        {
            "layerId": lid,
            "layerType": ltype,
            "layerName": lname,
            "use": True,
            "show": True,
            "locked": False,
            "activeColor": "#FFFFFF",
            "activateTransparency": 1,
            "inactiveColor": "#7F7F7F",
            "inactiveTransparency": 1,
        },
    )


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


def _fp_smd_pad(pid: str, tk: int, num: str, cx: float, cy: float, w: float, h: float) -> str:
    return _rec(
        "PAD",
        pid,
        tk,
        {
            "groupId": 0, "netName": "", "layerId": 1, "num": num, "centerX": cx, "centerY": cy, "padAngle": 0,
            "hole": None, "defaultPad": {"padType": "RECT", "width": w, "height": h, "radius": 0}, "specialPad": [],
            "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True, "padType": "NORMAL",
            "topSolderExpansion": 2, "bottomSolderExpansion": 2, "topPasteExpansion": None, "bottomPasteExpansion": None,
            "locked": False, "zIndex": tk, "connectMode": None, "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0,
        },
    )


def _fp_th_pad(pid: str, tk: int, num: str, cx: float, cy: float, dia: float = 56.0, hole_d: float = 32.0) -> str:
    return _rec(
        "PAD",
        pid,
        tk,
        {
            "groupId": 0, "netName": "", "layerId": 12, "num": num, "centerX": cx, "centerY": cy, "padAngle": 0,
            "hole": {"holeType": "ROUND", "width": hole_d, "height": hole_d},
            "defaultPad": {"padType": "ELLIPSE", "width": dia, "height": dia, "radius": 0}, "specialPad": [],
            "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True, "padType": "NORMAL",
            "topSolderExpansion": 2, "bottomSolderExpansion": 2, "topPasteExpansion": None, "bottomPasteExpansion": None,
            "locked": False, "zIndex": tk, "connectMode": None, "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0,
        },
    )


def _build_sch_paired_decap_project(
    root: Path,
    *,
    add_keepout_beside_j1: bool = False,
) -> tuple[Path, Path, Path]:
    """Synthetic `.eprj3` with 4 top headers J1..J4, bottom IC U_CTRL + local C100, and 4 clustered misplaced caps C11..C14."""
    pcb_dir = root / "pcb"
    sch_dir = root / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid, sch_uuid, sheet_uuid, pcb_uuid = "bd44000000000001", "sd44000000000001", "sh44000000000001", "pd44000000000001"
    eprj3 = root / "synth_decap_board.eprj3"
    eprj3.write_text(
        json.dumps(
            {
                "name": "synth_decap_board",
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

    sym_hdr, sym_ic, sym_cap = "1d44000000000001", "1d44000000000002", "1d44000000000003"
    fp_hdr, fp_ic, fp_cap = "2d44000000000001", "2d44000000000002", "2d44000000000003"
    dev_hdr, dev_ic, dev_cap = "3d44000000000001", "3d44000000000002", "3d44000000000003"

    def _pin_recs(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk + 1, "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "fontSize": 9, "align": "LEFT_BOTTOM"}),
            _rec("ATTR", f"{pid}p", tk + 2, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk + 2, "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "fontSize": 9, "align": "LEFT_BOTTOM"}),
        ]

    lib_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_hdr, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "HDR_1X2_PWR", "description": "", "tags": ["连接器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_pin_recs("hp1", 4, 20, 10, 180, "VDD", "1"),
        *_pin_recs("hp2", 7, 20, -10, 180, "GND", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CTRL_IC_4P", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-30, -30, 30, 30], "title": ""}),
        *_pin_recs("ip1", 4, -30, 10, 0, "VDD", "1"),
        *_pin_recs("ip2", 7, -30, -10, 0, "GND", "2"),
        *_pin_recs("ip3", 10, 30, 10, 180, "IO0", "3"),
        *_pin_recs("ip4", 13, 30, -10, 180, "IO1", "4"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_0603_STD", "description": "", "tags": ["电容"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_pin_recs("cp1", 4, 0, 20, 270, "1", "1"),
        *_pin_recs("cp2", 7, 0, -20, 90, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_hdr, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "HDR_1X2_PWR", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_hdr, "Footprint": fp_hdr}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CTRL_IC_4P", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_ic, "Footprint": fp_ic}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_0603_STD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_cap, "Footprint": fp_cap}}),
    ]

    # Schematic page: J1..J4 spaced 220 sch-units apart, paired 1-to-1 with C11..C14; U_CTRL paired with C100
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
            sch_lines.append(_rec("ATTR", f"{cid}_{ak.replace(' ', '_')}", stk, {"x": None, "y": None, "rotation": 0, "value": av, "keyVisible": False, "valueVisible": ak in ("Designator", "Value"), "key": ak, "parentId": cid, "zIndex": stk}))
            stk += 1

    def _sch_wire(wid: str, x1: float, y1: float, x2: float, y2: float, net: str) -> None:
        nonlocal stk
        sch_lines.append(_rec("WIRE", wid, stk, {"zIndex": 5}))
        stk += 1
        sch_lines.append(_rec("LINE", f"l_{wid}", stk, {"startX": x1, "startY": y1, "endX": x2, "endY": y2, "lineGroup": wid}))
        stk += 1
        sch_lines.append(_rec("ATTR", f"a_{wid}", stk, {"x": None, "y": None, "rotation": 0, "value": net, "keyVisible": False, "valueVisible": True, "key": "NET", "parentId": wid, "zIndex": stk}))
        stk += 1

    # J1-C11, J2-C12, J3-C13 connected by short direct schematic wire (35 sch-units <= 60)
    # J4-C14 connected by separate stubs within Euclidean proximity (55 sch-units <= 120)
    for idx, (jdes, cdes, bx) in enumerate((("J1", "C11", 100.0), ("J2", "C12", 340.0), ("J3", "C13", 580.0), ("J4", "C14", 820.0)), start=1):
        _sch_comp(f"sch_j{idx}", dev_hdr, sym_hdr, f"gge_j{idx}", jdes, "HDR_2P", bx, 200.0)
        if idx <= 3:
            _sch_comp(f"sch_c1{idx}", dev_cap, sym_cap, f"gge_c1{idx}", cdes, "100nF", bx + 55.0, 190.0)
            _sch_wire(f"w_j{idx}_pwr", bx + 20.0, 210.0, bx + 55.0, 210.0, "VDD_3V3")
            _sch_wire(f"w_j{idx}_gnd", bx + 20.0, 190.0, bx + 55.0, 170.0, "GND")
        else:
            # Separate VDD_3V3 stubs (proximity pairing, no direct shared wire)
            _sch_wire(f"w_j{idx}_pwr", bx + 20.0, 210.0, bx + 35.0, 210.0, "VDD_3V3")
            _sch_wire(f"w_j{idx}_gnd", bx + 20.0, 190.0, bx + 35.0, 190.0, "GND")
            _sch_comp(f"sch_c1{idx}", dev_cap, sym_cap, f"gge_c1{idx}", cdes, "100nF", bx + 75.0, 190.0)
            _sch_wire(f"w_c1{idx}_pwr", bx + 75.0, 210.0, bx + 90.0, 210.0, "VDD_3V3")
            _sch_wire(f"w_c1{idx}_gnd", bx + 75.0, 170.0, bx + 90.0, 170.0, "GND")

    # U_CTRL + local bypass C100 on schematic far below headers
    _sch_comp("sch_uctrl", dev_ic, sym_ic, "gge_u1", "U_CTRL", "SYNTH_MCU", 400.0, -100.0)
    _sch_comp("sch_c100", dev_cap, sym_cap, "gge_c100", "C100", "100nF", 340.0, -110.0)
    _sch_wire("w_u_pwr", 340.0, -90.0, 370.0, -90.0, "VDD_3V3")
    _sch_wire("w_u_gnd", 340.0, -130.0, 370.0, -110.0, "GND")

    esch2_path = sch_dir / "P1.esch2"
    esch2_path.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    # PCB: 1800 x 1200 mil, 4-layer (L1 Top, L15 Inner1_GND, L2 Bottom)
    board_w, board_h = 1800.0, 1200.0
    pcb_lines: list[str] = list(lib_lines)
    pcb_lines.extend([*_fp_head(fp_hdr, "FP_HDR_1X2"), _fp_th_pad("hp1", 10, "1", 0.0, 50.0), _fp_th_pad("hp2", 11, "2", 0.0, -50.0), _rec("NET", '["NET",""]', 12, {"retLine": True})])
    pcb_lines.extend([*_fp_head(fp_ic, "FP_IC_4P"), _fp_smd_pad("ip1", 10, "1", -60.0, 35.0, 26.0, 36.0), _fp_smd_pad("ip2", 11, "2", -60.0, -35.0, 26.0, 36.0), _fp_smd_pad("ip3", 12, "3", 60.0, 35.0, 26.0, 36.0), _fp_smd_pad("ip4", 13, "4", 60.0, -35.0, 26.0, 36.0), _rec("NET", '["NET",""]', 14, {"retLine": True})])
    pcb_lines.extend([*_fp_head(fp_cap, "FP_C0603"), _fp_smd_pad("cp1", 10, "1", -31.5, 0.0, 31.5, 35.4), _fp_smd_pad("cp2", 11, "2", 31.5, 0.0, 31.5, 35.4), _rec("NET", '["NET",""]', 12, {"retLine": True})])

    pcb_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": pcb_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "GRID", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
        _layer_rec(1, "TOP", "Top Layer", 4),
        _layer_rec(15, "SIGNAL", "Inner1_GND", 5),
        _layer_rec(2, "BOTTOM", "Bottom Layer", 6),
        _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 7),
        _layer_rec(11, "OUTLINE", "Board Outline", 8),
        _layer_rec(12, "MULTI", "Multi-Layer", 9),
        _rec("POLY", "ol_rect", 10, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "width": 10, "path": ["R", 0, board_h, board_w, board_h, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ])
    ptk = 20
    for nn in ("", "VDD_3V3", "GND", "SIG_A", "SIG_B"):
        pcb_lines.append(_rec("NET", json.dumps(["NET", nn], separators=(",", ":")), ptk, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}))
        ptk += 1

    def _pcb_comp(cid: str, dev_u: str, fp_u: str, uid: str, des: str, val: str, x: float, y: float, angle: float, pin_nets: dict[str, tuple[str, str]], locked: bool = False) -> None:
        nonlocal ptk
        for pnum, (peid, pnet) in pin_nets.items():
            pcb_lines.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, peid], separators=(",", ":")), ptk, {"partitionId": "", "padNet": pnet, "padLen": None, "propagationDelay": None, "attrsMap": {}}))
            ptk += 1
        attrs = {"Designator": des, "Value": val, "Unique ID": uid, "Footprint": fp_u, "Device": dev_u}
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"partitionId": "", "groupId": 0, "layerId": 1, "x": x, "y": y, "angle": angle, "attrs": attrs, "locked": locked, "zIndex": -1, "pinSwap": False, "pinSwapInfo": {}, "footprintPrimitives": True}))
        ptk += 1
        for ak in ("Footprint", "Device", "Designator", "Value"):
            pcb_lines.append(_rec("ATTR", f"{cid}_{ak}", ptk, {"partitionId": "", "groupID": 0, "parentId": cid, "layerId": 3, "x": round(x - 20, 2) if ak == "Designator" else None, "y": round(y + 55, 2) if ak == "Designator" else None, "key": ak, "value": attrs[ak], "keyVisible": False, "valueVisible": ak == "Designator", "fontFamily": "default", "fontSize": 40, "strokeWidth": 5.5, "bold": 0, "italic": 0, "origin": "LEFT_BOTTOM", "angle": 0, "reverse": False, "expansion": 0, "mirror": False, "locked": False, "zIndex": ptk, "specialColor": None}))
            ptk += 1

    # 4 top-edge headers J1..J4 with mixed orientations (0, 90, 180, 270 deg)
    for jid, jdes, jx, jang in (("pcb_j1", "J1", 320.0, 0.0), ("pcb_j2", "J2", 700.0, 90.0), ("pcb_j3", "J3", 1080.0, 180.0), ("pcb_j4", "J4", 1460.0, 270.0)):
        _pcb_comp(jid, dev_hdr, fp_hdr, f"gge_{jdes.lower()}", jdes, "HDR_2P", jx, 960.0, jang, {"1": ("hp1", "VDD_3V3"), "2": ("hp2", "GND")})

    # Distant IC U_CTRL at bottom + its own properly placed local cap C100
    _pcb_comp("pcb_uctrl", dev_ic, fp_ic, "gge_u1", "U_CTRL", "SYNTH_MCU", 900.0, 260.0, 0.0, {"1": ("ip1", "VDD_3V3"), "2": ("ip2", "GND"), "3": ("ip3", "SIG_A"), "4": ("ip4", "SIG_B")})
    _pcb_comp("pcb_c100", dev_cap, fp_cap, "gge_c100", "C100", "100nF", 760.0, 260.0, 270.0, {"1": ("cp1", "VDD_3V3"), "2": ("cp2", "GND")})

    # 4 misplaced 0603 decoupling caps C11..C14 clustered tightly near U_CTRL (> 650 mil from J1..J4), mixed angles & swapped pin polarity on C12/C14!
    cap_specs = (
        ("pcb_c11", "C11", 1040.0, 220.0, 0.0, {"1": ("cp1", "VDD_3V3"), "2": ("cp2", "GND")}),
        ("pcb_c12", "C12", 1120.0, 220.0, 90.0, {"1": ("cp1", "GND"), "2": ("cp2", "VDD_3V3")}),
        ("pcb_c13", "C13", 1040.0, 300.0, 180.0, {"1": ("cp1", "VDD_3V3"), "2": ("cp2", "GND")}),
        ("pcb_c14", "C14", 1120.0, 300.0, 270.0, {"1": ("cp1", "GND"), "2": ("cp2", "VDD_3V3")}),
    )
    for cid, cdes, cx, cy, cang, pnets in cap_specs:
        _pcb_comp(cid, dev_cap, fp_cap, f"gge_{cdes.lower()}", cdes, "100nF", cx, cy, cang, pnets)

    # GND vias + stubs grounding U_CTRL and C100/C11..C14 before relocation
    for idx_v, (gx, gy, vx, vy) in enumerate(
        (
            (840.0, 225.0, 840.0, 175.0),
            (760.0, 228.5, 720.0, 228.5),
            (1071.5, 220.0, 1071.5, 170.0),
            (1120.0, 188.5, 1165.0, 188.5),
            (1008.5, 300.0, 965.0, 300.0),
            (1120.0, 331.5, 1165.0, 331.5),
        ),
        start=1,
    ):
        pcb_lines.append(_rec("LINE", f"ln_gnd_init_{idx_v}", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1, "startX": gx, "startY": gy, "endX": vx, "endY": vy, "width": 12.0, "locked": False, "zIndex": -1}))
        ptk += 1
        pcb_lines.append(_rec("VIA", f"via_gnd_init_{idx_v}", ptk, {"partitionId": "", "groupId": 0, "locked": False, "zIndex": 1, "netName": "GND", "ruleName": "default", "centerX": vx, "centerY": vy, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}))
        ptk += 1

    if add_keepout_beside_j1:
        # Block right side of J1 so C11 must place cleanly on J1's left side
        ko_poly = [355.0, 840.0, "L", 520.0, 840.0, 520.0, 1080.0, 355.0, 1080.0, 355.0, 840.0]
        pcb_lines.append(_rec("REGION", "ko_j1_right", ptk, {"partitionId": "", "groupId": 0, "locked": False, "layerId": 1, "width": 1, "regionType": "PROHIBIT", "prohibitType": ["TRACK", "COPPER", "PLANE"], "path": [ko_poly], "name": "KO_RIGHT_J1"}))
        ptk += 1

    gnd_ring = [20, 20, "L", board_w - 20, 20, board_w - 20, board_h - 20, 20, board_h - 20, 20, 20]
    pcb_lines.append(_rec("POUR", "pour_l15_gnd", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "L15_GND", "order": 0, "path": [gnd_ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("POURED", '["POURED","pour_l15_gnd"]', ptk, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [gnd_ring]}]}))

    epcb2_path = pcb_dir / "PCB1.epcb2"
    epcb2_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3, esch2_path, epcb2_path


def _build_pcb_only_fallback_project(root: Path) -> Path:
    """PCB-only `.eprj3` (no schematic) with 2 unserved headers H1/H2, 1 served header H3+C20, 2 clustered caps C21/C22, 1 locked cap C29."""
    pcb_dir = root / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    board_uuid, pcb_uuid = "bf44000000000001", "pf44000000000001"
    (root / "synth_pcbonly.eprj3").write_text(
        json.dumps({"name": "synth_pcbonly", "pcb_count": 1, "format": "folder", "profile": {"boards": {board_uuid: {"uuid": board_uuid, "title": "B1", "zIndex": 1}}, "pcbs": {pcb_uuid: {"uuid": pcb_uuid, "title": "PCB1", "board": board_uuid}}}}, indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )
    fp_hdr, fp_cap = "2f44000000000001", "2f44000000000002"
    board_w, board_h = 1600.0, 1100.0
    pcb_lines: list[str] = [
        *_fp_head(fp_hdr, "FP_HDR_1X2"), _fp_th_pad("hp1", 10, "1", 0.0, 50.0), _fp_th_pad("hp2", 11, "2", 0.0, -50.0), _rec("NET", '["NET",""]', 12, {"retLine": True}),
        *_fp_head(fp_cap, "FP_C0603"), _fp_smd_pad("cp1", 10, "1", -31.5, 0.0, 31.5, 35.4), _fp_smd_pad("cp2", 11, "2", 31.5, 0.0, 31.5, 35.4), _rec("NET", '["NET",""]', 12, {"retLine": True}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": pcb_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "GRID", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
        _layer_rec(1, "TOP", "Top Layer", 4),
        _layer_rec(15, "SIGNAL", "Inner1_GND", 5),
        _layer_rec(2, "BOTTOM", "Bottom Layer", 6),
        _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 7),
        _layer_rec(11, "OUTLINE", "Board Outline", 8),
        _layer_rec(12, "MULTI", "Multi-Layer", 9),
        _rec("POLY", "ol_rect", 10, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "width": 10, "path": ["R", 0, board_h, board_w, board_h, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]
    ptk = 20
    for nn in ("", "VCC_5V", "GND"):
        pcb_lines.append(_rec("NET", json.dumps(["NET", nn], separators=(",", ":")), ptk, {"retLine": True}))
        ptk += 1

    def _add(cid: str, fp_u: str, des: str, x: float, y: float, angle: float, pnets: dict[str, tuple[str, str]], locked: bool = False) -> None:
        nonlocal ptk
        for pn, (pe, net) in pnets.items():
            pcb_lines.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pn, pe], separators=(",", ":")), ptk, {"partitionId": "", "padNet": net, "padLen": None, "propagationDelay": None, "attrsMap": {}}))
            ptk += 1
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"partitionId": "", "groupId": 0, "layerId": 1, "x": x, "y": y, "angle": angle, "attrs": {"Designator": des, "Footprint": fp_u}, "locked": locked, "zIndex": -1, "footprintPrimitives": True}))
        ptk += 1
        pcb_lines.append(_rec("ATTR", f"{cid}_Designator", ptk, {"partitionId": "", "groupID": 0, "parentId": cid, "layerId": 3, "x": round(x - 20, 2), "y": round(y + 50, 2), "key": "Designator", "value": des, "keyVisible": False, "valueVisible": True, "fontFamily": "default", "fontSize": 40, "strokeWidth": 5.5, "origin": "LEFT_BOTTOM", "angle": 0, "locked": False, "zIndex": ptk}))
        ptk += 1

    _add("pcb_h1", fp_hdr, "H1", 340.0, 860.0, 0.0, {"1": ("hp1", "VCC_5V"), "2": ("hp2", "GND")})
    _add("pcb_h2", fp_hdr, "H2", 1220.0, 860.0, 90.0, {"1": ("hp1", "VCC_5V"), "2": ("hp2", "GND")})
    _add("pcb_h3", fp_hdr, "H3", 780.0, 860.0, 0.0, {"1": ("hp1", "VCC_5V"), "2": ("hp2", "GND")})
    # C20 already serves H3 (100 mil away, angle=270 puts cp1=VCC_5V at top y+31.5 and cp2=GND at bottom y-31.5)
    _add("pcb_c20", fp_cap, "C20", 880.0, 860.0, 270.0, {"1": ("cp1", "VCC_5V"), "2": ("cp2", "GND")})
    # C21 & C22 clustered tightly (80 mil apart) far from H1/H2; C29 is locked in same cluster
    _add("pcb_c21", fp_cap, "C21", 460.0, 240.0, 0.0, {"1": ("cp1", "VCC_5V"), "2": ("cp2", "GND")})
    _add("pcb_c22", fp_cap, "C22", 540.0, 240.0, 180.0, {"1": ("cp1", "VCC_5V"), "2": ("cp2", "GND")})
    _add("pcb_c29", fp_cap, "C29", 500.0, 175.0, 0.0, {"1": ("cp1", "VCC_5V"), "2": ("cp2", "GND")}, locked=True)

    for idx_v, (gx, gy, vx, vy) in enumerate(((880.0, 828.5, 920.0, 828.5), (491.5, 240.0, 491.5, 290.0), (508.5, 240.0, 508.5, 290.0), (531.5, 175.0, 580.0, 175.0)), start=1):
        pcb_lines.append(_rec("LINE", f"ln_g_{idx_v}", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1, "startX": gx, "startY": gy, "endX": vx, "endY": vy, "width": 12.0, "locked": False, "zIndex": -1}))
        ptk += 1
        pcb_lines.append(_rec("VIA", f"v_g_{idx_v}", ptk, {"partitionId": "", "groupId": 0, "locked": False, "zIndex": 1, "netName": "GND", "ruleName": "default", "centerX": vx, "centerY": vy, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}))
        ptk += 1

    gnd_ring = [20, 20, "L", board_w - 20, 20, board_w - 20, board_h - 20, 20, board_h - 20, 20, 20]
    pcb_lines.append(_rec("POUR", "pour_l15_gnd", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "L15_GND", "order": 0, "path": [gnd_ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("POURED", '["POURED","pour_l15_gnd"]', ptk, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [gnd_ring]}]}))

    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return root


def _assert_zero_footprint_overlaps(doc: PcbDocument) -> None:
    comps = list(doc.components.values())
    for i, ca in enumerate(comps):
        ga = _component_footprint_geom(doc, ca, margin_mil=2.0)
        for cb in comps[i + 1 :]:
            gb = _component_footprint_geom(doc, cb, margin_mil=2.0)
            assert not ga.intersects(gb), f"Overlapping footprints: {ca.designator} and {cb.designator}"


def _assert_cap_polarity_and_distance(doc: PcbDocument, cap_des: str, target_des: str, rail_net: str, max_dist_mil: float = 160.0) -> None:
    cap = next(c for c in doc.components.values() if c.designator == cap_des)
    tgt = next(c for c in doc.components.values() if c.designator == target_des)
    cpads = _component_pads(doc, cap)
    tpads = _component_pads(doc, tgt)
    c_pwr = next(p for p in cpads if p.net_name.upper() == rail_net.upper())
    c_gnd = next(p for p in cpads if is_ground_net_name(p.net_name))
    t_pwr = next(p for p in tpads if p.net_name.upper() == rail_net.upper())
    t_gnd = next(p for p in tpads if is_ground_net_name(p.net_name))

    dist = math.hypot(cap.x - t_pwr.center_x, cap.y - t_pwr.center_y)
    assert dist <= max_dist_mil, f"{cap_des} dist to {target_des} power pad is {dist:.1f} mil (> {max_dist_mil})"
    d_pp = math.hypot(c_pwr.center_x - t_pwr.center_x, c_pwr.center_y - t_pwr.center_y)
    d_gp = math.hypot(c_gnd.center_x - t_pwr.center_x, c_gnd.center_y - t_pwr.center_y)
    assert d_pp < d_gp, f"{cap_des} power pad not facing {target_des} power pad ({d_pp:.1f} >= {d_gp:.1f})"
    d_gg = math.hypot(c_gnd.center_x - t_gnd.center_x, c_gnd.center_y - t_gnd.center_y)
    d_pg = math.hypot(c_pwr.center_x - t_gnd.center_x, c_pwr.center_y - t_gnd.center_y)
    assert d_gg < d_pg, f"{cap_des} GND pad not facing {target_des} GND pad ({d_gg:.1f} >= {d_pg:.1f})"
    assert not LineString([(c_pwr.center_x, c_pwr.center_y), (t_pwr.center_x, t_pwr.center_y)]).intersects(
        LineString([(c_gnd.center_x, c_gnd.center_y), (t_gnd.center_x, t_gnd.center_y)])
    ), f"{cap_des} -> {target_des} power/GND connection lines cross!"


def test_schematic_paired_detection_hitl_gate_and_confirmed_relocation(tmp_path: Path) -> None:
    """Detect all 4 exact schematic pairs, enforce confirmed=False zero-write gate, and verify full relocation + routing."""
    proj = tmp_path / "sch_decap_proj"
    _eprj3, _esch2, epcb2 = _build_sch_paired_decap_project(proj)
    before_bytes = epcb2.read_bytes()

    # 1. Auto-discover sibling schematic & detect exact 4 pairs (ignoring local C100)
    doc_before = parse_epcb2(epcb2)
    detected = detect_misplaced_decoupling_caps(doc_before)
    by_cap = {d["designator"]: d for d in detected}
    assert set(by_cap.keys()) == {"C11", "C12", "C13", "C14"}
    assert {k: v["near_designator"] for k, v in by_cap.items()} == {"C11": "J1", "C12": "J2", "C13": "J3", "C14": "J4"}
    for cap_d in detected:
        assert cap_d["target_net"] == "VDD_3V3"
        assert cap_d["pair_source"] == "schematic"
        assert cap_d["current_distance_mil"] > 500.0
        assert cap_d["suggested_xy"] is not None
        assert cap_d["suggested_angle"] in (0.0, 90.0, 180.0, 270.0)

    # 2. Default auto_relocate_misplaced_decaps=False preserves 100% backward compatibility (0 planned moves)
    res_default = relocate_and_route_pcb(proj, confirmed=False)
    assert res_default["summary"]["moved_components"] == 0
    assert res_default["auto_decap_relocations"] == []

    # 3. HITL confirmation gate: confirmed=False plans all 4 moves and writes ZERO files
    out_dir = tmp_path / "sch_decap_out"
    res_preview = relocate_and_route_pcb(proj, auto_relocate_misplaced_decaps=True, confirmed=False, output_dir=out_dir)
    assert res_preview["ok"] is True
    assert res_preview["status"] == "CONFIRMATION_REQUIRED"
    assert res_preview["applied"] is False
    assert res_preview["needs_confirmation"] is True
    assert len(res_preview["moves_planned"]) == 4
    assert len(res_preview["auto_decap_relocations"]) == 4
    assert epcb2.read_bytes() == before_bytes
    assert not out_dir.exists()

    # 4. Confirmed execution: relocate, 45 deg A* route, orphan GND repair, clean silkscreen
    res_apply = relocate_and_route_pcb(proj, auto_relocate_misplaced_decaps=True, confirmed=True, output_dir=out_dir)
    assert res_apply["ok"] is True
    assert res_apply["status"] == "APPLIED"
    assert res_apply["summary"]["moved_components"] == 4
    assert res_apply["summary"]["all_routed"] is True
    assert res_apply["summary"]["orphaned_gnd_pads_unconnected"] == 0

    re_doc = parse_epcb2(res_apply["output_epcb2"])
    for cap_des, hdr_des in (("C11", "J1"), ("C12", "J2"), ("C13", "J3"), ("C14", "J4")):
        _assert_cap_polarity_and_distance(re_doc, cap_des, hdr_des, "VDD_3V3", max_dist_mil=160.0)
    _assert_zero_footprint_overlaps(re_doc)
    assert _find_orphaned_gnd_pads(re_doc, 15) == []

    # C100 stayed untouched near U_CTRL
    c100_after = next(c for c in re_doc.components.values() if c.designator == "C100")
    assert math.hypot(c100_after.x - 760.0, c100_after.y - 260.0) < 1.0

    # Moved caps' Designator silkscreen followed them cleanly (<= 45 mil edge gap, upright 0/90 deg)
    for rec in re_doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            val = str(rec.data.get("value") or "")
            if val in ("C11", "C12", "C13", "C14"):
                comp = re_doc.components[str(rec.data["parentId"])]
                tpoly = designator_text_polygon(rec.data)
                assert tpoly is not None
                cbody = shapely_box(*component_body_box(re_doc, comp))
                assert cbody.distance(tpoly) <= 45.0
                assert float(rec.data.get("angle") or 0.0) % 360.0 in (0.0, 90.0)


def test_pcb_only_fallback_and_standalone_relocate_api(tmp_path: Path) -> None:
    """PCB-only fallback (no schematic) relocates 2 clustered caps to 2 unserved headers while leaving C20/C29 untouched."""
    proj = _build_pcb_only_fallback_project(tmp_path / "pcb_only_proj")
    epcb2 = proj / "pcb" / "PCB1.epcb2"
    before_bytes = epcb2.read_bytes()

    detected = detect_misplaced_decoupling_caps(parse_epcb2(epcb2))
    assert len(detected) == 2
    assert {d["designator"] for d in detected} == {"C21", "C22"}
    assert {d["near_designator"] for d in detected} == {"H1", "H2"}
    assert all(d["pair_source"] == "pcb_unserved" for d in detected)
    # Minimum-total-distance assignment maps left cap C21->H1 and right cap C22->H2
    pair_map = {d["designator"]: d["near_designator"] for d in detected}
    assert pair_map == {"C21": "H1", "C22": "H2"}

    out_dir = tmp_path / "pcb_only_out"
    prev = relocate_misplaced_decoupling_caps(proj, confirmed=False, output_dir=out_dir)
    assert prev["status"] == "CONFIRMATION_REQUIRED"
    assert prev["applied"] is False
    assert len(prev["moves_planned"]) == 2
    assert epcb2.read_bytes() == before_bytes
    assert not out_dir.exists()

    applied = relocate_misplaced_decoupling_caps(proj, confirmed=True, output_dir=out_dir)
    assert applied["ok"] is True
    assert applied["status"] == "APPLIED"
    assert applied["summary"]["moved_components"] == 2
    assert applied["summary"]["all_routed"] is True
    assert applied["summary"]["orphaned_gnd_pads_unconnected"] == 0

    re_doc = parse_epcb2(applied["output_epcb2"])
    _assert_cap_polarity_and_distance(re_doc, "C21", "H1", "VCC_5V", max_dist_mil=160.0)
    _assert_cap_polarity_and_distance(re_doc, "C22", "H2", "VCC_5V", max_dist_mil=160.0)
    _assert_zero_footprint_overlaps(re_doc)
    assert _find_orphaned_gnd_pads(re_doc, 15) == []

    # Already-served C20 and locked C29 must remain untouched
    c20 = next(c for c in re_doc.components.values() if c.designator == "C20")
    c29 = next(c for c in re_doc.components.values() if c.designator == "C29")
    assert math.hypot(c20.x - 880.0, c20.y - 860.0) < 1.0
    assert math.hypot(c29.x - 500.0, c29.y - 175.0) < 1.0


def test_keepout_avoidance_and_locked_designator_guard(tmp_path: Path) -> None:
    """Placement avoids PROHIBIT keepouts beside a header and respects explicit `locked_designators`."""
    proj = tmp_path / "keepout_proj"
    _eprj3, _esch2, epcb2 = _build_sch_paired_decap_project(proj, add_keepout_beside_j1=True)
    doc = parse_epcb2(epcb2)

    # Locking C11 excludes it from detection while C12..C14 remain detected
    det_locked = detect_misplaced_decoupling_caps(doc, locked_designators={"C11"})
    assert {d["designator"] for d in det_locked} == {"C12", "C13", "C14"}

    # Unlocked C11 must avoid the keepout on the right of J1 [x=355..520] and place cleanly on J1's left (x < 320)
    det_all = detect_misplaced_decoupling_caps(doc)
    c11_d = next(d for d in det_all if d["designator"] == "C11")
    assert c11_d["suggested_xy"] is not None
    assert c11_d["suggested_xy"][0] < 320.0


def test_presplit_schematic_net_pairing_compatibility(tmp_path: Path) -> None:
    """Schematic pre-split rail net (`VDD_3V3`) still pairs J1-C11 after PCB net split (`VDD_CH1`)."""
    proj = tmp_path / "presplit_proj"
    _eprj3, _esch2, epcb2 = _build_sch_paired_decap_project(proj)
    # Rename J1.1 & C11.1 on PCB only to post-split `VDD_CH1` while schematic still holds `VDD_3V3`
    raw = epcb2.read_text(encoding="utf-8")
    raw = raw.replace(
        '"id":"[\\"PAD_NET\\",\\"pcb_j1\\",\\"1\\",\\"hp1\\"]"}||{"partitionId":"","padNet":"VDD_3V3"',
        '"id":"[\\"PAD_NET\\",\\"pcb_j1\\",\\"1\\",\\"hp1\\"]"}||{"partitionId":"","padNet":"VDD_CH1"',
    )
    raw = raw.replace(
        '"id":"[\\"PAD_NET\\",\\"pcb_c11\\",\\"1\\",\\"cp1\\"]"}||{"partitionId":"","padNet":"VDD_3V3"',
        '"id":"[\\"PAD_NET\\",\\"pcb_c11\\",\\"1\\",\\"cp1\\"]"}||{"partitionId":"","padNet":"VDD_CH1"',
    )
    epcb2.write_text(raw, encoding="utf-8", newline="\n")

    det = detect_misplaced_decoupling_caps(parse_epcb2(epcb2))
    c11_d = next(d for d in det if d["designator"] == "C11")
    assert c11_d["near_designator"] == "J1"
    assert c11_d["target_net"] == "VDD_CH1"
    assert c11_d["pair_source"] == "schematic"


def test_relocate_and_route_prunes_orphaned_signal_vias(tmp_path: Path) -> None:
    """Ripping up & rerouting a power net during relocation must delete floating old transition vias."""
    proj = tmp_path / "orphan_via_proj"
    _eprj3, _esch2, epcb2 = _build_sch_paired_decap_project(proj)
    # Inject 2 floating transition vias on VDD_3V3 (simulating legacy vias left behind when old traces rip up)
    raw = epcb2.read_text(encoding="utf-8").rstrip("\n")
    extra_vias = "\n".join([
        _rec("VIA", "v_old_vdd_1", 9001, {"layerId": 12, "netName": "VDD_3V3", "x": 620.0, "y": 540.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        _rec("VIA", "v_old_vdd_2", 9002, {"layerId": 12, "netName": "VDD_3V3", "x": 760.0, "y": 540.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
    ])
    epcb2.write_text(raw + "\n" + extra_vias + "\n", encoding="utf-8", newline="\n")

    out_dir = tmp_path / "orphan_via_out"
    res = relocate_and_route_pcb(
        proj,
        auto_relocate_misplaced_decaps=True,
        confirmed=True,
        output_dir=out_dir,
    )
    assert res["ok"] is True
    assert res["summary"]["all_routed"] is True
    re_doc = parse_epcb2(res["output_epcb2"])
    assert "v_old_vdd_1" not in re_doc.vias
    assert "v_old_vdd_2" not in re_doc.vias


def test_prune_orphaned_signal_vias_preserves_inner_layer_pour_and_locked_bridge(tmp_path: Path) -> None:
    """P0-2: Preserve live vias connected via 4-layer L17 trace, copper POUR, or locked bridge; delete truly floating unlocked via."""
    pcb_path = tmp_path / "p0_2_4layer" / "pcb" / "PCB1.epcb2"
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    l17_pour_ring = [480.0, 220.0, "L", 720.0, 220.0, 720.0, 380.0, 480.0, 380.0, 480.0, 220.0]
    recs = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "p02-4l-001", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _layer_rec(1, "TOP", "Top Layer", 3),
        _layer_rec(15, "SIGNAL", "Inner1_GND", 4),
        _layer_rec(17, "SIGNAL", "Inner2_PWR", 5),
        _layer_rec(2, "BOTTOM", "Bottom Layer", 6),
        _layer_rec(11, "OUTLINE", "Board Outline", 7),
        _layer_rec(12, "MULTI", "Multi-Layer", 8),
        _rec("POLY", "ol", 9, {"layerId": 11, "netName": "", "width": 6.0, "path": ["R", 0.0, 1000.0, 1400.0, 1000.0, 0, 0], "polyType": "BOARD_OUTLINE"}),
        # Case 1: TH pad (layer 12) -> L17 inner trace -> unlocked via v_live_l17
        _rec("PAD", "pad_th_1", 20, {"layerId": 12, "num": "1", "netName": "VDD_3V3", "centerX": 150.0, "centerY": 300.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"holeType": "ROUND", "width": 32.0, "height": 32.0}}),
        _rec("LINE", "ln_l17_live", 21, {"layerId": 17, "netName": "VDD_3V3", "startX": 150.0, "startY": 300.0, "endX": 340.0, "endY": 300.0, "width": 12.0}),
        _rec("VIA", "v_live_l17", 22, {"netName": "VDD_3V3", "centerX": 340.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": False}),
        # Case 2: TH pad (layer 12) -> L17 copper POUR -> unlocked via v_live_pour (zero lines!)
        _rec("PAD", "pad_th_2", 23, {"layerId": 12, "num": "2", "netName": "VDD_3V3", "centerX": 520.0, "centerY": 300.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"holeType": "ROUND", "width": 32.0, "height": 32.0}}),
        _rec("POUR", "pour_l17_vdd", 24, {"layerId": 17, "netName": "VDD_3V3", "name": "L17_VDD", "order": 0, "path": [l17_pour_ring]}),
        _rec("VIA", "v_live_pour", 25, {"netName": "VDD_3V3", "centerX": 680.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": False}),
        # Case 3: SMD L1 pad -> L1 trace -> LOCKED bridge via -> L2 trace -> unlocked via v_live_via_locked
        _rec("PAD", "pad_smd_l1", 26, {"layerId": 1, "num": "1", "netName": "VDD_3V3", "centerX": 150.0, "centerY": 650.0, "defaultPad": {"padType": "RECT", "width": 28.0, "height": 28.0}}),
        _rec("LINE", "ln_l1_bridge", 27, {"layerId": 1, "netName": "VDD_3V3", "startX": 150.0, "startY": 650.0, "endX": 300.0, "endY": 650.0, "width": 10.0}),
        _rec("VIA", "v_locked_bridge", 28, {"netName": "VDD_3V3", "centerX": 300.0, "centerY": 650.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": True}),
        _rec("LINE", "ln_l2_bridge", 29, {"layerId": 2, "netName": "VDD_3V3", "startX": 300.0, "startY": 650.0, "endX": 460.0, "endY": 650.0, "width": 10.0}),
        _rec("VIA", "v_live_via_locked", 30, {"netName": "VDD_3V3", "centerX": 460.0, "centerY": 650.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": False}),
        # Case 4: Locked floating via (preserved due to locked flag) & truly floating unlocked via (must be deleted!)
        _rec("VIA", "v_locked_float", 31, {"netName": "VDD_3V3", "centerX": 900.0, "centerY": 650.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": True}),
        _rec("VIA", "v_dead_float", 32, {"netName": "VDD_3V3", "centerX": 1100.0, "centerY": 650.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL", "locked": False}),
    ]
    pcb_path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_path)
    patcher = SafeEpcb2Patcher(doc)
    deleted = _prune_orphaned_signal_vias(doc, patcher, {"VDD_3V3"})

    assert deleted == ["v_dead_float"]
    assert "v_dead_float" not in doc.vias
    for keep_id in ("v_live_l17", "v_live_pour", "v_locked_bridge", "v_live_via_locked", "v_locked_float"):
        assert keep_id in doc.vias, f"Live/locked via {keep_id} was wrongly pruned!"


def test_decap_max_ok_dist_override_and_auto_lock_core_zones(tmp_path: Path) -> None:
    """P2-2 & P2-3: Honor tight `max_ok_dist_mil` directly and avoid locked core zones up front during standalone relocation."""
    proj = tmp_path / "p2_decap_proj"
    _eprj3, _esch2, epcb2 = _build_sch_paired_decap_project(proj)
    doc = parse_epcb2(epcb2)
    # C100 sits at (760, 260) while U_CTRL pin 1 is at (840, 295) -> distance ~87.3 mil;
    # passing max_ok_dist_mil=70.0 (< default already_adjacent_mil=200.0) must directly flag C100!
    det_tight = detect_misplaced_decoupling_caps(doc, max_ok_dist_mil=70.0)
    assert "C100" in {d["designator"] for d in det_tight}

    # Add a core-zone PMIC right on the right side of J1 so auto_lock_core_zones=True must plan C11 on J1's left!
    raw = epcb2.read_text(encoding="utf-8").rstrip("\n")
    pmic_rec = _rec(
        "COMPONENT",
        "pcb_pmic_core",
        9100,
        {
            "partitionId": "",
            "groupId": 0,
            "layerId": 1,
            "x": 450.0,
            "y": 960.0,
            "angle": 0.0,
            "attrs": {"Designator": "U_PMIC", "DeviceName": "RK809-5 PMIC", "3D Model Title": "QFN68_L7.0-W7.0"},
            "locked": False,
            "zIndex": -1,
        },
    )
    epcb2.write_text(raw + "\n" + pmic_rec + "\n", encoding="utf-8", newline="\n")

    prev = relocate_misplaced_decoupling_caps(proj, auto_lock_core_zones=True, confirmed=False)
    assert prev["ok"] is True
    assert prev["blocked_moves"] == []
    c11_mv = next(m for m in prev["moves_planned"] if m["designator"] == "C11")
    # C11 must be planned on the left of J1 (x < 320), cleanly outside U_PMIC's locked core zone!
    assert c11_mv["new_x"] < 320.0



