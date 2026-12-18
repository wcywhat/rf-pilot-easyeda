"""Comprehensive tests for Milestone M3: Tiered Reshape Planner, Confirmation Gate & Scenarios A/B/C."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.eprj3.geometry import build_layer_copper_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2
from rf_pilot.engine.cost_down import analyze_cost_down_basic_bom
from rf_pilot.engine.gpio_remap import find_safe_idle_gpios
from rf_pilot.engine.power_upgrade import build_power_upgrade_reshape_items
from rf_pilot.engine.preflight import PreflightFinding, PreflightReport, run_preflight_audit
from rf_pilot.engine.reshape_planner import compute_source_fingerprint, execute_board_reshape, plan_board_reshape


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pin_attr(aid: str, tk: int, pid: str, k: str, v: str) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "partId": "pid1",
            "groupId": "",
            "locked": False,
            "zIndex": tk,
            "parentId": pid,
            "key": k,
            "value": v,
            "keyVisible": False,
            "valueVisible": False,
            "x": None,
            "y": None,
            "rotation": 0,
            "color": None,
            "fillColor": None,
            "fontFamily": None,
            "fontSize": 9,
            "strikeout": False,
            "underline": False,
            "italic": False,
            "fontWeight": False,
            "align": "LEFT_BOTTOM",
        },
    )


def _sch_attr(aid: str, tk: int, cid: str, k: str, v: str, vis: bool = False) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "x": None,
            "y": None,
            "rotation": None,
            "color": None,
            "fontFamily": None,
            "fontSize": None,
            "fontWeight": None,
            "italic": None,
            "underline": None,
            "align": None,
            "value": v,
            "keyVisible": False,
            "valueVisible": vis,
            "key": k,
            "fillColor": None,
            "parentId": cid,
            "zIndex": tk,
        },
    )


def _pcb_attr(aid: str, tk: int, cid: str, k: str, v: str) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "partitionId": "",
            "groupID": 0,
            "parentId": cid,
            "layerId": 3,
            "x": None,
            "y": None,
            "key": k,
            "value": v,
            "keyVisible": False,
            "valueVisible": False,
            "fontFamily": "default",
            "fontSize": 45,
            "strokeWidth": 6,
            "bold": 0,
            "italic": 0,
            "origin": "LEFT_BOTTOM",
            "angle": 0,
            "reverse": False,
            "expansion": 0,
            "mirror": False,
            "locked": False,
            "zIndex": tk,
            "specialColor": None,
        },
    )


def _build_synthetic_multi_scenario_project(proj_dir: Path) -> Path:
    """Create a complete SCH + PCB .eprj3 folder exercising Scenario A (cost_down), B (power), and C (GPIO remap)."""
    pcb_dir = proj_dir / "pcb"
    sch_dir = proj_dir / "sch"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "demo.eprj3").write_text('{"name":"demo_m3"}\n', encoding="utf-8")

    sym_2p = "1000000000000001"
    sym_mcu = "1000000000000002"
    sym_ldo = "1000000000000003"
    sym_rf = "1000000000000004"

    fp_0603 = "2000000000000001"
    fp_0402 = "2000000000000002"
    fp_mcu = "2000000000000003"
    fp_ldo = "2000000000000004"
    fp_sma = "2000000000000005"

    dev_mcu = "3000000000000001"
    dev_ldo = "3000000000000002"
    dev_cap = "3000000000000003"
    dev_res = "3000000000000004"
    dev_ind = "3000000000000005"
    dev_sma = "3000000000000006"

    # Build shared library blocks + SCH_PAGE
    sch_lines = [
        # 2-pin passive symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
        _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
        _pin_attr("pa4", 9, "e2", "Pin Number", "2"),
        # MCU symbol (ESP32-S3-WROOM-1-N8R8 with GPIO36, GPIO43, GPIO45, GPIO10, VDD, GND)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-40, -60, 40, 60], "title": ""}),
        _rec("PIN", "mp1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": 40, "y": 40, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa1", 5, "mp1", "Pin Name", "GPIO36"),
        _pin_attr("mpa2", 6, "mp1", "Pin Number", "1"),
        _rec("PIN", "mp2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 40, "y": 20, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa3", 8, "mp2", "Pin Name", "GPIO43"),
        _pin_attr("mpa4", 9, "mp2", "Pin Number", "2"),
        _rec("PIN", "mp3", 10, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": 40, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa5", 11, "mp3", "Pin Name", "GPIO10"),
        _pin_attr("mpa6", 12, "mp3", "Pin Number", "3"),
        _rec("PIN", "mp4", 13, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 13, "display": True, "x": 40, "y": -20, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa7", 14, "mp4", "Pin Name", "GPIO45"),
        _pin_attr("mpa8", 15, "mp4", "Pin Number", "4"),
        _rec("PIN", "mp5", 16, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 16, "display": True, "x": -40, "y": 20, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa9", 17, "mp5", "Pin Name", "3V3"),
        _pin_attr("mpa10", 18, "mp5", "Pin Number", "5"),
        _pin_attr("mpa10t", 19, "mp5", "Pin Type", "Power"),
        _rec("PIN", "mp6", 20, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 20, "display": True, "x": -40, "y": -20, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa11", 21, "mp6", "Pin Name", "GND"),
        _pin_attr("mpa12", 22, "mp6", "Pin Number", "6"),
        # LDO symbol (3 pins: VIN, VOUT, GND)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_ldo, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "AMS1117-3.3", "description": "", "tags": ["线性稳压器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-20, -20, 20, 20], "title": ""}),
        _rec("PIN", "lp1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("lpa1", 5, "lp1", "Pin Name", "VIN"),
        _pin_attr("lpa2", 6, "lp1", "Pin Number", "1"),
        _rec("PIN", "lp2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("lpa3", 8, "lp2", "Pin Name", "VOUT"),
        _pin_attr("lpa4", 9, "lp2", "Pin Number", "2"),
        _rec("PIN", "lp3", 10, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": 0, "y": -20, "length": 10, "rotation": 90, "color": None, "pinShape": "NONE"}),
        _pin_attr("lpa5", 11, "lp3", "Pin Name", "GND"),
        _pin_attr("lpa6", 12, "lp3", "Pin Number", "3"),
        # RF SMA connector symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_rf, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SMA_CONN", "description": "", "tags": ["连接器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        _rec("PIN", "sp1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("spa1", 5, "sp1", "Pin Name", "RF"),
        _pin_attr("spa2", 6, "sp1", "Pin Number", "1"),
        _rec("PIN", "sp2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("spa3", 8, "sp2", "Pin Name", "GND"),
        _pin_attr("spa4", 9, "sp2", "Pin Number", "2"),
        # DEVICEs
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ldo, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "AMS1117-3.3", "tags": ["线性稳压器"], "source": "", "images": [], "attributes": {"Symbol": sym_ldo, "Footprint": fp_ldo}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_res, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ind, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "IND_SMD", "tags": ["电感"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_sma, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SMA-KWE", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_rf, "Footprint": fp_sma}}),
        # SCH_PAGE
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": "9000000000000001", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
    ]

    tk = 10
    def _add_sch_comp(cid: str, dev_u: str, sym_u: str, uid: str, des: str, val: str, x: float, y: float, extra: dict[str, str] | None = None):
        nonlocal tk
        sch_lines.append(_rec("COMPONENT", cid, tk, {"partId": "pid1", "x": x, "y": y, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}))
        tk += 1
        attrs = {"Symbol": sym_u, "Device": dev_u, "Unique ID": uid, "Designator": des, "Value": val}
        if extra:
            attrs.update(extra)
        for ak, av in attrs.items():
            sch_lines.append(_sch_attr(f"{cid}_{ak.replace(' ', '_')}", tk, cid, ak, av, vis=(ak in ("Designator", "Value"))))
            tk += 1

    # U1 MCU at (100, -100)
    _add_sch_comp("sch_u1", dev_mcu, sym_mcu, "gge1", "U1", "ESP32-S3-WROOM-1-N8R8", 100, -100)
    # Wire on U1 pin 1 (GPIO36 at (140, -60)) -> SPI_CS
    sch_lines.append(_rec("WIRE", "w_spi", tk, {"zIndex": 5}))
    tk += 1
    sch_lines.append(_rec("LINE", "l_spi", tk, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 140, "startY": -60, "endX": 180, "endY": -60, "lineGroup": "w_spi"}))
    tk += 1
    sch_lines.append(_sch_attr("a_spi", tk, "w_spi", "NET", "SPI_CS", vis=True))
    tk += 1

    # U2 LDO (12V -> 3V3)
    _add_sch_comp("sch_u2", dev_ldo, sym_ldo, "gge2", "U2", "AMS1117-3.3", 300, -100)
    # C1 on 12V: overstressed 6.3V 10uF 0603 (triggers CAP_VOLTAGE_OVERSTRESS -> power_upgrade, protected from cost_down!)
    _add_sch_comp("sch_c1", dev_cap, sym_2p, "gge3", "C1", "10uF", 240, -200, {"Voltage Rating": "6.3V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part"})
    # C2 on 3V3: Extended 100nF 50V 0603 (Scenario A: auto_swap_basic -> C14663)
    _add_sch_comp("sch_c2", dev_cap, sym_2p, "gge4", "C2", "100nF", 320, -200, {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part"})
    # R1: Extended 10k 0402 (Scenario A: auto_swap_basic -> C25744)
    _add_sch_comp("sch_r1", dev_res, sym_2p, "gge5", "R1", "10kΩ", 400, -200, {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part"})
    # C3: RF matching / C0G 10pF 0402 (Scenario A: RF/C0G exempt -> MANUAL_REVIEW)
    _add_sch_comp("sch_c3", dev_cap, sym_2p, "gge6", "C3", "10pF", 480, -200, {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part"})
    # C4: 0402 10uF 25V Extended (Scenario A: no 0402 25V Basic, larger 0603 C96446 exists -> package_change_required MANUAL_REVIEW)
    _add_sch_comp("sch_c4", dev_cap, sym_2p, "gge7", "C4", "10uF", 560, -200, {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part"})
    # R2: DNP Extended resistor (must be skipped!)
    _add_sch_comp("sch_r2", dev_res, sym_2p, "gge8", "R2", "DNP", 640, -200, {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no"})
    # J1 SMA + L1 (3.9nH RF inductor)
    _add_sch_comp("sch_j1", dev_sma, sym_rf, "gge9", "J1", "SMA", 720, -100)
    _add_sch_comp("sch_l1", dev_ind, sym_2p, "gge10", "L1", "3.9nH", 720, -200, {"Supplier Footprint": "0402", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part"})

    (sch_dir / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    # Build PCB1.epcb2
    def _layer_rec(lid: int, ltype: str, lname: str, tk_val: int) -> str:
        return _rec(
            "LAYER",
            json.dumps(["LAYER", lid], separators=(",", ":")),
            tk_val,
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

    def _fp_header(fp_u: str, title: str) -> list[str]:
        return [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": title, "description": "", "tags": [title], "source": ""}),
            _layer_rec(1, "TOP", "Top Layer", 2),
            _layer_rec(2, "BOTTOM", "Bottom Layer", 3),
            _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 4),
            _layer_rec(4, "BOT_SILK", "Bottom Silkscreen Layer", 5),
            _layer_rec(11, "OUTLINE", "Board Outline", 6),
            _layer_rec(12, "MULTI", "Multi-Layer", 7),
            _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 8, {"layerId": 1}),
            _rec("CANVAS", "CANVAS", 9, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        ]

    def _fp_pad(pid: str, tk_val: int, num: str, cx: float, cy: float, w: float, h: float) -> str:
        return _rec(
            "PAD",
            pid,
            tk_val,
            {
                "groupId": 0,
                "netName": "",
                "layerId": 1,
                "num": num,
                "centerX": cx,
                "centerY": cy,
                "padAngle": 0,
                "hole": None,
                "defaultPad": {"padType": "RECT", "width": w, "height": h, "radius": 0},
                "specialPad": [],
                "padOffsetX": 0,
                "padOffsetY": 0,
                "relativeAngle": 0,
                "plated": True,
                "padType": "NORMAL",
                "topSolderExpansion": 2,
                "bottomSolderExpansion": 2,
                "topPasteExpansion": None,
                "bottomPasteExpansion": None,
                "locked": False,
                "zIndex": tk_val,
                "connectMode": None,
                "spokeSpace": None,
                "spokeWidth": None,
                "spokeAngle": None,
                "padLen": 0,
            },
        )

    def _make_2p_fp(fp_u: str, title: str, px: float, pw: float, ph: float) -> list[str]:
        return [
            *_fp_header(fp_u, title),
            _fp_pad("p1", 10, "1", -px, 0, pw, ph),
            _fp_pad("p2", 11, "2", px, 0, pw, ph),
            _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]

    pcb_lines: list[str] = []
    pcb_lines.extend(_make_2p_fp(fp_0603, "0603", 31.5, 31.5, 35.4))
    pcb_lines.extend(_make_2p_fp(fp_0402, "0402", 17.7, 19.7, 21.3))
    pcb_lines.extend(_make_2p_fp(fp_sma, "SMA-KWE", 50.0, 35.0, 35.0))
    # MCU footprint (6 pads)
    pcb_lines.extend([
        *_fp_header(fp_mcu, "ESP32-S3-WROOM-1"),
        _fp_pad("mp1", 10, "1", -60, 60, 20, 20),
        _fp_pad("mp2", 11, "2", -60, 20, 20, 20),
        _fp_pad("mp3", 12, "3", -60, -20, 20, 20),
        _fp_pad("mp4", 13, "4", -60, -60, 20, 20),
        _fp_pad("mp5", 14, "5", 60, 30, 24, 24),
        _fp_pad("mp6", 15, "6", 60, -30, 24, 24),
        _rec("NET", '["NET",""]', 16, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
    ])
    # LDO footprint (3 pads)
    pcb_lines.extend([
        *_fp_header(fp_ldo, "SOT-223"),
        _fp_pad("lp1", 10, "1", -40, 0, 24, 24),
        _fp_pad("lp2", 11, "2", 40, 0, 24, 24),
        _fp_pad("lp3", 12, "3", 0, -40, 24, 24),
        _rec("NET", '["NET",""]', 13, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
    ])

    pcb_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "8000000000000001", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": "b001", "zIndex": None}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "altSnapXSize": 1, "altSnapYSize": 1, "gridType": "GRID", "multiGridType": "NONE", "multiGridRatio": 5, "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
        _layer_rec(1, "TOP", "Top Layer", 4),
        _layer_rec(15, "SIGNAL", "Inner1", 5),
        _layer_rec(2, "BOTTOM", "Bottom Layer", 6),
        _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 7),
        _layer_rec(4, "BOT_SILK", "Bottom Silkscreen Layer", 8),
        _layer_rec(11, "OUTLINE", "Board Outline", 9),
        _layer_rec(12, "MULTI", "Multi-Layer", 10),
        _rec("LINE", "ol1", 11, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1400, "endY": 0, "width": 4, "locked": True, "zIndex": -1}),
        _rec("LINE", "ol2", 12, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "startX": 1400, "startY": 0, "endX": 1400, "endY": 900, "width": 4, "locked": True, "zIndex": -1}),
        _rec("LINE", "ol3", 13, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "startX": 1400, "startY": 900, "endX": 0, "endY": 900, "width": 4, "locked": True, "zIndex": -1}),
        _rec("LINE", "ol4", 14, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "startX": 0, "startY": 900, "endX": 0, "endY": 0, "width": 4, "locked": True, "zIndex": -1}),
    ])

    ptk = 20
    for net_n in ("GND", "12V", "3V3", "SPI_CS", "RF_ANT", "RF_CHIP"):
        pcb_lines.append(_rec("NET", json.dumps(["NET", net_n], separators=(",", ":")), ptk, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}))
        ptk += 1

    def _add_pcb_comp(cid: str, dev_u: str, fp_u: str, uid: str, des: str, val: str, x: float, y: float, pin_nets: dict[str, tuple[str, str]], extra: dict[str, str] | None = None):
        nonlocal ptk
        attrs = {"Designator": des, "Value": val, "Unique ID": uid, "Footprint": fp_u, "Device": dev_u}
        if extra:
            attrs.update(extra)
        for pnum, (peid, pnet) in pin_nets.items():
            pcb_lines.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, peid], separators=(",", ":")), ptk, {"partitionId": "", "padNet": pnet, "padLen": None, "propagationDelay": None, "attrsMap": {}}))
            ptk += 1
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"partitionId": "", "groupId": 0, "layerId": 1, "x": x, "y": y, "angle": 0, "attrs": attrs, "locked": False, "zIndex": -1, "pinSwap": False, "pinSwapInfo": {}, "footprintPrimitives": True}))
        ptk += 1
        for ak in ("Designator", "Value"):
            pcb_lines.append(_pcb_attr(f"{cid}_{ak}", ptk, cid, ak, attrs[ak]))
            ptk += 1

    # U1 at (260, 450): pad 1 (mp1) at (200, 510), pad 3 (mp3, GPIO10) at (200, 430)
    _add_pcb_comp(
        "pcb_u1", dev_mcu, fp_mcu, "gge1", "U1", "ESP32-S3-WROOM-1-N8R8", 260, 450,
        {"1": ("mp1", "SPI_CS"), "5": ("mp5", "3V3"), "6": ("mp6", "GND")},
        {"DeviceName": "ESP32-S3-WROOM-1-N8R8"},
    )
    # U2 LDO at (500, 200) -> 12V to 3V3 (3V3 has NO cap -> LDO_OUTPUT_BULK_CAP_MISSING / LDO_MISSING_CAP)
    _add_pcb_comp(
        "pcb_u2", dev_ldo, fp_ldo, "gge2", "U2", "AMS1117-3.3", 500, 200,
        {"1": ("lp1", "12V"), "2": ("lp2", "3V3"), "3": ("lp3", "GND")},
        {"DeviceName": "AMS1117-3.3"},
    )
    # C1 at (400, 200): 6.3V on 12V rail (CAP_VOLTAGE_OVERSTRESS)
    _add_pcb_comp(
        "pcb_c1", dev_cap, fp_0603, "gge3", "C1", "10uF", 400, 200,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "6.3V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part"},
    )
    # C2 at (320, 450): Extended 100nF 50V 0603 on 3V3 -> auto_swap_basic C14663
    # Wait: put C2 on 12V or 5V so LDO 3V3 still triggers LDO_MISSING_CAP! Put C2 on 12V!
    _add_pcb_comp(
        "pcb_c2", dev_cap, fp_0603, "gge4", "C2", "100nF", 400, 320,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part"},
    )
    # R1 at (120, 510): pad 2 at (140, 510) on SPI_CS -> peer pad of U1.1!
    _add_pcb_comp(
        "pcb_r1", dev_res, fp_0402, "gge5", "R1", "10kΩ", 120, 510,
        {"1": ("p1", "GND"), "2": ("p2", "SPI_CS")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part"},
    )
    # C3 at (900, 600): C0G 10pF 0402 (RF / C0G exempt)
    _add_pcb_comp(
        "pcb_c3", dev_cap, fp_0402, "gge6", "C3", "10pF", 900, 600,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "GND")},
        {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part"},
    )
    # C4 at (700, 600): 0402 10uF 25V Extended (needs package change for Basic)
    _add_pcb_comp(
        "pcb_c4", dev_cap, fp_0402, "gge7", "C4", "10uF", 700, 600,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part"},
    )
    # R2 at (700, 700): DNP
    _add_pcb_comp(
        "pcb_r2", dev_res, fp_0402, "gge8", "R2", "DNP", 700, 700,
        {"1": ("p1", "SPI_CS"), "2": ("p2", "GND")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no"},
    )
    # J1 SMA + L1 (3.9nH RF inductor)
    _add_pcb_comp(
        "pcb_j1", dev_sma, fp_sma, "gge9", "J1", "SMA-KWE", 1200, 600,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "GND")},
        {"DeviceName": "SMA-KWE"},
    )
    _add_pcb_comp(
        "pcb_l1", dev_ind, fp_0402, "gge10", "L1", "3.9nH", 1050, 600,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "RF_CHIP")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part"},
    )

    # Copper traces & pours:
    # SPI_CS trace from U1.1 (200, 510) -> R1.2 (137.7, 510)
    pcb_lines.append(_rec("LINE", "tr_spi_1", ptk, {"partitionId": "", "groupId": 0, "netName": "SPI_CS", "layerId": 1, "startX": 200, "startY": 510, "endX": 137.7, "endY": 510, "width": 8, "locked": False, "zIndex": -1}))
    ptk += 1
    # Skinny 12V trunk from C1(400,200) to U2(460,200) and power via
    pcb_lines.append(_rec("LINE", "tr_12v_skinny", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 1, "startX": 400, "startY": 200, "endX": 460, "endY": 200, "width": 6, "locked": False, "zIndex": -1}))
    ptk += 1
    # 3V3 trace from U2.2 (540, 200) -> U1.5 (320, 480)
    pcb_lines.append(_rec("LINE", "tr_3v3", ptk, {"partitionId": "", "groupId": 0, "netName": "3V3", "layerId": 1, "startX": 540, "startY": 200, "endX": 320, "endY": 480, "width": 20, "locked": False, "zIndex": -1}))
    ptk += 1
    # GND pour on L15 + PROHIBIT keepout + oversized 12V pour protruding outside outline
    pcb_lines.append(_rec("POUR", "pour_gnd_l15", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND_L15", "order": 0, "path": [[20, 20, "L", 1380, 20, 1380, 880, 20, 880, 20, 20]], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("REGION", "ko_rf", ptk, {"partitionId": "", "groupId": 0, "locked": False, "layerId": 2, "width": 1, "regionType": "PROHIBIT", "prohibitType": ["TRACK", "COPPER", "PLANE"], "path": [[1100, 500, "L", 1350, 500, 1350, 750, 1100, 750, 1100, 500]], "name": "ANT_KO"}))
    ptk += 1
    pcb_lines.append(_rec("POUR", "pour_12v_bot", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 2, "width": 1, "name": "PWR_12V", "order": 1, "path": [[-20, -20, "L", 1450, -20, 1450, 800, -20, 800, -20, -20]], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("POURED", '["POURED","pour_12v_bot"]', ptk, {"targetId": "pour_12v_bot", "pourFill": [{"strokeWidth": 0, "fill": True, "path": [[-20, -20, "L", 1450, -20, 1450, 800, -20, 800, -20, -20]]}]}))

    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return proj_dir


def test_plan_read_only_tiering_and_strict_confirmation_gate(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify read-only planning, tiering, strict `confirmed is True` gate, hash/fingerprint & session guards."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_gate")
    fp_before = compute_source_fingerprint(proj)

    plan_out = tmp_path / "plan_out"
    plan = plan_board_reshape(proj, output_dir=plan_out)
    fp_after = compute_source_fingerprint(proj)
    assert fp_before == fp_after  # Strictly read-only on source files

    assert plan["confirmation_required"] is True
    assert len(plan["plan_hash"]) == 12
    assert plan["source_fingerprint"] == fp_before
    assert plan["tier_counts"]["P0_CRITICAL"] >= 2  # C1 overstress + U1 GPIO36 Octal PSRAM conflict
    assert plan["tier_counts"]["P1_RECOMMENDED"] >= 1
    assert plan["tier_counts"]["P2_OPTIMIZE"] >= 2  # C2 + R1 Basic swaps
    assert plan["tier_counts"]["MANUAL_REVIEW"] >= 2  # C3 C0G/RF + C4 package change
    assert (plan_out / "reshape_plan.json").is_file()
    assert (plan_out / "reshape_plan.md").is_file()

    # Ensure live EDA is NEVER called when unconfirmed
    called_live = False

    def _boom(*args, **kwargs):
        nonlocal called_live
        called_live = True
        raise AssertionError("Live EDA must not be invoked when unconfirmed")

    monkeypatch.setattr(LcedaCli, "__init__", _boom)

    # Strict `confirmed is True` gate rejects False, "true", 1, None
    for bad_val in (False, "true", 1, None):
        exec_out = tmp_path / f"exec_bad_{type(bad_val).__name__}"
        res = execute_board_reshape(
            proj,
            exec_out,
            plan_dict=plan,
            confirmed=bad_val,  # type: ignore[arg-type]
            apply_to_live_easyeda=True,
        )
        assert res["status"] == "CONFIRMATION_REQUIRED"
        assert res["executed"] is False
        assert not (exec_out / "patched_project").exists()
        assert not called_live

    # PLAN_HASH_MISMATCH guard
    res_hash = execute_board_reshape(
        proj,
        tmp_path / "exec_bad_hash",
        plan_dict=plan,
        confirmed=True,
        expected_plan_hash="deadbeef0000",
    )
    assert res_hash["status"] == "PLAN_HASH_MISMATCH"
    assert res_hash["executed"] is False

    # LIVE_SESSION_MISMATCH guard (missing or wrong session_id)
    plan_live = dict(plan)
    plan_live["live_session_id"] = "sess_A"
    res_sess = execute_board_reshape(
        proj,
        tmp_path / "exec_bad_sess",
        plan_dict=plan_live,
        confirmed=True,
        apply_to_live_easyeda=True,
        live_session_id="sess_B",
    )
    assert res_sess["status"] == "LIVE_SESSION_MISMATCH"
    assert res_sess["executed"] is False

    # approved_item_ids=[] executes 0 items (never falls back to defaults)
    res_empty = execute_board_reshape(
        proj,
        tmp_path / "exec_empty",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[],
    )
    assert res_empty["status"] == "EXECUTED"
    assert res_empty["executed"] is True
    assert res_empty["executed_count"] == 0

    # item_overrides rejects non-adjustable fields
    p0_item = next(it for it in plan["items"] if it["tier"] == "P0_CRITICAL" and it["automatable"])
    res_ov_bad = execute_board_reshape(
        proj,
        tmp_path / "exec_bad_ov",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[p0_item["item_id"]],
        item_overrides={p0_item["item_id"]: {"unsafe_secret_key": "boom"}},
    )
    assert res_ov_bad["status"] == "INVALID_ITEM_OVERRIDE"
    assert res_ov_bad["executed"] is False

    # STALE_SOURCE_MISMATCH guard
    pcb_file = proj / "pcb" / "PCB1.epcb2"
    pcb_file.write_text(pcb_file.read_text(encoding="utf-8") + "\n", encoding="utf-8")
    res_stale = execute_board_reshape(
        proj,
        tmp_path / "exec_stale",
        plan_dict=plan,
        confirmed=True,
    )
    assert res_stale["status"] == "STALE_SOURCE_MISMATCH"
    assert res_stale["executed"] is False


def test_scenario_a_cost_down_exemptions_and_power_precedence(tmp_path: Path) -> None:
    """Verify Scenario A classification, RF/C0G/nH/tolerance exemption, package warning, and power precedence."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_cd")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")

    # Add precision <=1% Extended resistor R3 (should be exempted -> MANUAL_REVIEW)
    from rf_pilot.eprj3.parser import ComponentPrimitive

    doc.components["pcb_r3"] = ComponentPrimitive(
        id="pcb_r3",
        ticket=999,
        layer_id=1,
        x=800.0,
        y=300.0,
        angle=0.0,
        designator="R3",
        attrs={
            "Designator": "R3",
            "Value": "10kΩ",
            "Tolerance": "±0.5%",
            "Supplier Footprint": "0402",
            "Supplier Part": "C990009",
            "JLCPCB Part Class": "Extended Part",
        },
    )

    rep = analyze_cost_down_basic_bom(
        doc,
        protected_min_voltage_by_des={"C1": 25.0},
        protected_designators={"C1"},
    )
    by_des = {e.designator: e for e in rep.entries}

    # DNP R2 skipped completely
    assert "R2" not in by_des
    assert rep.dnp_skipped_count == 1

    # C1 protected by power_upgrade
    assert by_des["C1"].action == "skip_protected"

    # C2 (0603 100nF 50V) and R1 (0402 10k) auto-swappable to Basic Parts
    assert by_des["C2"].action == "auto_swap_basic"
    assert by_des["C2"].recommended_candidate["lcsc_id"] == "C14663"
    assert by_des["R1"].action == "auto_swap_basic"
    assert by_des["R1"].recommended_candidate["lcsc_id"] == "C25744"

    # C3 (10pF C0G), L1 (3.9nH), R3 (0.5% tolerance) -> MANUAL_REVIEW, never silent auto-swap
    assert by_des["C3"].action == "manual_review_rf_precision"
    assert by_des["L1"].action == "manual_review_rf_precision"
    assert by_des["R3"].action == "manual_review_rf_precision"

    # C4 (0402 10uF 25V) -> larger 0603 Basic Part C96446 flagged with package_change_required=True
    assert by_des["C4"].action == "manual_review_package_change"
    assert by_des["C4"].package_change_required is True
    assert by_des["C4"].recommended_candidate["package"] == "0603"

    # Verify protected_min_voltage_by_des prevents voltage downgrade even without protected_designators
    rep_v = analyze_cost_down_basic_bom(doc, protected_min_voltage_by_des={"C1": 25.0})
    c1_entry = next(e for e in rep_v.entries if e.designator == "C1")
    assert c1_entry.recommended_candidate is not None
    assert float(c1_entry.recommended_candidate["voltage_v"]) >= 25.0


def test_scenario_b_fb_divider_guard_and_ldo_to_buck_boundary(tmp_path: Path) -> None:
    """Verify FB divider unknown-Vref MANUAL_REVIEW vs clear swap, plus LDO->Buck checklist boundary."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_fb")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")

    # 1) Unknown regulator Vref & non-swap -> MUST emit MANUAL_REVIEW without guessing resistance
    rep_unknown = PreflightReport(
        project_name="fb_test",
        has_embedded_symbol_pins=True,
        total_nets_checked=1,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="REGULATOR_FB_DIVIDER_MISMATCH",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="rlc_power",
                message="FB mismatch",
                designators=["U9", "R10", "R11"],
                net_name="FB_NODE",
                metrics={"r_top_ohm": 10000.0, "r_bot_ohm": 12000.0, "divider_gain": 1.833, "target_rail_v": 3.3},
            )
        ],
    )
    items_u, _, _, _ = build_power_upgrade_reshape_items(
        doc,
        rep_unknown,
        upgrade_requests=[{"type": "ldo_to_buck", "designator": "U2", "vin_v": 12.0, "vout_v": 3.3}],
    )
    fb_u = next(it for it in items_u if "REGULATOR_FB_DIVIDER_MISMATCH" in it["finding_codes"])
    assert fb_u["tier"] == "MANUAL_REVIEW"
    assert fb_u["automatable"] is False

    # LDO -> Buck checklist honest boundary
    buck_it = next(it for it in items_u if "LDO_TO_BUCK_TOPOLOGY_MIGRATION" in it["finding_codes"])
    assert buck_it["tier"] == "MANUAL_REVIEW"
    assert buck_it["automatable"] is False
    assert buck_it["params"]["recommended_buck_lcsc"] == "C8598"
    assert len(buck_it["params"]["checklist"]) >= 4

    # 2) Clearly swapped top/bottom resistors (V_ref=0.6V, target=3.3V: R_top=10k, R_bot=45k -> swapped 1+45/10=5.5 -> 0.6*5.5=3.3V!)
    rep_swapped = PreflightReport(
        project_name="fb_swap",
        has_embedded_symbol_pins=True,
        total_nets_checked=1,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="REGULATOR_FB_DIVIDER_MISMATCH",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="rlc_power",
                message="FB swapped",
                designators=["U9", "R1", "R2"],
                net_name="FB_NODE",
                metrics={"r_top_ohm": 10000.0, "r_bot_ohm": 45000.0, "divider_gain": 1.222, "target_rail_v": 3.3},
            )
        ],
    )
    items_s, _, _, _ = build_power_upgrade_reshape_items(doc, rep_swapped)
    fb_s = [it for it in items_s if "REGULATOR_FB_DIVIDER_MISMATCH" in it["finding_codes"]]
    assert len(fb_s) == 2
    assert all(it["tier"] == "P0_CRITICAL" and it["execution_mode"] == "bom_3way_sync" for it in fb_s)


def test_scenario_c_gpio_rules_and_zero_pin_exhaustion(tmp_path: Path) -> None:
    """Verify ESP32-S3 GPIO43/44 block, Classic ESP32 input-only block, and 0-pin MANUAL_REVIEW."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_gpio")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")

    # On U1 (ESP32-S3): GPIO36 is occupied (PSRAM conflict), GPIO43 blocked by UART0 default, GPIO45 blocked by Strapping
    # Only safe idle GPIO is GPIO10 (pin 3)!
    family, cands, blocked = find_safe_idle_gpios(doc, "pcb_u1", allow_uart0_pins=False)
    assert family == "esp32_s3"
    assert [c.gpio_number for c in cands] == [10]
    assert any("GPIO43" in b for b in blocked)
    assert any("GPIO45" in b for b in blocked)

    # With allow_uart0_pins=True, GPIO43 becomes available too
    _, cands_u0, _ = find_safe_idle_gpios(doc, "pcb_u1", allow_uart0_pins=True)
    assert {c.gpio_number for c in cands_u0} == {10, 43}

    # Occupy GPIO10 -> 0 safe idle GPIOs remain -> plan_board_reshape emits MANUAL_REVIEW
    doc.component_pin_nets["pcb_u1"]["3"] = "BUSY_NET"
    doc.component_pin_meta["pcb_u1"]["3"]["net"] = "BUSY_NET"
    # Rewrite with occupied pin 3 and check 0-pin exhaustion via plan_board_reshape
    pcb_p = proj / "pcb" / "PCB1.epcb2"
    pcb_p.write_text(
        pcb_p.read_text(encoding="utf-8")
        + _rec("PAD_NET", '["PAD_NET","pcb_u1","3","mp3"]', 9999, {"padNet": "BUSY_NET"})
        + "\n",
        encoding="utf-8",
        newline="\n",
    )
    plan_zero = plan_board_reshape(proj, goals=["gpio_remap"])
    gpio_zero_items = [it for it in plan_zero["items"] if it["domain"] == "gpio_remap"]
    assert len(gpio_zero_items) == 1
    assert gpio_zero_items[0]["tier"] == "MANUAL_REVIEW"
    assert gpio_zero_items[0]["automatable"] is False
    assert "GPIO_NO_SAFE_IDLE_PIN" in gpio_zero_items[0]["finding_codes"]


def test_end_to_end_3way_sync_sch_pcb_bom_pour_and_gpio_remap(tmp_path: Path) -> None:
    """Execute full confirmed reshape across Scenario A + B + C and verify 3-way SCH+PCB+BOM+ECO+board_pins.h sync."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_e2e")
    plan_dir = tmp_path / "plan_e2e"
    plan = plan_board_reshape(proj, output_dir=plan_dir)

    # Approve all automatable items (including P2_OPTIMIZE cost_down items C2 & R1)
    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"]]
    # Find C2 item and override its lcsc_id to test valid item_overrides
    c2_item = next(it for it in plan["items"] if it["domain"] == "cost_down" and "C2" in it["designators"])
    assert "lcsc_id" in c2_item["adjustable_fields"]

    exec_dir = tmp_path / "exec_e2e"
    res = execute_board_reshape(
        proj,
        exec_dir,
        plan_dict=plan,
        confirmed=True,
        expected_plan_hash=plan["plan_hash"],
        approved_item_ids=auto_ids,
        item_overrides={c2_item["item_id"]: {"lcsc_id": "C14663"}},
    )
    assert res["status"] == "EXECUTED"
    assert res["executed"] is True
    assert res["executed_count"] == len(auto_ids)
    assert res["after_critical_count"] < res["before_critical_count"]

    # 1. Re-parse patched PCB and SCH
    patched_pcb = parse_epcb2(res["patched_epcb2"])
    patched_sch = parse_esch2(res["patched_schematic_files"][0])

    # 2. Verify Scenario A & B 3-way sync on C1 (upgraded >= 25V) and C2/R1 (Basic Part)
    c1_pcb = next(c for c in patched_pcb.components.values() if c.designator == "C1")
    c1_sch = patched_sch.get_component("C1")
    assert c1_sch is not None
    assert c1_pcb.attrs["Supplier Part"] == c1_sch.attrs["Supplier Part"]
    assert "25V" in str(c1_pcb.attrs.get("Voltage Rating", ""))
    assert "25V" in str(c1_sch.attrs.get("Voltage Rating", ""))

    r1_pcb = next(c for c in patched_pcb.components.values() if c.designator == "R1")
    r1_sch = patched_sch.get_component("R1")
    assert r1_pcb.attrs["Supplier Part"] == "C25744"
    assert r1_sch.attrs["Supplier Part"] == "C25744"

    # 3. Verify Scenario B synchronized new capacitor (SCH + PCB sharing Unique ID, net 3V3<->GND)
    new_caps_pcb = [c for c in patched_pcb.components.values() if c.designator.startswith("C") and c.designator not in ("C1", "C2", "C3", "C4")]
    assert len(new_caps_pcb) >= 1
    new_cap = new_caps_pcb[0]
    new_cap_sch = patched_sch.get_component(new_cap.designator)
    assert new_cap_sch is not None
    assert new_cap.attrs["Unique ID"] == new_cap_sch.unique_id
    assert patched_sch.get_component_pin_nets(new_cap.designator) == {"1": "3V3", "2": "GND"}

    # 4. Verify Scenario B pour reshape clipped to outline & keepout and deleted stale POURED
    assert '["POURED","pour_12v_bot"]' not in patched_pcb.poured
    reshaped_12v = parse_complex_polygon(patched_pcb.pours["pour_12v_bot"].path)
    assert reshaped_12v is not None
    minx, miny, maxx, maxy = reshaped_12v.bounds
    assert minx >= 9.9 and miny >= 9.9 and maxx <= 1390.1 and maxy <= 890.1
    ko_poly = parse_complex_polygon(patched_pcb.regions["ko_rf"].path)
    assert reshaped_12v.intersection(ko_poly).area < 1e-3

    # 5. Verify Scenario C GPIO remap: U1 pin 1 cleared, pin 3 (GPIO10) assigned SPI_CS in SCH & PCB + old trace deleted + new trace routed
    u1_sch_nets = patched_sch.get_component_pin_nets("U1")
    assert u1_sch_nets["1"] == ""
    assert u1_sch_nets["3"] == "SPI_CS"
    assert patched_pcb.component_pin_nets["pcb_u1"].get("1", "") == ""
    assert patched_pcb.component_pin_nets["pcb_u1"]["3"] == "SPI_CS"
    assert "tr_spi_1" not in patched_pcb.lines  # Old trace touching GPIO36 deleted BEFORE clearing PAD_NET
    assert len(patched_pcb.net_lines("SPI_CS")) >= 1  # New collision-safe trace routed to GPIO10

    # 6. Verify board_pins.h, ECO.md, and bom_jlcpcb_smt.csv
    pins_h = Path(res["board_pins_h_path"]).read_text(encoding="utf-8")
    assert "#define PIN_SPI_CS" in pins_h
    assert " 10 " in pins_h or " 10/" in pins_h or "10  //" in pins_h

    eco_md = Path(res["eco_markdown_path"]).read_text(encoding="utf-8")
    assert "GPIO_AUTO_REMAP" in eco_md
    assert "ADD_SYNCHRONIZED_PASSIVE" in eco_md

    with Path(res["bom_jlcpcb_smt"]["bom_csv_path"]).open("r", encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    all_bom_des = {d.strip() for row in rows for d in row["Designator"].split(",") if d.strip()}
    assert "R2" not in all_bom_des  # DNP excluded
    assert new_cap.designator in all_bom_des
    assert "C1" in all_bom_des

    # 7. If lceda-pro is installed, verify patched .esch2 and .epcb2 pass format validate cleanly
    if detect_lceda_executable() is not None:
        cli = LcedaCli()
        pcb_fv = cli.format_validate(res["patched_epcb2"])
        assert pcb_fv.error_count == 0, f"PCB format errors: {pcb_fv.problems}"
        sch_fv = cli.format_validate(res["patched_schematic_files"][0])
        assert sch_fv.error_count == 0, f"SCH format errors: {sch_fv.problems}"


def test_scenario_c_classic_esp32_generic_mcu_and_blocked_ratline_warning(tmp_path: Path) -> None:
    """Verify Classic ESP32 input-only/Flash rules, Generic MCU reserved pin block, and dense-routing ratline ECO warning."""
    from rf_pilot.eprj3.parser import ComponentPrimitive, LinePrimitive, PadPrimitive, PcbDocument

    doc = PcbDocument(
        source_path=tmp_path / "dummy.epcb2",
        doc_uuid="d1",
        client="rf_pilot",
        max_ticket=100,
        pcb_block_end_line=10,
    )
    # Classic ESP32-WROOM-32
    doc.components["u_esp"] = ComponentPrimitive(
        id="u_esp",
        ticket=1,
        layer_id=1,
        x=200.0,
        y=200.0,
        angle=0.0,
        designator="U1",
        attrs={"Designator": "U1", "DeviceName": "ESP32-WROOM-32"},
    )
    doc.component_pin_meta["u_esp"] = {
        "1": {"name": "GPIO6", "type": "IO", "net": ""},
        "2": {"name": "GPIO12", "type": "IO", "net": ""},
        "3": {"name": "GPIO34", "type": "IO", "net": ""},
        "4": {"name": "GPIO25", "type": "IO", "net": ""},
    }
    doc.component_pin_nets["u_esp"] = {"1": "", "2": "", "3": "", "4": ""}

    fam_esp, cands_bidir, _ = find_safe_idle_gpios(doc, "u_esp", signal_direction="bidirectional")
    assert fam_esp == "esp32_classic"
    assert [c.gpio_number for c in cands_bidir] == [25]  # 6=Flash, 12=Strapping, 34=input-only

    _, cands_in, _ = find_safe_idle_gpios(doc, "u_esp", signal_direction="input")
    assert {c.gpio_number for c in cands_in} == {25, 34}

    # Generic MCU (STM32)
    doc.components["u_stm"] = ComponentPrimitive(
        id="u_stm",
        ticket=2,
        layer_id=1,
        x=500.0,
        y=200.0,
        angle=0.0,
        designator="U2",
        attrs={"Designator": "U2", "DeviceName": "STM32F103C8T6"},
    )
    doc.component_pin_meta["u_stm"] = {
        "1": {"name": "BOOT0", "type": "Input", "net": ""},
        "2": {"name": "NRST", "type": "Input", "net": ""},
        "3": {"name": "SWDIO", "type": "IO", "net": ""},
        "4": {"name": "OSC_IN", "type": "Input", "net": ""},
        "5": {"name": "VDD", "type": "Power", "net": ""},
        "6": {"name": "USB_DP", "type": "IO", "net": ""},
        "7": {"name": "PA4", "type": "IO", "net": ""},
        "8": {"name": "PA5", "type": "IO", "net": "USED_SPI"},
    }
    doc.component_pin_nets["u_stm"] = {"7": "", "8": "USED_SPI"}

    fam_stm, cands_stm, _ = find_safe_idle_gpios(doc, "u_stm")
    assert fam_stm == "generic_mcu"
    assert [c.pin_name for c in cands_stm] == ["PA4"]

    # Dense routing blockage test: box in new_pad with a foreign wall so auto-route fails gracefully -> ratline + ECO warning
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_blocked")
    pcb_file = proj / "pcb" / "PCB1.epcb2"
    wall_lines = [
        _rec("LINE", "wall_1", 9001, {"partitionId": "", "groupId": 0, "netName": "WALL", "layerId": 1, "startX": 175, "startY": 405, "endX": 225, "endY": 405, "width": 10, "locked": False, "zIndex": -1}),
        _rec("LINE", "wall_2", 9002, {"partitionId": "", "groupId": 0, "netName": "WALL", "layerId": 1, "startX": 225, "startY": 405, "endX": 225, "endY": 455, "width": 10, "locked": False, "zIndex": -1}),
        _rec("LINE", "wall_3", 9003, {"partitionId": "", "groupId": 0, "netName": "WALL", "layerId": 1, "startX": 225, "endY": 455, "startY": 455, "endX": 175, "width": 10, "locked": False, "zIndex": -1}),
        _rec("LINE", "wall_4", 9004, {"partitionId": "", "groupId": 0, "netName": "WALL", "layerId": 1, "startX": 175, "startY": 455, "endX": 175, "endY": 405, "width": 10, "locked": False, "zIndex": -1}),
    ]
    pcb_file.write_text(pcb_file.read_text(encoding="utf-8") + "\n".join(wall_lines) + "\n", encoding="utf-8", newline="\n")

    plan_b = plan_board_reshape(proj, goals=["gpio_remap"])
    gpio_id = next(it["item_id"] for it in plan_b["items"] if it["domain"] == "gpio_remap" and it["automatable"])
    res_b = execute_board_reshape(proj, tmp_path / "exec_blocked", plan_dict=plan_b, confirmed=True, approved_item_ids=[gpio_id])
    assert res_b["executed"] is True
    assert len(res_b["eco_warnings"]) >= 1
    assert "PAD_NET" in res_b["eco_warnings"][0]
    eco_txt = Path(res_b["eco_markdown_path"]).read_text(encoding="utf-8")
    assert "PAD_NET" in eco_txt
    re_pcb = parse_epcb2(res_b["patched_epcb2"])
    assert re_pcb.component_pin_nets["pcb_u1"]["3"] == "SPI_CS"


def test_scenario_b_power_via_dcdc_inductor_series_r_and_live_abort_guard(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify DCDC_INDUCTOR_VALUE_TOO_SMALL, POWER_SERIES_HIGH_RESISTANCE, POWER_VIA_CURRENT_BOTTLENECK, and live abort-without-save."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_pwr_extra")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")

    rep_extra = PreflightReport(
        project_name="pwr_extra",
        has_embedded_symbol_pins=True,
        total_nets_checked=2,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="DCDC_INDUCTOR_VALUE_TOO_SMALL",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="rlc_power",
                message="nH typo",
                designators=["U2", "L1"],
                net_name="3V3",
                metrics={"inductance_h": 3.9e-9},
            ),
            PreflightFinding(
                code="POWER_SERIES_HIGH_RESISTANCE",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="rlc_power",
                message="high R",
                designators=["R1"],
                net_name="12V",
                metrics={"resistance_ohm": 10000.0},
            ),
            PreflightFinding(
                code="POWER_VIA_CURRENT_BOTTLENECK",
                severity="WARNING",
                confidence="CONFIRMED",
                category="pi_power",
                message="single via",
                designators=["U2", "U1"],
                net_name="3V3",
                location_mil=(600.0, 300.0),
                metrics={"via_id": "v_pwr_1", "hole_diameter_mil": 8.0},
            ),
        ],
    )
    items, _, _, _ = build_power_upgrade_reshape_items(doc, rep_extra)
    codes = {c for it in items for c in it["finding_codes"]}
    assert {"DCDC_INDUCTOR_VALUE_TOO_SMALL", "POWER_SERIES_HIGH_RESISTANCE", "POWER_VIA_CURRENT_BOTTLENECK"} <= codes
    via_item = next(it for it in items if "POWER_VIA_CURRENT_BOTTLENECK" in it["finding_codes"])
    assert via_item["execution_mode"] == "pcb_geometry_fix"
    assert via_item["params"]["op"] == "add_parallel_power_vias"
    assert len(via_item["params"]["via_coords"]) >= 1

    # Mock LcedaCli to test live execution abort-without-save on schematic partial failure
    plan = plan_board_reshape(proj)
    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"]]
    plan["live_session_id"] = "sess_live_1"
    plan["source_pcb_uuid"] = "8000000000000001"

    class _FakeSnap:
        session_id = "sess_live_1"
        pcb_uuid = "8000000000000001"
        snapshot_path = str(tmp_path / "backup.epru")
        pcb_snapshot_path = str(tmp_path / "backup.epru")
        schematic_pages = [{"uuid": "sch_pg_1", "name": "P1"}]
        boards = [{"name": "B1", "schematicUuid": "sch_1", "pcbUuid": "8000000000000001"}]

    pcb_called = False

    monkeypatch.setattr(LcedaCli, "__init__", lambda self: None)
    monkeypatch.setattr(LcedaCli, "list_sessions", lambda self: [{"sessionId": "sess_live_1", "status": "alive"}])
    monkeypatch.setattr(
        LcedaCli,
        "invoke",
        lambda self, sid, code, timeout=20: {"ok": True, "value": {"pcbs": ["8000000000000001"], "curUuid": "8000000000000001"}},
    )
    monkeypatch.setattr(LcedaCli, "export_active_project_snapshot", lambda self, out_dir, session_id=None: _FakeSnap())
    monkeypatch.setattr(
        LcedaCli,
        "apply_live_schematic_operations",
        lambda self, ops, **kw: {
            "ok": False,
            "aborted_without_save": True,
            "saved": False,
            "backup_snapshot_path": str(tmp_path / "backup.epru"),
            "undo_hint": "aborted without save",
            "errors": ["simulated sch partial failure"],
        },
    )

    def _fail_if_pcb_called(*args, **kwargs):
        nonlocal pcb_called
        pcb_called = True
        return {"ok": True}

    monkeypatch.setattr(LcedaCli, "apply_live_canvas_operations", _fail_if_pcb_called)

    res_abort = execute_board_reshape(
        proj,
        tmp_path / "exec_live_abort",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=auto_ids,
        apply_to_live_easyeda=True,
        live_session_id="sess_live_1",
    )
    assert res_abort["status"] == "LIVE_EXECUTION_FAILED"
    assert res_abort["aborted_without_save"] is True
    assert res_abort["backup_snapshot_path"].endswith("backup.epru")
    assert pcb_called is False


def test_live_new_signal_net_remap_payload_canvas_exception_and_pour_override(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Regression tests for Gate bugs #1, #2 (override), and #3."""
    proj = _build_synthetic_multi_scenario_project(tmp_path / "proj_live_bugs")
    # Remove the automatic GPIO36 conflict so U1 keeps safe idle pin 3 (GPIO10) for new_signal_nets=["UART2_TX"]
    esch_path = next((proj / "sch").glob("*.esch2"))
    esch_path.write_text(esch_path.read_text(encoding="utf-8").replace('"GPIO36"', '"GPIO11"'), encoding="utf-8")
    plan = plan_board_reshape(
        proj,
        new_signal_nets=["UART2_TX"],
        upgrade_requests=[{"type": "reshape_power_pour", "net": "12V", "layer_id": 2, "expand_mil": 40.0}],
    )
    plan["live_session_id"] = "sess_live_2"
    plan["source_pcb_uuid"] = "8000000000000001"

    new_sig_item = next(
        it for it in plan["items"] if "GPIO_INTERFACE_EXPANSION" in it["finding_codes"] and it["automatable"]
    )
    pour_item = next(
        it for it in plan["items"] if "POWER_POUR_RESHAPE" in it["finding_codes"] and it["automatable"]
    )
    pcb_geo_item = next(
        it for it in plan["items"] if it["execution_mode"] == "pcb_geometry_fix" and it["automatable"]
    )

    captured_sch_ops: list[dict] = []

    class _FakeSnap2:
        session_id = "sess_live_2"
        pcb_uuid = "8000000000000001"
        snapshot_path = str(tmp_path / "backup2.epru")
        pcb_snapshot_path = str(tmp_path / "backup2.epru")
        schematic_pages = [{"uuid": "sch_pg_1", "name": "P1"}]
        boards = [{"name": "B1", "schematicUuid": "sch_1", "pcbUuid": "8000000000000001"}]

    monkeypatch.setattr(LcedaCli, "__init__", lambda self: None)
    monkeypatch.setattr(LcedaCli, "list_sessions", lambda self: [{"sessionId": "sess_live_2", "status": "alive"}])
    monkeypatch.setattr(
        LcedaCli,
        "invoke",
        lambda self, sid, code, timeout=20: {"ok": True, "value": {"pcbs": ["8000000000000001"], "curUuid": "8000000000000001"}},
    )
    monkeypatch.setattr(LcedaCli, "export_active_project_snapshot", lambda self, out_dir, session_id=None: _FakeSnap2())

    def _fake_sch(self, ops, **kw):
        captured_sch_ops.append(ops)
        return {"ok": True, "native_erc": {"ran": True, "passed": True}}

    def _boom_canvas(self, ops, **kw):
        raise RuntimeError("simulated canvas invoke error")

    monkeypatch.setattr(LcedaCli, "apply_live_schematic_operations", _fake_sch)
    monkeypatch.setattr(LcedaCli, "apply_live_canvas_operations", _boom_canvas)

    res = execute_board_reshape(
        proj,
        tmp_path / "exec_live_bugs",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[new_sig_item["item_id"], pour_item["item_id"], pcb_geo_item["item_id"]],
        item_overrides={pour_item["item_id"]: {"expand_mil": 60.0}},
        apply_to_live_easyeda=True,
        live_session_id="sess_live_2",
    )
    # Bug #3: RuntimeError from apply_live_canvas_operations caught cleanly -> LIVE_EXECUTION_FAILED
    assert res["status"] == "LIVE_EXECUTION_FAILED"
    assert res["executed"] is False
    assert res["aborted_without_save"] is True
    assert res["backup_snapshot_path"].endswith("backup2.epru")
    assert "simulated canvas invoke error" in res["errors"][0]

    # Bug #1: new_signal_nets payload keeps from_pin="" and to_pin="3" (never cleared!)
    assert len(captured_sch_ops) == 1
    remaps = captured_sch_ops[0]["remap_component_pins"]
    assert len(remaps) == 1
    assert remaps[0]["from_pin"] == ""
    assert remaps[0]["to_pin"] == "3"
    assert remaps[0]["signal_net"] == "UART2_TX"

    # Bug #2: offline patched pour respected expand_mil override cleanly (clipped to board inset 10..1390, 10..890)
    patched_pcb = parse_epcb2(res["patched_epcb2"])
    reshaped = parse_complex_polygon(patched_pcb.pours["pour_12v_bot"].path)
    assert reshaped is not None
    assert reshaped.bounds[0] >= 9.9
    assert reshaped.bounds[2] <= 1390.1

