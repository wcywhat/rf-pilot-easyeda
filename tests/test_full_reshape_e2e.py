"""End-to-end tests for Milestone M5: Same-package MCU Swap (Cases A & B),
Dynamic `item_overrides` & `0.0` Coordinate Preservation, Live Bridge Orientation/Save,
and Reference Case `cases/full_board_reshape_4layer/` Native Format/ERC/DRC Sign-Off.
"""

from __future__ import annotations

import json
import math
import shutil
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eda.lceda_cli import (
    ActiveProjectSnapshotResult,
    LcedaCli,
    _build_live_schematic_ops_js,
    _normalize_sch_ops_payload,
    detect_lceda_executable,
)
from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet
from rf_pilot.engine.power_upgrade import _compute_passive_footprint_geoms
from rf_pilot.engine.reshape_planner import (
    compute_source_fingerprint,
    execute_board_reshape,
    plan_board_reshape,
)
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2


REPO_ROOT = Path(__file__).resolve().parents[1]
DATASHEETS_DIR = REPO_ROOT / "cases" / "datasheets"
FULL_BOARD_CASE_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _rec(t: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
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


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 20.0, h: float = 20.0) -> dict[str, Any]:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list[list[Any]]:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _build_48pin_stm32_sch_pcb_project(
    proj_dir: Path,
    *,
    package_name: str,
    spi_len_mil: float = 2400.0,
    include_5v_sensor: bool = True,
    include_status_on_pin22: bool = False,
    include_narrow_channel_next_to_spi: bool = False,
) -> Path:
    """Build a 4-layer STM32F103C8T6 SCH+PCB .eprj3 fixture with all 48 pins on symbol and footprint."""
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "sch").mkdir(parents=True, exist_ok=True)
    (proj_dir / "stm32_swap.eprj3").write_text('{"name":"stm32_swap"}\n', encoding="utf-8")

    sym_2p = "1000000000000101"
    sym_mcu = "1000000000000102"
    fp_0603 = "2000000000000101"
    fp_mcu = "2000000000000102"
    dev_mcu = "3000000000000101"
    dev_cap = "3000000000000102"
    dev_res = "3000000000000103"

    f103_prof = ingest_mcu_datasheet("STM32F103C8T6")
    pin_defs: list[tuple[str, str, float, float, int]] = []
    for p_idx in range(1, 49):
        ps = f103_prof.pins[str(p_idx)]
        side = (p_idx - 1) // 12
        pos = (p_idx - 1) % 12
        if side == 0:
            sx, sy, rot = -60.0, 55.0 - pos * 10.0, 0
        elif side == 1:
            sx, sy, rot = -55.0 + pos * 10.0, -70.0, 90
        elif side == 2:
            sx, sy, rot = 60.0, -55.0 + pos * 10.0, 180
        else:
            sx, sy, rot = 55.0 - pos * 10.0, 70.0, 270
        pin_defs.append((str(p_idx), ps.pin_name, sx, sy, rot))

    sch_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
        _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
        _pin_attr("pa4", 9, "e2", "Pin Number", "2"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-60, -70, 60, 70], "title": ""}),
    ]
    tk = 4
    for pnum, pname, sx, sy, rot in pin_defs:
        pid = f"mp_{pnum}"
        sch_lines.append(_rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": sx, "y": sy, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}))
        sch_lines.append(_pin_attr(f"mpa1_{pnum}", tk + 1, pid, "Pin Name", pname))
        sch_lines.append(_pin_attr(f"mpa2_{pnum}", tk + 2, pid, "Pin Number", pnum))
        tk += 3

    sch_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "tags": ["MCU"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu, "Supplier Footprint": package_name}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_res, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "9000000000000101", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "sc_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("su1_s", 11, "sc_u1", "Symbol", sym_mcu),
        _sch_attr("su1_d", 12, "sc_u1", "Device", dev_mcu),
        _sch_attr("su1_u", 13, "sc_u1", "Unique ID", "gge301"),
        _sch_attr("su1_des", 14, "sc_u1", "Designator", "U1", vis=True),
        _sch_attr("su1_val", 15, "sc_u1", "Value", "STM32F103C8T6", vis=True),

        _rec("COMPONENT", "sc_cx1", 20, {"partId": "pid1", "x": 300, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("scx_s", 21, "sc_cx1", "Symbol", sym_2p),
        _sch_attr("scx_d", 22, "sc_cx1", "Device", dev_cap),
        _sch_attr("scx_u", 23, "sc_cx1", "Unique ID", "gge302"),
        _sch_attr("scx_des", 24, "sc_cx1", "Designator", "C10", vis=True),
        _sch_attr("scx_val", 25, "sc_cx1", "Value", "33pF", vis=True),
    ])
    # Wire for Pin 14 (100 + -60? wait: pin 14 is side 1 pos 1 -> sx=-45, sy=-70 -> world (55, -170))
    p14_wx = 100 + pin_defs[13][2]
    p14_wy = -100 + pin_defs[13][3]
    p22_wx = 100 + pin_defs[21][2]
    p22_wy = -100 + pin_defs[21][3]
    if include_5v_sensor:
        sch_lines.extend([
            _rec("WIRE", "w_5v", 30, {"zIndex": 5}),
            _rec("LINE", "l_5v", 31, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": p14_wx, "startY": p14_wy, "endX": p14_wx, "endY": p14_wy - 20, "lineGroup": "w_5v"}),
            _sch_attr("a_5v", 32, "w_5v", "NET", "SENSOR_5V_INT", vis=True),
            _rec("COMPONENT", "sc_rpu", 35, {"partId": "pid1", "x": 300, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
            _sch_attr("srp_s", 36, "sc_rpu", "Symbol", sym_2p),
            _sch_attr("srp_d", 37, "sc_rpu", "Device", dev_res),
            _sch_attr("srp_u", 38, "sc_rpu", "Unique ID", "gge303"),
            _sch_attr("srp_des", 39, "sc_rpu", "Designator", "R1", vis=True),
            _sch_attr("srp_val", 40, "sc_rpu", "Value", "4.7kΩ", vis=True),
        ])
    if include_status_on_pin22:
        sch_lines.extend([
            _rec("WIRE", "w_stat", 45, {"zIndex": 5}),
            _rec("LINE", "l_stat", 46, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": p22_wx, "startY": p22_wy, "endX": p22_wx, "endY": p22_wy - 20, "lineGroup": "w_stat"}),
            _sch_attr("a_stat", 47, "w_stat", "NET", "STATUS_SIG", vis=True),
            _rec("COMPONENT", "sc_rstat", 50, {"partId": "pid1", "x": 420, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
            _sch_attr("srs_s", 51, "sc_rstat", "Symbol", sym_2p),
            _sch_attr("srs_d", 52, "sc_rstat", "Device", dev_res),
            _sch_attr("srs_u", 53, "sc_rstat", "Unique ID", "gge304"),
            _sch_attr("srs_des", 54, "sc_rstat", "Designator", "R2", vis=True),
            _sch_attr("srs_val", 55, "sc_rstat", "Value", "1kΩ", vis=True),
        ])
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    # Footprint pads for 48-pin MCU (U1 placed at (600, 900))
    fp_pad_coords: dict[str, tuple[float, float]] = {}
    pcb_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_0603, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "fp1", 1, _pad_dict("", 1, "1", -28.0, 0.0)),
        _rec("PAD", "fp2", 2, _pad_dict("", 1, "2", 28.0, 0.0)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
    ]
    for idx, (pnum, _, _, _, _) in enumerate(pin_defs):
        side = idx // 12
        pos = idx % 12
        if side == 0:
            fx, fy = -180.0, 110.0 - pos * 20.0
        elif side == 1:
            fx, fy = -110.0 + pos * 20.0, -180.0
        elif side == 2:
            fx, fy = 180.0, -110.0 + pos * 20.0
        else:
            fx, fy = 110.0 - pos * 20.0, 180.0
        fp_pad_coords[pnum] = (600.0 + fx, 900.0 + fy)
        pcb_lines.append(_rec("PAD", f"mp{pnum}", 1 + idx, _pad_dict("", 1, pnum, fx, fy, w=12.0, h=12.0)))

    pcb_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_stm32_swap", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerId": 16, "layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "SIGNAL", "layerName": "Bottom", "use": True}),
        _rec("LINE", "bo1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 4200, "endY": 0, "width": 6}),
        _rec("LINE", "bo2", 6, {"netName": "", "layerId": 11, "startX": 4200, "startY": 0, "endX": 4200, "endY": 2000, "width": 6}),
        _rec("LINE", "bo3", 7, {"netName": "", "layerId": 11, "startX": 4200, "startY": 2000, "endX": 0, "endY": 2000, "width": 6}),
        _rec("LINE", "bo4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 2000, "endX": 0, "endY": 0, "width": 6}),
        _rec("POUR", "pour_l2_gnd", 9, {"netName": "GND", "layerId": 15, "name": "GND_L2", "order": 0, "path": _rect_poly(20, 20, 4180, 1980)}),

        _rec("COMPONENT", "c_u1", 20, {
            "layerId": 1,
            "x": 600,
            "y": 900,
            "angle": 0,
            "attrs": {
                "Designator": "U1",
                "Device": dev_mcu,
                "Footprint": fp_mcu,
                "Supplier Footprint": package_name,
                "Value": "STM32F103C8T6",
                "Unique ID": "gge301",
            },
        }),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","mp5"]', 21, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","15","mp15"]', 23, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","23","mp23"]', 25, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","24","mp24"]', 26, {"padNet": "+3V3"}),

        # Crystal load capacitor C10 = 33pF on HSE_OSC_IN
        _rec("COMPONENT", "c_cx1", 35, {"layerId": 1, "x": 300, "y": 1150, "angle": 0, "attrs": {"Designator": "C10", "Footprint": fp_0603, "Value": "33pF", "Unique ID": "gge302"}}),
        _rec("PAD_NET", '["PAD_NET","c_cx1","1","fp1"]', 36, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_cx1","2","fp2"]', 37, {"padNet": "GND"}),

        # SPI_SCK trace (6 mil) with via lacking GND return via
        _rec("LINE", "ln_spi", 40, {"netName": "SPI_SCK", "layerId": 1, "startX": 820, "startY": 1200, "endX": 820 + spi_len_mil, "endY": 1200, "width": 6.0}),
        _rec("VIA", "v_spi", 41, {"netName": "SPI_SCK", "centerX": 820 + spi_len_mil, "centerY": 1200, "holeDiameter": 12, "viaDiameter": 24}),

        # Skinny 10 mil +3V3 supply trunk
        _rec("LINE", "ln_3v3", 42, {"netName": "+3V3", "layerId": 1, "startX": 200, "startY": 400, "endX": 700, "endY": 400, "width": 10.0}),
        # Existing +3V3 and GND anchor pads/vias for auto-cap connectivity
        _rec("VIA", "v_gnd_ref", 43, {"netName": "GND", "centerX": fp_pad_coords["23"][0], "centerY": fp_pad_coords["23"][1] - 40, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("LINE", "ln_gnd_ref", 44, {"netName": "GND", "layerId": 1, "startX": fp_pad_coords["23"][0], "startY": fp_pad_coords["23"][1], "endX": fp_pad_coords["23"][0], "endY": fp_pad_coords["23"][1] - 40, "width": 12.0}),
    ])

    if include_5v_sensor:
        p14x, p14y = fp_pad_coords["14"]
        pcb_lines.extend([
            _rec("PAD_NET", '["PAD_NET","c_u1","14","mp14"]', 22, {"padNet": "SENSOR_5V_INT"}),
            _rec("COMPONENT", "c_rpu", 30, {"layerId": 1, "x": p14x - 20, "y": p14y - 120, "angle": 0, "attrs": {"Designator": "R1", "Footprint": fp_0603, "Value": "4.7kΩ", "Unique ID": "gge303"}}),
            _rec("PAD_NET", '["PAD_NET","c_rpu","1","fp1"]', 31, {"padNet": "+5V"}),
            _rec("PAD_NET", '["PAD_NET","c_rpu","2","fp2"]', 32, {"padNet": "SENSOR_5V_INT"}),
            _rec("LINE", "ln_5v", 45, {"netName": "SENSOR_5V_INT", "layerId": 1, "startX": p14x, "startY": p14y, "endX": p14x + 8, "endY": p14y - 120, "width": 8.0}),
        ])

    if include_status_on_pin22:
        p22x, p22y = fp_pad_coords["22"]
        pcb_lines.extend([
            _rec("PAD_NET", '["PAD_NET","c_u1","22","mp22"]', 24, {"padNet": "STATUS_SIG"}),
            _rec("COMPONENT", "c_rstat", 50, {"layerId": 1, "x": p22x + 120, "y": p22y - 140, "angle": 0, "attrs": {"Designator": "R2", "Footprint": fp_0603, "Value": "1kΩ", "Unique ID": "gge304"}}),
            _rec("PAD_NET", '["PAD_NET","c_rstat","1","fp1"]', 51, {"padNet": "STATUS_SIG"}),
            _rec("PAD_NET", '["PAD_NET","c_rstat","2","fp2"]', 52, {"padNet": "GND"}),
            _rec("LINE", "ln_stat", 53, {"netName": "STATUS_SIG", "layerId": 1, "startX": p22x, "startY": p22y, "endX": p22x + 92, "endY": p22y - 140, "width": 8.0}),
        ])

    if include_narrow_channel_next_to_spi:
        # Foreign trace 15.5 mil center-to-center above SPI_SCK (d_obs = 12.5 mil -> 2*(12.5-6.5)=12 mil < 14.08 mil on 7628,
        # triggering JLC04161H-3313 stackup upgrade where 50ohm width is ~6.81 mil; bottom side -1 stays free for stitching vias)
        pcb_lines.append(
            _rec("LINE", "ln_aux_guard", 60, {"netName": "AUX_BUS", "layerId": 1, "startX": 820, "startY": 1215.5, "endX": 820 + spi_len_mil, "endY": 1215.5, "width": 6.0})
        )

    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return proj_dir


def _build_decoupling_cap_test_project(
    proj_dir: Path,
    *,
    sealed_ring: bool = False,
) -> Path:
    """Build a compact 4-layer SCH+PCB .eprj3 fixture missing a 3V3 decoupling cap next to U1."""
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "sch").mkdir(parents=True, exist_ok=True)
    (proj_dir / "cap_e2e.eprj3").write_text('{"name":"cap_e2e"}\n', encoding="utf-8")

    sym_2p = "1000000000000201"
    sym_ic = "1000000000000202"
    fp_0402 = "2000000000000201"
    fp_ic = "2000000000000202"
    dev_ic = "3000000000000201"
    dev_cap = "3000000000000202"

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
        _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
        _pin_attr("pa4", 9, "e2", "Pin Number", "2"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-C3", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-20, -20, 20, 20], "title": ""}),
        _rec("PIN", "ip1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 10, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("ipa1", 5, "ip1", "Pin Name", "GPIO0"),
        _pin_attr("ipa2", 6, "ip1", "Pin Number", "1"),
        _rec("PIN", "ip3", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 10, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("ipa3", 8, "ip3", "Pin Name", "3V3"),
        _pin_attr("ipa4", 9, "ip3", "Pin Number", "3"),
        _rec("PIN", "ip4", 10, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": 20, "y": -10, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("ipa5", 11, "ip4", "Pin Name", "GND"),
        _pin_attr("ipa6", 12, "ip4", "Pin Number", "4"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-C3", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_ic, "Footprint": fp_ic}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "9000000000000201", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "sc_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("su1_s", 11, "sc_u1", "Symbol", sym_ic),
        _sch_attr("su1_d", 12, "sc_u1", "Device", dev_ic),
        _sch_attr("su1_u", 13, "sc_u1", "Unique ID", "gge401"),
        _sch_attr("su1_des", 14, "sc_u1", "Designator", "U1", vis=True),
        _sch_attr("su1_val", 15, "sc_u1", "Value", "ESP32-C3", vis=True),
    ]
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_0402, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "cp1", 1, _pad_dict("", 1, "1", -17.717, 0.0, 19.685, 21.26)),
        _rec("PAD", "cp2", 2, _pad_dict("", 1, "2", 17.717, 0.0, 19.685, 21.26)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "ip1", 1, _pad_dict("", 1, "1", -40.0, 25.0, 22.0, 22.0)),
        _rec("PAD", "ip2", 2, _pad_dict("", 1, "2", -40.0, -25.0, 22.0, 22.0)),
        _rec("PAD", "ip3", 3, _pad_dict("", 1, "3", 40.0, 25.0, 22.0, 22.0)),
        _rec("PAD", "ip4", 4, _pad_dict("", 1, "4", 40.0, -25.0, 22.0, 22.0)),
        _rec("PAD", "ip5", 5, _pad_dict("", 1, "5", 0.0, 25.0, 22.0, 22.0)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_cap_e2e", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerId": 16, "layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LINE", "bo1", 5, {"netName": "", "layerId": 11, "startX": -200, "startY": -200, "endX": 1000, "endY": -200, "width": 6}),
        _rec("LINE", "bo2", 6, {"netName": "", "layerId": 11, "startX": 1000, "startY": -200, "endX": 1000, "endY": 800, "width": 6}),
        _rec("LINE", "bo3", 7, {"netName": "", "layerId": 11, "startX": 1000, "startY": 800, "endX": -200, "endY": 800, "width": 6}),
        _rec("LINE", "bo4", 8, {"netName": "", "layerId": 11, "startX": -200, "startY": 800, "endX": -200, "endY": -200, "width": 6}),

        _rec("COMPONENT", "u1", 20, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": fp_ic, "Device": dev_ic, "DeviceName": "ESP32-C3", "Unique ID": "gge401"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","ip1"]', 21, {"padNet": "SPI_CLK"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","ip2"]', 22, {"padNet": "RF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","u1","3","ip3"]', 23, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","ip4"]', 24, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u1","5","ip5"]', 25, {"padNet": "GPIO2"}),
    ]
    if not sealed_ring:
        pcb_lines.extend([
            _rec("COMPONENT", "u2", 26, {"layerId": 1, "x": 250.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U2", "Footprint": fp_ic, "DeviceName": "AMS1117-3.3"}}),
            _rec("PAD_NET", '["PAD_NET","u2","1","ip1"]', 27, {"padNet": "5V"}),
            _rec("PAD_NET", '["PAD_NET","u2","3","ip3"]', 28, {"padNet": "3V3"}),
            _rec("PAD_NET", '["PAD_NET","u2","4","ip4"]', 29, {"padNet": "GND"}),
            _rec("LINE", "tr_3v3_a", 30, {"netName": "3V3", "layerId": 1, "startX": 290.0, "startY": 425.0, "endX": 290.0, "endY": 520.0, "width": 16.0}),
            _rec("LINE", "tr_3v3_b", 31, {"netName": "3V3", "layerId": 1, "startX": 290.0, "startY": 520.0, "endX": 540.0, "endY": 520.0, "width": 16.0}),
            _rec("LINE", "tr_3v3_c", 32, {"netName": "3V3", "layerId": 1, "startX": 540.0, "startY": 520.0, "endX": 540.0, "endY": 425.0, "width": 16.0}),
            _rec("POUR", "pour_l15_gnd", 35, {"netName": "GND", "layerId": 15, "name": "L15_GND", "order": 0, "path": _rect_poly(-180, -180, 980, 780)}),
            _rec("LINE", "tr_u1_gnd", 36, {"netName": "GND", "layerId": 1, "startX": 540.0, "startY": 375.0, "endX": 540.0, "endY": 335.0, "width": 12.0}),
            _rec("VIA", "v_u1_gnd", 37, {"netName": "GND", "centerX": 540.0, "centerY": 335.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
            _rec("LINE", "tr_u2_gnd", 38, {"netName": "GND", "layerId": 1, "startX": 290.0, "startY": 375.0, "endX": 290.0, "endY": 335.0, "width": 12.0}),
            _rec("VIA", "v_u2_gnd", 39, {"netName": "GND", "centerX": 290.0, "centerY": 335.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        ])
    else:
        # Tight closed foreign cage sealing U1's 3V3 pad completely on L1 (no inner 3V3 pour!)
        pcb_lines.extend([
            _rec("LINE", "wall_b", 35, {"netName": "SIG_WALL", "layerId": 1, "startX": 435.0, "startY": 350.0, "endX": 565.0, "endY": 350.0, "width": 10.0}),
            _rec("LINE", "wall_r", 36, {"netName": "SIG_WALL", "layerId": 1, "startX": 565.0, "startY": 350.0, "endX": 565.0, "endY": 450.0, "width": 10.0}),
            _rec("LINE", "wall_t", 37, {"netName": "SIG_WALL", "layerId": 1, "startX": 565.0, "startY": 450.0, "endX": 435.0, "endY": 450.0, "width": 10.0}),
            _rec("LINE", "wall_l", 38, {"netName": "SIG_WALL", "layerId": 1, "startX": 435.0, "startY": 450.0, "endX": 435.0, "endY": 350.0, "width": 10.0}),
        ])
    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return proj_dir


def test_r1_same_package_mcu_swap_case_b_vcap_autoconnect_and_second_pass_convergence(tmp_path: Path) -> None:
    """Case B (UFQFPN-48 -> STM32F411CEU6): gpio_remap mcu_designator->mcu, VCAP auto_lines + NORMAL auto_vias,
    SCH+PCB VCAP pin binding, MCU_SWAP_VCAP_PIN_COLLISION exemption, post_swap_verification converged=True."""
    proj = _build_48pin_stm32_sch_pcb_project(
        tmp_path / "case_b_proj",
        package_name="UFQFPN-48",
        spi_len_mil=2400.0,
        include_5v_sensor=False,
        include_status_on_pin22=True,
    )
    curr_ufq = ingest_mcu_datasheet("STM32F103C8T6").to_dict()
    curr_ufq["package"] = "UFQFPN-48"
    md_path = DATASHEETS_DIR / "STM32F411CEU6_VCAP_datasheet.md"

    plan_dir = tmp_path / "case_b_plan"
    plan = plan_board_reshape(
        proj,
        output_dir=plan_dir,
        target_mcu_datasheet=str(md_path),
        current_mcu_datasheet=curr_ufq,
        mcu_designator="U1",
    )
    assert plan["mcu_swap_summary"] is not None
    assert plan["mcu_swap_summary"]["package_compatible"] is True
    assert plan["mcu_swap_summary"]["target_mcu"] == "STM32F411CEU6"

    # Verify raw mcu_swap items before execution
    gpio_vcap_items = [
        it
        for it in plan["items"]
        if it["execution_mode"] == "gpio_remap" and it["params"].get("from_pin") == "22"
    ]
    assert len(gpio_vcap_items) == 1
    assert gpio_vcap_items[0]["params"].get("mcu_designator") == "U1"

    vcap_cap_items = [
        it
        for it in plan["items"]
        if it["execution_mode"] == "sch_primitive_patch"
        and it["params"].get("net_a") == "U1_VCAP_22"
    ]
    assert len(vcap_cap_items) == 1
    assert "auto_lines" not in vcap_cap_items[0]["params"]
    assert "auto_vias" not in vcap_cap_items[0]["params"]

    exec_dir = tmp_path / "case_b_exec"
    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"] and it["selected_by_default"]]
    res = execute_board_reshape(
        proj,
        output_dir=exec_dir,
        plan_path=plan["plan_json_path"],
        confirmed=True,
        expected_plan_hash=plan["plan_hash"],
        approved_item_ids=auto_ids,
    )
    assert res["executed"] is True

    # Execution order: gpio_remap runs before sch_primitive_patch
    modes_exec = [e["execution_mode"] for e in res["executed_items"]]
    assert modes_exec.index("gpio_remap") < modes_exec.index("sch_primitive_patch")

    # Verify VCAP cap placement & copper routing + NORMAL via
    vcap_exec = next(e for e in res["executed_items"] if e["execution_mode"] == "sch_primitive_patch")
    assert vcap_exec["auto_lines_count"] >= 1
    assert vcap_exec["auto_vias_count"] >= 1
    assert vcap_exec["fully_connected"] is True

    after_pcb = parse_epcb2(res["patched_epcb2"])
    after_sch = parse_esch2(res["patched_schematic_files"][0])

    u1_pcb = next(c for c in after_pcb.components.values() if c.designator == "U1")
    assert u1_pcb.attrs["Value"] == "STM32F411CEU6"
    # Pin 22 evacuated from STATUS_SIG and bound to U1_VCAP_22 on BOTH PCB and SCH
    assert after_pcb.component_pin_nets[u1_pcb.id]["22"] == "U1_VCAP_22"
    assert after_sch.get_component_pin_nets("U1")["22"] == "U1_VCAP_22"

    # Added VCAP cap exists in both SCH & PCB and GND vias are NORMAL (not SUTURE)
    vcap_cap_pcb = next(
        c for c in after_pcb.components.values() if c.designator == vcap_exec["designator"]
    )
    assert vcap_cap_pcb.attrs.get("Value") == "4.7uF"
    assert after_sch.get_component(vcap_exec["designator"]) is not None
    gnd_vias = [v for v in after_pcb.vias.values() if v.net_name == "GND"]
    assert any(v.via_type == "NORMAL" for v in gnd_vias)

    # Post-swap verification & MCU_SWAP_VCAP_PIN_COLLISION exemption
    psv = res["post_swap_verification"]
    assert psv is not None
    assert psv["ran"] is True
    assert psv["vcap_resolved"] is True
    assert psv["non_ft_5v_resolved"] is True
    assert "MCU_SWAP_VCAP_PIN_COLLISION" not in psv["remaining_critical_codes"]
    assert not any(f["code"] == "MCU_SWAP_VCAP_PIN_COLLISION" for f in psv["remaining_findings"])
    assert psv["converged"] is True

    # Persistence in ECO.md, reshape_result.json, and report_reshape_result.html
    eco_txt = Path(res["eco_markdown_path"]).read_text(encoding="utf-8")
    assert "post_swap_verification" in eco_txt
    assert "STM32F411CEU6" in eco_txt
    res_json_data = json.loads(Path(res["result_json_path"]).read_text(encoding="utf-8"))
    assert res_json_data["post_swap_verification"]["converged"] is True
    rhtml_txt = Path(res["result_html_path"]).read_text(encoding="utf-8")
    assert "post_swap_verification" in rhtml_txt
    assert "CONVERGED" in rhtml_txt


def test_r1_same_package_mcu_swap_case_a_stackup_write_before_rf_single_and_convergence(tmp_path: Path) -> None:
    """Case A (STM32F103C8T6 LQFP-48 -> STM32G431CBT6 LQFP-48): write_stackup_layer_phys updates doc.layer_phys
    before order-5 rf_or_diff_fix (`rf_single` keepout skip) + 5V non-FT remap + CL + power widen + converged=True."""
    proj = _build_48pin_stm32_sch_pcb_project(
        tmp_path / "case_a_proj",
        package_name="LQFP-48",
        spi_len_mil=2400.0,
        include_5v_sensor=True,
        include_status_on_pin22=False,
        include_narrow_channel_next_to_spi=True,
    )
    plan = plan_board_reshape(
        proj,
        output_dir=tmp_path / "case_a_plan",
        target_mcu_datasheet="STM32G431CBT6",
        current_mcu_datasheet="STM32F103C8T6",
        mcu_designator="U1",
    )
    assert plan["mcu_swap_summary"]["package_compatible"] is True
    assert plan["mcu_swap_summary"]["physics_summary"]["recommended_stackup"] == "JLC04161H-3313"

    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"] and it["selected_by_default"]]
    res = execute_board_reshape(
        proj,
        output_dir=tmp_path / "case_a_exec",
        plan_path=plan["plan_json_path"],
        confirmed=True,
        expected_plan_hash=plan["plan_hash"],
        approved_item_ids=auto_ids,
    )
    assert res["executed"] is True

    # Order verification: pcb_geometry_fix (write_stackup_layer_phys) runs before order-5 rf_or_diff_fix
    stackup_idx = next(
        i
        for i, e in enumerate(res["executed_items"])
        if e["execution_mode"] == "pcb_geometry_fix" and e.get("op") == "write_stackup_layer_phys"
    )
    rf_idx = next(i for i, e in enumerate(res["executed_items"]) if e["execution_mode"] == "rf_or_diff_fix")
    assert stackup_idx < rf_idx

    after_pcb = parse_epcb2(res["patched_epcb2"])
    # Stackup persisted into LAYER_PHYS
    assert any("JLC04161H-3313" in lp.material for lp in after_pcb.layer_phys.values())

    # Order-5 rf_or_diff_fix used updated in-memory JLC04161H-3313 (~6.81 mil) rather than 7628 (~14.08 mil),
    # and skipped RF_ANT_KEEPOUT because mode == "rf_single"
    spi_lines = after_pcb.net_lines("SPI_SCK")
    assert len(spi_lines) >= 1
    assert 6.2 <= spi_lines[0].width <= 8.5
    assert "RF_ANT_KEEPOUT" not in {rg.name for rg in after_pcb.regions.values()}
    assert res["executed_items"][rf_idx]["antenna_keepouts_added"] == 0
    assert res["executed_items"][rf_idx]["vias_added"] >= 1

    # 5V non-FT Pin 14 remapped, crystal C10 updated to 18pF (C_ext = 2*(12-3) = 18pF), and +3V3 trunk widened
    u1_pcb = next(c for c in after_pcb.components.values() if c.designator == "U1")
    assert after_pcb.component_pin_nets[u1_pcb.id].get("14", "") == ""
    c10_pcb = next(c for c in after_pcb.components.values() if c.designator == "C10")
    assert c10_pcb.attrs["Value"] == "18pF"
    assert any(ln.width > 10.5 for ln in after_pcb.net_lines("+3V3"))

    psv = res["post_swap_verification"]
    assert psv is not None
    assert psv["ran"] is True
    assert psv["stackup_written"] == "JLC04161H-3313"
    assert "JLC04161H-3313" in psv["after_stackup"]
    assert psv["non_ft_5v_resolved"] is True
    assert psv["converged"] is True


def test_r1_item_overrides_dynamic_recalc_zero_coords_and_eco_warnings(tmp_path: Path, monkeypatch) -> None:
    """Verify:
    (a) Overriding `package` triggers dynamic `plan_added_passive_auto_connections(..., preferred_xy=None)`
        recalculating `auto_lines`, `pad1_xy`, and `pad2_xy` for the new package geometry;
    (b) Explicit `0.0` coordinates (`pcb_x=0.0, pcb_y=0.0, sch_x=0.0, sch_y=0.0, angle=0.0`) are preserved;
    (c) Sealed foreign ring produces `eco_warnings` fallback ratline note in result and `ECO.md`.
    """
    import rf_pilot.engine.reshape_planner as rp_mod

    # (a) Dynamic recalculation on package override with preferred_xy=None
    proj_open = _build_decoupling_cap_test_project(tmp_path / "open_cap_proj", sealed_ring=False)
    plan = plan_board_reshape(proj_open, output_dir=tmp_path / "open_plan")
    cap_item = next(
        it
        for it in plan["items"]
        if it["execution_mode"] == "sch_primitive_patch"
        and it["params"].get("op") == "add_passive_component"
        and it["params"].get("anchor_designator") == "U1"
    )
    orig_pkg = cap_item["params"]["package"]
    assert orig_pkg == "0402"
    orig_pad1 = tuple(cap_item["params"]["pad1_xy"])
    orig_pad2 = tuple(cap_item["params"]["pad2_xy"])

    recalc_calls: list[dict[str, Any]] = []
    orig_plan_auto = rp_mod.plan_added_passive_auto_connections

    def _spy_plan_auto(doc_arg, **kwargs):
        res_auto = orig_plan_auto(doc_arg, **kwargs)
        recalc_calls.append({"kwargs": dict(kwargs), "res": res_auto})
        return res_auto

    monkeypatch.setattr(rp_mod, "plan_added_passive_auto_connections", _spy_plan_auto)

    res_ov = execute_board_reshape(
        proj_open,
        output_dir=tmp_path / "open_exec_ov",
        plan_path=plan["plan_json_path"],
        confirmed=True,
        expected_plan_hash=plan["plan_hash"],
        approved_item_ids=[cap_item["item_id"]],
        item_overrides={cap_item["item_id"]: {"package": "0603"}},
    )
    assert res_ov["executed"] is True
    assert len(recalc_calls) == 1
    assert recalc_calls[0]["kwargs"]["preferred_xy"] is None
    assert recalc_calls[0]["kwargs"]["package"] == "0603"
    assert res_ov["executed_items"][0]["auto_lines_count"] == len(recalc_calls[0]["res"]["auto_lines"])
    after_ov = parse_epcb2(res_ov["patched_epcb2"])
    added_des = res_ov["executed_items"][0]["designator"]
    added_comp = next(c for c in after_ov.components.values() if c.designator == added_des)
    added_pads = [p for p in after_ov.pads.values() if p.id.startswith(added_comp.id)]
    assert len(added_pads) == 2
    pad_dist = math.hypot(added_pads[0].center_x - added_pads[1].center_x, added_pads[0].center_y - added_pads[1].center_y)
    # 0603 pad spacing (~62.99 mil) differs clearly from 0402 (~35.43 mil)
    orig_dist = math.hypot(orig_pad1[0] - orig_pad2[0], orig_pad1[1] - orig_pad2[1])
    assert orig_dist < 42.0
    assert pad_dist > 55.0

    # (b) Explicit 0.0 coordinate preservation
    p1_0, p2_0, _, _, _ = _compute_passive_footprint_geoms(0.0, 0.0, 0.0, "0402")
    zero_plan = dict(plan)
    zero_item = {
        **cap_item,
        "item_id": "RSH-ZERO",
        "params": {
            **cap_item["params"],
            "pcb_x": 0.0,
            "pcb_y": 0.0,
            "sch_x": 0.0,
            "sch_y": 0.0,
            "angle": 0.0,
            "layer_id": 1,
            "pad1_xy": list(p1_0),
            "pad2_xy": list(p2_0),
            "auto_lines": [],
            "auto_vias": [],
            "fully_connected": True,
            "fallback_ratline_note": "",
        },
    }
    zero_plan["items"] = [zero_item]
    res_zero = execute_board_reshape(
        proj_open,
        output_dir=tmp_path / "zero_exec",
        plan_dict=zero_plan,
        confirmed=True,
        expected_plan_hash=zero_plan["plan_hash"],
        approved_item_ids=["RSH-ZERO"],
    )
    assert res_zero["executed"] is True
    assert res_zero["executed_items"][0]["pcb_xy"] == [0.0, 0.0]
    after_zero_sch = parse_esch2(res_zero["patched_schematic_files"][0])
    c_zero_sch = after_zero_sch.get_component(res_zero["executed_items"][0]["designator"])
    assert c_zero_sch is not None
    assert c_zero_sch.x == 0.0 and c_zero_sch.y == 0.0

    # (c) Sealed foreign ring triggers eco_warnings fallback ratline warning
    proj_sealed = _build_decoupling_cap_test_project(tmp_path / "sealed_cap_proj", sealed_ring=True)
    plan_sealed = plan_board_reshape(proj_sealed, output_dir=tmp_path / "sealed_plan")
    sealed_cap_item = next(
        it
        for it in plan_sealed["items"]
        if it["execution_mode"] == "sch_primitive_patch"
        and it["params"].get("op") == "add_passive_component"
        and it["params"].get("anchor_designator") == "U1"
    )
    assert sealed_cap_item["params"]["fully_connected"] is False
    res_sealed = execute_board_reshape(
        proj_sealed,
        output_dir=tmp_path / "sealed_exec",
        plan_path=plan_sealed["plan_json_path"],
        confirmed=True,
        expected_plan_hash=plan_sealed["plan_hash"],
        approved_item_ids=[sealed_cap_item["item_id"]],
    )
    assert res_sealed["executed"] is True
    assert len(res_sealed["eco_warnings"]) >= 1
    assert "3V3" in res_sealed["eco_warnings"][0]
    assert "3V3" in Path(res_sealed["eco_markdown_path"]).read_text(encoding="utf-8")


def test_r1_live_bridge_add_components_orientation_js_and_save_after(tmp_path: Path, monkeypatch) -> None:
    """Verify:
    1) `live_sch_ops['add_components']` contains `pcb_x`, `pcb_y`, `angle`, `layer_id`, `pad1_xy`, `pad2_xy`;
    2) `_build_live_schematic_ops_js` emits `getState_X`/`getState_Y`/`getState_PadNumber`, post-modify `getAllPinsByPrimitiveId`,
       and `[0, 90, 180, 270]` rotation selection;
    3) `apply_live_canvas_operations(..., save_after=...)` controls `eda.pcb_Document.save()`, and
       `execute_board_reshape` passes `save_after=not has_live_pour`.
    """
    proj = _build_decoupling_cap_test_project(tmp_path / "live_bridge_proj", sealed_ring=False)
    plan = plan_board_reshape(proj, output_dir=tmp_path / "live_bridge_plan")
    cap_item = next(
        it
        for it in plan["items"]
        if it["execution_mode"] == "sch_primitive_patch"
        and it["params"].get("op") == "add_passive_component"
        and it["params"].get("anchor_designator") == "U1"
    )

    # 1. Inspect _build_live_schematic_ops_js contract
    norm_payload = _normalize_sch_ops_payload(
        {
            "add_components": [
                {
                    "lcsc_id": "C1525",
                    "designator": "C1",
                    "x": 200.0,
                    "y": -150.0,
                    "pcb_x": 580.0,
                    "pcb_y": 420.0,
                    "angle": 90.0,
                    "layer_id": 1,
                    "pad1_xy": [580.0, 402.28],
                    "pad2_xy": [580.0, 437.72],
                }
            ]
        },
        run_erc=True,
        import_to_pcb=True,
    )
    js = _build_live_schematic_ops_js(norm_payload)
    assert "getState_X" in js
    assert "getState_Y" in js
    assert "getState_PadNumber" in js
    assert "getAllPinsByPrimitiveId(pid)" in js
    assert "[0, 90, 180, 270]" in js
    assert "bestErr > 2.0" in js and "bestErr <= 2.0" in js
    assert "placedPcbComponents" in js
    mod_idx = js.index("eda.pcb_PrimitiveComponent.modify(pid, buildPatch(chosenRot))")
    requery_idx = js.index("let bestPins = await readPadPair();")
    assert mod_idx < requery_idx

    # 2. Verify apply_live_canvas_operations save_after payload
    captured_canvas_js: list[str] = []
    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    cli = LcedaCli(executable=fake_exe)
    monkeypatch.setattr(
        cli,
        "list_sessions",
        lambda: [{"sessionId": "mock-sid", "status": "alive", "headless": True, "origin": "cli", "title": "Mock"}],
    )
    monkeypatch.setattr(
        cli,
        "export_active_pcb_snapshot",
        lambda out_dir, session_id=None: ActiveProjectSnapshotResult(
            session_id="mock-sid",
            window_title="Mock",
            project_name="Mock",
            pcb_name="PCB1",
            pcb_uuid="pcb_mock",
            snapshot_path=str(Path(out_dir) / "mock.epcb2"),
            pcb_snapshot_path=str(Path(out_dir) / "mock.epcb2"),
            has_embedded_libraries=True,
        ),
    )

    def _fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        captured_canvas_js.append(code)
        return {
            "ok": True,
            "value": {
                "ok": True,
                "saved": '"saveAfter": true' in code,
                "pcbName": "PCB1",
                "modifiedLines": 0,
                "deletedLines": 0,
                "createdLines": 1,
                "createdVias": 0,
                "createdRegions": 0,
                "repourOk": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _fake_invoke)
    res_save_t = cli.apply_live_canvas_operations(
        {"create_lines": [{"net": "3V3", "layer": 1, "start_x": 0, "start_y": 0, "end_x": 10, "end_y": 0, "width_mil": 10}]},
        session_id="mock-sid",
        backup_dir=tmp_path / "bk_t",
        save_after=True,
    )
    res_save_f = cli.apply_live_canvas_operations(
        {"create_lines": [{"net": "3V3", "layer": 1, "start_x": 0, "start_y": 0, "end_x": 10, "end_y": 0, "width_mil": 10}]},
        session_id="mock-sid",
        backup_dir=tmp_path / "bk_f",
        save_after=False,
    )
    assert '"saveAfter": true' in captured_canvas_js[0] and res_save_t["saved"] is True
    assert '"saveAfter": false' in captured_canvas_js[1] and res_save_f["saved"] is False

    # 3. Verify execute_board_reshape passes coordinate payload in live_sch_ops and save_after=not has_live_pour
    captured_exec_sch_ops: list[dict[str, Any]] = []
    captured_exec_save_after: list[bool] = []

    monkeypatch.setattr(
        LcedaCli,
        "list_sessions",
        lambda self: [{"sessionId": "mock-sid", "status": "alive", "headless": True, "origin": "cli", "title": "Mock"}],
    )
    monkeypatch.setattr(
        LcedaCli,
        "invoke",
        lambda self, sid, code, timeout=45: {"ok": True, "value": {"pcbs": [], "curUuid": ""}},
    )
    monkeypatch.setattr(
        LcedaCli,
        "export_active_project_snapshot",
        lambda self, out_dir, session_id=None: ActiveProjectSnapshotResult(
            session_id="mock-sid",
            window_title="Mock",
            project_name="Mock",
            pcb_name="PCB1",
            pcb_uuid="pcb_mock",
            snapshot_path=str(proj / "pcb" / "PCB1.epcb2"),
            pcb_snapshot_path=str(proj / "pcb" / "PCB1.epcb2"),
            has_embedded_libraries=True,
            schematic_pages=[{"uuid": "pg1", "name": "P1"}],
            boards=[{"schematicUuid": "sch1", "pcbUuid": "pcb_mock"}],
        ),
    )

    def _cap_sch(self, ops, **kwargs):
        captured_exec_sch_ops.append(ops)
        return {"ok": True, "saved": True, "native_erc": {"ran": True, "passed": True, "error_count": 0}}

    def _cap_canvas(self, ops, **kwargs):
        captured_exec_save_after.append(bool(kwargs.get("save_after")))
        return {"ok": True, "saved": bool(kwargs.get("save_after")), "native_drc": {"ran": True, "passed": True, "clearance_error_count": 0}}

    monkeypatch.setattr(LcedaCli, "apply_live_schematic_operations", _cap_sch)
    monkeypatch.setattr(LcedaCli, "apply_live_canvas_operations", _cap_canvas)
    monkeypatch.setattr("rf_pilot.eda.lceda_cli.detect_lceda_executable", lambda: fake_exe)
    monkeypatch.setattr("rf_pilot.engine.reshape_planner.detect_lceda_executable", lambda: fake_exe)

    res_live = execute_board_reshape(
        proj,
        output_dir=tmp_path / "live_exec_out",
        plan_dict={**plan, "live_session_id": "mock-sid"},
        confirmed=True,
        expected_plan_hash=plan["plan_hash"],
        approved_item_ids=[cap_item["item_id"]],
        apply_to_live_easyeda=True,
        live_session_id="mock-sid",
    )
    assert res_live["executed"] is True
    assert len(captured_exec_sch_ops) == 1
    add_entry = captured_exec_sch_ops[0]["add_components"][0]
    assert add_entry["pcb_x"] is not None and add_entry["pcb_y"] is not None
    assert "angle" in add_entry and "layer_id" in add_entry
    assert len(add_entry["pad1_xy"]) == 2 and len(add_entry["pad2_xy"]) == 2
    assert captured_exec_save_after == [True]


def test_r3_full_board_reshape_4layer_end_to_end_format_erc_drc_zero_connection_errors(tmp_path: Path) -> None:
    """Validate `cases/full_board_reshape_4layer/` on a temp copy (never mutating source):
    source format validate == 0 errors, multi-domain plan, confirmed execution with `validate_erc_drc=True`
    -> format validate == 0, native ERC == 0, native DRC clearance == 0, Connection Error == 0.
    """
    assert FULL_BOARD_CASE_DIR.is_dir()
    if detect_lceda_executable() is None:
        pytest.skip("lceda-pro binary required for R3 native ERC/DRC validation")

    src_fp_before = compute_source_fingerprint(FULL_BOARD_CASE_DIR)
    case_copy = tmp_path / "full_board_reshape_4layer"
    shutil.copytree(FULL_BOARD_CASE_DIR, case_copy)

    cli = LcedaCli()
    src_pcb_fv = cli.format_validate(case_copy / "pcb" / "PCB1.epcb2")
    src_sch_fv = cli.format_validate(case_copy / "sch" / "Schematic1" / "P1.esch2")
    assert src_pcb_fv.ok and src_pcb_fv.error_count == 0
    assert src_sch_fv.ok and src_sch_fv.error_count == 0

    plan = plan_board_reshape(case_copy, output_dir=tmp_path / "r3_plan")
    domains = {it["domain"] for it in plan["items"]}
    assert {"rf_si_emc", "power_upgrade", "cost_down", "gpio_remap"}.issubset(domains)
    assert any(
        it["execution_mode"] == "sch_primitive_patch" and it["params"].get("fully_connected") is True
        for it in plan["items"]
    )
    assert any(it["tier"] == "MANUAL_REVIEW" and "C3" in (it.get("designators") or []) for it in plan["items"])

    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"]]
    res = execute_board_reshape(
        case_copy,
        output_dir=tmp_path / "r3_exec",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=auto_ids,
        expected_plan_hash=plan["plan_hash"],
        validate_erc_drc=True,
    )
    assert res["executed"] is True

    fmt_val = res["format_validation"]
    assert fmt_val["available"] is True
    assert fmt_val["all_ok"] is True
    assert fmt_val["pcb_error_count"] == 0
    assert all(v["error_count"] == 0 for v in fmt_val["schematic_files"].values())

    native_erc = res["native_erc"]
    assert native_erc["ran"] is True
    assert native_erc["passed"] is True
    assert native_erc["error_count"] == 0

    native_drc = res["native_drc"]
    assert native_drc["ran"] is True
    assert native_drc["passed"] is True
    assert native_drc["clearance_error_count"] == 0
    assert native_drc["by_category"].get("Connection Error", 0) == 0

    # Source benchmark folder must never be mutated
    assert compute_source_fingerprint(FULL_BOARD_CASE_DIR) == src_fp_before
