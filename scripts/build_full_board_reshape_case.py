#!/usr/bin/env python3
"""Deterministic standalone generator for Milestone R3 reference case: `cases/full_board_reshape_4layer/`.

Generates a complete, self-contained EasyEDA Pro v4.1.128 `.eprj3` project
(manifest, Schematic1.ecfg, P1.esch2, PCB1.epcb2 with embedded SYMBOL/FOOTPRINT/DEVICE
libraries and 4-layer JLCPCB stackup `LAYER_PHYS`) embedding multi-domain defects:
1. RF / High-Speed: 4-layer `RF_ANT` feedline with 90-degree corners, non-50Ω width (6 mil),
   missing stitching vias, and missing antenna keepouts (`ANT1` & `U1` WROOM module).
2. Power / Decoupling:
   - Skinny `+12V` trunk (6 mil < 10 mil) triggering collision-safe widening;
   - `C1` (`10uF 10V 0603`) on `+12V` triggering `CAP_VOLTAGE_OVERSTRESS` (`P0_CRITICAL`);
   - Missing `3V3` decoupling/bulk capacitors next to `U1` (`ESP32-S3-WROOM-1-N16R8`) and `U2`
     (`AMS1117-3.3`) with unobstructed placement clearance so auto-connect produces `auto_lines`
     + `NORMAL` `GND` `auto_vias` into L15 `GND` pour (0 ratlines).
3. BOM Cost-Down & RF Exemptions:
   - `C2` (`100nF 50V 0603` Extended -> Basic `C14663`) & `R1` (`10kΩ 0402` Extended -> Basic `C25744`);
   - RF/precision exempted `C3` (`10pF C0G`) & `L1` (`3.9nH`) -> `MANUAL_REVIEW`;
   - Package-change-required `C4` (`10uF 25V 0402`) -> `MANUAL_REVIEW`;
   - DNP `R2` (`Add into BOM="no"`) skipped.
4. MCU Pinmux / GPIO Remap:
   - `U1` (`ESP32-S3-WROOM-1-N16R8`) pin #1 (`GPIO36`) Octal-PSRAM conflict on `SPI_CS`
     with unobstructed routing space to safe fallback `GPIO10` (pin #3) -> 0 broken connections.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
CASE_DIR = ROOT / "cases" / "full_board_reshape_4layer"


def _rec(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    body = json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
    return f"{outer}||{body}|"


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


def _layer_rec(lid: int, ltype: str, lname: str, tk_val: int, active: str = "#FFFFFF", inactive: str = "#7F7F7F") -> str:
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
            "activeColor": active,
            "activateTransparency": 1,
            "inactiveColor": inactive,
            "inactiveTransparency": 1,
        },
    )


def build_full_board_reshape_case(case_dir: Path = CASE_DIR) -> Path:
    """Generate `cases/full_board_reshape_4layer/` deterministically and return `.eprj3` path."""
    if case_dir.exists():
        shutil.rmtree(case_dir)

    pcb_dir = case_dir / "pcb"
    sch_dir = case_dir / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid = "b500000000000001"
    sch_uuid = "e500000000000001"
    sheet_uuid = "ea50000000000001"
    pcb_uuid = "4500000000000001"

    eprj3_payload = {
        "name": "full_board_reshape_4layer",
        "owner_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "creator_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "created_at": "2026-12-19 04:00:00",
        "updated_at": "2026-12-19 04:00:00",
        "modifier_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "content": "",
        "archive": False,
        "cbb_project": 0,
        "thumb": "",
        "ticket": 1,
        "g_ticket": 1,
        "boards": [],
        "block_symbol_attrs_groups": {},
        "default_sheet": "",
        "branch_uuid": "",
        "pcb_count": 1,
        "format": "folder",
        "profile": {
            "boards": {
                board_uuid: {"uuid": board_uuid, "title": "MainBoard", "zIndex": 1}
            },
            "schematics": {
                sch_uuid: {
                    "uuid": sch_uuid,
                    "name": "Schematic1",
                    "board": board_uuid,
                    "source": "",
                    "version": "1787900071234",
                    "updateTime": "1787900071364",
                }
            },
            "sheets": {
                sheet_uuid: {
                    "uuid": sheet_uuid,
                    "title": "P1",
                    "schematic_uuid": sch_uuid,
                    "zIndex": 1,
                    "source": "",
                    "version": "1787900071320",
                    "updateTime": "1787900071320",
                }
            },
            "pcbs": {
                pcb_uuid: {
                    "uuid": pcb_uuid,
                    "title": "PCB1",
                    "board": board_uuid,
                    "parent_uuid": "",
                    "source": "",
                    "version": "1787900178075",
                    "updateTime": "1787900178271",
                }
            },
            "panels": {},
            "blockSymbols": {},
            "owner": {"uuid": "70fdbe422b754f5088c0a554a06ba72b"},
            "simSchematics": {},
            "simulations": {},
        },
        "config": {"defaultSheet": "", "settings": {}},
    }
    eprj3_path = case_dir / "full_board_reshape_4layer.eprj3"
    eprj3_path.write_text(json.dumps(eprj3_payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8", newline="\n")

    ecfg_lines = [
        _rec("DOCHEAD", "DOCHEAD", 2, {"docType": "SCH", "client": "rf_pilot", "uuid": sch_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 2, {"title": "Schematic1", "source": "", "board": board_uuid, "zIndex": None}),
    ]
    (sch_dir / "Schematic1.ecfg").write_text("\n".join(ecfg_lines) + "\n", encoding="utf-8", newline="\n")

    # Symbol UUIDs
    sym_2p = "1500000000000001"
    sym_mcu = "1500000000000002"
    sym_ldo = "1500000000000003"
    sym_rf = "1500000000000004"
    sym_dc = "1500000000000005"

    # Footprint UUIDs
    fp_0603 = "2500000000000001"
    fp_0402 = "2500000000000002"
    fp_0402_v = "2500000000000003"
    fp_mcu = "2500000000000004"
    fp_ldo = "2500000000000005"
    fp_ant = "2500000000000006"
    fp_dc = "2500000000000007"

    # Device UUIDs
    dev_mcu = "3500000000000001"
    dev_ldo = "3500000000000002"
    dev_cap_0603 = "3500000000000003"
    dev_cap_0402 = "3500000000000004"
    dev_res_0402 = "3500000000000005"
    dev_ind_0402v = "3500000000000006"
    dev_ant = "3500000000000007"
    dev_dc = "3500000000000008"

    all_uuids = [
        board_uuid,
        sch_uuid,
        sheet_uuid,
        pcb_uuid,
        sym_2p,
        sym_mcu,
        sym_ldo,
        sym_rf,
        sym_dc,
        fp_0603,
        fp_0402,
        fp_0402_v,
        fp_mcu,
        fp_ldo,
        fp_ant,
        fp_dc,
        dev_mcu,
        dev_ldo,
        dev_cap_0603,
        dev_cap_0402,
        dev_res_0402,
        dev_ind_0402v,
        dev_ant,
        dev_dc,
    ]
    assert len(all_uuids) == len(set(all_uuids)), "Global UUID collision detected in full_board_reshape_4layer!"

    def _mcu_pin(pid: str, tk_base: int, x: float, y: float, rot: int, name: str, num: str, ptype: str = "") -> list[str]:
        out = [
            _rec("PIN", pid, tk_base, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_base, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}),
            _pin_attr(f"{pid}a1", tk_base + 1, pid, "Pin Name", name),
            _pin_attr(f"{pid}a2", tk_base + 2, pid, "Pin Number", num),
        ]
        if ptype:
            out.append(_pin_attr(f"{pid}a3", tk_base + 3, pid, "Pin Type", ptype))
        return out

    lib_blocks: list[str] = [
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

        # ESP32-S3-WROOM-1-N16R8 symbol (12 pins)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N16R8", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-40, -80, 40, 80], "title": ""}),
        *_mcu_pin("mp1", 4, 40, 60, 180, "GPIO36", "1"),
        *_mcu_pin("mp2", 8, 40, 40, 180, "GPIO43", "2"),
        *_mcu_pin("mp3", 12, 40, 20, 180, "GPIO10", "3"),
        *_mcu_pin("mp4", 16, 40, 0, 180, "GPIO11", "4"),
        *_mcu_pin("mp5", 20, 40, -20, 180, "GPIO45", "5"),
        *_mcu_pin("mp6", 24, -40, 20, 0, "3V3", "6", ptype="Power"),
        *_mcu_pin("mp7", 28, -40, -20, 0, "GND", "7"),
        *_mcu_pin("mp8", 32, -40, 60, 0, "RF_IN", "8"),
        *_mcu_pin("mp9", 36, -40, 0, 0, "GPIO12", "9"),
        *_mcu_pin("mp10", 40, -40, -40, 0, "GND", "10"),
        *_mcu_pin("mp11", 44, -40, -60, 0, "GND", "11"),
        *_mcu_pin("mp12", 48, 40, -60, 180, "GND", "12"),

        # AMS1117-3.3 symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_ldo, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "AMS1117-3.3", "description": "", "tags": ["线性稳压器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-20, -20, 20, 20], "title": ""}),
        *_mcu_pin("lp1", 4, -20, 0, 0, "VIN", "1"),
        *_mcu_pin("lp2", 8, 20, 0, 180, "VOUT", "2"),
        *_mcu_pin("lp3", 12, 0, -20, 90, "GND", "3"),

        # Chip Antenna / RF Port symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_rf, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ANT_2G4", "description": "", "tags": ["连接器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_mcu_pin("sp1", 4, -20, 0, 0, "RF", "1"),
        *_mcu_pin("sp2", 8, 20, 0, 180, "GND", "2"),

        # DC Power Input Connector symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_dc, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "DC_JACK_12V", "description": "", "tags": ["连接器"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_mcu_pin("dp1", 4, 20, 0, 180, "+12V", "1"),
        *_mcu_pin("dp2", 8, -20, 0, 0, "GND", "2"),

        # DEVICEs
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N16R8", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ldo, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "AMS1117-3.3", "tags": ["线性稳压器"], "source": "", "images": [], "attributes": {"Symbol": sym_ldo, "Footprint": fp_ldo}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap_0603, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD_0603", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap_0402, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD_0402", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_res_0402, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD_0402", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ind_0402v, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "IND_SMD_0402", "tags": ["电感"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402_v}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ant, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "2.4GHz_Chip_Antenna", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_rf, "Footprint": fp_ant}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_dc, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "DC_JACK_12V", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_dc, "Footprint": fp_dc}}),
    ]

    # Build SCH_PAGE (P1.esch2)
    sch_lines: list[str] = [
        *lib_blocks,
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": sheet_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": sch_uuid, "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
    ]

    tk = 10

    def _add_sch_comp(
        cid: str,
        dev_u: str,
        sym_u: str,
        uid: str,
        des: str,
        val: str,
        x: float,
        y: float,
        extra: dict[str, str] | None = None,
    ) -> None:
        nonlocal tk
        sch_lines.append(
            _rec(
                "COMPONENT",
                cid,
                tk,
                {"partId": "pid1", "x": x, "y": y, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1},
            )
        )
        tk += 1
        attrs = {"Symbol": sym_u, "Device": dev_u, "Unique ID": uid, "Designator": des, "Value": val}
        if extra:
            attrs.update(extra)
        for ak, av in attrs.items():
            sch_lines.append(
                _sch_attr(f"{cid}_{ak.replace(' ', '_')}", tk, cid, ak, av, vis=(ak in ("Designator", "Value")))
            )
            tk += 1

    def _add_sch_wire(wid: str, x1: float, y1: float, x2: float, y2: float, net: str) -> None:
        nonlocal tk
        sch_lines.append(_rec("WIRE", wid, tk, {"zIndex": 5}))
        tk += 1
        sch_lines.append(
            _rec(
                "LINE",
                f"l_{wid}",
                tk,
                {
                    "fillColor": None,
                    "fillStyle": None,
                    "strokeColor": None,
                    "strokeStyle": None,
                    "strokeWidth": None,
                    "startX": x1,
                    "startY": y1,
                    "endX": x2,
                    "endY": y2,
                    "lineGroup": wid,
                },
            )
        )
        tk += 1
        sch_lines.append(_sch_attr(f"a_{wid}", tk, wid, "NET", net, vis=True))
        tk += 1

    # U1 MCU at (100, -100)
    _add_sch_comp("sch_u1", dev_mcu, sym_mcu, "gge1", "U1", "ESP32-S3-WROOM-1-N16R8", 100, -100)
    _add_sch_wire("w_u1_spi", 140, -40, 180, -40, "SPI_CS")
    _add_sch_wire("w_u1_3v3", 60, -80, 40, -80, "3V3")
    _add_sch_wire("w_u1_gnd7", 60, -120, 40, -120, "GND")
    _add_sch_wire("w_u1_rf", 60, -40, 40, -40, "RF_CHIP")
    _add_sch_wire("w_u1_gnd10", 60, -140, 40, -140, "GND")
    _add_sch_wire("w_u1_gnd11", 60, -160, 40, -160, "GND")
    _add_sch_wire("w_u1_gnd12", 140, -160, 160, -160, "GND")

    # DC1 (+12V Input Connector) at (220, -100)
    _add_sch_comp("sch_dc1", dev_dc, sym_dc, "gge11", "DC1", "DC_12V_IN", 220, -100)
    _add_sch_wire("w_dc1_in", 240, -100, 260, -100, "+12V")
    _add_sch_wire("w_dc1_gnd", 200, -100, 180, -100, "GND")

    # U2 LDO (+12V -> 3V3) at (360, -100)
    _add_sch_comp("sch_u2", dev_ldo, sym_ldo, "gge2", "U2", "AMS1117-3.3", 360, -100)
    _add_sch_wire("w_u2_in", 340, -100, 320, -100, "+12V")
    _add_sch_wire("w_u2_out", 380, -100, 400, -100, "3V3")
    _add_sch_wire("w_u2_gnd", 360, -120, 360, -140, "GND")

    # C1 on +12V: overstressed 10V 10uF 0603 (triggers CAP_VOLTAGE_OVERSTRESS -> P0_CRITICAL)
    _add_sch_comp(
        "sch_c1",
        dev_cap_0603,
        sym_2p,
        "gge3",
        "C1",
        "10uF",
        240,
        -220,
        {"Voltage Rating": "10V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c1_a", 220, -220, 200, -220, "+12V")
    _add_sch_wire("w_c1_b", 260, -220, 280, -220, "GND")

    # C2 on +12V: Extended 100nF 50V 0603 -> Basic C14663
    _add_sch_comp(
        "sch_c2",
        dev_cap_0603,
        sym_2p,
        "gge4",
        "C2",
        "100nF",
        340,
        -220,
        {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c2_a", 320, -220, 300, -220, "+12V")
    _add_sch_wire("w_c2_b", 360, -220, 380, -220, "GND")

    # C4 on +12V: Extended 10uF 25V 0402 -> package_change_required MANUAL_REVIEW
    _add_sch_comp(
        "sch_c4",
        dev_cap_0402,
        sym_2p,
        "gge7",
        "C4",
        "10uF",
        440,
        -220,
        {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c4_a", 420, -220, 400, -220, "+12V")
    _add_sch_wire("w_c4_b", 460, -220, 480, -220, "GND")

    # R1: Extended 10k 0402 -> Basic C25744
    _add_sch_comp(
        "sch_r1",
        dev_res_0402,
        sym_2p,
        "gge5",
        "R1",
        "10kΩ",
        540,
        -220,
        {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_r1_a", 520, -220, 500, -220, "GND")
    _add_sch_wire("w_r1_b", 560, -220, 580, -220, "SPI_CS")

    # R2: DNP Extended resistor (must be skipped)
    _add_sch_comp(
        "sch_r2",
        dev_res_0402,
        sym_2p,
        "gge8",
        "R2",
        "DNP",
        640,
        -220,
        {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no"},
    )
    _add_sch_wire("w_r2_a", 620, -220, 600, -220, "SPI_CS")
    _add_sch_wire("w_r2_b", 660, -220, 680, -220, "GND")

    # RF Chain: U1.RF_IN (RF_CHIP) -> C3 (10pF C0G series DC block) -> RF_ANT -> L1 (3.9nH shunt) -> ANT1
    _add_sch_comp(
        "sch_c3",
        dev_cap_0402,
        sym_2p,
        "gge6",
        "C3",
        "10pF",
        520,
        -100,
        {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c3_a", 500, -100, 480, -100, "RF_CHIP")
    _add_sch_wire("w_c3_b", 540, -100, 560, -100, "RF_ANT")

    _add_sch_comp(
        "sch_l1",
        dev_ind_0402v,
        sym_2p,
        "gge10",
        "L1",
        "3.9nH",
        640,
        -100,
        {"Supplier Footprint": "0402", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_l1_a", 620, -100, 600, -100, "RF_ANT")
    _add_sch_wire("w_l1_b", 660, -100, 680, -100, "GND")

    _add_sch_comp("sch_ant1", dev_ant, sym_rf, "gge9", "ANT1", "2.4GHz_Chip_Antenna", 760, -100)
    _add_sch_wire("w_ant_a", 740, -100, 720, -100, "RF_ANT")
    _add_sch_wire("w_ant_b", 780, -100, 800, -100, "GND")

    (sch_dir / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    # Build PCB1.epcb2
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

    pcb_lines: list[str] = list(lib_blocks)
    pcb_lines.extend(_make_2p_fp(fp_0603, "0603", 31.496, 31.496, 35.433))
    pcb_lines.extend(_make_2p_fp(fp_0402, "0402", 17.717, 19.685, 21.26))
    pcb_lines.extend(
        [
            *_fp_header(fp_0402_v, "0402_V"),
            _fp_pad("p1", 10, "1", 0, 17.717, 21.26, 19.685),
            _fp_pad("p2", 11, "2", 0, -17.717, 21.26, 19.685),
            _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )
    pcb_lines.extend(
        [
            *_fp_header(fp_mcu, "ESP32-S3-WROOM-1"),
            _fp_pad("mp1", 10, "1", -80, 80, 20, 20),
            _fp_pad("mp2", 11, "2", -80, 40, 20, 20),
            _fp_pad("mp3", 12, "3", -80, 0, 20, 20),
            _fp_pad("mp4", 13, "4", -80, -40, 20, 20),
            _fp_pad("mp5", 14, "5", -80, -80, 20, 20),
            _fp_pad("mp6", 15, "6", 80, 0, 24, 24),
            _fp_pad("mp7", 16, "7", 80, -40, 24, 24),
            _fp_pad("mp8", 17, "8", 80, 80, 20, 20),
            _fp_pad("mp9", 18, "9", 80, 40, 20, 20),
            _fp_pad("mp10", 19, "10", 80, -80, 20, 20),
            _fp_pad("mp11", 20, "11", 40, -80, 20, 20),
            _fp_pad("mp12", 21, "12", -40, -80, 20, 20),
            _rec("NET", '["NET",""]', 22, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )
    pcb_lines.extend(
        [
            *_fp_header(fp_ldo, "SOT-223"),
            _fp_pad("lp1", 10, "1", -40, 0, 24, 24),
            _fp_pad("lp2", 11, "2", 40, 0, 24, 24),
            _fp_pad("lp3", 12, "3", 0, -40, 24, 24),
            _rec("NET", '["NET",""]', 13, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )
    # ANT1 footprint: pads at (-80, +20) and (-80, -20) so body to the right stays clear of pads
    pcb_lines.extend(
        [
            *_fp_header(fp_ant, "ANT_2G4_CHIP"),
            _fp_pad("ap1", 10, "1", -80, 20, 24, 20),
            _fp_pad("ap2", 11, "2", -80, -20, 24, 20),
            _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )
    pcb_lines.extend(
        [
            *_fp_header(fp_dc, "DC_JACK_2P"),
            _fp_pad("dp1", 10, "1", -40, 0, 32, 32),
            _fp_pad("dp2", 11, "2", 40, 0, 32, 32),
            _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )

    # PCB block header + 4-layer JLCPCB stackup (Prepreg 7628)
    pcb_lines.extend(
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": pcb_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
            _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "altSnapXSize": 1, "altSnapYSize": 1, "gridType": "GRID", "multiGridType": "NONE", "multiGridRatio": 5, "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
            _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
            _layer_rec(1, "TOP", "Top Layer", 4, "#ff0000", "#7f0000"),
            _layer_rec(2, "BOTTOM", "Bottom Layer", 5, "#0000ff", "#00007f"),
            _layer_rec(3, "TOP_SILK", "Top Silkscreen Layer", 6, "#ffff00", "#7f7f00"),
            _layer_rec(4, "BOTTOM_SILK", "Bottom Silkscreen Layer", 7, "#808000", "#404000"),
            _layer_rec(11, "OUTLINE", "Board Outline", 8, "#ff00ff", "#7f007f"),
            _layer_rec(12, "MULTI", "Multi-Layer", 9, "#c0c0c0", "#606060"),
            _layer_rec(15, "SIGNAL", "Inner1_GND", 10, "#804000", "#402000"),
            _layer_rec(17, "SIGNAL", "Inner2_PWR", 11, "#008040", "#004020"),
            _layer_rec(50, "SUBSTRATE", "Prepreg_7628", 12, "#808080", "#404040"),
            _layer_rec(51, "SUBSTRATE", "Core_FR4", 13, "#808080", "#404040"),
            _layer_rec(52, "SUBSTRATE", "Prepreg_7628_Bot", 14, "#808080", "#404040"),
        ]
    )

    ptk = 15
    for lid, mat, thk, er, df, zi in [
        (1, "COPPER", 1.378, None, None, 1),
        (50, "FR4_7628", 8.2835, 4.6, 0.02, 2),
        (15, "COPPER", 0.598, None, None, 3),
        (51, "FR4_CORE", 41.93, 4.5, 0.02, 4),
        (17, "COPPER", 0.598, None, None, 5),
        (52, "FR4_7628", 8.2835, 4.6, 0.02, 6),
        (2, "COPPER", 1.378, None, None, 7),
    ]:
        pcb_lines.append(
            _rec(
                "LAYER_PHYS",
                json.dumps(["LAYER_PHYS", lid], separators=(",", ":")),
                ptk,
                {"material": mat, "thickness": thk, "permittivity": er, "lossTangent": df, "isKeepIsland": True, "zIndex": zi},
            )
        )
        ptk += 1

    pcb_lines.append(_rec("RULE_TEMPLATE", "RULE_TEMPLATE", ptk, {"name": "JLCPCB Capability(Four Layers Board)"}))
    ptk += 1

    # Board outline: 1600 x 1000 mil
    for oid, (x1, y1, x2, y2) in [
        ("ol1", (0, 0, 1600, 0)),
        ("ol2", (1600, 0, 1600, 1000)),
        ("ol3", (1600, 1000, 0, 1000)),
        ("ol4", (0, 1000, 0, 0)),
    ]:
        pcb_lines.append(
            _rec(
                "LINE",
                oid,
                ptk,
                {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "width": 4, "locked": True, "zIndex": -1},
            )
        )
        ptk += 1

    for net_n in ("", "GND", "+12V", "3V3", "SPI_CS", "RF_CHIP", "RF_ANT"):
        pcb_lines.append(
            _rec(
                "NET",
                json.dumps(["NET", net_n], separators=(",", ":")),
                ptk,
                {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None},
            )
        )
        ptk += 1

    dev_titles: dict[str, str] = {
        dev_mcu: "ESP32-S3-WROOM-1-N16R8",
        dev_ldo: "AMS1117-3.3",
        dev_cap_0603: "CAP_SMD_0603",
        dev_cap_0402: "CAP_SMD_0402",
        dev_res_0402: "RES_SMD_0402",
        dev_ind_0402v: "IND_SMD_0402",
        dev_ant: "2.4GHz_Chip_Antenna",
        dev_dc: "DC_JACK_12V",
    }
    fp_pin_eids: dict[str, list[str]] = {
        fp_0603: ["p1", "p2"],
        fp_0402: ["p1", "p2"],
        fp_0402_v: ["p1", "p2"],
        fp_mcu: [f"mp{i}" for i in range(1, 13)],
        fp_ldo: ["lp1", "lp2", "lp3"],
        fp_ant: ["ap1", "ap2"],
        fp_dc: ["dp1", "dp2"],
    }

    def _add_pcb_comp(
        cid: str,
        sch_comp_id: str,
        dev_u: str,
        fp_u: str,
        uid: str,
        des: str,
        val: str,
        x: float,
        y: float,
        pin_nets: dict[str, tuple[str, str]],
        extra: dict[str, str] | None = None,
        dev_title: str | None = None,
    ) -> None:
        nonlocal ptk
        resolved_dev_title = dev_title if dev_title is not None else dev_titles[dev_u]
        all_pin_eids = fp_pin_eids[fp_u]
        attr_values = {"Footprint": fp_u, "Device": dev_u, "Designator": des, "Value": val}
        attrs: dict[str, Any] = {
            "Reuse Block": f"{sch_uuid}_${sheet_uuid}~{sch_comp_id}",
            "Group ID": "",
            "Channel ID": "",
            "Name": "",
            "Add into BOM": "no" if extra and extra.get("Add into BOM") == "no" else "yes",
            "Value": val,
            "Unique ID": uid,
            "DeviceName": json.dumps(
                {"name": resolved_dev_title, "source": "", "uuid": dev_u},
                separators=(",", ":"),
                ensure_ascii=False,
            ),
        }
        if extra:
            for ek, ev in extra.items():
                if ek not in (
                    "Designator",
                    "Footprint",
                    "Device",
                    "Channel ID",
                    "DeviceName",
                    "Reuse Block",
                    "Name",
                    "Add into BOM",
                ):
                    attrs[ek] = ev
        for pnum, (peid, pnet) in pin_nets.items():
            pcb_lines.append(
                _rec(
                    "PAD_NET",
                    json.dumps(["PAD_NET", cid, pnum, peid], separators=(",", ":")),
                    ptk,
                    {"partitionId": "", "padNet": pnet, "padLen": None, "propagationDelay": None, "attrsMap": {}},
                )
            )
            ptk += 1
        pcb_lines.append(
            _rec(
                "COMPONENT",
                cid,
                ptk,
                {
                    "partitionId": "",
                    "groupId": 0,
                    "layerId": 1,
                    "x": x,
                    "y": y,
                    "angle": 0,
                    "attrs": attrs,
                    "locked": False,
                    "zIndex": -1,
                    "pinSwap": False,
                    "pinSwapInfo": {
                        f"{cid}{pe}": {"pinClass": "", "differentialPairClass": ""}
                        for pe in all_pin_eids
                    },
                    "footprintPrimitives": True,
                },
            )
        )
        ptk += 1
        for ak in ("Footprint", "Device", "Designator", "Value"):
            pcb_lines.append(_pcb_attr(f"{cid}_{ak}", ptk, cid, ak, attr_values[ak]))
            ptk += 1

    # U1 at (360, 380):
    #   #1 GPIO36(280,460)->SPI_CS, #3 GPIO10(280,380)->idle, #6 3V3(440,380), #7 GND(440,340), #8 RF_IN(440,460), #10..12 GND(y=300)
    _add_pcb_comp(
        "pcb_u1",
        "sch_u1",
        dev_mcu,
        fp_mcu,
        "gge1",
        "U1",
        "ESP32-S3-WROOM-1-N16R8",
        360,
        380,
        {
            "1": ("mp1", "SPI_CS"),
            "2": ("mp2", ""),
            "3": ("mp3", ""),
            "4": ("mp4", ""),
            "5": ("mp5", ""),
            "6": ("mp6", "3V3"),
            "7": ("mp7", "GND"),
            "8": ("mp8", "RF_CHIP"),
            "9": ("mp9", ""),
            "10": ("mp10", "GND"),
            "11": ("mp11", "GND"),
            "12": ("mp12", "GND"),
        },
        dev_title="ESP32-S3-WROOM-1-N16R8",
    )
    # DC1 at (120, 140): #1 +12V(80,140), #2 GND(160,140)
    _add_pcb_comp(
        "pcb_dc1",
        "sch_dc1",
        dev_dc,
        fp_dc,
        "gge11",
        "DC1",
        "DC_12V_IN",
        120,
        140,
        {"1": ("dp1", "+12V"), "2": ("dp2", "GND")},
        dev_title="DC_JACK_12V",
    )
    # U2 LDO at (620, 140): #1 +12V(580,140), #2 3V3(660,140), #3 GND(620,100)
    _add_pcb_comp(
        "pcb_u2",
        "sch_u2",
        dev_ldo,
        fp_ldo,
        "gge2",
        "U2",
        "AMS1117-3.3",
        620,
        140,
        {"1": ("lp1", "+12V"), "2": ("lp2", "3V3"), "3": ("lp3", "GND")},
        dev_title="AMS1117-3.3",
    )
    # C1 at (400, 140): 10uF 10V 0603 on +12V (CAP_VOLTAGE_OVERSTRESS P0_CRITICAL)
    _add_pcb_comp(
        "pcb_c1",
        "sch_c1",
        dev_cap_0603,
        fp_0603,
        "gge3",
        "C1",
        "10uF",
        400,
        140,
        {"1": ("p1", "+12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "10V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part"},
    )
    # C2 at (400, 220): 100nF 50V 0603 Extended -> Basic C14663
    _add_pcb_comp(
        "pcb_c2",
        "sch_c2",
        dev_cap_0603,
        fp_0603,
        "gge4",
        "C2",
        "100nF",
        400,
        220,
        {"1": ("p1", "+12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part"},
    )
    # C4 at (240, 140): 10uF 25V 0402 Extended -> package_change_required MANUAL_REVIEW
    _add_pcb_comp(
        "pcb_c4",
        "sch_c4",
        dev_cap_0402,
        fp_0402,
        "gge7",
        "C4",
        "10uF",
        240,
        140,
        {"1": ("p1", "+12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part"},
    )
    # R1 at (140, 460): 10k 0402 Extended -> Basic C25744
    _add_pcb_comp(
        "pcb_r1",
        "sch_r1",
        dev_res_0402,
        fp_0402,
        "gge5",
        "R1",
        "10kΩ",
        140,
        460,
        {"1": ("p1", "GND"), "2": ("p2", "SPI_CS")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part"},
    )
    # R2 at (140, 580): DNP 0402
    _add_pcb_comp(
        "pcb_r2",
        "sch_r2",
        dev_res_0402,
        fp_0402,
        "gge8",
        "R2",
        "DNP",
        140,
        580,
        {"1": ("p1", "SPI_CS"), "2": ("p2", "GND")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no"},
    )
    # C3 at (660, 460): 10pF C0G 50V 0402 (RF / C0G exempt)
    _add_pcb_comp(
        "pcb_c3",
        "sch_c3",
        dev_cap_0402,
        fp_0402,
        "gge6",
        "C3",
        "10pF",
        660,
        460,
        {"1": ("p1", "RF_CHIP"), "2": ("p2", "RF_ANT")},
        {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part"},
    )
    # L1 at (840, 442.283): 3.9nH 0402 vertical shunt (pad1 RF_ANT at (840,460), pad2 GND at (840,424.566))
    _add_pcb_comp(
        "pcb_l1",
        "sch_l1",
        dev_ind_0402v,
        fp_0402_v,
        "gge10",
        "L1",
        "3.9nH",
        840,
        442.283,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "GND")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part"},
    )
    # ANT1 at (1340, 620): pad1 RF_ANT at (1260,640), pad2 GND at (1260,600)
    _add_pcb_comp(
        "pcb_ant1",
        "sch_ant1",
        dev_ant,
        fp_ant,
        "gge9",
        "ANT1",
        "2.4GHz_Chip_Antenna",
        1340,
        620,
        {"1": ("ap1", "RF_ANT"), "2": ("ap2", "GND")},
        dev_title="2.4GHz_Chip_Antenna",
    )

    def _add_line(lid: str, net: str, layer: int, x1: float, y1: float, x2: float, y2: float, w: float) -> None:
        nonlocal ptk
        pcb_lines.append(
            _rec(
                "LINE",
                lid,
                ptk,
                {"partitionId": "", "groupId": 0, "netName": net, "layerId": layer, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "width": w, "locked": False, "zIndex": -1},
            )
        )
        ptk += 1

    def _add_via(vid: str, net: str, cx: float, cy: float, via_type: str = "NORMAL") -> None:
        nonlocal ptk
        pcb_lines.append(
            _rec(
                "VIA",
                vid,
                ptk,
                {
                    "partitionId": "",
                    "groupId": 0,
                    "locked": False,
                    "zIndex": 1,
                    "netName": net,
                    "ruleName": "default",
                    "centerX": cx,
                    "centerY": cy,
                    "holeDiameter": 11.811,
                    "viaDiameter": 23.622,
                    "viaType": via_type,
                    "topSolderExpansion": None,
                    "bottomSolderExpansion": None,
                    "unusedInnerLayers": [],
                },
            )
        )
        ptk += 1

    # 1. SPI_CS: U1.1(280,460) -> R1.2(157.717,460) -> R2.1(122.283,580)
    _add_line("tr_spi_1", "SPI_CS", 1, 280.0, 460.0, 157.717, 460.0, 8.0)
    _add_line("tr_spi_r2a", "SPI_CS", 1, 157.717, 460.0, 157.717, 520.0, 8.0)
    _add_line("tr_spi_r2b", "SPI_CS", 1, 157.717, 520.0, 122.283, 520.0, 8.0)
    _add_line("tr_spi_r2c", "SPI_CS", 1, 122.283, 520.0, 122.283, 580.0, 8.0)

    # 2. +12V skinny trunk (6 mil < 10 mil -> POWER_TRUNK_NECKDOWN)
    _add_line("tr_12v_trunk1", "+12V", 1, 80.0, 140.0, 80.0, 60.0, 6.0)
    _add_line("tr_12v_trunk2a", "+12V", 1, 80.0, 60.0, 222.283, 60.0, 6.0)
    _add_line("tr_12v_trunk2b", "+12V", 1, 222.283, 60.0, 368.504, 60.0, 6.0)
    _add_line("tr_12v_trunk2c", "+12V", 1, 368.504, 60.0, 580.0, 60.0, 6.0)
    _add_line("tr_12v_trunk3", "+12V", 1, 580.0, 60.0, 580.0, 140.0, 6.0)
    _add_line("tr_12v_c4", "+12V", 1, 222.283, 140.0, 222.283, 60.0, 12.0)
    _add_line("tr_12v_c1", "+12V", 1, 368.504, 140.0, 368.504, 60.0, 12.0)
    _add_line("tr_12v_c2", "+12V", 1, 368.504, 220.0, 368.504, 140.0, 12.0)

    # 3. 3V3 trunk (20 mil): U2.2(660,140) -> (660,380) -> U1.6(440,380)
    _add_line("tr_3v3_a", "3V3", 1, 660.0, 140.0, 660.0, 380.0, 20.0)
    _add_line("tr_3v3_b", "3V3", 1, 660.0, 380.0, 440.0, 380.0, 20.0)

    # 4. RF_CHIP (50Ω ~14.7 mil on 7628): U1.8(440,460) -> C3.1(642.283,460)
    _add_line("tr_rf_chip", "RF_CHIP", 1, 440.0, 460.0, 642.283, 460.0, 14.7)
    _add_via("via_gnd_rfchip_1", "GND", 540.0, 495.0, via_type="SUTURE")
    _add_via("via_gnd_rfchip_2", "GND", 540.0, 425.0, via_type="SUTURE")

    # 5. RF_ANT (6 mil narrow + two 90-degree corners + missing stitching vias + missing keepout):
    # C3.2(677.717,460) -> L1.1(840,460) -> (1040,460) -> (1040,640) -> ANT1.1(1260,640)
    _add_line("rf_seg_1a", "RF_ANT", 1, 677.717, 460.0, 840.0, 460.0, 6.0)
    _add_line("rf_seg_1b", "RF_ANT", 1, 840.0, 460.0, 1040.0, 460.0, 6.0)
    _add_line("rf_seg_2", "RF_ANT", 1, 1040.0, 460.0, 1040.0, 640.0, 6.0)
    _add_line("rf_seg_3", "RF_ANT", 1, 1040.0, 640.0, 1260.0, 640.0, 6.0)

    # 6. GND pad ties & NORMAL GND vias into L15 GND pour (x=20..1280, y=20..980)
    _add_line("tr_gnd_u1a", "GND", 1, 320.0, 300.0, 440.0, 300.0, 12.0)
    _add_line("tr_gnd_u1b", "GND", 1, 440.0, 300.0, 440.0, 340.0, 12.0)
    _add_line("tr_gnd_u1c", "GND", 1, 440.0, 300.0, 490.0, 300.0, 12.0)
    _add_via("via_gnd_u1", "GND", 490.0, 300.0, via_type="NORMAL")

    _add_line("tr_gnd_c1c2", "GND", 1, 431.504, 140.0, 431.504, 220.0, 12.0)
    _add_via("via_gnd_c1c2", "GND", 431.504, 180.0, via_type="NORMAL")

    gnd_ties = [
        ("dc1", 160.0, 140.0, 160.0, 190.0),
        ("c4", 257.717, 140.0, 295.0, 140.0),
        ("u2", 620.0, 100.0, 620.0, 55.0),
        ("r1", 122.283, 460.0, 75.0, 460.0),
        ("r2", 157.717, 580.0, 205.0, 580.0),
        ("l1", 840.0, 424.566, 840.0, 380.0),
        ("ant1", 1260.0, 600.0, 1260.0, 550.0),
    ]
    for tag, px, py, vx, vy in gnd_ties:
        _add_line(f"tr_gnd_{tag}", "GND", 1, px, py, vx, vy, 12.0)
        _add_via(f"via_gnd_{tag}", "GND", vx, vy, via_type="NORMAL")

    # 7. L15 solid GND reference plane (stops at x=1280 so ANT1 body [1300..1520] has no copper underneath)
    l15_poly = [20, 20, "L", 1280, 20, 1280, 980, 20, 980, 20, 20]
    pcb_lines.append(
        _rec(
            "POUR",
            "pour_l15_gnd",
            ptk,
            {
                "partitionId": "",
                "groupId": 0,
                "netName": "GND",
                "layerId": 15,
                "width": 1,
                "name": "L2_GND_PLANE",
                "order": 0,
                "path": [l15_poly],
                "pourType": {"pourType": "SOLID", "fineness": 8},
                "keepIsland": False,
                "locked": False,
                "zIndex": -1,
            },
        )
    )
    ptk += 1
    pcb_lines.append(
        _rec(
            "POURED",
            json.dumps(["POURED", "pour_l15_gnd"], separators=(",", ":")),
            ptk,
            {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [l15_poly]}]},
        )
    )

    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3_path


if __name__ == "__main__":
    out_eprj3 = build_full_board_reshape_case()
    print(f"Built {out_eprj3}")
