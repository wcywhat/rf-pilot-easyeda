#!/usr/bin/env python3
"""Reproducible end-to-end live EasyEDA Pro (`lceda-pro`) whole-board reshape verification.

Step 1 (Non-destructive live GUI inspection):
  - Connects strictly read-only to the currently running EasyEDA Pro GUI session (e.g. `Lab1`)
    via `list_sessions()` and `export_active_pcb_snapshot(...)`.
  - Never calls any write/modify/import/save API on the user's open window.

Step 2 (Isolated `cases/full_board_reshape_4layer/` live closed-loop):
  - Copies `cases/full_board_reshape_4layer/` into an isolated temporary workspace under
    `C:\\Users\\Lenovo\\.gemini\\antigravity\\scratch\\teamwork_tmp\\verify_live_tmp` (cleaned up on exit).
  - Opens that isolated copy via `cli.open_project(..., headless=True)` -> `verify_sid`.
  - Runs `plan_board_reshape(..., live_session_id=verify_sid)` and verifies read-only fingerprint.
  - Verifies `execute_board_reshape(..., confirmed=False)` returns `CONFIRMATION_REQUIRED` with
    zero mutations.
  - Runs `execute_board_reshape(..., confirmed=True, validate_erc_drc=True,
    apply_to_live_easyeda=True, live_session_id=verify_sid)`.
  - Verifies `live_sch_ops` + exact `(pcb_x, pcb_y, angle, layer_id)` PCB placement & pad
    orientation verification + `live_pcb_ops` (`create_lines`/`create_vias`) +
    `rebuildAllCopperRegions()`.
  - Asserts `format validate` (`error_count == 0`), live `ERC error_count == 0`,
    live `DRC clearance_error_count == 0`, AND **`Connection Error == 0`**.
  - Always closes `verify_sid` in `finally: cli.close_session(verify_sid, destroy=True)`.

Step 3 (Isolated same-package MCU swap verification, `package_compatible=True`):
  - Case A (`LQFP-48 -> LQFP-48`): `STM32F103C8T6 -> STM32G431CBT6` (long-trace tight-loss
    `write_stackup_layer_phys`, HS `L_crit` shortening, `5V` non-FT `gpio_remap`, crystal `C_L`,
    and `post_swap_verification["converged"] is True`).
  - Case B (`UFQFPN-48 -> UFQFPN-48`): `UFQFPN-48` source MCU/board ->
    `cases/datasheets/STM32F411CEU6_VCAP_datasheet.md` (`VCAP` pin collision `gpio_remap`,
    `VCAP` cap auto-connect + SCH/PCB VCAP pin binding, `MCU_SWAP_VCAP_PIN_COLLISION` exemption,
    and `post_swap_verification["converged"] is True`).

Writes `live_reshape_verification.json` and `LIVE_VERIFICATION_REPORT.md` under `--out`.
"""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.reshape_planner import (
    compute_source_fingerprint,
    execute_board_reshape,
    plan_board_reshape,
)
from rf_pilot.engine.rf_chain import discover_rf_chains
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2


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


def build_multidomain_verification_project(proj_dir: Path) -> Path:
    """Create a complete SCH + PCB + dmt_Board `.eprj3` project exercising Scenarios A, B, and C."""
    if proj_dir.exists():
        shutil.rmtree(proj_dir)

    pcb_dir = proj_dir / "pcb"
    sch_dir = proj_dir / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid = "b928e3404d112d99"
    sch_uuid = "e29c1d7709c34a99"
    sheet_uuid = "ea6d0c40a1576599"
    pcb_uuid = "31fcc6617aca9799"

    eprj3_payload = {
        "name": "live_reshape_demo",
        "owner_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "creator_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "created_at": "2026-12-18 16:00:00",
        "updated_at": "2026-12-18 16:00:00",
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
                board_uuid: {"uuid": board_uuid, "title": "Board1", "zIndex": 1}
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
    eprj3_path = proj_dir / "live_reshape_demo.eprj3"
    eprj3_path.write_text(json.dumps(eprj3_payload, indent=2), encoding="utf-8", newline="\n")

    ecfg_lines = [
        _rec("DOCHEAD", "DOCHEAD", 2, {"docType": "SCH", "client": "rf_pilot", "uuid": sch_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 2, {"title": "Schematic1", "source": "", "board": board_uuid, "zIndex": None}),
    ]
    (sch_dir / "Schematic1.ecfg").write_text("\n".join(ecfg_lines) + "\n", encoding="utf-8", newline="\n")

    sym_2p = "1000000000000001"
    sym_mcu = "1000000000000002"
    sym_ldo = "1000000000000003"
    sym_rf = "1000000000000004"

    fp_0603 = "2000000000000001"
    fp_0402 = "2000000000000002"
    fp_mcu = "2000000000000003"
    fp_ldo = "2000000000000004"
    fp_sma = "2000000000000005"
    fp_0402_v = "2000000000000006"

    dev_mcu = "3000000000000001"
    dev_ldo = "3000000000000002"
    dev_cap = "3000000000000003"
    dev_res = "3000000000000004"
    dev_ind = "3000000000000005"
    dev_sma = "3000000000000006"
    dev_cap_0402 = "3000000000000007"
    dev_res_0402 = "3000000000000008"
    dev_cap_0402_v = "3000000000000009"

    sch_lines = [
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
        _rec("PIN", "mp7", 23, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 23, "display": True, "x": -40, "y": 40, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa13", 24, "mp7", "Pin Name", "RF_IN"),
        _pin_attr("mpa14", 25, "mp7", "Pin Number", "7"),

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

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ldo, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "AMS1117-3.3", "tags": ["线性稳压器"], "source": "", "images": [], "attributes": {"Symbol": sym_ldo, "Footprint": fp_ldo}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_res, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ind, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "IND_SMD", "tags": ["电感"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_sma, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SMA-KWE", "tags": ["连接器"], "source": "", "images": [], "attributes": {"Symbol": sym_rf, "Footprint": fp_sma}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap_0402, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD_0402", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap_0402_v, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD_0402_V", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402_v}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_res_0402, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD_0402", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0402}}),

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
    _add_sch_comp("sch_u1", dev_mcu, sym_mcu, "gge1", "U1", "ESP32-S3-WROOM-1-N8R8", 100, -100)
    _add_sch_wire("w_spi", 140, -60, 180, -60, "SPI_CS")
    _add_sch_wire("w_u1_v", 60, -80, 40, -80, "3V3")
    _add_sch_wire("w_u1_g", 60, -120, 40, -120, "GND")
    _add_sch_wire("w_u1_rf", 60, -60, 40, -60, "RF_CHIP")

    # U2 LDO (12V -> 3V3) at (300, -100)
    _add_sch_comp("sch_u2", dev_ldo, sym_ldo, "gge2", "U2", "AMS1117-3.3", 300, -100)
    _add_sch_wire("w_u2_in", 280, -100, 260, -100, "12V")
    _add_sch_wire("w_u2_out", 320, -100, 340, -100, "3V3")
    _add_sch_wire("w_u2_g", 300, -120, 300, -140, "GND")

    # C1 on 12V: overstressed 6.3V 10uF 0603
    _add_sch_comp(
        "sch_c1",
        dev_cap,
        sym_2p,
        "gge3",
        "C1",
        "10uF",
        240,
        -200,
        {"Voltage Rating": "6.3V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c1_a", 220, -200, 200, -200, "12V")
    _add_sch_wire("w_c1_b", 260, -200, 280, -200, "GND")

    # C2 on 12V: Extended 100nF 50V 0603 (Scenario A: auto_swap_basic -> C14663)
    _add_sch_comp(
        "sch_c2",
        dev_cap,
        sym_2p,
        "gge4",
        "C2",
        "100nF",
        340,
        -200,
        {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c2_a", 320, -200, 300, -200, "12V")
    _add_sch_wire("w_c2_b", 360, -200, 380, -200, "GND")

    # R1: Extended 10k 0402 (Scenario A: auto_swap_basic -> C25744)
    _add_sch_comp(
        "sch_r1",
        dev_res_0402,
        sym_2p,
        "gge5",
        "R1",
        "10kΩ",
        440,
        -200,
        {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_r1_a", 420, -200, 400, -200, "GND")
    _add_sch_wire("w_r1_b", 460, -200, 480, -200, "SPI_CS")

    # C3: RF / C0G 10pF 0402 (exempt -> MANUAL_REVIEW)
    _add_sch_comp(
        "sch_c3",
        dev_cap_0402_v,
        sym_2p,
        "gge6",
        "C3",
        "10pF",
        540,
        -200,
        {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c3_a", 520, -200, 500, -200, "RF_ANT")
    _add_sch_wire("w_c3_b", 560, -200, 580, -200, "GND")

    # C4: 0402 10uF 25V Extended (package change required -> MANUAL_REVIEW)
    _add_sch_comp(
        "sch_c4",
        dev_cap_0402,
        sym_2p,
        "gge7",
        "C4",
        "10uF",
        640,
        -200,
        {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_c4_a", 620, -200, 600, -200, "12V")
    _add_sch_wire("w_c4_b", 660, -200, 680, -200, "GND")

    # R2: DNP Extended resistor (must be skipped)
    _add_sch_comp(
        "sch_r2",
        dev_res_0402,
        sym_2p,
        "gge8",
        "R2",
        "DNP",
        740,
        -200,
        {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no"},
    )
    _add_sch_wire("w_r2_a", 720, -200, 700, -200, "SPI_CS")
    _add_sch_wire("w_r2_b", 760, -200, 780, -200, "GND")

    # J1 SMA + L1 (3.9nH RF inductor)
    _add_sch_comp("sch_j1", dev_sma, sym_rf, "gge9", "J1", "SMA-KWE", 720, -100)
    _add_sch_wire("w_j1_a", 700, -100, 680, -100, "RF_ANT")
    _add_sch_wire("w_j1_b", 740, -100, 760, -100, "GND")

    _add_sch_comp(
        "sch_l1",
        dev_ind,
        sym_2p,
        "gge10",
        "L1",
        "3.9nH",
        840,
        -100,
        {"Supplier Footprint": "0603", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part"},
    )
    _add_sch_wire("w_l1_a", 820, -100, 800, -100, "RF_CHIP")
    _add_sch_wire("w_l1_b", 860, -100, 880, -100, "RF_ANT")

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

    # Embed SYMBOL & DEVICE blocks in PCB1.epcb2 too so `ATTR(Device)` references resolve cleanly under format validate
    pcb_lines: list[str] = [ln for ln in sch_lines if '"docType":"SCH_PAGE"' not in ln and False]
    # Collect SYMBOL + DEVICE blocks from sch_lines (everything before DOCHEAD docType=SCH_PAGE)
    for ln in sch_lines:
        if '"docType":"SCH_PAGE"' in ln:
            break
        pcb_lines.append(ln)
    pcb_lines.extend(_make_2p_fp(fp_0603, "0603", 31.5, 31.5, 35.4))
    pcb_lines.extend(_make_2p_fp(fp_0402, "0402", 17.7, 19.7, 21.3))
    pcb_lines.extend(
        [
            *_fp_header(fp_0402_v, "0402_V"),
            _fp_pad("p1", 10, "1", 0, 17.7, 21.3, 19.7),
            _fp_pad("p2", 11, "2", 0, -17.7, 21.3, 19.7),
            _rec("NET", '["NET",""]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        ]
    )
    pcb_lines.extend(_make_2p_fp(fp_sma, "SMA-KWE", 50.0, 35.0, 35.0))
    pcb_lines.extend(
        [
            *_fp_header(fp_mcu, "ESP32-S3-WROOM-1"),
            _fp_pad("mp1", 10, "1", -60, 60, 20, 20),
            _fp_pad("mp2", 11, "2", -60, 20, 20, 20),
            _fp_pad("mp3", 12, "3", -60, -20, 20, 20),
            _fp_pad("mp4", 13, "4", -60, -60, 20, 20),
            _fp_pad("mp5", 14, "5", 60, 0, 24, 24),
            _fp_pad("mp6", 15, "6", 60, -60, 24, 24),
            _fp_pad("mp7", 16, "7", 60, 80, 20, 20),
            _rec("NET", '["NET",""]', 17, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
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

    pcb_lines.extend(
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": pcb_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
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
        ]
    )

    ptk = 20
    for net_n in ("GND", "12V", "3V3", "SPI_CS", "RF_ANT", "RF_CHIP"):
        pcb_lines.append(
            _rec(
                "NET",
                json.dumps(["NET", net_n], separators=(",", ":")),
                ptk,
                {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None},
            )
        )
        ptk += 1

    def _add_pcb_comp(
        cid: str,
        dev_u: str,
        fp_u: str,
        uid: str,
        des: str,
        val: str,
        x: float,
        y: float,
        pin_nets: dict[str, tuple[str, str]],
        extra: dict[str, str] | None = None,
    ) -> None:
        nonlocal ptk
        attrs = {"Reuse Block": "", "Group ID": "", "Designator": des, "Value": val, "Unique ID": uid, "Footprint": fp_u, "Device": dev_u}
        if extra:
            attrs.update(extra)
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
                {"partitionId": "", "groupId": 0, "layerId": 1, "x": x, "y": y, "angle": 0, "attrs": attrs, "locked": False, "zIndex": -1, "pinSwap": False, "pinSwapInfo": {}, "footprintPrimitives": True},
            )
        )
        ptk += 1
        for ak in ("Footprint", "Device", "Designator", "Value"):
            pcb_lines.append(_pcb_attr(f"{cid}_{ak}", ptk, cid, ak, attrs[ak]))
            ptk += 1

    # U1 at (260, 450): pad 1 (mp1) at (200, 510), pad 3 (mp3) at (200, 430), pad 5 (mp5) at (320, 480), pad 6 (mp6) at (320, 420), pad 7 (mp7) at (320, 510)
    _add_pcb_comp(
        "pcb_u1",
        dev_mcu,
        fp_mcu,
        "gge1",
        "U1",
        "ESP32-S3-WROOM-1-N8R8",
        260,
        450,
        {"1": ("mp1", "SPI_CS"), "5": ("mp5", "3V3"), "6": ("mp6", "GND"), "7": ("mp7", "RF_CHIP")},
        {"DeviceName": "ESP32-S3-WROOM-1-N8R8", "Channel ID": "$1sch_u1"},
    )
    _add_pcb_comp(
        "pcb_u2",
        dev_ldo,
        fp_ldo,
        "gge2",
        "U2",
        "AMS1117-3.3",
        500,
        200,
        {"1": ("lp1", "12V"), "2": ("lp2", "3V3"), "3": ("lp3", "GND")},
        {"DeviceName": "AMS1117-3.3", "Channel ID": "$1sch_u2"},
    )
    # C1 at (400, 260): pad 1 (12V) at (368.5, 260), pad 2 (GND) at (431.5, 260) — clear of via_12v_1 at (368.5, 200)
    _add_pcb_comp(
        "pcb_c1",
        dev_cap,
        fp_0603,
        "gge3",
        "C1",
        "10uF",
        400,
        260,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "6.3V", "Supplier Footprint": "0603", "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_c1"},
    )
    _add_pcb_comp(
        "pcb_c2",
        dev_cap,
        fp_0603,
        "gge4",
        "C2",
        "100nF",
        400,
        350,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "50V", "Supplier Footprint": "0603", "Supplier Part": "C990002", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_c2"},
    )
    _add_pcb_comp(
        "pcb_r1",
        dev_res_0402,
        fp_0402,
        "gge5",
        "R1",
        "10kΩ",
        120,
        510,
        {"1": ("p1", "GND"), "2": ("p2", "SPI_CS")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990003", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_r1"},
    )
    _add_pcb_comp(
        "pcb_c3",
        dev_cap_0402_v,
        fp_0402_v,
        "gge6",
        "C3",
        "10pF",
        960,
        512.3,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "GND")},
        {"Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C990004", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_c3"},
    )
    _add_pcb_comp(
        "pcb_c4",
        dev_cap_0402,
        fp_0402,
        "gge7",
        "C4",
        "10uF",
        700,
        650,
        {"1": ("p1", "12V"), "2": ("p2", "GND")},
        {"Voltage Rating": "25V", "Supplier Footprint": "0402", "Supplier Part": "C990005", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_c4"},
    )
    _add_pcb_comp(
        "pcb_r2",
        dev_res_0402,
        fp_0402,
        "gge8",
        "R2",
        "DNP",
        120,
        620,
        {"1": ("p1", "SPI_CS"), "2": ("p2", "GND")},
        {"Supplier Footprint": "0402", "Supplier Part": "C990006", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no", "Channel ID": "$1sch_r2"},
    )
    _add_pcb_comp(
        "pcb_j1",
        dev_sma,
        fp_sma,
        "gge9",
        "J1",
        "SMA-KWE",
        1250,
        530,
        {"1": ("p1", "RF_ANT"), "2": ("p2", "GND")},
        {"DeviceName": "SMA-KWE", "Channel ID": "$1sch_j1"},
    )
    _add_pcb_comp(
        "pcb_l1",
        dev_ind,
        fp_0603,
        "gge10",
        "L1",
        "3.9nH",
        900,
        530,
        {"1": ("p1", "RF_CHIP"), "2": ("p2", "RF_ANT")},
        {"Supplier Footprint": "0603", "Supplier Part": "C990007", "JLCPCB Part Class": "Extended Part", "Channel ID": "$1sch_l1"},
    )

    # Clean collision-free initial copper routing across all existing fixture nets:
    # SPI_CS: U1.1(200,510) -> R1.2(137.7,510) -> (137.7,560) -> (102.3,560) -> R2.1(102.3,620)
    pcb_lines.append(_rec("LINE", "tr_spi_1", ptk, {"partitionId": "", "groupId": 0, "netName": "SPI_CS", "layerId": 1, "startX": 200, "startY": 510, "endX": 137.7, "endY": 510, "width": 8, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_spi_r2a", ptk, {"partitionId": "", "groupId": 0, "netName": "SPI_CS", "layerId": 1, "startX": 137.7, "startY": 510, "endX": 137.7, "endY": 560, "width": 8, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_spi_r2b", ptk, {"partitionId": "", "groupId": 0, "netName": "SPI_CS", "layerId": 1, "startX": 137.7, "startY": 560, "endX": 102.3, "endY": 560, "width": 8, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_spi_r2c", ptk, {"partitionId": "", "groupId": 0, "netName": "SPI_CS", "layerId": 1, "startX": 102.3, "startY": 560, "endX": 102.3, "endY": 620, "width": 8, "locked": False, "zIndex": -1}))
    ptk += 1
    # 12V: C2.1(368.5,350) -> C1.1(368.5,260) -> via_12v_1(368.5,200) -> U2.1(460,200); plus C4.1(682.3,650) -> via_12v_2(640,650) onto pour_12v_bot
    pcb_lines.append(_rec("LINE", "tr_12v_c2", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 1, "startX": 368.5, "startY": 350, "endX": 368.5, "endY": 260, "width": 16, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_12v_c1", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 1, "startX": 368.5, "startY": 260, "endX": 368.5, "endY": 200, "width": 6, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_12v_skinny", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 1, "startX": 368.5, "startY": 200, "endX": 460, "endY": 200, "width": 6, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_12v_c4", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 1, "startX": 682.3, "startY": 650, "endX": 640, "endY": 650, "width": 16, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("VIA", "via_12v_1", ptk, {"partitionId": "", "groupId": 0, "locked": False, "zIndex": 1, "netName": "12V", "ruleName": "default", "centerX": 368.5, "centerY": 200, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL", "topSolderExpansion": None, "bottomSolderExpansion": None, "unusedInnerLayers": []}))
    ptk += 1
    pcb_lines.append(_rec("VIA", "via_12v_2", ptk, {"partitionId": "", "groupId": 0, "locked": False, "zIndex": 1, "netName": "12V", "ruleName": "default", "centerX": 640, "centerY": 650, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL", "topSolderExpansion": None, "bottomSolderExpansion": None, "unusedInnerLayers": []}))
    ptk += 1
    # 3V3: U2.2(540,200) -> (540,450) -> U1.5(320,450) (cleanly below RF line at y=530)
    pcb_lines.append(_rec("LINE", "tr_3v3_a", ptk, {"partitionId": "", "groupId": 0, "netName": "3V3", "layerId": 1, "startX": 540, "startY": 200, "endX": 540, "endY": 450, "width": 20, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_3v3", ptk, {"partitionId": "", "groupId": 0, "netName": "3V3", "layerId": 1, "startX": 540, "startY": 450, "endX": 320, "endY": 450, "width": 20, "locked": False, "zIndex": -1}))
    ptk += 1
    # Straight collinear RF feed at y=530: U1.7(320,530) -> L1.1(868.5,530) [RF_CHIP]; L1.2(931.5,530) -> C3.1(960,530) -> J1.1(1200,530) [RF_ANT]
    pcb_lines.append(_rec("LINE", "tr_rf_chip", ptk, {"partitionId": "", "groupId": 0, "netName": "RF_CHIP", "layerId": 1, "startX": 320, "startY": 530, "endX": 868.5, "endY": 530, "width": 12, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("LINE", "tr_rf_1", ptk, {"partitionId": "", "groupId": 0, "netName": "RF_ANT", "layerId": 1, "startX": 931.5, "startY": 530, "endX": 1200, "endY": 530, "width": 12, "locked": False, "zIndex": -1}))
    ptk += 1
    # GND vias onto pour_gnd_l15 (Layer 15) for every GND island
    gnd_via_spots = [
        ("via_gnd_1", 431.5, 310, 431.5, 260),   # C1.2 & C2.2
        ("via_gnd_u2", 500, 120, 500, 160),      # U2.3
        ("via_gnd_u1", 320, 350, 320, 390),      # U1.6
        ("via_gnd_r1", 65, 510, 102.3, 510),     # R1.1
        ("via_gnd_r2", 180, 620, 137.7, 620),    # R2.2
        ("via_gnd_c4", 755, 650, 717.7, 650),    # C4.2
        ("via_gnd_c3", 960, 455, 960, 494.6),    # C3.2
        ("via_gnd_j1", 1340, 530, 1300, 530),    # J1.2
    ]
    pcb_lines.append(_rec("LINE", "tr_gnd_c1c2", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1, "startX": 431.5, "startY": 260, "endX": 431.5, "endY": 350, "width": 12, "locked": False, "zIndex": -1}))
    ptk += 1
    for vid, vx, vy, px, py in gnd_via_spots:
        pcb_lines.append(_rec("VIA", vid, ptk, {"partitionId": "", "groupId": 0, "locked": False, "zIndex": 1, "netName": "GND", "ruleName": "default", "centerX": vx, "centerY": vy, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "SUTURE", "topSolderExpansion": None, "bottomSolderExpansion": None, "unusedInnerLayers": []}))
        ptk += 1
        pcb_lines.append(_rec("LINE", f"tr_{vid}", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1, "startX": px, "startY": py, "endX": vx, "endY": vy, "width": 12, "locked": False, "zIndex": -1}))
        ptk += 1
    pcb_lines.append(_rec("POUR", "pour_gnd_l15", ptk, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND_L15", "order": 0, "path": [[20, 20, "L", 1380, 20, 1380, 880, 20, 880, 20, 20]], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("REGION", "ko_rf", ptk, {"partitionId": "", "groupId": 0, "locked": False, "layerId": 2, "width": 1, "regionType": "PROHIBIT", "prohibitType": ["TRACK", "COPPER", "PLANE"], "path": [[1100, 650, "L", 1350, 650, 1350, 850, 1100, 850, 1100, 650]], "name": "ANT_KO"}))
    ptk += 1
    pcb_lines.append(_rec("POUR", "pour_12v_bot", ptk, {"partitionId": "", "groupId": 0, "netName": "12V", "layerId": 2, "width": 1, "name": "PWR_12V", "order": 1, "path": [[-20, -20, "L", 1450, -20, 1450, 800, -20, 800, -20, -20]], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
    ptk += 1
    pcb_lines.append(_rec("POURED", '["POURED","pour_12v_bot"]', ptk, {"targetId": "pour_12v_bot", "pourFill": [{"strokeWidth": 0, "fill": True, "path": [[-20, -20, "L", 1450, -20, 1450, 800, -20, 800, -20, -20]]}]}))

    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3_path


def _find_gui_session(sessions: list[dict[str, Any]], explicit_sid: str | None = None) -> dict[str, Any] | None:
    alive = [s for s in sessions if s.get("status") == "alive"]
    if explicit_sid:
        return next((s for s in alive if str(s.get("sessionId")) == str(explicit_sid)), None)
    user_gui = [s for s in alive if not s.get("headless") or s.get("origin") == "user"]
    return user_gui[0] if user_gui else None


def _build_stm32_swap_verification_board(
    proj_dir: Path,
    *,
    package_name: str = "LQFP-48",
    spi_len_mil: float = 2400.0,
    include_sch: bool = False,
    include_5v_sensor: bool = True,
    include_status_on_pin22: bool = False,
    include_narrow_channel_next_to_spi: bool = False,
) -> Path:
    """Create an isolated 4-layer 48-pin STM32F103C8T6 SCH+PCB board for same-package MCU swap verification."""
    if proj_dir.exists():
        shutil.rmtree(proj_dir)
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    if include_sch:
        (proj_dir / "sch").mkdir(parents=True, exist_ok=True)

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

    sym_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"SYMBOL","uuid":"sym_mcu","client":"test"}|',
        _rec("PART", "pid1", 1, {"BBOX": [-60, -70, 60, 70], "title": ""}),
    ]
    tk = 2
    for pnum, pname, sx, sy, rot in pin_defs:
        pid = f"mp_{pnum}"
        sym_lines.append(_rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": sx, "y": sy, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}))
        sym_lines.append(_rec("ATTR", f"mpa1_{pnum}", tk + 1, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        sym_lines.append(_rec("ATTR", f"mpa2_{pnum}", tk + 2, {"parentId": pid, "key": "Pin Name", "value": pname}))
        tk += 3

    def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 12.0, h: float = 12.0) -> dict[str, Any]:
        return {
            "netName": net,
            "layerId": layer,
            "num": num,
            "centerX": cx,
            "centerY": cy,
            "padAngle": 0,
            "defaultPad": {"padType": "RECT", "width": w, "height": h},
        }

    fp_pad_coords: dict[str, tuple[float, float]] = {}
    fp_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"FOOTPRINT","uuid":"fp_mcu48","client":"test"}|',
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
        fp_lines.append(_rec("PAD", f"mp{pnum}", 200 + idx, _pad_dict("", 1, pnum, fx, fy)))

    fp_lines.extend(
        [
            '{"type":"DOCHEAD","version":"3.0"}||{"docType":"FOOTPRINT","uuid":"fp_0603","client":"test"}|',
            _rec("PAD", "cp1", 301, _pad_dict("", 1, "1", -28.0, 0.0, w=20.0, h=20.0)),
            _rec("PAD", "cp2", 302, _pad_dict("", 1, "2", 28.0, 0.0, w=20.0, h=20.0)),
            '{"type":"DOCHEAD","version":"3.0"}||{"docType":"DEVICE","uuid":"dev_mcu","client":"test"}|',
            _rec(
                "META",
                "META",
                400,
                {
                    "title": "STM32F103C8T6",
                    "tags": ["微控制器", "MCU"],
                    "attributes": {"Symbol": "sym_mcu", "Footprint": "fp_mcu48", "Supplier Footprint": package_name},
                },
            ),
        ]
    )

    board_max_x = max(4200.0, 1200.0 + spi_len_mil)
    pcb_lines = [
        *([] if include_sch else sym_lines),
        *fp_lines,
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"PCB","uuid":"pcb_swap","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerId": 16, "layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "SIGNAL", "layerName": "Bottom", "use": True}),
        _rec("LINE", "bo1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": board_max_x, "endY": 0, "width": 6}),
        _rec("LINE", "bo2", 6, {"netName": "", "layerId": 11, "startX": board_max_x, "startY": 0, "endX": board_max_x, "endY": 2000, "width": 6}),
        _rec("LINE", "bo3", 7, {"netName": "", "layerId": 11, "startX": board_max_x, "startY": 2000, "endX": 0, "endY": 2000, "width": 6}),
        _rec("LINE", "bo4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 2000, "endX": 0, "endY": 0, "width": 6}),
        _rec(
            "POUR",
            "pour_l2_gnd",
            9,
            {
                "netName": "GND",
                "layerId": 15,
                "name": "GND_L2",
                "order": 0,
                "path": [[20, 20, "L", board_max_x - 20, 20, board_max_x - 20, 1980, 20, 1980, 20, 20]],
            },
        ),
        _rec(
            "COMPONENT",
            "c_u1",
            20,
            {
                "layerId": 1,
                "x": 600,
                "y": 900,
                "angle": 0,
                "attrs": {
                    "Designator": "U1",
                    "Device": "dev_mcu",
                    "Footprint": "fp_mcu48",
                    "Supplier Footprint": package_name,
                    "Value": "STM32F103C8T6",
                    "Unique ID": "gge_u1",
                },
            },
        ),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","mp5"]', 21, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","15","mp15"]', 23, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","23","mp23"]', 25, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","24","mp24"]', 26, {"padNet": "+3V3"}),
        _rec(
            "COMPONENT",
            "c_cx1",
            35,
            {
                "layerId": 1,
                "x": 300,
                "y": 1150,
                "angle": 0,
                "attrs": {"Designator": "C10", "Footprint": "fp_0603", "Value": "33pF", "Unique ID": "gge_c10"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","c_cx1","1","cp1"]', 36, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_cx1","2","cp2"]', 37, {"padNet": "GND"}),
        _rec(
            "LINE",
            "ln_spi",
            40,
            {
                "netName": "SPI_SCK",
                "layerId": 1,
                "startX": 820,
                "startY": 1200,
                "endX": 820 + spi_len_mil,
                "endY": 1200,
                "width": 6.0,
            },
        ),
        _rec("VIA", "v_spi", 41, {"netName": "SPI_SCK", "centerX": 820 + spi_len_mil, "centerY": 1200, "holeDiameter": 12, "viaDiameter": 24}),
        _rec(
            "LINE",
            "ln_3v3",
            42,
            {"netName": "+3V3", "layerId": 1, "startX": 200, "startY": 400, "endX": 700, "endY": 400, "width": 10.0},
        ),
        _rec(
            "VIA",
            "v_gnd_ref",
            43,
            {"netName": "GND", "centerX": fp_pad_coords["23"][0], "centerY": fp_pad_coords["23"][1] - 40, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"},
        ),
        _rec(
            "LINE",
            "ln_gnd_ref",
            44,
            {"netName": "GND", "layerId": 1, "startX": fp_pad_coords["23"][0], "startY": fp_pad_coords["23"][1], "endX": fp_pad_coords["23"][0], "endY": fp_pad_coords["23"][1] - 40, "width": 12.0},
        ),
    ]
    if include_5v_sensor:
        p14x, p14y = fp_pad_coords["14"]
        pcb_lines.extend([
            _rec("PAD_NET", '["PAD_NET","c_u1","14","mp14"]', 22, {"padNet": "SENSOR_5V_INT"}),
            _rec(
                "COMPONENT",
                "c_rpu",
                30,
                {
                    "layerId": 1,
                    "x": p14x - 20,
                    "y": p14y - 120,
                    "angle": 0,
                    "attrs": {"Designator": "R1", "Footprint": "fp_0603", "Value": "4.7kΩ", "Unique ID": "gge_r1"},
                },
            ),
            _rec("PAD_NET", '["PAD_NET","c_rpu","1","cp1"]', 31, {"padNet": "+5V"}),
            _rec("PAD_NET", '["PAD_NET","c_rpu","2","cp2"]', 32, {"padNet": "SENSOR_5V_INT"}),
            _rec("LINE", "ln_5v", 45, {"netName": "SENSOR_5V_INT", "layerId": 1, "startX": p14x, "startY": p14y, "endX": p14x + 8, "endY": p14y - 120, "width": 8.0}),
        ])
    if include_status_on_pin22:
        p22x, p22y = fp_pad_coords["22"]
        pcb_lines.extend([
            _rec("PAD_NET", '["PAD_NET","c_u1","22","mp22"]', 24, {"padNet": "STATUS_SIG"}),
            _rec(
                "COMPONENT",
                "c_rstat",
                50,
                {
                    "layerId": 1,
                    "x": p22x + 120,
                    "y": p22y - 140,
                    "angle": 0,
                    "attrs": {"Designator": "R2", "Footprint": "fp_0603", "Value": "1kΩ", "Unique ID": "gge_r2"},
                },
            ),
            _rec("PAD_NET", '["PAD_NET","c_rstat","1","cp1"]', 51, {"padNet": "STATUS_SIG"}),
            _rec("PAD_NET", '["PAD_NET","c_rstat","2","cp2"]', 52, {"padNet": "GND"}),
            _rec("LINE", "ln_stat", 53, {"netName": "STATUS_SIG", "layerId": 1, "startX": p22x, "startY": p22y, "endX": p22x + 92, "endY": p22y - 140, "width": 8.0}),
        ])
    if include_narrow_channel_next_to_spi:
        pcb_lines.append(
            _rec("LINE", "ln_aux_guard", 60, {"netName": "AUX_BUS", "layerId": 1, "startX": 820, "startY": 1215.5, "endX": 820 + spi_len_mil, "endY": 1215.5, "width": 6.0})
        )
    pcb_p = proj_dir / "pcb" / "PCB1.epcb2"
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    if include_sch:
        sch_lines = [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "test", "uuid": "sym_2p", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
            _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
            _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
            _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
            _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
            _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
            _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
            _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
            _pin_attr("pa4", 9, "e2", "Pin Number", "2"),

            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "test", "uuid": "sym_mcu", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "STM32F103C8T6", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
            _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
            _rec("PART", "pid1", 3, {"BBOX": [-60, -70, 60, 70], "title": ""}),
        ]
        stk = 4
        for pnum, pname, sx, sy, rot in pin_defs:
            pid = f"mp_{pnum}"
            sch_lines.append(_rec("PIN", pid, stk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": stk, "display": True, "x": sx, "y": sy, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}))
            sch_lines.append(_pin_attr(f"mpa1_{pnum}", stk + 1, pid, "Pin Name", pname))
            sch_lines.append(_pin_attr(f"mpa2_{pnum}", stk + 2, pid, "Pin Number", pnum))
            stk += 3
        sch_lines.extend([
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "test", "uuid": "dev_mcu", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "STM32F103C8T6", "tags": ["MCU"], "source": "", "images": [], "attributes": {"Symbol": "sym_mcu", "Footprint": "fp_mcu48", "Supplier Footprint": package_name}}),
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "test", "uuid": "dev_cap", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": "sym_2p", "Footprint": "fp_0603"}}),
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "test", "uuid": "dev_res", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": "sym_2p", "Footprint": "fp_0603"}}),

            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "test", "uuid": "sch_swap_1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
            _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
            _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
            _rec("COMPONENT", "sch_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
            _sch_attr("su1_s", 11, "sch_u1", "Symbol", "sym_mcu"),
            _sch_attr("su1_d", 12, "sch_u1", "Device", "dev_mcu"),
            _sch_attr("su1_u", 13, "sch_u1", "Unique ID", "gge_u1"),
            _sch_attr("su1_des", 14, "sch_u1", "Designator", "U1", vis=True),
            _sch_attr("su1_val", 15, "sch_u1", "Value", "STM32F103C8T6", vis=True),
            _rec("COMPONENT", "sc_cx1", 20, {"partId": "pid1", "x": 300, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
            _sch_attr("scx_s", 21, "sc_cx1", "Symbol", "sym_2p"),
            _sch_attr("scx_d", 22, "sc_cx1", "Device", "dev_cap"),
            _sch_attr("scx_u", 23, "sc_cx1", "Unique ID", "gge_c10"),
            _sch_attr("scx_des", 24, "sc_cx1", "Designator", "C10", vis=True),
            _sch_attr("scx_val", 25, "sc_cx1", "Value", "33pF", vis=True),
        ])
        p14_wx, p14_wy = 100 + pin_defs[13][2], -100 + pin_defs[13][3]
        p22_wx, p22_wy = 100 + pin_defs[21][2], -100 + pin_defs[21][3]
        if include_5v_sensor:
            sch_lines.extend([
                _rec("WIRE", "w_5v", 30, {"zIndex": 5}),
                _rec("LINE", "l_5v", 31, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": p14_wx, "startY": p14_wy, "endX": p14_wx, "endY": p14_wy - 20, "lineGroup": "w_5v"}),
                _sch_attr("a_5v", 32, "w_5v", "NET", "SENSOR_5V_INT", vis=True),
                _rec("COMPONENT", "sc_rpu", 35, {"partId": "pid1", "x": 300, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
                _sch_attr("srp_s", 36, "sc_rpu", "Symbol", "sym_2p"),
                _sch_attr("srp_d", 37, "sc_rpu", "Device", "dev_res"),
                _sch_attr("srp_u", 38, "sc_rpu", "Unique ID", "gge_r1"),
                _sch_attr("srp_des", 39, "sc_rpu", "Designator", "R1", vis=True),
                _sch_attr("srp_val", 40, "sc_rpu", "Value", "4.7kΩ", vis=True),
            ])
        if include_status_on_pin22:
            sch_lines.extend([
                _rec("WIRE", "w_stat", 45, {"zIndex": 5}),
                _rec("LINE", "l_stat", 46, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": p22_wx, "startY": p22_wy, "endX": p22_wx, "endY": p22_wy - 20, "lineGroup": "w_stat"}),
                _sch_attr("a_stat", 47, "w_stat", "NET", "STATUS_SIG", vis=True),
                _rec("COMPONENT", "sc_rstat", 50, {"partId": "pid1", "x": 420, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
                _sch_attr("srs_s", 51, "sc_rstat", "Symbol", "sym_2p"),
                _sch_attr("srs_d", 52, "sc_rstat", "Device", "dev_res"),
                _sch_attr("srs_u", 53, "sc_rstat", "Unique ID", "gge_r2"),
                _sch_attr("srs_des", 54, "sc_rstat", "Designator", "R2", vis=True),
                _sch_attr("srs_val", 55, "sc_rstat", "Value", "1kΩ", vis=True),
            ])
        (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    return proj_dir


def run_verification(
    out_dir: Path,
    *,
    gui_session_id: str | None = None,
    skip_gui_inspect: bool = False,
) -> dict[str, Any]:
    exe = detect_lceda_executable()
    if exe is None:
        raise RuntimeError("EasyEDA Pro (lceda-pro v4.1.70+) executable not detected on host.")

    repo_root = Path(__file__).resolve().parents[1]
    ref_case_dir = repo_root / "cases" / "full_board_reshape_4layer"
    if not ref_case_dir.is_dir():
        raise RuntimeError(f"Reference case directory not found: {ref_case_dir}")

    out_dir.mkdir(parents=True, exist_ok=True)
    cli = LcedaCli(exe)
    ts_utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    # -----------------------------------------------------------------------
    # Step 1: Strictly read-only inspection of any running GUI session (e.g. Lab1)
    # -----------------------------------------------------------------------
    sessions = cli.list_sessions()
    gui_sess = None if skip_gui_inspect else _find_gui_session(sessions, gui_session_id)
    step1_record: dict[str, Any] = {
        "skipped": skip_gui_inspect,
        "non_destructive_read_only": True,
        "gui_session_found": gui_sess is not None,
    }
    if gui_sess is not None:
        gsid = str(gui_sess["sessionId"])
        gui_out = out_dir / "step1_active_gui_readonly"
        gui_out.mkdir(parents=True, exist_ok=True)
        snap = cli.export_active_pcb_snapshot(gui_out, session_id=gsid)
        snap_doc = parse_epcb2(snap.snapshot_path)
        pf_rep = run_preflight_audit(snap_doc)
        rf_chains = discover_rf_chains(snap_doc, max_hops=6)
        snap_dict = snap.to_dict()
        drc = snap_dict.get("native_drc") or {}
        step1_record.update(
            {
                "session_id": gsid,
                "window_title": gui_sess.get("title") or snap.window_title,
                "project_name": snap.project_name,
                "pcb_name": snap.pcb_name,
                "pcb_uuid": snap.pcb_uuid,
                "snapshot_path": snap.snapshot_path,
                "has_embedded_libraries": snap.has_embedded_libraries,
                "available": True,
                "preflight_total_findings": len(pf_rep.findings),
                "preflight_confirmed_critical": pf_rep.confirmed_critical_count,
                "rf_chains_count": len(rf_chains.get("chains") or []),
                "native_drc": drc,
            }
        )
    else:
        step1_record["note"] = "No open non-headless GUI session found (or skipped via --skip-gui-inspect)."

    # -----------------------------------------------------------------------
    # Step 2: Isolated `cases/full_board_reshape_4layer/` live closed-loop verification
    # -----------------------------------------------------------------------
    tmp_root = Path(r"C:\Users\Lenovo\.gemini\antigravity\scratch\teamwork_tmp\verify_live_tmp")
    if tmp_root.exists():
        shutil.rmtree(tmp_root, ignore_errors=True)
    tmp_root.mkdir(parents=True, exist_ok=True)
    work_proj_dir = tmp_root / "work_project"
    shutil.copytree(ref_case_dir, work_proj_dir)
    eprj3_path = work_proj_dir / "full_board_reshape_4layer.eprj3"

    step2_out = out_dir / "step2_full_board_reshape"
    step2_out.mkdir(parents=True, exist_ok=True)

    step2_record: dict[str, Any] = {
        "source_reference_case": str(ref_case_dir),
        "isolated_work_dir": str(work_proj_dir),
    }
    checks: dict[str, bool] = {}

    try:
        src_pcb_fv = cli.format_validate(work_proj_dir / "pcb" / "PCB1.epcb2")
        src_sch_fv = cli.format_validate(work_proj_dir / "sch" / "Schematic1" / "P1.esch2")
        if not src_pcb_fv.ok or not src_sch_fv.ok:
            raise RuntimeError(
                f"Source full_board_reshape_4layer failed format validate: pcb_err={src_pcb_fv.error_count}, sch_err={src_sch_fv.error_count}"
            )
        step2_record["source_format_validate"] = {
            "pcb_errors": src_pcb_fv.error_count,
            "sch_errors": src_sch_fv.error_count,
        }

        verify_sid = cli.open_project(eprj3_path, headless=True)
        step2_record["verify_session_id"] = verify_sid
        try:
            # 2a. Strictly read-only plan generation bound to verify_sid
            fp_before = compute_source_fingerprint(work_proj_dir)
            plan = plan_board_reshape(
                work_proj_dir,
                output_dir=step2_out,
                live_session_id=verify_sid,
            )
            fp_after_plan = compute_source_fingerprint(work_proj_dir)
            if fp_before != fp_after_plan:
                raise AssertionError("plan_board_reshape mutated source project files!")

            # 2b. Verify strict `confirmed=False` gate blocks mutation
            gate_dir = tmp_root / "gate_check_unconfirmed"
            gate_res = execute_board_reshape(
                work_proj_dir,
                gate_dir,
                plan_dict=plan,
                confirmed=False,
                apply_to_live_easyeda=True,
                live_session_id=verify_sid,
            )
            if gate_res.get("status") != "CONFIRMATION_REQUIRED" or gate_res.get("executed") is not False:
                raise AssertionError(f"Confirmation gate failed: {gate_res}")
            if gate_dir.exists() or (gate_dir / "patched_project").exists():
                raise AssertionError("gate_dir/patched_project created despite confirmed=False!")

            # 2c. Approve all automatable items (RF + Power + Auto-Cap + Cost-Down + GPIO Remap)
            auto_ids = [it["item_id"] for it in plan["items"] if it.get("automatable")]
            exec_res = execute_board_reshape(
                work_proj_dir,
                step2_out,
                plan_dict=plan,
                confirmed=True,
                approved_item_ids=auto_ids,
                expected_plan_hash=plan["plan_hash"],
                validate_erc_drc=True,
                apply_to_live_easyeda=True,
                live_session_id=verify_sid,
            )
            if exec_res.get("status") != "EXECUTED" or exec_res.get("executed") is not True:
                raise AssertionError(f"Confirmed execute_board_reshape failed: {exec_res}")

            # 2d. Verify offline 3-way patched SCH + PCB + BOM + auto-connect passives + GPIO remap
            patched_pcb = parse_epcb2(exec_res["patched_epcb2"])
            patched_sch = parse_esch2(exec_res["patched_schematic_files"][0])

            c1_pcb = next(c for c in patched_pcb.components.values() if c.designator == "C1")
            c1_sch = patched_sch.get_component("C1")
            r1_pcb = next(c for c in patched_pcb.components.values() if c.designator == "R1")
            r1_sch = patched_sch.get_component("R1")
            assert c1_sch is not None and c1_pcb.attrs.get("Supplier Part") == c1_sch.attrs.get("Supplier Part")
            assert "25V" in str(c1_pcb.attrs.get("Voltage Rating", ""))
            assert r1_sch is not None and r1_pcb.attrs.get("Supplier Part") == "C25744"
            assert r1_sch.attrs.get("Supplier Part") == "C25744"

            u1_sch_nets = patched_sch.get_component_pin_nets("U1")
            assert u1_sch_nets.get("1", "") == ""
            assert u1_sch_nets.get("3") == "SPI_CS"
            assert patched_pcb.component_pin_nets["pcb_u1"].get("1", "") == ""
            assert patched_pcb.component_pin_nets["pcb_u1"].get("3") == "SPI_CS"

            added_passives = [
                it for it in exec_res["executed_items"] if it.get("execution_mode") == "sch_primitive_patch"
            ]
            assert len(added_passives) >= 1, "Expected added decoupling/bulk capacitors"
            assert all(it.get("auto_lines_count", 0) > 0 for it in added_passives)
            assert all(it.get("auto_vias_count", 0) > 0 for it in added_passives)
            assert all(it.get("fully_connected") is True for it in added_passives)

            pins_h_txt = Path(exec_res["board_pins_h_path"]).read_text(encoding="utf-8")
            assert "#define PIN_SPI_CS" in pins_h_txt

            with Path(exec_res["bom_jlcpcb_smt"]["bom_csv_path"]).open("r", encoding="utf-8-sig") as f:
                bom_rows = list(csv.DictReader(f))
            bom_des = {d.strip() for row in bom_rows for d in row["Designator"].split(",") if d.strip()}
            assert "R2" not in bom_des  # DNP skipped
            assert "C1" in bom_des and "C2" in bom_des and "R1" in bom_des

            # 2e. Verify format validate, native ERC, repour, native DRC, live placement & Connection Error == 0
            fmt_val = exec_res.get("format_validation") or {}
            native_erc = exec_res.get("native_erc") or {}
            native_drc = exec_res.get("native_drc") or {}
            live_sync = exec_res.get("live_easyeda_sync") or {}

            sch_fmt_ok = all(
                v.get("ok") and v.get("error_count") == 0
                for v in (fmt_val.get("schematic_files") or {}).values()
            )
            assert fmt_val.get("available") is True and fmt_val.get("all_ok") is True, f"Format validate failed: {fmt_val}"
            assert fmt_val.get("pcb_error_count") == 0 and sch_fmt_ok

            assert native_erc.get("ran") is True and native_erc.get("passed") is True, f"Native ERC failed: {native_erc}"
            assert native_erc.get("error_count") == 0

            ndrc_conn_err = int((native_drc.get("by_category") or {}).get("Connection Error", 0))
            assert native_drc.get("ran") is True and native_drc.get("passed") is True, f"Native DRC failed: {native_drc}"
            assert native_drc.get("clearance_error_count") == 0
            assert ndrc_conn_err == 0, f"Offline patched DRC Connection Error != 0: {native_drc}"
            assert native_drc.get("total_leaf_errors") == 0

            assert live_sync.get("ok") is True, f"Live EasyEDA sync failed: {live_sync}"
            assert live_sync.get("has_dmt_board_link") is True
            sch_ops = live_sync.get("schematic_ops") or {}
            pcb_ops = live_sync.get("pcb_canvas_ops") or {}
            pour_ops = live_sync.get("pcb_pour_sync_ops") or {}
            final_pcb_op = pour_ops if pour_ops else pcb_ops
            assert sch_ops.get("saved") is True
            assert sch_ops.get("imported_to_pcb") is True
            placed_comps = sch_ops.get("placed_pcb_components") or []
            assert len(placed_comps) == len(added_passives), f"Expected placed_pcb_components={len(added_passives)}, got {placed_comps}"
            assert all(
                p.get("x") is not None and p.get("y") is not None and p.get("pad1_xy") and p.get("pad2_xy")
                for p in placed_comps
            ), f"Incomplete exact PCB placement / pad verification: {placed_comps}"
            assert (pcb_ops.get("applied_counts") or {}).get("created_lines", 0) > 0
            assert (pcb_ops.get("applied_counts") or {}).get("created_vias", 0) > 0
            assert final_pcb_op.get("repour_executed") is True
            assert final_pcb_op.get("saved") is True

            live_erc = live_sync.get("native_erc") or {}
            live_drc = live_sync.get("native_drc") or {}
            ldrc_conn_err = int((live_drc.get("by_category") or {}).get("Connection Error", 0))
            assert live_erc.get("ran") is True and live_erc.get("passed") is True and live_erc.get("error_count") == 0
            assert live_drc.get("ran") is True and live_drc.get("passed") is True, f"Live DRC failed: {live_drc}"
            assert live_drc.get("clearance_error_count") == 0
            assert ldrc_conn_err == 0, f"Live DRC Connection Error != 0: {live_drc}"
            assert live_drc.get("total_leaf_errors") == 0

            checks = {
                "confirmation_gate_passed": gate_res.get("status") == "CONFIRMATION_REQUIRED" and gate_res.get("executed") is False,
                "format_validate_passed": bool(fmt_val.get("all_ok")) and fmt_val.get("pcb_error_count") == 0 and sch_fmt_ok,
                "native_erc_passed": bool(native_erc.get("ran")) and bool(native_erc.get("passed")) and native_erc.get("error_count") == 0,
                "native_drc_clearance_passed": bool(native_drc.get("ran")) and native_drc.get("clearance_error_count") == 0,
                "native_drc_connection_zero": ndrc_conn_err == 0 and native_drc.get("total_leaf_errors") == 0,
                "live_exact_pcb_placement_verified": len(placed_comps) == len(added_passives)
                and all(bool(p.get("pad1_xy")) and bool(p.get("pad2_xy")) for p in placed_comps),
                "live_erc_passed": bool(live_erc.get("ran")) and bool(live_erc.get("passed")) and live_erc.get("error_count") == 0,
                "live_drc_clearance_passed": bool(live_drc.get("ran")) and live_drc.get("clearance_error_count") == 0,
                "live_drc_connection_zero": ldrc_conn_err == 0 and live_drc.get("total_leaf_errors") == 0,
            }

            expected_files = [
                step2_out / "reshape_plan.json",
                step2_out / "reshape_plan.md",
                step2_out / "report_reshape_plan.html",
                step2_out / "reshape_result.json",
                step2_out / "report_reshape_result.html",
                step2_out / "bom_jlcpcb_smt.csv",
                step2_out / "board_pins.h",
                step2_out / "ECO.md",
                step2_out / "report.html",
            ]
            missing = [str(p) for p in expected_files if not p.is_file()]
            if missing:
                raise AssertionError(f"Missing expected output artifacts: {missing}")

            step2_record.update(
                {
                    "plan_id": plan["plan_id"],
                    "plan_hash": plan["plan_hash"],
                    "source_fingerprint": plan["source_fingerprint"],
                    "tier_counts": plan["tier_counts"],
                    "confirmation_gate_blocked_status": gate_res["status"],
                    "executed_count": exec_res["executed_count"],
                    "executed_item_ids": exec_res["executed_item_ids"],
                    "before_findings_count": exec_res["before_findings_count"],
                    "after_findings_count": exec_res["after_findings_count"],
                    "before_critical_count": exec_res["before_critical_count"],
                    "after_critical_count": exec_res["after_critical_count"],
                    "added_passives": added_passives,
                    "placed_pcb_components": placed_comps,
                    "checks": checks,
                    "format_validation": fmt_val,
                    "native_erc": native_erc,
                    "native_drc": native_drc,
                    "live_easyeda_sync": live_sync,
                    "artifacts": {
                        "reshape_plan_json": str(step2_out / "reshape_plan.json"),
                        "reshape_plan_md": str(step2_out / "reshape_plan.md"),
                        "report_reshape_plan_html": str(step2_out / "report_reshape_plan.html"),
                        "reshape_result_json": str(step2_out / "reshape_result.json"),
                        "report_reshape_result_html": str(step2_out / "report_reshape_result.html"),
                        "bom_jlcpcb_smt_csv": str(step2_out / "bom_jlcpcb_smt.csv"),
                        "board_pins_h": str(step2_out / "board_pins.h"),
                        "eco_md": str(step2_out / "ECO.md"),
                        "preflight_report_html": str(step2_out / "report.html"),
                        "patched_epcb2": exec_res["patched_epcb2"],
                        "patched_esch2": exec_res["patched_schematic_files"],
                        "live_backup": live_sync.get("backup_snapshot_path"),
                    },
                }
            )
        finally:
            cli.close_session(verify_sid, destroy=True)
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)

    # -----------------------------------------------------------------------
    # Step 3: Isolated same-package MCU swap verification (package_compatible=True)
    # -----------------------------------------------------------------------
    step3_tmp = Path(r"C:\Users\Lenovo\.gemini\antigravity\scratch\teamwork_tmp\verify_live_tmp_step3")
    if step3_tmp.exists():
        shutil.rmtree(step3_tmp, ignore_errors=True)
    step3_tmp.mkdir(parents=True, exist_ok=True)
    step3_out = out_dir / "step3_mcu_swap_verification"
    step3_out.mkdir(parents=True, exist_ok=True)
    step3_record: dict[str, Any] = {}

    try:
        # Case A: LQFP-48 -> LQFP-48 (STM32F103C8T6 -> STM32G431CBT6 PDF datasheet + narrow channel stackup upgrade)
        case_a_dir = step3_tmp / "case_a_lqfp48"
        _build_stm32_swap_verification_board(
            case_a_dir,
            package_name="LQFP-48",
            spi_len_mil=2400.0,
            include_sch=True,
            include_5v_sensor=True,
            include_status_on_pin22=False,
            include_narrow_channel_next_to_spi=True,
        )
        g431_pdf = repo_root / "cases" / "datasheets" / "STM32G431CBT6_datasheet.pdf"
        target_g431 = str(g431_pdf) if g431_pdf.is_file() else "STM32G431CBT6"

        plan_a_out = step3_out / "case_a_lqfp48"
        plan_a = plan_board_reshape(
            case_a_dir,
            output_dir=plan_a_out,
            target_mcu_datasheet=target_g431,
            current_mcu_datasheet="STM32F103C8T6",
        )
        ms_a = plan_a.get("mcu_swap_summary") or {}
        assert ms_a.get("package_compatible") is True, f"Case A package_compatible expected True: {ms_a}"
        phys_a = ms_a.get("physics_summary") or {}
        assert float(phys_a.get("l_crit_new_mm") or 999.0) < float(phys_a.get("l_crit_old_mm") or 0.0)

        auto_ids_a = [it["item_id"] for it in plan_a["items"] if it.get("automatable")]
        exec_a = execute_board_reshape(
            case_a_dir,
            plan_a_out,
            plan_dict=plan_a,
            confirmed=True,
            approved_item_ids=auto_ids_a,
            expected_plan_hash=plan_a["plan_hash"],
        )
        assert exec_a.get("executed") is True
        psv_a = exec_a.get("post_swap_verification") or {}
        assert psv_a.get("ran") is True
        assert psv_a.get("stackup_written") == "JLC04161H-3313", f"Expected JLC04161H-3313 stackup write: {psv_a}"
        assert "JLC04161H-3313" in str(psv_a.get("after_stackup") or "")
        assert psv_a.get("non_ft_5v_resolved") is True
        assert psv_a.get("converged") is True, f"Case A did not converge: {psv_a}"
        exec_modes_a = {it.get("execution_mode") for it in exec_a["executed_items"]}
        assert {"bom_3way_sync", "gpio_remap", "pcb_geometry_fix", "rf_or_diff_fix"}.issubset(exec_modes_a)

        step3_record["case_a_lqfp48_f103_to_g431"] = {
            "package_compatible": ms_a.get("package_compatible"),
            "l_crit_old_mm": phys_a.get("l_crit_old_mm"),
            "l_crit_new_mm": phys_a.get("l_crit_new_mm"),
            "executed_item_ids": exec_a["executed_item_ids"],
            "post_swap_verification": psv_a,
            "passed": True,
        }

        # Case B: UFQFPN-48 -> UFQFPN-48 (UFQFPN-48 source -> STM32F411CEU6_VCAP_datasheet.md)
        case_b_dir = step3_tmp / "case_b_ufqfpn48"
        _build_stm32_swap_verification_board(
            case_b_dir,
            package_name="UFQFPN-48",
            spi_len_mil=2400.0,
            include_sch=True,
            include_5v_sensor=False,
            include_status_on_pin22=True,
        )
        vcap_md_path = repo_root / "cases" / "datasheets" / "STM32F411CEU6_VCAP_datasheet.md"
        curr_ufq = ingest_mcu_datasheet("STM32F103C8T6").to_dict()
        curr_ufq["package"] = "UFQFPN-48"

        plan_b_out = step3_out / "case_b_ufqfpn48"
        plan_b = plan_board_reshape(
            case_b_dir,
            output_dir=plan_b_out,
            target_mcu_datasheet=str(vcap_md_path),
            current_mcu_datasheet=curr_ufq,
        )
        ms_b = plan_b.get("mcu_swap_summary") or {}
        assert ms_b.get("package_compatible") is True, f"Case B package_compatible expected True: {ms_b}"

        auto_ids_b = [it["item_id"] for it in plan_b["items"] if it.get("automatable")]
        exec_b = execute_board_reshape(
            case_b_dir,
            plan_b_out,
            plan_dict=plan_b,
            confirmed=True,
            approved_item_ids=auto_ids_b,
            expected_plan_hash=plan_b["plan_hash"],
        )
        assert exec_b.get("executed") is True
        psv_b = exec_b.get("post_swap_verification") or {}
        assert psv_b.get("ran") is True
        assert psv_b.get("vcap_resolved") is True, f"Case B VCAP not resolved: {psv_b}"
        assert "MCU_SWAP_VCAP_PIN_COLLISION" not in (psv_b.get("remaining_critical_codes") or [])
        assert psv_b.get("converged") is True, f"Case B did not converge: {psv_b}"

        vcap_caps = [
            it for it in exec_b["executed_items"] if it.get("execution_mode") == "sch_primitive_patch"
        ]
        assert len(vcap_caps) >= 1 and all(it.get("auto_lines_count", 0) > 0 and it.get("auto_vias_count", 0) > 0 for it in vcap_caps)

        patched_pcb_b = parse_epcb2(exec_b["patched_epcb2"])
        patched_sch_b = parse_esch2(exec_b["patched_schematic_files"][0])
        assert patched_pcb_b.component_pin_nets["c_u1"].get("22") == "U1_VCAP_22"
        assert patched_sch_b.get_component_pin_nets("U1").get("22") == "U1_VCAP_22"

        step3_record["case_b_ufqfpn48_vcap_f411"] = {
            "package_compatible": ms_b.get("package_compatible"),
            "executed_item_ids": exec_b["executed_item_ids"],
            "vcap_caps_added": vcap_caps,
            "pcb_pin_22_net": patched_pcb_b.component_pin_nets["c_u1"].get("22"),
            "sch_pin_22_net": patched_sch_b.get_component_pin_nets("U1").get("22"),
            "post_swap_verification": psv_b,
            "passed": True,
        }
        step3_record["passed"] = True
    finally:
        shutil.rmtree(step3_tmp, ignore_errors=True)

    core_all_passed = bool(
        checks["confirmation_gate_passed"]
        and checks["format_validate_passed"]
        and checks["native_erc_passed"]
        and checks["native_drc_clearance_passed"]
        and checks["native_drc_connection_zero"]
        and checks["live_exact_pcb_placement_verified"]
        and checks["live_erc_passed"]
        and checks["live_drc_clearance_passed"]
        and checks["live_drc_connection_zero"]
        and step3_record.get("passed")
    )
    strict_zero_drc = bool(checks["native_drc_connection_zero"] and checks["live_drc_connection_zero"])
    summary = {
        "verified_at_utc": ts_utc,
        "lceda_executable": str(exe),
        "all_passed": core_all_passed and strict_zero_drc,
        "clearance_clean_and_erc_passed": core_all_passed,
        "strict_native_drc_passed": strict_zero_drc,
        "step1_live_gui_readonly": step1_record,
        "step2_isolated_live_closed_loop": step2_record,
        "step3_same_package_mcu_swap": step3_record,
    }

    ver_json = out_dir / "live_reshape_verification.json"
    ver_json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")

    overall_label = (
        "PASS (全项含 ERC=0、DRC=0、Connection Error=0 及同封装换芯二次迭代收敛)"
        if (core_all_passed and strict_zero_drc)
        else "FAIL"
    )
    md_lines = [
        "# 嘉立创EDA Pro (`lceda-pro --live`) 整板重塑实机闭环核验记录",
        "",
        f"- **核验时间 (UTC)**: `{ts_utc}`",
        f"- **客户端路径**: `{exe}`",
        f"- **核验结论**: `{overall_label}` (`all_passed={summary['all_passed']}`, `strict_native_drc_passed={strict_zero_drc}`)",
        "",
        "## 一、Step 1：活跃 GUI 窗口只读巡检（零破坏）",
        "",
    ]
    if step1_record.get("gui_session_found"):
        md_lines.extend(
            [
                f"- **目标窗口**: `{step1_record.get('window_title')}` (sessionId=`{step1_record.get('session_id')}`)",
                f"- **工程 / PCB**: `{step1_record.get('project_name')}` / `{step1_record.get('pcb_name')}` (`{step1_record.get('pcb_uuid')}`)",
                f"- **只读保护**: `non_destructive_read_only=True`（仅调用 `list_sessions()` + `export_active_pcb_snapshot()`，未对用户打开的窗口执行任何写入、导入或保存）",
                f"- **体检发现**: 总计 `{step1_record.get('preflight_total_findings')}` 项（致命 `{step1_record.get('preflight_confirmed_critical')}` 项），"
                f"射频链 `{step1_record.get('rf_chains_count')}` 条",
                f"- **实时原生 DRC**: `ran={(step1_record.get('native_drc') or {}).get('ran')}`, `passed={(step1_record.get('native_drc') or {}).get('passed')}`, `summary={(step1_record.get('native_drc') or {}).get('summary')}`",
            ]
        )
    else:
        md_lines.append(f"- {step1_record.get('note')}")

    lsync = step2_record["live_easyeda_sync"]
    sch_ops = lsync.get("schematic_ops") or {}
    pcb_ops = lsync.get("pcb_canvas_ops") or {}
    pour_ops = lsync.get("pcb_pour_sync_ops") or {}
    final_pcb_op = pour_ops if pour_ops else pcb_ops
    ndrc = step2_record["native_drc"]
    ldrc = lsync.get("native_drc") or {}
    lerc = lsync.get("native_erc") or {}
    ca = step3_record["case_a_lqfp48_f103_to_g431"]
    cb = step3_record["case_b_ufqfpn48_vcap_f411"]
    md_lines.extend(
        [
            "",
            "## 二、Step 2：标准多域样板 (`cases/full_board_reshape_4layer/`) 隔离实机闭环（0 飞线全绿）",
            "",
            f"- **参考样板**: `{step2_record['source_reference_case']}` (headless sessionId=`{step2_record.get('verify_session_id')}`，已于 `finally` 销毁且临时工作区已清理)",
            f"- **方案编号 / 哈希**: `{step2_record['plan_id']}` / `{step2_record['plan_hash']}`",
            f"- **分级统计**: `{step2_record['tier_counts']}`",
            f"- **未确认拦截验证 (`confirmed=False`)**: `{step2_record['confirmation_gate_blocked_status']}`（零文件修改）",
            f"- **确认后执行数量**: `{step2_record['executed_count']}` 项 ({', '.join(step2_record['executed_item_ids'])})",
            f"- **体检问题收敛**: 总发现 `{step2_record['before_findings_count']} -> {step2_record['after_findings_count']}`，"
            f"致命问题 `{step2_record['before_critical_count']} -> {step2_record['after_critical_count']}`",
            f"- **官方 Format Validate**: `all_ok={step2_record['format_validation'].get('all_ok')}` "
            f"(PCB 错误 `{step2_record['format_validation'].get('pcb_error_count')}`)",
            f"- **离线改版工程原生 ERC (`eda.sch_Drc.check`)**: `passed={step2_record['native_erc'].get('passed')}`, "
            f"`errors={step2_record['native_erc'].get('error_count')}`, `warnings={step2_record['native_erc'].get('warning_count')}`",
            f"- **离线改版工程原生 DRC (`eda.pcb_Drc.check`)**: `ran={ndrc.get('ran')}`, "
            f"`passed={ndrc.get('passed')}`, `clearance_errors={ndrc.get('clearance_error_count')}`, "
            f"`total_leaf_errors={ndrc.get('total_leaf_errors')}`, `Connection Error={(ndrc.get('by_category') or {}).get('Connection Error', 0)}`",
            f"- **Live 实机双向同步 (`apply_to_live_easyeda=True`)**: `ok={lsync.get('ok')}`, "
            f"`dmt_Board_link={lsync.get('has_dmt_board_link')}`, "
            f"`sch_saved={sch_ops.get('saved')}`, `imported_to_pcb={sch_ops.get('imported_to_pcb')}` "
            f"(精确坐标+焊盘朝向核验组件 `{len(sch_ops.get('placed_pcb_components') or [])}` 颗), "
            f"`pcb_canvas_counts={pcb_ops.get('applied_counts')}`, "
            f"`repour_executed={final_pcb_op.get('repour_executed')}`, `pcb_saved={final_pcb_op.get('saved')}`, "
            f"`live_erc_passed={lerc.get('passed')}` (`errors={lerc.get('error_count')}`), "
            f"`live_drc_passed={ldrc.get('passed')}` (`clearance_errors={ldrc.get('clearance_error_count')}`, "
            f"`total_leaf_errors={ldrc.get('total_leaf_errors')}`, `Connection Error={(ldrc.get('by_category') or {}).get('Connection Error', 0)}`)",
            "",
            "## 三、Step 3：同封装主控换芯 (`package_compatible=True`) 二次迭代收敛核验",
            "",
            f"- **Case A (`LQFP-48 -> LQFP-48`: `STM32F103C8T6 -> STM32G431CBT6`)**: "
            f"`L_crit={ca['l_crit_old_mm']} -> {ca['l_crit_new_mm']} mm`, "
            f"`stackup_written={ca['post_swap_verification'].get('stackup_written')}`, "
            f"`non_ft_5v_resolved={ca['post_swap_verification'].get('non_ft_5v_resolved')}`, "
            f"`converged={ca['post_swap_verification'].get('converged')}`",
            f"- **Case B (`UFQFPN-48 -> UFQFPN-48`: `STM32F411CEU6 VCAP`)**: "
            f"`pcb_pin_22_net={cb['pcb_pin_22_net']}`, `sch_pin_22_net={cb['sch_pin_22_net']}`, "
            f"`vcap_resolved={cb['post_swap_verification'].get('vcap_resolved')}`, "
            f"`remaining_critical_codes={cb['post_swap_verification'].get('remaining_critical_codes')}`, "
            f"`converged={cb['post_swap_verification'].get('converged')}`",
            "",
            "## 四、保留输出产物清单",
            "",
            *(f"- `{k}`: `{v}`" for k, v in step2_record["artifacts"].items()),
            "",
        ]
    )
    ver_md = out_dir / "LIVE_VERIFICATION_REPORT.md"
    ver_md.write_text("\n".join(md_lines), encoding="utf-8", newline="\n")
    summary["verification_json_path"] = str(ver_json)
    summary["verification_markdown_path"] = str(ver_md)
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Live EasyEDA Pro whole-board reshape verification script")
    parser.add_argument("--out", default="output/live_reshape_verification", help="Output directory")
    parser.add_argument("--gui-session-id", default=None, help="Optional explicit GUI session ID for Step 1")
    parser.add_argument("--skip-gui-inspect", action="store_true", help="Skip Step 1 active GUI read-only check")
    args = parser.parse_args(argv)

    res = run_verification(
        Path(args.out),
        gui_session_id=args.gui_session_id,
        skip_gui_inspect=args.skip_gui_inspect,
    )
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res.get("all_passed") else 1


if __name__ == "__main__":
    sys.exit(main())
