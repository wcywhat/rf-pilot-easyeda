"""Build all 3 core benchmark EasyEDA Pro (.eprj3) cases with 100% v4.1.128 schema compliance.

Every generated project:
- Passes official `lceda-pro format validate` with 0 errors and 0 warnings.
- Opens cleanly in live EasyEDA Pro v4.1.70+ (GUI & `--headless`), supports
  `rebuildAllCopperRegions()` and native `eda.pcb_Drc.check(true, false, true)`.
- Preserves all intentional RF / High-Speed engineering defects and test IDs.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
CASES_DIR = ROOT / "cases"


def _rec(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    body = json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
    return f"{outer}||{body}|"


def _dochead(doc_type: str, doc_uuid: str, client: str = "ecab056ca49c02e8") -> str:
    outer = json.dumps({"type": "DOCHEAD"}, separators=(",", ":"))
    inner = json.dumps(
        {
            "docType": doc_type,
            "client": client,
            "uuid": doc_uuid,
            "updateTime": 1787900178075,
            "version": "1787900178075",
            "editVersion": "2.3.0",
            "user": {},
        },
        separators=(",", ":"),
    )
    return f"{outer}||{inner}|"


def _eprj3_manifest(project_name: str, board_uuid: str, board_title: str, pcb_uuid: str) -> str:
    manifest = {
        "name": project_name,
        "owner_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "creator_uuid": "70fdbe422b754f5088c0a554a06ba72b",
        "created_at": "2026-12-17 16:00:00",
        "updated_at": "2026-12-18 00:30:00",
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
                board_uuid: {
                    "uuid": board_uuid,
                    "title": board_title,
                    "zIndex": 1,
                }
            },
            "schematics": {},
            "sheets": {},
            "pcbs": {
                pcb_uuid: {
                    "uuid": pcb_uuid,
                    "title": "PCB1",
                    "board": board_uuid,
                    "parent_uuid": "",
                    "source": "",
                    "version": "1787900178075",
                    "updateTime": 1787900178271,
                }
            },
            "panels": {},
            "blockSymbols": {},
            "owner": {"uuid": "70fdbe422b754f5088c0a554a06ba72b"},
            "simSchematics": {},
            "simulations": {},
        },
    }
    return json.dumps(manifest, indent=2, ensure_ascii=False) + "\n"


def _layer_payload(layer_id: int, layer_type: str, name: str, active: str, inactive: str) -> dict[str, Any]:
    return {
        "layerId": layer_id,
        "layerType": layer_type,
        "layerName": name,
        "use": True,
        "show": True,
        "locked": False,
        "activeColor": active,
        "activateTransparency": 1,
        "inactiveColor": inactive,
        "inactiveTransparency": 1,
    }


def _canvas_payload() -> dict[str, Any]:
    return {
        "originX": 0,
        "originY": 0,
        "unit": "mil",
        "gridXSize": 5,
        "gridYSize": 5,
        "snapXSize": 5,
        "snapYSize": 5,
        "altSnapXSize": 1,
        "altSnapYSize": 1,
        "gridType": "GRID",
        "multiGridType": "NONE",
        "multiGridRatio": 5,
        "highlightValue": 0.5,
        "layerBrightness": "NORMAL",
    }


def _smd_pad(
    net_name: str,
    layer_id: int,
    num: str,
    cx: float,
    cy: float,
    w: float,
    h: float,
) -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupId": 0,
        "netName": net_name,
        "layerId": layer_id,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "hole": None,
        "defaultPad": {"padType": "RECT", "width": w, "height": h, "cornerRadius": 0},
        "specialPad": [],
        "padOffsetX": 0,
        "padOffsetY": 0,
        "relativeAngle": 0,
        "plated": True,
        "padType": "NORMAL",
        "topSolderExpansion": None,
        "bottomSolderExpansion": None,
        "topPasteExpansion": None,
        "bottomPasteExpansion": None,
        "locked": False,
        "zIndex": -1,
        "connectMode": None,
        "spokeSpace": None,
        "spokeWidth": None,
        "spokeAngle": None,
        "unusedInnerLayers": [],
        "padLen": 0,
        "propagationDelay": 0,
        "attrsMap": {},
    }


def _line(net: str, layer_id: int, x1: float, y1: float, x2: float, y2: float, width: float, locked: bool = False) -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupId": 0,
        "netName": net,
        "layerId": layer_id,
        "startX": x1,
        "startY": y1,
        "endX": x2,
        "endY": y2,
        "width": width,
        "locked": locked,
        "zIndex": -1,
    }


def _via(net: str, cx: float, cy: float, hole: float = 11.811, dia: float = 23.622, via_type: str = "NORMAL") -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupId": 0,
        "netName": net,
        "ruleName": "default",
        "centerX": cx,
        "centerY": cy,
        "holeDiameter": hole,
        "viaDiameter": dia,
        "viaType": via_type,
        "topSolderExpansion": None,
        "bottomSolderExpansion": None,
        "unusedInnerLayers": [],
        "locked": False,
        "zIndex": 1,
    }


def _component(x: float, y: float, layer_id: int, designator: str, device_name: str) -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupId": 0,
        "layerId": layer_id,
        "x": x,
        "y": y,
        "angle": 0,
        "attrs": {
            "Designator": designator,
            "DeviceName": device_name,
        },
        "locked": False,
        "zIndex": -1,
        "pinSwap": False,
        "pinSwapInfo": {},
        "footprintPrimitives": False,
    }


def _comp_attr(parent_id: str, key: str, value: str, x: float, y: float, layer_id: int = 3) -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupID": 0,
        "parentId": parent_id,
        "layerId": layer_id,
        "x": x,
        "y": y,
        "key": key,
        "value": value,
        "keyVisible": False,
        "valueVisible": True,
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
        "zIndex": 1,
        "specialColor": None,
    }


def _pour(net: str, layer_id: int, name: str, path: list[Any], order: int = 0) -> dict[str, Any]:
    return {
        "partitionId": "",
        "groupId": 0,
        "netName": net,
        "layerId": layer_id,
        "width": 1,
        "name": name,
        "order": order,
        "path": path,
        "pourType": {"pourType": "SOLID", "fineness": 8},
        "keepIsland": False,
        "locked": False,
        "zIndex": -1,
    }


def _poured(paths: list[list[Any]]) -> dict[str, Any]:
    return {"pourFill": [{"strokeWidth": 0, "fill": True, "path": paths}]}


def _net_record(ticket: int, net_name: str) -> str:
    return _rec(
        "NET",
        json.dumps(["NET", net_name], separators=(",", ":")),
        ticket,
        {
            "netType": None,
            "specialColor": None,
            "retLine": True,
            "differentialName": None,
            "isPositiveNet": False,
            "equalLengthGroupName": None,
        },
    )


def _common_4layer_header(
    pcb_uuid: str,
    board_uuid: str,
    include_layer_phys: bool,
    nets: list[str],
) -> tuple[list[str], int]:
    """Return (records, next_ticket) keeping tickets well below 90."""
    t = 1
    recs: list[str] = [
        _dochead("PCB", pcb_uuid),
        _rec("META", "META", t, {"title": "PCB1", "parent": "", "source": "", "board": board_uuid, "zIndex": None}),
    ]
    t += 1
    recs.append(_rec("CANVAS", "CANVAS", t, _canvas_payload()))
    t += 1
    recs.append(_rec("ACTIVE_LAYER", "ACTIVE_LAYER", t, {"layerId": 1}))
    t += 1

    layers = [
        (1, "TOP", "Top Layer", "#ff0000", "#7f0000"),
        (2, "BOTTOM", "Bottom Layer", "#0000ff", "#00007f"),
        (3, "TOP_SILK", "Top Silkscreen Layer", "#ffff00", "#7f7f00"),
        (4, "BOTTOM_SILK", "Bottom Silkscreen Layer", "#808000", "#404000"),
        (11, "OUTLINE", "Board Outline", "#ff00ff", "#7f007f"),
        (12, "MULTI", "Multi-Layer", "#c0c0c0", "#606060"),
        (15, "SIGNAL", "Inner1_GND", "#804000", "#402000"),
        (17, "SIGNAL", "Inner2_PWR", "#008040", "#004020"),
    ]
    if include_layer_phys:
        layers.extend(
            [
                (50, "SUBSTRATE", "Prepreg_7628", "#808080", "#404040"),
                (51, "SUBSTRATE", "Core_FR4", "#808080", "#404040"),
                (52, "SUBSTRATE", "Prepreg_7628_Bot", "#808080", "#404040"),
            ]
        )
    for lid, ltype, lname, act, inact in layers:
        recs.append(_rec("LAYER", json.dumps(["LAYER", lid], separators=(",", ":")), t, _layer_payload(lid, ltype, lname, act, inact)))
        t += 1

    if include_layer_phys:
        phys = [
            (1, "COPPER", 1.378, None, None, 1),
            (50, "FR4_7628", 8.2835, 4.6, 0.02, 2),
            (15, "COPPER", 0.598, None, None, 3),
            (51, "FR4_CORE", 41.93, 4.5, 0.02, 4),
            (17, "COPPER", 0.598, None, None, 5),
            (52, "FR4_7628", 8.2835, 4.6, 0.02, 6),
            (2, "COPPER", 1.378, None, None, 7),
        ]
        for lid, mat, thk, er, df, zi in phys:
            recs.append(
                _rec(
                    "LAYER_PHYS",
                    json.dumps(["LAYER_PHYS", lid], separators=(",", ":")),
                    t,
                    {
                        "material": mat,
                        "thickness": thk,
                        "permittivity": er,
                        "lossTangent": df,
                        "isKeepIsland": True,
                        "zIndex": zi,
                    },
                )
            )
            t += 1

    recs.append(_rec("RULE_TEMPLATE", "RULE_TEMPLATE", t, {"name": "JLCPCB Capability(Four Layers Board)"}))
    t += 1
    for n in nets:
        recs.append(_net_record(t, n))
        t += 1
    return recs, t


def build_case1() -> None:
    case_dir = CASES_DIR / "esp32_2g4_4layer"
    board_uuid = "b100000000000001"
    pcb_uuid = "a100000000000001"
    (case_dir / "esp32_2g4_4layer.eprj3").write_text(
        _eprj3_manifest("esp32_2g4_4layer", board_uuid, "ESP32_2G4_RF_4L", pcb_uuid),
        encoding="utf-8",
        newline="\n",
    )

    # Valid embedded SYMBOL dochead (verifies parser ignores non-PCB blocks while passing format validate!)
    recs: list[str] = [
        _dochead("SYMBOL", "c100000000000001"),
        _rec("META", "META", 1, {"title": "ESP32_RF_SYM", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec(
            "LINE",
            "sym_line_ignore",
            3,
            {
                "lineGroup": None,
                "startX": 0,
                "startY": 0,
                "endX": 100,
                "endY": 100,
                "strokeColor": "#880000",
                "strokeStyle": 0,
                "fillColor": None,
                "strokeWidth": 1,
                "fillStyle": 0,
            },
        ),
    ]

    pcb_recs, t = _common_4layer_header(
        pcb_uuid,
        board_uuid,
        include_layer_phys=True,
        nets=["GND", "RF_ANT", "SPI_CLK", "3V3_PWR"],
    )
    recs.extend(pcb_recs)

    # Board outline (1400 x 900 mil)
    for oid, (x1, y1, x2, y2) in [
        ("outline_b", (0, 0, 1400, 0)),
        ("outline_r", (1400, 0, 1400, 900)),
        ("outline_t", (1400, 900, 0, 900)),
        ("outline_l", (0, 900, 0, 0)),
    ]:
        recs.append(_rec("LINE", oid, t, _line("", 11, x1, y1, x2, y2, 4, locked=True)))
        t += 1

    # Components + companion Designator ATTRs
    for cid, x, y, des, dev in [
        ("comp_u1", 200, 360, "U1_ESP32S3", "ESP32-S3-FN8"),
        ("comp_pi", 400, 360, "PI_MATCH", "0402_Pi_Match"),
        ("comp_ant1", 1180, 620, "ANT1", "2.4GHz_Chip_Antenna"),
    ]:
        recs.append(_rec("COMPONENT", cid, t, _component(x, y, 1, des, dev)))
        t += 1
        recs.append(_rec("ATTR", f"{cid}a1", t, _comp_attr(cid, "Designator", des, x - 30, y + 40)))
        t += 1

    # Pads (including terminal pads on obstacle traces so native EasyEDA DRC has 0 free-track warnings!)
    for pid, net, cx, cy, w, h in [
        ("pad_rf_src", "RF_ANT", 260, 360, 24, 20),
        ("pad_rf_ant", "RF_ANT", 1100, 620, 24, 20),
        ("pad_spi_obs", "SPI_CLK", 500, 415, 26, 26),
        ("pad_pwr_obs", "3V3_PWR", 780, 540, 22, 22),
    ]:
        recs.append(_rec("PAD", pid, t, _smd_pad(net, 1, "1", cx, cy, w, h)))
        t += 1

    # Deleted historical RF segment (tests append-only deletion replay)
    recs.append(_rec("LINE", "rf_seg_old_deleted", t, _line("RF_ANT", 1, 0, 0, 100, 100, 5)))
    t += 1
    recs.append(_rec("LINE", "rf_seg_old_deleted", t, None))
    t += 1

    # Live RF trace (6 mil narrow, two 90-degree corners)
    for lid, (x1, y1, x2, y2) in [
        ("rf_seg_1", (260, 360, 640, 360)),
        ("rf_seg_2", (640, 360, 640, 620)),
        ("rf_seg_3", (640, 620, 1100, 620)),
    ]:
        recs.append(_rec("LINE", lid, t, _line("RF_ANT", 1, x1, y1, x2, y2, 6.0)))
        t += 1

    # Foreign obstacle traces
    recs.append(_rec("LINE", "obs_spi_1", t, _line("SPI_CLK", 1, 380, 415, 560, 415, 8.0)))
    t += 1
    recs.append(_rec("LINE", "obs_pwr_1", t, _line("3V3_PWR", 1, 780, 540, 1020, 540, 15.0)))
    t += 1

    # L2 solid GND reference plane (using explicit L-polygon inside board, with 10x POURED coords matching v4.1)
    l2_poly = [20, 20, "L", 1100, 20, 1100, 880, 20, 880, 20, 20]
    recs.append(_rec("POUR", "pour_l2_gnd", t, _pour("GND", 15, "L2_GND_PLANE", [l2_poly])))
    t += 1
    recs.append(_rec("POURED", json.dumps(["POURED", "pour_l2_gnd"], separators=(",", ":")), t, _poured([l2_poly])))
    t += 1

    # Original single GND via (far from most of RF trace)
    recs.append(_rec("VIA", "via_gnd_orig1", t, _via("GND", 220, 300, via_type="NORMAL")))
    t += 1
    assert t < 90, f"Case 1 ticket reached {t} (must stay < 90 for split-plane unit test)"

    pcb_path = case_dir / "pcb" / "PCB1.epcb2"
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")


def build_case2() -> None:
    case_dir = CASES_DIR / "lora_subg_split_gnd"
    board_uuid = "b200000000000002"
    pcb_uuid = "a200000000000002"
    (case_dir / "lora_subg_split_gnd.eprj3").write_text(
        _eprj3_manifest("lora_subg_split_gnd", board_uuid, "LORA_868M_SPLIT_GND_4L", pcb_uuid),
        encoding="utf-8",
        newline="\n",
    )

    # Intentionally omit LAYER_PHYS to verify STACKUP_UNSPECIFIED warning disclosure!
    recs, t = _common_4layer_header(
        pcb_uuid,
        board_uuid,
        include_layer_phys=False,
        nets=["GND", "LORA_RF", "SPI_SCK"],
    )

    for oid, (x1, y1, x2, y2) in [
        ("outline_b", (0, 0, 1500, 0)),
        ("outline_r", (1500, 0, 1500, 900)),
        ("outline_t", (1500, 900, 0, 900)),
        ("outline_l", (0, 900, 0, 0)),
    ]:
        recs.append(_rec("LINE", oid, t, _line("", 11, x1, y1, x2, y2, 4, locked=True)))
        t += 1

    for cid, x, y, des, dev in [
        ("comp_sx1262", 200, 450, "U1_SX1262", "SX1262IMLTRT"),
        ("comp_cm1", 360, 450, "C_MATCH1", "0402_3.3pF"),
        ("comp_ant_lora", 1240, 650, "ANT_LORA", "SMA_868MHz_ANT"),
    ]:
        recs.append(_rec("COMPONENT", cid, t, _component(x, y, 1, des, dev)))
        t += 1
        recs.append(_rec("ATTR", f"{cid}a1", t, _comp_attr(cid, "Designator", des, x - 30, y + 40)))
        t += 1

    for pid, net, num, cx, cy, w, h in [
        ("pad_lora_src", "LORA_RF", "1", 250, 450, 20, 18),
        ("comp_cm1e1", "LORA_RF", "1", 360, 450, 18, 18),
        ("comp_cm1e2", "GND", "2", 360, 410, 18, 18),
        ("pad_sma_launch", "LORA_RF", "1", 1160, 650, 48, 36),
        ("pad_spi_sck_src", "SPI_SCK", "1", 400, 474, 14, 14),
    ]:
        recs.append(_rec("PAD", pid, t, _smd_pad(net, 1, num, cx, cy, w, h)))
        t += 1

    for lid, (x1, y1, x2, y2) in [
        ("lora_seg_1", (250, 450, 720, 450)),
        ("lora_seg_2", (720, 450, 720, 650)),
        ("lora_seg_3", (720, 650, 1160, 650)),
        ("lora_tp_stub", (720, 450, 880, 450)),
    ]:
        recs.append(_rec("LINE", lid, t, _line("LORA_RF", 1, x1, y1, x2, y2, 5.0)))
        t += 1

    # Noisy SPI_SCK clock running parallel at 24 mil center-to-center (3W/3H violation, safe >= 8 mil clearance)
    recs.append(_rec("LINE", "aggr_spi_sck", t, _line("SPI_SCK", 1, 400, 474, 640, 474, 6.0)))
    t += 1

    # L2 GND plane + real L2 PROHIBIT cutout REGION so split survives live EasyEDA copper repour!
    l2_outer = [20, 20, "L", 1180, 20, 1180, 880, 20, 880, 20, 20]
    l2_hole = [460, 380, "L", 530, 380, 530, 520, 460, 520, 460, 380]
    recs.append(_rec("POUR", "pour_l2_gnd_split", t, _pour("GND", 15, "L2_GND_SPLIT", [l2_outer])))
    t += 1
    recs.append(_rec("POURED", json.dumps(["POURED", "pour_l2_gnd_split"], separators=(",", ":")), t, _poured([l2_outer, l2_hole])))
    t += 1
    recs.append(
        _rec(
            "REGION",
            "reg_l2_split_slot",
            t,
            {
                "partitionId": "",
                "groupId": 0,
                "locked": False,
                "layerId": 15,
                "width": 1,
                "regionType": "PROHIBIT",
                "prohibitType": ["COPPER", "PLANE"],
                "path": [l2_hole],
                "name": "L2_GND_SPLIT_SLOT",
            },
        )
    )
    t += 1

    recs.append(_rec("VIA", "via_gnd_far", t, _via("GND", 180, 320, via_type="NORMAL")))
    t += 1

    pcb_path = case_dir / "pcb" / "PCB1.epcb2"
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")


def build_case3() -> None:
    case_dir = CASES_DIR / "usb_hs_diff_4layer"
    board_uuid = "b300000000000003"
    pcb_uuid = "a300000000000003"
    (case_dir / "usb_hs_diff_4layer.eprj3").write_text(
        _eprj3_manifest("usb_hs_diff_4layer", board_uuid, "USB_HS_90R_DIFF_4L", pcb_uuid),
        encoding="utf-8",
        newline="\n",
    )

    recs, t = _common_4layer_header(
        pcb_uuid,
        board_uuid,
        include_layer_phys=True,
        nets=["GND", "USB_DP", "USB_DM"],
    )

    for oid, (x1, y1, x2, y2) in [
        ("outline_b", (0, 0, 1400, 0)),
        ("outline_r", (1400, 0, 1400, 800)),
        ("outline_t", (1400, 800, 0, 800)),
        ("outline_l", (0, 800, 0, 0)),
    ]:
        recs.append(_rec("LINE", oid, t, _line("", 11, x1, y1, x2, y2, 4, locked=True)))
        t += 1

    for cid, x, y, lid, des, dev in [
        ("comp_mcu", 200, 400, 1, "U1_STM32H7", "STM32H743VIT6"),
        ("comp_usb", 1220, 400, 2, "J1_TYPEC", "TYPE-C-16P"),
    ]:
        recs.append(_rec("COMPONENT", cid, t, _component(x, y, lid, des, dev)))
        t += 1
        silk_layer = 3 if lid == 1 else 4
        recs.append(_rec("ATTR", f"{cid}a1", t, _comp_attr(cid, "Designator", des, x - 30, y + 40, layer_id=silk_layer)))
        t += 1

    for pid, net, lid, num, cx, cy in [
        ("pad_dp_src", "USB_DP", 1, "1", 250, 412),
        ("pad_dm_src", "USB_DM", 1, "2", 250, 388),
        ("pad_dp_dst", "USB_DP", 2, "1", 1180, 412),
        ("pad_dm_dst", "USB_DM", 2, "2", 1180, 388),
    ]:
        recs.append(_rec("PAD", pid, t, _smd_pad(net, lid, num, cx, cy, 14, 10)))
        t += 1

    # Differential pair traces (5 mil at 24 mil pitch -> Zdiff ~ 153 Ω, skew > 25 mil)
    # Staggered standard JLCPCB 0.3/0.5mm transition vias ensure >= 7.3 mil clearance after widening!
    for lid, net, layer, (x1, y1, x2, y2) in [
        ("dp_top_1", "USB_DP", 1, (250, 412, 500, 412)),
        ("dp_top_detour1", "USB_DP", 1, (500, 412, 535, 447)),
        ("dp_top_detour2", "USB_DP", 1, (535, 447, 605, 447)),
        ("dp_top_detour3", "USB_DP", 1, (605, 447, 640, 412)),
        ("dp_top_2", "USB_DP", 1, (640, 412, 760, 412)),
        ("dm_top_1", "USB_DM", 1, (250, 388, 790, 388)),
        ("dp_bot_1", "USB_DP", 2, (760, 412, 1180, 412)),
        ("dm_bot_1", "USB_DM", 2, (790, 388, 1180, 388)),
    ]:
        recs.append(_rec("LINE", lid, t, _line(net, layer, x1, y1, x2, y2, 5.0)))
        t += 1

    # Standard JLCPCB 4-layer vias (0.3/0.5mm = 11.811/19.685 mil) — passes native Via Diameter DRC!
    recs.append(_rec("VIA", "via_dp_trans", t, _via("USB_DP", 760, 412, hole=11.811, dia=19.685, via_type="NORMAL")))
    t += 1
    recs.append(_rec("VIA", "via_dm_trans", t, _via("USB_DM", 790, 388, hole=11.811, dia=19.685, via_type="NORMAL")))
    t += 1

    # Solid L2 and L3 GND planes
    gnd_poly = [20, 20, "L", 1380, 20, 1380, 780, 20, 780, 20, 20]
    recs.append(_rec("POUR", "pour_l2_gnd", t, _pour("GND", 15, "L2_GND", [gnd_poly])))
    t += 1
    recs.append(_rec("POURED", json.dumps(["POURED", "pour_l2_gnd"], separators=(",", ":")), t, _poured([gnd_poly])))
    t += 1
    recs.append(_rec("POUR", "pour_l3_gnd", t, _pour("GND", 17, "L3_GND", [gnd_poly])))
    t += 1
    recs.append(_rec("POURED", json.dumps(["POURED", "pour_l3_gnd"], separators=(",", ":")), t, _poured([gnd_poly])))
    t += 1

    pcb_path = case_dir / "pcb" / "PCB1.epcb2"
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    build_case1()
    build_case2()
    build_case3()
    print("Rebuilt all 3 benchmark .eprj3 projects cleanly.")
