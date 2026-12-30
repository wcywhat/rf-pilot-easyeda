"""Synthetic non-board-specific unit tests for M2 & P1 polish:
- Strict silkscreen text-vs-text non-overlap & <=100mil small passive radius cap
- Duplicate Designator/singleton ATTR deduplication in PCB patcher & schema sanitizer
- Automatable BOM_VALUE_MPN_MISMATCH reconciliation (trimmer 3296W-1-203 -> C34845 + passives)
- Automatable SCH_ORPHAN_WIRE_GRAPHIC_LINE planning & execution
- Multi-rail dual batch `add_power_rail_protection` (5V w/ LED + 2.5V w/o LED + Vgs margin note)
- Automatable SPARSE_GND_STITCHING_VIAS healing via `dfm_thermal_fixer` & `reshape`
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from rf_pilot.engine.analog_dfm_audit import _build_pad_to_comp
from rf_pilot.engine.bom_reconcile import (
    add_collision_free_gnd_stitching_vias,
    build_bom_reconciliation_spec,
)
from rf_pilot.engine.cad_dfm_rules import check_sparse_gnd_stitching_vias
from rf_pilot.engine.dfm_thermal_fixer import apply_dfm_and_thermal_fix
from rf_pilot.engine.interface_expansion import execute_interface_expansion
from rf_pilot.engine.mutation_guard import snapshot_pad_nets
from rf_pilot.engine.outline_geom import build_board_outline_polygon
from rf_pilot.engine.preflight import designator_text_polygon
from rf_pilot.engine.reshape_executor import execute_board_reshape
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.engine.router_silkscreen import auto_place_clean_silkscreen
from rf_pilot.engine.sch_erc_cleaner import clean_orphan_wire_graphic_lines
from rf_pilot.engine.sch_semantic_audit import check_schematic_semantics_for_preflight
from rf_pilot.engine.self_heal import sanitize_v3_schema_files
from rf_pilot.eprj3.geometry import pad_to_geometry
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _make_dual_rail_project(
    root: Path,
    *,
    board_w_mil: float = 1800.0,
    board_h_mil: float = 1400.0,
    include_trimmer_mismatch: bool = False,
    include_orphan_graphic_line: bool = False,
    include_sparse_pours: bool = False,
) -> tuple[Path, Path, Path]:
    pcb_dir = root / "pcb"
    sch_dir = root / "sch" / "Schematic1"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)

    board_uuid = "b44m200000000001"
    sch_uuid = "e44m200000000001"
    sheet_uuid = "ea44m20000000001"
    pcb_uuid = "p44m200000000001"

    eprj3 = root / "synth_m2_dual_rail.eprj3"
    eprj3.write_text(
        json.dumps(
            {
                "name": "synth_m2_dual_rail",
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

    # Embedded minimal 2-pin and 3-pin symbols & devices for SCH
    sym_2p_uuid = "sym2p00000000001"
    sym_3p_uuid = "sym3p00000000001"
    dev_hdr_uuid = "devhdr0000000001"
    dev_pot_uuid = "devpot0000000001"
    dev_ic_uuid = "devic00000000001"

    def _sym_pin(pid: str, tk_s: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk_s, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk_s + 1, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s + 1, "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "align": "LEFT_BOTTOM"}),
            _rec("ATTR", f"{pid}p", tk_s + 2, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk_s + 2, "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "align": "LEFT_BOTTOM"}),
        ]

    sch_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_2p_uuid}),
        _rec("META", "META", 2, {"title": "HDR_2P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 4, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_sym_pin("sp2_1", 5, -20.0, 0.0, 180, "1", "1"),
        *_sym_pin("sp2_2", 8, 20.0, 0.0, 0, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_3p_uuid}),
        _rec("META", "META", 2, {"title": "POT_3P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 4, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_sym_pin("sp3_1", 5, -20.0, 10.0, 180, "1", "1"),
        *_sym_pin("sp3_2", 8, 20.0, 0.0, 0, "W", "2"),
        *_sym_pin("sp3_3", 11, -20.0, -10.0, 180, "3", "3"),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_hdr_uuid}),
        _rec("META", "META", 11, {"title": "HDR2", "source": "lcsc", "attributes": {"Symbol": sym_2p_uuid, "Value": "HDR2", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": dev_pot_uuid}),
        _rec(
            "META",
            "META",
            13,
            {
                "title": "3296W-1-203",
                "source": "lcsc",
                "attributes": {
                    "Symbol": sym_3p_uuid,
                    "Value": "20kΩ",
                    "Manufacturer Part": "3296W-1-203",
                    "Supplier Part": "C25804" if include_trimmer_mismatch else "C34845",
                    "Add into BOM": "yes",
                    "Convert to PCB": "yes",
                },
            },
        ),
        _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "DEVICE", "uuid": dev_ic_uuid}),
        _rec("META", "META", 15, {"title": "LOAD_IC", "source": "lcsc", "attributes": {"Symbol": sym_2p_uuid, "Value": "LOAD_IC", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 16, {"docType": "SCH_PAGE", "uuid": sheet_uuid}),
        _rec("META", "META", 17, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 18, {"viewBox": [0, 0, 1200, 900], "scale": 1, "layerBrightness": "NORMAL"}),
    ]

    tk = 20
    # J1 at (200, 500): pin1=(170, 500 -> VCC_5V_TEST), pin2=(230, 500 -> VBIAS_2V5_TEST)
    sch_lines.append(_rec("COMPONENT", "sc_j1", tk, {"partId": "pid1", "x": 200.0, "y": 500.0, "rotation": 0, "isMirror": False, "yAxisUp": True}))
    tk += 1
    for ka, va in (("Designator", "J1"), ("Unique ID", "uid_j1"), ("Device", dev_hdr_uuid), ("Symbol", sym_2p_uuid)):
        sch_lines.append(_rec("ATTR", f"sa_j1_{ka.replace(' ', '_')}", tk, {"parentId": "sc_j1", "key": ka, "value": va, "valueVisible": ka == "Designator"}))
        tk += 1

    # U1 at (500, 500): pin1=(480, 500 -> VCC_5V_TEST), pin2=(520, 500 -> GND)
    sch_lines.append(_rec("COMPONENT", "sc_u1", tk, {"partId": "pid1", "x": 500.0, "y": 500.0, "rotation": 0, "isMirror": False, "yAxisUp": True}))
    tk += 1
    for ka, va in (("Designator", "U1"), ("Unique ID", "uid_u1"), ("Device", dev_ic_uuid), ("Symbol", sym_2p_uuid)):
        sch_lines.append(_rec("ATTR", f"sa_u1_{ka.replace(' ', '_')}", tk, {"parentId": "sc_u1", "key": ka, "value": va, "valueVisible": ka == "Designator"}))
        tk += 1

    # U2 at (500, 350): pin1=(480, 350 -> VBIAS_2V5_TEST), pin2=(520, 350 -> GND)
    sch_lines.append(_rec("COMPONENT", "sc_u2", tk, {"partId": "pid1", "x": 500.0, "y": 350.0, "rotation": 0, "isMirror": False, "yAxisUp": True}))
    tk += 1
    for ka, va in (("Designator", "U2"), ("Unique ID", "uid_u2"), ("Device", dev_ic_uuid), ("Symbol", sym_2p_uuid)):
        sch_lines.append(_rec("ATTR", f"sa_u2_{ka.replace(' ', '_')}", tk, {"parentId": "sc_u2", "key": ka, "value": va, "valueVisible": ka == "Designator"}))
        tk += 1

    # Wires for VCC_5V_TEST, VBIAS_2V5_TEST, GND
    def _add_sch_wire(wid: str, net: str, x1: float, y1: float, x2: float, y2: float) -> None:
        nonlocal tk
        lid = f"ln_{wid}"
        aid = f"at_{wid}"
        sch_lines.append(_rec("WIRE", wid, tk, {"line": [lid]}))
        tk += 1
        sch_lines.append(_rec("LINE", lid, tk, {"lineGroup": wid, "startX": x1, "startY": y1, "endX": x2, "endY": y2}))
        tk += 1
        sch_lines.append(_rec("ATTR", aid, tk, {"parentId": wid, "key": "NET", "value": net, "valueVisible": True}))
        tk += 1

    _add_sch_wire("w_5v", "VCC_5V_TEST", 180.0, 500.0, 480.0, 500.0)
    _add_sch_wire("w_2v5", "VBIAS_2V5_TEST", 220.0, 500.0, 480.0, 350.0)
    _add_sch_wire("w_gnd1", "GND", 520.0, 500.0, 570.0, 500.0)
    _add_sch_wire("w_gnd2", "GND", 520.0, 350.0, 570.0, 350.0)

    if include_trimmer_mismatch:
        sch_lines.append(_rec("COMPONENT", "sc_vr1", tk, {"partId": "pid1", "x": 800.0, "y": 500.0, "rotation": 0, "isMirror": False, "yAxisUp": True}))
        tk += 1
        for k_v in (
            ("Designator", "VR1"),
            ("Unique ID", "uid_vr1"),
            ("Device", dev_pot_uuid),
            ("Symbol", sym_3p_uuid),
            ("Value", "20kΩ"),
            ("Manufacturer Part", "3296W-1-203"),
            ("Supplier Part", "C25804"),
            ("Supplier", "LCSC"),
            ("Footprint", "3296W"),
        ):
            sch_lines.append(_rec("ATTR", f"sa_vr1_{k_v[0].replace(' ', '_')}", tk, {"parentId": "sc_vr1", "key": k_v[0], "value": k_v[1], "valueVisible": k_v[0] == "Designator"}))
            tk += 1
        _add_sch_wire("w_vr1_1", "VBIAS_2V5_TEST", 780.0, 510.0, 740.0, 510.0)
        _add_sch_wire("w_vr1_2", "GND", 820.0, 500.0, 860.0, 500.0)
        _add_sch_wire("w_vr1_3", "GND", 780.0, 490.0, 740.0, 490.0)

    if include_orphan_graphic_line:
        # Orphan LINE whose lineGroup has NO WIRE record bridging GND and VCC_5V_TEST
        sch_lines.append(
            _rec(
                "LINE",
                "orphan_lg_line_1",
                tk,
                {"lineGroup": "missing_wire_group_1", "startX": 480.0, "startY": 500.0, "endX": 520.0, "endY": 500.0},
            )
        )
        tk += 1

    esch_path = sch_dir / "P1.esch2"
    esch_path.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    # Build matching PCB
    pcb_lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": pcb_uuid, "client": "lceda-pro"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("CANVAS", "CANVAS", 3, {"layerBrightness": "NORMAL"}),
        _rec("LAYER", "1", 4, {"id": 1, "name": "TOP", "type": "TOP", "visible": True, "color": "#ff0000"}),
        _rec("LAYER", "2", 5, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True, "color": "#0000ff"}),
        _rec("LAYER", "3", 6, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True, "color": "#ffff00"}),
        _rec("LAYER", "4", 7, {"id": 4, "name": "BOTTOM_SILK", "type": "BOTTOM_SILK", "visible": True, "color": "#808000"}),
        _rec("LAYER", "11", 8, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True, "color": "#ff00ff"}),
        _rec("NET", "n_5v", 9, {"name": "VCC_5V_TEST"}),
        _rec("NET", "n_2v5", 10, {"name": "VBIAS_2V5_TEST"}),
        _rec("NET", "n_gnd", 11, {"name": "GND"}),
        _rec(
            "POLY",
            "outline_1",
            12,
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

    def _add_pcb_comp(cid: str, des: str, x: float, y: float, attrs: dict[str, str], pads: list[tuple[str, float, float, str, float]]) -> None:
        nonlocal ptk
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"layerId": 1, "x": x, "y": y, "angle": 0.0, "footprintName": attrs.get("Footprint", "HDR2"), "attrs": attrs}))
        ptk += 1
        pcb_lines.append(_rec("ATTR", f"pa_{cid}_des", ptk, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": x - 20.0, "y": y + 35.0, "fontSize": 36.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        ptk += 1
        for pnum, px, py, pnet, pdia in pads:
            pcb_lines.append(
                _rec(
                    "PAD",
                    f"{cid}_p{pnum}",
                    ptk,
                    {
                        "layerId": 1,
                        "num": pnum,
                        "netName": pnet,
                        "centerX": px,
                        "centerY": py,
                        "shapeType": "RECT",
                        "width": 35.0,
                        "height": 35.0,
                        "holeDiameter": pdia,
                        "angle": 0.0,
                    },
                )
            )
            ptk += 1

    _add_pcb_comp("pc_j1", "J1", 250.0, 700.0, {"Designator": "J1", "Unique ID": "uid_j1", "Footprint": "HDR2"}, [("1", 220.0, 700.0, "VCC_5V_TEST", 32.0), ("2", 280.0, 700.0, "VBIAS_2V5_TEST", 32.0)])
    _add_pcb_comp("pc_u1", "U1", 800.0, 950.0, {"Designator": "U1", "Unique ID": "uid_u1", "Footprint": "LOAD_IC"}, [("1", 760.0, 950.0, "VCC_5V_TEST", 0.0), ("2", 840.0, 950.0, "GND", 0.0)])
    _add_pcb_comp("pc_u2", "U2", 800.0, 420.0, {"Designator": "U2", "Unique ID": "uid_u2", "Footprint": "LOAD_IC"}, [("1", 760.0, 420.0, "VBIAS_2V5_TEST", 0.0), ("2", 840.0, 420.0, "GND", 0.0)])

    if include_trimmer_mismatch:
        _add_pcb_comp(
            "pc_vr1",
            "VR1",
            1400.0,
            700.0,
            {
                "Designator": "VR1",
                "Unique ID": "uid_vr1",
                "Value": "20kΩ",
                "Footprint": "3296W",
                "Manufacturer Part": "3296W-1-203",
                "Supplier Part": "C25804",
                "Supplier": "LCSC",
            },
            [("1", 1350.0, 700.0, "VBIAS_2V5_TEST", 30.0), ("2", 1400.0, 700.0, "GND", 30.0), ("3", 1450.0, 700.0, "GND", 30.0)],
        )

    if include_sparse_pours:
        inset = 20.0
        ring = [inset, inset, "L", board_w_mil - inset, inset, "L", board_w_mil - inset, board_h_mil - inset, "L", inset, board_h_mil - inset]
        pcb_lines.append(_rec("POUR", "pour_top_gnd", ptk, {"partitionId": "", "groupId": 0, "layerId": 1, "netName": "GND", "name": "TOP_GND", "width": 1, "order": 0, "path": [ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
        ptk += 1
        pcb_lines.append(_rec("POUR", "pour_bot_gnd", ptk, {"partitionId": "", "groupId": 0, "layerId": 2, "netName": "GND", "name": "BOT_GND", "width": 1, "order": 1, "path": [ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))
        ptk += 1
        pcb_lines.append(_rec("VIA", "via_single_gnd", ptk, {"netName": "GND", "centerX": 150.0, "centerY": 150.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "SUTURE"}))
        ptk += 1

    epcb_path = pcb_dir / "PCB1.epcb2"
    epcb_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3, esch_path, epcb_path


def test_silkscreen_strict_zero_text_overlap_and_small_passive_radius(tmp_path: Path) -> None:
    """Part A1: auto_place_clean_silkscreen must NEVER overlap designator text boxes and keeps small 0402 passives within <=100mil."""
    pcb_p = tmp_path / "src_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_silk_1"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 600.0, 800.0, 600.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]
    # Place 4 tightly packed 0402 passives whose Designators all overlap at (300, 300)
    spots = [("R101", 280.0, 300.0), ("R102", 335.0, 300.0), ("R103", 390.0, 300.0), ("C101", 280.0, 355.0)]
    for des, cx, cy in spots:
        cid = f"c_{des}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 0.0, "footprintName": "R0402", "attrs": {"Designator": des}}))
        tk += 1
        lines.append(_rec("ATTR", f"a_{des}", tk, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": 295.0, "y": 295.0, "fontSize": 32.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        tk += 1
        lines.append(_rec("PAD", f"{cid}_p1", tk, {"layerId": 1, "num": "1", "netName": "NET_A", "centerX": cx - 18.0, "centerY": cy, "shapeType": "RECT", "width": 20.0, "height": 22.0, "holeDiameter": 0.0}))
        tk += 1
        lines.append(_rec("PAD", f"{cid}_p2", tk, {"layerId": 1, "num": "2", "netName": "GND", "centerX": cx + 18.0, "centerY": cy, "shapeType": "RECT", "width": 20.0, "height": 22.0, "holeDiameter": 0.0}))
        tk += 1

    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    auto_place_clean_silkscreen(doc, patcher)
    out_proj = tmp_path / "out_proj"
    patcher.write_to_project(out_proj)

    doc2 = parse_epcb2(out_proj / "pcb" / "PCB1.epcb2")
    des_polys: list[tuple[str, Any, Any]] = []
    for rec in doc2.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            comp = doc2.components[str(rec.data["parentId"])]
            poly = designator_text_polygon(rec.data)
            assert poly is not None
            body = pad_to_geometry(next(p for p in doc2.pads.values() if pad_belongs_to_comp_id(p.id, comp.id))).envelope.buffer(15.0)
            for _od, opoly, _ in des_polys:
                assert not poly.intersects(opoly), f"{comp.designator} designator overlapped sibling!"
            assert float(poly.distance(body)) <= 85.0
            des_polys.append((comp.designator, poly, comp))


def test_silkscreen_avoids_own_and_neighbor_silkscreen_body(tmp_path: Path) -> None:
    """Part A1b: IC/passive Designator never sits inside its own or neighbor component's TOP_SILK outline."""
    pcb_p = tmp_path / "src_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_silk_body"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        # SOIC-8 IC U201 at (400, 400) with Designator placed right inside U201 silkscreen body!
        _rec("COMPONENT", "c_u201", tk, {"layerId": 1, "x": 400.0, "y": 400.0, "angle": 0.0, "footprintName": "SOIC-8", "attrs": {"Designator": "U201"}}),
        _rec("ATTR", "a_u201", tk + 1, {"parentId": "c_u201", "key": "Designator", "value": "U201", "valueVisible": True, "layerId": 3, "x": 385.0, "y": 390.0, "fontSize": 32.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_u201_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "VCC", "centerX": 300.0, "centerY": 440.0, "shapeType": "RECT", "width": 25.0, "height": 50.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_u201_p5", tk + 3, {"layerId": 1, "num": "5", "netName": "GND", "centerX": 500.0, "centerY": 360.0, "shapeType": "RECT", "width": 25.0, "height": 50.0, "holeDiameter": 0.0}),
        # Own TOP_SILK body rectangle inside [330..470] x [330..470]
        _rec("LINE", "c_u201_s1", tk + 4, {"layerId": 3, "startX": 330.0, "startY": 330.0, "endX": 470.0, "endY": 330.0, "strokeWidth": 6.0}),
        _rec("LINE", "c_u201_s2", tk + 5, {"layerId": 3, "startX": 470.0, "startY": 330.0, "endX": 470.0, "endY": 470.0, "strokeWidth": 6.0}),
        _rec("LINE", "c_u201_s3", tk + 6, {"layerId": 3, "startX": 470.0, "startY": 470.0, "endX": 330.0, "endY": 470.0, "strokeWidth": 6.0}),
        _rec("LINE", "c_u201_s4", tk + 7, {"layerId": 3, "startX": 330.0, "startY": 470.0, "endX": 330.0, "endY": 330.0, "strokeWidth": 6.0}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    silk_res = auto_place_clean_silkscreen(doc, patcher)
    assert len(silk_res["relocated"]) == 1
    out_proj = tmp_path / "out_body"
    patcher.write_to_project(out_proj)
    doc2 = parse_epcb2(out_proj / "pcb" / "PCB1.epcb2")
    u201_attr = next(
        r.data for r in doc2.compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == "c_u201" and r.data.get("key") == "Designator"
    )
    upoly = designator_text_polygon(u201_attr)
    assert upoly is not None
    # Must sit strictly outside U201's [330..470] x [330..470] TOP_SILK box
    from shapely.geometry import box as shapely_box
    assert not upoly.intersects(shapely_box(330.0, 330.0, 470.0, 470.0))


def test_duplicate_designator_attr_deduplicated_by_patcher_and_sanitize(tmp_path: Path) -> None:
    """Part A2: Duplicate Designator/singleton ATTRs are tombstoned by set_component_designator_pos & sanitize_v3_schema_files."""
    proj_dir = tmp_path / "proj"
    _eprj3, esch_p, epcb_p = _make_dual_rail_project(proj_dir)
    # Append duplicate Designator ATTRs in both PCB and SCH
    pcb_raw = epcb_p.read_text(encoding="utf-8").splitlines()
    pcb_raw.append(_rec("ATTR", "pa_pc_u1_des_DUP", 999, {"parentId": "pc_u1", "key": "Designator", "value": "U1", "valueVisible": True, "layerId": 3, "x": 100.0, "y": 100.0, "fontSize": 36.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
    epcb_p.write_text("\n".join(pcb_raw) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(epcb_p)
    patcher = SafeEpcb2Patcher(doc)
    patcher.set_component_designator_pos(doc.components["pc_u1"], 820.0, 990.0, angle=0.0)
    out_dedup = tmp_path / "out_dedup"
    patcher.write_to_project(out_dedup)

    doc_after = parse_epcb2(out_dedup / "pcb" / "PCB1.epcb2")
    u1_des_attrs = [
        r for r in doc_after.compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == "pc_u1" and r.data.get("key") == "Designator"
    ]
    assert len(u1_des_attrs) == 1
    assert float(u1_des_attrs[0].data["x"]) == 820.0

    # Also test sanitize_v3_schema_files deduplication in SCH + PCB
    sch_raw = esch_p.read_text(encoding="utf-8").splitlines()
    sch_raw.append(_rec("ATTR", "sa_u1_d_DUP", 999, {"parentId": "sc_u1", "key": "Designator", "value": "U1", "valueVisible": True}))
    esch_p.write_text("\n".join(sch_raw) + "\n", encoding="utf-8", newline="\n")
    sanitize_v3_schema_files(esch_p, epcb_p)
    sdoc = parse_esch2(esch_p)
    live_u1_sch_des = [
        r for r in sdoc.pages["ea44m20000000001"].compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == "sc_u1" and r.data.get("key") == "Designator"
    ]
    assert len(live_u1_sch_des) == 1


def test_bom_value_mpn_mismatch_reconciliation_planner_and_executor(tmp_path: Path) -> None:
    """M2.1: BOM_VALUE_MPN_MISMATCH on 20k trimmer (C25804 mismatch -> C34845 3296W-1-203LF) is planned & executed 3-way."""
    proj_dir = tmp_path / "proj"
    _eprj3, _esch_p, epcb_p = _make_dual_rail_project(proj_dir, include_trimmer_mismatch=True)

    doc = parse_epcb2(epcb_p)
    spec = build_bom_reconciliation_spec(doc, {"role": "resistor", "declared_value_si": 20000.0, "lcsc_id": "C25804"}, "VR1")
    assert spec is not None
    assert spec["new_lcsc_id"] == "C34845"
    assert spec["new_mpn"] == "3296W-1-203LF"

    plan = plan_board_reshape(proj_dir)
    bom_items = [it for it in plan["items"] if "BOM_VALUE_MPN_MISMATCH" in (it.get("finding_codes") or ())]
    assert len(bom_items) == 1
    assert bom_items[0]["execution_mode"] == "bom_3way_sync"
    assert bom_items[0]["automatable"] is True
    assert bom_items[0]["params"]["lcsc_id"] == "C34845"

    out_dir = tmp_path / "out"
    res = execute_board_reshape(proj_dir, output_dir=out_dir, plan_dict=plan, confirmed=True, approved_item_ids=[bom_items[0]["item_id"]], validate_erc_drc=False)
    assert res["status"] in ("ok", "APPLIED", "EXECUTED")
    out_pcb = parse_epcb2(out_dir / "patched_project" / "pcb" / "PCB1.epcb2")
    assert out_pcb.components["pc_vr1"].attrs.get("Supplier Part") == "C34845"
    assert out_pcb.components["pc_vr1"].attrs.get("Manufacturer Part") == "3296W-1-203LF"
    out_sch = parse_esch2(out_dir / "patched_project" / "sch" / "Schematic1" / "P1.esch2")
    assert out_sch.get_component("VR1").attrs.get("Supplier Part") == "C34845"


def test_sch_orphan_wire_graphic_line_planned_and_cleaned(tmp_path: Path) -> None:
    """M2.2: SCH_ORPHAN_WIRE_GRAPHIC_LINE is detected, planned as automatable P1, and removed cleanly."""
    proj_dir = tmp_path / "proj"
    _eprj3, esch_p, epcb_p = _make_dual_rail_project(proj_dir, include_orphan_graphic_line=True)

    doc = parse_epcb2(epcb_p)
    sem_before = check_schematic_semantics_for_preflight(doc)
    assert any(it.code == "SCH_ORPHAN_WIRE_GRAPHIC_LINE" for it in sem_before)

    plan = plan_board_reshape(proj_dir)
    og_items = [it for it in plan["items"] if "SCH_ORPHAN_WIRE_GRAPHIC_LINE" in (it.get("finding_codes") or ())]
    assert len(og_items) == 1
    assert og_items[0]["automatable"] is True
    assert og_items[0]["params"]["op"] == "clean_sch_orphan_wire_graphic_lines"

    out_dir = tmp_path / "out"
    execute_board_reshape(proj_dir, output_dir=out_dir, plan_dict=plan, confirmed=True, approved_item_ids=[og_items[0]["item_id"]], validate_erc_drc=False)
    out_pcb = parse_epcb2(out_dir / "patched_project" / "pcb" / "PCB1.epcb2")
    sem_after = check_schematic_semantics_for_preflight(out_pcb)
    assert not any(it.code == "SCH_ORPHAN_WIRE_GRAPHIC_LINE" for it in sem_after)

    # Also test standalone helper directly
    res_direct = clean_orphan_wire_graphic_lines(esch_p)
    assert res_direct["changed"] is True
    assert "orphan_lg_line_1" in res_direct["removed_orphan_graphic_lines"]


def test_dual_rail_batch_power_protection_5v_and_2v5(tmp_path: Path) -> None:
    """M2.3: Two independent add_power_rail_protection actions in one batch on 5V and 2.5V rails stay collision-free."""
    proj_dir = tmp_path / "proj"
    _eprj3, _, epcb_p = _make_dual_rail_project(proj_dir, board_w_mil=2200.0, board_h_mil=1600.0)
    pre_nets = snapshot_pad_nets(parse_epcb2(epcb_p))

    out_dir = tmp_path / "expanded"
    res = execute_interface_expansion(
        proj_dir,
        output_dir=out_dir,
        confirmed=True,
        validate_erc_drc=False,
        actions=[
            {
                "type": "add_power_rail_protection",
                "vin_raw_net": "VCC_5V_TEST",
                "rail_v_min": 4.75,
                "rail_v_max": 5.25,
                "source_pins": [["J1", "1"]],
                "downstream_pins": [["U1", "1"]],
                "prot_net": "VCC_5V_PROT",
                "filt_net": "VCC_5V_FILT",
                "include_led": True,
                "decoupling_values": ["10uF", "100nF"],
            },
            {
                "type": "add_power_rail_protection",
                "vin_raw_net": "VBIAS_2V5_TEST",
                "rail_v_min": 2.35,
                "rail_v_max": 2.65,
                "source_pins": [["J1", "2"]],
                "downstream_pins": [["U2", "1"]],
                "prot_net": "VBIAS_2V5_PROT",
                "filt_net": "VBIAS_2V5_FILT",
                "include_led": False,
                "decoupling_values": ["100nF"],
            },
        ],
    )
    assert res["status"] == "APPLIED"
    acts = res["actions_executed"]
    assert len(acts) == 2
    assert acts[0]["zener_clamp_enabled"] is False
    assert acts[0]["led_calculation"] is not None
    assert "vgs_margin_note" not in acts[0]
    assert acts[1]["zener_clamp_enabled"] is False
    assert acts[1]["led_calculation"] is None
    assert "vgs_margin_note" in acts[1] and "20mA" in acts[1]["vgs_margin_note"]

    # Designators strictly unique and disjoint across both rails
    all_des = [c["designator"] for a in acts for c in a["inserted_components"]]
    assert len(all_des) == len(set(all_des)) >= 7

    out_pcb = parse_epcb2(out_dir / "patched_project" / "pcb" / "PCB1.epcb2")
    out_sch = parse_esch2(out_dir / "patched_project" / "sch" / "Schematic1" / "P1.esch2")
    # Unrelated GND pin on U1/U2 did not drift
    assert pre_nets.pad_nets[("U1", "2")] == "GND"
    assert next(p for p in out_pcb.pads.values() if pad_belongs_to_comp_id(p.id, "pc_u1") and p.num == "2").net_name == "GND"
    assert next(p for p in out_pcb.pads.values() if pad_belongs_to_comp_id(p.id, "pc_u1") and p.num == "1").net_name == "VCC_5V_FILT"
    assert next(p for p in out_pcb.pads.values() if pad_belongs_to_comp_id(p.id, "pc_u2") and p.num == "1").net_name == "VBIAS_2V5_FILT"
    assert out_sch.get_component_pin_nets("U1").get("1") == "VCC_5V_FILT"
    assert out_sch.get_component_pin_nets("U2").get("1") == "VBIAS_2V5_FILT"
    # Verify placed PCB components have strictly positive inter-centroid separation
    new_pts = [(out_pcb.components[c["component_id"]].x, out_pcb.components[c["component_id"]].y) for a in acts for c in a["inserted_components"]]
    for i, (x1, y1) in enumerate(new_pts):
        for x2, y2 in new_pts[i + 1 :]:
            assert math.hypot(x1 - x2, y1 - y2) >= 45.0


def test_sparse_gnd_stitching_vias_healed_via_dfm_and_reshape(tmp_path: Path) -> None:
    """M2.4: SPARSE_GND_STITCHING_VIAS is cleared by both `apply_dfm_and_thermal_fix(['gnd_stitching'])` and `reshape`."""
    proj_dir = tmp_path / "proj"
    _eprj3, _, epcb_p = _make_dual_rail_project(proj_dir, board_w_mil=2000.0, board_h_mil=1500.0, include_sparse_pours=True)

    doc0 = parse_epcb2(epcb_p)
    bpoly = build_board_outline_polygon(doc0)
    p2c, _ = _build_pad_to_comp(doc0)
    assert check_sparse_gnd_stitching_vias(doc0, bpoly, p2c, {"pc_u1": "ic", "pc_u2": "ic"})

    dfm_out = tmp_path / "dfm_out"
    dfm_res = apply_dfm_and_thermal_fix(proj_dir, actions=["gnd_stitching"], out_dir=dfm_out, confirmed=True)
    assert dfm_res["results"]["gnd_stitching"]["vias_added"] >= 4
    assert dfm_res["results"]["gnd_stitching"]["remaining_sparse"] is False

    # Also verify planner + executor route for SPARSE_GND_STITCHING_VIAS
    plan = plan_board_reshape(proj_dir)
    gs_items = [it for it in plan["items"] if "SPARSE_GND_STITCHING_VIAS" in (it.get("finding_codes") or ())]
    assert len(gs_items) == 1
    assert gs_items[0]["params"]["op"] == "gnd_stitching"

    res_out = tmp_path / "res_out"
    execute_board_reshape(proj_dir, output_dir=res_out, plan_dict=plan, confirmed=True, approved_item_ids=[gs_items[0]["item_id"]], validate_erc_drc=False)
    after_doc = parse_epcb2(res_out / "patched_project" / "pcb" / "PCB1.epcb2")
    assert not check_sparse_gnd_stitching_vias(
        after_doc,
        build_board_outline_polygon(after_doc),
        _build_pad_to_comp(after_doc)[0],
        {"pc_u1": "ic", "pc_u2": "ic"},
    )
    # Direct helper smoke
    patcher = SafeEpcb2Patcher(doc0)
    direct = add_collision_free_gnd_stitching_vias(doc0, patcher, pad_to_comp=p2c, roles={"pc_u1": "ic"})
    assert direct["vias_added"] >= 4 and direct["remaining_sparse"] is False


def test_e96_0603_resistors_bom_reconciliation_and_device_lcsc_part_name_sync(tmp_path: Path) -> None:
    """E96 resistors (8.45K, 7.15K, ..., 102K) vs C21190 1kΩ are detected & reconciled, and DEVICE LCSC Part Name + stale ATTRs sync cleanly."""
    from rf_pilot.data.verified_parts import audit_parts_catalog_integrity
    from rf_pilot.engine.bom_reconcile import find_bom_reconciliation_candidate
    from rf_pilot.engine.rlc_audit import run_rlc_parameter_audit

    assert audit_parts_catalog_integrity() == []

    expected_e96 = [
        ("1.62K", 1620.0, "C22844"),
        ("4.12K", 4120.0, "C23041"),
        ("7.15K", 7150.0, "C862285"),
        ("8.45K", 8450.0, "C14892"),
        ("12.1K", 12100.0, "C123417"),
        ("17.4K", 17400.0, "C22819"),
        ("28K", 28000.0, "C22989"),
        ("102K", 102000.0, "C861068"),
    ]
    for _lbl, ohm_val, lcsc_exp in expected_e96:
        cand = find_bom_reconciliation_candidate(role="resistor", target_value_si=ohm_val, package_hint="0603", current_lcsc_id="C21190")
        assert cand is not None and cand["lcsc_id"] == lcsc_exp

    # Build a board with E96 resistor R10 (Value='8.45K' vs C21190 1kΩ) + pot VR1 updated to C34845 with stale DEVICE/ATTR
    proj = tmp_path / "e96_proj"
    _eprj3, esch_p, epcb_p = _make_dual_rail_project(proj, board_w_mil=1800.0, board_h_mil=1400.0, include_trimmer_mismatch=False)
    pcb_lines = epcb_p.read_text(encoding="utf-8").splitlines()
    dev_vr_uuid = "dev_vr_stale_001"
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": dev_vr_uuid}),
        _rec("META", "META", 2, {"title": "3296W-1-103LF", "attributes": {"Supplier Part": "C25804", "Manufacturer Part": "3296W-1-103LF", "Value": "10kΩ", "LCSC Part Name": "10kΩ 3296W-1-103LF"}}),
    ] + pcb_lines
    tk = 500
    # R10 with schematic nominal 8.45K vs PCB C21190 (1kΩ)
    pcb_lines.append(_rec("COMPONENT", "pc_r10", tk, {"layerId": 1, "x": 600.0, "y": 900.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "R10", "Value": "8.45K", "Footprint": "C0603", "Supplier Part": "C21190", "LCSC Part Name": "1K 1% 0603"}}))
    pcb_lines.append(_rec("PAD", "pc_r10_p1", tk + 1, {"layerId": 1, "num": "1", "netName": "VCC_5V_TEST", "centerX": 570.0, "centerY": 900.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}))
    pcb_lines.append(_rec("PAD", "pc_r10_p2", tk + 2, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 630.0, "centerY": 900.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}))
    # VR1 updated to C34845 + 20kΩ, but with stale DEVICE LCSC Part Name and superseded historical ATTR
    pcb_lines.append(_rec("COMPONENT", "pc_vr1", tk + 3, {"layerId": 1, "x": 1100.0, "y": 900.0, "angle": 0.0, "footprintName": "3296W", "attrs": {"Designator": "VR1", "Device": dev_vr_uuid, "Value": "20kΩ", "Supplier Part": "C34845", "Manufacturer Part": "3296W-1-203LF"}}))
    pcb_lines.append(_rec("ATTR", "vr_sp_old", tk + 4, {"parentId": "pc_vr1", "key": "Supplier Part", "value": "C25804", "valueVisible": False}))
    pcb_lines.append(_rec("ATTR", "vr_sp_new", tk + 5, {"parentId": "pc_vr1", "key": "Supplier Part", "value": "C34845", "valueVisible": False}))
    pcb_lines.append(_rec("ATTR", "vr_lpn_old", tk + 6, {"parentId": "pc_vr1", "key": "LCSC Part Name", "value": "10kΩ 3296W-1-103LF", "valueVisible": False}))
    pcb_lines.append(_rec("PAD", "pc_vr1_p1", tk + 7, {"layerId": 1, "num": "1", "netName": "VCC_5V_TEST", "centerX": 1050.0, "centerY": 900.0, "shapeType": "RECT", "width": 35.0, "height": 35.0, "holeDiameter": 30.0}))
    pcb_lines.append(_rec("PAD", "pc_vr1_p2", tk + 8, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 1100.0, "centerY": 900.0, "shapeType": "RECT", "width": 35.0, "height": 35.0, "holeDiameter": 30.0}))
    pcb_lines.append(_rec("PAD", "pc_vr1_p3", tk + 9, {"layerId": 1, "num": "3", "netName": "GND", "centerX": 1150.0, "centerY": 900.0, "shapeType": "RECT", "width": 35.0, "height": 35.0, "holeDiameter": 30.0}))
    epcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    # Sanitize syncs VR1's DEVICE & stale ATTRs -> VR1 mismatch disappears, leaving only R10 E96 mismatch
    sanitize_v3_schema_files(esch_p, epcb_p)
    doc1 = parse_epcb2(epcb_p)
    vr1 = next(c for c in doc1.components.values() if c.designator == "VR1")
    assert "3296W-1-203LF" in (vr1.attrs.get("LCSC Part Name") or "")
    rlc1 = [f for f in run_rlc_parameter_audit(doc1, _build_pad_to_comp(doc1)[0]) if f.code == "BOM_VALUE_MPN_MISMATCH"]
    assert [f.designators[0] for f in rlc1] == ["R10"]

    spec = build_bom_reconciliation_spec(doc1, rlc1[0].metrics, "R10")
    assert spec is not None and spec["new_lcsc_id"] == "C14892"
    assert "0603WAF8451T5E" in spec["attr_updates"]["LCSC Part Name"]

    # Plan + execute BOM reconciliation for R10
    plan = plan_board_reshape(proj)
    r10_items = [it for it in plan["items"] if "BOM_VALUE_MPN_MISMATCH" in (it.get("finding_codes") or ())]
    assert len(r10_items) == 1
    out_dir = tmp_path / "e96_out"
    execute_board_reshape(proj, out_dir, plan_dict=plan, confirmed=True, approved_item_ids=[r10_items[0]["item_id"]], validate_erc_drc=False)
    doc2 = parse_epcb2(out_dir / "patched_project" / "pcb" / "PCB1.epcb2")
    assert not [f for f in run_rlc_parameter_audit(doc2, _build_pad_to_comp(doc2)[0]) if f.code == "BOM_VALUE_MPN_MISMATCH"]


def test_strict_zero_via_and_zero_pad_silkscreen_enforcement(tmp_path: Path) -> None:
    """auto_place_clean_silkscreen NEVER leaves any designator overlapping any via (+4.0 mil) or pad (+4.0 mil)."""
    from shapely.geometry import Point
    from rf_pilot.eprj3.geometry import via_to_geometry

    pcb_p = tmp_path / "src" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_via_blk"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1400.0, 900.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]
    for des, cx, cy in (("C14", 300.0, 450.0), ("C10", 460.0, 450.0), ("C8", 620.0, 450.0), ("R11", 780.0, 450.0), ("R14", 940.0, 450.0)):
        cid = f"c_{des}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": des}}))
        # Intentionally place designator on top of a via directly above the part, plus add flanking vias on top & bottom
        lines.append(_rec("ATTR", f"a_{des}", tk + 1, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": cx - 25.0, "y": cy + 36.0, "fontSize": 40.0, "strokeWidth": 6.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{cid}_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "VCC", "centerX": cx - 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        lines.append(_rec("PAD", f"{cid}_p2", tk + 3, {"layerId": 1, "num": "2", "netName": "GND", "centerX": cx + 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        lines.append(_rec("VIA", f"v_top_{des}", tk + 4, {"netName": "GND", "centerX": cx, "centerY": cy + 48.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
        lines.append(_rec("VIA", f"v_bot_{des}", tk + 5, {"netName": "GND", "centerX": cx, "centerY": cy - 48.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
        tk += 6

    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)
    assert res["pcb_silkscreen_collisions_after"] == 0
    assert res["remaining_pad_overlaps"] == 0
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            dp = designator_text_polygon(rec.data)
            assert dp is not None
            for v in doc.vias.values():
                assert not dp.intersects(via_to_geometry(v).buffer(4.0))
            for p in doc.pads.values():
                assert not dp.intersects(pad_to_geometry(p).buffer(4.0))
                assert Point(p.center_x, p.center_y).distance(dp) > 0.0


def test_relocate_port_strings_dedups_and_avoids_comp_body(tmp_path: Path) -> None:
    """relocate_misplaced_port_strings deduplicates stacked identical labels and moves labels off component bodies."""
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.rf_board_polish import relocate_misplaced_port_strings
    from shapely.geometry import box as sbox

    pcb_p = tmp_path / "src" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_str_dedup"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1200.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "c_j1", 10, {"layerId": 1, "x": 220.0, "y": 400.0, "angle": 0.0, "footprintName": "SMA", "attrs": {"Designator": "J1"}}),
        _rec("PAD", "c_j1_p1", 11, {"layerId": 1, "num": "1", "netName": "RF_SIG", "centerX": 220.0, "centerY": 400.0, "shapeType": "RECT", "width": 40.0, "height": 40.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_c4", 12, {"layerId": 1, "x": 520.0, "y": 400.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "C4"}}),
        _rec("PAD", "c_c4_p1", 13, {"layerId": 1, "num": "1", "netName": "RF_SIG", "centerX": 489.0, "centerY": 400.0, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_c4_p2", 14, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 551.0, "centerY": 400.0, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}),
        # Duplicate RF 50R strings near J1 + module label overlapping C4
        _rec("STRING", "s_rf1", 20, {"layerId": 3, "text": "RF 50R", "x": 180.0, "y": 465.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_rf2", 21, {"layerId": 3, "text": "RF 50R", "x": 200.0, "y": 465.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_amp", 22, {"layerId": 3, "text": "AMP_STAGE", "x": 495.0, "y": 388.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = relocate_misplaced_port_strings(doc, patcher)
    assert any(it.get("deduplicated") for it in res["relocated"])
    assert "s_rf2" not in {rid for (rt, rid) in doc.compacted_records if rt == "STRING"}
    amp_poly = _string_text_polygon(doc.compacted_records[("STRING", "s_amp")].data)
    assert amp_poly is not None
    c4_box = sbox(470.0, 380.0, 570.0, 420.0)
    assert not amp_poly.intersects(c4_box)


def test_epcb2_embedded_symbol_schema_required_backfill(tmp_path: Path) -> None:
    """sanitize_v3_schema_files backfills missing SCHEMA_REQUIRED booleans inside embedded SYMBOL docs of .epcb2."""
    epcb = tmp_path / "PCB1.epcb2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_emb_pcb_1"}),
        _rec("META", "META", 2, {"title": "TEST_SYM", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("TEXT", "txt1", 4, {"x": 0.0, "y": 10.0, "value": "U?", "fontSize": 10}),
        _rec("PIN", "pin1", 5, {"partId": "p1", "x": -20.0, "y": 0.0, "length": 10, "rotation": 180}),
        _rec("POLY", "poly1", 6, {"points": [0, 0, 10, 0, 10, 10, 0, 0]}),
        _rec("RECT", "rect1", 7, {"dotX1": -10, "dotY1": -10, "dotX2": 10, "dotY2": 10}),
        _rec("BEZIER", "bez1", 8, {"points": [0, 0, 5, 5, 10, 0]}),
        _rec("DOCHEAD", "DOCHEAD", 9, {"docType": "PCB", "uuid": "pcb_emb_1"}),
        _rec("META", "META", 10, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
    ]
    epcb.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sanitize_v3_schema_files(None, epcb)
    out = epcb.read_text(encoding="utf-8").splitlines()
    parsed = {json.loads(ln.split("||", 1)[0])["id"]: json.loads(ln.split("||", 1)[1].removesuffix("|")) for ln in out if "||" in ln}
    assert parsed["txt1"]["strikeout"] is False
    assert parsed["pin1"]["locked"] is False
    assert parsed["rect1"]["locked"] is False
    assert parsed["bez1"]["locked"] is False
    assert parsed["poly1"]["locked"] is False and parsed["poly1"]["closed"] is True


def test_router_astar_zero_90deg_bends_and_l2_via_bridge_over_l1_trace(tmp_path: Path) -> None:
    """router_astar avoids 0-mil L1 foreign trace crossings via L2 vias and produces 0 sharp 90-deg bends."""
    from shapely.geometry import LineString
    from rf_pilot.engine.router_astar import _AStarCoreRouter, _count_90deg_bends, chamfer_90deg_bends

    pcb_p = tmp_path / "src" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_astar_90"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "2", 4, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1200.0, 900.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        # Vertical foreign trace blocking Layer 1 completely from y=100..850
        _rec("LINE", "ln_blk", 10, {"layerId": 1, "netName": "SIG_OUT", "width": 12.0, "startX": 600.0, "startY": 100.0, "endX": 600.0, "endY": 850.0}),
        # Pre-existing sharp 90-deg elbow on SIG_ELBOW
        _rec("LINE", "ln_elb1", 11, {"layerId": 1, "netName": "SIG_ELBOW", "width": 10.0, "startX": 180.0, "startY": 200.0, "endX": 350.0, "endY": 200.0}),
        _rec("LINE", "ln_elb2", 12, {"layerId": 1, "netName": "SIG_ELBOW", "width": 10.0, "startX": 350.0, "startY": 200.0, "endX": 350.0, "endY": 320.0}),
        # Two SIG_SHDN pads on Layer 1 separated by SIG_OUT
        _rec("COMPONENT", "c1", 20, {"layerId": 1, "x": 380.0, "y": 500.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "R1"}}),
        _rec("PAD", "c1_p1", 21, {"layerId": 1, "num": "1", "netName": "SIG_SHDN", "centerX": 380.0, "centerY": 500.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c2", 22, {"layerId": 1, "x": 820.0, "y": 500.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "R2"}}),
        _rec("PAD", "c2_p1", 23, {"layerId": 1, "num": "1", "netName": "SIG_SHDN", "centerX": 820.0, "centerY": 500.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    router = _AStarCoreRouter(doc, grid_mil=10.0, routing_layers=(1, 2), min_clearance_mil=7.0)
    res = router.route_net_steiner("SIG_SHDN", patcher, trace_width_mil=8.0, high_speed=False)
    assert res["routed"] is True
    assert len(res["vias"]) >= 2

    blk_ls = LineString([(600.0, 100.0), (600.0, 850.0)]).buffer(6.0)
    shdn_lines = [ln for ln in doc.lines.values() if ln.net_name == "SIG_SHDN"]
    assert _count_90deg_bends(shdn_lines) == 0
    for ln in shdn_lines:
        if ln.layer_id == 1:
            assert not LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).buffer(4.0).intersects(blk_ls)

    ch = chamfer_90deg_bends(doc, patcher, routed_line_ids={"ln_elb1", "ln_elb2"})
    assert ch["chamfered_count"] == 1
    assert ch["routed_90deg_bends"] == 0

    # Verify chamfer_90deg_bends does NOT detach traces meeting at a pad/via vertex
    p_x, p_y = 380.0, 500.0
    id_a = patcher.add_line("SIG_SHDN", 1, p_x - 80.0, p_y, p_x, p_y, 8.0)
    id_b = patcher.add_line("SIG_SHDN", 1, p_x, p_y, p_x, p_y - 80.0, 8.0)
    from rf_pilot.eprj3.parser import LinePrimitive
    doc.lines[id_a] = LinePrimitive(id_a, 9901, "SIG_SHDN", 1, p_x - 80.0, p_y, p_x, p_y, 8.0)
    doc.lines[id_b] = LinePrimitive(id_b, 9902, "SIG_SHDN", 1, p_x, p_y, p_x, p_y - 80.0, 8.0)
    ch_pad = chamfer_90deg_bends(doc, patcher, routed_line_ids={id_a, id_b})
    assert ch_pad["chamfered_count"] == 0
    assert id_a in doc.lines and id_b in doc.lines


def test_expand_board_outline_tombstones_old_outlines_and_expands_pours(tmp_path: Path) -> None:
    """expand_board_outline_for_fit tombstones ALL superseded L11 outlines and expands board-wide GND pours."""
    from rf_pilot.engine.board_expansion import expand_board_outline_for_fit
    from rf_pilot.eprj3.geometry import parse_complex_polygon

    pcb_p = tmp_path / "src" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    ring = [20.0, 20.0, "L", 980.0, 20.0, "L", 980.0, 780.0, "L", 20.0, 780.0]
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_exp_out"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "2", 3, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True}),
        _rec("LAYER", "11", 4, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out_old_poly", 5, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("LINE", "out_old_line", 6, {"layerId": 11, "netName": "", "width": 10.0, "startX": 0.0, "startY": 0.0, "endX": 1000.0, "endY": 0.0}),
        _rec("POUR", "pour_gnd", 7, {"layerId": 2, "netName": "GND", "name": "BOT_GND", "width": 1, "order": 0, "path": [ring], "pourType": {"pourType": "SOLID", "fineness": 8}}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)

    exp1 = expand_board_outline_for_fit(doc, patcher, 150.0)
    exp2 = expand_board_outline_for_fit(doc, patcher, 150.0)
    assert exp1["expanded"] and exp2["expanded"]

    out_dir = tmp_path / "out_exp"
    out_epcb = patcher.write_to_project(out_dir)
    doc2 = parse_epcb2(out_epcb)

    active_l11 = [
        (rt, rid) for (rt, rid), rec in doc2.compacted_records.items()
        if isinstance(rec.data, dict) and (int(rec.data.get("layerId", 0) or 0) == 11 or str(rec.data.get("polyType") or "") == "BOARD_OUTLINE")
    ]
    assert len(active_l11) == 1
    bpoly2 = build_board_outline_polygon(doc2)
    assert bpoly2 is not None and bpoly2.geom_type == "Polygon"
    assert (bpoly2.bounds[2] - bpoly2.bounds[0]) >= 1250.0 or (bpoly2.bounds[3] - bpoly2.bounds[1]) >= 1050.0
    pour_pg = parse_complex_polygon(doc2.pours["pour_gnd"].path)
    assert pour_pg is not None and pour_pg.area > 950000.0


def test_relocate_port_strings_inside_expanded_board_and_clear_of_rf_traces(tmp_path: Path) -> None:
    """relocate_misplaced_port_strings keeps INPUT/OUTPUT/RF inside expanded board and clear of RF traces."""
    from shapely.geometry import LineString
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.rf_board_polish import relocate_misplaced_port_strings

    pcb_p = tmp_path / "src" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_port_trace"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1400.0, 900.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "c_j1", 10, {"layerId": 1, "x": 180.0, "y": 450.0, "angle": 0.0, "footprintName": "SMA", "attrs": {"Designator": "J1"}}),
        _rec("PAD", "c_j1_p1", 11, {"layerId": 1, "num": "1", "netName": "RF_IN", "centerX": 180.0, "centerY": 450.0, "shapeType": "RECT", "width": 40.0, "height": 40.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_j2", 12, {"layerId": 1, "x": 1220.0, "y": 450.0, "angle": 0.0, "footprintName": "SMA", "attrs": {"Designator": "J2"}}),
        _rec("PAD", "c_j2_p1", 13, {"layerId": 1, "num": "1", "netName": "RF_OUT", "centerX": 1220.0, "centerY": 450.0, "shapeType": "RECT", "width": 40.0, "height": 40.0, "holeDiameter": 0.0}),
        _rec("LINE", "tr_rf_in", 14, {"layerId": 1, "netName": "RF_IN", "width": 14.0, "startX": 180.0, "startY": 450.0, "endX": 620.0, "endY": 450.0}),
        # Strings outside board or sitting right on top of RF_IN trace
        _rec("STRING", "s_in", 20, {"layerId": 3, "text": "INPUT", "x": -40.0, "y": 450.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_out", 21, {"layerId": 3, "text": "OUTPUT", "x": 1430.0, "y": 450.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_rf", 22, {"layerId": 3, "text": "RF", "x": 300.0, "y": 442.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = relocate_misplaced_port_strings(doc, patcher)
    assert res["relocated_count"] == 3

    bpoly = build_board_outline_polygon(doc)
    assert bpoly is not None
    safe_b = bpoly.buffer(-14.5)
    rf_tr = LineString([(180.0, 450.0), (620.0, 450.0)]).buffer(12.0)
    for sid in ("s_in", "s_out", "s_rf"):
        sp = _string_text_polygon(doc.compacted_records[("STRING", sid)].data)
        assert sp is not None
        assert safe_b.contains(sp)
        assert not sp.intersects(rf_tr)


def test_shared_device_not_poisoned_by_single_synced_resistor(tmp_path: Path) -> None:
    """Shared DEVICE META must never be overwritten when siblings share dev_id with different Values/empty Supplier Part."""
    proj = tmp_path / "shared_dev_proj"
    _eprj3, esch_p, epcb_p = _make_dual_rail_project(proj, board_w_mil=1800.0, board_h_mil=1400.0, include_trimmer_mismatch=False)
    shared_dev = "dev_shared_res_001"
    unshared_dev = "dev_unshared_res_002"
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": shared_dev}),
        _rec("META", "META", 2, {"title": "RES_0603", "attributes": {"Supplier Part": "", "Value": ""}}),
        _rec("DOCHEAD", "DOCHEAD", 3, {"docType": "DEVICE", "uuid": unshared_dev}),
        _rec("META", "META", 4, {"title": "OLD_RES", "attributes": {"Supplier Part": "C21190", "Manufacturer Part": "OLD", "Value": "1kΩ", "LCSC Part Name": "1kΩ OLD"}}),
    ] + epcb_p.read_text(encoding="utf-8").splitlines()

    tk = 700
    pcb_lines.extend([
        _rec("COMPONENT", "pc_r1s", tk, {"layerId": 1, "x": 400.0, "y": 900.0, "angle": 0.0, "attrs": {"Designator": "R11", "Device": shared_dev, "Value": "8.45K", "Supplier Part": ""}}),
        _rec("COMPONENT", "pc_r5s", tk + 1, {"layerId": 1, "x": 520.0, "y": 900.0, "angle": 0.0, "attrs": {"Designator": "R15", "Device": shared_dev, "Value": "1kΩ", "Supplier Part": "C21190", "Manufacturer Part": "0603WAF1001T5E"}}),
        _rec("COMPONENT", "pc_r12s", tk + 2, {"layerId": 1, "x": 640.0, "y": 900.0, "angle": 0.0, "attrs": {"Designator": "R22", "Device": shared_dev, "Value": "102K", "Supplier Part": ""}}),
        _rec("COMPONENT", "pc_r9u", tk + 3, {"layerId": 1, "x": 760.0, "y": 900.0, "angle": 0.0, "attrs": {"Designator": "R29", "Device": unshared_dev, "Value": "2kΩ", "Supplier Part": "C22975", "Manufacturer Part": "0603WAF2001T5E", "LCSC Part Name": "1kΩ OLD"}}),
    ])
    epcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    sanitize_v3_schema_files(esch_p, epcb_p)
    out_lines = epcb_p.read_text(encoding="utf-8").splitlines()
    cur_dev = ""
    dev_meta: dict[str, dict[str, str]] = {}
    for ln in out_lines:
        if "||" not in ln:
            continue
        hd_s, bd_s = ln.split("||", 1)
        if bd_s.strip() in ("", "|"):
            continue
        hd = json.loads(hd_s)
        bd = json.loads(bd_s.removesuffix("|"))
        if hd.get("type") == "DOCHEAD":
            cur_dev = str(bd.get("uuid") or "") if bd.get("docType") == "DEVICE" else ""
        elif hd.get("type") == "META" and cur_dev:
            dev_meta[cur_dev] = dict(bd.get("attributes") or {})

    assert dev_meta[shared_dev].get("Supplier Part") == ""
    assert dev_meta[shared_dev].get("Value") == ""
    assert dev_meta[unshared_dev].get("Supplier Part") == "C22975"
    assert dev_meta[unshared_dev].get("Value") == "2kΩ"


def test_bom_3way_sync_updates_lcsc_part_name_on_sch_and_pcb(tmp_path: Path) -> None:
    """bom_3way_sync updates stale LCSC Part Name on BOTH SCH and PCB so BOM_VALUE_MPN_MISMATCH stays 0."""
    from rf_pilot.engine.analog_dfm_audit import _build_pad_to_comp
    from rf_pilot.engine.reshape_executor import execute_board_reshape
    from rf_pilot.engine.rlc_audit import run_rlc_parameter_audit
    from rf_pilot.eprj3.sch_parser import parse_esch2

    proj = tmp_path / "sync_lpn_proj"
    _eprj3, _esch_p, epcb_p = _make_dual_rail_project(proj, board_w_mil=1800.0, board_h_mil=1400.0, include_trimmer_mismatch=True)
    doc = parse_epcb2(epcb_p)
    vr1 = next(c for c in doc.components.values() if c.designator == "VR1")
    patcher_pre = SafeEpcb2Patcher(doc)
    patcher_pre.update_component_attrs(vr1, {"LCSC Part Name": "10kΩ 500mW ±10%"})
    proj_pre = tmp_path / "sync_lpn_proj_pre"
    patcher_pre.write_to_project(proj_pre)
    doc_pre = parse_epcb2(proj_pre / "pcb" / "PCB1.epcb2")
    vr1_pre = next(c for c in doc_pre.components.values() if c.designator == "VR1")
    assert "10k" in (vr1_pre.attrs.get("LCSC Part Name") or "").lower()

    out_dir = tmp_path / "sync_lpn_out"
    plan_dict = {
        "items": [{
            "item_id": "SYNC_VR1_20K",
            "automatable": True,
            "execution_mode": "bom_3way_sync",
            "title": "Sync VR1 to 20kΩ",
            "finding_codes": ["BOM_VALUE_MPN_MISMATCH"],
            "params": {
                "designator": "VR1",
                "value": "20kΩ",
                "lcsc_id": "C34845",
                "mpn": "3296W-1-203LF",
                "manufacturer": "BOURNS",
                "jlcpcb_part_class": "Extended Part",
            },
        }],
    }
    res = execute_board_reshape(
        proj_pre,
        output_dir=out_dir,
        plan_dict=plan_dict,
        approved_item_ids=["SYNC_VR1_20K"],
        confirmed=True,
        validate_erc_drc=False,
    )
    assert res["executed"] is True
    assert res["status"] == "EXECUTED"
    out_proj = Path(res["patched_project_dir"])
    doc2 = parse_epcb2(out_proj / "pcb" / "PCB1.epcb2")
    vr1_p = next(c for c in doc2.components.values() if c.designator == "VR1")
    assert vr1_p.attrs.get("Supplier Part") == "C34845"
    assert vr1_p.attrs.get("LCSC Part Name") == "20kΩ 3296W-1-203LF"
    sdoc2 = parse_esch2(Path(res["patched_schematic_files"][0]))
    vr1_s = sdoc2.get_component("VR1")
    assert vr1_s is not None and vr1_s.attrs.get("LCSC Part Name") == "20kΩ 3296W-1-203LF"
    rlc_bom = [f for f in run_rlc_parameter_audit(doc2, _build_pad_to_comp(doc2)[0]) if f.code == "BOM_VALUE_MPN_MISMATCH" and "VR1" in f.designators]
    assert rlc_bom == []


def test_led_anode_intermediate_node_not_flagged_missing_series_resistor(tmp_path: Path) -> None:
    """LED_A_5V_PROT / LED_K_* intermediate nodes behind a series resistor must NOT emit LED_MISSING_SERIES_RESISTOR."""
    from rf_pilot.engine.analog_dfm_audit import _build_pad_to_comp
    from rf_pilot.engine.rlc_audit import run_rlc_parameter_audit

    pcb_p = tmp_path / "led_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_led_node"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("POLY", "out1", 4, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Valid LED with series resistor via LED_A_5V_PROT
        _rec("COMPONENT", "c_rled", 10, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "R_LED", "Value": "1.5kΩ"}}),
        _rec("PAD", "c_rled_1", 11, {"layerId": 1, "num": "1", "netName": "5V_PROT", "centerX": 170.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_rled_2", 12, {"layerId": 1, "num": "2", "netName": "LED_A_5V_PROT", "centerX": 230.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_d1", 13, {"layerId": 1, "x": 320.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "D1", "Value": "GREEN_LED", "DeviceName": "LED_0603_GREEN", "LCSC Part Name": "LED 0603"}}),
        _rec("PAD", "c_d1_1", 14, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 290.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_d1_2", 15, {"layerId": 1, "num": "2", "netName": "LED_A_5V_PROT", "centerX": 350.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        # Direct power-to-GND LED without series resistor must still trigger
        _rec("COMPONENT", "c_d2", 16, {"layerId": 1, "x": 520.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "D2", "Value": "RED_LED", "DeviceName": "LED_0603_RED", "LCSC Part Name": "LED 0603"}}),
        _rec("PAD", "c_d2_1", 17, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 490.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_d2_2", 18, {"layerId": 1, "num": "2", "netName": "5V_PROT", "centerX": 550.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    findings = run_rlc_parameter_audit(doc, _build_pad_to_comp(doc)[0])
    led_missing = [f for f in findings if f.code == "LED_MISSING_SERIES_RESISTOR"]
    assert [f.designators[0] for f in led_missing] == ["D2"]


def test_silkscreen_0deg_expanded_ring_avoids_ic_courtyard_and_6mil_pad(tmp_path: Path) -> None:
    """Small passive beside an IC & dense pads uses expanded 0° ring outside IC courtyard with >=6.0 mil pad clearance."""
    from rf_pilot.engine.preflight import designator_text_polygon
    from rf_pilot.engine.router_silkscreen import auto_place_clean_silkscreen
    from rf_pilot.eprj3.geometry import component_body_box, pad_to_geometry

    pcb_p = tmp_path / "silk_ic_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_silk_ic"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1200.0, 1200.0, 1200.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # IC U6 occupying [340..620, 420..620]
        _rec("COMPONENT", "c_u6", 10, {"layerId": 1, "x": 480.0, "y": 520.0, "angle": 0.0, "attrs": {"Designator": "U6"}}),
        _rec("ATTR", "c_u6_des", 11, {"parentId": "c_u6", "layerId": 3, "key": "Designator", "value": "U6", "x": 460.0, "y": 640.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
    ]
    tk = 12
    for idx in range(4):
        lines.append(_rec("PAD", f"c_u6_p{idx + 1}", tk + idx, {"layerId": 1, "num": str(idx + 1), "netName": f"N{idx}", "centerX": 360.0 + idx * 80.0, "centerY": 440.0, "shapeType": "RECT", "width": 30.0, "height": 50.0, "holeDiameter": 0.0}))
        lines.append(_rec("PAD", f"c_u6_p{idx + 5}", tk + 4 + idx, {"layerId": 1, "num": str(idx + 5), "netName": f"N{idx + 4}", "centerX": 360.0 + idx * 80.0, "centerY": 600.0, "shapeType": "RECT", "width": 30.0, "height": 50.0, "holeDiameter": 0.0}))
    # R11 tucked right beneath U6, with C5 blocking directly left and C15 blocking right
    lines.extend([
        _rec("COMPONENT", "c_r11", 30, {"layerId": 1, "x": 480.0, "y": 360.0, "angle": 0.0, "attrs": {"Designator": "R11"}}),
        _rec("ATTR", "c_r11_des", 31, {"parentId": "c_r11", "layerId": 3, "key": "Designator", "value": "R11", "x": 460.0, "y": 500.0, "angle": 90.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c_r11_1", 32, {"layerId": 1, "num": "1", "netName": "N0", "centerX": 450.0, "centerY": 360.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_r11_2", 33, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 510.0, "centerY": 360.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_c5", 40, {"layerId": 1, "x": 360.0, "y": 360.0, "angle": 0.0, "attrs": {"Designator": "C5"}}),
        _rec("ATTR", "c_c5_des", 41, {"parentId": "c_c5", "layerId": 3, "key": "Designator", "value": "C5", "x": 340.0, "y": 300.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c_c5_1", 42, {"layerId": 1, "num": "1", "netName": "N1", "centerX": 330.0, "centerY": 360.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_c5_2", 43, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 390.0, "centerY": 360.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
    ])
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)
    assert res["remaining_pad_overlaps"] == 0

    from shapely.geometry import box as sbox
    from shapely.ops import unary_union

    u6_body = sbox(*component_body_box(doc, doc.components["c_u6"]))
    pad_u = unary_union([pad_to_geometry(p) for p in doc.pads.values()])
    for cid in ("c_r11", "c_c5", "c_u6"):
        ad = next(r.data for r in doc.compacted_records.values() if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == cid and r.data.get("key") == "Designator")
        assert abs(float(ad.get("angle") or 0.0)) < 0.5
        poly = designator_text_polygon(ad)
        assert poly is not None
        assert float(poly.distance(pad_u)) >= 5.9
        if cid != "c_u6":
            assert not poly.intersects(u6_body)


def test_sync_pcb_bom_device_meta_no_shared_device_inheritance(tmp_path: Path) -> None:
    """clean_schematic_erc_issues + sync_pcb_bom_device_meta must never leak R_A's C21190 via shared DEVICE onto R_B (8.45K)."""
    from rf_pilot.engine.preflight import run_preflight_audit
    from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues, sync_pcb_bom_device_meta

    proj = tmp_path / "split_sync_proj"
    _eprj3, esch_p, epcb_p = _make_dual_rail_project(proj, board_w_mil=1800.0, board_h_mil=1400.0, include_trimmer_mismatch=False)
    shared_du = "dev_shared_0603_abc"

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": shared_du}),
        _rec("META", "META", 2, {"title": "RES_0603", "source": "", "attributes": {"Supplier Part": "", "Value": ""}}),
    ] + esch_p.read_text(encoding="utf-8").splitlines()
    # Put R_A (1kΩ, C21190) FIRST so previously first_sig kept shared_du on R_A!
    sch_lines.extend([
        _rec("COMPONENT", "sch_ra", 800, {"partId": "p_ra", "x": 300.0, "y": -500.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _rec("ATTR", "sch_ra_dev", 801, {"parentId": "sch_ra", "key": "Device", "value": shared_du, "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_ra_des", 802, {"parentId": "sch_ra", "key": "Designator", "value": "R_A", "keyVisible": False, "valueVisible": True}),
        _rec("ATTR", "sch_ra_uid", 803, {"parentId": "sch_ra", "key": "Unique ID", "value": "uid_ra", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_ra_val", 804, {"parentId": "sch_ra", "key": "Value", "value": "1kΩ", "keyVisible": False, "valueVisible": True}),
        _rec("ATTR", "sch_ra_sp", 805, {"parentId": "sch_ra", "key": "Supplier Part", "value": "C21190", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_ra_mpn", 806, {"parentId": "sch_ra", "key": "Manufacturer Part", "value": "0603WAF1001T5E", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_ra_lpn", 807, {"parentId": "sch_ra", "key": "LCSC Part Name", "value": "1kΩ 0603WAF1001T5E", "keyVisible": False, "valueVisible": False}),
        _rec("COMPONENT", "sch_rb", 810, {"partId": "p_rb", "x": 450.0, "y": -500.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _rec("ATTR", "sch_rb_dev", 811, {"parentId": "sch_rb", "key": "Device", "value": shared_du, "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_rb_des", 812, {"parentId": "sch_rb", "key": "Designator", "value": "R_B", "keyVisible": False, "valueVisible": True}),
        _rec("ATTR", "sch_rb_uid", 813, {"parentId": "sch_rb", "key": "Unique ID", "value": "uid_rb", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sch_rb_val", 814, {"parentId": "sch_rb", "key": "Value", "value": "8.45K", "keyVisible": False, "valueVisible": True}),
    ])
    esch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": shared_du}),
        _rec("META", "META", 2, {"title": "RES_0603", "source": "", "attributes": {"Supplier Part": "", "Value": ""}}),
    ] + epcb_p.read_text(encoding="utf-8").splitlines()
    pcb_lines.extend([
        _rec("COMPONENT", "pcb_ra", 900, {"layerId": 1, "x": 400.0, "y": 900.0, "angle": 0.0, "attrs": {"Designator": "R_A", "Unique ID": "uid_ra", "Device": shared_du, "Value": "1kΩ", "Supplier Part": "C21190", "Manufacturer Part": "0603WAF1001T5E"}}),
        _rec("PAD", "pcb_ra_1", 901, {"layerId": 1, "num": "1", "netName": "VCC_5V_TEST", "centerX": 370.0, "centerY": 900.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("PAD", "pcb_ra_2", 902, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 430.0, "centerY": 900.0, "shapeType": "RECT", "width": 32.0, "height": 34.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "pcb_rb", 903, {"layerId": 1, "x": 600.0, "y": 900.0, "angle": 90.0, "attrs": {"Designator": "R_B", "Unique ID": "uid_rb", "Device": shared_du, "Value": "8.45K"}}),
        _rec("ATTR", "pcb_rb_des", 904, {"parentId": "pcb_rb", "layerId": 3, "key": "Designator", "value": "R_B", "x": 750.0, "y": 843.0, "angle": 90.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "pcb_rb_1", 905, {"layerId": 1, "num": "1", "netName": "VCC_5V_TEST", "centerX": 600.0, "centerY": 870.0, "shapeType": "RECT", "width": 34.0, "height": 32.0, "holeDiameter": 0.0}),
        _rec("PAD", "pcb_rb_2", 906, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 600.0, "centerY": 930.0, "shapeType": "RECT", "width": 34.0, "height": 32.0, "holeDiameter": 0.0}),
    ])
    epcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    clean_schematic_erc_issues(esch_p)
    sync_pcb_bom_device_meta(epcb_p, [esch_p])

    doc_after = parse_epcb2(epcb_p)
    ra_p = next(c for c in doc_after.components.values() if c.designator == "R_A")
    rb_p = next(c for c in doc_after.components.values() if c.designator == "R_B")
    assert ra_p.attrs.get("Supplier Part") == "C21190"
    assert (rb_p.attrs.get("Supplier Part") or "") == ""

    pf = run_preflight_audit(doc_after)
    assert not [f for f in pf.findings if f.code == "BOM_VALUE_MPN_MISMATCH"]

    # Also verify rotated 90-degree R_B silkscreen chooses close-in 0-deg above/below rather than 150 mil 90-deg drift
    from shapely.geometry import Point
    patcher = SafeEpcb2Patcher(doc_after)
    auto_place_clean_silkscreen(doc_after, patcher)
    rb_ad = next(r.data for r in doc_after.compacted_records.values() if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == rb_p.id and r.data.get("key") == "Designator")
    assert abs(float(rb_ad.get("angle") or 0.0)) < 0.5
    assert designator_text_polygon(rb_ad).distance(Point(rb_p.x, rb_p.y)) <= 95.0


def test_lo_port_silkscreen_and_trace_avoidance_plus_zero_ambiguous_designators(tmp_path: Path) -> None:
    """Port silkscreen derives LO 50R/IF 50R, avoids traces, and auto_place_clean_silkscreen reports 0 ambiguous designators."""
    from shapely.geometry import LineString
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.dfm_thermal_fixer import apply_interface_polarity_silkscreen

    pcb_p = tmp_path / "lo_port" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_lo_port"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1000.0, 1400.0, 1000.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "c_jlo", 10, {"layerId": 1, "x": 200.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "J_LO", "FootprintName": "SMA-KE"}}),
        _rec("ATTR", "c_jlo_des", 11, {"parentId": "c_jlo", "layerId": 3, "key": "Designator", "value": "J_LO", "x": 180.0, "y": 580.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c_jlo_1", 12, {"layerId": 1, "num": "1", "netName": "LO", "centerX": 200.0, "centerY": 500.0, "shapeType": "RECT", "width": 45.0, "height": 45.0, "holeDiameter": 0.0}),
        _rec("PAD", "c_jlo_2", 13, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 200.0, "centerY": 440.0, "shapeType": "RECT", "width": 45.0, "height": 45.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_jrf", 14, {"layerId": 1, "x": 1180.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "J_RF", "FootprintName": "SMA-KE"}}),
        _rec("ATTR", "c_jrf_des", 15, {"parentId": "c_jrf", "layerId": 3, "key": "Designator", "value": "J_RF", "x": 1160.0, "y": 580.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c_jrf_1", 16, {"layerId": 1, "num": "1", "netName": "RF_OUT", "centerX": 1180.0, "centerY": 500.0, "shapeType": "RECT", "width": 45.0, "height": 45.0, "holeDiameter": 0.0}),
        _rec("LINE", "tr_rf", 17, {"layerId": 1, "netName": "RF_OUT", "width": 16.0, "startX": 700.0, "startY": 500.0, "endX": 1180.0, "endY": 500.0}),
        _rec("STRING", "s_rf_on_trace", 18, {"layerId": 3, "text": "RF", "x": 1020.0, "y": 490.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)

    pol_res = apply_interface_polarity_silkscreen(doc, patcher)
    lo_lbls = [lb for lb in pol_res["labels"] if lb["designator"] == "J_LO"]
    assert lo_lbls and lo_lbls[0]["text"] == "LO 50R"
    # Running again skips duplicate within 220 mil
    assert not [lb for lb in apply_interface_polarity_silkscreen(doc, patcher)["labels"] if lb["designator"] == "J_LO"]

    silk_res = auto_place_clean_silkscreen(doc, patcher)
    assert silk_res["ambiguous_designators_count"] == 0
    rf_str = _string_text_polygon(doc.compacted_records[("STRING", "s_rf_on_trace")].data)
    assert rf_str is not None and not rf_str.intersects(LineString([(700.0, 500.0), (1180.0, 500.0)]).buffer(10.0))


def test_e96_unset_lcsc_0603_resistors_populate_bom_3way_sync_p2(tmp_path: Path) -> None:
    """0603 E96 precision resistors with empty Supplier Part emit automatable P2 bom_3way_sync items."""
    from rf_pilot.engine.cost_down import build_cost_down_reshape_items

    pcb_p = tmp_path / "e96_unset" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_e96_unset"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("POLY", "out1", 4, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
    ]
    tk = 10
    for des, val, cx in (("R1", "1.62K", 200.0), ("R2", "8.45K", 400.0), ("R3", "102K", 600.0)):
        lines.extend([
            _rec("COMPONENT", f"c_{des}", tk, {"layerId": 1, "x": cx, "y": 400.0, "angle": 0.0, "attrs": {"Designator": des, "Value": val, "Supplier Footprint": "0603", "Tolerance": "1%"}}),
            _rec("PAD", f"c_{des}_1", tk + 1, {"layerId": 1, "num": "1", "netName": "RF_BIAS", "centerX": cx - 30.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
            _rec("PAD", f"c_{des}_2", tk + 2, {"layerId": 1, "num": "2", "netName": "GND", "centerX": cx + 30.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 34.0, "holeDiameter": 0.0}),
        ])
        tk += 3
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    items, _ = build_cost_down_reshape_items(doc)
    by_des = {it["designators"][0]: it for it in items if it.get("execution_mode") == "bom_3way_sync"}
    assert by_des["R1"]["params"]["lcsc_id"] == "C22844"
    assert by_des["R2"]["params"]["lcsc_id"] == "C14892"
    assert by_des["R3"]["params"]["lcsc_id"] == "C861068"
    assert all(by_des[d]["tier"] == "P2_OPTIMIZE" and by_des[d]["automatable"] is True for d in ("R1", "R2", "R3"))


def test_router_astar_eliminates_open_space_90deg_diag_and_l_bends(tmp_path: Path) -> None:
    """chamfer_90deg_bends removes open-space +45/-45 90° junctions and L-turns outside pad copper."""
    from rf_pilot.engine.router_astar import chamfer_90deg_bends

    pcb_p = tmp_path / "bends90" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_bends"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("POLY", "out1", 4, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1200.0, 1600.0, 1200.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # +45/-45 meeting at 90 deg: (685, 280)->(705, 300)->(680, 325)
        _rec("LINE", "l_d1", 10, {"layerId": 1, "netName": "SIG_A", "width": 8.0, "startX": 685.0, "startY": 280.0, "endX": 705.0, "endY": 300.0}),
        _rec("LINE", "l_d2", 11, {"layerId": 1, "netName": "SIG_A", "width": 8.0, "startX": 705.0, "startY": 300.0, "endX": 680.0, "endY": 325.0}),
        # Open-space L-turn: (1260, 220)->(1260, 280)->(1320, 280)
        _rec("LINE", "l_o1", 12, {"layerId": 1, "netName": "SIG_B", "width": 8.0, "startX": 1260.0, "startY": 220.0, "endX": 1260.0, "endY": 280.0}),
        _rec("LINE", "l_o2", 13, {"layerId": 1, "netName": "SIG_B", "width": 8.0, "startX": 1260.0, "startY": 280.0, "endX": 1320.0, "endY": 280.0}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = chamfer_90deg_bends(doc, patcher)
    assert res["chamfered_count"] >= 2
    assert res["routed_90deg_bends"] == 0


def test_gnd_stitching_via_clearance_against_th_pad_and_circle_silkscreen(tmp_path: Path) -> None:
    """Stitching vias enforce pad_outer_r + via_r + 8 mil against same-net GND TH pads and >= 5 mil from CIRCLE/ARC/LINE silkscreen."""
    from rf_pilot.engine.bom_reconcile import add_collision_free_gnd_stitching_vias

    pcb_p = tmp_path / "stitch_clr" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_stitch_clr"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "2", 4, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True}),
        _rec("LAYER", "3", 5, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 6, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 7, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1200.0, 1200.0, 1200.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        _rec("POUR", "g1", 8, {"layerId": 1, "netName": "GND", "path": [[20, 20, "L", 1180, 20, 1180, 1180, 20, 1180, 20, 20]]}),
        _rec("POUR", "g2", 9, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 1180, 20, 1180, 1180, 20, 1180, 20, 20]]}),
        _rec("COMPONENT", "u_th", 10, {"layerId": 1, "x": 600.0, "y": 600.0, "angle": 0.0, "attrs": {"Designator": "J1"}}),
        _rec("PAD", "u_th_gnd", 11, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 600.0, "centerY": 600.0, "defaultPad": {"type": "ELLIPSE", "width": 70.0, "height": 70.0}, "hole": {"type": "ELLIPSE", "width": 35.0, "height": 35.0}}),
        # Pin-1 CIRCLE marker on Layer 3 + existing isolated NORMAL GND via sitting right on it
        _rec("CIRCLE", "pin1_dot", 12, {"layerId": 3, "cx": 400.0, "cy": 400.0, "r": 12.0, "strokeWidth": 6.0}),
        _rec("VIA", "bad_via", 13, {"centerX": 405.0, "centerY": 400.0, "netName": "GND", "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = add_collision_free_gnd_stitching_vias(doc, patcher, target_mm2_per_via=200.0)
    assert res["vias_added"] >= 1
    assert len(res["nudged_silkscreen_vias"]) == 1
    th_r = 0.5 * math.hypot(70.0, 70.0)
    via_r = 0.5 * 23.622
    for v in doc.vias.values():
        # Every GND via must stay >= th_r + via_r + 8.0 from same-net GND TH pad AND >= 5.0 + via_r from Pin-1 dot edge
        assert math.hypot(v.center_x - 600.0, v.center_y - 600.0) >= th_r + via_r + 7.9
        assert math.hypot(v.center_x - 400.0, v.center_y - 400.0) >= 12.0 + 3.0 + via_r + 4.9


def test_port_string_prefers_host_connector_over_ic_and_pkg_sync_updates_sch(tmp_path: Path) -> None:
    """Port string stays near host connector vs IC; resistor package upgrade syncs SCH Footprint + Supplier Footprint."""
    from shapely.geometry import Point
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.rf_board_polish import upgrade_resistor_package_and_bom
    from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues, sync_pcb_bom_device_meta
    from rf_pilot.eprj3.sch_parser import parse_esch2

    proj_dir = tmp_path / "port_and_pkg"
    esch_p = proj_dir / "schematic" / "P1.esch2"
    pcb_p = proj_dir / "pcb" / "PCB1.epcb2"
    esch_p.parent.mkdir(parents=True, exist_ok=True)
    pcb_p.parent.mkdir(parents=True, exist_ok=True)

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": "dev_r0603"}),
        _rec("META", "META", 2, {"title": "R0603", "source": "", "attributes": {"Footprint": "fp_0603_old", "Value": "51.1Ω", "Supplier Footprint": "0603"}}),
        _rec("DOCHEAD", "DOCHEAD", 3, {"docType": "SCH_PAGE", "uuid": "pg1"}),
        _rec("META", "META", 4, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 5, {"originX": 0, "originY": 0, "gridSize": 10, "width": 1169, "height": 827}),
        _rec("COMPONENT", "sch_r1", 10, {"partId": "p_r1", "x": 300.0, "y": -400.0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _rec("ATTR", "sr1_dev", 11, {"parentId": "sch_r1", "key": "Device", "value": "dev_r0603", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sr1_des", 12, {"parentId": "sch_r1", "key": "Designator", "value": "R1", "keyVisible": False, "valueVisible": True}),
        _rec("ATTR", "sr1_uid", 13, {"parentId": "sch_r1", "key": "Unique ID", "value": "uid_r1", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sr1_fp", 14, {"parentId": "sch_r1", "key": "Footprint", "value": "fp_0603_old", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sr1_sfp", 15, {"parentId": "sch_r1", "key": "Supplier Footprint", "value": "0603", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "sr1_val", 16, {"parentId": "sch_r1", "key": "Value", "value": "51.1Ω", "keyVisible": False, "valueVisible": True}),
    ]
    esch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_pp"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1200.0, 1400.0, 1200.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Active IC U1 at (700, 750) vs Host Connector U2 at (700, 350); STRING "IF" sitting on U2 pad so it must relocate near U2, NOT drift to U1!
        _rec("COMPONENT", "c_u1", 10, {"layerId": 1, "x": 700.0, "y": 750.0, "angle": 0.0, "attrs": {"Designator": "U1", "Value": "MIXER_IC"}}),
        _rec("PAD", "u1_p1", 11, {"layerId": 1, "num": "1", "netName": "IF", "centerX": 670.0, "centerY": 750.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "u1_p2", 12, {"layerId": 1, "num": "2", "netName": "LO", "centerX": 730.0, "centerY": 750.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "u1_p3", 13, {"layerId": 1, "num": "3", "netName": "RF", "centerX": 700.0, "centerY": 780.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("PAD", "u1_p4", 14, {"layerId": 1, "num": "4", "netName": "GND", "centerX": 700.0, "centerY": 720.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "c_u2", 15, {"layerId": 1, "x": 700.0, "y": 350.0, "angle": 0.0, "attrs": {"Designator": "J_IF", "FootprintName": "SMA-KE"}}),
        _rec("PAD", "u2_p1", 16, {"layerId": 1, "num": "1", "netName": "IF", "centerX": 700.0, "centerY": 350.0, "shapeType": "RECT", "width": 45.0, "height": 45.0, "holeDiameter": 0.0}),
        _rec("STRING", "s_if", 17, {"layerId": 3, "text": "IF", "x": 695.0, "y": 345.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.0, "origin": "LEFT_BOTTOM"}),
        # R1 to upgrade 0603 -> 1206
        _rec("COMPONENT", "c_r1", 20, {"layerId": 1, "x": 300.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "R1", "Unique ID": "uid_r1", "Value": "51.1Ω", "Supplier Footprint": "0603", "Footprint": "fp_0603_old"}}),
        _rec("PAD", "r1_p1", 21, {"layerId": 1, "num": "1", "netName": "IF", "centerX": 265.0, "centerY": 500.0, "shapeType": "RECT", "width": 30.0, "height": 32.0, "holeDiameter": 0.0}),
        _rec("PAD", "r1_p2", 22, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 335.0, "centerY": 500.0, "shapeType": "RECT", "width": 30.0, "height": 32.0, "holeDiameter": 0.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    auto_place_clean_silkscreen(doc, patcher)
    if_poly = _string_text_polygon(doc.compacted_records[("STRING", "s_if")].data)
    assert if_poly is not None
    assert if_poly.centroid.distance(Point(700.0, 350.0)) < if_poly.centroid.distance(Point(700.0, 750.0))

    upg = upgrade_resistor_package_and_bom(
        doc, patcher, None,
        {"designator": "R1", "target_package": "1206", "lcsc_id": "C17989", "mpn": "1206W4F511JT5E", "value": "51.1Ω"},
    )
    assert upg["applied"] is True and upg["footprint_uuid"]
    out_dir = tmp_path / "port_and_pkg_out"
    out_pcb = patcher.write_to_project(out_dir)
    out_esch = out_dir / "schematic" / "P1.esch2"
    clean_schematic_erc_issues(out_esch)
    sync_pcb_bom_device_meta(out_pcb, [out_esch])

    sdoc_after = parse_esch2(out_esch)
    r1_sch = sdoc_after.get_component("R1")
    assert r1_sch is not None
    assert str(r1_sch.child_attrs["Supplier Footprint"][1]) == "1206"
    assert str(r1_sch.child_attrs["Footprint"][1]) == upg["footprint_uuid"]


def test_left_edge_tall_header_places_inside_and_passive_preserves_own_box(tmp_path: Path) -> None:
    """Left-edge tall header falls back cleanly inside board; crowded passive uses compact/90° without clipping own silk box."""
    pcb_p = tmp_path / "edge_hdr_and_own" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_ehdr"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1000.0, 1200.0, 1000.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Left-edge tall header H1 near x=45, spanning y=120..880 (blocked top/bottom by board margin & left by x<0)
        _rec("COMPONENT", "c_h1", 10, {"layerId": 1, "x": 45.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "J_EDGE", "FootprintName": "HDR-1X6"}}),
        _rec("ATTR", "c_h1_des", 11, {"parentId": "c_h1", "layerId": 3, "key": "Designator", "value": "J_EDGE", "x": 45.0, "y": 500.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "h1_p1", 12, {"layerId": 12, "num": "1", "netName": "N1", "centerX": 45.0, "centerY": 880.0, "defaultPad": {"type": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"type": "ELLIPSE", "width": 32.0, "height": 32.0}}),
        _rec("PAD", "h1_p2", 13, {"layerId": 12, "num": "2", "netName": "N2", "centerX": 45.0, "centerY": 120.0, "defaultPad": {"type": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"type": "ELLIPSE", "width": 32.0, "height": 32.0}}),
        # Passive C7 with a small Layer-3 silkscreen box and foreign pads close above/below so compact 28-30 mil or 90° keeps own box clear
        _rec("COMPONENT", "c_c7", 20, {"layerId": 1, "x": 600.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "C7", "Value": "100nF", "Supplier Footprint": "0603"}}),
        _rec("ATTR", "c_c7_des", 21, {"parentId": "c_c7", "layerId": 3, "key": "Designator", "value": "C7", "x": 580.0, "y": 500.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c7_p1", 22, {"layerId": 1, "num": "1", "netName": "VCC", "centerX": 570.0, "centerY": 500.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 34.0}}),
        _rec("PAD", "c7_p2", 23, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 630.0, "centerY": 500.0, "defaultPad": {"type": "RECT", "width": 30.0, "height": 34.0}}),
        _rec("PAD", "blk_top", 24, {"layerId": 1, "num": "1", "netName": "BLK1", "centerX": 600.0, "centerY": 585.0, "defaultPad": {"type": "RECT", "width": 90.0, "height": 30.0}}),
        _rec("PAD", "blk_bot", 25, {"layerId": 1, "num": "1", "netName": "BLK2", "centerX": 600.0, "centerY": 415.0, "defaultPad": {"type": "RECT", "width": 90.0, "height": 30.0}}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    doc.footprint_body_bboxes["C7"] = (-40.0, -24.0, 40.0, 24.0)
    doc.components["c_c7"].attrs["Footprint"] = "C7"
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)
    assert res["remaining_pad_overlaps"] == 0

    from shapely.geometry import box as sbox
    h1_ad = next(r.data for r in doc.compacted_records.values() if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == "c_h1" and r.data.get("key") == "Designator")
    h1_poly = designator_text_polygon(h1_ad)
    assert h1_poly is not None and h1_poly.bounds[0] >= 15.0 and h1_poly.bounds[0] <= 120.0

    c7_ad = next(r.data for r in doc.compacted_records.values() if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == "c_c7" and r.data.get("key") == "Designator")
    c7_poly = designator_text_polygon(c7_ad)
    assert c7_poly is not None and not c7_poly.intersects(sbox(560.0, 476.0, 640.0, 524.0))


def test_vertical_0603_cluster_places_within_18mil_of_box_edge_and_led_series_no_fp(tmp_path: Path) -> None:
    """Vertical 105-mil-tall 0603 cluster places 0° within 18 mil of box edge; LED with series resistor has 0 LED_MISSING_SERIES_RESISTOR."""
    from shapely.geometry import box as sbox
    from rf_pilot.eprj3.geometry import component_body_box
    from rf_pilot.engine.preflight import run_preflight_audit

    pcb_p = tmp_path / "vert0603_led" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_v0603"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1000.0, 1200.0, 1000.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
    ]
    tk = 10
    for idx, (des, cx, cy) in enumerate((("C1", 300.0, 500.0), ("R1", 430.0, 500.0), ("C2", 560.0, 500.0), ("R2", 690.0, 500.0))):
        cid = f"c_{des}"
        lines.extend([
            _rec("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 90.0, "attrs": {"Designator": des, "Value": "100nF" if des.startswith("C") else "1.2kΩ", "Supplier Footprint": "0603"}}),
            _rec("ATTR", f"a_{des}", tk + 1, {"parentId": cid, "layerId": 3, "key": "Designator", "value": des, "x": cx - 15.0, "y": cy, "angle": 0.0, "fontSize": 45.0, "strokeWidth": 6.0, "valueVisible": True}),
            _rec("PAD", f"{cid}_1", tk + 2, {"layerId": 1, "num": "1", "netName": "5VOUT" if idx == 1 else "SIG_A", "centerX": cx, "centerY": cy + 31.0, "defaultPad": {"type": "RECT", "width": 34.0, "height": 34.0}}),
            _rec("PAD", f"{cid}_2", tk + 3, {"layerId": 1, "num": "2", "netName": "5V_LED_NODE" if idx == 1 else "GND", "centerX": cx, "centerY": cy - 31.0, "defaultPad": {"type": "RECT", "width": 34.0, "height": 34.0}}),
        ])
        tk += 4
    # LED connected between 5V_LED_NODE (contains '5V'!) and GND, fed via series resistor R1 (5VOUT -> 5V_LED_NODE)
    lines.extend([
        _rec("COMPONENT", "c_d1", tk, {"layerId": 1, "x": 860.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "D1", "Value": "LED_GREEN", "Supplier Footprint": "0603"}}),
        _rec("ATTR", "a_d1", tk + 1, {"parentId": "c_d1", "layerId": 3, "key": "Designator", "value": "D1", "x": 845.0, "y": 500.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True}),
        _rec("PAD", "c_d1_1", tk + 2, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 830.0, "centerY": 500.0, "defaultPad": {"type": "RECT", "width": 32.0, "height": 34.0}}),
        _rec("PAD", "c_d1_2", tk + 3, {"layerId": 1, "num": "2", "netName": "5V_LED_NODE", "centerX": 890.0, "centerY": 500.0, "defaultPad": {"type": "RECT", "width": 32.0, "height": 34.0}}),
    ])
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    auto_place_clean_silkscreen(doc, patcher)

    for des in ("C1", "R1", "C2", "R2"):
        comp = next(c for c in doc.components.values() if c.designator == des)
        ad = next(r.data for r in doc.compacted_records.values() if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("parentId") == comp.id and r.data.get("key") == "Designator")
        assert abs(float(ad.get("angle") or 0.0)) < 0.5
        poly = designator_text_polygon(ad)
        cbox = sbox(*component_body_box(doc, comp))
        assert poly is not None and poly.distance(cbox) <= 18.0

    pf_rep = run_preflight_audit(doc)
    assert not [f for f in pf_rep.findings if f.code == "LED_MISSING_SERIES_RESISTOR"]
