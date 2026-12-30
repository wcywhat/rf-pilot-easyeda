"""Heterogeneous synthetic unit tests for v4.4 M1 pour deduplication, board outline expansion,
V3 schema sanitization, schematic ERC cleanup, silkscreen port-label placement, and mocked EasyEDA validation.

Uses exclusively synthetic custom boards and ZERO references to external lab names.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

import rf_pilot.eda.lceda_cli as lceda_cli_mod
import rf_pilot.mcp_server as mcp_mod
from rf_pilot.eda.lceda_bridge import FormatValidationResult
from rf_pilot.eda.lceda_cli import LcedaCli
from rf_pilot.engine.board_expansion import compute_edge_obstruction_scores, expand_board_outline_for_fit
from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
from rf_pilot.engine.outline_geom import build_board_outline_polygon
from rf_pilot.engine.pour_cleanup import deduplicate_and_clip_pours
from rf_pilot.engine.router_silkscreen import auto_place_clean_silkscreen
from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues
from rf_pilot.engine.self_heal import sanitize_v3_schema_files
from rf_pilot.eprj3.geometry import pad_to_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _make_pour_pcb(root: Path, *, w: float = 1200.0, h: float = 800.0) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "p440000000000099", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": "b44", "zIndex": None}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "GRID", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 3, {"layerId": 1}),
        _rec("LAYER", '["LAYER",1]', 4, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True, "show": True, "locked": False, "activeColor": "#FF0000", "activateTransparency": 1, "inactiveColor": "#7F0000", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",15]', 5, {"layerId": 15, "layerType": "SIGNAL", "layerName": "Inner1_GND", "use": True, "show": True, "locked": False, "activeColor": "#804000", "activateTransparency": 1, "inactiveColor": "#402000", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",2]', 6, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True, "show": True, "locked": False, "activeColor": "#0000FF", "activateTransparency": 1, "inactiveColor": "#00007F", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",3]', 7, {"layerId": 3, "layerType": "TOP_SILK", "layerName": "Top Silkscreen Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFF00", "activateTransparency": 1, "inactiveColor": "#7F7F00", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",11]', 8, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Board Outline", "use": True, "show": True, "locked": False, "activeColor": "#FF00FF", "activateTransparency": 1, "inactiveColor": "#7F007F", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",12]', 9, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True, "show": True, "locked": False, "activeColor": "#C0C0C0", "activateTransparency": 1, "inactiveColor": "#606060", "inactiveTransparency": 1}),
        _rec("POLY", "ol_1", 10, {"partitionId": "", "groupId": 0, "netName": "", "layerId": 11, "width": 10, "path": ["R", 0, h, w, h, 0, 25], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("NET", '["NET","GND"]', 11, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        _rec("NET", '["NET","VREF_3V0"]', 12, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
    ]
    p_epcb2 = root / "synth.epcb2"
    p_epcb2.write_text("\n".join(lines), encoding="utf-8", newline="\n")
    return p_epcb2


def test_deduplicate_and_clip_pours(tmp_path: Path) -> None:
    """Overlapping same-layer same-net POURs & stale POURED caches are deduplicated and clipped minus PROHIBIT."""
    epcb = _make_pour_pcb(tmp_path / "pour_src", w=1200.0, h=800.0)
    raw = epcb.read_text(encoding="utf-8").splitlines()
    # Add PROHIBIT keepout region on L15 at (900..1150, 500..750)
    proh_ring = [900, 500, "L", 1150, 500, 1150, 750, 900, 750, 900, 500]
    raw.append(_rec("REGION", "reg_ant_keepout", 20, {"partitionId": "", "groupId": 0, "locked": False, "layerId": 15, "width": 1, "regionType": "PROHIBIT", "prohibitType": ["COPPER", "PLANE"], "path": [proh_ring], "name": "PROHIBIT_ZONE"}))
    # Add 3 overlapping L15 GND pours (one oversized beyond outline!) + 1 distinct L1 GND pour + stale POURED caches
    oversized = [-120, -80, "L", 1360, -80, 1360, 900, -120, 900, -120, -80]
    inner_a = [20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]
    inner_b = [25, 25, "L", 1170, 25, 1170, 770, 25, 770, 25, 25]
    raw.extend([
        _rec("POUR", "pour_l15_canon", 21, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND_CANON", "order": 0, "path": [oversized], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}),
        _rec("POURED", '["POURED","pour_l15_canon"]', 22, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [oversized]}]}),
        _rec("POUR", "pour_l15_dup1", 23, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND_DUP1", "order": 1, "path": [inner_a], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}),
        _rec("POURED", '["POURED","pour_l15_dup1"]', 24, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [inner_a]}]}),
        _rec("POUR", "pour_l15_dup2", 25, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND_DUP2", "order": 2, "path": [inner_b], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}),
        _rec("POURED", '["POURED","pour_l15_orphan"]', 26, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [inner_b]}]}),
        _rec("POUR", "pour_l1_canon", 27, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1, "width": 1, "name": "TOP_GND", "order": 0, "path": [oversized], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}),
    ])
    epcb.write_text("\n".join(raw), encoding="utf-8", newline="\n")

    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = deduplicate_and_clip_pours(doc, patcher, outline_inset_mil=18.0)

    assert res["removed_pour_count"] == 2
    assert set(res["removed_pour_ids"]) == {"pour_l15_dup1", "pour_l15_dup2"}
    assert res["removed_poured_count"] >= 2
    assert set(res["kept_canonical_ids"]) == {"pour_l15_canon", "pour_l1_canon"}

    out_epcb = patcher.write_to_project(tmp_path / "pour_out")
    re_doc = parse_epcb2(out_epcb)
    assert set(re_doc.pours.keys()) == {"pour_l15_canon", "pour_l1_canon"}
    assert len(re_doc.poured) == 0

    bpoly = build_board_outline_polygon(re_doc)
    assert bpoly is not None
    l15_poly = parse_complex_polygon(re_doc.pours["pour_l15_canon"].path)
    proh_poly = parse_complex_polygon(proh_ring)
    assert l15_poly is not None and proh_poly is not None
    assert bpoly.buffer(1.0).contains(l15_poly)
    assert l15_poly.intersection(proh_poly).area < 1.0


def test_expand_board_outline_for_fit(tmp_path: Path) -> None:
    """Expands least-obstructed edge(s) away from locked edge connectors and grows canonical pours."""
    epcb = _make_pour_pcb(tmp_path / "exp_src", w=1000.0, h=600.0)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)

    # Add a canonical L15 GND pour covering the board
    ring = [20, 20, "L", 980, 20, 980, 580, 20, 580, 20, 20]
    from rf_pilot.eprj3.parser import PourPrimitive

    tk_p = patcher._alloc_ticket()
    doc.pours["pour_gnd"] = PourPrimitive(id="pour_gnd", ticket=tk_p, net_name="GND", layer_id=15, name="GND", order=0, path=[ring], raw={"layerId": 15, "netName": "GND", "name": "GND", "order": 0, "path": [ring]})
    patcher._pending_lines.append(_rec("POUR", "pour_gnd", tk_p, {"partitionId": "", "groupId": 0, "netName": "GND", "layerId": 15, "width": 1, "name": "GND", "order": 0, "path": [ring], "pourType": {"pourType": "SOLID", "fineness": 8}, "keepIsland": False, "locked": False, "zIndex": -1}))

    # Place an RF SMA connector on -X edge (x=60, y=300) and a header on +X edge (x=940, y=300) and +Y (x=500, y=560) -> -Y is unobstructed!
    patcher.add_ic_component_pcb("J_SMA1", "SMA-EDGE", "SMA", "C496550", "SMA-KWE", 60.0, 300.0, {"1": "VREF_3V0", "2": "GND"})
    patcher.add_ic_component_pcb("J_HDR1", "HDR-2P", "HDR", "C124375", "HDR-2P", 940.0, 300.0, {"1": "VREF_3V0", "2": "GND"})
    patcher.add_ic_component_pcb("P_TOP", "HDR-2P", "HDR", "C124375", "HDR-2P", 500.0, 560.0, {"1": "VREF_3V0", "2": "GND"})

    scores = compute_edge_obstruction_scores(doc)
    assert scores["-X"] > scores["-Y"] and scores["+X"] > scores["-Y"] and scores["+Y"] > scores["-Y"]

    exp = expand_board_outline_for_fit(doc, patcher, required_margin_mil=250.0)
    assert exp["expanded"] is True
    assert "-Y" in exp["edges_expanded"]
    assert exp["new_bounds"] == [0.0, -250.0, 1000.0, 600.0]
    assert "pour_gnd" in exp["pours_expanded"]

    out_epcb = patcher.write_to_project(tmp_path / "exp_out")
    re_doc = parse_epcb2(out_epcb)
    new_bpoly = build_board_outline_polygon(re_doc)
    assert new_bpoly is not None
    assert new_bpoly.bounds == pytest.approx((0.0, -250.0, 1000.0, 600.0), abs=1.0)
    # SMA connector stayed untouched at original position
    sma_comp = next(c for c in re_doc.components.values() if c.designator == "J_SMA1")
    assert (sma_comp.x, sma_comp.y) == (60.0, 300.0)
    pour_poly = parse_complex_polygon(re_doc.pours["pour_gnd"].path)
    assert pour_poly is not None and pour_poly.bounds[1] < -100.0


def test_sanitize_v3_schema_files_fixes_meta_linegroup_attr_obj_poured(tmp_path: Path) -> None:
    """Sanitizer synthesizes missing PCB META and strips dangling LINE_GROUP, ATTR, OBJ(blob:), and POURED."""
    sch_p = tmp_path / "P1.esch2"
    pcb_p = tmp_path / "PCB1.epcb2"

    # SCH with embedded SYMBOL containing dangling OBJ(blob:missing_sym_img) + valid BLOB + SCH_PAGE with dangling LINE/ATTR
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": "sym_1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SYM1", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("BLOB", "blob_valid", 2, {"data": "abc"}),
        _rec("OBJ", "obj_ok", 3, {"content": "blob:blob_valid"}),
        _rec("OBJ", "obj_dangling_sym", 4, {"content": "blob:missing_blob_xyz"}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": "pg_1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_1", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("WIRE", "wire_live", 3, {"zIndex": 5}),
        _rec("LINE", "line_live", 4, {"startX": 0, "startY": 0, "endX": 20, "endY": 0, "lineGroup": "wire_live"}),
        _rec("LINE", "line_orphan_lg", 5, {"startX": 10, "startY": 10, "endX": 30, "endY": 10, "lineGroup": "wire_missing_forever"}),
        _rec("ATTR", "attr_live", 6, {"parentId": "wire_live", "key": "NET", "value": "VIN_24V"}),
        _rec("ATTR", "attr_orphan", 7, {"parentId": "comp_missing_forever", "key": "Designator", "value": "U99"}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    # PCB missing META in PCB DOCHEAD + dangling OBJ(blob:) in FOOTPRINT + dangling POURED
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": "fp_1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "FP1", "description": "", "tags": [], "source": ""}),
        _rec("OBJ", "fp_dangling_obj", 2, {"content": "blob:missing_fp_blob"}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("POURED", '["POURED","pour_missing"]', 3, {"pourFill": []}),
        _rec("OBJ", "pcb_dangling_obj", 4, {"src": "blob:missing_pcb_blob"}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    sanitize_v3_schema_files(sch_p, pcb_p)

    sch_out = sch_p.read_text(encoding="utf-8")
    assert "obj_ok" in sch_out
    assert "obj_dangling_sym" not in sch_out
    assert "line_live" in sch_out
    assert "line_orphan_lg" not in sch_out
    assert "attr_live" in sch_out
    assert "attr_orphan" not in sch_out

    pcb_out = pcb_p.read_text(encoding="utf-8")
    assert '"id":"META"' in pcb_out and '"title":"PCB1"' in pcb_out
    assert "fp_dangling_obj" not in pcb_out
    assert "pcb_dangling_obj" not in pcb_out
    assert "pour_missing" not in pcb_out


def test_clean_schematic_erc_issues_onenetname_and_attrmatchcode(tmp_path: Path) -> None:
    """Clears anonymous single-pin $1N* stubs without touching connected nets, and syncs ATTRMATCHCODE."""
    sch_p = tmp_path / "P1.esch2"
    sym_2p = "1441000000000001"
    dev_r = "3441000000000001"
    pg_u = "ea41000000000001"

    def _pa(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "parentId": pid, "key": k, "value": v, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"})

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pa("pa1", 5, "p1", "Pin Name", "1"),
        _pa("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pa("pa3", 8, "p2", "Pin Name", "2"),
        _pa("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        # Stale DEVICE attributes (10k / C990011) mismatching edited COMPONENT R_TRIM (20k / C34845)
        _rec("META", "META", 1, {"title": "R_TRIM_DEV", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "10kΩ", "Supplier Part": "C990011", "Manufacturer Part": "OLD_MPN", "Supplier Footprint": "0603"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_u", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        # R_A at (100, 0), R_B at (200, 0) sharing connected net AUX_9V_BUS
        _rec("COMPONENT", "c_ra", 10, {"partId": "pid1", "x": 100, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("ca1", 11, "c_ra", "Symbol", sym_2p),
        _ca("ca2", 12, "c_ra", "Device", dev_r),
        _ca("ca3", 13, "c_ra", "Designator", "R_TRIM"),
        _ca("ca4", 14, "c_ra", "Value", "20kΩ"),
        _ca("ca5", 15, "c_ra", "Supplier Part", "C34845"),
        _ca("ca6", 16, "c_ra", "Manufacturer Part", "3296W-1-203LF"),
        _rec("COMPONENT", "c_rb", 17, {"partId": "pid1", "x": 200, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cb1", 18, "c_rb", "Symbol", sym_2p),
        _ca("cb2", 19, "c_rb", "Device", dev_r),
        _ca("cb3", 20, "c_rb", "Designator", "R_LOAD"),
        _ca("cb4", 21, "c_rb", "Value", "20kΩ"),
        # Connected net AUX_9V_BUS (2 pins: R_TRIM.2 at (120,0) and R_LOAD.1 at (180,0))
        _rec("WIRE", "w_conn_a", 22, {"zIndex": 5}),
        _rec("LINE", "l_ca", 23, {"startX": 120, "startY": 0, "endX": 140, "endY": 0, "lineGroup": "w_conn_a"}),
        _ca("aca", 24, "w_conn_a", "NET", "AUX_9V_BUS"),
        _rec("WIRE", "w_conn_b", 25, {"zIndex": 5}),
        _rec("LINE", "l_cb", 26, {"startX": 180, "startY": 0, "endX": 160, "endY": 0, "lineGroup": "w_conn_b"}),
        _ca("acb", 27, "w_conn_b", "NET", "AUX_9V_BUS"),
        # Single-pin anonymous stub $1N999 at R_TRIM.1 (80, 0) -> MUST be removed
        _rec("WIRE", "w_anon_stub", 28, {"zIndex": 5}),
        _rec("LINE", "l_as", 29, {"startX": 80, "startY": 0, "endX": 60, "endY": 0, "lineGroup": "w_anon_stub"}),
        _ca("aas", 30, "w_anon_stub", "NET", "$1N999"),
        # 0-pin completely orphan wire -> MUST be removed
        _rec("WIRE", "w_orphan_0", 31, {"zIndex": 5}),
        _rec("LINE", "l_o0", 32, {"startX": 500, "startY": 500, "endX": 550, "endY": 500, "lineGroup": "w_orphan_0"}),
        _ca("ao0", 33, "w_orphan_0", "NET", "DEAD_NET"),
    ]
    sch_p.write_text("\n".join(lines), encoding="utf-8", newline="\n")

    res = clean_schematic_erc_issues(sch_p)
    assert res["changed"] is True
    assert "w_anon_stub" in res["removed_onenet_wires"]
    assert "w_orphan_0" in res["removed_orphan_wires"]
    assert dev_r in res["synced_device_uuids"]

    re_sch = parse_esch2(sch_p)
    assert "w_conn_a" in re_sch.wires and "w_conn_b" in re_sch.wires
    assert "w_anon_stub" not in re_sch.wires and "w_orphan_0" not in re_sch.wires
    dmeta = re_sch.device_meta[dev_r]["attributes"]
    assert dmeta["Value"] == "20kΩ"
    assert dmeta["Supplier Part"] == "C34845"
    assert dmeta["Manufacturer Part"] == "3296W-1-203LF"


def test_auto_place_clean_silkscreen_port_strings(tmp_path: Path) -> None:
    """Reposition colliding, out-of-board, and over-distant free STRING port labels cleanly."""
    epcb = _make_pour_pcb(tmp_path / "silk_src", w=1000.0, h=700.0)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    # Place RF connector J_RF near (180, 350)
    patcher.add_ic_component_pcb("J_RF", "SMA", "SMA", "C496550", "SMA-KWE", 180.0, 350.0, {"1": "VREF_3V0", "2": "GND"})
    patcher.add_ic_component_pcb("J_OUT", "SMA", "SMA", "C496550", "SMA-KWE", 820.0, 350.0, {"1": "VREF_3V0", "2": "GND"})
    # Inject 3 misplaced free STRING labels:
    # 1) "RF" overlapping J_RF pad at (113, 350)
    # 2) "OUTPUT" way too far (>250 mil) from J_OUT and out-of-board at (990, 720)
    # 3) "AUX_PORT" colliding with "OUTPUT" or outside board at (-30, 50)
    for sid, txt, x, y in (
        ("str_rf", "RF", 113.0, 350.0),
        ("str_out", "OUTPUT", 990.0, 720.0),
        ("str_aux", "AUX_PORT", -30.0, 50.0),
    ):
        payload = {"partitionId": "", "groupId": 0, "layerId": 3, "x": x, "y": y, "text": txt, "fontFamily": "default", "fontSize": 45, "strokeWidth": 6, "angle": 0, "origin": "LEFT_BOTTOM", "locked": False, "zIndex": 50}
        patcher._pending_lines.append(_rec("STRING", sid, patcher._alloc_ticket(), payload))

    staged = patcher.write_to_project(tmp_path / "silk_staged")
    doc2 = parse_epcb2(staged)
    patcher2 = SafeEpcb2Patcher(doc2)
    res = auto_place_clean_silkscreen(doc2, patcher2)
    assert res["port_strings_relocated_count"] == 3

    out_epcb = patcher2.write_to_project(tmp_path / "silk_out")
    re_doc = parse_epcb2(out_epcb)
    bpoly = build_board_outline_polygon(re_doc)
    assert bpoly is not None

    pads = [pad_to_geometry(p) for p in re_doc.pads.values()]
    str_polys: list[Any] = []
    for (rtype, rid), rec in re_doc.compacted_records.items():
        if rtype == "STRING" and rid in ("str_rf", "str_out", "str_aux"):
            sp = _string_text_polygon(rec.data)
            assert sp is not None and not sp.is_empty
            assert bpoly.contains(sp)
            assert all(not sp.intersects(pg) for pg in pads)
            for prev in str_polys:
                assert not sp.intersects(prev)
            str_polys.append(sp)


def test_validate_with_lceda_and_sync_from_sch_mocked(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Mocked LcedaCli verifies .esch2 + .epcb2 format_validate and importChanges pad-net drift rejection."""
    # Build minimal .eprj3 + .esch2 + .epcb2
    proj_dir = tmp_path / "mock_proj"
    epcb = _make_pour_pcb(proj_dir / "pcb")
    esch_dir = proj_dir / "sch" / "Schematic1"
    esch_dir.mkdir(parents=True, exist_ok=True)
    esch = esch_dir / "P1.esch2"
    esch.write_text(_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": "pg1"}) + "\n", encoding="utf-8")
    (proj_dir / "mock_proj.eprj3").write_text('{"name":"mock_proj"}\n', encoding="utf-8")

    validated_files: list[str] = []

    class _StubLcedaCli:
        def format_validate(self, source_file: str | Path, **_kw: Any) -> FormatValidationResult:
            validated_files.append(Path(source_file).name)
            return FormatValidationResult(ok=True, error_count=0, warning_count=0, info_count=0)

        def run_native_drc(self, *_a: Any, **_kw: Any):
            from rf_pilot.eda.lceda_bridge import NativeDrcResult

            return NativeDrcResult(ran=True, passed=True, summary="clean", clearance_error_count=0, total_leaf_errors=0)

    monkeypatch.setattr(lceda_cli_mod, "detect_lceda_executable", lambda: Path("mock_lceda.exe"))
    monkeypatch.setattr(lceda_cli_mod, "LcedaCli", lambda *_a, **_kw: _StubLcedaCli())

    val_res = mcp_mod.validate_with_lceda_json(str(proj_dir))
    assert val_res["available"] is True
    assert val_res["format_validate"]["ok"] is True
    assert "PCB1.epcb2" in val_res["format_validate"]["pcb_files"] or epcb.name in val_res["format_validate"]["pcb_files"]
    assert "P1.esch2" in val_res["format_validate"]["schematic_files"]
    assert set(validated_files) == {epcb.name, "P1.esch2"}

    # Now test LcedaCli.run_native_drc(..., sync_from_sch=True) pad-net snapshot drift rejection!
    p_b = _make_pour_pcb(tmp_path / "sync_b")
    d_b = parse_epcb2(p_b)
    patch_b = SafeEpcb2Patcher(d_b)
    patch_b.add_ic_component_pcb("U_TEST", "IC", "SOIC-8", "C14663", "IC-8", 400.0, 400.0, {"1": "VREF_3V0", "2": "GND"})
    before_epcb_text = patch_b.write_to_project(tmp_path / "sync_b_out").read_text(encoding="utf-8")

    # After importChanges: U_TEST pin 1 silently drifted from VREF_3V0 -> DRIFTED_NET
    d_a = parse_epcb2(tmp_path / "sync_b_out" / "pcb" / "PCB1.epcb2") if (tmp_path / "sync_b_out" / "pcb").exists() else parse_epcb2(next((tmp_path / "sync_b_out").rglob("*.epcb2")))
    patch_a = SafeEpcb2Patcher(d_a)
    u_comp = next(c for c in d_a.components.values() if c.designator == "U_TEST")
    patch_a.update_pad_net(u_comp.id, "1", pad_eid="", new_net="DRIFTED_NET")
    after_epcb_text = patch_a.write_to_project(tmp_path / "sync_a_out").read_text(encoding="utf-8")

    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    cli = LcedaCli(executable=fake_exe)
    monkeypatch.setattr(cli, "open_project", lambda *_a, **_kw: "sid_mock_1")
    monkeypatch.setattr(cli, "close_session", lambda *_a, **_kw: {"ok": True})

    def _invoke_with_drift(_sid: str, code: str, **_kw: Any) -> dict[str, Any]:
        if "getAllPcbsInfo" in code:
            return {"ok": True, "value": {"pcbs": [{"uuid": "pcb_1"}]}}
        return {
            "ok": True,
            "value": {
                "tabId": "t1",
                "importedFromSch": True,
                "compCountBefore": 1,
                "compCountAfter": 1,
                "srcBeforeImport": before_epcb_text,
                "srcAfterImport": after_epcb_text,
                "repourOk": True,
                "savedOk": True,
                "rfLineCount": 0,
                "rfWidthsMil": [],
                "gndViaCount": 0,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _invoke_with_drift)
    drc_drift = cli.run_native_drc(proj_dir / "mock_proj.eprj3", sync_from_sch=True)
    assert drc_drift.ran is True
    assert drc_drift.passed is False
    assert "SYNC PAD/FP DRIFT" in drc_drift.summary

    # Matching before/after sources must pass cleanly
    def _invoke_clean(_sid: str, code: str, **_kw: Any) -> dict[str, Any]:
        if "getAllPcbsInfo" in code:
            return {"ok": True, "value": {"pcbs": [{"uuid": "pcb_1"}]}}
        return {
            "ok": True,
            "value": {
                "tabId": "t1",
                "importedFromSch": True,
                "compCountBefore": 1,
                "compCountAfter": 1,
                "srcBeforeImport": before_epcb_text,
                "srcAfterImport": before_epcb_text,
                "repourOk": True,
                "savedOk": True,
                "rfLineCount": 0,
                "rfWidthsMil": [],
                "gndViaCount": 0,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _invoke_clean)
    drc_clean = cli.run_native_drc(proj_dir / "mock_proj.eprj3", sync_from_sch=True)
    assert drc_clean.ran is True
    assert drc_clean.passed is True


def test_erc_cleaner_preserves_anon_wire_backed_by_pcb_and_syncs_attrmatchcode(tmp_path: Path) -> None:
    """Preserves $1N* wire when PCB net has >=2 pads, clones shared DEVICEs, and handles LCSC vs local devices."""
    sch_p = tmp_path / "P1.esch2"
    pcb_p = _make_pour_pcb(tmp_path / "pcb_erc")
    sym_2p = "1441000000000002"
    dev_shared = "3441000000000002"
    dev_local = "3441000000000003"
    pg_u = "ea41000000000002"

    def _pa(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "parentId": pid, "key": k, "value": v, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"})

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pa("pa1", 5, "p1", "Pin Name", "1"),
        _pa("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pa("pa3", 8, "p2", "Pin Name", "2"),
        _pa("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_shared, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "OLD_CAP", "tags": ["电容"], "source": "old_uuid|0819f05c4eef4c71ace90d822a990e87", "images": [], "attributes": {"Symbol": sym_2p, "Value": "100nF", "Supplier Part": "C5137636", "Manufacturer": "FOJAN(富捷)"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_local, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "0603WAF8200T5E", "tags": ["0603"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "820Ω", "Supplier Part": "C23253", "Supplier": "LCSC", "Manufacturer Part": "0603WAF8200T5E"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_u", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "c_cap1", 10, {"partId": "pid1", "x": 100, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cc1", 11, "c_cap1", "Symbol", sym_2p),
        _ca("cc2", 12, "c_cap1", "Device", dev_shared),
        _ca("cc3", 13, "c_cap1", "Designator", "C_A"),
        _ca("cc4", 14, "c_cap1", "Value", "100nF"),
        _ca("cc5", 15, "c_cap1", "Supplier Part", "C14663"),
        _ca("cc6", 16, "c_cap1", "Manufacturer", "YAGEO"),
        _rec("COMPONENT", "c_cap2", 17, {"partId": "pid1", "x": 200, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cd1", 18, "c_cap2", "Symbol", sym_2p),
        _ca("cd2", 19, "c_cap2", "Device", dev_shared),
        _ca("cd3", 20, "c_cap2", "Designator", "C_B"),
        _ca("cd4", 21, "c_cap2", "Value", "1uF"),
        _ca("cd5", 22, "c_cap2", "Supplier Part", "C15849"),
        _ca("cd6", 23, "c_cap2", "Manufacturer", "Samsung"),
        _rec("COMPONENT", "c_rnew", 24, {"partId": "pid1", "x": 300, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cr1", 25, "c_rnew", "Symbol", sym_2p),
        _ca("cr2", 26, "c_rnew", "Device", dev_local),
        _ca("cr3", 27, "c_rnew", "Designator", "R_NEW"),
        _ca("cr4", 28, "c_rnew", "Value", "820Ω"),
        _ca("cr5", 29, "c_rnew", "Supplier Part", "C23253"),
        _ca("cr6", 30, "c_rnew", "Supplier", "LCSC"),
        # Newly added passive stub wire on $1N801 (only 1 pin in .esch2 because existing wires are unnamed, >=2 pads on PCB)
        _rec("WIRE", "w_rnew_stub", 31, {"zIndex": 5}),
        _rec("LINE", "l_rnew", 32, {"startX": 280, "startY": 0, "endX": 260, "endY": 0, "lineGroup": "w_rnew_stub"}),
        _ca("arnew", 33, "w_rnew_stub", "NET", "$1N801"),
        # Genuine dead $1N99 stub (<=1 pad on PCB) -> must be removed
        _rec("WIRE", "w_dead_stub", 34, {"zIndex": 5}),
        _rec("LINE", "l_dead", 35, {"startX": 320, "startY": 0, "endX": 340, "endY": 0, "lineGroup": "w_dead_stub"}),
        _ca("adead", 36, "w_dead_stub", "NET", "$1N99"),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    # Add 2 PCB pads on $1N801 so PCB net confirms $1N801 is multi-pin
    pcb_doc = parse_epcb2(pcb_p)
    pcb_patcher = SafeEpcb2Patcher(pcb_doc)
    pcb_patcher.add_passive_component_pcb("R_NEW", "820Ω", "0603", "C23253", "0603WAF8200T5E", 300.0, 300.0, "$1N801", "GND")
    pcb_patcher.add_passive_component_pcb("R_EXIST", "3.6kΩ", "0603", "C2933208", "FRC0603F3601TS", 500.0, 300.0, "$1N801", "GND")
    pcb_doc_re = parse_epcb2(pcb_patcher.write_to_project(tmp_path / "pcb_erc_out"))

    lcsc_meta = {
        "C14663": {"source": "96b39256cc3f4d80bd3b503deb4f3328|0819f05c4eef4c71ace90d822a990e87", "title": "CC0603KRX7R9BB104", "otherProperty": {"Supplier Part": "C14663", "Manufacturer": "YAGEO(国巨)", "Manufacturer Part": "CC0603KRX7R9BB104", "Value": "100nF"}},
        "C15849": {"source": "f4744ff7405a46a48e360c2c6fadeca3|0819f05c4eef4c71ace90d822a990e87", "title": "CL10A105KB8NNNC", "otherProperty": {"Supplier Part": "C15849", "Manufacturer": "SAMSUNG(三星)", "Manufacturer Part": "CL10A105KB8NNNC", "Value": "1uF"}},
    }
    res = clean_schematic_erc_issues(sch_p, pcb_doc=pcb_doc_re, lcsc_meta_by_id=lcsc_meta, strip_unverified_local_supplier=True)
    assert "w_rnew_stub" not in res["removed_onenet_wires"]
    assert "w_dead_stub" in res["removed_onenet_wires"]

    re_sch = parse_esch2(sch_p)
    assert "w_rnew_stub" in re_sch.wires
    assert "w_dead_stub" not in re_sch.wires
    ca = next(c for c in re_sch.components.values() if c.designator == "C_A")
    cb = next(c for c in re_sch.components.values() if c.designator == "C_B")
    assert ca.device_uuid != cb.device_uuid  # Conflicting shared DEVICE cloned cleanly!
    assert re_sch.device_meta[ca.device_uuid]["attributes"]["Manufacturer"] == "YAGEO(国巨)"
    assert re_sch.device_meta[cb.device_uuid]["attributes"]["Manufacturer"] == "SAMSUNG(三星)"
    assert re_sch.device_meta[ca.device_uuid]["attributes"]["Supplier Part"] == "C14663"
    assert re_sch.device_meta[cb.device_uuid]["attributes"]["Supplier Part"] == "C15849"
    rnew = next(c for c in re_sch.components.values() if c.designator == "R_NEW")
    assert rnew.child_attrs["Supplier Part"][1] == "C23253"  # Valid LCSC Supplier Part NEVER stripped from SCH
    assert re_sch.device_meta[rnew.device_uuid]["attributes"].get("Supplier Part", "") == "C23253"
    # PCB preserves C23253 for JLCPCB SMT BOM export
    pcb_rnew = next(c for c in pcb_doc_re.components.values() if c.designator == "R_NEW")
    assert pcb_rnew.attrs.get("Supplier Part") == "C23253"


def test_erc_cleaner_prunes_unnamed_dangling_wire_segments_and_interface_expansion_runs_erc(tmp_path: Path) -> None:
    """Unnamed wire segments with open dangling ends (SHOWDANDLING) are pruned while named stubs stay intact."""
    sch_p = tmp_path / "P1.esch2"
    sym_2p = "1441000000000009"
    dev_2p = "3441000000000009"
    pg_u = "ea41000000000009"

    def _pa(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "parentId": pid, "key": k, "value": v, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"})

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pa("pa1", 5, "p1", "Pin Name", "1"),
        _pa("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pa("pa3", 8, "p2", "Pin Name", "2"),
        _pa("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "1kΩ"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_u", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "c1", 10, {"partId": "pid1", "x": 100, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("ca1", 11, "c1", "Symbol", sym_2p),
        _ca("ca2", 12, "c1", "Device", dev_2p),
        _ca("ca3", 13, "c1", "Designator", "R_A"),
        _ca("ca4", 14, "c1", "Value", "1kΩ"),
        _rec("COMPONENT", "c2", 15, {"partId": "pid1", "x": 200, "y": 0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cb1", 16, "c2", "Symbol", sym_2p),
        _ca("cb2", 17, "c2", "Device", dev_2p),
        _ca("cb3", 18, "c2", "Designator", "R_B"),
        _ca("cb4", 19, "c2", "Value", "1kΩ"),
        # Unnamed dangling wire touching R_A.1 at (80,0) with open end in mid-air (50, 0) -> SHOWDANDLING!
        _rec("WIRE", "w_dangling_unnamed", 20, {"zIndex": 5}),
        _rec("LINE", "l_du", 21, {"startX": 80, "startY": 0, "endX": 50, "endY": 0, "lineGroup": "w_dangling_unnamed"}),
        _ca("adu", 22, "w_dangling_unnamed", "NET", ""),
        # Named wire stub touching R_B.2 at (220,0) -> MUST stay intact!
        _rec("WIRE", "w_named_stub", 23, {"zIndex": 5}),
        _rec("LINE", "l_ns", 24, {"startX": 220, "startY": 0, "endX": 240, "endY": 0, "lineGroup": "w_named_stub"}),
        _ca("ans", 25, "w_named_stub", "NET", "VREF_3V0"),
        # Connected unnamed wire between R_A.2 (120,0) and R_B.1 (180,0) -> MUST stay intact!
        _rec("WIRE", "w_valid_unnamed", 26, {"zIndex": 5}),
        _rec("LINE", "l_vu", 27, {"startX": 120, "startY": 0, "endX": 180, "endY": 0, "lineGroup": "w_valid_unnamed"}),
        _ca("avu", 28, "w_valid_unnamed", "NET", ""),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    res = clean_schematic_erc_issues(sch_p)
    assert res["changed"] is True
    re_sch = parse_esch2(sch_p)
    assert "w_dangling_unnamed" not in re_sch.wires
    assert "w_named_stub" in re_sch.wires
    assert "w_valid_unnamed" in re_sch.wires


def test_remap_pin_net_tight_10mil_pins_no_stub_crossover(tmp_path: Path) -> None:
    """Remapping two pins 10mil apart sequentially from VREF_A -> VREF_A_ISO leaves both cleanly updated and neighbor 5V_BUS untouched."""
    from rf_pilot.eprj3.sch_parser import SafeEschPatcher

    sch_p = tmp_path / "tight_pins.esch2"
    sym_2p = "1442000000000001"
    dev_2p = "3442000000000001"
    pg_u = "ea42000000000001"

    def _pa(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "parentId": pid, "key": k, "value": v, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"})

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        # Pin 1 at local (-10, 0) pointing left (rot=0), Pin 2 at local (0, 0)? Use (-10,0) and (0,0) or (-5,0)/(+5,0) -> let's use pin1=(-5,0), pin2=(+5,0)
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -5, "y": 0, "length": 5, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pa("pa1", 5, "p1", "Pin Name", "1"),
        _pa("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 5, "y": 0, "length": 5, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pa("pa3", 8, "p2", "Pin Name", "2"),
        _pa("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART_2P", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "100nF"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_t", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        # J_B at (410, 500): Pin 1 at (405, 500) = 5V_BUS, Pin 2 at (415, 500) = VREF_A
        _rec("COMPONENT", "c_jb", 10, {"partId": "pid1", "x": 410, "y": 500, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cjb1", 11, "c_jb", "Symbol", sym_2p),
        _ca("cjb2", 12, "c_jb", "Device", dev_2p),
        _ca("cjb3", 13, "c_jb", "Designator", "J_B"),
        _ca("cjb4", 14, "c_jb", "Value", "HDR_2P"),
        # C_A at (430, 500): Pin 1 at (425, 500) = VREF_A (10mil from J_B.2!), Pin 2 at (435, 500) = GND
        _rec("COMPONENT", "c_ca", 15, {"partId": "pid1", "x": 430, "y": 500, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cca1", 16, "c_ca", "Symbol", sym_2p),
        _ca("cca2", 17, "c_ca", "Device", dev_2p),
        _ca("cca3", 18, "c_ca", "Designator", "C_A"),
        _ca("cca4", 19, "c_ca", "Value", "100nF"),
        # Wire connecting J_B.2 (415, 500) to C_A.1 (425, 500) on VREF_A
        _rec("WIRE", "w_vref", 20, {"zIndex": 5}),
        _rec("LINE", "l_vref", 21, {"startX": 415, "startY": 500, "endX": 425, "endY": 500, "lineGroup": "w_vref"}),
        _ca("avref", 22, "w_vref", "NET", "VREF_A"),
        # Neighbor wire on J_B.1 (405, 500) -> (390, 500) for 5V_BUS
        _rec("WIRE", "w_5v", 23, {"zIndex": 5}),
        _rec("LINE", "l_5v", 24, {"startX": 405, "startY": 500, "endX": 390, "endY": 500, "lineGroup": "w_5v"}),
        _ca("a5v", 25, "w_5v", "NET", "5V_BUS"),
        # GND wire on C_A.2 (435, 500) -> (450, 500)
        _rec("WIRE", "w_gnd", 26, {"zIndex": 5}),
        _rec("LINE", "l_gnd", 27, {"startX": 435, "startY": 500, "endX": 450, "endY": 500, "lineGroup": "w_gnd"}),
        _ca("agnd", 28, "w_gnd", "NET", "GND"),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    patcher = SafeEschPatcher(sdoc)

    # Remap BOTH tightly spaced pins sequentially from VREF_A -> VREF_A_ISO
    patcher.remap_pin_net("C_A", "1", "VREF_A", "VREF_A_ISO")
    patcher.remap_pin_net("J_B", "2", "VREF_A", "VREF_A_ISO")

    sch_p.write_text("\n".join(patcher.apply_to_lines(sch_p.read_text(encoding="utf-8").splitlines())) + "\n", encoding="utf-8", newline="\n")
    re_sdoc = parse_esch2(sch_p)

    ca_nets = re_sdoc.get_component_pin_nets("C_A")
    jb_nets = re_sdoc.get_component_pin_nets("J_B")
    assert ca_nets["1"] == "VREF_A_ISO"
    assert ca_nets["2"] == "GND"
    assert jb_nets["2"] == "VREF_A_ISO"
    assert jb_nets["1"] == "5V_BUS"


def test_remap_pin_net_t_junction_multi_segment_wire_never_drops_pin_net(tmp_path: Path) -> None:
    """When C_T.2 touches >=2 segments of a single WIRE group, pruning in iter 1 must never clobber stub insertion in iter 2."""
    from rf_pilot.eprj3.sch_parser import SafeEschPatcher, _point_on_segment

    sch_p = tmp_path / "tjunc_wire.esch2"
    sym_2p = "1442000000000002"
    dev_2p = "3442000000000002"
    pg_u = "ea42000000000002"

    def _pa(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "parentId": pid, "key": k, "value": v, "keyVisible": False, "valueVisible": False, "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9, "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": "LEFT_BOTTOM"})

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN_T", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -10, "y": 0, "length": 5, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pa("pa1", 5, "p1", "Pin Name", "1"),
        _pa("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 10, "y": 0, "length": 5, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pa("pa3", 8, "p2", "Pin Name", "2"),
        _pa("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART_2P_T", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "100nF"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_t2", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        # U_A at (210, 400): Pin 1 at (200, 400) = GND, Pin 2 at (220, 400) = $1N5
        _rec("COMPONENT", "c_ua", 10, {"partId": "pid1", "x": 210, "y": 400, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cua1", 11, "c_ua", "Symbol", sym_2p),
        _ca("cua2", 12, "c_ua", "Device", dev_2p),
        _ca("cua3", 13, "c_ua", "Designator", "U_A"),
        _ca("cua4", 14, "c_ua", "Value", "IC_X"),
        # C_T at (290, 400): Pin 1 at (280, 400) = GND, Pin 2 at (300, 400) sits at T-junction of 3 segments in w_t
        _rec("COMPONENT", "c_ct", 15, {"partId": "pid1", "x": 290, "y": 400, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cct1", 16, "c_ct", "Symbol", sym_2p),
        _ca("cct2", 17, "c_ct", "Device", dev_2p),
        _ca("cct3", 18, "c_ct", "Designator", "C_T"),
        _ca("cct4", 19, "c_ct", "Value", "100nF"),
        # Multi-segment T-junction wire group w_t: segA (220,400)->(300,400), segB (300,400)->(340,400), segC (300,400)->(300,440)
        _rec("WIRE", "w_t", 20, {"zIndex": 5}),
        _rec("LINE", "segA", 21, {"startX": 220, "startY": 400, "endX": 300, "endY": 400, "lineGroup": "w_t"}),
        _rec("LINE", "segB", 22, {"startX": 300, "startY": 400, "endX": 340, "endY": 400, "lineGroup": "w_t"}),
        _rec("LINE", "segC", 23, {"startX": 300, "startY": 400, "endX": 300, "endY": 440, "lineGroup": "w_t"}),
        _ca("awt", 24, "w_t", "NET", "$1N5"),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    patcher = SafeEschPatcher(sdoc)

    patcher.remap_pin_net("U_A", "2", "$1N5", "VBUS_FILT")
    patcher.remap_pin_net("C_T", "2", "$1N5", "VBUS_FILT")

    sch_p.write_text("\n".join(patcher.apply_to_lines(sch_p.read_text(encoding="utf-8").splitlines())) + "\n", encoding="utf-8", newline="\n")
    re_sdoc = parse_esch2(sch_p)

    assert re_sdoc.get_component_pin_nets("U_A")["2"] == "VBUS_FILT"
    assert re_sdoc.get_component_pin_nets("C_T")["2"] == "VBUS_FILT"
    ct_tip = re_sdoc.get_component_pin_tips("c_ct")["2"]
    touching_ct = [
        wg for wg in re_sdoc.wires.values()
        if any(_point_on_segment(ct_tip[0], ct_tip[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.5) for s in wg.segments)
    ]
    assert len(touching_ct) >= 1 or "NET" in re_sdoc.components["c_ct"].pin_attrs.get("p2", {})


def test_sch_erc_cleaner_preserves_verified_supplier_part_and_syncs_pcb_bom(tmp_path: Path) -> None:
    """Verified synthesized DEVICE keeps Supplier Part in .esch2; sync_pcb_bom_device_meta aligns .epcb2 DEVICE META."""
    from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues, sync_pcb_bom_device_meta
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    sch_p = tmp_path / "S1.esch2"
    pcb_p = tmp_path / "P1.epcb2"
    sym_2p = "1443000000000001"
    dev_old = "3443000000000001"
    dev_new = "3443000000000002"
    fp_u = "2443000000000001"
    pg_u = "ea43000000000001"

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -10, "y": 0, "length": 5, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _ca("pa1", 5, "p1", "Pin Name", "1"),
        _ca("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 10, "y": 0, "length": 5, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _ca("pa3", 8, "p2", "Pin Name", "2"),
        _ca("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_old, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "OLD_CAP", "tags": [], "source": "old_src|lib", "images": [], "attributes": {"Symbol": sym_2p, "Value": "100nF", "Supplier Part": "C9990001", "Manufacturer Part": "OLD_MPN"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_new, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "UPZ1608U471-1R5TF", "tags": ["0603"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "470Ω@100MHz", "Supplier Part": "C74335", "Supplier": "LCSC", "Manufacturer Part": "UPZ1608U471-1R5TF"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_v", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "c1", 10, {"partId": "pid1", "x": 200, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("c1a1", 11, "c1", "Symbol", sym_2p),
        _ca("c1a2", 12, "c1", "Device", dev_old),
        _ca("c1a3", 13, "c1", "Designator", "C1"),
        _ca("c1a4", 14, "c1", "Unique ID", "gge1"),
        _ca("c1a5", 15, "c1", "Value", "1uF"),
        _ca("c1a6", 16, "c1", "Supplier Part", "C15849"),
        _ca("c1a7", 17, "c1", "Supplier", "LCSC"),
        _ca("c1a8", 18, "c1", "Manufacturer Part", "CL10A105KB8NNNC"),
        _rec("COMPONENT", "fb1", 20, {"partId": "pid1", "x": 400, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("fb1a1", 21, "fb1", "Symbol", sym_2p),
        _ca("fb1a2", 22, "fb1", "Device", dev_new),
        _ca("fb1a3", 23, "fb1", "Designator", "FB1"),
        _ca("fb1a4", 24, "fb1", "Unique ID", "gge2"),
        _ca("fb1a5", 25, "fb1", "Value", "470Ω@100MHz"),
        _ca("fb1a6", 26, "fb1", "Supplier Part", "C74335"),
        _ca("fb1a7", 27, "fb1", "Supplier", "LCSC"),
        _ca("fb1a8", 28, "fb1", "Manufacturer Part", "UPZ1608U471-1R5TF"),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "C0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_old, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "OLD_CAP", "tags": [], "source": "old_src|lib", "images": [], "attributes": {"Footprint": fp_u, "Value": "100nF", "Supplier Part": "C9990001", "Manufacturer Part": "OLD_MPN"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_sync1", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 4, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 800, 800, 800, 800, 0, 0, 0]}),
        _rec("COMPONENT", "pc1", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "C1", "Unique ID": "gge1", "Footprint": fp_u, "Device": dev_old, "Value": "1uF", "Supplier Part": "C15849", "Manufacturer Part": "CL10A105KB8NNNC"}}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    lcsc_meta = {
        "C15849": {"source": "f474|0819", "title": "CL10A105KB8NNNC", "description": "1uF", "otherProperty": {"Supplier Part": "C15849", "Supplier": "LCSC", "Manufacturer Part": "CL10A105KB8NNNC", "Value": "1uF"}},
        "C74335": {"source": "610f|0819", "title": "UPZ1608U471-1R5TF", "description": "470R FB", "otherProperty": {"Supplier Part": "C74335", "Supplier": "LCSC", "Manufacturer Part": "UPZ1608U471-1R5TF", "Impedance @ Frequency": "470Ω@100MHz"}},
    }
    clean_schematic_erc_issues(sch_p, lcsc_meta_by_id=lcsc_meta, strip_unverified_local_supplier=True)
    sync_pcb_bom_device_meta(pcb_p, [sch_p])

    re_sch = parse_esch2(sch_p)
    fb1 = re_sch.get_component("FB1")
    assert fb1 is not None
    assert fb1.child_attrs["Supplier Part"][1] == "C74335"
    assert fb1.child_attrs["Supplier"][1] == "LCSC"
    assert re_sch.device_meta[fb1.device_uuid]["source"] == "610f|0819"
    assert "C15849" in pcb_p.read_text(encoding="utf-8") and "C9990001" not in pcb_p.read_text(encoding="utf-8")

    # Sanity parse PCB after sync
    assert parse_epcb2(pcb_p).components["pc1"].attrs["Supplier Part"] == "C15849"
    _ = SafeEpcb2Patcher


def test_split_net_insert_names_residual_unnamed_parent_wire(tmp_path: Path) -> None:
    """split_net_insert names originally unnamed parent WIRE touching upstream pins so added shunt shares exact net."""
    from rf_pilot.engine.net_split_surgery import SeriesBranchSpec, SeriesSplitSpec, split_net_insert
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
    from rf_pilot.eprj3.sch_parser import SafeEschPatcher

    sch_p = tmp_path / "unnamed_parent.esch2"
    pcb_p = tmp_path / "unnamed_parent.epcb2"
    sym_2p = "1444000000000001"
    dev_2p = "3444000000000001"
    fp_u = "2444000000000001"
    pg_u = "ea44000000000001"

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -10, "y": 0, "length": 5, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _ca("pa1", 5, "p1", "Pin Name", "1"),
        _ca("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 10, "y": 0, "length": 5, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _ca("pa3", 8, "p2", "Pin Name", "2"),
        _ca("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "1k"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_u", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "c_u", 10, {"partId": "pid1", "x": 200, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cu1", 11, "c_u", "Symbol", sym_2p), _ca("cu2", 12, "c_u", "Device", dev_2p), _ca("cu3", 13, "c_u", "Designator", "U_DRV"),
        _rec("COMPONENT", "c_r", 14, {"partId": "pid1", "x": 280, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cr1", 15, "c_r", "Symbol", sym_2p), _ca("cr2", 16, "c_r", "Device", dev_2p), _ca("cr3", 17, "c_r", "Designator", "R_BIAS"),
        _rec("COMPONENT", "c_d", 18, {"partId": "pid1", "x": 360, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cd1", 19, "c_d", "Symbol", sym_2p), _ca("cd2", 20, "c_d", "Device", dev_2p), _ca("cd3", 21, "c_d", "Designator", "D_CLAMP"),
        # Single unnamed WIRE connecting U_DRV.1 (190,300), R_BIAS.1 (270,300), D_CLAMP.1 (350,300)
        _rec("WIRE", "w_anon", 22, {"zIndex": 5}),
        _rec("LINE", "l_anon1", 23, {"startX": 190, "startY": 300, "endX": 270, "endY": 300, "lineGroup": "w_anon"}),
        _rec("LINE", "l_anon2", 24, {"startX": 270, "startY": 300, "endX": 350, "endY": 300, "lineGroup": "w_anon"}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART", "tags": [], "source": "", "images": [], "attributes": {"Footprint": fp_u, "Value": "1k"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_u", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 4, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 900, 1200, 900, 1200, 0, 0, 0]}),
        _rec("PAD_NET", '["PAD_NET","pcu","1","e1"]', 5, {"padNet": "$1N10"}),
        _rec("COMPONENT", "pcu", 6, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "U_DRV", "Footprint": fp_u, "Device": dev_2p}}),
        _rec("PAD_NET", '["PAD_NET","pcr","1","e1"]', 7, {"padNet": "$1N10"}),
        _rec("COMPONENT", "pcr", 8, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "R_BIAS", "Footprint": fp_u, "Device": dev_2p}}),
        _rec("PAD_NET", '["PAD_NET","pcd","1","e1"]', 9, {"padNet": "$1N10"}),
        _rec("COMPONENT", "pcd", 10, {"layerId": 1, "x": 600, "y": 400, "angle": 0, "attrs": {"Designator": "D_CLAMP", "Footprint": fp_u, "Device": dev_2p}}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    sch_doc = parse_esch2(sch_p)
    sch_patcher = SafeEschPatcher(sch_doc)
    split_net_insert(
        doc,
        SafeEpcb2Patcher(doc),
        sch_patcher,
        SeriesSplitSpec(
            source_net="$1N10",
            branches=[SeriesBranchSpec(new_downstream_net="$1N10_FILT", downstream_pins=[("D_CLAMP", "1")], insert_components=[{"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}])],
        ),
        route_after=False,
    )
    sch_p.write_text("\n".join(sch_patcher.apply_to_lines(sch_p.read_text(encoding="utf-8").splitlines())) + "\n", encoding="utf-8", newline="\n")
    re_sch = parse_esch2(sch_p)
    assert re_sch.get_component_pin_nets("U_DRV")["1"] == "$1N10"
    assert re_sch.get_component_pin_nets("R_BIAS")["1"] == "$1N10"
    assert re_sch.get_component_pin_nets("D_CLAMP")["1"] == "$1N10_FILT"


def test_relocate_via_in_pad_clears_unplugged_via_and_preserves_connectivity(tmp_path: Path) -> None:
    """relocate_unplugged_vias_in_smd_pads moves needed vias outside pad + removes redundant ones, clearing UNPLUGGED_VIA_IN_SMD_PAD."""
    from rf_pilot.engine.cad_dfm_rules import run_cad_dfm_and_analog_interface_audit
    from rf_pilot.engine.pour_cleanup import relocate_unplugged_vias_in_smd_pads
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    pcb_p = tmp_path / "vip_reloc.epcb2"
    fp_smd = "2445000000000001"
    fp_ep = "2445000000000002"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_smd, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": 0, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 36.0, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_ep, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "EP_GND", "description": "EP", "tags": ["QFN"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "ep1", 3, {"layerId": 1, "num": "1", "centerX": 0, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 100.0, "height": 100.0, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_vip", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "SIGNAL", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 5, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 800, 1000, 800, 1000, 0, 0, 0]}),
        # Pad A (SIG_A): open via inside pad + L2 trace -> must relocate outside + stub + L2 bridge
        _rec("PAD_NET", '["PAD_NET","ca","1","e1"]', 6, {"padNet": "SIG_A"}),
        _rec("COMPONENT", "ca", 7, {"layerId": 1, "x": 250, "y": 400, "angle": 0, "attrs": {"Designator": "R_A", "Footprint": fp_smd}}),
        _rec("VIA", "va1", 8, {"netName": "SIG_A", "centerX": 250, "centerY": 400, "holeDiameter": 12.0, "viaDiameter": 20.0, "viaType": "NORMAL"}),
        _rec("LINE", "la2", 9, {"netName": "SIG_A", "layerId": 2, "startX": 250, "startY": 400, "endX": 250, "endY": 550, "width": 8.0}),
        # Pad B (SIG_B): redundant open via inside pad (no opposite-side pour/trace) -> must delete
        _rec("PAD_NET", '["PAD_NET","cb","1","e1"]', 10, {"padNet": "SIG_B"}),
        _rec("COMPONENT", "cb", 11, {"layerId": 1, "x": 500, "y": 400, "angle": 0, "attrs": {"Designator": "R_B", "Footprint": fp_smd}}),
        _rec("VIA", "vb1", 12, {"netName": "SIG_B", "centerX": 500, "centerY": 400, "holeDiameter": 12.0, "viaDiameter": 20.0, "viaType": "NORMAL"}),
        # Pad C (GND EP 100x100): intentional thermal via -> keep untouched
        _rec("PAD_NET", '["PAD_NET","cc","1","ep1"]', 13, {"padNet": "GND"}),
        _rec("COMPONENT", "cc", 14, {"layerId": 1, "x": 750, "y": 400, "angle": 0, "attrs": {"Designator": "U_EP", "Footprint": fp_ep}}),
        _rec("VIA", "vc1", 15, {"netName": "GND", "centerX": 750, "centerY": 400, "holeDiameter": 12.0, "viaDiameter": 20.0, "viaType": "NORMAL"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = relocate_unplugged_vias_in_smd_pads(doc, patcher, dry_run=False)
    assert res["relocated_count"] == 1
    assert res["removed_redundant_count"] == 1

    out_pcb = patcher.write_to_project(tmp_path / "vip_out")
    re_doc = parse_epcb2(out_pcb)
    # Only non-EP pads should have 0 UNPLUGGED_VIA_IN_SMD_PAD; U_EP kept its thermal via
    assert "vc1" in re_doc.vias
    assert "vb1" not in re_doc.vias
    assert "va1" not in re_doc.vias
    sig_a_vias = [v for v in re_doc.vias.values() if v.net_name == "SIG_A"]
    assert len(sig_a_vias) == 1
    assert not any(i.code == "UNPLUGGED_VIA_IN_SMD_PAD" and ("R_A" in i.designators or "R_B" in i.designators) for i in run_cad_dfm_and_analog_interface_audit(re_doc))


def test_clean_schematic_erc_never_strips_valid_lcsc_supplier_part(tmp_path: Path) -> None:
    """clean_schematic_erc_in_patcher preserves valid Cxxxxxx Supplier Part even when lcsc_meta_by_id={}, stripping only placeholders."""
    from rf_pilot.engine.sch_erc_cleaner import clean_schematic_erc_issues

    sch_p = tmp_path / "keep_sp.esch2"
    sym_2p = "1446000000000001"
    dev_a = "3446000000000001"
    dev_b = "3446000000000002"
    dev_c = "3446000000000003"
    pg_u = "ea46000000000001"

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_a, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "C15849", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "1uF", "Supplier Part": "C15849", "Supplier": "LCSC"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_b, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "C22859", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "10Ω", "Supplier Part": "C22859", "Supplier": "LCSC"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_c, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PLACEHOLDER", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "1kΩ", "Supplier Part": "TBD_PART", "Supplier": "LOCAL"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_keep", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "ca", 10, {"partId": "pid1", "x": 200, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("ca1", 11, "ca", "Symbol", sym_2p), _ca("ca2", 12, "ca", "Device", dev_a), _ca("ca3", 13, "ca", "Designator", "C14"), _ca("ca4", 14, "ca", "Supplier Part", "C15849"), _ca("ca5", 15, "ca", "Supplier", "LCSC"),
        _rec("COMPONENT", "cb", 20, {"partId": "pid1", "x": 400, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cb1", 21, "cb", "Symbol", sym_2p), _ca("cb2", 22, "cb", "Device", dev_b), _ca("cb3", 23, "cb", "Designator", "R5"), _ca("cb4", 24, "cb", "Supplier Part", "C22859"), _ca("cb5", 25, "cb", "Supplier", "LCSC"),
        _rec("COMPONENT", "cc", 30, {"partId": "pid1", "x": 600, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cc1", 31, "cc", "Symbol", sym_2p), _ca("cc2", 32, "cc", "Device", dev_c), _ca("cc3", 33, "cc", "Designator", "R_PH"), _ca("cc4", 34, "cc", "Supplier Part", "TBD_PART"), _ca("cc5", 35, "cc", "Supplier", "LOCAL"),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    clean_schematic_erc_issues(sch_p, lcsc_meta_by_id={}, strip_unverified_local_supplier=True)

    re_sch = parse_esch2(sch_p)
    assert re_sch.get_component("C14").child_attrs["Supplier Part"][1] == "C15849"
    assert re_sch.get_component("C14").child_attrs["Supplier"][1] == "LCSC"
    assert re_sch.get_component("R5").child_attrs["Supplier Part"][1] == "C22859"
    assert re_sch.get_component("R_PH").child_attrs["Supplier Part"][1] == ""


def test_apply_interface_polarity_silkscreen_pin_order_horizontal_and_vertical() -> None:
    """Horizontal 2-pin connector reflects left-to-right pad order; vertical emits separate per-pin labels near each pad."""
    from rf_pilot.engine.dfm_thermal_fixer import apply_interface_polarity_silkscreen
    from rf_pilot.eprj3.parser import ComponentPrimitive, LinePrimitive, PadPrimitive, PcbDocument, SafeEpcb2Patcher

    doc = PcbDocument(source_path=Path("pol.epcb2"), doc_uuid="pcb_pol", client="rf_pilot", max_ticket=100, pcb_block_end_line=0)
    pts = [(0, 0), (1000, 0), (1000, 1000), (0, 1000), (0, 0)]
    for idx in range(len(pts) - 1):
        doc.board_outline.append(LinePrimitive(f"bo{idx}", idx + 1, "", 11, float(pts[idx][0]), float(pts[idx][1]), float(pts[idx + 1][0]), float(pts[idx + 1][1]), 5.0))

    # Horizontal connector J_H: Pin 1 left (120, 200) = GND, Pin 2 right (220, 200) = 3V3 -> "GND / +3V3"
    jh = ComponentPrimitive("c_jh", 10, 1, 170.0, 200.0, 0.0, designator="J_H", attrs={"Designator": "J_H", "DeviceName": "HDR_2P"})
    doc.components[jh.id] = jh
    doc.component_pin_nets[jh.id] = {"1": "GND", "2": "3V3"}
    doc.pads[f"{jh.id}e1"] = PadPrimitive(f"{jh.id}e1", 11, "GND", 1, "1", 120.0, 200.0, 0.0, {"padType": "RECT", "width": 35.0, "height": 35.0})
    doc.pads[f"{jh.id}e2"] = PadPrimitive(f"{jh.id}e2", 12, "3V3", 1, "2", 220.0, 200.0, 0.0, {"padType": "RECT", "width": 35.0, "height": 35.0})

    # Vertical terminal J_V: Pin 1 top (500, 700) = GND, Pin 2 bottom (500, 560) = $1N7 -> "GND" near (500, 700), "+" near (500, 560)
    jv = ComponentPrimitive("c_jv", 20, 1, 500.0, 630.0, 0.0, designator="J_V", attrs={"Designator": "J_V", "DeviceName": "TERM_2P"})
    doc.components[jv.id] = jv
    doc.component_pin_nets[jv.id] = {"1": "GND", "2": "$1N7"}
    doc.pads[f"{jv.id}e1"] = PadPrimitive(f"{jv.id}e1", 21, "GND", 1, "1", 500.0, 700.0, 0.0, {"padType": "RECT", "width": 45.0, "height": 45.0})
    doc.pads[f"{jv.id}e2"] = PadPrimitive(f"{jv.id}e2", 22, "$1N7", 1, "2", 500.0, 560.0, 0.0, {"padType": "RECT", "width": 45.0, "height": 45.0})

    res = apply_interface_polarity_silkscreen(doc, SafeEpcb2Patcher(doc), dry_run=False)
    assert res["applied"] is True
    jh_labels = [lb for lb in res["labels"] if lb["designator"] == "J_H"]
    assert len(jh_labels) == 1 and jh_labels[0]["text"] == "GND / +3V3"

    jv_labels = {lb["text"]: lb for lb in res["labels"] if lb["designator"] == "J_V"}
    assert set(jv_labels.keys()) == {"GND", "+"}
    assert abs(jv_labels["GND"]["y_mil"] - 700.0) < abs(jv_labels["GND"]["y_mil"] - 560.0)
    assert abs(jv_labels["+"]["y_mil"] - 560.0) < abs(jv_labels["+"]["y_mil"] - 700.0)


def test_auto_place_clean_silkscreen_zero_overlap_next_to_large_pad(tmp_path: Path) -> None:
    """auto_place_clean_silkscreen escapes a huge neighboring DPAK tab pad with remaining_pad_overlaps == 0."""
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    pcb_p = tmp_path / "large_pad_silk.epcb2"
    fp_r = "2447000000000001"
    fp_tab = "2447000000000002"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_tab, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "DPAK_TAB", "description": "DPAK", "tags": ["DPAK"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "t1", 3, {"layerId": 1, "num": "1", "centerX": 0, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 220.0, "height": 220.0, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_lp", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "TOP_SILK", "layerName": "TopSilk", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 5, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 1000, 1000, 1000, 1000, 0, 0, 0]}),
        _rec("COMPONENT", "c_tab", 10, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U_TAB", "Footprint": fp_tab}}),
        _rec("ATTR", "at_tab", 11, {"parentId": "c_tab", "layerId": 3, "x": 450, "y": 630, "key": "Designator", "value": "U_TAB", "valueVisible": True, "fontSize": 45, "strokeWidth": 6, "angle": 0, "origin": "LEFT_BOTTOM"}),
        # R_EDGE placed right beside the 220x220 tab pad with initial Designator colliding right inside the tab!
        _rec("COMPONENT", "c_re", 12, {"layerId": 1, "x": 360, "y": 500, "angle": 0, "attrs": {"Designator": "R_EDGE", "Footprint": fp_r}}),
        _rec("ATTR", "at_re", 13, {"parentId": "c_re", "layerId": 3, "x": 420, "y": 490, "key": "Designator", "value": "R_EDGE", "valueVisible": True, "fontSize": 45, "strokeWidth": 6, "angle": 0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    res = auto_place_clean_silkscreen(doc, SafeEpcb2Patcher(doc))
    assert res["remaining_pad_overlaps"] == 0


def test_apply_trimmer_overvoltage_fix_names_unnamed_sch_wire(tmp_path: Path) -> None:
    """apply_trimmer_overvoltage_fix names an originally unnamed U_REG-R_TOP-R_POT schematic wire so R_clamp shares adj_net."""
    from rf_pilot.engine.net_split_surgery import apply_trimmer_overvoltage_fix
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
    from rf_pilot.eprj3.sch_parser import SafeEschPatcher

    sch_p = tmp_path / "trim_anon.esch2"
    pcb_p = tmp_path / "trim_anon.epcb2"
    sym_2p = "1448000000000001"
    dev_2p = "3448000000000001"
    fp_u = "2448000000000001"
    pg_u = "ea48000000000001"

    def _ca(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"x": None, "y": None, "rotation": 0, "color": None, "fontFamily": None, "fontSize": None, "fontWeight": False, "italic": False, "underline": False, "strikeout": False, "align": None, "value": v, "keyVisible": False, "valueVisible": k in ("Designator", "Value"), "key": k, "fillColor": None, "parentId": cid, "zIndex": tk})

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TWO_PIN", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -10, "y": 0, "length": 5, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _ca("pa1", 5, "p1", "Pin Name", "1"), _ca("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 10, "y": 0, "length": 5, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _ca("pa3", 8, "p2", "Pin Name", "2"), _ca("pa4", 9, "p2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART", "tags": [], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Value": "1k"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": pg_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "sch_tr", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "c_reg", 10, {"partId": "pid1", "x": 200, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("crg1", 11, "c_reg", "Symbol", sym_2p), _ca("crg2", 12, "c_reg", "Device", dev_2p), _ca("crg3", 13, "c_reg", "Designator", "U_REG"),
        _rec("COMPONENT", "c_pot", 14, {"partId": "pid1", "x": 280, "y": 300, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _ca("cpt1", 15, "c_pot", "Symbol", sym_2p), _ca("cpt2", 16, "c_pot", "Device", dev_2p), _ca("cpt3", 17, "c_pot", "Designator", "R_POT"),
        _rec("WIRE", "w_adj", 20, {"zIndex": 5}),
        _rec("LINE", "l_adj", 21, {"startX": 190, "startY": 300, "endX": 270, "endY": 300, "lineGroup": "w_adj"}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_u, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PART", "tags": [], "source": "", "images": [], "attributes": {"Footprint": fp_u, "Value": "1k"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_tr", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 4, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 900, 1200, 900, 1200, 0, 0, 0]}),
        _rec("PAD_NET", '["PAD_NET","preg","1","e1"]', 5, {"padNet": "$1N10"}),
        _rec("COMPONENT", "preg", 6, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "U_REG", "Footprint": fp_u, "Device": dev_2p}}),
        _rec("PAD_NET", '["PAD_NET","ppot","1","e1"]', 7, {"padNet": "$1N10"}),
        _rec("COMPONENT", "ppot", 8, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "R_POT", "Footprint": fp_u, "Device": dev_2p}}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    sch_patcher = SafeEschPatcher(parse_esch2(sch_p))
    fix = apply_trimmer_overvoltage_fix(
        doc, SafeEpcb2Patcher(doc), sch_patcher,
        {"pot_leg": "lower_leg", "r_top_ohm": 220.0, "r_pot_ohm": 5000.0, "adj_net": "$1N10", "ref_net": "GND", "pot_designator": "R_POT", "route_after": False},
    )
    sch_p.write_text("\n".join(sch_patcher.apply_to_lines(sch_p.read_text(encoding="utf-8").splitlines())) + "\n", encoding="utf-8", newline="\n")
    re_sch = parse_esch2(sch_p)
    r_clamp_des = fix["inserted_component"]["designator"]
    assert re_sch.get_component_pin_nets("U_REG")["1"] == "$1N10"
    assert re_sch.get_component_pin_nets(r_clamp_des)["1"] == "$1N10"


def test_auto_place_clean_silkscreen_avoids_existing_string_gnd(tmp_path: Path) -> None:
    """auto_place_clean_silkscreen pre-populates free STRING polygons ('GND') so designators never overlap them."""
    from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
    from rf_pilot.engine.preflight import designator_text_polygon
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    pcb_p = tmp_path / "str_avoid.epcb2"
    fp_r = "2448000000000002"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("PAD", "e1", 3, {"layerId": 1, "num": "1", "centerX": -31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("PAD", "e2", 4, {"layerId": 1, "num": "2", "centerX": 31.5, "centerY": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "pcb_sg", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("CANVAS", "CANVAS", 1, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "TOP_SILK", "layerName": "TopSilk", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 5, {"layerId": 11, "width": 5, "path": [0, 0, "L", 0, 1000, 1000, 1000, 1000, 0, 0, 0]}),
        # Free STRING "GND" sitting right above R_S1 at (480, 526)
        _rec("STRING", "str_gnd", 10, {"layerId": 3, "x": 480, "y": 526, "text": "GND", "fontSize": 32, "strokeWidth": 5, "angle": 0, "origin": "LEFT_BOTTOM"}),
        _rec("COMPONENT", "c_rs1", 11, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "R_S1", "Footprint": fp_r}}),
        _rec("ATTR", "at_rs1", 12, {"parentId": "c_rs1", "layerId": 3, "x": 480, "y": 526, "key": "Designator", "value": "R_S1", "valueVisible": True, "fontSize": 45, "strokeWidth": 6, "angle": 0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    auto_place_clean_silkscreen(doc, SafeEpcb2Patcher(doc))
    gnd_poly = _string_text_polygon(doc.compacted_records[("STRING", "str_gnd")].data)
    rs1_attr = next(r.data for (rt, _), r in doc.compacted_records.items() if rt == "ATTR" and r.data.get("parentId") == "c_rs1" and r.data.get("key") == "Designator")
    rs1_poly = designator_text_polygon(rs1_attr)
    assert gnd_poly is not None and rs1_poly is not None
    assert not rs1_poly.intersects(gnd_poly)
