"""Synthetic non-board-specific unit tests for M2 Extension:
- Generic 2D Schematic Label / Text / Subcircuit Zero-Overlap Solver (`sch_label_layout.py`)
- Generic Global 2D Zero-Collision PCB Silkscreen Optimizer with upright font stepdown (`router_silkscreen.py`)
- Adjacent header polarity silkscreen coverage (`dfm_thermal_fixer.py`)
- Legacy embedded SYMBOL `SCHEMA_REQUIRED` field backfill (`self_heal.py`)
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.dfm_thermal_fixer import apply_interface_polarity_silkscreen
from rf_pilot.engine.net_split_surgery import (
    SeriesBranchSpec,
    SeriesSplitSpec,
    apply_power_rail_protection,
    apply_trimmer_overvoltage_fix,
    split_net_insert,
)
from rf_pilot.engine.preflight import designator_text_polygon
from rf_pilot.engine.router_silkscreen import auto_place_clean_silkscreen
from rf_pilot.engine.sch_label_layout import (
    compute_sch_overlap_count,
    optimize_schematic_labels_file,
    pick_free_sch_subcircuit_slot,
)
from rf_pilot.engine.self_heal import sanitize_v3_schema_files
from rf_pilot.eprj3.geometry import component_body_box
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2
from shapely.geometry import box as shapely_box


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def test_sch_2d_zero_overlap_solver_wires_pins_titleblock_and_subcircuits(tmp_path: Path) -> None:
    """Schematic 2D solver eliminates overlaps across NET/Designator/Value labels, wires, titleblock & subcircuits while preserving netlist."""
    sch_p = tmp_path / "P1.esch2"
    sym_uuid = "sym2p_layout_0001"
    dev_uuid = "dev2p_layout_0001"
    frame_sym = "sym_frame_a4_0001"
    frame_dev = "dev_frame_a4_0001"
    sheet_uuid = "sheet_layout_0001"

    def _pin(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "pid1", "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False}),
            _rec("ATTR", f"{pid}p", tk + 2, {"partId": "pid1", "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False}),
        ]

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_uuid}),
        _rec("META", "META", 2, {"title": "RES_2P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 4, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_pin("p1", 5, -20.0, 0.0, 180, "1", "1"),
        *_pin("p2", 8, 20.0, 0.0, 0, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": frame_sym}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "source": "", "docType": 20}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_uuid}),
        _rec("META", "META", 11, {"title": "R_10K", "source": "lcsc", "attributes": {"Symbol": sym_uuid, "Value": "10k", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": frame_dev}),
        _rec("META", "META", 13, {"title": "Drawing-Symbol_A4", "source": "", "attributes": {"Symbol": frame_sym}}),
        _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "SCH_PAGE", "uuid": sheet_uuid}),
        _rec("META", "META", 15, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 16, {"viewBox": [0, 0, 1169, 826], "scale": 1, "layerBrightness": "NORMAL"}),
        # Titleblock table in bottom-right [750..1120] x [50..200]
        _rec("COMPONENT", "frame1", 17, {"x": 580.0, "y": 410.0, "rotation": 0, "yAxisUp": True}),
        _rec("ATTR", "frame1_dev", 18, {"parentId": "frame1", "key": "Device", "value": frame_dev, "valueVisible": False}),
        _rec("TABLE", "tb1", 19, {"x": 750.0, "y": 50.0, "width": 370.0, "height": 150.0, "rows": 2, "cols": 2}),
        # R_X at (300, 400): pin1=(280, 400), pin2=(320, 400), with Designator & Value stacked on each other!
        _rec("COMPONENT", "c_rx", 20, {"partId": "pid1", "x": 300.0, "y": 400.0, "rotation": 0, "yAxisUp": True}),
        _rec("ATTR", "a_rx_dev", 21, {"parentId": "c_rx", "key": "Device", "value": dev_uuid, "valueVisible": False}),
        _rec("ATTR", "a_rx_sym", 22, {"parentId": "c_rx", "key": "Symbol", "value": sym_uuid, "valueVisible": False}),
        _rec("ATTR", "a_rx_des", 23, {"parentId": "c_rx", "key": "Designator", "value": "R501", "valueVisible": True, "x": 295.0, "y": 398.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("ATTR", "a_rx_val", 24, {"parentId": "c_rx", "key": "Value", "value": "10k", "valueVisible": True, "x": 295.0, "y": 398.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        # R_Y at (460, 400) connected by V_BUS_ALPHA wire; its Designator collides with NET label!
        _rec("COMPONENT", "c_ry", 25, {"partId": "pid1", "x": 460.0, "y": 400.0, "rotation": 0, "yAxisUp": True}),
        _rec("ATTR", "a_ry_dev", 26, {"parentId": "c_ry", "key": "Device", "value": dev_uuid, "valueVisible": False}),
        _rec("ATTR", "a_ry_sym", 27, {"parentId": "c_ry", "key": "Symbol", "value": sym_uuid, "valueVisible": False}),
        _rec("ATTR", "a_ry_des", 28, {"parentId": "c_ry", "key": "Designator", "value": "R502", "valueVisible": True, "x": 380.0, "y": 400.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        # Wire connecting R501.2 (320, 400) to R502.1 (440, 400), PLUS a redundant duplicate NET label on the same wire!
        _rec("WIRE", "w_bus", 29, {"line": ["ln_bus"]}),
        _rec("LINE", "ln_bus", 30, {"lineGroup": "w_bus", "startX": 320.0, "startY": 400.0, "endX": 440.0, "endY": 400.0}),
        _rec("ATTR", "at_bus_1", 31, {"parentId": "w_bus", "key": "NET", "value": "V_BUS_ALPHA", "valueVisible": True, "x": 378.0, "y": 400.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("ATTR", "at_bus_dup", 32, {"parentId": "w_bus", "key": "NET", "value": "V_BUS_ALPHA", "valueVisible": True, "x": 379.0, "y": 401.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        # Input & Output wires
        _rec("WIRE", "w_in", 33, {"line": ["ln_in"]}),
        _rec("LINE", "ln_in", 34, {"lineGroup": "w_in", "startX": 200.0, "startY": 400.0, "endX": 280.0, "endY": 400.0}),
        _rec("ATTR", "at_in", 35, {"parentId": "w_in", "key": "NET", "value": "VIN_SYS_A", "valueVisible": True, "x": 295.0, "y": 398.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("WIRE", "w_out", 36, {"line": ["ln_out"]}),
        _rec("LINE", "ln_out", 37, {"lineGroup": "w_out", "startX": 480.0, "startY": 400.0, "endX": 560.0, "endY": 400.0}),
        _rec("ATTR", "at_out", 38, {"parentId": "w_out", "key": "NET", "value": "VOUT_SYS_A", "valueVisible": True, "x": 510.0, "y": 402.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc_before = parse_esch2(sch_p)
    nets_before_rx = doc_before.get_component_pin_nets("R501")
    nets_before_ry = doc_before.get_component_pin_nets("R502")
    assert compute_sch_overlap_count(doc_before) > 0

    # Test obstacle-free subcircuit slot finder keeps out of titleblock & components/wires
    extra_occ: list[tuple[float, float, float, float]] = []
    sx1, sy1 = pick_free_sch_subcircuit_slot(doc_before, anchor_des="R501", half_w=55.0, half_h=30.0, clearance_mil=40.0, extra_occupied=extra_occ)
    extra_occ.append((sx1 - 65.0, sy1 - 40.0, sx1 + 65.0, sy1 + 40.0))
    sx2, sy2 = pick_free_sch_subcircuit_slot(doc_before, anchor_des="R501", half_w=55.0, half_h=30.0, clearance_mil=40.0, extra_occupied=extra_occ)
    assert abs(sx1 - sx2) > 50.0 or abs(sy1 - sy2) > 35.0
    # Must not land in titleblock [750..1120] x [50..200]
    assert not (sx1 > 700.0 and sy1 < 240.0)
    assert not (sx2 > 700.0 and sy2 < 240.0)

    opt_res = optimize_schematic_labels_file(sch_p, deduplicate_net_attrs=True)
    assert opt_res["before_overlap_count"] > 0
    assert opt_res["after_overlap_count"] == 0
    assert opt_res["deduplicated_net_attrs"] >= 1
    assert len(opt_res["moved_labels"]) >= 3

    doc_after = parse_esch2(sch_p)
    assert doc_after.get_component_pin_nets("R501") == nets_before_rx
    assert doc_after.get_component_pin_nets("R502") == nets_before_ry
    assert compute_sch_overlap_count(doc_after) == 0


def test_pcb_global_2d_zero_collision_silkscreen_dense_cluster_and_dual_headers(tmp_path: Path) -> None:
    """PCB global 2D optimizer resolves dense 8-part cluster with upright font stepdown & labels BOTH adjacent power headers."""
    pcb_p = tmp_path / "src_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_dense_m2"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1400.0, 900.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]

    # Crowded 6x 0603 passives + 1 SOT-23 + 1 SOIC-8 IC whose initial 45mil Designators collide heavily
    passives = [("C201", 300.0, 450.0), ("C202", 385.0, 450.0), ("R201", 470.0, 450.0), ("R202", 300.0, 520.0), ("C203", 385.0, 520.0), ("R203", 470.0, 520.0)]
    for des, cx, cy in passives:
        cid = f"c_{des}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": des}}))
        lines.append(_rec("ATTR", f"a_{des}", tk + 1, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": 380.0, "y": 460.0, "fontSize": 45.0, "strokeWidth": 6.0, "angle": 180.0, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{cid}_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "V_ANA", "centerX": cx - 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        lines.append(_rec("PAD", f"{cid}_p2", tk + 3, {"layerId": 1, "num": "2", "netName": "GND", "centerX": cx + 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        tk += 4

    # SOT-23 Q201 at (580, 485)
    lines.append(_rec("COMPONENT", "c_q201", tk, {"layerId": 1, "x": 580.0, "y": 485.0, "angle": 0.0, "footprintName": "SOT-23", "attrs": {"Designator": "Q201"}}))
    lines.append(_rec("ATTR", "a_q201", tk + 1, {"parentId": "c_q201", "key": "Designator", "value": "Q201", "valueVisible": True, "layerId": 3, "x": 465.0, "y": 515.0, "fontSize": 45.0, "strokeWidth": 6.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
    for pn, px, py in (("1", 555.0, 460.0), ("2", 605.0, 460.0), ("3", 580.0, 515.0)):
        lines.append(_rec("PAD", f"c_q201_p{pn}", tk + 1 + int(pn), {"layerId": 1, "num": pn, "netName": "V_ANA", "centerX": px, "centerY": py, "shapeType": "RECT", "width": 24.0, "height": 32.0, "holeDiameter": 0.0}))
    tk += 6

    # SOIC-8 U202 at (730, 485) with Designator trapped inside its own silkscreen body
    lines.append(_rec("COMPONENT", "c_u202", tk, {"layerId": 1, "x": 730.0, "y": 485.0, "angle": 0.0, "footprintName": "SOIC-8", "attrs": {"Designator": "U202"}}))
    lines.append(_rec("ATTR", "a_u202", tk + 1, {"parentId": "c_u202", "key": "Designator", "value": "U202", "valueVisible": True, "layerId": 3, "x": 700.0, "y": 475.0, "fontSize": 45.0, "strokeWidth": 6.0, "angle": 270.0, "origin": "LEFT_BOTTOM"}))
    lines.append(_rec("PAD", "c_u202_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "V_ANA", "centerX": 650.0, "centerY": 520.0, "shapeType": "RECT", "width": 28.0, "height": 50.0, "holeDiameter": 0.0}))
    lines.append(_rec("PAD", "c_u202_p5", tk + 3, {"layerId": 1, "num": "5", "netName": "GND", "centerX": 810.0, "centerY": 450.0, "shapeType": "RECT", "width": 28.0, "height": 50.0, "holeDiameter": 0.0}))
    lines.append(_rec("LINE", "c_u202_s1", tk + 4, {"layerId": 3, "startX": 675.0, "startY": 435.0, "endX": 785.0, "endY": 435.0, "strokeWidth": 6.0}))
    lines.append(_rec("LINE", "c_u202_s2", tk + 5, {"layerId": 3, "startX": 785.0, "startY": 435.0, "endX": 785.0, "endY": 535.0, "strokeWidth": 6.0}))
    lines.append(_rec("LINE", "c_u202_s3", tk + 6, {"layerId": 3, "startX": 785.0, "startY": 535.0, "endX": 675.0, "endY": 535.0, "strokeWidth": 6.0}))
    lines.append(_rec("LINE", "c_u202_s4", tk + 7, {"layerId": 3, "startX": 675.0, "startY": 535.0, "endX": 675.0, "endY": 435.0, "strokeWidth": 6.0}))
    tk += 10

    # Two adjacent 2-pin vertical power headers H10 and H11 only 115 mil apart!
    for hdes, hx, hnet in (("H10", 1020.0, "2.5V_SYS"), ("H11", 1135.0, "5V_SYS")):
        hcid = f"c_{hdes.lower()}"
        lines.append(_rec("COMPONENT", hcid, tk, {"layerId": 1, "x": hx, "y": 500.0, "angle": 0.0, "footprintName": "HDR-1x2", "attrs": {"Designator": hdes}}))
        lines.append(_rec("ATTR", f"a_{hdes.lower()}", tk + 1, {"parentId": hcid, "key": "Designator", "value": hdes, "valueVisible": True, "layerId": 3, "x": hx - 20.0, "y": 620.0, "fontSize": 36.0, "strokeWidth": 5.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{hcid}_p1", tk + 2, {"layerId": 12, "num": "1", "netName": "GND", "centerX": hx, "centerY": 450.0, "shapeType": "ELLIPSE", "width": 56.0, "height": 56.0, "holeDiameter": 32.0}))
        lines.append(_rec("PAD", f"{hcid}_p2", tk + 3, {"layerId": 12, "num": "2", "netName": hnet, "centerX": hx, "centerY": 550.0, "shapeType": "ELLIPSE", "width": 56.0, "height": 56.0, "holeDiameter": 32.0}))
        tk += 5

    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)

    pol_res = apply_interface_polarity_silkscreen(doc, patcher, target_designators=["H10", "H11"])
    assert pol_res["labels_added"] == 4  # GND + +2.5V on H10 AND GND + +5V on H11 (never skipped adjacent H11!)
    labeled_by_des = {lb["designator"]: set() for lb in pol_res["labels"]}
    for lb in pol_res["labels"]:
        labeled_by_des[lb["designator"]].add(lb["text"])
    assert "GND" in labeled_by_des["H10"] and "+2.5V" in labeled_by_des["H10"]
    assert "GND" in labeled_by_des["H11"] and "+5V" in labeled_by_des["H11"]

    silk_res = auto_place_clean_silkscreen(doc, patcher)
    assert silk_res["pcb_silkscreen_collisions_before"] > 0
    assert silk_res["pcb_silkscreen_collisions_after"] == 0

    out_proj = tmp_path / "out_proj"
    patcher.write_to_project(out_proj)
    doc_after = parse_epcb2(out_proj / "pcb" / "PCB1.epcb2")

    # Verify upright 0/90 only and tight small-passive distance
    for rec in doc_after.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            ang = float(rec.data.get("angle") or 0.0) % 360.0
            assert ang in (0.0, 90.0), f"Non-upright angle {ang} on {rec.data.get('value')}"
            comp = doc_after.components[str(rec.data["parentId"])]
            if (comp.designator or "").startswith(("C2", "R2")):
                tpoly = designator_text_polygon(rec.data)
                assert tpoly is not None
                cbody = shapely_box(*component_body_box(doc_after, comp))
                assert cbody.distance(tpoly) <= 85.0


def test_sanitize_v3_symbol_schema_required_backfill(tmp_path: Path) -> None:
    """Embedded SYMBOL records missing `locked`/`closed`/`strikeout` are deterministically backfilled."""
    sch_p = tmp_path / "P1.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_legacy_01"}),
        _rec("META", "META", 2, {"title": "LEGACY_SYM", "source": ""}),
        _rec("PIN", "pin1", 3, {"partId": "p1", "x": -10, "y": 0, "length": 10, "rotation": 180}),
        _rec("RECT", "rect1", 4, {"partId": "p1", "dotX1": -5, "dotY1": -5, "dotX2": 5, "dotY2": 5}),
        _rec("POLY", "poly_open", 5, {"partId": "p1", "points": [0, 0, 10, 0, 10, 10]}),
        _rec("POLY", "poly_closed", 6, {"partId": "p1", "points": [0, 0, 10, 0, 10, 10, 0, 0]}),
        _rec("BEZIER", "bez1", 7, {"partId": "p1", "points": [0, 0, 5, 5, 10, 0]}),
        _rec("TEXT", "txt1", 8, {"partId": "p1", "x": 0, "y": 10, "value": "U?"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sanitize_v3_schema_files(sch_p, None)

    out_lines = [ln for ln in sch_p.read_text(encoding="utf-8").splitlines() if "||" in ln]
    parsed = {json.loads(ln.split("||", 1)[0])["id"]: json.loads(ln.split("||", 1)[1].rstrip("|")) for ln in out_lines}
    assert parsed["pin1"]["locked"] is False
    assert parsed["rect1"]["locked"] is False
    assert parsed["bez1"]["locked"] is False
    assert parsed["poly_open"]["locked"] is False and parsed["poly_open"]["closed"] is False
    assert parsed["poly_closed"]["locked"] is False and parsed["poly_closed"]["closed"] is True
    assert parsed["txt1"]["strikeout"] is False


def test_functional_frames_chinese_titles_solid_wires_and_schema_validate(tmp_path: Path) -> None:
    """Modular Chinese-titled functional frames + direct internal solid wires pass schema & lceda-pro format_validate."""
    from tests.test_v44_net_split_and_parts import _build_synthetic_eprj3

    _eprj3, esch2, epcb2 = _build_synthetic_eprj3(tmp_path / "src", board_w_mil=2400.0, board_h_mil=1600.0)
    doc = parse_epcb2(epcb2)
    sdoc = parse_esch2(esch2)
    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sdoc)

    # 1) 12V power protection (PMOS + Zener + 100k + LED + R_led + FB + 2 decoupling caps)
    res_pwr = apply_power_rail_protection(
        doc, pcb_patcher, sch_patcher,
        {
            "vin_raw_net": "VIN_24V",
            "rail_v_min": 12.0,
            "rail_max_v": 12.0,
            "source_pins": [("J_PWR", "1")],
            "downstream_pins": [("U_REG", "1")],
            "include_led": True,
            "route_after": False,
        },
    )
    # 2) Debug 0Ω jumpers
    alloc = {c.designator.upper() for c in doc.components.values() if c.designator}
    res_0r = split_net_insert(
        doc, pcb_patcher, sch_patcher,
        SeriesSplitSpec(
            source_net="AUX_9V_BUS",
            new_upstream_net="AUX_9V_BUS",
            branches=[
                SeriesBranchSpec(
                    new_downstream_net="MOD_SEN_A",
                    downstream_pins=[("U_SEN", "1")],
                    insert_components=[{"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}],
                )
            ],
        ),
        alloc_des=alloc,
        route_after=False,
    )
    # 3) Repair patch (trimmer clamp)
    apply_trimmer_overvoltage_fix(
        doc, pcb_patcher, sch_patcher,
        {"r_top_ohm": 240.0, "r_pot_ohm": 20000.0, "v_out_nominal_v": 5.0, "v_downstream_abs_max_v": 5.5, "adj_net": "ADJ_NODE", "route_after": False},
        alloc_des=alloc,
    )

    out_dir = tmp_path / "framed_out"
    pcb_patcher.write_to_project(out_dir, sch_patchers=sch_patcher)
    out_esch = out_dir / "sch" / "Schematic1" / "P1.esch2"
    sanitize_v3_schema_files(out_esch, None)

    re_sch = parse_esch2(out_esch)
    texts = [
        str(rec.data.get("value") or "")
        for pinfo in re_sch.pages.values()
        for rec in pinfo.compacted_records.values()
        if rec.rec_type == "TEXT" and isinstance(rec.data, dict)
    ]
    assert "原有核心电路" in texts
    assert any("防反接保护电路" in t for t in texts)
    assert "电源指示灯" in texts
    assert any("磁珠滤波与去耦电路" in t for t in texts)
    assert any("分段调试 0Ω 电阻" in t for t in texts)
    assert "过压限幅保护电路" in texts

    # Verify non-overlapping functional RECT frames & internal continuous solid wires
    rects = [
        (
            min(float(r.data["dotX1"]), float(r.data["dotX2"])),
            min(float(r.data["dotY1"]), float(r.data["dotY2"])),
            max(float(r.data["dotX1"]), float(r.data["dotX2"])),
            max(float(r.data["dotY1"]), float(r.data["dotY2"])),
        )
        for pinfo in re_sch.pages.values()
        for r in pinfo.compacted_records.values()
        if r.rec_type == "RECT" and isinstance(r.data, dict) and r.data.get("strokeColor") == "#000000"
    ]
    assert len(rects) >= 6
    for i, a in enumerate(rects):
        for b in rects[i + 1 :]:
            assert not (a[0] < b[2] and a[2] > b[0] and a[1] < b[3] and a[3] > b[1]), f"Overlapping functional frames: {a} vs {b}"

    # LED resistor -> LED anode direct solid WIRE check
    led_c = next(c for c in res_pwr["inserted_components"] if c["role"] == "led")
    rled_c = next(
        c for c in res_pwr["inserted_components"]
        if c["pin_nets"].get("2", "").startswith("LED_A_") or "_LED_" in c["pin_nets"].get("2", "")
    )
    assert rled_c["pin_nets"]["2"] == "LED_A_VIN_24V_PROT"
    assert not rled_c["pin_nets"]["2"].startswith(("5V_", "12V_", "VIN_"))
    assert any(
        any(abs(s.start_x - pt[0]) <= 1.0 and abs(s.start_y - pt[1]) <= 1.0 for s in w.segments)
        or any(abs(s.end_x - pt[0]) <= 1.0 and abs(s.end_y - pt[1]) <= 1.0 for s in w.segments)
        for w in re_sch.wires.values()
        for pt in re_sch.get_component_pin_tips(re_sch.get_component(led_c["designator"]).id).values()
    )
    assert re_sch.get_component_pin_nets(rled_c["designator"]).get("2") == re_sch.get_component_pin_nets(led_c["designator"]).get("2")
    assert len(res_0r["sch_functional_frames"]) == 1

    # Check live lceda-pro format_validate when executable is present (zero errors on all added frames/wires/flags)
    if detect_lceda_executable() is not None:
        fv = LcedaCli().format_validate(out_esch)
        bad_codes = {k: v for k, v in (fv.raw.get("summary", {}).get("byCode") or {}).items() if k != "REF_DANGLING"}
        assert not bad_codes, f"format_validate errors on functional frames: {fv.raw}"
        assert fv.warning_count == 0


def test_pcb_upright_0deg_preferred_and_grouped_modular_placement(tmp_path: Path) -> None:
    """PCB silkscreen strongly prefers horizontal 0° over 90° and grouped multi-part placement keeps >= 75 mil pitch."""
    pcb_p = tmp_path / "src_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_0deg_m2"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1200.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]
    # 4 roomy components given legacy 90°/180°/270° angles -> must all snap to crisp horizontal 0°
    for idx, (des, ang_init) in enumerate((("R301", 90.0), ("R302", 180.0), ("C301", 270.0), ("C302", 90.0))):
        cx, cy = 250.0 + idx * 220.0, 400.0
        cid = f"c_{des}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": des}}))
        lines.append(_rec("ATTR", f"a_{des}", tk + 1, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "layerId": 3, "x": cx - 15.0, "y": cy + 28.0, "fontSize": 40.0, "strokeWidth": 6.0, "angle": ang_init, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{cid}_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "VCC", "centerX": cx - 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        lines.append(_rec("PAD", f"{cid}_p2", tk + 3, {"layerId": 1, "num": "2", "netName": "GND", "centerX": cx + 31.0, "centerY": cy, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        tk += 4

    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    silk_res = auto_place_clean_silkscreen(doc, patcher)
    assert silk_res["pcb_silkscreen_collisions_after"] == 0
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            assert float(rec.data.get("angle") or 0.0) % 360.0 == 0.0

    # Also verify grouped modular PCB placement spacing via apply_power_rail_protection
    from tests.test_v44_net_split_and_parts import _build_synthetic_eprj3

    _eprj3, esch2_g, epcb2_g = _build_synthetic_eprj3(tmp_path / "grp", board_w_mil=2200.0, board_h_mil=1500.0)
    gdoc = parse_epcb2(epcb2_g)
    gsdoc = parse_esch2(esch2_g)
    gp = SafeEpcb2Patcher(gdoc)
    gsp = SafeEschPatcher(gsdoc)
    gres = apply_power_rail_protection(
        gdoc, gp, gsp,
        {
            "vin_raw_net": "VIN_24V", "rail_v_min": 12.0, "rail_max_v": 12.0,
            "source_pins": [("J_PWR", "1")], "downstream_pins": [("U_REG", "1")],
            "include_led": True, "route_after": False,
        },
    )
    pts = [(c["x"], c["y"]) for c in gres["inserted_components"]]
    assert len(pts) >= 7
    for i, (x1, y1) in enumerate(pts):
        for x2, y2 in pts[i + 1 :]:
            assert ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5 >= 75.0
    gsilk = auto_place_clean_silkscreen(gdoc, gp)
    assert gsilk["pcb_silkscreen_collisions_after"] == 0


def test_multi_rail_sch_frames_disjoint_and_bottom_titles_neg_y(tmp_path: Path) -> None:
    """Two `add_power_rail_protection` calls in one batch on a negative-Y sheet produce disjoint frames & bottom-edge Chinese titles (`max(y1,y2)-22`)."""
    from tests.test_v44_dual_rail_and_bom import _make_dual_rail_project

    eprj3, esch, epcb = _make_dual_rail_project(tmp_path / "src", board_w_mil=2200.0, board_h_mil=1600.0)
    # Rewrite schematic core coordinates to EasyEDA negative-Y sheet [-826 .. -185] with bottom-right titleblock
    esch_txt = esch.read_text(encoding="utf-8")
    esch_txt = (
        esch_txt.replace('"y": 500.0', '"y": -550.0')
        .replace('"y": 510.0', '"y": -540.0')
        .replace('"y": 490.0', '"y": -560.0')
        .replace('"y": 350.0', '"y": -420.0')
        .replace('"startY": 500.0', '"startY": -550.0')
        .replace('"endY": 500.0', '"endY": -550.0')
        .replace('"startY": 350.0', '"startY": -420.0')
        .replace('"endY": 350.0', '"endY": -420.0')
    )
    esch_txt += (
        _rec("RECT", "tb_box", 990, {"dotX1": 455.0, "dotY1": -375.0, "dotX2": 1165.0, "dotY2": -185.0, "strokeColor": "#880000"})
        + "\n"
        + _rec("COMPONENT", "tb_sym", 991, {"partId": "Drawing-Symbol_A4", "x": 1165.0, "y": -185.0, "rotation": 0})
        + "\n"
        + _rec("ATTR", "tb_sym_a", 992, {"parentId": "tb_sym", "key": "Symbol", "value": "Drawing-Symbol_A4", "valueVisible": False})
        + "\n"
    )
    esch.write_text(esch_txt, encoding="utf-8", newline="\n")

    doc = parse_epcb2(epcb)
    sdoc = parse_esch2(esch)
    patcher = SafeEpcb2Patcher(doc)
    spatcher = SafeEschPatcher(sdoc)
    alloc: set[str] = set()
    batch_rects: list[tuple[float, float, float, float]] = []

    res_5v = apply_power_rail_protection(
        doc, patcher, spatcher,
        {
            "vin_raw_net": "VCC_5V_TEST", "rail_v_min": 5.0, "rail_max_v": 5.0,
            "source_pins": [("J1", "1")], "downstream_pins": [("U1", "1")],
            "include_led": True, "route_after": False,
        },
        alloc_des=alloc, extra_frame_rects=batch_rects,
    )
    res_2v5 = apply_power_rail_protection(
        doc, patcher, spatcher,
        {
            "vin_raw_net": "VBIAS_2V5_TEST", "rail_v_min": 2.5, "rail_max_v": 2.5,
            "source_pins": [("J1", "2")], "downstream_pins": [("U2", "1")],
            "include_led": False, "route_after": False,
        },
        alloc_des=alloc, extra_frame_rects=batch_rects,
    )
    assert res_5v["sch_functional_frames"]
    assert res_2v5["sch_functional_frames"]

    out_sch = tmp_path / "out" / "P1.esch2"
    spatcher.write_to_file(out_sch)
    re_sch = parse_esch2(out_sch)

    rect_boxes: list[tuple[float, float, float, float]] = []
    texts: list[tuple[float, float, str]] = []
    for pinfo in re_sch.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type == "RECT" and isinstance(rec.data, dict) and rec.data.get("strokeColor") == "#000000":
                rect_boxes.append((
                    min(float(rec.data["dotX1"]), float(rec.data["dotX2"])),
                    min(float(rec.data["dotY1"]), float(rec.data["dotY2"])),
                    max(float(rec.data["dotX1"]), float(rec.data["dotX2"])),
                    max(float(rec.data["dotY1"]), float(rec.data["dotY2"])),
                ))
            elif rec.rec_type == "TEXT" and isinstance(rec.data, dict):
                texts.append((float(rec.data["x"]), float(rec.data["y"]), str(rec.data.get("value") or "")))

    assert len(rect_boxes) >= 5
    for i, a in enumerate(rect_boxes):
        for b in rect_boxes[i + 1 :]:
            assert not (a[0] < b[2] and a[2] > b[0] and a[1] < b[3] and a[3] > b[1]), f"Overlapping functional frames: {a} vs {b}"

    # Verify every functional Chinese title is placed near max(y1, y2) - 22 (bottom edge on negative-Y sheet)
    for tx, ty, val in texts:
        if any(tok in val for tok in ("防反接", "电源指示灯", "磁珠滤波", "原有核心电路")):
            owner_box = next(b for b in rect_boxes if b[0] <= tx <= b[2] and b[1] <= ty <= b[3])
            assert abs(ty - (max(owner_box[1], owner_box[3]) - 22.0)) <= 2.0


def test_dense_dual_headers_0deg_silkscreen_and_th_pad_clearance(tmp_path: Path) -> None:
    """Adjacent TH headers H1/H2 both get polarity labels, 0° horizontal is preferred over 90°, and TH pads clear >= 4.0 mil."""
    from rf_pilot.eprj3.geometry import pad_to_geometry

    pcb_p = tmp_path / "src_proj" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    tk = 20
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "p_hdr_0deg"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "out1", 6, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1400.0, 900.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
    ]
    # Adjacent vertical TH headers H1 (+2.5V, GND) & H2 (+5V, GND) 180 mil apart
    for idx_h, (des_h, hx, p_net) in enumerate((("H1", 300.0, "2.5V_ANA"), ("H2", 480.0, "5V_ANA"))):
        cid = f"c_{des_h}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": hx, "y": 760.0, "angle": 0.0, "footprintName": "HDR_1x2", "attrs": {"Designator": des_h, "Value": "HDR_2P"}}))
        lines.append(_rec("ATTR", f"a_{des_h}", tk + 1, {"parentId": cid, "key": "Designator", "value": des_h, "valueVisible": True, "layerId": 3, "x": hx - 12.0, "y": 825.0, "fontSize": 40.0, "strokeWidth": 6.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{cid}_p1", tk + 2, {"layerId": 12, "num": "1", "netName": p_net, "centerX": hx, "centerY": 800.0, "shapeType": "ELLIPSE", "width": 65.0, "height": 65.0, "holeDiameter": 35.0}))
        lines.append(_rec("PAD", f"{cid}_p2", tk + 3, {"layerId": 12, "num": "2", "netName": "GND", "centerX": hx, "centerY": 700.0, "shapeType": "ELLIPSE", "width": 65.0, "height": 65.0, "holeDiameter": 35.0}))
        tk += 4

    # Nearby parts with legacy 90° angles placed near H2
    for des_p, px, py in (("Q2", 620.0, 740.0), ("R14", 760.0, 740.0), ("C14", 900.0, 740.0), ("C8", 1040.0, 740.0)):
        cid = f"c_{des_p}"
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": px, "y": py, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": des_p}}))
        lines.append(_rec("ATTR", f"a_{des_p}", tk + 1, {"parentId": cid, "key": "Designator", "value": des_p, "valueVisible": True, "layerId": 3, "x": px, "y": py, "fontSize": 40.0, "strokeWidth": 6.0, "angle": 90.0, "origin": "LEFT_BOTTOM"}))
        lines.append(_rec("PAD", f"{cid}_p1", tk + 2, {"layerId": 1, "num": "1", "netName": "5V_ANA", "centerX": px - 31.0, "centerY": py, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        lines.append(_rec("PAD", f"{cid}_p2", tk + 3, {"layerId": 1, "num": "2", "netName": "GND", "centerX": px + 31.0, "centerY": py, "shapeType": "RECT", "width": 31.0, "height": 35.0, "holeDiameter": 0.0}))
        tk += 4

    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)

    pol_res = apply_interface_polarity_silkscreen(doc, patcher)
    labeled_des = {lb["designator"] for lb in pol_res["labels"]}
    assert "H1" in labeled_des and "H2" in labeled_des
    assert len([lb for lb in pol_res["labels"] if lb["designator"] == "H2"]) >= 2

    silk_res = auto_place_clean_silkscreen(doc, patcher)
    assert silk_res["pcb_silkscreen_collisions_after"] == 0
    assert silk_res["remaining_pad_overlaps"] == 0
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            assert float(rec.data.get("angle") or 0.0) % 360.0 == 0.0
            dp = designator_text_polygon(rec.data)
            assert dp is not None
            for p in doc.pads.values():
                if p.layer_id == 12:
                    assert not dp.intersects(pad_to_geometry(p).buffer(4.0))


def test_frame_internal_margins_sheet_clamp_and_zero_wire_bisection(tmp_path: Path) -> None:
    """Verify >=35 mil internal frame margins, negative-Y core frame clamping, and zero horizontal wire-label bisection."""
    from tests.test_v44_dual_rail_and_bom import _make_dual_rail_project

    _eprj3, esch, epcb = _make_dual_rail_project(tmp_path / "src", board_w_mil=2200.0, board_h_mil=1600.0)
    # Put core components near top of visible negative-Y A4 sheet (-780..-420, sy1=-185 -> visible top ~-820)
    esch_txt = esch.read_text(encoding="utf-8")
    esch_txt = (
        esch_txt.replace('"y": 500.0', '"y": -780.0')
        .replace('"y": 510.0', '"y": -770.0')
        .replace('"y": 490.0', '"y": -790.0')
        .replace('"y": 350.0', '"y": -440.0')
        .replace('"startY": 500.0', '"startY": -780.0')
        .replace('"endY": 500.0', '"endY": -780.0')
        .replace('"startY": 350.0', '"startY": -440.0')
        .replace('"endY": 350.0', '"endY": -440.0')
    )
    esch_txt += (
        _rec("RECT", "tb_box", 990, {"dotX1": 455.0, "dotY1": -375.0, "dotX2": 1165.0, "dotY2": -185.0, "strokeColor": "#880000"})
        + "\n"
        + _rec("COMPONENT", "tb_sym", 991, {"partId": "Drawing-Symbol_A4", "x": 1165.0, "y": -185.0, "rotation": 0})
        + "\n"
        + _rec("ATTR", "tb_sym_a", 992, {"parentId": "tb_sym", "key": "Symbol", "value": "Drawing-Symbol_A4", "valueVisible": False})
        + "\n"
    )
    esch.write_text(esch_txt, encoding="utf-8", newline="\n")

    doc = parse_epcb2(epcb)
    sdoc = parse_esch2(esch)
    patcher = SafeEpcb2Patcher(doc)
    spatcher = SafeEschPatcher(sdoc)
    alloc: set[str] = set()
    batch_rects: list[tuple[float, float, float, float]] = []

    res_5v = apply_power_rail_protection(
        doc, patcher, spatcher,
        {
            "vin_raw_net": "5V_RAW", "rail_v_min": 5.0, "rail_max_v": 5.0,
            "source_pins": [("J1", "1")], "downstream_pins": [("U1", "1")],
            "include_led": True, "route_after": False,
        },
        alloc_des=alloc, extra_frame_rects=batch_rects,
    )
    # Verify LED_A_* net naming (never starting with 5V_)
    rled = next(c for c in res_5v["inserted_components"] if c["pin_nets"].get("2", "").startswith("LED_A_"))
    assert rled["pin_nets"]["2"] == "LED_A_5V_RAW_PROT"

    out_sch = tmp_path / "out" / "P1.esch2"
    spatcher.write_to_file(out_sch)
    re_sch = parse_esch2(out_sch)

    sy0, sy1 = re_sch.sheet_bounds[1], re_sch.sheet_bounds[3]
    top_limit = max(sy0, sy1 - 630.0) if (sy1 <= 0.0 and (sy1 - sy0) > 660.0) else (sy0 + 10.0)

    # Map every black functional frame RECT + its title TEXT
    frames: list[tuple[tuple[float, float, float, float], str]] = []
    for pinfo in re_sch.pages.values():
        texts_by_pos = [
            (float(r.data["x"]), float(r.data["y"]), str(r.data.get("value") or ""))
            for r in pinfo.compacted_records.values()
            if r.rec_type == "TEXT" and isinstance(r.data, dict)
        ]
        for r in pinfo.compacted_records.values():
            if r.rec_type == "RECT" and isinstance(r.data, dict) and r.data.get("strokeColor") == "#000000":
                fb = (
                    min(float(r.data["dotX1"]), float(r.data["dotX2"])),
                    min(float(r.data["dotY1"]), float(r.data["dotY2"])),
                    max(float(r.data["dotX1"]), float(r.data["dotX2"])),
                    max(float(r.data["dotY1"]), float(r.data["dotY2"])),
                )
                t_match = next((val for tx, ty, val in texts_by_pos if fb[0] <= tx <= fb[2] and fb[1] <= ty <= fb[3]), "")
                frames.append((fb, t_match))

    core_frame = next(fb for fb, t in frames if t == "原有核心电路")
    assert core_frame[1] >= top_limit - 1e-6, f"Core frame top {core_frame[1]} crossed visible top {top_limit}"

    # Verify >= 35 mil internal margin for components/labels inside synthesized functional blocks & zero horizontal wire bisection
    func_frames = [fb for fb, t in frames if t and t != "原有核心电路"]
    assert len(func_frames) >= 3
    for fb in func_frames:
        fx0, fy0, fx1, fy1 = fb
        for comp in re_sch.components.values():
            if comp.is_drawing_frame or not (fx0 <= comp.x <= fx1 and fy0 <= comp.y <= fy1):
                continue
            assert comp.x - fx0 >= 35.0 and fx1 - comp.x >= 35.0
            assert comp.y - fy0 >= 35.0 and fy1 - comp.y >= 35.0
            for k, (_aid, _val, araw) in comp.child_attrs.items():
                if araw.get("valueVisible") and araw.get("x") is not None and araw.get("y") is not None:
                    ax, ay = float(araw["x"]), float(araw["y"])
                    assert fy0 + 35.0 <= ay <= fy1 - 35.0, f"{comp.designator}.{k} y={ay} too close to frame {fb}"
                    assert fx0 + 10.0 <= ax <= fx1 - 10.0, f"{comp.designator}.{k} x={ax} outside frame {fb}"
        for wg in re_sch.wires.values():
            for seg in wg.segments:
                mx, my = 0.5 * (seg.start_x + seg.end_x), 0.5 * (seg.start_y + seg.end_y)
                if fx0 <= mx <= fx1 and fy0 <= my <= fy1:
                    assert min(seg.start_x, seg.end_x) - fx0 >= 35.0
                    assert fx1 - max(seg.start_x, seg.end_x) >= 35.0

    # Zero horizontal wire-label bisection across ALL schematic wires
    for wg in re_sch.wires.values():
        if not wg.net_attr_raw or wg.net_attr_raw.get("valueVisible") is False:
            continue
        nx = wg.net_attr_raw.get("x")
        ny = wg.net_attr_raw.get("y")
        if nx is None or ny is None:
            continue
        fnx, fny = float(nx), float(ny)
        for seg in wg.segments:
            if abs(seg.end_y - seg.start_y) <= 1.0:
                wy = 0.5 * (seg.start_y + seg.end_y)
                if min(seg.start_x, seg.end_x) - 10.0 <= fnx <= max(seg.start_x, seg.end_x) + 10.0:
                    assert abs(fny - wy) >= 11.5, f"NET label {wg.net_name!r} at y={fny} bisected by horizontal wire y={wy}"


def test_add_subcircuit_populates_footprint_device_uuid_and_chinese_frame(tmp_path: Path) -> None:
    """`add_subcircuit` populates SCH+PCB footprint_uuid & device_uuid (no MISSFOOTPRINT) and wraps in crisp black Chinese frame."""
    from rf_pilot.engine.interface_expansion import execute_interface_expansion
    from tests.test_v44_net_split_and_parts import _build_synthetic_eprj3

    eprj3, _esch, _epcb = _build_synthetic_eprj3(tmp_path / "src", board_w_mil=2000.0, board_h_mil=1400.0)
    res = execute_interface_expansion(
        eprj3,
        output_dir=tmp_path / "out_sub",
        confirmed=True,
        validate_erc_drc=False,
        actions=[
            {
                "type": "add_subcircuit",
                "name": "HF_BYPASS_C",
                "components": [
                    {
                        "role": "capacitor",
                        "prefix": "C",
                        "value": "100nF",
                        "package": "0603",
                        "lcsc_id": "C3873533",
                        "mpn": "CC0603KRX7R9BB104",
                        "voltage_rating": "50V",
                        "pins": {"1": "VIN_24V", "2": "GND"},
                    }
                ],
            }
        ],
    )
    assert res["ok"] is True
    out_esch = Path(res["output_esch2"])
    re_sch = parse_esch2(out_esch)

    added_c = next(c for c in re_sch.components.values() if c.attrs.get("Supplier Part") == "C3873533")
    fp_uuid = str(added_c.attrs.get("Footprint") or "").strip()
    assert fp_uuid, "Missing Footprint attribute on add_subcircuit component"
    assert fp_uuid in re_sch.footprint_uuids, "Missing embedded FOOTPRINT block in .esch2"
    assert added_c.device_uuid in re_sch.device_meta
    dev_attrs = re_sch.device_meta[added_c.device_uuid]["attributes"]
    assert dev_attrs.get("Footprint") == fp_uuid

    # Verify crisp black Chinese functional frame and NO legacy blue `//` frame
    texts = [
        str(r.data.get("value") or "")
        for pinfo in re_sch.pages.values()
        for r in pinfo.compacted_records.values()
        if r.rec_type == "TEXT" and isinstance(r.data, dict)
    ]
    assert "高频旁路滤波电路" in texts
    assert not any(t.startswith("//") for t in texts)
    blue_frames = [
        r for pinfo in re_sch.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "RECT" and isinstance(r.data, dict) and r.data.get("strokeColor") == "#386796"
    ]
    assert blue_frames == []


def _make_y_down_a4_esch2_with_sma_and_multi_branch(sch_path: Path, pcb_path: Path) -> None:
    """Create a realistic Y-DOWN A4 V3 schematic (with wide SMA symbol) + matching V3 PCB."""
    sym_sma = "sym_sma_wide_001"
    dev_sma = "dev_sma_wide_001"
    sym_ic = "sym_ic_1p_001"
    dev_ic = "dev_ic_1p_001"
    sym_cap = "sym_cap_2p_001"
    dev_cap = "dev_cap_2p_001"
    sym_frm = "sym_frame_a4_yd"
    dev_frm = "dev_frame_a4_yd"
    fp_c0603 = "fp_0603_c_test"
    sheet_uuid = "sh_yd_multi_001"

    def _pin(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "p_root", "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False}),
            _rec("ATTR", f"{pid}p", tk + 2, {"partId": "p_root", "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False}),
        ]

    lines = [
        # Drawing-Symbol_A4 (Y-DOWN [0..1170] x [-825..0], bottom-right TABLE)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_frm}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "source": "", "docType": 20}),
        _rec("RECT", "frm_rect", 3, {"dotX1": 0, "dotY1": -825, "dotX2": 1170, "dotY2": 0, "strokeColor": "#880000"}),
        _rec("TABLE", "frm_tb", 4, {"startX": 460, "startY": -190, "cellWidths": [150, 150], "cellHeights": [30, 30]}),
        _rec("DOCHEAD", "DOCHEAD", 5, {"docType": "DEVICE", "uuid": dev_frm}),
        _rec("META", "META", 6, {"title": "Drawing-Symbol_A4", "source": "", "attributes": {"Symbol": sym_frm, "Width": "1170", "Height": "825", "Size": "A4"}}),
        # Wide SMA connector symbol whose RECT + "6GHz" TEXT extend outside pin tips
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "SYMBOL", "uuid": sym_sma}),
        _rec("META", "META", 11, {"title": "SMA_WIDE", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 12, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 13, {"BBOX": [-45, -35, 35, 25], "title": ""}),
        _rec("RECT", "sma_r", 14, {"dotX1": -45, "dotY1": -35, "dotX2": 35, "dotY2": 25, "strokeColor": "#000000"}),
        _rec("TEXT", "sma_t", 15, {"x": 0, "y": -42, "value": "6GHz", "fontSize": 10.0, "rotation": 0, "align": "CENTER_BOTTOM"}),
        *_pin("psma1", 16, 20.0, 0.0, 0, "1", "1"),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "DEVICE", "uuid": dev_sma}),
        _rec("META", "META", 21, {"title": "SMA_WIDE", "source": "lcsc", "attributes": {"Symbol": sym_sma, "Value": "SMA_6GHz"}}),
        # 1-pin IC symbol & device
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SYMBOL", "uuid": sym_ic}),
        _rec("META", "META", 31, {"title": "IC_1P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 32, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 33, {"BBOX": [-15, -15, 15, 15], "title": ""}),
        *_pin("pic1", 34, 20.0, 0.0, 0, "1", "1"),
        _rec("DOCHEAD", "DOCHEAD", 40, {"docType": "DEVICE", "uuid": dev_ic}),
        _rec("META", "META", 41, {"title": "IC_1P", "source": "lcsc", "attributes": {"Symbol": sym_ic, "Value": "LDO"}}),
        # 2-pin cap symbol & device with Footprint UUID template
        _rec("DOCHEAD", "DOCHEAD", 50, {"docType": "SYMBOL", "uuid": sym_cap}),
        _rec("META", "META", 51, {"title": "CAP_TPL", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 52, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 53, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_pin("pcap1", 54, -20.0, 0.0, 180, "1", "1"),
        *_pin("pcap2", 57, 20.0, 0.0, 0, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 60, {"docType": "DEVICE", "uuid": dev_cap}),
        _rec("META", "META", 61, {"title": "CAP_TPL", "source": "lcsc", "attributes": {"Symbol": sym_cap, "Footprint": fp_c0603, "Value": "100nF", "Add into BOM": "yes", "Convert to PCB": "yes"}}),
        _rec("DOCHEAD", "DOCHEAD", 65, {"docType": "FOOTPRINT", "uuid": fp_c0603}),
        _rec("META", "META", 66, {"title": "C0603"}),
        # SCH_PAGE (Y-DOWN)
        _rec("DOCHEAD", "DOCHEAD", 70, {"docType": "SCH_PAGE", "uuid": sheet_uuid}),
        _rec("META", "META", 71, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 72, {"viewBox": [0, -825, 1170, 825], "scale": 1, "layerBrightness": "NORMAL"}),
        _rec("COMPONENT", "e_ds", 73, {"x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "e_ds_dev", 74, {"parentId": "e_ds", "key": "Device", "value": dev_frm, "valueVisible": False}),
        _rec("ATTR", "e_ds_sym", 75, {"parentId": "e_ds", "key": "Symbol", "value": sym_frm, "valueVisible": False}),
        _rec("ATTR", "e_ds_w", 76, {"parentId": "e_ds", "key": "Width", "value": "1170", "valueVisible": False}),
        _rec("ATTR", "e_ds_h", 77, {"parentId": "e_ds", "key": "Height", "value": "825", "valueVisible": False}),
        _rec("ATTR", "e_ds_sz", 78, {"parentId": "e_ds", "key": "Size", "value": "A4", "valueVisible": False}),
        _rec("ATTR", "e_ds_bw", 79, {"parentId": "e_ds", "key": "Blade Width", "value": "10", "valueVisible": False}),
        _rec("COMPONENT", "c_u2", 80, {"partId": "p_root", "x": 120.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_u2_dev", 81, {"parentId": "c_u2", "key": "Device", "value": dev_sma, "valueVisible": False}),
        _rec("ATTR", "a_u2_sym", 82, {"parentId": "c_u2", "key": "Symbol", "value": sym_sma, "valueVisible": False}),
        _rec("ATTR", "a_u2_des", 83, {"parentId": "c_u2", "key": "Designator", "value": "U2", "valueVisible": True, "x": 110.0, "y": -415.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("COMPONENT", "c_u1", 84, {"partId": "p_root", "x": 320.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_u1_dev", 85, {"parentId": "c_u1", "key": "Device", "value": dev_ic, "valueVisible": False}),
        _rec("ATTR", "a_u1_sym", 86, {"parentId": "c_u1", "key": "Symbol", "value": sym_ic, "valueVisible": False}),
        _rec("ATTR", "a_u1_des", 87, {"parentId": "c_u1", "key": "Designator", "value": "U1", "valueVisible": True, "x": 310.0, "y": -415.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("COMPONENT", "c_u3", 88, {"partId": "p_root", "x": 520.0, "y": -350.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_u3_dev", 89, {"parentId": "c_u3", "key": "Device", "value": dev_ic, "valueVisible": False}),
        _rec("ATTR", "a_u3_sym", 90, {"parentId": "c_u3", "key": "Symbol", "value": sym_ic, "valueVisible": False}),
        _rec("ATTR", "a_u3_des", 91, {"parentId": "c_u3", "key": "Designator", "value": "U3", "valueVisible": True, "x": 510.0, "y": -365.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("COMPONENT", "c_u4", 92, {"partId": "p_root", "x": 520.0, "y": -460.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_u4_dev", 93, {"parentId": "c_u4", "key": "Device", "value": dev_ic, "valueVisible": False}),
        _rec("ATTR", "a_u4_sym", 94, {"parentId": "c_u4", "key": "Symbol", "value": sym_ic, "valueVisible": False}),
        _rec("ATTR", "a_u4_des", 95, {"parentId": "c_u4", "key": "Designator", "value": "U4", "valueVisible": True, "x": 510.0, "y": -475.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("COMPONENT", "c_c0", 96, {"partId": "p_root", "x": 320.0, "y": -520.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_c0_dev", 97, {"parentId": "c_c0", "key": "Device", "value": dev_cap, "valueVisible": False}),
        _rec("ATTR", "a_c0_sym", 98, {"parentId": "c_c0", "key": "Symbol", "value": sym_cap, "valueVisible": False}),
        _rec("ATTR", "a_c0_des", 99, {"parentId": "c_c0", "key": "Designator", "value": "C0", "valueVisible": True, "x": 310.0, "y": -535.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
        _rec("ATTR", "a_c0_fp", 100, {"parentId": "c_c0", "key": "Footprint", "value": fp_c0603, "valueVisible": False}),
        _rec("WIRE", "w_m1", 101, {"line": ["ln_m1", "ln_m2", "ln_m3"]}),
        _rec("LINE", "ln_m1", 102, {"lineGroup": "w_m1", "startX": 140.0, "startY": -400.0, "endX": 340.0, "endY": -400.0}),
        _rec("LINE", "ln_m2", 103, {"lineGroup": "w_m1", "startX": 340.0, "startY": -400.0, "endX": 540.0, "endY": -350.0}),
        _rec("LINE", "ln_m3", 104, {"lineGroup": "w_m1", "startX": 340.0, "startY": -400.0, "endX": 540.0, "endY": -460.0}),
        _rec("ATTR", "aw_m1", 105, {"parentId": "w_m1", "key": "NET", "value": "5V", "valueVisible": True, "x": 240.0, "y": -412.0, "fontSize": 10.0, "rotation": 0, "align": "LEFT_BOTTOM"}),
    ]
    sch_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_yd_multi_001"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "2", 4, {"id": 2, "name": "BOTTOM", "type": "BOTTOM", "visible": True}),
        _rec("LAYER", "3", 5, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 6, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "e_bo", 7, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1000.0, 1500.0, 1000.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("COMPONENT", "p_u1", 10, {"layerId": 1, "x": 300.0, "y": 500.0, "angle": 0.0, "footprintName": "SOIC", "attrs": {"Designator": "U1"}}),
        _rec("PAD", "pp_u1_1", 11, {"layerId": 1, "num": "1", "netName": "5V", "centerX": 300.0, "centerY": 500.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "p_u3", 12, {"layerId": 1, "x": 700.0, "y": 400.0, "angle": 0.0, "footprintName": "SOIC", "attrs": {"Designator": "U3"}}),
        _rec("PAD", "pp_u3_1", 13, {"layerId": 1, "num": "1", "netName": "5V", "centerX": 700.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "p_u4", 14, {"layerId": 1, "x": 700.0, "y": 700.0, "angle": 0.0, "footprintName": "SOIC", "attrs": {"Designator": "U4"}}),
        _rec("PAD", "pp_u4_1", 15, {"layerId": 1, "num": "1", "netName": "5V", "centerX": 700.0, "centerY": 700.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "p_c0", 16, {"layerId": 1, "x": 300.0, "y": 650.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "C0"}}),
        _rec("ATTR", "pa_c0fp", 17, {"parentId": "p_c0", "key": "Footprint", "value": fp_c0603, "valueVisible": False}),
        _rec("PAD", "pp_c0_1", 18, {"layerId": 1, "num": "1", "netName": "5V", "centerX": 280.0, "centerY": 650.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
        _rec("PAD", "pp_c0_2", 19, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 320.0, "centerY": 650.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
    ]
    pcb_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")


def test_cap_isolation_no_0r_short_upright_gnd_sheet_enlarge_and_real_symbols(tmp_path: Path) -> None:
    """Verify branch caps never short onto 5V_FILT, sheet enlarges cleanly, PMOS/Zener/GND/SMA frame bounds hold."""
    from rf_pilot.engine.sch_functional_frames import _collect_existing_frame_boxes
    from rf_pilot.engine.sch_symbol_art import all_functional_frames_inside_sheet_frame, assert_all_group_primitives_inside_frame

    sch_p = tmp_path / "multi_branch.esch2"
    pcb_p = tmp_path / "multi_branch.epcb2"
    _make_y_down_a4_esch2_with_sma_and_multi_branch(sch_p, pcb_p)

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    sch_doc = parse_esch2(sch_p)
    sch_patcher = SafeEschPatcher(sch_doc)

    res = apply_power_rail_protection(
        doc,
        patcher,
        sch_patcher,
        {
            "vin_raw_net": "5V",
            "rail_v_min": 5.0,
            "rail_max_v": 5.0,
            "prot_net": "5V_PROT",
            "filt_net": "5V_FILT",
            "source_pins": [("U1", "1"), ("U2", "1")],
            "downstream_pins": [("U3", "1"), ("U4", "1")],
            "include_led": True,
            "include_zener_clamp": True,
            "include_ferrite_bead": True,
            "route_after": False,
            "debug_branches": [
                {
                    "net": "5V_BIAS",
                    "downstream_pins": [("U3", "1")],
                    "shunt_components": [{"role": "capacitor", "prefix": "C", "value": "10uF", "package": "0603"}],
                },
                {
                    "net": "5V_OPAMP",
                    "downstream_pins": [("U4", "1")],
                    "shunt_components": [{"role": "capacitor", "prefix": "C", "value": "10uF", "package": "0603"}],
                },
            ],
        },
    )
    assert res["ok"] is True

    out_sch = tmp_path / "multi_branch_out.esch2"
    sch_patcher.write_to_file(out_sch)
    re_sch = parse_esch2(out_sch)

    # 1. Post-0R branch caps NEVER shorted onto 5V_FILT!
    cap_nets = [
        (c.designator, re_sch.get_component_pin_nets(cid))
        for cid, c in re_sch.components.items()
        if (c.designator or "").startswith("C") and c.designator != "C0"
    ]
    bias_caps = [pn for _, pn in cap_nets if "5V_BIAS" in pn.values()]
    opamp_caps = [pn for _, pn in cap_nets if "5V_OPAMP" in pn.values()]
    assert bias_caps and all("5V_FILT" not in pn.values() for pn in bias_caps)
    assert opamp_caps and all("5V_FILT" not in pn.values() for pn in opamp_caps)

    # 2. All functional frames strictly inside enlarged sheet border
    assert all_functional_frames_inside_sheet_frame(re_sch) is True

    # 3. Real PMOS body diode (with visible G/S/D pins) & Zener 2-pin symbol + rail-prefixed debug_0r title
    pmos_sym_recs = [
        r for recs in re_sch.symbol_records.values() for r in recs.values()
        if r.rec_id.startswith("e_bd_tri") or r.rec_id.startswith("bd_tri")
    ]
    assert len(pmos_sym_recs) >= 1
    q1_comp = next(c for c in re_sch.components.values() if c.designator == "Q1")
    q1_pin_vis = [
        str(r.data.get("value") or "")
        for r in (re_sch.symbol_records.get(q1_comp.symbol_uuid) or {}).values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict)
        and r.data.get("key") == "Pin Name" and r.data.get("valueVisible") is True
    ]
    assert {"G", "S", "D"}.issubset(set(q1_pin_vis))
    all_texts = [
        str(r.data.get("value") or "")
        for pinfo in re_sch.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "TEXT" and isinstance(r.data, dict)
    ]
    assert "5V 分段调试 0Ω 电阻" in all_texts
    zener_comps = [c for c in re_sch.components.values() if "BZT52" in (c.attrs.get("Value") or "") or "BZT52" in (c.attrs.get("Name") or "")]
    assert zener_comps and "ZENER_2P_STD" in str((re_sch.symbol_meta.get(zener_comps[0].symbol_uuid) or {}).get("title") or "")

    # 4. Wide SMA component & 6GHz text fully inside '原有核心电路' frame
    frame_boxes = _collect_existing_frame_boxes(re_sch)
    assert len(frame_boxes) >= 2
    u2_comp = next(c for c in re_sch.components.values() if c.designator == "U2")
    core_rect = next(b for b in frame_boxes if b[0] <= u2_comp.x <= b[2] and b[1] <= u2_comp.y <= b[3])
    assert assert_all_group_primitives_inside_frame(re_sch, core_rect, [u2_comp.id]) is True

    # 5. Upright downward 3-bar GND symbols attached to Ground legs & >= 120 horizontal cap spacing
    gnd_polys = [
        r for pinfo in re_sch.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "POLY" and isinstance(r.data, dict) and r.data.get("strokeColor") == "#15803d"
    ]
    assert len(gnd_polys) >= 6  # >= 2 upright 3-bar GND symbols
    gnd_net_attrs = [
        r for pinfo in re_sch.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict)
        and r.data.get("key") in ("NET", "Name") and str(r.data.get("value") or "").upper() == "GND"
        and r.data.get("color") == "#15803d"
    ]
    assert len(gnd_net_attrs) >= 2
    # Every GND bar & GND label inside a functional frame must sit >=15 units above the bottom Chinese title
    frame_titles = [
        r.data for pinfo in re_sch.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "TEXT" and isinstance(r.data, dict)
        and str(r.data.get("align") or "") == "CENTER_BOTTOM"
        and str(r.data.get("value") or "") != "原有核心电路"
    ]
    assert len(frame_titles) >= 3
    for fx0, fy0, fx1, fy1 in frame_boxes:
        t_inside = [
            td for td in frame_titles
            if fx0 <= float(td["x"]) <= fx1 and fy0 <= float(td["y"]) <= fy1
        ]
        if not t_inside:
            continue
        title_top = float(t_inside[0]["y"]) - float(t_inside[0].get("fontSize") or 14.0)
        for gp in gnd_polys:
            pts = gp.data.get("points") or []
            if pts and fx0 <= float(pts[0]["x"]) <= fx1 and fy0 <= float(pts[0]["y"]) <= fy1:
                assert max(float(pt["y"]) for pt in pts) <= title_top - 15.0
        for ga in gnd_net_attrs:
            gx, gy = float(ga.data["x"]), float(ga.data["y"])
            if fx0 <= gx <= fx1 and fy0 <= gy <= fy1:
                assert (gy + 12.0) <= title_top - 15.0
    filt_caps = sorted(
        [c.x for c in re_sch.components.values() if (c.designator or "").startswith("C") and "5V_FILT" in re_sch.get_component_pin_nets(c.id).values()]
    )
    if len(filt_caps) >= 2:
        assert all(filt_caps[i + 1] - filt_caps[i] >= 119.0 for i in range(len(filt_caps) - 1))


def test_overlappin_nudge_and_rf_trace_keepout(tmp_path: Path) -> None:
    """Verify overlapping pins (P1.2 & C5.2) are nudged to 0 OVERLAPPIN and PCB respects >=30mil RF keepout."""
    import math
    from shapely.geometry import LineString, Point

    sch_p = tmp_path / "ovpin.esch2"
    pcb_p = tmp_path / "ovpin.epcb2"
    sym_h = "sym_hdr_ov"
    dev_h = "dev_hdr_ov"
    sym_c = "sym_cap_ov"
    dev_c = "dev_cap_ov"
    fp_c = "fp_0603_ov"

    def _pin(pid: str, tk: int, x: float, y: float, rot: int, name: str, num: str) -> list[str]:
        return [
            _rec("PIN", pid, tk, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10, "rotation": rot, "pinShape": "NONE"}),
            _rec("ATTR", f"{pid}n", tk + 1, {"partId": "p_root", "parentId": pid, "key": "Pin Name", "value": name, "keyVisible": False, "valueVisible": False}),
            _rec("ATTR", f"{pid}p", tk + 2, {"partId": "p_root", "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False}),
        ]

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_h}),
        _rec("META", "META", 2, {"title": "HDR2", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 4, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_pin("ph2", 5, 10.0, 0.0, 0, "2", "2"),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_h}),
        _rec("META", "META", 11, {"title": "HDR2", "source": "lcsc", "attributes": {"Symbol": sym_h}}),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SYMBOL", "uuid": sym_c}),
        _rec("META", "META", 21, {"title": "CAP2", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 22, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 23, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        *_pin("pc2", 24, -10.0, 0.0, 180, "2", "2"),
        *_pin("pc1", 27, 10.0, 0.0, 0, "1", "1"),
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "DEVICE", "uuid": dev_c}),
        _rec("META", "META", 31, {"title": "CAP2", "source": "lcsc", "attributes": {"Symbol": sym_c, "Footprint": fp_c}}),
        _rec("DOCHEAD", "DOCHEAD", 35, {"docType": "SCH_PAGE", "uuid": "sh_ov"}),
        _rec("META", "META", 36, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 37, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_p1", 40, {"partId": "p_root", "x": 800.0, "y": -425.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_p1_d", 41, {"parentId": "c_p1", "key": "Device", "value": dev_h, "valueVisible": False}),
        _rec("ATTR", "a_p1_s", 42, {"parentId": "c_p1", "key": "Symbol", "value": sym_h, "valueVisible": False}),
        _rec("ATTR", "a_p1_des", 43, {"parentId": "c_p1", "key": "Designator", "value": "P1", "valueVisible": True, "x": 790.0, "y": -445.0, "fontSize": 10.0}),
        # C5.2 is at EXACT same XY (820, -425) as P1.2!
        _rec("COMPONENT", "c_c5", 44, {"partId": "p_root", "x": 840.0, "y": -425.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_c5_d", 45, {"parentId": "c_c5", "key": "Device", "value": dev_c, "valueVisible": False}),
        _rec("ATTR", "a_c5_s", 46, {"parentId": "c_c5", "key": "Symbol", "value": sym_c, "valueVisible": False}),
        _rec("ATTR", "a_c5_des", 47, {"parentId": "c_c5", "key": "Designator", "value": "C5", "valueVisible": True, "x": 830.0, "y": -445.0, "fontSize": 10.0}),
        _rec("ATTR", "a_c5_fp", 48, {"parentId": "c_c5", "key": "Footprint", "value": fp_c, "valueVisible": False}),
        _rec("WIRE", "w_p1", 49, {"line": ["ln_p1"]}),
        _rec("LINE", "ln_p1", 50, {"lineGroup": "w_p1", "startX": 780.0, "startY": -425.0, "endX": 820.0, "endY": -425.0}),
        _rec("ATTR", "aw_p1", 51, {"parentId": "w_p1", "key": "NET", "value": "5V", "valueVisible": True, "x": 790.0, "y": -437.0, "fontSize": 10.0}),
        _rec("WIRE", "w_g1", 52, {"line": ["ln_g1"]}),
        _rec("LINE", "ln_g1", 53, {"lineGroup": "w_g1", "startX": 860.0, "startY": -425.0, "endX": 890.0, "endY": -425.0}),
        _rec("ATTR", "aw_g1", 54, {"parentId": "w_g1", "key": "NET", "value": "GND", "valueVisible": True, "x": 870.0, "y": -437.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_ov"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "11", 4, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "e_bo", 5, {"partitionId": "", "groupId": 0, "layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 800.0, 1000.0, 800.0, 0, 20], "locked": False, "zIndex": -1, "polyType": "BOARD_OUTLINE"}),
        _rec("LINE", "rf_tr1", 6, {"layerId": 1, "netName": "OUT", "startX": 100.0, "startY": 400.0, "endX": 900.0, "endY": 400.0, "width": 12.0}),
        _rec("COMPONENT", "p_p1", 10, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "footprintName": "HDR2", "attrs": {"Designator": "P1"}}),
        _rec("PAD", "pp_p1_2", 11, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 500.0, "centerY": 400.0, "shapeType": "RECT", "width": 30.0, "height": 30.0, "holeDiameter": 0.0}),
        _rec("COMPONENT", "p_c5", 12, {"layerId": 1, "x": 540.0, "y": 440.0, "angle": 0.0, "footprintName": "C0603", "attrs": {"Designator": "C5"}}),
        _rec("ATTR", "pa_c5fp", 13, {"parentId": "p_c5", "key": "Footprint", "value": fp_c, "valueVisible": False}),
        _rec("PAD", "pp_c5_2", 14, {"layerId": 1, "num": "2", "netName": "5V", "centerX": 540.0, "centerY": 440.0, "shapeType": "RECT", "width": 25.0, "height": 25.0, "holeDiameter": 0.0}),
    ]
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    sch_doc = parse_esch2(sch_p)
    sch_patcher = SafeEschPatcher(sch_doc)
    spec = SeriesSplitSpec(
        source_net="5V",
        new_upstream_net="5V",
        branches=[
            SeriesBranchSpec(
                downstream_pins=[("C5", "2")],
                new_downstream_net="5V_VCO",
                insert_components=[{"role": "resistor", "value": "0Ω", "designator_prefix": "R", "pins": {"1": "5V", "2": "5V_VCO"}}],
            )
        ],
        allow_board_expand=True,
    )
    res = split_net_insert(doc, patcher, sch_patcher, spec, route_after=False)
    assert res["ok"] is True

    _, p1_tip = sch_doc.get_component_pin_info("c_p1", "2")
    _, c5_tip = sch_doc.get_component_pin_info("c_c5", "2")
    assert p1_tip is not None and c5_tip is not None
    assert math.hypot(p1_tip[0] - c5_tip[0], p1_tip[1] - c5_tip[1]) > 15.0

    rf_line = LineString([(100.0, 400.0), (900.0, 400.0)])
    for ins in res["inserted_components"]:
        assert rf_line.distance(Point(float(ins["x"]), float(ins["y"]))) >= 29.0


def test_split_sch_net_pins_collinear_wire_slicing(tmp_path: Path) -> None:
    """Verify Fix #6: 3 collinear pins A—B—C split into {A,B}->NEW_NET and {C}->OLD_NET keep [A—B] intact."""
    sch_p = tmp_path / "collinear.esch2"
    sym_1p = "sym_pin1_col"
    dev_1p = "dev_pin1_col"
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
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "SCH_PAGE", "uuid": "sh_col"}),
        _rec("META", "META", 16, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 17, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "cA", 20, {"partId": "p_root", "x": 100.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "aAd", 21, {"parentId": "cA", "key": "Device", "value": dev_1p, "valueVisible": False}),
        _rec("ATTR", "aAs", 22, {"parentId": "cA", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
        _rec("ATTR", "aA", 23, {"parentId": "cA", "key": "Designator", "value": "A", "valueVisible": True, "x": 90.0, "y": -215.0, "fontSize": 10.0}),
        _rec("COMPONENT", "cB", 24, {"partId": "p_root", "x": 200.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "aBd", 25, {"parentId": "cB", "key": "Device", "value": dev_1p, "valueVisible": False}),
        _rec("ATTR", "aBs", 26, {"parentId": "cB", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
        _rec("ATTR", "aB", 27, {"parentId": "cB", "key": "Designator", "value": "B", "valueVisible": True, "x": 190.0, "y": -215.0, "fontSize": 10.0}),
        _rec("COMPONENT", "cC", 28, {"partId": "p_root", "x": 300.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "aCd", 29, {"parentId": "cC", "key": "Device", "value": dev_1p, "valueVisible": False}),
        _rec("ATTR", "aCs", 30, {"parentId": "cC", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
        _rec("ATTR", "aC", 31, {"parentId": "cC", "key": "Designator", "value": "C", "valueVisible": True, "x": 290.0, "y": -215.0, "fontSize": 10.0}),
        _rec("WIRE", "w_abc", 32, {"line": ["ln_abc"]}),
        _rec("LINE", "ln_abc", 33, {"lineGroup": "w_abc", "startX": 100.0, "startY": -200.0, "endX": 300.0, "endY": -200.0}),
        _rec("ATTR", "aw_abc", 34, {"parentId": "w_abc", "key": "NET", "value": "$1N5", "valueVisible": True, "x": 180.0, "y": -212.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    res = sp.split_sch_net_pins("$1N5", {"NEW_NET": {("A", "1"), ("B", "1")}}, upstream_net="OLD_NET")
    assert len(res["added_wires"]) >= 2

    out_p = tmp_path / "collinear_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    def _wire_pts(w: Any) -> list[tuple[float, float]]:
        pts: list[tuple[float, float]] = []
        for seg in w.segments:
            pts.extend([(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)])
        return pts

    ab_wires = [
        w for w in re_sdoc.wires.values()
        if (w.net_name or "") == "NEW_NET"
        and any(abs(p[0] - 100.0) < 1e-3 for p in _wire_pts(w))
        and any(abs(p[0] - 200.0) < 1e-3 for p in _wire_pts(w))
    ]
    assert len(ab_wires) >= 1
    bc_wires = [
        w for w in re_sdoc.wires.values()
        if any(abs(p[0] - 200.0) < 1e-3 for p in _wire_pts(w))
        and any(abs(p[0] - 300.0) < 1e-3 for p in _wire_pts(w))
    ]
    assert bc_wires == []
    c_stubs = [w for w in re_sdoc.wires.values() if (w.net_name or "") == "OLD_NET" and any(abs(p[0] - 300.0) < 1e-3 for p in _wire_pts(w))]
    assert len(c_stubs) >= 1
    for pt_x in (100.0, 200.0, 300.0):
        assert any(any(abs(p[0] - pt_x) < 1e-3 and abs(p[1] + 200.0) < 1e-3 for p in _wire_pts(w)) for w in re_sdoc.wires.values())


def test_visual_review_auto_frames_passive_sch(tmp_path: Path) -> None:
    """Verify _refine_sch_label_aesthetics frames passive boards with no functional frames yet."""
    from rf_pilot.engine.visual_review import _refine_sch_label_aesthetics

    sch_p = tmp_path / "passive.esch2"
    sym_r = "sym_r_vr"
    dev_r = "dev_r_vr"
    sym_f = "sym_f_vr"
    dev_f = "dev_f_vr"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_f}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "source": "", "docType": 20}),
        _rec("DOCHEAD", "DOCHEAD", 3, {"docType": "DEVICE", "uuid": dev_f}),
        _rec("META", "META", 4, {"title": "Drawing-Symbol_A4", "source": "", "attributes": {"Symbol": sym_f, "Width": "1170", "Height": "825"}}),
        _rec("DOCHEAD", "DOCHEAD", 5, {"docType": "SYMBOL", "uuid": sym_r}),
        _rec("META", "META", 6, {"title": "RES2", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 7, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 8, {"BBOX": [-15, -10, 15, 10], "title": ""}),
        _rec("PIN", "pr1", 9, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 9, "display": True, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 180, "pinShape": "NONE"}),
        _rec("ATTR", "pr1n", 10, {"partId": "p_root", "parentId": "pr1", "key": "Pin Name", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", "pr1k", 11, {"partId": "p_root", "parentId": "pr1", "key": "Pin Number", "value": "1", "keyVisible": False, "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": dev_r}),
        _rec("META", "META", 13, {"title": "RES2", "source": "lcsc", "attributes": {"Symbol": sym_r}}),
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "SCH_PAGE", "uuid": "sh_vr"}),
        _rec("META", "META", 16, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 17, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "e_ds", 18, {"x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "e_ds_d", 19, {"parentId": "e_ds", "key": "Device", "value": dev_f, "valueVisible": False}),
        _rec("ATTR", "e_ds_s", 20, {"parentId": "e_ds", "key": "Symbol", "value": sym_f, "valueVisible": False}),
        _rec("ATTR", "e_ds_w", 21, {"parentId": "e_ds", "key": "Width", "value": "1170", "valueVisible": False}),
        _rec("ATTR", "e_ds_h", 22, {"parentId": "e_ds", "key": "Height", "value": "825", "valueVisible": False}),
        _rec("COMPONENT", "c_r1", 23, {"partId": "p_root", "x": 300.0, "y": -350.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_r1_d", 24, {"parentId": "c_r1", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "a_r1_s", 25, {"parentId": "c_r1", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "a_r1", 26, {"parentId": "c_r1", "key": "Designator", "value": "R1", "valueVisible": True, "x": 290.0, "y": -365.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    _refine_sch_label_aesthetics([sch_p])
    re_sdoc = parse_esch2(sch_p)
    texts = [
        str(r.data.get("value") or "")
        for pinfo in re_sdoc.pages.values()
        for r in pinfo.compacted_records.values()
        if r.rec_type == "TEXT" and isinstance(r.data, dict)
    ]
    assert "原有核心电路" in texts


def test_pick_clean_stub_end_true_segment_intersection_and_perp_escape(tmp_path: Path) -> None:
    """Verify _pick_clean_stub_end rejects crossing orthogonal wires & >=5.0 clearance via perpendicular escape."""
    sch_p = tmp_path / "stub_escape.esch2"
    sym_1p, dev_1p = "sym_1p_stub", "dev_1p_stub"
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
        _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "SCH_PAGE", "uuid": "sh_stub"}),
        _rec("META", "META", 16, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 17, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c1", 20, {"partId": "p_root", "x": 100.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a1d", 21, {"parentId": "c1", "key": "Device", "value": dev_1p, "valueVisible": False}),
        _rec("ATTR", "a1s", 22, {"parentId": "c1", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
        _rec("ATTR", "a1des", 23, {"parentId": "c1", "key": "Designator", "value": "H1", "valueVisible": True, "x": 85.0, "y": -215.0, "fontSize": 10.0}),
        # Orthogonal foreign wire at x=106 blocking forward (+X) stub!
        _rec("WIRE", "w_blk", 24, {"line": ["ln_blk"]}),
        _rec("LINE", "ln_blk", 25, {"lineGroup": "w_blk", "startX": 106.0, "startY": -230.0, "endX": 106.0, "endY": -170.0}),
        _rec("ATTR", "aw_blk", 26, {"parentId": "w_blk", "key": "NET", "value": "GND", "valueVisible": True, "x": 108.0, "y": -220.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    end_pt = sp._pick_clean_stub_end(100.0, -200.0, 1.0, 0.0, "c1", "p1", "sh_stub")
    assert end_pt is not None
    # Must escape perpendicularly (not slice x=106 or stop 2 units short!)
    assert end_pt[0] < 102.0
    assert abs(end_pt[1] - (-200.0)) >= 10.0


def test_apply_tie_floating_pot_terminal_solid_wire_zero_floating_stub(tmp_path: Path) -> None:
    """Verify apply_tie_floating_pot_terminal connects Pin 3->2 via solid WIRE outside body with 0 floating stub."""
    from rf_pilot.engine.net_split_surgery import apply_tie_floating_pot_terminal

    sch_p = tmp_path / "pot.esch2"
    pcb_p = tmp_path / "pot.epcb2"
    sym_pot, dev_pot = "sym_pot3", "dev_pot3"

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
        _rec("RECT", "r_pot", 5, {"dotX1": -15, "dotY1": -20, "dotX2": 15, "dotY2": 20}),
        *_pin("pp1", 6, -25.0, -10.0, 180, "1", "1"),
        *_pin("pp2", 9, 25.0, 0.0, 0, "2", "2"),
        *_pin("pp3", 12, -25.0, 10.0, 180, "3", "3"),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "DEVICE", "uuid": dev_pot}),
        _rec("META", "META", 21, {"title": "POT3", "source": "lcsc", "attributes": {"Symbol": sym_pot}}),
        _rec("DOCHEAD", "DOCHEAD", 25, {"docType": "SCH_PAGE", "uuid": "sh_pot"}),
        _rec("META", "META", 26, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 27, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_r3", 30, {"partId": "p_root", "x": 300.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "a_r3d", 31, {"parentId": "c_r3", "key": "Device", "value": dev_pot, "valueVisible": False}),
        _rec("ATTR", "a_r3s", 32, {"parentId": "c_r3", "key": "Symbol", "value": sym_pot, "valueVisible": False}),
        _rec("ATTR", "a_r3n", 33, {"parentId": "c_r3", "key": "Designator", "value": "R3", "valueVisible": True, "x": 290.0, "y": -430.0, "fontSize": 10.0}),
        # Pin 2 connected to ADJ_WIPER, Pin 3 has legacy floating stub on $1N13
        _rec("WIRE", "w_wip", 34, {"line": ["ln_wip"]}),
        _rec("LINE", "ln_wip", 35, {"lineGroup": "w_wip", "startX": 325.0, "startY": -400.0, "endX": 380.0, "endY": -400.0}),
        _rec("ATTR", "aw_wip", 36, {"parentId": "w_wip", "key": "NET", "value": "ADJ_WIPER", "valueVisible": True, "x": 345.0, "y": -412.0, "fontSize": 10.0}),
        _rec("WIRE", "w_flt", 37, {"line": ["ln_flt"]}),
        _rec("LINE", "ln_flt", 38, {"lineGroup": "w_flt", "startX": 275.0, "startY": -390.0, "endX": 263.0, "endY": -390.0}),
        _rec("ATTR", "aw_flt", 39, {"parentId": "w_flt", "key": "NET", "value": "$1N13", "valueVisible": True, "x": 258.0, "y": -402.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_pot"}),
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

    out_sch = tmp_path / "pot_out.esch2"
    sp.write_to_file(out_sch)
    re_sdoc = parse_esch2(out_sch)
    assert not any((w.net_name or "") == "$1N13" for w in re_sdoc.wires.values())
    pn = re_sdoc.get_component_pin_nets("R3")
    assert pn.get("2") == "ADJ_WIPER" and pn.get("3") == "ADJ_WIPER"
    # Solid wire connects tip 3 (275,-390) to tip 2 (325,-400)
    tie_wires = [w for w in re_sdoc.wires.values() if (w.net_name or "") == "ADJ_WIPER" and len(w.segments) >= 2]
    assert len(tie_wires) >= 1


def test_dense_core_zero_label_overlap_and_suppress_dup_gnd_label(tmp_path: Path) -> None:
    """Verify dense colliding labels resolve to 0 overlaps and redundant GND NET text on Ground-GND wire is hidden."""
    from rf_pilot.engine.sch_label_layout import optimize_schematic_labels

    sch_p = tmp_path / "dense_core.esch2"
    sym_r, dev_r = "sym_r_dc", "dev_r_dc"
    sym_g, dev_g = "sym_g_dc", "dev_g_dc"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_r}),
        _rec("META", "META", 2, {"title": "RES2", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_root", 4, {"BBOX": [-15, -10, 15, 10], "title": ""}),
        _rec("PIN", "pr1", 5, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 5, "display": True, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 180, "pinShape": "NONE"}),
        _rec("PIN", "pr2", 6, {"partId": "p_root", "groupId": "", "locked": False, "zIndex": 6, "display": True, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 0, "pinShape": "NONE"}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "DEVICE", "uuid": dev_r}),
        _rec("META", "META", 11, {"title": "RES2", "source": "lcsc", "attributes": {"Symbol": sym_r}}),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "SYMBOL", "uuid": sym_g}),
        _rec("META", "META", 13, {"title": "Ground-GND", "source": "system", "docType": 3}),
        _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "DEVICE", "uuid": dev_g}),
        _rec("META", "META", 15, {"title": "Ground-GND", "source": "system", "attributes": {"Symbol": sym_g, "Global Net Name": "GND"}}),
        _rec("DOCHEAD", "DOCHEAD", 16, {"docType": "SCH_PAGE", "uuid": "sh_dc"}),
        _rec("META", "META", 17, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 18, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_r4", 20, {"partId": "p_root", "x": 300.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ar4d", 21, {"parentId": "c_r4", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "ar4s", 22, {"parentId": "c_r4", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "ar4n", 23, {"parentId": "c_r4", "key": "Designator", "value": "R4", "valueVisible": True, "x": 295.0, "y": -400.0, "fontSize": 10.0}),
        _rec("ATTR", "ar4v", 24, {"parentId": "c_r4", "key": "Value", "value": "10k", "valueVisible": True, "x": 295.0, "y": -400.0, "fontSize": 10.0}),
        _rec("COMPONENT", "c_r12", 25, {"partId": "p_root", "x": 380.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ar12d", 26, {"parentId": "c_r12", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "ar12s", 27, {"parentId": "c_r12", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "ar12n", 28, {"parentId": "c_r12", "key": "Designator", "value": "R12", "valueVisible": True, "x": 300.0, "y": -400.0, "fontSize": 10.0}),
        _rec("ATTR", "ar12v", 29, {"parentId": "c_r12", "key": "Value", "value": "4.7k", "valueVisible": True, "x": 375.0, "y": -400.0, "fontSize": 10.0}),
        _rec("COMPONENT", "c_gnd", 30, {"x": 440.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ag_d", 31, {"parentId": "c_gnd", "key": "Device", "value": dev_g, "valueVisible": False}),
        _rec("ATTR", "ag_s", 32, {"parentId": "c_gnd", "key": "Symbol", "value": sym_g, "valueVisible": False}),
        _rec("ATTR", "ag_n", 33, {"parentId": "c_gnd", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
        _rec("WIRE", "w_gnd", 34, {"line": ["ln_gnd"]}),
        _rec("LINE", "ln_gnd", 35, {"lineGroup": "w_gnd", "startX": 400.0, "startY": -400.0, "endX": 440.0, "endY": -400.0}),
        _rec("ATTR", "aw_gnd", 36, {"parentId": "w_gnd", "key": "NET", "value": "GND", "valueVisible": True, "x": 415.0, "y": -400.0, "fontSize": 10.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    res = optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    assert res["after_overlap_count"] == 0
    out_p = tmp_path / "dense_core_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)
    assert compute_sch_overlap_count(re_sdoc) == 0
    assert re_sdoc.wires["w_gnd"].net_attr_raw is not None
    assert re_sdoc.wires["w_gnd"].net_attr_raw.get("valueVisible") is False
