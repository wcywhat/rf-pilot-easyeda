"""Heterogeneous synthetic unit tests for universal PCB free-STRING & net-matched port-label silkscreen placement.

Covers Visual Red-Team P1-2 (free STRING collision relocation off pads, vias, component silkscreen/courtyards,
and free silkscreen markers) and P1-6 (net-matched port-label anchoring around the true owner connector,
anti-mislabeling against wrong connectors / wrong-net IC pins, and strokeWidth readability clamping).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, box as shapely_box

from rf_pilot.engine.cad_dfm_rules import _string_text_polygon
from rf_pilot.engine.fixer import _board_bounds_polygon
from rf_pilot.engine.preflight import designator_text_polygon
from rf_pilot.engine.router_silkscreen import auto_place_clean_silkscreen
from rf_pilot.eprj3.geometry import component_body_box, pad_to_geometry
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def test_polarity_free_strings_relocate_off_cap_pads_and_header_silkscreen(tmp_path: Path) -> None:
    """Polarity STRINGs overlapping an SMD cap's pads or crossing a 4-pin header silkscreen box relocate cleanly to 0°."""
    pcb_p = tmp_path / "pol_reloc" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_pol_reloc"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        # Board [0..1400] x [0..1000]
        _rec("POLY", "bo1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1000.0, 1400.0, 1000.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Header J_PWR1 (+3V3 / GND) at (350, 760) with newly placed bypass cap C_BYP directly above it at (350, 845)
        _rec("COMPONENT", "c_jpwr1", 10, {"layerId": 1, "x": 350.0, "y": 760.0, "angle": 0.0, "attrs": {"Designator": "J_PWR1", "FootprintName": "HDR-1X2-2.54"}}),
        _rec("ATTR", "a_jpwr1", 11, {"parentId": "c_jpwr1", "layerId": 3, "key": "Designator", "value": "J_PWR1", "x": 310.0, "y": 650.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.5, "valueVisible": True, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_jpwr1_p1", 12, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 300.0, "centerY": 760.0, "defaultPad": {"padType": "ELLIPSE", "width": 64.0, "height": 64.0}, "hole": {"width": 34.0, "height": 34.0}}),
        _rec("PAD", "c_jpwr1_p2", 13, {"layerId": 12, "num": "2", "netName": "3V3_RAIL", "centerX": 400.0, "centerY": 760.0, "defaultPad": {"padType": "ELLIPSE", "width": 64.0, "height": 64.0}, "hole": {"width": 34.0, "height": 34.0}}),
        _rec("RECT", "c_jpwr1_silk", 14, {"layerId": 3, "x": 245.0, "y": 710.0, "width": 210.0, "height": 100.0, "strokeWidth": 6.0}),
        # Newly placed 0603 cap C_BYP at (350, 845) right above J_PWR1
        _rec("COMPONENT", "c_cbyp", 20, {"layerId": 1, "x": 350.0, "y": 845.0, "angle": 0.0, "attrs": {"Designator": "C_BYP", "Value": "100nF", "Supplier Footprint": "0603"}}),
        _rec("ATTR", "a_cbyp", 21, {"parentId": "c_cbyp", "layerId": 3, "key": "Designator", "value": "C_BYP", "x": 420.0, "y": 835.0, "angle": 0.0, "fontSize": 32.0, "strokeWidth": 5.0, "valueVisible": True, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_cbyp_p1", 22, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 320.0, "centerY": 845.0, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 36.0}}),
        _rec("PAD", "c_cbyp_p2", 23, {"layerId": 1, "num": "2", "netName": "3V3_RAIL", "centerX": 380.0, "centerY": 845.0, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 36.0}}),
        # Free polarity STRING "GND / +3V3" directly overlapping C_BYP's SMD pads!
        _rec("STRING", "str_pol_3v3", 25, {"layerId": 3, "x": 270.0, "y": 832.0, "text": "GND / +3V3", "fontFamily": "default", "fontSize": 30.0, "strokeWidth": 5.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        # 4-pin header H_BUS at (420, 260) with silkscreen outline box [220..620] x [210..310]
        _rec("COMPONENT", "c_hbus", 30, {"layerId": 1, "x": 420.0, "y": 260.0, "angle": 0.0, "attrs": {"Designator": "H_BUS", "FootprintName": "HDR-1X4-2.54"}}),
        _rec("ATTR", "a_hbus", 31, {"parentId": "c_hbus", "layerId": 3, "key": "Designator", "value": "H_BUS", "x": 380.0, "y": 335.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.5, "valueVisible": True, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_hbus_p1", 32, {"layerId": 12, "num": "1", "netName": "SIG_D0", "centerX": 270.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_hbus_p2", 33, {"layerId": 12, "num": "2", "netName": "SIG_D1", "centerX": 370.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_hbus_p3", 34, {"layerId": 12, "num": "3", "netName": "SIG_D2", "centerX": 470.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_hbus_p4", 35, {"layerId": 12, "num": "4", "netName": "5V_BUS", "centerX": 570.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("LINE", "c_hbus_s1", 36, {"layerId": 3, "startX": 220.0, "startY": 210.0, "endX": 620.0, "endY": 210.0, "strokeWidth": 8.0}),
        _rec("LINE", "c_hbus_s2", 37, {"layerId": 3, "startX": 620.0, "startY": 210.0, "endX": 620.0, "endY": 310.0, "strokeWidth": 8.0}),
        _rec("LINE", "c_hbus_s3", 38, {"layerId": 3, "startX": 620.0, "startY": 310.0, "endX": 220.0, "endY": 310.0, "strokeWidth": 8.0}),
        _rec("LINE", "c_hbus_s4", 39, {"layerId": 3, "startX": 220.0, "startY": 310.0, "endX": 220.0, "endY": 210.0, "strokeWidth": 8.0}),
        # Adjacent 2-pin 2.5V power header J_AUX2 at (760, 260)
        _rec("COMPONENT", "c_jaux2", 40, {"layerId": 1, "x": 760.0, "y": 260.0, "angle": 0.0, "attrs": {"Designator": "J_AUX2", "FootprintName": "HDR-1X2-2.54"}}),
        _rec("ATTR", "a_jaux2", 41, {"parentId": "c_jaux2", "layerId": 3, "key": "Designator", "value": "J_AUX2", "x": 720.0, "y": 335.0, "angle": 0.0, "fontSize": 36.0, "strokeWidth": 5.5, "valueVisible": True, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_jaux2_p1", 42, {"layerId": 12, "num": "1", "netName": "2.5V_REF", "centerX": 710.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_jaux2_p2", 43, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 810.0, "centerY": 260.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("RECT", "c_jaux2_silk", 44, {"layerId": 3, "x": 655.0, "y": 210.0, "width": 210.0, "height": 100.0, "strokeWidth": 6.0}),
        # Vertical 90° polarity STRING "+2.5V / GND" crossing H_BUS's right silkscreen border x=620!
        _rec("STRING", "str_pol_2v5", 45, {"layerId": 3, "x": 632.0, "y": 170.0, "text": "+2.5V / GND", "fontFamily": "default", "fontSize": 28.0, "strokeWidth": 5.5, "angle": 90.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)

    assert res["pcb_silkscreen_collisions_before"] >= 2
    assert res["pcb_silkscreen_collisions_after"] == 0
    assert res["port_strings_relocated_count"] >= 2

    out_dir = tmp_path / "pol_reloc_out"
    out_epcb = patcher.write_to_project(out_dir)
    re_doc = parse_epcb2(out_epcb)
    bpoly = _board_bounds_polygon(re_doc)
    assert bpoly is not None
    safe_b = bpoly.buffer(-9.5)

    pad_geoms = [pad_to_geometry(p).buffer(4.9) for p in re_doc.pads.values()]
    hbus_silk_box = shapely_box(220.0, 210.0, 620.0, 310.0)
    jpwr1_silk_box = shapely_box(245.0, 710.0, 455.0, 810.0)
    jaux2_silk_box = shapely_box(655.0, 210.0, 865.0, 310.0)
    cbyp_box = shapely_box(*component_body_box(re_doc, re_doc.components["c_cbyp"]))

    des_polys = [
        designator_text_polygon(r.data)
        for r in re_doc.compacted_records.values()
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("key") == "Designator" and r.data.get("valueVisible") is not False
    ]
    des_polys = [p for p in des_polys if p is not None and not p.is_empty]

    str_3v3_data = re_doc.compacted_records[("STRING", "str_pol_3v3")].data
    str_2v5_data = re_doc.compacted_records[("STRING", "str_pol_2v5")].data
    assert str_3v3_data is not None and str_2v5_data is not None

    p_3v3 = _string_text_polygon(str_3v3_data)
    p_2v5 = _string_text_polygon(str_2v5_data)
    assert p_3v3 is not None and p_2v5 is not None

    # Both relocated cleanly to upright 0°, strictly inside board, 0 overlaps with pads/courtyards/designators
    assert abs(float(str_3v3_data["angle"]) % 360.0) < 0.5
    assert abs(float(str_2v5_data["angle"]) % 360.0) < 0.5
    for sp in (p_3v3, p_2v5):
        assert safe_b.contains(sp)
        assert all(not sp.intersects(pg) for pg in pad_geoms)
        assert not sp.intersects(hbus_silk_box)
        assert not sp.intersects(jpwr1_silk_box)
        assert not sp.intersects(jaux2_silk_box)
        assert not sp.intersects(cbyp_box)
        assert all(not sp.intersects(dp) for dp in des_polys)
    assert not p_3v3.intersects(p_2v5)

    # Stay near their respective true owner headers (<= 220 mil)
    assert p_3v3.centroid.distance(Point(350.0, 760.0)) <= 220.0
    assert p_2v5.centroid.distance(Point(760.0, 260.0)) <= 220.0
    assert p_2v5.centroid.distance(Point(760.0, 260.0)) < p_2v5.centroid.distance(Point(420.0, 260.0))


def test_3port_mixer_net_matched_port_anchoring_and_stroke_width_clamp(tmp_path: Path) -> None:
    """3-port mixer-like PCB anchors misplaced net-matched port labels to their true connectors and clamps fat strokes."""
    pcb_p = tmp_path / "mixer_3port" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_mixer_3p"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        # Board [0..1500] x [0..1100]
        _rec("POLY", "bo1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 1100.0, 1500.0, 1100.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Central 6-pin passive mixer IC U_MIX at (750, 500)
        _rec("COMPONENT", "c_umix", 10, {"layerId": 1, "x": 750.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "U_MIX", "Value": "PASSIVE_MIXER", "Supplier Footprint": "SMD-6P"}}),
        _rec("ATTR", "a_umix", 11, {"parentId": "c_umix", "layerId": 3, "key": "Designator", "value": "U_MIX", "x": 715.0, "y": 330.0, "angle": 0.0, "fontSize": 40.0, "strokeWidth": 6.0, "valueVisible": True, "origin": "LEFT_BOTTOM"}),
        _rec("PAD", "c_umix_1", 12, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 650.0, "centerY": 580.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        _rec("PAD", "c_umix_2", 13, {"layerId": 1, "num": "2", "netName": "PORT_X", "centerX": 650.0, "centerY": 500.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        _rec("PAD", "c_umix_3", 14, {"layerId": 1, "num": "3", "netName": "PORT_Z", "centerX": 650.0, "centerY": 420.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        _rec("PAD", "c_umix_4", 15, {"layerId": 1, "num": "4", "netName": "GND", "centerX": 850.0, "centerY": 420.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        _rec("PAD", "c_umix_5", 16, {"layerId": 1, "num": "5", "netName": "GND", "centerX": 850.0, "centerY": 500.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        _rec("PAD", "c_umix_6", 17, {"layerId": 1, "num": "6", "netName": "PORT_Y", "centerX": 850.0, "centerY": 580.0, "defaultPad": {"padType": "RECT", "width": 40.0, "height": 34.0}}),
        # Connector J_A (PORT_X) on TOP edge at (750, 920)
        _rec("COMPONENT", "c_ja", 20, {"layerId": 1, "x": 750.0, "y": 920.0, "angle": 0.0, "attrs": {"Designator": "J_A", "FootprintName": "SMA-EDGE", "Value": "6GHz"}}),
        _rec("PAD", "c_ja_5", 21, {"layerId": 12, "num": "5", "netName": "PORT_X", "centerX": 750.0, "centerY": 920.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_ja_1", 22, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 660.0, "centerY": 920.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_ja_2", 23, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 840.0, "centerY": 920.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        # Connector J_B (PORT_Y) on RIGHT edge at (1280, 560)
        _rec("COMPONENT", "c_jb", 30, {"layerId": 1, "x": 1280.0, "y": 560.0, "angle": 0.0, "attrs": {"Designator": "J_B", "FootprintName": "SMA-EDGE", "Value": "6GHz"}}),
        _rec("PAD", "c_jb_5", 31, {"layerId": 12, "num": "5", "netName": "PORT_Y", "centerX": 1280.0, "centerY": 560.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_jb_1", 32, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 1280.0, "centerY": 470.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_jb_2", 33, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 1280.0, "centerY": 650.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        # Connector J_C (PORT_Z) on LEFT edge at (220, 420)
        _rec("COMPONENT", "c_jc", 40, {"layerId": 1, "x": 220.0, "y": 420.0, "angle": 0.0, "attrs": {"Designator": "J_C", "FootprintName": "SMA-EDGE", "Value": "6GHz"}}),
        _rec("PAD", "c_jc_5", 41, {"layerId": 12, "num": "5", "netName": "PORT_Z", "centerX": 220.0, "centerY": 420.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_jc_1", 42, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 220.0, "centerY": 330.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_jc_2", 43, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 220.0, "centerY": 510.0, "defaultPad": {"padType": "ELLIPSE", "width": 65.0, "height": 65.0}, "hole": {"width": 35.0, "height": 35.0}}),
        # Free yellow silkscreen circle marker near J_A at (950, 920)
        _rec("CIRCLE", "mk_ja_dot", 48, {"layerId": 3, "centerX": 950.0, "centerY": 920.0, "radius": 18.0, "strokeWidth": 6.0}),
        # Misplaced "PORT_Y" sitting near J_A overlapping mk_ja_dot with fat blob strokeWidth=18.0!
        _rec("STRING", "str_port_y", 50, {"layerId": 3, "x": 930.0, "y": 905.0, "text": "PORT_Y", "fontFamily": "default", "fontSize": 36.0, "strokeWidth": 18.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        # Misplaced "PORT_X" sitting right above U_MIX.6 (PORT_Y pin at (850, 580))!
        _rec("STRING", "str_port_x", 51, {"layerId": 3, "x": 830.0, "y": 625.0, "text": "PORT_X", "fontFamily": "default", "fontSize": 36.0, "strokeWidth": 5.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        # Clean "PORT_Z" already near J_C at (170, 560)
        _rec("STRING", "str_port_z", 52, {"layerId": 3, "x": 150.0, "y": 565.0, "text": "PORT_Z", "fontFamily": "default", "fontSize": 36.0, "strokeWidth": 5.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)

    assert res["pcb_silkscreen_collisions_after"] == 0
    assert res["port_strings_relocated_count"] >= 2

    out_epcb = patcher.write_to_project(tmp_path / "mixer_3port_out")
    re_doc = parse_epcb2(out_epcb)
    bpoly = _board_bounds_polygon(re_doc)
    assert bpoly is not None
    safe_b = bpoly.buffer(-9.5)

    d_px = re_doc.compacted_records[("STRING", "str_port_x")].data
    d_py = re_doc.compacted_records[("STRING", "str_port_y")].data
    d_pz = re_doc.compacted_records[("STRING", "str_port_z")].data
    assert d_px is not None and d_py is not None and d_pz is not None

    p_px = _string_text_polygon(d_px)
    p_py = _string_text_polygon(d_py)
    p_pz = _string_text_polygon(d_pz)
    assert p_px is not None and p_py is not None and p_pz is not None

    ja_pt, jb_pt, jc_pt = Point(750.0, 920.0), Point(1280.0, 560.0), Point(220.0, 420.0)
    umix_py_pin = Point(850.0, 580.0)
    mk_dot = Point(950.0, 920.0).buffer(21.0)
    pad_geoms = [pad_to_geometry(p).buffer(4.9) for p in re_doc.pads.values()]

    # "PORT_Y" anchored strictly near J_B (NOT J_A!), strokeWidth clamped <= 0.16 * fontSize
    assert p_py.centroid.distance(jb_pt) <= 220.0
    assert p_py.centroid.distance(jb_pt) < p_py.centroid.distance(ja_pt)
    assert p_py.centroid.distance(jb_pt) < p_py.centroid.distance(jc_pt)
    py_fs = float(d_py["fontSize"])
    py_sw = float(d_py["strokeWidth"])
    assert py_sw <= 0.16 * py_fs + 1e-6 and py_sw >= 4.0

    # "PORT_X" anchored strictly near J_A (NOT hovering over U_MIX's PORT_Y pin!)
    assert p_px.centroid.distance(ja_pt) <= 220.0
    assert p_px.centroid.distance(ja_pt) < p_px.centroid.distance(jb_pt)
    assert p_px.centroid.distance(ja_pt) < p_px.centroid.distance(umix_py_pin)

    # Zero overlaps with pads, silkscreen marker dot, or sibling strings; strictly inside board
    all_str_polys = [p_px, p_py, p_pz]
    for i, sp in enumerate(all_str_polys):
        assert safe_b.contains(sp)
        assert all(not sp.intersects(pg) for pg in pad_geoms)
        assert not sp.intersects(mk_dot)
        for other in all_str_polys[i + 1 :]:
            assert not sp.intersects(other)


def test_u_prefix_coax_connectors_impedance_suffix_and_in_place_stroke_clamp(tmp_path: Path) -> None:
    """U*-designated coax connectors with embedded FOOTPRINT ARC silkscreen anchor suffixed labels & clamp in-place blobs."""
    pcb_p = tmp_path / "u_coax" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    fp_coax = "fp_coax_arc_001"
    lines = [
        # Embedded FOOTPRINT with Layer 3 POLY + ARC angle (-90) to verify exact footprint silkscreen without ARC-angle inflation
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": fp_coax}),
        _rec("META", "META", 2, {"title": "SMA-TH_COAX_EDGE"}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0, "unit": "mil"}),
        _rec("POLY", "fp_s1", 4, {"layerId": 3, "width": 8.0, "path": [-90.0, -70.0, "L", 90.0, -70.0, "ARC", -90.0, 90.0, 70.0, "L", -90.0, 70.0, -90.0, -70.0]}),
        _rec("POLY", "fp_sh", 5, {"layerId": 48, "width": 2.0, "path": [-88.0, -68.0, "L", 88.0, -68.0, 88.0, 68.0, -88.0, 68.0, -88.0, -68.0]}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "PCB", "uuid": "pcb_u_coax"}),
        _rec("META", "META", 11, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 12, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 13, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 14, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo1", 15, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1300.0, 900.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Two U*-designated SMA coax connectors on distinct RF signal nets
        _rec("COMPONENT", "c_u10", 20, {"layerId": 1, "x": 220.0, "y": 450.0, "angle": 0.0, "attrs": {"Designator": "U10", "Footprint": fp_coax, "DeviceName": "SMA-KWE_TEST", "Value": "6GHz"}}),
        _rec("PAD", "c_u10_1", 21, {"layerId": 12, "num": "1", "netName": "CLK_IN", "centerX": 220.0, "centerY": 450.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 30.0, "height": 30.0}}),
        _rec("PAD", "c_u10_2", 22, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 220.0, "centerY": 380.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 30.0, "height": 30.0}}),
        _rec("COMPONENT", "c_u11", 30, {"layerId": 1, "x": 1080.0, "y": 450.0, "angle": 180.0, "attrs": {"Designator": "U11", "Footprint": fp_coax, "DeviceName": "SMA-KWE_TEST", "Value": "6GHz"}}),
        _rec("PAD", "c_u11_1", 31, {"layerId": 12, "num": "1", "netName": "VCO_OUT", "centerX": 1080.0, "centerY": 450.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 30.0, "height": 30.0}}),
        _rec("PAD", "c_u11_2", 32, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 1080.0, "centerY": 380.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 30.0, "height": 30.0}}),
        # "VCO_OUT 50R" misplaced right next to U10 (CLK_IN) with thick strokeWidth=16.5!
        _rec("STRING", "s_vco", 40, {"layerId": 3, "x": 180.0, "y": 560.0, "text": "VCO_OUT 50R", "fontFamily": "default", "fontSize": 34.0, "strokeWidth": 16.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        # Clean non-colliding board title with smudged strokeWidth=19.0 -> clamped in place!
        _rec("STRING", "s_title", 41, {"layerId": 3, "x": 540.0, "y": 140.0, "text": "SYNTH_REV2", "fontFamily": "default", "fontSize": 36.0, "strokeWidth": 19.0, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)

    assert res["pcb_silkscreen_collisions_after"] == 0
    d_vco = doc.compacted_records[("STRING", "s_vco")].data
    d_title = doc.compacted_records[("STRING", "s_title")].data
    assert d_vco is not None and d_title is not None

    p_vco = _string_text_polygon(d_vco)
    assert p_vco is not None
    # Anchored strictly near U11 (1080, 450), NOT U10 (220, 450)
    assert p_vco.centroid.distance(Point(1080.0, 450.0)) <= 220.0
    assert p_vco.centroid.distance(Point(1080.0, 450.0)) < p_vco.centroid.distance(Point(220.0, 450.0))
    assert float(d_vco["strokeWidth"]) <= 0.16 * float(d_vco["fontSize"]) + 1e-6

    # Board title stayed in place at (540, 140) while its smudged strokeWidth=19.0 was clamped!
    assert math.hypot(float(d_title["x"]) - 540.0, float(d_title["y"]) - 140.0) < 0.5
    assert float(d_title["strokeWidth"]) <= 0.16 * float(d_title["fontSize"]) + 1e-6

    # Ensure zero overlap between s_vco and U11's embedded footprint silkscreen box
    u11_silk = shapely_box(1080.0 - 90.0, 450.0 - 70.0, 1080.0 + 90.0, 450.0 + 70.0)
    assert not p_vco.intersects(u11_silk)
    assert not p_vco.intersects(LineString([(1080.0, 380.0), (1080.0, 450.0)]))


def test_do214_diode_not_misclassified_as_connector_and_multipin_gnd_labels_preserved(tmp_path: Path) -> None:
    """DO-214 SMB/SMA TVS diodes must never hijack connector labels, and distinct GND pin labels on a multi-pin header survive."""
    pcb_p = tmp_path / "diode_multipin" / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_dm"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", "1", 3, {"id": 1, "name": "TOP", "type": "TOP", "visible": True}),
        _rec("LAYER", "3", 4, {"id": 3, "name": "TOP_SILK", "type": "TOP_SILK", "visible": True}),
        _rec("LAYER", "11", 5, {"id": 11, "name": "OUTLINE", "type": "OUTLINE", "visible": True}),
        _rec("POLY", "bo1", 6, {"layerId": 11, "netName": "", "width": 10, "path": ["R", 0, 900.0, 1300.0, 900.0, 0, 20], "polyType": "BOARD_OUTLINE"}),
        # Power header J_DC at left (220, 450)
        _rec("COMPONENT", "c_jdc", 10, {"layerId": 1, "x": 220.0, "y": 450.0, "angle": 0.0, "attrs": {"Designator": "J_DC", "DeviceName": "HDR-2P-2.54"}}),
        _rec("PAD", "c_jdc_1", 11, {"layerId": 12, "num": "1", "netName": "5V_IN", "centerX": 170.0, "centerY": 450.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 35.0, "height": 35.0}}),
        _rec("PAD", "c_jdc_2", 12, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 270.0, "centerY": 450.0, "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}, "hole": {"width": 35.0, "height": 35.0}}),
        # DO-214 SMB TVS diode D1 at right (950, 450) on SAME 5V_IN/GND nets (package string "SMB" must NOT classify D1 as connector!)
        _rec("COMPONENT", "c_d1", 20, {"layerId": 1, "x": 950.0, "y": 450.0, "angle": 0.0, "attrs": {"Designator": "D1", "Value": "SMBJ5.0A", "Supplier Footprint": "SMB", "FootprintName": "DO-214AA_SMB"}}),
        _rec("PAD", "c_d1_1", 21, {"layerId": 1, "num": "1", "netName": "5V_IN", "centerX": 890.0, "centerY": 450.0, "defaultPad": {"padType": "RECT", "width": 80.0, "height": 85.0}}),
        _rec("PAD", "c_d1_2", 22, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 1010.0, "centerY": 450.0, "defaultPad": {"padType": "RECT", "width": 80.0, "height": 85.0}}),
        # Polarity string "+5V / GND" sitting slightly closer to D1 than J_DC and colliding with D1 pad -> MUST anchor to J_DC, NOT D1!
        _rec("STRING", "s_pol", 25, {"layerId": 3, "x": 860.0, "y": 445.0, "text": "+5V / GND", "fontFamily": "default", "fontSize": 32.0, "strokeWidth": 4.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        # 4-pin header J1 at bottom (550, 200) with TWO distinct non-overlapping "GND" pin labels 300 mil apart!
        _rec("COMPONENT", "c_j1", 30, {"layerId": 1, "x": 550.0, "y": 200.0, "angle": 0.0, "attrs": {"Designator": "J1", "DeviceName": "HDR-4P-2.54"}}),
        _rec("PAD", "c_j1_1", 31, {"layerId": 12, "num": "1", "netName": "GND", "centerX": 400.0, "centerY": 200.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_j1_2", 32, {"layerId": 12, "num": "2", "netName": "SIG_A", "centerX": 500.0, "centerY": 200.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_j1_3", 33, {"layerId": 12, "num": "3", "netName": "SIG_B", "centerX": 600.0, "centerY": 200.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("PAD", "c_j1_4", 34, {"layerId": 12, "num": "4", "netName": "GND", "centerX": 700.0, "centerY": 200.0, "defaultPad": {"padType": "ELLIPSE", "width": 56.0, "height": 56.0}, "hole": {"width": 32.0, "height": 32.0}}),
        _rec("STRING", "s_gnd_p1", 35, {"layerId": 3, "x": 370.0, "y": 110.0, "text": "GND", "fontFamily": "default", "fontSize": 30.0, "strokeWidth": 4.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
        _rec("STRING", "s_gnd_p4", 36, {"layerId": 3, "x": 670.0, "y": 110.0, "text": "GND", "fontFamily": "default", "fontSize": 30.0, "strokeWidth": 4.5, "angle": 0.0, "origin": "LEFT_BOTTOM"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    patcher = SafeEpcb2Patcher(doc)
    auto_place_clean_silkscreen(doc, patcher)

    # 1) "+5V / GND" must be anchored to J_DC (220, 450), NOT DO-214 TVS diode D1 (950, 450)!
    d_pol = doc.compacted_records[("STRING", "s_pol")].data
    assert d_pol is not None
    p_pol = _string_text_polygon(d_pol)
    assert p_pol is not None
    assert p_pol.centroid.distance(Point(220.0, 450.0)) < p_pol.centroid.distance(Point(950.0, 450.0))

    # 2) Both distinct non-overlapping GND pin labels on 4-pin header J1 MUST survive!
    assert ("STRING", "s_gnd_p1") in doc.compacted_records
    assert ("STRING", "s_gnd_p4") in doc.compacted_records

