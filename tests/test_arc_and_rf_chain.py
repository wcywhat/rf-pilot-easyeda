"""Tests for ARC curved trace parsing/analysis, corner-angle filtering, thin stackups, and auto RF chain discovery."""

from __future__ import annotations

import json
import math
from pathlib import Path

from rf_pilot.engine.analyzer import analyze_rf_pcb, detect_sharp_corners
from rf_pilot.engine.diff_pair import analyze_diff_pair
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.rf_chain import discover_rf_chains
from rf_pilot.eprj3.parser import LinePrimitive, parse_epcb2
from rf_pilot.physics.stackups import JLCPCB_STACKUPS


def _rec(t: str, rid: str, ticket: int, inner: dict) -> str:
    return f'{json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))}||{json.dumps(inner, separators=(",", ":"))}|'


def _write_arc_and_chain_board(path: Path) -> Path:
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "arc-test-uuid", "client": "test"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        # Solid L15 GND plane
        _rec("POUR", "pour_gnd", 5, {"netName": "GND", "layerId": 15, "name": "GND_L2", "order": 1, "path": [[0, 0, "L", 1000, 0, 1000, 1000, 0, 1000, 0, 0]]}),
        _rec("POURED", '["POURED","pour_gnd"]', 6, {"targetId": "pour_gnd", "pourFill": [{"fill": True, "path": [[0, 0, "L", 1000, 0, 1000, 1000, 0, 1000, 0, 0]]}]}),
        # Anonymous RF chain: BWIPX connector -> $99N1 -> series cap -> $99N2 -> AP6212 + shunt cap to GND
        _rec("COMPONENT", "c_ipex", 7, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": '{"name":"BWIPX-1-001E"}'}}),
        _rec("COMPONENT", "c_ser", 8, {"layerId": 1, "x": 300, "y": 500, "angle": 0, "attrs": {"Designator": "C1", "Value": "10pF", "DeviceName": '{"name":"CC0402FRNPO9BN100"}'}}),
        _rec("COMPONENT", "c_shunt", 9, {"layerId": 1, "x": 200, "y": 500, "angle": 0, "attrs": {"Designator": "C2", "Value": "NC", "DeviceName": '{"name":"CC0402JRN"}'}}),
        _rec("COMPONENT", "c_ic", 10, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": '{"name":"AP6212"}'}}),
        _rec("PAD_NET", '["PAD_NET","c_ipex","1","p1"]', 11, {"padNet": "$99N1"}),
        _rec("PAD_NET", '["PAD_NET","c_ipex","2","p2"]', 12, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_shunt","1","p1"]', 13, {"padNet": "$99N1"}),
        _rec("PAD_NET", '["PAD_NET","c_shunt","2","p2"]', 14, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","1","p1"]', 15, {"padNet": "$99N1"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","2","p2"]', 16, {"padNet": "$99N2"}),
        _rec("PAD_NET", '["PAD_NET","c_ic","2","p2"]', 17, {"padNet": "$99N2"}),
        _rec("PAD_NET", '["PAD_NET","c_ic","1","p1"]', 18, {"padNet": "GND"}),
        # Straight LINE + 90-deg curved ARC on $99N1 (radius = 100 mil -> arc len = 50*pi ≈ 157.08 mil)
        _rec("LINE", "l_rf1", 19, {"netName": "$99N1", "layerId": 1, "startX": 100, "startY": 500, "endX": 200, "endY": 500, "width": 5.0}),
        _rec("ARC", "a_rf1", 20, {"netName": "$99N1", "layerId": 1, "startX": 200, "startY": 500, "endX": 300, "endY": 600, "angle": 90, "width": 5.0, "arcType": "DOT"}),
        _rec("LINE", "l_rf2", 21, {"netName": "$99N2", "layerId": 1, "startX": 300, "startY": 500, "endX": 500, "endY": 500, "width": 5.0}),
        # Differential pair with curved arc on DP only + near-0 deg foldback micro-segment
        _rec("LINE", "dp1", 22, {"netName": "USB_DP", "layerId": 1, "startX": 100, "startY": 200, "endX": 300, "endY": 200, "width": 5.0}),
        _rec("ARC", "dp_arc", 23, {"netName": "USB_DP", "layerId": 1, "startX": 300, "startY": 200, "endX": 350, "endY": 250, "angle": 90, "width": 5.0, "arcType": "DOT"}),
        _rec("LINE", "dm1", 24, {"netName": "USB_DM", "layerId": 1, "startX": 100, "startY": 213, "endX": 300, "endY": 213, "width": 5.0}),
        # Hairpin foldback (~0.3 deg) on DM that must NOT be falsely flagged as a 90-degree corner
        _rec("LINE", "dm_fold", 25, {"netName": "USB_DM", "layerId": 1, "startX": 300, "startY": 213, "endX": 290, "endY": 213.05, "width": 5.0}),
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_arc_parsing_analysis_and_tuning(tmp_path: Path) -> None:
    epcb2 = _write_arc_and_chain_board(tmp_path / "arc_board.epcb2")
    doc = parse_epcb2(epcb2)
    assert len(doc.arcs) == 2
    arc = doc.arcs["a_rf1"]
    expected_arc_len = (math.hypot(100, 100) / (2.0 * math.sin(math.pi / 4.0))) * (math.pi / 2.0)
    assert abs(arc.length_mil - expected_arc_len) < 0.05

    rep = analyze_rf_pcb(doc, net_name="$99N1", freq_ghz=2.45, stackup_name="JLC04121H-3313")
    # Total length includes both 100 mil LINE and ~157.08 mil ARC
    assert abs(rep.total_rf_length_mil - (100.0 + expected_arc_len)) < 0.5
    assert rep.ref_gnd_coverage_pct == 100.0

    # Fixer must also tune ARC width safely
    summary = apply_rf_optimization(
        doc,
        output_project_dir=tmp_path / "fixed",
        net_name="$99N1",
        freq_ghz=2.45,
        stackup_name="JLC04121H-3313",
    )
    after_doc = parse_epcb2(summary.output_epcb2)
    assert after_doc.arcs["a_rf1"].width > 6.5


def test_corner_filter_ignores_hairpin_foldback() -> None:
    # 0.2 deg hairpin foldback vs true 90 deg bend
    seg_a = LinePrimitive("a", 1, "NET", 1, 0, 0, 100, 0, 5.0)
    seg_hairpin = LinePrimitive("h", 2, "NET", 1, 100, 0, 90, 0.03, 5.0)
    seg_90 = LinePrimitive("b", 3, "NET", 1, 100, 0, 100, 100, 5.0)
    assert detect_sharp_corners([seg_a, seg_hairpin]) == []
    corners = detect_sharp_corners([seg_a, seg_90])
    assert len(corners) == 1
    assert abs(corners[0].interior_angle_deg - 90.0) < 0.1


def test_diff_pair_includes_arc_length_and_excludes_foldback(tmp_path: Path) -> None:
    epcb2 = _write_arc_and_chain_board(tmp_path / "arc_board.epcb2")
    doc = parse_epcb2(epcb2)
    diag = analyze_diff_pair(doc, pos_net="USB_DP", neg_net="USB_DM", stackup_name="JLC08121H-1080")
    # DP has 200 mil line + 78.54 mil arc = 278.54 mil
    assert diag.pos_length_mil > 275.0
    # Hairpin foldback on DM must NOT trigger a false 90-degree corner defect
    assert diag.sharp_corner_count == 0


def test_auto_rf_chain_discovery_across_anonymous_nets(tmp_path: Path) -> None:
    epcb2 = _write_arc_and_chain_board(tmp_path / "arc_board.epcb2")
    doc = parse_epcb2(epcb2)
    res = discover_rf_chains(doc)
    assert res["discovered_chain_count"] == 1
    chain = res["chains"][0]
    net_names = [n["net_name"] for n in chain["nets"]]
    assert net_names == ["$99N1", "$99N2"]
    assert chain["anchor_component"]["device_name"] == "BWIPX-1-001E"
    assert [c["device_name"] for c in chain["endpoint_components"]] == ["AP6212"]
    assert len(chain["series_components"]) == 1
    assert len(chain["shunt_components"]) == 1


def test_thin_board_stackup_presets_exist() -> None:
    for name in ("JLC04121H-3313", "JLC04101H-3313", "JLC06121H-3313", "JLC08121H-1080", "JLC08161H-2116"):
        assert name in JLCPCB_STACKUPS


def test_layer_phys_ignores_solder_mask_and_infers_er_from_7628_material(tmp_path: Path) -> None:
    from rf_pilot.physics.stackups import resolve_stackup_with_source

    p = tmp_path / "solder_mask_trap.epcb2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "sm-uuid", "client": "test"}),
        _rec("LAYER", '["LAYER",5]', 2, {"layerType": "TOP_SOLDER_MASK", "layerName": "Top Solder Mask", "use": True}),
        _rec("LAYER", '["LAYER",1]', 3, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",361]', 4, {"layerType": "SUBSTRATE", "layerName": "Dielectric1", "use": True}),
        _rec("LAYER", '["LAYER",15]', 5, {"layerType": "SIGNAL", "layerName": "Inner1", "use": True}),
        _rec("LAYER", '["LAYER",2]', 6, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # Solder mask appears BEFORE substrate in zIndex with Er=3.3 and 0.394 mil (0.01mm) thickness!
        _rec("LAYER_PHYS", '["LAYER_PHYS",5]', 7, {"material": "", "thickness": 0.394, "permittivity": 3.3, "lossTangent": None, "zIndex": 3}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",361]', 8, {"material": "7628 RC49% 8.6mil", "thickness": 8.2835, "permittivity": 0.0, "lossTangent": None, "zIndex": 1001}),
    ]
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    res = resolve_stackup_with_source(doc, None)
    assert res.source == "epcb2_layer_phys"
    assert abs(res.stackup.prepreg_h_mm - 0.2104) < 0.002
    assert res.stackup.er == 4.6

