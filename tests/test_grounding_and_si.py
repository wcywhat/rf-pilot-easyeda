"""Unit tests for FILL thermal copper, multi-domain AGND/DGND grounding, and single-ended high-speed SI return paths."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.diff_pair import analyze_diff_pair
from rf_pilot.engine.preflight import run_preflight_audit


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 24.0, h: float = 24.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_poly_path(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def test_fill_heatsink_copper_connectivity_and_outside_outline_component(tmp_path: Path) -> None:
    """Verify FILL solid thermal heatsink connects pads without false UNROUTED_NET, and outside-outline parts are separated."""
    p = tmp_path / "fill_and_outline.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"fill-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # Board outline: (0, 0) .. (1000, 800)
        _rec("POLY", "bo_1", 3, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 8.0, "path": _rect_poly_path(0, 0, 1000, 800)}),
        # LDO U1 and output cap C1 inside board, connected ONLY via a solid FILL thermal heatsink on 5VOUT (no LINE!)
        _rec("COMPONENT", "u_ldo_", 4, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "LM317"}}),
        _rec("COMPONENT", "c_out_", 5, {"layerId": 1, "x": 520, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "10uF", "Value": "10uF"}}),
        # Unplaced capacitor C9 left outside board outline at (500, -350)
        _rec("COMPONENT", "c_unpl", 6, {"layerId": 1, "x": 500, "y": -350, "angle": 0, "attrs": {"Designator": "C9", "DeviceName": "100nF", "Value": "100nF"}}),
        _rec("PAD", "u_ldo_p2", 10, _pad_dict("5VOUT", 1, "2", 300, 400, 40, 40)),
        _rec("PAD", "c_out_p1", 11, _pad_dict("5VOUT", 1, "1", 500, 400, 24, 24)),
        _rec("PAD", "c_out_p2", 12, _pad_dict("GND", 1, "2", 545, 400, 24, 24)),
        _rec("PAD", "u_ldo_p1", 13, _pad_dict("GND", 1, "1", 250, 400, 24, 24)),
        # Floating pads of unplaced C9 outside board outline
        _rec("PAD", "c_unplp1", 14, _pad_dict("5VOUT", 1, "1", 480, -350, 24, 24)),
        _rec("PAD", "c_unplp2", 15, _pad_dict("GND", 1, "2", 520, -350, 24, 24)),
        # Solid FILL heatsink copper on Top layer bridging U1.2 (300,400) and C1.1 (500,400)
        _rec("FILL", "fl_heat", 20, {"netName": "5VOUT", "layerId": 1, "fillStyle": 0, "width": 0, "path": _rect_poly_path(270, 360, 520, 440)}),
        # Connect in-board GND pads via LINE
        _rec("LINE", "ln_gnd", 21, {"netName": "GND", "layerId": 1, "startX": 250, "startY": 400, "endX": 545, "endY": 400, "width": 20.0}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    assert len(doc.fills) == 1

    rep = run_preflight_audit(doc)
    outside = [f for f in rep.findings if f.code == "COMPONENT_OUTSIDE_BOARD_OUTLINE"]
    assert len(outside) == 1
    assert outside[0].designators == ["C9"]

    # Neither 5VOUT (connected by FILL heatsink!) nor GND should falsely report UNROUTED_NET!
    unrouted = [f for f in rep.findings if f.code == "UNROUTED_NET"]
    assert unrouted == []


def test_arbitrary_ground_domain_reference_plane_dgnd_no_false_split(tmp_path: Path) -> None:
    """Verify RF and diff-pair engines recognize 'DGND' as a valid L2 reference ground plane (100% coverage, 0 false splits)."""
    p = tmp_path / "dgnd_ref_plane.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"dgnd-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1_DGND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # Solid L2 (layerId=15) plane named DGND instead of GND
        _rec("POUR", "pr_dgnd", 5, {"netName": "DGND", "layerId": 15, "path": _rect_poly_path(0, 0, 1000, 800)}),
        _rec("LINE", "rf_1", 10, {"netName": "RF_OUT", "layerId": 1, "startX": 100, "startY": 200, "endX": 700, "endY": 200, "width": 11.5}),
        _rec("LINE", "dp_1", 11, {"netName": "USB_DP", "layerId": 1, "startX": 100, "startY": 500, "endX": 700, "endY": 500, "width": 8.0}),
        _rec("LINE", "dm_1", 12, {"netName": "USB_DM", "layerId": 1, "startX": 100, "startY": 514, "endX": 700, "endY": 514, "width": 8.0}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)

    rf_rep = analyze_rf_pcb(doc, net_name="RF_OUT", freq_ghz=2.45, target_z0_ohm=50.0, stackup_name="JLC04161H-7628")
    assert rf_rep.ref_gnd_coverage_pct == 100.0
    assert rf_rep.split_count == 0

    dp_rep = analyze_diff_pair(doc, pos_net="USB_DP", neg_net="USB_DM", target_zdiff_ohm=90.0, stackup_name="JLC04161H-7628")
    assert dp_rep.ref_gnd_coverage_pct == 100.0
    assert dp_rep.split_count == 0


def test_multi_domain_split_ground_traps_loops_moats_and_optocoupler_immunity(tmp_path: Path) -> None:
    """Verify AGND/DGND ferrite-bead trap, moat-crossing detour, multi-point loop, and PC817 optocoupler immunity."""
    base = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"split-gnd","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "PLANE", "layerName": "Inner2", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # Split L15 ground planes: DGND on left (0..480), AGND on right (520..1000), 40-mil moat at x=480..520
        _rec("POUR", "pr_dgnd", 5, {"netName": "DGND", "layerId": 15, "path": _rect_poly_path(0, 0, 480, 900)}),
        _rec("POUR", "pr_agnd", 6, {"netName": "AGND", "layerId": 15, "path": _rect_poly_path(520, 0, 1000, 900)}),
        # U1 (MCU on DGND) and U2 (DAC on AGND) exchanging SPI_MOSI at y=600
        _rec("COMPONENT", "u_mcu_", 10, {"layerId": 1, "x": 250, "y": 600, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F405"}}),
        _rec("COMPONENT", "u_dac_", 11, {"layerId": 1, "x": 750, "y": 600, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "MCP4921"}}),
        _rec("PAD_NET", '["PAD_NET","u_mcu_","1","mp1"]', 12, {"padNet": "DGND"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu_","2","mp2"]', 13, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu_","3","mp3"]', 14, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u_dac_","1","dp1"]', 15, {"padNet": "AGND"}),
        _rec("PAD_NET", '["PAD_NET","u_dac_","2","dp2"]', 16, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","u_dac_","3","dp3"]', 17, {"padNet": "3V3"}),
        _rec("LINE", "ln_mosi", 18, {"netName": "SPI_MOSI", "layerId": 1, "startX": 250, "startY": 600, "endX": 750, "endY": 600, "width": 8.0}),
    ]

    # Case A: Ferrite bead FB1 bridging DGND<->AGND far away at y=150 -> catches FERRITE_BEAD_TRAP + MOAT crossing!
    p_bad = tmp_path / "split_fb_moat.epcb2"
    recs_bad = list(base) + [
        _rec("COMPONENT", "fb_1__", 30, {"layerId": 1, "x": 500, "y": 150, "angle": 0, "attrs": {"Designator": "FB1", "DeviceName": "600R@100MHz"}}),
        _rec("PAD_NET", '["PAD_NET","fb_1__","1","fp1"]', 31, {"padNet": "DGND"}),
        _rec("PAD_NET", '["PAD_NET","fb_1__","2","fp2"]', 32, {"padNet": "AGND"}),
    ]
    p_bad.write_text("\n".join(recs_bad) + "\n", encoding="utf-8")
    doc_bad = parse_epcb2(p_bad)
    digest = extract_circuit_digest(doc_bad)
    assert digest["grounding_architecture"]["architecture"] == "hybrid_split_ground"

    codes_bad = {f.code for f in run_preflight_audit(doc_bad).findings}
    assert "GROUND_SPLIT_FERRITE_BEAD_TRAP" in codes_bad
    assert "SIGNAL_CROSSES_SPLIT_GROUND_MOAT" in codes_bad

    # Case B: Single-point 0Ω bridge R_TIE placed right under SPI_MOSI at (500, 600) -> ZERO grounding errors!
    p_good = tmp_path / "split_0r_good.epcb2"
    recs_good = list(base) + [
        _rec("COMPONENT", "r_tie1", 30, {"layerId": 1, "x": 500, "y": 600, "angle": 0, "attrs": {"Designator": "R1", "DeviceName": "0R", "Value": "0R"}}),
        _rec("PAD_NET", '["PAD_NET","r_tie1","1","rp1"]', 31, {"padNet": "DGND"}),
        _rec("PAD_NET", '["PAD_NET","r_tie1","2","rp2"]', 32, {"padNet": "AGND"}),
    ]
    p_good.write_text("\n".join(recs_good) + "\n", encoding="utf-8")
    codes_good = {f.code for f in run_preflight_audit(parse_epcb2(p_good)).findings}
    assert "GROUND_SPLIT_FERRITE_BEAD_TRAP" not in codes_good
    assert "SIGNAL_CROSSES_SPLIT_GROUND_MOAT" not in codes_good
    assert "SPLIT_GROUND_MULTI_POINT_LOOP" not in codes_good
    assert "SPLIT_GROUND_UNBRIDGED_FLOATING" not in codes_good

    # Case C: Add second distant 0Ω bridge R2 at (500, 100) (500 mil away) -> catches SPLIT_GROUND_MULTI_POINT_LOOP!
    p_loop = tmp_path / "split_loop.epcb2"
    recs_loop = list(recs_good) + [
        _rec("COMPONENT", "r_tie2", 35, {"layerId": 1, "x": 500, "y": 100, "angle": 0, "attrs": {"Designator": "R2", "DeviceName": "0R", "Value": "0R"}}),
        _rec("PAD_NET", '["PAD_NET","r_tie2","1","r2p1"]', 36, {"padNet": "DGND"}),
        _rec("PAD_NET", '["PAD_NET","r_tie2","2","r2p2"]', 37, {"padNet": "AGND"}),
    ]
    p_loop.write_text("\n".join(recs_loop) + "\n", encoding="utf-8")
    codes_loop = {f.code for f in run_preflight_audit(parse_epcb2(p_loop)).findings}
    assert "SPLIT_GROUND_MULTI_POINT_LOOP" in codes_loop

    # Case D: Optocoupler PC817 bridging isolated GND_PRI and GND_SEC without 0Ω bridge -> ZERO false alarm!
    p_iso = tmp_path / "optocoupler_iso.epcb2"
    recs_iso = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"iso-gnd","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("COMPONENT", "u_pri_", 10, {"layerId": 1, "x": 200, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32"}}),
        _rec("COMPONENT", "u_opto", 11, {"layerId": 1, "x": 500, "y": 300, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "EL817_PC817"}}),
        _rec("COMPONENT", "u_sec_", 12, {"layerId": 1, "x": 800, "y": 300, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "DRV8833"}}),
        _rec("PAD_NET", '["PAD_NET","u_pri_","1","p1"]', 13, {"padNet": "GND_PRI"}),
        _rec("PAD_NET", '["PAD_NET","u_pri_","2","p2"]', 14, {"padNet": "PWM_PRI"}),
        _rec("PAD_NET", '["PAD_NET","u_opto","1","o1"]', 15, {"padNet": "PWM_PRI"}),
        _rec("PAD_NET", '["PAD_NET","u_opto","2","o2"]', 16, {"padNet": "GND_PRI"}),
        _rec("PAD_NET", '["PAD_NET","u_opto","3","o3"]', 17, {"padNet": "GND_SEC"}),
        _rec("PAD_NET", '["PAD_NET","u_opto","4","o4"]', 18, {"padNet": "PWM_SEC"}),
        _rec("PAD_NET", '["PAD_NET","u_sec_","1","s1"]', 19, {"padNet": "GND_SEC"}),
        _rec("PAD_NET", '["PAD_NET","u_sec_","2","s2"]', 20, {"padNet": "PWM_SEC"}),
    ]
    p_iso.write_text("\n".join(recs_iso) + "\n", encoding="utf-8")
    codes_iso = {f.code for f in run_preflight_audit(parse_epcb2(p_iso)).findings}
    assert "SPLIT_GROUND_UNBRIDGED_FLOATING" not in codes_iso


def test_single_ended_high_speed_ref_split_and_gnd_vs_pwr_plane_transition(tmp_path: Path) -> None:
    """Verify single-ended clock reference-plane split, GND<->GND missing return via, and GND<->PWR stitching cap check."""
    # Subcase A: 4-layer board (L1, L15=GND with 100-mil gap, L16=GND, L2) -> SPI_CLK crosses gap & transitions without GND via
    p_gnd = tmp_path / "hs_clk_gnd_split_via.epcb2"
    recs_gnd = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"hs-gnd","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "PLANE", "layerName": "Inner2_GND", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # L15 GND plane has a 100-mil cutout slot from x=300..400
        _rec("POUR", "pr_l15a", 5, {"netName": "GND", "layerId": 15, "path": _rect_poly_path(0, 0, 300, 800)}),
        _rec("POUR", "pr_l15b", 6, {"netName": "GND", "layerId": 15, "path": _rect_poly_path(400, 0, 1000, 800)}),
        _rec("POUR", "pr_l16", 7, {"netName": "GND", "layerId": 16, "path": _rect_poly_path(0, 0, 1000, 800)}),
        _rec("LINE", "clk_l1", 10, {"netName": "SPI_CLK", "layerId": 1, "startX": 100, "startY": 400, "endX": 600, "endY": 400, "width": 6.0}),
        _rec("VIA", "clk_via", 11, {"netName": "SPI_CLK", "centerX": 600, "centerY": 400, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        _rec("LINE", "clk_l2", 12, {"netName": "SPI_CLK", "layerId": 2, "startX": 600, "startY": 400, "endX": 850, "endY": 400, "width": 6.0}),
    ]
    p_gnd.write_text("\n".join(recs_gnd) + "\n", encoding="utf-8")
    codes_gnd = {f.code for f in run_preflight_audit(parse_epcb2(p_gnd)).findings}
    assert "HS_SIGNAL_REF_PLANE_SPLIT" in codes_gnd
    assert "HS_VIA_MISSING_RETURN_VIA" in codes_gnd

    # Subcase B: L15=GND, L16=+3V3 solid power plane, NET "BUS_DATA0" tagged netType="High Speed" transitions L1 -> L2
    base_pwr = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"hs-pwr","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "PLANE", "layerName": "Inner2_3V3", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("NET", "BUS_DATA0", 5, {"netType": "High Speed"}),
        _rec("POUR", "pr_gnd", 6, {"netName": "GND", "layerId": 15, "path": _rect_poly_path(0, 0, 1000, 800)}),
        _rec("POUR", "pr_3v3", 7, {"netName": "+3V3", "layerId": 16, "path": _rect_poly_path(0, 0, 1000, 800)}),
        _rec("LINE", "hs_l1", 10, {"netName": "BUS_DATA0", "layerId": 1, "startX": 100, "startY": 400, "endX": 500, "startX_unused": 0, "endY": 400, "width": 6.0}),
        _rec("VIA", "hs_via", 11, {"netName": "BUS_DATA0", "centerX": 500, "centerY": 400, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        _rec("LINE", "hs_l2", 12, {"netName": "BUS_DATA0", "layerId": 2, "startX": 500, "startY": 400, "endX": 850, "endY": 400, "width": 6.0}),
    ]
    p_nocap = tmp_path / "hs_pwr_nocap.epcb2"
    p_nocap.write_text("\n".join(base_pwr) + "\n", encoding="utf-8")
    codes_nocap = {f.code for f in run_preflight_audit(parse_epcb2(p_nocap)).findings}
    assert "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP" in codes_nocap

    # Place 100nF stitching decoupling capacitor C_STITCH across +3V3 and GND 60 mil from the signal via -> clears warning!
    p_withcap = tmp_path / "hs_pwr_withcap.epcb2"
    recs_withcap = list(base_pwr) + [
        _rec("COMPONENT", "c_stch", 20, {"layerId": 1, "x": 560, "y": 400, "angle": 0, "attrs": {"Designator": "C10", "DeviceName": "100nF", "Value": "100nF"}}),
        _rec("PAD_NET", '["PAD_NET","c_stch","1","cp1"]', 21, {"padNet": "+3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_stch","2","cp2"]', 22, {"padNet": "GND"}),
    ]
    p_withcap.write_text("\n".join(recs_withcap) + "\n", encoding="utf-8")
    codes_withcap = {f.code for f in run_preflight_audit(parse_epcb2(p_withcap)).findings}
    assert "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP" not in codes_withcap
