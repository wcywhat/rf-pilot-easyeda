"""Tests for deterministic Pre-Flight Bring-Up Audit, 6/8-layer local reference H, and module antenna keepout."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import audit_module_antenna_keepouts
from rf_pilot.engine.diff_pair import analyze_diff_pair
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.rf_chain import discover_rf_chains


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def test_6layer_bottom_trace_detects_missing_l18_gnd_and_true_local_h(tmp_path: Path) -> None:
    """On a 6-layer board where L15 has GND but L18 (above Bottom L2) is empty, L2 diff pair sees H > 1.2mm."""
    p = tmp_path / "six_layer_usb.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"6l-uuid","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",361]', 2, {"layerType": "SUBSTRATE", "layerName": "PP1", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerType": "SIGNAL", "layerName": "GND", "use": True}),
        _rec("LAYER", '["LAYER",362]', 4, {"layerType": "SUBSTRATE", "layerName": "Core1", "use": True}),
        _rec("LAYER", '["LAYER",16]', 5, {"layerType": "SIGNAL", "layerName": "PWR", "use": True}),
        _rec("LAYER", '["LAYER",363]', 6, {"layerType": "SUBSTRATE", "layerName": "PP2", "use": True}),
        _rec("LAYER", '["LAYER",17]', 7, {"layerType": "SIGNAL", "layerName": "SIG1", "use": True}),
        _rec("LAYER", '["LAYER",364]', 8, {"layerType": "SUBSTRATE", "layerName": "Core2", "use": True}),
        _rec("LAYER", '["LAYER",18]', 9, {"layerType": "SIGNAL", "layerName": "SIG2_EMPTY", "use": True}),
        _rec("LAYER", '["LAYER",365]', 10, {"layerType": "SUBSTRATE", "layerName": "PP3", "use": True}),
        _rec("LAYER", '["LAYER",2]', 11, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",1]', 12, {"material": "CU", "thickness": 1.378, "zIndex": 1000}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",361]', 13, {"material": "3313", "thickness": 3.913, "permittivity": 4.1, "zIndex": 1001}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",15]', 14, {"material": "CU", "thickness": 0.6, "zIndex": 1002}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",362]', 15, {"material": "FR4", "thickness": 21.65, "permittivity": 4.5, "zIndex": 1003}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",16]', 16, {"material": "CU", "thickness": 0.6, "zIndex": 1004}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",363]', 17, {"material": "2116", "thickness": 4.28, "permittivity": 4.2, "zIndex": 1005}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",17]', 18, {"material": "CU", "thickness": 0.6, "zIndex": 1006}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",364]', 19, {"material": "FR4", "thickness": 21.65, "permittivity": 4.5, "zIndex": 1007}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",18]', 20, {"material": "CU", "thickness": 0.6, "zIndex": 1008}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",365]', 21, {"material": "3313", "thickness": 3.913, "permittivity": 4.1, "zIndex": 1009}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",2]', 22, {"material": "CU", "thickness": 1.378, "zIndex": 9000}),
        # GND pour ONLY on L15 (L18 is empty!)
        _rec("POUR", "p_l15", 23, {"netName": "GND", "layerId": 15, "name": "GND", "order": 0, "path": [[0, 0, "L", 1000, 0, 1000, 1000, 0, 1000, 0, 0]]}),
        _rec("POURED", '["POURED","p_l15"]', 24, {"targetId": "p_l15", "pourFill": [{"fill": True, "path": [[0, 0, "L", 1000, 0, 1000, 1000, 0, 1000, 0, 0]]}]}),
        # USB routed on Bottom L2 -> adjacent L18 has 0% GND, true H to L15 is ~51.5 mil (1.308 mm)!
        _rec("LINE", "dp_b", 25, {"netName": "USB_DP", "layerId": 2, "startX": 100, "startY": 500, "endX": 600, "endY": 500, "width": 10.0}),
        _rec("LINE", "dm_b", 26, {"netName": "USB_DM", "layerId": 2, "startX": 100, "startY": 478, "endX": 600, "endY": 478, "width": 10.0}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    diag = analyze_diff_pair(doc, pos_net="USB_DP", neg_net="USB_DM")
    assert diag.split_count == 2
    # With true 1.308mm H to L15 instead of 0.0994mm L1-L15 H, 10mil trace Zdiff is > 140 Ω (not 78 Ω!)
    assert diag.z_diff_ohm > 140.0
    assert any("L18" in d.message for d in diag.defects)


def test_preflight_catches_unrouted_net_usb_swap_uart_clash_and_module_keepout(tmp_path: Path) -> None:
    p = tmp_path / "preflight_hazards.epcb2"
    recs = [
        # Embedded SYMBOL for MCU (6 pins: VDD, GND, EN, TXD, UD+, UD-)
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_mcu","client":"test"}|',
        _rec("ATTR", "a1", 1, {"parentId": "pin1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "pin1", "key": "Pin Name", "value": "VDD"}),
        _rec("ATTR", "a3", 3, {"parentId": "pin1", "key": "Pin Type", "value": "Power"}),
        _rec("ATTR", "a4", 4, {"parentId": "pin2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a5", 5, {"parentId": "pin2", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "a6", 6, {"parentId": "pin3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "a7", 7, {"parentId": "pin3", "key": "Pin Name", "value": "EN"}),
        _rec("ATTR", "a8", 8, {"parentId": "pin4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "a9", 9, {"parentId": "pin4", "key": "Pin Name", "value": "TXD"}),
        _rec("ATTR", "a10", 10, {"parentId": "pin5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "a11", 11, {"parentId": "pin5", "key": "Pin Name", "value": "UD+"}),
        _rec("ATTR", "a12", 12, {"parentId": "pin6", "key": "Pin Number", "value": "6"}),
        _rec("ATTR", "a13", 13, {"parentId": "pin6", "key": "Pin Name", "value": "UD-"}),
        # Embedded DEVICE linking sym_mcu
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_mcu","client":"test"}|',
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1", "attributes": {"Symbol": "sym_mcu"}}),
        # Embedded SYMBOL & DEVICE for USB-UART bridge (6 pins, also has TXD & D-/D+ & CC1)
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_usb","client":"test"}|',
        _rec("ATTR", "b1", 1, {"parentId": "up1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "b2", 2, {"parentId": "up1", "key": "Pin Name", "value": "DP1"}),
        _rec("ATTR", "b3", 3, {"parentId": "up2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "b4", 4, {"parentId": "up2", "key": "Pin Name", "value": "DN1"}),
        _rec("ATTR", "b5", 5, {"parentId": "up3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "b6", 6, {"parentId": "up3", "key": "Pin Name", "value": "CC1"}),
        _rec("ATTR", "b7", 7, {"parentId": "up4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "b8", 8, {"parentId": "up4", "key": "Pin Name", "value": "TXD"}),
        _rec("ATTR", "b9", 9, {"parentId": "up5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "b10", 10, {"parentId": "up5", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "b11", 11, {"parentId": "up6", "key": "Pin Number", "value": "6"}),
        _rec("ATTR", "b12", 12, {"parentId": "up6", "key": "Pin Name", "value": "VCC"}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_usb","client":"test"}|',
        _rec("META", "META", 1, {"title": "TYPE-C-CH340", "attributes": {"Symbol": "sym_usb"}}),
        # PCB block
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb-pf","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("COMPONENT", "c_u1", 3, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {}}),
        _rec("ATTR", "ca1", 4, {"parentId": "c_u1", "key": "Designator", "value": "U1"}),
        _rec("ATTR", "ca2", 5, {"parentId": "c_u1", "key": "Device", "value": "dev_mcu"}),
        _rec("COMPONENT", "c_u2", 6, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {}}),
        _rec("ATTR", "cb1", 7, {"parentId": "c_u2", "key": "Designator", "value": "U2"}),
        _rec("ATTR", "cb2", 8, {"parentId": "c_u2", "key": "Device", "value": "dev_usb"}),
        # Fatal mistakes:
        # 1) U1 EN floating ("")
        # 2) U1 UD+ wired to NET_SWAPPED, and U2 DN1 ALSO wired to NET_SWAPPED (USB polarity swap!)
        # 3) U1 TXD and U2 TXD both wired to UART_SAME (TX-to-TX collision!)
        # 4) U2 CC1 floating ("")
        # 5) Two pads on NET_BROKEN with zero connecting trace (UNROUTED_NET!)
        # 6) GND pour directly invading U1 ESP32-S3-WROOM-1 PCB antenna zone (y = 855..1120)!
        _rec("PAD_NET", '["PAD_NET","c_u1","1","p1"]', 10, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","2","p2"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","3","p3"]', 12, {"padNet": ""}),
        _rec("PAD_NET", '["PAD_NET","c_u1","4","p4"]', 13, {"padNet": "UART_SAME"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","p5"]', 14, {"padNet": "NET_SWAPPED"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","6","p6"]', 15, {"padNet": "NET_BROKEN"}),
        _rec("PAD_NET", '["PAD_NET","c_u2","1","q1"]', 16, {"padNet": "NET_BROKEN"}),
        _rec("PAD_NET", '["PAD_NET","c_u2","2","q2"]', 17, {"padNet": "NET_SWAPPED"}),
        _rec("PAD_NET", '["PAD_NET","c_u2","3","q3"]', 18, {"padNet": ""}),
        _rec("PAD_NET", '["PAD_NET","c_u2","4","q4"]', 19, {"padNet": "UART_SAME"}),
        _rec("PAD_NET", '["PAD_NET","c_u2","5","q5"]', 20, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u2","6","q6"]', 21, {"padNet": "5V"}),
        _rec("PAD", "pad_brk_1", 22, {"netName": "NET_BROKEN", "layerId": 1, "num": "6", "centerX": 480, "centerY": 500, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 16, "height": 16}}),
        _rec("PAD", "pad_brk_2", 23, {"netName": "NET_BROKEN", "layerId": 1, "num": "1", "centerX": 120, "centerY": 500, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 16, "height": 16}}),
        _rec("POUR", "p_top_gnd", 24, {"netName": "GND", "layerId": 1, "name": "TOP_GND", "order": 0, "path": [[0, 0, "L", 1200, 0, 1200, 1200, 0, 1200, 0, 0]]}),
        _rec("POURED", '["POURED","p_top_gnd"]', 25, {"targetId": "p_top_gnd", "pourFill": [{"fill": True, "path": [[0, 0, "L", 1200, 0, 1200, 1200, 0, 1200, 0, 0]]}]}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    rep = run_preflight_audit(doc)
    codes = {f.code for f in rep.findings}
    assert rep.bringup_ready is False
    assert "UNROUTED_NET" in codes
    assert "ENABLE_OR_RESET_FLOATING" in codes
    assert "USB_DP_DM_POLARITY_SWAP" in codes
    assert "UART_TX_TO_TX_COLLISION" in codes
    assert "TYPEC_CC_FLOATING" in codes
    assert "MODULE_ANTENNA_KEEPOUT_VIOLATION" in codes


def test_rf_chain_distinguishes_low_freq_opamp_from_rf_transceiver(tmp_path: Path) -> None:
    p = tmp_path / "lf_vs_rf.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"lf-rf","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "sma1", 2, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KWE"}}),
        _rec("COMPONENT", "opamp", 3, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "TL972IDR"}}),
        _rec("COMPONENT", "sma2", 4, {"layerId": 1, "x": 100, "y": 400, "angle": 0, "attrs": {"Designator": "J2", "DeviceName": "SMA-KWE"}}),
        _rec("COMPONENT", "mixer", 5, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "ADE-25MH+"}}),
        _rec("PAD_NET", '["PAD_NET","sma1","1","p1"]', 6, {"padNet": "DAC_OUT"}),
        _rec("PAD_NET", '["PAD_NET","opamp","1","p1"]', 7, {"padNet": "DAC_OUT"}),
        _rec("PAD_NET", '["PAD_NET","opamp","2","p2"]', 8, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","opamp","3","p3"]', 9, {"padNet": "INP"}),
        _rec("PAD_NET", '["PAD_NET","opamp","4","p4"]', 10, {"padNet": "VCC"}),
        _rec("PAD_NET", '["PAD_NET","sma2","1","p1"]', 11, {"padNet": "RF_PORT"}),
        _rec("PAD_NET", '["PAD_NET","mixer","1","p1"]', 12, {"padNet": "RF_PORT"}),
        _rec("PAD_NET", '["PAD_NET","mixer","2","p2"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","mixer","3","p3"]', 14, {"padNet": "LO_PORT"}),
        _rec("PAD_NET", '["PAD_NET","mixer","4","p4"]', 15, {"padNet": "IF_PORT"}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    res = discover_rf_chains(doc)
    by_anchor = {c["anchor_component"]["designator"]: c["chain_category"] for c in res["chains"]}
    assert by_anchor["J1"] == "low_freq_analog"
    assert by_anchor["J2"] == "rf_high_freq"
