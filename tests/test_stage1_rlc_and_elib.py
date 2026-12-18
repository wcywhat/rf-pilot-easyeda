"""Stage 1 tests: external .elib2/.esch2 loading, R/L/C physics sign-off, ABCD solver, circuit digest, and chamfer/ARC fixer."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.rlc_audit import (
    MatchingElement,
    classify_component_role,
    evaluate_rf_matching_abcd,
    parse_capacitance_farad,
    parse_inductance_henry,
    parse_resistance_ohm,
)
from rf_pilot.mcp_server import extract_circuit_digest_json, mcp


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def test_external_elib2_and_esch2_companion_loading_and_role_classification(tmp_path: Path) -> None:
    """Verify multi-file .eprj3 project loads pads from library/*.elib2, values/pins from sch/*.esch2, and handles U5=SMA / P1=DAC."""
    proj_dir = tmp_path / "demo_proj"
    (proj_dir / "library").mkdir(parents=True)
    (proj_dir / "sch").mkdir(parents=True)
    (proj_dir / "pcb").mkdir(parents=True)
    (proj_dir / "demo.eprj3").write_text("{}", encoding="utf-8")

    # External FOOTPRINT + DEVICE in library/project.elib2
    elib_lines = [
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_2p","client":"t"}|',
        _rec("META", "META", 1, {"title": "R0603"}),
        _rec("PAD", "pe1", 2, {"layerId": 1, "num": "1", "centerX": -30.0, "centerY": 0.0, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "pe2", 3, {"layerId": 1, "num": "2", "centerX": 30.0, "centerY": 0.0, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_sma","client":"t"}|',
        _rec("META", "META", 1, {"title": "SMA-KWE", "tags": ["连接器", "射频同轴连接器"], "attributes": {"Footprint": "fp_2p"}}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_dac","client":"t"}|',
        _rec("META", "META", 1, {"title": "MCP4921", "tags": ["ADC/DAC/数据转换", "数模转换芯片DAC"], "attributes": {"Footprint": "fp_2p", "Symbol": "sym_dac"}}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_r","client":"t"}|',
        _rec("META", "META", 1, {"title": "RES_0603", "tags": ["电阻", "贴片电阻"], "attributes": {"Footprint": "fp_2p"}}),
    ]
    (proj_dir / "library" / "project.elib2").write_text("\n".join(elib_lines) + "\n", encoding="utf-8")

    # External SYMBOL + SCH_PAGE Value override in sch/P1.esch2
    esch_lines = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_dac","client":"t"}|',
        _rec("ATTR", "sa1", 1, {"parentId": "pin1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "sa2", 2, {"parentId": "pin1", "key": "Pin Name", "value": "VDD"}),
        _rec("ATTR", "sa3", 3, {"parentId": "pin1", "key": "Pin Type", "value": "Power"}),
        '{"type":"DOCHEAD"}||{"docType":"SCH_PAGE","uuid":"sch1","client":"t"}|',
        _rec("ATTR", "ca1", 10, {"parentId": "sc_r1", "key": "Unique ID", "value": "gge_r1"}),
        _rec("ATTR", "ca2", 11, {"parentId": "sc_r1", "key": "Designator", "value": "R1"}),
        _rec("ATTR", "ca3", 12, {"parentId": "sc_r1", "key": "Value", "value": "4K7"}),
    ]
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(esch_lines) + "\n", encoding="utf-8")

    # Standalone PCB1.epcb2 containing ONLY PCB records (0 embedded FOOTPRINT/SYMBOL blocks!)
    pcb_lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb1","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_u5", 2, {"layerId": 1, "x": 100, "y": 200, "angle": 0, "attrs": {"Designator": "U5", "Device": "dev_sma"}}),
        _rec("COMPONENT", "c_p1", 3, {"layerId": 1, "x": 400, "y": 200, "angle": 0, "attrs": {"Designator": "P1", "Device": "dev_dac"}}),
        _rec("COMPONENT", "c_r1", 4, {"layerId": 1, "x": 250, "y": 200, "angle": 0, "attrs": {"Designator": "R1", "Unique ID": "gge_r1", "Device": "dev_r"}}),
        _rec("PAD_NET", '["PAD_NET","c_p1","1","pe1"]', 5, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_r1","1","pe1"]', 6, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_r1","2","pe2"]', 7, {"padNet": "SDA"}),
    ]
    pcb_file = proj_dir / "pcb" / "PCB1.epcb2"
    pcb_file.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")

    doc = parse_epcb2(pcb_file)
    # All 3 components * 2 pads = 6 pads expanded from external library/project.elib2!
    assert len(doc.pads) == 6
    assert doc.component_pin_meta["c_p1"]["1"]["name"] == "VDD"
    assert parse_resistance_ohm(doc.components["c_r1"]) == 4700.0
    assert classify_component_role(doc, "c_u5") == "connector"  # SMA named U5 -> connector!
    assert classify_component_role(doc, "c_p1") == "ic"  # MCP4921 DAC named P1 -> ic!

    # Also verify MCP exposes extract_circuit_digest (12 tools total)
    assert "extract_circuit_digest" in set(mcp._tool_manager._tools.keys())
    digest = extract_circuit_digest_json(str(proj_dir))
    assert digest["board_overview"]["total_expanded_pads"] == 6
    assert any(p["designator"] == "R1" and p["value"] == "4.7kΩ" for p in digest["passives_bom"])


def test_abcd_rf_matching_solver_and_rf_rlc_unit_typo_vs_biastee_choke(tmp_path: Path) -> None:
    """Verify 50Ω -6dB pi attenuator ABCD matrix math, nH->uH RF typo catch, and Bias-Tee choke immunity."""
    # Textbook 50Ω -6dB pi attenuator: shunt 150Ω, series 37.5Ω, shunt 150Ω -> Z_in = 50Ω, S21 ≈ -6.02 dB
    att_res = evaluate_rf_matching_abcd(
        [
            MatchingElement("shunt", "R", 150.0, "R1"),
            MatchingElement("series", "R", 37.5, "R2"),
            MatchingElement("shunt", "R", 150.0, "R3"),
        ],
        freq_ghz=2.45,
        z_load_ohm=50.0,
        z_source_ohm=50.0,
    )
    assert abs(att_res.z_in_real_ohm - 50.0) < 0.2
    assert att_res.s11_db < -35.0
    assert abs(att_res.s21_db - (-6.02)) < 0.15

    # Build RF PCB with:
    # 1) Series 3.3uH typo inductor L_BAD between RF_IN and RF_ANT (MUST catch RF_INDUCTOR_UNIT_TYPO_UH!)
    # 2) Bias-Tee RF choke L_CHOKE (1uH) between RF_ANT and 3V3 power rail (MUST NOT false-alarm!)
    p = tmp_path / "rf_rlc.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"rf-rlc","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_lbad", 2, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "L1", "Value": "3.3uH"}}),
        _rec("COMPONENT", "c_lchk", 3, {"layerId": 1, "x": 450, "y": 400, "angle": 0, "attrs": {"Designator": "L2", "Value": "1uH"}}),
        _rec("COMPONENT", "c_cblk", 4, {"layerId": 1, "x": 200, "y": 300, "angle": 0, "attrs": {"Designator": "C1", "Value": "0.1pF"}}),
        _rec("PAD_NET", '["PAD_NET","c_cblk","1","p1"]', 5, {"padNet": "RF_SRC"}),
        _rec("PAD_NET", '["PAD_NET","c_cblk","2","p2"]', 6, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","c_lbad","1","p1"]', 7, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","c_lbad","2","p2"]', 8, {"padNet": "RF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_lchk","1","p1"]', 9, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","c_lchk","2","p2"]', 10, {"padNet": "3V3"}),
        _rec("LINE", "rf1", 11, {"netName": "RF_ANT", "layerId": 1, "startX": 200, "startY": 300, "endX": 600, "endY": 300, "width": 12.54}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    assert abs(parse_inductance_henry(doc.components["c_lbad"]) - 3.3e-6) < 1e-12
    assert abs(parse_capacitance_farad(doc.components["c_cblk"]) - 0.1e-12) < 1e-18

    diag = analyze_rf_pcb(doc, net_name="RF_ANT", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    rf_codes = {d.code for d in diag.defects}
    assert "RF_INDUCTOR_UNIT_TYPO_UH" in rf_codes
    assert "RF_SERIES_CAP_REACTANCE_TOO_HIGH" in rf_codes
    # Verify L2 Bias-Tee choke to 3V3 was NOT flagged as an RF inductor typo
    flagged_l2 = [d for d in diag.defects if d.code == "RF_INDUCTOR_UNIT_TYPO_UH" and "L2" in d.message]
    assert not flagged_l2

    # 3) Verify non-commutative 2-port ABCD topological ordering (IC -> L_SER -> C_SHUNT -> SMA)
    # even when C_SHUNT appears BEFORE L_SER in the PCB component table!
    from rf_pilot.engine.rlc_audit import audit_rf_net_rlc

    p_topo = tmp_path / "rf_topo_order.epcb2"
    recs_topo = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"rf-topo","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        # C_SHUNT placed FIRST in file, sitting on load port RF_ANT
        _rec("COMPONENT", "c_sh", 2, {"layerId": 1, "x": 650, "y": 300, "angle": 0, "attrs": {"Designator": "C9", "Value": "1.5pF"}}),
        # L_SER placed SECOND in file, bridging RF_IC -> RF_ANT
        _rec("COMPONENT", "l_sr", 3, {"layerId": 1, "x": 400, "y": 300, "angle": 0, "attrs": {"Designator": "L9", "Value": "3.3nH"}}),
        _rec("COMPONENT", "u_rf", 4, {"layerId": 1, "x": 150, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceTitle": "SX1262"}}),
        _rec("COMPONENT", "j_ant", 5, {"layerId": 1, "x": 850, "y": 300, "angle": 0, "attrs": {"Designator": "J1", "DeviceTitle": "SMA-KE"}}),
        _rec("PAD_NET", '["PAD_NET","u_rf","1","p1"]', 6, {"padNet": "RF_IC"}),
        _rec("PAD_NET", '["PAD_NET","l_sr","1","p1"]', 7, {"padNet": "RF_IC"}),
        _rec("PAD_NET", '["PAD_NET","l_sr","2","p2"]', 8, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","c_sh","1","p1"]', 9, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","c_sh","2","p2"]', 10, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","j_ant","1","p1"]', 11, {"padNet": "RF_ANT"}),
    ]
    p_topo.write_text("\n".join(recs_topo) + "\n", encoding="utf-8")
    _, abcd_topo = audit_rf_net_rlc(parse_epcb2(p_topo), {"RF_IC", "RF_ANT"}, freq_ghz=2.45)
    assert [e["designator"] for e in abcd_topo["elements"]] == ["L9", "C9"]


def test_power_clock_reset_interface_and_led_rlc_value_checks(tmp_path: Path) -> None:
    """Verify deterministic detection of wrong R/L/C values across power, FB divider, crystal, EN RC, Type-C CC, I2C, and LED."""
    p = tmp_path / "rlc_hazards.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_mcu","client":"t"}|',
        _rec("ATTR", "a1", 1, {"parentId": "p1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "p1", "key": "Pin Name", "value": "VDD"}),
        _rec("ATTR", "a3", 3, {"parentId": "p2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a4", 4, {"parentId": "p2", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "a5", 5, {"parentId": "p3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "a6", 6, {"parentId": "p3", "key": "Pin Name", "value": "EN"}),
        _rec("ATTR", "a7", 7, {"parentId": "p4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "a8", 8, {"parentId": "p4", "key": "Pin Name", "value": "SDA"}),
        _rec("ATTR", "a9", 9, {"parentId": "p5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "a10", 10, {"parentId": "p5", "key": "Pin Name", "value": "XTAL1"}),
        _rec("ATTR", "a11", 11, {"parentId": "p6", "key": "Pin Number", "value": "6"}),
        _rec("ATTR", "a12", 12, {"parentId": "p6", "key": "Pin Name", "value": "IO1"}),
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_buck","client":"t"}|',
        _rec("ATTR", "b1", 1, {"parentId": "bp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "b2", 2, {"parentId": "bp1", "key": "Pin Name", "value": "VIN"}),
        _rec("ATTR", "b3", 3, {"parentId": "bp2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "b4", 4, {"parentId": "bp2", "key": "Pin Name", "value": "SW"}),
        _rec("ATTR", "b5", 5, {"parentId": "bp3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "b6", 6, {"parentId": "bp3", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "b7", 7, {"parentId": "bp4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "b8", 8, {"parentId": "bp4", "key": "Pin Name", "value": "FB"}),
        _rec("ATTR", "b9", 9, {"parentId": "bp5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "b10", 10, {"parentId": "bp5", "key": "Pin Name", "value": "EN"}),
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_usb","client":"t"}|',
        _rec("ATTR", "u1", 1, {"parentId": "up1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "u2", 2, {"parentId": "up1", "key": "Pin Name", "value": "CC1"}),
        _rec("ATTR", "u3", 3, {"parentId": "up2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "u4", 4, {"parentId": "up2", "key": "Pin Name", "value": "VBUS"}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb-rlc","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_mcu", 2, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3", "Symbol": "sym_mcu"}}),
        _rec("COMPONENT", "c_bck", 3, {"layerId": 1, "x": 200, "y": 500, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "TPS54302", "Symbol": "sym_buck"}}),
        _rec("COMPONENT", "c_ldo", 4, {"layerId": 1, "x": 350, "y": 500, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "AMS1117-3.3"}}),
        _rec("COMPONENT", "c_usb", 5, {"layerId": 1, "x": 50, "y": 500, "angle": 0, "attrs": {"Designator": "USB1", "DeviceName": "TYPE-C", "Symbol": "sym_usb"}}),
        _rec("COMPONENT", "c_xtl", 6, {"layerId": 1, "x": 600, "y": 400, "angle": 0, "attrs": {"Designator": "Y1", "DeviceName": "40MHz_XTAL"}}),
        _rec("COMPONENT", "c_led", 7, {"layerId": 1, "x": 700, "y": 500, "angle": 0, "attrs": {"Designator": "LED1", "DeviceName": "LED_0603"}}),
        # Faulty passives:
        # R_PWR: 10kΩ in series between VBUS_IN and 5V!
        _rec("COMPONENT", "r_pwr", 8, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "R1", "Value": "10kΩ"}}),
        # L_BCK: 4.7nH (nH instead of uH!) on Buck converter
        _rec("COMPONENT", "l_bck", 9, {"layerId": 1, "x": 250, "y": 500, "angle": 0, "attrs": {"Designator": "L1", "Value": "4.7nH"}}),
        # R_TOP=10kΩ (to 5V), R_BOT=68kΩ (to GND) on FB -> inverted divider (Vout ~ 0.69V instead of 5V!)
        _rec("COMPONENT", "r_top", 10, {"layerId": 1, "x": 210, "y": 450, "angle": 0, "attrs": {"Designator": "R2", "Value": "10kΩ"}}),
        _rec("COMPONENT", "r_bot", 11, {"layerId": 1, "x": 210, "y": 420, "angle": 0, "attrs": {"Designator": "R3", "Value": "68kΩ"}}),
        # C_LDO: only 100nF on AMS1117 3V3_LDO output (missing >= 1uF bulk!) & C_MCU: only 22pF on 3V3_MCU!
        _rec("COMPONENT", "c_ldoc", 12, {"layerId": 1, "x": 380, "y": 500, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF"}}),
        _rec("COMPONENT", "c_mcuc", 13, {"layerId": 1, "x": 520, "y": 500, "angle": 0, "attrs": {"Designator": "C2", "Value": "22pF"}}),
        # C_XTAL: 100nF on passive crystal Y1!
        _rec("COMPONENT", "c_xtlc", 14, {"layerId": 1, "x": 620, "y": 400, "angle": 0, "attrs": {"Designator": "C3", "Value": "100nF"}}),
        # R_EN=1kΩ + C_EN=22pF on ESP32 EN -> tau = 0.022 us!
        _rec("COMPONENT", "r_en", 15, {"layerId": 1, "x": 480, "y": 540, "angle": 0, "attrs": {"Designator": "R4", "Value": "1kΩ"}}),
        _rec("COMPONENT", "c_en", 16, {"layerId": 1, "x": 480, "y": 560, "angle": 0, "attrs": {"Designator": "C4", "Value": "22pF"}}),
        # R_CC: 100kΩ on Type-C CC1 (instead of 5.1kΩ)!
        _rec("COMPONENT", "r_cc", 17, {"layerId": 1, "x": 60, "y": 460, "angle": 0, "attrs": {"Designator": "R5", "Value": "100kΩ"}}),
        # R_I2C: 100Ω pull-up on SDA!
        _rec("COMPONENT", "r_i2c", 18, {"layerId": 1, "x": 540, "y": 540, "angle": 0, "attrs": {"Designator": "R6", "Value": "100Ω"}}),
        # R_LED: 10Ω current-limiting resistor on LED1 to 5V!
        _rec("COMPONENT", "r_led", 19, {"layerId": 1, "x": 680, "y": 500, "angle": 0, "attrs": {"Designator": "R7", "Value": "10Ω"}}),
        # Wiring via PAD_NET
        _rec("PAD_NET", '["PAD_NET","c_usb","1","p1"]', 30, {"padNet": "CC1_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_usb","2","p2"]', 31, {"padNet": "VBUS_IN"}),
        _rec("PAD_NET", '["PAD_NET","r_cc","1","p1"]', 32, {"padNet": "CC1_NET"}),
        _rec("PAD_NET", '["PAD_NET","r_cc","2","p2"]', 33, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_pwr","1","p1"]', 34, {"padNet": "VBUS_IN"}),
        _rec("PAD_NET", '["PAD_NET","r_pwr","2","p2"]', 35, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c_bck","1","p1"]', 36, {"padNet": "12V_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_bck","2","p2"]', 37, {"padNet": "SW_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_bck","3","p3"]', 38, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_bck","4","p4"]', 39, {"padNet": "FB_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_bck","5","p5"]', 40, {"padNet": "12V_IN"}),
        _rec("PAD_NET", '["PAD_NET","l_bck","1","p1"]', 41, {"padNet": "SW_NET"}),
        _rec("PAD_NET", '["PAD_NET","l_bck","2","p2"]', 42, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","r_top","1","p1"]', 43, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","r_top","2","p2"]', 44, {"padNet": "FB_NET"}),
        _rec("PAD_NET", '["PAD_NET","r_bot","1","p1"]', 45, {"padNet": "FB_NET"}),
        _rec("PAD_NET", '["PAD_NET","r_bot","2","p2"]', 46, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","1","p1"]', 47, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","2","p2"]', 48, {"padNet": "3V3_LDO"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","3","p3"]', 49, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c_ldoc","1","p1"]', 50, {"padNet": "3V3_LDO"}),
        _rec("PAD_NET", '["PAD_NET","c_ldoc","2","p2"]', 51, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","1","p1"]', 52, {"padNet": "3V3_MCU"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","2","p2"]', 53, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","3","p3"]', 54, {"padNet": "EN_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","4","p4"]', 55, {"padNet": "SDA"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","5","p5"]', 56, {"padNet": "XTAL_P"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","6","p6"]', 57, {"padNet": "IO1"}),
        _rec("PAD_NET", '["PAD_NET","c_mcuc","1","p1"]', 58, {"padNet": "3V3_MCU"}),
        _rec("PAD_NET", '["PAD_NET","c_mcuc","2","p2"]', 59, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_xtl","1","p1"]', 60, {"padNet": "XTAL_P"}),
        _rec("PAD_NET", '["PAD_NET","c_xtl","2","p2"]', 61, {"padNet": "XTAL_N"}),
        _rec("PAD_NET", '["PAD_NET","c_xtlc","1","p1"]', 62, {"padNet": "XTAL_P"}),
        _rec("PAD_NET", '["PAD_NET","c_xtlc","2","p2"]', 63, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_en","1","p1"]', 64, {"padNet": "3V3_MCU"}),
        _rec("PAD_NET", '["PAD_NET","r_en","2","p2"]', 65, {"padNet": "EN_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_en","1","p1"]', 66, {"padNet": "EN_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_en","2","p2"]', 67, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_i2c","1","p1"]', 68, {"padNet": "3V3_MCU"}),
        _rec("PAD_NET", '["PAD_NET","r_i2c","2","p2"]', 69, {"padNet": "SDA"}),
        _rec("PAD_NET", '["PAD_NET","r_led","1","p1"]', 70, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","r_led","2","p2"]', 71, {"padNet": "LED_MID"}),
        _rec("PAD_NET", '["PAD_NET","c_led","1","p1"]', 72, {"padNet": "LED_MID"}),
        _rec("PAD_NET", '["PAD_NET","c_led","2","p2"]', 73, {"padNet": "GND"}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    rep = run_preflight_audit(doc)
    codes = {f.code for f in rep.findings}

    assert "POWER_SERIES_HIGH_RESISTANCE" in codes
    assert "DCDC_INDUCTOR_VALUE_TOO_SMALL" in codes
    assert "REGULATOR_FB_DIVIDER_MISMATCH" in codes
    assert "LDO_OUTPUT_BULK_CAP_MISSING" in codes
    assert "DECOUPLING_CAP_VALUE_TOO_SMALL" in codes
    assert "CRYSTAL_LOAD_CAP_WRONG_VALUE" in codes
    assert "RESET_RC_TIME_CONSTANT_TOO_SHORT" in codes
    assert "TYPEC_CC_WRONG_RESISTOR_VALUE" in codes
    assert "I2C_PULLUP_WRONG_VALUE" in codes
    assert "LED_CURRENT_TOO_HIGH" in codes


def test_fixer_chamfer_inner_obstacle_guard_and_all_arc_rf_stitching(tmp_path: Path) -> None:
    """Verify inner-corner obstacle prevents DRC-violating 45° chamfer AND pure-ARC RF net gets stitched along both flanks."""
    # 1) 90-degree corner at (500, 300) with a foreign SPI via tucked tightly inside the corner at (484, 316)!
    p_corner = tmp_path / "blocked_corner.epcb2"
    recs_c = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"blk-c","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "SIGNAL", "layerName": "L2", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bot", "use": True}),
        _rec("POUR", "pl2", 4, {"netName": "GND", "layerId": 15, "name": "GND", "order": 0, "path": [[0, 0, "L", 1000, 0, 1000, 800, 0, 800, 0, 0]]}),
        _rec("POURED", '["POURED","pl2"]', 5, {"targetId": "pl2", "pourFill": [{"fill": True, "path": [[0, 0, "L", 1000, 0, 1000, 800, 0, 800, 0, 0]]}]}),
        _rec("LINE", "rf_a", 6, {"netName": "RF_ANT", "layerId": 1, "startX": 200, "startY": 300, "endX": 500, "endY": 300, "width": 12.54}),
        _rec("LINE", "rf_b", 7, {"netName": "RF_ANT", "layerId": 1, "startX": 500, "startY": 300, "endX": 500, "endY": 600, "width": 12.54}),
        # Foreign via tucked tightly inside the inner 90° elbow at (486, 314) dia=20 (r=10):
        # Blocks even the smallest 0.45x chamfer diagonal while clearing the straight orthogonal segments by <0.5 mil margin or test progressive shrink + skip!
        _rec("VIA", "v_obs_shrink", 8, {"netName": "SPI_CLK", "centerX": 478, "centerY": 322, "holeDiameter": 10.0, "viaDiameter": 20.0, "viaType": "NORMAL"}),
    ]
    p_corner.write_text("\n".join(recs_c) + "\n", encoding="utf-8")
    fix_c = apply_rf_optimization(
        parse_epcb2(p_corner),
        output_project_dir=tmp_path / "corner_out",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
        min_clearance_mil=6.0,
    )
    assert fix_c.offline_drc.passed is True
    # Full 18-mil chamfer would collide (2.1 mil < 6.0 mil), so progressive guard automatically shrank chamfer < 18 mil!
    chamfer_act = next(a for a in fix_c.actions if a.action == "CHAMFER_CORNER_45")
    assert chamfer_act.metrics["chamfer_mil"] < 15.0

    # And when an obstacle blocks even 0.45x chamfer (e.g. via at (483, 317) dia=12, r=6 -> straight clearance 17-6-6.27=4.73 >= 4.5, 8.1-mil diag clearance 13.7-6-6.27=1.4 < 5.0), it emits SKIP_CHAMFER_OBSTACLE!
    p_skip = tmp_path / "skip_corner.epcb2"
    recs_skip = list(recs_c[:-1]) + [
        _rec("VIA", "v_obs_block", 8, {"netName": "SPI_CLK", "centerX": 486, "centerY": 314, "holeDiameter": 3.0, "viaDiameter": 4.0, "viaType": "NORMAL"}),
    ]
    p_skip.write_text("\n".join(recs_skip) + "\n", encoding="utf-8")
    fix_skip = apply_rf_optimization(
        parse_epcb2(p_skip),
        output_project_dir=tmp_path / "skip_out",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
        min_clearance_mil=6.0,
    )
    assert fix_skip.offline_drc.passed is True
    assert any(a.action == "SKIP_CHAMFER_OBSTACLE" for a in fix_skip.actions)

    # 2) Pure curved ARC RF net (0 straight LINEs!) -> width tuned to 12.54 mil AND stitched to >= 90% coverage!
    p_arc = tmp_path / "pure_arc_rf.epcb2"
    recs_a = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"arc-rf","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "SIGNAL", "layerName": "L2", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bot", "use": True}),
        _rec("POUR", "pl2", 4, {"netName": "GND", "layerId": 15, "name": "GND", "order": 0, "path": [[0, 0, "L", 1000, 0, 1000, 800, 0, 800, 0, 0]]}),
        _rec("POURED", '["POURED","pl2"]', 5, {"targetId": "pl2", "pourFill": [{"fill": True, "path": [[0, 0, "L", 1000, 0, 1000, 800, 0, 800, 0, 0]]}]}),
        _rec("ARC", "rf_arc_only", 6, {"netName": "RF_ANT", "layerId": 1, "startX": 200, "startY": 200, "endX": 600, "endY": 600, "angle": 90.0, "width": 6.0, "arcType": "DOT", "locked": False}),
    ]
    p_arc.write_text("\n".join(recs_a) + "\n", encoding="utf-8")
    fix_a = apply_rf_optimization(
        parse_epcb2(p_arc),
        output_project_dir=tmp_path / "arc_out",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert fix_a.before.stitching_coverage_pct == 0.0
    assert fix_a.after.stitching_coverage_pct >= 90.0
    assert len(fix_a.added_via_coords) >= 6
    assert fix_a.offline_drc.passed is True


def test_extract_circuit_digest_and_clean_rlc_zero_false_positives(tmp_path: Path) -> None:
    """Verify MCP tool #12 `extract_circuit_digest` distills clean BOM/wiring AND clean R/L/C board raises 0 false alarms."""
    from rf_pilot.mcp_server import extract_circuit_digest_json, mcp

    tool_names = set(mcp._tool_manager._tools.keys())
    assert "extract_circuit_digest" in tool_names
    assert len(tool_names) >= 12

    p = tmp_path / "clean_rlc_board.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_mcu","client":"t"}|',
        _rec("ATTR", "a1", 1, {"parentId": "p1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "p1", "key": "Pin Name", "value": "VDD"}),
        _rec("ATTR", "a3", 3, {"parentId": "p2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a4", 4, {"parentId": "p2", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "a5", 5, {"parentId": "p3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "a6", 6, {"parentId": "p3", "key": "Pin Name", "value": "EN"}),
        _rec("ATTR", "a7", 7, {"parentId": "p4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "a8", 8, {"parentId": "p4", "key": "Pin Name", "value": "SDA"}),
        _rec("ATTR", "a9", 9, {"parentId": "p5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "a10", 10, {"parentId": "p5", "key": "Pin Name", "value": "XTAL1"}),
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_usb","client":"t"}|',
        _rec("ATTR", "u1", 1, {"parentId": "up1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "u2", 2, {"parentId": "up1", "key": "Pin Name", "value": "CC1"}),
        _rec("ATTR", "u3", 3, {"parentId": "up2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "u4", 4, {"parentId": "up2", "key": "Pin Name", "value": "VBUS"}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"clean-rlc","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_mcu", 2, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U1", "DeviceTitle": "ESP32-S3", "Symbol": "sym_mcu"}}),
        _rec("COMPONENT", "c_ldo", 3, {"layerId": 1, "x": 250, "y": 500, "angle": 0, "attrs": {"Designator": "U2", "DeviceTitle": "AMS1117-3.3"}}),
        _rec("COMPONENT", "c_usb", 4, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "USB1", "DeviceTitle": "TYPE-C-16P", "Symbol": "sym_usb"}}),
        _rec("COMPONENT", "c_dec", 5, {"layerId": 1, "x": 490, "y": 520, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF"}}),
        _rec("COMPONENT", "c_blk", 6, {"layerId": 1, "x": 280, "y": 520, "angle": 0, "attrs": {"Designator": "C2", "Value": "10uF"}}),
        _rec("COMPONENT", "c_xtl", 7, {"layerId": 1, "x": 560, "y": 460, "angle": 0, "attrs": {"Designator": "Y1", "DeviceTitle": "40MHz"}}),
        _rec("COMPONENT", "c_xcp", 8, {"layerId": 1, "x": 570, "y": 440, "angle": 0, "attrs": {"Designator": "C3", "Value": "22pF"}}),
        _rec("COMPONENT", "r_rst", 9, {"layerId": 1, "x": 450, "y": 450, "angle": 0, "attrs": {"Designator": "R1", "Value": "10k"}}),
        _rec("COMPONENT", "c_rst", 10, {"layerId": 1, "x": 460, "y": 450, "angle": 0, "attrs": {"Designator": "C4", "Value": "1uF"}}),
        _rec("COMPONENT", "r_cc1", 11, {"layerId": 1, "x": 120, "y": 480, "angle": 0, "attrs": {"Designator": "R2", "Value": "5.1k"}}),
        _rec("COMPONENT", "r_sda", 12, {"layerId": 1, "x": 530, "y": 550, "angle": 0, "attrs": {"Designator": "R3", "Value": "4K7"}}),
        _rec("COMPONENT", "r_led", 13, {"layerId": 1, "x": 650, "y": 500, "angle": 0, "attrs": {"Designator": "R4", "Value": "1k"}}),
        _rec("COMPONENT", "c_led", 14, {"layerId": 1, "x": 680, "y": 500, "angle": 0, "attrs": {"Designator": "LED1", "DeviceTitle": "LED_0603_GREEN"}}),
        _rec("PAD_NET", '["PAD_NET","c_usb","1","p1"]', 20, {"padNet": "CC1_NET"}),
        _rec("PAD_NET", '["PAD_NET","c_usb","2","p2"]', 21, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","r_cc1","1","p1"]', 22, {"padNet": "CC1_NET"}),
        _rec("PAD_NET", '["PAD_NET","r_cc1","2","p2"]', 23, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","1","p1"]', 24, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","2","p2"]', 25, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","3","p3"]', 26, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","1","p1"]', 27, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","2","p2"]', 28, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","1","p1"]', 29, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","2","p2"]', 30, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","3","p3"]', 31, {"padNet": "CHIP_EN"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","4","p4"]', 32, {"padNet": "I2C_SDA"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","5","p5"]', 33, {"padNet": "XTAL_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_dec","1","p1"]', 34, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","c_dec","2","p2"]', 35, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_xtl","1","p1"]', 36, {"padNet": "XTAL_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_xtl","2","p2"]', 37, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_xcp","1","p1"]', 38, {"padNet": "XTAL_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_xcp","2","p2"]', 39, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_rst","1","p1"]', 40, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","r_rst","2","p2"]', 41, {"padNet": "CHIP_EN"}),
        _rec("PAD_NET", '["PAD_NET","c_rst","1","p1"]', 42, {"padNet": "CHIP_EN"}),
        _rec("PAD_NET", '["PAD_NET","c_rst","2","p2"]', 43, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_sda","1","p1"]', 44, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","r_sda","2","p2"]', 45, {"padNet": "I2C_SDA"}),
        _rec("PAD_NET", '["PAD_NET","r_led","1","p1"]', 46, {"padNet": "3.3V"}),
        _rec("PAD_NET", '["PAD_NET","r_led","2","p2"]', 47, {"padNet": "LED_A"}),
        _rec("PAD_NET", '["PAD_NET","c_led","1","p1"]', 48, {"padNet": "LED_A"}),
        _rec("PAD_NET", '["PAD_NET","c_led","2","p2"]', 49, {"padNet": "GND"}),
        # Route minimal copper so no UNROUTED_NETS findings fire
        *[
            _rec("LINE", f"ln_{i}", 60 + i, {"netName": net, "layerId": 1, "startX": 100, "startY": 100 + i * 20, "endX": 200, "endY": 100 + i * 20, "width": 25.0})
            for i, net in enumerate(["CC1_NET", "+5V", "GND", "3.3V", "CHIP_EN", "I2C_SDA", "XTAL_IN", "LED_A"])
        ],
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")

    rep = run_preflight_audit(parse_epcb2(p))
    rlc_findings = [f for f in rep.findings if f.category.startswith("rlc_")]
    assert rlc_findings == []

    digest = extract_circuit_digest_json(str(p))
    assert digest["board_overview"]["total_components"] == 13
    assert len(digest["power_tree"]) >= 2
    assert any(ic["designator"] == "U1" and ic["role"] == "ic" for ic in digest["active_components"])
    assert any(ic["designator"] == "U2" and ic["role"] == "ldo" for ic in digest["active_components"])
    assert any(b["designator"] == "R3" and b["value"] == "4.7kΩ" and abs(b["value_si"] - 4700.0) < 1e-6 for b in digest["passives_bom"])

    # Verify MPN value decoding, Chinese '晶体管' (transistor != crystal!), and DNP ('NC') Pi-match shunt skipping
    from rf_pilot.eprj3.parser import ComponentPrimitive
    from rf_pilot.engine.rlc_audit import audit_rf_net_rlc, is_component_dnp

    assert abs(parse_capacitance_farad(ComponentPrimitive("c1", 1, 1, 0, 0, 0, "C1", {"DeviceName": "CL05A475MQ5NRNC"})) - 4.7e-6) < 1e-12
    assert abs(parse_resistance_ohm(ComponentPrimitive("r1", 1, 1, 0, 0, 0, "R1", {"DeviceName": "0402WGF4701TCE"})) - 4700.0) < 1e-6
    assert abs(parse_inductance_henry(ComponentPrimitive("l1", 1, 1, 0, 0, 0, "L1", {"DeviceName": "MLP2520S4R7MT0S1"})) - 4.7e-6) < 1e-12
    assert is_component_dnp(ComponentPrimitive("c_nc", 1, 1, 0, 0, 0, "C260", {"Value": "NC", "DeviceName": "CC0402JRNPO9BN100"})) is True

    p_bjt = tmp_path / "bjt_and_dnp_rf.epcb2"
    recs_bjt = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"bjt-dnp","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "q1", 2, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "Q1", "DeviceName": "SS8050", "DeviceTags": ["三极管/MOS管/晶体管", "三极管(BJT)"]}}),
        _rec("COMPONENT", "c_en", 3, {"layerId": 1, "x": 120, "y": 100, "angle": 0, "attrs": {"Designator": "C7", "Value": "100nF"}}),
        _rec("COMPONENT", "u_rf", 4, {"layerId": 1, "x": 200, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "AP6212"}}),
        _rec("COMPONENT", "c_nc1", 5, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "C260", "Value": "NC", "DeviceName": "CC0402JRNPO9BN100"}}),
        _rec("COMPONENT", "c_ser", 6, {"layerId": 1, "x": 400, "y": 300, "angle": 0, "attrs": {"Designator": "C261", "DeviceName": "CC0402FRNPO9BN100"}}),
        _rec("COMPONENT", "j_ant", 7, {"layerId": 1, "x": 500, "y": 300, "angle": 0, "attrs": {"Designator": "ANT1", "DeviceName": "IPEX-1"}}),
        _rec("PAD_NET", '["PAD_NET","q1","3","p3"]', 10, {"padNet": "EN"}),
        _rec("PAD_NET", '["PAD_NET","c_en","1","p1"]', 11, {"padNet": "EN"}),
        _rec("PAD_NET", '["PAD_NET","c_en","2","p2"]', 12, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_rf","1","p1"]', 13, {"padNet": "RF_PA"}),
        _rec("PAD_NET", '["PAD_NET","c_nc1","1","p1"]', 14, {"padNet": "RF_PA"}),
        _rec("PAD_NET", '["PAD_NET","c_nc1","2","p2"]', 15, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","1","p1"]', 16, {"padNet": "RF_PA"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","2","p2"]', 17, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","j_ant","1","p1"]', 18, {"padNet": "RF_ANT"}),
    ]
    p_bjt.write_text("\n".join(recs_bjt) + "\n", encoding="utf-8")
    doc_bjt = parse_epcb2(p_bjt)
    assert classify_component_role(doc_bjt, "q1") == "transistor"
    rep_bjt = run_preflight_audit(doc_bjt)
    assert not any(f.code == "CRYSTAL_LOAD_CAP_WRONG_VALUE" for f in rep_bjt.findings)
    rf_f, abcd_nc = audit_rf_net_rlc(doc_bjt, {"RF_PA", "RF_ANT"}, freq_ghz=2.45)
    assert rf_f == []
    assert [e["designator"] for e in abcd_nc["elements"]] == ["C261"]
    assert abcd_nc["s11_50r_db"] < -20.0


def test_cap_voltage_overstress_missing_value_distributed_abcd_and_highlight(tmp_path: Path, monkeypatch) -> None:
    """Verify capacitor voltage anti-explosion, missing Value SMT check, distributed TL ABCD matrix, and highlight tool."""
    from rf_pilot.eprj3.parser import ComponentPrimitive
    from rf_pilot.engine.rlc_audit import audit_rf_net_rlc, parse_capacitor_voltage_rating
    from rf_pilot.mcp_server import highlight_in_easyeda_json, mcp

    # 0) MCP exposes all 13 tools including highlight_in_easyeda
    tool_names = set(mcp._tool_manager._tools.keys())
    assert "highlight_in_easyeda" in tool_names
    assert len(tool_names) >= 13

    # 1) Exact quarter-wave (λ_g / 4 = 90°) microstrip ABCD transformer: Z0 = sqrt(50*100) = 70.7107Ω transforms 100Ω -> 50Ω!
    freq_ghz = 2.45
    er_eff = 3.24
    lambda_g_m = (299_792_458.0 / (freq_ghz * 1e9)) / (er_eff ** 0.5)
    qwave = evaluate_rf_matching_abcd(
        [MatchingElement(topology="tline", kind="TL", value_si=lambda_g_m * 0.25, designator="TL_QW", z0_ohm=70.710678, er_eff=er_eff)],
        freq_ghz=freq_ghz,
        z_load_ohm=100.0,
        z_source_ohm=50.0,
    )
    assert abs(qwave.total_electrical_length_deg - 90.0) < 0.05
    assert abs(qwave.z_in_real_ohm - 50.0) < 0.1
    assert abs(qwave.z_in_imag_ohm) < 0.1
    assert qwave.s11_db < -45.0

    # 2) MPN & explicit Voltage Rating decoding
    assert parse_capacitor_voltage_rating(ComponentPrimitive("c1", 1, 1, 0, 0, 0, "C1", {"DeviceName": "CL05A475MQ5NRNC"})) == 6.3
    assert parse_capacitor_voltage_rating(ComponentPrimitive("c2", 1, 1, 0, 0, 0, "C2", {"DeviceName": "CL21A106KAYNNNE"})) == 25.0
    assert parse_capacitor_voltage_rating(ComponentPrimitive("c3", 1, 1, 0, 0, 0, "C3", {"DeviceName": "CC0603KRX7R9BB104"})) == 50.0
    assert parse_capacitor_voltage_rating(ComponentPrimitive("c4", 1, 1, 0, 0, 0, "C4", {"Value": "22uF/10V"})) == 10.0

    # 3) Board with:
    # - C_BOOM: 6.3V cap (CL05A475MQ5NRNC) on +12V -> CAP_VOLTAGE_OVERSTRESS (CRITICAL)
    # - C_TIGHT: 11V cap on +10V -> CAP_VOLTAGE_DERATING_INSUFFICIENT (WARNING)
    # - C_SAFE: 25V cap (CL21A106KAYNNNE) on +12V -> SAFE (0 false positive)
    # - R_BLANK: generic Res_0603 with empty Value="" on I2C_TEST -> PASSIVE_VALUE_MISSING (WARNING)
    # - C_DNP: generic CAP_0402 with Value="NC" -> DNP (0 false positive)
    # - Routed 300-mil RF microstrip between U1 (RF_PA) -> C_SER (100pF) -> RF_ANT (300 mil) -> J1 -> distributed TL interleaved!
    p = tmp_path / "volt_bom_tl.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"vbt","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "SIGNAL", "layerName": "L2", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bot", "use": True}),
        _rec("COMPONENT", "c_boom", 4, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "CL05A475MQ5NRNC"}}),
        _rec("COMPONENT", "c_tight", 5, {"layerId": 1, "x": 150, "y": 100, "angle": 0, "attrs": {"Designator": "C2", "Value": "10uF", "Voltage Rating": "11V"}}),
        _rec("COMPONENT", "c_safe", 6, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "C3", "DeviceName": "CL21A106KAYNNNE"}}),
        _rec("COMPONENT", "r_blank", 7, {"layerId": 1, "x": 250, "y": 100, "angle": 0, "attrs": {"Designator": "R9", "DeviceName": "Res_0603", "Value": ""}}),
        _rec("COMPONENT", "c_dnp", 8, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "C99", "DeviceName": "CAP_0402", "Value": "NC"}}),
        _rec("COMPONENT", "u_rf", 9, {"layerId": 1, "x": 100, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "SX1280"}}),
        _rec("COMPONENT", "c_ser", 10, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "C10", "Value": "10pF"}}),
        _rec("COMPONENT", "j_ant", 11, {"layerId": 1, "x": 700, "y": 400, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KE"}}),
        _rec("PAD_NET", '["PAD_NET","c_boom","1","p1"]', 20, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_boom","2","p2"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_tight","1","p1"]', 22, {"padNet": "10V_BUS"}),
        _rec("PAD_NET", '["PAD_NET","c_tight","2","p2"]', 23, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_safe","1","p1"]', 24, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_safe","2","p2"]', 25, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_blank","1","p1"]', 26, {"padNet": "SIG_A"}),
        _rec("PAD_NET", '["PAD_NET","r_blank","2","p2"]', 27, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp","1","p1"]', 28, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp","2","p2"]', 29, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_rf","1","p1"]', 30, {"padNet": "RF_PA"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","1","p1"]', 31, {"padNet": "RF_PA"}),
        _rec("PAD_NET", '["PAD_NET","c_ser","2","p2"]', 32, {"padNet": "RF_ANT"}),
        _rec("PAD_NET", '["PAD_NET","j_ant","1","p1"]', 33, {"padNet": "RF_ANT"}),
        _rec("LINE", "l_rf1", 40, {"netName": "RF_PA", "layerId": 1, "startX": 100, "startY": 400, "endX": 400, "endY": 400, "width": 8.0}),
        _rec("LINE", "l_rf2", 41, {"netName": "RF_ANT", "layerId": 1, "startX": 400, "startY": 400, "endX": 700, "endY": 400, "width": 13.5}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    rep = run_preflight_audit(doc)

    over = [f for f in rep.findings if f.code == "CAP_VOLTAGE_OVERSTRESS"]
    assert len(over) == 1 and over[0].designators == ["C1"]

    tight = [f for f in rep.findings if f.code == "CAP_VOLTAGE_DERATING_INSUFFICIENT"]
    assert len(tight) == 1 and tight[0].designators == ["C2"]

    miss = [f for f in rep.findings if f.code == "PASSIVE_VALUE_MISSING"]
    assert len(miss) == 1 and miss[0].designators == ["R9"]

    _, abcd_dist = audit_rf_net_rlc(doc, {"RF_PA", "RF_ANT"}, freq_ghz=2.45)
    kinds = [e["kind"] for e in abcd_dist["elements"]]
    assert kinds == ["TL", "C", "TL"]
    assert abcd_dist["total_electrical_length_deg"] > 20.0

    # 4) Verify highlight_in_easyeda_json wrapper dispatches cleanly via mocked LcedaCli
    from rf_pilot.eda import lceda_cli

    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    monkeypatch.setattr(lceda_cli, "detect_lceda_executable", lambda: fake_exe)
    monkeypatch.setattr(
        lceda_cli.LcedaCli,
        "highlight_in_active_pcb",
        lambda self, **kw: lceda_cli.HighlightResult(
            ok=True,
            session_id="sim-session",
            window_title="watch_board | 嘉立创EDA",
            pcb_name="PCB1",
            selected_count=3,
            matched_designators=list(kw.get("designators") or []),
            matched_nets=list(kw.get("nets") or []),
            marker_count=2,
            viewport_region_mil={"left": 0.0, "right": 500.0, "top": 500.0, "bottom": 0.0},
            toast_shown=True,
            summary="mocked highlight ok",
        ),
    )
    hl_res = highlight_in_easyeda_json(designators="U3,C4", nets=["3.3v"], location_mil=[100.0, 200.0])
    assert hl_res["ok"] is True
    assert hl_res["matched_designators"] == ["U3", "C4"]
