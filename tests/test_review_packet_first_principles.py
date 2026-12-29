"""First-principles zero-hardcoding tests for `build_design_review_packet` and `extract_circuit_digest`."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.review_packet import build_design_review_packet
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2

REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "lab1_live_check" / "Lab1.epru"
RESHAPE_CASE = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _rec(rtype: str, rid: str, ticket: int, data: dict) -> str:
    outer = json.dumps({"type": rtype, "id": rid, "ticket": ticket}, ensure_ascii=False, separators=(",", ":"))
    inner = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
    return f"{outer}||{inner}|"


def _sym_block(sym_uuid: str, pins: list[tuple[str, str, str]]) -> list[str]:
    """Emit minimal SYMBOL DOCHEAD + pin ATTR records: pins=[(num, name, type), ...]."""
    out = [f'{{"type":"DOCHEAD"}}||{{"docType":"SYMBOL","uuid":"{sym_uuid}","client":"t"}}|']
    tk = 1
    for pnum, pname, ptype in pins:
        pid = f"{sym_uuid}_p{pnum}"
        out.append(_rec("ATTR", f"{pid}_n", tk, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        tk += 1
        out.append(_rec("ATTR", f"{pid}_nm", tk, {"parentId": pid, "key": "Pin Name", "value": pname}))
        tk += 1
        if ptype:
            out.append(_rec("ATTR", f"{pid}_tp", tk, {"parentId": pid, "key": "Electrical Type", "value": ptype}))
            tk += 1
    return out


def _loop_by_rail(packet: dict, rail: str) -> dict:
    matches = [lp for lp in packet["power_and_analog_loops"] if lp["rail"] == rail]
    assert matches, f"Rail '{rail}' not found in loops: {[lp['rail'] for lp in packet['power_and_analog_loops']]}"
    return matches[0]


def _spatial_by_rail(packet: dict, rail: str) -> dict:
    matches = [sp for sp in packet["spatial_passive_placement_matrix"] if sp["rail"] == rail]
    assert matches, f"Rail '{rail}' not found in spatial matrix: {[sp['rail'] for sp in packet['spatial_passive_placement_matrix']]}"
    return matches[0]


def test_opamp_unity_follower_direct_capacitive_load_vs_series_r_iso(tmp_path: Path) -> None:
    """Verify part-name-agnostic op-amp unity follower detects direct capacitive load AND series R_iso isolation."""
    # Variant A: Unknown op-amp part ("CUSTOM_AMP_X1") driving VREF_BUF directly with 1.2 uF MLCCs (no R_iso)
    recs_direct = [
        *_sym_block("sym_op", [("1", "+IN", "IN"), ("2", "V-", "Power"), ("3", "-IN", "IN"), ("4", "OUT", "OUT"), ("5", "V+", "Power")]),
        *_sym_block("sym_adc", [("1", "VDD", "Power"), ("2", "VREF", "IN"), ("3", "GND", "Power"), ("4", "SDI", "IN"), ("5", "SCK", "IN"), ("6", "VOUT", "OUT")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"opamp-direct","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_op", 2, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "U_OP", "DeviceTitle": "CUSTOM_AMP_X1", "Symbol": "sym_op"}}),
        _rec("COMPONENT", "c_adc", 3, {"layerId": 1, "x": 900, "y": 500, "angle": 0, "attrs": {"Designator": "U_ADC", "DeviceTitle": "CUSTOM_CONVERTER", "Symbol": "sym_adc"}}),
        _rec("COMPONENT", "c_h1", 4, {"layerId": 1, "x": 1200, "y": 500, "angle": 0, "attrs": {"Designator": "J_OUT1", "DeviceTitle": "Header_1x2"}}),
        _rec("COMPONENT", "c_h2", 5, {"layerId": 1, "x": 1400, "y": 500, "angle": 0, "attrs": {"Designator": "J_OUT2", "DeviceTitle": "Header_1x2"}}),
        _rec("COMPONENT", "c_c1", 6, {"layerId": 1, "x": 560, "y": 520, "angle": 0, "attrs": {"Designator": "C1", "Value": "1uF"}}),
        _rec("COMPONENT", "c_c2", 7, {"layerId": 1, "x": 620, "y": 520, "angle": 0, "attrs": {"Designator": "C2", "Value": "100nF"}}),
        _rec("COMPONENT", "c_c3", 8, {"layerId": 1, "x": 850, "y": 520, "angle": 0, "attrs": {"Designator": "C3", "Value": "100nF"}}),
        _rec("PAD_NET", '["PAD_NET","c_op","1","p1"]', 20, {"padNet": "REF_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_op","2","p2"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_op","3","p3"]', 22, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_op","4","p4"]', 23, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_op","5","p5"]', 24, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","1","p1"]', 25, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","2","p2"]', 26, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","3","p3"]', 27, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","4","p4"]', 28, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","5","p5"]', 29, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","c_adc","6","p6"]', 30, {"padNet": "DAC_SIG"}),
        _rec("PAD_NET", '["PAD_NET","c_h1","1","p1"]', 31, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_h1","2","p2"]', 32, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_h2","1","p1"]', 33, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_h2","2","p2"]', 34, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_c1","1","p1"]', 35, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_c1","2","p2"]', 36, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_c2","1","p1"]', 37, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_c2","2","p2"]', 38, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_c3","1","p1"]', 39, {"padNet": "VREF_BUF"}),
        _rec("PAD_NET", '["PAD_NET","c_c3","2","p2"]', 40, {"padNet": "GND"}),
    ]
    p_dir = tmp_path / "opamp_direct.epcb2"
    p_dir.write_text("\n".join(recs_direct) + "\n", encoding="utf-8")
    pkt_dir = build_design_review_packet(parse_epcb2(p_dir))

    op_entry = next(d for d in pkt_dir["active_device_topology"] if d["designator"] == "U_OP")
    assert op_entry["device_category"] == "opamp"
    adc_entry = next(d for d in pkt_dir["active_device_topology"] if d["designator"] == "U_ADC")
    assert adc_entry["device_category"] == "dac_adc"

    vref_lp = _loop_by_rail(pkt_dir, "VREF_BUF")
    assert len(vref_lp["drivers"]) == 1
    drv = vref_lp["drivers"][0]
    assert drv["designator"] == "U_OP"
    assert drv["driver_role"] == "driver"
    assert drv["unity_gain_feedback"] is True
    assert set(drv["pins"]) == {"OUT", "-IN"}
    assert vref_lp["external_headers"] == ["J_OUT1", "J_OUT2"]
    assert any(ld["designator"] == "U_ADC" and "VREF" in ld["pins"] for ld in vref_lp["ic_loads"])
    assert abs(vref_lp["direct_capacitance_uf"] - 1.2) < 1e-3
    assert vref_lp["has_series_isolation_resistor"] is False
    assert [c["designator"] for c in vref_lp["capacitors_on_rail"]] == ["C1", "C2", "C3"]

    # Variant B: Insert 47Ω series R_iso between U_OP[OUT] (OP_RAW) and VREF_BUF capacitive load
    recs_iso = [
        r.replace('"padNet":"VREF_BUF"', '"padNet":"OP_RAW"')
        if ('\\"c_op\\",\\"4\\"' in r or '\\"c_op\\",\\"3\\"' in r)
        else r
        for r in recs_direct
    ] + [
        _rec("COMPONENT", "c_riso", 90, {"layerId": 1, "x": 540, "y": 500, "angle": 0, "attrs": {"Designator": "R_ISO", "Value": "47R"}}),
        _rec("PAD_NET", '["PAD_NET","c_riso","1","p1"]', 91, {"padNet": "OP_RAW"}),
        _rec("PAD_NET", '["PAD_NET","c_riso","2","p2"]', 92, {"padNet": "VREF_BUF"}),
    ]
    p_iso = tmp_path / "opamp_riso.epcb2"
    p_iso.write_text("\n".join(recs_iso) + "\n", encoding="utf-8")
    pkt_iso = build_design_review_packet(parse_epcb2(p_iso))

    raw_lp = _loop_by_rail(pkt_iso, "OP_RAW")
    assert raw_lp["direct_capacitance_uf"] == 0.0
    assert raw_lp["has_series_isolation_resistor"] is True

    filt_lp = _loop_by_rail(pkt_iso, "VREF_BUF")
    assert filt_lp["drivers"][0]["designator"] == "U_OP"
    assert filt_lp["drivers"][0]["driver_role"] == "series_isolated_driver"
    assert filt_lp["has_series_isolation_resistor"] is True
    assert filt_lp["direct_capacitance_uf"] == 0.0
    assert abs(filt_lp["isolated_capacitance_uf"] - 1.2) < 1e-3


def test_ldo_vs_connector_source_roles_and_clustered_caps_far_from_headers(tmp_path: Path) -> None:
    """Verify input connector vs LDO vs output headers AND 4-cap spatial cluster >10 mm from headers."""
    # 1000 mil = 25.4 mm; place C1..C4 in a tight 1.8 mm row around x=1000..1210 mil, y=500 mil
    # Place headers H_A/H_B/H_C at y=1100 mil (~15.2 mm away in Y!)
    recs = [
        *_sym_block("sym_ldo", [("1", "GND", "Power"), ("2", "VOUT", "Power"), ("3", "VIN", "Power")]),
        *_sym_block("sym_mcu", [("1", "VDD", "Power"), ("2", "GND", "Power"), ("3", "GPIO0", "IO"), ("4", "GPIO1", "IO"), ("5", "GPIO2", "IO"), ("6", "GPIO3", "IO")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"ldo-cluster","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_in", 2, {"layerId": 1, "x": 200, "y": 500, "angle": 0, "attrs": {"Designator": "J_IN", "DeviceTitle": "KF128-5.08-2P"}}),
        _rec("COMPONENT", "c_ldo", 3, {"layerId": 1, "x": 600, "y": 500, "angle": 0, "attrs": {"Designator": "U_REG", "DeviceTitle": "AP2112K-3.3", "Symbol": "sym_ldo"}}),
        _rec("COMPONENT", "c_mcu", 4, {"layerId": 1, "x": 1100, "y": 350, "angle": 0, "attrs": {"Designator": "U_MCU", "DeviceTitle": "STM32F103C8T6", "Symbol": "sym_mcu"}}),
        _rec("COMPONENT", "c_ha", 5, {"layerId": 1, "x": 900, "y": 1100, "angle": 0, "attrs": {"Designator": "H_A", "DeviceTitle": "2.54-1*2P"}}),
        _rec("COMPONENT", "c_hb", 6, {"layerId": 1, "x": 1150, "y": 1150, "angle": 0, "attrs": {"Designator": "H_B", "DeviceTitle": "2.54-1*2P"}}),
        _rec("COMPONENT", "c_hc", 7, {"layerId": 1, "x": 1500, "y": 1200, "angle": 0, "attrs": {"Designator": "H_C", "DeviceTitle": "2.54-1*2P"}}),
        _rec("COMPONENT", "c_c1", 8, {"layerId": 1, "x": 1000, "y": 500, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF"}}),
        _rec("COMPONENT", "c_c2", 9, {"layerId": 1, "x": 1070, "y": 500, "angle": 0, "attrs": {"Designator": "C2", "Value": "100nF"}}),
        _rec("COMPONENT", "c_c3", 10, {"layerId": 1, "x": 1140, "y": 500, "angle": 0, "attrs": {"Designator": "C3", "Value": "100nF"}}),
        _rec("COMPONENT", "c_c4", 11, {"layerId": 1, "x": 1210, "y": 500, "angle": 0, "attrs": {"Designator": "C4", "Value": "100nF"}}),
        _rec("COMPONENT", "c_blk", 12, {"layerId": 1, "x": 1050, "y": 540, "angle": 0, "attrs": {"Designator": "C_BULK", "Value": "10uF"}}),
        _rec("PAD_NET", '["PAD_NET","c_in","1","p1"]', 20, {"padNet": "VIN_12V"}),
        _rec("PAD_NET", '["PAD_NET","c_in","2","p2"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","1","p1"]', 22, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","2","p2"]', 23, {"padNet": "3V3_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_ldo","3","p3"]', 24, {"padNet": "VIN_12V"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","1","p1"]', 25, {"padNet": "3V3_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_mcu","2","p2"]', 26, {"padNet": "GND"}),
        *[_rec("PAD_NET", f'["PAD_NET","{cid}","1","p1"]', 30 + i * 2, {"padNet": "3V3_OUT"}) for i, cid in enumerate(["c_ha", "c_hb", "c_hc", "c_c1", "c_c2", "c_c3", "c_c4", "c_blk"])],
        *[_rec("PAD_NET", f'["PAD_NET","{cid}","2","p2"]', 31 + i * 2, {"padNet": "GND"}) for i, cid in enumerate(["c_ha", "c_hb", "c_hc", "c_c1", "c_c2", "c_c3", "c_c4", "c_blk"])],
    ]
    p = tmp_path / "ldo_cluster.epcb2"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)

    # Also test extract_circuit_digest thin wiring (default True vs explicit False)
    dig_with = extract_circuit_digest(doc)
    dig_without = extract_circuit_digest(doc, include_review_packet=False)
    assert "review_packet" in dig_with
    assert "review_packet" not in dig_without

    pkt = dig_with["review_packet"]
    vin_lp = _loop_by_rail(pkt, "VIN_12V")
    assert vin_lp["drivers"][0]["designator"] == "J_IN"
    assert vin_lp["drivers"][0]["driver_role"] == "external_input_connector"
    assert any(ld["designator"] == "U_REG" and "VIN" in ld["pins"] for ld in vin_lp["ic_loads"])

    v33_lp = _loop_by_rail(pkt, "3V3_OUT")
    assert [d["designator"] for d in v33_lp["drivers"]] == ["U_REG"]
    assert v33_lp["drivers"][0]["driver_role"] == "driver"
    assert v33_lp["external_headers"] == ["H_A", "H_B", "H_C"]
    assert any(ld["designator"] == "U_MCU" for ld in v33_lp["ic_loads"])

    sp33 = _spatial_by_rail(pkt, "3V3_OUT")
    assert sp33["total_cap_count"] == 5
    assert abs(v33_lp["direct_capacitance_uf"] - 10.4) < 1e-3
    assert len(sp33["clusters"]) == 1
    cl = sp33["clusters"][0]
    assert cl["value"] == "100nF"
    assert cl["designators"] == ["C1", "C2", "C3", "C4"]
    assert "C_BULK" not in cl["designators"]
    assert cl["count"] == 4
    assert cl["cluster_span_mm"] == pytest.approx(5.3, abs=0.2)
    assert cl["distant_headers_over_10mm"] == ["H_A", "H_B", "H_C"]


def test_dcdc_buck_across_inductor_and_large_250_comp_board_token_cap(tmp_path: Path) -> None:
    """Verify DC-DC buck tracing across L1 AND strict <= 12 KB serialized ceiling on 250-component boards."""
    recs = [
        *_sym_block("sym_buck", [("1", "VIN", "Power"), ("2", "SW", "OUT"), ("3", "FB", "IN"), ("4", "GND", "Power")]),
        *_sym_block("sym_ic", [(str(i), f"GPIO{i}" if i > 2 else ("VDD" if i == 1 else "GND"), "IO") for i in range(1, 21)]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"large-250","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "c_buck", 2, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "U_BUCK", "DeviceTitle": "TPS54302", "Symbol": "sym_buck"}}),
        _rec("COMPONENT", "c_ind", 3, {"layerId": 1, "x": 350, "y": 200, "angle": 0, "attrs": {"Designator": "L1", "Value": "4.7uH"}}),
        _rec("PAD_NET", '["PAD_NET","c_buck","1","p1"]', 10, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_buck","2","p2"]', 11, {"padNet": "SW_1V8"}),
        _rec("PAD_NET", '["PAD_NET","c_buck","3","p3"]', 12, {"padNet": "FB_1V8"}),
        _rec("PAD_NET", '["PAD_NET","c_buck","4","p4"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_ind","1","p1"]', 14, {"padNet": "SW_1V8"}),
        _rec("PAD_NET", '["PAD_NET","c_ind","2","p2"]', 15, {"padNet": "1V8_CORE"}),
    ]
    tk = 100
    # Add 38 active ICs/connectors + 210 passives = 250 total components across 6 rails
    rails = ["1V8_CORE", "3V3_SYS", "5V_BUS", "+12V", "2V5_ANA", "1V2_DDR"]
    for i in range(1, 20):
        cid = f"u_soc_{i}"
        recs.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": 500 + i * 100, "y": 400, "angle": 0, "attrs": {"Designator": f"U{i}", "DeviceTitle": "STM32H743", "Symbol": "sym_ic", "DeviceTags": ["微控制器", "MCU", "ExtraTag"]}}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","1","p1"]', tk, {"padNet": rails[i % len(rails)]}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","2","p2"]', tk, {"padNet": "GND"}))
        tk += 1
        for p in range(3, 19):
            recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","{p}","p{p}"]', tk, {"padNet": f"SIG_{i}_{p}"}))
            tk += 1
    for i in range(1, 20):
        cid = f"j_hdr_{i}"
        recs.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": 500 + i * 120, "y": 1400, "angle": 0, "attrs": {"Designator": f"J{i}", "DeviceTitle": "Header_1x2"}}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","1","p1"]', tk, {"padNet": rails[i % len(rails)]}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","2","p2"]', tk, {"padNet": "GND"}))
        tk += 1
    for i in range(1, 211):
        cid = f"c_cap_{i}"
        r = rails[i % len(rails)]
        recs.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": 500 + (i % 30) * 60, "y": 600 + (i // 30) * 80, "angle": 0, "attrs": {"Designator": f"C{i}", "Value": "100nF"}}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","1","p1"]', tk, {"padNet": r}))
        tk += 1
        recs.append(_rec("PAD_NET", f'["PAD_NET","{cid}","2","p2"]', tk, {"padNet": "GND"}))
        tk += 1

    p = tmp_path / "large_250.epcb2"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    assert len(doc.components) == 250

    pkt_auto = build_design_review_packet(doc)
    pkt_live = build_design_review_packet(doc, compact_for_live=True)
    for pkt in (pkt_auto, pkt_live):
        raw_bytes = len(json.dumps(pkt, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
        assert raw_bytes <= 12 * 1024, f"Large 250-comp review_packet exceeded 12 KB cap: {raw_bytes} B"
        assert pkt["meta"]["compact_mode"] is True
        assert pkt["meta"]["total_components"] == 250
        # Top-priority DC-DC regulator must always survive truncation ahead of generic headers
        assert any(d["designator"] == "U_BUCK" and d["device_category"] == "dcdc_regulator" for d in pkt["active_device_topology"])

    lp_1v8 = _loop_by_rail(pkt_auto, "1V8_CORE")
    assert any(d["designator"] == "U_BUCK" and d["driver_role"] == "driver" and "L1" in d.get("via", "") for d in lp_1v8["drivers"])


def test_real_reshape_case_driver_and_load_roles() -> None:
    """Verify real 4-layer RF benchmark board separates DC_JACK input driver, AMS1117 LDO driver, and ESP32 load."""
    files = find_epcb2_files(RESHAPE_CASE)
    if not files:
        pytest.skip("full_board_reshape_4layer fixture missing")
    doc = parse_epcb2(files[0])
    pkt = build_design_review_packet(doc)
    lp_12 = _loop_by_rail(pkt, "+12V")
    assert [d["designator"] for d in lp_12["drivers"]] == ["DC1"]
    assert lp_12["drivers"][0]["driver_role"] == "external_input_connector"
    assert any(ld["designator"] == "U2" for ld in lp_12["ic_loads"])

    lp_33 = _loop_by_rail(pkt, "3V3")
    assert [d["designator"] for d in lp_33["drivers"]] == ["U2"]
    assert lp_33["drivers"][0]["driver_role"] == "driver"
    assert any(ld["designator"] == "U1" for ld in lp_33["ic_loads"])


def test_blind_first_principles_review_packet_on_lab1_epru() -> None:
    """Blind-review Lab1.epru with ZERO Lab1 hardcoding in production code."""
    if not LAB1_EPRU.is_file():
        pytest.skip("output/lab1_live_check/Lab1.epru not present in this checkout")

    doc = parse_epcb2(LAB1_EPRU)
    pkt = build_design_review_packet(doc)
    pkt_live = build_design_review_packet(doc, compact_for_live=True)

    # Compact live mode stays strictly <= 12 KB
    live_bytes = len(json.dumps(pkt_live, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))
    assert live_bytes <= 12 * 1024

    # 1) 2.5VOUT: U4 (LM321T5, opamp) with OUT & -IN as true driver (NOT P3/P6!), ~1.3 uF direct caps, no R_iso
    lp_2v5 = _loop_by_rail(pkt, "2.5VOUT")
    assert len(lp_2v5["drivers"]) == 1
    u4_drv = lp_2v5["drivers"][0]
    assert u4_drv["designator"] == "U4"
    assert "LM321" in u4_drv["part_name"].upper()
    assert u4_drv["device_category"] == "opamp"
    assert u4_drv["driver_role"] == "driver"
    assert u4_drv["unity_gain_feedback"] is True
    assert {"OUT", "-IN"} <= set(u4_drv["pins"])
    assert "P3" in lp_2v5["external_headers"] and "P6" in lp_2v5["external_headers"]
    assert any(ld["designator"] == "P1" and "VREF" in ld["pins"] for ld in lp_2v5["ic_loads"])
    assert 1.2 <= lp_2v5["direct_capacitance_uf"] <= 1.4
    assert lp_2v5["has_series_isolation_resistor"] is False
    assert {c["designator"] for c in lp_2v5["capacitors_on_rail"]} == {"C3", "C4", "C5", "C9"}

    # 2) 5VOUT: U2 (LM317) as driver, P2/P4/P5/P7 as external headers, C6/C7/C8/C10 4-cap 100nF cluster >10 mm from P2/P4/P5/P7
    lp_5v = _loop_by_rail(pkt, "5VOUT")
    assert len(lp_5v["drivers"]) == 1
    assert lp_5v["drivers"][0]["designator"] == "U2"
    assert "LM317" in lp_5v["drivers"][0]["part_name"].upper()
    assert lp_5v["drivers"][0]["device_category"] == "ldo_regulator"
    assert {"P2", "P4", "P5", "P7"} <= set(lp_5v["external_headers"])

    sp_5v = _spatial_by_rail(pkt, "5VOUT")
    cap_cluster = next((cl for cl in sp_5v["clusters"] if set(cl["designators"]) == {"C6", "C7", "C8", "C10"}), None)
    assert cap_cluster is not None, f"Expected C6/C7/C8/C10 cluster in {sp_5v['clusters']}"
    assert cap_cluster["count"] == 4
    assert cap_cluster["value"] == "100nF"
    assert {"P2", "P4", "P5", "P7"} <= set(cap_cluster["distant_headers_over_10mm"])

    # 3) Pitfall hints surface both U2 LM317 pinout mismatch and U4 Class-B deadband without duplicating giant rule dumps
    hint_des = {d for h in pkt["pitfall_hints"] for d in h["designators"]}
    assert "U2" in hint_des and "U4" in hint_des


def test_review_packet_architectural_ceilings_and_zero_board_hardcoding() -> None:
    """Enforce line ceilings (review_packet.py <= 700, SKILL.md <= 115) and zero Lab1-specific literals."""
    rp_src = (REPO_ROOT / "src" / "rf_pilot" / "engine" / "review_packet.py").read_text(encoding="utf-8")
    skill_src = (REPO_ROOT / "SKILL.md").read_text(encoding="utf-8")

    assert len(rp_src.splitlines()) <= 700
    assert len(skill_src.splitlines()) <= 115
    for forbidden in ("Lab1", "2.5VOUT", "5VOUT", "C10", "LM321T5", "LM317MDT", "MCP4921"):
        assert forbidden not in rp_src, f"Board-specific literal '{forbidden}' leaked into review_packet.py!"


def test_rt003_review_packet_ldo_buck_not_mislabeled_as_voltage_reference(tmp_path: Path) -> None:
    """RT-003: LDO/Buck with '内置高精度电压基准' in Description must remain ldo_regulator / dcdc_regulator."""
    recs = [
        *_sym_block("sym_ldo", [("1", "GND", "Power"), ("2", "VOUT", "OUT"), ("3", "VIN", "Power")]),
        *_sym_block("sym_buck", [("8", "VOUT", "OUT"), ("7", "VIN", "Power"), ("6", "GND", "Power")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"rt003-reg","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "u1", 2, {
            "layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {
                "Designator": "U1", "DeviceTitle": "AMS1117-3.3", "Manufacturer Part": "AMS1117-3.3",
                "Description": "1A LDO 线性稳压器 内置高精度电压基准", "Symbol": "sym_ldo",
            },
        }),
        _rec("COMPONENT", "u2", 3, {
            "layerId": 1, "x": 600, "y": 200, "angle": 0, "attrs": {
                "Designator": "U2", "DeviceTitle": "TPS5430DDAR", "Manufacturer Part": "TPS5430DDAR",
                "Description": "3A Buck DC-DC 降压稳压器 内置1.221V基准电压", "Symbol": "sym_buck",
            },
        }),
        _rec("PAD", "u1_p1", 4, {"netName": "GND", "layerId": 1, "num": "1", "centerX": 180, "centerY": 200, "parentId": "u1"}),
        _rec("PAD", "u1_p2", 5, {"netName": "3V3", "layerId": 1, "num": "2", "centerX": 200, "centerY": 200, "parentId": "u1"}),
        _rec("PAD", "u1_p3", 6, {"netName": "5V", "layerId": 1, "num": "3", "centerX": 220, "centerY": 200, "parentId": "u1"}),
        _rec("PAD", "u2_p8", 7, {"netName": "5V", "layerId": 1, "num": "8", "centerX": 580, "centerY": 200, "parentId": "u2"}),
        _rec("PAD", "u2_p7", 8, {"netName": "12V", "layerId": 1, "num": "7", "centerX": 600, "centerY": 200, "parentId": "u2"}),
        _rec("PAD", "u2_p6", 9, {"netName": "GND", "layerId": 1, "num": "6", "centerX": 620, "centerY": 200, "parentId": "u2"}),
    ]
    p = tmp_path / "rt003_reg_cat.epru"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    pkt = build_design_review_packet(parse_epcb2(p))
    cats = {d["designator"]: d["device_category"] for d in pkt["active_device_topology"]}
    assert cats["U1"] == "ldo_regulator"
    assert cats["U2"] == "dcdc_regulator"
