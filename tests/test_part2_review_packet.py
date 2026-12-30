"""Tests for Part 2 Track 4: review_packet vitals, raw anomaly radar, and engineering profile."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import ModuleType

import pytest

from rf_pilot.engine.review_packet import build_design_review_packet
from rf_pilot.engine.review_packet_vitals import build_review_packet_enhancements
from rf_pilot.eprj3.parser import parse_epcb2


def _rec(rtype: str, rid: str, ticket: int, data: dict) -> str:
    outer = json.dumps({"type": rtype, "id": rid, "ticket": ticket}, ensure_ascii=False, separators=(",", ":"))
    inner = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
    return f"{outer}||{inner}|"


def _sym_block(sym_uuid: str, pins: list[tuple[str, str, str]]) -> list[str]:
    out = [f'{{"type":"DOCHEAD"}}||{{"docType":"SYMBOL","uuid":"{sym_uuid}","client":"t"}}|']
    tk = 1
    for pnum, pname, ptype in pins:
        pid = f"{sym_uuid}_p{pnum}"
        out.append(_rec("ATTR", f"{pid}_n", tk, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        tk += 1
        out.append(_rec("ATTR", f"{pid}_nm", tk, {"parentId": pid, "key": "Pin Name", "value": pname}))
        tk += 1
        if ptype:
            out.append(_rec("ATTR", f"{pid}_tp", tk, {"parentId": pid, "key": "Pin Type", "value": ptype}))
            tk += 1
    return out


def test_vitals_empty_layer_via_buckets_and_connectors(tmp_path: Path) -> None:
    """Verify board outline dims, 4L copper coverage with empty L3/L4 hints, via buckets, and connector tables."""
    # 2000 x 1000 mil = 50.80 x 25.40 mm
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"vitals-4l","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "SIGNAL", "layerName": "GND02", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "SIGNAL", "layerName": "PWR03", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("POLY", "outline1", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6, "path": [0, 0, "L", 0, 1000, 2000, 1000, 2000, 0, 0, 0]}),
        _rec("POUR", "pour_gnd", 6, {"layerId": 15, "netName": "GND", "name": "GND_PLANE", "order": 1, "path": [10, 10, "L", 10, 990, 1990, 990, 1990, 10, 10, 10]}),
        _rec("LINE", "trk_1", 7, {"layerId": 1, "netName": "RF_IN", "startX": 200, "startY": 500, "endX": 800, "endY": 500, "width": 14}),
        _rec("VIA", "v1", 8, {"netName": "GND", "centerX": 300, "centerY": 300, "holeDiameter": 11.811, "viaDiameter": 15.748}),
        _rec("VIA", "v2", 9, {"netName": "GND", "centerX": 500, "centerY": 300, "holeDiameter": 11.811, "viaDiameter": 15.748}),
        _rec("VIA", "v3", 10, {"netName": "3V3", "centerX": 700, "centerY": 300, "holeDiameter": 15.748, "viaDiameter": 23.622}),
        _rec("COMPONENT", "j_sma", 11, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "J1", "DeviceTitle": "SMA-KWE"}}),
        _rec("PAD", "j_sma_p1", 12, {"netName": "RF_IN", "layerId": 1, "num": "1", "centerX": 140, "centerY": 500, "defaultPad": {"padType": "RECT", "width": 40, "height": 20}}),
        _rec("PAD", "j_sma_p2", 13, {"netName": "GND", "layerId": 1, "num": "2", "centerX": 140, "centerY": 440, "defaultPad": {"padType": "RECT", "width": 40, "height": 20}}),
        _rec("PAD_NET", '["PAD_NET","j_sma","1","p1"]', 14, {"padNet": "RF_IN"}),
        _rec("PAD_NET", '["PAD_NET","j_sma","2","p2"]', 15, {"padNet": "GND"}),
        _rec("COMPONENT", "tp1", 16, {"layerId": 1, "x": 600, "y": 500, "angle": 0, "attrs": {"Designator": "TP1", "DeviceTitle": "TestPoint"}}),
    ]
    p = tmp_path / "vitals.epcb2"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    pkt = build_design_review_packet(parse_epcb2(p))

    vit = pkt["board_physical_vitals"]
    assert vit["outline_present"] is True
    assert vit["width_mm"] == pytest.approx(50.8, abs=0.05)
    assert vit["height_mm"] == pytest.approx(25.4, abs=0.05)
    assert vit["copper_layer_count"] == 4
    assert vit["total_vias"] == 3
    assert vit["via_buckets_mm"] == {"0.30x0.40": 2, "0.40x0.60": 1}
    assert vit["jlcpcb_via_tier"]["tier"] == "STANDARD_FREE"
    assert vit["jlcpcb_via_tier"]["min_annular_ring_mm"] == pytest.approx(0.05, abs=0.005)

    cov_by_lid = {row["layer_id"]: row for row in vit["layer_copper_coverage"]}
    assert cov_by_lid[15]["pour_pct"] > 90.0
    assert cov_by_lid[16]["coverage_pct"] == 0.0
    assert cov_by_lid[2]["coverage_pct"] == 0.0
    assert any("PWR03" in h and "0.0%" in h for h in vit["empty_layer_hints"])
    assert any("BottomLayer" in h and "0.0%" in h for h in vit["empty_layer_hints"])

    assert len(vit["connector_pin_tables"]) == 1
    ct = vit["connector_pin_tables"][0]
    assert ct["designator"] == "J1"
    assert ct["pin_count"] == 2
    assert ct["pins"] == [{"pin": "1", "net": "RF_IN"}, {"pin": "2", "net": "GND"}]


def test_raw_anomaly_radar_layers_rules_orphans_and_sma_silkscreen(tmp_path: Path) -> None:
    """Verify non-standard layer primitives, custom RULEs, broken/extreme attrs, orphans & SMA silkscreen detection."""
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"radar-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",5]', 3, {"layerType": "TOP_SOLDER_MASK", "layerName": "TopSolderMask", "use": True}),
        _rec("LAYER", '["LAYER",17]', 4, {"layerType": "SIGNAL", "layerName": "Inner3", "use": False}),
        _rec("POLY", "outline1", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6, "path": [0, 0, "L", 0, 1000, 1000, 1000, 1000, 0, 0, 0]}),
        # Non-standard layer primitives: line on L5 solder mask, fill on unused L17, line on undefined L99
        _rec("LINE", "mask_trk", 6, {"layerId": 5, "netName": "", "startX": 100, "startY": 100, "endX": 200, "endY": 100, "width": 10}),
        _rec("FILL", "unused_fill", 7, {"layerId": 17, "netName": "GND", "path": [[10, 10, "L", 10, 50, 50, 50, 50, 10, 10, 10]]}),
        _rec("LINE", "undef_trk", 8, {"layerId": 99, "netName": "", "startX": 10, "startY": 10, "endX": 40, "endY": 10, "width": 8}),
        # Custom rules
        _rec("RULE", '["RULE","TRACK","50O"]', 9, {"ruleState": "NORMAL", "ruleContext": {"unit": "mm"}}),
        _rec("RULE", '["RULE","SAFE","copperThickness1oz"]', 10, {"ruleState": "NORMAL", "ruleContext": {"unit": "mm"}}),
        _rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","RF_IN"]]', 11, {"ruleKeyValue": {"TRACK": "50O"}}),
        # Extreme width + orphan copper track + broken/floating via + unattached pad
        _rec("LINE", "thin_orphan", 12, {"layerId": 1, "netName": "", "startX": 200, "startY": 200, "endX": 400, "endY": 200, "width": 1.5}),
        _rec("VIA", "bad_via", 13, {"netName": "", "centerX": 500, "centerY": 500, "holeDiameter": 16.0, "viaDiameter": 14.0}),
        _rec("PAD", "orphan_pad_xyz", 14, {"netName": "SIG", "layerId": 1, "num": "1", "centerX": 600, "centerY": 600}),
        # Two SMAs: RF1 missing nearby STRING silkscreen, RF2 HAS nearby STRING "RF_OUT"
        _rec("COMPONENT", "c_rf1", 15, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "RF1", "DeviceTitle": "SMA-KWE"}}),
        _rec("PAD_NET", '["PAD_NET","c_rf1","1","p1"]', 16, {"padNet": "RF_IN"}),
        _rec("COMPONENT", "c_rf2", 17, {"layerId": 1, "x": 900, "y": 500, "angle": 0, "attrs": {"Designator": "RF2", "DeviceTitle": "SMA-KWE"}}),
        _rec("PAD_NET", '["PAD_NET","c_rf2","1","p1"]', 18, {"padNet": "RF_OUT"}),
        _rec("STRING", "str_rf2", 19, {"layerId": 3, "x": 850, "y": 520, "text": "RF_OUT"}),
        _rec("STRING", "str_far", 20, {"layerId": 3, "x": 2500, "y": 2500, "text": "OUTSIDE_SILK"}),
    ]
    p = tmp_path / "radar.epcb2"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    pkt = build_design_review_packet(parse_epcb2(p))

    rad = pkt["raw_anomaly_radar"]
    nonstd_lids = {(e["type"], e["layer_id"], e["reason"]) for e in rad["nonstandard_layer_primitives"]}
    assert ("LINE", 5, "solder_or_paste_mask_primitive") in nonstd_lids
    assert ("FILL", 17, "unused_layer") in nonstd_lids
    assert ("LINE", 99, "nonstandard_or_undefined_layer") in nonstd_lids

    assert [r["name"] for r in rad["custom_rules"]] == ["50O"]
    assert rad["custom_rule_bindings_count"] == 1
    assert len(rad["anomalous_attributes"]) >= 3

    orph = rad["orphan_primitives"]
    assert orph["unattached_tracks"] == 1
    assert orph["unattached_pads"] == 1
    assert orph["out_of_board_texts"] == 1
    assert orph["connectors_missing_silkscreen_count"] == 1
    assert orph["connectors_missing_silkscreen"][0]["designator"] == "RF1"
    assert orph["connectors_missing_silkscreen"][0]["is_rf_sma"] is True


def test_engineering_profiles_and_parity_and_jlcpcb_hooks(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Verify domain classification (power, mcu_digital, mixed), parity summary injection, and jlcpcb hook."""
    # 1. Pure Power board (DCDC + LDO + terminal block + ESD diode)
    pwr_recs = [
        *_sym_block("sym_buck", [("1", "VIN", "Power"), ("2", "SW", "OUT"), ("3", "FB", "IN"), ("4", "GND", "Power")]),
        *_sym_block("sym_ldo", [("1", "GND", "Power"), ("2", "VOUT", "OUT"), ("3", "VIN", "Power")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pwr-only","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("COMPONENT", "u1", 2, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "DeviceTitle": "TPS54302", "Symbol": "sym_buck"}}),
        _rec("COMPONENT", "u2", 3, {"layerId": 1, "x": 400, "y": 200, "angle": 0, "attrs": {"Designator": "U2", "DeviceTitle": "AMS1117-3.3", "Symbol": "sym_ldo"}}),
        _rec("COMPONENT", "d1", 4, {"layerId": 1, "x": 150, "y": 200, "angle": 0, "attrs": {"Designator": "D1", "DeviceTitle": "SS34"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 5, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","p2"]', 6, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","u2","3","p3"]', 7, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","u2","2","p2"]', 8, {"padNet": "3V3"}),
    ]
    p_pwr = tmp_path / "pwr.epcb2"
    p_pwr.write_text("\n".join(pwr_recs) + "\n", encoding="utf-8")
    doc_pwr = parse_epcb2(p_pwr)
    pkt_pwr = build_design_review_packet(doc_pwr)
    assert pkt_pwr["board_engineering_profile"]["primary_domain"] == "power"
    chk_map = {c["item"]: c["status"] for c in pkt_pwr["board_engineering_profile"]["checklist"]}
    assert chk_map["reverse_polarity_or_esd"] == "present"

    # 2. Pure MCU Digital board
    mcu_recs = [
        *_sym_block("sym_mcu", [("1", "VDD", "Power"), ("2", "GND", "Power"), ("3", "SPI_SCK", "IO"), ("4", "UART_TX", "IO")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"mcu-only","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("COMPONENT", "u1", 2, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceTitle": "STM32F103C8T6", "Symbol": "sym_mcu"}}),
        _rec("COMPONENT", "y1", 3, {"layerId": 1, "x": 400, "y": 300, "angle": 0, "attrs": {"Designator": "Y1", "Value": "8MHz"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 4, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","p2"]', 5, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 6, {"padNet": "SPI1_SCK"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 7, {"padNet": "UART1_TX"}),
    ]
    p_mcu = tmp_path / "mcu.epcb2"
    p_mcu.write_text("\n".join(mcu_recs) + "\n", encoding="utf-8")
    pkt_mcu = build_design_review_packet(parse_epcb2(p_mcu))
    assert pkt_mcu["board_engineering_profile"]["primary_domain"] == "mcu_digital"

    # 3. Direct parity_summary injection + optional jlcpcb_capabilities hook
    fake_jlc = ModuleType("rf_pilot.engine.jlcpcb_capabilities")
    fake_jlc.classify_via_against_jlcpcb = lambda d, p, l: {"tier": "mock_jlc_tier", "standard_free": True, "matched_preset": None, "reason": "mock"}  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "rf_pilot.engine.jlcpcb_capabilities", fake_jlc)

    from rf_pilot.eprj3.parser import ViaPrimitive
    doc_pwr.vias["v_hook"] = ViaPrimitive(id="v_hook", ticket=99, net_name="GND", center_x=100.0, center_y=100.0, hole_diameter=11.811, via_diameter=15.748)
    injected_parity = {
        "available": True, "status": "matched", "mismatch_count": 0,
        "ic_and_connector_summary": [{"designator": "U1", "kind": "ic", "sch_pin_count": 4, "pcb_pin_count": 4, "matched": True}],
    }
    enh = build_review_packet_enhancements(doc_pwr, pkt_pwr["active_device_topology"], pkt_pwr["spatial_passive_placement_matrix"], parity_summary=injected_parity)
    assert enh["board_physical_vitals"]["jlcpcb_via_tier"]["tier"] == "mock_jlc_tier"
    assert enh["board_physical_vitals"]["sch_pcb_parity"]["status"] == "matched"
    assert enh["board_physical_vitals"]["sch_pcb_parity"]["ic_and_connector_pins"][0]["sch_pins"] == 4


def test_compact_budget_preserves_new_sections_within_12kb(tmp_path: Path) -> None:
    """Ensure compact_for_live keeps all 3 enhancement keys while staying <= 12 KB."""
    recs = [
        *_sym_block("sym_op", [("1", "+IN", "IN"), ("2", "V-", "Power"), ("3", "-IN", "IN"), ("4", "OUT", "OUT"), ("5", "V+", "Power")]),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"compact-check","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("POLY", "o1", 2, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6, "path": [0, 0, "L", 0, 1000, 1000, 1000, 1000, 0, 0, 0]}),
        _rec("COMPONENT", "u1", 3, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceTitle": "ADA4940-1ARZ", "Symbol": "sym_op"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 4, {"padNet": "IF1+"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 5, {"padNet": "OUT1+"}),
    ]
    p = tmp_path / "compact.epcb2"
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    pkt = build_design_review_packet(parse_epcb2(p), compact_for_live=True)
    for key in ("board_physical_vitals", "raw_anomaly_radar", "board_engineering_profile"):
        assert key in pkt
    assert len(json.dumps(pkt, ensure_ascii=False, separators=(",", ":")).encode("utf-8")) <= 12 * 1024
