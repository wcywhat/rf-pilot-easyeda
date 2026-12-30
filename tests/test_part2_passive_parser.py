"""Tests for Part 2 Track 1: Unified Passive Value Fallback Chain & Word-Boundary DNP Exclusion."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rf_pilot.engine.circuit_sim import extract_circuit_netlist_from_pcb
from rf_pilot.engine.passive_value_parser import (
    SMD_PACKAGE_CODES,
    extract_passive_value_string,
    is_component_dnp,
    parse_capacitance_farad,
    parse_inductance_henry,
    parse_resistance_ohm,
)
from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance
from rf_pilot.engine.rlc_audit import (
    extract_passive_value_string as rlc_extract_passive_value_string,
    is_component_dnp as rlc_is_component_dnp,
    parse_capacitance_farad as rlc_parse_capacitance_farad,
    parse_inductance_henry as rlc_parse_inductance_henry,
    parse_resistance_ohm as rlc_parse_resistance_ohm,
    run_rlc_parameter_audit,
)
from rf_pilot.engine.sch_semantic_graph import build_cross_page_schematic_graph
from rf_pilot.eprj3.parser import ComponentPrimitive, parse_epcb2


def _comp(designator: str, attrs: dict[str, object]) -> ComponentPrimitive:
    return ComponentPrimitive(
        id=f"id_{designator}",
        ticket=1,
        layer_id=1,
        x=100.0,
        y=100.0,
        angle=0.0,
        designator=designator,
        attrs=dict(attrs),
    )


def _rec(rtype: str, rid: str, ticket: int, data: dict[str, object]) -> str:
    return f'{json.dumps({"type": rtype, "id": rid, "ticket": ticket})}||{json.dumps(data, ensure_ascii=False)}|'


def test_fallback_chain_priority_order_and_chinese_attrs() -> None:
    """Explicit attrs (`Value`/role/ZH) > `Comment` > `Name` > `DeviceName`/`LCSC Part Name`/`Manufacturer Part`."""
    # Tier 1 overrides Comment, Name, MPN
    c1 = _comp("R1", {
        "Value": "4.7k",
        "Comment": "10k",
        "Name": "1k",
        "Manufacturer Part": "FRC0603F3601TS",
    })
    assert extract_passive_value_string(c1, "resistor") == ("4.7k", "Value")
    assert parse_resistance_ohm(c1) == pytest.approx(4700.0)

    # Tier 1 Chinese explicit attribute (`阻值` / `容值` / `感值`)
    r_zh = _comp("R2", {"阻值": "5.1kΩ", "Name": "10k"})
    assert extract_passive_value_string(r_zh, "resistor") == ("5.1kΩ", "阻值")
    assert parse_resistance_ohm(r_zh) == pytest.approx(5100.0)

    c_zh = _comp("C2", {"容值": "22pF", "Comment": "100nF"})
    assert extract_passive_value_string(c_zh, "capacitor") == ("22pF", "容值")
    assert parse_capacitance_farad(c_zh) == pytest.approx(22e-12)

    l_zh = _comp("L2", {"感值": "4.7uH", "Name": "10uH"})
    assert extract_passive_value_string(l_zh, "inductor") == ("4.7uH", "感值")
    assert parse_inductance_henry(l_zh) == pytest.approx(4.7e-6)

    # Tier 2 Comment beats Tier 3 Name and Tier 4 MPN
    c3 = _comp("R3", {"Value": "", "Comment": "8.2k", "Name": "1k", "Manufacturer Part": "RC0402FR-0710KL"})
    assert extract_passive_value_string(c3, "resistor") == ("8.2k", "Comment")
    assert parse_resistance_ohm(c3) == pytest.approx(8200.0)

    # Tier 3 Name beats Tier 4 DeviceName
    c4 = _comp("C4", {"Name": "10p", "DeviceName": '{"name":"C_4"}', "Manufacturer Part": "CC0402JRNPO9BN220"})
    assert extract_passive_value_string(c4, "capacitor") == ("10p", "Name")
    assert parse_capacitance_farad(c4) == pytest.approx(10e-12)

    # Tier 4 Manufacturer Part when Tiers 1-3 absent
    c5 = _comp("R5", {"DeviceName": '{"name":"R_1"}', "Manufacturer Part": "FRC0603F3601TS"})
    assert extract_passive_value_string(c5, "resistor") == ("FRC0603F3601TS", "Manufacturer Part")
    assert parse_resistance_ohm(c5) == pytest.approx(3600.0)

    # Re-exports in rlc_audit match passive_value_parser
    assert rlc_extract_passive_value_string is extract_passive_value_string
    assert rlc_parse_resistance_ohm is parse_resistance_ohm
    assert rlc_parse_capacitance_farad is parse_capacitance_farad
    assert rlc_parse_inductance_henry is parse_inductance_henry
    assert rlc_is_component_dnp is is_component_dnp


def test_name_and_comment_formats_and_smd_package_code_exclusion() -> None:
    """`Name` formats (`8.2k`, `10p`, `550`, `2.2uH`, `0`, `DNP`) parse cleanly while SMD codes never become values."""
    assert parse_resistance_ohm(_comp("R1", {"Name": "8.2k"})) == pytest.approx(8200.0)
    assert parse_resistance_ohm(_comp("R2", {"Name": "550"})) == pytest.approx(550.0)
    assert parse_resistance_ohm(_comp("R3", {"Name": "0"})) == pytest.approx(0.0)
    assert parse_capacitance_farad(_comp("C1", {"Name": "10p"})) == pytest.approx(10e-12)
    assert parse_capacitance_farad(_comp("C2", {"Name": "100n"})) == pytest.approx(100e-9)
    assert parse_capacitance_farad(_comp("C3", {"Name": "2.2n"})) == pytest.approx(2.2e-9)
    assert parse_inductance_henry(_comp("L1", {"Name": "2.2uH"})) == pytest.approx(2.2e-6)
    assert extract_passive_value_string(_comp("C_DNP", {"Name": "DNP"}), "capacitor") == ("DNP", "Name")

    # CRITICAL: Standard SMD package codes in Name/Comment MUST NEVER be parsed as 603 Ohm / 603 pF!
    for pkg_code in sorted(SMD_PACKAGE_CODES):
        r_pkg = _comp("R_PKG", {"Name": pkg_code, "Comment": pkg_code})
        c_pkg = _comp("C_PKG", {"Name": pkg_code, "Comment": pkg_code})
        assert parse_resistance_ohm(r_pkg) is None, f"{pkg_code} falsely parsed as resistance"
        assert parse_capacitance_farad(c_pkg) is None, f"{pkg_code} falsely parsed as capacitance"
        assert extract_passive_value_string(r_pkg, "resistor") == ("", "")

    # When Name/Comment is `0603`, fallback MUST proceed to Tier 4 MPN!
    r_fall = _comp("R_FALL", {"Name": "0603", "Comment": "0603", "Manufacturer Part": "FRC0603F3601TS"})
    assert extract_passive_value_string(r_fall, "resistor") == ("FRC0603F3601TS", "Manufacturer Part")
    assert parse_resistance_ohm(r_fall) == pytest.approx(3600.0)


def test_tier4_eia_and_mpn_codes_by_role() -> None:
    """Decode 4-digit EIA and standard MPN tokens in Tier 4 (`DeviceName`/`LCSC Part Name`/`Manufacturer Part`)."""
    assert parse_resistance_ohm(_comp("R1", {"DeviceName": "FRC0603F3601TS"})) == pytest.approx(3600.0)
    assert parse_resistance_ohm(_comp("R2", {"Manufacturer Part": "RC0402FR-0710KL"})) == pytest.approx(10000.0)
    assert parse_resistance_ohm(_comp("R3", {"LCSC Part Name": "0R"})) == pytest.approx(0.0)
    assert parse_resistance_ohm(_comp("R4", {"LCSC Part Name": "0R0"})) == pytest.approx(0.0)
    assert parse_resistance_ohm(_comp("R5", {"DeviceName": "4R7"})) == pytest.approx(4.7)
    assert parse_capacitance_farad(_comp("C1", {"DeviceName": "104"})) == pytest.approx(100e-9)
    assert parse_capacitance_farad(_comp("C2", {"Manufacturer Part": "CAP-0603-104"})) == pytest.approx(100e-9)
    assert parse_inductance_henry(_comp("L1", {"DeviceName": "2R2"})) == pytest.approx(2.2e-6)
    assert parse_inductance_henry(_comp("L2", {"Manufacturer Part": "IND-0603-2R2"})) == pytest.approx(2.2e-6)


def test_word_boundary_dnp_detection_and_no_false_positives() -> None:
    """Verify word-boundary DNP detection and zero false-matches on part number substrings."""
    positive_cases = [
        {"Value": "DNP"},
        {"Comment": "100nF (DNI)"},
        {"Name": "NC"},
        {"BOM": "NM"},
        {"Value": "NF"},
        {"Comment": "Do Not Populate"},
        {"Name": "不焊"},
        {"Comment": "空贴预留"},
        {"Value": "10k", "Add into BOM": "no"},
        {"Value": "10k", "Add into BOM": "FALSE"},
    ]
    for idx, attrs in enumerate(positive_cases):
        assert is_component_dnp(_comp(f"C_POS_{idx}", attrs)) is True, f"Failed DNP positive: {attrs}"

    # CRITICAL: Never false-match part numbers / engineering words containing NC/NM/NF/NI substrings!
    negative_cases = [
        {"Value": "LM358NC", "Name": "LM358NC"},
        {"Value": "NTC", "Comment": "NTC 10k"},
        {"Value": "INDUCTOR", "Name": "INDUCTOR"},
        {"Value": "SYNC", "Comment": "SYNC_CLK"},
        {"Value": "BNC", "Name": "BNC-50"},
        {"Value": "CONN", "Name": "CONN_4P"},
        {"Value": "INC", "Comment": "INC_ENC"},
        {"Value": "0", "Name": "0", "Add into BOM": "yes"},
    ]
    for idx, attrs in enumerate(negative_cases):
        assert is_component_dnp(_comp(f"U_NEG_{idx}", attrs)) is False, f"False DNP match: {attrs}"


def test_pdn_circuit_sim_rlc_and_semantic_graph_exclude_dnp(tmp_path: Path) -> None:
    """DNP capacitors/resistors (`Name='DNP'`, `Comment='DNI'`, `Add into BOM='no'`) are excluded across all engines."""
    pcb_p = tmp_path / "dnp_and_name_board.epcb2"
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"dnp-part2","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "u1", 2, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F103C8T6"}}),
        _rec("COMPONENT", "c_pop", 3, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "Name": "100n"}}),
        _rec("COMPONENT", "c_dnp_name", 4, {"layerId": 1, "x": 250, "y": 100, "angle": 0, "attrs": {"Designator": "C16", "Name": "DNP"}}),
        _rec("COMPONENT", "c_dnp_bom", 5, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "C17", "Value": "10uF", "Add into BOM": "no"}}),
        _rec("COMPONENT", "r_pop", 6, {"layerId": 1, "x": 400, "y": 100, "angle": 0, "attrs": {"Designator": "R1", "Name": "8.2k"}}),
        _rec("COMPONENT", "r_dnp", 7, {"layerId": 1, "x": 450, "y": 100, "angle": 0, "attrs": {"Designator": "R2", "Comment": "Do Not Populate", "Value": "1k"}}),
        _rec("COMPONENT", "c_filt", 8, {"layerId": 1, "x": 500, "y": 100, "angle": 0, "attrs": {"Designator": "C2", "Name": "10n"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 10, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","p2"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_pop","1","p1"]', 12, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_pop","2","p2"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp_name","1","p1"]', 14, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp_name","2","p2"]', 15, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp_bom","1","p1"]', 16, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","c_dnp_bom","2","p2"]', 17, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","r_pop","1","p1"]', 18, {"padNet": "SIG_IN"}),
        _rec("PAD_NET", '["PAD_NET","r_pop","2","p2"]', 19, {"padNet": "SIG_OUT"}),
        _rec("PAD_NET", '["PAD_NET","r_dnp","1","p1"]', 20, {"padNet": "SIG_OUT"}),
        _rec("PAD_NET", '["PAD_NET","r_dnp","2","p2"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_filt","1","p1"]', 22, {"padNet": "SIG_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_filt","2","p2"]', 23, {"padNet": "GND"}),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(pcb_p)

    # 1) RLC audit has zero PASSIVE_VALUE_MISSING
    rlc_findings = run_rlc_parameter_audit(doc, {})
    assert not any(f.code == "PASSIVE_VALUE_MISSING" for f in rlc_findings)

    # 2) PDN excludes C16 and C17, keeps only C1 (100nF, not inferred)
    pdn = analyze_pdn_impedance(doc, power_net="3V3")
    pdn_caps = pdn["rails"]["3V3"]["capacitors"]
    assert [c["designator"] for c in pdn_caps] == ["C1"]
    assert pdn_caps[0]["value_inferred"] is False
    assert pdn_caps[0]["c_nom_f"] == pytest.approx(100e-9)

    # 3) circuit_sim excludes R2 (DNP) and parses R1=8.2k + C2=10nF
    nl = extract_circuit_netlist_from_pcb(pcb_p, input_net="SIG_IN", output_net="SIG_OUT")
    refs = {el["ref"]: el for el in nl["netlist"]}
    assert set(refs.keys()) == {"R1", "C2"}
    assert refs["R1"]["value"] == pytest.approx(8200.0)
    assert refs["C2"]["value"] == pytest.approx(10e-9)

    # 4) sch_semantic_graph excludes DNP devices C16, C17, R2
    graph = build_cross_page_schematic_graph(doc)
    assert "C1" in graph.devices and "R1" in graph.devices and "C2" in graph.devices
    assert "C16" not in graph.devices and "C17" not in graph.devices and "R2" not in graph.devices
