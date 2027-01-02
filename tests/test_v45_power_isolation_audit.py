"""Comprehensive unit & integration tests for v4.5 Power & Isolation Audit deliverables.

Covers:
1. Galvanic isolation component detection & ground-split whitelist (`is_isolated_component`,
   `find_isolation_boundaries`, `grounding_si.audit_multi_domain_grounding`).
2. Diode `SMA`/`SMB`/`SMC` (`DO-214AC/AB/AA`) vs RF coaxial `SMA` connector discriminator
   (`is_diode_not_rf_sma`, `rf_chain.discover_rf_chains`, `analog_dfm_audit`).
3. Same-bus capacitor voltage-rating cliff check (`parse_capacitor_voltage_v`,
   `check_same_net_cap_voltage_cliff` -> `CAP_SAME_RAIL_VOLTAGE_CLIFF`).
4. Discrete power MOSFET / IGBT thermal assessment (`classify_power_switch_thermal_devices`,
   `thermal_mcad.audit_board_thermals`).
5. Schematic multi-label same-wire detection (`detect_sch_multi_label_same_wire`,
   `sch_pcb_parity.audit_sch_pcb_parity` -> `SCH_MULTI_LABEL_SAME_WIRE`).
6. Optional real-board smoke verification on `three_phase_bridge.epro2`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.analog_dfm_audit import check_dfm_hand_solder_and_testability
from rf_pilot.engine.audit_board import _summarize_rf
from rf_pilot.engine.grounding_si import audit_multi_domain_grounding, classify_grounding_topology
from rf_pilot.engine.power_isolation_audit import (
    RULE_CAP_VOLTAGE_CLIFF,
    RULE_ISOLATED_GROUND_BOUNDARY,
    RULE_SCH_MULTI_LABEL_SAME_WIRE,
    RULE_SCH_POWER_GROUND_SHORT_SAME_WIRE,
    check_same_net_cap_voltage_cliff,
    classify_isolation_kind,
    detect_sch_multi_label_same_wire,
    find_isolation_boundaries,
    is_diode_not_rf_sma,
    is_isolated_component,
    parse_capacitor_voltage_v,
)
from rf_pilot.engine.rf_chain import _is_rf_connector, discover_rf_chains
from rf_pilot.engine.sch_pcb_parity import RULE_SCH_PCB_NETLIST_MISMATCH, audit_sch_pcb_parity
from rf_pilot.engine.thermal_mcad import audit_board_thermals
from rf_pilot.eprj3.parser import ComponentPrimitive, parse_epcb2


THREE_PHASE_EPRO2 = (
    Path(__file__).resolve().parents[2]
    / "output"
    / "v45_verify"
    / "00_original"
    / "three_phase_bridge"
    / "three_phase_bridge.epro2"
)


def _rec(rec_type: str, rec_id: str, ticket: int, data: dict[str, Any]) -> str:
    outer = {"type": rec_type, "id": rec_id, "ticket": ticket, "client": "t"}
    return f"{json.dumps(outer, separators=(',', ':'))}||{json.dumps(data, separators=(',', ':'))}|"


def _mk_comp(
    des: str,
    attrs: dict[str, Any] | None = None,
    *,
    cid: str = "c1",
    x: float = 100.0,
    y: float = 100.0,
) -> ComponentPrimitive:
    merged = {"Designator": des, **(attrs or {})}
    return ComponentPrimitive(id=cid, ticket=1, layer_id=1, x=x, y=y, angle=0.0, designator=des, attrs=merged)


def _write_pcb(tmp_path: Path, name: str, records: list[str]) -> Path:
    base = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"u1","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
    ]
    p = tmp_path / name
    p.write_text("\n".join(base + records) + "\n", encoding="utf-8")
    return p


# ---------------------------------------------------------------------------
# Deliverable 1: Galvanic Isolation Whitelist & Ground-Split Audit
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(
    ("des", "attrs", "expected_kind"),
    [
        ("U1", {"DeviceName": "UCC21520DWR", "LCSC Part Name": "隔离式双通道栅极驱动器"}, "isolated_gate_driver"),
        ("U2", {"Manufacturer Part": "SI8233BB-D-IS1"}, "isolated_gate_driver"),
        ("U3", {"DeviceName": "ISO5852S"}, "isolated_gate_driver"),
        ("U4", {"Manufacturer Part": "ADuM4121ARIZ"}, "isolated_gate_driver"),
        ("U5", {"DeviceName": "NSI6602BD-DSWR"}, "isolated_gate_driver"),
        ("U6", {"DeviceName": "BTD5350MCWR"}, "isolated_gate_driver"),
        ("U7", {"Manufacturer Part": "1EDI20H12AH"}, "isolated_gate_driver"),
        ("U8", {"Manufacturer Part": "2EDF7275K"}, "isolated_gate_driver"),
        ("U9", {"Manufacturer Part": "ACPL-332J"}, "isolated_gate_driver"),
        ("U10", {"DeviceName": "TLP350"}, "isolated_gate_driver"),
        ("U11", {"DeviceName": "HCPL-3120"}, "isolated_gate_driver"),
        ("OP1", {"DeviceName": "PC817C"}, "optocoupler"),
        ("OP2", {"DeviceName": "LTV-817S"}, "optocoupler"),
        ("OP3", {"DeviceName": "TLP291-4"}, "optocoupler"),
        ("OP4", {"DeviceName": "6N137M"}, "optocoupler"),
        ("OP5", {"DeviceName": "MOC3063M"}, "optocoupler"),
        ("OP6", {"DeviceName": "FOD817A"}, "optocoupler"),
        ("OP7", {"DeviceName": "PS2501-1"}, "optocoupler"),
        ("U12", {"DeviceName": "ADuM1401ARWZ"}, "digital_isolator"),
        ("U13", {"DeviceName": "ISO7741DWR"}, "digital_isolator"),
        ("U14", {"DeviceName": "ISO6721DWR"}, "digital_isolator"),
        ("U15", {"DeviceName": "CA-IS3741HW"}, "digital_isolator"),
        ("U16", {"DeviceName": "NSI8241W1-DSWR"}, "digital_isolator"),
        ("U17", {"DeviceName": "Si8642BB-B-IS"}, "digital_isolator"),
        ("U18", {"DeviceName": "MAX14931FASE+"}, "digital_isolator"),
        ("U19", {"DeviceName": "B1515S-1WR3_C18212314", "FootprintName": "PWRM-TH_BXXXXS-1WR3"}, "isolated_dcdc"),
        ("U20", {"DeviceName": "B0505S-1WR3"}, "isolated_dcdc"),
        ("U21", {"DeviceName": "F0505S-1WR3"}, "isolated_dcdc"),
        ("U22", {"DeviceName": "WRB2405S-3WR3"}, "isolated_dcdc"),
        ("U23", {"DeviceName": "URB1205YMD-6WR3"}, "isolated_dcdc"),
        ("U24", {"DeviceName": "IB0505S-1WR3"}, "isolated_dcdc"),
        ("U25", {"Manufacturer": "MORNSUN", "DeviceName": "QA05C", "Description": "隔离电源模块"}, "isolated_dcdc"),
    ],
)
def test_is_isolated_component_universal_families(des: str, attrs: dict[str, Any], expected_kind: str) -> None:
    comp = _mk_comp(des, attrs)
    assert is_isolated_component(comp) is True
    assert classify_isolation_kind(comp) == expected_kind


def test_non_isolator_and_transformer_isolation_detection() -> None:
    mcu = _mk_comp("U1", {"DeviceName": "STM32F405RGT6", "Description": "Optional crystal"})
    assert is_isolated_component(mcu) is False
    # Transformer bridging GND_PRI and GND_SEC is recognized via pin domains
    xfmr = _mk_comp("T1", {"DeviceName": "EE25_FLYBACK"}, cid="t1")
    pins = {"t1": {"1": "SW_PRI", "2": "GND_PRI", "3": "VOUT_SEC", "4": "GND_SEC"}}
    assert is_isolated_component(xfmr, comp_pins=pins) is True
    assert classify_isolation_kind(xfmr, comp_pins=pins) == "isolation_transformer"
    # Testpoint TP1 must NOT match transformer T*
    tp = _mk_comp("TP1", {"DeviceName": "Test-Point"}, cid="tp1")
    assert is_isolated_component(tp) is False


def test_isolated_gate_driver_ground_split_downgraded_to_info_while_non_isolated_remains_critical(tmp_path: Path) -> None:
    # 1. Isolated gate driver UCC21520 + B1515S bridging GND <-> PGND (with SW1 switch node)
    p_iso = _write_pcb(tmp_path, "iso_driver.epcb2", [
        _rec("COMPONENT", "u_mcu", 10, {"layerId": 1, "x": 100, "y": 200, "angle": 0, "attrs": {"Designator": "U0", "DeviceName": "STM32G431"}}),
        _rec("COMPONENT", "u_drv", 11, {"layerId": 1, "x": 400, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "UCC21520DWR"}}),
        _rec("COMPONENT", "u_dc", 12, {"layerId": 1, "x": 550, "y": 200, "angle": 0, "attrs": {"Designator": "U5", "DeviceName": "B1515S-1WR3"}}),
        _rec("COMPONENT", "q_lo", 13, {"layerId": 1, "x": 700, "y": 200, "angle": 0, "attrs": {"Designator": "Q8", "DeviceName": "IRFB4110PBF"}}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","1","m1"]', 20, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","2","m2"]', 21, {"padNet": "INA1"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","1","d1"]', 22, {"padNet": "INA1"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","4","d4"]', 23, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","9","d9"]', 24, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","14","d14"]', 25, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","u_dc","1","p1"]', 26, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","u_dc","3","p3"]', 27, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","q_lo","2","q2"]', 28, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","q_lo","3","q3"]', 29, {"padNet": "PGND"}),
    ])
    doc_iso = parse_epcb2(p_iso)
    bounds = find_isolation_boundaries(doc_iso)
    assert ("GND", "PGND") in bounds["boundaries"]
    issues_iso = audit_multi_domain_grounding(doc_iso)
    assert not any(i.code == "SPLIT_GROUND_UNBRIDGED_FLOATING" for i in issues_iso)
    info_hits = [i for i in issues_iso if i.code == RULE_ISOLATED_GROUND_BOUNDARY]
    assert len(info_hits) == 1
    assert info_hits[0].severity == "INFO"
    assert "U1" in info_hits[0].designators
    assert "爬电距离" in info_hits[0].message
    assert "0Ω" not in info_hits[0].message
    topo = classify_grounding_topology(doc_iso)
    assert topo["architecture"] == "isolated_split_ground"

    # 2. Genuine non-isolated AGND/DGND split without bridge -> MUST STILL emit CRITICAL!
    p_noniso = _write_pcb(tmp_path, "noniso_split.epcb2", [
        _rec("COMPONENT", "u_mcu", 10, {"layerId": 1, "x": 100, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F405"}}),
        _rec("COMPONENT", "u_dac", 11, {"layerId": 1, "x": 500, "y": 200, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "MCP4921"}}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","1","m1"]', 20, {"padNet": "DGND"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","2","m2"]', 21, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","u_dac","1","d1"]', 22, {"padNet": "AGND"}),
        _rec("PAD_NET", '["PAD_NET","u_dac","2","d2"]', 23, {"padNet": "SPI_MOSI"}),
    ])
    issues_noniso = audit_multi_domain_grounding(parse_epcb2(p_noniso))
    crit = [i for i in issues_noniso if i.code == "SPLIT_GROUND_UNBRIDGED_FLOATING"]
    assert len(crit) == 1 and crit[0].severity == "CRITICAL"


# ---------------------------------------------------------------------------
# Deliverable 2: Diode SMA/SMB/SMC vs RF Coaxial SMA Connector
# ---------------------------------------------------------------------------

def test_is_diode_not_rf_sma_discriminates_diodes_from_coax_connectors(tmp_path: Path) -> None:
    ss14 = _mk_comp("D1", {"DeviceName": "SS14_C7420316", "Manufacturer Part": "SS14", "FootprintName": "SMA_L4.3-W2.6-LS5.0-FD", "Supplier Footprint": "SMA(DO-214AC)"})
    smbj = _mk_comp("TVS1", {"DeviceName": "SMBJ15A", "FootprintName": "SMB"})
    m7 = _mk_comp("VD2", {"DeviceName": "M7", "FootprintName": "SMA"})
    zener = _mk_comp("ZD1", {"DeviceName": "BZT52C5V1", "FootprintName": "SOD-123"})
    bare_2pin = _mk_comp("U99", {"DeviceName": "GENERIC_RECT", "FootprintName": "SMA"})

    assert is_diode_not_rf_sma(ss14, pad_count=2) is True
    assert is_diode_not_rf_sma(smbj, pad_count=2) is True
    assert is_diode_not_rf_sma(m7, pad_count=2) is True
    assert is_diode_not_rf_sma(zener, pad_count=2) is True
    assert is_diode_not_rf_sma(bare_2pin, pad_count=2, pin_nets={"1": "NETA", "2": "NETB"}) is True
    assert _is_rf_connector(ss14, "SS14_C7420316", pin_nets={"1": "A", "2": "B"}) is False

    # Genuine RF SMA coaxial connectors MUST STILL match as RF connectors (even named U3!)
    rf_j1 = _mk_comp("J1", {"DeviceName": "SMA-KWE", "FootprintName": "SMA-KWE_5P"})
    rf_u3 = _mk_comp("U3", {"DeviceName": "SMA-KE", "FootprintName": "CONN-TH_SMA-KE"})
    rf_p1 = _mk_comp("P1", {"DeviceName": "SMA-J-P-H-ST-EM1", "FootprintName": "SMA_EDGE_LAUNCH"})
    rf_2p_gnd = _mk_comp("J2", {"DeviceName": "SMA", "FootprintName": "SMA"})
    for c in (rf_j1, rf_u3, rf_p1):
        assert is_diode_not_rf_sma(c, pad_count=5, pin_nets={"1": "RF_IN", "2": "GND", "3": "GND", "4": "GND", "5": "GND"}) is False
        assert _is_rf_connector(c, c.attrs["DeviceName"], pin_nets={"1": "RF_IN", "2": "GND"}) is True
    assert is_diode_not_rf_sma(rf_2p_gnd, pad_count=2, pin_nets={"1": "RF_OUT", "2": "GND"}) is False
    assert _is_rf_connector(rf_2p_gnd, "SMA", pin_nets={"1": "RF_OUT", "2": "GND"}) is True

    # Integration: PCB with ONLY SS14 SMA diodes must yield is_rf_board=False and zero diode RF silkscreen warnings
    p_diode = _write_pcb(tmp_path, "diode_sma_board.epcb2", [
        _rec("COMPONENT", "d_1", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "D1", "DeviceName": "SS14_C7420316", "Manufacturer Part": "SS14", "FootprintName": "SMA_L4.3-W2.6-LS5.0-FD"}}),
        _rec("PAD_NET", '["PAD_NET","d_1","1","p1"]', 11, {"padNet": "GATE1"}),
        _rec("PAD_NET", '["PAD_NET","d_1","2","p2"]', 12, {"padNet": "DRV1"}),
    ])
    doc_d = parse_epcb2(p_diode)
    assert discover_rf_chains(doc_d)["detected_connectors"] == []
    assert _summarize_rf(doc_d)["is_rf_board"] is False
    dfm_issues = check_dfm_hand_solder_and_testability(doc_d)
    assert not any("D1" in it.designators and it.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING" for it in dfm_issues)


# ---------------------------------------------------------------------------
# Deliverable 3: Same-Bus Capacitor Voltage-Rating Cliff Check
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(
    ("attrs", "expected_v"),
    [
        ({"Voltage": "100V"}, 100.0),
        ({"Rated Voltage": "63VDC"}, 63.0),
        ({"Voltage Rating": "200V"}, 200.0),
        ({"Value": "100nF 50V"}, 50.0),
        ({"Manufacturer Part": "CC0603KRX7R9BB104"}, 50.0),
        ({"Manufacturer Part": "CC0603KRX7R8BB104"}, 25.0),
        ({"Manufacturer Part": "CC0603KRX7R7BB104"}, 16.0),
        ({"Manufacturer Part": "CC0603KRX7R0BB103"}, 100.0),
        ({"Manufacturer Part": "CC0805KRX7RABB102"}, 200.0),
        ({"Manufacturer Part": "CC0805KRX7RBBB102"}, 250.0),
        ({"Manufacturer Part": "GRM188R71H104KA93D"}, 50.0),
        ({"Manufacturer Part": "GRM21BR72A105KA01L"}, 100.0),
        ({"Manufacturer Part": "GRM31CR72E104KW03L"}, 250.0),
        ({"Manufacturer Part": "CL10A105KB8NNNC"}, 50.0),
        ({"Manufacturer Part": "CL31B105KCHNNNE"}, 100.0),
        ({"Manufacturer Part": "1206CG102J201NT"}, 200.0),
        ({"Manufacturer Part": "0805B104K101NT"}, 100.0),
        ({"Manufacturer Part": "0603B104K500NT"}, 50.0),
        ({"Manufacturer Part": "0603B105K250NT"}, 25.0),
        ({"Manufacturer Part": "0603B105K160NT"}, 16.0),
        ({"Manufacturer Part": "1206CG101J501NT"}, 500.0),
        ({"Manufacturer Part": "1206CG101J102NT"}, 1000.0),
    ],
)
def test_parse_capacitor_voltage_v_mpn_and_attrs(attrs: dict[str, Any], expected_v: float) -> None:
    comp = _mk_comp("C1", attrs)
    assert parse_capacitor_voltage_v(comp) == pytest.approx(expected_v)


def test_same_net_cap_voltage_cliff_flags_weak_links_and_skips_safe_rails_and_dnp(tmp_path: Path) -> None:
    p = _write_pcb(tmp_path, "cap_cliff.epcb2", [
        # BUS1+ has 200V cap (MPN only) + 50V cap (Yageo MPN only) -> MUST flag WARNING
        _rec("COMPONENT", "c1", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "Manufacturer Part": "1206CG102J201NT"}}),
        _rec("COMPONENT", "c2", 11, {"layerId": 1, "x": 150, "y": 100, "angle": 0, "attrs": {"Designator": "C2", "Manufacturer Part": "CC0603KRX7R9BB104"}}),
        _rec("PAD_NET", '["PAD_NET","c1","1","p1"]', 12, {"padNet": "BUS1+"}),
        _rec("PAD_NET", '["PAD_NET","c1","2","p2"]', 13, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","c2","1","p3"]', 14, {"padNet": "BUS1+"}),
        _rec("PAD_NET", '["PAD_NET","c2","2","p4"]', 15, {"padNet": "PGND"}),
        # 5V rail has 50V + 25V -> safe (>2x 5V), MUST NOT flag
        _rec("COMPONENT", "c3", 20, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "C3", "Voltage Rating": "50V"}}),
        _rec("COMPONENT", "c4", 21, {"layerId": 1, "x": 250, "y": 100, "angle": 0, "attrs": {"Designator": "C4", "Voltage Rating": "25V"}}),
        _rec("PAD_NET", '["PAD_NET","c3","1","p5"]', 22, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c3","2","p6"]', 23, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c4","1","p7"]', 24, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c4","2","p8"]', 25, {"padNet": "GND"}),
        # BUS2+ has 100V + DNP 16V -> DNP skipped, MUST NOT flag
        _rec("COMPONENT", "c5", 30, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "C5", "Voltage Rating": "100V"}}),
        _rec("COMPONENT", "c6", 31, {"layerId": 1, "x": 350, "y": 100, "angle": 0, "attrs": {"Designator": "C6", "Voltage Rating": "16V", "Value": "DNP"}}),
        _rec("PAD_NET", '["PAD_NET","c5","1","p9"]', 32, {"padNet": "BUS2+"}),
        _rec("PAD_NET", '["PAD_NET","c5","2","p10"]', 33, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","c6","1","p11"]', 34, {"padNet": "BUS2+"}),
        _rec("PAD_NET", '["PAD_NET","c6","2","p12"]', 35, {"padNet": "PGND"}),
    ])
    findings = check_same_net_cap_voltage_cliff(parse_epcb2(p))
    assert len(findings) == 1
    f = findings[0]
    assert f.code == RULE_CAP_VOLTAGE_CLIFF
    assert f.severity == "WARNING"
    assert f.net_name == "BUS1+"
    assert "C2" in f.designators and "C1" in f.designators
    assert f.metrics["max_rated_v"] == 200.0 and f.metrics["min_rated_v"] == 50.0


# ---------------------------------------------------------------------------
# Deliverable 4: Power MOSFET / IGBT Thermal Assessment
# ---------------------------------------------------------------------------

def test_power_mosfet_and_igbt_evaluated_in_thermal_audit_excluding_small_signal_sot23(tmp_path: Path) -> None:
    p = _write_pcb(tmp_path, "mosfet_thermal.epcb2", [
        _rec("LINE", "o1", 3, {"layerId": 11, "startX": 0, "startY": 0, "endX": 2000, "endY": 0, "width": 5}),
        _rec("LINE", "o2", 4, {"layerId": 11, "startX": 2000, "startY": 0, "endX": 2000, "endY": 1500, "width": 5}),
        _rec("LINE", "o3", 5, {"layerId": 11, "startX": 2000, "startY": 1500, "endX": 0, "endY": 1500, "width": 5}),
        _rec("LINE", "o4", 6, {"layerId": 11, "startX": 0, "startY": 1500, "endX": 0, "endY": 0, "width": 5}),
        # Half-bridge power MOSFETs Q1 (high-side TO-220) + Q2 (low-side TO-220)
        _rec("COMPONENT", "q1", 10, {"layerId": 1, "x": 400, "y": 500, "angle": 0, "attrs": {"Designator": "Q1", "DeviceName": "IRFB4110PBF", "FootprintName": "TO-220-3", "LCSC Part Name": "耐压:100V 电流:180A"}}),
        _rec("COMPONENT", "q2", 11, {"layerId": 1, "x": 700, "y": 500, "angle": 0, "attrs": {"Designator": "Q2", "DeviceName": "IRFB4110PBF", "FootprintName": "TO-220-3", "LCSC Part Name": "耐压:100V 电流:180A"}}),
        # Discrete IGBT Q3 (TO-247)
        _rec("COMPONENT", "q3", 12, {"layerId": 1, "x": 1000, "y": 500, "angle": 0, "attrs": {"Designator": "Q3", "DeviceName": "IKW40N120H3", "FootprintName": "TO-247-3"}}),
        # Small-signal SOT-23 MOSFET Q9 (2N7002) -> MUST NOT be treated as high-power thermal device
        _rec("COMPONENT", "q9", 13, {"layerId": 1, "x": 1300, "y": 500, "angle": 0, "attrs": {"Designator": "Q9", "DeviceName": "2N7002", "FootprintName": "SOT-23-3"}}),
        _rec("PAD_NET", '["PAD_NET","q1","1","q1g"]', 20, {"padNet": "G_HI"}),
        _rec("PAD_NET", '["PAD_NET","q1","2","q1d"]', 21, {"padNet": "BUS1+"}),
        _rec("PAD_NET", '["PAD_NET","q1","3","q1s"]', 22, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","q2","1","q2g"]', 23, {"padNet": "G_LO"}),
        _rec("PAD_NET", '["PAD_NET","q2","2","q2d"]', 24, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","q2","3","q2s"]', 25, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","q3","1","q3g"]', 26, {"padNet": "G_IGBT"}),
        _rec("PAD_NET", '["PAD_NET","q3","2","q3c"]', 27, {"padNet": "HV_48V"}),
        _rec("PAD_NET", '["PAD_NET","q3","3","q3e"]', 28, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","q9","1","q9g"]', 29, {"padNet": "LED_EN"}),
        _rec("PAD_NET", '["PAD_NET","q9","2","q9s"]', 30, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","q9","3","q9d"]', 31, {"padNet": "LED_K"}),
    ])
    doc = parse_epcb2(p)
    rep = audit_board_thermals(doc)
    assert rep.power_components_evaluated == 3
    by_des = {pr.designator: pr for pr in rep.profiles}
    assert set(by_des.keys()) == {"Q1", "Q2", "Q3"}
    assert by_des["Q1"].regulator_kind == "power_mosfet" and by_des["Q1"].package_family == "TO-220"
    assert by_des["Q3"].regulator_kind == "power_igbt" and by_des["Q3"].package_family == "TO-247 / TO-264"
    assert by_des["Q1"].p_diss_w > 0.1 and by_des["Q1"].tj_c > 25.0

    # High-current user override must trigger THERMAL_RUNAWAY_RISK
    rep_hot = audit_board_thermals(doc, rail_load_overrides_ma={"Q1": 25000.0})
    assert any(i.code == "THERMAL_RUNAWAY_RISK" and "Q1" in i.designators for i in rep_hot.issues)


# ---------------------------------------------------------------------------
# Deliverable 5: Multi-Label Same-Wire Detection in SCH<->PCB Parity
# ---------------------------------------------------------------------------

def test_sch_pcb_parity_resolves_multi_label_same_wire_without_false_mismatch(tmp_path: Path) -> None:
    proj = tmp_path / "multi_lbl_proj"
    (proj / "library").mkdir(parents=True)
    (proj / "sch" / "S1").mkdir(parents=True)
    (proj / "pcb").mkdir(parents=True)

    # Minimal 2-pin symbol for R1 and C1
    lib_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_2p", "client": "t"}),
        _rec("META", "META", 2, {"title": "TWO_PIN", "docType": 1}),
        _rec("PIN", "pin1", 3, {"x": -10, "y": 0, "length": 10, "rotation": 180}),
        _rec("ATTR", "pa1", 4, {"parentId": "pin1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "pa2", 5, {"parentId": "pin1", "key": "Pin Name", "value": "1"}),
        _rec("PIN", "pin2", 6, {"x": 10, "y": 0, "length": 10, "rotation": 0}),
        _rec("ATTR", "pa3", 7, {"parentId": "pin2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "pa4", 8, {"parentId": "pin2", "key": "Pin Name", "value": "2"}),
    ]
    (proj / "library" / "sym.elib2").write_text("\n".join(lib_lines) + "\n", encoding="utf-8")

    # Schematic: C1 pin1 at (100, 100) touches wire w1 carrying BOTH 'SW1' and 'VSSA1' NET ATTRs;
    # R1 pin1 at (300, 100) touches wire w2 labeled ONLY 'VSSA1' (transitively aliased to 'SW1');
    # R1 pin2 at (340, 100) touches wire w3 labeled 'SIG_OK'.
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg1", "client": "t"}),
        _rec("META", "META", 2, {"title": "Main"}),
        _rec("COMPONENT", "sc1", 10, {"x": 120, "y": 100, "rotation": 0, "isMirror": False, "attrs": {"Designator": "C1", "Symbol": "sym_2p"}}),
        _rec("COMPONENT", "sr1", 11, {"x": 320, "y": 100, "rotation": 0, "isMirror": False, "attrs": {"Designator": "R1", "Symbol": "sym_2p"}}),
        _rec("WIRE", "w1", 20, {}),
        _rec("LINE", "l1", 21, {"lineGroup": "w1", "startX": 80, "startY": 100, "endX": 110, "endY": 100}),
        _rec("ATTR", "wn1a", 22, {"parentId": "w1", "key": "NET", "value": "SW1"}),
        _rec("ATTR", "wn1b", 23, {"parentId": "w1", "key": "NET", "value": "VSSA1"}),
        _rec("WIRE", "w1b", 24, {}),
        _rec("LINE", "l1b", 25, {"lineGroup": "w1b", "startX": 130, "startY": 100, "endX": 160, "endY": 100}),
        _rec("ATTR", "wn1c", 26, {"parentId": "w1b", "key": "NET", "value": "VDDA1"}),
        _rec("WIRE", "w2", 30, {}),
        _rec("LINE", "l2", 31, {"lineGroup": "w2", "startX": 280, "startY": 100, "endX": 310, "endY": 100}),
        _rec("ATTR", "wn2", 32, {"parentId": "w2", "key": "NET", "value": "VSSA1"}),
        _rec("WIRE", "w3", 33, {}),
        _rec("LINE", "l3", 34, {"lineGroup": "w3", "startX": 330, "startY": 100, "endX": 360, "endY": 100}),
        _rec("ATTR", "wn3", 35, {"parentId": "w3", "key": "NET", "value": "SIG_OK"}),
    ]
    (proj / "sch" / "S1" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    # PCB uses 'SW1' for BOTH C1.1 and R1.1 (EasyEDA netlist merge choice)
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb1", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "pc1", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1"}}),
        _rec("COMPONENT", "pr1", 11, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "R1"}}),
        _rec("PAD_NET", '["PAD_NET","pc1","1","pp1"]', 12, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","pc1","2","pp2"]', 13, {"padNet": "VDDA1"}),
        _rec("PAD_NET", '["PAD_NET","pr1","1","pp3"]', 14, {"padNet": "SW1"}),
        _rec("PAD_NET", '["PAD_NET","pr1","2","pp4"]', 15, {"padNet": "SIG_OK"}),
    ]
    pcb_p = proj / "pcb" / "board.epcb2"
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    (proj / "demo.eprj3").write_text("{}", encoding="utf-8")

    res = audit_sch_pcb_parity(proj)
    assert res["available"] is True
    assert res["status"] == "matched"
    assert res["mismatch_count"] == 0
    assert not any(f["code"] == RULE_SCH_PCB_NETLIST_MISMATCH for f in res["findings"])
    ml_findings = [f for f in res["findings"] if f["code"] == RULE_SCH_MULTI_LABEL_SAME_WIRE]
    assert len(ml_findings) == 1
    assert ml_findings[0]["severity"] == "INFO"
    assert set(ml_findings[0]["metrics"]["labels"]) == {"SW1", "VSSA1"}
    assert "C1.1" in ml_findings[0]["metrics"]["affected_pins"]
    assert "R1.1" in ml_findings[0]["metrics"]["affected_pins"]

    # Negative check: genuine mismatch on R1.2 ('SIG_OK' vs 'WRONG_NET') MUST STILL emit CRITICAL!
    pcb_bad_lines = [ln.replace('"SIG_OK"', '"WRONG_NET"') for ln in pcb_lines]
    pcb_p.write_text("\n".join(pcb_bad_lines) + "\n", encoding="utf-8")
    res_bad = audit_sch_pcb_parity(proj)
    assert res_bad["mismatch_count"] == 1
    assert res_bad["mismatches"][0]["kind"] == "named_net_mismatch"
    assert any(f["code"] == RULE_SCH_PCB_NETLIST_MISMATCH and f["severity"] == "CRITICAL" for f in res_bad["findings"])


def test_detect_sch_multi_label_touching_wires_case(tmp_path: Path) -> None:
    """Detect Case B: two geometrically touching wires carrying distinct named net labels."""
    from rf_pilot.eprj3.sch_parser import parse_esch2

    sch_p = tmp_path / "touch.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg_t", "client": "t"}),
        _rec("META", "META", 2, {"title": "Touch"}),
        _rec("WIRE", "wa", 10, {}),
        _rec("LINE", "la", 11, {"lineGroup": "wa", "startX": 0, "startY": 0, "endX": 50, "endY": 0}),
        _rec("ATTR", "na", 12, {"parentId": "wa", "key": "NET", "value": "NET_ALPHA"}),
        _rec("WIRE", "wb", 13, {}),
        _rec("LINE", "lb", 14, {"lineGroup": "wb", "startX": 50, "startY": 0, "endX": 100, "endY": 0}),
        _rec("ATTR", "nb", 15, {"parentId": "wb", "key": "NET", "value": "NET_BETA"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    alias_map, groups = detect_sch_multi_label_same_wire([parse_esch2(sch_p)])
    assert alias_map["NET_ALPHA"] == {"NET_ALPHA", "NET_BETA"}
    assert alias_map["NET_BETA"] == {"NET_ALPHA", "NET_BETA"}
    assert len(groups) == 1 and set(groups[0]["labels"]) == {"NET_ALPHA", "NET_BETA"}


# ---------------------------------------------------------------------------
# Real-Board Smoke Verification on three_phase_bridge.epro2 (if present)
# ---------------------------------------------------------------------------

@pytest.mark.skipif(not THREE_PHASE_EPRO2.is_file(), reason="three_phase_bridge.epro2 fixture not present")
def test_three_phase_bridge_real_board_all_five_deliverables() -> None:
    doc = parse_epcb2(THREE_PHASE_EPRO2)

    # 1. Isolated ground boundary: NO CRITICAL SPLIT_GROUND_UNBRIDGED_FLOATING, INFO boundary detected
    gnd_issues = audit_multi_domain_grounding(doc)
    assert not any(i.code == "SPLIT_GROUND_UNBRIDGED_FLOATING" and i.severity == "CRITICAL" for i in gnd_issues)
    assert not any("0Ω" in i.message for i in gnd_issues)
    iso_hits = [i for i in gnd_issues if i.code == RULE_ISOLATED_GROUND_BOUNDARY]
    assert iso_hits and all(i.severity == "INFO" for i in iso_hits)

    # 2. SS14 diodes NOT flagged as RF coaxial connectors; is_rf_board=False
    assert discover_rf_chains(doc)["detected_connectors"] == []
    assert _summarize_rf(doc)["is_rf_board"] is False
    dfm_issues = check_dfm_hand_solder_and_testability(doc)
    assert not any(
        it.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING" and "射频同轴接口" in it.message
        for it in dfm_issues
    )

    # 3. Same-bus cap voltage cliff flags C30/C43/C45 (50V) on BUS1+/BUS2+/BUS3+
    cliff_issues = check_same_net_cap_voltage_cliff(doc)
    cliff_by_net = {f.net_name: f for f in cliff_issues}
    assert {"BUS1+", "BUS2+", "BUS3+"} <= set(cliff_by_net.keys())
    assert "C30" in cliff_by_net["BUS1+"].designators
    assert "C43" in cliff_by_net["BUS2+"].designators
    assert "C45" in cliff_by_net["BUS3+"].designators

    # 4. Thermal evaluates all 6 IRFB4110PBF MOSFETs
    th = audit_board_thermals(doc)
    assert th.power_components_evaluated >= 6
    assert {"Q1", "Q2", "Q3", "Q4", "Q7", "Q8"} <= {pr.designator for pr in th.profiles}

    # 5. SCH<->PCB parity reports 0 mismatches and records SCH_MULTI_LABEL_SAME_WIRE for SW1/VSSA1..SW3/VSSA3
    par = audit_sch_pcb_parity(doc)
    assert par["mismatch_count"] == 0
    assert par["status"] == "matched"
    ml_pairs = {frozenset(f["metrics"]["labels"]) for f in par["findings"] if f["code"] == RULE_SCH_MULTI_LABEL_SAME_WIRE}
    assert {frozenset({"SW1", "VSSA1"}), frozenset({"SW2", "VSSA2"}), frozenset({"SW3", "VSSA3"})} <= ml_pairs


# ---------------------------------------------------------------------------
# Red-Team Regression Tests (P0-3, P0-4, P1-4, P1-5, P1-6)
# ---------------------------------------------------------------------------

def test_p0_4_non_isolated_2edn_and_hall_a1205_not_whitelisted(tmp_path: Path) -> None:
    """P0-4: Non-isolated Infineon 2EDN* and Allegro Hall sensor A1205LLHLT-T must NEVER match isolation whitelist."""
    assert is_isolated_component(_mk_comp("U1", {"DeviceName": "2EDN7524F", "Manufacturer Part": "2EDN7524F"})) is False
    assert is_isolated_component(_mk_comp("U2", {"DeviceName": "A1205LLHLT-T", "Manufacturer Part": "A1205LLHLT-T"})) is False
    # True isolated Infineon 2EDF/2EDS & Mornsun B0505S still match
    assert is_isolated_component(_mk_comp("U3", {"DeviceName": "2EDF7275K"})) is True
    assert is_isolated_component(_mk_comp("U4", {"DeviceName": "2EDS8265H"})) is True
    assert is_isolated_component(_mk_comp("U5", {"DeviceName": "A0505S-1WR3"})) is True

    # Board with 2EDN7524F bridging GND/PGND MUST STILL emit CRITICAL SPLIT_GROUND_UNBRIDGED_FLOATING
    p = _write_pcb(tmp_path, "noniso_2edn.epcb2", [
        _rec("COMPONENT", "u_drv", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "2EDN7524F"}}),
        _rec("PAD_NET", '["PAD_NET","u_drv","1","p1"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","2","p2"]', 12, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","3","p3"]', 13, {"padNet": "PWM_IN"}),
        _rec("PAD_NET", '["PAD_NET","u_drv","4","p4"]', 14, {"padNet": "GATE_OUT"}),
    ])
    issues = audit_multi_domain_grounding(parse_epcb2(p))
    crit = [i for i in issues if i.code == "SPLIT_GROUND_UNBRIDGED_FLOATING" and i.severity == "CRITICAL"]
    assert len(crit) == 1


def test_p1_4_multipin_rf_smb_smc_sma_kfd_connectors_not_misclassified_as_diodes() -> None:
    """P1-4: 5-pin RF SMB-KWE, SMC-KE, and SMA-KFD (even with SMA_L* footprint) must return is_diode_not_rf_sma == False."""
    j_smb = _mk_comp("J1", {"DeviceName": "SMB-KWE", "FootprintName": "SMB-KWE_5P"})
    j_smc = _mk_comp("J3", {"DeviceName": "SMC-KE", "FootprintName": "SMC_5P"})
    j_kfd = _mk_comp("J2", {"DeviceName": "SMA-KFD", "FootprintName": "SMA_L10.0-W8.0-5P"})
    j_5p_smal = _mk_comp("J4", {"DeviceName": "RF_CONNECTOR", "FootprintName": "SMA_L10.0-W8.0"})
    gnd_5p = {"1": "RF_IN", "2": "GND", "3": "GND", "4": "GND", "5": "GND"}
    for c in (j_smb, j_smc, j_kfd, j_5p_smal):
        assert is_diode_not_rf_sma(c, pad_count=5, pin_nets=gnd_5p) is False
        assert _is_rf_connector(c, c.attrs["DeviceName"], pin_nets=gnd_5p) is True

    # Genuine 2-pin DO-214AC SS14 & DO-214AA SMBJ15A diodes still return True
    ss14 = _mk_comp("D1", {"DeviceName": "SS14", "FootprintName": "SMA_L4.3-W2.6-LS5.0-FD", "Supplier Footprint": "SMA(DO-214AC)"})
    smbj = _mk_comp("TVS1", {"DeviceName": "SMBJ15A", "FootprintName": "SMB"})
    assert is_diode_not_rf_sma(ss14, pad_count=2, pin_nets={"1": "A", "2": "K"}) is True
    assert is_diode_not_rf_sma(smbj, pad_count=2, pin_nets={"1": "BUS", "2": "GND"}) is True


def test_p1_5_cap_voltage_cliff_ignores_safe_vbus_emi_cap_while_flagging_hv_bus(tmp_path: Path) -> None:
    """P1-5: 5V VBUS with 100pF 100V EMI cap + 10uF 25V bulk cap -> 0 warnings; BUS1+ 50V vs 100V still fires."""
    p = _write_pcb(tmp_path, "vbus_and_hvbus.epcb2", [
        _rec("COMPONENT", "c_emi", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "Value": "100pF", "Voltage Rating": "100V"}}),
        _rec("COMPONENT", "c_blk", 11, {"layerId": 1, "x": 140, "y": 100, "angle": 0, "attrs": {"Designator": "C2", "Value": "10uF", "Voltage Rating": "25V"}}),
        _rec("PAD_NET", '["PAD_NET","c_emi","1","p1"]', 12, {"padNet": "VBUS"}),
        _rec("PAD_NET", '["PAD_NET","c_emi","2","p2"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","1","p3"]', 14, {"padNet": "VBUS"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","2","p4"]', 15, {"padNet": "GND"}),
        _rec("COMPONENT", "c_hv", 20, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "C10", "Value": "100uF", "Voltage Rating": "100V"}}),
        _rec("COMPONENT", "c_wk", 21, {"layerId": 1, "x": 340, "y": 100, "angle": 0, "attrs": {"Designator": "C11", "Value": "100nF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c_hv","1","p5"]', 22, {"padNet": "BUS1+"}),
        _rec("PAD_NET", '["PAD_NET","c_hv","2","p6"]', 23, {"padNet": "PGND"}),
        _rec("PAD_NET", '["PAD_NET","c_wk","1","p7"]', 24, {"padNet": "BUS1+"}),
        _rec("PAD_NET", '["PAD_NET","c_wk","2","p8"]', 25, {"padNet": "PGND"}),
    ])
    findings = check_same_net_cap_voltage_cliff(parse_epcb2(p))
    assert [f.net_name for f in findings] == ["BUS1+"]
    assert findings[0].code == RULE_CAP_VOLTAGE_CLIFF and findings[0].severity == "WARNING"


def test_p1_6_mixed_three_domain_ground_topology_not_declared_pure_isolated(tmp_path: Path) -> None:
    """P1-6: 3-domain board (GND, non-isolated AGND, isolated PGND) must NOT be classified as isolated_split_ground."""
    p = _write_pcb(tmp_path, "mixed_3dom.epcb2", [
        _rec("COMPONENT", "u_mcu", 10, {"layerId": 1, "x": 100, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F405"}}),
        _rec("COMPONENT", "u_dac", 11, {"layerId": 1, "x": 300, "y": 200, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "MCP4921"}}),
        _rec("COMPONENT", "u_iso", 12, {"layerId": 1, "x": 600, "y": 200, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "UCC21520DWR"}}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","1","m1"]', 20, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","2","m2"]', 21, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","u_mcu","3","m3"]', 22, {"padNet": "PWM1"}),
        _rec("PAD_NET", '["PAD_NET","u_dac","1","a1"]', 23, {"padNet": "AGND"}),
        _rec("PAD_NET", '["PAD_NET","u_dac","2","a2"]', 24, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","u_iso","1","i1"]', 25, {"padNet": "PWM1"}),
        _rec("PAD_NET", '["PAD_NET","u_iso","4","i4"]', 26, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_iso","9","i9"]', 27, {"padNet": "PGND"}),
    ])
    doc = parse_epcb2(p)
    topo = classify_grounding_topology(doc)
    assert topo["architecture"] == "hybrid_split_ground"
    issues = audit_multi_domain_grounding(doc)
    crit_pairs = {(i.metrics["domain_a"], i.metrics["domain_b"]) for i in issues if i.code == "SPLIT_GROUND_UNBRIDGED_FLOATING" and i.severity == "CRITICAL"}
    iso_pairs = {(i.metrics["domain_a"], i.metrics["domain_b"]) for i in issues if i.code == RULE_ISOLATED_GROUND_BOUNDARY and i.severity == "INFO"}
    assert ("AGND", "GND") in crit_pairs
    assert ("GND", "PGND") in iso_pairs


def _build_multi_label_parity_case(tmp_path: Path, name: str, lbl_a: str, lbl_b: str, pcb_c1_p1: str, pcb_r1_p1: str) -> Path:
    proj = tmp_path / name
    (proj / "library").mkdir(parents=True)
    (proj / "sch" / "S1").mkdir(parents=True)
    (proj / "pcb").mkdir(parents=True)
    lib_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_2p", "client": "t"}),
        _rec("META", "META", 2, {"title": "TWO_PIN", "docType": 1}),
        _rec("PIN", "pin1", 3, {"x": -10, "y": 0, "length": 10, "rotation": 180}),
        _rec("ATTR", "pa1", 4, {"parentId": "pin1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "pa2", 5, {"parentId": "pin1", "key": "Pin Name", "value": "1"}),
        _rec("PIN", "pin2", 6, {"x": 10, "y": 0, "length": 10, "rotation": 0}),
        _rec("ATTR", "pa3", 7, {"parentId": "pin2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "pa4", 8, {"parentId": "pin2", "key": "Pin Name", "value": "2"}),
    ]
    (proj / "library" / "sym.elib2").write_text("\n".join(lib_lines) + "\n", encoding="utf-8")
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg1", "client": "t"}),
        _rec("META", "META", 2, {"title": "Main"}),
        _rec("COMPONENT", "sc1", 10, {"x": 120, "y": 100, "rotation": 0, "isMirror": False, "attrs": {"Designator": "C1", "Symbol": "sym_2p"}}),
        _rec("COMPONENT", "sr1", 11, {"x": 320, "y": 100, "rotation": 0, "isMirror": False, "attrs": {"Designator": "R1", "Symbol": "sym_2p"}}),
        _rec("WIRE", "w1", 20, {}),
        _rec("LINE", "l1", 21, {"lineGroup": "w1", "startX": 80, "startY": 100, "endX": 110, "endY": 100}),
        _rec("ATTR", "wn1a", 22, {"parentId": "w1", "key": "NET", "value": lbl_a}),
        _rec("ATTR", "wn1b", 23, {"parentId": "w1", "key": "NET", "value": lbl_b}),
        _rec("WIRE", "w1b", 24, {}),
        _rec("LINE", "l1b", 25, {"lineGroup": "w1b", "startX": 130, "startY": 100, "endX": 160, "endY": 100}),
        _rec("ATTR", "wn1c", 26, {"parentId": "w1b", "key": "NET", "value": "SIG_A"}),
        _rec("WIRE", "w2", 30, {}),
        _rec("LINE", "l2", 31, {"lineGroup": "w2", "startX": 280, "startY": 100, "endX": 310, "endY": 100}),
        _rec("ATTR", "wn2", 32, {"parentId": "w2", "key": "NET", "value": lbl_b}),
        _rec("WIRE", "w3", 33, {}),
        _rec("LINE", "l3", 34, {"lineGroup": "w3", "startX": 330, "startY": 100, "endX": 360, "endY": 100}),
        _rec("ATTR", "wn3", 35, {"parentId": "w3", "key": "NET", "value": "SIG_B"}),
    ]
    (proj / "sch" / "S1" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb1", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "pc1", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1"}}),
        _rec("COMPONENT", "pr1", 11, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "R1"}}),
        _rec("PAD_NET", '["PAD_NET","pc1","1","pp1"]', 12, {"padNet": pcb_c1_p1}),
        _rec("PAD_NET", '["PAD_NET","pc1","2","pp2"]', 13, {"padNet": "SIG_A"}),
        _rec("PAD_NET", '["PAD_NET","pr1","1","pp3"]', 14, {"padNet": pcb_r1_p1}),
        _rec("PAD_NET", '["PAD_NET","pr1","2","pp4"]', 15, {"padNet": "SIG_B"}),
    ]
    (proj / "pcb" / "board.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    (proj / "demo.eprj3").write_text("{}", encoding="utf-8")
    return proj


def test_p0_3_sch_multi_label_guards_power_gnd_short_and_pcb_split_open(tmp_path: Path) -> None:
    """P0-3: Reject 3V3+GND same-wire shorts and PCB split-open nets; allow clean SW1+VSSA1 PCB merge."""
    # (i) 3V3 + GND on same schematic wire with separate PCB nets -> CRITICAL short, NEVER status='matched'
    proj_short = _build_multi_label_parity_case(tmp_path, "pwr_gnd_short", "3V3", "GND", "3V3", "GND")
    res_short = audit_sch_pcb_parity(proj_short)
    assert res_short["status"] != "matched"
    assert res_short["mismatch_count"] >= 1
    assert any(f["code"] == RULE_SCH_POWER_GROUND_SHORT_SAME_WIRE and f["severity"] == "CRITICAL" for f in res_short["findings"])

    # (ii) SW1 + VSSA1 on same schematic wire where PCB merged ALL pins to SW1 -> matched + INFO
    proj_ok = _build_multi_label_parity_case(tmp_path, "sw1_merged", "SW1", "VSSA1", "SW1", "SW1")
    res_ok = audit_sch_pcb_parity(proj_ok)
    assert res_ok["status"] == "matched"
    assert res_ok["mismatch_count"] == 0
    assert any(f["code"] == RULE_SCH_MULTI_LABEL_SAME_WIRE and f["severity"] == "INFO" for f in res_ok["findings"])

    # (iii) SW1 + VSSA1 on same schematic wire where PCB left them on 2 separate nets -> CRITICAL SCH_PCB_NETLIST_MISMATCH
    proj_open = _build_multi_label_parity_case(tmp_path, "sw1_split_open", "SW1", "VSSA1", "SW1", "VSSA1")
    res_open = audit_sch_pcb_parity(proj_open)
    assert res_open["status"] == "mismatch"
    assert res_open["mismatch_count"] >= 1
    assert any(f["code"] == RULE_SCH_PCB_NETLIST_MISMATCH and f["severity"] == "CRITICAL" for f in res_open["findings"])


# ---------------------------------------------------------------------------
# Deliverable 6: Zoned / Multi-Net & Isolated Power Board Pour Safety Guards
# ---------------------------------------------------------------------------

def _write_outlined_pcb(tmp_path: Path, name: str, records: list[str], *, w: float = 2000.0, h: float = 1600.0) -> Path:
    base = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"u_pour_guard","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerId": 15, "layerType": "SIGNAL", "layerName": "Inner1", "use": True}),
        _rec("LAYER", '["LAYER",16]', 4, {"layerId": 16, "layerType": "SIGNAL", "layerName": "Inner2", "use": True}),
        _rec("LAYER", '["LAYER",11]', 5, {"layerId": 11, "layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "ol_main", 6, {"layerId": 11, "width": 10, "polyType": "BOARD_OUTLINE", "path": ["R", 0, h, w, h, 0, 0]}),
    ]
    p = tmp_path / name
    p.write_text("\n".join(base + records) + "\n", encoding="utf-8")
    return p


def _pour_rec(pid: str, ticket: int, net: str, lid: int, x0: float, y0: float, x1: float, y1: float) -> str:
    ring = [x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]
    return _rec("POUR", pid, ticket, {"netName": net, "layerId": lid, "name": pid, "order": 0, "path": [ring]})


def test_pour_coverage_anomaly_skips_multi_net_zoned_and_isolated_power_boards(tmp_path: Path) -> None:
    """Multi-net power layers, galvanically isolated boards, split-ground boards, and disjoint local patches
    must NOT trigger false-positive POUR_COVERAGE_ANOMALY; truncated single-net non-isolated pours still MUST."""
    from rf_pilot.engine.pour_cleanup import is_layer_eligible_for_full_board_pour
    from rf_pilot.engine.preflight import _check_silkscreen_and_pour_layout
    from rf_pilot.engine.outline_geom import build_board_outline_polygon

    # 1. Multi-net zoned power layer (BUS1+/SW1/PGND/GND summing > 40% of L1, no isolators) -> NO anomaly
    p_multi = _write_outlined_pcb(tmp_path, "multi_net_power.epcb2", [
        _pour_rec("p_bus1", 10, "BUS1+", 1, 50, 1100, 600, 1550),
        _pour_rec("p_sw1", 11, "SW1", 1, 700, 1100, 1250, 1550),
        _pour_rec("p_pgnd", 12, "PGND", 1, 50, 600, 1250, 1000),
        _pour_rec("p_gnd", 13, "GND", 1, 50, 50, 1250, 400),
    ])
    doc_multi = parse_epcb2(p_multi)
    codes_multi = {f.code for f in _check_silkscreen_and_pour_layout(doc_multi)}
    assert "POUR_COVERAGE_ANOMALY" not in codes_multi
    bpoly = build_board_outline_polygon(doc_multi)
    ok_m, reason_m = is_layer_eligible_for_full_board_pour(doc_multi, 1, inset_board=bpoly.buffer(-22.0))
    assert ok_m is False and "multi_net_zoned_layer" in reason_m

    # 2. Galvanically isolated board (UCC21520 bridging GND & PGND) with ONLY PGND poured on top 55% of L1 -> NO anomaly
    p_iso = _write_outlined_pcb(tmp_path, "isolated_single_net_l1.epcb2", [
        _rec("COMPONENT", "u1", 10, {"layerId": 1, "x": 1000, "y": 700, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "UCC21520DWR"}}),
        _rec("PAD", "u1e1", 11, {"netName": "GND", "layerId": 1, "num": "4", "centerX": 950, "centerY": 650, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "u1e2", 12, {"netName": "PGND", "layerId": 1, "num": "9", "centerX": 1050, "centerY": 750, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _pour_rec("p_pgnd_top", 13, "PGND", 1, 30, 720, 1970, 1570),
    ])
    doc_iso = parse_epcb2(p_iso)
    codes_iso = {f.code for f in _check_silkscreen_and_pour_layout(doc_iso)}
    assert "POUR_COVERAGE_ANOMALY" not in codes_iso
    ok_i, reason_i = is_layer_eligible_for_full_board_pour(doc_iso, 1, inset_board=bpoly.buffer(-22.0))
    assert ok_i is False and reason_i == "galvanic_isolation_boundary"

    # 3. Disjoint local patches on same net (3 separate PGND patches x 15% = 45% total) -> NO anomaly
    p_patch = _write_outlined_pcb(tmp_path, "disjoint_patches.epcb2", [
        _pour_rec("p1", 10, "PGND", 1, 50, 50, 550, 950),
        _pour_rec("p2", 11, "PGND", 1, 750, 50, 1250, 950),
        _pour_rec("p3", 12, "PGND", 1, 1450, 50, 1950, 950),
    ])
    doc_patch = parse_epcb2(p_patch)
    assert "POUR_COVERAGE_ANOMALY" not in {f.code for f in _check_silkscreen_and_pour_layout(doc_patch)}

    # 4. Split-ground board without isolator (AGND on L1 left half, DGND on L2 right half) -> NO anomaly
    p_split = _write_outlined_pcb(tmp_path, "split_agnd_dgnd.epcb2", [
        _pour_rec("p_agnd", 10, "AGND", 1, 30, 30, 980, 1570),
        _pour_rec("p_dgnd", 11, "DGND", 2, 1020, 30, 1970, 1570),
    ])
    doc_split = parse_epcb2(p_split)
    assert "POUR_COVERAGE_ANOMALY" not in {f.code for f in _check_silkscreen_and_pour_layout(doc_split)}

    # 5. Control: normal single-net truncated GND pour (55% of non-isolated board) -> MUST still trigger!
    p_trunc = _write_outlined_pcb(tmp_path, "truncated_gnd.epcb2", [
        _pour_rec("p_gnd_trunc", 10, "GND", 1, 30, 30, 1970, 880),
    ])
    doc_trunc = parse_epcb2(p_trunc)
    assert "POUR_COVERAGE_ANOMALY" in {f.code for f in _check_silkscreen_and_pour_layout(doc_trunc)}


def test_deduplicate_and_expand_preserve_zoned_and_isolated_pours(tmp_path: Path) -> None:
    """`deduplicate_and_clip_pours` must trim only overhang on local zoned pours (never expand to full board),
    and `expand_board_outline_for_fit` must NOT expand pours on isolated/multi-net layers."""
    from rf_pilot.engine.board_expansion import expand_board_outline_for_fit
    from rf_pilot.engine.pour_cleanup import deduplicate_and_clip_pours
    from rf_pilot.eprj3.geometry import parse_complex_polygon
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher

    # 1. Local BUS1+ pour overhanging board top edge by 50 mil (only ~12% of board) -> clipped to <= 15% of board, NOT 100%!
    p_clip = _write_outlined_pcb(tmp_path, "clip_local_pour.epcb2", [
        _pour_rec("p_bus1_over", 10, "BUS1+", 1, 100, 1200, 900, 1650),
    ])
    doc_clip = parse_epcb2(p_clip)
    patcher_clip = SafeEpcb2Patcher(doc_clip)
    res_clip = deduplicate_and_clip_pours(doc_clip, patcher_clip, outline_inset_mil=18.0)
    assert "p_bus1_over" in res_clip["clipped_pour_ids"]
    out_clip = parse_epcb2(patcher_clip.write_to_project(tmp_path / "clip_out"))
    pg_after = parse_complex_polygon(out_clip.pours["p_bus1_over"].path)
    assert pg_after is not None
    # Original width=800, clipped height=1582-1200=382 -> ~305k mil^2 (~9.5% of 3.2M mil^2 board), NEVER full board!
    assert pg_after.area < 400000.0
    assert pg_after.bounds[3] <= 1585.0

    # 2. Isolated board with L16 split (PGND 55% + GND 30% + 150 mil moat): board outline expansion must NOT touch L16 pours!
    p_exp = _write_outlined_pcb(tmp_path, "isolated_expand.epcb2", [
        _rec("COMPONENT", "u1", 10, {"layerId": 1, "x": 1000, "y": 650, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "UCC21520DWR"}}),
        _rec("PAD", "u1e1", 11, {"netName": "GND", "layerId": 1, "num": "4", "centerX": 950, "centerY": 600, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "u1e2", 12, {"netName": "PGND", "layerId": 1, "num": "9", "centerX": 1050, "centerY": 700, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _pour_rec("p_gnd_lo", 13, "GND", 16, 30, 30, 1970, 550),
        _pour_rec("p_pgnd_hi", 14, "PGND", 16, 30, 750, 1970, 1570),
    ])
    doc_exp = parse_epcb2(p_exp)
    patcher_exp = SafeEpcb2Patcher(doc_exp)
    exp_res = expand_board_outline_for_fit(doc_exp, patcher_exp, required_margin_mil=200.0)
    assert exp_res["expanded"] is True
    assert exp_res["pours_expanded"] == []


def test_self_heal_pour_guard_blocks_isolated_zoned_and_heals_truncated_gnd(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Defense-in-depth: `verify_and_self_heal_pcb(auto_heal_pour=True)` must refuse to expand pours on
    isolated/multi-net layers even if a synthetic POUR_COVERAGE_ANOMALY is injected, while still repairing
    a legitimate single-net truncated GND pour on a non-isolated board."""
    import rf_pilot.engine.self_heal as sh_mod
    from rf_pilot.engine.preflight import PreflightFinding, PreflightReport
    from rf_pilot.eprj3.geometry import parse_complex_polygon

    # 1. Isolated + multi-net zoned board with synthetic injected POUR_COVERAGE_ANOMALY -> pours stay untouched!
    iso_dir = tmp_path / "iso_heal_proj"
    iso_dir.mkdir()
    p_iso = _write_outlined_pcb(iso_dir, "PCB1.epcb2", [
        _rec("COMPONENT", "u1", 10, {"layerId": 1, "x": 1000, "y": 700, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "UCC21520DWR"}}),
        _rec("PAD", "u1e1", 11, {"netName": "GND", "layerId": 1, "num": "4", "centerX": 950, "centerY": 650, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "u1e2", 12, {"netName": "PGND", "layerId": 1, "num": "9", "centerX": 1050, "centerY": 750, "hole": {"holeType": "ROUND", "width": 0, "height": 0}, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _pour_rec("p_bus1", 13, "BUS1+", 1, 50, 1100, 600, 1550),
        _pour_rec("p_pgnd", 14, "PGND", 1, 50, 750, 1250, 1050),
        _pour_rec("p_gnd", 15, "GND", 1, 50, 50, 1250, 550),
    ])
    before_areas = {
        pid: parse_complex_polygon(pr.path).area for pid, pr in parse_epcb2(p_iso).pours.items()
    }

    real_run_pf = sh_mod.run_preflight_audit

    def _inject_pour_anom(d: Any) -> PreflightReport:
        rep = real_run_pf(d)
        rep.findings.append(
            PreflightFinding(
                code="POUR_COVERAGE_ANOMALY",
                severity="WARNING",
                confidence="CONFIRMED",
                category="layout_silkscreen",
                message="synthetic injected pour anomaly",
                metrics={"layer_id": 1},
            )
        )
        return rep

    monkeypatch.setattr(sh_mod, "run_preflight_audit", _inject_pour_anom)
    res_iso = sh_mod.verify_and_self_heal_pcb(
        iso_dir, validate_erc_drc=False, max_rounds=2, auto_heal_pour=True, auto_heal_silkscreen=False, auto_heal_edge_vias=False
    )
    assert any("skipped full-board pour expansion on L1" in w for w in res_iso.get("audit_warnings", []))
    after_areas = {
        pid: parse_complex_polygon(pr.path).area for pid, pr in parse_epcb2(p_iso).pours.items()
    }
    assert after_areas == pytest.approx(before_areas, rel=1e-4)

    # 2. Normal non-isolated single-net truncated GND board -> self-heal STILL expands L1 GND pour cleanly!
    monkeypatch.setattr(sh_mod, "run_preflight_audit", real_run_pf)
    ok_dir = tmp_path / "trunc_heal_proj"
    ok_dir.mkdir()
    p_trunc = _write_outlined_pcb(ok_dir, "PCB1.epcb2", [
        _pour_rec("p_gnd_trunc", 10, "GND", 1, 30, 30, 1970, 880),
    ])
    before_trunc_area = parse_complex_polygon(parse_epcb2(p_trunc).pours["p_gnd_trunc"].path).area
    sh_mod.verify_and_self_heal_pcb(
        ok_dir, validate_erc_drc=False, max_rounds=2, auto_heal_pour=True, auto_heal_silkscreen=False, auto_heal_edge_vias=False
    )
    after_trunc_area = parse_complex_polygon(parse_epcb2(p_trunc).pours["p_gnd_trunc"].path).area
    assert after_trunc_area > before_trunc_area * 1.5
