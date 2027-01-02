"""Unit & integration tests for v4.6.1 fixes:
1. Orphan PAD_NET defense (no KeyError in preflight / analog_dfm_audit / review_packet / circuit_digest).
2. Multi-board .epro2/.epru isolation (`list_boards_in_project`, `parse_epcb2(board_name=...)`, `audit_board` multi-board auto-reporting).
3. TEARDROP copper connectivity (eliminating false UNROUTED_NET across RF taper bridges).
4. RF chain anonymous power-rail cutoff (VCC + SHDN# pin normalization) & generic op-amp / IF-output low-freq classification.
5. `circuit_sim` generic `+IN/-IN/OUT` op-amp auto-extraction & MCP structured exception reporting.
6. Three new deterministic P0 rules (`IC_POWER_PIN_SERIES_CAP_BLOCKED`, `CLAMP_OR_SHUNT_REF_REVERSED`, `SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE`).
"""

from __future__ import annotations

import json
import os
import zipfile
from pathlib import Path

import pytest

from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    LayerInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    TeardropPrimitive,
    list_boards_in_project,
    parse_epcb2,
)
from rf_pilot.engine.audit_board import audit_board
from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.circuit_sim import simulate_circuit_bode
from rf_pilot.engine.circuit_topology_rules import (
    RULE_CLAMP_OR_SHUNT_REF_REVERSED,
    RULE_IC_POWER_PIN_SERIES_CAP_BLOCKED,
    RULE_SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE,
    run_circuit_topology_rules,
)
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.rf_chain import discover_rf_chains
from rf_pilot.mcp_server import _mcp_json_with_trace


def _make_base_doc(tmp_path: Path, name: str = "synthetic") -> PcbDocument:
    p = tmp_path / f"{name}.epcb2"
    p.write_text("", encoding="utf-8")
    doc = PcbDocument(
        source_path=p,
        doc_uuid="pcb_syn",
        client="test",
        max_ticket=100,
        pcb_block_end_line=10,
        layers={
            1: LayerInfo(1, "TOP", "TopLayer", True, 0),
            2: LayerInfo(2, "BOTTOM", "BottomLayer", True, 1),
        },
        board_outline=[
            LinePrimitive("o1", 1, "", 11, 0.0, 0.0, 1000.0, 0.0, 6.0),
            LinePrimitive("o2", 2, "", 11, 1000.0, 0.0, 1000.0, -800.0, 6.0),
            LinePrimitive("o3", 3, "", 11, 1000.0, -800.0, 0.0, -800.0, 6.0),
            LinePrimitive("o4", 4, "", 11, 0.0, -800.0, 0.0, 0.0, 6.0),
        ],
    )
    return doc


def _add_comp(
    doc: PcbDocument,
    cid: str,
    des: str,
    dev: str,
    x: float,
    y: float,
    pins: dict[str, tuple[str, str]],  # pin_num -> (pin_name, net_name)
    *,
    val: str = "",
    fp: str = "C0603",
) -> None:
    doc.components[cid] = ComponentPrimitive(
        id=cid,
        ticket=10,
        layer_id=1,
        x=x,
        y=y,
        angle=0.0,
        designator=des,
        attrs={"DeviceName": dev, "Value": val, "FootprintName": fp},
    )
    doc.component_pin_nets[cid] = {p: n for p, (_, n) in pins.items() if n}
    doc.component_pin_meta[cid] = {
        p: {"name": pname, "type": "", "net": net}
        for p, (pname, net) in pins.items()
    }
    for idx, (p, (_, net)) in enumerate(pins.items()):
        doc.pads[f"{cid}p{p}"] = PadPrimitive(
            id=f"{cid}p{p}",
            ticket=11,
            net_name=net,
            layer_id=1,
            num=p,
            center_x=x + idx * 30.0,
            center_y=y,
            pad_angle=0.0,
            default_pad={"padType": "RECT", "width": 20.0, "height": 20.0},
        )


def test_orphan_pad_net_does_not_crash_preflight_or_digest(tmp_path: Path) -> None:
    doc = _make_base_doc(tmp_path, "orphan_padnet")
    _add_comp(doc, "r1", "R1", "Res_0603", 200.0, -200.0, {"1": ("1", "$1N10"), "2": ("2", "+2.5V")}, val="100Ω", fp="R0603")
    _add_comp(doc, "u1", "U1", "ERA-3SM+", 350.0, -200.0, {"1": ("IN", "RF_IN"), "2": ("GND", "GND"), "3": ("OUT", "$1N10"), "4": ("GND", "GND")}, fp="SOT-86")
    # Inject orphan PAD_NET for a deleted component absent from doc.components
    doc.component_pin_nets["deleted_orphan_cid"] = {"13": "$1N10", "VIN": "+2.5V"}

    rep = run_preflight_audit(doc)
    assert rep is not None
    digest = extract_circuit_digest(doc, include_review_packet=True)
    assert digest.get("review_packet") is not None


def test_teardrop_bridges_trace_width_transition_without_false_unrouted(tmp_path: Path) -> None:
    doc = _make_base_doc(tmp_path, "teardrop_bridge")
    doc.pads["p1"] = PadPrimitive("p1", 1, "RF_NET", 1, "1", 100.0, -200.0, 0.0, {"padType": "RECT", "width": 25.0, "height": 25.0})
    doc.pads["p2"] = PadPrimitive("p2", 2, "RF_NET", 1, "2", 300.0, -200.0, 0.0, {"padType": "RECT", "width": 15.0, "height": 15.0})
    # Two traces with a 40-mil gap between x=180 and x=220
    doc.lines["l1"] = LinePrimitive("l1", 3, "RF_NET", 1, 100.0, -200.0, 180.0, -200.0, 27.2)
    doc.lines["l2"] = LinePrimitive("l2", 4, "RF_NET", 1, 220.0, -200.0, 300.0, -200.0, 10.0)

    # Without TEARDROP -> must flag UNROUTED_NET
    rep_open = run_preflight_audit(doc)
    assert any(f.code == "UNROUTED_NET" and f.net_name == "RF_NET" for f in rep_open.findings)

    # With TEARDROP polygon bridging x=180..220 -> must be connected (no UNROUTED_NET)
    doc.teardrops["td1"] = TeardropPrimitive(
        id="td1",
        ticket=5,
        layer_id=1,
        net_name="RF_NET",
        path=[180.0, -186.4, "L", 180.0, -213.6, 220.0, -205.0, 220.0, -195.0, 180.0, -186.4],
    )
    rep_bridged = run_preflight_audit(doc)
    assert not any(f.code == "UNROUTED_NET" and f.net_name == "RF_NET" for f in rep_bridged.findings)


def test_multiboard_epru_isolation_and_auto_reports(tmp_path: Path) -> None:
    """Synthetic multi-board .epro2 with 2 populated boards + 1 empty board must isolate and auto-report all boards."""
    def _rec(outer: dict, inner: dict | None) -> str:
        return f"{json.dumps(outer)}||{'' if inner is None else json.dumps(inner)}|"

    lines = [
        _rec({"type": "DOCHEAD", "ticket": 1}, {"docType": "BOARD", "uuid": "b1", "client": "c1"}),
        _rec({"type": "META", "ticket": 2, "id": "META"}, {"title": "BoardA"}),
        _rec({"type": "DOCHEAD", "ticket": 3}, {"docType": "BOARD", "uuid": "b2", "client": "c1"}),
        _rec({"type": "META", "ticket": 4, "id": "META"}, {"title": "BoardB"}),
        _rec({"type": "DOCHEAD", "ticket": 5}, {"docType": "BOARD", "uuid": "b3", "client": "c1"}),
        _rec({"type": "META", "ticket": 6, "id": "META"}, {"title": "BoardEmpty"}),
        # PCB 1
        _rec({"type": "DOCHEAD", "ticket": 10}, {"docType": "PCB", "uuid": "pcb1", "client": "c1"}),
        _rec({"type": "META", "ticket": 11, "id": "META"}, {"title": "PCB1", "board": "b1"}),
        _rec({"type": "LAYER", "ticket": 12, "id": '["LAYER",1]'}, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec({"type": "LAYER", "ticket": 13, "id": '["LAYER",2]'}, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec({"type": "POLY", "ticket": 14, "id": "e1"}, {"layerId": 11, "width": 6, "polyType": "BOARD_OUTLINE", "path": ["R", 0, 0, 500, 400, 0, 0]}),
        _rec({"type": "COMPONENT", "ticket": 15, "id": "compA"}, {"layerId": 1, "x": 100, "y": -100, "angle": 0, "attrs": {"Designator": "R1", "Value": "10k"}}),
        _rec({"type": "LINE", "ticket": 16, "id": "e2"}, {"layerId": 1, "netName": "NET_A", "startX": 100, "startY": -100, "endX": 200, "endY": -100, "width": 10}),
        # PCB 2 (deliberately reuses primitive IDs e1, e2 and Designator R1!)
        _rec({"type": "DOCHEAD", "ticket": 20}, {"docType": "PCB", "uuid": "pcb2", "client": "c1"}),
        _rec({"type": "META", "ticket": 21, "id": "META"}, {"title": "PCB2", "board": "b2"}),
        _rec({"type": "LAYER", "ticket": 22, "id": '["LAYER",1]'}, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec({"type": "LAYER", "ticket": 23, "id": '["LAYER",2]'}, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec({"type": "POLY", "ticket": 24, "id": "e1"}, {"layerId": 11, "width": 6, "polyType": "BOARD_OUTLINE", "path": ["R", 0, 0, 800, 600, 0, 0]}),
        _rec({"type": "COMPONENT", "ticket": 25, "id": "compB1"}, {"layerId": 1, "x": 150, "y": -150, "angle": 0, "attrs": {"Designator": "R1", "Value": "220"}}),
        _rec({"type": "COMPONENT", "ticket": 26, "id": "compB2"}, {"layerId": 1, "x": 300, "y": -150, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF"}}),
        _rec({"type": "LINE", "ticket": 27, "id": "e2"}, {"layerId": 1, "netName": "NET_B", "startX": 150, "startY": -150, "endX": 300, "endY": -150, "width": 12}),
        # PCB 3 (empty)
        _rec({"type": "DOCHEAD", "ticket": 30}, {"docType": "PCB", "uuid": "pcb3", "client": "c1"}),
        _rec({"type": "META", "ticket": 31, "id": "META"}, {"title": "PCB3", "board": "b3"}),
    ]
    epro_path = tmp_path / "multi_test.epro2"
    with zipfile.ZipFile(epro_path, "w") as zf:
        zf.writestr("first.epru", "\n".join(lines) + "\n")

    boards = list_boards_in_project(epro_path)
    assert len(boards) == 3
    assert [b.pcb_title for b in boards] == ["PCB1", "PCB2", "PCB3"]
    assert boards[2].is_empty is True

    doc1 = parse_epcb2(epro_path, board_name="PCB1")
    doc2 = parse_epcb2(epro_path, board_name="PCB2")
    assert len(doc1.components) == 1 and next(iter(doc1.components.values())).attrs["Value"] == "10k"
    assert len(doc2.components) == 2 and {c.designator for c in doc2.components.values()} == {"R1", "C1"}

    out_stem = tmp_path / "rep_out" / "audit_2.4G_multi"
    res = audit_board(epro_path, report_output_path=out_stem, include_pdn=False, include_thermal=False, include_rf=False)
    assert res["multi_board"] is True
    assert res["board_count"] == 2
    assert res["skipped_empty_board_count"] == 1
    assert Path(res["report_paths"]["md_path"]).name == "audit_2.4G_multi.md"
    assert Path(res["report_paths"]["html_path"]).is_file()
    master_md = Path(res["report_paths"]["md_path"]).read_text(encoding="utf-8")
    assert "RF-Pilot 多板硬件审板总览报告" in master_md
    assert "各子板审板矩阵与报告链接" in master_md
    for b in res["boards"]:
        b_md = Path(b["report_paths"]["md_path"])
        assert b_md.is_file()
        assert Path(b["report_paths"]["html_path"]).is_file()
        assert "RF-Pilot 硬件工程审板报告" in b_md.read_text(encoding="utf-8")


def test_rf_chain_stops_at_anonymous_vcc_with_shdn_and_classifies_generic_opamp(tmp_path: Path) -> None:
    # 1. Mixer with anonymous VCC rail ($1N26) and SHDN# pull-up must NOT pull $1N26 into RF chain
    doc = _make_base_doc(tmp_path, "rf_anon_vcc")
    _add_comp(doc, "rf1", "RF1", "ZC8.8841KK", 100.0, -200.0, {"1": ("SIG", "RF_IN"), "2": ("GND", "GND")}, fp="SMA-SMD")
    _add_comp(doc, "rf2", "RF2", "ZC8.8841KK", 700.0, -200.0, {"1": ("SIG", "IF_PORT"), "2": ("GND", "GND")}, fp="SMA-SMD")
    _add_comp(doc, "u1", "U1", "MAX2680EUT+T", 400.0, -200.0, {
        "1": ("LO", "LO_NET"), "2": ("GND", "GND"), "3": ("RFIN", "RF_IN"),
        "4": ("IFOUT", "$1N28"), "5": ("VCC", "$1N26"), "6": ("SHDN#", "$1N22"),
    }, fp="SOT-23-6")
    _add_comp(doc, "l1", "L1", "L_0603", 450.0, -250.0, {"1": ("1", "$1N28"), "2": ("2", "$1N26")}, val="390nH", fp="L0603")
    _add_comp(doc, "c3", "C3", "CAP_0603", 550.0, -200.0, {"1": ("1", "$1N28"), "2": ("2", "IF_PORT")}, val="100nF", fp="C0603")
    _add_comp(doc, "c4", "C4", "CAP_0603", 450.0, -350.0, {"1": ("1", "$1N26"), "2": ("2", "GND")}, val="10uF", fp="C0603")
    _add_comp(doc, "r3", "R3", "Res_0603", 500.0, -350.0, {"1": ("1", "$1N26"), "2": ("2", "$1N22")}, val="10k", fp="R0603")
    _add_comp(doc, "h1", "H1", "PZ254V-11-02P", 600.0, -350.0, {"1": ("1", "GND"), "2": ("2", "$1N26")}, fp="HDR-2P")

    chains = discover_rf_chains(doc)
    by_anchor = {c["anchor_component"]["designator"]: c for c in chains["chains"]}
    assert "$1N26" not in [n["net_name"] for n in by_anchor["RF2"]["nets"]]
    assert by_anchor["RF2"]["chain_category"] == "low_freq_analog"
    assert by_anchor["RF1"]["chain_category"] == "rf_high_freq"

    # 2. Unknown brand op-amp with +IN/-IN/OUT pins behind SMA -> low_freq_analog + auto-extracted in circuit_sim
    doc2 = _make_base_doc(tmp_path, "generic_opamp")
    _add_comp(doc2, "rf1", "RF1", "ZC8.8841KK", 100.0, -200.0, {"1": ("SIG", "SIG_IN"), "2": ("GND", "GND")}, fp="SMA-SMD")
    _add_comp(doc2, "c1", "C1", "CAP_0603", 200.0, -200.0, {"1": ("1", "SIG_IN"), "2": ("2", "N_INP")}, val="100nF", fp="C0603")
    _add_comp(doc2, "r1", "R1", "Res_0603", 250.0, -260.0, {"1": ("1", "N_INP"), "2": ("2", "GND")}, val="10k", fp="R0603")
    _add_comp(doc2, "u1", "U1", "CUSTOM_AMP_XYZ", 350.0, -200.0, {
        "1": ("OUT", "SIG_OUT"), "2": ("V-", "GND"), "3": ("+IN", "N_INP"), "4": ("-IN", "N_INM"), "5": ("V+", "+5V"),
    }, fp="SOT-23-5")
    _add_comp(doc2, "rfb", "R2", "Res_0603", 400.0, -260.0, {"1": ("1", "SIG_OUT"), "2": ("2", "N_INM")}, val="10k", fp="R0603")
    _add_comp(doc2, "rg", "R3", "Res_0603", 400.0, -320.0, {"1": ("1", "N_INM"), "2": ("2", "GND")}, val="1k", fp="R0603")

    ch2 = discover_rf_chains(doc2)
    assert ch2["chains"][0]["chain_category"] == "low_freq_analog"

    # Extract netlist directly via simulate_circuit_bode (should auto-extract CUSTOM_AMP_XYZ -> ~+20.8 dB gain!)
    from rf_pilot.engine.circuit_sim import extract_circuit_netlist_from_pcb

    ext = extract_circuit_netlist_from_pcb(doc2, input_net="SIG_IN", output_net="SIG_OUT")
    assert any(el.get("type") == "OPAMP" and el.get("source_designator") == "U1" for el in ext["netlist"])
    sim = simulate_circuit_bode(netlist=ext["netlist"], input_net="SIG_IN", output_net="SIG_OUT", f_start_hz=100.0, f_stop_hz=100e3)
    assert sim["ok"] is True
    assert 18.0 <= float(sim["metrics"]["passband_gain_db"]) <= 23.0


def test_three_new_deterministic_p0_topology_rules_and_zero_false_positives(tmp_path: Path) -> None:
    # 1. Series capacitor blocking MCU VDD + Reversed BAT54S
    doc_bad = _make_base_doc(tmp_path, "mcu_bad")
    _add_comp(doc_bad, "u2", "U2", "STM32F103C8T6", 400.0, -300.0, {
        "8": ("VSSA", "GND"), "9": ("VDDA", "$1N43"), "24": ("VDD_1", "$1N40"), "10": ("PA0", "ADCIN"),
    }, fp="LQFP-48")
    _add_comp(doc_bad, "c7", "C7", "CAP_0603", 300.0, -300.0, {"1": ("1", "+3.3V"), "2": ("2", "$1N43")}, val="100nF")
    _add_comp(doc_bad, "c8", "C8", "CAP_0603", 300.0, -350.0, {"1": ("1", "+3.3V"), "2": ("2", "$1N40")}, val="100nF")
    _add_comp(doc_bad, "d1", "D1", "BAT54S", 200.0, -300.0, {"1": ("1", "+3.3V"), "2": ("2", "GND"), "3": ("3", "ADCIN")}, fp="SOT-23")
    f_bad = run_circuit_topology_rules(doc_bad)
    codes_bad = {f.code for f in f_bad}
    assert RULE_IC_POWER_PIN_SERIES_CAP_BLOCKED in codes_bad
    assert RULE_CLAMP_OR_SHUNT_REF_REVERSED in codes_bad

    # Correct wiring (parallel decap + Pin1=GND, Pin2=+3.3V) -> ZERO findings
    doc_ok = _make_base_doc(tmp_path, "mcu_ok")
    _add_comp(doc_ok, "u2", "U2", "STM32F103C8T6", 400.0, -300.0, {
        "8": ("VSSA", "GND"), "9": ("VDDA", "+3.3V"), "24": ("VDD_1", "+3.3V"), "10": ("PA0", "ADCIN"),
    }, fp="LQFP-48")
    _add_comp(doc_ok, "c7", "C7", "CAP_0603", 300.0, -300.0, {"1": ("1", "+3.3V"), "2": ("2", "GND")}, val="100nF")
    _add_comp(doc_ok, "d1", "D1", "BAT54S", 200.0, -300.0, {"1": ("1", "GND"), "2": ("2", "+3.3V"), "3": ("3", "ADCIN")}, fp="SOT-23")
    assert run_circuit_topology_rules(doc_ok) == []

    # 2. Reversed LT1009 shunt reference on LDO output
    doc_ref = _make_base_doc(tmp_path, "lt1009_rev")
    _add_comp(doc_ref, "u1", "U1", "LM317", 150.0, -200.0, {"3": ("VIN", "+9V"), "4": ("VOUT", "$1N2"), "1": ("ADJ", "$1N25")}, fp="SOT-223")
    _add_comp(doc_ref, "u2", "U2", "LT1009CDR", 350.0, -200.0, {"4": ("ANODE", "$1N2"), "6": ("CATHODE", "GND"), "8": ("CATHODE", "GND")}, fp="SOIC-8")
    f_ref = run_circuit_topology_rules(doc_ref)
    assert any(f.code == RULE_CLAMP_OR_SHUNT_REF_REVERSED and "U2" in f.designators for f in f_ref)

    # 3. Unstable Sallen-Key (K = 9.35 >= K_crit = 2.92) vs Stable Sallen-Key (K = 1.12 < K_crit)
    for rf_val, rgn_val, expect_unstable in [("101k", "12.1k", True), ("12.1k", "101k", False)]:
        doc_sk = _make_base_doc(tmp_path, f"sk_{expect_unstable}")
        _add_comp(doc_sk, "u12", "U12", "HGV6001M5/TR", 400.0, -200.0, {
            "1": ("OUT", "N_OUT"), "2": ("V-", "GND"), "3": ("+IN", "N_INP"), "4": ("-IN", "N_INM"), "5": ("V+", "+5V"),
        }, fp="SOT-23-5")
        _add_comp(doc_sk, "r6", "R6", "Res_0603", 150.0, -200.0, {"1": ("1", "N_SRC"), "2": ("2", "N_X")}, val="8.45k", fp="R0603")
        _add_comp(doc_sk, "r5", "R5", "Res_0603", 180.0, -250.0, {"1": ("1", "N_X"), "2": ("2", "+2.5V")}, val="102k", fp="R0603")
        _add_comp(doc_sk, "r7", "R7", "Res_0603", 250.0, -200.0, {"1": ("1", "N_X"), "2": ("2", "N_INP")}, val="7.15k", fp="R0603")
        _add_comp(doc_sk, "c8", "C8", "CAP_0603", 300.0, -150.0, {"1": ("1", "N_X"), "2": ("2", "N_OUT")}, val="1nF")
        _add_comp(doc_sk, "c7", "C7", "CAP_0603", 300.0, -250.0, {"1": ("1", "N_INP"), "2": ("2", "+2.5V")}, val="1nF")
        _add_comp(doc_sk, "r8", "R8", "Res_0603", 450.0, -150.0, {"1": ("1", "N_OUT"), "2": ("2", "N_INM")}, val=rf_val, fp="R0603")
        _add_comp(doc_sk, "r9", "R9", "Res_0603", 450.0, -250.0, {"1": ("1", "N_INM"), "2": ("2", "+2.5V")}, val=rgn_val, fp="R0603")
        f_sk = [f for f in run_circuit_topology_rules(doc_sk) if f.code == RULE_SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE]
        assert bool(f_sk) is expect_unstable


def test_mcp_json_with_trace_returns_structured_error(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "trace.jsonl"))
    raw = _mcp_json_with_trace("dummy_tool", {"x": 1}, lambda: (_ for _ in ()).throw(KeyError("boom_cid")))
    payload = json.loads(raw)
    assert payload["ok"] is False
    assert payload["error_type"] == "KeyError"
    assert "boom_cid" in payload["error"]
    assert payload["traceback_tail"]


_REAL_MULTIBOARD_ENV = os.environ.get("RF_PILOT_REAL_MULTIBOARD_EPRO2", "").strip()
REAL_MULTIBOARD_EPRO2 = Path(_REAL_MULTIBOARD_ENV) if _REAL_MULTIBOARD_ENV else None


@pytest.mark.skipif(
    REAL_MULTIBOARD_EPRO2 is None or not REAL_MULTIBOARD_EPRO2.is_file(),
    reason="Set RF_PILOT_REAL_MULTIBOARD_EPRO2 to run local multi-board .epro2 integration test",
)
def test_real_multiboard_24g_epro2_one_click_audit(tmp_path: Path) -> None:
    assert REAL_MULTIBOARD_EPRO2 is not None
    res = audit_board(REAL_MULTIBOARD_EPRO2, report_output_path=tmp_path / "audit_2.4G")
    assert res["ok"] is True
    assert res["multi_board"] is True
    assert res["board_count"] == 7
    assert res["skipped_empty_board_count"] == 1
    assert Path(res["report_paths"]["md_path"]).is_file()
    assert Path(res["report_paths"]["html_path"]).is_file()

    by_name = {b["board_display_name"]: b for b in res["boards"]}
    for bname in ("PCB1_lab1", "PCB2_lab2", "PCB3_lab3", "PCB4_lab4", "PCB5_lab5", "PCB6_adc"):
        assert bname in by_name
        assert by_name[bname]["summary"]["sch_pcb_parity_status"] == "matched"
        assert Path(by_name[bname]["report_paths"]["md_path"]).is_file()
        assert Path(by_name[bname]["report_paths"]["html_path"]).is_file()

    def _crit_codes(bname: str) -> set[str]:
        return {
            f["code"]
            for f in (by_name[bname]["preflight"].get("findings") or [])
            if f.get("severity") == "CRITICAL"
        }

    # Zero false-positive TEARDROP UNROUTED_NET on PCB3/4/5 and zero false $1N26 RF CRITICAL on PCB5
    assert "UNROUTED_NET" not in _crit_codes("PCB3_lab3")
    assert "UNROUTED_NET" not in _crit_codes("PCB4_lab4")
    assert "UNROUTED_NET" not in _crit_codes("PCB5_lab5")
    assert "RF_SHUNT_CAP_SHORTS_SIGNAL" not in _crit_codes("PCB5_lab5")
    assert "RF_SERIES_RESISTOR_TOO_LARGE" not in _crit_codes("PCB5_lab5")
    assert "RF_SERIES_RESISTOR_TOO_LARGE" not in _crit_codes("PCB6_adc")

    # Verify board_name="PCB2" resolves PCB2_lab2 (27 comps) even though PCB1_lab1 has stale board_title="PCB2"
    doc2 = parse_epcb2(REAL_MULTIBOARD_EPRO2, board_name="PCB2")
    assert doc2.pcb_title == "PCB2" and len(doc2.components) == 27

    # Real verified P0s hit deterministically!
    assert RULE_CLAMP_OR_SHUNT_REF_REVERSED in _crit_codes("PCB1_lab1")
    assert "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK" in _crit_codes("PCB1_lab1")
    assert RULE_SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE in _crit_codes("PCB2_lab2")
    assert "RF_SHUNT_CAP_SHORTS_SIGNAL" in _crit_codes("PCB4_lab4")
    assert RULE_IC_POWER_PIN_SERIES_CAP_BLOCKED in _crit_codes("PCB6_adc")
    assert RULE_CLAMP_OR_SHUNT_REF_REVERSED in _crit_codes("PCB6_adc")
    assert "UNROUTED_NET" in _crit_codes("PCB6_adc")
