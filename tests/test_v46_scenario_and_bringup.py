"""Comprehensive tests for v4.6 Multi-Scenario Reshape Tradeoff Evaluator & Staged Bring-Up Checklist."""

from __future__ import annotations

import hashlib
import json
import time
from pathlib import Path
from typing import Any

from rf_pilot.engine.preflight import PreflightFinding, PreflightReport
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.engine.scenario_tradeoff import (
    SCENARIO_ORDER,
    compare_reshape_scenarios,
    format_scenario_tradeoff_markdown,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument, parse_epcb2
from rf_pilot.report.bringup_checklist import (
    generate_bringup_checklist,
    render_bringup_checklist_markdown,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_PCB_PATH = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"


def _rec(rtype: str, rid: str, tk: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": tk, "id": rid}, separators=(",", ":"))
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list[list[Any]]:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _build_full_bringup_fixture(tmp_path: Path) -> PcbDocument:
    """Synthetic dual-rail (+12V/-12V -> 3V3) + 0Ω jumpers + PMOS + LED + LDO + OpAmp + MCU + Isolated PGND board."""
    pcb_path = tmp_path / "dual_rail_bringup.epcb2"
    lines: list[str] = [
        # Footprints: 3-pin connector, 2-pin 0603, 3-pin SOT-23, 8-pin SOIC-8, 4-pin B0512S isolator
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_hdr3", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "KF301-3P", "tags": ["Connector"]}),
        _rec("PAD", "h1", 2, {"num": "1", "centerX": -100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("PAD", "h2", 3, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("PAD", "h3", 4, {"num": "3", "centerX": 100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_2p", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "0603", "tags": ["0603"]}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 28, "height": 30}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 28, "height": 30}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_sot23", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SOT-23", "tags": ["SOT-23"]}),
        _rec("PAD", "s1", 2, {"num": "1", "centerX": -35, "centerY": -30, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 24}}),
        _rec("PAD", "s2", 3, {"num": "2", "centerX": 35, "centerY": -30, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 24}}),
        _rec("PAD", "s3", 4, {"num": "3", "centerX": 0, "centerY": 35, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 24}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_soic8", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SOIC-8", "tags": ["IC"]}),
        *[_rec("PAD", f"ic{i}", 1 + i, {"num": str(i), "centerX": -60 if i <= 4 else 60, "centerY": 60 - ((i - 1) % 4) * 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}) for i in range(1, 9)],
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_iso4", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SIP-4", "tags": ["Isolated DC-DC"]}),
        *[_rec("PAD", f"iso{i}", 1 + i, {"num": str(i), "centerX": -120 + i * 60, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}) for i in range(1, 5)],
        # PCB Block
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_bringup_syn", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "dual_rail_bringup"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Outline", "use": True}),
        _rec("LAYER", '["LAYER",12]', 4, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
        _rec("POLY", "bo", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 2000, 1200)}),
    ]

    tk = 10

    def add_comp(cid: str, des: str, fp: str, x: float, y: float, angle: float, attrs: dict[str, Any], pin_nets: list[tuple[str, str, str]], layer: int = 1) -> None:
        nonlocal tk
        tk += 1
        full_attrs = {"Designator": des, "Footprint": fp, **attrs}
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": layer, "x": x, "y": y, "angle": angle, "attrs": full_attrs}))
        for pnum, local_pid, net in pin_nets:
            tk += 1
            lines.append(_rec("PAD_NET", f'["PAD_NET","{cid}","{pnum}","{local_pid}"]', tk, {"padNet": net}))

    # J1: +12V, GND, -12V power input terminal
    add_comp("c_j1", "J1", "fp_hdr3", 200, 600, 0, {"DeviceName": "KF301-5.0-3P", "Value": "PWR_IN"}, [("1", "h1", "+12V"), ("2", "h2", "GND"), ("3", "h3", "-12V")])
    # Q1: PMOS AO3401A reverse polarity (+12V -> +12V_PROT, Gate=GND)
    add_comp("c_q1", "Q1", "fp_sot23", 400, 750, 90, {"DeviceName": "AO3401A", "Value": "AO3401A", "Supplier Footprint": "SOT-23", "DeviceTags": ["场效应管"]}, [("1", "s1", "GND"), ("2", "s2", "+12V_PROT"), ("3", "s3", "+12V")])
    # D1: SS34 Schottky negative reverse polarity (-12V -> -12V_PROT)
    add_comp("c_d1", "D1", "fp_2p", 400, 450, 180, {"DeviceName": "SS34", "Value": "SS34", "Supplier Footprint": "SMA", "DeviceTags": ["二极管"]}, [("1", "p1", "-12V"), ("2", "p2", "-12V_PROT")])
    # LED1 + R_LED power indicator on +12V_PROT
    add_comp("c_rled", "R1", "fp_2p", 550, 820, 0, {"Value": "4.7kΩ", "Supplier Footprint": "0603", "Supplier Part": "C991001", "JLCPCB Part Class": "Extended Part"}, [("1", "p1", "+12V_PROT"), ("2", "p2", "LED_A")])
    add_comp("c_led1", "LED1", "fp_2p", 650, 820, 0, {"DeviceName": "LED_GREEN_0603", "Value": "GREEN", "Supplier Footprint": "0603", "DeviceTags": ["发光二极管"]}, [("1", "p1", "LED_A"), ("2", "p2", "GND")])
    # Polarized bulk cap C_BULK (100uF 25V) + MLCC caps C1, C2
    add_comp("c_bulk", "C10", "fp_2p", 500, 700, 0, {"Value": "100uF 25V", "DeviceName": "CAP-TH_100uF_25V", "FootprintName": "CAP-TH_BD6.3", "Voltage Rating": "25V"}, [("1", "p1", "+12V_PROT"), ("2", "p2", "GND")])
    add_comp("c_c1", "C1", "fp_2p", 600, 700, 0, {"Value": "100nF", "Supplier Footprint": "0603", "Voltage Rating": "50V", "Supplier Part": "C991002", "JLCPCB Part Class": "Extended Part"}, [("1", "p1", "+12V_ANA"), ("2", "p2", "GND")])
    add_comp("c_c2", "C2", "fp_2p", 600, 450, 0, {"Value": "100nF", "Supplier Footprint": "0603", "Voltage Rating": "50V", "Supplier Part": "C991002", "JLCPCB Part Class": "Extended Part"}, [("1", "p1", "AVEE"), ("2", "p2", "GND")])
    # 0Ω debug jumpers: R2 (+12V_PROT -> +12V_ANA), R3 (-12V_PROT -> AVEE), R4 (3V3 -> 3V3_DIG), plus DNP R5
    add_comp("c_r0p", "R2", "fp_2p", 650, 700, 0, {"Value": "0R", "Supplier Footprint": "0603"}, [("1", "p1", "+12V_PROT"), ("2", "p2", "+12V_ANA")])
    add_comp("c_r0n", "R3", "fp_2p", 650, 450, 0, {"Value": "0Ω", "Supplier Footprint": "0603"}, [("1", "p1", "-12V_PROT"), ("2", "p2", "AVEE")])
    add_comp("c_r0d", "R4", "fp_2p", 1100, 700, 0, {"Value": "0R", "Supplier Footprint": "0603"}, [("1", "p1", "3V3"), ("2", "p2", "3V3_DIG")])
    add_comp("c_rdnp", "R5", "fp_2p", 1150, 620, 0, {"Value": "0R", "Supplier Footprint": "0603", "Add into BOM": "No", "Mounted": "DNP"}, [("1", "p1", "3V3"), ("2", "p2", "3V3_AUX")])
    # U2: LDO AMS1117-3.3 (+12V_PROT -> 3V3)
    add_comp("c_u2", "U2", "fp_sot23", 900, 750, 0, {"DeviceName": "AMS1117-3.3", "Value": "AMS1117-3.3", "Supplier Footprint": "SOT-223", "DeviceTags": ["线性稳压器"]}, [("1", "s1", "GND"), ("2", "s2", "3V3"), ("3", "s3", "+12V_PROT")])
    add_comp("c_c3", "C3", "fp_2p", 980, 750, 0, {"Value": "10uF", "Supplier Footprint": "0603", "Voltage Rating": "16V"}, [("1", "p1", "3V3"), ("2", "p2", "GND")])
    # U1: Dual Op-Amp NE5532ADR on +12V_ANA & AVEE
    add_comp("c_u1", "U1", "fp_soic8", 900, 500, 0, {"DeviceName": "NE5532ADR", "Value": "NE5532ADR", "Supplier Footprint": "SOIC-8", "DeviceTags": ["运算放大器", "芯片"]}, [("1", "ic1", "AOUT1"), ("2", "ic2", "AOUT1"), ("3", "ic3", "AIN1"), ("4", "ic4", "AVEE"), ("5", "ic5", "AIN2"), ("6", "ic6", "AOUT2"), ("7", "ic7", "AOUT2"), ("8", "ic8", "+12V_ANA")])
    # U3: MCU STM32F103C8T6 on 3V3_DIG
    add_comp("c_u3", "U3", "fp_soic8", 1300, 700, 90, {"DeviceName": "STM32F103C8T6", "Value": "STM32F103C8T6", "Supplier Footprint": "LQFP-48", "DeviceTags": ["单片机"]}, [("1", "ic1", "3V3_DIG"), ("2", "ic2", "GND"), ("3", "ic3", "PA0"), ("4", "ic4", "PA1"), ("5", "ic5", "NRST"), ("6", "ic6", "SWDIO"), ("7", "ic7", "SWCLK"), ("8", "ic8", "3V3_DIG")])
    # U4: Isolated DC-DC B0512S-1WR3 bridging primary GND <-> isolated PGND and producing +15V_ISO
    add_comp("c_uiso", "U4", "fp_iso4", 1550, 400, 0, {"DeviceName": "B0512S-1WR3", "Value": "B0512S-1WR3", "Manufacturer": "MORNSUN"}, [("1", "iso1", "GND"), ("2", "iso2", "+12V_PROT"), ("3", "iso3", "PGND"), ("4", "iso4", "+15V_ISO")])
    add_comp("c_ciso", "C20", "fp_2p", 1720, 400, 0, {"Value": "10uF", "Supplier Footprint": "0603", "Voltage Rating": "25V"}, [("1", "p1", "+15V_ISO"), ("2", "p2", "PGND")])
    add_comp("c_u5", "U5", "fp_soic8", 1800, 400, 0, {"DeviceName": "OPA2134", "Value": "OPA2134", "Supplier Footprint": "SOIC-8", "DeviceTags": ["放大器"]}, [("1", "ic1", "ISO_OUT"), ("2", "ic2", "ISO_IN"), ("3", "ic3", "PGND"), ("4", "ic4", "PGND"), ("5", "ic5", "ISO_S"), ("6", "ic6", "ISO_OUT"), ("7", "ic7", "ISO_OUT"), ("8", "ic8", "+15V_ISO")])

    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return parse_epcb2(pcb_path)


def test_bringup_checklist_dual_rail_zero_ohm_and_isolated_pgnd(tmp_path: Path) -> None:
    doc = _build_full_bringup_fixture(tmp_path)
    pf = PreflightReport(
        project_name="dual_rail_bringup",
        has_embedded_symbol_pins=False,
        total_nets_checked=12,
        unrouted_net_count=0,
        power_decoupling_issue_count=1,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        confirmed_critical_count=1,
        findings=[
            PreflightFinding(
                code="CAP_VOLTAGE_OVERSTRESS",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="rlc_power",
                message="C10 rated voltage close to rail",
                designators=["C10"],
                net_name="+12V_PROT",
            )
        ],
    )
    out_md = tmp_path / "deliverables" / "BRINGUP_CHECKLIST.md"
    res = generate_bringup_checklist(doc, output_path=out_md, preflight_report=pf)

    assert res["ok"] is True
    assert res["output_path"] == str(out_md)
    assert out_md.is_file()
    raw_bytes = out_md.read_bytes()
    assert b"\r\n" not in raw_bytes  # clean UTF-8 LF
    assert raw_bytes.decode("utf-8") == res["markdown"]
    assert render_bringup_checklist_markdown(res) == res["markdown"]

    # 1. Power rails & inherited voltage across 0Ω jumper + isolated PGND domain
    rails_by_name = {r["net_name"]: r for r in res["power_rails"]}
    for expected_rail in ("+12V", "+12V_PROT", "+12V_ANA", "3V3", "3V3_DIG", "-12V", "-12V_PROT", "AVEE", "+15V_ISO"):
        assert expected_rail in rails_by_name, f"Missing rail {expected_rail}; got {sorted(rails_by_name)}"

    assert rails_by_name["+12V"]["nominal_v"] == 12.0
    assert rails_by_name["-12V"]["nominal_v"] == -12.0
    assert rails_by_name["AVEE"]["nominal_v"] == -12.0  # inherited across R3 0Ω jumper!
    assert rails_by_name["+15V_ISO"]["ref_gnd"] == "PGND"
    assert rails_by_name["+15V_ISO"]["is_isolated_domain"] is True
    assert rails_by_name["+12V"]["ref_gnd"] == "GND"

    # Verify probe pad coordinates are real mm values converted from PCB pad geometry
    j1_probe = rails_by_name["+12V"]["probe_points"][0]
    assert j1_probe["pad_ref"] == "J1.1"
    assert abs(j1_probe["x_mm"] - (100.0 * MIL_TO_MM)) < 0.05
    assert abs(j1_probe["y_mm"] - (600.0 * MIL_TO_MM)) < 0.05

    # 2. 0Ω jumpers extracted (excluding DNP R5!)
    jumpers_by_des = {j["designator"]: j for j in res["zero_ohm_jumpers"]}
    assert set(jumpers_by_des.keys()) == {"R2", "R3", "R4"}
    assert "R5" not in jumpers_by_des  # DNP jumper strictly ignored
    assert jumpers_by_des["R2"]["upstream_net"] == "+12V_PROT"
    assert jumpers_by_des["R2"]["downstream_net"] == "+12V_ANA"
    assert any(ld["designator"] == "U1" for ld in jumpers_by_des["R2"]["downstream_loads"])
    assert jumpers_by_des["R4"]["upstream_net"] == "3V3"
    assert jumpers_by_des["R4"]["downstream_net"] == "3V3_DIG"
    assert any(ld["designator"] == "U3" for ld in jumpers_by_des["R4"]["downstream_loads"])
    assert jumpers_by_des["R3"]["upstream_net"] == "-12V_PROT"
    assert jumpers_by_des["R3"]["downstream_net"] == "AVEE"

    # 3. Stage 0 cold checks respect isolated PGND boundary
    cold = res["cold_checks"]
    iso_rail_chk = next(c for c in cold if c["check_type"] == "rail_to_gnd" and c["net_a"] == "+15V_ISO")
    assert iso_rail_chk["net_b"] == "PGND"
    assert any(c["check_type"] == "isolation_barrier" and {c["net_a"], c["net_b"]} == {"GND", "PGND"} and "U4" in c["suspect_components"] for c in cold)
    # Never pair isolated +15V_ISO with primary GND rails in inter_rail checks
    assert not any(c["check_type"] == "inter_rail" and "+15V_ISO" in (c["net_a"], c["net_b"]) for c in cold)

    # 4. Stage 1 power stage facts
    st1 = res["stages"]["stage_1_power_stage"]
    assert 50 <= st1["recommended_psu_current_limit_ma"] <= 150
    assert set(st1["leave_unpopulated_jumpers"]) == {"R2", "R3", "R4"}
    assert {p["designator"] for p in st1["reverse_polarity_parts"]} >= {"Q1", "D1"}
    assert any(r["designator"] == "U2" for r in st1["regulators"])
    assert any(ld["designator"] == "LED1" and ld["series_resistor"] == "R1" for ld in st1["power_leds"])
    assert any("CAP_VOLTAGE_OVERSTRESS" in b for b in st1["pre_power_blockers"])

    # 5. Stage 2 sequential 0Ω bring-up
    st2 = res["stages"]["stage_2_zero_ohm_bringup"]
    assert len(st2["steps"]) == 3
    assert all("拆除" in s["rollback_action"] for s in st2["steps"])

    # 6. Stage 3 functional, thermal, and Polarity/Pin-1 table
    st3 = res["stages"]["stage_3_functional_thermal_polarity"]
    assert {fc["designator"] for fc in st3["functional_checkpoints"]} >= {"U1", "U3", "U5"}
    assert any(h["designator"] == "U2" for h in st3["thermal_hotspots"])
    pol_by_des = {p["designator"]: p for p in res["polarity_parts"]}
    for must_inspect in ("D1", "LED1", "C10", "Q1", "U1", "U2", "U3", "U5"):
        assert must_inspect in pol_by_des, f"Missing {must_inspect} from polarity inspection table"
    assert pol_by_des["Q1"]["angle_deg"] == 90.0
    assert pol_by_des["D1"]["angle_deg"] == 180.0

    # Markdown contains all 4 stage headers
    md = res["markdown"]
    for token in ("Stage 0", "Stage 1", "Stage 2", "Stage 3", "PGND", "R2", "LED1", "AO3401A"):
        assert token in md


def test_scenario_tradeoff_invariants_and_multivolume_math(tmp_path: Path) -> None:
    doc = _build_full_bringup_fixture(tmp_path)
    synthetic_plan: dict[str, Any] = {
        "project_name": "dual_rail_bringup",
        "plan_id": "plan_syn_v46",
        "preflight_summary": {"confirmed_critical_count": 2},
        "items": [
            {
                "item_id": "RSH-001", "tier": "P0_CRITICAL", "domain": "pcb_layout",
                "title": "自动修复破损安装孔焊环", "finding_codes": ["PTH_PAD_ANNULAR_RING_VIOLATION"],
                "designators": [], "nets": ["GND"], "automatable": True, "selected_by_default": True,
                "execution_mode": "pcb_geometry_fix", "params": {"op": "fix_broken_mounting_holes"},
            },
            {
                "item_id": "RSH-002", "tier": "AUTO_SAFE", "domain": "rf_si_emc",
                "title": "修复分割地跨区回流桥接", "finding_codes": ["SPLIT_GND_BRIDGE_MISSING"],
                "designators": [], "nets": ["GND"], "automatable": True, "selected_by_default": True,
                "execution_mode": "pcb_geometry_fix", "params": {"op": "bridge_split_gnd"},
            },
            # Cost-down: R1 uses unique extended C991001; C1 & C2 SHARE extended C991002 -> total 2 unique extended eliminated!
            {
                "item_id": "RSH-003", "tier": "P2_OPTIMIZE", "domain": "cost_down",
                "title": "基础库替换 R1 -> C23162", "finding_codes": ["COST_DOWN_EXTENDED_PART"],
                "designators": ["R1"], "nets": ["+12V_PROT"], "automatable": True, "selected_by_default": False,
                "execution_mode": "bom_3way_sync",
                "params": {"designator": "R1", "lcsc_id": "C23162", "old_lcsc_id": "C991001", "jlcpcb_part_class": "Basic Part", "counts_toward_feeder_savings": True},
            },
            {
                "item_id": "RSH-004", "tier": "P2_OPTIMIZE", "domain": "cost_down",
                "title": "基础库替换 C1 -> C14663", "finding_codes": ["COST_DOWN_EXTENDED_PART"],
                "designators": ["C1"], "nets": ["+12V_ANA"], "automatable": True, "selected_by_default": False,
                "execution_mode": "bom_3way_sync",
                "params": {"designator": "C1", "lcsc_id": "C14663", "old_lcsc_id": "C991002", "jlcpcb_part_class": "Basic Part", "counts_toward_feeder_savings": True},
            },
            {
                "item_id": "RSH-005", "tier": "P2_OPTIMIZE", "domain": "cost_down",
                "title": "基础库替换 C2 -> C14663", "finding_codes": ["COST_DOWN_EXTENDED_PART"],
                "designators": ["C2"], "nets": ["AVEE"], "automatable": True, "selected_by_default": False,
                "execution_mode": "bom_3way_sync",
                "params": {"designator": "C2", "lcsc_id": "C14663", "old_lcsc_id": "C991002", "jlcpcb_part_class": "Basic Part", "counts_toward_feeder_savings": True},
            },
            # High-reliability / debug items
            {
                "item_id": "RSH-006", "tier": "P1_RECOMMENDED", "domain": "power_upgrade",
                "title": "为 +12V 增加防反接、LED、磁珠与 0Ω 调试隔离", "finding_codes": ["POWER_RAIL_PROTECTION_RECOMMENDED"],
                "designators": ["J1"], "nets": ["+12V"], "automatable": True, "selected_by_default": False,
                "execution_mode": "sch_primitive_patch",
                "params": {"op": "power_rail_protection", "rail_net": "+12V", "rail_v_max": 12.0, "include_led": True, "include_ferrite_bead": True, "include_debug_0r": True},
            },
            {
                "item_id": "RSH-007", "tier": "P1_RECOMMENDED", "domain": "power_upgrade",
                "title": "为 -12V 增加负压 NMOS 防反接与 0Ω 调试隔离", "finding_codes": ["NEG_POWER_RAIL_PROTECTION_RECOMMENDED"],
                "designators": ["J1"], "nets": ["-12V"], "automatable": True, "selected_by_default": False,
                "execution_mode": "sch_primitive_patch",
                "params": {"op": "neg_power_rail_protection", "rail_net": "-12V", "rail_v_max": -12.0, "strategy": "auto"},
            },
            {
                "item_id": "RSH-008", "tier": "P1_RECOMMENDED", "domain": "rf_si_emc",
                "title": "补打全板防撞 GND 缝合过孔网格", "finding_codes": ["GND_PLANES_NO_STITCHING_VIAS"],
                "designators": [], "nets": ["GND"], "automatable": True, "selected_by_default": True,
                "execution_mode": "pcb_geometry_fix", "params": {"op": "gnd_stitching"},
            },
            {
                "item_id": "RSH-009", "tier": "MANUAL_REVIEW", "domain": "power_upgrade",
                "title": "稳态结温超标 U2", "finding_codes": ["THERMAL_RUNAWAY_RISK"],
                "designators": ["U2"], "nets": ["3V3"], "automatable": False, "selected_by_default": False,
                "execution_mode": "manual_only", "params": {},
            },
        ],
    }

    t0 = time.perf_counter()
    tr1 = compare_reshape_scenarios(doc, synthetic_plan, volumes=(5, 100, 1000), feeder_fee_cny=20.0)
    elapsed_s = time.perf_counter() - t0
    tr2 = compare_reshape_scenarios(doc, synthetic_plan, volumes=(5, 100, 1000), feeder_fee_cny=20.0)

    assert elapsed_s < 1.0  # pure in-memory fast path
    assert tr1 == tr2  # 100% deterministic
    assert tr1["ok"] is True
    assert list(tr1["scenarios"].keys()) == list(SCENARIO_ORDER)

    cons = tr1["scenarios"]["conservative_minimal"]
    cost = tr1["scenarios"]["cost_optimized"]
    hirel = tr1["scenarios"]["high_reliability_debug"]

    # Core structural & economic invariants
    assert cons["item_count"] == 2
    assert cons["requires_board_expansion"] is False
    assert cons["board_area_delta_pct"] == 0.0
    assert cons["new_components_added"] == 0

    assert cons["item_count"] <= cost["item_count"] <= hirel["item_count"]
    assert "RSH-009" not in hirel["selected_item_ids"]  # MANUAL_REVIEW never auto-selected

    # C991001 + C991002 = exactly 2 unique extended species eliminated (NOT 3!)
    assert cost["unique_extended_eliminated"] == 2
    assert cost["estimated_feeder_savings_cny"] == 40.0
    assert cost["estimated_feeder_savings_cny"] >= cons["estimated_feeder_savings_cny"]
    assert cost["estimated_feeder_savings_cny"] >= hirel["estimated_feeder_savings_cny"]

    # High-reliability adds protection components, requires expansion, and achieves lowest remaining risk
    assert hirel["new_components_added"] >= 10
    assert hirel["requires_board_expansion"] is True
    assert hirel["board_area_delta_pct"] > 0.0
    assert hirel["remaining_risk_score"] < cons["remaining_risk_score"]

    # Multi-volume net CNY: cost_optimized is strictly cheapest (most negative net delta) at all volumes
    for v in (5, 100, 1000):
        assert v in cost["net_delta_cny_by_volume"]
        assert cost["net_delta_cny_by_volume"][v] < cons["net_delta_cny_by_volume"][v]
        assert cost["net_delta_cny_by_volume"][v] < hirel["net_delta_cny_by_volume"][v]

    # Required fields & markdown formatter parity
    required_keys = {
        "selected_item_ids", "item_count", "new_components_added", "bom_swap_count",
        "pcb_geometry_edits_count", "requires_board_expansion", "board_area_delta_pct",
        "estimated_feeder_savings_cny", "estimated_added_parts_cost_cny",
        "net_delta_cny_by_volume", "critical_findings_resolved", "warning_findings_resolved",
        "remaining_risk_score", "rework_effort", "pros", "cons",
    }
    for sid in SCENARIO_ORDER:
        assert required_keys.issubset(tr1["scenarios"][sid].keys())
        assert tr1["scenarios"][sid]["rework_effort"] in {"LOW", "MEDIUM", "HIGH"}
        assert tr1["scenarios"][sid]["pros"] and tr1["scenarios"][sid]["cons"]

    assert tr1["recommended_scenario"] in SCENARIO_ORDER
    assert len(tr1["recommendation_rationale"]) >= 15
    assert tr1["comparison_table_markdown"] == format_scenario_tradeoff_markdown(tr1)
    assert "极限降本版" in tr1["comparison_table_markdown"]
    assert "1000 片" in tr1["comparison_table_markdown"]

    # Custom feeder fee & empty plan safety
    tr_fee30 = compare_reshape_scenarios(doc, synthetic_plan, volumes=(10, 500), feeder_fee_cny=30.0)
    assert tr_fee30["scenarios"]["cost_optimized"]["estimated_feeder_savings_cny"] == 60.0
    assert set(tr_fee30["scenarios"]["cost_optimized"]["net_delta_cny_by_volume"].keys()) == {10, 500}

    tr_empty = compare_reshape_scenarios(doc, {"project_name": "empty", "items": []})
    assert tr_empty["ok"] is True
    assert tr_empty["scenarios"]["conservative_minimal"]["item_count"] == 0


def test_real_board_full_reshape_4layer_read_only(tmp_path: Path) -> None:
    assert CASE_PCB_PATH.is_file(), f"Missing real case fixture: {CASE_PCB_PATH}"
    sha_before = hashlib.sha256(CASE_PCB_PATH.read_bytes()).hexdigest()

    doc = parse_epcb2(CASE_PCB_PATH)
    plan = plan_board_reshape(CASE_PCB_PATH)

    # Part 1: Multi-scenario tradeoff on real 4-layer ESP32 board
    t0 = time.perf_counter()
    tr = compare_reshape_scenarios(doc, plan)
    assert (time.perf_counter() - t0) < 1.0
    cons = tr["scenarios"]["conservative_minimal"]
    cost = tr["scenarios"]["cost_optimized"]
    hirel = tr["scenarios"]["high_reliability_debug"]

    assert cons["item_count"] == 4
    assert cons["board_area_delta_pct"] == 0.0
    assert cons["item_count"] < cost["item_count"] < hirel["item_count"]
    assert cost["estimated_feeder_savings_cny"] >= 60.0
    assert cost["estimated_feeder_savings_cny"] >= hirel["estimated_feeder_savings_cny"]
    assert hirel["remaining_risk_score"] < cons["remaining_risk_score"]
    for v in (5, 100, 1000):
        assert cost["net_delta_cny_by_volume"][v] <= hirel["net_delta_cny_by_volume"][v]

    # Part 2: Staged bring-up checklist on real 4-layer ESP32 board
    out_file = tmp_path / "BRINGUP_CHECKLIST.md"
    chk = generate_bringup_checklist(doc, output_path=out_file, plan_dict=plan)
    assert chk["ok"] is True
    assert out_file.is_file()
    rail_names = {r["net_name"] for r in chk["power_rails"]}
    assert {"+12V", "3V3"}.issubset(rail_names)
    cold_12v = next(c for c in chk["cold_checks"] if c["check_type"] == "rail_to_gnd" and c["net_a"] == "+12V")
    assert "DC1.1" in cold_12v["probe_pad_a"]
    assert "DC1.2" in cold_12v["probe_pad_b"]
    assert any(h["designator"] == "U2" for h in chk["stages"]["stage_3_functional_thermal_polarity"]["thermal_hotspots"])
    assert {"U1", "U2"}.issubset({p["designator"] for p in chk["polarity_parts"]})
    assert len(chk["stages"]["stage_1_power_stage"]["pre_power_blockers"]) >= 4

    # Strictly read-only guarantee on cases/
    sha_after = hashlib.sha256(CASE_PCB_PATH.read_bytes()).hexdigest()
    assert sha_before == sha_after


def test_scenario_tradeoff_severity_critical_and_cost_recommendation(tmp_path: Path) -> None:
    """Verify `severity='CRITICAL'` inclusion in conservative and `cost_optimized` recommendation when no P1 items exist."""
    doc = _build_full_bringup_fixture(tmp_path)
    plan_cost_only: dict[str, Any] = {
        "project_name": "cost_focus_board",
        "items": [
            {
                "item_id": "RSH-001", "tier": "", "severity": "CRITICAL", "domain": "power_upgrade",
                "title": "升级过压电容 C10", "finding_codes": ["CAP_VOLTAGE_OVERSTRESS"],
                "designators": ["C10"], "nets": ["+12V_PROT"], "automatable": True,
                "execution_mode": "bom_3way_sync",
                "params": {"designator": "C10", "lcsc_id": "C96446", "jlcpcb_part_class": "Basic Part"},
            },
            {
                "item_id": "RSH-002", "tier": "P2_OPTIMIZE", "domain": "cost_down",
                "title": "基础库替换 R1 -> C23162", "finding_codes": ["COST_DOWN_EXTENDED_PART"],
                "designators": ["R1"], "nets": ["+12V_PROT"], "automatable": True,
                "execution_mode": "bom_3way_sync",
                "params": {"designator": "R1", "lcsc_id": "C23162", "old_lcsc_id": "C991001", "jlcpcb_part_class": "Basic Part", "counts_toward_feeder_savings": True},
            },
        ],
    }
    tr = compare_reshape_scenarios(doc, plan_cost_only)
    assert tr["scenarios"]["conservative_minimal"]["selected_item_ids"] == ["RSH-001"]
    assert tr["scenarios"]["cost_optimized"]["selected_item_ids"] == ["RSH-001", "RSH-002"]
    assert tr["scenarios"]["cost_optimized"]["estimated_feeder_savings_cny"] == 20.0
    assert tr["recommended_scenario"] == "cost_optimized"


def test_bringup_checklist_vbat_5v_no_jumpers_and_dict_preflight(tmp_path: Path) -> None:
    """Verify VBAT / 5V detection, graceful no-0Ω fallback, dict preflight_report, and sch_docs count."""
    pcb_path = tmp_path / "vbat_board.epcb2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp2", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "0603", "tags": ["0603"]}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25, "height": 25}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25, "height": 25}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_vbat", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "vbat_board"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",11]', 2, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Outline", "use": True}),
        _rec("POLY", "bo", 3, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 1000, 800)}),
        _rec("COMPONENT", "c1", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Footprint": "fp2", "Value": "10uF", "Voltage Rating": "25V"}}),
        _rec("PAD_NET", '["PAD_NET","c1","1","p1"]', 11, {"padNet": "VBAT"}),
        _rec("PAD_NET", '["PAD_NET","c1","2","p2"]', 12, {"padNet": "GND"}),
        _rec("COMPONENT", "c2", 13, {"layerId": 1, "x": 600, "y": 400, "angle": 0, "attrs": {"Designator": "C2", "Footprint": "fp2", "Value": "100nF", "Voltage Rating": "25V"}}),
        _rec("PAD_NET", '["PAD_NET","c2","1","p1"]', 14, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c2","2","p2"]', 15, {"padNet": "GND"}),
    ]
    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_path)

    class _DummySch:
        pages = {"p1": object(), "p2": object()}

    chk = generate_bringup_checklist(
        doc,
        preflight_report={"findings": [{"severity": "CRITICAL", "code": "TEST_SHORT", "designators": ["C1"]}]},
        sch_docs=[_DummySch()],
    )
    assert chk["ok"] is True
    assert chk["output_path"] is None
    assert {r["net_name"] for r in chk["power_rails"]} == {"VBAT", "5V"}
    assert chk["zero_ohm_jumpers"] == []
    assert chk["summary"]["sch_pages_referenced"] == 2
    assert any("TEST_SHORT" in b for b in chk["stages"]["stage_1_power_stage"]["pre_power_blockers"])
    assert "未检测到贴装 0Ω" in chk["stages"]["stage_2_zero_ohm_bringup"]["note"]


def test_coax_sma_domain_classification_low_freq_vs_rf_vs_dc_tune(tmp_path: Path) -> None:
    """Verify SMA connectors on op-amp baseband vs RF MMIC vs VCO TUNE get accurate bring-up hints & silkscreen."""
    from rf_pilot.engine.analog_dfm_audit import check_dfm_hand_solder_and_testability
    from rf_pilot.engine.dfm_thermal_fixer import apply_interface_polarity_silkscreen
    from rf_pilot.engine.rf_chain import classify_coax_connector_domains
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher

    pcb_path = tmp_path / "mixed_coax.epcb2"
    lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_sma", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SMA-KWE", "tags": ["RF"]}),
        _rec("PAD", "s1", 2, {"num": "1", "centerX": -40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("PAD", "s2", 3, {"num": "2", "centerX": 40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("PAD", "s5", 4, {"num": "5", "centerX": 0, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25, "height": 40}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_2p", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "0603", "tags": ["0603"]}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25, "height": 25}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25, "height": 25}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": "fp_ic4", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SOIC-4", "tags": ["IC"]}),
        *[_rec("PAD", f"i{k}", 1 + k, {"num": str(k), "centerX": -40 if k <= 2 else 40, "centerY": 20 if k in (1, 3) else -20, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}) for k in range(1, 5)],
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_mixed_coax", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "mixed_coax"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",3]', 2, {"layerId": 3, "layerType": "TOP_SILK", "layerName": "TopSilk", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Outline", "use": True}),
        _rec("POLY", "bo", 4, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 2400, 1200)}),
    ]
    tk = 10

    def add(cid: str, des: str, fp: str, x: float, y: float, attrs: dict[str, Any], pnets: list[tuple[str, str, str]]) -> None:
        nonlocal tk
        tk += 1
        lines.append(_rec("COMPONENT", cid, tk, {"layerId": 1, "x": x, "y": y, "angle": 0.0, "attrs": {"Designator": des, "Footprint": fp, **attrs}}))
        for pnum, pid, net in pnets:
            tk += 1
            lines.append(_rec("PAD_NET", f'["PAD_NET","{cid}","{pnum}","{pid}"]', tk, {"padNet": net}))

    # 1. Low-frequency op-amp input/output SMAs (J_IN -> C1(1uF) -> U_OP.IN+, U_OP.OUT -> R1(20k) -> J_OUT)
    add("c_jin", "J1", "fp_sma", 150, 900, {"DeviceName": "SMA-KWE", "FootprintName": "SMA-KWE"}, [("1", "s1", "GND"), ("2", "s2", "GND"), ("5", "s5", "$1N1")])
    add("c_c1", "C1", "fp_2p", 300, 900, {"Value": "1uF", "Supplier Footprint": "0603"}, [("1", "p1", "$1N1"), ("2", "p2", "$1N2")])
    add("c_uop", "U1", "fp_ic4", 500, 900, {"DeviceName": "TL972IDR", "Value": "TL972IDR", "DeviceTags": ["运算放大器"]}, [("1", "i1", "$1N3"), ("2", "i2", "GND"), ("3", "i3", "$1N2"), ("4", "i4", "5V")])
    add("c_r1", "R1", "fp_2p", 700, 900, {"Value": "20kΩ", "Supplier Footprint": "0603"}, [("1", "p1", "$1N3"), ("2", "p2", "$1N4")])
    add("c_jout", "J2", "fp_sma", 900, 900, {"DeviceName": "SMA-KWE", "FootprintName": "SMA-KWE"}, [("1", "s1", "GND"), ("2", "s2", "GND"), ("5", "s5", "$1N4")])

    # 2. True 2.4 GHz RF SMA (J3 -> C2(10pF) -> U2 ERA-3SM+)
    add("c_jrf", "J3", "fp_sma", 150, 300, {"DeviceName": "SMA-KWE", "FootprintName": "SMA-KWE"}, [("1", "s1", "GND"), ("2", "s2", "GND"), ("5", "s5", "$1N10")])
    add("c_c2", "C2", "fp_2p", 350, 300, {"Value": "10pF", "Supplier Footprint": "0402"}, [("1", "p1", "$1N10"), ("2", "p2", "$1N11")])
    add("c_urf", "U2", "fp_ic4", 550, 300, {"DeviceName": "ERA-3SM+", "Value": "ERA-3SM+"}, [("1", "i1", "$1N11"), ("2", "i2", "GND"), ("3", "i3", "$1N12"), ("4", "i4", "GND")])

    # 3. VCO DC Tuning SMA (J4 -> U3 MAX2750 TUNE pin)
    add("c_jtune", "J4", "fp_sma", 1500, 300, {"DeviceName": "SMA-KWE", "FootprintName": "SMA-KWE"}, [("1", "s1", "GND"), ("2", "s2", "GND"), ("5", "s5", "$1N20")])
    add("c_uvco", "U3", "fp_ic4", 1800, 300, {"DeviceName": "MAX2750EUA", "Value": "MAX2750EUA"}, [("1", "i1", "5V"), ("2", "i2", "$1N20"), ("3", "i3", "GND"), ("4", "i4", "$1N21")])

    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    doc = parse_epcb2(pcb_path)
    doc.component_pin_meta["c_uop"] = {
        "1": {"name": "OUT1", "net": "$1N3"},
        "2": {"name": "VCC-", "net": "GND"},
        "3": {"name": "IN1+", "net": "$1N2"},
        "4": {"name": "VCC+", "net": "5V"},
    }
    doc.component_pin_meta["c_uvco"] = {
        "1": {"name": "VCC", "net": "5V"},
        "2": {"name": "TUNE", "net": "$1N20"},
        "3": {"name": "GND", "net": "GND"},
        "4": {"name": "OUT", "net": "$1N21"},
    }

    domains = classify_coax_connector_domains(doc)
    assert domains["c_jin"]["port_kind"] == "low_freq_analog" and domains["c_jin"]["direction"] == "in"
    assert domains["c_jout"]["port_kind"] == "low_freq_analog" and domains["c_jout"]["direction"] == "out"
    assert domains["c_jrf"]["port_kind"] == "rf_high_freq"
    assert domains["c_jtune"]["port_kind"] == "dc_control"

    # Bring-up checklist differentiates low-freq (no VNA S11!) vs true RF (keeps VNA S11!) vs DC tune
    chk = generate_bringup_checklist(doc)
    fc_by_des = {fc["designator"]: fc for fc in chk["stages"]["stage_3_functional_thermal_polarity"]["functional_checkpoints"]}
    assert "低频模拟" in fc_by_des["J1"]["domain"] and "信号发生器" in fc_by_des["J1"]["check_hint"] and "上电后 VNA" not in fc_by_des["J1"]["check_hint"]
    assert "低频模拟" in fc_by_des["J2"]["domain"] and "示波器" in fc_by_des["J2"]["check_hint"] and "上电后 VNA" not in fc_by_des["J2"]["check_hint"]
    assert "射频 SMA" in fc_by_des["J3"]["domain"] and "VNA" in fc_by_des["J3"]["check_hint"]
    assert "直流调谐" in fc_by_des["J4"]["domain"] and "直流源" in fc_by_des["J4"]["check_hint"]

    # Silkscreen fixer prints SIG IN / SIG OUT / VTUNE instead of RF 50R on non-RF SMAs, while keeping RF 50R on J3
    silk = apply_interface_polarity_silkscreen(doc, SafeEpcb2Patcher(doc), dry_run=True)
    lbl_by_des = {it["designator"]: it["text"] for it in silk["labels"]}
    assert lbl_by_des["J1"] == "SIG IN"
    assert lbl_by_des["J2"] == "SIG OUT"
    assert lbl_by_des["J3"] == "RF 50R"
    assert lbl_by_des["J4"] == "VTUNE"

    # DFM audit also distinguishes analog_coax / dc_coax vs true RF coax
    dfm_silk = {f.designators[0]: f for f in check_dfm_hand_solder_and_testability(doc) if f.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING"}
    assert "低频模拟同轴接口" in dfm_silk["J1"].message and "低频模拟同轴接口" in dfm_silk["J2"].message
    assert "射频同轴接口" in dfm_silk["J3"].message
    assert "直流调谐/控制同轴接口" in dfm_silk["J4"].message


