"""Comprehensive tests for high-speed bus timing physics, PMIC power-tree/via-array audit,
BGA backside decoupling, locked core zones, and PreflightReport integration.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import pytest
from shapely.geometry import Point

from rf_pilot.engine.bus_timing import (
    audit_highspeed_bus_timing,
    build_stackup_layer_profiles,
    check_highspeed_bus_timing,
    discover_highspeed_bus_groups,
    layer_propagation_delay_ps_per_mil,
)
from rf_pilot.engine.pmic_audit import (
    audit_pmic_and_bga_power,
    build_locked_core_union,
    check_pmic_and_bga_power,
    detect_locked_core_zones,
    estimate_rail_peak_current_a,
    single_via_ampacity_a,
)
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.eprj3.parser import MIL_TO_MM, parse_epcb2
from rf_pilot.physics.impedance import C0_MM_PER_NS


_REPO_ROOT = Path(__file__).resolve().parent.parent


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 20.0, h: float = 20.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_path(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _stackup_8layer_records(
    *,
    core_thickness_mil: float = 10.0,
    prepreg_thickness_mil: float = 4.0,
    er: float = 4.2,
) -> list[str]:
    """Build 8-layer stackup records: L1, L15, L16, L17, L18, L19, L20, L2 with SUBSTRATE gaps."""
    copper_defs = [
        (1, "TOP", "TopLayer", 1.378),
        (15, "PLANE", "Inner1_GND", 0.689),
        (16, "SIGNAL", "Inner2_SIG1", 0.689),
        (17, "PLANE", "Inner3_PWR", 0.689),
        (18, "SIGNAL", "Inner4_SIG2", 0.689),
        (19, "PLANE", "Inner5_GND", 0.689),
        (20, "SIGNAL", "Inner6_SIG3", 0.689),
        (2, "BOTTOM", "BottomLayer", 1.378),
    ]
    sub_gaps = [
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
    ]
    recs: list[str] = []
    ticket = 1
    z_idx = 100
    for idx, (lid, ltype, lname, cu_thk) in enumerate(copper_defs):
        recs.append(_rec("LAYER", json.dumps(["LAYER", lid]), ticket, {"layerType": ltype, "layerName": lname, "use": True}))
        ticket += 1
        recs.append(
            _rec("LAYER_PHYS", json.dumps(["LAYER_PHYS", lid]), ticket, {"material": "CU", "thickness": cu_thk, "zIndex": z_idx})
        )
        ticket += 1
        z_idx += 10
        if idx < len(sub_gaps):
            sub_id = 361 + idx
            recs.append(
                _rec("LAYER", json.dumps(["LAYER", sub_id]), ticket, {"layerType": "SUBSTRATE", "layerName": f"SUB{idx+1}", "use": True})
            )
            ticket += 1
            recs.append(
                _rec(
                    "LAYER_PHYS",
                    json.dumps(["LAYER_PHYS", sub_id]),
                    ticket,
                    {"material": "FR4", "thickness": sub_gaps[idx], "permittivity": er, "zIndex": z_idx},
                )
            )
            ticket += 1
            z_idx += 10
    return recs


def _board_outline_records(x0: float, y0: float, x1: float, y1: float, start_ticket: int = 90) -> list[str]:
    return [
        _rec("LAYER", '["LAYER",11]', start_ticket, {"layerType": "OUTLINE", "layerName": "BoardOutLine", "use": True}),
        _rec("POLY", "bo_outline", start_ticket + 1, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 8.0, "path": _rect_path(x0, y0, x1, y1)}),
    ]


def test_cross_layer_velocity_trap_bus_skew(tmp_path: Path) -> None:
    """Verify length-matched outer L1 microstrip vs inner L16 stripline triggers BUS_GROUP_TIMING_SKEW velocity trap."""
    p = tmp_path / "velocity_trap.epcb2"
    recs = (
        ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"vel-trap","client":"t"}|']
        + _stackup_8layer_records(core_thickness_mil=12.0, prepreg_thickness_mil=4.5, er=4.2)
        + _board_outline_records(0, 0, 1600, 1000)
        + [
            # Solid reference planes on L15 and L17 so dual-ref split doesn't also fire
            _rec("POUR", "p_l15", 200, {"netName": "GND", "layerId": 15, "path": _rect_path(0, 0, 1600, 1000)}),
            _rec("POUR", "p_l17", 201, {"netName": "GND", "layerId": 17, "path": _rect_path(0, 0, 1600, 1000)}),
            # Pads on Top L1 for both DDR_DQ0 and DDR_DQ1 (length = 1000 mil each)
            _rec("PAD", "p_dq0_a", 210, _pad_dict("DDR_DQ0", 1, "1", 200, 300)),
            _rec("PAD", "p_dq0_b", 211, _pad_dict("DDR_DQ0", 1, "2", 1200, 300)),
            _rec("PAD", "p_dq1_a", 212, _pad_dict("DDR_DQ1", 1, "1", 200, 500)),
            _rec("PAD", "p_dq1_b", 213, _pad_dict("DDR_DQ1", 1, "2", 1200, 500)),
            # DDR_DQ0 routed entirely on outer microstrip L1 (1000 mil)
            _rec("LINE", "dq0_l1", 220, {"netName": "DDR_DQ0", "layerId": 1, "startX": 200, "startY": 300, "endX": 1200, "endY": 300, "width": 5.0}),
            # DDR_DQ1 drops through vias at endpoints onto inner stripline L16 (exact same 1000 mil!)
            _rec("VIA", "dq1_v1", 221, {"netName": "DDR_DQ1", "centerX": 200, "centerY": 500, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": "NORMAL"}),
            _rec("LINE", "dq1_l16", 222, {"netName": "DDR_DQ1", "layerId": 16, "startX": 200, "startY": 500, "endX": 1200, "endY": 500, "width": 5.0}),
            _rec("VIA", "dq1_v2", 223, {"netName": "DDR_DQ1", "centerX": 1200, "centerY": 500, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": "NORMAL"}),
        ]
    )
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)

    profiles = build_stackup_layer_profiles(doc)
    assert profiles[1].mode == "microstrip"
    assert profiles[16].mode == "stripline"
    tpd_l1 = layer_propagation_delay_ps_per_mil(doc, 1, 5.0, profiles=profiles)
    tpd_l16 = layer_propagation_delay_ps_per_mil(doc, 16, 5.0, profiles=profiles)
    assert 0.14 < tpd_l1 < 0.16
    assert 0.17 < tpd_l16 < 0.18
    assert tpd_l16 > tpd_l1

    groups = discover_highspeed_bus_groups(doc)
    assert any(g.group_name == "DDR_BYTE0" and g.bus_type == "LPDDR4_BYTE" for g in groups)

    rep = audit_highspeed_bus_timing(doc)
    assert rep.timing_skew_fail_count == 1
    assert rep.cross_layer_velocity_trap_count == 1
    grp = next(g for g in rep.bus_groups if g.group_name == "DDR_BYTE0")
    assert grp.length_skew_mil == 0.0
    assert grp.skew_ps > 15.0
    assert grp.cross_layer_velocity_trap is True
    assert grp.velocity_skew_ps > 15.0
    assert grp.via_skew_ps > 0.0
    assert grp.passed is False

    issue = next(i for i in rep.issues if i.code == "BUS_GROUP_TIMING_SKEW")
    assert issue.metrics["cross_layer_velocity_trap"] is True
    assert issue.metrics["length_skew_mil"] == 0.0
    assert issue.metrics["skew_ps"] > 15.0


def test_8layer_stripline_dual_reference_plane_split(tmp_path: Path) -> None:
    """Verify inner L16 stripline crossing a split lower L17 plane triggers STRIPLINE_DUAL_REF_PLANE_SPLIT, while solid planes pass."""
    def _build_board(split_l17: bool) -> Path:
        recs = (
            ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"dual-ref","client":"t"}|']
            + _stackup_8layer_records(core_thickness_mil=8.0, prepreg_thickness_mil=4.0, er=4.2)
            + _board_outline_records(0, 0, 1200, 800)
            + [
                # Upper reference L15 is solid GND
                _rec("POUR", "p_l15_gnd", 200, {"netName": "GND", "layerId": 15, "path": _rect_path(10, 10, 1190, 790)}),
                # Two DDR nets routed purely on inner L16 across x=200..900
                _rec("LINE", "dq0", 210, {"netName": "DDR_DQ0", "layerId": 16, "startX": 200, "startY": 350, "endX": 900, "endY": 350, "width": 5.0}),
                _rec("LINE", "dq1", 211, {"netName": "DDR_DQ1", "layerId": 16, "startX": 200, "startY": 450, "endX": 900, "endY": 450, "width": 5.0}),
            ]
        )
        if split_l17:
            # Lower reference L17 split into two islands with 100 mil moat at x = 500..600
            recs.append(_rec("POUR", "p_l17_a", 202, {"netName": "VCC3V3", "layerId": 17, "path": _rect_path(10, 10, 500, 790)}))
            recs.append(_rec("POUR", "p_l17_b", 203, {"netName": "VCC1V8", "layerId": 17, "path": _rect_path(600, 10, 1190, 790)}))
        else:
            recs.append(_rec("POUR", "p_l17_solid", 202, {"netName": "VCC3V3", "layerId": 17, "path": _rect_path(10, 10, 1190, 790)}))

        fp = tmp_path / f"dual_ref_{'split' if split_l17 else 'solid'}.epcb2"
        fp.write_text("\n".join(recs) + "\n", encoding="utf-8")
        return fp

    rep_split = audit_highspeed_bus_timing(parse_epcb2(_build_board(split_l17=True)))
    split_issues = [i for i in rep_split.issues if i.code == "STRIPLINE_DUAL_REF_PLANE_SPLIT"]
    assert rep_split.dual_ref_split_count == 2
    assert len(split_issues) == 2
    for iss in split_issues:
        assert iss.severity == "CRITICAL"
        assert iss.metrics["signal_layer"] == 16
        assert iss.metrics["missing_ref_layers"] == [17]
        assert abs(iss.metrics["gap_mil"] - 100.0) <= 2.0

    rep_solid = audit_highspeed_bus_timing(parse_epcb2(_build_board(split_l17=False)))
    assert rep_solid.dual_ref_split_count == 0
    assert [i for i in rep_solid.issues if i.code == "STRIPLINE_DUAL_REF_PLANE_SPLIT"] == []


def test_highspeed_via_stub_resonance_and_blind_or_short_exempt(tmp_path: Path) -> None:
    """Verify thick-board L1->L16 NORMAL via triggers HS_VIA_STUB_RESONANCE with exact f_notch_ghz; short stub & BLIND via pass."""
    def _build_stub_board(target_layer: int, via_type: str) -> Path:
        # Total thickness ~ 115 mil: L1(0), ..., L16(~37), ..., L2(~115) -> ~78 mil stub (f_onset < 5 GHz -> CRITICAL)
        recs = (
            ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"via-stub","client":"t"}|']
            + _stackup_8layer_records(core_thickness_mil=30.0, prepreg_thickness_mil=4.5, er=4.2)
            + _board_outline_records(0, 0, 1000, 800)
            + [
                _rec("LINE", "usb_l1", 200, {"netName": "USB3_HOST1_SSTXP", "layerId": 1, "startX": 100, "startY": 400, "endX": 300, "endY": 400, "width": 5.0}),
                _rec("VIA", "usb_via", 201, {"netName": "USB3_HOST1_SSTXP", "centerX": 300, "centerY": 400, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": via_type}),
                _rec("LINE", "usb_inner", 202, {"netName": "USB3_HOST1_SSTXP", "layerId": target_layer, "startX": 300, "startY": 400, "endX": 700, "endY": 400, "width": 5.0}),
            ]
        )
        fp = tmp_path / f"stub_L{target_layer}_{via_type}.epcb2"
        fp.write_text("\n".join(recs) + "\n", encoding="utf-8")
        return fp

    # 1. Long stub: L1 -> L16 on ~115 mil thick board leaves ~78 mil hanging barrel stub (f_onset < 5 GHz -> CRITICAL)
    doc_long = parse_epcb2(_build_stub_board(target_layer=16, via_type="NORMAL"))
    rep_long = audit_highspeed_bus_timing(doc_long)
    assert rep_long.via_stub_issue_count == 1
    stub_issue = next(i for i in rep_long.issues if i.code == "HS_VIA_STUB_RESONANCE")
    assert stub_issue.severity == "CRITICAL"
    assert stub_issue.net_name == "USB3_HOST1_SSTXP"

    profs = build_stackup_layer_profiles(doc_long)
    expected_stub_mil = profs[2].z_mil - profs[16].z_mil
    expected_notch_ghz = C0_MM_PER_NS / (4.0 * (expected_stub_mil * MIL_TO_MM) * math.sqrt(4.2))
    assert abs(stub_issue.metrics["stub_mil"] - expected_stub_mil) <= 0.2
    assert abs(stub_issue.metrics["f_notch_ghz"] - expected_notch_ghz) <= 0.15

    # 2. Short stub (< 15 mil): L1 -> L20 near bottom surface
    rep_short = audit_highspeed_bus_timing(parse_epcb2(_build_stub_board(target_layer=20, via_type="NORMAL")))
    assert profs[2].z_mil - profs[20].z_mil < 15.0
    assert rep_short.via_stub_issue_count == 0

    # 3. BLIND via on L1 -> L16 leaves no hanging stub
    rep_blind = audit_highspeed_bus_timing(parse_epcb2(_build_stub_board(target_layer=16, via_type="BLIND")))
    assert rep_blind.via_stub_issue_count == 0


def test_pmic_power_tree_and_via_array_ampacity(tmp_path: Path) -> None:
    """Verify PMIC + external DCDC power tree discovery and CRITICAL PMIC_POWER_VIA_ARRAY_UNDERSIZED vs adequate array."""
    def _build_pmic_board(via_count: int, via_hole_mil: float) -> Path:
        recs = (
            ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pmic-via","client":"t"}|']
            + _stackup_8layer_records(core_thickness_mil=10.0, prepreg_thickness_mil=4.0, er=4.2)
            + _board_outline_records(0, 0, 1500, 1200)
            + [
                # PMIC RK809-5 driving BUCK1 via L1 -> VDD_LOGIC and LDO1 -> VCC_1V8
                _rec("COMPONENT", "u_pmic", 200, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "RK809-5"}}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","1","p1"]', 201, {"padNet": "VCC5V0_SYS"}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","2","p2"]', 202, {"padNet": "SW_LOGIC"}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","3","p3"]', 203, {"padNet": "VCC_1V8"}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","4","p4"]', 204, {"padNet": "GND"}),
                _rec("COMPONENT", "l_logic", 205, {"layerId": 1, "x": 520, "y": 400, "angle": 0, "attrs": {"Designator": "L1", "DeviceName": "1uH"}}),
                _rec("PAD_NET", '["PAD_NET","l_logic","1","lp1"]', 206, {"padNet": "SW_LOGIC"}),
                _rec("PAD_NET", '["PAD_NET","l_logic","2","lp2"]', 207, {"padNet": "VDD_LOGIC"}),
                # External DC-DC SY8113 driving L2 -> VDD_CPU (3.0 A rail)
                _rec("COMPONENT", "u_dcdc", 210, {"layerId": 1, "x": 400, "y": 800, "angle": 0, "attrs": {"Designator": "U4", "DeviceName": "SY8113"}}),
                _rec("PAD_NET", '["PAD_NET","u_dcdc","1","dp1"]', 211, {"padNet": "VCC5V0_SYS"}),
                _rec("PAD_NET", '["PAD_NET","u_dcdc","2","dp2"]', 212, {"padNet": "SW_CPU"}),
                _rec("PAD_NET", '["PAD_NET","u_dcdc","3","dp3"]', 213, {"padNet": "GND"}),
                _rec("COMPONENT", "l_cpu__", 214, {"layerId": 1, "x": 520, "y": 800, "angle": 0, "attrs": {"Designator": "L2", "DeviceName": "0.47uH"}}),
                _rec("PAD_NET", '["PAD_NET","l_cpu__","1","lcp1"]', 215, {"padNet": "SW_CPU"}),
                _rec("PAD_NET", '["PAD_NET","l_cpu__","2","lcp2"]', 216, {"padNet": "VDD_CPU"}),
                # Route VDD_CPU from L1 across vias to inner L17
                _rec("LINE", "vcpu_l1", 220, {"netName": "VDD_CPU", "layerId": 1, "startX": 520, "startY": 800, "endX": 700, "endY": 800, "width": 40.0}),
                _rec("LINE", "vcpu_l17", 221, {"netName": "VDD_CPU", "layerId": 17, "startX": 700, "startY": 800, "endX": 1000, "endY": 800, "width": 40.0}),
            ]
        )
        for k in range(via_count):
            recs.append(
                _rec(
                    "VIA",
                    f"vcpu_v{k}",
                    230 + k,
                    {
                        "netName": "VDD_CPU",
                        "centerX": 700,
                        "centerY": 780 + k * 20,
                        "holeDiameter": via_hole_mil,
                        "viaDiameter": via_hole_mil + 8.0,
                        "viaType": "NORMAL",
                    },
                )
            )
        fp = tmp_path / f"pmic_{via_count}x{via_hole_mil}mil.epcb2"
        fp.write_text("\n".join(recs) + "\n", encoding="utf-8")
        return fp

    # Undersized: 2 x 6-mil vias (~1.48 A capacity for 3.0 A VDD_CPU) -> CRITICAL
    rep_bad = audit_pmic_and_bga_power(parse_epcb2(_build_pmic_board(via_count=2, via_hole_mil=6.0)))
    assert rep_bad.pmic_count == 1
    assert rep_bad.dcdc_count == 1
    assert any(e["regulator"] == "U3" and e["child_rail"] == "VDD_LOGIC" and e["inductor"] == "L1" for e in rep_bad.power_tree_edges)
    assert any(e["regulator"] == "U4" and e["child_rail"] == "VDD_CPU" and e["inductor"] == "L2" for e in rep_bad.power_tree_edges)

    i_cpu, _ = estimate_rail_peak_current_a("VDD_CPU")
    assert i_cpu == 3.0
    assert single_via_ampacity_a(6.0, 20.0) < 0.85

    via_issue = next(i for i in rep_bad.issues if i.code == "PMIC_POWER_VIA_ARRAY_UNDERSIZED" and i.net_name == "VDD_CPU")
    assert via_issue.severity == "CRITICAL"
    assert via_issue.metrics["via_count"] == 2
    assert via_issue.metrics["required_current_a"] == 3.0
    assert via_issue.metrics["total_via_capacity_a"] < 1.65

    # Adequate: 6 x 12-mil vias (~7.38 A capacity > 3.0 A) -> passes!
    rep_ok = audit_pmic_and_bga_power(parse_epcb2(_build_pmic_board(via_count=6, via_hole_mil=12.0)))
    assert [i for i in rep_ok.issues if i.code == "PMIC_POWER_VIA_ARRAY_UNDERSIZED"] == []


def test_bga_backside_decoupling_and_locked_core_zones(tmp_path: Path) -> None:
    """Verify BGA_BACKSIDE_DECOUPLING_SPARSE detection & clearance with backside 100nF caps + locked core zones."""
    def _build_bga_board(with_backside_caps: bool) -> Path:
        recs = (
            ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"bga-decap","client":"t"}|']
            + _stackup_8layer_records(core_thickness_mil=10.0, prepreg_thickness_mil=4.0, er=4.2)
            + _board_outline_records(0, 0, 2500, 2000)
            + [
                # U1: RK3566 BGA-565 (19mm x 19mm ~= 748 x 748 mil) centered at (1200, 1000)
                _rec(
                    "COMPONENT",
                    "u_soc_",
                    200,
                    {
                        "layerId": 1,
                        "x": 1200,
                        "y": 1000,
                        "angle": 0,
                        "attrs": {
                            "Designator": "U1",
                            "DeviceName": "RK3566",
                            "3D Model Title": "BGA-565_L19.0-W19.0-P0.80",
                        },
                    },
                ),
                # U2: LPDDR4X memory at (2000, 1000)
                _rec(
                    "COMPONENT",
                    "u_ddr_",
                    201,
                    {
                        "layerId": 1,
                        "x": 2000,
                        "y": 1000,
                        "angle": 0,
                        "attrs": {"Designator": "U2", "DeviceName": "LPDDR4X", "3D Model Title": "BGA-200_L15.0-W10.0"},
                    },
                ),
                # U3: RK809-5 PMIC at (500, 1000)
                _rec(
                    "COMPONENT",
                    "u_pmic",
                    202,
                    {
                        "layerId": 1,
                        "x": 500,
                        "y": 1000,
                        "angle": 0,
                        "attrs": {"Designator": "U3", "DeviceName": "RK809-5", "3D Model Title": "QFN-68_L7.0-W7.0"},
                    },
                ),
                _rec("PAD_NET", '["PAD_NET","u_soc_","1","sp1"]', 210, {"padNet": "VDD_CPU"}),
                _rec("PAD_NET", '["PAD_NET","u_soc_","2","sp2"]', 211, {"padNet": "GND"}),
                _rec("PAD_NET", '["PAD_NET","u_ddr_","1","dp1"]', 212, {"padNet": "VCC_DDR"}),
                _rec("PAD_NET", '["PAD_NET","u_ddr_","2","dp2"]', 213, {"padNet": "GND"}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","1","pp1"]', 214, {"padNet": "VCC5V0_SYS"}),
                _rec("PAD_NET", '["PAD_NET","u_pmic","2","pp2"]', 215, {"padNet": "VDD_CPU"}),
            ]
        )
        if with_backside_caps:
            # Place backside (layerId=2) 0402 100nF caps directly under U1 and U2
            recs.extend(
                [
                    _rec("COMPONENT", "c_cpu1", 230, {"layerId": 2, "x": 1180, "y": 980, "angle": 0, "attrs": {"Designator": "C10", "DeviceName": "100nF", "Value": "100nF", "FootprintName": "C0402"}}),
                    _rec("PAD_NET", '["PAD_NET","c_cpu1","1","c1p1"]', 231, {"padNet": "VDD_CPU"}),
                    _rec("PAD_NET", '["PAD_NET","c_cpu1","2","c1p2"]', 232, {"padNet": "GND"}),
                    _rec("COMPONENT", "c_ddr1", 233, {"layerId": 2, "x": 1980, "y": 1000, "angle": 0, "attrs": {"Designator": "C11", "DeviceName": "100nF", "Value": "100nF", "FootprintName": "C0402"}}),
                    _rec("PAD_NET", '["PAD_NET","c_ddr1","1","c2p1"]', 234, {"padNet": "VCC_DDR"}),
                    _rec("PAD_NET", '["PAD_NET","c_ddr1","2","c2p2"]', 235, {"padNet": "GND"}),
                ]
            )
        fp = tmp_path / f"bga_{'with_caps' if with_backside_caps else 'sparse'}.epcb2"
        fp.write_text("\n".join(recs) + "\n", encoding="utf-8")
        return fp

    doc_sparse = parse_epcb2(_build_bga_board(with_backside_caps=False))
    rep_sparse = audit_pmic_and_bga_power(doc_sparse)
    sparse_vdd_cpu = [i for i in rep_sparse.issues if i.code == "BGA_BACKSIDE_DECOUPLING_SPARSE" and i.net_name == "VDD_CPU"]
    assert len(sparse_vdd_cpu) == 1
    assert sparse_vdd_cpu[0].severity == "CRITICAL"

    zones = detect_locked_core_zones(doc_sparse)
    zone_des = {z["designator"] for z in zones}
    assert {"U1", "U2", "U3"}.issubset(zone_des)
    locked_union, _ = build_locked_core_union(doc_sparse)
    assert locked_union.contains(Point(1200, 1000))
    assert locked_union.contains(Point(2000, 1000))
    assert locked_union.contains(Point(500, 1000))

    doc_ok = parse_epcb2(_build_bga_board(with_backside_caps=True))
    rep_ok = audit_pmic_and_bga_power(doc_ok)
    assert [i for i in rep_ok.issues if i.code == "BGA_BACKSIDE_DECOUPLING_SPARSE"] == []


def test_preflight_integration_all_5_rules_and_zero_false_positives_on_cases(tmp_path: Path) -> None:
    """Verify all 5 new rules surface in PreflightReport (JSON-serializable) and clean 4-layer cases emit 0 new issues."""
    # Combined synthetic 8-layer board triggering all 5 new rule codes
    p = tmp_path / "all_5_rules.epcb2"
    recs = (
        ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"all-5","client":"t"}|']
        + _stackup_8layer_records(core_thickness_mil=30.0, prepreg_thickness_mil=4.5, er=4.2)
        + _board_outline_records(0, 0, 2600, 2000)
        + [
            # L15 solid GND; L17 split power plane with 100 mil gap at x = 700..800
            _rec("POUR", "p_l15", 200, {"netName": "GND", "layerId": 15, "path": _rect_path(10, 10, 2590, 1990)}),
            _rec("POUR", "p_l17_a", 201, {"netName": "VCC3V3", "layerId": 17, "path": _rect_path(10, 10, 700, 1990)}),
            _rec("POUR", "p_l17_b", 202, {"netName": "VCC1V8", "layerId": 17, "path": _rect_path(800, 10, 2590, 1990)}),
            # 1) BUS_GROUP_TIMING_SKEW + 2) STRIPLINE_DUAL_REF_PLANE_SPLIT
            _rec("LINE", "dq0", 210, {"netName": "DDR_DQ0", "layerId": 1, "startX": 300, "startY": 300, "endX": 1300, "endY": 300, "width": 5.0}),
            _rec("LINE", "dq1", 211, {"netName": "DDR_DQ1", "layerId": 16, "startX": 300, "startY": 400, "endX": 1300, "endY": 400, "width": 5.0}),
            # 3) HS_VIA_STUB_RESONANCE (USB3 L1 -> L16 via on ~94 mil board)
            _rec("LINE", "u3_l1", 220, {"netName": "USB3_HOST1_SSTXP", "layerId": 1, "startX": 300, "startY": 600, "endX": 500, "endY": 600, "width": 5.0}),
            _rec("VIA", "u3_via", 221, {"netName": "USB3_HOST1_SSTXP", "centerX": 500, "centerY": 600, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": "NORMAL"}),
            _rec("LINE", "u3_l16", 222, {"netName": "USB3_HOST1_SSTXP", "layerId": 16, "startX": 500, "startY": 600, "endX": 700, "endY": 600, "width": 5.0}),
            # 4) PMIC_POWER_VIA_ARRAY_UNDERSIZED + 5) BGA_BACKSIDE_DECOUPLING_SPARSE
            _rec("COMPONENT", "u_pmic", 230, {"layerId": 1, "x": 1500, "y": 1000, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "RK809-5"}}),
            _rec("PAD_NET", '["PAD_NET","u_pmic","1","p1"]', 231, {"padNet": "VCC5V0_SYS"}),
            _rec("PAD_NET", '["PAD_NET","u_pmic","2","p2"]', 232, {"padNet": "SW_CPU"}),
            _rec("PAD_NET", '["PAD_NET","u_pmic","3","p3"]', 233, {"padNet": "GND"}),
            _rec("COMPONENT", "l_cpu", 234, {"layerId": 1, "x": 1600, "y": 1000, "angle": 0, "attrs": {"Designator": "L1", "DeviceName": "0.47uH"}}),
            _rec("PAD_NET", '["PAD_NET","l_cpu","1","lp1"]', 235, {"padNet": "SW_CPU"}),
            _rec("PAD_NET", '["PAD_NET","l_cpu","2","lp2"]', 236, {"padNet": "VDD_CPU"}),
            _rec("COMPONENT", "u_soc", 237, {"layerId": 1, "x": 2000, "y": 1000, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "RK3566", "3D Model Title": "BGA-565_L19.0-W19.0-P0.80"}}),
            _rec("PAD_NET", '["PAD_NET","u_soc","1","sp1"]', 238, {"padNet": "VDD_CPU"}),
            _rec("PAD_NET", '["PAD_NET","u_soc","2","sp2"]', 239, {"padNet": "GND"}),
            _rec("LINE", "vcpu_1", 240, {"netName": "VDD_CPU", "layerId": 1, "startX": 1600, "startY": 1000, "endX": 1800, "endY": 1000, "width": 40.0}),
            _rec("VIA", "vcpu_v1", 241, {"netName": "VDD_CPU", "centerX": 1800, "centerY": 990, "holeDiameter": 6.0, "viaDiameter": 14.0, "viaType": "NORMAL"}),
            _rec("VIA", "vcpu_v2", 242, {"netName": "VDD_CPU", "centerX": 1800, "centerY": 1010, "holeDiameter": 6.0, "viaDiameter": 14.0, "viaType": "NORMAL"}),
            _rec("LINE", "vcpu_2", 243, {"netName": "VDD_CPU", "layerId": 16, "startX": 1800, "startY": 1000, "endX": 2000, "endY": 1000, "width": 40.0}),
        ]
    )
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")

    doc = parse_epcb2(p)
    rep = run_preflight_audit(doc)
    codes = {f.code for f in rep.findings}
    assert {
        "BUS_GROUP_TIMING_SKEW",
        "STRIPLINE_DUAL_REF_PLANE_SPLIT",
        "HS_VIA_STUB_RESONANCE",
        "PMIC_POWER_VIA_ARRAY_UNDERSIZED",
        "BGA_BACKSIDE_DECOUPLING_SPARSE",
    }.issubset(codes)
    assert rep.hs_bus_timing_issue_count == len(check_highspeed_bus_timing(doc))
    assert rep.pmic_power_issue_count == len(check_pmic_and_bga_power(doc))
    assert rep.hs_bus_timing_issue_count >= 3
    assert rep.pmic_power_issue_count >= 2
    assert rep.confirmed_critical_count >= 4
    assert rep.bringup_ready is False

    # 100% JSON-serializable report check
    payload = json.dumps(rep.to_dict(), ensure_ascii=False)
    assert "BUS_GROUP_TIMING_SKEW" in payload
    assert "PMIC_POWER_VIA_ARRAY_UNDERSIZED" in payload

    # Zero false positives on existing 4-layer case boards
    new_rule_codes = {
        "BUS_GROUP_TIMING_SKEW",
        "STRIPLINE_DUAL_REF_PLANE_SPLIT",
        "HS_VIA_STUB_RESONANCE",
        "PMIC_POWER_VIA_ARRAY_UNDERSIZED",
        "BGA_BACKSIDE_DECOUPLING_SPARSE",
    }
    for case_rel in (
        "cases/full_board_reshape_4layer/pcb/PCB1.epcb2",
        "cases/esp32_2g4_4layer/pcb/PCB1.epcb2",
    ):
        case_path = _REPO_ROOT / case_rel
        assert case_path.exists()
        case_rep = run_preflight_audit(parse_epcb2(case_path))
        assert case_rep.hs_bus_timing_issue_count == 0
        assert case_rep.pmic_power_issue_count == 0
        assert not (new_rule_codes & {f.code for f in case_rep.findings})


_RK3566_PCB = _REPO_ROOT / "output" / "taishanpi_rk3566" / "PCB_RK3566.epcb2"


@pytest.mark.skipif(not _RK3566_PCB.exists(), reason="Real 8-layer RK3566 fixture not present")
def test_real_8layer_rk3566_smoke() -> None:
    """Smoke test on real 8-layer RK3566 board: speed (<5s), >=12 bus groups, >=4 locked zones, >=15 power edges."""
    t0 = time.perf_counter()
    doc = parse_epcb2(_RK3566_PCB)
    bus_rep = audit_highspeed_bus_timing(doc)
    pmic_rep = audit_pmic_and_bga_power(doc)
    elapsed_s = time.perf_counter() - t0

    assert elapsed_s < 5.0
    assert bus_rep.copper_layer_count == 8
    assert len(bus_rep.bus_groups) >= 12
    bus_types = {g.bus_type for g in bus_rep.bus_groups}
    assert {"LPDDR4_BYTE", "LPDDR4_CA", "EMMC", "MIPI_DSI", "MIPI_CSI", "HDMI", "RGMII_TX", "RGMII_RX", "USB3_SERDES"}.issubset(bus_types)

    assert len(pmic_rep.locked_core_zones) >= 4
    zone_des = {z["designator"] for z in pmic_rep.locked_core_zones}
    assert {"U20", "U21", "U22", "U3"}.issubset(zone_des)
    assert len(pmic_rep.power_tree_edges) >= 15

    # Ensure both reports serialize cleanly to JSON
    json.dumps(bus_rep.to_dict(), ensure_ascii=False)
    json.dumps(pmic_rep.to_dict(), ensure_ascii=False)
