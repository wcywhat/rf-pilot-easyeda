"""Deterministic unit & real-board smoke tests for Rule #80 DC Power Rail IR-Drop & Temp Rise Analyzer."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.ir_drop import (
    COPPER_ALPHA_PER_C,
    COPPER_RHO_20C_OHM_M,
    IR_DROP_MODEL_BOUNDARY,
    MIL_TO_M,
    analyze_board_ir_drop,
    check_power_ir_drop,
    copper_resistivity_ohm_m,
    ipc2152_temp_rise_c,
    is_positive_power_rail,
    trace_segment_resistance_ohm,
    via_resistance_ohm,
)


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(
    net: str,
    layer: int,
    num: str,
    cx: float,
    cy: float,
    w: float = 20.0,
    h: float = 20.0,
    hole: dict | None = None,
) -> dict:
    d: dict = {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }
    if hole is not None:
        d["hole"] = hole
    return d


def _build_3v3_ldo_to_esp32_epcb2(
    path: Path,
    *,
    src_xy: tuple[float, float] = (100.0, 300.0),
    dst_xy: tuple[float, float] = (1100.0, 300.0),
    pad_layer: int = 1,
    extra_records: list[str] | None = None,
    four_layer: bool = False,
) -> Path:
    """Create a minimal deterministic LDO (U2: AMS1117-3.3) -> SoC (U1: ESP32-S3) board."""
    sx, sy = src_xy
    dx, dy = dst_xy
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"ir-drop-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
    ]
    if four_layer:
        recs.extend(
            [
                _rec("LAYER", '["LAYER",15]', 3, {"layerType": "SIGNAL", "layerName": "Inner1_GND", "use": True}),
                _rec("LAYER", '["LAYER",17]', 4, {"layerType": "SIGNAL", "layerName": "Inner2_PWR", "use": True}),
            ]
        )

    recs.extend(
        [
            _rec(
                "COMPONENT",
                "u_ldo_",
                10,
                {"layerId": 1, "x": sx, "y": sy, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "AMS1117-3.3"}},
            ),
            _rec(
                "COMPONENT",
                "u_soc_",
                11,
                {
                    "layerId": 1,
                    "x": dx,
                    "y": dy,
                    "angle": 0,
                    "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3-WROOM-1"},
                },
            ),
            _rec("PAD", "u_ldo_p1", 12, _pad_dict("5V", 1, "1", sx - 60.0, sy)),
            _rec("PAD", "u_ldo_p2", 13, _pad_dict("3V3", pad_layer, "2", sx, sy)),
            _rec("PAD", "u_ldo_p3", 14, _pad_dict("GND", 1, "3", sx, sy - 60.0)),
            _rec("PAD", "u_soc_p1", 15, _pad_dict("3V3", pad_layer, "1", dx, dy)),
            _rec("PAD", "u_soc_p2", 16, _pad_dict("GND", 1, "2", dx, dy - 60.0)),
            _rec("PAD_NET", '["PAD_NET","u_ldo_","1","lp1"]', 20, {"padNet": "5V"}),
            _rec("PAD_NET", '["PAD_NET","u_ldo_","2","lp2"]', 21, {"padNet": "3V3"}),
            _rec("PAD_NET", '["PAD_NET","u_ldo_","3","lp3"]', 22, {"padNet": "GND"}),
            _rec("PAD_NET", '["PAD_NET","u_soc_","1","sp1"]', 23, {"padNet": "3V3"}),
            _rec("PAD_NET", '["PAD_NET","u_soc_","2","sp2"]', 24, {"padNet": "GND"}),
        ]
    )
    if extra_records:
        recs.extend(extra_records)
    path.write_text("\n".join(recs) + "\n", encoding="utf-8")
    return path


def test_ohms_law_exact_analytical_1000mil_6mil_1oz_55c(tmp_path: Path) -> None:
    """Verify exact R = rho(55C) * L / (W * t) for a 1000 mil x 6 mil 1oz trace (unit + full graph)."""
    t_c = 55.0
    expected_rho = COPPER_RHO_20C_OHM_M * (1.0 + COPPER_ALPHA_PER_C * (t_c - 20.0))
    assert copper_resistivity_ohm_m(t_c) == pytest.approx(expected_rho, rel=1e-12)

    l_m = 1000.0 * MIL_TO_M
    w_m = 6.0 * MIL_TO_M
    t_m = 35.0e-6
    expected_r_ohm = expected_rho * l_m / (w_m * t_m)  # ~0.0910040 Ohm = 91.004 mOhm

    calc_r = trace_segment_resistance_ohm(1000.0, 6.0, 35.0, temp_c=t_c)
    assert calc_r == pytest.approx(expected_r_ohm, rel=1e-12)
    assert calc_r * 1000.0 == pytest.approx(91.004, abs=1e-3)

    # End-to-end graph verification on a 1000 mil x 6 mil outer 1oz 3V3 trace at 0.5 A
    epcb = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "ohms_1000x6.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(1100.0, 300.0),
        extra_records=[
            _rec(
                "LINE",
                "tr_1000x6",
                30,
                {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 1100.0, "endY": 300.0, "width": 6.0},
            )
        ],
    )
    rep = analyze_board_ir_drop(parse_epcb2(epcb), ambient_temp_c=55.0)
    assert rep.rails_analyzed == 1
    rail = rep.rails[0]
    assert rail.net_name == "3V3"
    assert rail.nominal_v == pytest.approx(3.3)
    path_res = rail.paths[0]
    assert path_res.load_current_a == pytest.approx(0.50)
    assert path_res.path_resistance_mohm == pytest.approx(expected_r_ohm * 1000.0, abs=0.01)
    assert path_res.delta_v_mv == pytest.approx(0.50 * expected_r_ohm * 1000.0, abs=0.05)
    assert path_res.drop_pct == pytest.approx((0.50 * expected_r_ohm) / 3.3 * 100.0, abs=0.02)
    expected_dt = ipc2152_temp_rise_c(0.50, 6.0, copper_thk_mil=35.0 / 25.4, is_internal=False)
    assert path_res.temp_rise_c == pytest.approx(expected_dt, abs=0.05)
    assert path_res.bottleneck is not None
    assert path_res.bottleneck.primitive_id == "tr_1000x6"
    assert path_res.bottleneck.width_mil == pytest.approx(6.0)
    assert path_res.bottleneck.length_mil == pytest.approx(1000.0)
    # 45.5 mV (1.38%) is well below 3% / 100 mV -> passes
    assert rep.passed is True
    assert rep.findings == []


def test_skinny_long_3v3_trace_triggers_warning_and_critical_ir_drop(tmp_path: Path) -> None:
    """Verify skinny 6 mil 3V3 traces trigger accurate WARNING and CRITICAL POWER_IR_DROP_EXCESSIVE findings."""
    rho_55 = copper_resistivity_ohm_m(55.0)

    # Case A: 6 mil x 3000 mil on 0.5oz inner layer (L17 without pour), 0.5 A
    # Analytical: R = 500 * rho / 17.5um = 546.024 mOhm, dV = 273.01 mV (8.27%) -> CRITICAL
    epcb_inner_crit = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "skinny_3000_inner_crit.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(3100.0, 300.0),
        pad_layer=1,
        four_layer=True,
        extra_records=[
            _rec("VIA", "v_src", 30, {"netName": "3V3", "centerX": 100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("VIA", "v_dst", 31, {"netName": "3V3", "centerX": 3100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec(
                "LINE",
                "tr_skinny_l17",
                32,
                {"netName": "3V3", "layerId": 17, "startX": 100.0, "startY": 300.0, "endX": 3100.0, "endY": 300.0, "width": 6.0},
            ),
        ],
    )
    findings_inner = check_power_ir_drop(parse_epcb2(epcb_inner_crit))
    assert len(findings_inner) == 1
    f_crit = findings_inner[0]
    assert f_crit.code == "POWER_IR_DROP_EXCESSIVE"
    assert f_crit.severity == "CRITICAL"
    assert f_crit.confidence == "CONFIRMED"
    assert f_crit.category == "pi_power"
    assert f_crit.net_name == "3V3"
    assert "U2" in f_crit.designators and "U1" in f_crit.designators
    expected_r_inner = (rho_55 * 3000.0 / (6.0 * 17.5e-6)) + 2.0 * via_resistance_ohm(12.0, 1.6, 55.0)
    assert f_crit.metrics["path_resistance_mohm"] == pytest.approx(expected_r_inner * 1000.0, abs=0.2)
    assert f_crit.metrics["delta_v_mv"] == pytest.approx(0.5 * expected_r_inner * 1000.0, abs=0.2)
    assert f_crit.metrics["drop_pct"] >= 8.0
    assert f_crit.metrics["bottleneck_width_mil"] == pytest.approx(6.0)
    assert f_crit.metrics["bottleneck_length_mil"] == pytest.approx(3000.0)
    assert f_crit.metrics["temp_rise_c"] > 30.0
    assert f_crit.metrics["model_boundary"] == IR_DROP_MODEL_BOUNDARY

    # Case B: 6 mil x 3000 mil on 1oz outer layer (L1), 0.5 A
    # Analytical: R = 500 * rho / 35um = 273.012 mOhm, dV = 136.51 mV (4.14%) -> WARNING (>= 100 mV / 3%)
    epcb_outer_warn = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "skinny_3000_outer_warn.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(3100.0, 300.0),
        extra_records=[
            _rec(
                "LINE",
                "tr_skinny_3000",
                30,
                {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 3100.0, "endY": 300.0, "width": 6.0},
            )
        ],
    )
    findings_warn = check_power_ir_drop(parse_epcb2(epcb_outer_warn), rail_currents_a={"3V3": 0.50})
    assert len(findings_warn) == 1
    fw = findings_warn[0]
    assert fw.code == "POWER_IR_DROP_EXCESSIVE"
    assert fw.severity == "WARNING"
    assert fw.metrics["delta_v_mv"] == pytest.approx(136.51, abs=0.1)
    assert fw.metrics["drop_pct"] == pytest.approx(4.14, abs=0.02)
    assert fw.metrics["bottleneck_width_mil"] == pytest.approx(6.0)

    # Case C: Same 6 mil x 3000 mil 1oz trace at 0.65 A (or 4000 mil at 0.5 A -> 182.01 mV, 5.52%) -> CRITICAL
    epcb_outer_crit = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "skinny_4000_outer_crit.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(4100.0, 300.0),
        extra_records=[
            _rec(
                "LINE",
                "tr_skinny_4000",
                30,
                {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 4100.0, "endY": 300.0, "width": 6.0},
            )
        ],
    )
    findings_outer_crit = check_power_ir_drop(parse_epcb2(epcb_outer_crit), rail_currents_a={"3V3": 0.50})
    assert len(findings_outer_crit) == 1
    foc = findings_outer_crit[0]
    assert foc.code == "POWER_IR_DROP_EXCESSIVE"
    assert foc.severity == "CRITICAL"
    assert foc.metrics["delta_v_mv"] == pytest.approx(182.01, abs=0.1)
    assert foc.metrics["drop_pct"] == pytest.approx(5.52, abs=0.02)
    assert foc.metrics["bottleneck_width_mil"] == pytest.approx(6.0)
    assert foc.metrics["bottleneck_length_mil"] == pytest.approx(4000.0)


def test_wide_40mil_trace_and_solid_l17_power_plane_zero_false_positives(tmp_path: Path) -> None:
    """Verify a 40 mil wide trace and a solid L17 power plane both pass with ZERO false alarms."""
    # Case A: 40 mil wide, 3000 mil long 3V3 trace at 0.5 A -> R ~ 40.95 mOhm, dV ~ 20.5 mV (0.62%) -> PASS
    epcb_wide = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "wide_40mil.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(3100.0, 300.0),
        extra_records=[
            _rec(
                "LINE",
                "tr_wide_40",
                30,
                {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 3100.0, "endY": 300.0, "width": 40.0},
            )
        ],
    )
    rep_wide = analyze_board_ir_drop(parse_epcb2(epcb_wide), rail_currents_a={"3V3": 0.50})
    assert rep_wide.passed is True
    assert rep_wide.findings == []
    assert rep_wide.rails[0].worst_delta_v_mv == pytest.approx(20.48, abs=0.1)

    # Case B: Solid L17 3V3 power plane + short L1 fanouts & vias 3000 mil apart -> ZERO false positives!
    pour_rect = [[0.0, 0.0, "L", 3500.0, 0.0, 3500.0, 800.0, 0.0, 800.0, 0.0, 0.0]]
    epcb_plane = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "solid_l17_plane.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(3100.0, 300.0),
        four_layer=True,
        extra_records=[
            _rec("POUR", "p_l17_3v3", 30, {"netName": "3V3", "layerId": 17, "name": "3V3", "order": 0, "path": pour_rect}),
            _rec("POURED", '["POURED","p_l17_3v3"]', 31, {"targetId": "p_l17_3v3", "pourFill": [{"fill": True, "path": pour_rect}]}),
            _rec("LINE", "fan_src", 32, {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 130.0, "endY": 300.0, "width": 20.0}),
            _rec("VIA", "via_src", 33, {"netName": "3V3", "centerX": 130.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("VIA", "via_dst", 34, {"netName": "3V3", "centerX": 3070.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("LINE", "fan_dst", 35, {"netName": "3V3", "layerId": 1, "startX": 3070.0, "startY": 300.0, "endX": 3100.0, "endY": 300.0, "width": 20.0}),
        ],
    )
    rep_plane = analyze_board_ir_drop(parse_epcb2(epcb_plane), rail_currents_a={"3V3": 0.50})
    assert rep_plane.passed is True
    assert rep_plane.findings == []
    assert rep_plane.rails[0].has_pour_plane is True
    assert 17 in rep_plane.rails[0].pour_layers
    assert rep_plane.rails[0].paths[0].uses_pour_plane is True
    # 2 * 0.82 mOhm fanout + 2 * 1.39 mOhm via + 2.0 mOhm pour bypass ~ 6.42 mOhm (< 10 mOhm)
    assert rep_plane.rails[0].worst_path_resistance_mohm < 10.0
    assert rep_plane.rails[0].worst_delta_v_mv < 5.0

    # Case C: Two DISCONNECTED L17 pour islands bridged only by a skinny 6 mil x 2000 mil L17 trace -> MUST catch!
    isl_left = [[0.0, 0.0, "L", 300.0, 0.0, 300.0, 600.0, 0.0, 600.0, 0.0, 0.0]]
    isl_right = [[2300.0, 0.0, "L", 2600.0, 0.0, 2600.0, 600.0, 2300.0, 600.0, 2300.0, 0.0]]
    epcb_split = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "split_l17_bridge.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(2500.0, 300.0),
        four_layer=True,
        extra_records=[
            _rec("POUR", "p_isl_a", 30, {"netName": "3V3", "layerId": 17, "name": "3V3_A", "order": 0, "path": isl_left}),
            _rec("POUR", "p_isl_b", 31, {"netName": "3V3", "layerId": 17, "name": "3V3_B", "order": 1, "path": isl_right}),
            _rec("VIA", "via_a", 32, {"netName": "3V3", "centerX": 100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("VIA", "via_b", 33, {"netName": "3V3", "centerX": 2500.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("LINE", "tr_bridge", 34, {"netName": "3V3", "layerId": 17, "startX": 300.0, "startY": 300.0, "endX": 2300.0, "endY": 300.0, "width": 6.0}),
        ],
    )
    findings_split = check_power_ir_drop(parse_epcb2(epcb_split), rail_currents_a={"3V3": 0.50})
    assert len(findings_split) == 1
    assert findings_split[0].code == "POWER_IR_DROP_EXCESSIVE"
    assert findings_split[0].severity == "CRITICAL"
    assert findings_split[0].metrics["bottleneck_id"] == "tr_bridge"


def test_via_barrel_physics_and_parallel_via_reduction(tmp_path: Path) -> None:
    """Verify exact cylindrical via resistance and automatic parallel-via resistance reduction (1 vs 4 vias)."""
    rho_55 = copper_resistivity_ohm_m(55.0)
    r_o = (12.0 * MIL_TO_M) / 2.0
    r_i = r_o - 25.0e-6
    expected_r_via = rho_55 * 1.6e-3 / (math.pi * (r_o * r_o - r_i * r_i))
    assert via_resistance_ohm(12.0, 1.6, 55.0) == pytest.approx(expected_r_via, rel=1e-12)

    # Compare 1 via vs 4 parallel vias connecting an L1 pour (source) to an L2 pour (load)
    pour_box = [[0.0, 0.0, "L", 500.0, 0.0, 500.0, 500.0, 0.0, 500.0, 0.0, 0.0]]

    def _run_with_n_vias(n_vias: int) -> float:
        recs = [
            _rec("POUR", "p_top", 30, {"netName": "3V3", "layerId": 1, "name": "3V3_T", "order": 0, "path": pour_box}),
            _rec("POUR", "p_bot", 31, {"netName": "3V3", "layerId": 2, "name": "3V3_B", "order": 1, "path": pour_box}),
        ]
        # Place U1 pad on layer 2 so current MUST traverse via(s) between L1 pour and L2 pour
        for k in range(n_vias):
            recs.append(
                _rec(
                    "VIA",
                    f"v_par_{k}",
                    40 + k,
                    {"netName": "3V3", "centerX": 200.0 + k * 45.0, "centerY": 250.0, "holeDiameter": 12.0, "viaDiameter": 24.0},
                )
            )
        epcb = tmp_path / f"par_vias_{n_vias}.epcb2"
        # Build manually so U2 is on L1 and U1 is on L2
        base = [
            '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"via-par","client":"t"}|',
            _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
            _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
            _rec("COMPONENT", "u_ldo_", 10, {"layerId": 1, "x": 100.0, "y": 250.0, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "AMS1117-3.3"}}),
            _rec("COMPONENT", "u_soc_", 11, {"layerId": 2, "x": 400.0, "y": 250.0, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3"}}),
            _rec("PAD", "u_ldo_p2", 12, _pad_dict("3V3", 1, "2", 100.0, 250.0)),
            _rec("PAD", "u_soc_p1", 13, _pad_dict("3V3", 2, "1", 400.0, 250.0)),
            _rec("PAD_NET", '["PAD_NET","u_ldo_","2","lp2"]', 20, {"padNet": "3V3"}),
            _rec("PAD_NET", '["PAD_NET","u_soc_","1","sp1"]', 21, {"padNet": "3V3"}),
        ] + recs
        epcb.write_text("\n".join(base) + "\n", encoding="utf-8")
        rep = analyze_board_ir_drop(parse_epcb2(epcb), ambient_temp_c=55.0)
        return rep.rails[0].paths[0].path_resistance_mohm

    r_1via = _run_with_n_vias(1)
    r_4vias = _run_with_n_vias(4)
    # 1 via path = pour_L1(2 mOhm) + R_via + pour_L2(2 mOhm)
    # 4 parallel vias = pour_L1(1 + 1/4) + R_via/4 + pour_L2(1/4 + 1) -> strictly lower!
    assert r_4vias < r_1via
    # Pure via delta should be close to 0.75 * R_via (plus parallel half-pour attachment reduction)
    assert (r_1via - r_4vias) > 0.7 * (expected_r_via * 1000.0)


def test_arc_segment_length_mil_support(tmp_path: Path) -> None:
    """Verify ARC segments use true arc length (`arc.length_mil`) rather than straight chord length."""
    # Semicircle arc between (100,300) and (1100,300): chord=1000 mil, radius=500 mil, arc_len=500*pi ~ 1570.8 mil
    epcb = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "arc_3v3.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(1100.0, 300.0),
        extra_records=[
            _rec(
                "ARC",
                "arc_3v3",
                30,
                {
                    "netName": "3V3",
                    "layerId": 1,
                    "startX": 100.0,
                    "startY": 300.0,
                    "endX": 1100.0,
                    "endY": 300.0,
                    "angle": 180.0,
                    "width": 6.0,
                },
            )
        ],
    )
    rep = analyze_board_ir_drop(parse_epcb2(epcb), ambient_temp_c=55.0)
    expected_arc_len = 500.0 * math.pi
    expected_r_mohm = trace_segment_resistance_ohm(expected_arc_len, 6.0, 35.0, temp_c=55.0) * 1000.0
    path_res = rep.rails[0].paths[0]
    assert path_res.path_resistance_mohm == pytest.approx(expected_r_mohm, abs=0.05)
    assert path_res.bottleneck is not None
    assert path_res.bottleneck.kind == "arc"
    assert path_res.bottleneck.length_mil == pytest.approx(expected_arc_len, abs=0.5)


def test_rail_filtering_and_temperature_and_current_overrides(tmp_path: Path) -> None:
    """Verify GND/negative/signal nets are excluded and ambient_temp_c / rail_currents_a work accurately."""
    assert is_positive_power_rail("3V3") is True
    assert is_positive_power_rail("+12V") is True
    assert is_positive_power_rail("VBUS") is True
    assert is_positive_power_rail("VCC_MAIN") is True
    assert is_positive_power_rail("VDD_CORE") is True
    assert is_positive_power_rail("GND") is False
    assert is_positive_power_rail("AGND") is False
    assert is_positive_power_rail("-5V") is False
    assert is_positive_power_rail("VEE") is False
    assert is_positive_power_rail("SPI_CLK") is False
    assert is_positive_power_rail("PWR_EN") is False

    epcb = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "temp_curr.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(1100.0, 300.0),
        extra_records=[
            _rec("LINE", "tr_3v3", 30, {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 1100.0, "endY": 300.0, "width": 6.0}),
            _rec("LINE", "tr_gnd", 31, {"netName": "GND", "layerId": 1, "startX": 100.0, "startY": 240.0, "endX": 1100.0, "endY": 240.0, "width": 6.0}),
        ],
    )
    doc = parse_epcb2(epcb)
    rep_55 = analyze_board_ir_drop(doc, rail_currents_a={"3V3": 0.50}, ambient_temp_c=55.0)
    rep_85 = analyze_board_ir_drop(doc, rail_currents_a={"3V3": 0.50}, ambient_temp_c=85.0)
    rep_hi = analyze_board_ir_drop(doc, rail_currents_a={"3V3": 2.00}, ambient_temp_c=55.0)

    assert [r.net_name for r in rep_55.rails] == ["3V3"]
    temp_ratio = (1.0 + COPPER_ALPHA_PER_C * 65.0) / (1.0 + COPPER_ALPHA_PER_C * 35.0)
    assert rep_85.rails[0].worst_path_resistance_mohm == pytest.approx(
        rep_55.rails[0].worst_path_resistance_mohm * temp_ratio, abs=0.05
    )
    assert rep_hi.rails[0].paths[0].current_source == "user_override"
    assert rep_hi.rails[0].worst_delta_v_mv == pytest.approx(rep_55.rails[0].worst_delta_v_mv * 4.0, abs=0.1)
    assert rep_hi.critical_count == 1
    assert rep_hi.findings[0].severity == "CRITICAL"


def test_real_board_smoke_full_board_reshape_4layer() -> None:
    """Real board smoke test on cases/full_board_reshape_4layer/pcb/PCB1.epcb2."""
    case_path = Path(__file__).resolve().parents[1] / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"
    assert case_path.is_file(), f"Missing real test case: {case_path}"

    doc = parse_epcb2(case_path)
    rep = analyze_board_ir_drop(doc)

    assert rep.board_thickness_mm == pytest.approx(1.586, abs=0.01)
    assert rep.rails_analyzed == 2
    rails_by_name = {r.net_name: r for r in rep.rails}
    assert "+12V" in rails_by_name
    assert "3V3" in rails_by_name

    # +12V: DC1 -> U2 over 660 mil x 6 mil 1oz L1 trace (~60.06 mOhm @ 55C, 0.5 A -> 30.03 mV, 0.25%)
    r12 = rails_by_name["+12V"]
    assert r12.nominal_v == pytest.approx(12.0)
    assert r12.source_designators == ["DC1"]
    assert r12.load_designators == ["U2"]
    assert r12.worst_path_resistance_mohm == pytest.approx(60.061, abs=0.2)
    assert r12.worst_delta_v_mv == pytest.approx(30.03, abs=0.2)
    assert r12.worst_severity is None

    # 3V3: U2 -> U1 (ESP32-S3) over 460 mil x 20 mil 1oz L1 trace (~12.56 mOhm @ 55C, 0.5 A -> 6.28 mV, 0.19%)
    r33 = rails_by_name["3V3"]
    assert r33.nominal_v == pytest.approx(3.3)
    assert r33.source_designators == ["U2"]
    assert r33.load_designators == ["U1"]
    assert r33.worst_path_resistance_mohm == pytest.approx(12.558, abs=0.1)
    assert r33.worst_delta_v_mv == pytest.approx(6.28, abs=0.1)
    assert r33.worst_severity is None

    assert rep.passed is True
    assert check_power_ir_drop(doc) == []
    assert not any(f.code == "POWER_IR_DROP_EXCESSIVE" for f in run_preflight_audit(doc).findings)
    # Rule #80 is wired into preflight: neck the 3V3 trunk down to 0.5 mil and it must be reported
    for ln in doc.lines.values():
        if ln.net_name == "3V3":
            ln.width = 0.5
    assert any(f.code == "POWER_IR_DROP_EXCESSIVE" for f in run_preflight_audit(doc).findings)
    doc = parse_epcb2(case_path)

    # Verify JSON-serializable report dict & deterministic escalation under extreme current override
    payload = rep.to_dict()
    json.dumps(payload)
    stress_findings = check_power_ir_drop(doc, rail_currents_a={"3V3": 15.0})
    assert len(stress_findings) == 1
    assert stress_findings[0].code == "POWER_IR_DROP_EXCESSIVE"
    assert stress_findings[0].severity == "CRITICAL"
    assert stress_findings[0].metrics["model_boundary"] == IR_DROP_MODEL_BOUNDARY


def test_daisy_chain_mid_trace_split_and_bottleneck_aggregation(tmp_path: Path) -> None:
    """Verify continuous trunk tapped mid-span splits resistance accurately and aggregates bottleneck length."""
    epcb = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "daisy_chain.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(4100.0, 300.0),
        extra_records=[
            # Mid-span MCU load U3 tapped at x=1100 along a single 4000 mil continuous trace!
            _rec(
                "COMPONENT",
                "u_mcu_",
                25,
                {"layerId": 1, "x": 1100.0, "y": 300.0, "angle": 0, "attrs": {"Designator": "U3", "DeviceName": "STM32F405"}},
            ),
            _rec("PAD", "u_mcu_p1", 26, _pad_dict("3V3", 1, "1", 1100.0, 300.0)),
            _rec("PAD_NET", '["PAD_NET","u_mcu_","1","mp1"]', 27, {"padNet": "3V3"}),
            _rec(
                "LINE",
                "tr_continuous_4000",
                30,
                {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 4100.0, "endY": 300.0, "width": 6.0},
            ),
        ],
    )
    rep = analyze_board_ir_drop(parse_epcb2(epcb), ambient_temp_c=55.0)
    by_des = {p.load_designator: p for p in rep.rails[0].paths}
    assert set(by_des.keys()) == {"U1", "U3"}

    # U3 (STM32, 0.15 A) at 1000 mil -> 91.004 mOhm, 13.65 mV (PASS)
    assert by_des["U3"].load_current_a == pytest.approx(0.15)
    assert by_des["U3"].path_resistance_mohm == pytest.approx(91.004, abs=0.05)
    assert by_des["U3"].severity is None

    # U1 (ESP32, 0.50 A) at 4000 mil -> 364.016 mOhm, 182.01 mV (CRITICAL), full aggregated length 4000 mil
    assert by_des["U1"].load_current_a == pytest.approx(0.50)
    assert by_des["U1"].path_resistance_mohm == pytest.approx(364.016, abs=0.1)
    assert by_des["U1"].severity == "CRITICAL"
    assert by_des["U1"].bottleneck is not None
    assert by_des["U1"].bottleneck.primitive_id == "tr_continuous_4000"
    assert by_des["U1"].bottleneck.length_mil == pytest.approx(4000.0, abs=0.5)


def test_solid_fill_plane_and_snap_tolerance_and_parallel_traces(tmp_path: Path) -> None:
    """Verify FILL planes, 20 mil pad snap tolerance, and KCL parallel trace resistance halving."""
    # 1. Solid FILL (fillStyle=0) on L17 bypasses long distance cleanly
    fill_rect = [[0.0, 0.0, "L", 3500.0, 0.0, 3500.0, 600.0, 0.0, 600.0, 0.0, 0.0]]
    epcb_fill = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "solid_fill_l17.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(3100.0, 300.0),
        four_layer=True,
        extra_records=[
            _rec("FILL", "fl_l17", 30, {"netName": "3V3", "layerId": 17, "fillStyle": 0, "width": 0.0, "path": fill_rect}),
            _rec("VIA", "v_f1", 31, {"netName": "3V3", "centerX": 100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("VIA", "v_f2", 32, {"netName": "3V3", "centerX": 3100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
        ],
    )
    rep_fill = analyze_board_ir_drop(parse_epcb2(epcb_fill))
    assert rep_fill.passed is True
    assert rep_fill.rails[0].has_pour_plane is True
    assert rep_fill.rails[0].worst_path_resistance_mohm < 8.0

    # 2. Parallel L1 + L2 traces (both 1000 mil x 6 mil 1oz, tied at endpoints via vias) -> exact R / 2!
    epcb_par = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "parallel_l1_l2.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(1100.0, 300.0),
        extra_records=[
            _rec("LINE", "tr_top", 30, {"netName": "3V3", "layerId": 1, "startX": 100.0, "startY": 300.0, "endX": 1100.0, "endY": 300.0, "width": 6.0}),
            _rec("VIA", "vp1", 31, {"netName": "3V3", "centerX": 100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("VIA", "vp2", 32, {"netName": "3V3", "centerX": 1100.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}),
            _rec("LINE", "tr_bot", 33, {"netName": "3V3", "layerId": 2, "startX": 100.0, "startY": 300.0, "endX": 1100.0, "endY": 300.0, "width": 6.0}),
        ],
    )
    rep_par = analyze_board_ir_drop(parse_epcb2(epcb_par), ambient_temp_c=55.0)
    r_single = trace_segment_resistance_ohm(1000.0, 6.0, 35.0, 55.0)
    r_bot_branch = r_single + 2.0 * via_resistance_ohm(12.0, 1.6, 55.0)
    expected_par_mohm = (1.0 / (1.0 / r_single + 1.0 / r_bot_branch)) * 1000.0
    assert rep_par.rails[0].worst_path_resistance_mohm == pytest.approx(expected_par_mohm, abs=0.05)

    # 3. Pad snap tolerance: trace starts 16 mil away from pad center (within 20 mil snap tolerance) -> still connects!
    epcb_snap = _build_3v3_ldo_to_esp32_epcb2(
        tmp_path / "snap_16mil.epcb2",
        src_xy=(100.0, 300.0),
        dst_xy=(1100.0, 300.0),
        extra_records=[
            _rec("LINE", "tr_snap", 30, {"netName": "3V3", "layerId": 1, "startX": 116.0, "startY": 300.0, "endX": 1084.0, "endY": 300.0, "width": 6.0}),
        ],
    )
    rep_snap = analyze_board_ir_drop(parse_epcb2(epcb_snap), ambient_temp_c=55.0)
    assert rep_snap.rails_analyzed == 1
    expected_snap_mohm = trace_segment_resistance_ohm(968.0, 6.0, 35.0, 55.0) * 1000.0
    assert rep_snap.rails[0].worst_path_resistance_mohm == pytest.approx(expected_snap_mohm, abs=0.05)

