"""v4.5 Phase B2 — native V3 ARC tangent smoothing, circular-arc wave tuning, and 4 layout craftsmanship rules."""

from __future__ import annotations

import math
import shutil
from pathlib import Path

import pytest
from shapely.geometry import box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.layout_quality_rules import (
    check_copper_acute_or_right_angle_corners,
    check_hs_group_layer_sync,
    check_kelvin_four_wire_asymmetry,
    run_v45_layout_quality_audit,
)
from rf_pilot.engine.router_arc_tune import (
    commit_arc_smoothed_route,
    smooth_polyline_to_tangent_arcs,
    tune_diff_pair_arc_wave,
    tune_trace_arc_wave,
)
from rf_pilot.eprj3.geometry import arc_to_geometry
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from test_v45_phase_a_executors import _fmt, _write_synthetic_board

_ESP32_CASE = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer"


def _line(rid: str, tk: int, net: str, layer: int, x0: float, y0: float, x1: float, y1: float, w: float = 10.0) -> str:
    return _fmt("LINE", rid, tk, {"netName": net, "layerId": layer, "startX": x0, "startY": y0, "endX": x1, "endY": y1, "width": w})


def _chain_is_continuous(prims: list[dict]) -> bool:
    return all(
        math.hypot(a["end_x"] - b["start_x"], a["end_y"] - b["start_y"]) < 0.05 for a, b in zip(prims, prims[1:])
    )


def test_tangent_arc_smoothing_90_and_45_degree_bends() -> None:
    res = smooth_polyline_to_tangent_arcs([(0, 0), (200, 0), (200, 200)], width_mil=8.0, radius_mil=30.0, clearance_mil=0.0)
    assert res["corners_smoothed"] == 1 and res["fallback_count"] == 0
    arc = next(p for p in res["primitives"] if p["kind"] == "ARC")
    assert abs(abs(arc["angle"]) - 90.0) < 0.01
    assert _chain_is_continuous(res["primitives"])
    assert res["smoothed_length_mil"] < res["original_length_mil"]  # 2r - pi*r/2 shorter

    res45 = smooth_polyline_to_tangent_arcs([(0, 0), (200, 0), (341.42, 141.42)], width_mil=8.0, radius_mil=30.0, clearance_mil=0.0)
    arc45 = next(p for p in res45["primitives"] if p["kind"] == "ARC")
    assert abs(abs(arc45["angle"]) - 45.0) < 0.05
    assert _chain_is_continuous(res45["primitives"])


def test_corner_falls_back_when_arc_would_hit_foreign_copper() -> None:
    # Foreign copper hugging the inside of the corner: the arc chord would cut into it -> keep the original corner
    blocker = box(150.0, 15.0, 196.0, 60.0)
    res = smooth_polyline_to_tangent_arcs(
        [(0, 0), (200, 0), (200, 200)], width_mil=8.0, radius_mil=60.0, foreign_obstacles=blocker, clearance_mil=4.0
    )
    assert res["fallback_count"] == 1 and res["corners_smoothed"] == 0
    assert res["collision_free"] is True
    assert not any(p["kind"] == "ARC" for p in res["primitives"])


def test_committed_arcs_round_trip_through_parser_geometry(tmp_path: Path) -> None:
    proj = _write_synthetic_board(tmp_path / "b", include_gnd_pours=False)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    patcher = SafeEpcb2Patcher(doc)
    res = commit_arc_smoothed_route(doc, patcher, "ARC_NET", 1, [(300, 1200), (700, 1200), (900, 1350), (1300, 1350)], 8.0, radius_mil=40.0)
    assert res["corners_smoothed"] == 2 and res["collision_free"] is True
    out = patcher.write_to_project(tmp_path / "out")
    doc2 = parse_epcb2(out)
    arcs = [a for a in doc2.arcs.values() if a.net_name == "ARC_NET"]
    assert len(arcs) == 2
    for a, spec in zip(sorted(arcs, key=lambda a: a.start_x), [p for p in res["primitives"] if p["kind"] == "ARC"]):
        g = arc_to_geometry(a)
        assert g.length > 0
        assert math.hypot(a.start_x - spec["start_x"], a.start_y - spec["start_y"]) < 0.05
        assert math.hypot(a.end_x - spec["end_x"], a.end_y - spec["end_y"]) < 0.05


def test_single_and_differential_arc_wave_hit_target_length(tmp_path: Path) -> None:
    proj = _write_synthetic_board(tmp_path / "w", include_gnd_pours=False)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    patcher = SafeEpcb2Patcher(doc)
    se = tune_trace_arc_wave(doc, patcher, "CLK_X", 1, (300.0, 1150.0), (1100.0, 1150.0), 6.0, target_extra_length_mil=120.0)
    assert se["collision_free"] is True
    assert abs(se["achieved_extra_mil"] - 120.0) <= 0.5
    dp = tune_diff_pair_arc_wave(doc, patcher, "USB_DP", "USB_DN", 1, (300.0, 1350.0), (1300.0, 1350.0), 6.0, 6.0, target_extra_length_mil=80.0)
    assert dp["collision_free"] is True
    assert abs(dp["achieved_extra_mil"] - 80.0) <= 0.5
    assert dp["intra_pair_skew_mil"] <= 0.5
    assert dp["r_inner_mil"] >= 8.0
    assert dp["measured_min_gap_mil"] >= 0.95 * 6.0  # concentric bends never decouple the pair


@pytest.mark.skipif(detect_lceda_executable() is None or not _ESP32_CASE.exists(), reason="lceda-pro or clean case unavailable")
def test_native_arc_records_pass_official_lceda_format_validate(tmp_path: Path) -> None:
    work = tmp_path / "esp"
    shutil.copytree(_ESP32_CASE, work)
    doc = parse_epcb2(find_epcb2_files(work)[0])
    patcher = SafeEpcb2Patcher(doc)
    commit_arc_smoothed_route(doc, patcher, "ARC_T", 1, [(400.0, -300.0), (500.0, -300.0), (580.0, -380.0)], 8.0, radius_mil=16.0, clearance_mil=0.0)
    tune_diff_pair_arc_wave(doc, patcher, "DP_T", "DN_T", 1, (400.0, -200.0), (700.0, -200.0), 6.0, 6.0, target_extra_length_mil=60.0, clearance_mil=0.0)
    fv = LcedaCli().format_validate(patcher.write_to_project(tmp_path / "out"))
    assert fv.error_count == 0, fv.problems[:5]


def test_acute_corner_rule_positive_vs_clean_bend_and_t_junction(tmp_path: Path) -> None:
    recs = [
        # 30-degree hairpin (acute acid trap)
        _line("a1", 900, "SIG_A", 1, 300, 1200, 500, 1200), _line("a2", 901, "SIG_A", 1, 500, 1200, 327.0, 1300.0),
        # clean 135-degree (45-degree chamfer) bend
        _line("b1", 902, "SIG_B", 1, 800, 1200, 1000, 1200), _line("b2", 903, "SIG_B", 1, 1000, 1200, 1100, 1300),
        # intentional T-junction (collinear trunk + perpendicular branch)
        _line("c1", 904, "SIG_C", 1, 1300, 1200, 1500, 1200), _line("c2", 905, "SIG_C", 1, 1500, 1200, 1700, 1200),
        _line("c3", 906, "SIG_C", 1, 1500, 1200, 1500, 1350),
    ]
    proj = _write_synthetic_board(tmp_path / "ac", include_gnd_pours=False, extra_pcb_records=recs)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    nets = {i.net_name for i in check_copper_acute_or_right_angle_corners(doc) if i.severity == "WARNING"}
    assert "SIG_A" in nets
    assert "SIG_B" not in nets and "SIG_C" not in nets


def test_hs_pair_layer_sync_rule(tmp_path: Path) -> None:
    split = [_line("p1", 900, "USB_DP", 1, 300, 1200, 1300, 1200, 6.0), _line("n1", 901, "USB_DM", 2, 300, 1212, 1300, 1212, 6.0)]
    proj = _write_synthetic_board(tmp_path / "hs_bad", include_gnd_pours=False, extra_pcb_records=split)
    bad = check_hs_group_layer_sync(parse_epcb2(find_epcb2_files(proj)[0]))
    assert any(i.code == "HS_GROUP_LAYER_SYNC_VIOLATION" for i in bad)
    synced = [_line("p1", 900, "USB_DP", 1, 300, 1200, 1300, 1200, 6.0), _line("n1", 901, "USB_DM", 1, 300, 1212, 1300, 1212, 6.0)]
    proj2 = _write_synthetic_board(tmp_path / "hs_ok", include_gnd_pours=False, extra_pcb_records=synced)
    assert not check_hs_group_layer_sync(parse_epcb2(find_epcb2_files(proj2)[0]))


def test_kelvin_rule_never_treats_zero_ohm_jumpers_as_shunts(tmp_path: Path) -> None:
    # The synthetic board only carries 10k/1k resistors and a 100nF cap -> no shunt -> zero Kelvin findings
    proj = _write_synthetic_board(tmp_path / "k", include_gnd_pours=False)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    assert check_kelvin_four_wire_asymmetry(doc) == []
    for comp in doc.components.values():
        if comp.designator == "R3":
            comp.attrs["Value"] = "0Ω"
    assert check_kelvin_four_wire_asymmetry(doc) == []
    assert isinstance(run_v45_layout_quality_audit(doc), list)


def test_acute_corner_half_mil_boundary_and_uart_excluded_from_hs_sync(tmp_path: Path) -> None:
    """P1-4 regression: endpoints straddling .5 mil boundary still catch acute hairpin; low-speed UART stays silent."""
    recs = [
        _line("h1", 900, "SIG_HALF", 1, 300.0, 1200.0, 500.49, 1200.0),
        _line("h2", 901, "SIG_HALF", 1, 500.51, 1200.0, 327.0, 1280.0),
        _line("u1", 902, "UART0_TXD", 1, 300.0, 1300.0, 900.0, 1300.0, 6.0),
        _line("u2", 903, "UART0_RXD", 2, 300.0, 1320.0, 900.0, 1320.0, 6.0),
    ]
    proj = _write_synthetic_board(tmp_path / "half_uart", include_gnd_pours=False, extra_pcb_records=recs)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    acute_nets = {i.net_name for i in check_copper_acute_or_right_angle_corners(doc) if i.severity == "WARNING"}
    assert "SIG_HALF" in acute_nets
    assert not check_hs_group_layer_sync(doc)


def test_tune_bus_group_delay_arc_mode_verifies_committed_arcs(tmp_path: Path) -> None:
    """P1-1 regression: corner_style='arc' must populate collision_audit and wave_style_label."""
    from rf_pilot.engine.layout_router import tune_bus_group_delay

    recs = [
        _line("d0", 900, "SPI_CLK", 1, 200.0, 1250.0, 1200.0, 1250.0, 6.0),
        _line("d1", 901, "SPI_MOSI", 1, 200.0, 1350.0, 1000.0, 1350.0, 6.0),
    ]
    proj = _write_synthetic_board(tmp_path / "bus_arc", include_gnd_pours=False, extra_pcb_records=recs)
    res = tune_bus_group_delay(
        proj,
        target_nets=["SPI_CLK", "SPI_MOSI"],
        target_max_skew_ps=5.0,
        lock_core_zones=False,
        corner_style="arc",
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["summary"]["corner_style"] == "arc"
    assert "ARC" in res["summary"]["wave_style_label"]
    assert res["summary"]["total_waves_added"] >= 1
    assert res["collision_audit"]["checked_segments"] > 0
    assert res["collision_audit"]["zero_collisions"] is True
