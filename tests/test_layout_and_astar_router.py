"""Tests for constraint-aware PCB layout adjustment & custom physics-aware 45° multi-layer A* router."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from rf_pilot.agent.orchestrator import TOOL_SCHEMAS, _default_tool_dispatch
from rf_pilot.cli import main as cli_main
from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.layout_router import (
    PhysicsAwareAStarRouter,
    relocate_and_route_pcb,
)
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.mcp_server import mcp, relocate_and_route_pcb_json


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _clone_case5(tmp_path: Path, name: str = "case5_work") -> Path:
    dst = tmp_path / name
    shutil.copytree(CASE5_DIR, dst)
    return dst


def test_confirmation_gate_zero_mutation(tmp_path: Path) -> None:
    proj = _clone_case5(tmp_path, "gate_proj")
    epcb2 = proj / "pcb" / "PCB1.epcb2"
    before_bytes = epcb2.read_bytes()
    out_dir = tmp_path / "gate_out"

    res = relocate_and_route_pcb(
        proj,
        component_moves=[{"designator": "C2", "x": 520.0, "y": 260.0}],
        reroute_nets=["+12V"],
        output_dir=out_dir,
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["applied"] is False
    assert res["needs_confirmation"] is True
    assert res["summary"]["moved_components"] == 1
    assert res["summary"]["all_routed"] is True
    # Zero mutation on disk
    assert epcb2.read_bytes() == before_bytes
    assert not out_dir.exists()


def test_constraint_guided_pull_near_and_locked_guard(tmp_path: Path) -> None:
    proj = _clone_case5(tmp_path, "near_proj")
    out_dir = tmp_path / "near_out"

    res = relocate_and_route_pcb(
        proj,
        component_moves=[
            {"designator": "U1", "x": 600.0, "y": 400.0},
            {"designator": "C2", "near_designator": "U2", "target_net": "+12V", "preferred_distance_mil": 90.0},
        ],
        locked_designators=["U1"],
        output_dir=out_dir,
        confirmed=True,
    )
    assert res["ok"] is True
    assert res["status"] == "APPLIED"
    assert any(b["designator"] == "U1" and b["reason"] == "component_locked" for b in res["blocked_moves"])
    assert len(res["moves_applied"]) == 1
    assert res["moves_applied"][0]["designator"] == "C2"
    assert res["summary"]["all_routed"] is True
    assert Path(res["report_html"]).is_file()
    assert Path(res["eco_md"]).is_file()


def test_auto_neighbor_push_and_shared_gnd_orphan_repair(tmp_path: Path) -> None:
    proj = _clone_case5(tmp_path, "push_proj")
    doc_before = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    c1 = next(c for c in doc_before.components.values() if c.designator == "C1")

    out_dir = tmp_path / "push_out"
    # Deliberately place C2 directly onto C1's current position -> must auto-push C1 out of the way!
    res = relocate_and_route_pcb(
        proj,
        component_moves=[{"designator": "C2", "x": c1.x, "y": c1.y, "allow_push_neighbors": True}],
        output_dir=out_dir,
        confirmed=True,
    )
    assert res["ok"] is True
    assert res["summary"]["moved_components"] == 1
    assert res["summary"]["auto_pushed_neighbors"] == 1
    assert res["pushed_neighbors"][0]["designator"] == "C1"
    assert res["summary"]["all_routed"] is True
    # Both C1 and C2 had GND pads connected by a shared stub -> both must be reconnected cleanly
    reconn_des = {r["designator"] for r in res["gnd_repair"]["reconnected"]}
    assert "C1" in reconn_des or "C2" in reconn_des
    assert len(res["gnd_repair"]["unconnected"]) == 0


def test_gnd_split_moat_avoidance_and_steiner_t_branch(tmp_path: Path) -> None:
    proj = _clone_case5(tmp_path, "split_proj")
    epcb2 = proj / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    l15_gnd = next(p for p in doc.pours.values() if p.layer_id == 15 and p.net_name == "GND")
    # Cut a wide GND split moat [x=195..255, y=20..490] directly between R1(130,330) and U1(280,460)
    patcher.reshape_pour(
        l15_gnd,
        [(20, 20), (195, 20), (195, 490), (255, 490), (255, 20), (1480, 20), (1480, 780), (20, 780), (20, 20)],
    )
    split_ready = tmp_path / "split_ready"
    patcher.write_to_project(split_ready)

    out_dir = tmp_path / "split_out"
    res = relocate_and_route_pcb(
        split_ready,
        component_moves=[{"designator": "R1", "x": 130.0, "y": 330.0}],
        reroute_nets=["SPI_CS"],
        net_rules={"SPI_CS": {"width_mil": 10.0, "high_speed": True}},
        output_dir=out_dir,
        confirmed=True,
    )
    assert res["ok"] is True
    spi_r = next(r for r in res["routes"] if r["net"] == "SPI_CS")
    assert spi_r["routed"] is True
    assert spi_r["gnd_coverage_pct"] >= 98.0
    # Verify detour climbed above y=490 moat instead of crossing straight over the split
    max_y = max(max(s["start_y"], s["end_y"]) for s in spi_r["segments"])
    assert max_y >= 490.0


def test_forced_multilayer_crossing_and_hs_companion_return_gnd_via(tmp_path: Path) -> None:
    proj = _clone_case5(tmp_path, "cross_proj")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    patcher = SafeEpcb2Patcher(doc)
    # Place Top-Layer-only PROHIBIT fence across y in [230..255] so U1(y=380) <-> U2(y=140) MUST use L2!
    patcher.add_keepout_region(
        layer_id=1,
        rect_xywh=(20.0, 230.0, 1460.0, 25.0),
        name="TOP_FENCE_ONLY",
        prohibit_types=["TRACK"],
    )
    fence_proj = tmp_path / "fence_ready"
    patcher.write_to_project(fence_proj)

    out_dir = tmp_path / "fence_out"
    # Route 3V3 as high_speed=True so we verify BOTH L1->L2->L1 crossing AND companion GND return-path via!
    res = relocate_and_route_pcb(
        fence_proj,
        reroute_nets=["3V3"],
        net_rules={"3V3": {"width_mil": 14.0, "high_speed": True}},
        add_hs_return_gnd_vias=True,
        output_dir=out_dir,
        confirmed=True,
    )
    assert res["ok"] is True
    r3 = next(r for r in res["routes"] if r["net"] == "3V3")
    assert r3["routed"] is True
    assert r3["layers_used"] == [1, 2]
    assert len(r3["vias"]) >= 2
    assert len(r3["return_gnd_vias"]) >= 1
    assert res["summary"]["total_hs_return_gnd_vias"] >= 1


def test_ripup_and_reroute_resolves_corridor_blockage(tmp_path: Path) -> None:
    """Verify Rip-up & Reroute rips up a lower-priority net sealing a narrow slot and re-routes both cleanly."""
    proj = _clone_case5(tmp_path, "ripup_proj")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    patcher = SafeEpcb2Patcher(doc)
    # Block Bottom layer completely with a keepout so routing must stay on Top L1
    patcher.add_keepout_region(layer_id=2, rect_xywh=(-100.0, -100.0, 3000.0, 3000.0), name="NO_BOT", prohibit_types=["TRACK"])
    # Create an exact 80-mil horizontal channel at y in [160..240] inside the empty right half (x=960..1160):
    # - NET_FIRST (10 mil, routed first) runs dead-center at y=200, leaving 35 mil above and 35 mil below.
    # - NET_SECOND (22 mil, needs 19 mil from wall + 19 mil from NET_FIRST = 38 mil > 35 mil) CANNOT pass on either side!
    # - Rip-up & Reroute rips NET_FIRST, routes NET_SECOND along bottom edge y=180, then shifts NET_FIRST to y=220 -> BOTH PASS!
    patcher.add_keepout_region(layer_id=1, rect_xywh=(960.0, -100.0, 200.0, 260.0), name="WALL_BOT", prohibit_types=["TRACK"])
    patcher.add_keepout_region(layer_id=1, rect_xywh=(960.0, 240.0, 200.0, 1800.0), name="WALL_TOP", prohibit_types=["TRACK"])
    patcher.add_passive_component_pcb("R90", "10k", "0603", "C25804", "R90", 820.0, 231.5, "NET_FIRST", "GND", angle=90.0)
    patcher.add_passive_component_pcb("R91", "10k", "0603", "C25804", "R91", 1300.0, 231.5, "NET_FIRST", "GND", angle=90.0)
    patcher.add_passive_component_pcb("R92", "10k", "0603", "C25804", "R92", 860.0, 110.0, "NET_SECOND", "GND", angle=90.0)
    patcher.add_passive_component_pcb("R93", "10k", "0603", "C25804", "R93", 1240.0, 110.0, "NET_SECOND", "GND", angle=90.0)
    rip_ready = tmp_path / "rip_ready"
    patcher.write_to_project(rip_ready)

    out_dir = tmp_path / "rip_out"
    res = relocate_and_route_pcb(
        rip_ready,
        reroute_nets=["NET_FIRST", "NET_SECOND"],
        net_rules={
            "NET_FIRST": {"width_mil": 10.0, "priority": 1},
            "NET_SECOND": {"width_mil": 22.0, "priority": 2},
        },
        grid_mil=10.0,
        min_clearance_mil=7.0,
        enable_ripup_and_reroute=True,
        output_dir=out_dir,
        confirmed=True,
    )
    assert res["ok"] is True
    by_n = {r["net"]: r for r in res["routes"]}
    assert by_n["NET_FIRST"]["routed"] is True
    assert by_n["NET_SECOND"]["routed"] is True
    assert res["summary"]["all_routed"] is True
    assert res["summary"]["ripup_reroute_count"] >= 1
    assert any(ev["resolved"] is True for ev in res["ripup_events"])


def test_mcp_tool_21_and_cli_layout_route(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    tool_names = [t.name for t in mcp._tool_manager.list_tools()]
    assert "relocate_and_route_pcb" in tool_names
    assert len(tool_names) == 21
    assert "relocate_and_route_pcb" in [s["function"]["name"] for s in TOOL_SCHEMAS]
    assert "relocate_and_route_pcb" in _default_tool_dispatch()

    proj = _clone_case5(tmp_path, "cli_proj")
    out_dir = tmp_path / "cli_out"
    rc = cli_main(
        [
            "layout-route",
            str(proj),
            "--move",
            "C2:520:260",
            "--nets",
            "+12V,3V3",
            "--out",
            str(out_dir),
        ]
    )
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "CONFIRMATION_REQUIRED"
    assert not out_dir.exists()

    # Now confirm via MCP wrapper function
    res_mcp = relocate_and_route_pcb_json(
        project_path=str(proj),
        component_moves=[{"designator": "C2", "x": 520.0, "y": 260.0}],
        reroute_nets=["+12V", "3V3"],
        output_dir=str(out_dir),
        confirmed=True,
    )
    assert res_mcp["ok"] is True
    assert res_mcp["status"] == "APPLIED"
    assert res_mcp["summary"]["all_routed"] is True


@pytest.mark.skipif(detect_lceda_executable() is None, reason="lceda-pro executable not installed")
def test_live_lceda_pro_format_validate_and_native_drc_zero(tmp_path: Path) -> None:
    """End-to-end verification on official lceda-pro v4.1.128: GND split + forced L1->L2->L1 crossing + native DRC = 0."""
    proj = _clone_case5(tmp_path, "live_drc_proj")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    patcher = SafeEpcb2Patcher(doc)
    # 1. Cut L15 GND split moat [x=195..255, y=20..490]
    l15_gnd = next(p for p in doc.pours.values() if p.layer_id == 15 and p.net_name == "GND")
    patcher.reshape_pour(
        l15_gnd,
        [(20, 20), (195, 20), (195, 490), (255, 490), (255, 20), (1480, 20), (1480, 780), (20, 780), (20, 20)],
    )
    # 2. Place Top-Layer-only PROHIBIT fence [y=230..255] forcing L1 -> NORMAL Via -> L2 -> NORMAL Via -> L1 crossing!
    patcher.add_keepout_region(
        layer_id=1,
        rect_xywh=(20.0, 230.0, 1460.0, 25.0),
        name="TOP_FENCE_DRC_TEST",
        prohibit_types=["TRACK"],
    )
    prepared = tmp_path / "live_drc_prepared"
    patcher.write_to_project(prepared)

    out_dir = tmp_path / "live_drc_out"
    res = relocate_and_route_pcb(
        prepared,
        component_moves=[
            {"designator": "C2", "x": 560.0, "y": 290.0},
            {"designator": "R1", "x": 130.0, "y": 330.0},
        ],
        reroute_nets=["SPI_CS", "+12V", "3V3"],
        net_rules={
            "SPI_CS": {"width_mil": 10.0, "high_speed": True},
            "+12V": {"width_mil": 20.0, "high_speed": False},
            "3V3": {"width_mil": 18.0, "high_speed": False},
        },
        output_dir=out_dir,
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res["ok"] is True
    assert res["summary"]["all_routed"] is True
    spi_r = next(r for r in res["routes"] if r["net"] == "SPI_CS")
    r3_r = next(r for r in res["routes"] if r["net"] == "3V3")
    assert spi_r["gnd_coverage_pct"] >= 99.0
    assert r3_r["layers_used"] == [1, 2]
    assert len(r3_r["vias"]) >= 2

    val = res["validation"]
    assert val is not None
    assert val["format_validate_ok"] is True
    assert val["format_errors"] == 0
    assert val["format_warnings"] == 0
    assert val["ran"] is True
    assert val["passed"] is True
    assert val["clearance_error_count"] == 0
    assert val["total_leaf_errors"] == 0
