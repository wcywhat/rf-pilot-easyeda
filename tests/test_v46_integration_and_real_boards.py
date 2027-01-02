"""End-to-end facade integration tests for v4.6 (all 6 tracks wired into existing 42/8 facades)."""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from rf_pilot.compact_tools import COMPACT_TOOL_NAMES, verify_compact_covers_all_42_tools  # noqa: E402
from rf_pilot.engine.audit_board import audit_board  # noqa: E402
from rf_pilot.engine.manufacturing import export_manufacturing_pack  # noqa: E402
from rf_pilot.engine.reshape_executor import execute_board_reshape  # noqa: E402
from rf_pilot.mcp_server import (  # noqa: E402
    audit_thermal_and_mcad_json,
    export_manufacturing_pack_json,
    plan_board_reshape_json,
    relocate_and_route_pcb_json,
    simulate_circuit_bode_json,
)
from rf_pilot.tool_registry import TOOL_REGISTRY  # noqa: E402

FULL_CASE = ROOT / "cases" / "full_board_reshape_4layer"


def test_v46_zero_tool_drift_42_and_8() -> None:
    assert len(TOOL_REGISTRY) == 42
    assert len(COMPACT_TOOL_NAMES) == 8
    assert verify_compact_covers_all_42_tools() == []


def test_v46_audit_board_and_plan_compare_scenarios_and_mcad_on_real_case(tmp_path: Path) -> None:
    cp = tmp_path / "case_copy"
    shutil.copytree(FULL_CASE, cp)
    mcad_spec = {
        "enclosure_max_top_z_mm": 12.0,
        "zones": [
            {
                "name": "low_lid_over_u1",
                "kind": "height_limit",
                "side": "top",
                "units": "mil",
                "rect": [0, 0, 1400, 1000],
                "max_z_mm": 1.0,
            }
        ],
    }

    # 1. audit_board wires supply_chain + mcad_constraints cleanly
    ab = audit_board(cp, mcad_constraints=mcad_spec, include_supply_chain=True, archive_raw_draft=False)
    assert ab["ok"] is True
    assert isinstance(ab.get("supply_chain"), dict) and ab["supply_chain"].get("ok") is True
    assert isinstance(ab["supply_chain"].get("volume_costs"), list) and len(ab["supply_chain"]["volume_costs"]) >= 1
    assert ab["supply_chain"].get("volume_breakdown") == ab["supply_chain"]["volume_costs"]
    assert ab["thermal_mcad"]["mcad_keepout"]["critical_count"] >= 1
    assert ab["thermal_mcad"]["critical_count"] >= ab["thermal_mcad"]["mcad_keepout"]["critical_count"]
    assert any(i.get("category") == "mcad_keepout" for i in ab["thermal_mcad"]["issues"])
    assert ab["thermal_mcad"]["passed"] is False

    # audit_board with include_thermal=False still enforces mcad_constraints
    ab_no_th = audit_board(cp, mcad_constraints=mcad_spec, include_thermal=False, include_supply_chain=False, archive_raw_draft=False)
    assert ab_no_th["ok"] is True
    assert ab_no_th["supply_chain"] == {"skipped": True}
    assert ab_no_th["thermal_mcad"]["passed"] is False
    assert ab_no_th["thermal_mcad"]["mcad_keepout"]["critical_count"] >= 1

    # audit_board_json exposes include_supply_chain & mcad_constraints
    from rf_pilot.mcp_server import audit_board_json

    ab_mcp = audit_board_json(str(cp), include_supply_chain=False, mcad_constraints=mcad_spec)
    assert ab_mcp["ok"] is True
    assert ab_mcp["supply_chain"] == {"skipped": True}
    assert ab_mcp["thermal_mcad"]["mcad_keepout"]["critical_count"] >= 1

    # 2. plan_board_reshape_json wires compare_scenarios + mcad_constraints
    plan = plan_board_reshape_json(
        str(cp),
        output_dir=str(tmp_path / "plan_out"),
        compare_scenarios=True,
        mcad_constraints=mcad_spec,
    )
    assert "scenario_tradeoff" in plan
    assert set(plan["scenario_tradeoff"]["scenarios"].keys()) == {
        "conservative_minimal",
        "cost_optimized",
        "high_reliability_debug",
    }
    assert "mcad_keepout_audit" in plan and plan["mcad_keepout_audit"]["critical_count"] >= 1
    plan_md = Path(plan["plan_markdown_path"]).read_text(encoding="utf-8")
    assert "conservative_minimal" in plan_md or "稳妥" in plan_md

    # 3. execute_board_reshape auto-emits BRINGUP_CHECKLIST.md
    auto_ids = [it["item_id"] for it in plan["items"] if it["automatable"]]
    exec_res = execute_board_reshape(
        cp,
        output_dir=tmp_path / "exec_out",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=auto_ids,
        expected_plan_hash=plan["plan_hash"],
        validate_erc_drc=False,
    )
    assert exec_res["executed"] is True
    bu_path = Path(exec_res["bringup_checklist_path"])
    assert bu_path.is_file() and bu_path.name == "BRINGUP_CHECKLIST.md"
    bu_txt = bu_path.read_text(encoding="utf-8")
    assert "Stage 0" in bu_txt or "断电" in bu_txt


def test_v46_manufacturing_pack_emits_bringup_checklist(tmp_path: Path) -> None:
    cp = tmp_path / "mfg_case"
    shutil.copytree(FULL_CASE, cp)
    res = export_manufacturing_pack(
        cp,
        output_dir=tmp_path / "mfg_out",
        force=True,
        run_lceda_export=False,
        run_cam_audit=False,
        include_bringup_checklist=True,
    )
    assert res["ok"] is True
    assert res.get("bringup_checklist_path")
    assert Path(res["bringup_checklist_path"]).is_file()
    assert res["artifacts"]["bringup_checklist_md"] == res["bringup_checklist_path"]

    # Also verify MCP wrapper passthrough
    res_mcp = export_manufacturing_pack_json(
        str(cp),
        output_dir=str(tmp_path / "mfg_out2"),
        force=True,
        run_lceda_export=False,
        run_cam_audit=False,
        include_bringup_checklist=True,
    )
    assert res_mcp["ok"] is True and Path(res_mcp["bringup_checklist_path"]).is_file()


def test_v46_thermal_mcad_and_bode_transient_and_routing_strategies_via_mcp(tmp_path: Path) -> None:
    cp = tmp_path / "mcp_case"
    shutil.copytree(FULL_CASE, cp)

    # 1. audit_thermal_and_mcad_json with mcad_constraints
    tm = audit_thermal_and_mcad_json(
        str(cp),
        mcad_constraints={
            "zones": [
                {"name": "wall_hit", "kind": "enclosure_wall", "side": "top", "units": "mil", "rect": [0, 0, 1400, 1000]}
            ]
        },
    )
    assert tm["ok"] is True
    assert any(iss.get("code") == "MCAD_ENCLOSURE_COLLISION" for iss in (tm.get("issues") or []))

    # 2. simulate_circuit_bode_json with include_transient=True (startup_inrush + reverse_polarity)
    sim = simulate_circuit_bode_json(
        netlist=[
            {"type": "R", "name": "R1", "n1": "VIN", "n2": "VOUT", "value": "10"},
            {"type": "C", "name": "C1", "n1": "VOUT", "n2": "0", "value": "10uF"},
        ],
        input_net="VIN",
        output_net="VOUT",
        include_transient=True,
        transient_stimulus="startup_inrush",
        transient_v_nom=5.0,
        output_dir=str(tmp_path / "sim_out"),
    )
    assert sim["ok"] is True
    tr = sim.get("transient_simulation") or {}
    assert tr.get("ok") is True
    assert tr.get("metrics", {}).get("v_out_steady_v", 0.0) > 4.0
    assert (tmp_path / "sim_out" / "transient" / "transient_plot.png").is_file()

    # 3. relocate_and_route_pcb_json with routing_strategy="pathfinder" and "freerouting" (auto-fallback!)
    rt_pf = relocate_and_route_pcb_json(
        str(cp),
        reroute_nets=["SPI_CS"],
        routing_strategy="pathfinder",
        confirmed=False,
    )
    assert rt_pf["ok"] is True
    assert rt_pf["summary"]["routing_strategy"]["used"] == "pathfinder"

    rt_fr = relocate_and_route_pcb_json(
        str(cp),
        reroute_nets=["SPI_CS"],
        routing_strategy="freerouting",
        confirmed=False,
    )
    assert rt_fr["ok"] is True
    # Freerouting not installed -> cleanly fell back to pathfinder with zero error!
    assert rt_fr["summary"]["routing_strategy"]["used"] in ("freerouting", "pathfinder")


def test_v46_redteam_bode_transient_opamp_and_dual_inputs(tmp_path: Path) -> None:
    """Regression for P0-5: OPAMP netlists skip transient cleanly; dual project_path+netlist stays consistent; Mode A ignores Bode RF ports."""
    cp = tmp_path / "bode_case"
    shutil.copytree(FULL_CASE, cp)

    # 1. OPAMP netlist with include_transient=True must NOT crash Bode
    sim_op = simulate_circuit_bode_json(
        netlist=[
            {"type": "R", "name": "R1", "n1": "IN", "n2": "N1", "value": "10k"},
            {"type": "R", "name": "R2", "n1": "N1", "n2": "OUT", "value": "10k"},
            {"type": "OPAMP", "name": "U1", "n_pos": "0", "n_neg": "N1", "n_out": "OUT", "gbw_hz": 1e6},
        ],
        input_net="IN",
        output_net="OUT",
        include_transient=True,
    )
    assert sim_op["ok"] is True
    assert sim_op["transient_simulation"]["ok"] is False
    assert sim_op["transient_simulation"]["skipped"] is True

    # 2. Both project_path AND explicit netlist: transient must use explicit netlist (Mode B), matching Bode
    sim_both = simulate_circuit_bode_json(
        project_path=str(cp),
        netlist=[
            {"type": "R", "name": "R1", "n1": "VIN", "n2": "VOUT", "value": "10"},
            {"type": "C", "name": "C1", "n1": "VOUT", "n2": "0", "value": "10uF"},
        ],
        input_net="VIN",
        output_net="VOUT",
        include_transient=True,
        transient_v_nom=5.0,
    )
    assert sim_both["ok"] is True
    assert sim_both["transient_simulation"]["ok"] is True
    assert sim_both["transient_simulation"]["metrics"]["v_out_steady_v"] > 4.0

    # 3. Mode A (project_path only) must NOT feed Bode's signal port into power-rail transient
    sim_pcb = simulate_circuit_bode_json(
        project_path=str(cp),
        include_transient=True,
        transient_v_nom=3.3,
    )
    assert sim_pcb["ok"] is True
    assert "transient_simulation" in sim_pcb
    tr_pcb = sim_pcb["transient_simulation"]
    assert tr_pcb.get("ok") is True or tr_pcb.get("skipped") is True


def test_v46_redteam_pathfinder_uncommitted_and_auto_restore_and_no_double_arc(tmp_path: Path, monkeypatch) -> None:
    """Regression for P0-1 & P1-1: uncommitted PathFinder never claims routed=True; auto fallback restores A*; no double ARC."""
    from rf_pilot.engine import router_arc_tune, router_orchestrator, router_pathfinder

    cp = tmp_path / "pf_case"
    shutil.copytree(FULL_CASE, cp)

    # P0-1a: Uncommitted PathFinder must report routed=False and 0 segments
    def _fake_pf_uncommitted(*args, **kwargs):
        return {
            "ok": False, "converged": False, "committed": False, "iterations_run": 3, "elapsed_s": 0.01,
            "net_results": [
                {
                    "net": "SPI_CS", "routed": True, "clearance_ok": True, "layers_used": [1],
                    "segments": [{"layer": 1, "start_x": 0.0, "start_y": 0.0, "end_x": 50.0, "end_y": 0.0, "width_mil": 8.0}],
                    "vias": [], "total_length_mil": 50.0, "line_ids": [], "via_ids": [],
                }
            ],
        }

    monkeypatch.setattr(router_pathfinder, "route_congested_nets_pathfinder", _fake_pf_uncommitted)
    res_pf = router_orchestrator.relocate_and_route_pcb(
        cp, reroute_nets=["SPI_CS"], routing_strategy="pathfinder", confirmed=False
    )
    assert res_pf["ok"] is True
    assert res_pf["summary"]["nets_routed"] == 0
    assert res_pf["summary"]["total_segments"] == 0
    assert res_pf["routes_preview"][0]["routed"] is False
    monkeypatch.undo()

    # P0-1b: Auto fallback restores A*-routed net when PathFinder fails to converge
    orig_route_steiner = router_orchestrator.PhysicsAwareAStarRouter.route_net_steiner

    def _mock_steiner(self, net_name, patcher, **kw):
        if net_name == "SPI_MISO":
            return {
                "net": net_name, "routed": False, "high_speed": False, "width_mil": 8.0, "layers_used": [],
                "segments": [], "vias": [], "return_gnd_vias": [], "gnd_coverage_pct": 0.0,
                "total_length_mil": 0.0, "elapsed_s": 0.01, "line_ids": [], "via_ids": [], "failed_pairs": [],
            }
        return orig_route_steiner(self, net_name, patcher, **kw)

    monkeypatch.setattr(router_orchestrator.PhysicsAwareAStarRouter, "route_net_steiner", _mock_steiner)
    monkeypatch.setattr(router_pathfinder, "route_congested_nets_pathfinder", _fake_pf_uncommitted)
    res_auto = router_orchestrator.relocate_and_route_pcb(
        cp, reroute_nets=["SPI_CS", "SPI_MISO"], routing_strategy="auto",
        enable_ripup_and_reroute=False, enable_congestion_push=False, confirmed=False,
    )
    assert res_auto["ok"] is True
    assert res_auto["summary"]["routing_strategy"]["used"] == "astar_restored_after_pathfinder_nonconverged"
    by_net = {r["net"]: r for r in res_auto["routes_preview"]}
    assert by_net["SPI_CS"]["routed"] is True and by_net["SPI_CS"]["segment_count"] > 0
    assert by_net["SPI_MISO"]["routed"] is False
    monkeypatch.undo()

    # P1-1: PathFinder with corner_style="arc" does NOT double-smooth via smooth_existing_net_corners_in_doc
    smooth_calls: list[str] = []
    orig_smooth = router_arc_tune.smooth_existing_net_corners_in_doc

    def _spy_smooth(doc, patcher, net_name, **kw):
        smooth_calls.append(net_name)
        return orig_smooth(doc, patcher, net_name, **kw)

    monkeypatch.setattr(router_arc_tune, "smooth_existing_net_corners_in_doc", _spy_smooth)
    res_arc = router_orchestrator.relocate_and_route_pcb(
        cp, reroute_nets=["SPI_CS"], routing_strategy="pathfinder", corner_style="arc",
        output_dir=tmp_path / "pf_arc_out", confirmed=True, validate_erc_drc=False,
    )
    assert res_arc["ok"] is True
    assert "SPI_CS" not in smooth_calls
    monkeypatch.undo()

    # P1-1 residual: live EasyEDA canvas receives contiguous tessellated ARC chords (zero open-circuit corner gap!)
    from shapely.geometry import LineString
    from shapely.ops import linemerge, unary_union

    captured_live: dict = {}

    def _fake_apply_live(self, ops, **kw):
        captured_live.update(ops)
        return {"ok": True, "mocked": True}

    crowded_case = ROOT / "cases" / "crowded_rf_self_heal_4layer"
    cp_rf = tmp_path / "crowded_rf_live_arc"
    shutil.copytree(crowded_case, cp_rf)
    monkeypatch.setattr(router_orchestrator.LcedaCli, "apply_live_canvas_operations", _fake_apply_live)
    res_live_arc = router_orchestrator.relocate_and_route_pcb(
        cp_rf,
        reroute_nets=["RF_ANT"],
        routing_layers=(1, 2),
        routing_strategy="pathfinder",
        corner_style="arc",
        output_dir=tmp_path / "pf_live_arc_out",
        confirmed=True,
        validate_erc_drc=False,
        apply_to_live_easyeda=True,
    )
    assert res_live_arc["ok"] is True
    rf_live_lines = [s for s in captured_live.get("create_lines", []) if s.get("net") == "RF_ANT"]
    assert len(rf_live_lines) >= 10  # 2 trimmed segments + 8 arc chord segments!
    merged = linemerge(
        unary_union([LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]) for s in rf_live_lines])
    )
    # Single continuous path with zero open-circuit gap at the ARC corner
    assert merged.geom_type == "LineString"
    assert res_live_arc["summary"]["arc_corners_smoothed"] >= 1


def test_v46_redteam_mcad_placement_height_side_and_freerouting_unlock(tmp_path: Path) -> None:
    """Regression for P0-3 & P0-4: per-component Z-height & side MCAD placement guard; Freerouting unlocks target nets & falls back on incomplete .ses."""
    from rf_pilot.engine.router_orchestrator import relocate_and_route_pcb
    from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2

    cp = tmp_path / "mcad_fr_case"
    shutil.copytree(FULL_CASE, cp)
    doc = parse_epcb2(find_epcb2_files(cp)[0])

    # Pick a low-profile 0402/0603 resistor/cap on top layer (Z <= 1.0mm)
    low_comp = next(
        c for c in doc.components.values()
        if c.designator and c.designator[0] in ("R", "C") and int(c.layer_id) == 1
    )
    # Place a top height_limit zone at 0.3mm -> blocks even 0402/0603 (~0.5-0.8mm)
    # vs a top height_limit zone at 3.5mm -> allows 0402/0603!
    # vs a bottom no_component zone -> allows top-layer component!
    target_x, target_y = low_comp.x + 25.0, low_comp.y + 25.0
    zone_rect = [target_x - 80.0, target_y - 80.0, target_x + 80.0, target_y + 80.0]

    res_blocked = relocate_and_route_pcb(
        cp,
        component_moves=[{"designator": low_comp.designator, "x": target_x, "y": target_y}],
        mcad_constraints={"zones": [{"name": "ultra_low", "kind": "height_limit", "side": "top", "units": "mil", "rect": zone_rect, "max_z_mm": 0.2}]},
        confirmed=False,
    )
    assert any(b["designator"] == low_comp.designator and "mcad_keepout_violation" in b["reason"] for b in res_blocked["blocked_moves"])

    res_bottom_only = relocate_and_route_pcb(
        cp,
        component_moves=[{"designator": low_comp.designator, "x": target_x, "y": target_y}],
        mcad_constraints={"zones": [{"name": "bot_keepout", "kind": "no_component", "side": "bottom", "units": "mil", "rect": zone_rect}]},
        confirmed=False,
    )
    assert not any(b["designator"] == low_comp.designator and "mcad_keepout_violation" in b["reason"] for b in res_bottom_only["blocked_moves"])

    # P0-4: Fake Freerouting script returning empty .ses must cleanly fall back to pathfinder
    fake_empty_fr = tmp_path / "fake_fr_empty.py"
    fake_empty_fr.write_text(
        "import sys\nfrom pathlib import Path\n"
        "args = sys.argv[1:]\ndsn = Path(args[args.index('-de')+1]).read_text(encoding='utf-8')\n"
        "assert '3V3' in dsn\n"
        "ses = Path(args[args.index('-do')+1])\n"
        "ses.write_text('(session board (routes (resolution mil 10) (network_out)))', encoding='utf-8')\n",
        encoding="utf-8",
    )
    res_fr_fb = relocate_and_route_pcb(
        cp,
        reroute_nets=["SPI_CS"],
        routing_strategy="freerouting",
        freerouting_cmd=[sys.executable, str(fake_empty_fr)],
        confirmed=False,
    )
    assert res_fr_fb["ok"] is True
    assert res_fr_fb["summary"]["routing_strategy"]["used"] == "pathfinder"
    assert res_fr_fb["summary"]["routing_strategy"]["fallback_from"] == "freerouting"

    # P0-4 positive: Fake Freerouting script routing a target power/signal net verifies unlocked_nets & preserves line_ids
    fake_ok_fr = tmp_path / "fake_fr_ok.py"
    fake_ok_fr.write_text(
        "import sys\nfrom pathlib import Path\n"
        "args = sys.argv[1:]\ndsn = Path(args[args.index('-de')+1]).read_text(encoding='utf-8')\n"
        "assert '(network' in dsn\n"
        "ses = Path(args[args.index('-do')+1])\n"
        "ses.write_text('(session board (routes (resolution mil 10) (network_out (net SPI_CS (wire (path TopLayer 80 1000 1000 2000 1000))))))', encoding='utf-8')\n",
        encoding="utf-8",
    )
    res_fr_ok = relocate_and_route_pcb(
        cp,
        reroute_nets=["SPI_CS"],
        routing_strategy="freerouting",
        freerouting_cmd=[sys.executable, str(fake_ok_fr)],
        confirmed=False,
    )
    assert res_fr_ok["ok"] is True
    assert res_fr_ok["summary"]["routing_strategy"]["used"] == "freerouting"
    assert res_fr_ok["summary"]["nets_routed"] == 1
    assert res_fr_ok["summary"]["total_segments"] == 1

    # P0-2 integration: PathFinder invoked via relocate_and_route_pcb enforces mcad_constraints enclosure_wall
    spi_pads = [p for p in doc.pads.values() if p.net_name == "SPI_CS"]
    assert len(spi_pads) >= 2
    mid_x = 0.5 * (min(p.center_x for p in spi_pads) + max(p.center_x for p in spi_pads))
    wall_spec = {
        "zones": [
            {
                "name": "full_enclosure_wall",
                "kind": "enclosure_wall",
                "side": "both",
                "units": "mil",
                "rect": [mid_x - 30.0, -5000.0, mid_x + 30.0, 5000.0],
            }
        ]
    }
    res_pf_wall = relocate_and_route_pcb(
        cp,
        reroute_nets=["SPI_CS"],
        routing_strategy="pathfinder",
        mcad_constraints=wall_spec,
        confirmed=False,
    )
    assert res_pf_wall["ok"] is True
    assert res_pf_wall["summary"]["nets_routed"] == 0
    assert res_pf_wall["summary"]["total_segments"] == 0


def test_v46_redteam_bringup_strap_and_none_source_path() -> None:
    """Regression for P2-2 & P2-6: source_path=None safe; digital strap 0R (3V3->BOOT0) excluded from Stage 2 jumpers."""
    from rf_pilot.engine.scenario_tradeoff import compare_reshape_scenarios
    from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument
    from rf_pilot.report.bringup_checklist import generate_bringup_checklist

    doc = PcbDocument(source_path=None, doc_uuid="u", client="c", max_ticket=1, pcb_block_end_line=1)  # type: ignore[arg-type]
    doc.components = {
        "c_rboot": ComponentPrimitive(id="c_rboot", ticket=1, layer_id=1, x=100.0, y=100.0, angle=0.0, designator="R10", attrs={"Value": "0", "Footprint": "R0603"}),
        "c_rpwr": ComponentPrimitive(id="c_rpwr", ticket=2, layer_id=1, x=200.0, y=100.0, angle=0.0, designator="R11", attrs={"Value": "0", "Footprint": "R0603"}),
        "c_cap": ComponentPrimitive(id="c_cap", ticket=3, layer_id=1, x=250.0, y=100.0, angle=0.0, designator="C10", attrs={"Value": "10uF", "Footprint": "C0603"}),
    }
    rect_pad = {"padType": "RECT", "width": 20.0, "height": 20.0}
    doc.pads = {
        "c_rboot_p1": PadPrimitive(id="c_rboot_p1", ticket=10, net_name="3V3", layer_id=1, num="1", center_x=90.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
        "c_rboot_p2": PadPrimitive(id="c_rboot_p2", ticket=11, net_name="BOOT0", layer_id=1, num="2", center_x=110.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
        "c_rpwr_p1": PadPrimitive(id="c_rpwr_p1", ticket=12, net_name="3V3", layer_id=1, num="1", center_x=190.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
        "c_rpwr_p2": PadPrimitive(id="c_rpwr_p2", ticket=13, net_name="3V3_SENS", layer_id=1, num="2", center_x=210.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
        "c_cap_p1": PadPrimitive(id="c_cap_p1", ticket=14, net_name="3V3_SENS", layer_id=1, num="1", center_x=240.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
        "c_cap_p2": PadPrimitive(id="c_cap_p2", ticket=15, net_name="GND", layer_id=1, num="2", center_x=260.0, center_y=100.0, pad_angle=0.0, default_pad=rect_pad),
    }
    bu = generate_bringup_checklist(doc)
    assert bu["ok"] is True
    assert bu["summary"]["project_name"] == "board"
    jumper_des = [j["designator"] for j in bu["zero_ohm_jumpers"]]
    assert "R11" in jumper_des
    assert "R10" not in jumper_des

    tr = compare_reshape_scenarios(doc, {"items": [], "preflight_summary": {}})
    assert tr["ok"] is True
    assert tr["project_name"] == "board"
