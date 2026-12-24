"""Unit and live EasyEDA Pro E2E tests for Bidirectional LDO <-> Buck/Boost DCDC Power Topology Engine."""

from __future__ import annotations

from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.power_topology import (
    classify_regulator_pin_role,
    evaluate_power_rail_thermal_and_topology,
    execute_power_topology_swap,
    plan_power_topology_swap,
    resolve_regulator_spec,
    solve_buck_boost_inductor_uh,
    solve_e24_feedback_divider,
)
from rf_pilot.eprj3.parser import parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_PROJ = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "full_board_reshape_4layer.eprj3"


def test_pin_role_semantic_normalizer_handles_arbitrary_vendor_names() -> None:
    """Zero-hardcoding normalizer must map diverse TI/MPS/Silergy/Torex pin labels to canonical roles."""
    assert classify_regulator_pin_role("PVIN") == "VIN"
    assert classify_regulator_pin_role("IN_1") == "VIN"
    assert classify_regulator_pin_role("PGND") == "GND"
    assert classify_regulator_pin_role("EPAD") == "GND"
    assert classify_regulator_pin_role("LX") == "SW"
    assert classify_regulator_pin_role("PHASE") == "SW"
    assert classify_regulator_pin_role("VFB") == "FB"
    assert classify_regulator_pin_role("ADJ") == "FB"
    assert classify_regulator_pin_role("BOOT") == "BST"
    assert classify_regulator_pin_role("SHDN_N") == "EN"
    assert classify_regulator_pin_role("VO") == "VOUT"
    assert classify_regulator_pin_role("DNC") == "NC"


def test_e24_feedback_divider_and_inductor_math_accuracy() -> None:
    """E24 divider must hit within 2.5% of target Vout; inductor sizing must pick standard shielded LCSC values."""
    for vout, vref in ((3.3, 0.596), (3.3, 0.800), (5.0, 0.600), (1.8, 0.600)):
        div = solve_e24_feedback_divider(vout, vref)
        assert div["error_pct"] <= 2.5
        assert div["r_top_ohm"] > 0 and div["r_bot_ohm"] > 0
        assert div["r_top_lcsc"].startswith("C")
        assert div["r_bot_lcsc"].startswith("C")

    ind_buck = solve_buck_boost_inductor_uh(12.0, 3.3, 1.0, 400.0, topology="BUCK")
    assert ind_buck["selected_uh"] in (4.7, 10.0, 22.0)
    assert ind_buck["lcsc_id"].startswith("C")

    ind_boost = solve_buck_boost_inductor_uh(3.7, 5.0, 0.8, 1200.0, topology="BOOST")
    assert ind_boost["selected_uh"] >= 2.2
    assert 0.1 <= ind_boost["duty_cycle"] <= 0.85


def test_thermal_and_topology_recommender_all_three_directions() -> None:
    """Advisor must recommend BUCK for hot LDO, BOOST for step-up, and LDO for low-noise light-load DCDC."""
    # 1. 12V -> 3.3V @ 500mA on LDO -> severe overheating -> BUCK!
    hot = evaluate_power_rail_thermal_and_topology(12.0, 3.3, 0.50, current_topology="LDO")
    assert hot["recommended_topology"] == "BUCK"
    assert hot["swap_recommended"] is True
    assert hot["ldo_power_loss_w"] == pytest.approx(4.35, abs=0.05)
    assert len(hot["candidates"]) >= 2
    assert all(c["topology"] == "BUCK" for c in hot["candidates"])

    # 2. 3.7V LiPo -> 5V -> BOOST!
    step_up = evaluate_power_rail_thermal_and_topology(3.7, 5.0, 0.50, current_topology="LDO")
    assert step_up["recommended_topology"] == "BOOST"
    assert step_up["swap_recommended"] is True
    assert any(c["part_number"] == "MT3608" for c in step_up["candidates"])

    # 3. 5V -> 3.3V @ 80mA analog/RF load currently on noisy Buck -> reverse to low-noise LDO!
    rev = evaluate_power_rail_thermal_and_topology(
        5.0, 3.3, 0.08, low_noise_analog=True, current_topology="BUCK"
    )
    assert rev["recommended_topology"] == "LDO"
    assert rev["swap_recommended"] is True
    assert all(c["low_noise"] is True for c in rev["candidates"])


def test_safety_guards_never_guess_vref_and_flag_complex_pmic_manual_review() -> None:
    """Unknown adjustable DCDC without Vref must halt; PMIC/AC-DC/multiphase must flag MANUAL_REVIEW."""
    # Out-of-scope PMIC / AC-DC guard
    pmic = resolve_regulator_spec("RK809-5")
    assert pmic.topology == "MANUAL_REVIEW"
    assert pmic.manual_review_reason

    acdc = resolve_regulator_spec("UCC28700_FLYBACK")
    assert acdc.topology == "MANUAL_REVIEW"

    # Unknown adjustable DCDC with no Vref override -> MUST NOT guess Vref!
    unknown_buck = resolve_regulator_spec("MYSTERY_BUCK_9999", allow_live_lcsc=False)
    assert unknown_buck.needs_vref_confirmation is True

    plan_vref_block = plan_power_topology_swap(
        CASE5_PROJ,
        regulator_designator="U2",
        target_regulator="MYSTERY_BUCK_9999",
        load_current_ma=500,
        allow_live_lcsc=False,
    )
    assert plan_vref_block["ok"] is False
    assert plan_vref_block["status"] == "NEEDS_VREF_CONFIRMATION"

    # Providing explicit vref_override unblocks it cleanly!
    plan_vref_ok = plan_power_topology_swap(
        CASE5_PROJ,
        regulator_designator="U2",
        target_regulator="MYSTERY_BUCK_9999",
        load_current_ma=500,
        vref_override=0.6,
        allow_live_lcsc=False,
    )
    assert plan_vref_ok["ok"] is True
    assert plan_vref_ok["swap_plan"]["feedback_divider"]["vref_v"] == pytest.approx(0.6, abs=1e-3)


def test_power_swap_hitl_confirmation_gate_no_writes(tmp_path: Path) -> None:
    """confirmed=False must return CONFIRMATION_REQUIRED with zero disk writes."""
    out_dir = tmp_path / "dry_power"
    res = execute_power_topology_swap(
        CASE5_PROJ,
        output_dir=out_dir,
        load_current_ma=500,
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["applied"] is False
    assert res["needs_confirmation"] is True
    assert not out_dir.exists()
    assert res["swap_plan"]["source_regulator"] == "U2"
    assert res["swap_plan"]["direction"] == "LDO->BUCK"


def test_async_buck_synthesizes_schottky_diode_offline(tmp_path: Path) -> None:
    """Swapping LDO -> 8-pin Asynchronous Buck (MP1584EN) must automatically synthesize external Schottky diode D*."""
    out_dir = tmp_path / "mp1584_out"
    res = execute_power_topology_swap(
        CASE5_PROJ,
        output_dir=out_dir,
        regulator_designator="U2",
        target_regulator="MP1584EN",
        load_current_ma=1000,
        confirmed=True,
        validate_erc_drc=False,
    )
    assert res["ok"] is True
    assert res["status"] == "APPLIED"
    added_roles = {row["role"] for row in res["swap_plan"]["added_components"]}
    assert {"regulator", "cin", "cout", "inductor", "c_bst", "d_schottky", "r_fb_top", "r_fb_bot", "r_en"}.issubset(
        added_roles
    )
    doc_after = parse_epcb2(res["output_epcb2"])
    # Verify U2 is now MP1584EN with 8 pads and Schottky diode D* exists on SW net
    u2_pads = [p for p in doc_after.pads.values() if p.net_name == "U2_SW"]
    assert len(u2_pads) >= 3  # IC SW pin + Inductor + Schottky diode (+ C_BST)
    assert res["post_checks"]["dcdc_hot_loop_issues"] == 0
    assert Path(res["deliverables"]["bom_csv"]).exists()
    assert Path(res["deliverables"]["eco_md"]).exists()
    report = Path(res["deliverables"]["report_html"]).read_text(encoding="utf-8")
    assert report.count("<svg") >= 2  # before + after panes
    assert "MP1584EN" in report


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro CLI not installed")
def test_live_bidirectional_roundtrip_ldo_to_buck_to_ldo_with_drc(tmp_path: Path) -> None:
    """LIVE EasyEDA Pro E2E: Case 5 LDO (AMS1117-3.3) -> 6-pin Sync Buck (TPS54302DDCR) -> reverse -> 5-pin LDO (ME6211C33M5G)."""
    # Step 1: LDO -> 6-pin Synchronous Buck (TPS54302DDCR)
    buck_dir = tmp_path / "step1_ldo_to_buck"
    res_buck = execute_power_topology_swap(
        CASE5_PROJ,
        output_dir=buck_dir,
        regulator_designator="U2",
        target_regulator="TPS54302DDCR",
        load_current_ma=500,
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res_buck["ok"] is True
    assert res_buck["direction"] == "LDO->BUCK"
    assert res_buck["post_checks"]["dcdc_hot_loop_issues"] == 0
    assert res_buck["validation"]["pcb_format_errors"] == 0
    assert res_buck["validation"]["sch_format_errors"] == 0
    assert res_buck["validation"]["format_ok"] is True
    assert res_buck["validation"]["drc_ran"] is True
    assert res_buck["validation"]["drc_clearance"] == 0

    # Step 2: Feed the Buck project BACK IN and reverse-swap BUCK -> low-noise 5-pin LDO (ME6211C33M5G)!
    ldo_dir = tmp_path / "step2_buck_to_ldo"
    buck_proj = Path(res_buck["output_project_dir"])
    res_ldo = execute_power_topology_swap(
        buck_proj,
        output_dir=ldo_dir,
        regulator_designator="U2",
        target_regulator="ME6211C33M5G",
        vin_v=5.0,
        vout_v=3.3,
        load_current_ma=80,
        low_noise_analog=True,
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res_ldo["ok"] is True
    assert res_ldo["direction"] == "BUCK->LDO"
    # Verify obsolete DCDC inductor, FB divider, C_BST, and R_EN were stripped cleanly!
    assert len(res_ldo["swap_plan"]["removed_components"]) >= 4
    doc_rev = parse_epcb2(res_ldo["output_epcb2"])
    assert not any(p.net_name == "U2_SW" for p in doc_rev.pads.values())
    assert not any(p.net_name == "U2_FB" for p in doc_rev.pads.values())
    assert res_ldo["validation"]["pcb_format_errors"] == 0
    assert res_ldo["validation"]["sch_format_errors"] == 0
    assert res_ldo["validation"]["format_ok"] is True
    assert res_ldo["validation"]["drc_ran"] is True
    assert res_ldo["validation"]["drc_clearance"] == 0


def test_new_7_mcp_tools_agent_and_cli_wiring(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Verify Tools #23-#29 wiring across FastMCP (29 tools total), Agent Orchestrator, and CLI HITL dry-runs."""
    import json
    from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch
    from rf_pilot.cli import main as cli_main
    from rf_pilot.mcp_server import mcp

    new_tools = [
        "plan_power_topology_swap",
        "execute_power_topology_swap",
        "plan_interface_expansion",
        "execute_interface_expansion",
        "plan_2layer_to_4layer_upgrade",
        "execute_2layer_to_4layer_upgrade",
        "export_manufacturing_pack",
    ]
    tool_names = [t.name for t in mcp._tool_manager.list_tools()]
    assert len(tool_names) == 29
    schema_names = {s["function"]["name"] for s in TOOL_SCHEMAS}
    dispatch = _default_tool_dispatch()
    for name in new_tools:
        assert name in tool_names
        assert name in schema_names
        assert name in dispatch
        assert name in SYSTEM_PROMPT

    # CLI dry-run tests (without --confirm -> CONFIRMATION_REQUIRED & zero disk writes)
    out_p = tmp_path / "cli_p"
    rc = cli_main(["power-swap", str(CASE5_PROJ), "--load-ma", "500", "--out", str(out_p)])
    assert rc == 0
    assert json.loads(capsys.readouterr().out)["status"] == "CONFIRMATION_REQUIRED"
    assert not out_p.exists()

    out_i = tmp_path / "cli_i"
    rc = cli_main(["expand-interface", str(CASE5_PROJ), "--bus", "CAN", "--out", str(out_i)])
    assert rc == 0
    assert json.loads(capsys.readouterr().out)["status"] == "CONFIRMATION_REQUIRED"
    assert not out_i.exists()

    # upgrade-4layer on an already 4-layer board cleanly exits 1 with ALREADY_MULTILAYER
    rc = cli_main(["upgrade-4layer", str(CASE5_PROJ), "--out", str(tmp_path / "cli_4l")])
    assert rc == 1
    assert json.loads(capsys.readouterr().out)["status"] == "ALREADY_MULTILAYER"

    # export-mfg --offline: writes BOM/CPL/fab notes and never claims a Gerber export
    out_m = tmp_path / "cli_m"
    rc = cli_main(["export-mfg", str(CASE5_PROJ), "--offline", "--out", str(out_m)])
    assert rc == 0
    res_m = json.loads(capsys.readouterr().out)
    assert res_m["status"] == "EXPORTED_OFFLINE"
    assert res_m["gerber_exported"] is False
    assert (out_m / "bom_jlcpcb_smt.csv").is_file()
