"""Wave-4 end-to-end MCP/CLI/Orchestrator wiring, isolated real-lab & live lceda-pro verification tests."""

from __future__ import annotations

import json
import os
import shutil
from pathlib import Path

import pytest

from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch
from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.cli import main as cli_main
from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.circuit_sim import simulate_circuit_bode
from rf_pilot.engine.dfm_thermal_fixer import apply_dfm_and_thermal_fix
from rf_pilot.engine.interface_expansion import plan_interface_expansion
from rf_pilot.engine.outline_geom import (
    build_board_outline_polygon,
    describe_outline_geometry,
    sample_perimeter_fence_via_points,
)
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.mcp_server import (
    mcp,
    mcp_apply_dfm_and_thermal_fix,
    mcp_diagnose_lab_symptom,
    mcp_manage_pitfall_memory,
    mcp_simulate_circuit_bode,
)
from rf_pilot.tool_registry import TOOL_REGISTRY

REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"
CASE1_DIR = REPO_ROOT / "cases" / "esp32_2g4_4layer"


def test_wave4_42_tools_mcp_orchestrator_cli_and_recovery_hints(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify all 4 Wave-4 tools (#39-#42) across MCP, Orchestrator, CLI, and recovery hints."""
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_wave4_trace.jsonl"))

    mcp_names = {t.name for t in mcp._tool_manager.list_tools()}
    schema_names = {s["function"]["name"] for s in TOOL_SCHEMAS}
    dispatch = _default_tool_dispatch()
    assert len(TOOL_REGISTRY) == 42
    assert len(mcp_names) == 42
    assert mcp_names == schema_names == set(dispatch.keys())
    for tname in (
        "manage_pitfall_memory",
        "diagnose_lab_symptom",
        "simulate_circuit_bode",
        "apply_dfm_and_thermal_fix",
    ):
        assert tname in mcp_names
        assert tname in SYSTEM_PROMPT

    # Tool #39 MCP + CLI
    r39 = json.loads(mcp_manage_pitfall_memory(action="list_profiles"))
    assert r39["ok"] is True and len(r39["profiles"]) >= 5
    rc39 = cli_main(["pitfalls", "search", "--query", "CH340 V3"])
    assert rc39 == 0
    cli39 = json.loads(capsys.readouterr().out)
    assert cli39["ok"] is True and len(cli39["results"]) >= 1

    # Tool #40 MCP + CLI
    r40 = json.loads(mcp_diagnose_lab_symptom(symptom_text="LM321 virtual ground crossover deadband"))
    assert r40["ok"] is True
    rc40 = cli_main(["diagnose-lab", "--symptom", "S11 antenna shifted high"])
    assert rc40 == 0
    assert json.loads(capsys.readouterr().out)["ok"] is True

    # Tool #41 MCP + CLI
    simple_rc = [
        {"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": "1k"},
        {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": "100nF"},
    ]
    r41 = json.loads(
        mcp_simulate_circuit_bode(
            netlist=simple_rc,
            input_net="IN",
            output_net="OUT",
            value_overrides={"R1": "2k"},
            f_start_hz=10.0,
            f_stop_hz=1e6,
            num_points=101,
            source_impedance_ohm=0.0,
            load_impedance_ohm=1e9,
            use_spice="false",
        )
    )
    assert r41["ok"] is True
    assert r41["engine"] == "python_mna_exact"
    assert abs(r41["metrics"]["cutoff_3db_hz"] - 1591.55) < 40.0
    assert r41["modified_metrics"] is not None
    rc41 = cli_main(
        [
            "sim-bode",
            "--netlist-json",
            json.dumps(simple_rc),
            "--input-net",
            "IN",
            "--output-net",
            "OUT",
            "--use-spice",
            "false",
            "--points",
            "61",
        ]
    )
    assert rc41 == 0
    assert json.loads(capsys.readouterr().out)["ok"] is True

    # Tool #42 MCP + CLI HITL Gate (confirmed=False -> CONFIRMATION_REQUIRED, 0 disk writes)
    out_dry = tmp_path / "dfm_dry"
    r42_dry = json.loads(
        mcp_apply_dfm_and_thermal_fix(
            project_path=str(CASE5_DIR),
            actions=["thermal_vias", "thermal_relief"],
            output_dir=str(out_dry),
            confirmed=False,
        )
    )
    assert r42_dry["status"] == "CONFIRMATION_REQUIRED"
    assert r42_dry["error_code"] == "CONFIRMATION_REQUIRED"
    assert "confirmed=True" in r42_dry["recovery_hint"]
    assert not out_dry.exists()

    rc42 = cli_main(["fix-dfm-thermal", str(CASE5_DIR), "--actions", "thermal_relief"])
    assert rc42 == 0
    out42 = json.loads(capsys.readouterr().out)
    assert out42["status"] == "CONFIRMATION_REQUIRED"

    # Recovery hints for Wave-4 uncalibrated waveform image
    wf_hint = enrich_tool_response_with_recovery(
        "diagnose_lab_symptom",
        {"ok": True, "needs_scale_confirmation": True, "measurements": {"waveform_image": {"needs_scale_confirmation": True}}},
    )
    assert wf_hint["error_code"] == "NEEDS_SCALE_CONFIRMATION"


def test_preflight_profile_and_reshape_lcsc_pricing_integration(tmp_path: Path) -> None:
    """Verify engineer_profile in rfpilot.rules.yaml, preflight Wave-4 integration, and reshape LCSC pricing."""
    c5_copy = tmp_path / "c5_prof"
    shutil.copytree(CASE5_DIR, c5_copy)
    (c5_copy / "rfpilot.rules.yaml").write_text(
        'schema_version: 1\nteam_name: "Wave4 RF-Power Team"\nengineer_profile: ["rf", "power"]\n',
        encoding="utf-8",
    )
    doc = parse_epcb2(find_epcb2_files(c5_copy)[0])
    rep = run_preflight_audit(doc)
    assert rep.engineer_profile_applied is not None
    assert "rf" in rep.engineer_profile_applied and "power" in rep.engineer_profile_applied
    assert rep.pitfall_issue_count >= 1  # U2 AMS1117-3.3 pinout mismatch on Case 5
    assert rep.analog_dfm_issue_count >= 1

    # Reshape plan includes LCSC pricing summary with honest offline stock status
    plan = plan_board_reshape(c5_copy, output_dir=tmp_path / "plan_out")
    assert "lcsc_pricing_summary" in plan
    priced_items = [it for it in plan["items"] if "pricing" in it]
    assert priced_items
    assert all(it["stock_status"] == "unverified_offline" for it in priced_items)
    assert (tmp_path / "plan_out" / "reshape_plan.md").read_text(encoding="utf-8").find("LCSC") != -1

    # Interface expansion macro planning accepts analog quick-patch macros
    exp_plan = plan_interface_expansion(
        c5_copy,
        actions=[
            {"type": "virtual_gnd_dummy_load", "target_net": "3V3"},
            {"type": "power_input_protection", "vin_raw_net": "+12V_IN", "vin_prot_net": "+12V"},
        ],
    )
    assert exp_plan["ok"] is True and len(exp_plan["planned_actions"]) == 2


def test_isolated_case_antipad_bode_and_optional_private_labs(tmp_path: Path) -> None:
    """Verify Wave-4 RF antipad + silkscreen on isolated Case 1 copy and optional private labs via env var."""
    c1_copy = tmp_path / "case1_iso"
    shutil.copytree(CASE1_DIR, c1_copy)
    epcb1 = find_epcb2_files(c1_copy)[0]
    pf1 = run_preflight_audit(parse_epcb2(epcb1))
    assert pf1.project_name
    ap_res = apply_dfm_and_thermal_fix(
        epcb1,
        actions=["antipad", "polarity_silkscreen"],
        out_dir=tmp_path / "case1_antipad",
        confirmed=True,
        run_self_heal=False,
        run_lceda_validation=False,
    )
    assert ap_res["ok"] is True

    # Optional private local labs (only executed when RF_PILOT_PRIVATE_LABS_DIR is explicitly configured)
    priv_dir_str = os.environ.get("RF_PILOT_PRIVATE_LABS_DIR", "").strip()
    if priv_dir_str and Path(priv_dir_str).is_dir():
        for cand in sorted(Path(priv_dir_str).iterdir())[:2]:
            epcbs = find_epcb2_files(cand) if cand.is_dir() else []
            if not epcbs:
                continue
            iso_copy = tmp_path / f"priv_{cand.name}"
            shutil.copytree(cand, iso_copy)
            pf_p = run_preflight_audit(parse_epcb2(find_epcb2_files(iso_copy)[0]))
            assert pf_p.project_name
            bode_check = simulate_circuit_bode(
                netlist=[{"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": "1k"}, {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": "100nF"}],
                input_net="IN",
                output_net="OUT",
                out_dir=tmp_path / f"bode_{cand.name}",
                use_spice="false",
            )
            assert bode_check["ok"] is True


def test_live_lceda_case5_dfm_thermal_and_non_rect_outline_drc_zero(tmp_path: Path) -> None:
    """Live lceda-pro closed-loop test: Case 5 thermal vias/DFM + L-shaped non-rect outline format=0 & DRC=0."""
    if detect_lceda_executable() is None:
        pytest.skip("lceda-pro not installed")

    cli = LcedaCli()

    # 1. Case 5 isolated copy: thermal vias + thermal relief + polarity silkscreen -> format=0, ERC=0, DRC=0
    c5_out = tmp_path / "case5_dfm_live"
    res = apply_dfm_and_thermal_fix(
        CASE5_DIR,
        actions=["thermal_vias", "thermal_relief", "polarity_silkscreen"],
        target_designators=["U2"],
        out_dir=c5_out,
        confirmed=True,
        run_self_heal=True,
        run_lceda_validation=False,
    )
    assert res["ok"] is True and res["status"] == "APPLIED" and res["confirmed"] is True
    tv = res["results"]["thermal_vias"]
    assert tv["total_vias_added"] >= 4
    assert res["delta_peak_tj_c"] < -5.0

    patched_proj = Path(res["output_dir"])
    patched_epcb = Path(res["output_epcb2"])
    fv = cli.format_validate(patched_epcb)
    assert fv.ok and fv.error_count == 0
    eprj3 = next(patched_proj.glob("*.eprj3"))
    erc = cli.run_native_erc(eprj3, headless=True)
    assert erc.ran and erc.error_count == 0
    drc = cli.run_native_drc(eprj3, headless=True, rebuild_copper=True, save_after_rebuild=True)
    assert drc.ran and drc.clearance_error_count == 0

    # 2. Non-rectangular L-shaped board outline cloned from Case 1 -> exact pour clip + perimeter SUTURE vias -> format=0 & DRC=0
    c1_copy = tmp_path / "l_shape_board"
    shutil.copytree(REPO_ROOT / "cases" / "esp32_2g4_4layer", c1_copy)
    c1_epcb = find_epcb2_files(c1_copy)[0]
    doc = parse_epcb2(c1_epcb)
    patcher = SafeEpcb2Patcher(doc)

    # Replace outline with concave L-shaped POLY spanning all existing components cleanly
    for (rtype, rid), rec in list(doc.compacted_records.items()):
        if isinstance(rec.data, dict) and int(rec.data.get("layerId", 0) or 0) == 11:
            if rtype == "LINE":
                patcher.delete_line(rid)
            elif rtype == "POLY":
                patcher._pending_lines.append(patcher._format_record("POLY", rid, patcher._alloc_ticket(), None))
    doc.board_outline.clear()

    # Concave L-shape enclosing (0..1800, 0..1200) with deep top-right notch cut out at (1150..1800, 600..1200)
    l_pts = [(0.0, 0.0), (1800.0, 0.0), (1800.0, 600.0), (1150.0, 600.0), (1150.0, 1200.0), (0.0, 1200.0), (0.0, 0.0)]
    l_v3_ring: list[object] = [l_pts[0][0], l_pts[0][1], "L"]
    for px, py in l_pts[1:]:
        l_v3_ring.extend([px, py])
    poly_id = patcher._new_id()
    poly_payload = {
        "partitionId": "",
        "groupId": 0,
        "netName": "",
        "layerId": 11,
        "width": 10.0,
        "path": [l_v3_ring],
        "locked": False,
        "zIndex": -1,
        "polyType": "BOARD_OUTLINE",
    }
    patcher._pending_lines.append(patcher._format_record("POLY", poly_id, patcher._alloc_ticket(), poly_payload))

    l_out = tmp_path / "l_shape_out"
    out_epcb = patcher.write_to_project(l_out)
    doc_l = parse_epcb2(out_epcb)
    l_poly = build_board_outline_polygon(doc_l)
    assert l_poly is not None
    desc = describe_outline_geometry(l_poly)
    assert desc["shape_class"] == "concave_polygon"
    assert desc["convexity_ratio"] < 0.95

    # Reshape inner L15 GND pour to concave L-shape + add perimeter SUTURE vias along L-contour
    patcher_l = SafeEpcb2Patcher(doc_l)
    for pr in list(doc_l.pours.values()):
        if pr.layer_id == 15:
            patcher_l.reshape_pour(pr, l_pts, outline_inset_mil=18.0)
    fence_pts = sample_perimeter_fence_via_points(l_poly, inset_mil=30.0, pitch_mil=250.0)
    assert len(fence_pts) >= 12
    # Place 4 collision-free sample perimeter SUTURE vias strictly inside L-contour (avoiding copper/pads)
    placed_v = 0
    for fx, fy in fence_pts:
        if fx > 1250 and fy > 750:
            continue
        if any(abs(fx - p.center_x) < 40 and abs(fy - p.center_y) < 40 for p in doc_l.pads.values()):
            continue
        if any(abs(fx - v.center_x) < 40 and abs(fy - v.center_y) < 40 for v in doc_l.vias.values()):
            continue
        patcher_l.add_via(fx, fy, net_name="GND", hole_diameter=12.0, via_diameter=20.0, via_type="SUTURE")
        placed_v += 1
        if placed_v >= 6:
            break
    assert placed_v >= 4
    l_final = tmp_path / "l_shape_final"
    final_epcb = patcher_l.write_to_project(l_final)
    fv_l = cli.format_validate(final_epcb)
    assert fv_l.ok and fv_l.error_count == 0
    eprj_l = next(l_final.glob("*.eprj3"))
    drc_l = cli.run_native_drc(eprj_l, headless=True, rebuild_copper=True, save_after_rebuild=True)
    assert drc_l.ran and drc_l.clearance_error_count == 0
