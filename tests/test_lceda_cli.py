"""Integration tests for official lceda-pro CLI wrapper (runs live when lceda-pro v4.1+ is present)."""

from pathlib import Path
import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable


pytestmark = pytest.mark.skipif(
    detect_lceda_executable() is None,
    reason="EasyEDA Pro v4.1.70+ (lceda-pro) not installed on this machine",
)


def test_lceda_doctor_responds_ok():
    cli = LcedaCli()
    res = cli.doctor()
    assert res.get("ok") is True


def test_rf_pilot_patch_adds_zero_format_errors_on_official_pcb(tmp_path: Path):
    official_pcb = (
        Path(__file__).resolve().parents[1]
        / "output"
        / "official_eprj3_full"
        / "pcb"
        / "PCB1.epcb2"
    )
    if not official_pcb.is_file():
        pytest.skip("Official smoke PCB not cached locally")

    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    cli = LcedaCli()
    v0 = cli.format_validate(official_pcb)

    doc = parse_epcb2(official_pcb)
    patcher = SafeEpcb2Patcher(doc)
    patcher.add_line("RF_ANT", 1, 720.0, 500.0, 960.0, 500.0, 12.54)
    patcher.add_stitching_via(840.0, 540.0)
    patcher.add_keepout_region(1, (1000.0, 500.0, 150.0, 120.0))
    out_pcb = patcher.write_to_project(tmp_path / "patched")

    v1 = cli.format_validate(out_pcb)
    assert v1.error_count == v0.error_count
    assert "CRLF_DETECTED" not in v1.by_code


def test_live_repour_eliminates_clearance_drc_errors(tmp_path: Path):
    src_in = (
        Path(__file__).resolve().parents[1]
        / "output"
        / "official_full_rf_in"
        / "pcb"
        / "PCB1.epcb2"
    )
    if not src_in.is_file():
        pytest.skip("Official RF input project not cached locally")

    from rf_pilot.eprj3.parser import parse_epcb2
    from rf_pilot.engine.fixer import apply_rf_optimization

    doc_in = parse_epcb2(src_in)
    # Must have expanded real component SMD pads from embedded FOOTPRINT blocks
    assert len(doc_in.pads) > 10

    fixed_dir = tmp_path / "official_fixed_live"
    summary = apply_rf_optimization(
        doc_in,
        output_project_dir=fixed_dir,
        net_name="RF_ANT",
        freq_ghz=2.45,
        target_z0_ohm=50.0,
        stackup_name="JLC04161H-7628",
        min_clearance_mil=8.0,
    )
    assert summary.offline_drc.passed is True

    cli = LcedaCli()
    res = cli.run_native_drc(
        fixed_dir / "eprj3-example.eprj3",
        rf_net="RF_ANT",
        headless=True,
        rebuild_copper=True,
        save_after_rebuild=True,
    )
    assert res.ran is True
    assert res.raw.get("rfLineCount") == 3
    assert res.raw.get("gndViaCount") >= 6
    assert res.clearance_error_count == 0, f"Unexpected clearance errors after repour: {res.summary}"


def test_all_3_benchmark_cases_pass_format_validate_and_live_native_drc(tmp_path: Path):
    """Verify all 3 core repo cases pass official format validate (0 errors) and live native DRC (0 clearance errors)."""
    from rf_pilot.eprj3.parser import parse_epcb2
    from rf_pilot.engine.diff_pair import apply_diff_pair_optimization
    from rf_pilot.engine.fixer import apply_rf_optimization

    cases_dir = Path(__file__).resolve().parents[1] / "cases"
    cli = LcedaCli()

    # 1. Source cases must all pass official format validate with 0 errors and 0 warnings
    for name in ("esp32_2g4_4layer", "lora_subg_split_gnd", "usb_hs_diff_4layer"):
        fv = cli.format_validate(cases_dir / name / "pcb" / "PCB1.epcb2")
        assert fv.ok is True and fv.error_count == 0 and fv.warning_count == 0, f"{name} failed format validate: {fv.by_code}"

    # 2. Patched Case 1 (ESP32 2.45GHz) -> 0 format errors, 0 native DRC errors total!
    c1_out = tmp_path / "c1_fixed"
    c1_fix = apply_rf_optimization(
        parse_epcb2(cases_dir / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"),
        output_project_dir=c1_out,
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert cli.format_validate(c1_fix.output_epcb2).error_count == 0
    c1_drc = cli.run_native_drc(c1_out / "esp32_2g4_4layer.eprj3", rf_net="RF_ANT", headless=True, rebuild_copper=True)
    assert c1_drc.ran is True and c1_drc.passed is True and c1_drc.clearance_error_count == 0

    # 2b. Patched Case 2 (LoRa 868MHz Split-GND + Stub Pruning + Shunt GND Via) -> 0 format errors, 0 native DRC errors!
    c2_out = tmp_path / "c2_fixed"
    c2_fix = apply_rf_optimization(
        parse_epcb2(cases_dir / "lora_subg_split_gnd" / "pcb" / "PCB1.epcb2"),
        output_project_dir=c2_out,
        net_name="LORA_RF",
        freq_ghz=0.868,
        stackup_name="JLC04161H-7628",
    )
    assert c2_fix.after.stub_count == 0
    assert c2_fix.after.health_score >= 90
    assert cli.format_validate(c2_fix.output_epcb2).error_count == 0
    c2_drc = cli.run_native_drc(c2_out / "lora_subg_split_gnd.eprj3", rf_net="LORA_RF", headless=True, rebuild_copper=True)
    assert c2_drc.ran is True and c2_drc.passed is True and c2_drc.clearance_error_count == 0

    # 3. Patched Case 3 (USB 90R Diff Pair) -> 0 format errors, 0 native DRC errors total!
    c3_out = tmp_path / "c3_fixed"
    c3_fix = apply_diff_pair_optimization(
        parse_epcb2(cases_dir / "usb_hs_diff_4layer" / "pcb" / "PCB1.epcb2"),
        output_project_dir=c3_out,
        pos_net="USB_DP",
        neg_net="USB_DM",
        freq_ghz=0.48,
        target_zdiff_ohm=90.0,
    )
    assert cli.format_validate(c3_fix.output_epcb2).error_count == 0
    c3_drc = cli.run_native_drc(c3_out / "usb_hs_diff_4layer.eprj3", rf_net="USB_DP", headless=True, rebuild_copper=True)
    assert c3_drc.ran is True and c3_drc.passed is True and c3_drc.clearance_error_count == 0


def test_three_way_sch_pcb_bom_sync_passes_live_erc_drc_and_format_validate(tmp_path: Path):
    """Verify 3-way SCH+PCB+BOM sync adds 0 format errors/warnings and passes live EasyEDA Schematic ERC (0 errors)."""
    official_proj = Path(__file__).resolve().parents[1] / "output" / "official_eprj3_full"
    if not (official_proj / "eprj3-example.eprj3").is_file():
        pytest.skip("Official multi-sheet .eprj3 project not cached locally")

    from rf_pilot.mcp_server import sync_bom_and_run_erc_json

    cli = LcedaCli()
    b_pcb = cli.format_validate(official_proj / "pcb" / "PCB1.epcb2")
    b_sch = cli.format_validate(official_proj / "sch" / "Schematic1" / "P1.esch2")

    out_dir = tmp_path / "three_way_live"
    res = sync_bom_and_run_erc_json(
        project_path=str(official_proj),
        output_dir=str(out_dir),
        replacements=[{"designator": "C1", "lcsc_id": "C3038124", "value": "10uF", "voltage_rating": "25V"}],
        auto_from_findings=False,
        validate_erc_drc=True,
    )
    assert res["synced_components_count"] == 1
    assert res["native_erc"] is not None
    assert res["native_erc"]["ran"] is True
    assert res["native_erc"]["passed"] is True
    assert res["native_erc"]["error_count"] == 0
    assert res["native_erc"]["sheet_count"] >= 3
    assert res["native_drc"] is not None and res["native_drc"]["ran"] is True

    a_pcb = cli.format_validate(out_dir / "patched_project" / "pcb" / "PCB1.epcb2")
    a_sch = cli.format_validate(out_dir / "patched_project" / "sch" / "Schematic1" / "P1.esch2")
    assert a_pcb.error_count == b_pcb.error_count and a_pcb.warning_count == b_pcb.warning_count
    assert a_sch.error_count == b_sch.error_count and a_sch.warning_count == b_sch.warning_count
    assert "RAW_NEWLINE_OR_GLUED" not in a_sch.by_code
    assert "CRLF_DETECTED" not in a_sch.by_code

    bom_txt = Path(res["bom_jlcpcb_smt"]["bom_csv_path"]).read_text(encoding="utf-8-sig")
    assert "C3038124" in bom_txt


