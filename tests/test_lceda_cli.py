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
