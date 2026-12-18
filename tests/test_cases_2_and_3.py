"""Acceptance tests for Case 2 (LoRa 868MHz split-GND RF) and Case 3 (USB 90Ω differential pair)."""

from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.diff_pair import analyze_diff_pair, apply_diff_pair_optimization
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.report.html_report import generate_html_report


CASES_DIR = Path(__file__).resolve().parents[1] / "cases"


def test_case2_lora_split_gnd_catches_all_defects_and_fixes_safely(tmp_path: Path):
    pcb = CASES_DIR / "lora_subg_split_gnd" / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(pcb)

    # Without explicit stackup preset, must disclose STACKUP_UNSPECIFIED warning!
    rep_no_preset = analyze_rf_pcb(doc, net_name="LORA_RF", freq_ghz=0.868, stackup_name=None)
    codes = {d.code for d in rep_no_preset.defects}
    assert "STACKUP_UNSPECIFIED" in codes
    assert "REF_GND_SPLIT" in codes
    assert "IMPEDANCE_MISMATCH" in codes
    assert "CROSSTALK_3W_VIOLATION" in codes
    assert "RF_STUB_DETECTED" in codes
    assert "PAD_DISCONTINUITY_ANTIPAD" in codes
    assert "HIGH_GND_RETURN_INDUCTANCE" in codes
    assert "MISSING_ANT_KEEPOUT" in codes
    assert rep_no_preset.split_count >= 1
    assert rep_no_preset.stub_count == 1
    assert rep_no_preset.crosstalk_violation_count >= 1

    # Now run collision-safe RF optimization with confirmed JLC04161H-7628 stackup
    summary = apply_rf_optimization(
        doc,
        output_project_dir=tmp_path / "case2_fixed",
        net_name="LORA_RF",
        freq_ghz=0.868,
        target_z0_ohm=50.0,
        stackup_name="JLC04161H-7628",
    )
    assert summary.after.max_z0_error_pct <= 5.0
    assert summary.after.sharp_corner_count == 0
    assert summary.after.stub_count == 0
    assert "lora_tp_stub" in summary.pruned_stub_ids
    assert "HIGH_GND_RETURN_INDUCTANCE" not in {d.code for d in summary.after.defects}
    assert summary.after.stitching_coverage_pct >= 90.0
    assert summary.after.has_antenna_keepout is True
    assert summary.offline_drc.passed is True
    assert summary.after.health_score >= 90

    after_doc = parse_epcb2(summary.output_epcb2)
    html_out = generate_html_report(doc, after_doc, summary, tmp_path / "case2_report.html")
    assert "<svg" in html_out.read_text(encoding="utf-8")


def test_case3_usb_90ohm_diff_pair_diagnosis_and_autofix(tmp_path: Path):
    pcb = CASES_DIR / "usb_hs_diff_4layer" / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(pcb)

    before = analyze_diff_pair(doc, pos_net="USB_DP", neg_net="USB_DM", freq_ghz=0.48, target_zdiff_ohm=90.0)
    assert before.stackup_source == "epcb2_layer_phys"
    assert before.z_diff_ohm > 120.0  # 5 mil traces at 19 mil pitch -> severely > 90 ohm
    assert before.z_diff_error_pct > 30.0
    assert before.missing_return_via_count == 2
    assert before.length_skew_mil > 25.0

    summary = apply_diff_pair_optimization(
        doc,
        output_project_dir=tmp_path / "case3_fixed",
        pos_net="USB_DP",
        neg_net="USB_DM",
        freq_ghz=0.48,
        target_zdiff_ohm=90.0,
    )
    assert summary.after.z_diff_error_pct <= 5.0
    assert 85.5 <= summary.after.z_diff_ohm <= 94.5
    assert summary.after.missing_return_via_count == 0
    assert len(summary.added_return_via_coords) >= 1
    assert summary.offline_drc.passed is True
    assert summary.after.health_score > summary.before.health_score
