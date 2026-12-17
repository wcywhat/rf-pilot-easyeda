"""End-to-end acceptance tests for Case 1 (4-layer 2.45GHz RF board) and split-plane detection."""

from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.report.html_report import generate_html_report


CASE1_DIR = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer"
CASE1_PCB = CASE1_DIR / "pcb" / "PCB1.epcb2"


def test_case1_end_to_end_acceptance(tmp_path: Path):
    before_doc = parse_epcb2(CASE1_PCB)
    summary = apply_rf_optimization(
        before_doc,
        output_project_dir=tmp_path / "patched_case1",
        net_name="RF_ANT",
        freq_ghz=2.45,
        target_z0_ohm=50.0,
        stackup_name="JLC04161H-7628",
    )

    # Before state must catch all intentional defects
    assert summary.before.max_z0_error_pct > 25.0
    assert summary.before.sharp_corner_count == 2
    assert summary.before.stitching_coverage_pct < 50.0
    assert summary.before.has_antenna_keepout is False

    # After state must pass all Target Acceptance Table thresholds
    assert summary.after.max_z0_error_pct <= 5.0
    assert summary.after.sharp_corner_count == 0
    assert summary.after.stitching_coverage_pct >= 90.0
    assert summary.after.has_antenna_keepout is True
    assert summary.offline_drc.passed is True
    assert summary.offline_drc.violation_count == 0
    assert summary.after.health_score >= 90

    # Generate HTML visual report and verify non-empty SVG output
    after_doc = parse_epcb2(summary.output_epcb2)
    html_path = generate_html_report(before_doc, after_doc, summary, tmp_path / "report.html")
    content = html_path.read_text(encoding="utf-8")
    assert "<svg" in content
    assert "PASS" in content


def test_reference_ground_plane_split_detection(tmp_path: Path):
    # Inject a real rectangular cutout hole into L2 GND POURED right under rf_seg_1 (x=420..480, y=300..420)
    raw = CASE1_PCB.read_text(encoding="utf-8")
    split_poured = (
        '{"type":"POURED","ticket":99,"id":"[\\"POURED\\",\\"pour_l2_gnd\\"]"}||'
        '{"pourFill":[{"strokeWidth":0,"fill":true,"path":['
        '[20,20,"L",1100,20,1100,880,20,880,20,20],'
        '[420,300,"L",480,300,480,420,420,420,420,300]'
        ']}] }|'
    )
    pcb_with_split = tmp_path / "split_test.epcb2"
    pcb_with_split.write_text(raw + "\n" + split_poured + "\n", encoding="utf-8")

    doc = parse_epcb2(pcb_with_split)
    rep = analyze_rf_pcb(doc, net_name="RF_ANT", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    assert rep.split_count >= 1
    assert any(d.code == "REF_GND_SPLIT" for d in rep.defects)
    assert rep.ref_gnd_coverage_pct < 100.0
