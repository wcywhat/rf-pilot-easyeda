"""Wave-3 Phase-2 Round-2 tests: 38/38 CLI symmetry and zero-build interactive HTML5/SVG showcase."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

from PIL import Image

from rf_pilot.cli import main as cli_main
from rf_pilot.tool_registry import TOOL_REGISTRY


REPO_ROOT = Path(__file__).resolve().parents[1]
CASES_DIR = REPO_ROOT / "cases"


def test_all_five_new_cli_subcommands_run_offline_and_match_registry(tmp_path: Path, capsys, monkeypatch) -> None:
    """Verify all 5 newly wired CLI subcommands execute cleanly, respect read-only safety & return structured JSON."""
    assert len(TOOL_REGISTRY) == 38
    assert all(spec.cli_command for spec in TOOL_REGISTRY)

    # 1. inspect
    rc = cli_main(["inspect", str(CASES_DIR / "esp32_2g4_4layer")])
    assert rc == 0
    insp = json.loads(capsys.readouterr().out)
    assert "copper_layers" in insp and "RF_ANT" in insp["nets_with_line_counts"]

    # Clean error handling on missing path (A-P2-4)
    assert cli_main(["inspect", str(tmp_path / "does_not_exist")]) == 2
    capsys.readouterr()

    # 2. list-stackups
    rc = cli_main(["list-stackups"])
    assert rc == 0
    st = json.loads(capsys.readouterr().out)
    assert "JLC04161H-7628" in st["stackups"] and "materials" in st

    # 3. calc-impedance (+ negative/zero input guard)
    rc = cli_main(["calc-impedance", "--mode", "cpwg", "--z0", "50", "--stackup", "JLC04161H-7628"])
    assert rc == 0
    imp = json.loads(capsys.readouterr().out)
    assert float(imp["width_mil"]) > 5.0 and abs(float(imp["z0_ohm"]) - 50.0) < 1.0
    assert cli_main(["calc-impedance", "--z0", "-50"]) == 2
    assert cli_main(["calc-impedance", "--mode", "coupled_microstrip", "--width-mil", "0"]) == 2
    capsys.readouterr()

    # 4. diagnose-diff
    rc = cli_main(["diagnose-diff", str(CASES_DIR / "usb_hs_diff_4layer"), "--pos", "USB_DP", "--neg", "USB_DM"])
    assert rc == 0
    dd = json.loads(capsys.readouterr().out)
    assert float(dd["z_diff_ohm"]) > 0.0 and "missing_return_via_count" in dd

    # 5. validate-lceda (always run on isolated tmp_path copy, NEVER cases/!)
    c1_copy = tmp_path / "esp32_val_copy"
    shutil.copytree(CASES_DIR / "esp32_2g4_4layer", c1_copy)
    rc = cli_main(["validate-lceda", str(c1_copy)])
    assert rc == 0
    vl = json.loads(capsys.readouterr().out)
    assert "available" in vl

    # A-P1-4: validate-lceda MUST return exit code 1 when native_drc fails even if format_validate passes
    import rf_pilot.mcp_server as mcp_mod

    monkeypatch.setattr(
        mcp_mod,
        "validate_with_lceda_json",
        lambda **kw: {
            "available": True,
            "format_validate": {"ok": True, "error_count": 0},
            "native_drc": {"ran": True, "passed": False, "clearance_error_count": 3},
        },
    )
    assert cli_main(["validate-lceda", str(c1_copy)]) == 1
    capsys.readouterr()


def test_offline_interactive_showcase_cli_end_to_end(tmp_path: Path, capsys) -> None:
    """Verify `rf-pilot showcase` generates the zero-build interactive HTML5+SVG+JS dashboard & PNGs offline."""
    out_dir = tmp_path / "showcase_out"
    rc = cli_main(["showcase", "--cases-dir", str(CASES_DIR), "--out", str(out_dir)])
    assert rc == 0
    manifest = json.loads(capsys.readouterr().out)
    assert manifest["ok"] is True
    assert manifest["tool_count"] == 38
    assert manifest["cases_evaluated"] == 4
    assert manifest["rf_diff_all_passed"] is True

    html_path = out_dir / "showcase_index.html"
    assert html_path.is_file()
    html_text = html_path.read_text(encoding="utf-8")
    # Verify all 5 interactive tabs, inline SVG PDN stage, hover tooltip, HITL filter pills & transparency
    for token in (
        'id="tab-overview"',
        'id="tab-rfdiff"',
        'id="tab-pdn"',
        'id="tab-thermal"',
        'id="tab-hitl"',
        'id="pdn-svg"',
        'id="pdn-tooltip"',
        'id="tier-pills"',
        "model_transparency",
        "Measured Geometry",
        "Assumed / Analytical Parameters",
        "MLCC_DC_BIAS_DERATING_CRITICAL",
        "THERMAL_RUNAWAY_RISK",
    ):
        assert token in html_text, f"Missing showcase UI element/data: {token}"

    # Verify generated PNG assets are non-empty, valid high-res images
    for png_name in ("pdn_impedance_case5.png", "thermal_mcad_case5.png", "project_diff_case5.png"):
        png_path = out_dir / "assets" / png_name
        assert png_path.is_file() and png_path.stat().st_size > 10_000, f"Invalid PNG: {png_name}"
        with Image.open(png_path) as im:
            assert im.width >= 1000 and im.height >= 600

    # Verify standalone per-case SVG reports linked by showcase exist
    for rel in (
        "cases/case1_esp32/report.html",
        "cases/case2_lora/report.html",
        "cases/case3_usb_diff/report.html",
    ):
        assert (out_dir / rel).is_file()

    # Red-Team P1-8, P1-9 & B-P1-1 regressions: real non-zero diff counts (incl. persisting findings), cases/ immutability & empty-state safety
    import pytest
    from rf_pilot.report.showcase_report import generate_offline_showcase

    data_blob = json.loads(html_text.split("const DATA = ", 1)[1].split(";\n", 1)[0])
    pdiff = data_blob["project_diff"]
    assert pdiff["added_components_count"] >= 2
    assert pdiff["eliminated_findings_count"] >= 1
    assert pdiff["after_findings_count"] >= 1  # B-P1-1: must read real total_after, never silently 0
    assert "`tool_registry.py`" not in html_text  # must be HTML <code>, not literal markdown backticks
    assert "fmtNum(" in html_text  # B-P1-7: null-safe numeric formatting in JS

    with pytest.raises(ValueError, match="inside cases_dir"):
        generate_offline_showcase(cases_dir=CASES_DIR, output_dir=CASES_DIR / "_forbidden_sub")
    with pytest.raises(FileNotFoundError):
        generate_offline_showcase(cases_dir=tmp_path / "missing_cases_dir", output_dir=tmp_path / "missing_out")

    empty_cases = tmp_path / "empty_cases"
    empty_cases.mkdir()
    empty_out = tmp_path / "empty_showcase"
    em = generate_offline_showcase(cases_dir=empty_cases, output_dir=empty_out)
    assert em["ok"] is True and em["cases_evaluated"] == 0
    assert (empty_out / "showcase_index.html").is_file()
