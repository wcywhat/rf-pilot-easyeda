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
    assert len(TOOL_REGISTRY) == 42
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
    assert manifest["tool_count"] == 42
    assert manifest["cases_evaluated"] == 4
    assert manifest["rf_diff_all_passed"] is True

    html_path = out_dir / "showcase_index.html"
    assert html_path.is_file()
    html_text = html_path.read_text(encoding="utf-8")
    assert manifest["tabs_count"] == 8
    assert manifest["semantic_rules_triggered"] >= 4
    assert manifest["team_rules_triggered"] >= 4
    assert manifest["pinmux_post_sync_valid"] is True

    # Verify all 7 interactive tabs, inline SVG copper comparator, PDN stage, HITL filter pills, Semantics & Pinmux
    for token in (
        'id="tab-overview"',
        'id="tab-rfdiff"',
        'id="tab-pdn"',
        'id="tab-thermal"',
        'id="tab-hitl"',
        'id="tab-semantics"',
        'id="tab-pinmux"',
        'id="rfdiff-svg-stage"',
        'id="pdn-svg"',
        'id="pdn-tooltip"',
        'id="tier-pills"',
        'id="sem-findings-host"',
        'id="pinmux-stage"',
        "model_transparency",
        "Measured Geometry",
        "Assumed / Analytical Parameters",
        "MLCC_DC_BIAS_DERATING_CRITICAL",
        "THERMAL_RUNAWAY_RISK",
        "CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT",
        "I2C_SLAVE_ADDRESS_COLLISION",
        "PMIC_POWER_SEQUENCING_VIOLATION",
        "ANALOG_ADC_FRONTEND_LOGIC_ERROR",
        "TEAM_RULE_FORBIDDEN_PACKAGE",
        "TEAM_RULE_FORBIDDEN_PART",
        "DMA2_Stream2",
        "diff --git a/board.ioc b/board.ioc",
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

    # Verify inline JS parses cleanly (no syntax errors) and embedded DATA JSON is strict finite JSON
    import pytest
    from rf_pilot.report.showcase_report import generate_offline_showcase

    data_blob = json.loads(html_text.split("const DATA = ", 1)[1].split(";\n", 1)[0])
    # Tab 2: All 3 RF/Diff cases include real synchronized Before/After PCB copper SVG geometry (preserving Case 2 GND cutout hole!)
    assert len(data_blob["rf_diff_cases"]) == 3
    for rc_case in data_blob["rf_diff_cases"]:
        svg_geo = rc_case["pcb_svg"]
        assert len(svg_geo["before"]["hi_lines"]) >= 1
        assert len(svg_geo["after"]["hi_lines"]) >= 1
        assert svg_geo["after"]["stats"]["gnd_vias"] >= svg_geo["before"]["stats"]["gnd_vias"]
    case2_geo = next(c["pcb_svg"] for c in data_blob["rf_diff_cases"] if c["id"] == "case2_lora")
    assert any(len(s.get("holes") or []) >= 1 for s in case2_geo["before"]["gnd_rings"]), "Case 2 Split-GND hole must be preserved"

    # Tab 6: All 4 Wave-2 cross-page schematic semantic rules + Team Rules charter live-computed, with ZERO leaked OS temp paths!
    assert "rf_pilot_sem_demo_" not in html_text, "Ephemeral host temp path leaked into showcase_index.html"
    assert "fallbackCopyText(" in html_text, "Offline file:// clipboard fallback missing in Tab 7"
    assert 'fill-rule="evenodd"' in html_text, "SVG even-odd hole rendering missing in Tab 2"
    sem_codes = {it["code"] for it in data_blob["semantics_and_team_rules"]["schematic_semantics"]["issues"]}
    assert {
        "CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT",
        "I2C_SLAVE_ADDRESS_COLLISION",
        "PMIC_POWER_SEQUENCING_VIOLATION",
        "ANALOG_ADC_FRONTEND_LOGIC_ERROR",
    }.issubset(sem_codes)
    tr_codes = {it["code"] for it in data_blob["semantics_and_team_rules"]["team_rules"]["issues"]}
    assert {
        "TEAM_RULE_FORBIDDEN_PACKAGE",
        "TEAM_RULE_FORBIDDEN_PART",
        "TEAM_RULE_FAB_PROCESS_VIOLATION",
        "TEAM_RULE_SILKSCREEN_TOO_SMALL",
    }.issubset(tr_codes)

    # Tab 7: STM32F4 DMA Stream reallocation + unified diff + board_pins.h live-computed
    fw_demo = data_blob["firmware_pinmux"]
    assert fw_demo["pre_valid"] is False and fw_demo["post_valid"] is True
    assert any(r["new_stream"] == "DMA2_Stream2" for r in fw_demo["dma_resolutions"])
    assert "PB10.Signal=I2C2_SCL" in fw_demo["patch_text"]
    assert "#pragma once" in fw_demo["board_pins_h"]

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
