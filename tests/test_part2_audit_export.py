"""Tests for Part 2 Track 5: Unified `audit_board`, formal MD + dark HTML report export, and CLI/MCP wiring."""

from __future__ import annotations

import json
import sys
import types
from pathlib import Path

import pytest

import rf_pilot.compact_tools as ct
import rf_pilot.mcp_server as mcp_mod
from rf_pilot.agent.orchestrator import TOOL_SCHEMAS, _default_tool_dispatch
from rf_pilot.cli import main as cli_main
from rf_pilot.engine.audit_board import audit_board
from rf_pilot.engine.audit_report_export import export_audit_reports
from rf_pilot.tool_registry import TOOL_REGISTRY, verify_registry_parity


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_ESP32 = REPO_ROOT / "cases" / "esp32_2g4_4layer"
CASE_RESHAPE = REPO_ROOT / "cases" / "full_board_reshape_4layer"
EPRO2_LAB1 = REPO_ROOT / "output" / "pulled_lab1_check" / "_pulled_archive" / "Lab1.epro2"


def test_export_audit_reports_stem_normalization_and_content(tmp_path: Path) -> None:
    """`export_audit_reports` normalizes .md/.html/stem/dir and writes complete MD + dark HTML."""
    res = audit_board(CASE_RESHAPE)

    for idx, raw_target in enumerate((
        tmp_path / "run_md" / "board_audit.md",
        tmp_path / "run_html" / "board_audit.html",
        tmp_path / "run_stem" / "board_audit",
        str(tmp_path / "run_dir") + "/",
    )):
        paths = export_audit_reports(res, raw_target)
        md_p = Path(paths["md_path"])
        html_p = Path(paths["html_path"])
        assert md_p.is_file(), f"Missing MD for case {idx}"
        assert html_p.is_file(), f"Missing HTML for case {idx}"
        assert md_p.with_suffix("") == html_p.with_suffix("")

        md_txt = md_p.read_text(encoding="utf-8")
        html_txt = html_p.read_text(encoding="utf-8")
        assert "## 1. Physical Vitals" in md_txt
        assert "## 2. Schematic <-> PCB Parity" in md_txt
        assert "## 3. Raw Anomaly Radar" in md_txt
        assert "## 5. PDN Impedance" in md_txt
        assert "## 6. Thermal & 3D MCAD Summary" in md_txt
        assert "## 7. RF Chain & Trace Audit Summary" in md_txt

        assert "#020617" in html_txt
        assert "badge" in html_txt
        assert "Physical Vitals" in html_txt
        assert "PDN Impedance" in html_txt
        assert "Thermal &amp; 3D MCAD" in html_txt


def test_audit_board_supports_eprj3_epcb2_epro2_and_is_fast() -> None:
    """`audit_board` accepts dir, .eprj3 file, .epcb2 file, and .epro2 archive cleanly within <=3s."""
    eprj3_file = next(CASE_ESP32.glob("*.eprj3"))
    epcb2_file = next((CASE_ESP32 / "pcb").glob("*.epcb2"))

    for target in (CASE_ESP32, eprj3_file, epcb2_file):
        res = audit_board(target, stackup_name="JLC04161H-3313")
        assert res["ok"] is True
        assert res["elapsed_ms"] < 3000.0
        assert res["physical_vitals"]["stackup_name"] == "JLC04161H-3313"
        assert res["rf"]["is_rf_board"] is True
        assert res["rf"]["rf_chain_count"] >= 1
        assert res["sch_pcb_parity"]["status"] == "no_schematic"

    if EPRO2_LAB1.is_file():
        res_epro = audit_board(EPRO2_LAB1)
        assert res_epro["ok"] is True
        assert res_epro["elapsed_ms"] <= 3000.0
        assert res_epro["sch_pcb_parity"]["available"] is True
        assert res_epro["sch_pcb_parity"]["checked_component_count"] > 0
        assert res_epro["rf"]["is_rf_board"] is False
        assert res_epro["rf"]["status"] == "non_rf_board"
        assert res_epro["pdn"]["rails_analyzed"] >= 1
        assert "frequency_curve" not in (res_epro["pdn"]["rail_list"][0] if res_epro["pdn"]["rail_list"] else {})


def test_audit_board_pdn_peaks_and_optional_track_hooks(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Verify PDN anti-resonance spike capture, Track 2 vitals/radar, and ImportError fallback."""
    out_stem = tmp_path / "audit_out" / "reshape_audit"
    res = audit_board(CASE_RESHAPE, report_output_path=out_stem)
    assert "board_physical_vitals" in res["review_packet"]
    assert "raw_anomaly_radar" in res["review_packet"]
    assert "board_engineering_profile" in res["review_packet"]
    assert res["summary"]["pdn_peak_count"] >= 1
    assert any(r.get("power_net") == "3V3" for r in res["pdn"]["rail_list"])
    assert res["report_paths"] is not None
    assert Path(res["report_paths"]["md_path"]).is_file()
    assert Path(res["report_paths"]["html_path"]).is_file()

    # Verify clean ImportError fallback if sch_pcb_parity is unavailable
    monkeypatch.setitem(sys.modules, "rf_pilot.engine.sch_pcb_parity", None)  # type: ignore[arg-type]
    if EPRO2_LAB1.is_file():
        res_fb = audit_board(EPRO2_LAB1)
        assert res_fb["sch_pcb_parity"]["source"] == "fallback"
        assert res_fb["sch_pcb_parity"]["matched_count"] > 0

    # Also verify synthetic sch_pcb_parity module integration
    fake_parity_mod = types.ModuleType("rf_pilot.engine.sch_pcb_parity")
    fake_parity_mod.audit_sch_pcb_parity = lambda doc: {  # type: ignore[attr-defined]
        "available": True,
        "status": "matched",
        "checked_component_count": len(doc.components),
        "checked_pin_count": 12,
        "mismatch_count": 0,
        "mismatches": [],
        "ic_and_connector_summary": [],
        "findings": [],
    }
    monkeypatch.setitem(sys.modules, "rf_pilot.engine.sch_pcb_parity", fake_parity_mod)
    res_mock = audit_board(CASE_RESHAPE)
    assert res_mock["sch_pcb_parity"]["checked_pin_count"] == 12


def test_cli_audit_board_and_preflight_report_output_path(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """CLI `audit-board` and `preflight --report-output-path` export MD + HTML cleanly."""
    ab_stem = tmp_path / "cli_ab" / "esp32_audit.html"
    rc = cli_main(["audit-board", str(CASE_ESP32), "--report-output-path", str(ab_stem), "--json"])
    assert rc == 0
    ab_json = json.loads(capsys.readouterr().out)
    assert ab_json["ok"] is True
    assert Path(ab_json["report_paths"]["md_path"]).is_file()
    assert Path(ab_json["report_paths"]["html_path"]).is_file()

    # Non-json human summary mode
    rc_txt = cli_main(["audit-board", str(CASE_ESP32)])
    assert rc_txt == 0
    txt_out = capsys.readouterr().out
    assert "RF-Pilot Board Audit:" in txt_out
    assert "Elapsed:" in txt_out

    # `preflight --report-output-path`
    pf_stem = tmp_path / "cli_pf" / "preflight_audit"
    rc_pf = cli_main(["preflight", str(CASE_ESP32), "--out", "", "--report-output-path", str(pf_stem)])
    assert rc_pf == 0
    pf_json = json.loads(capsys.readouterr().out)
    assert Path(pf_json["report_paths"]["md_path"]).is_file()
    assert Path(pf_json["report_paths"]["html_path"]).is_file()


def test_mcp_wiring_epro2_and_registry_42_8_invariant(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """MCP `preflight_check_json`, `inspect_and_audit`, `.epro2` handlers work with 42/42 + 8/8 invariant."""
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_trace.jsonl"))

    assert len(TOOL_REGISTRY) == 42
    assert len(ct.COMPACT_TOOL_NAMES) == 8
    assert ct.verify_compact_covers_all_42_tools() == []
    assert verify_registry_parity(mcp_mod.mcp, TOOL_SCHEMAS, _default_tool_dispatch()) == []

    # `preflight_check_json` with report_output_path
    pf_stem = tmp_path / "mcp_pf" / "report.md"
    pf_res = mcp_mod.preflight_check_json(str(CASE_ESP32), report_output_path=str(pf_stem))
    assert Path(pf_res["report_paths"]["md_path"]).is_file()
    assert Path(pf_res["report_paths"]["html_path"]).is_file()

    # Compact `inspect_and_audit` forwarding audit_board_mode + report_output_path
    dispatch = ct.build_compact_tool_dispatch()
    ab_stem = tmp_path / "compact_ab" / "board_audit"
    ab_res = dispatch["inspect_and_audit"](
        scope="preflight",
        project_path=str(CASE_ESP32),
        options={"audit_board_mode": True, "report_output_path": str(ab_stem)},
    )
    assert ab_res["ok"] is True
    assert "physical_vitals" in ab_res
    assert Path(ab_res["report_paths"]["md_path"]).is_file()
    assert Path(ab_res["report_paths"]["html_path"]).is_file()

    # `.epro2` compatibility across MCP handlers
    if EPRO2_LAB1.is_file():
        ov = mcp_mod.inspect_project_overview(str(EPRO2_LAB1))
        assert "epcb2_path" in ov
        bp = mcp_mod.audit_highspeed_bus_and_pmic_json(str(EPRO2_LAB1))
        assert bp["ok"] is True
        tm = mcp_mod.audit_thermal_and_mcad_json(str(EPRO2_LAB1))
        assert tm["ok"] is True
        ab_direct = mcp_mod.audit_board_json(str(EPRO2_LAB1))
        assert ab_direct["ok"] is True
