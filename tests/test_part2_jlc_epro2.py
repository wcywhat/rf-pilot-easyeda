"""Tests for Part 2 Track 2: Official JLCPCB Capabilities Table, Via vs PTH Separation & `.epro2` Path Support."""

from __future__ import annotations

import json
import shutil
import zipfile
from pathlib import Path

import pytest

from rf_pilot.engine.cad_dfm_rules import run_cad_dfm_and_analog_interface_audit
from rf_pilot.engine.jlcpcb_capabilities import (
    classify_pth_against_jlcpcb,
    classify_via_against_jlcpcb,
    load_jlcpcb_capabilities,
)
from rf_pilot.engine.router_astar import _resolve_epcb2_path
from rf_pilot.engine.thermal_mcad import run_thermal_mcad_audit
from rf_pilot.eprj3.parser import MIL_TO_MM, MM_TO_MIL, parse_epcb2
from rf_pilot.mcp_server import audit_thermal_and_mcad_json

REAL_EPRO2 = Path(r"d:\下载\xwechat_files\wxid_k4hayj1bazhv22_0dcb\msg\file\2026-12\ProDoc_if_codex_2026-12-19(1).epro2")


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _make_4l_pcb_lines(extra_records: list[str]) -> list[str]:
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"jlc-test","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "SIGNAL", "layerName": "GND02", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "SIGNAL", "layerName": "PWR03", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",11]', 5, {"layerType": "OUTLINE", "layerName": "BoardOutline", "use": True}),
        _rec("LAYER", '["LAYER",12]', 6, {"layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
        _rec(
            "POLY",
            "outline_1",
            7,
            {"layerId": 11, "netName": "", "width": 8, "path": [[0, 0, "L", 1600, 0, 1600, 1200, 0, 1200, 0, 0]]},
        ),
    ]
    lines.extend(extra_records)
    return lines


def test_load_jlcpcb_capabilities_schema() -> None:
    caps = load_jlcpcb_capabilities()
    assert caps["schema_version"] == 1
    assert set(caps["layer_tiers"].keys()) == {"2L", "4L", "6L_PLUS"}
    assert caps["layer_tiers"]["4L"]["via"]["min_annular_ring_mm"] == pytest.approx(0.05)
    assert caps["layer_tiers"]["2L"]["pth_pad"]["min_annular_ring_mm"] >= 0.15
    assert caps["layer_tiers"]["4L"]["pth_pad"]["min_annular_ring_mm"] >= 0.13


def test_classify_via_against_jlcpcb_tiers_and_tolerance() -> None:
    # 4L standard free tier: 0.30/0.40 mm (0.05 mm annular ring) and mil-converted 0.2997/0.4013 mm
    v4_std = classify_via_against_jlcpcb(0.30, 0.40, 4)
    assert v4_std["legal"] is True and v4_std["standard_free"] is True
    assert v4_std["tier"] == "STANDARD_FREE" and v4_std["severity"] == "OK"

    v4_mil = classify_via_against_jlcpcb(11.8 * MIL_TO_MM, 15.8 * MIL_TO_MM, 4)
    assert v4_mil["legal"] is True and v4_mil["standard_free"] is True and v4_mil["severity"] == "OK"

    # Rounding tolerance down to 0.048 mm must remain legal
    v4_tol = classify_via_against_jlcpcb(0.30, 0.396, 4)
    assert v4_tol["legal"] is True and v4_tol["severity"] != "CRITICAL"

    # 4L advanced legal sizes: 0.25/0.35, 0.20/0.30, 0.15/0.25
    for d_mm, p_mm in ((0.25, 0.35), (0.20, 0.30), (0.15, 0.25)):
        adv = classify_via_against_jlcpcb(d_mm, p_mm, 4)
        assert adv["legal"] is True and adv["standard_free"] is False
        assert adv["tier"] == "ADVANCED_PAID" and adv["severity"] == "INFO"

    # 6L+ standard free covers 0.20/0.30 and 0.25/0.35
    v6_20 = classify_via_against_jlcpcb(0.20, 0.30, 6)
    assert v6_20["legal"] is True and v6_20["standard_free"] is True

    # 2L standard free requires >= 0.30/0.45 mm
    v2_std = classify_via_against_jlcpcb(0.30, 0.45, 2)
    assert v2_std["legal"] is True and v2_std["standard_free"] is True
    v2_3040 = classify_via_against_jlcpcb(0.30, 0.40, 2)
    assert v2_3040["legal"] is True and v2_3040["standard_free"] is False

    # Illegal: < 0.048 mm annular ring and OD <= ID breakout
    v_thin = classify_via_against_jlcpcb(0.30, 0.39, 4)
    assert v_thin["legal"] is False and v_thin["severity"] == "CRITICAL"
    assert v_thin["tier"] == "UNMANUFACTURABLE"

    v_brk = classify_via_against_jlcpcb(0.30, 0.28, 4)
    assert v_brk["legal"] is False and v_brk["severity"] == "CRITICAL"
    assert v_brk["tier"] == "DRILL_BREAKOUT"


def test_classify_pth_strictly_separated_from_via() -> None:
    # 0.90/1.00 mm (0.05 mm ring) would be legal for a 4L via, MUST FAIL CRITICAL for a PTH pad!
    pth_thin = classify_pth_against_jlcpcb(0.90, 1.00, 4)
    assert pth_thin["legal"] is False and pth_thin["severity"] == "CRITICAL"

    # 0.66/0.87 mm (0.105 mm ring, e.g. fine-pitch DIMM) is below JLCPCB 0.13 mm PTH standard (WARNING)
    pth_dimm = classify_pth_against_jlcpcb(0.66, 0.87, 6)
    assert pth_dimm["legal"] is False and pth_dimm["severity"] == "WARNING"

    # 0.90/1.18 mm (0.14 mm ring) is legal on 4L (>= 0.13 mm) but below 2L standard (< 0.15 mm)
    assert classify_pth_against_jlcpcb(0.90, 1.18, 4)["legal"] is True
    assert classify_pth_against_jlcpcb(0.90, 1.18, 2)["legal"] is False

    # 0.90/1.70 mm (0.40 mm ring) passes comfortably on 2L and 4L
    pth_ok = classify_pth_against_jlcpcb(0.90, 1.70, 2)
    assert pth_ok["legal"] is True and pth_ok["standard_free"] is True and pth_ok["severity"] == "OK"


def test_cad_dfm_rules_via_vs_pth_and_slot_pads(tmp_path: Path) -> None:
    # 1. Legal 4L vias (0.30/0.40, 0.25/0.35, 0.20/0.30, 0.15/0.25) + legal SLOT PTH + NPTH + SMD zero-hole -> 0 issues
    ok_recs = [
        _rec("VIA", "v_3040", 10, {"netName": "GND", "centerX": 200, "centerY": 200, "holeDiameter": 0.30 * MM_TO_MIL, "viaDiameter": 0.40 * MM_TO_MIL}),
        _rec("VIA", "v_2535", 11, {"netName": "GND", "centerX": 300, "centerY": 200, "holeDiameter": 0.25 * MM_TO_MIL, "viaDiameter": 0.35 * MM_TO_MIL}),
        _rec("VIA", "v_2030", 12, {"netName": "GND", "centerX": 400, "centerY": 200, "holeDiameter": 0.20 * MM_TO_MIL, "viaDiameter": 0.30 * MM_TO_MIL}),
        _rec("VIA", "v_1525", 13, {"netName": "GND", "centerX": 500, "centerY": 200, "holeDiameter": 0.15 * MM_TO_MIL, "viaDiameter": 0.25 * MM_TO_MIL}),
        _rec("PAD", "p_slot", 14, {"netName": "GND", "layerId": 12, "num": "1", "centerX": 700, "centerY": 300, "defaultPad": {"padType": "OVAL", "width": 60.0, "height": 100.0}, "hole": {"holeType": "SLOT", "width": 30.0, "height": 70.0}}),
        _rec("PAD", "p_npth", 15, {"netName": "", "layerId": 12, "num": "", "centerX": 900, "centerY": 300, "plated": False, "defaultPad": {"padType": "ELLIPSE", "width": 80.0, "height": 80.0}, "hole": {"holeType": "ROUND", "width": 80.0, "height": 80.0}}),
        _rec("PAD", "p_smd", 16, {"netName": "SIG", "layerId": 1, "num": "2", "centerX": 1000, "centerY": 300, "defaultPad": {"padType": "RECT", "width": 30.0, "height": 30.0}, "hole": {"holeType": "ROUND", "width": 0.0, "height": 0.0}}),
    ]
    ok_pcb = tmp_path / "legal_4l.epcb2"
    ok_pcb.write_text("\n".join(_make_4l_pcb_lines(ok_recs)) + "\n", encoding="utf-8")
    ok_issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(ok_pcb))
    assert ok_issues == []

    # 2. Illegal thin-ring via (< 0.048 mm) & thin PTH pad (< 0.075 mm hard floor) -> both flagged CRITICAL
    bad_recs = [
        _rec("VIA", "v_bad", 10, {"netName": "SIG", "centerX": 250, "centerY": 250, "holeDiameter": 0.30 * MM_TO_MIL, "viaDiameter": 0.38 * MM_TO_MIL}),
        _rec("PAD", "p_bad", 11, {"netName": "VCC", "layerId": 12, "num": "1", "centerX": 600, "centerY": 400, "defaultPad": {"padType": "ELLIPSE", "width": 1.02 * MM_TO_MIL, "height": 1.02 * MM_TO_MIL}, "hole": {"holeType": "ROUND", "width": 0.90 * MM_TO_MIL, "height": 0.90 * MM_TO_MIL}}),
    ]
    bad_pcb = tmp_path / "bad_4l.epcb2"
    bad_pcb.write_text("\n".join(_make_4l_pcb_lines(bad_recs)) + "\n", encoding="utf-8")
    bad_issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(bad_pcb))
    by_code = {i.code: i for i in bad_issues}
    assert by_code["VIA_ANNULAR_RING_VIOLATION"].severity == "CRITICAL"
    assert by_code["PTH_PAD_ANNULAR_RING_VIOLATION"].severity == "CRITICAL"


def test_epro2_resolution_and_thermal_mcad_audit(tmp_path: Path) -> None:
    epru_lines = _make_4l_pcb_lines([
        _rec("VIA", "v_ok1", 10, {"netName": "GND", "centerX": 300, "centerY": 300, "holeDiameter": 0.30 * MM_TO_MIL, "viaDiameter": 0.40 * MM_TO_MIL}),
        _rec("VIA", "v_ok2", 11, {"netName": "GND", "centerX": 500, "centerY": 300, "holeDiameter": 0.30 * MM_TO_MIL, "viaDiameter": 0.40 * MM_TO_MIL}),
    ])
    epro2_path = tmp_path / "synthetic_4l.epro2"
    with zipfile.ZipFile(epro2_path, "w") as zf:
        zf.writestr("board.epru", "\n".join(epru_lines) + "\n")
        zf.writestr("project2.json", '{"name":"synthetic_4l"}')

    resolved_pcb, resolved_eprj3 = _resolve_epcb2_path(epro2_path)
    assert resolved_pcb == epro2_path and resolved_eprj3 is None
    dir_pcb, _ = _resolve_epcb2_path(tmp_path)
    assert dir_pcb == epro2_path

    tm_rep = run_thermal_mcad_audit(epro2_path)
    assert tm_rep.critical_count == 0 and tm_rep.warning_count == 0

    mcp_res = audit_thermal_and_mcad_json(str(epro2_path))
    assert mcp_res["ok"] is True and mcp_res["critical_count"] == 0 and mcp_res["warning_count"] == 0


@pytest.mark.skipif(not REAL_EPRO2.is_file(), reason="Local ProDoc .epro2 fixture not present")
def test_real_prodoc_epro2_zero_errors_and_zero_false_via_positives(tmp_path: Path) -> None:
    tmp_copy = tmp_path / REAL_EPRO2.name
    shutil.copy2(REAL_EPRO2, tmp_copy)

    doc = parse_epcb2(tmp_copy)
    assert len(doc.copper_layer_ids()) == 4
    assert len(doc.vias) == 68

    cad_issues = run_cad_dfm_and_analog_interface_audit(doc)
    via_issues = [i for i in cad_issues if "VIA" in i.code or "ANNULAR" in i.code]
    assert via_issues == []
    assert not any(i.severity == "CRITICAL" for i in cad_issues)

    mcp_res = audit_thermal_and_mcad_json(str(tmp_copy))
    assert mcp_res["ok"] is True
    assert mcp_res["critical_count"] == 0
    assert mcp_res["warning_count"] == 0
