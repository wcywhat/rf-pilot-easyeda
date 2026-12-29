"""Regression & acceptance tests for Track P3 upgrades:
- UPG-003: RF Bias-Tee / DC-Feed Branch Isolation (`rf_chain.py`, `rlc_audit.py`)
- UPG-004c: Copper-Layer `POLY` RF Trace Support (`rf_chain.py`, `analyzer.py`)
- UPG-011b: Above-SRF RF Decap (`RF_DECAP_EXCEEDS_SRF`) & Thermal-Spoke Inductance (`RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE`)
- UPG-012a: Reconciled `stitching_via_count` vs `stitching_coverage_pct` & Zero-Via THT guard (`analyzer.py`)
- UPG-009: `BOM_VALUE_MPN_MISMATCH`, `POTENTIOMETER_FLOATING_TERMINAL`, `REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD`,
           and strict `0.2%` E96 `cost_down` SI matching (`rlc_audit.py`, `cost_down.py`).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.cost_down import analyze_cost_down_basic_bom
from rf_pilot.engine.preflight import _match_pad_to_comp
from rf_pilot.engine.rf_chain import discover_rf_chains
from rf_pilot.engine.rlc_audit import audit_rf_net_rlc, run_rlc_parameter_audit
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
LAB2_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB2" / "LAB2.epru"
LAB3_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB3" / "LAB3.epru"
LAB4_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB4" / "LAB4.epru"
LAB5_EPRJ3_PCB = REPO_ROOT / "output" / "blind_study_labs" / "LAB5" / "LAB5" / "LAB5" / "pcb" / "PCB1.epcb2"
WATCH_EPRU = REPO_ROOT / "output" / "user_labs" / "watch_board" / "watch_board.epru"
CASES_DIR = REPO_ROOT / "cases"


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list[list[Any]]:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _write_pcb(path: Path, lines: list[str]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return path


# ---------------------------------------------------------------------------
# 1. UPG-003 — RF Bias-Tee / DC-Feed Branch Isolation
# ---------------------------------------------------------------------------


def test_upg003_synthetic_bias_tee_isolation_and_bypass_srf_risk(tmp_path: Path) -> None:
    """Verify bias-tee choke isolation, shunt ABCD modeling, zero C_byp false short, and HF-bypass/SRF risk."""
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_biastee", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": _rect_poly(0, 0, 1400, 900)}),
        # RF output connector -> C_BLK (100pF) -> RF_STAGE -> X1 (ERA-3SM+)
        _rec("COMPONENT", "j_rf", 10, {"layerId": 1, "x": 900, "y": 400, "angle": 0, "attrs": {"Designator": "RF1", "DeviceName": "SMA-KWE"}}),
        _rec("COMPONENT", "c_blk", 11, {"layerId": 1, "x": 700, "y": 400, "angle": 0, "attrs": {"Designator": "C2", "Value": "100pF", "Supplier Footprint": "0603"}}),
        _rec("COMPONENT", "x_amp", 12, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "X1", "DeviceName": "ERA-3SM+"}}),
        # Bias-Tee branch off RF_STAGE: L1 (47nH 0603) -> ANON_MID -> R1 (51.1R) -> ANON_DC -> C3 (100nF||GND) + H1 (2.54mm DC header)
        _rec("COMPONENT", "l_chk", 13, {"layerId": 1, "x": 550, "y": 500, "angle": 0, "attrs": {"Designator": "L1", "Value": "47nH", "Supplier Footprint": "0603", "Manufacturer Part": "LQW18AN47NG00D"}}),
        _rec("COMPONENT", "r_bias", 14, {"layerId": 1, "x": 550, "y": 600, "angle": 0, "attrs": {"Designator": "R1", "Value": "51.1Ω", "Supplier Footprint": "0603"}}),
        _rec("COMPONENT", "c_byp", 15, {"layerId": 1, "x": 550, "y": 700, "angle": 0, "attrs": {"Designator": "C3", "Value": "100nF", "Supplier Footprint": "0603"}}),
        _rec("COMPONENT", "h_dc", 16, {"layerId": 1, "x": 700, "y": 700, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "HDR-TH_2P-P2.54"}}),
        # Wiring via PAD_NET
        _rec("PAD_NET", '["PAD_NET","j_rf","5","p5"]', 20, {"padNet": "$1N7"}),
        _rec("PAD_NET", '["PAD_NET","j_rf","1","p1"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","1","p1"]', 22, {"padNet": "$1N4"}),
        _rec("PAD_NET", '["PAD_NET","c_blk","2","p2"]', 23, {"padNet": "$1N7"}),
        _rec("PAD_NET", '["PAD_NET","x_amp","3","p3"]', 24, {"padNet": "$1N4"}),
        _rec("PAD_NET", '["PAD_NET","x_amp","2","p2"]', 25, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","l_chk","1","p1"]', 26, {"padNet": "$1N11"}),
        _rec("PAD_NET", '["PAD_NET","l_chk","2","p2"]', 27, {"padNet": "$1N4"}),
        _rec("PAD_NET", '["PAD_NET","r_bias","1","p1"]', 28, {"padNet": "$1N11"}),
        _rec("PAD_NET", '["PAD_NET","r_bias","2","p2"]', 29, {"padNet": "$1N5"}),
        _rec("PAD_NET", '["PAD_NET","c_byp","1","p1"]', 30, {"padNet": "$1N5"}),
        _rec("PAD_NET", '["PAD_NET","c_byp","2","p2"]', 31, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","h_dc","1","p1"]', 32, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","h_dc","2","p2"]', 33, {"padNet": "$1N5"}),
        # Traces
        _rec("LINE", "tr_1n4", 40, {"netName": "$1N4", "layerId": 1, "startX": 400, "startY": 400, "endX": 700, "endY": 400, "width": 32.0}),
        _rec("LINE", "tr_1n7", 41, {"netName": "$1N7", "layerId": 1, "startX": 700, "startY": 400, "endX": 900, "endY": 400, "width": 32.0}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "biastee.epcb2", lines))

    # 1) discover_rf_chains MUST classify L1 as bias_feed_passive and HALT BFS before $1N11/$1N5
    chains = discover_rf_chains(doc)["chains"]
    assert len(chains) == 1
    ch = chains[0]
    net_names = [n["net_name"] for n in ch["nets"]]
    assert net_names == ["$1N7", "$1N4"]
    assert "$1N11" not in net_names and "$1N5" not in net_names
    assert [c["designator"] for c in ch["bias_feed_components"]] == ["L1"]
    assert ch["bias_feed_components"][0]["role"] == "bias_feed_passive"

    # 2) Single-net audit_rf_net_rlc({"$1N4"}) treats L1 as SHUNT (not series!) -> no fake -17 dB mismatch
    rf_single, abcd_single = audit_rf_net_rlc(doc, {"$1N4"}, freq_ghz=2.45)
    codes_single = {f.code for f in rf_single}
    assert "RF_SHUNT_CAP_SHORTS_SIGNAL" not in codes_single
    assert "RF_MATCHING_ABCD_SEVERE_MISMATCH" not in codes_single
    assert "RF_BIAS_TEE_BYPASS_OR_SRF_RISK" in codes_single
    l1_el = next(e for e in abcd_single["elements"] if e["designator"] == "L1")
    assert l1_el["topology"] == "shunt"
    assert abcd_single["s21_50r_db"] > -5.0

    # 3) Even when DC bias nets are passed explicitly, C3 (100nF) is NEVER flagged as RF_SHUNT_CAP_SHORTS_SIGNAL
    rf_all, _ = audit_rf_net_rlc(doc, {"$1N7", "$1N4", "$1N11", "$1N5"}, freq_ghz=2.45)
    assert not any(f.code == "RF_SHUNT_CAP_SHORTS_SIGNAL" for f in rf_all)
    assert not any(f.code == "RF_MATCHING_ABCD_SEVERE_MISMATCH" for f in rf_all)

    # 4) Clean bias-tee (18 nH 0402 with high SRF + 100 pF HF bypass on $1N11) emits 0 RF_BIAS_TEE_BYPASS_OR_SRF_RISK
    clean_lines = [
        ln if '"l_chk"' not in ln else _rec("COMPONENT", "l_chk", 13, {"layerId": 1, "x": 550, "y": 500, "angle": 0, "attrs": {"Designator": "L1", "Value": "18nH", "Supplier Footprint": "0402"}})
        for ln in lines
    ] + [
        _rec("COMPONENT", "c_hf", 50, {"layerId": 1, "x": 520, "y": 550, "angle": 0, "attrs": {"Designator": "C4", "Value": "100pF", "Supplier Footprint": "0402"}}),
        _rec("PAD_NET", '["PAD_NET","c_hf","1","p1"]', 51, {"padNet": "$1N11"}),
        _rec("PAD_NET", '["PAD_NET","c_hf","2","p2"]', 52, {"padNet": "GND"}),
    ]
    doc_clean = parse_epcb2(_write_pcb(tmp_path / "pcb" / "biastee_clean.epcb2", clean_lines))
    rf_clean, _ = audit_rf_net_rlc(doc_clean, {"$1N4"}, freq_ghz=2.45)
    assert not any(f.code == "RF_BIAS_TEE_BYPASS_OR_SRF_RISK" for f in rf_clean)


@pytest.mark.skipif(not LAB3_EPRU.is_file(), reason="Local LAB3.epru fixture not present")
def test_upg003_lab3_real_board_zero_false_shunt_and_abcd_mismatch() -> None:
    doc = parse_epcb2(LAB3_EPRU)
    chains = discover_rf_chains(doc)["chains"]
    all_chain_nets = {n["net_name"] for ch in chains for n in ch["nets"]}
    assert "$1N11" not in all_chain_nets
    assert "$1N5" not in all_chain_nets
    assert any(
        any(b["designator"] == "L1" and b["role"] == "bias_feed_passive" for b in ch["bias_feed_components"])
        for ch in chains
    )

    # Single-net & multi-net audit_rf_net_rlc AND full run_rlc_parameter_audit
    rf_4, abcd_4 = audit_rf_net_rlc(doc, {"$1N4"}, freq_ghz=2.45)
    rf_all, _ = audit_rf_net_rlc(doc, {"$1N7", "$1N4", "$1N11", "$1N5"}, freq_ghz=2.45)
    rlc_all = run_rlc_parameter_audit(doc, _match_pad_to_comp(doc))

    for flist in (rf_4, rf_all, rlc_all):
        assert not any(f.code == "RF_SHUNT_CAP_SHORTS_SIGNAL" for f in flist)
        assert not any(f.code == "RF_MATCHING_ABCD_SEVERE_MISMATCH" for f in flist)
        assert any(f.code == "RF_BIAS_TEE_BYPASS_OR_SRF_RISK" and f.severity == "WARNING" for f in flist)
    assert abcd_4["s21_50r_db"] > -5.0


# ---------------------------------------------------------------------------
# 2. UPG-004c — Copper-Layer `POLY` RF Trace Support
# ---------------------------------------------------------------------------


def test_upg004c_synthetic_copper_poly_rf_trace_analysis(tmp_path: Path) -> None:
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_pad", "client": "t"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": 0, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_poly", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": _rect_poly(0, 0, 1000, 800)}),
        _rec("COMPONENT", "j1", 10, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "RF1", "Footprint": "fp_pad", "DeviceName": "SMA-KWE"}}),
        _rec("COMPONENT", "c1", 11, {"layerId": 1, "x": 520, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Footprint": "fp_pad", "Value": "100pF"}}),
        _rec("PAD_NET", '["PAD_NET","j1","1","p1"]', 12, {"padNet": "RF_POLY"}),
        _rec("PAD_NET", '["PAD_NET","c1","1","p1"]', 13, {"padNet": "RF_POLY"}),
        # Copper-layer POLY stopping 20 mil short of C1.1 center (500 vs 520), ZERO LINE/ARC primitives!
        _rec("POLY", "poly_rf1", 20, {"netName": "RF_POLY", "layerId": 1, "width": 32.0, "path": [200.0, 400.0, "L", 500.0, 400.0], "polyType": "NORMAL"}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "poly_rf.epcb2", lines))

    ch = discover_rf_chains(doc)["chains"][0]
    assert ch["nets"][0]["line_count"] == 1
    assert ch["nets"][0]["total_length_mil"] == pytest.approx(300.0, abs=0.5)
    assert ch["nets"][0]["avg_width_mil"] == pytest.approx(32.0, abs=0.1)

    rep = analyze_rf_pcb(doc, net_name="RF_POLY", freq_ghz=2.45)
    assert rep.total_rf_length_mil == pytest.approx(300.0, abs=0.5)
    poly_defs = [d for d in rep.defects if d.code == "NON_STANDARD_COPPER_POLY_TRACK"]
    assert len(poly_defs) == 1
    assert poly_defs[0].severity == "WARNING"
    assert poly_defs[0].metrics["off_center_pad_landings"]
    assert poly_defs[0].metrics["off_center_pad_landings"][0]["center_offset_mil"] == pytest.approx(20.0, abs=0.2)


@pytest.mark.skipif(not LAB3_EPRU.is_file(), reason="Local LAB3.epru fixture not present")
def test_upg004c_lab3_real_board_1n8_copper_poly() -> None:
    doc = parse_epcb2(LAB3_EPRU)
    rep = analyze_rf_pcb(doc, net_name="$1N8", freq_ghz=2.45)
    assert rep.total_rf_length_mil == pytest.approx(167.51, abs=0.5)
    poly_defs = [d for d in rep.defects if d.code == "NON_STANDARD_COPPER_POLY_TRACK"]
    assert len(poly_defs) == 1
    assert poly_defs[0].severity == "WARNING"
    assert any(
        it["center_offset_mil"] == pytest.approx(20.53, abs=0.3)
        for it in poly_defs[0].metrics.get("off_center_pad_landings") or []
    )


# ---------------------------------------------------------------------------
# 3. UPG-012a — Reconciled `stitching_via_count` vs `stitching_coverage_pct`
# ---------------------------------------------------------------------------


def test_upg012a_synthetic_stitching_via_reconciliation_and_zero_via_tht(tmp_path: Path) -> None:
    # A) 4 NORMAL GND vias flanking both sides of RF trace -> count=4, suture=0, coverage=100%
    base_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_stitch", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": _rect_poly(0, 0, 1200, 800)}),
        _rec("LINE", "rf1", 10, {"netName": "RF_SIG", "layerId": 1, "startX": 200, "startY": 400, "endX": 600, "endY": 400, "width": 30.0}),
    ]
    with_flank = base_lines + [
        _rec("VIA", "v1", 20, {"netName": "GND", "centerX": 280, "centerY": 455, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "v2", 21, {"netName": "GND", "centerX": 520, "centerY": 455, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "v3", 22, {"netName": "GND", "centerX": 280, "centerY": 345, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "v4", 23, {"netName": "GND", "centerX": 520, "centerY": 345, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
    ]
    rep_flank = analyze_rf_pcb(parse_epcb2(_write_pcb(tmp_path / "pcb" / "flank.epcb2", with_flank)), "RF_SIG", freq_ghz=2.45)
    assert rep_flank.stitching_via_count == 4
    assert rep_flank.suture_via_count == 0
    assert rep_flank.stitching_coverage_pct == 100.0

    # B) Foreign trace obstructing vias -> corridor count = 0 AND coverage = 0.0% (never 0 count with >0% coverage!)
    obstructed = base_lines + [
        _rec("LINE", "blk_top", 15, {"netName": "5V", "layerId": 1, "startX": 150, "startY": 430, "endX": 650, "endY": 430, "width": 10.0}),
        _rec("LINE", "blk_bot", 16, {"netName": "5V", "layerId": 1, "startX": 150, "startY": 370, "endX": 650, "endY": 370, "width": 10.0}),
        _rec("VIA", "v1", 20, {"netName": "GND", "centerX": 300, "centerY": 460, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "v2", 21, {"netName": "GND", "centerX": 300, "centerY": 340, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
    ]
    rep_obs = analyze_rf_pcb(parse_epcb2(_write_pcb(tmp_path / "pcb" / "obs.epcb2", obstructed)), "RF_SIG", freq_ghz=2.45)
    assert rep_obs.stitching_via_count == 0
    assert rep_obs.stitching_coverage_pct == 0.0

    # C) 0 GND vias on board + distant THT GND pin + SMD RF component GND pad -> no fake stitching via, exact "全板无 GND 过孔"
    zero_via_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_2p", "client": "t"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -20, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 20, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_th", "client": "t"}),
        _rec("PAD", "t1", 2, {"num": "1", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 70, "height": 70}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_novia", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LINE", "rf1", 10, {"netName": "RF_SIG", "layerId": 1, "startX": 200, "startY": 400, "endX": 600, "endY": 400, "width": 30.0}),
        _rec("COMPONENT", "c_sh", 11, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "X1", "Footprint": "fp_2p"}}),
        _rec("PAD_NET", '["PAD_NET","c_sh","1","p1"]', 12, {"padNet": "RF_SIG"}),
        _rec("PAD_NET", '["PAD_NET","c_sh","2","p2"]', 13, {"padNet": "GND"}),
        _rec("COMPONENT", "h_th", 14, {"layerId": 1, "x": 650, "y": 400, "angle": 0, "attrs": {"Designator": "H1", "Footprint": "fp_th"}}),
        _rec("PAD_NET", '["PAD_NET","h_th","1","t1"]', 15, {"padNet": "GND"}),
    ]
    rep_zv = analyze_rf_pcb(parse_epcb2(_write_pcb(tmp_path / "pcb" / "novia.epcb2", zero_via_lines)), "RF_SIG", freq_ghz=2.45)
    assert rep_zv.stitching_via_count == 0
    assert rep_zv.stitching_coverage_pct == 0.0
    ind_def = next(d for d in rep_zv.defects if d.code == "HIGH_GND_RETURN_INDUCTANCE")
    assert "全板无 GND 过孔" in ind_def.message
    assert ind_def.metrics["nearest_gnd_via_mil"] is None
    assert ind_def.metrics["board_gnd_via_count"] == 0


@pytest.mark.skipif(not (LAB4_EPRU.is_file() and LAB5_EPRJ3_PCB.is_file()), reason="Local LAB4/LAB5 fixtures not present")
def test_upg012a_lab4_and_lab5_real_boards_consistent_stitching() -> None:
    rep4 = analyze_rf_pcb(parse_epcb2(LAB4_EPRU), net_name="OUT", freq_ghz=2.45)
    # Never stitching_via_count==0 with >0% coverage, and flags LOW_VIA_STITCHING due to 5 floating net="" vias
    assert not (rep4.stitching_via_count == 0 and rep4.stitching_coverage_pct > 0.0)
    assert rep4.stitching_coverage_pct < 90.0
    assert any(d.code == "LOW_VIA_STITCHING" for d in rep4.defects)

    doc5 = parse_epcb2(LAB5_EPRJ3_PCB)
    rep5_rf = analyze_rf_pcb(doc5, net_name="RF", freq_ghz=2.45)
    rep5_lo = analyze_rf_pcb(doc5, net_name="LO", freq_ghz=2.45)
    rep5_if = analyze_rf_pcb(doc5, net_name="IF", freq_ghz=1.0)
    assert rep5_rf.stitching_via_count >= 4 and rep5_rf.stitching_coverage_pct == 100.0
    assert rep5_lo.stitching_via_count >= 5 and rep5_lo.stitching_coverage_pct == 100.0
    assert rep5_if.stitching_coverage_pct < 90.0
    assert any(d.code == "LOW_VIA_STITCHING" for d in rep5_if.defects)


# ---------------------------------------------------------------------------
# 4. UPG-011b — Above-SRF RF Decap & RF Thermal-Spoke Inductance
# ---------------------------------------------------------------------------


def test_upg011b_synthetic_rf_decap_srf_and_thermal_spoke_checks(tmp_path: Path) -> None:
    copper_div_rule = {
        "ruleState": "DEFAULT",
        "ruleContext": {
            "unit": "mm",
            "sglPad": {"isOpen": True, "content": [{"layerId": 1, "connType": "DIVERGENCE", "spoSpac": 10, "spoWidth": 10, "spoAng": 90}]},
            "mulPad": {"isOpen": True, "content": [{"layerId": 1, "connType": "DIVERGENCE", "spoSpac": 10, "spoWidth": 10, "spoAng": 90}]},
        },
    }
    base_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_vco", "client": "t"}),
        _rec("PAD", "vp1", 2, {"num": "3", "centerX": -40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 30}}),
        _rec("PAD", "vp2", 3, {"num": "5", "centerX": -40, "centerY": 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 30}}),
        _rec("PAD", "vp3", 4, {"num": "7", "centerX": 40, "centerY": 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 30}}),
        _rec("PAD", "vp4", 5, {"num": "8", "centerX": 40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 30}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_c", "client": "t"}),
        _rec("PAD", "cp1", 2, {"num": "1", "centerX": -25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "cp2", 3, {"num": "2", "centerX": 25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_vco", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_l1", 3, {"netName": "GND", "layerId": 1, "path": _rect_poly(0, 0, 1200, 800)}),
        _rec("POUR", "gnd_l2", 4, {"netName": "GND", "layerId": 2, "path": _rect_poly(0, 0, 1200, 800)}),
        _rec("RULE", '["RULE","COPPER","copperRegion"]', 5, copper_div_rule),
        _rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","GND"]]', 6, {"ruleOrder": 4, "ruleKeyValue": {"COPPER": "copperRegion"}}),
        _rec("COMPONENT", "u_vco", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "Footprint": "fp_vco", "DeviceName": "MAX2750AUA+", "LCSC Part Name": "2.4GHz 单片压控振荡器"}}),
        _rec("PAD_NET", '["PAD_NET","u_vco","3","vp1"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_vco","5","vp2"]', 12, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","u_vco","7","vp3"]', 13, {"padNet": "OUT"}),
        _rec("PAD_NET", '["PAD_NET","u_vco","8","vp4"]', 14, {"padNet": "GND"}),
        # Only 0603 220pF cap on 5V rail -> above SRF at 2.45 GHz!
        _rec("COMPONENT", "c_big", 20, {"layerId": 1, "x": 200, "y": 500, "angle": 0, "attrs": {"Designator": "C2", "Footprint": "fp_c", "Value": "220pF", "Supplier Footprint": "0603"}}),
        _rec("PAD_NET", '["PAD_NET","c_big","1","cp1"]', 21, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c_big","2","cp2"]', 22, {"padNet": "GND"}),
        _rec("LINE", "rf_out", 30, {"netName": "OUT", "layerId": 1, "startX": 340, "startY": 440, "endX": 700, "endY": 440, "width": 30.0}),
    ]
    doc_bad = parse_epcb2(_write_pcb(tmp_path / "pcb" / "vco_bad.epcb2", base_lines))
    rlc_bad = run_rlc_parameter_audit(doc_bad, _match_pad_to_comp(doc_bad))
    srf_f = [f for f in rlc_bad if f.code == "RF_DECAP_EXCEEDS_SRF"]
    assert len(srf_f) == 1 and srf_f[0].severity == "WARNING" and "U1" in srf_f[0].designators

    diag_bad = analyze_rf_pcb(doc_bad, "OUT", freq_ghz=2.45)
    spoke_f = [d for d in diag_bad.defects if d.code == "RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE"]
    assert len(spoke_f) == 1 and spoke_f[0].severity == "WARNING" and spoke_f[0].metrics["component"] == "U1"

    # Below 1 GHz -> thermal-spoke warning does not trigger
    diag_lowf = analyze_rf_pcb(doc_bad, "OUT", freq_ghz=0.5)
    assert not any(d.code == "RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE" for d in diag_lowf.defects)

    # Fix both: add parallel 0402 15pF bypass cap + adjacent GND vias within 25 mil of U1 GND pads
    fixed_lines = base_lines + [
        _rec("COMPONENT", "c_hf", 40, {"layerId": 1, "x": 240, "y": 460, "angle": 0, "attrs": {"Designator": "C9", "Footprint": "fp_c", "Value": "15pF", "Supplier Footprint": "0402"}}),
        _rec("PAD_NET", '["PAD_NET","c_hf","1","cp1"]', 41, {"padNet": "5V"}),
        _rec("PAD_NET", '["PAD_NET","c_hf","2","cp2"]', 42, {"padNet": "GND"}),
        _rec("VIA", "vg1", 43, {"netName": "GND", "centerX": 260, "centerY": 340, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "vg2", 44, {"netName": "GND", "centerX": 340, "centerY": 340, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
    ]
    doc_fixed = parse_epcb2(_write_pcb(tmp_path / "pcb" / "vco_fixed.epcb2", fixed_lines))
    assert not any(f.code == "RF_DECAP_EXCEEDS_SRF" for f in run_rlc_parameter_audit(doc_fixed, _match_pad_to_comp(doc_fixed)))
    assert not any(d.code == "RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE" for d in analyze_rf_pcb(doc_fixed, "OUT", freq_ghz=2.45).defects)


@pytest.mark.skipif(not (LAB4_EPRU.is_file() and LAB5_EPRJ3_PCB.is_file()), reason="Local LAB4/LAB5 fixtures not present")
def test_upg011b_lab4_lab5_real_boards_and_cases_zero_false_criticals() -> None:
    doc4 = parse_epcb2(LAB4_EPRU)
    rlc4 = run_rlc_parameter_audit(doc4, _match_pad_to_comp(doc4))
    assert any(f.code == "RF_DECAP_EXCEEDS_SRF" and f.severity == "WARNING" and "U1" in f.designators for f in rlc4)

    diag4 = analyze_rf_pcb(doc4, "OUT", freq_ghz=2.45)
    spoke4 = {d.metrics.get("component") for d in diag4.defects if d.code == "RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE"}
    assert "U1" in spoke4 and "U3" in spoke4

    doc5 = parse_epcb2(LAB5_EPRJ3_PCB)
    diag5 = analyze_rf_pcb(doc5, "RF", freq_ghz=2.45)
    spoke5 = {d.metrics.get("component") for d in diag5.defects if d.code == "RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE"}
    assert "U1" in spoke5

    # Zero false CRITICALs / false RF_DECAP_EXCEEDS_SRF on cases/ and watch_board
    for cdir in ("esp32_2g4_4layer", "lora_subg_split_gnd", "usb_hs_diff_4layer", "crowded_rf_self_heal_4layer"):
        c_doc = parse_epcb2(find_epcb2_files(CASES_DIR / cdir)[0])
        c_rlc = run_rlc_parameter_audit(c_doc, _match_pad_to_comp(c_doc))
        assert not any(f.severity == "CRITICAL" for f in c_rlc), f"Unexpected CRITICAL on {cdir}: {c_rlc}"
        assert not any(f.code == "RF_DECAP_EXCEEDS_SRF" for f in c_rlc)
    if WATCH_EPRU.is_file():
        w_doc = parse_epcb2(WATCH_EPRU)
        w_rlc = run_rlc_parameter_audit(w_doc, _match_pad_to_comp(w_doc))
        assert not any(f.severity == "CRITICAL" for f in w_rlc)
        assert not any(f.code == "RF_DECAP_EXCEEDS_SRF" for f in w_rlc)


# ---------------------------------------------------------------------------
# 5. UPG-009 — BOM Mismatch, Floating Pot, Regulator Trimmer OV & 0.2% Cost-Down
# ---------------------------------------------------------------------------


def test_upg009_synthetic_bom_mismatch_floating_pot_trimmer_ov_and_strict_cost_down(tmp_path: Path) -> None:
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_lm317", "client": "t"}),
        _rec("ATTR", "a1", 1, {"parentId": "sp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "sp1", "key": "Pin Name", "value": "ADJ"}),
        _rec("ATTR", "a3", 3, {"parentId": "sp2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a4", 4, {"parentId": "sp2", "key": "Pin Name", "value": "VIN"}),
        _rec("ATTR", "a5", 5, {"parentId": "sp3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "a6", 6, {"parentId": "sp3", "key": "Pin Name", "value": "VOUT"}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_0603", "client": "t"}),
        _rec("PAD", "r1", 2, {"num": "1", "centerX": -25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "r2", 3, {"num": "2", "centerX": 25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_pot3", "client": "t"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "p3", 4, {"num": "3", "centerX": 100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": "dev_lm317", "client": "t"}),
        _rec("META", "META", 1, {"title": "LM317MDT-TR", "tags": ["线性稳压器"], "attributes": {"Symbol": "sym_lm317"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_upg009", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        # 1) LM317 (U2) with R1=220R and R2=5k trimmer (tied wiper+end -> NOT floating, BUT Vout_max=29.66V > 5.5V!)
        _rec("COMPONENT", "u_reg", 10, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "U2", "Device": "dev_lm317", "DeviceName": "LM317MDT-TR"}}),
        _rec("PAD_NET", '["PAD_NET","u_reg","1","p1"]', 11, {"padNet": "ADJ_NODE"}),
        _rec("PAD_NET", '["PAD_NET","u_reg","2","p2"]', 12, {"padNet": "12VIN"}),
        _rec("PAD_NET", '["PAD_NET","u_reg","3","p3"]', 13, {"padNet": "5VOUT"}),
        _rec("COMPONENT", "u_dac", 14, {"layerId": 1, "x": 500, "y": 400, "angle": 0, "attrs": {"Designator": "P1", "DeviceName": "MCP4921-E/SN"}}),
        _rec("PAD_NET", '["PAD_NET","u_dac","1","p1"]', 15, {"padNet": "5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","u_dac","7","p7"]', 16, {"padNet": "GND"}),
        _rec("COMPONENT", "r_top", 17, {"layerId": 1, "x": 250, "y": 350, "angle": 0, "attrs": {"Designator": "R1", "Footprint": "fp_0603", "Supplier Footprint": "0603", "Value": "220Ω", "Supplier Part": "C22962"}}),
        _rec("PAD_NET", '["PAD_NET","r_top","1","r1"]', 18, {"padNet": "5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","r_top","2","r2"]', 19, {"padNet": "ADJ_NODE"}),
        _rec("COMPONENT", "r_pot_reg", 20, {"layerId": 1, "x": 250, "y": 300, "angle": 0, "attrs": {"Designator": "R2", "Footprint": "fp_pot3", "DeviceName": "JT3296X-1-502LF", "Manufacturer Part": "JT3296X-1-502LF"}}),
        _rec("PAD_NET", '["PAD_NET","r_pot_reg","1","p1"]', 21, {"padNet": "ADJ_NODE"}),
        _rec("PAD_NET", '["PAD_NET","r_pot_reg","2","p2"]', 22, {"padNet": "ADJ_NODE"}),
        _rec("PAD_NET", '["PAD_NET","r_pot_reg","3","p3"]', 23, {"padNet": "GND"}),
        # 2) Potentiometer R3 with Value="20kΩ" vs LCSC/DeviceName 3296W-1-103 (10kΩ) AND floating pin #3!
        _rec("COMPONENT", "r_pot_bad", 30, {"layerId": 1, "x": 450, "y": 200, "angle": 0, "attrs": {
            "Designator": "R3", "Footprint": "fp_pot3", "Value": "20kΩ",
            "Manufacturer Part": "3296W-1-203", "DeviceName": "3296W-1-103_C48997937",
            "LCSC Part Name": "10kΩ 500mW ±10%", "Supplier Part": "C48997937",
        }}),
        _rec("PAD_NET", '["PAD_NET","r_pot_bad","1","p1"]', 31, {"padNet": "SIG_A"}),
        _rec("PAD_NET", '["PAD_NET","r_pot_bad","2","p2"]', 32, {"padNet": "SIG_B"}),
        # 3) Fixed resistor R9 with Value="10kΩ" but catalog Supplier Part C22962 (= 220Ω!)
        _rec("COMPONENT", "r_cat_bad", 35, {"layerId": 1, "x": 600, "y": 200, "angle": 0, "attrs": {
            "Designator": "R9", "Footprint": "fp_0603", "Supplier Footprint": "0603",
            "Value": "10kΩ", "Supplier Part": "C22962",
        }}),
        _rec("PAD_NET", '["PAD_NET","r_cat_bad","1","r1"]', 36, {"padNet": "SIG_B"}),
        _rec("PAD_NET", '["PAD_NET","r_cat_bad","2","r2"]', 37, {"padNet": "GND"}),
        # 4) E96 resistor R12 (102K) vs exact E24 resistor R14 (100K) for strict 0.2% cost_down check
        _rec("COMPONENT", "r_e96", 40, {"layerId": 1, "x": 750, "y": 200, "angle": 0, "attrs": {
            "Designator": "R12", "Footprint": "fp_0603", "Supplier Footprint": "0603", "Value": "102K",
        }}),
        _rec("PAD_NET", '["PAD_NET","r_e96","1","r1"]', 41, {"padNet": "SIG_A"}),
        _rec("PAD_NET", '["PAD_NET","r_e96","2","r2"]', 42, {"padNet": "GND"}),
        _rec("COMPONENT", "r_e24", 45, {"layerId": 1, "x": 850, "y": 200, "angle": 0, "attrs": {
            "Designator": "R14", "Footprint": "fp_0603", "Supplier Footprint": "0603", "Value": "100K",
        }}),
        _rec("PAD_NET", '["PAD_NET","r_e24","1","r1"]', 46, {"padNet": "SIG_A"}),
        _rec("PAD_NET", '["PAD_NET","r_e24","2","r2"]', 47, {"padNet": "GND"}),
        # 5) Clean matching capacitor (Value="100nF", LCSC Part Name="0.1uF ±10% 50V") -> 0 mismatch!
        _rec("COMPONENT", "c_ok", 50, {"layerId": 1, "x": 950, "y": 200, "angle": 0, "attrs": {
            "Designator": "C1", "Footprint": "fp_0603", "Supplier Footprint": "0603",
            "Value": "100nF", "LCSC Part Name": "0.1uF ±10% 50V", "Supplier Part": "C14663",
        }}),
        _rec("PAD_NET", '["PAD_NET","c_ok","1","r1"]', 51, {"padNet": "5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","c_ok","2","r2"]', 52, {"padNet": "GND"}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "upg009.epcb2", lines))
    rlc = run_rlc_parameter_audit(doc, _match_pad_to_comp(doc))

    # BOM_VALUE_MPN_MISMATCH catches R3 (20k vs 10k) and R9 (10k vs C22962=220R), NOT C1 (100nF==0.1uF) or R1
    mm = {f.designators[0]: f for f in rlc if f.code == "BOM_VALUE_MPN_MISMATCH"}
    assert "R3" in mm and mm["R3"].severity == "CRITICAL" and mm["R3"].metrics["divergence_pct"] == pytest.approx(50.0)
    assert "R9" in mm and mm["R9"].severity == "CRITICAL"
    assert "C1" not in mm and "R1" not in mm

    # POTENTIOMETER_FLOATING_TERMINAL catches R3 (pin 3 floating), NOT R2 (pins 1 & 2 tied)
    fl = {f.designators[0]: f for f in rlc if f.code == "POTENTIOMETER_FLOATING_TERMINAL"}
    assert "R3" in fl and fl["R3"].severity == "WARNING" and fl["R3"].metrics["floating_pin"] == "3"
    assert "R2" not in fl

    # REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD catches U2 + R2 (29.66V on 5VOUT!)
    ov = [f for f in rlc if f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD"]
    assert len(ov) == 1
    assert ov[0].severity == "CRITICAL"
    assert ov[0].metrics["vout_max_v"] == pytest.approx(29.66, abs=0.05)
    assert "U2" in ov[0].designators and "R2" in ov[0].designators

    # Strict 0.2% cost_down: R12 (102K) MUST NOT auto-swap to 100K C25803; R14 (100K) MUST auto-swap!
    cd = analyze_cost_down_basic_bom(doc)
    by_des = {e.designator: e for e in cd.entries}
    assert by_des["R12"].action == "manual_review_rf_precision"
    assert by_des["R12"].recommended_candidate is not None
    assert by_des["R12"].recommended_candidate["lcsc_id"] == "C25803"
    assert by_des["R14"].action == "auto_swap_basic"
    assert by_des["R14"].recommended_candidate is not None
    assert by_des["R14"].recommended_candidate["lcsc_id"] == "C25803"

    # Clamped LM317 (R_top=220R, fixed R_bot=620R + 100R pot -> Vout_max = 1.25*(1+720/220) = 5.34V <= 5.5V) -> 0 hazard!
    clamped_lines = [
        ln for ln in lines
        if '"r_pot_reg"' not in ln and '"r_pot_reg","' not in ln
    ] + [
        _rec("COMPONENT", "r_clamp", 60, {"layerId": 1, "x": 250, "y": 280, "angle": 0, "attrs": {"Designator": "R20", "Footprint": "fp_0603", "Value": "620Ω"}}),
        _rec("PAD_NET", '["PAD_NET","r_clamp","1","r1"]', 61, {"padNet": "ADJ_NODE"}),
        _rec("PAD_NET", '["PAD_NET","r_clamp","2","r2"]', 62, {"padNet": "CLAMP_MID"}),
        _rec("COMPONENT", "r_pot_fine", 63, {"layerId": 1, "x": 250, "y": 240, "angle": 0, "attrs": {"Designator": "R21", "Footprint": "fp_pot3", "DeviceName": "3296W-1-101"}}),
        _rec("PAD_NET", '["PAD_NET","r_pot_fine","1","p1"]', 64, {"padNet": "CLAMP_MID"}),
        _rec("PAD_NET", '["PAD_NET","r_pot_fine","2","p2"]', 65, {"padNet": "CLAMP_MID"}),
        _rec("PAD_NET", '["PAD_NET","r_pot_fine","3","p3"]', 66, {"padNet": "GND"}),
    ]
    doc_clamped = parse_epcb2(_write_pcb(tmp_path / "pcb" / "clamped.epcb2", clamped_lines))
    assert not any(
        f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD"
        for f in run_rlc_parameter_audit(doc_clamped, _match_pad_to_comp(doc_clamped))
    )


@pytest.mark.skipif(not (LAB1_EPRU.is_file() and LAB2_EPRU.is_file()), reason="Local Lab1/LAB2 fixtures not present")
def test_upg009_lab1_and_lab2_real_boards() -> None:
    doc1 = parse_epcb2(LAB1_EPRU)
    rlc1 = run_rlc_parameter_audit(doc1, _match_pad_to_comp(doc1))
    ov1 = [f for f in rlc1 if f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD"]
    assert len(ov1) == 1
    assert ov1[0].severity == "CRITICAL"
    assert ov1[0].metrics["vout_max_v"] == pytest.approx(29.66, abs=0.05)
    assert "U2" in ov1[0].designators and "R2" in ov1[0].designators
    assert not any(f.code == "POTENTIOMETER_FLOATING_TERMINAL" for f in rlc1)

    doc2 = parse_epcb2(LAB2_EPRU)
    rlc2 = run_rlc_parameter_audit(doc2, _match_pad_to_comp(doc2))
    mm2 = [f for f in rlc2 if f.code == "BOM_VALUE_MPN_MISMATCH" and "R3" in f.designators]
    assert len(mm2) == 1 and mm2[0].severity == "CRITICAL"
    assert mm2[0].metrics["divergence_pct"] == pytest.approx(50.0)
    fl2 = [f for f in rlc2 if f.code == "POTENTIOMETER_FLOATING_TERMINAL" and "R3" in f.designators]
    assert len(fl2) == 1 and fl2[0].severity == "WARNING" and fl2[0].metrics["floating_pin"] == "3"

    cd2 = analyze_cost_down_basic_bom(doc2)
    by_des2 = {e.designator: e for e in cd2.entries}
    assert by_des2["R12"].action == "manual_review_rf_precision"
    assert by_des2["R12"].action != "auto_swap_basic"


def test_upg009_uniroyal_jklm_multipliers_and_tolerance_prefix_zero_fp(tmp_path: Path) -> None:
    """Ensure Uni-Royal J/K/L/M decimal resistor MPNs and '±0.05pF 1.5pF' tolerance prefixes produce zero false BOM mismatches."""
    from rf_pilot.engine.rlc_audit import _decode_resistor_mpn_ohm, _parse_single_text_si

    # Uni-Royal sub-ohm / decimal codes (J=x0.1, K=x0.01, L=x0.001, M=x0.0001)
    assert _decode_resistor_mpn_ohm("0402WGF499JTCE") == pytest.approx(49.9)
    assert _decode_resistor_mpn_ohm("0402WGF220JTCE") == pytest.approx(22.0)
    assert _decode_resistor_mpn_ohm("0201WMF220KTEE") == pytest.approx(2.2)
    assert _decode_resistor_mpn_ohm("0603WAF200KT5E") == pytest.approx(2.0)
    assert _decode_resistor_mpn_ohm("0603WAF100KT5E") == pytest.approx(1.0)
    assert _decode_resistor_mpn_ohm("0603WAF470KT5E") == pytest.approx(4.7)
    assert _decode_resistor_mpn_ohm("0805W8F100LT5E") == pytest.approx(0.1)
    assert _decode_resistor_mpn_ohm("0402WGF4701TCE") == pytest.approx(4700.0)
    assert _decode_resistor_mpn_ohm("0402WGJ0103TCE") == pytest.approx(10000.0)

    # Tolerance prefix stripping on LCSC Part Name strings
    assert _parse_single_text_si("capacitor", "±0.05pF 1.5pF 50V") == pytest.approx(1.5e-12)
    assert _parse_single_text_si("capacitor", "±0.1pF 1pF 50V") == pytest.approx(1.0e-12)
    assert _parse_single_text_si("capacitor", "+/-0.25pF 2.2pF 50V C0G") == pytest.approx(2.2e-12)
    assert _parse_single_text_si("resistor", "±10mΩ 100mΩ 1%") == pytest.approx(0.1)
    assert _parse_single_text_si("inductor", "±0.3nH 4.7nH") == pytest.approx(4.7e-9)

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_0402", "client": "t"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -20, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 20, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_uni_tol", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "r499", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {
            "Designator": "R12", "Footprint": "fp_0402", "Value": "49.9Ω",
            "Manufacturer Part": "0402WGF499JTCE", "LCSC Part Name": "49.9Ω ±1% 62.5mW", "Supplier Part": "C25120",
        }}),
        _rec("PAD_NET", '["PAD_NET","r499","1","p1"]', 11, {"padNet": "SIG1"}),
        _rec("PAD_NET", '["PAD_NET","r499","2","p2"]', 12, {"padNet": "GND"}),
        _rec("COMPONENT", "r2r2", 13, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {
            "Designator": "R1", "Footprint": "fp_0402", "Value": "2R2",
            "Manufacturer Part": "0201WMF220KTEE", "Supplier Part": "C473517",
        }}),
        _rec("PAD_NET", '["PAD_NET","r2r2","1","p1"]', 14, {"padNet": "SIG2"}),
        _rec("PAD_NET", '["PAD_NET","r2r2","2","p2"]', 15, {"padNet": "GND"}),
        _rec("COMPONENT", "c1p5", 16, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {
            "Designator": "C4", "Footprint": "fp_0402", "Value": "1.5pF",
            "Manufacturer Part": "GRM0335C1H1R5WA01D", "LCSC Part Name": "±0.05pF 1.5pF 50V", "Supplier Part": "C88913",
        }}),
        _rec("PAD_NET", '["PAD_NET","c1p5","1","p1"]', 17, {"padNet": "SIG3"}),
        _rec("PAD_NET", '["PAD_NET","c1p5","2","p2"]', 18, {"padNet": "GND"}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "uni_tol.epcb2", lines))
    rlc = run_rlc_parameter_audit(doc, _match_pad_to_comp(doc))
    assert not any(f.code == "BOM_VALUE_MPN_MISMATCH" for f in rlc)
