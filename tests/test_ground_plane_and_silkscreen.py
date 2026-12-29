"""Regression tests for Track 3: Silkscreen bbox calibration, Native DRC cross-verification
downgrade of offline `UNROUTED_NET`, and ground-plane integrity rules
(`DUPLICATE_OVERLAPPING_POUR` & `GND_PLANES_NO_STITCHING_VIAS`).
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_bridge import NativeDrcResult
from rf_pilot.engine.grounding_si import audit_ground_plane_integrity
from rf_pilot.engine.preflight import (
    PreflightFinding,
    PreflightReport,
    designator_text_polygon,
    reconcile_unrouted_findings_with_native_drc,
    run_preflight_audit,
)
from rf_pilot.eprj3.parser import parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_LIVE = REPO_ROOT / "output" / "lab1_live_check" / "Lab1.epru"
LAB1_USER = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
CASES_DIR = REPO_ROOT / "cases"


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _write_2layer_epcb2(
    path: Path,
    extra_records: list[str],
    *,
    width_mil: float = 1200.0,
    height_mil: float = 800.0,
) -> Path:
    """Create a minimal valid 2-layer EasyEDA Pro V3 .epcb2 with rectangular board outline."""
    header = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"track3-test","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "SILKSCREEN", "layerName": "TopSilkscreenLayer", "use": True}),
        _rec("LAYER", '["LAYER",4]', 4, {"layerType": "SILKSCREEN", "layerName": "BottomSilkscreenLayer", "use": True}),
        _rec("LAYER", '["LAYER",11]', 5, {"layerType": "MECHANICAL", "layerName": "BoardOutline", "use": True}),
        _rec(
            "POLY",
            "outline_rect",
            6,
            {
                "groupId": 0,
                "netName": "",
                "layerId": 11,
                "width": 10,
                "path": [[0, 0, "L", width_mil, 0, width_mil, height_mil, 0, height_mil, 0, 0]],
                "locked": False,
            },
        ),
    ]
    path.write_text("\n".join(header + extra_records) + "\n", encoding="utf-8")
    return path


# ---------------------------------------------------------------------------
# 1. Silkscreen Bounding Box Calibration & Bare-Pad-Only Overlap Tests
# ---------------------------------------------------------------------------
def test_designator_text_polygon_tight_calibration_and_origins() -> None:
    """Verify tight EasyEDA Pro default-font glyph widths, narrow vs wide glyphs, and origin anchors."""
    p_u4_tight = designator_text_polygon(
        {"value": "U4", "x": 775.0, "y": -985.0, "fontSize": 45.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM", "angle": 2520},
        tight=True,
    )
    p_u4_wide = designator_text_polygon(
        {"value": "U4", "x": 775.0, "y": -985.0, "fontSize": 45.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM", "angle": 2520},
        tight=False,
    )
    assert p_u4_tight is not None and p_u4_wide is not None
    # U4 tight width must clear Lab1 pad left edge at x=837.2 (dx = 62.2 mil)
    assert p_u4_tight.bounds[0] == pytest.approx(775.0, abs=0.1)
    assert p_u4_tight.bounds[2] < 837.2
    assert (p_u4_tight.bounds[2] - p_u4_tight.bounds[0]) < (p_u4_wide.bounds[2] - p_u4_wide.bounds[0])

    # Narrow vs normal vs W/M glyph ordering under tight calibration
    p_narrow = designator_text_polygon({"value": "I1", "x": 0.0, "y": 0.0, "fontSize": 45.0, "strokeWidth": 6.0}, tight=True)
    p_norm = designator_text_polygon({"value": "A4", "x": 0.0, "y": 0.0, "fontSize": 45.0, "strokeWidth": 6.0}, tight=True)
    p_wm = designator_text_polygon({"value": "WM", "x": 0.0, "y": 0.0, "fontSize": 45.0, "strokeWidth": 6.0}, tight=True)
    assert p_narrow is not None and p_norm is not None and p_wm is not None
    w_n = p_narrow.bounds[2] - p_narrow.bounds[0]
    w_m = p_norm.bounds[2] - p_norm.bounds[0]
    w_w = p_wm.bounds[2] - p_wm.bounds[0]
    assert w_n < w_m < w_w

    # Origin anchoring: CENTER, RIGHT_TOP, CENTER_BOTTOM, LEFT_MIDDLE
    p_ctr = designator_text_polygon({"value": "R1", "x": 100.0, "y": 200.0, "fontSize": 40.0, "origin": "CENTER"}, tight=True)
    assert p_ctr is not None
    assert p_ctr.centroid.x == pytest.approx(100.0, abs=0.1)
    assert p_ctr.centroid.y == pytest.approx(200.0, abs=0.1)

    p_rt = designator_text_polygon({"value": "R1", "x": 100.0, "y": 200.0, "fontSize": 40.0, "origin": "RIGHT_TOP"}, tight=True)
    assert p_rt is not None
    assert p_rt.bounds[2] == pytest.approx(100.0, abs=0.1)
    assert p_rt.bounds[3] == pytest.approx(200.0, abs=0.1)

    p_cb = designator_text_polygon({"value": "R1", "x": 100.0, "y": 200.0, "fontSize": 40.0, "origin": "CENTER_BOTTOM"}, tight=True)
    assert p_cb is not None
    assert p_cb.centroid.x == pytest.approx(100.0, abs=0.1)
    assert p_cb.bounds[1] == pytest.approx(200.0, abs=0.1)

    p_lm = designator_text_polygon({"value": "R1", "x": 100.0, "y": 200.0, "fontSize": 40.0, "origin": "LEFT_MIDDLE"}, tight=True)
    assert p_lm is not None
    assert p_lm.bounds[0] == pytest.approx(100.0, abs=0.1)
    assert p_lm.centroid.y == pytest.approx(200.0, abs=0.1)


def test_silkscreen_checks_bare_pads_only_never_soldermask_traces(tmp_path: Path) -> None:
    """Silkscreen over soldermask-covered copper traces (with clear gap to pads) must emit 0 SILKSCREEN_OVERLAP_PAD,
    while silkscreen truly overlapping a bare copper pad MUST still be caught."""
    epcb = _write_2layer_epcb2(
        tmp_path / "silk_trace_vs_pad.epcb2",
        [
            _rec("COMPONENT", "c_u1", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0}),
            _rec("COMPONENT", "c_r1", 11, {"layerId": 1, "x": 700, "y": 400, "angle": 0}),
            # U1 bare pad sits at x=300..330 (left edge = 300)
            _rec(
                "PAD",
                "c_u1e1",
                12,
                {
                    "netName": "SIG1",
                    "layerId": 1,
                    "num": "1",
                    "centerX": 315,
                    "centerY": 400,
                    "padAngle": 0,
                    "defaultPad": {"padType": "RECT", "width": 30, "height": 30},
                },
            ),
            # Soldermask-covered copper trace runs right underneath U1's silkscreen at x=230..315!
            _rec("LINE", "tr_sig1", 13, {"netName": "SIG1", "layerId": 1, "startX": 200, "startY": 400, "endX": 315, "endY": 400, "width": 16}),
            # U1 designator starts at x=235 -> tight bbox ends ~291 < 300 (clear of bare pad, over soldermask trace)
            _rec(
                "ATTR",
                "a_u1",
                14,
                {
                    "parentId": "c_u1",
                    "key": "Designator",
                    "value": "U1",
                    "x": 235,
                    "y": 380,
                    "angle": 0,
                    "layerId": 3,
                    "fontSize": 45,
                    "strokeWidth": 6,
                    "origin": "LEFT_BOTTOM",
                    "valueVisible": True,
                },
            ),
            # R1 bare pad at (700, 400), and R1 designator stamped straight onto the bare pad!
            _rec(
                "PAD",
                "c_r1e1",
                15,
                {
                    "netName": "SIG1",
                    "layerId": 1,
                    "num": "1",
                    "centerX": 700,
                    "centerY": 400,
                    "padAngle": 0,
                    "defaultPad": {"padType": "RECT", "width": 36, "height": 36},
                },
            ),
            _rec(
                "ATTR",
                "a_r1",
                16,
                {
                    "parentId": "c_r1",
                    "key": "Designator",
                    "value": "R1",
                    "x": 685,
                    "y": 385,
                    "angle": 0,
                    "layerId": 3,
                    "fontSize": 45,
                    "strokeWidth": 6,
                    "origin": "LEFT_BOTTOM",
                    "valueVisible": True,
                },
            ),
        ],
    )
    rep = run_preflight_audit(parse_epcb2(epcb))
    silk_pad_des = [d for f in rep.findings if f.code == "SILKSCREEN_OVERLAP_PAD" for d in f.designators]
    assert "U1" not in silk_pad_des
    assert "R1" in silk_pad_des


# ---------------------------------------------------------------------------
# 2. Offline UNROUTED_NET <-> Native DRC Cross-Verification Downgrade Tests
# ---------------------------------------------------------------------------
def test_native_drc_cross_verification_downgrades_inboard_unrouted_only(tmp_path: Path) -> None:
    """Verify exact user-approved arbitration rule across run_preflight_audit and standalone helper."""
    epcb = _write_2layer_epcb2(
        tmp_path / "unrouted_reconcile.epcb2",
        [
            _rec("COMPONENT", "c_r1", 10, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "R1"}}),
            _rec("COMPONENT", "c_r2", 11, {"layerId": 1, "x": 600, "y": 400, "angle": 0, "attrs": {"Designator": "R2"}}),
            _rec("PAD", "c_r1e1", 12, {"netName": "NET_TEST", "layerId": 1, "num": "1", "centerX": 200, "centerY": 400, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
            _rec("PAD", "c_r2e1", 13, {"netName": "NET_TEST", "layerId": 1, "num": "1", "centerX": 600, "centerY": 400, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        ],
    )
    doc = parse_epcb2(epcb)

    # Case A: native_drc is None -> UNROUTED_NET strictly CRITICAL, bringup_ready=False
    rep_none = run_preflight_audit(doc)
    u_none = [f for f in rep_none.findings if f.code == "UNROUTED_NET"]
    assert len(u_none) == 1
    assert u_none[0].severity == "CRITICAL" and u_none[0].confidence == "CONFIRMED"
    assert rep_none.unrouted_net_count == 1
    assert rep_none.confirmed_critical_count == 1
    assert rep_none.bringup_ready is False

    # Case B: native_drc did NOT run (ran=False) -> stays CRITICAL
    rep_not_ran = run_preflight_audit(doc, native_drc={"ran": False, "passed": False, "by_category": {}})
    u_nr = [f for f in rep_not_ran.findings if f.code == "UNROUTED_NET"][0]
    assert u_nr.severity == "CRITICAL" and u_nr.confidence == "CONFIRMED"
    assert rep_not_ran.bringup_ready is False

    # Case C: native_drc ran with Connection Error > 0 (or Unrouted Net / Incomplete Net > 0) -> stays CRITICAL
    for err_cat in ("Connection Error", "Unrouted Net", "Incomplete Net"):
        rep_err = run_preflight_audit(doc, native_drc={"ran": True, "passed": False, "by_category": {err_cat: 1}})
        u_err = [f for f in rep_err.findings if f.code == "UNROUTED_NET"][0]
        assert u_err.severity == "CRITICAL", f"{err_cat}=1 must keep UNROUTED_NET CRITICAL"
        assert rep_err.bringup_ready is False

    # Case D: native_drc ran (NativeDrcResult OR dict) with 0 Connection Errors (even if Clearance Error > 0) -> INFO!
    drc_clean = NativeDrcResult(ran=True, passed=False, summary="clearance=2", clearance_error_count=2, by_category={"Clearance Error": 2})
    rep_clean = run_preflight_audit(doc, native_drc=drc_clean)
    u_cl = [f for f in rep_clean.findings if f.code == "UNROUTED_NET"][0]
    assert u_cl.severity == "INFO"
    assert u_cl.confidence == "NEEDS_MANUAL_CHECK"
    assert u_cl.metrics.get("drc_cross_verified") is True
    assert "原生 DRC" in u_cl.message
    assert rep_clean.unrouted_net_count == 0
    assert rep_clean.confirmed_critical_count == 0
    assert rep_clean.needs_manual_check_count >= 1
    assert rep_clean.bringup_ready is True


def test_reconcile_helper_protects_out_of_outline_components_and_supports_dict_and_list() -> None:
    """UNROUTED_NET involving any out-of-outline component (e.g. C5/C9) must NEVER be downgraded."""
    clean_drc = {"ran": True, "passed": True, "by_category": {}}
    f_out_outline = PreflightFinding(
        code="COMPONENT_OUTSIDE_BOARD_OUTLINE",
        severity="CRITICAL",
        confidence="CONFIRMED",
        category="connectivity",
        message="C5 outside board",
        designators=["C5"],
    )
    f_unrouted_c5 = PreflightFinding(
        code="UNROUTED_NET",
        severity="CRITICAL",
        confidence="CONFIRMED",
        category="connectivity",
        message="2.5VOUT split",
        designators=["U4", "C5"],
        net_name="2.5VOUT",
    )
    f_unrouted_inboard = PreflightFinding(
        code="UNROUTED_NET",
        severity="CRITICAL",
        confidence="CONFIRMED",
        category="connectivity",
        message="GND split",
        designators=["U1", "U2"],
        net_name="GND",
    )
    rep = PreflightReport(
        project_name="synth",
        has_embedded_symbol_pins=True,
        total_nets_checked=2,
        unrouted_net_count=3,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        confirmed_critical_count=3,
        needs_manual_check_count=0,
        bringup_ready=False,
        findings=[f_out_outline, f_unrouted_c5, f_unrouted_inboard],
    )
    reconcile_unrouted_findings_with_native_drc(rep, clean_drc)

    # C5 is outside board -> both COMPONENT_OUTSIDE_BOARD_OUTLINE and U4/C5 UNROUTED_NET stay CRITICAL!
    assert f_out_outline.severity == "CRITICAL"
    assert f_unrouted_c5.severity == "CRITICAL"
    assert not f_unrouted_c5.metrics.get("drc_cross_verified")
    # In-board U1/U2 UNROUTED_NET downgraded to INFO + NEEDS_MANUAL_CHECK
    assert f_unrouted_inboard.severity == "INFO"
    assert f_unrouted_inboard.confidence == "NEEDS_MANUAL_CHECK"
    assert f_unrouted_inboard.metrics.get("drc_cross_verified") is True
    assert rep.confirmed_critical_count == 2
    assert rep.unrouted_net_count == 2
    assert rep.needs_manual_check_count == 1
    assert rep.bringup_ready is False

    # Standalone dict-report & list modes also work cleanly
    dict_rep = {
        "confirmed_critical_count": 1,
        "needs_manual_check_count": 0,
        "unrouted_net_count": 1,
        "bringup_ready": False,
        "findings": [
            {
                "code": "UNROUTED_NET",
                "severity": "CRITICAL",
                "confidence": "CONFIRMED",
                "category": "connectivity",
                "message": "NET_X split",
                "designators": ["U1", "R1"],
                "metrics": {},
            }
        ],
    }
    reconcile_unrouted_findings_with_native_drc(dict_rep, clean_drc)
    assert dict_rep["findings"][0]["severity"] == "INFO"
    assert dict_rep["findings"][0]["metrics"]["drc_cross_verified"] is True
    assert dict_rep["confirmed_critical_count"] == 0
    assert dict_rep["unrouted_net_count"] == 0
    assert dict_rep["bringup_ready"] is True

    # Explicit out_of_outline_designators argument protects list-only calls
    list_findings = [
        {"code": "UNROUTED_NET", "severity": "CRITICAL", "confidence": "CONFIRMED", "category": "connectivity", "message": "split", "designators": ["C9", "U4"], "metrics": None}
    ]
    reconcile_unrouted_findings_with_native_drc(list_findings, clean_drc, out_of_outline_designators=["C9"])
    assert list_findings[0]["severity"] == "CRITICAL"


# ---------------------------------------------------------------------------
# 3. Ground-Plane Integrity Rules (`DUPLICATE_OVERLAPPING_POUR` & `GND_PLANES_NO_STITCHING_VIAS`)
# ---------------------------------------------------------------------------
def test_duplicate_overlapping_pour_and_oversized_outline_detection(tmp_path: Path) -> None:
    """Catch duplicate overlapping pours on the same (layer, net) and note oversized outlines > 120% board area;
    do NOT fire on disjoint side-by-side pours."""
    epcb = _write_2layer_epcb2(
        tmp_path / "dup_pours.epcb2",
        [
            # L1 has 2 heavily overlapping oversized GND pours (~140% of 1200x800 board) + 1 non-overlapping 3V3 pour
            _rec("POUR", "p1", 20, {"netName": "GND", "layerId": 1, "name": "POUR1", "path": [[-100, -100, "L", 1300, -100, 1300, 900, -100, 900, -100, -100]]}),
            _rec("POUR", "p2", 21, {"netName": "GND", "layerId": 1, "name": "POUR2", "path": [[-50, -50, "L", 1280, -50, 1280, 880, -50, 880, -50, -50]]}),
            # L2 has 2 DISJOINT GND pours (left half & right half, 0% overlap) -> must NOT fire DUPLICATE_OVERLAPPING_POUR!
            _rec("POUR", "p3", 22, {"netName": "GND", "layerId": 2, "name": "POUR3", "path": [[20, 20, "L", 550, 20, 550, 780, 20, 780, 20, 20]]}),
            _rec("POUR", "p4", 23, {"netName": "GND", "layerId": 2, "name": "POUR4", "path": [[650, 20, "L", 1180, 20, 1180, 780, 650, 780, 650, 20]]}),
            # Add 1 GND via so GND_PLANES_NO_STITCHING_VIAS does not fire here
            _rec("VIA", "v_gnd", 24, {"netName": "GND", "centerX": 300, "centerY": 400, "holeDiameter": 12, "viaDiameter": 24}),
        ],
    )
    issues = audit_ground_plane_integrity(parse_epcb2(epcb))
    dups = [i for i in issues if i.code == "DUPLICATE_OVERLAPPING_POUR"]
    assert len(dups) == 1
    assert dups[0].severity == "WARNING"
    assert dups[0].metrics["layer_id"] == 1
    assert dups[0].metrics["pour_names"] == ["POUR1", "POUR2"]
    assert set(dups[0].metrics["oversized_pour_names"]) == {"POUR1", "POUR2"}
    assert dups[0].metrics["max_pour_to_board_ratio"] > 1.20
    assert "超出板框" in dups[0].message
    assert not any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in issues)


def test_gnd_planes_no_stitching_vias_and_false_positive_guards(tmp_path: Path) -> None:
    """Fire GND_PLANES_NO_STITCHING_VIAS when >=2 layers have >=30% & >=100k mil² GND with 0 GND vias;
    do NOT fire when (a) only 1 layer is poured, (b) board is tiny (<100k mil²), or (c) >=1 GND via exists."""
    # Case 1: 2 layers with full GND pours, 0 GND vias (only a signal via!) -> MUST FIRE WARNING
    epcb_bad = _write_2layer_epcb2(
        tmp_path / "no_stitch.epcb2",
        [
            _rec("POUR", "p1", 20, {"netName": "GND", "layerId": 1, "name": "GND_T", "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]]}),
            _rec("POUR", "p2", 21, {"netName": "GND", "layerId": 2, "name": "GND_B", "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]]}),
            _rec("VIA", "v_sig", 22, {"netName": "SPI_MOSI", "centerX": 400, "centerY": 400, "holeDiameter": 12, "viaDiameter": 24}),
        ],
    )
    issues_bad = audit_ground_plane_integrity(parse_epcb2(epcb_bad))
    no_stitch = [i for i in issues_bad if i.code == "GND_PLANES_NO_STITCHING_VIAS"]
    assert len(no_stitch) == 1
    assert no_stitch[0].severity == "WARNING"
    assert no_stitch[0].metrics["gnd_via_count"] == 0
    assert no_stitch[0].metrics["gnd_layers"] == [1, 2]

    # Case 2: Only 1-side pour (L2 GND only) -> NO false positive
    epcb_1side = _write_2layer_epcb2(
        tmp_path / "one_side_gnd.epcb2",
        [
            _rec("POUR", "p2", 21, {"netName": "GND", "layerId": 2, "name": "GND_B", "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]]}),
        ],
    )
    assert not any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in audit_ground_plane_integrity(parse_epcb2(epcb_1side)))

    # Case 3: Tiny 250x250 mil breakout board (area = 62,500 < 100,000 mil²) -> NO false positive
    epcb_tiny = _write_2layer_epcb2(
        tmp_path / "tiny_breakout.epcb2",
        [
            _rec("POUR", "p1", 20, {"netName": "GND", "layerId": 1, "name": "GND_T", "path": [[10, 10, "L", 240, 10, 240, 240, 10, 240, 10, 10]]}),
            _rec("POUR", "p2", 21, {"netName": "GND", "layerId": 2, "name": "GND_B", "path": [[10, 10, "L", 240, 10, 240, 240, 10, 240, 10, 10]]}),
        ],
        width_mil=250.0,
        height_mil=250.0,
    )
    assert not any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in audit_ground_plane_integrity(parse_epcb2(epcb_tiny)))

    # Case 4: >= 1 GND via present -> NO false positive
    epcb_ok = _write_2layer_epcb2(
        tmp_path / "with_gnd_via.epcb2",
        [
            _rec("POUR", "p1", 20, {"netName": "GND", "layerId": 1, "name": "GND_T", "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]]}),
            _rec("POUR", "p2", 21, {"netName": "GND", "layerId": 2, "name": "GND_B", "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]]}),
            _rec("VIA", "v_gnd", 22, {"netName": "GND", "centerX": 400, "centerY": 400, "holeDiameter": 12, "viaDiameter": 24}),
        ],
    )
    assert not any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in audit_ground_plane_integrity(parse_epcb2(epcb_ok)))


# ---------------------------------------------------------------------------
# 4. Real Lab1 & Reference Cases End-to-End Verification
# ---------------------------------------------------------------------------
@pytest.mark.skipif(not LAB1_LIVE.is_file(), reason="Lab1 live check fixture not present")
def test_lab1_live_check_zero_false_silkscreen_and_catches_ground_plane_defects() -> None:
    """On Lab1 live snapshot: U4/C7/C9 have 0 SILKSCREEN_OVERLAP_PAD, DUPLICATE_OVERLAPPING_POUR catches L1(3) & L2(6),
    and GND_PLANES_NO_STITCHING_VIAS catches 0 GND vias."""
    rep = run_preflight_audit(parse_epcb2(LAB1_LIVE))
    silk_overlaps = [f for f in rep.findings if f.code == "SILKSCREEN_OVERLAP_PAD"]
    assert silk_overlaps == [], f"False SILKSCREEN_OVERLAP_PAD on Lab1 live: {silk_overlaps}"

    dups = {f.metrics["layer_id"]: f for f in rep.findings if f.code == "DUPLICATE_OVERLAPPING_POUR"}
    assert set(dups.keys()) == {1, 2}
    assert dups[1].severity == "WARNING"
    assert dups[1].metrics["overlapping_pour_count"] == 3
    assert dups[1].metrics["pour_names"] == ["POUR7", "POUR8", "POUR11"]
    assert dups[2].severity == "WARNING"
    assert dups[2].metrics["overlapping_pour_count"] == 6
    assert dups[2].metrics["pour_names"] == ["POUR1", "POUR2", "POUR4", "POUR6", "POUR9", "POUR12"]
    assert dups[1].metrics["max_pour_to_board_ratio"] > 1.20
    assert dups[2].metrics["max_pour_to_board_ratio"] > 1.20

    no_stitch = [f for f in rep.findings if f.code == "GND_PLANES_NO_STITCHING_VIAS"]
    assert len(no_stitch) == 1
    assert no_stitch[0].severity == "WARNING"
    assert no_stitch[0].metrics["gnd_via_count"] == 0
    assert no_stitch[0].metrics["gnd_layers"] == [1, 2]


@pytest.mark.skipif(not LAB1_USER.is_file(), reason="Lab1 user fixture not present")
def test_lab1_user_snapshot_keeps_u5_out_of_board_and_zero_false_pad_overlaps() -> None:
    """On Lab1 user snapshot: 0 SILKSCREEN_OVERLAP_PAD for U4/C7/C9 while U5 SILKSCREEN_OUT_OF_BOARD is still caught."""
    rep = run_preflight_audit(parse_epcb2(LAB1_USER))
    assert not [f for f in rep.findings if f.code == "SILKSCREEN_OVERLAP_PAD"]
    oob_silk = [d for f in rep.findings if f.code == "SILKSCREEN_OUT_OF_BOARD" for d in f.designators]
    assert "U5" in oob_silk
    oob_comps = {d for f in rep.findings if f.code == "COMPONENT_OUTSIDE_BOARD_OUTLINE" for d in f.designators}
    assert {"C5", "C9"}.issubset(oob_comps)


def test_reference_cases_zero_false_critical_from_ground_plane_rules() -> None:
    """New ground-plane rules must emit strictly WARNING (never CRITICAL) and zero duplicate-pour false alarms on Cases 1-5."""
    for case_dir in sorted(CASES_DIR.iterdir()):
        pcb = case_dir / "pcb" / "PCB1.epcb2"
        if not pcb.is_file():
            continue
        issues = audit_ground_plane_integrity(parse_epcb2(pcb))
        assert all(i.severity == "WARNING" for i in issues), f"Unexpected non-WARNING on {case_dir.name}: {issues}"
        assert not any(i.code == "DUPLICATE_OVERLAPPING_POUR" for i in issues), f"False duplicate pour on {case_dir.name}"


def test_rt001_native_drc_failed_or_localized_open_never_downgrades_unrouted() -> None:
    """RT-001: Uncategorized failed DRC, non-dict by_category, and localized/variant open-net errors must NOT downgrade CRITICAL."""
    from rf_pilot.eda.lceda_bridge import NativeDrcResult
    from rf_pilot.engine.grounding_si import reconcile_unrouted_findings_with_native_drc

    bad_drcs = [
        NativeDrcResult(ran=True, passed=False, summary="fail", total_leaf_errors=1, by_category={}),
        {"ran": True, "passed": True, "total_leaf_errors": 0, "by_category": None},
        {"ran": True, "passed": False, "total_leaf_errors": 1, "by_category": {"连线错误": 1}},
        {"ran": True, "passed": False, "total_leaf_errors": 1, "by_category": {"开路错误": 1}},
        {"ran": True, "passed": False, "total_leaf_errors": 1, "by_category": {"Ratline Error": 1}},
        {"ran": True, "passed": False, "total_leaf_errors": 1, "by_category": {"Net Open": 1}},
    ]
    for drc in bad_drcs:
        rep_dict = {
            "findings": [
                {
                    "code": "UNROUTED_NET",
                    "severity": "CRITICAL",
                    "confidence": "CONFIRMED",
                    "category": "connectivity",
                    "designators": ["U1"],
                    "message": "open net",
                    "metrics": {},
                }
            ],
            "confirmed_critical_count": 1,
            "needs_manual_check_count": 0,
            "unrouted_net_count": 1,
            "bringup_ready": False,
        }
        reconcile_unrouted_findings_with_native_drc(rep_dict, drc)
        assert rep_dict["findings"][0]["severity"] == "CRITICAL", f"Falsely downgraded for drc={drc}"
        assert rep_dict["bringup_ready"] is False, f"Falsely marked bringup_ready=True for drc={drc}"


def test_rt002_small_nested_thermal_pour_inside_gnd_plane_is_not_duplicate(tmp_path: Path) -> None:
    """RT-002: Small intentional nested pour (IoU < 0.50) inside a full-board GND plane must NOT trigger DUPLICATE_OVERLAPPING_POUR."""
    epcb = _write_2layer_epcb2(
        tmp_path / "nested_ok.epcb2",
        [
            _rec("POUR", "p_full", 10, {"netName": "GND", "layerId": 1, "name": "GND_FULL", "path": [[20, 20, "L", 1980, 20, 1980, 1480, 20, 1480, 20, 20]]}),
            # Small 200x200 mil local shield/heatsink pour inside 1960x1460 full GND plane -> IoU ~= 0.014
            _rec("POUR", "p_local", 11, {"netName": "GND", "layerId": 1, "name": "GND_LOCAL", "path": [[300, 300, "L", 500, 300, 500, 500, 300, 500, 300, 300]]}),
        ],
        width_mil=2000.0,
        height_mil=1500.0,
    )
    issues = audit_ground_plane_integrity(parse_epcb2(epcb))
    assert not any(i.code == "DUPLICATE_OVERLAPPING_POUR" for i in issues)
