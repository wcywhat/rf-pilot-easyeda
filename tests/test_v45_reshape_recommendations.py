"""Tests for v4.5 auto-surfaced `plan_board_reshape` recommendations & 3-column formal audit delivery."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.audit_board import audit_board
from rf_pilot.engine.audit_report_export import export_audit_reports
from rf_pilot.engine.preflight import PreflightFinding, PreflightReport
from rf_pilot.engine.reshape_planner import compute_source_fingerprint, plan_board_reshape
from rf_pilot.engine.reshape_recommendations import (
    REWIRE_CONFIRMATION_HINT,
    build_v45_auto_reshape_items,
)
from rf_pilot.eprj3.parser import parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_RESHAPE = REPO_ROOT / "cases" / "full_board_reshape_4layer"
LOWPASS_2ND_DIR = (
    REPO_ROOT.parent
    / "output"
    / "v45_verify"
    / "00_original"
    / "lowpass_2nd"
    / "二阶低通滤波"
    / "二阶低通滤波"
)


def _rec(rtype: str, rid: str, tk: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": tk, "id": rid}, separators=(",", ":"))
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list[list[Any]]:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _build_dual_rail_analog_fixture(
    proj_dir: Path,
    *,
    with_broken_holes: bool = True,
    with_zero_gnd_vias: bool = True,
    with_existing_protection: bool = False,
    with_opamp_cap_load: bool = True,
) -> Path:
    """Synthetic 2-layer dual-rail (`+12V`/`-12V`) op-amp board exercising all v4.5 auto-recommendations."""
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "dual_analog.eprj3").write_text('{"name":"dual_analog"}\n', encoding="utf-8")

    fp_hdr = "fp_hdr_3p"
    fp_opamp = "fp_soic8"
    fp_0603 = "fp_0603_v45"

    lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_hdr, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "KF301-5.0-3P", "tags": ["Connector"]}),
        _rec("PAD", "hp1", 2, {"num": "1", "centerX": -100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("PAD", "hp2", 3, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("PAD", "hp3", 4, {"num": "3", "centerX": 100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 40, "height": 40}, "defaultPad": {"padType": "ELLIPSE", "width": 80, "height": 80}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_opamp, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "SOIC-8", "tags": ["IC"]}),
        _rec("PAD", "op1", 2, {"num": "1", "centerX": -60, "centerY": 60, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op2", 3, {"num": "2", "centerX": -60, "centerY": 20, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op3", 4, {"num": "3", "centerX": -60, "centerY": -20, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op4", 5, {"num": "4", "centerX": -60, "centerY": -60, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op5", 6, {"num": "5", "centerX": 60, "centerY": -60, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op6", 7, {"num": "6", "centerX": 60, "centerY": -20, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op7", 8, {"num": "7", "centerX": 60, "centerY": 20, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("PAD", "op8", 9, {"num": "8", "centerX": 60, "centerY": 60, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 15}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_0603, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "0603", "tags": ["0603"]}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -28, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 28, "height": 30}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 28, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 28, "height": 30}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_dual_analog", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "dual_analog"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Outline", "use": True}),
        _rec("LAYER", '["LAYER",12]', 4, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
        _rec("POLY", "bo", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 1600, 1000)}),
        _rec("POUR", "gnd_top", 6, {"netName": "GND", "layerId": 1, "name": "GND_TOP", "path": _rect_poly(20, 20, 1580, 980)}),
        _rec("POUR", "gnd_bot", 7, {"netName": "GND", "layerId": 2, "name": "GND_BOT", "path": _rect_poly(20, 20, 1580, 980)}),
        # Power terminal J1: +12V, GND, -12V
        _rec("COMPONENT", "c_j1", 10, {"layerId": 1, "x": 200, "y": 500, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "KF301-5.0-3P", "Footprint": fp_hdr, "Value": "PWR_IN"}}),
        _rec("PAD_NET", '["PAD_NET","c_j1","1","hp1"]', 11, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_j1","2","hp2"]', 12, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_j1","3","hp3"]', 13, {"padNet": "-12V"}),
        # Op-amp U1 (NE5532)
        _rec("COMPONENT", "c_u1", 20, {"layerId": 1, "x": 800, "y": 500, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "NE5532ADR", "Footprint": fp_opamp, "Value": "NE5532ADR"}}),
        _rec("PAD_NET", '["PAD_NET","c_u1","1","op1"]', 21, {"padNet": "AOUT1"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","2","op2"]', 22, {"padNet": "AOUT1"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","3","op3"]', 23, {"padNet": "AIN1"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","4","op4"]', 24, {"padNet": "-12V"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","op5"]', 25, {"padNet": "AOUT1"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","6","op6"]', 26, {"padNet": "AOUT2"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","7","op7"]', 27, {"padNet": "AOUT2"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","8","op8"]', 28, {"padNet": "+12V"}),
        # Decoupling caps on +12V / -12V
        _rec("COMPONENT", "c_c1", 30, {"layerId": 1, "x": 700, "y": 620, "angle": 0, "attrs": {"Designator": "C1", "Footprint": fp_0603, "Value": "100nF", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","c_c1","1","p1"]', 31, {"padNet": "+12V"}),
        _rec("PAD_NET", '["PAD_NET","c_c1","2","p2"]', 32, {"padNet": "GND"}),
        _rec("COMPONENT", "c_c2", 33, {"layerId": 1, "x": 700, "y": 380, "angle": 0, "attrs": {"Designator": "C2", "Footprint": fp_0603, "Value": "100nF", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","c_c2","1","p1"]', 34, {"padNet": "-12V"}),
        _rec("PAD_NET", '["PAD_NET","c_c2","2","p2"]', 35, {"padNet": "GND"}),
    ]

    if with_broken_holes:
        # 4 broken M3 mounting holes: drill 3.2mm (126 mil) > pad 1.524mm (60 mil) -> PTH_PAD_ANNULAR_RING_VIOLATION
        for idx, (hx, hy) in enumerate([(100, 100), (1500, 100), (1500, 900), (100, 900)], start=1):
            lines.append(
                _rec(
                    "PAD",
                    f"mh_{idx}",
                    40 + idx,
                    {
                        "num": "4",
                        "netName": "GND",
                        "layerId": 12,
                        "centerX": hx,
                        "centerY": hy,
                        "plated": True,
                        "hole": {"holeType": "ROUND", "width": 126.0, "height": 126.0},
                        "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0},
                    },
                )
            )

    if not with_zero_gnd_vias:
        for idx, (vx, vy) in enumerate([(400, 200), (800, 200), (1200, 200), (400, 800), (800, 800), (1200, 800)], start=1):
            lines.append(
                _rec("VIA", f"vg_{idx}", 50 + idx, {"netName": "GND", "centerX": vx, "centerY": vy, "holeDiameter": 12.0, "viaDiameter": 24.0})
            )

    if with_opamp_cap_load:
        lines.extend([
            _rec("COMPONENT", "c_cload", 60, {"layerId": 1, "x": 1000, "y": 560, "angle": 0, "attrs": {"Designator": "C10", "Footprint": fp_0603, "Value": "1uF", "Voltage Rating": "50V", "Supplier Part": "C15849", "JLCPCB Part Class": "Basic Part"}}),
            _rec("PAD_NET", '["PAD_NET","c_cload","1","p1"]', 61, {"padNet": "AOUT1"}),
            _rec("PAD_NET", '["PAD_NET","c_cload","2","p2"]', 62, {"padNet": "GND"}),
        ])

    if with_existing_protection:
        lines.extend([
            _rec("COMPONENT", "c_dpos", 70, {"layerId": 1, "x": 350, "y": 600, "angle": 0, "attrs": {"Designator": "D1", "Footprint": fp_0603, "Value": "SS34", "DeviceName": "SS34_SCHOTTKY"}}),
            _rec("PAD_NET", '["PAD_NET","c_dpos","1","p1"]', 71, {"padNet": "+12V"}),
            _rec("PAD_NET", '["PAD_NET","c_dpos","2","p2"]', 72, {"padNet": "+12V_IN2"}),
            _rec("COMPONENT", "c_fbpos", 73, {"layerId": 1, "x": 450, "y": 600, "angle": 0, "attrs": {"Designator": "FB1", "Footprint": fp_0603, "Value": "600R@100MHz", "DeviceName": "GZ1608D601TF"}}),
            _rec("PAD_NET", '["PAD_NET","c_fbpos","1","p1"]', 74, {"padNet": "+12V"}),
            _rec("PAD_NET", '["PAD_NET","c_fbpos","2","p2"]', 75, {"padNet": "+12V_F"}),
            _rec("COMPONENT", "c_r0p", 76, {"layerId": 1, "x": 550, "y": 600, "angle": 0, "attrs": {"Designator": "R90", "Footprint": fp_0603, "Value": "0R"}}),
            _rec("PAD_NET", '["PAD_NET","c_r0p","1","p1"]', 77, {"padNet": "+12V"}),
            _rec("PAD_NET", '["PAD_NET","c_r0p","2","p2"]', 78, {"padNet": "+12V_D"}),
            _rec("COMPONENT", "c_led1", 79, {"layerId": 1, "x": 550, "y": 700, "angle": 0, "attrs": {"Designator": "LED1", "Footprint": fp_0603, "Value": "Green LED"}}),
            _rec("PAD_NET", '["PAD_NET","c_led1","1","p1"]', 80, {"padNet": "+12V"}),
            _rec("PAD_NET", '["PAD_NET","c_led1","2","p2"]', 81, {"padNet": "GND"}),
            _rec("COMPONENT", "c_dneg", 82, {"layerId": 1, "x": 350, "y": 400, "angle": 0, "attrs": {"Designator": "D2", "Footprint": fp_0603, "Value": "SS34", "DeviceName": "SS34_SCHOTTKY"}}),
            _rec("PAD_NET", '["PAD_NET","c_dneg","1","p1"]', 83, {"padNet": "-12V"}),
            _rec("PAD_NET", '["PAD_NET","c_dneg","2","p2"]', 84, {"padNet": "-12V_IN2"}),
            _rec("COMPONENT", "c_fbneg", 85, {"layerId": 1, "x": 450, "y": 400, "angle": 0, "attrs": {"Designator": "FB2", "Footprint": fp_0603, "Value": "600R@100MHz", "DeviceName": "GZ1608D601TF"}}),
            _rec("PAD_NET", '["PAD_NET","c_fbneg","1","p1"]', 86, {"padNet": "-12V"}),
            _rec("PAD_NET", '["PAD_NET","c_fbneg","2","p2"]', 87, {"padNet": "-12V_F"}),
            _rec("COMPONENT", "c_r0n", 88, {"layerId": 1, "x": 550, "y": 400, "angle": 0, "attrs": {"Designator": "R91", "Footprint": fp_0603, "Value": "0R"}}),
            _rec("PAD_NET", '["PAD_NET","c_r0n","1","p1"]', 89, {"padNet": "-12V"}),
            _rec("PAD_NET", '["PAD_NET","c_r0n","2","p2"]', 90, {"padNet": "-12V_D"}),
        ])

    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return proj_dir


def test_v45_auto_reshape_items_mounting_holes_gnd_grid_power_rails_and_opamp(tmp_path: Path) -> None:
    """`plan_board_reshape` auto-surfaces broken mounting holes, 0-via GND grid, +/- rail protection, and op-amp R_iso."""
    proj = _build_dual_rail_analog_fixture(tmp_path / "dual_board")
    plan = plan_board_reshape(proj, output_dir=tmp_path / "plan_out")
    items = plan["items"]

    # 1. PTH_PAD_ANNULAR_RING_VIOLATION -> P0_CRITICAL fix_broken_mounting_holes (not MANUAL_REVIEW!)
    mh_items = [it for it in items if (it.get("params") or {}).get("op") == "fix_broken_mounting_holes"]
    assert len(mh_items) == 1
    assert mh_items[0]["tier"] == "P0_CRITICAL"
    assert mh_items[0]["automatable"] is True
    assert mh_items[0]["selected_by_default"] is True
    assert mh_items[0]["execution_mode"] == "pcb_geometry_fix"
    assert mh_items[0]["params"]["mode"] == "auto"
    assert mh_items[0]["params"]["enlarge_margin_mm"] == pytest.approx(1.6)
    assert not any(
        it["tier"] == "MANUAL_REVIEW" and "PTH_PAD_ANNULAR_RING_VIOLATION" in it["finding_codes"]
        for it in items
    )

    # 2. GND_PLANES_NO_STITCHING_VIAS -> P1_RECOMMENDED gnd_stitching (not MANUAL_REVIEW!)
    gnd_items = [it for it in items if (it.get("params") or {}).get("op") == "gnd_stitching"]
    assert len(gnd_items) == 1
    assert gnd_items[0]["tier"] == "P1_RECOMMENDED"
    assert gnd_items[0]["automatable"] is True
    assert gnd_items[0]["selected_by_default"] is True
    assert gnd_items[0]["execution_mode"] == "pcb_geometry_fix"
    assert gnd_items[0]["params"]["grid_pitch_mm"] == pytest.approx(7.5)
    assert gnd_items[0]["params"]["min_clearance_mil"] == pytest.approx(7.5)
    assert not any(
        it["tier"] == "MANUAL_REVIEW" and "GND_PLANES_NO_STITCHING_VIAS" in it["finding_codes"]
        for it in items
    )

    # 3. Positive +12V & Negative -12V rail protection auto-proposals (selected_by_default=False)
    pos_items = [it for it in items if (it.get("params") or {}).get("op") == "power_rail_protection"]
    neg_items = [it for it in items if (it.get("params") or {}).get("op") == "neg_power_rail_protection"]
    assert len(pos_items) == 1
    assert pos_items[0]["tier"] == "P1_RECOMMENDED"
    assert pos_items[0]["automatable"] is True
    assert pos_items[0]["selected_by_default"] is False
    assert pos_items[0]["params"]["rail_net"] == "+12V"
    assert pos_items[0]["params"]["polarity"] == "positive"
    assert pos_items[0]["params"]["include_led"] is True
    assert pos_items[0]["params"]["include_ferrite_bead"] is True
    assert pos_items[0]["params"]["include_debug_0r"] is True
    assert "include_ferrite_bead" in pos_items[0]["adjustable_fields"]
    assert "include_debug_0r" in pos_items[0]["adjustable_fields"]
    assert "include_ferrite" not in pos_items[0]["params"]
    assert "include_0ohm_debug" not in pos_items[0]["params"]

    assert len(neg_items) == 1
    assert neg_items[0]["tier"] == "P1_RECOMMENDED"
    assert neg_items[0]["automatable"] is True
    assert neg_items[0]["selected_by_default"] is False
    assert neg_items[0]["params"]["rail_net"] == "-12V"
    assert neg_items[0]["params"]["strategy"] == "auto"
    assert neg_items[0]["params"]["include_ferrite_bead"] is True
    assert neg_items[0]["params"]["include_debug_0r"] is True
    assert "include_ferrite_bead" in neg_items[0]["adjustable_fields"]
    assert "include_debug_0r" in neg_items[0]["adjustable_fields"]
    assert "include_ferrite" not in neg_items[0]["params"]
    assert "include_0ohm_debug" not in neg_items[0]["params"]

    # 4. Op-amp capacitive load -> P1_RECOMMENDED opamp_r_iso (no duplicate!)
    oa_items = [it for it in items if (it.get("params") or {}).get("op") == "opamp_r_iso"]
    assert len(oa_items) == 1
    assert oa_items[0]["tier"] == "P1_RECOMMENDED"
    assert oa_items[0]["automatable"] is True
    assert oa_items[0]["params"]["opamp_designator"] == "U1"
    assert oa_items[0]["params"]["out_net"] == "AOUT1"

    # 5. Confirmation instructions expose authorized `rewire_component_pins` hint
    assert "rewire_component_pins" in plan["confirmation_instructions"]
    assert REWIRE_CONFIRMATION_HINT in plan["confirmation_instructions"]


def test_v45_already_protected_rails_do_not_spam_and_classb_deadband_becomes_opamp_r_iso(tmp_path: Path) -> None:
    """Protected rails suppress redundant proposals; Class-B virtual ground deadband surfaces `opamp_r_iso`."""
    proj = _build_dual_rail_analog_fixture(
        tmp_path / "prot_board",
        with_broken_holes=False,
        with_zero_gnd_vias=False,
        with_existing_protection=True,
        with_opamp_cap_load=False,
    )
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    pf = PreflightReport(
        project_name="vgnd_test",
        has_embedded_symbol_pins=True,
        total_nets_checked=4,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="OPAMP_CLASSB_VIRTUAL_GND_DEADBAND",
                severity="WARNING",
                confidence="CONFIRMED",
                category="analog_circuit",
                message="LM358 virtual ground deadband on 2.5VOUT",
                designators=["U1"],
                net_name="AOUT1",
                metrics={"out_pin": "1", "trigger_reason": "virtual_ground_follower"},
            )
        ],
    )
    covered: set[tuple[str, str, str]] = set()
    v45_items = build_v45_auto_reshape_items(doc, pf, covered_keys=covered)
    assert not any((it.get("params") or {}).get("op") in ("power_rail_protection", "neg_power_rail_protection") for it in v45_items)
    oa = [it for it in v45_items if (it.get("params") or {}).get("op") == "opamp_r_iso"]
    assert len(oa) == 1
    assert oa[0]["params"]["include_dummy_load"] is True
    assert ("OPAMP_CLASSB_VIRTUAL_GND_DEADBAND", "U1", "AOUT1") in covered


def test_v45_authorized_pin_rewire_ops_via_param_and_upgrade_requests(tmp_path: Path) -> None:
    """Both `pin_rewire_ops` and `upgrade_requests[type=rewire_component_pins]` validate `to_net` against PCB nets."""
    proj = _build_dual_rail_analog_fixture(tmp_path / "rewire_board", with_broken_holes=False, with_zero_gnd_vias=False)

    # 1. Existing target net (`AOUT2`) emits automatable `rewire_component_pins`
    plan_direct = plan_board_reshape(
        proj,
        pin_rewire_ops=[{"designator": "U1", "pin": "3", "from_net": "AIN1", "to_net": "AOUT2"}],
    )
    rw_items = [it for it in plan_direct["items"] if (it.get("params") or {}).get("op") == "rewire_component_pins"]
    assert len(rw_items) == 1
    assert rw_items[0]["automatable"] is True
    assert rw_items[0]["params"]["rewires"] == [{"designator": "U1", "pin": "3", "from_net": "AIN1", "to_net": "AOUT2"}]
    assert rw_items[0]["params"]["authorized_pin_nets"] == [["U1", "3"]]

    # 2. Nonexistent target net MUST route to MANUAL_REVIEW instead of automatable=True
    plan_missing_net = plan_board_reshape(
        proj,
        pin_rewire_ops=[{"designator": "U1", "pin": "3", "from_net": "AIN1", "to_net": "NONEXISTENT_NET"}],
    )
    assert not any((it.get("params") or {}).get("op") == "rewire_component_pins" for it in plan_missing_net["items"])
    inv_items = [it for it in plan_missing_net["items"] if "AUTHORIZED_PIN_REWIRE_INVALID" in it["finding_codes"]]
    assert len(inv_items) == 1
    assert inv_items[0]["tier"] == "MANUAL_REVIEW"
    assert inv_items[0]["automatable"] is False
    assert "NONEXISTENT_NET" in inv_items[0]["plain_summary"]

    # 3. Explicit `allow_new_net=True` permits intentionally creating a new net, while bad designator routes to MANUAL_REVIEW
    plan_via_upg = plan_board_reshape(
        proj,
        upgrade_requests=[
            {
                "type": "rewire_component_pins",
                "rewires": [
                    {"designator": "U1", "pin": "3", "to_net": "GND"},
                    {"designator": "U1", "pin": "5", "to_net": "BRAND_NEW_NET", "allow_new_net": True},
                    {"designator": "NO_SUCH_IC", "pin": "1", "to_net": "GND"},
                ],
            }
        ],
    )
    rw_upg = [it for it in plan_via_upg["items"] if (it.get("params") or {}).get("op") == "rewire_component_pins"]
    assert len(rw_upg) == 1
    assert rw_upg[0]["params"]["rewires"][0]["from_net"] == "AIN1"
    assert rw_upg[0]["params"]["rewires"][0]["to_net"] == "GND"
    assert rw_upg[0]["params"]["rewires"][1]["to_net"] == "BRAND_NEW_NET"
    assert any("AUTHORIZED_PIN_REWIRE_INVALID" in it["finding_codes"] and it["tier"] == "MANUAL_REVIEW" for it in plan_via_upg["items"])


def test_audit_board_archives_raw_track1_draft_and_exports_three_column_formal_report(tmp_path: Path) -> None:
    """`audit_board` auto-archives raw Track-1 draft JSON and exports formal 3-column MD + dark HTML reports."""
    proj = _build_dual_rail_analog_fixture(tmp_path / "audit_dual")

    # 1. Default run without report_output_path still archives raw Track-1 draft in temp dir
    res_no_rep = audit_board(proj)
    assert res_no_rep["raw_draft_path"]
    raw_temp_p = Path(res_no_rep["raw_draft_path"])
    assert raw_temp_p.is_file()
    raw_temp_data = json.loads(raw_temp_p.read_text(encoding="utf-8"))
    assert raw_temp_data["schema"] == "rf_pilot_track1_raw_draft_v45"
    assert len(res_no_rep["proactive_recommendations"]) >= 3

    # 2. Run with report_output_path writes _raw_track1_draft.json + formal 3-column MD & dark HTML
    rep_dir = tmp_path / "formal_rep"
    res = audit_board(proj, report_output_path=rep_dir / "board_audit")
    assert res["raw_draft_path"] == str((rep_dir / "_raw_track1_draft.json").resolve())
    assert (rep_dir / "_raw_track1_draft.json").is_file()
    assert res["report_paths"]["raw_draft_path"] == res["raw_draft_path"]

    md_txt = Path(res["report_paths"]["md_path"]).read_text(encoding="utf-8")
    html_txt = Path(res["report_paths"]["html_path"]).read_text(encoding="utf-8")
    for token in (
        "栏一：必改硬伤（P0 Confirmed Hard Defects",
        "栏二：物理特征核对（请工程师确认是否刻意设计",
        "栏三：工艺与防呆优化建议（P2",
        "贴合板卡画像的主动改版建议",
        "PTH_PAD_ANNULAR_RING_VIOLATION",
        "GND_PLANES_NO_STITCHING_VIAS",
        "fix_broken_mounting_holes",
        "neg_power_rail_protection",
    ):
        assert token in md_txt, f"Missing token in formal MD: {token}"
    for token in ("#020617", "栏一：必改硬伤", "栏二：物理特征核对", "栏三：工艺与防呆优化建议", "col-hard", "col-intent", "col-opt"):
        assert token in html_txt, f"Missing token in formal HTML: {token}"

    # 3. Verify 3-column bucketing across confirmed CRITICAL, INFO/NEEDS_MANUAL_CHECK, and WARNING P2
    synth_payload = {
        "project_name": "bucket_check",
        "preflight": {
            "findings": [
                {"code": "PTH_PAD_ANNULAR_RING_VIOLATION", "severity": "CRITICAL", "confidence": "CONFIRMED", "category": "dfm", "message": "broken hole", "designators": ["H1"], "net_name": "GND"},
                {"code": "ISOLATED_GROUND_BOUNDARY_DETECTED", "severity": "INFO", "confidence": "CONFIRMED", "category": "emc", "message": "isolated AGND/DGND", "designators": [], "net_name": "AGND"},
                {"code": "SCH_MULTI_LABEL_SAME_WIRE", "severity": "WARNING", "confidence": "CONFIRMED", "category": "sch", "message": "multi-label wire", "designators": [], "net_name": "SIG1"},
                {"code": "PACKAGE_PINOUT_MISMATCH", "severity": "CRITICAL", "confidence": "NEEDS_MANUAL_CHECK", "category": "pin", "message": "verify pinout", "designators": ["U2"], "net_name": "+5V"},
                {"code": "INTERFACE_POLARITY_SILKSCREEN_MISSING", "severity": "INFO", "confidence": "CONFIRMED", "category": "dfm_manufacturability", "message": "missing port polarity silk", "designators": ["J1"], "net_name": "+12V"},
                {"code": "SILKSCREEN_OVERLAP_PAD", "severity": "WARNING", "confidence": "CONFIRMED", "category": "dfm", "message": "silk overlap", "designators": ["R1"], "net_name": ""},
            ]
        },
        "engineering_profile": {
            "detected_domains": ["analog_if"],
            "primary_power_rails": ["+12V", "-12V"],
            "checklist": [{"item": "reverse_polarity_or_esd", "status": "missing", "detail": "0 parts"}],
        },
    }
    paths = export_audit_reports(synth_payload, tmp_path / "bucket_rep" / "audit")
    b_md = Path(paths["md_path"]).read_text(encoding="utf-8")
    idx_c1 = b_md.index("### 栏一：必改硬伤")
    idx_c2 = b_md.index("### 栏二：物理特征核对")
    idx_c3 = b_md.index("### 栏三：工艺与防呆优化建议")
    assert "PTH_PAD_ANNULAR_RING_VIOLATION" in b_md[idx_c1:idx_c2]
    assert "ISOLATED_GROUND_BOUNDARY_DETECTED" in b_md[idx_c2:idx_c3]
    assert "SCH_MULTI_LABEL_SAME_WIRE" in b_md[idx_c2:idx_c3]
    assert "PACKAGE_PINOUT_MISMATCH" in b_md[idx_c2:idx_c3]
    assert "INTERFACE_POLARITY_SILKSCREEN_MISSING" not in b_md[idx_c2:idx_c3]
    assert "INTERFACE_POLARITY_SILKSCREEN_MISSING" in b_md[idx_c3:]
    assert "SILKSCREEN_OVERLAP_PAD" in b_md[idx_c3:]


def test_smoke_lowpass_2nd_read_only_auto_recommendations_and_formal_audit(tmp_path: Path) -> None:
    """Read-only smoke test on `lowpass_2nd` verifying 4 broken holes, 0-via GND grid, and +12V/-12V protection."""
    if not LOWPASS_2ND_DIR.is_dir():
        pytest.skip(f"Local lowpass_2nd verification fixture not present: {LOWPASS_2ND_DIR}")

    fp_before = compute_source_fingerprint(LOWPASS_2ND_DIR)
    plan = plan_board_reshape(LOWPASS_2ND_DIR, output_dir=tmp_path / "lp_plan")
    assert compute_source_fingerprint(LOWPASS_2ND_DIR) == fp_before  # strictly read-only

    items = plan["items"]
    mh = [it for it in items if (it.get("params") or {}).get("op") == "fix_broken_mounting_holes"]
    gnd = [it for it in items if (it.get("params") or {}).get("op") == "gnd_stitching"]
    pos = [it for it in items if (it.get("params") or {}).get("op") == "power_rail_protection"]
    neg = [it for it in items if (it.get("params") or {}).get("op") == "neg_power_rail_protection"]

    assert len(mh) == 1 and mh[0]["tier"] == "P0_CRITICAL" and mh[0]["selected_by_default"] is True
    assert "4" in mh[0]["title"]
    assert len(gnd) == 1 and gnd[0]["tier"] == "P1_RECOMMENDED" and gnd[0]["selected_by_default"] is True
    assert len(pos) == 1 and pos[0]["params"]["rail_net"] == "+12V" and pos[0]["selected_by_default"] is False
    assert len(neg) == 1 and neg[0]["params"]["rail_net"] == "-12V" and neg[0]["selected_by_default"] is False
    assert plan["tier_counts"]["MANUAL_REVIEW"] == 0

    ab = audit_board(LOWPASS_2ND_DIR, report_output_path=tmp_path / "lp_audit" / "lowpass_audit")
    assert ab["ok"] is True
    assert ab["elapsed_ms"] < 3000.0
    assert Path(ab["raw_draft_path"]).is_file()
    assert Path(ab["report_paths"]["md_path"]).is_file()
    assert Path(ab["report_paths"]["html_path"]).is_file()
    assert compute_source_fingerprint(LOWPASS_2ND_DIR) == fp_before
