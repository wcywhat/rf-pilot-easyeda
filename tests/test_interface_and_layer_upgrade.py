"""Unit and live EasyEDA Pro E2E tests for Interface Expansion, Inline ESD/TVS, Quick Surgeries, and 2L->4L Upgrade."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.interface_expansion import execute_interface_expansion, plan_interface_expansion
from rf_pilot.engine.layer_upgrade import execute_2layer_to_4layer_upgrade, plan_2layer_to_4layer_upgrade
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE3_USB = REPO_ROOT / "cases" / "usb_hs_diff_4layer" / "usb_hs_diff_4layer.eprj3"
CASE5_PROJ = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "full_board_reshape_4layer.eprj3"


def _make_2layer_project_from_case(src_dir: Path, dst_dir: Path) -> Path:
    """Create a valid EasyEDA Pro v4.1 2-layer project by stripping inner layers L15/L17 from a 4-layer benchmark."""
    if dst_dir.exists():
        shutil.rmtree(dst_dir)
    shutil.copytree(src_dir, dst_dir)
    epcb2 = next(dst_dir.rglob("*.epcb2"))
    kept_lines: list[str] = []
    for raw in epcb2.read_text(encoding="utf-8").splitlines():
        if not raw.strip():
            kept_lines.append(raw)
            continue
        parts = raw.split("|")
        if len(parts) < 3:
            kept_lines.append(raw)
            continue
        try:
            head = json.loads(parts[0])
            data = json.loads(parts[2]) if parts[2] else {}
        except Exception:
            kept_lines.append(raw)
            continue
        rtype = head.get("type")
        rid = str(head.get("id") or "")
        # Strip inner layers 15, 17, 50, 51, 52 and pours/lines on inner layers
        if rtype in ("LAYER", "LAYER_PHYS") and any(f",{lid}]" in rid for lid in (15, 17, 50, 51, 52)):
            continue
        if isinstance(data, dict) and data.get("layerId") in (15, 17):
            continue
        kept_lines.append(raw)
    epcb2.write_text("\n".join(kept_lines) + "\n", encoding="utf-8")
    return next(dst_dir.glob("*.eprj3"))


def test_interface_expansion_hitl_gate(tmp_path: Path) -> None:
    """confirmed=False must return CONFIRMATION_REQUIRED without mutating disk."""
    out_dir = tmp_path / "iface_dry"
    res = execute_interface_expansion(
        CASE3_USB,
        output_dir=out_dir,
        actions=[{"type": "insert_esd_tvs", "protected_nets": ["USB_DP", "USB_DM"]}],
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["applied"] is False
    assert not out_dir.exists()


def test_interface_ferrite_bead_to_0ohm_clears_split_ground_finding(tmp_path: Path) -> None:
    """ferrite_bead_to_0ohm must replace an AGND-GND ferrite bead with 0R Basic Part and clear GROUND_SPLIT_FERRITE_BEAD_TRAP."""
    proj_copy = tmp_path / "fb_proj"
    proj_with_fb = tmp_path / "fb_proj_with_bead"
    shutil.copytree(CASE5_PROJ.parent, proj_copy)
    epcb2 = next(proj_copy.rglob("*.epcb2"))
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    # Add an analog front-end part referencing AGND coupled to digital SPI_CS + ferrite bead FB1 bridging AGND<->GND
    patcher.add_passive_component_pcb(
        designator="R99",
        value="10k",
        package="0603",
        lcsc_id="C25804",
        mpn="0603WAF1002T5E",
        x=1120.0,
        y=220.0,
        net_a="SPI_CS",
        net_b="AGND",
    )
    patcher.add_passive_component_pcb(
        designator="FB1",
        value="600R@100MHz",
        package="0603",
        lcsc_id="C1017",
        mpn="BLM18PG601SN1",
        x=950.0,
        y=220.0,
        net_a="AGND",
        net_b="GND",
    )
    patcher.write_to_project(proj_with_fb)

    doc_before = parse_epcb2(next(proj_with_fb.rglob("*.epcb2")))
    before_codes = [f.code for f in run_preflight_audit(doc_before).findings]
    assert "GROUND_SPLIT_FERRITE_BEAD_TRAP" in before_codes

    # Plan auto-suggests ferrite_bead_to_0ohm!
    plan = plan_interface_expansion(proj_with_fb)
    assert any(a["type"] == "ferrite_bead_to_0ohm" and a["designator"] == "FB1" for a in plan["planned_actions"])

    out_dir = tmp_path / "fb_fixed"
    res = execute_interface_expansion(
        proj_with_fb,
        output_dir=out_dir,
        actions=[{"type": "ferrite_bead_to_0ohm", "designator": "FB1"}],
        confirmed=True,
        validate_erc_drc=False,
    )
    assert res["ok"] is True
    doc_after = parse_epcb2(res["output_epcb2"])
    after_codes = [f.code for f in run_preflight_audit(doc_after).findings]
    assert "GROUND_SPLIT_FERRITE_BEAD_TRAP" not in after_codes


def test_interface_swap_net_pair_updates_pads_and_reroutes(tmp_path: Path) -> None:
    """swap_net_pair must cleanly swap two pins on a component and reroute both nets."""
    from rf_pilot.engine.preflight import _match_pad_to_comp

    out_dir = tmp_path / "swap_out"
    doc0 = parse_epcb2(CASE3_USB.parent / "pcb" / "PCB1.epcb2")
    p2c0 = _match_pad_to_comp(doc0)
    u1 = next(c for c in doc0.components.values() if (c.designator or "").startswith("U1"))
    u1_des = u1.designator or "U1_STM32H7"
    u1_dp = next(p for p in doc0.pads.values() if p2c0.get(p.id) == u1.id and p.net_name == "USB_DP")
    u1_dm = next(p for p in doc0.pads.values() if p2c0.get(p.id) == u1.id and p.net_name == "USB_DM")

    res = execute_interface_expansion(
        CASE3_USB,
        output_dir=out_dir,
        actions=[{"type": "swap_net_pair", "designator": u1_des, "pin_a": str(u1_dp.num), "pin_b": str(u1_dm.num)}],
        confirmed=True,
        validate_erc_drc=False,
    )
    assert res["ok"] is True
    doc1 = parse_epcb2(res["output_epcb2"])
    p2c1 = _match_pad_to_comp(doc1)
    u1_new = next(c for c in doc1.components.values() if c.designator == u1_des)
    p_a_new = next(p for p in doc1.pads.values() if p2c1.get(p.id) == u1_new.id and str(p.num) == str(u1_dp.num))
    p_b_new = next(p for p in doc1.pads.values() if p2c1.get(p.id) == u1_new.id and str(p.num) == str(u1_dm.num))
    assert p_a_new.net_name == "USB_DM"
    assert p_b_new.net_name == "USB_DP"


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro CLI not installed")
def test_live_inline_esd_and_can_bus_expansion_with_drc(tmp_path: Path) -> None:
    """LIVE EasyEDA Pro E2E: Inline USBLC6-2SC6 ESD on USB (0 ESD order issues) + CAN bus 120Ω coupled expansion."""
    # 1. Inline ESD on Case 3 USB
    esd_dir = tmp_path / "esd_out"
    res_esd = execute_interface_expansion(
        CASE3_USB,
        output_dir=esd_dir,
        actions=[{"type": "insert_esd_tvs", "tvs_part": "USBLC6-2SC6", "protected_nets": ["USB_DP", "USB_DM"]}],
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res_esd["ok"] is True
    assert res_esd["esd_order_issues"] == 0
    assert res_esd["validation"]["pcb_format_errors"] == 0
    assert res_esd["validation"]["format_ok"] is True
    assert res_esd["validation"]["drc_ran"] is True
    assert res_esd["validation"]["drc_clearance"] == 0

    # 2. CAN Bus expansion on Case 5 (proves BoardConstraintSet auto-discovers CAN_H/CAN_L at 120Ω!)
    can_dir = tmp_path / "can_out"
    res_can = execute_interface_expansion(
        CASE5_PROJ,
        output_dir=can_dir,
        actions=[{"type": "expand_bus_interface", "bus": "CAN", "tx_net": "CAN_TX", "rx_net": "CAN_RX"}],
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res_can["ok"] is True
    act0 = res_can["actions_executed"][0]
    assert act0["constraint_discovered_zdiff_ohm"] == pytest.approx(120.0, abs=1.0)
    assert res_can["validation"]["pcb_format_errors"] == 0
    assert res_can["validation"]["sch_format_errors"] == 0
    assert res_can["validation"]["format_ok"] is True
    assert res_can["validation"]["drc_ran"] is True
    assert res_can["validation"]["drc_clearance"] == 0


def test_2layer_to_4layer_guards_multilayer_and_hitl(tmp_path: Path) -> None:
    """Already 4-layer board must return ALREADY_MULTILAYER; 2-layer board with confirmed=False must not write disk."""
    guard = plan_2layer_to_4layer_upgrade(CASE5_PROJ)
    assert guard["ok"] is False
    assert guard["status"] == "ALREADY_MULTILAYER"

    proj_2l = _make_2layer_project_from_case(CASE5_PROJ.parent, tmp_path / "src_2l")
    dry_dir = tmp_path / "dry_4l"
    res = execute_2layer_to_4layer_upgrade(proj_2l, output_dir=dry_dir, confirmed=False)
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["applied"] is False
    assert not dry_dir.exists()
    assert res["upgrade_plan"]["rf_50ohm_width_2l_mil"] > 60.0
    assert res["upgrade_plan"]["rf_50ohm_width_4l_mil"] < 12.0


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro CLI not installed")
def test_live_2layer_to_4layer_upgrade_with_drc(tmp_path: Path) -> None:
    """LIVE EasyEDA Pro E2E: Upgrade 2-layer board -> 4-layer JLC04161H-3313 with L15 GND, L17 PWR, 0 DRC errors."""
    proj_2l = _make_2layer_project_from_case(CASE5_PROJ.parent, tmp_path / "live_src_2l")
    out_dir = tmp_path / "live_out_4l"
    res = execute_2layer_to_4layer_upgrade(
        proj_2l,
        output_dir=out_dir,
        stackup_name="JLC04161H-3313",
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res["ok"] is True
    assert res["status"] == "APPLIED"
    s = res["summary"]
    assert s["copper_layers_before"] == 2
    assert s["copper_layers_after"] == 4
    assert s["inner_gnd_layer"] == 15
    assert s["inner_pwr_layer"] == 17
    assert s["hs_ref_gnd_coverage_after_pct"] >= 95.0
    assert s["gnd_plane_vias_added"] >= 1
    assert res["validation"]["pcb_format_errors"] == 0
    assert res["validation"]["format_ok"] is True
    assert res["validation"]["drc_ran"] is True
    assert res["validation"]["drc_clearance"] == 0
    assert Path(res["deliverables"]["eco_md"]).exists()
    assert Path(res["deliverables"]["report_html"]).exists()
