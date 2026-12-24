"""Unit and live E2E tests for reusable Cross-Package / Cross-Architecture MCU Upgrade Engine (MCP Tool #22)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch
from rf_pilot.cli import main as cli_main
from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.cross_pkg_upgrade import upgrade_mcu_cross_package
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.mcp_server import mcp, upgrade_mcu_cross_package_json


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_PROJ = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "full_board_reshape_4layer.eprj3"


def test_cross_pkg_upgrade_confirmation_gate_and_plan(tmp_path: Path) -> None:
    """confirmed=False must perform read-only analysis with zero disk writes."""
    out_dir = tmp_path / "dry_out"
    res = upgrade_mcu_cross_package(
        CASE5_PROJ,
        target_mcu="ESP32-S3-WROOM-1-N16R8",
        output_dir=out_dir,
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["applied"] is False
    assert res["needs_confirmation"] is True
    assert not out_dir.exists()
    plan = res["upgrade_plan"]
    assert "ESP32-S3-WROOM-1-N16R8" in plan["target_mcu"]
    assert plan["new_component_count"] == 29
    assert len(plan["pin_migration_table"]) >= 8
    assert "BOARD_USER_LED_GPIO" in res["board_pins_draft_h"]
    assert "GPIO35, GPIO36, GPIO37" in res["board_pins_draft_h"]


def test_cross_pkg_upgrade_rejects_narrow_board_when_expand_disabled(tmp_path: Path) -> None:
    """allow_board_expand=False must refuse a board physically narrower than the target wireless module."""
    out_dir = tmp_path / "narrow_out"
    res = upgrade_mcu_cross_package(
        CASE5_PROJ,
        target_mcu="ESP32-S3-WROOM-1-N16R8",
        output_dir=out_dir,
        allow_board_expand=False,
        confirmed=False,
    )
    assert res["ok"] is False
    assert res["status"] == "BOARD_TOO_SMALL_REQUIRES_EXPANSION"
    assert res["applied"] is False
    assert not out_dir.exists()


def test_cross_pkg_upgrade_mcp_cli_agent_wiring(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Verify Tool #22 wiring across FastMCP, Agent Orchestrator, and CLI dry-run."""
    tool_names = [t.name for t in mcp._tool_manager.list_tools()]
    assert "upgrade_mcu_cross_package" in tool_names
    assert len(tool_names) == 29
    assert "upgrade_mcu_cross_package" in [s["function"]["name"] for s in TOOL_SCHEMAS]
    assert "upgrade_mcu_cross_package" in _default_tool_dispatch()
    assert "upgrade_mcu_cross_package" in SYSTEM_PROMPT

    out_dir = tmp_path / "cli_dry"
    rc = cli_main(
        [
            "upgrade-mcu",
            str(CASE5_PROJ),
            "--target",
            "ESP32-S3-WROOM-1-N16R8",
            "--out",
            str(out_dir),
        ]
    )
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["status"] == "CONFIRMATION_REQUIRED"
    assert not out_dir.exists()

    mcp_res = upgrade_mcu_cross_package_json(
        project_path=str(CASE5_PROJ),
        target_mcu="ESP32-S3-WROOM-1-N16R8",
        output_dir=str(out_dir),
        confirmed=False,
    )
    assert mcp_res["ok"] is True
    assert mcp_res["status"] == "CONFIRMATION_REQUIRED"


def test_footprint_multilayer_slot_expansion_and_move(tmp_path: Path) -> None:
    """Verify parse_epcb2 expands footprint layerId=12 NPTH/Slot FILLs and move_component transforms them."""
    epcb2 = tmp_path / "slot_test.epcb2"
    lines = [
        '{"type":"DOCHEAD","ticket":1}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_usb_slot","updateTime":1}|',
        '{"type":"META","ticket":2,"id":"META"}||{"title":"USB_SLOT_FP"}|',
        '{"type":"PAD","ticket":3,"id":"e1"}||{"netName":"","layerId":1,"num":"1","centerX":-50,"centerY":50,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":40}}|',
        '{"type":"FILL","ticket":4,"id":"e40"}||{"groupId":0,"netName":"","layerId":12,"width":0.1,"fillStyle":"SOLID","path":[["CIRCLE",-100,40,14]],"locked":false,"zIndex":1}|',
        '{"type":"DOCHEAD","ticket":10}||{"docType":"PCB","client":"test","uuid":"pcb_slot","updateTime":2}|',
        '{"type":"LAYER","ticket":11,"id":"[\\"LAYER\\",1]"}||{"layerType":"TOP","layerName":"Top Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":12,"id":"[\\"LAYER\\",2]"}||{"layerType":"BOTTOM","layerName":"Bottom Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":13,"id":"[\\"LAYER\\",12]"}||{"layerType":"MULTI","layerName":"Multi-Layer","use":true,"show":true,"locked":false}|',
        '{"type":"COMPONENT","ticket":14,"id":"comp1"}||{"layerId":1,"x":500,"y":200,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":15,"id":"a1"}||{"parentId":"comp1","key":"Designator","value":"USB1"}|',
        '{"type":"ATTR","ticket":16,"id":"a2"}||{"parentId":"comp1","key":"Footprint","value":"fp_usb_slot"}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    doc = parse_epcb2(epcb2)
    slot_fills = [fl for fl in doc.fills.values() if fl.layer_id == 12 and fl.id.startswith("comp1")]
    assert len(slot_fills) == 1
    assert slot_fills[0].path == [["CIRCLE", 400.0, 240.0, 14.0]]

    patcher = SafeEpcb2Patcher(doc)
    comp = doc.components["comp1"]
    patcher.move_component(comp, 900.0, 300.0, new_angle=90.0)
    # Local (-100, 40) rotated +90 deg -> (-40, -100) + (900, 300) = (860, 200)
    assert slot_fills[0].path == [["CIRCLE", 860.0, 200.0, 14.0]]


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro (lceda-pro) not installed")
def test_cross_pkg_upgrade_live_e2e_esp32_s3(tmp_path: Path) -> None:
    """Live E2E verification: upgrade Case 5 4-layer project to ESP32-S3-WROOM-1-N16R8 with 0 ERC, 0 DRC, 0 Preflight."""
    out_dir = tmp_path / "live_esp32_s3"
    res = upgrade_mcu_cross_package(
        CASE5_PROJ,
        target_mcu="ESP32-S3-WROOM-1-N16R8",
        output_dir=out_dir,
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res["ok"] is True
    assert res["status"] == "APPLIED"
    assert res["summary"]["components_placed"] == 29
    assert res["summary"]["pcb_components_imported"] == 29
    assert res["summary"]["routability_pct"] == 100.0
    assert res["summary"]["unrouted_nets"] == []
    assert res["validation"]["format_ok"] is True
    assert res["validation"]["sch_format_errors"] == 0
    assert res["validation"]["pcb_format_errors"] == 0
    assert res["validation"]["erc_passed"] is True
    assert res["validation"]["erc_errors"] == 0
    assert res["validation"]["drc_ran"] is True
    assert res["validation"]["drc_passed"] is True
    assert res["validation"]["drc_clearance"] == 0
    assert res["validation"]["drc_total"] == 0
    assert res["preflight"]["critical_count"] == 0
    assert res["preflight"]["warning_count"] == 0
    # Verify BOTH differential pairs were auto-discovered via BoardConstraintSet, tightly coupled at ~90Ω,
    # length-matched via 45° serpentine, had 0 missing return GND vias, clean silkscreen, & auditable self-heal rounds!
    diff_pairs = res["summary"].get("diff_pairs") or []
    assert len(diff_pairs) == 2, f"Expected 2 coupled diff pairs, got {diff_pairs}"
    for dp in diff_pairs:
        assert 85.0 <= dp["est_zdiff_ohm"] <= 95.0, f"Unexpected Zdiff: {dp}"
        assert dp["skew_mil"] <= 20.0, f"Diff pair skew too high after serpentine: {dp}"
    diff_audit = res["summary"].get("diff_pair_audit") or []
    assert len(diff_audit) == 2, f"Expected 2 diff_pair_audit entries, got {diff_audit}"
    for da in diff_audit:
        assert da["missing_return_vias"] == 0, f"Diff pair still missing return GND via: {da}"
        assert da["skew_mil"] <= 20.0, f"Post-repour diff skew too high: {da}"
    silk = res["summary"].get("silkscreen") or {}
    assert silk.get("remaining_pad_overlaps") == 0, f"Silkscreen still overlaps pads: {silk}"
    assert silk.get("remaining_out_of_board") == 0, f"Silkscreen out of board: {silk}"
    assert len(res.get("self_heal_rounds") or []) >= 3
    assert len((res["summary"].get("constraints") or {}).get("diff_pairs") or []) == 2
    for key in ("bom_csv", "board_pins_h", "eco_md", "report_html"):
        assert Path(res["deliverables"][key]).is_file()
    assert Path(res["output_eprj3"]).is_file()

    # Verify native BOARD_OUTLINE POLY exists, ALL 4 copper layers have pours (L1/L2/L15/L17), & silkscreen stays inside!
    final_doc = parse_epcb2(res["output_epcb2"])
    pour_layers = {p.layer_id for p in final_doc.pours.values()}
    assert {1, 2}.issubset(pour_layers), f"Expected Top/Bottom GND pours, got layers {pour_layers}"
    assert len(pour_layers) >= 4
    outline_polys = [
        r.data
        for r in final_doc.compacted_records.values()
        if r.rec_type == "POLY" and isinstance(r.data, dict) and r.data.get("polyType") == "BOARD_OUTLINE"
    ]
    assert len(outline_polys) == 1
    bw_mil = res["summary"]["new_board_mm"][0] / 0.0254
    bh_mil = res["summary"]["new_board_mm"][1] / 0.0254
    for r in final_doc.compacted_records.values():
        if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("key") == "Designator":
            x_v, y_v = r.data.get("x"), r.data.get("y")
            if x_v is not None and y_v is not None:
                assert 0.0 <= float(x_v) <= bw_mil + 20.0, f"Designator out of X bounds: {r.data}"
                assert 0.0 <= float(y_v) <= bh_mil + 20.0, f"Designator out of Y bounds: {r.data}"


def test_preflight_auto_catches_uncoupled_and_skewed_diff_pair(tmp_path: Path) -> None:
    """Preflight must auto-discover differential pairs and flag uncoupled separation & >50 mil length skew."""
    from rf_pilot.engine.preflight import discover_differential_pairs, run_preflight_audit

    epcb2 = tmp_path / "bad_diff.epcb2"
    lines = [
        '{"type":"DOCHEAD","ticket":1}||{"docType":"PCB","client":"test","uuid":"pcb_bad_diff","updateTime":1}|',
        '{"type":"LAYER","ticket":2,"id":"[\\"LAYER\\",1]"}||{"layerType":"TOP","layerName":"Top Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":3,"id":"[\\"LAYER\\",2]"}||{"layerType":"BOTTOM","layerName":"Bottom Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":4,"id":"[\\"LAYER\\",15]"}||{"layerType":"INNER","layerName":"Inner1","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER_PHYS","ticket":5,"id":"[\\"LAYER_PHYS\\",1]"}||{"thickness":0.035}|',
        '{"type":"LAYER_PHYS","ticket":6,"id":"[\\"LAYER_PHYS\\",15]"}||{"thickness":0.0152}|',
        '{"type":"LAYER_PHYS","ticket":7,"id":"[\\"LAYER_PHYS\\",\\"DIELECTRIC_1_15\\"]"}||{"thickness":0.0994,"er":4.2}|',
        '{"type":"POLY","ticket":8,"id":"bd"}||{"layerId":11,"polyType":"BOARD_OUTLINE","path":[[0,0,"L",1200,0,1200,800,0,800,0,0]]}|',
        '{"type":"PAD","ticket":10,"id":"p1"}||{"netName":"USB_D_P","layerId":1,"num":"1","centerX":100,"centerY":300,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":11,"id":"p2"}||{"netName":"USB_D_P","layerId":1,"num":"2","centerX":900,"centerY":300,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":12,"id":"n1"}||{"netName":"USB_D_N","layerId":1,"num":"3","centerX":100,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":13,"id":"n2"}||{"netName":"USB_D_N","layerId":1,"num":"4","centerX":900,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        # Route USB_D_P straight (800 mil) and USB_D_N 200 mil away with detour (1000 mil -> 200 mil skew!)
        '{"type":"LINE","ticket":20,"id":"lp1"}||{"netName":"USB_D_P","layerId":1,"startX":100,"startY":300,"endX":900,"endY":300,"width":7.5}|',
        '{"type":"LINE","ticket":21,"id":"ln1"}||{"netName":"USB_D_N","layerId":1,"startX":100,"startY":500,"endX":500,"endY":500,"width":7.5}|',
        '{"type":"LINE","ticket":22,"id":"ln2"}||{"netName":"USB_D_N","layerId":1,"startX":500,"startY":500,"endX":500,"endY":600,"width":7.5}|',
        '{"type":"LINE","ticket":23,"id":"ln3"}||{"netName":"USB_D_N","layerId":1,"startX":500,"startY":600,"endX":900,"endY":600,"width":7.5}|',
        '{"type":"LINE","ticket":24,"id":"ln4"}||{"netName":"USB_D_N","layerId":1,"startX":900,"startY":600,"endX":900,"endY":500,"width":7.5}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(epcb2)
    pairs = discover_differential_pairs(doc)
    assert any(p == "USB_D_P" and n == "USB_D_N" for p, n, _ in pairs)
    rep = run_preflight_audit(doc)
    codes = {f.code for f in rep.findings}
    assert "DIFF_PAIR_UNCOUPLED" in codes
    assert "DIFF_PAIR_LENGTH_SKEW" in codes


def test_coupled_diff_pair_router_and_45deg_serpentine_unit(tmp_path: Path) -> None:
    """Unit test: coupled 90Ω router + 45°-chamfered serpentine length matching brings skew <= 20 mil with 0 preflight defects."""
    from rf_pilot.engine.layout_router import (
        PhysicsAwareAStarRouter,
        commit_route_to_doc_and_patcher,
        tune_diff_pair_length_serpentine,
    )
    from rf_pilot.engine.preflight import _check_differential_pairs

    epcb2 = tmp_path / "coupled_serp.epcb2"
    lines = [
        '{"type":"DOCHEAD","ticket":1}||{"docType":"PCB","client":"test","uuid":"pcb_serp","updateTime":1}|',
        '{"type":"LAYER","ticket":2,"id":"[\\"LAYER\\",1]"}||{"layerId":1,"layerType":"TOP","layerName":"Top Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":3,"id":"[\\"LAYER\\",2]"}||{"layerId":2,"layerType":"BOTTOM","layerName":"Bottom Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":4,"id":"[\\"LAYER\\",15]"}||{"layerId":15,"layerType":"SIGNAL","layerName":"Inner1_GND","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":5,"id":"[\\"LAYER\\",17]"}||{"layerId":17,"layerType":"SIGNAL","layerName":"Inner2_PWR","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":6,"id":"[\\"LAYER\\",50]"}||{"layerId":50,"layerType":"SUBSTRATE","layerName":"Prepreg_3313","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":7,"id":"[\\"LAYER\\",51]"}||{"layerId":51,"layerType":"SUBSTRATE","layerName":"Core_FR4","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":8,"id":"[\\"LAYER\\",52]"}||{"layerId":52,"layerType":"SUBSTRATE","layerName":"Prepreg_3313_Bot","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER_PHYS","ticket":9,"id":"[\\"LAYER_PHYS\\",1]"}||{"material":"COPPER","thickness":1.378,"permittivity":null,"lossTangent":null,"zIndex":1}|',
        '{"type":"LAYER_PHYS","ticket":10,"id":"[\\"LAYER_PHYS\\",50]"}||{"material":"FR4_3313","thickness":3.913,"permittivity":4.1,"lossTangent":0.02,"zIndex":2}|',
        '{"type":"LAYER_PHYS","ticket":11,"id":"[\\"LAYER_PHYS\\",15]"}||{"material":"COPPER","thickness":0.598,"permittivity":null,"lossTangent":null,"zIndex":3}|',
        '{"type":"LAYER_PHYS","ticket":12,"id":"[\\"LAYER_PHYS\\",51]"}||{"material":"FR4_CORE","thickness":49.8,"permittivity":4.5,"lossTangent":0.02,"zIndex":4}|',
        '{"type":"LAYER_PHYS","ticket":13,"id":"[\\"LAYER_PHYS\\",17]"}||{"material":"COPPER","thickness":0.598,"permittivity":null,"lossTangent":null,"zIndex":5}|',
        '{"type":"LAYER_PHYS","ticket":14,"id":"[\\"LAYER_PHYS\\",52]"}||{"material":"FR4_3313","thickness":3.913,"permittivity":4.1,"lossTangent":0.02,"zIndex":6}|',
        '{"type":"LAYER_PHYS","ticket":15,"id":"[\\"LAYER_PHYS\\",2]"}||{"material":"COPPER","thickness":1.378,"permittivity":null,"lossTangent":null,"zIndex":7}|',
        '{"type":"POLY","ticket":16,"id":"bd"}||{"layerId":11,"polyType":"BOARD_OUTLINE","path":[[0,0,"L",1200,0,1200,800,0,800,0,0]]}|',
        '{"type":"POUR","ticket":17,"id":"gnd15"}||{"netName":"GND","layerId":15,"path":[[20,20,"L",1180,20,1180,780,20,780,20,20]]}|',
        '{"type":"COMPONENT","ticket":18,"id":"c1"}||{"layerId":1,"x":150,"y":400,"angle":0,"locked":false}|',
        '{"type":"COMPONENT","ticket":19,"id":"c2"}||{"layerId":1,"x":950,"y":550,"angle":0,"locked":false}|',
        '{"type":"PAD","ticket":20,"id":"c1e1"}||{"netName":"USB_P","layerId":1,"num":"1","centerX":150,"centerY":415,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":21,"id":"c1e2"}||{"netName":"USB_N","layerId":1,"num":"2","centerX":150,"centerY":385,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":22,"id":"c2e1"}||{"netName":"USB_P","layerId":1,"num":"1","centerX":950,"centerY":565,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":23,"id":"c2e2"}||{"netName":"USB_N","layerId":1,"num":"2","centerX":950,"centerY":535,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # 1. Test full coupled A* 45° diff-pair router on clean board
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, min_clearance_mil=6.0)
    res = router.route_diff_pair_coupled("USB_P", "USB_N", patcher, target_zdiff_ohm=90.0, layer_id=1)
    assert res["routed"] is True
    assert 85.0 <= res["est_zdiff_ohm"] <= 95.0
    assert res["skew_mil"] <= 20.0
    assert _check_differential_pairs(doc) == []

    # 2. Test deterministic 45° serpentine length-matching on an explicit 80 mil skew pair
    doc2 = parse_epcb2(epcb2)
    patcher2 = SafeEpcb2Patcher(doc2)
    commit_route_to_doc_and_patcher(
        doc2,
        patcher2,
        {
            "segments": [
                {"net": "USB_P", "layer": 1, "start_x": 150.0, "start_y": 415.0, "end_x": 950.0, "end_y": 415.0, "width_mil": 7.38},
                {"net": "USB_N", "layer": 1, "start_x": 150.0, "start_y": 400.62, "end_x": 950.0, "end_y": 400.62, "width_mil": 7.38},
                {"net": "USB_N", "layer": 1, "start_x": 950.0, "start_y": 400.62, "end_x": 950.0, "end_y": 320.62, "width_mil": 7.38},
            ],
            "vias": [],
        },
    )
    serp = tune_diff_pair_length_serpentine(doc2, patcher2, "USB_P", "USB_N", max_skew_mil=20.0, pair_gap_mil=7.0)
    assert serp["applied"] is True
    assert serp["waves_added"] >= 1
    assert serp["skew_before_mil"] == pytest.approx(80.0, abs=0.5)
    assert serp["skew_after_mil"] <= 10.0
    assert _check_differential_pairs(doc2) == []
