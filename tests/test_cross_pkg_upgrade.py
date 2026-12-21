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
    assert len(tool_names) == 22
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
