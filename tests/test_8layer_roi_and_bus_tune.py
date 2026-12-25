"""Tests for 8-layer signal-layer discovery, ROI & locked-core-zone A* routing,
picosecond bus delay tuning, MCP tools #30/#31, Agent schemas, and CLI subcommands.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest
from shapely.geometry import LineString, box

from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch
from rf_pilot.cli import main as cli_main
from rf_pilot.engine.layout_router import (
    PhysicsAwareAStarRouter,
    discover_signal_routing_layers,
    relocate_and_route_pcb,
    tune_bus_group_delay,
)
from rf_pilot.engine.pmic_audit import build_locked_core_union
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.mcp_server import (
    mcp,
    mcp_audit_highspeed_bus_and_pmic,
    mcp_relocate_and_route_pcb,
    mcp_tune_bus_group_delay,
)


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 16.0, h: float = 16.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_path(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _stackup_8layer_sig_pwr_records(
    *,
    core_thickness_mil: float = 10.0,
    prepreg_thickness_mil: float = 4.0,
    er: float = 4.2,
) -> list[str]:
    """Build 8-layer stackup: L1 / L15-GND / L16-SIG / L17-PWR / L18-GND / L19-SIG / L20-PWR / L2."""
    copper_defs = [
        (1, "TOP", "TopLayer", 1.378),
        (15, "PLANE", "L15-GND", 0.689),
        (16, "SIGNAL", "L16-SIG", 0.689),
        (17, "PLANE", "L17-PWR", 0.689),
        (18, "PLANE", "L18-GND", 0.689),
        (19, "SIGNAL", "L19-SIG", 0.689),
        (20, "PLANE", "L20-PWR", 0.689),
        (2, "BOTTOM", "BottomLayer", 1.378),
    ]
    sub_gaps = [
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
        core_thickness_mil,
        prepreg_thickness_mil,
    ]
    recs: list[str] = []
    ticket = 1
    z_idx = 100
    for idx, (lid, ltype, lname, cu_thk) in enumerate(copper_defs):
        recs.append(_rec("LAYER", json.dumps(["LAYER", lid]), ticket, {"layerType": ltype, "layerName": lname, "use": True}))
        ticket += 1
        recs.append(
            _rec("LAYER_PHYS", json.dumps(["LAYER_PHYS", lid]), ticket, {"material": "CU", "thickness": cu_thk, "zIndex": z_idx})
        )
        ticket += 1
        z_idx += 10
        if idx < len(sub_gaps):
            sub_id = 361 + idx
            recs.append(
                _rec("LAYER", json.dumps(["LAYER", sub_id]), ticket, {"layerType": "SUBSTRATE", "layerName": f"SUB{idx+1}", "use": True})
            )
            ticket += 1
            recs.append(
                _rec(
                    "LAYER_PHYS",
                    json.dumps(["LAYER_PHYS", sub_id]),
                    ticket,
                    {"material": "FR4", "thickness": sub_gaps[idx], "permittivity": er, "zIndex": z_idx},
                )
            )
            ticket += 1
            z_idx += 10
    return recs


def _board_outline_records(x0: float, y0: float, x1: float, y1: float, start_ticket: int = 90) -> list[str]:
    return [
        _rec("LAYER", '["LAYER",11]', start_ticket, {"layerType": "OUTLINE", "layerName": "BoardOutLine", "use": True}),
        _rec(
            "POLY",
            "bo_outline",
            start_ticket + 1,
            {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 8.0, "path": _rect_path(x0, y0, x1, y1)},
        ),
    ]


def _build_8layer_eprj3(
    proj_dir: Path,
    *,
    extra_records: list[str] | None = None,
    width_mil: float = 2000.0,
    height_mil: float = 1200.0,
) -> Path:
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "demo_8l.eprj3").write_text('{"name":"demo_8l"}\n', encoding="utf-8")
    recs = (
        ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"demo-8l","client":"test"}|']
        + _stackup_8layer_sig_pwr_records()
        + _board_outline_records(0.0, 0.0, width_mil, height_mil)
        + [
            # Solid reference planes on L15 (GND), L17 (VCC3V3_SYS), L18 (GND), L20 (VDD_1V8)
            _rec("POUR", "pour_l15_gnd", 200, {"netName": "GND", "layerId": 15, "path": _rect_path(10, 10, width_mil - 10, height_mil - 10)}),
            _rec("POUR", "pour_l17_pwr", 201, {"netName": "VCC3V3_SYS", "layerId": 17, "path": _rect_path(10, 10, width_mil - 10, height_mil - 10)}),
            _rec("POUR", "pour_l18_gnd", 202, {"netName": "GND", "layerId": 18, "path": _rect_path(10, 10, width_mil - 10, height_mil - 10)}),
            _rec("POUR", "pour_l20_pwr", 203, {"netName": "VDD_1V8", "layerId": 20, "path": _rect_path(10, 10, width_mil - 10, height_mil - 10)}),
        ]
        + (extra_records or [])
    )
    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(recs) + "\n", encoding="utf-8")
    return proj_dir


def test_discover_signal_routing_layers_8layer(tmp_path: Path) -> None:
    proj = _build_8layer_eprj3(tmp_path / "sig_layers_proj")
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")

    routable = discover_signal_routing_layers(doc)
    assert routable == [1, 16, 19, 2]
    for plane_lid in (15, 17, 18, 20):
        assert plane_lid not in routable


def test_astar_roi_and_locked_core_zone_detours_on_l16(tmp_path: Path) -> None:
    # Block L1, L2, and L19 in the middle corridor so A* auto-layer routing must traverse L16
    # while detouring around the locked BGA zone rectangle.
    extra = [
        _rec("PAD", "sig_a", 210, _pad_dict("HS_CLK", 1, "1", 250.0, 500.0)),
        _rec("PAD", "sig_b", 211, _pad_dict("HS_CLK", 1, "2", 950.0, 500.0)),
        _rec(
            "REGION",
            "ko_l1",
            220,
            {"layerId": 1, "regionType": "PROHIBIT", "name": "KO_L1", "prohibitTypes": ["TRACK"], "path": _rect_path(380, 100, 820, 900)},
        ),
        _rec(
            "REGION",
            "ko_l2",
            221,
            {"layerId": 2, "regionType": "PROHIBIT", "name": "KO_L2", "prohibitTypes": ["TRACK"], "path": _rect_path(380, 100, 820, 900)},
        ),
        _rec(
            "REGION",
            "ko_l19",
            222,
            {"layerId": 19, "regionType": "PROHIBIT", "name": "KO_L19", "prohibitTypes": ["TRACK"], "path": _rect_path(380, 100, 820, 900)},
        ),
    ]
    proj = _build_8layer_eprj3(tmp_path / "astar_8l_proj", extra_records=extra, width_mil=1600.0, height_mil=1000.0)
    doc = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    patcher = SafeEpcb2Patcher(doc)

    locked_bga_rect = box(500.0, 420.0, 700.0, 580.0)
    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=15.0,
        routing_layers="auto",
        min_clearance_mil=6.0,
        roi_bbox=(180.0, 220.0, 1020.0, 780.0),
        locked_zones=[locked_bga_rect],
    )
    assert router.routing_layers == [1, 16, 19, 2]

    res = router.route_net_steiner("HS_CLK", patcher, trace_width_mil=6.0, high_speed=True)
    assert res["routed"] is True
    assert 16 in res["layers_used"]
    assert res["segments"]

    # Every routed segment must stay inside ROI and have ZERO intersection with the locked BGA zone
    for seg in res["segments"]:
        ls = LineString([(seg["start_x"], seg["start_y"]), (seg["end_x"], seg["end_y"])])
        assert not ls.intersects(locked_bga_rect)
        assert 175.0 <= min(seg["start_x"], seg["end_x"]) and max(seg["start_x"], seg["end_x"]) <= 1025.0
        assert 215.0 <= min(seg["start_y"], seg["end_y"]) and max(seg["start_y"], seg["end_y"]) <= 785.0


def test_relocate_auto_lock_core_zones_blocks_bga_and_zone_entry(tmp_path: Path) -> None:
    extra = [
        _rec(
            "COMPONENT",
            "u_bga",
            210,
            {
                "layerId": 1,
                "x": 600.0,
                "y": 500.0,
                "angle": 0,
                "attrs": {"Designator": "U1", "DeviceName": "RK3566", "3D Model Title": "FBGA636_L15.0-W15.0"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","u_bga","A1","b1"]', 211, {"padNet": "VDD_CPU"}),
        _rec("PAD_NET", '["PAD_NET","u_bga","A2","b2"]', 212, {"padNet": "GND"}),
        _rec(
            "COMPONENT",
            "c_dec",
            220,
            {
                "layerId": 1,
                "x": 1400.0,
                "y": 250.0,
                "angle": 0,
                "attrs": {"Designator": "C1", "DeviceName": "100nF", "Footprint": "0402"},
            },
        ),
        _rec("PAD", "c1_p1", 221, _pad_dict("VCC3V3_SYS", 1, "1", 1380.0, 250.0)),
        _rec("PAD", "c1_p2", 222, _pad_dict("GND", 1, "2", 1420.0, 250.0)),
    ]
    proj = _build_8layer_eprj3(tmp_path / "lock_guard_proj", extra_records=extra, width_mil=1800.0, height_mil=1000.0)

    res = relocate_and_route_pcb(
        proj,
        component_moves=[
            {"designator": "U1", "x": 750.0, "y": 500.0},
            {"designator": "C1", "x": 600.0, "y": 500.0},
        ],
        routing_layers="auto",
        roi_bbox=[200.0, 100.0, 1600.0, 900.0],
        auto_lock_core_zones=True,
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    blocked_by_des = {b["designator"]: b["reason"] for b in res["blocked_moves"]}
    assert blocked_by_des["U1"] == "component_locked"
    assert blocked_by_des["C1"] == "intersects_locked_core_zone"


def _build_skewed_sdmmc_8layer_project(proj_dir: Path) -> Path:
    """Create a synthetic 8-layer board with a locked RK3566 BGA and skewed SDMMC0 bus."""
    extra = [
        # Locked BGA U1 centered at (220, 500), body ~ L12-W12 mm (~472x472 mil -> x in [-16..456], y in [264..736])
        _rec(
            "COMPONENT",
            "u_soc",
            210,
            {
                "layerId": 1,
                "x": 220.0,
                "y": 500.0,
                "angle": 0,
                "attrs": {"Designator": "U1", "DeviceName": "RK3566", "3D Model Title": "FBGA_L10.0-W10.0"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","u_soc","A1","p_cpu"]', 211, {"padNet": "VDD_CPU"}),
        _rec("PAD_NET", '["PAD_NET","u_soc","A2","p_gnd"]', 212, {"padNet": "GND"}),
        # PMIC U2 driving VDD_CPU via L1 inductor to populate PMIC/power tree for audit-bus-pmic
        _rec(
            "COMPONENT",
            "u_pmic",
            213,
            {
                "layerId": 1,
                "x": 220.0,
                "y": 900.0,
                "angle": 0,
                "attrs": {"Designator": "U2", "DeviceName": "RK809-5"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","u_pmic","1","pm1"]', 214, {"padNet": "VCC5V0_SYS"}),
        _rec("PAD_NET", '["PAD_NET","u_pmic","2","pm2"]', 215, {"padNet": "SW_CPU"}),
        _rec("PAD_NET", '["PAD_NET","u_pmic","3","pm3"]', 216, {"padNet": "GND"}),
        _rec(
            "COMPONENT",
            "l_cpu",
            217,
            {"layerId": 1, "x": 320.0, "y": 900.0, "angle": 0, "attrs": {"Designator": "L1", "DeviceName": "1uH"}},
        ),
        _rec("PAD_NET", '["PAD_NET","l_cpu","1","l1p1"]', 218, {"padNet": "SW_CPU"}),
        _rec("PAD_NET", '["PAD_NET","l_cpu","2","l1p2"]', 219, {"padNet": "VDD_CPU"}),
        # Pads for SDMMC0_D0, SDMMC0_CMD (outer L1, short) and SDMMC0_CLK (inner L16, long)
        _rec("PAD", "pad_d0_a", 230, _pad_dict("SDMMC0_D0", 1, "1", 200.0, 420.0)),
        _rec("PAD", "pad_d0_b", 231, _pad_dict("SDMMC0_D0", 1, "2", 1450.0, 420.0)),
        _rec("PAD", "pad_cmd_a", 232, _pad_dict("SDMMC0_CMD", 1, "1", 200.0, 520.0)),
        _rec("PAD", "pad_cmd_b", 233, _pad_dict("SDMMC0_CMD", 1, "2", 1500.0, 520.0)),
        _rec("PAD", "pad_clk_a", 234, _pad_dict("SDMMC0_CLK", 1, "1", 200.0, 620.0)),
        _rec("PAD", "pad_clk_b", 235, _pad_dict("SDMMC0_CLK", 1, "2", 1850.0, 620.0)),
        # SDMMC0_D0: segment inside locked BGA zone (200..360) + long open segment outside (360..1450) on L1
        _rec("LINE", "d0_locked_seg", 240, {"netName": "SDMMC0_D0", "layerId": 1, "startX": 200.0, "startY": 420.0, "endX": 360.0, "endY": 420.0, "width": 5.0}),
        _rec("LINE", "d0_open_seg", 241, {"netName": "SDMMC0_D0", "layerId": 1, "startX": 360.0, "startY": 420.0, "endX": 1450.0, "endY": 420.0, "width": 5.0}),
        # SDMMC0_CMD: 200..1500 on L1
        _rec("LINE", "cmd_locked_seg", 242, {"netName": "SDMMC0_CMD", "layerId": 1, "startX": 200.0, "startY": 520.0, "endX": 360.0, "endY": 520.0, "width": 5.0}),
        _rec("LINE", "cmd_open_seg", 243, {"netName": "SDMMC0_CMD", "layerId": 1, "startX": 360.0, "startY": 520.0, "endX": 1500.0, "endY": 520.0, "width": 5.0}),
        # SDMMC0_CLK: long inner L16 stripline trace 200..1850 with vias
        _rec("VIA", "clk_v1", 244, {"netName": "SDMMC0_CLK", "centerX": 200.0, "centerY": 620.0, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": "NORMAL"}),
        _rec("LINE", "clk_l16_seg", 245, {"netName": "SDMMC0_CLK", "layerId": 16, "startX": 200.0, "startY": 620.0, "endX": 1850.0, "endY": 620.0, "width": 5.0}),
        _rec("VIA", "clk_v2", 246, {"netName": "SDMMC0_CLK", "centerX": 1850.0, "centerY": 620.0, "holeDiameter": 8.0, "viaDiameter": 16.0, "viaType": "NORMAL"}),
    ]
    return _build_8layer_eprj3(proj_dir, extra_records=extra, width_mil=2100.0, height_mil=1200.0)


def test_tune_bus_group_delay_hitl_and_core_zone_protection(tmp_path: Path) -> None:
    proj = _build_skewed_sdmmc_8layer_project(tmp_path / "sdmmc_8l_proj")
    doc_before = parse_epcb2(proj / "pcb" / "PCB1.epcb2")
    locked_union, _ = build_locked_core_union(doc_before)
    assert not locked_union.is_empty

    # 1. Dry-run preview (confirmed=False): zero files written & true ps skew reduction preview
    dry_out = tmp_path / "tune_dry"
    preview = tune_bus_group_delay(
        proj,
        group_name="SDMMC0",
        output_dir=dry_out,
        confirmed=False,
    )
    assert preview["ok"] is True
    assert preview["status"] == "CONFIRMATION_REQUIRED"
    assert preview["applied"] is False
    assert not dry_out.exists()
    assert preview["summary"]["skew_before_ps"] > 60.0
    assert preview["summary"]["skew_after_ps"] < preview["summary"]["skew_before_ps"]
    assert preview["summary"]["locked_core_zones_count"] >= 1

    # 2. Confirmed execution: writes patched .epcb2, report_bus_tune.html, ECO.md
    real_out = tmp_path / "tune_applied"
    applied = tune_bus_group_delay(
        proj,
        group_name="SDMMC0",
        output_dir=real_out,
        confirmed=True,
        validate_erc_drc=False,
    )
    assert applied["ok"] is True
    assert applied["status"] == "APPLIED"
    assert applied["applied"] is True
    assert Path(applied["output_epcb2"]).is_file()
    assert Path(applied["report_html"]).is_file()
    assert Path(applied["eco_md"]).is_file()

    s = applied["summary"]
    assert s["skew_after_ps"] < s["skew_before_ps"]
    assert s["zero_collisions"] is True
    assert s["locked_zone_violations"] == 0

    # Verify original segments inside the locked BGA zone are 100% untouched
    doc_after = parse_epcb2(applied["output_epcb2"])
    d0_locked_after = doc_after.lines["d0_locked_seg"]
    assert (d0_locked_after.start_x, d0_locked_after.start_y, d0_locked_after.end_x, d0_locked_after.end_y) == (
        200.0,
        420.0,
        360.0,
        420.0,
    )


def test_mcp_30_31_orchestrator_31_and_cli_subcommands(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_trace.jsonl"))
    proj = _build_skewed_sdmmc_8layer_project(tmp_path / "wiring_proj")

    # 1. Verify FastMCP, TOOL_SCHEMAS, _default_tool_dispatch, and SYSTEM_PROMPT all expose 34 tools
    tool_names = [t.name for t in mcp._tool_manager.list_tools()]
    assert len(tool_names) == 34
    assert "audit_highspeed_bus_and_pmic" in tool_names
    assert "tune_bus_group_delay" in tool_names

    schema_names = {s["function"]["name"] for s in TOOL_SCHEMAS}
    assert len(TOOL_SCHEMAS) == 34
    assert {"audit_highspeed_bus_and_pmic", "tune_bus_group_delay"}.issubset(schema_names)

    dispatch = _default_tool_dispatch()
    assert len(dispatch) == 34
    assert set(dispatch.keys()) == schema_names

    assert "audit_highspeed_bus_and_pmic" in SYSTEM_PROMPT
    assert "tune_bus_group_delay" in SYSTEM_PROMPT
    assert "auto_lock_core_zones" in SYSTEM_PROMPT

    # 2. Verify MCP Tool #30 (audit_highspeed_bus_and_pmic)
    res_30 = json.loads(mcp_audit_highspeed_bus_and_pmic(project_path=str(proj)))
    assert res_30["ok"] is True
    assert res_30["copper_layer_count"] == 8
    assert res_30["summary"]["bus_group_count"] >= 1
    assert res_30["summary"]["pmic_count"] >= 1
    assert res_30["summary"]["locked_core_zone_count"] >= 1
    assert "bus_timing" in res_30 and "pmic_power" in res_30

    # 3. Verify MCP Tool #31 (tune_bus_group_delay) HITL gate
    res_31_dry = json.loads(mcp_tune_bus_group_delay(project_path=str(proj), group_name="SDMMC0", confirmed=False))
    assert res_31_dry["ok"] is True
    assert res_31_dry["status"] == "CONFIRMATION_REQUIRED"

    # Also verify relocate_and_route_pcb MCP wrapper accepts roi_bbox & auto_lock_core_zones
    res_21 = json.loads(
        mcp_relocate_and_route_pcb(
            project_path=str(proj),
            component_moves=[{"designator": "U1", "x": 400.0, "y": 500.0}],
            roi_bbox=[100.0, 100.0, 1800.0, 1000.0],
            auto_lock_core_zones=True,
            confirmed=False,
        )
    )
    assert res_21["ok"] is True
    assert res_21["blocked_moves"][0]["reason"] == "component_locked"

    # 4. Verify CLI `audit-bus-pmic` and `tune-bus` subcommands
    capsys.readouterr()
    rc_audit = cli_main(["audit-bus-pmic", str(proj), "--rail-current", "VDD_CPU=3.5", "--max-skew", "SDMMC0=50"])
    assert rc_audit == 0
    cli_audit_out = json.loads(capsys.readouterr().out)
    assert cli_audit_out["ok"] is True
    assert cli_audit_out["summary"]["bus_group_count"] >= 1

    cli_tune_dir = tmp_path / "cli_tune_dry"
    rc_tune_dry = cli_main(["tune-bus", str(proj), "--group", "SDMMC0", "--out", str(cli_tune_dir)])
    assert rc_tune_dry == 0
    cli_dry_out = json.loads(capsys.readouterr().out)
    assert cli_dry_out["status"] == "CONFIRMATION_REQUIRED"
    assert not cli_tune_dir.exists()

    cli_tune_exec_dir = tmp_path / "cli_tune_exec"
    rc_tune_exec = cli_main(
        ["tune-bus", str(proj), "--group", "SDMMC0", "--confirm", "--out", str(cli_tune_exec_dir)]
    )
    assert rc_tune_exec == 0
    cli_exec_out = json.loads(capsys.readouterr().out)
    assert cli_exec_out["status"] == "APPLIED"
    assert Path(cli_exec_out["report_html"]).is_file()
    assert Path(cli_exec_out["eco_md"]).is_file()
