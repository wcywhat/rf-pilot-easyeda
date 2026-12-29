"""Comprehensive tests for Reshape HTML Reports, 20 MCP Tools, CLI & Agent HITL Workflow."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from rf_pilot import cli
from rf_pilot.agent.orchestrator import (
    SYSTEM_PROMPT,
    TOOL_SCHEMAS,
    _default_tool_dispatch,
    run_rf_agent,
)
from rf_pilot.agent.providers import ChatTurnResponse, ToolCallItem
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2
from rf_pilot.mcp_server import (
    mcp,
    mcp_evaluate_mcu_swap,
    mcp_execute_board_reshape,
    mcp_ingest_mcu_datasheet,
    mcp_plan_board_reshape,
)
from rf_pilot.report.reshape_report import (
    generate_reshape_result_html_report,
    render_reshape_plan_markdown,
)


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _sch_attr(aid: str, tk: int, cid: str, k: str, v: str, vis: bool = False) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "x": None,
            "y": None,
            "rotation": None,
            "color": None,
            "fontFamily": None,
            "fontSize": None,
            "fontWeight": None,
            "italic": None,
            "underline": None,
            "align": None,
            "value": v,
            "keyVisible": False,
            "valueVisible": vis,
            "key": k,
            "fillColor": None,
            "parentId": cid,
            "zIndex": tk,
        },
    )


def _pin_attr(aid: str, tk: int, pid: str, k: str, v: str) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "partId": "pid1",
            "groupId": "",
            "locked": False,
            "zIndex": tk,
            "parentId": pid,
            "key": k,
            "value": v,
            "keyVisible": False,
            "valueVisible": False,
            "x": None,
            "y": None,
            "rotation": 0,
            "color": None,
            "fillColor": None,
            "fontFamily": None,
            "fontSize": 9,
            "strikeout": False,
            "underline": False,
            "italic": False,
            "fontWeight": False,
            "align": "LEFT_BOTTOM",
        },
    )


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 24.0, h: float = 24.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _build_m4_sample_project(proj_dir: Path) -> Path:
    """Create a compact SCH + PCB .eprj3 fixture covering Scenario A (cost_down), B (power), and C (GPIO remap)."""
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "sch").mkdir(parents=True, exist_ok=True)
    (proj_dir / "demo_m4.eprj3").write_text('{"name":"demo_m4"}\n', encoding="utf-8")

    sym_2p = "1000000000000011"
    sym_mcu = "1000000000000012"
    fp_0603 = "2000000000000011"
    fp_mcu = "2000000000000012"
    dev_mcu = "3000000000000011"
    dev_cap = "3000000000000012"
    dev_res = "3000000000000013"

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
        _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
        _pin_attr("pa4", 9, "e2", "Pin Number", "2"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-40, -50, 40, 50], "title": ""}),
        _rec("PIN", "mp1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": 40, "y": 30, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa1", 5, "mp1", "Pin Name", "GPIO36"),
        _pin_attr("mpa2", 6, "mp1", "Pin Number", "1"),
        _rec("PIN", "mp2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 40, "y": 10, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa3", 8, "mp2", "Pin Name", "GPIO10"),
        _pin_attr("mpa4", 9, "mp2", "Pin Number", "2"),
        _rec("PIN", "mp3", 10, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": 40, "y": -10, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa5", 11, "mp3", "Pin Name", "GPIO11"),
        _pin_attr("mpa6", 12, "mp3", "Pin Number", "3"),
        _rec("PIN", "mp4", 13, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 13, "display": True, "x": -40, "y": 10, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa7", 14, "mp4", "Pin Name", "3V3"),
        _pin_attr("mpa8", 15, "mp4", "Pin Number", "4"),
        _rec("PIN", "mp5", 16, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 16, "display": True, "x": -40, "y": -10, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("mpa9", 17, "mp5", "Pin Name", "GND"),
        _pin_attr("mpa10", 18, "mp5", "Pin Number", "5"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "tags": ["芯片"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_res, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "9000000000000011", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),

        # U1 ESP32-S3 at (100, -100), pin 1 (GPIO36) at (140, -70) connected to SPI_CS
        _rec("COMPONENT", "sc_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("su1_s", 11, "sc_u1", "Symbol", sym_mcu),
        _sch_attr("su1_d", 12, "sc_u1", "Device", dev_mcu),
        _sch_attr("su1_u", 13, "sc_u1", "Unique ID", "gge101"),
        _sch_attr("su1_des", 14, "sc_u1", "Designator", "U1", vis=True),
        _sch_attr("su1_val", 15, "sc_u1", "Value", "ESP32-S3-WROOM-1-N8R8", vis=True),
        _rec("WIRE", "w_spi", 16, {"zIndex": 5}),
        _rec("LINE", "l_spi", 17, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 140, "startY": -70, "endX": 180, "endY": -70, "lineGroup": "w_spi"}),
        _sch_attr("a_spi", 18, "w_spi", "NET", "SPI_CS", vis=True),

        # C1: 10uF 10V on 12V_IN (triggers CAP_VOLTAGE_OVERSTRESS)
        _rec("COMPONENT", "sc_c1", 20, {"partId": "pid1", "x": 240, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("sc1_s", 21, "sc_c1", "Symbol", sym_2p),
        _sch_attr("sc1_d", 22, "sc_c1", "Device", dev_cap),
        _sch_attr("sc1_u", 23, "sc_c1", "Unique ID", "gge102"),
        _sch_attr("sc1_des", 24, "sc_c1", "Designator", "C1", vis=True),
        _sch_attr("sc1_val", 25, "sc_c1", "Value", "10uF", vis=True),
        _sch_attr("sc1_vr", 26, "sc_c1", "Voltage Rating", "10V"),
        _sch_attr("sc1_sp", 27, "sc_c1", "Supplier Part", "C19702"),

        # R1: 10k 0603 Extended Part (triggers cost_down P2_OPTIMIZE -> C25804)
        _rec("COMPONENT", "sc_r1", 30, {"partId": "pid1", "x": 320, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("sr1_s", 31, "sc_r1", "Symbol", sym_2p),
        _sch_attr("sr1_d", 32, "sc_r1", "Device", dev_res),
        _sch_attr("sr1_u", 33, "sc_r1", "Unique ID", "gge103"),
        _sch_attr("sr1_des", 34, "sc_r1", "Designator", "R1", vis=True),
        _sch_attr("sr1_val", 35, "sc_r1", "Value", "10kΩ", vis=True),
        _sch_attr("sr1_sp", 36, "sc_r1", "Supplier Part", "C999888"),
        _sch_attr("sr1_pc", 37, "sc_r1", "JLCPCB Part Class", "Extended Part"),
    ]
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_0603, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "fp1", 1, _pad_dict("", 1, "1", -28.0, 0.0)),
        _rec("PAD", "fp2", 2, _pad_dict("", 1, "2", 28.0, 0.0)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "mp1", 1, _pad_dict("", 1, "1", 0.0, 80.0)),
        _rec("PAD", "mp2", 2, _pad_dict("", 1, "2", 0.0, 40.0)),
        _rec("PAD", "mp3", 3, _pad_dict("", 1, "3", 0.0, 0.0)),
        _rec("PAD", "mp4", 4, _pad_dict("", 1, "4", -80.0, 40.0)),
        _rec("PAD", "mp5", 5, _pad_dict("", 1, "5", -80.0, -40.0)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_m4_01", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("POLY", "bo", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 2000, 1400)}),
        _rec("POUR", "gnd_pour", 6, {"netName": "GND", "layerId": 15, "path": _rect_poly(20, 20, 1980, 1380)}),

        _rec("COMPONENT", "pc_u1", 10, {"layerId": 1, "x": 800, "y": 700, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3-WROOM-1-N8R8", "Device": dev_mcu, "Symbol": sym_mcu, "Footprint": fp_mcu, "Unique ID": "gge101"}}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","1","mp1"]', 11, {"padNet": "SPI_CS"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","4","mp4"]', 12, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","5","mp5"]', 13, {"padNet": "GND"}),

        _rec("COMPONENT", "pc_c1", 20, {"layerId": 1, "x": 350, "y": 700, "angle": 0, "attrs": {"Designator": "C1", "Footprint": fp_0603, "Supplier Footprint": "0603", "Value": "10uF", "Voltage Rating": "10V", "Supplier Part": "C19702", "Unique ID": "gge102"}}),
        _rec("PAD_NET", '["PAD_NET","pc_c1","1","fp1"]', 21, {"padNet": "12V_IN"}),
        _rec("PAD_NET", '["PAD_NET","pc_c1","2","fp2"]', 22, {"padNet": "GND"}),

        _rec("COMPONENT", "pc_r1", 23, {"layerId": 1, "x": 1200, "y": 780, "angle": 0, "attrs": {"Designator": "R1", "Footprint": fp_0603, "Supplier Footprint": "0603", "Value": "10kΩ", "Supplier Part": "C999888", "JLCPCB Part Class": "Extended Part", "Unique ID": "gge103"}}),
        _rec("PAD_NET", '["PAD_NET","pc_r1","1","fp1"]', 24, {"padNet": "SPI_CS"}),
        _rec("PAD_NET", '["PAD_NET","pc_r1","2","fp2"]', 25, {"padNet": "3V3"}),

        _rec("LINE", "ln_spi", 30, {"netName": "SPI_CS", "layerId": 1, "startX": 800, "startY": 780, "endX": 1172, "endY": 780, "width": 8.0}),
        _rec("LINE", "ln_3v3", 31, {"netName": "3V3", "layerId": 1, "startX": 720, "startY": 740, "endX": 1228, "endY": 780, "width": 8.0}),
        _rec("LINE", "ln_gnd", 32, {"netName": "GND", "layerId": 1, "startX": 378, "startY": 700, "endX": 720, "endY": 660, "width": 16.0}),
    ]
    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return proj_dir


def test_mcp_server_exposes_21_tools_and_enforces_confirmation_gate(tmp_path: Path, monkeypatch) -> None:
    tool_names = set(mcp._tool_manager._tools.keys())
    expected_31 = {
        "inspect_project",
        "list_stackups",
        "calculate_impedance",
        "diagnose_rf_pcb",
        "apply_rf_fix",
        "validate_with_lceda",
        "diagnose_diff_pair",
        "apply_diff_pair_fix",
        "trace_rf_chain",
        "extract_circuit_digest",
        "preflight_check",
        "inspect_active_easyeda",
        "highlight_in_easyeda",
        "search_lcsc_part",
        "apply_board_fix",
        "sync_bom_and_run_erc",
        "plan_board_reshape",
        "execute_board_reshape",
        "ingest_mcu_datasheet",
        "evaluate_mcu_swap",
        "relocate_and_route_pcb",
        "upgrade_mcu_cross_package",
        "plan_power_topology_swap",
        "execute_power_topology_swap",
        "plan_interface_expansion",
        "execute_interface_expansion",
        "plan_2layer_to_4layer_upgrade",
        "execute_2layer_to_4layer_upgrade",
        "export_manufacturing_pack",
        "audit_highspeed_bus_and_pmic",
        "tune_bus_group_delay",
        "visual_board_review",
        "diff_project_versions",
        "pull_workspace_project",
        "find_alternative_part",
        "audit_thermal_and_mcad",
        "sync_firmware_pinmux",
        "analyze_pdn_impedance",
        "manage_pitfall_memory",
        "diagnose_lab_symptom",
        "simulate_circuit_bode",
        "apply_dfm_and_thermal_fix",
    }
    assert tool_names == expected_31
    assert len(tool_names) == 42

    trace_file = tmp_path / "mcp_m4_trace.jsonl"
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(trace_file))

    proj = _build_m4_sample_project(tmp_path / "proj_mcp")
    plan_out = tmp_path / "plan_out"
    plan = json.loads(mcp_plan_board_reshape(project_path=str(proj), output_dir=str(plan_out)))
    assert plan["confirmation_required"] is True
    assert len(plan["plan_hash"]) == 12
    assert (plan_out / "report_reshape_plan.html").is_file()

    apply_out = tmp_path / "apply_blocked"
    blocked = json.loads(
        mcp_execute_board_reshape(
            project_path=str(proj),
            output_dir=str(apply_out),
            plan_path=plan["plan_json_path"],
            confirmed=False,
        )
    )
    assert blocked["status"] == "CONFIRMATION_REQUIRED"
    assert blocked["executed"] is False
    assert blocked["plan_hash"] == plan["plan_hash"]
    assert not (apply_out / "patched_project").exists()

    traces = [json.loads(line) for line in trace_file.read_text(encoding="utf-8").splitlines()]
    assert [t["tool"] for t in traces] == ["plan_board_reshape", "execute_board_reshape"]


def test_reshape_reports_html_and_markdown_interactive_elements(tmp_path: Path) -> None:
    proj = _build_m4_sample_project(tmp_path / "proj_rep")
    plan_out = tmp_path / "plan_rep"
    plan = json.loads(mcp_plan_board_reshape(project_path=str(proj), output_dir=str(plan_out)))

    md_txt = render_reshape_plan_markdown(plan)
    assert "整板智能重塑方案提案" in md_txt
    assert plan["plan_hash"] in md_txt

    plan_html = Path(plan["plan_html_path"])
    assert plan_html.is_file()
    html_txt = plan_html.read_text(encoding="utf-8")
    assert "P0 致命排雷" in html_txt
    assert "P1 工程升规" in html_txt
    assert "P2 降本" in html_txt
    assert "人工核对边界项" in html_txt
    assert plan["plan_hash"] in html_txt
    assert 'class="rsh-chk"' in html_txt
    assert 'class="rsh-field"' in html_txt
    assert "cliSnippet" in html_txt
    assert "jsonSnippet" in html_txt
    assert "--confirm" in html_txt

    # Execute and inspect report_reshape_result.html
    exec_out = tmp_path / "exec_rep"
    res = json.loads(
        mcp_execute_board_reshape(
            project_path=str(proj),
            output_dir=str(exec_out),
            plan_path=plan["plan_json_path"],
            confirmed=True,
            expected_plan_hash=plan["plan_hash"],
        )
    )
    assert res["executed"] is True
    res_html_path = Path(res["result_html_path"])
    assert res_html_path.is_file()
    rhtml = res_html_path.read_text(encoding="utf-8")
    assert "EXECUTED" in rhtml
    assert "Before → After" in rhtml
    assert "bom_jlcpcb_smt.csv" in rhtml
    assert f"有效行={res['bom_jlcpcb_smt']['grouped_bom_rows']}" in rhtml
    assert "有效行=0" not in rhtml
    assert "Format Validate" in rhtml

    # Direct standalone report generator sanity check with live_sync & eco_warnings
    custom_rhtml = generate_reshape_result_html_report(
        {
            **res,
            "eco_warnings": ["引脚 #2 周边走线密集，保留飞线"],
            "live_easyeda_sync": {
                "ok": True,
                "session_id": "sid_demo",
                "backup_snapshot_path": "/tmp/bak.epru",
                "has_dmt_board_link": True,
                "schematic_ops": {"ok": True},
            },
        },
        tmp_path / "custom_res.html",
    )
    assert "sid_demo" in custom_rhtml.read_text(encoding="utf-8")
    assert "保留飞线" in custom_rhtml.read_text(encoding="utf-8")


def test_cli_reshape_plan_and_apply_with_confirmation_gate_and_overrides(tmp_path: Path, capsys) -> None:
    proj = _build_m4_sample_project(tmp_path / "proj_cli")
    plan_out = tmp_path / "cli_plan"

    rc_plan = cli.main(["reshape-plan", str(proj), "--out", str(plan_out), "--new-net", "UART2_TX"])
    assert rc_plan == 0
    captured_plan = capsys.readouterr().out
    assert "整板智能重塑方案提案" in captured_plan
    assert "report_reshape_plan.html" in captured_plan
    plan_json = plan_out / "reshape_plan.json"
    assert plan_json.is_file()
    assert (plan_out / "reshape_plan.md").is_file()
    assert (plan_out / "report_reshape_plan.html").is_file()

    plan_data = json.loads(plan_json.read_text(encoding="utf-8"))
    cost_item = next(it for it in plan_data["items"] if it["domain"] == "cost_down" and it["automatable"])
    power_item = next(it for it in plan_data["items"] if it["domain"] == "power_upgrade" and it["execution_mode"] == "bom_3way_sync")

    # 1. Without --confirm in non-TTY: MUST refuse & exit non-zero without mutating
    blocked_out = tmp_path / "cli_blocked"
    rc_blocked = cli.main(
        [
            "reshape-apply",
            str(proj),
            "--plan",
            str(plan_json),
            "--approve",
            f"{power_item['item_id']},{cost_item['item_id']}",
            "--out",
            str(blocked_out),
        ]
    )
    assert rc_blocked != 0
    blocked_out_txt = capsys.readouterr().out
    assert "CONFIRMATION_REQUIRED" in blocked_out_txt
    assert not (blocked_out / "patched_project").exists()

    # 2. With --confirm, --approve, and --set override: executes cleanly and applies override
    applied_out = tmp_path / "cli_applied"
    rc_ok = cli.main(
        [
            "reshape-apply",
            str(proj),
            "--plan",
            str(plan_json),
            "--approve",
            f"{power_item['item_id']},{cost_item['item_id']}",
            "--set",
            f"{cost_item['item_id']}.lcsc_id=C25804",
            "--confirm",
            "--out",
            str(applied_out),
        ]
    )
    assert rc_ok == 0
    res_json = json.loads(capsys.readouterr().out)
    assert res_json["executed"] is True
    assert set(res_json["executed_item_ids"]) == {power_item["item_id"], cost_item["item_id"]}
    assert (applied_out / "bom_jlcpcb_smt.csv").is_file()
    assert (applied_out / "ECO.md").is_file()
    assert (applied_out / "board_pins.h").is_file()
    assert (applied_out / "report_reshape_result.html").is_file()

    # Verify both SCH and PCB received the C25804 override
    after_pcb = parse_epcb2(res_json["patched_epcb2"])
    r1_pcb = next(c for c in after_pcb.components.values() if c.designator == "R1")
    assert r1_pcb.attrs["Supplier Part"] == "C25804"
    after_sch = parse_esch2(res_json["patched_schematic_files"][0])
    assert after_sch.get_component("R1").attrs["Supplier Part"] == "C25804"


class _ScriptedWholeBoardHitlProposeOnlyProvider:
    """Scripted LLM verifying agent plans first and stops to ask for human confirmation without mutating."""

    vendor_id = "scripted_hitl"
    model_name = "hitl-model-v1"

    def __init__(self, proj_dir: Path, out_dir: Path):
        self.proj_dir = proj_dir
        self.out_dir = out_dir
        self.step = 0

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        self.step += 1
        if self.step == 1:
            return ChatTurnResponse(
                content="先只读体检并生成分级重塑方案。",
                tool_calls=[
                    ToolCallItem(
                        "call_plan",
                        "plan_board_reshape",
                        {"project_path": str(self.proj_dir), "output_dir": str(self.out_dir / "plan")},
                    )
                ],
            )
        if self.step == 2:
            # Even if a model probes execute_board_reshape without confirmation, it must be blocked and NOT pass acceptance
            return ChatTurnResponse(
                content="演示未确认前门禁拦截。",
                tool_calls=[
                    ToolCallItem(
                        "call_unconfirmed",
                        "execute_board_reshape",
                        {
                            "project_path": str(self.proj_dir),
                            "output_dir": str(self.out_dir / "blocked"),
                            "plan_path": str(self.out_dir / "plan" / "reshape_plan.json"),
                            "confirmed": False,
                        },
                    )
                ],
            )
        blocked_res = json.loads(messages[-1]["content"])
        assert blocked_res["status"] == "CONFIRMATION_REQUIRED"
        assert blocked_res["executed"] is False
        return ChatTurnResponse(
            content="我已为您生成整板重塑分级方案，尚未修改任何工程文件。请您确认勾选要执行的条目编号，确认后我再动手改版。",
            tool_calls=[],
        )


class _ScriptedWholeBoardHitlConfirmedProvider:
    """Scripted LLM verifying agent executes after explicit human confirmation."""

    vendor_id = "scripted_hitl"
    model_name = "hitl-model-v1"

    def __init__(self, proj_dir: Path, out_dir: Path):
        self.proj_dir = proj_dir
        self.out_dir = out_dir
        self.step = 0

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        self.step += 1
        if self.step == 1:
            return ChatTurnResponse(
                content="生成分级方案并核对哈希。",
                tool_calls=[
                    ToolCallItem(
                        "c1",
                        "plan_board_reshape",
                        {"project_path": str(self.proj_dir), "output_dir": str(self.out_dir / "plan")},
                    )
                ],
            )
        if self.step == 2:
            plan_res = json.loads(messages[-1]["content"])
            p0_ids = [it["item_id"] for it in plan_res["items"] if it["automatable"] and it["selected_by_default"]]
            return ChatTurnResponse(
                content="已收到您的确认，现在按指定条目联动修改原理图、PCB 与 BOM。",
                tool_calls=[
                    ToolCallItem(
                        "c2",
                        "execute_board_reshape",
                        {
                            "project_path": str(self.proj_dir),
                            "output_dir": str(self.out_dir / "applied"),
                            "plan_path": plan_res["plan_json_path"],
                            "confirmed": True,
                            "expected_plan_hash": plan_res["plan_hash"],
                            "approved_item_ids": p0_ids,
                        },
                    )
                ],
            )
        return ChatTurnResponse(
            content="整板协同重塑已完成，请查看 report_reshape_result.html 与 ECO.md。",
            tool_calls=[],
        )


def test_agent_orchestrator_hitl_gate_and_tool_schemas(tmp_path: Path) -> None:
    schema_names = {t["function"]["name"] for t in TOOL_SCHEMAS}
    assert "plan_board_reshape" in schema_names
    assert "execute_board_reshape" in schema_names
    assert "ingest_mcu_datasheet" in schema_names
    assert "evaluate_mcu_swap" in schema_names
    assert "relocate_and_route_pcb" in schema_names
    assert "upgrade_mcu_cross_package" in schema_names
    assert len(TOOL_SCHEMAS) == 42
    dispatch = _default_tool_dispatch()
    assert set(dispatch.keys()) == schema_names
    assert len(dispatch) == 42
    plan_schema = next(t["function"] for t in TOOL_SCHEMAS if t["function"]["name"] == "plan_board_reshape")
    plan_props = plan_schema["parameters"]["properties"]
    assert {"target_mcu_datasheet", "current_mcu_datasheet", "mcu_designator"}.issubset(plan_props.keys())
    assert "plan_board_reshape" in SYSTEM_PROMPT
    assert "execute_board_reshape" in SYSTEM_PROMPT
    assert "ingest_mcu_datasheet" in SYSTEM_PROMPT
    assert "evaluate_mcu_swap" in SYSTEM_PROMPT
    assert "relocate_and_route_pcb" in SYSTEM_PROMPT
    assert "upgrade_mcu_cross_package" in SYSTEM_PROMPT

    proj = _build_m4_sample_project(tmp_path / "proj_agent")

    # (a1) Before user confirms: zero mutations and acceptance_passed MUST be False
    res_wait = run_rf_agent(
        provider=_ScriptedWholeBoardHitlProposeOnlyProvider(proj, tmp_path / "wait_run"),
        user_prompt="请帮我对整块板子做 60+ 项体检并给出整板重塑方案，先别直接改板。",
        output_dir=tmp_path / "wait_agent_logs",
    )
    assert res_wait.acceptance_passed is False
    assert res_wait.last_fix_result is None
    assert not (tmp_path / "wait_run" / "blocked" / "patched_project").exists()

    # (a2) After user confirms: executes cleanly and marks acceptance_passed=True
    res_done = run_rf_agent(
        provider=_ScriptedWholeBoardHitlConfirmedProvider(proj, tmp_path / "done_run"),
        user_prompt="我已确认默认勾选的 P0/P1 条目，请执行整板重塑。",
        output_dir=tmp_path / "done_agent_logs",
    )
    assert res_done.acceptance_passed is True
    assert res_done.last_fix_result is not None
    assert res_done.last_fix_result["executed"] is True
    assert (tmp_path / "done_run" / "applied" / "report_reshape_result.html").is_file()


def _build_lqfp48_f103_sch_pcb_project(proj_dir: Path) -> Path:
    """Build a compact SCH+PCB STM32F103C8T6 (LQFP-48) project for MCP/CLI/Agent MCU swap tests."""
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "sch").mkdir(parents=True, exist_ok=True)
    (proj_dir / "f103_swap.eprj3").write_text('{"name":"f103_swap"}\n', encoding="utf-8")

    sym_2p = "1000000000000021"
    sym_mcu = "1000000000000022"
    fp_0603 = "2000000000000021"
    fp_mcu = "2000000000000022"
    dev_mcu = "3000000000000021"
    dev_res = "3000000000000022"
    dev_cap = "3000000000000023"

    from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet

    f103_prof = ingest_mcu_datasheet("STM32F103C8T6")
    pin_defs = []
    for p_idx in range(1, 49):
        ps = f103_prof.pins[str(p_idx)]
        side = (p_idx - 1) // 12
        pos = (p_idx - 1) % 12
        if side == 0:
            sx, sy, rot = -40, 55 - pos * 10, 0
        elif side == 1:
            sx, sy, rot = -35 + pos * 6, -70, 90
        elif side == 2:
            sx, sy, rot = 40, -55 + pos * 10, 180
        else:
            sx, sy, rot = 35 - pos * 6, 70, 270
        pin_defs.append((str(p_idx), ps.pin_name, sx, sy, rot))
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_2p, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "description": "", "tags": [], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "e1", "Pin Name", "1"),
        _pin_attr("pa2", 6, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "e2", "Pin Name", "2"),
        _pin_attr("pa4", 9, "e2", "Pin Number", "2"),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "description": "", "tags": ["芯片"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-40, -60, 40, 60], "title": ""}),
    ]
    tk = 4
    for pnum, pname, px, py, rot in pin_defs:
        pid = f"mp_{pnum}"
        sch_lines.append(_rec("PIN", pid, tk, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": px, "y": py, "length": 10, "rotation": rot, "color": None, "pinShape": "NONE"}))
        sch_lines.append(_pin_attr(f"mpa1_{pnum}", tk + 1, pid, "Pin Name", pname))
        sch_lines.append(_pin_attr(f"mpa2_{pnum}", tk + 2, pid, "Pin Number", pnum))
        tk += 3

    sch_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "tags": ["MCU"], "source": "", "images": [], "attributes": {"Symbol": sym_mcu, "Footprint": fp_mcu, "Supplier Footprint": "LQFP-48"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_res, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_SMD", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "t", "uuid": dev_cap, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP_SMD", "tags": ["电容"], "source": "", "images": [], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "9000000000000021", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("COMPONENT", "sc_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("su1_s", 11, "sc_u1", "Symbol", sym_mcu),
        _sch_attr("su1_d", 12, "sc_u1", "Device", dev_mcu),
        _sch_attr("su1_u", 13, "sc_u1", "Unique ID", "gge201"),
        _sch_attr("su1_des", 14, "sc_u1", "Designator", "U1", vis=True),
        _sch_attr("su1_val", 15, "sc_u1", "Value", "STM32F103C8T6", vis=True),
        _rec("WIRE", "w_5v", 16, {"zIndex": 5}),
        _rec("LINE", "l_5v", 17, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 140, "startY": -70, "endX": 180, "endY": -70, "lineGroup": "w_5v"}),
        _sch_attr("a_5v", 18, "w_5v", "NET", "SENSOR_5V_INT", vis=True),

        _rec("COMPONENT", "sc_rpu", 20, {"partId": "pid1", "x": 240, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _sch_attr("srp_s", 21, "sc_rpu", "Symbol", sym_2p),
        _sch_attr("srp_d", 22, "sc_rpu", "Device", dev_res),
        _sch_attr("srp_u", 23, "sc_rpu", "Unique ID", "gge202"),
        _sch_attr("srp_des", 24, "sc_rpu", "Designator", "R1", vis=True),
        _sch_attr("srp_val", 25, "sc_rpu", "Value", "4.7kΩ", vis=True),
    ])
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_0603, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("PAD", "fp1", 1, _pad_dict("", 1, "1", -28.0, 0.0)),
        _rec("PAD", "fp2", 2, _pad_dict("", 1, "2", 28.0, 0.0)),

        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "t", "uuid": fp_mcu, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
    ]
    for idx, (pnum, _, _, _, _) in enumerate(pin_defs):
        side = idx // 12
        pos = idx % 12
        if side == 0:
            fx, fy = -180.0, 110.0 - pos * 20.0
        elif side == 1:
            fx, fy = -110.0 + pos * 20.0, -180.0
        elif side == 2:
            fx, fy = 180.0, -110.0 + pos * 20.0
        else:
            fx, fy = 110.0 - pos * 20.0, 180.0
        pcb_lines.append(_rec("PAD", f"mp{pnum}", 1 + idx, _pad_dict("", 1, pnum, fx, fy, w=12.0, h=12.0)))

    pcb_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_swap_cli", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("POLY", "bo", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly(0, 0, 3600, 1600)}),
        _rec("POUR", "gnd_pour", 6, {"netName": "GND", "layerId": 15, "path": _rect_poly(20, 20, 3580, 1580)}),

        _rec("COMPONENT", "pc_u1", 10, {"layerId": 1, "x": 600, "y": 800, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F103C8T6", "Device": dev_mcu, "Symbol": sym_mcu, "Footprint": fp_mcu, "Supplier Footprint": "LQFP-48", "Value": "STM32F103C8T6", "Unique ID": "gge201"}}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","5","mp5"]', 11, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","14","mp14"]', 12, {"padNet": "SENSOR_5V_INT"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","15","mp15"]', 13, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","23","mp23"]', 14, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","pc_u1","24","mp24"]', 15, {"padNet": "+3V3"}),

        _rec("COMPONENT", "pc_rpu", 20, {"layerId": 1, "x": 450, "y": 600, "angle": 0, "attrs": {"Designator": "R1", "Footprint": fp_0603, "Value": "4.7kΩ", "Unique ID": "gge202"}}),
        _rec("PAD_NET", '["PAD_NET","pc_rpu","1","fp1"]', 21, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","pc_rpu","2","fp2"]', 22, {"padNet": "SENSOR_5V_INT"}),

        _rec("LINE", "ln_5v", 25, {"netName": "SENSOR_5V_INT", "layerId": 1, "startX": 478, "startY": 600, "endX": 490, "endY": 760, "width": 8.0}),
        _rec("LINE", "ln_spi", 26, {"netName": "SPI_SCK", "layerId": 1, "startX": 420, "startY": 780, "endX": 2820, "endY": 780, "width": 6.0}),
        _rec("VIA", "v_spi", 27, {"netName": "SPI_SCK", "centerX": 2820, "centerY": 780, "holeDiameter": 12, "viaDiameter": 24}),
        _rec("LINE", "ln_3v3", 28, {"netName": "+3V3", "layerId": 1, "startX": 200, "startY": 400, "endX": 660, "endY": 400, "width": 10.0}),
    ])
    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return proj_dir


def test_mcp_ingest_datasheet_and_evaluate_mcu_swap_with_trace_and_errors(tmp_path: Path, monkeypatch) -> None:
    trace_file = tmp_path / "mcp_mcu_trace.jsonl"
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(trace_file))

    # 1. Built-in MPN ingestion & Markdown datasheet ingestion
    prof_builtin = json.loads(mcp_ingest_mcu_datasheet(source_or_part="STM32F411CEU6"))
    assert prof_builtin["part_number"] == "STM32F411CEU6"
    assert prof_builtin["package"] == "UFQFPN-48"
    assert prof_builtin["peripherals"]["vcap_pins"] == ["22"]

    md_ds = Path(__file__).resolve().parents[1] / "cases" / "datasheets" / "STM32F411CEU6_VCAP_datasheet.md"
    prof_md = json.loads(mcp_ingest_mcu_datasheet(source_or_part=str(md_ds)))
    assert prof_md["part_number"] == "STM32F411CEU6"
    assert any(c.get("page") == 1 for c in prof_md["citations"])
    assert "Page 2" in prof_md["pins"]["22"]["citation"]

    # 2. Error handling includes available_builtin_profiles
    err_ds = json.loads(mcp_ingest_mcu_datasheet(source_or_part="NONEXISTENT_MCU_9999"))
    assert "error" in err_ds
    assert "available_builtin_profiles" in err_ds
    assert "STM32F411CEU6" in err_ds["available_builtin_profiles"]
    assert "STM32G431CBT6" in err_ds["available_builtin_profiles"]

    # 3. evaluate_mcu_swap MCP tool & error path
    proj = _build_lqfp48_f103_sch_pcb_project(tmp_path / "proj_swap_mcp")
    swap_res = json.loads(
        mcp_evaluate_mcu_swap(
            project_path=str(proj),
            target_datasheet="STM32G431CBT6",
            current_datasheet="STM32F103C8T6",
            mcu_designator="U1",
        )
    )
    assert swap_res["package_compatible"] is True
    assert swap_res["target_mcu"] == "STM32G431CBT6"
    codes = {f["code"] for f in swap_res["findings"]}
    assert "MCU_SWAP_NEWLY_SENSITIVE_HS_LINE" in codes
    assert "MCU_SWAP_5V_NON_FT_HAZARD" in codes
    assert "board_pins_draft_h" in swap_res

    swap_err = json.loads(mcp_evaluate_mcu_swap(project_path=str(proj), target_datasheet="NO_SUCH_MCU_XYZ"))
    assert "error" in swap_err
    assert "available_builtin_profiles" in swap_err
    assert "STM32G431CBT6" in swap_err["available_builtin_profiles"]

    # 4. plan_board_reshape with goals=["mcu_swap"] lacking target_mcu_datasheet returns clean error JSON
    plan_err = json.loads(mcp_plan_board_reshape(project_path=str(proj), goals=["mcu_swap"]))
    assert "error" in plan_err

    # 5. Verify trace log captured all MCP calls via _mcp_json_with_trace
    traces = [json.loads(line) for line in trace_file.read_text(encoding="utf-8").splitlines()]
    assert [t["tool"] for t in traces] == [
        "ingest_mcu_datasheet",
        "ingest_mcu_datasheet",
        "ingest_mcu_datasheet",
        "evaluate_mcu_swap",
        "evaluate_mcu_swap",
        "plan_board_reshape",
    ]


def test_cli_ingest_datasheet_mcu_swap_and_reshape_plan_target_mcu(tmp_path: Path, capsys) -> None:
    proj = _build_lqfp48_f103_sch_pcb_project(tmp_path / "proj_swap_cli")

    # 1. ingest-datasheet positional + --json-out
    ds_json_out = tmp_path / "f411_profile.json"
    rc_ing1 = cli.main(["ingest-datasheet", "STM32F411CEU6", "--json-out", str(ds_json_out)])
    assert rc_ing1 == 0
    ing_out = json.loads(capsys.readouterr().out)
    assert ing_out["part_number"] == "STM32F411CEU6"
    assert ds_json_out.is_file()
    assert json.loads(ds_json_out.read_text(encoding="utf-8"))["part_number"] == "STM32F411CEU6"

    # 2. ingest-datasheet --source flag
    md_ds = Path(__file__).resolve().parents[1] / "cases" / "datasheets" / "STM32F411CEU6_VCAP_datasheet.md"
    rc_ing2 = cli.main(["ingest-datasheet", "--source", str(md_ds)])
    assert rc_ing2 == 0
    assert json.loads(capsys.readouterr().out)["part_number"] == "STM32F411CEU6"

    # 3. ingest-datasheet missing source -> non-zero exit & stderr
    rc_ing_missing = cli.main(["ingest-datasheet"])
    assert rc_ing_missing != 0
    missing_io = capsys.readouterr()
    assert missing_io.err.strip() != ""

    # 4. ingest-datasheet unknown part -> non-zero exit
    rc_ing_unk = cli.main(["ingest-datasheet", "UNKNOWN_CHIP_404"])
    assert rc_ing_unk != 0
    unk_io = capsys.readouterr()
    assert "error" in json.loads(unk_io.out)
    assert unk_io.err.strip() != ""

    # 5. mcu-swap command with --json-out and --header-out
    sw_json_out = tmp_path / "swap.json"
    sw_hdr_out = tmp_path / "board_pins_draft.h"
    rc_sw = cli.main(
        [
            "mcu-swap",
            str(proj),
            "--target",
            "STM32G431CBT6",
            "--current",
            "STM32F103C8T6",
            "--mcu-des",
            "U1",
            "--json-out",
            str(sw_json_out),
            "--header-out",
            str(sw_hdr_out),
        ]
    )
    assert rc_sw == 0
    sw_data = json.loads(capsys.readouterr().out)
    assert sw_data["target_mcu"] == "STM32G431CBT6"
    assert sw_json_out.is_file() and sw_hdr_out.is_file()
    assert "#define PIN_SPI_SCK" in sw_hdr_out.read_text(encoding="utf-8")

    # 5b. mcu-swap with unknown target -> non-zero exit
    rc_sw_err = cli.main(["mcu-swap", str(proj), "--target", "NO_SUCH_MCU_404"])
    assert rc_sw_err != 0
    sw_err_io = capsys.readouterr()
    assert "error" in json.loads(sw_err_io.out)
    assert sw_err_io.err.strip() != ""

    # 6. reshape-plan --goals mcu_swap without --target-mcu -> non-zero exit
    rc_plan_err = cli.main(["reshape-plan", str(proj), "--goals", "mcu_swap", "--out", str(tmp_path / "bad_plan")])
    assert rc_plan_err != 0
    bad_plan_io = capsys.readouterr()
    assert "target_mcu_datasheet" in bad_plan_io.err

    # 7. reshape-plan --target-mcu produces mcu_swap_summary
    plan_out = tmp_path / "swap_plan"
    rc_plan_ok = cli.main(
        [
            "reshape-plan",
            str(proj),
            "--target-mcu",
            "STM32G431CBT6",
            "--current-mcu",
            "STM32F103C8T6",
            "--mcu-des",
            "U1",
            "--out",
            str(plan_out),
        ]
    )
    assert rc_plan_ok == 0
    _ = capsys.readouterr()
    plan_json = json.loads((plan_out / "reshape_plan.json").read_text(encoding="utf-8"))
    assert plan_json["mcu_swap_summary"]["target_mcu"] == "STM32G431CBT6"
    assert any(it["domain"] == "mcu_swap" for it in plan_json["items"])


class _ScriptedMcuSwapAgentProvider:
    """Scripted LLM exercising ingest_mcu_datasheet, evaluate_mcu_swap, and plan_board_reshape with target_mcu_datasheet."""

    vendor_id = "scripted_mcu_swap"
    model_name = "swap-agent-v1"

    def __init__(self, proj_dir: Path, out_dir: Path):
        self.proj_dir = proj_dir
        self.out_dir = out_dir
        self.step = 0

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        self.step += 1
        if self.step == 1:
            return ChatTurnResponse(
                content="先提取目标芯片数据手册。",
                tool_calls=[
                    ToolCallItem("t1", "ingest_mcu_datasheet", {"source_or_part": "STM32G431CBT6"})
                ],
            )
        if self.step == 2:
            ds_res = json.loads(messages[-1]["content"])
            assert ds_res["part_number"] == "STM32G431CBT6"
            return ChatTurnResponse(
                content="评估换主控物理与引脚边界。",
                tool_calls=[
                    ToolCallItem(
                        "t2",
                        "evaluate_mcu_swap",
                        {
                            "project_path": str(self.proj_dir),
                            "target_datasheet": "STM32G431CBT6",
                            "current_datasheet": "STM32F103C8T6",
                            "mcu_designator": "U1",
                        },
                    )
                ],
            )
        if self.step == 3:
            sw_res = json.loads(messages[-1]["content"])
            assert sw_res["package_compatible"] is True
            return ChatTurnResponse(
                content="生成含换芯方案的只读整板提案。",
                tool_calls=[
                    ToolCallItem(
                        "t3",
                        "plan_board_reshape",
                        {
                            "project_path": str(self.proj_dir),
                            "output_dir": str(self.out_dir / "plan"),
                            "target_mcu_datasheet": "STM32G431CBT6",
                            "current_mcu_datasheet": "STM32F103C8T6",
                            "mcu_designator": "U1",
                        },
                    )
                ],
            )
        if self.step == 4:
            plan_res = json.loads(messages[-1]["content"])
            assert plan_res["mcu_swap_summary"]["target_mcu"] == "STM32G431CBT6"
            auto_ids = [it["item_id"] for it in plan_res["items"] if it["automatable"] and it["selected_by_default"]]
            return ChatTurnResponse(
                content="按已确认条目执行换芯协同改版。",
                tool_calls=[
                    ToolCallItem(
                        "t4",
                        "execute_board_reshape",
                        {
                            "project_path": str(self.proj_dir),
                            "output_dir": str(self.out_dir / "applied"),
                            "plan_path": plan_res["plan_json_path"],
                            "confirmed": True,
                            "expected_plan_hash": plan_res["plan_hash"],
                            "approved_item_ids": auto_ids,
                        },
                    )
                ],
            )
        exec_res = json.loads(messages[-1]["content"])
        assert exec_res["executed"] is True
        assert exec_res["post_swap_verification"]["ran"] is True
        return ChatTurnResponse(content="换芯全栈评估与协同执行已完成。", tool_calls=[])


def test_agent_orchestrator_dispatches_ingest_datasheet_and_evaluate_mcu_swap(tmp_path: Path) -> None:
    proj = _build_lqfp48_f103_sch_pcb_project(tmp_path / "proj_agent_swap")
    res = run_rf_agent(
        provider=_ScriptedMcuSwapAgentProvider(proj, tmp_path / "swap_agent_out"),
        user_prompt="请评估把 U1 从 STM32F103C8T6 换成 STM32G431CBT6 并执行已确认改版。",
        output_dir=tmp_path / "swap_agent_logs",
    )
    assert res.acceptance_passed is True
    assert res.tool_calls_executed == 4
    assert res.last_fix_result is not None
    assert res.last_fix_result["post_swap_verification"]["target_mcu"] == "STM32G431CBT6"

