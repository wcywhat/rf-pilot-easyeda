"""Offline tests for the 8-Tool Orthogonal Compact Facade Mode (`rf_pilot.compact_tools`)."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from typing import Any

import pytest

import rf_pilot.compact_tools as ct
import rf_pilot.mcp_server as mcp_mod
from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS
from rf_pilot.tool_registry import TOOL_REGISTRY, TOOL_REGISTRY_BY_NAME


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_ESP32 = REPO_ROOT / "cases" / "esp32_2g4_4layer"


def test_compact_covers_all_42_tools_and_module_budgets() -> None:
    """8 compact tools must cover 42/42 TOOL_REGISTRY tools and stay within line/prompt ceilings."""
    assert len(ct.COMPACT_TOOL_NAMES) == 8
    assert len(set(ct.COMPACT_TOOL_NAMES)) == 8
    assert ct.verify_compact_covers_all_42_tools() == []

    covered = {
        cname
        for action_map in ct.COMPACT_ACTION_MAP.values()
        for targets in action_map.values()
        for cname in targets
    }
    assert covered == {spec.name for spec in TOOL_REGISTRY}
    assert len(covered) == 42

    src_lines = (REPO_ROOT / "src" / "rf_pilot" / "compact_tools.py").read_text(encoding="utf-8").splitlines()
    assert len(src_lines) <= 800, f"compact_tools.py exceeded 800 lines: {len(src_lines)}"

    assert len(ct.COMPACT_SYSTEM_PROMPT) <= 1800, f"COMPACT_SYSTEM_PROMPT too long: {len(ct.COMPACT_SYSTEM_PROMPT)}"
    assert "confirmed" in ct.COMPACT_SYSTEM_PROMPT
    for name in ct.COMPACT_TOOL_NAMES:
        assert name in ct.COMPACT_SYSTEM_PROMPT


def test_compact_openai_schemas_valid_and_reduce_chars_by_over_70_pct() -> None:
    """OpenAI schemas must have strict enums, <=5 top-level params, and >=70% char reduction."""
    schemas = ct.build_compact_orchestrator_schemas()
    assert len(schemas) == 8
    assert [s["function"]["name"] for s in schemas] == list(ct.COMPACT_TOOL_NAMES)

    for schema in schemas:
        assert schema["type"] == "function"
        fn = schema["function"]
        params = fn["parameters"]
        assert params["type"] == "object"
        props = params["properties"]
        assert 1 <= len(props) <= 5, f"{fn['name']} has {len(props)} top-level params (limit <= 5)"
        sel_key = "scope" if fn["name"] == "inspect_and_audit" else "action"
        assert sel_key in props
        assert props[sel_key]["type"] == "string"
        assert props[sel_key]["enum"] == list(ct.COMPACT_ACTION_MAP[fn["name"]].keys())

    full_total = len(SYSTEM_PROMPT) + len(json.dumps(TOOL_SCHEMAS, ensure_ascii=False))
    compact_total = len(ct.COMPACT_SYSTEM_PROMPT) + len(json.dumps(schemas, ensure_ascii=False))
    reduction_pct = (full_total - compact_total) * 100.0 / full_total
    assert reduction_pct >= 70.0, f"Expected >=70% reduction, got {reduction_pct:.2f}%"

    savings = ct.measure_compact_vs_full_savings()
    assert savings["full_tool_count"] == 42
    assert savings["compact_tool_count"] == 8
    assert savings["compact_param_count"] < savings["full_param_count"]
    assert savings["total_chars_reduction_pct"] >= 70.0
    assert savings["compact_total_chars"] == compact_total
    assert savings["full_total_chars"] == full_total


def test_real_offline_dispatch_on_esp32_case() -> None:
    """Run real deterministic handlers against `cases/esp32_2g4_4layer` via compact dispatch."""
    assert CASE_ESP32.is_dir()
    dispatch = ct.build_compact_tool_dispatch()

    ov = dispatch["inspect_and_audit"](scope="overview", project_path=str(CASE_ESP32))
    assert "epcb2_path" in ov
    assert ov["copper_layers"]
    assert ov["nets_with_line_counts"]

    pf = dispatch["inspect_and_audit"](scope="preflight", project_path=str(CASE_ESP32))
    assert "findings" in pf or "summary" in pf

    dg = dispatch["inspect_and_audit"](scope="digest", project_path=str(CASE_ESP32))
    assert isinstance(dg, dict) and not dg.get("error")

    st = dispatch["lookup_part_and_physics"](action="list_stackups")
    assert "JLC04161H-3313" in st["stackups"]
    assert st["materials"]

    imp = dispatch["lookup_part_and_physics"](
        action="calc_impedance",
        query="cpwg",
        options={"stackup_name": "JLC04161H-3313", "target_z0_ohm": 50.0},
    )
    assert imp.get("width_mil", 0) > 0

    rf_chain = dispatch["diagnose_lab_and_sim"](action="trace_rf_chain", project_path=str(CASE_ESP32))
    assert "chains" in rf_chain

    pit = dispatch["manage_pitfall_memory"](action="list")
    assert pit.get("ok") is True


def test_lookup_query_smart_mapping_and_options_override(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify `query` maps cleanly to each lookup handler's primary arg while `options` overrides."""
    captured: list[tuple[str, dict[str, Any]]] = []

    def _recorder(tag: str):
        def _fn(**kw: Any) -> dict[str, Any]:
            captured.append((tag, kw))
            return {"ok": True, "tag": tag, "kw": kw}
        return _fn

    monkeypatch.setattr(mcp_mod, "search_lcsc_part_json", _recorder("search_lcsc"))
    monkeypatch.setattr(mcp_mod, "find_alternative_part_json", _recorder("find_alt"))
    monkeypatch.setattr(mcp_mod, "ingest_mcu_datasheet_json", _recorder("ingest"))
    monkeypatch.setattr(mcp_mod, "evaluate_mcu_swap_json", _recorder("eval_swap"))
    monkeypatch.setattr(mcp_mod, "calculate_transmission_line", _recorder("calc_imp"))

    dispatch = ct.build_compact_tool_dispatch()

    # RLC value -> value; MPN -> keyword; explicit options wins
    dispatch["lookup_part_and_physics"](action="search_lcsc", query="10uF", options={"package": "0603"})
    assert captured[-1] == ("search_lcsc", {"package": "0603", "value": "10uF"})

    dispatch["lookup_part_and_physics"](action="search_lcsc", query="TPS54302DDCR")
    assert captured[-1] == ("search_lcsc", {"keyword": "TPS54302DDCR"})

    dispatch["lookup_part_and_physics"](action="search_lcsc", query="10uF", options={"value": "22uF"})
    assert captured[-1] == ("search_lcsc", {"value": "22uF"})

    # Designator vs LCSC C-number
    dispatch["lookup_part_and_physics"](action="find_alternative", query="U1", project_path="proj.eprj3")
    assert captured[-1][1]["designator"] == "U1"
    assert "part_or_lcsc" not in captured[-1][1]

    dispatch["lookup_part_and_physics"](action="find_alternative", query="C14663", project_path="proj.eprj3")
    assert captured[-1][1]["part_or_lcsc"] == "C14663"
    assert "designator" not in captured[-1][1]

    # Datasheet ingest + `source` alias
    dispatch["lookup_part_and_physics"](action="ingest_datasheet", query="STM32F411CEU6")
    assert captured[-1][1]["source_or_part"] == "STM32F411CEU6"

    dispatch["lookup_part_and_physics"](action="ingest_datasheet", options={"source": "local.pdf"})
    assert captured[-1][1]["source_or_part"] == "local.pdf"

    # MCU swap + `target_mcu` alias
    dispatch["lookup_part_and_physics"](action="evaluate_mcu_swap", query="STM32G431CBT6", project_path="p.eprj3")
    assert captured[-1][1]["target_datasheet"] == "STM32G431CBT6"

    dispatch["lookup_part_and_physics"](action="evaluate_mcu_swap", project_path="p.eprj3", options={"target_mcu": "ESP32-S3"})
    assert captured[-1][1]["target_datasheet"] == "ESP32-S3"

    # Impedance mode vs stackup_name via query (and options override must not bleed into stackup_name)
    dispatch["lookup_part_and_physics"](action="calc_impedance", query="microstrip")
    assert captured[-1][1]["mode"] == "microstrip"

    dispatch["lookup_part_and_physics"](action="calc_impedance", query="microstrip", options={"mode": "cpwg"})
    assert captured[-1][1] == {"mode": "cpwg"}

    dispatch["lookup_part_and_physics"](action="calc_impedance", query="JLC04161H-3313")
    assert captured[-1][1]["stackup_name"] == "JLC04161H-3313"


def test_hitl_confirmation_gates_enforced_strictly(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """HITL gates must never mutate when confirmed is not strictly True, even with options bypass attempts."""
    calls: list[tuple[str, dict[str, Any]]] = []

    def _stub(name: str):
        def _fn(**kw: Any) -> dict[str, Any]:
            calls.append((name, kw))
            return {"ok": True, "called": name, "kw": kw}
        return _fn

    for attr in (
        "plan_board_reshape_json",
        "execute_board_reshape_json",
        "plan_power_topology_swap_json",
        "execute_power_topology_swap_json",
        "plan_interface_expansion_json",
        "execute_interface_expansion_json",
        "plan_2layer_to_4layer_upgrade_json",
        "execute_2layer_to_4layer_upgrade_json",
        "upgrade_mcu_cross_package_json",
        "sync_bom_and_run_erc_json",
        "relocate_and_route_pcb_json",
        "apply_dfm_and_thermal_fix_json",
        "tune_bus_group_delay_json",
        "sync_firmware_pinmux_json",
        "visual_board_review_json",
        "export_manufacturing_pack_json",
    ):
        monkeypatch.setattr(mcp_mod, attr, _stub(attr))

    # Build dispatch BEFORE assertions; dynamic getattr lookup must pick up monkeypatches
    dispatch = ct.build_compact_tool_dispatch()
    out_dir = str(tmp_path / "out")

    # 1. Dual plan/execute actions: confirmed=False or truthy string or options.confirmed=True -> PLAN only
    for action, plan_attr, exec_attr in (
        ("board_reshape", "plan_board_reshape_json", "execute_board_reshape_json"),
        ("power_swap", "plan_power_topology_swap_json", "execute_power_topology_swap_json"),
        ("interface_expansion", "plan_interface_expansion_json", "execute_interface_expansion_json"),
        ("upgrade_2l_to_4l", "plan_2layer_to_4layer_upgrade_json", "execute_2layer_to_4layer_upgrade_json"),
    ):
        calls.clear()
        r_plan = dispatch["plan_and_reshape"](
            action=action, project_path="board.eprj3", confirmed=False, options={"confirmed": True, "output_dir": out_dir}
        )
        assert r_plan["called"] == plan_attr
        assert all(c[0] != exec_attr for c in calls)

        r_truthy = dispatch["plan_and_reshape"](
            action=action, project_path="board.eprj3", confirmed="true", options={"output_dir": out_dir}  # type: ignore[arg-type]
        )
        assert r_truthy["called"] == plan_attr

        r_exec = dispatch["plan_and_reshape"](
            action=action, project_path="board.eprj3", confirmed=True, options={"output_dir": out_dir, "actions": []}
        )
        assert r_exec["called"] == exec_attr
        assert r_exec["kw"]["confirmed"] is True

    # 2. upgrade_mcu_cross_package passes confirmed=(confirmed is True) strictly
    r_mcu_no = dispatch["plan_and_reshape"](
        action="upgrade_mcu_cross_package",
        project_path="board.eprj3",
        confirmed=False,
        options={"target_mcu": "ESP32-S3", "confirmed": True},
    )
    assert r_mcu_no["called"] == "upgrade_mcu_cross_package_json"
    assert r_mcu_no["kw"]["confirmed"] is False

    r_mcu_yes = dispatch["plan_and_reshape"](
        action="upgrade_mcu_cross_package",
        project_path="board.eprj3",
        confirmed=True,
        options={"target_mcu": "ESP32-S3"},
    )
    assert r_mcu_yes["kw"]["confirmed"] is True

    # 3. sync_bom_erc MUST return CONFIRMATION_REQUIRED without calling handler or writing files
    calls.clear()
    bom_out = tmp_path / "bom_blocked"
    r_bom_blocked = dispatch["plan_and_reshape"](
        action="sync_bom_erc",
        project_path="board.eprj3",
        confirmed=False,
        options={"output_dir": str(bom_out), "confirmed": True},
    )
    assert r_bom_blocked["ok"] is True
    assert r_bom_blocked["status"] == "CONFIRMATION_REQUIRED"
    assert r_bom_blocked["confirmed"] is False
    assert "confirmed=True" in r_bom_blocked["hint"]
    assert calls == []
    assert not bom_out.exists()

    r_bom_ok = dispatch["plan_and_reshape"](
        action="sync_bom_erc",
        project_path="board.eprj3",
        confirmed=True,
        options={"output_dir": str(bom_out)},
    )
    assert r_bom_ok["called"] == "sync_bom_and_run_erc_json"

    # 4. route_and_dfm_fix HITL actions strictly enforce confirmed=(confirmed is True)
    for act, attr in (
        ("relocate_route", "relocate_and_route_pcb_json"),
        ("dfm_thermal", "apply_dfm_and_thermal_fix_json"),
        ("tune_bus", "tune_bus_group_delay_json"),
    ):
        r_no = dispatch["route_and_dfm_fix"](
            action=act, project_path="board.eprj3", confirmed=False, options={"confirmed": True}
        )
        assert r_no["called"] == attr and r_no["kw"]["confirmed"] is False
        r_yes = dispatch["route_and_dfm_fix"](action=act, project_path="board.eprj3", confirmed=True)
        assert r_yes["called"] == attr and r_yes["kw"]["confirmed"] is True

    # 5. sync_firmware_pinmux NEVER sets apply_in_place=True unless confirmed=True AND requested in options
    r_fw1 = dispatch["sync_firmware_and_diff"](
        action="sync_firmware",
        confirmed=False,
        options={"firmware_path": "pins.h", "apply_in_place": True},
    )
    assert r_fw1["kw"]["apply_in_place"] is False

    r_fw2 = dispatch["sync_firmware_and_diff"](
        action="sync_firmware",
        confirmed=True,
        options={"firmware_path": "pins.h"},
    )
    assert r_fw2["kw"]["apply_in_place"] is False

    r_fw3 = dispatch["sync_firmware_and_diff"](
        action="sync_firmware",
        confirmed=True,
        options={"firmware_path": "pins.h", "apply_in_place": True},
    )
    assert r_fw3["kw"]["apply_in_place"] is True

    # 6. visual_review strictly enforces confirmed
    r_vis_no = dispatch["sync_firmware_and_diff"](
        action="visual_review", project_path="board.eprj3", confirmed=False, options={"confirmed": True}
    )
    assert r_vis_no["kw"]["confirmed"] is False
    r_vis_yes = dispatch["sync_firmware_and_diff"](
        action="visual_review", project_path="board.eprj3", confirmed=True
    )
    assert r_vis_yes["kw"]["confirmed"] is True

    # 7. export_mfg never forces force=True implicitly or from truthy strings
    r_exp1 = dispatch["validate_and_export"](action="export_mfg", project_path="board.eprj3")
    assert r_exp1["kw"]["force"] is False
    r_exp2 = dispatch["validate_and_export"](
        action="export_mfg", project_path="board.eprj3", options={"force": "true"}
    )
    assert r_exp2["kw"]["force"] is False


def test_invalid_action_missing_params_and_error_recovery() -> None:
    """Invalid actions, bad options, and missing required params must return structured errors (never crash)."""
    dispatch = ct.build_compact_tool_dispatch()

    bad_scope = dispatch["inspect_and_audit"](scope="nonexistent_scope")  # type: ignore[arg-type]
    assert bad_scope["ok"] is False
    assert bad_scope["error_code"] == "INVALID_ACTION"
    assert "overview" in bad_scope["allowed_actions"]
    assert "scope" in bad_scope["required_params"]
    assert bad_scope.get("recovery_hint")

    bad_act = dispatch["plan_and_reshape"](action="nuke_board")  # type: ignore[arg-type]
    assert bad_act["ok"] is False
    assert "board_reshape" in bad_act["allowed_actions"]

    # Missing required project_path for overview
    missing_pp = dispatch["inspect_and_audit"](scope="overview", project_path="")
    assert missing_pp["ok"] is False
    assert missing_pp["error_code"] == "MISSING_REQUIRED_PARAMS"
    assert "project_path" in missing_pp["required_params"]
    assert "project_path" in missing_pp["missing_params"]

    # Missing required output_dir for confirmed board_reshape execution
    missing_out = dispatch["plan_and_reshape"](
        action="board_reshape", project_path=str(CASE_ESP32), confirmed=True
    )
    assert missing_out["ok"] is False
    assert "output_dir" in missing_out["missing_params"]

    # Invalid options type and invalid JSON string
    bad_opt = dispatch["lookup_part_and_physics"](action="list_stackups", options=12345)  # type: ignore[arg-type]
    assert bad_opt["ok"] is False
    assert bad_opt["error_code"] == "INVALID_OPTIONS"

    bad_json_opt = dispatch["lookup_part_and_physics"](action="list_stackups", options="{broken")  # type: ignore[arg-type]
    assert bad_json_opt["ok"] is False
    assert bad_json_opt["error_code"] == "INVALID_OPTIONS"

    # Extra unknown option keys must be silently filtered against signature without TypeError
    ok_filtered = dispatch["lookup_part_and_physics"](
        action="list_stackups", options={"unknown_extra_param": 999}
    )
    assert "stackups" in ok_filtered

    # Valid JSON-encoded string options work cleanly
    ok_json_opt = dispatch["diagnose_lab_and_sim"](
        action="trace_rf_chain", project_path=str(CASE_ESP32), options='{"max_hops": 4}'  # type: ignore[arg-type]
    )
    assert "chains" in ok_json_opt


def test_dynamic_monkeypatch_after_dispatch_creation_and_custom_module_ns(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Dispatch built BEFORE monkeypatch must resolve live attrs; custom `module_ns` and exception wrapping work."""
    dispatch = ct.build_compact_tool_dispatch()
    monkeypatch.setattr(mcp_mod, "list_stackups_and_materials", lambda: {"ok": True, "sentinel": "late_patch"})
    assert dispatch["lookup_part_and_physics"](action="list_stackups")["sentinel"] == "late_patch"

    # Exception in underlying handler must return structured error, never crash
    def _boom() -> dict[str, Any]:
        raise RuntimeError("simulated backend failure")

    monkeypatch.setattr(mcp_mod, "list_stackups_and_materials", _boom)
    err_res = dispatch["lookup_part_and_physics"](action="list_stackups")
    assert err_res["ok"] is False
    assert err_res["error_code"] == "TOOL_EXECUTION_ERROR"
    assert "simulated backend failure" in err_res["error"]
    assert err_res.get("recovery_hint")

    # Custom module_ns isolation
    custom_dispatch = ct.build_compact_tool_dispatch(
        module_ns={"list_stackups_and_materials": lambda: {"ok": True, "from_custom_ns": True}}
    )
    assert custom_dispatch["lookup_part_and_physics"](action="list_stackups")["from_custom_ns"] is True


def test_dynamic_routing_reaches_all_42_canonical_handlers(monkeypatch: pytest.MonkeyPatch) -> None:
    """Every single one of the 42 canonical handlers must be dynamically reachable via the 8 facades."""
    hit: set[str] = set()

    for spec in TOOL_REGISTRY:
        def _make(tool_name: str):
            def _stub(**kw: Any) -> dict[str, Any]:
                hit.add(tool_name)
                return {"ok": True, "canonical": tool_name, "kw": kw}
            return _stub
        monkeypatch.setattr(mcp_mod, spec.handler_attr, _make(spec.name))

    # Verify monkeypatch works even when dispatch was built before monkeypatching via custom check
    dispatch = ct.build_compact_tool_dispatch()

    for facade, amap in ct.COMPACT_ACTION_MAP.items():
        for act, targets in amap.items():
            if facade == "inspect_and_audit":
                res = dispatch[facade](scope=act, project_path="p.eprj3")
                assert res["canonical"] == targets[0]
            elif facade == "lookup_part_and_physics":
                res = dispatch[facade](action=act, query="STM32F411CEU6", project_path="p.eprj3")
                assert res["canonical"] == targets[0]
            elif facade == "diagnose_lab_and_sim":
                res = dispatch[facade](action=act, project_path="p.eprj3")
                assert res["canonical"] == targets[0]
            elif facade == "plan_and_reshape":
                if len(targets) == 2:
                    r0 = dispatch[facade](action=act, project_path="p.eprj3", confirmed=False)
                    r1 = dispatch[facade](
                        action=act, project_path="p.eprj3", confirmed=True, options={"output_dir": "out", "actions": []}
                    )
                    assert r0["canonical"] == targets[0]
                    assert r1["canonical"] == targets[1]
                else:
                    r1 = dispatch[facade](
                        action=act,
                        project_path="p.eprj3",
                        confirmed=True,
                        options={"target_mcu": "ESP32-S3", "output_dir": "out"},
                    )
                    assert r1["canonical"] == targets[0]
            elif facade == "route_and_dfm_fix":
                res = dispatch[facade](action=act, project_path="p.eprj3", confirmed=False, options={"output_dir": "out"})
                assert res["canonical"] == targets[0]
            elif facade == "sync_firmware_and_diff":
                res = dispatch[facade](
                    action=act,
                    project_path="v1.eprj3",
                    confirmed=False,
                    options={"firmware_path": "pins.h", "new_project_path": "v2.eprj3"},
                )
                assert res["canonical"] == targets[0]
            elif facade == "validate_and_export":
                res = dispatch[facade](action=act, project_path="p.eprj3")
                assert res["canonical"] == targets[0]
            elif facade == "manage_pitfall_memory":
                res = dispatch[facade](action=act)
                assert res["canonical"] == targets[0]

    assert hit == set(TOOL_REGISTRY_BY_NAME.keys())
    assert len(hit) == 42


def test_create_compact_mcp_server_registers_8_tools_and_executes_real_call(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """`create_compact_mcp_server()` must expose only the 8 compact tools and return valid traced JSON."""
    trace_file = tmp_path / "compact_mcp_trace.jsonl"
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(trace_file))

    server = ct.create_compact_mcp_server("rf-pilot-compact-test")
    tools = server._tool_manager.list_tools()
    tool_names = [t.name for t in tools]
    assert len(tools) == 8
    assert tool_names == list(ct.COMPACT_TOOL_NAMES)

    for tool in tools:
        props = tool.parameters.get("properties") or {}
        sel = "scope" if tool.name == "inspect_and_audit" else "action"
        assert sel in props
        assert props[sel].get("enum") == list(ct.COMPACT_ACTION_MAP[tool.name].keys())

    # Execute real tool call via MCP server
    res_stack = asyncio.run(server.call_tool("lookup_part_and_physics", {"action": "list_stackups"}))
    raw_text = res_stack.content[0].text
    parsed_stack = json.loads(raw_text)
    assert "JLC04161H-3313" in parsed_stack["stackups"]

    res_ov = asyncio.run(
        server.call_tool("inspect_and_audit", {"scope": "overview", "project_path": str(CASE_ESP32)})
    )
    parsed_ov = json.loads(res_ov.content[0].text)
    assert "epcb2_path" in parsed_ov
    assert parsed_ov["copper_layers"]

    # Trace file written via _mcp_json_with_trace
    assert trace_file.is_file()
    lines = [json.loads(line) for line in trace_file.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(lines) == 2
    assert lines[0]["tool"] == "lookup_part_and_physics"
    assert lines[1]["tool"] == "inspect_and_audit"


def test_orchestrator_compact_mode_tracks_acceptance_and_passes_only_8_tools(tmp_path: Path) -> None:
    """`run_rf_agent(..., tool_mode='compact')` sends exactly 8 schemas and tracks compact fix/validate acceptance."""
    from rf_pilot.agent.orchestrator import run_rf_agent
    from rf_pilot.agent.providers import ChatTurnResponse, ToolCallItem

    seen_tool_counts: list[int] = []

    class _MockCompactProvider:
        vendor_id = "mock_small_llm"
        model_name = "mock-14b"

        def __init__(self) -> None:
            self.calls = 0

        def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
            self.calls += 1
            seen_tool_counts.append(len(tools))
            if self.calls == 1:
                return ChatTurnResponse(
                    content="",
                    tool_calls=[
                        ToolCallItem(
                            id="c1",
                            name="route_and_dfm_fix",
                            arguments={
                                "action": "rf_fix",
                                "project_path": str(CASE_ESP32),
                                "options": {"output_dir": str(tmp_path / "rf_out"), "net_name": "RF_ANT"},
                            },
                        )
                    ],
                )
            if self.calls == 2:
                return ChatTurnResponse(
                    content="",
                    tool_calls=[
                        ToolCallItem(
                            id="c2",
                            name="validate_and_export",
                            arguments={"action": "validate_lceda", "project_path": str(tmp_path / "rf_out")},
                        )
                    ],
                )
            return ChatTurnResponse(content="Done in compact mode.")

    res = run_rf_agent(
        provider=_MockCompactProvider(),
        user_prompt="优化 ESP32 RF_ANT 50欧姆走线",
        output_dir=tmp_path / "run_compact",
        tool_mode="compact",
        tool_overrides={
            "route_and_dfm_fix": lambda **_kw: {"ok": True, "acceptance_passed": True, "before_score": 55, "after_score": 96},
            "validate_and_export": lambda **_kw: {"available": True, "native_drc": {"clearance_error_count": 0}},
        },
    )
    assert seen_tool_counts == [8, 8, 8]
    assert res.acceptance_passed is True
    assert res.tool_calls_executed == 2
    rec = json.loads(Path(res.record_path).read_text(encoding="utf-8"))
    assert rec["tool_mode"] == "compact"


def test_orchestrator_dynamic_mode_routes_top_k_and_unlocks_via_discover_tools(tmp_path: Path) -> None:
    """`run_rf_agent(..., tool_mode='dynamic')` sends pruned Top-K + discover_tools and unlocks on Turn 2."""
    from rf_pilot.agent.orchestrator import run_rf_agent
    from rf_pilot.agent.providers import ChatTurnResponse, ToolCallItem

    seen_tool_names: list[list[str]] = []

    class _MockDynamicProvider:
        vendor_id = "mock_dyn_llm"
        model_name = "mock-7b"

        def __init__(self) -> None:
            self.calls = 0

        def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
            self.calls += 1
            names = [t["function"]["name"] for t in tools]
            seen_tool_names.append(names)
            if self.calls == 1:
                return ChatTurnResponse(
                    content="",
                    tool_calls=[ToolCallItem(id="d1", name="discover_tools", arguments={"query": "export gerber bom manufacturing pack"})],
                )
            return ChatTurnResponse(content="Unlocked Gerber export.")

    res = run_rf_agent(
        provider=_MockDynamicProvider(),
        user_prompt="帮我做 2.45GHz 射频走线调宽",
        output_dir=tmp_path / "run_dynamic",
        tool_mode="dynamic",
        dynamic_top_k=8,
    )
    assert len(seen_tool_names) == 2
    assert "discover_tools" in seen_tool_names[0]
    assert "apply_rf_fix" in seen_tool_names[0]
    assert len(seen_tool_names[0]) <= 11
    assert "export_manufacturing_pack" in seen_tool_names[1]
    assert res.tool_calls_executed == 1
    rec = json.loads(Path(res.record_path).read_text(encoding="utf-8"))
    assert rec["tool_mode"] == "dynamic"
