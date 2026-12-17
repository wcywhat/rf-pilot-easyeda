"""Tests for RF-Pilot FastMCP Server, 12-vendor provider registry, and ReAct Agent self-correction loop."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from rf_pilot.agent.orchestrator import run_rf_agent
from rf_pilot.agent.providers import (
    VENDOR_PRESETS,
    ChatTurnResponse,
    ToolCallItem,
    _extract_fallback_tool_calls,
)
from rf_pilot.mcp_server import (
    mcp,
    mcp_apply_rf_fix,
    mcp_calculate_impedance,
    mcp_diagnose_rf_pcb,
    mcp_inspect_project,
    mcp_list_stackups,
)


CASE1_DIR = str(Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer")


def test_mcp_server_exposes_all_6_tools_and_executes_real_case1(tmp_path: Path):
    tool_names = set(mcp._tool_manager._tools.keys())
    expected = {
        "inspect_project",
        "list_stackups",
        "calculate_impedance",
        "diagnose_rf_pcb",
        "apply_rf_fix",
        "validate_with_lceda",
    }
    assert expected.issubset(tool_names)

    ov = json.loads(mcp_inspect_project(CASE1_DIR))
    assert "RF_ANT" in ov["likely_rf_or_hs_nets"]
    assert ov["stackup_resolution"]["source"] == "epcb2_layer_phys"

    st = json.loads(mcp_list_stackups())
    assert "JLC04161H-7628" in st["stackups"]
    assert "ROGERS_RO4350B" in st["materials"]

    calc = json.loads(mcp_calculate_impedance(mode="microstrip", stackup_name="JLC04161H-7628", freq_ghz=2.45))
    assert abs(calc["z0_ohm"] - 50.0) < 0.05

    diag = json.loads(mcp_diagnose_rf_pcb(CASE1_DIR, net_name="RF_ANT", freq_ghz=2.45))
    assert diag["sharp_corner_count"] == 2
    assert diag["has_antenna_keepout"] is False

    fix = json.loads(mcp_apply_rf_fix(CASE1_DIR, str(tmp_path / "mcp_out"), net_name="RF_ANT", freq_ghz=2.45))
    assert fix["acceptance_passed"] is True
    assert Path(fix["report_html"]).is_file()


def test_vendor_registry_supports_12_global_vendors_and_fallback_parser():
    assert len(VENDOR_PRESETS) >= 12
    calls = _extract_fallback_tool_calls('```json\n{"tool": "inspect_project", "arguments": {"project_path": "a"}}\n```')
    assert len(calls) == 1
    assert calls[0].name == "inspect_project"
    assert calls[0].arguments["project_path"] == "a"


class _ScriptedSelfCorrectingProvider:
    """Deterministic test double verifying the Agent ReAct state machine and DRC retry loop."""

    vendor_id = "scripted_test"
    model_name = "test-model-v1"

    def __init__(self, out_dir: str):
        self.out_dir = out_dir
        self.step = 0

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        self.step += 1
        if self.step == 1:
            return ChatTurnResponse(
                content="先检查工程网络与叠层。",
                tool_calls=[ToolCallItem("c1", "inspect_project", {"project_path": CASE1_DIR})],
                prompt_tokens=100,
                completion_tokens=20,
                model_version="test-model-v1.0",
            )
        if self.step == 2:
            return ChatTurnResponse(
                content="运行 10 项射频体检。",
                tool_calls=[ToolCallItem("c2", "diagnose_rf_pcb", {"project_path": CASE1_DIR, "net_name": "RF_ANT"})],
                prompt_tokens=150,
                completion_tokens=25,
                model_version="test-model-v1.0",
            )
        if self.step == 3:
            return ChatTurnResponse(
                content="首轮按 6 mil 净距执行安全修补。",
                tool_calls=[
                    ToolCallItem(
                        "c3",
                        "apply_rf_fix",
                        {
                            "project_path": CASE1_DIR,
                            "output_dir": f"{self.out_dir}/round1",
                            "net_name": "RF_ANT",
                            "min_clearance_mil": 6.0,
                        },
                    )
                ],
                prompt_tokens=200,
                completion_tokens=30,
                model_version="test-model-v1.0",
            )
        if self.step == 4:
            return ChatTurnResponse(
                content="调用嘉立创原生 DRC 检验首轮修补。",
                tool_calls=[
                    ToolCallItem(
                        "c4",
                        "validate_with_lceda",
                        {"project_path": f"{self.out_dir}/round1/patched_project", "net_name": "RF_ANT"},
                    )
                ],
                prompt_tokens=220,
                completion_tokens=25,
                model_version="test-model-v1.0",
            )
        if self.step == 5:
            # Verify tool result from round 1 reported clearance_error_count == 2, so Agent retries with 8.0 mil!
            last_tool = json.loads(messages[-1]["content"])
            assert last_tool["native_drc"]["clearance_error_count"] == 2
            return ChatTurnResponse(
                content="首轮 DRC 报 2 项间距冲突，调大安全净距至 8 mil 自纠重试。",
                tool_calls=[
                    ToolCallItem(
                        "c5",
                        "apply_rf_fix",
                        {
                            "project_path": CASE1_DIR,
                            "output_dir": f"{self.out_dir}/round2",
                            "net_name": "RF_ANT",
                            "min_clearance_mil": 8.0,
                        },
                    )
                ],
                prompt_tokens=260,
                completion_tokens=30,
                model_version="test-model-v1.0",
            )
        if self.step == 6:
            return ChatTurnResponse(
                content="复检第二轮 DRC。",
                tool_calls=[
                    ToolCallItem(
                        "c6",
                        "validate_with_lceda",
                        {"project_path": f"{self.out_dir}/round2/patched_project", "net_name": "RF_ANT"},
                    )
                ],
                prompt_tokens=280,
                completion_tokens=20,
                model_version="test-model-v1.0",
            )
        return ChatTurnResponse(
            content="已完成射频闭环优化：阻抗修至 50.0Ω，2 处直角已清零，缝合孔覆盖率 100%，二轮复检 DRC 0 间距冲突。",
            tool_calls=[],
            prompt_tokens=300,
            completion_tokens=45,
            model_version="test-model-v1.0",
        )


def test_agent_orchestrator_self_corrects_on_drc_failure_and_writes_trace(tmp_path: Path):
    lceda_calls = {"n": 0}

    def fake_lceda_check(project_path: str, net_name: str = "RF_ANT", rebuild_copper: bool = True) -> dict[str, Any]:
        lceda_calls["n"] += 1
        if lceda_calls["n"] == 1:
            return {"available": True, "native_drc": {"ran": True, "passed": False, "clearance_error_count": 2}}
        return {"available": True, "native_drc": {"ran": True, "passed": True, "clearance_error_count": 0}}

    provider = _ScriptedSelfCorrectingProvider(str(tmp_path))
    res = run_rf_agent(
        provider=provider,
        user_prompt="帮我把 ESP32 4层板的 2.45GHz 天线馈线修到 50Ω 并过 DRC",
        output_dir=tmp_path / "agent_run",
        tool_overrides={"validate_with_lceda": fake_lceda_check},
        cli_command_hint="rf-pilot agent --vendor test ...",
    )

    assert res.acceptance_passed is True
    assert res.tool_calls_executed == 6
    assert res.turns == 7
    assert Path(res.trace_path).is_file()
    assert Path(res.record_path).is_file()

    record = json.loads(Path(res.record_path).read_text(encoding="utf-8"))
    assert record["model_version"] == "test-model-v1.0"
    assert record["acceptance_passed"] is True
    assert record["last_fix_result"]["after_score"] == 100
