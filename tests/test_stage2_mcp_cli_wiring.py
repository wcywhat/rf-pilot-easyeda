"""Integration tests for Stage-2 MCP tools (#32-#34), Agent Orchestrator recovery enrichment, and CLI commands.

Covers:
- MCP Tool #32 `visual_board_review` & CLI `rf-pilot visual-review`
- MCP Tool #33 `diff_project_versions` & CLI `rf-pilot diff`
- MCP Tool #34 `pull_workspace_project` & CLI `rf-pilot pull-project`
- CLI `rf-pilot init` environment doctor & MCP config generator
- Automatic `error_code` + `recovery_hint` injection across `_mcp_json_with_trace` and `run_rf_agent`
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch, run_rf_agent
from rf_pilot.agent.providers import ChatTurnResponse, LLMProvider, ToolCallItem
from rf_pilot.cli import main as cli_main
from rf_pilot.mcp_server import (
    mcp,
    mcp_diff_project_versions,
    mcp_pull_workspace_project,
    mcp_visual_board_review,
)


CASE5_DIR = Path(__file__).resolve().parents[1] / "cases" / "full_board_reshape_4layer"


def _clone_case5(dst: Path) -> Path:
    shutil.copytree(CASE5_DIR, dst)
    return dst


def test_stage2_34_tools_registered_across_mcp_agent_and_prompt() -> None:
    mcp_names = {t.name for t in mcp._tool_manager.list_tools()}
    schema_names = {s["function"]["name"] for s in TOOL_SCHEMAS}
    dispatch = _default_tool_dispatch()

    assert len(mcp_names) == 38
    assert len(TOOL_SCHEMAS) == 38
    assert len(dispatch) == 38
    assert mcp_names == schema_names == set(dispatch.keys())

    for new_tool in (
        "visual_board_review",
        "diff_project_versions",
        "pull_workspace_project",
        "find_alternative_part",
        "audit_thermal_and_mcad",
        "sync_firmware_pinmux",
        "analyze_pdn_impedance",
    ):
        assert new_tool in mcp_names
        assert new_tool in SYSTEM_PROMPT


def test_mcp_and_cli_diff_project_versions_and_init_wizard(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_trace.jsonl"))
    v1 = _clone_case5(tmp_path / "v1_proj")
    v2 = _clone_case5(tmp_path / "v2_proj")

    # MCP diff_project_versions
    diff_out = tmp_path / "mcp_diff_out"
    res = json.loads(
        mcp_diff_project_versions(
            old_project_path=str(v1),
            new_project_path=str(v2),
            output_dir=str(diff_out),
            run_preflight_diff=False,
            run_bus_timing_diff=False,
        )
    )
    assert res["ok"] is True
    assert res["summary"]["has_changes"] is False
    assert Path(res["artifacts"]["html"]).is_file()
    assert Path(res["artifacts"]["png"]).is_file()

    # CLI rf-pilot diff
    cli_diff_out = tmp_path / "cli_diff_out"
    rc = cli_main(["diff", str(v1), str(v2), "--out", str(cli_diff_out), "--no-preflight", "--no-bus-timing"])
    captured = capsys.readouterr().out
    assert rc == 0
    cli_diff_json = json.loads(captured)
    assert cli_diff_json["ok"] is True
    assert (cli_diff_out / "project_diff_visual.png").is_file()

    # CLI rf-pilot init --host antigravity --write ...
    cfg_path = tmp_path / "mcp_config.json"
    rc_init = cli_main(["init", "--host", "antigravity", "--write", str(cfg_path)])
    init_out = json.loads(capsys.readouterr().out)
    assert rc_init == 0
    assert init_out["ok"] is True
    assert cfg_path.is_file()
    saved_cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    assert "rf-pilot-easyeda" in saved_cfg["mcpServers"]


def test_mcp_recovery_hint_injection_on_visual_review_and_missing_file(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_trace.jsonl"))

    # 1. Missing project path automatically injects FILE_NOT_FOUND + recovery_hint
    missing_res = json.loads(
        mcp_visual_board_review(
            project_path=str(tmp_path / "does_not_exist.eprj3"),
            output_dir=str(tmp_path / "vr_missing"),
        )
    )
    assert missing_res["ok"] is False
    assert missing_res["error_code"] == "FILE_NOT_FOUND"
    assert len(missing_res["recovery_hint"]) > 15

    # 2. Pull workspace project when mocked session list returns empty -> LIVE_EASYEDA_WINDOW_NOT_OPEN + recovery_hint
    from rf_pilot.eda import workspace_pull

    monkeypatch.setattr(workspace_pull.LcedaCli, "list_sessions", lambda self: [])
    pull_res = json.loads(mcp_pull_workspace_project(list_only=True))
    assert pull_res["ok"] is False
    assert pull_res["error_code"] == "LIVE_EASYEDA_WINDOW_NOT_OPEN"
    assert "inspect_active_easyeda" in pull_res["recovery_hint"]


def test_orchestrator_injects_recovery_hint_into_agent_tool_messages(tmp_path: Path) -> None:
    class _TwoTurnMockProvider(LLMProvider):
        vendor_id = "mock"
        model_name = "mock-small-llm"

        def __init__(self) -> None:
            self.seen_tool_payload: dict[str, object] = {}

        def chat(self, messages: list[dict[str, object]], tools: list[dict[str, object]]) -> ChatTurnResponse:
            tool_msgs = [m for m in messages if m.get("role") == "tool"]
            if not tool_msgs:
                return ChatTurnResponse(
                    content="",
                    tool_calls=[
                        ToolCallItem(
                            id="call_1",
                            name="visual_board_review",
                            arguments={"project_path": "nonexistent_board.eprj3"},
                        )
                    ],
                    prompt_tokens=10,
                    completion_tokens=10,
                )
            self.seen_tool_payload = json.loads(str(tool_msgs[-1]["content"]))
            return ChatTurnResponse(
                content="Detected missing file via recovery_hint; asking user for valid project_path.",
                tool_calls=[],
                prompt_tokens=15,
                completion_tokens=12,
            )

    prov = _TwoTurnMockProvider()
    res = run_rf_agent(prov, "Check visual aesthetics on nonexistent_board.eprj3", tmp_path / "agent_run", max_turns=3)
    assert res.turns == 2
    assert prov.seen_tool_payload.get("error_code") == "FILE_NOT_FOUND"
    assert isinstance(prov.seen_tool_payload.get("recovery_hint"), str) and prov.seen_tool_payload["recovery_hint"]


def test_mcp_and_orchestrator_tool_schemas_100pct_parity() -> None:
    """RT-009a/c: Programmatically enforce 100% schema parity across all 38 tools and rule count descriptions."""
    mcp_tools = {t.name: t for t in mcp._tool_manager.list_tools()}
    orch_tools = {s["function"]["name"]: s["function"] for s in TOOL_SCHEMAS}

    assert len(mcp_tools) == 38
    assert len(orch_tools) == 38
    assert set(mcp_tools.keys()) == set(orch_tools.keys())

    # Explicit Red-Team drift regression checks
    assert "live_session_id" in orch_tools["apply_board_fix"]["parameters"]["properties"]
    assert "live_session_id" in orch_tools["sync_bom_and_run_erc"]["parameters"]["properties"]
    assert "session_id" in orch_tools["search_lcsc_part"]["parameters"]["properties"]
    assert "output_dir" in orch_tools["preflight_check"]["parameters"]["properties"]

    for tool_name in sorted(mcp_tools):
        m_params = mcp_tools[tool_name].parameters
        o_params = orch_tools[tool_name]["parameters"]

        m_props = m_params.get("properties") or {}
        o_props = o_params.get("properties") or {}
        assert set(m_props.keys()) == set(o_props.keys()), (
            f"Property key drift on '{tool_name}': "
            f"mcp_only={sorted(set(m_props) - set(o_props))}, orch_only={sorted(set(o_props) - set(m_props))}"
        )

        m_req = set(m_params.get("required") or [])
        o_req = set(o_params.get("required") or [])
        assert m_req == o_req, (
            f"Required field drift on '{tool_name}': mcp={sorted(m_req)} vs orch={sorted(o_req)}"
        )

        for prop_name in sorted(m_props):
            m_def = m_props[prop_name].get("default")
            o_def = o_props[prop_name].get("default")
            if m_def is not None and o_def is not None:
                assert m_def == o_def, (
                    f"Default value drift on '{tool_name}.{prop_name}': mcp={m_def!r} vs orch={o_def!r}"
                )

        # Ensure no stale 60+/73/81 preflight rule count remains in tool descriptions
        for desc in (mcp_tools[tool_name].description or "", orch_tools[tool_name].get("description") or ""):
            for stale in ("60+ preflight", "73-rule", "81-rule", "60+ 项", "73 项", "81 项"):
                assert stale not in desc, f"Stale rule count {stale!r} found in '{tool_name}' description: {desc}"

    for stale_prompt in ("60+项", "60+ 项", "73 项", "81 项"):
        assert stale_prompt not in SYSTEM_PROMPT, f"Stale rule count {stale_prompt!r} found in SYSTEM_PROMPT"

