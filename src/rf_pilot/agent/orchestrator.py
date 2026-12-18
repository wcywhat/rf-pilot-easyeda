"""Autonomous RF-Pilot Agent Orchestrator with ReAct tool-calling loop and reproducible run logging."""

from __future__ import annotations

import json
import subprocess
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

from rf_pilot.mcp_server import (
    apply_diff_pair_fix_json,
    apply_rf_fix_json,
    calculate_transmission_line,
    diagnose_diff_pair_json,
    diagnose_rf_pcb_json,
    extract_circuit_digest_json,
    highlight_in_easyeda_json,
    inspect_active_easyeda_json,
    inspect_project_overview,
    list_stackups_and_materials,
    preflight_check_json,
    trace_rf_chain_json,
    validate_with_lceda_json,
)
from .providers import LLMProvider


SYSTEM_PROMPT = """你是 RF-Pilot for EasyEDA 的首席射频硬件 AI Agent。
你的任务是通过调用确定性射频物理与几何工具，端到端完成 EasyEDA Pro (.eprj3/.epcb2) 射频/高速 PCB 的诊断、安全调优与 DRC 闭环验证。

严格工作流纪律：
1. 绝不凭空心算特性阻抗、波长或坐标！所有物理计算和文件改写必须通过工具执行。
2. 先调用 `inspect_project` 摸清网络列表、器件位号与物理叠层来源（是否缺 LAYER_PHYS）；如果板子里的射频线是匿名网络（例如 `$23N14149`），先调用 `trace_rf_chain` 从天线座/射频芯片自动追踪完整射频链。
3. 再调用 `diagnose_rf_pcb` 获取 10 项完整射频体检报告。
4. 综合权衡叠层与安全间距后，调用 `apply_rf_fix` 执行安全改写并生成 `report.html`。
5. 如果要求跑官方实机验证，调用 `validate_with_lceda` 触发重铺铜与原生 DRC；如果返回 `clearance_error_count > 0`，必须调大 `min_clearance_mil`（如从 6 提到 8 或 10）或切换更薄介质叠层（如 `JLC04161H-3313`）再次调用 `apply_rf_fix` 自纠重试，直到间距报错清零！
6. 最终用清晰简洁的中文向工程师汇报：优化前后量化对比（阻抗、拐角、缝合孔覆盖率、净空区、DRC 结果）以及残留风险建议。
"""


TOOL_SCHEMAS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "inspect_active_easyeda",
            "description": "直接从用户当前打开的嘉立创EDA客户端窗口只读抓取活跃 PCB（含未保存画布与内嵌器件库），一键执行上电防呆前置体检、射频链追踪、射频/差分诊断与实时原生 DRC。",
            "parameters": {
                "type": "object",
                "properties": {
                    "output_dir": {"type": "string", "default": "output/active_easyeda"},
                    "session_id": {"type": "string"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "highlight_in_easyeda",
            "description": "遥控当前打开的嘉立创EDA客户端 PCB 画布：将镜头自动缩放飞到指定器件位号(如 ['U3','C4'])、网络走线(如 ['VCC+3.3V'])、图元ID或(x,y) mil 坐标处，高亮选中目标并绘制无损雷达定位圈与吐司提示。",
            "parameters": {
                "type": "object",
                "properties": {
                    "designators": {"type": "array", "items": {"type": "string"}},
                    "nets": {"type": "array", "items": {"type": "string"}},
                    "primitive_ids": {"type": "array", "items": {"type": "string"}},
                    "location_mil": {"type": "array", "items": {"type": "number"}},
                    "radius_mil": {"type": "number", "default": 90.0},
                    "message": {"type": "string"},
                    "clear_only": {"type": "boolean", "default": False},
                    "session_id": {"type": "string"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "inspect_project",
            "description": "查看 .eprj3/.epcb2 工程的网络列表、器件、铜层以及 LAYER_PHYS 物理叠层是否填写。",
            "parameters": {
                "type": "object",
                "properties": {"project_path": {"type": "string"}},
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "extract_circuit_digest",
            "description": "提取整板浓缩电路拓扑摘要（电源树与稳压芯片耐压/压差规格、主控每个引脚连接与外围阻容感真实数值、射频匹配网络 ABCD 矩阵阻抗、接口/晶振/LED 清单），供原理级审查使用。",
            "parameters": {
                "type": "object",
                "properties": {"project_path": {"type": "string"}},
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "preflight_check",
            "description": "执行上电启动与致命走线前置防呆体检（铜皮断路/飞线、LDO与芯片退耦电容距离、晶振保护、EN/USB极性/UART收发错接、无线模组板载天线净空）。",
            "parameters": {
                "type": "object",
                "properties": {"project_path": {"type": "string"}},
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "trace_rf_chain",
            "description": "从天线座(IPEX/SMA/ANT)或射频芯片(AP6212/ESP32/SX1262等)自动顺藤摸瓜追踪整条射频链，自动识别匿名射频网络(如 $23N14149)和 π/T 型匹配元件。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "max_hops": {"type": "integer", "default": 6},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "list_stackups",
            "description": "查询内置的嘉立创官方 2/4/6 层叠层与 Rogers 射频板材介电参数库。",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "calculate_impedance",
            "description": "使用确定性物理引擎计算微带线/CPWG/带状线/差分线的精确阻抗、推荐线宽与插损(dB/cm)。",
            "parameters": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": [
                            "microstrip",
                            "cpwg",
                            "cpw",
                            "stripline",
                            "coupled_microstrip",
                            "coupled_stripline",
                        ],
                    },
                    "target_z0_ohm": {"type": "number", "default": 50.0},
                    "stackup_name": {"type": "string", "default": "JLC04161H-7628"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                    "coplanar_gap_mil": {"type": "number"},
                    "width_mil": {"type": "number"},
                    "spacing_mil": {"type": "number"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "diagnose_rf_pcb",
            "description": "对指定射频网络执行全部 10 项确定性电磁与几何体检，返回结构化缺陷列表与评分。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "net_name": {"type": "string"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                    "target_z0_ohm": {"type": "number", "default": 50.0},
                    "stackup_name": {"type": "string"},
                    "z0_tolerance_pct": {"type": "number", "default": 5.0},
                },
                "required": ["project_path", "net_name"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "apply_rf_fix",
            "description": "执行碰撞安全避让修补（50Ω调宽、45°倒角、SUTURE缝合孔与回流地孔、天线净空REGION）并输出交互式 HTML 报告。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                    "net_name": {"type": "string"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                    "target_z0_ohm": {"type": "number", "default": 50.0},
                    "stackup_name": {"type": "string"},
                    "min_clearance_mil": {"type": "number", "default": 6.0},
                },
                "required": ["project_path", "output_dir", "net_name"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "diagnose_diff_pair",
            "description": "对高速差分对（如 USB 90Ω / HDMI 100Ω）进行耦合阻抗、长度失配、跨分割与换层回流地过孔体检。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "pos_net": {"type": "string"},
                    "neg_net": {"type": "string"},
                    "freq_ghz": {"type": "number", "default": 0.48},
                    "target_zdiff_ohm": {"type": "number", "default": 90.0},
                    "stackup_name": {"type": "string"},
                },
                "required": ["project_path", "pos_net", "neg_net"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "apply_diff_pair_fix",
            "description": "自动调优高速差分对线宽至目标差分阻抗（如 90Ω）并在换层过孔旁对称补齐 GND 回流地过孔。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                    "pos_net": {"type": "string"},
                    "neg_net": {"type": "string"},
                    "freq_ghz": {"type": "number", "default": 0.48},
                    "target_zdiff_ohm": {"type": "number", "default": 90.0},
                    "stackup_name": {"type": "string"},
                },
                "required": ["project_path", "output_dir", "pos_net", "neg_net"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "validate_with_lceda",
            "description": "调用本机嘉立创EDA专业版 CLI (lceda-pro) 执行官方格式校验、后台重新铺铜保存与原生 DRC 检查。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "net_name": {"type": "string", "default": "RF_ANT"},
                    "rebuild_copper": {"type": "boolean", "default": True},
                },
                "required": ["project_path"],
            },
        },
    },
]


def _default_tool_dispatch() -> dict[str, Callable[..., dict[str, Any]]]:
    return {
        "inspect_active_easyeda": inspect_active_easyeda_json,
        "highlight_in_easyeda": highlight_in_easyeda_json,
        "inspect_project": inspect_project_overview,
        "extract_circuit_digest": extract_circuit_digest_json,
        "preflight_check": preflight_check_json,
        "trace_rf_chain": trace_rf_chain_json,
        "list_stackups": list_stackups_and_materials,
        "calculate_impedance": calculate_transmission_line,
        "diagnose_rf_pcb": diagnose_rf_pcb_json,
        "apply_rf_fix": apply_rf_fix_json,
        "diagnose_diff_pair": diagnose_diff_pair_json,
        "apply_diff_pair_fix": apply_diff_pair_fix_json,
        "validate_with_lceda": validate_with_lceda_json,
    }


def _current_git_commit() -> str:
    repo_root = Path(__file__).resolve().parents[3]
    try:
        p = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=str(repo_root) if (repo_root / ".git").exists() else None,
            capture_output=True,
            text=True,
            timeout=5,
        )
        return p.stdout.strip() or "uncommitted"
    except Exception:
        return "unknown"


@dataclass
class AgentRunResult:
    vendor_id: str
    model_name: str
    model_version: str
    git_commit: str
    user_prompt: str
    final_answer: str
    turns: int
    tool_calls_executed: int
    prompt_tokens: int
    completion_tokens: int
    elapsed_sec: float
    acceptance_passed: bool
    last_fix_result: dict[str, Any] | None = None
    last_lceda_validation: dict[str, Any] | None = None
    trace_path: str = ""
    record_path: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def run_rf_agent(
    provider: LLMProvider,
    user_prompt: str,
    output_dir: str | Path,
    max_turns: int = 10,
    tool_overrides: dict[str, Callable[..., dict[str, Any]]] | None = None,
    cli_command_hint: str = "",
) -> AgentRunResult:
    """Execute the full autonomous RF-Pilot ReAct tool loop and persist competition-ready run logs."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    trace_path = out_dir / "trace.jsonl"
    record_path = out_dir / "run_record.json"

    dispatch = _default_tool_dispatch()
    if tool_overrides:
        dispatch.update(tool_overrides)

    messages: list[dict[str, Any]] = [
        {"role": "system", "content": SYSTEM_PROMPT},
        {"role": "user", "content": user_prompt},
    ]

    t0 = time.perf_counter()
    total_prompt_tok = 0
    total_comp_tok = 0
    total_tool_calls = 0
    model_version = provider.model_name
    final_answer = ""
    last_fix: dict[str, Any] | None = None
    last_lceda: dict[str, Any] | None = None

    with trace_path.open("w", encoding="utf-8", newline="\n") as trace_f:
        def _log(event: dict[str, Any]) -> None:
            trace_f.write(json.dumps(event, ensure_ascii=False) + "\n")
            trace_f.flush()

        _log({"event": "start", "vendor": provider.vendor_id, "model": provider.model_name, "prompt": user_prompt})

        for turn in range(1, max_turns + 1):
            resp = provider.chat(messages, TOOL_SCHEMAS)
            total_prompt_tok += resp.prompt_tokens
            total_comp_tok += resp.completion_tokens
            if resp.model_version:
                model_version = resp.model_version

            _log(
                {
                    "event": "llm_turn",
                    "turn": turn,
                    "model_version": model_version,
                    "content": resp.content,
                    "tool_calls": [asdict(tc) for tc in resp.tool_calls],
                    "tokens": {"prompt": resp.prompt_tokens, "completion": resp.completion_tokens},
                }
            )

            if not resp.tool_calls:
                final_answer = resp.content
                break

            assistant_msg: dict[str, Any] = {
                "role": "assistant",
                "content": resp.content or None,
                "tool_calls": [
                    {
                        "id": tc.id,
                        "type": "function",
                        "function": {"name": tc.name, "arguments": json.dumps(tc.arguments, ensure_ascii=False)},
                    }
                    for tc in resp.tool_calls
                ],
            }
            messages.append(assistant_msg)

            for tc in resp.tool_calls:
                total_tool_calls += 1
                fn = dispatch.get(tc.name)
                if fn is None:
                    result_obj: dict[str, Any] = {"error": f"Unknown tool: {tc.name}"}
                else:
                    try:
                        result_obj = fn(**tc.arguments)
                    except Exception as exc:
                        result_obj = {"error": f"{type(exc).__name__}: {exc}"}

                if tc.name in ("apply_rf_fix", "apply_diff_pair_fix") and "error" not in result_obj:
                    last_fix = result_obj
                elif tc.name == "validate_with_lceda" and "error" not in result_obj:
                    last_lceda = result_obj

                _log({"event": "tool_result", "turn": turn, "tool": tc.name, "args": tc.arguments, "result": result_obj})
                messages.append(
                    {
                        "role": "tool",
                        "tool_call_id": tc.id,
                        "name": tc.name,
                        "content": json.dumps(result_obj, ensure_ascii=False),
                    }
                )
        else:
            final_answer = "已达到最大工具迭代轮次，请查看 trace.jsonl 与最新修复报告。"

    elapsed = round(time.perf_counter() - t0, 3)

    # Objective automated acceptance verdict
    fix_ok = bool(last_fix and last_fix.get("acceptance_passed"))
    lceda_ok = True
    if last_lceda and last_lceda.get("available") and last_lceda.get("native_drc"):
        lceda_ok = int(last_lceda["native_drc"].get("clearance_error_count", 1)) == 0
    acceptance_passed = fix_ok and lceda_ok

    run_res = AgentRunResult(
        vendor_id=provider.vendor_id,
        model_name=provider.model_name,
        model_version=model_version,
        git_commit=_current_git_commit(),
        user_prompt=user_prompt,
        final_answer=final_answer,
        turns=turn,
        tool_calls_executed=total_tool_calls,
        prompt_tokens=total_prompt_tok,
        completion_tokens=total_comp_tok,
        elapsed_sec=elapsed,
        acceptance_passed=acceptance_passed,
        last_fix_result=last_fix,
        last_lceda_validation=last_lceda,
        trace_path=str(trace_path),
        record_path=str(record_path),
    )

    record_payload = run_res.to_dict()
    if cli_command_hint:
        record_payload["command"] = cli_command_hint
    record_path.write_text(json.dumps(record_payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return run_res
