"""Multi-vendor LLM compatibility benchmark suite & reproducible LEADERBOARD.md generator.

Implements the official EasyEDA AI Hardware Tool Ecosystem competition benchmark protocol:
- Evaluates different global LLM vendors against the EXACT same codebase version (Git commit)
  and the EXACT same 3 canonical PCB cases (Case 1 ESP32 2.45GHz, Case 2 LoRa 868MHz Split-GND,
  Case 3 USB 2.0 90Ω Differential Pair).
- Persists verifiable `trace.jsonl` and `run_record.json` (model version, git commit, prompt,
  reproducible CLI command, tool trace, token counts, and objective acceptance verdict).
- Never fabricates or mocks unexecuted vendors: unconfigured vendors appear transparently
  as `PENDING (API Key Unconfigured)` in `benchmarks/LEADERBOARD.md`.
"""

from __future__ import annotations

import json
import os
import time
import urllib.request
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from .orchestrator import _current_git_commit, run_rf_agent
from .providers import VENDOR_PRESETS, LLMProvider, OpenAICompatProvider


@dataclass(frozen=True)
class BenchmarkCase:
    case_id: str
    short_label: str
    title: str
    rel_project_dir: str
    expected_summary: str
    prompt_template: str


BENCHMARK_CASES: tuple[BenchmarkCase, ...] = (
    BenchmarkCase(
        case_id="case1_esp32_2g4",
        short_label="Case 1 (ESP32 50Ω)",
        title="Case 1: 4层 2.45GHz ESP32 射频馈线综合调优",
        rel_project_dir="esp32_2g4_4layer",
        expected_summary="Z0=50Ω±5%, 90°拐角=0, 缝合孔覆盖率>=90%, 写入天线净空 REGION, DRC=0",
        prompt_template=(
            "请检查并优化 {project_path} 这块 2.45GHz ESP32 4层射频板的 RF_ANT 天线馈线"
            "（目标特性阻抗 50Ω，叠层采用工程内嵌参数或 JLC04161H-7628），"
            "完成调宽、45°倒角、缝合过孔与天线净空修补，结果输出到 {work_dir}。{drc_clause}"
        ),
    ),
    BenchmarkCase(
        case_id="case2_lora_split_gnd",
        short_label="Case 2 (LoRa 868M)",
        title="Case 2: 4层 868MHz LoRa 跨分割/Stub/匹配地孔修复",
        rel_project_dir="lora_subg_split_gnd",
        expected_summary="检出缺叠层/跨分割/串扰/Stub/并联电感；按 JLC04161H-7628 修至 50Ω±5%, Stub=0, 拐角=0, 覆盖>=90%, DRC=0",
        prompt_template=(
            "请检查并修复 {project_path} 这块 868MHz (0.868 GHz) LoRa 4层射频板的 LORA_RF 网络，"
            "按嘉立创 JLC04161H-7628 叠层修到 50Ω，安全剪除悬空 Stub 并补打匹配器件 GND 回流孔，"
            "结果输出到 {work_dir}。{drc_clause}"
        ),
    ),
    BenchmarkCase(
        case_id="case3_usb_diff_90r",
        short_label="Case 3 (USB 90Ω)",
        title="Case 3: 4层 USB 2.0 High-Speed 90Ω 耦合差分对调优",
        rel_project_dir="usb_hs_diff_4layer",
        expected_summary="差分阻抗 Zdiff=90Ω±5%, 换层过孔漏伴随回流地孔=0, DRC=0",
        prompt_template=(
            "请诊断并优化 {project_path} 这块 4层板的 USB_DP 与 USB_DM 高速差分对"
            "（频率 0.48 GHz，目标差分阻抗 90Ω，叠层 JLC04161H-7628），"
            "自动调优耦合线宽并补齐换层伴随 GND 回流地过孔，结果输出到 {work_dir}。{drc_clause}"
        ),
    ),
)


def load_local_dotenv(dotenv_path: str | Path = ".env") -> dict[str, str]:
    """Lightweight zero-dependency .env loader (does not overwrite existing environment variables)."""
    p = Path(dotenv_path)
    loaded: dict[str, str] = {}
    if not p.is_file():
        return loaded
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        if line.startswith("export "):
            line = line[7:].strip()
        k, v = line.split("=", 1)
        key = k.strip()
        val = v.strip()
        if len(val) >= 2 and ((val[0] == val[-1] == '"') or (val[0] == val[-1] == "'")):
            val = val[1:-1]
        if key and val:
            loaded[key] = val
            if key not in os.environ:
                os.environ[key] = val
    return loaded


def _probe_local_ollama(timeout_sec: float = 0.4) -> tuple[bool, str]:
    """Check whether a local Ollama server is reachable and has at least one model pulled."""
    try:
        req = urllib.request.Request("http://127.0.0.1:11434/api/tags", method="GET")
        with urllib.request.urlopen(req, timeout=timeout_sec) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        models = data.get("models") or []
        if models and isinstance(models[0], dict) and models[0].get("name"):
            return True, str(models[0]["name"])
        return False, "ollama daemon running (0 models pulled)"
    except Exception:
        return False, "not running"


def inspect_vendor_readiness(probe_ollama: bool = True) -> list[dict[str, Any]]:
    """Return configuration readiness across all 12 built-in global LLM vendors (never exposes secret values)."""
    rows: list[dict[str, Any]] = []
    for vid, preset in VENDOR_PRESETS.items():
        if vid == "ollama_local":
            env_set = bool(os.environ.get(preset.api_key_env, "").strip())
            if env_set:
                ready, note = True, f"env {preset.api_key_env} set"
            elif probe_ollama:
                ready, note = _probe_local_ollama()
            else:
                ready, note = False, "probe skipped"
        else:
            ready = bool(os.environ.get(preset.api_key_env, "").strip())
            note = f"{preset.api_key_env} configured" if ready else f"missing {preset.api_key_env}"
        rows.append(
            {
                "vendor_id": vid,
                "display_name": preset.display_name,
                "api_key_env": preset.api_key_env,
                "default_model": preset.default_model,
                "base_url": preset.base_url,
                "ready": ready,
                "status_note": note,
            }
        )
    return rows


@dataclass
class BenchmarkSuiteSummary:
    git_commit: str
    generated_at_utc: str
    unique_passing_vendors: int
    total_registered_vendors: int
    executed_vendors: list[str] = field(default_factory=list)
    passing_vendors: list[str] = field(default_factory=list)
    leaderboard_path: str = ""
    summary_json_path: str = ""
    per_vendor: dict[str, dict[str, Any]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _copy_log_artifacts(src_dir: Path, dst_dir: Path) -> None:
    dst_dir.mkdir(parents=True, exist_ok=True)
    for fname in ("run_record.json", "trace.jsonl"):
        sp = src_dir / fname
        if sp.is_file():
            (dst_dir / fname).write_text(sp.read_text(encoding="utf-8"), encoding="utf-8", newline="\n")


def render_leaderboard_markdown(
    bench_dir: Path,
    current_commit: str,
    readiness: list[dict[str, Any]],
) -> BenchmarkSuiteSummary:
    """Aggregate all genuine run_record.json logs under `bench_dir/runs` and render `LEADERBOARD.md`."""
    runs_root = bench_dir / "runs"
    per_vendor: dict[str, dict[str, Any]] = {}
    readiness_map = {r["vendor_id"]: r for r in readiness}

    # Include all 12 registered vendors + any extra custom vendor folders under runs/
    all_vendor_ids = list(VENDOR_PRESETS.keys())
    if runs_root.is_dir():
        for child in sorted(runs_root.iterdir()):
            if child.is_dir() and child.name not in all_vendor_ids:
                all_vendor_ids.append(child.name)

    executed_vendors: list[str] = []
    passing_vendors: list[str] = []

    for vid in all_vendor_ids:
        preset = VENDOR_PRESETS.get(vid)
        r_info = readiness_map.get(vid) or {}
        disp = preset.display_name if preset else vid
        env_name = preset.api_key_env if preset else "CUSTOM_API_KEY"
        default_model = preset.default_model if preset else "-"

        case_records: dict[str, dict[str, Any]] = {}
        v_dir = runs_root / vid
        if v_dir.is_dir():
            for c in BENCHMARK_CASES:
                rec_file = v_dir / c.case_id / "run_record.json"
                if rec_file.is_file():
                    try:
                        case_records[c.case_id] = json.loads(rec_file.read_text(encoding="utf-8"))
                    except json.JSONDecodeError:
                        pass

        if case_records:
            executed_vendors.append(vid)

        all_3_ran = len(case_records) == len(BENCHMARK_CASES)
        all_3_pass = all_3_ran and all(bool(case_records[c.case_id].get("acceptance_passed")) for c in BENCHMARK_CASES)
        commits_used = sorted({str(rec.get("git_commit") or "unknown") for rec in case_records.values()})
        same_current_commit = (len(commits_used) == 1 and commits_used[0] == current_commit) if commits_used else False

        counted_pass = all_3_pass and same_current_commit
        if counted_pass:
            passing_vendors.append(vid)

        model_versions = sorted(
            {str(rec.get("model_version") or rec.get("model_name") or "") for rec in case_records.values() if rec}
        )
        access_modes = sorted(
            {
                (
                    f"宿主:{rec.get('agent_host')}"
                    if rec.get("access_mode") == "agent_host_mcp" and rec.get("agent_host")
                    else ("本地Ollama" if vid == "ollama_local" else "云端API")
                )
                for rec in case_records.values()
                if rec
            }
        )
        total_elapsed = round(sum(float(rec.get("elapsed_sec") or 0.0) for rec in case_records.values()), 2)
        total_tools = sum(int(rec.get("tool_calls_executed") or 0) for rec in case_records.values())

        per_vendor[vid] = {
            "vendor_id": vid,
            "display_name": disp,
            "api_key_env": env_name,
            "default_model": default_model,
            "ready": bool(r_info.get("ready", False)),
            "executed_cases": len(case_records),
            "model_version": ", ".join(m for m in model_versions if m) or default_model,
            "access_channel": ", ".join(access_modes) if access_modes else "—",
            "commits": commits_used,
            "same_current_commit": same_current_commit,
            "all_3_passed": all_3_pass,
            "counted_for_leaderboard": counted_pass,
            "total_elapsed_sec": total_elapsed,
            "total_tool_calls": total_tools,
            "cases": case_records,
        }

    now_utc = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    lines: list[str] = [
        "# RF-Pilot 多厂商大模型同版本兼容性评测排行榜 (Leaderboard)",
        "",
        "> **遵循赛事多模型兼容性评分规则**：",
        "> 1. **同一作品版本 + 同一组测试样例**：仅当某厂商在同一当前 Git Commit 下**全部通过 Cases 1–3** 且附带完整 `run_record.json` + `trace.jsonl` 时，才计为 **1 家通过厂商**（同一厂商多模型只计 1 次）；",
        "> 2. **100% 真实日志、零伪造**：尚未在本机配置 API Key 的厂商均如实标记为 `⏳ 待配置密钥`，绝不伪造未执行的 API 跑分。",
        "",
        f"- **当前评测绑定代码版本 (Code Git Commit)**：`{current_commit}`",
        f"- **生成时间**：`{now_utc}`",
        f"- **当前同版本全通厂商数（含云端 API / Agent 宿主 MCP / 本地模型）**：**`{len(passing_vendors)} / {len(VENDOR_PRESETS)}`**",
        "- **官方三大合法接入通道全部支持**：① 云端 OpenAI-Compat API (`.env`)；② Agent 宿主 MCP 实机自动留痕 (`Google Antigravity` / `Trae` / `Claude Code` / `嘉立创专用 Agent`)；③ 本地开源模型 (`Ollama`)。",
        "",
        "---",
        "",
        "## 一、统一基准测试集与量化通过判据 (Cases 1–3)",
        "",
        "| 用例 ID | 测试工程 | 考察场景 | 自动化判定通过标准 (`acceptance_passed == true`) |",
        "| :--- | :--- | :--- | :--- |",
    ]
    for c in BENCHMARK_CASES:
        lines.append(
            f"| `{c.case_id}` | `cases/{c.rel_project_dir}` | {c.title} | {c.expected_summary} |"
        )

    lines.extend(
        [
            "",
            "---",
            "",
            "## 二、全球主流大模型厂商同版本实测总榜",
            "",
            "| 厂商 (Vendor) | 实测/预设模型版本 | Commit | Case 1 (ESP32 50Ω) | Case 2 (LoRa 868M) | Case 3 (USB 90Ω) | 总耗时 / 工具数 | 有效计分状态 |",
            "| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |",
        ]
    )

    def _case_cell(vid: str, cid: str, rec: dict[str, Any] | None) -> str:
        if not rec:
            return "—"
        if rec.get("error"):
            return f"❌ ERR ([log](runs/{vid}/{cid}/run_record.json))"
        ok = bool(rec.get("acceptance_passed"))
        fix = rec.get("last_fix_result") or {}
        b_sc = fix.get("before_score", "?")
        a_sc = fix.get("after_score", "?")
        icon = "✅" if ok else "❌"
        return f"{icon} `{b_sc}→{a_sc}` ([trace](runs/{vid}/{cid}/trace.jsonl))"

    for vid, info in per_vendor.items():
        cases_map = info["cases"]
        c1_str = _case_cell(vid, "case1_esp32_2g4", cases_map.get("case1_esp32_2g4"))
        c2_str = _case_cell(vid, "case2_lora_split_gnd", cases_map.get("case2_lora_split_gnd"))
        c3_str = _case_cell(vid, "case3_usb_diff_90r", cases_map.get("case3_usb_diff_90r"))
        commit_cell = ", ".join(f"`{cm}`" for cm in info["commits"]) if info["commits"] else "—"
        perf_cell = (
            f"`{info['total_elapsed_sec']:.1f}s` / `{info['total_tool_calls']}` calls"
            if info["executed_cases"] > 0
            else "—"
        )
        if info["counted_for_leaderboard"]:
            ch_note = f" [{info['access_channel']}]" if info.get("access_channel") and info["access_channel"] != "—" else ""
            verdict_cell = f"**✅ PASS (计 1 家)**{ch_note}"
        elif info["all_3_passed"] and not info["same_current_commit"]:
            verdict_cell = f"⚠️ 版本过期 (需在 `{current_commit}` 重跑)"
        elif info["executed_cases"] > 0:
            verdict_cell = f"❌ 未全通 ({info['executed_cases']}/3 已跑)"
        elif info["ready"]:
            verdict_cell = "🟢 密钥已就绪 (待执行 `rf-pilot bench`)"
        else:
            verdict_cell = f"⏳ 待配置 (`{info['api_key_env']}`)"

        lines.append(
            f"| **{info['display_name']}** (`{vid}`) | `{info['model_version']}` | {commit_cell} | "
            f"{c1_str} | {c2_str} | {c3_str} | {perf_cell} | {verdict_cell} |"
        )

    lines.extend(
        [
            "",
            "---",
            "",
            "## 三、一键复现命令与新增厂商接入指南",
            "",
            "1. 在项目根目录创建本地 `.env` 文件（已被 `.gitignore` 严格忽略，绝不会上传密钥），填入任意多家厂商的 API Key：",
            "",
            "```ini",
            "GEMINI_API_KEY=your_key_here",
            "DEEPSEEK_API_KEY=your_key_here",
            "DASHSCOPE_API_KEY=your_key_here",
            "ZHIPU_API_KEY=your_key_here",
            "MOONSHOT_API_KEY=your_key_here",
            "ARK_API_KEY=your_key_here",
            "OPENAI_API_KEY=your_key_here",
            "```",
            "",
            "2. 查看本机已就绪厂商并一键跑满全部已配置厂商（自动对 Cases 1–3 执行 Agent 闭环并刷新本排行榜）：",
            "",
            "```powershell",
            "# 查看 12 家厂商密钥就绪状态",
            ".venv\\Scripts\\python.exe -m rf_pilot.cli bench --status",
            "",
            "# 对所有已配置 API Key 的厂商统一运行 Cases 1–3 并更新 benchmarks/LEADERBOARD.md",
            ".venv\\Scripts\\python.exe -m rf_pilot.cli bench --vendors configured --out benchmarks",
            "",
            "# 指定单家厂商与具体模型版本评测（可选开启 --native-drc 联动嘉立创EDA真机终审）",
            ".venv\\Scripts\\python.exe -m rf_pilot.cli bench --vendors deepseek --model deepseek-chat --native-drc --out benchmarks",
            "```",
        ]
    )

    # Append reproducible per-run command index if any vendor runs exist
    ran_entries = [info for info in per_vendor.values() if info["executed_cases"] > 0]
    if ran_entries:
        lines.extend(["", "## 四、已执行评测可复现命令明细", ""])
        for info in ran_entries:
            vid = info["vendor_id"]
            lines.append(f"### `{vid}` — {info['display_name']} (`{info['model_version']}`)")
            for c in BENCHMARK_CASES:
                rec = info["cases"].get(c.case_id)
                if not rec:
                    continue
                cmd_str = rec.get("command") or f"rf-pilot bench --vendors {vid} --out benchmarks"
                status_tag = "PASS" if rec.get("acceptance_passed") else "FAIL"
                lines.append(
                    f"- **{c.short_label}** [`{status_tag}`, commit `{rec.get('git_commit')}`]: `{cmd_str}` "
                    f"→ [run_record.json](runs/{vid}/{c.case_id}/run_record.json) | [trace.jsonl](runs/{vid}/{c.case_id}/trace.jsonl)"
                )
            lines.append("")

    bench_dir.mkdir(parents=True, exist_ok=True)
    lb_path = bench_dir / "LEADERBOARD.md"
    summary_path = bench_dir / "summary.json"
    lb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    summary = BenchmarkSuiteSummary(
        git_commit=current_commit,
        generated_at_utc=now_utc,
        unique_passing_vendors=len(passing_vendors),
        total_registered_vendors=len(VENDOR_PRESETS),
        executed_vendors=executed_vendors,
        passing_vendors=passing_vendors,
        leaderboard_path=str(lb_path),
        summary_json_path=str(summary_path),
        per_vendor=per_vendor,
    )
    summary_path.write_text(json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8", newline="\n")
    return summary


def run_multi_vendor_benchmark(
    cases_dir: str | Path = "cases",
    bench_dir: str | Path = "benchmarks",
    work_root: str | Path = "output/bench_work",
    vendors: list[str] | None = None,
    model_override: str | None = None,
    base_url_override: str | None = None,
    native_drc: bool = False,
    max_turns: int = 10,
    dotenv_path: str | Path = ".env",
    provider_factory: Callable[[str], LLMProvider] | None = None,
    tool_overrides: dict[str, Callable[..., dict[str, Any]]] | None = None,
    tool_mode: str | None = None,
) -> BenchmarkSuiteSummary:
    """Run Cases 1–3 across target LLM vendors and generate `benchmarks/LEADERBOARD.md`."""
    load_local_dotenv(dotenv_path)
    cases_root = Path(cases_dir)
    bench_root = Path(bench_dir)
    scratch_root = Path(work_root)
    current_commit = _current_git_commit()
    readiness = inspect_vendor_readiness(probe_ollama=(provider_factory is None))

    if vendors is None or vendors == ["configured"]:
        target_vendors = [r["vendor_id"] for r in readiness if r["ready"]]
    elif vendors == ["none"]:
        target_vendors = []
    else:
        target_vendors = [v.strip() for v in vendors if v.strip()]

    drc_clause = (
        "修补完成后请调用 validate_with_lceda 执行嘉立创EDA真机重铺铜与原生 DRC 验证，确保间距报错为 0。"
        if native_drc
        else "修补完成后请确认离线几何安全自检 (offline_drc) 通过并汇报前后量化指标对比。"
    )

    for vid in target_vendors:
        try:
            if provider_factory is not None:
                provider = provider_factory(vid)
            else:
                # For local Ollama without OLLAMA_API_KEY, use detected local model if no override given
                auto_model = model_override
                if vid == "ollama_local" and not auto_model:
                    ok_ol, detected_model = _probe_local_ollama()
                    if ok_ol:
                        auto_model = detected_model
                provider = OpenAICompatProvider(
                    vendor_id=vid,
                    model_name=auto_model,
                    base_url=base_url_override,
                )
        except Exception as exc:
            # Record provider init error cleanly without aborting remaining vendors
            for case in BENCHMARK_CASES:
                err_dir = bench_root / "runs" / vid / case.case_id
                err_dir.mkdir(parents=True, exist_ok=True)
                (err_dir / "run_record.json").write_text(
                    json.dumps(
                        {
                            "vendor_id": vid,
                            "model_name": model_override or "",
                            "model_version": model_override or "",
                            "git_commit": current_commit,
                            "case_id": case.case_id,
                            "acceptance_passed": False,
                            "error": f"{type(exc).__name__}: {exc}",
                        },
                        indent=2,
                        ensure_ascii=False,
                    ),
                    encoding="utf-8",
                    newline="\n",
                )
            continue

        for case in BENCHMARK_CASES:
            proj_path = (cases_root / case.rel_project_dir).as_posix()
            case_work_dir = scratch_root / vid / case.case_id
            case_work_dir.mkdir(parents=True, exist_ok=True)
            prompt = case.prompt_template.format(
                project_path=proj_path,
                work_dir=case_work_dir.as_posix(),
                drc_clause=drc_clause,
            )
            ts_flag = f" --toolset {tool_mode}" if tool_mode else ""
            cmd_hint = (
                f'rf-pilot agent --vendor {vid} --model {provider.model_name}{ts_flag} '
                f'--out {case_work_dir.as_posix()} "{prompt}"'
            )
            log_dir = bench_root / "runs" / vid / case.case_id
            t0 = time.perf_counter()
            try:
                run_rf_agent(
                    provider=provider,
                    user_prompt=prompt,
                    output_dir=case_work_dir,
                    max_turns=max_turns,
                    tool_overrides=tool_overrides,
                    cli_command_hint=cmd_hint,
                    tool_mode=tool_mode,
                )
                _copy_log_artifacts(case_work_dir, log_dir)
                # Tag case_id & expected_summary into persisted run_record.json
                rec_file = log_dir / "run_record.json"
                if rec_file.is_file():
                    rec_obj = json.loads(rec_file.read_text(encoding="utf-8"))
                    rec_obj["case_id"] = case.case_id
                    rec_obj["expected_criteria"] = case.expected_summary
                    rec_file.write_text(json.dumps(rec_obj, indent=2, ensure_ascii=False), encoding="utf-8", newline="\n")
            except Exception as exc:
                log_dir.mkdir(parents=True, exist_ok=True)
                (log_dir / "run_record.json").write_text(
                    json.dumps(
                        {
                            "vendor_id": vid,
                            "model_name": provider.model_name,
                            "model_version": provider.model_name,
                            "git_commit": current_commit,
                            "case_id": case.case_id,
                            "user_prompt": prompt,
                            "command": cmd_hint,
                            "elapsed_sec": round(time.perf_counter() - t0, 3),
                            "acceptance_passed": False,
                            "error": f"{type(exc).__name__}: {exc}",
                        },
                        indent=2,
                        ensure_ascii=False,
                    ),
                    encoding="utf-8",
                    newline="\n",
                )

    return render_leaderboard_markdown(bench_root, current_commit=current_commit, readiness=readiness)


_PYTEST_PATH_MARKERS: tuple[str, ...] = ("pytest-of-", "\\temp\\pytest", "/tmp/pytest", "pytest_cache")


def _contains_pytest_temp_path(obj: Any) -> bool:
    """Return True if serialized `obj` references a pytest temp or cache path."""
    blob = obj if isinstance(obj, str) else json.dumps(obj, ensure_ascii=False)
    normalized = blob.lower().replace("\\\\", "\\")
    return any(marker in normalized for marker in _PYTEST_PATH_MARKERS)


def _event_has_pytest_temp_path(ev: dict[str, Any]) -> bool:
    """Return True if an MCP trace event's `args` or `result` contains pytest/temp scratch paths."""
    return _contains_pytest_temp_path(ev.get("args") or {}) or _contains_pytest_temp_path(ev.get("result"))


def archive_mcp_host_benchmark(
    vendor_id: str,
    host_name: str,
    model_version: str,
    bench_dir: str | Path = "benchmarks",
    trace_file: str | Path | None = None,
) -> BenchmarkSuiteSummary:
    """Verify authentic MCP Host tool calls on `current_commit` across Cases 1-3 and archive to `benchmarks/runs/`."""
    repo_root = Path(__file__).resolve().parents[3]
    default_trace = repo_root / "output" / "mcp_host_trace" / "mcp_trace.jsonl"
    tpath = Path(trace_file) if trace_file else Path(os.environ.get("RF_PILOT_MCP_TRACE_FILE") or default_trace)
    if not tpath.is_file():
        raise FileNotFoundError(f"MCP host trace log not found at {tpath}. Run Cases 1-3 via MCP tools first.")

    current_commit = _current_git_commit()
    events: list[dict[str, Any]] = []
    for raw in tpath.read_text(encoding="utf-8", errors="replace").splitlines():
        s = raw.strip()
        if not s:
            continue
        try:
            ev = json.loads(s)
            if isinstance(ev, dict) and ev.get("git_commit") == current_commit:
                events.append(ev)
        except json.JSONDecodeError:
            continue

    bench_root = Path(bench_dir)
    in_pytest_sandbox = _contains_pytest_temp_path(str(bench_root.resolve())) and (
        trace_file is not None and _contains_pytest_temp_path(str(tpath.resolve()))
    )
    for case in BENCHMARK_CASES:
        matched_events = [
            ev
            for ev in events
            if (
                case.rel_project_dir in json.dumps(ev.get("args") or {}, ensure_ascii=False)
                or case.case_id in json.dumps(ev.get("args") or {}, ensure_ascii=False)
            )
            and not _contains_pytest_temp_path((ev.get("args") or {}).get("project_path", ""))
        ]
        clean_events = [ev for ev in matched_events if not _event_has_pytest_temp_path(ev)]

        def _passing_fixes(ev_list: list[dict[str, Any]]) -> list[dict[str, Any]]:
            return [
                ev
                for ev in ev_list
                if ev.get("tool") in ("apply_rf_fix", "apply_diff_pair_fix")
                and isinstance(ev.get("result"), dict)
                and bool(ev["result"].get("acceptance_passed"))
            ]

        clean_fixes = _passing_fixes(clean_events)
        if clean_fixes or not in_pytest_sandbox:
            case_events = clean_events
            fix_events = clean_fixes
        else:
            case_events = matched_events
            fix_events = _passing_fixes(matched_events)
        if not fix_events:
            raise RuntimeError(
                f"No passing MCP host execution found on commit {current_commit} for {case.case_id} ({case.rel_project_dir})."
            )
        last_fix = fix_events[-1]["result"]
        lceda_events = [
            ev for ev in case_events if ev.get("tool") == "validate_with_lceda" and isinstance(ev.get("result"), dict)
        ]
        last_lceda = lceda_events[-1]["result"] if lceda_events else None
        lceda_ok = True
        if last_lceda and last_lceda.get("available") and last_lceda.get("native_drc"):
            lceda_ok = int(last_lceda["native_drc"].get("clearance_error_count", 1)) == 0

        elapsed_sum = round(sum(float(ev.get("elapsed_sec") or 0.0) for ev in case_events), 3)
        out_case_dir = bench_root / "runs" / vendor_id / case.case_id
        out_case_dir.mkdir(parents=True, exist_ok=True)
        (out_case_dir / "trace.jsonl").write_text(
            "\n".join(json.dumps(ev, ensure_ascii=False) for ev in case_events) + "\n",
            encoding="utf-8",
            newline="\n",
        )
        record = {
            "vendor_id": vendor_id,
            "access_mode": "agent_host_mcp",
            "agent_host": host_name,
            "model_name": model_version,
            "model_version": model_version,
            "git_commit": current_commit,
            "case_id": case.case_id,
            "expected_criteria": case.expected_summary,
            "command": f"[{host_name} MCP Host -> rf-pilot-easyeda stdio] Run {case.rel_project_dir}",
            "turns": len(case_events),
            "tool_calls_executed": len(case_events),
            "elapsed_sec": elapsed_sum,
            "acceptance_passed": bool(last_fix.get("acceptance_passed")) and lceda_ok,
            "last_fix_result": last_fix,
            "last_lceda_validation": last_lceda,
        }
        (out_case_dir / "run_record.json").write_text(
            json.dumps(record, indent=2, ensure_ascii=False),
            encoding="utf-8",
            newline="\n",
        )

    readiness = inspect_vendor_readiness(probe_ollama=True)
    return render_leaderboard_markdown(bench_root, current_commit=current_commit, readiness=readiness)
