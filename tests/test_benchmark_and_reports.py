"""Tests for inspect_active_easyeda, SVG HTML reports (diff-pair & preflight), and multi-vendor benchmark suite."""

from __future__ import annotations

import io
import json
import zipfile
from pathlib import Path
from typing import Any

from rf_pilot.agent.benchmark import (
    BENCHMARK_CASES,
    load_local_dotenv,
    render_leaderboard_markdown,
    run_multi_vendor_benchmark,
)
from rf_pilot.agent.providers import ChatTurnResponse, ToolCallItem
from rf_pilot.eda.lceda_cli import ActiveSnapshotResult, NativeDrcResult, _merge_epru_libs_with_live_pcb
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.mcp_server import (
    apply_diff_pair_fix_json,
    inspect_active_easyeda_json,
    mcp,
    preflight_check_json,
)


CASES_DIR = Path(__file__).resolve().parents[1] / "cases"


def test_mcp_exposes_all_11_tools_and_epro2_archive_parsing(tmp_path: Path) -> None:
    tool_names = set(mcp._tool_manager._tools.keys())
    expected_11 = {
        "inspect_active_easyeda",
        "inspect_project",
        "preflight_check",
        "trace_rf_chain",
        "list_stackups",
        "calculate_impedance",
        "diagnose_rf_pcb",
        "apply_rf_fix",
        "diagnose_diff_pair",
        "apply_diff_pair_fix",
        "validate_with_lceda",
    }
    assert expected_11.issubset(tool_names)

    # Verify .epro2 zip containing .epru parses cleanly and _merge_epru_libs_with_live_pcb swaps PCB block
    case3_text = (CASES_DIR / "usb_hs_diff_4layer" / "pcb" / "PCB1.epcb2").read_text(encoding="utf-8")
    fake_epru = (
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym1","client":"c"}|\n'
        '{"type":"ATTR","ticket":1,"id":"a1"}||{"parentId":"p1","key":"Pin Number","value":"1"}|\n'
        + case3_text
    )
    merged = _merge_epru_libs_with_live_pcb(fake_epru, case3_text)
    assert '"docType":"SYMBOL"' in merged
    assert merged.count('"docType":"PCB"') == 1

    epro2_path = tmp_path / "demo.epro2"
    with zipfile.ZipFile(epro2_path, "w") as zf:
        zf.writestr("project2.json", "{}")
        zf.writestr("demo.epru", merged)

    doc = parse_epcb2(epro2_path)
    assert len(doc.net_lines("USB_DP")) > 0
    assert len(doc.net_lines("USB_DM")) > 0


def test_diff_pair_and_preflight_generate_svg_html_reports(tmp_path: Path) -> None:
    c3_res = apply_diff_pair_fix_json(
        str(CASES_DIR / "usb_hs_diff_4layer"),
        str(tmp_path / "diff_out"),
        pos_net="USB_DP",
        neg_net="USB_DM",
        target_zdiff_ohm=90.0,
    )
    assert c3_res["acceptance_passed"] is True
    diff_html_path = Path(c3_res["report_html"])
    assert diff_html_path.is_file()
    diff_html = diff_html_path.read_text(encoding="utf-8")
    assert "<svg" in diff_html
    assert "USB_DP" in diff_html and "USB_DM" in diff_html
    assert "高速差分对量化验收表" in diff_html

    pf_res = preflight_check_json(str(CASES_DIR / "lora_subg_split_gnd"), output_dir=str(tmp_path / "pf_out"))
    pf_html_path = Path(pf_res["report_html"])
    assert pf_html_path.is_file()
    pf_html = pf_html_path.read_text(encoding="utf-8")
    assert "<svg" in pf_html
    assert "全板风险坐标定位图" in pf_html


def test_inspect_active_easyeda_pipeline_with_mocked_session(tmp_path: Path, monkeypatch) -> None:
    snap_pcb = tmp_path / "active_usb.epcb2"
    snap_pcb.write_text(
        (CASES_DIR / "usb_hs_diff_4layer" / "pcb" / "PCB1.epcb2").read_text(encoding="utf-8"),
        encoding="utf-8",
    )

    class _FakeCli:
        def export_active_pcb_snapshot(self, output_dir: str | Path, session_id: str | None = None) -> ActiveSnapshotResult:
            return ActiveSnapshotResult(
                session_id="mock-session-1",
                window_title="usb_hs | 嘉立创EDA(专业版) - V4.1.128",
                project_name="usb_hs",
                pcb_name="PCB1",
                pcb_uuid="pcb-u1",
                snapshot_path=str(snap_pcb),
                has_embedded_libraries=True,
                native_drc=NativeDrcResult(
                    ran=True,
                    passed=True,
                    summary="totalErrors=0, clearanceErrors=0, byCategory={}",
                    clearance_error_count=0,
                    total_leaf_errors=0,
                    by_category={},
                ),
            )

    import rf_pilot.eda.lceda_cli as lceda_mod

    monkeypatch.setattr(lceda_mod, "detect_lceda_executable", lambda: Path(__file__))
    monkeypatch.setattr(lceda_mod, "LcedaCli", _FakeCli)

    out_dir = tmp_path / "live_inspect"
    res = inspect_active_easyeda_json(output_dir=str(out_dir))
    assert res["available"] is True
    assert res["session"]["project_name"] == "usb_hs"
    assert Path(res["preflight"]["report_html"]).is_file()
    assert len(res["diff_pair_diagnoses"]) == 1
    assert res["diff_pair_diagnoses"][0]["pos_net"] == "USB_DP"
    assert (out_dir / "live_inspection.json").is_file()


class _BenchmarkVendorDouble:
    """Deterministic LLM test double executing the real RF-Pilot tools across all 3 benchmark cases."""

    def __init__(self, vendor_id: str, model_name: str, fail_case3: bool = False):
        self.vendor_id = vendor_id
        self.model_name = model_name
        self.fail_case3 = fail_case3

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        user_msg = next(m["content"] for m in messages if m["role"] == "user")
        tool_msgs = [m for m in messages if m["role"] == "tool"]

        # Extract project_path and work_dir from prompt
        import re

        m_out = re.search(r"输出到\s+([^\s。]+)", user_msg)
        work_dir = m_out.group(1) if m_out else "output/tmp"
        m_proj = re.search(r"([^\s]+(?:esp32_2g4_4layer|lora_subg_split_gnd|usb_hs_diff_4layer))", user_msg)
        proj = m_proj.group(1) if m_proj else ""

        if not tool_msgs:
            if "esp32_2g4_4layer" in proj:
                tc = ToolCallItem(
                    "t1",
                    "apply_rf_fix",
                    {
                        "project_path": proj,
                        "output_dir": work_dir,
                        "net_name": "RF_ANT",
                        "freq_ghz": 2.45,
                        "stackup_name": "JLC04161H-7628",
                    },
                )
            elif "lora_subg_split_gnd" in proj:
                tc = ToolCallItem(
                    "t1",
                    "apply_rf_fix",
                    {
                        "project_path": proj,
                        "output_dir": work_dir,
                        "net_name": "LORA_RF",
                        "freq_ghz": 0.868,
                        "stackup_name": "JLC04161H-7628",
                    },
                )
            else:
                if self.fail_case3:
                    return ChatTurnResponse(content="放弃调用修复工具。", tool_calls=[], model_version=self.model_name)
                tc = ToolCallItem(
                    "t1",
                    "apply_diff_pair_fix",
                    {
                        "project_path": proj,
                        "output_dir": work_dir,
                        "pos_net": "USB_DP",
                        "neg_net": "USB_DM",
                        "freq_ghz": 0.48,
                        "target_zdiff_ohm": 90.0,
                        "stackup_name": "JLC04161H-7628",
                    },
                )
            return ChatTurnResponse(
                content="调用确定性工具完成修补。",
                tool_calls=[tc],
                prompt_tokens=120,
                completion_tokens=30,
                model_version=f"{self.model_name}-202612",
            )

        return ChatTurnResponse(
            content="已完成全部指标调优并通过离线 DRC 校验。",
            tool_calls=[],
            prompt_tokens=180,
            completion_tokens=40,
            model_version=f"{self.model_name}-202612",
        )


def test_multi_vendor_benchmark_runner_and_strict_same_commit_leaderboard(tmp_path: Path, monkeypatch) -> None:
    # Verify .env loader parses quoted values without leaking or crashing
    env_file = tmp_path / ".env.test"
    env_file.write_text('TEST_DUMMY_VENDOR_KEY="abc123"\n# comment\n', encoding="utf-8")
    monkeypatch.delenv("TEST_DUMMY_VENDOR_KEY", raising=False)
    loaded = load_local_dotenv(env_file)
    assert loaded["TEST_DUMMY_VENDOR_KEY"] == "abc123"
    monkeypatch.delenv("TEST_DUMMY_VENDOR_KEY", raising=False)

    bench_dir = tmp_path / "benchmarks"
    work_dir = tmp_path / "bench_work"

    def _factory(vid: str):
        if vid == "deepseek":
            return _BenchmarkVendorDouble("deepseek", "deepseek-chat", fail_case3=False)
        return _BenchmarkVendorDouble("openai", "gpt-4.1-mini", fail_case3=True)

    summary = run_multi_vendor_benchmark(
        cases_dir=CASES_DIR,
        bench_dir=bench_dir,
        work_root=work_dir,
        vendors=["deepseek", "openai"],
        dotenv_path=tmp_path / "nonexistent.env",
        provider_factory=_factory,
    )
    assert len(BENCHMARK_CASES) == 3
    assert summary.unique_passing_vendors == 1
    assert summary.passing_vendors == ["deepseek"]
    assert set(summary.executed_vendors) == {"deepseek", "openai"}

    lb_text = Path(summary.leaderboard_path).read_text(encoding="utf-8")
    assert "**✅ PASS (计 1 家)**" in lb_text
    assert "❌ 未全通" in lb_text
    assert "⏳ 待配置" in lb_text

    # Verify stale git commit runs are NOT counted toward unique_passing_vendors
    stale_summary = render_leaderboard_markdown(
        bench_dir=bench_dir,
        current_commit="new_commit_9999",
        readiness=[],
    )
    assert stale_summary.unique_passing_vendors == 0
    assert "版本过期" in Path(stale_summary.leaderboard_path).read_text(encoding="utf-8")
