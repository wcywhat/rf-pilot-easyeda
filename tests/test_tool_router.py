"""Tests for the zero-LLM, sub-millisecond Progressive Tool Disclosure Router."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from rf_pilot.agent.benchmark import BENCHMARK_CASES
from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS
from rf_pilot.agent.tool_router import (
    DISCOVER_TOOLS_SCHEMA,
    WORKFLOW_COMPANIONS,
    build_dynamic_system_prompt,
    handle_discover_tools,
    route_tools_for_prompt,
    tokenize_bilingual,
)
from rf_pilot.tool_registry import TOOL_REGISTRY, TOOL_REGISTRY_BY_NAME


# 16 diverse realistic Chinese & English engineering prompts (including the exact 3 BENCHMARK_CASES).
SIXTEEN_ENGINEERING_PROMPTS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    (
        "case1_esp32_2g4_rf",
        BENCHMARK_CASES[0].prompt_template.format(
            project_path="cases/esp32_2g4_4layer",
            work_dir="output/case1",
            drc_clause="修补完成后请确认离线几何安全自检 (offline_drc) 通过并汇报前后量化指标对比。",
        ),
        ("diagnose_rf_pcb", "apply_rf_fix", "validate_with_lceda"),
    ),
    (
        "case2_lora_868m_rf",
        BENCHMARK_CASES[1].prompt_template.format(
            project_path="cases/lora_subg_split_gnd",
            work_dir="output/case2",
            drc_clause="修补完成后请确认离线几何安全自检 (offline_drc) 通过并汇报前后量化指标对比。",
        ),
        ("diagnose_rf_pcb", "apply_rf_fix"),
    ),
    (
        "case3_usb_90r_diff",
        BENCHMARK_CASES[2].prompt_template.format(
            project_path="cases/usb_hs_diff_4layer",
            work_dir="output/case3",
            drc_clause="修补完成后请确认离线几何安全自检 (offline_drc) 通过并汇报前后量化指标对比。",
        ),
        ("diagnose_diff_pair", "apply_diff_pair_fix"),
    ),
    (
        "live_window_audit_highlight",
        "帮我检查当前打开的嘉立创EDA窗口里的活跃 PCB 有没有上电防呆问题，并把嫌疑器件 U3 和 C4 在画布上高亮定位",
        ("inspect_active_easyeda", "highlight_in_easyeda"),
    ),
    (
        "whole_board_reshape",
        "帮我对这块板子做全板体检、嘉立创基础库降本换料和整板重塑改版方案，先出分级清单给我确认再执行",
        ("plan_board_reshape", "execute_board_reshape"),
    ),
    (
        "mcu_swap_datasheet",
        "我想把主控 STM32F103C8T6 换芯成 STM32F411CEU6 或跨封装升级到 ESP32-S3-WROOM-1，先拉取数据手册并评估 5V 耐压、VCAP 和高速边沿风险",
        ("ingest_mcu_datasheet", "evaluate_mcu_swap", "upgrade_mcu_cross_package"),
    ),
    (
        "power_ldo_to_buck",
        "板上 12V 转 3.3V 的 AMS1117 LDO 发烫温升太高，帮我评估换成同步降压 Buck DCDC (TPS54302) 的电源拓扑替换方案并算好 E24 分压电阻和电感",
        ("plan_power_topology_swap", "execute_power_topology_swap"),
    ),
    (
        "interface_oled_esd_expansion",
        "给板子新增一个 0.96 寸 I2C OLED 外设屏幕接口并在 USB 口加内联 ESD/TVS 防护 USBLC6，自动找空闲 GPIO 连线并同步原理图与 PCB",
        ("plan_interface_expansion", "execute_interface_expansion", "search_lcsc_part"),
    ),
    (
        "upgrade_2layer_to_4layer",
        "这块 2层板射频参考地不完整、布线太挤，帮我评估一键把二层板升级为四层板（JLC04161H-3313 叠层加内电层）的收益并准备改版",
        ("plan_2layer_to_4layer_upgrade", "execute_2layer_to_4layer_upgrade"),
    ),
    (
        "export_gerber_mfg_pack",
        "板子修完了，帮我跑官方 DRC 校验并一键导出嘉立创打板生产包（Gerber、钻孔、SMT BOM 和贴片坐标 CPL）",
        ("export_manufacturing_pack", "validate_with_lceda"),
    ),
    (
        "lab_vna_s2p_oscilloscope",
        "实测网分导出的 antenna.s2p 文件显示 2.45GHz 回波损耗 S11 只有 -5dB，还有一张示波器波形截图显示音频输出交越失真，帮我归因排查嫌疑器件",
        ("diagnose_lab_symptom",),
    ),
    (
        "filter_opamp_bode_spice",
        "帮我对这个二阶有源低通滤波器和运放电路做改前改后 Bode 图幅频/相频仿真，看下 -3dB 截止频率和阻带抑制，并导出 SPICE .cir 网表",
        ("simulate_circuit_bode",),
    ),
    (
        "dfm_thermal_via_antipad_mcad",
        "这块板子电源芯片结温太高，SMA 大焊盘下要挖参考地反焊盘降寄生电容，还要补散热过孔阵列、设贴片发散连接、补极性丝印并查 3D 限高和 OLED 悬挑碰撞",
        ("apply_dfm_and_thermal_fix", "audit_thermal_and_mcad"),
    ),
    (
        "firmware_ioc_dts_pinmux",
        "我们改了主控引脚映射，帮我校验 STM32CubeMX 的 board.ioc 和 DeviceTree .dts 里的引脚 AF 复用与 DMA 通道冲突，生成 git apply 补丁",
        ("sync_firmware_pinmux",),
    ),
    (
        "pitfall_memory_and_profile",
        "把这次 LDO 输入电容耐压余量不足的踩坑经验记入团队踩坑记忆库，并创建一个低功耗音频+射频自定义工程师画像",
        ("manage_pitfall_memory",),
    ),
    (
        "visual_review_and_v1_v2_diff",
        "电学 DRC 过了，帮我人眼看图审板排查原理图压线和 PCB 位号丝印漂移，顺便对比 V1 和 V2 两个改版版本的 BOM 与走线差异",
        ("visual_board_review", "diff_project_versions"),
    ),
)


EXTRA_ENGLISH_PROMPTS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    (
        "en_8layer_rk3566_bus_pmic",
        "Audit this 8-layer RK3566 BGA board for LPDDR4 cross-layer propagation delay skew, PMIC power via ampacity, and serpentine tune the bus group delay in picoseconds",
        ("audit_highspeed_bus_and_pmic", "tune_bus_group_delay"),
    ),
    (
        "en_pdn_anti_resonance",
        "Run 10kHz-500MHz PDN target impedance and parallel anti-resonance spike analysis with MLCC DC bias derating",
        ("analyze_pdn_impedance",),
    ),
    (
        "en_relocate_and_route",
        "Relocate decoupling cap C5 closer to U1 VDD pin and reroute affected nets with 45-degree multi-layer A* router avoiding GND splits",
        ("relocate_and_route_pcb",),
    ),
    (
        "en_alt_part_and_pull_workspace",
        "Find a domestic JLCPCB Basic drop-in alternative part for U2 and check MLCC DC-bias derating",
        ("find_alternative_part",),
    ),
)


def test_bilingual_tokenizer_handles_acronyms_units_and_cjk() -> None:
    toks = tokenize_bilingual(
        "检查 50Ω RF_ANT 90欧 USB_DP antenna.s2p board.ioc STM32F411CEU6 C96446 二层升四层 热过孔 反焊盘 当前窗口"
    )
    tok_set = set(toks)
    for expected in (
        "50ohm", "90ohm", "rf_ant", "usb_dp", "usb", "s2p", "ioc",
        "stm32", "lcsc_cnum", "2l_to_4l", "热过孔", "反焊盘", "当前窗口",
    ):
        assert expected in tok_set, f"Missing expected token {expected!r} in {sorted(tok_set)}"


@pytest.mark.parametrize("case_id,prompt,expected_tools", SIXTEEN_ENGINEERING_PROMPTS)
def test_16_realistic_engineering_prompts_routing_accuracy_speed_and_savings(
    case_id: str,
    prompt: str,
    expected_tools: tuple[str, ...],
) -> None:
    # Warm up singleton index once before measuring per-query routing latency
    route_tools_for_prompt("warmup", TOOL_SCHEMAS)

    full_context_chars = len(SYSTEM_PROMPT) + len(json.dumps(TOOL_SCHEMAS, ensure_ascii=False))
    res = route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=8)

    selected = res["selected_names"]
    schemas = res["schemas"]
    elapsed_ms = res["elapsed_ms"]

    assert res["total_available"] == len(TOOL_REGISTRY) == 42
    assert len(selected) <= 10, f"{case_id}: routed too many tools ({len(selected)}): {selected}"
    assert len(schemas) == len(selected) + 1
    assert schemas[-1]["function"]["name"] == "discover_tools"

    missing = [t for t in expected_tools if t not in selected]
    assert not missing, f"{case_id}: missing expected tools {missing}; got {selected}"

    assert elapsed_ms < 20.0, f"{case_id}: routing took {elapsed_ms} ms (>= 20 ms limit)"

    dyn_prompt = build_dynamic_system_prompt(selected)
    assert len(dyn_prompt) < 3000
    pruned_context_chars = len(dyn_prompt) + len(json.dumps(schemas, ensure_ascii=False))
    savings_ratio = 1.0 - (pruned_context_chars / full_context_chars)
    assert savings_ratio >= 0.65, (
        f"{case_id}: context savings {savings_ratio:.1%} < 65% "
        f"(pruned={pruned_context_chars}, full={full_context_chars})"
    )


def test_case1_with_native_lceda_clause_and_average_latency_under_3ms() -> None:
    # Warm up index
    route_tools_for_prompt("warmup", TOOL_SCHEMAS)

    lceda_prompt = BENCHMARK_CASES[0].prompt_template.format(
        project_path="cases/esp32_2g4_4layer",
        work_dir="output/case1",
        drc_clause="修补完成后请调用 validate_with_lceda 执行嘉立创EDA真机重铺铜与原生 DRC 验证，确保间距报错为 0。",
    )
    res_lceda = route_tools_for_prompt(lceda_prompt, TOOL_SCHEMAS, top_k=8)
    for req in ("diagnose_rf_pcb", "apply_rf_fix", "validate_with_lceda", "list_stackups"):
        assert req in res_lceda["selected_names"]

    latencies = [
        route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=8)["elapsed_ms"]
        for _, prompt, _ in SIXTEEN_ENGINEERING_PROMPTS
    ]
    avg_ms = sum(latencies) / len(latencies)
    assert avg_ms < 3.0, f"Average routing latency {avg_ms:.3f} ms exceeds 3.0 ms target"


@pytest.mark.parametrize("case_id,prompt,expected_tools", EXTRA_ENGLISH_PROMPTS)
def test_additional_english_engineering_prompts(
    case_id: str,
    prompt: str,
    expected_tools: tuple[str, ...],
) -> None:
    res = route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=8)
    missing = [t for t in expected_tools if t not in res["selected_names"]]
    assert not missing, f"{case_id}: missing {missing}; got {res['selected_names']}"


def test_handle_discover_tools_and_extra_unlocked_persistence() -> None:
    disc = handle_discover_tools("bode filter opamp spice cir 仿真", max_results=5)
    assert disc["ok"] is True
    assert disc["query"] == "bode filter opamp spice cir 仿真"
    assert "simulate_circuit_bode" in disc["unlocked_tools"]
    assert len(disc["matches"]) == len(disc["unlocked_tools"]) <= 5

    required_match_keys = {"name", "category", "read_only", "requires_confirmation", "description"}
    for m in disc["matches"]:
        assert required_match_keys.issubset(m.keys())
        assert m["name"] in TOOL_REGISTRY_BY_NAME

    # Also test Chinese thermal/antipad & Gerber discovery
    disc_dfm = handle_discover_tools("热过孔 反焊盘 极性丝印", max_results=4)
    assert "apply_dfm_and_thermal_fix" in disc_dfm["unlocked_tools"]

    disc_mfg = handle_discover_tools("gerber cpl 打板生产包", max_results=4)
    assert "export_manufacturing_pack" in disc_mfg["unlocked_tools"]

    # Unlocked tools must NEVER be dropped on subsequent unrelated turns
    rf_prompt = BENCHMARK_CASES[0].prompt_template.format(
        project_path="cases/esp32_2g4_4layer",
        work_dir="output/case1",
        drc_clause="",
    )
    unlocked = ["simulate_circuit_bode", "manage_pitfall_memory"]
    routed = route_tools_for_prompt(
        rf_prompt,
        TOOL_SCHEMAS,
        top_k=8,
        extra_unlocked=unlocked,
        include_discover_tool=True,
    )
    for u in unlocked:
        assert u in routed["selected_names"]
    schema_names = [s["function"]["name"] for s in routed["schemas"]]
    assert schema_names == routed["selected_names"] + ["discover_tools"]


def test_companion_coupling_determinism_and_edge_cases() -> None:
    # Companion coupling pulls paired tools even with tight top_k
    res_tight = route_tools_for_prompt("execute_board_reshape 整板重塑执行", TOOL_SCHEMAS, top_k=3)
    assert "execute_board_reshape" in res_tight["selected_names"]
    assert "plan_board_reshape" in res_tight["selected_names"]
    assert len(res_tight["selected_names"]) <= 5  # top_k + 2 hard cap

    # Verify every WORKFLOW_COMPANIONS key and value exists in TOOL_REGISTRY
    for src, comps in WORKFLOW_COMPANIONS.items():
        assert src in TOOL_REGISTRY_BY_NAME
        for c in comps:
            assert c in TOOL_REGISTRY_BY_NAME

    # Deterministic ordering across repeated calls
    prompt = "USB 90Ω 差分对调优并补回流地过孔"
    r1 = route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=8)
    r2 = route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=8)
    assert r1["selected_names"] == r2["selected_names"]
    assert r1["scores"] == r2["scores"]

    # include_discover_tool=False omits DISCOVER_TOOLS_SCHEMA
    r_no_disc = route_tools_for_prompt(prompt, TOOL_SCHEMAS, top_k=6, include_discover_tool=False)
    assert all(s["function"]["name"] != "discover_tools" for s in r_no_disc["schemas"])
    assert len(r_no_disc["schemas"]) == len(r_no_disc["selected_names"])

    # Empty prompt and gibberish prompt fall back deterministically without crashing
    r_empty = route_tools_for_prompt("", TOOL_SCHEMAS, top_k=8)
    assert len(r_empty["selected_names"]) == 8
    r_gib = route_tools_for_prompt("zzzz_qqqq_nonexistent_token", TOOL_SCHEMAS, top_k=8)
    assert len(r_gib["selected_names"]) == 8

    # Empty schema list handled cleanly
    r_zero = route_tools_for_prompt("50ohm rf", [], top_k=8)
    assert r_zero["selected_names"] == []
    assert r_zero["total_available"] == 0
    assert r_zero["schemas"] == [DISCOVER_TOOLS_SCHEMA]


def test_dynamic_system_prompt_pruning_and_core_iron_rules() -> None:
    rf_prompt = build_dynamic_system_prompt(["diagnose_rf_pcb", "apply_rf_fix", "list_stackups", "validate_with_lceda"])
    assert 600 <= len(rf_prompt) <= 2400
    assert len(rf_prompt) < len(SYSTEM_PROMPT) * 0.30

    # Typical 8-tool multi-domain route stays compact (~1,100-2,400 chars vs 8,794 full)
    routed_multi = route_tools_for_prompt(SIXTEEN_ENGINEERING_PROMPTS[5][1], TOOL_SCHEMAS, top_k=8)
    multi_prompt = build_dynamic_system_prompt(routed_multi["selected_names"])
    assert 1000 <= len(multi_prompt) <= 2400
    assert len(multi_prompt) < len(SYSTEM_PROMPT) * 0.30

    # Core iron rules must always be present
    for required_rule in ("confirmed=true", "BLOCKED_BY_DRC", "force=true", "discover_tools"):
        assert required_rule in rf_prompt

    # Irrelevant domain notes must be pruned out
    assert "simulate_circuit_bode" not in rf_prompt
    assert "manage_pitfall_memory" not in rf_prompt
    assert "sync_firmware_pinmux" not in rf_prompt

    # Adding Bode tool activates the relevant snippet
    bode_prompt = build_dynamic_system_prompt(["simulate_circuit_bode"])
    assert "simulate_circuit_bode" in bode_prompt
    assert "apply_rf_fix" not in bode_prompt


def test_tool_router_line_count_ceiling() -> None:
    router_file = Path(__file__).resolve().parents[1] / "src" / "rf_pilot" / "agent" / "tool_router.py"
    n_lines = len(router_file.read_text(encoding="utf-8").splitlines())
    assert n_lines <= 600, f"tool_router.py has {n_lines} lines (must be <= 600)"
