"""Autonomous RF-Pilot Agent Orchestrator with ReAct tool-calling loop and reproducible run logging."""

from __future__ import annotations

import json
import os
import subprocess
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.agent.tool_router import build_dynamic_system_prompt, handle_discover_tools, route_tools_for_prompt
from rf_pilot.compact_tools import (
    COMPACT_SYSTEM_PROMPT,
    build_compact_orchestrator_schemas,
    build_compact_tool_dispatch,
)
import rf_pilot.mcp_server as _mcp_mod
from rf_pilot.tool_registry import build_orchestrator_tool_schemas, build_tool_dispatch
from .providers import LLMProvider


SYSTEM_PROMPT = """你是 RF-Pilot for EasyEDA 的首席硬件总工 AI Agent（面向嘉立创EDA .eprj3 工程与实时客户端）。
你的核心职责是把【大模型工程推理决策】与【确定性电磁物理/几何/立创商城工具】结合，端到端完成智能审板、立创商城换料选型、碰撞安全改板与原生 DRC 自纠闭环。

核心思维与工作流准则：
1. 物理计算零心算：绝不凭空心算微带线/差分对阻抗、波长或坐标，所有物理求解与文件/画布修改一律调用工具完成。
2. 零参数自主摸底：
   - 若用户要求检查“当前打开的嘉立创窗口”且未给路径，直接调用 `inspect_active_easyeda`；
   - 若给定工程路径，按需调用 `inspect_project`、`preflight_check` 或 `extract_circuit_digest` 摸清铜层叠层、电源树、主控引脚与高速/射频链路；遇到匿名射频网（如 `$23N14149`）调用 `trace_rf_chain`。
3. 原理级推理与立创商城真实选型：
   - 基于 `extract_circuit_digest` 自主评估跨芯片风险（如 LDO 压差×电流温升、电平兼容、ESP32-S3 Octal PSRAM GPIO35~37 占用等）；
   - 发现电容耐压不足、漏配 5.1kΩ CC 下拉/I2C 上拉或匹配阻容失配时，主动调用 `search_lcsc_part` 检索立创商城真实 `Cxxxxxx` 料号，优先挑选 **嘉立创 SMT 基础库 (Basic Part)** 免换料费型号。
4. 对症动刀与多轮遇错自纠（Self-Healing Closed Loop）：
   - 单端射频调优用 `apply_rf_fix`；高速差分对（90Ω/100Ω）用 `apply_diff_pair_fix`；无线模组板载天线全层挖空、细电源干路加粗、高速时钟换层回流孔及输出 `ECO.md` + `board_pins.h` 用 `apply_board_fix`；原理图 + PCB + 嘉立创 SMT 生产 BOM 表 (`bom_jlcpcb_smt.csv`) 三端器件换料联动回写及原生 `ERC + DRC` 双重验签用 `sync_bom_and_run_erc`；
   - **关键自纠机制**：
     a) 若 `apply_rf_fix` 返回 `acceptance_passed == false` 且 `width_clamped_segments` 非空（说明当前厚介质叠层如 `JLC04161H-7628` 所需 50Ω 线宽太宽，被邻近异网走线/焊盘净距钳位），你必须主动调用 `list_stackups` / `calculate_impedance`，切换为薄介质叠层（如 `JLC04161H-3313` 或 `JLC04101H-3313`，使 50Ω 线宽降至 ~6.7 mil 穿过狭窄通道）并重新调用 `apply_rf_fix` 自纠！
     b) 若 `validate_with_lceda` 返回 `clearance_error_count > 0`，必须调大 `min_clearance_mil`（如 6 -> 8 -> 10）或切换更薄介质叠层重修，直到 `acceptance_passed == true` 且原生 DRC 间距报错清零！
5. 清晰交付：用精炼专业中文汇报优化前后量化指标对比、推荐的立创商城 `Cxxxxxx` 替换料号、交付的 `report.html` / `ECO.md` / `board_pins.h` 路径及残留人工复核建议。
6. 芯片数据手册解析（含立创系统库在线抓取官方 PDF）与主控换芯（MCU Swap）全物理评估工作流：
   - 当用户要求查任意芯片/器件数据手册或直接给出型号/立创 `C` 编号（如 `STM32F407VET6`、`C28730`、`ESP32-C3`、`C5137636`）或本地 `.pdf`/`.md`/`.json` 规格书时，调用 `ingest_mcu_datasheet` 自动从嘉立创系统库提取 100% 精准引脚表并在线下载缓存立创官方原厂 PDF 数据手册进行融合解析（输出带页码出处的电源范围、峰值电流、引脚复用、`5V` 容忍 FT/非 FT、`VCAP` 内核电容、高速上升沿/插损预算与 PDF 路径）；
   - 当用户提出主控换芯、引脚迁出或高速边沿敏感度评估时，可先调用 `evaluate_mcu_swap` 评估高速临界长度 `L_crit` 跃升、高频插入损耗（dB）、时序偏斜、`5V` 非 FT 烧毁风险、`VCAP` 内核电容缺失、冲突引脚安全 GPIO 重映射以及同封装可自动改版 vs 跨异形封装人工布局边界；
   - 若要将换芯纳入整板分级重塑方案，调用只读工具 `plan_board_reshape(..., target_mcu_datasheet=...)`（可附带 `current_mcu_datasheet` 与 `mcu_designator`），待工程师明确确认后再由 `execute_board_reshape(confirmed=True, ...)` 执行联动修改与换芯后第二轮收敛复验（`post_swap_verification`）。
7. 整板重塑与工程改版的人机协同确认（HITL）铁律：
   - 当用户提出整板重塑、工程改版、换芯联动改板、86项体检联动改板、全板降本换料、供电升规或 GPIO 重映射需求时（注意：常规单网络射频/差分线专项调优如 `apply_rf_fix` / `apply_diff_pair_fix` 仍按第4条自主闭环执行），你**必须**先调用只读工具 `plan_board_reshape` 生成分级重塑方案（`P0_CRITICAL` / `P1_RECOMMENDED` / `P2_OPTIMIZE` / `MANUAL_REVIEW`）；
   - 随后用通俗直白的“大白话”向工程师汇报分级建议、`plan_hash`、条目编号（如 `RSH-001`）、可调参数（如 `lcsc_id`、`to_pin`、`target_width_mil`）及人工边界提醒，并**立刻停下来等待工程师确认勾选或调整参数**；
   - 在工程师明确回复确认之前，**严禁擅自调用 `execute_board_reshape(confirmed=True)`**，绝不越权改板！仅当工程师明确确认后，才按其勾选的 `approved_item_ids` / `rejected_item_ids` / `item_overrides` 调用 `execute_board_reshape(confirmed=True, ...)` 执行；若方案包含 `mcu_swap` 域，需检查返回的 `post_swap_verification` 是否已收敛（`converged=true`）并如实汇报残留边界项。
8. 物理约束 PCB 布局调整与自研 45° 多层 A* 布线工作流（`relocate_and_route_pcb`）：
   - 当用户要求挪动器件位置（如把退耦电容拉近主控电源脚、给新元件腾位置）并对受影响网络执行 45° 物理感知重布线（避开参考地跨分割槽、3W 串扰排斥、自动换层过孔+高速回流地孔、拆线重布 Rip-up & Reroute、自动补全孤立 GND 焊盘接地）时，先调用 `relocate_and_route_pcb(..., confirmed=False)` 做纯内存零落盘预演，汇报移位坐标、布通率、换层孔与参考地覆盖率；对 6–8 层 BGA/DDR 大板可传入 `routing_layers="auto"`、`roi_bbox` 与 `auto_lock_core_zones=True` 以仅在局部 ROI 窗口重布并硬锁定核心区；待工程师确认后再调用 `confirmed=True` 写回 `.eprj3` 工程或实时同步至嘉立创EDA画布并触发原生 DRC 验签。
9. 跨封装 / 跨架构整板主控升级重绘工作流（`upgrade_mcu_cross_package`）：
   - 当用户要求将旧主控跨封装/跨架构升级（如 `STM32F103C8T6` → `ESP32-S3-WROOM-1-N16R8`）并允许重画原理图、自动扩板并重新布局布线时，先调用 `upgrade_mcu_cross_package(..., confirmed=False)` 输出只读架构变换方案（待删旧外围、电源 LDO/大电容升规、零交叉引脚映射表与扩板尺寸）；待工程师确认后再传入 `confirmed=True` 自动拉取立创官方符号/封装重建原理图（`ERC`）+ 导入 4 层 PCB + 顶部天线全层净空与内层 `GND/3V3` 铺铜 + 自研 45° 多层 A* 全板布线 + 3 阶段自检返工闭环 + 原生 `ERC/DRC` 与 86 项体检复审，输出可直接打开的新 `.eprj3` 工程、`bom_jlcpcb_smt.csv`、`board_pins.h`、`ECO.md` 与 `report_upgrade.html`。
10. 双向电源拓扑替换工作流（`plan_power_topology_swap` / `execute_power_topology_swap` — 覆盖《电源设计 AI 助手》）：
   - 支持任意单片 `LDO ↔ Buck/Boost DCDC` 双向选型与子电路重绘（如 `12V→3.3V` 过热 LDO 改 `TPS54302DDCR`/`MP1584EN` Buck、电池 `3.7V→5V` 改 `MT3608` Boost，或轻载低噪模拟电源把 DCDC 反向简化回 `ME6211C33M5G`/`AMS1117-3.3` LDO）；先调用只读 `plan_power_topology_swap` 计算热功耗、温升、精确 E24 分压电阻与屏蔽电感并严守 `Vref` 绝不瞎猜及多相/PMIC/强电 `MANUAL_REVIEW` 边界；待工程师确认后再执行 `execute_power_topology_swap(confirmed=True)` 完成三端替换、低热回路单层宽铜 SW 布线及热回路/原生 DRC 双验收。
11. 通用声明式子电路扩展、内联 ESD 防护与授权快修工作流（`plan_interface_expansion` / `execute_interface_expansion`）：
   - **彻底零外设硬编码**：当用户要求在现有板子上新增**任意外设或子电路**（如 `0.96寸 I2C OLED 屏`、`LED 指示灯+限流电阻`、`按键`、`蜂鸣器三极管驱动`、`MPU6050/温湿度传感器`、`SD卡槽`、`CAN`/`RS485` 总线等），你作为 AI 大脑先调用 `search_lcsc_part` 查好真实立创 `Cxxxxxx` 料号并组合出通用声明式网表 `{"type":"add_subcircuit","name":...,"placement_hint":"board_edge|near_mcu|auto","mcu_pin_requests":[{"net":...}],"components":[{"role":...,"prefix":...,"value":...,"package":...,"lcsc_id":...,"pins":{"1":"{GND}","2":"{PWR}",...}}]}`，先调用 `plan_interface_expansion` 预演，待工程师确认后调用 `execute_interface_expansion(confirmed=True)` 一键完成安全空闲/排针引脚分配、无障碍布局、原理图+PCB+BOM+`board_pins.h` 三端合成、45° 多层 A* 与自动发现耦合差分对布线；同时支持 `insert_esd_tvs`（严格连接器→TVS→芯片零 T-Stub）、`swap_net_pair` 与 `ferrite_bead_to_0ohm`。
12. 2 层板一键升 4 层板与全局统一 86 项 + 原生 DRC 自愈闭环（`self_heal.py`）：
   - 当 2 层板高速/射频缺完整参考地或布线拥挤时，先调用 `plan_2layer_to_4layer_upgrade` 预演，确认后调用 `execute_2layer_to_4layer_upgrade(confirmed=True)` 自动建 `L15 GND` / `L17 PWR` 内电层与 `JLC04161H-3313` 叠层、全板打地孔、零孤立清理外层冗余地线并调细 50Ω 线宽；
   - **全局统一出厂自愈门**：所有改 PCB 工具（`execute_interface_expansion` / `execute_power_topology_swap` / `execute_2layer_to_4layer_upgrade` / `relocate_and_route_pcb` / `upgrade_mcu_cross_package`）交卷前均自动执行同一套 86 项体检 + 差分审计 + 嘉立创原生 DRC 自动返工自愈闭环（输出 `self_heal_rounds` 与诚实的 `remaining_findings`）。
13. 一键导出嘉立创生产包（`export_manufacturing_pack`）：
   - 当用户要求导出 Gerber/贴片坐标/生产 BOM 或准备打样下单时调用；它不修改工程，输出官方 Gerber ZIP（含钻孔）、`bom_jlcpcb_smt.csv`、`cpl_jlcpcb_smt.csv`、`fab_notes.md` 及可选 3D STEP；
   - 若返回 `BLOCKED_BY_DRC`，必须如实汇报 `reason` 并先修板或重跑，**严禁擅自传 `force=true`**，仅当工程师看过拦截原因并明确同意后才可放行；若 `gerber_exported` 为 false，不得声称 Gerber 已导出；`gate_summary.drc_total > 0` 时要提醒仍有未连通等其他 DRC 项。
14. 8 层高速总线皮秒级等长与多轨 PMIC/BGA 电源审计工作流（`audit_highspeed_bus_and_pmic` / `tune_bus_group_delay`）：
   - 当审查 6–8+ 层 Linux SoC/BGA/LPDDR/eMMC/MIPI/HDMI/USB3 复杂板卡时，先调用只读工具 `audit_highspeed_bus_and_pmic` 检测跨层传播速度陷阱（ps 飞行时间偏斜）、内层带状线双参考平面跨分割、高速过孔残桩谐振、多轨 PMIC/DCDC 电源树、大电流过孔阵列载流与 BGA 背面退耦覆盖及核心锁定区；
   - 如需修补偏斜总线组，先调用 `tune_bus_group_delay(..., confirmed=False)` 做核心区硬锁定下的皮秒级蛇形等长内存预演，确认后再传 `confirmed=True` 落盘输出修补工程、`report_bus_tune.html` 与 `ECO.md`。
15. 多模态“人眼看图审板”、V1/V2 工程改版对比与嘉立创工作区安全拉取工作流（`visual_board_review` / `diff_project_versions` / `pull_workspace_project`）：
   - 当用户需要从已打开的嘉立创EDA 客户端按名称拉取云端或团队开源工程到本地隔离目录时，调用 `pull_workspace_project`（可先传 `list_only=True` 列出工作区全部工程，绝不覆盖用户未保存画布）；
   - 当需要对比改版前 V1 与改版后 V2 的 BOM/换料费、网表引脚迁移、铜线长度/线宽/皮秒延时及体检收敛变化时，调用只读工具 `diff_project_versions` 输出 `report_project_diff.html` 与 `project_diff_visual.png`；
   - 当电学 DRC 全部通过后需要排查“原理图字压线、PCB 位号丝印飞太远/朝向杂乱”等人眼美学瑕疵时，先调用 `visual_board_review(..., confirmed=False)` 导出真实高清 PNG 并预览美学问题，确认后再传 `confirmed=True` 自动执行 1 轮版面精修并输出前后对比放大图 `before_vs_after_closeup.png`。
16. Wave-2 深度工程防御工作流（`find_alternative_part` / `audit_thermal_and_mcad` / `sync_firmware_pinmux` / `analyze_pdn_impedance`）：
   - **供应链国产/基础库替代选型与 MLCC 直流偏压降容审计（`find_alternative_part`）**：面对缺货、降本或 II 类 MLCC 偏压降容风险，调用只读 `find_alternative_part` 获取 Pin-to-Pin 与跨拓扑替代候选、引脚差异、E24 分压/电感同步改参、批量成本与换料费差额及全板 BOM 供应风险；
   - **稳态热阻结温 `T_J` 与 3D MCAD/插接悬挑审计（`audit_thermal_and_mcad`）**：检查功率 IC 散热铜皮/热过孔与稳态结温（`THERMAL_RUNAWAY_RISK`）、定位孔/板边接口/按键等机械锚点锁死、3D 限高与 OLED/子板插接悬挑立体干涉，并可输出双栏热力/3D 悬挑 HTML 与 PNG 图；
   - **硬件-固件双向 Pinmux/AF/DMA 校验与补丁同步（`sync_firmware_pinmux`）**：解析 STM32 `.ioc`、Linux/Zephyr `.dts`/`.dtsi` 或 ESP-IDF/C `pins.h`，校验引脚 AF 复用与 DMA Stream/Channel 冲突并给出替代通道，默认只读输出 `board_pins.h` 与可直接 `git apply` 的 `pinmux_diff.patch`（仅在用户明确允许时才传 `apply_in_place=True`）；
   - **10 kHz–500 MHz 频域 PDN 阻抗与反谐振诊断（`analyze_pdn_impedance`）**：计算真实直流偏压降容、寄生环路电感 `L_loop`、平面电容与 VRM 模型下的频域阻抗曲线，定位并联反谐振尖峰并合成嘉立创基础库桥接退耦方案，可输出 SVG HTML 与 1600×960 PNG 图表。
17. Wave-4 高阶硬件工程闭环工具（`manage_pitfall_memory` / `diagnose_lab_symptom` / `simulate_circuit_bode` / `apply_dfm_and_thermal_fix`）：
   - **可进化踩坑记忆与无限自定义工程师画像（`manage_pitfall_memory` #39）**：通过 YAML 确定性规则与 BM25 案例检索沉淀个人/团队避坑经验，按任意细分领域组合/创建自定义画像驱动 `preflight_check` 优先级与快检；
   - **全模型兼容实测波形归因（`diagnose_lab_symptom` #40）**：解析网分 `.s1p/.s2p`、示波器 CSV 或 Pillow+NumPy 截图（未给刻度诚实要求确认，绝不编造读数），关联全板网表与踩坑库输出排序根因及 ECO 提案；
   - **纯 Python 通用滤波器/运放 Bode 图复算与 SPICE `.cir` 桥（`simulate_circuit_bode` #41）**：改前/改后幅频相频对比、`-3dB` 截止频率与阻带抑制评估，并导出 `.cir` 网表；
   - **人机确认门禁 DFM/反焊盘/热过孔阵列/模拟补丁执行器（`apply_dfm_and_thermal_fix` #42）**：防撞挖空大 RF/SMA 焊盘反焊盘、打 GND 散热过孔阵列并回算结温 `T_J` 降幅、设贴片发散连接（`DIVERGENCE`）、补齐板边极性丝印及闲置运放改接跟随器（未传 `confirmed=True` 绝不写盘）。
"""


# Derived directly from the Single Source of Truth (`rf_pilot.tool_registry` + `rf_pilot.mcp_server` signatures)
TOOL_SCHEMAS: list[dict[str, Any]] = build_orchestrator_tool_schemas(vars(_mcp_mod))


def _default_tool_dispatch() -> dict[str, Callable[..., dict[str, Any]]]:
    return build_tool_dispatch(vars(_mcp_mod))


def _current_git_commit() -> str:
    repo_root = Path(__file__).resolve().parents[3]
    try:
        if (repo_root / ".git").exists():
            p_code = subprocess.run(
                ["git", "log", "-1", "--format=%h", "--", "src", "cases", "pyproject.toml", "SKILL.md"],
                cwd=str(repo_root),
                capture_output=True,
                text=True,
                timeout=5,
            )
            if p_code.stdout.strip():
                return p_code.stdout.strip()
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
    tool_mode: str | None = None,
    dynamic_top_k: int = 8,
) -> AgentRunResult:
    """Execute the full autonomous RF-Pilot ReAct tool loop and persist competition-ready run logs."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    trace_path = out_dir / "trace.jsonl"
    record_path = out_dir / "run_record.json"

    eff_mode = (tool_mode or os.environ.get("RF_PILOT_TOOLSET") or "full").strip().lower()
    if eff_mode not in ("full", "compact", "dynamic"):
        raise ValueError(f"Unsupported tool_mode={eff_mode!r}. Expected 'full', 'compact', or 'dynamic'.")

    unlocked_tools: set[str] = set()
    if eff_mode == "compact":
        dispatch = build_compact_tool_dispatch()
        active_schemas = build_compact_orchestrator_schemas()
        active_sys_prompt = COMPACT_SYSTEM_PROMPT
    elif eff_mode == "dynamic":
        dispatch = _default_tool_dispatch()
        route_init = route_tools_for_prompt(
            user_prompt, TOOL_SCHEMAS, top_k=dynamic_top_k, extra_unlocked=unlocked_tools, include_discover_tool=True
        )
        active_schemas = route_init["schemas"]
        active_sys_prompt = build_dynamic_system_prompt(route_init["selected_names"])
    else:
        dispatch = _default_tool_dispatch()
        active_schemas = TOOL_SCHEMAS
        active_sys_prompt = SYSTEM_PROMPT

    if tool_overrides:
        dispatch.update(tool_overrides)

    messages: list[dict[str, Any]] = [
        {"role": "system", "content": active_sys_prompt},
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

        _log(
            {
                "event": "start",
                "vendor": provider.vendor_id,
                "model": provider.model_name,
                "tool_mode": eff_mode,
                "active_tool_count": len(active_schemas),
                "prompt": user_prompt,
            }
        )

        for turn in range(1, max_turns + 1):
            if eff_mode == "dynamic" and turn > 1 and unlocked_tools:
                route_t = route_tools_for_prompt(
                    user_prompt, TOOL_SCHEMAS, top_k=dynamic_top_k, extra_unlocked=unlocked_tools, include_discover_tool=True
                )
                active_schemas = route_t["schemas"]
                messages[0]["content"] = build_dynamic_system_prompt(route_t["selected_names"])

            resp = provider.chat(messages, active_schemas)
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
                if eff_mode == "dynamic" and tc.name == "discover_tools":
                    result_obj = handle_discover_tools(
                        query=str(tc.arguments.get("query") or ""),
                        max_results=int(tc.arguments.get("max_results") or 6),
                    )
                    unlocked_tools.update(result_obj.get("unlocked_tools") or [])
                else:
                    fn = dispatch.get(tc.name)
                    if fn is None:
                        result_obj = {"error": f"Unknown tool: {tc.name}"}
                    else:
                        try:
                            result_obj = fn(**tc.arguments)
                        except Exception as exc:
                            result_obj = {"error": f"{type(exc).__name__}: {exc}"}
                    if isinstance(result_obj, dict):
                        result_obj = enrich_tool_response_with_recovery(tc.name, result_obj)

                act_arg = str((tc.arguments or {}).get("action") or "").strip().lower()
                is_fix_call = tc.name in ("apply_rf_fix", "apply_diff_pair_fix", "apply_board_fix") or (
                    tc.name == "route_and_dfm_fix" and act_arg in ("rf_fix", "diff_pair_fix", "board_fix")
                )
                is_reshape_call = tc.name == "execute_board_reshape" or (
                    tc.name == "plan_and_reshape" and act_arg == "board_reshape"
                )
                is_validate_call = tc.name == "validate_with_lceda" or (
                    tc.name == "validate_and_export" and act_arg == "validate_lceda"
                )
                if is_fix_call and "error" not in result_obj and result_obj.get("ok") is not False:
                    if "acceptance_passed" not in result_obj:
                        result_obj["acceptance_passed"] = True
                    last_fix = result_obj
                elif is_reshape_call and "error" not in result_obj:
                    if result_obj.get("executed") is True:
                        if "acceptance_passed" not in result_obj:
                            result_obj["acceptance_passed"] = True
                        last_fix = result_obj
                elif is_validate_call and "error" not in result_obj:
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
    record_payload["tool_mode"] = eff_mode
    if cli_command_hint:
        record_payload["command"] = cli_command_hint
    record_path.write_text(json.dumps(record_payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return run_res
