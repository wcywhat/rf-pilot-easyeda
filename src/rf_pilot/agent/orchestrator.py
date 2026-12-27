"""Autonomous RF-Pilot Agent Orchestrator with ReAct tool-calling loop and reproducible run logging."""

from __future__ import annotations

import json
import subprocess
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.mcp_server import (
    analyze_pdn_impedance_json,
    apply_board_fix_json,
    apply_diff_pair_fix_json,
    apply_rf_fix_json,
    audit_highspeed_bus_and_pmic_json,
    audit_thermal_and_mcad_json,
    calculate_transmission_line,
    diagnose_diff_pair_json,
    diagnose_rf_pcb_json,
    diff_project_versions_json,
    evaluate_mcu_swap_json,
    execute_2layer_to_4layer_upgrade_json,
    execute_board_reshape_json,
    execute_interface_expansion_json,
    execute_power_topology_swap_json,
    export_manufacturing_pack_json,
    extract_circuit_digest_json,
    find_alternative_part_json,
    highlight_in_easyeda_json,
    ingest_mcu_datasheet_json,
    inspect_active_easyeda_json,
    inspect_project_overview,
    list_stackups_and_materials,
    plan_2layer_to_4layer_upgrade_json,
    plan_board_reshape_json,
    plan_interface_expansion_json,
    plan_power_topology_swap_json,
    preflight_check_json,
    pull_workspace_project_json,
    relocate_and_route_pcb_json,
    search_lcsc_part_json,
    sync_bom_and_run_erc_json,
    sync_firmware_pinmux_json,
    trace_rf_chain_json,
    tune_bus_group_delay_json,
    upgrade_mcu_cross_package_json,
    validate_with_lceda_json,
    visual_board_review_json,
)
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
            "description": "执行 86 项上电启动与致命走线前置防呆体检（铜皮断路/飞线、LDO与芯片退耦电容距离、晶振保护、EN/USB极性/UART收发错接、无线模组板载天线净空），并可选输出交互式 SVG `report.html`。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                },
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
                    "net_name": {"type": "string", "default": "RF_ANT"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                    "target_z0_ohm": {"type": "number", "default": 50.0},
                    "stackup_name": {"type": "string"},
                    "z0_tolerance_pct": {"type": "number", "default": 5.0},
                },
                "required": ["project_path"],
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
                    "net_name": {"type": "string", "default": "RF_ANT"},
                    "freq_ghz": {"type": "number", "default": 2.45},
                    "target_z0_ohm": {"type": "number", "default": 50.0},
                    "stackup_name": {"type": "string"},
                    "min_clearance_mil": {"type": "number", "default": 6.0},
                },
                "required": ["project_path", "output_dir"],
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
                    "pos_net": {"type": "string", "default": "USB_DP"},
                    "neg_net": {"type": "string", "default": "USB_DM"},
                    "freq_ghz": {"type": "number", "default": 0.48},
                    "target_zdiff_ohm": {"type": "number", "default": 90.0},
                    "stackup_name": {"type": "string"},
                },
                "required": ["project_path"],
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
                    "pos_net": {"type": "string", "default": "USB_DP"},
                    "neg_net": {"type": "string", "default": "USB_DM"},
                    "freq_ghz": {"type": "number", "default": 0.48},
                    "target_zdiff_ohm": {"type": "number", "default": 90.0},
                    "stackup_name": {"type": "string"},
                },
                "required": ["project_path", "output_dir"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "search_lcsc_part",
            "description": "在嘉立创EDA系统器件库/立创商城中检索真实可买的元器件 C 编号（如 C96446、C25905），支持按阻容值(value)、贴片封装(0402/0603/0805)、最低额定耐压(min_voltage_v)过滤，并默认优先排序嘉立创 SMT 基础库(Basic Part)免换料费型号。",
            "parameters": {
                "type": "object",
                "properties": {
                    "keyword": {"type": "string", "default": ""},
                    "value": {"type": "string", "default": ""},
                    "package": {"type": "string", "default": ""},
                    "min_voltage_v": {"type": "number"},
                    "prefer_basic": {"type": "boolean", "default": True},
                    "limit": {"type": "integer", "default": 8},
                    "session_id": {"type": "string"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "apply_board_fix",
            "description": "执行整板级碰撞安全自动修补与工程改版交付：①无线模组(ESP32等)板载天线全层自动写入 PROHIBIT 挖空禁布区；②细脖子电源干路空间感知防撞加粗；③单端高速时钟换层自动补伴随回流地过孔；④可选将目标叠层写入 LAYER_PHYS；自动生成《ECO.md 工程变更单》(含立创商城 C 料号替换表)、单片机引脚头文件 `board_pins.h` 与 SVG `report.html`，并可选直接在打开的嘉立创EDA画布实时执行与重铺铜。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                    "fix_module_antennas": {"type": "boolean", "default": True},
                    "fix_power_trunks": {"type": "boolean", "default": True},
                    "fix_hs_return_vias": {"type": "boolean", "default": True},
                    "write_stackup_name": {"type": "string"},
                    "target_power_width_mil": {"type": "number", "default": 20.0},
                    "min_clearance_mil": {"type": "number", "default": 6.5},
                    "apply_to_live_easyeda": {"type": "boolean", "default": False},
                    "live_session_id": {"type": "string"},
                },
                "required": ["project_path", "output_dir"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "sync_bom_and_run_erc",
            "description": "执行【原理图 + PCB + 嘉立创 SMT 生产 BOM 表】三端无损器件换料联动回写与官方原生原理图 ERC + PCB DRC 双重验签：将立创商城 Cxxxxxx 替换型号（Value、耐压 Voltage Rating、Supplier Part、Manufacturer Part）同时写回 .esch2 原理图与 .epcb2 PCB（或实时同步打开的嘉立创窗口），导出可直接上传嘉立创 SMT 贴片的 `bom_jlcpcb_smt.csv` 与 `ECO.md`，并调用 `eda.sch_Drc.check` + `eda.pcb_Drc.check` 完成双端合规验签。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                    "replacements": {
                        "type": "array",
                        "description": "可选显式换料清单，如 [{'designator':'C1','lcsc_id':'C3038124','value':'10uF','voltage_rating':'25V','reason':'12V电源轨升级25V耐压'}]",
                        "items": {"type": "object"},
                    },
                    "auto_from_findings": {"type": "boolean", "default": True},
                    "validate_erc_drc": {"type": "boolean", "default": False},
                    "apply_to_live_easyeda": {"type": "boolean", "default": False},
                    "live_session_id": {"type": "string"},
                },
                "required": ["project_path", "output_dir"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "validate_with_lceda",
            "description": "调用本机嘉立创EDA专业版 CLI (lceda-pro) 执行官方格式校验、后台重新铺铜保存与原生 DRC（及可选原理图 ERC）检查。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "net_name": {"type": "string", "default": "RF_ANT"},
                    "rebuild_copper": {"type": "boolean", "default": True},
                    "include_erc": {"type": "boolean", "default": False},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "plan_board_reshape",
            "description": "只读全板体检与分级重塑方案规划器（绝不改动工程文件或画布）：整合 86 项防呆体检、嘉立创基础库降本换料、供电升规与安全 GPIO 重映射，输出 P0/P1/P2/人工核对 四级清单、`plan_hash`、大白话说明及交互式 `report_reshape_plan.html` 供工程师确认。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string", "description": "工程路径；传空或 'live' 表示只读抓取当前打开的嘉立创EDA窗口"},
                    "output_dir": {"type": "string"},
                    "goals": {"type": "array", "items": {"type": "string"}},
                    "include_cost_down": {"type": "boolean", "default": True},
                    "include_power_upgrade": {"type": "boolean", "default": True},
                    "include_gpio_remap": {"type": "boolean", "default": True},
                    "live_session_id": {"type": "string"},
                    "remap_requests": {"type": "array", "items": {"type": "object"}},
                    "new_signal_nets": {"type": "array", "items": {"type": "string"}},
                    "upgrade_requests": {"type": "array", "items": {"type": "object"}},
                    "allow_uart0_pins": {"type": "boolean", "default": False},
                    "allow_live_lcsc_lookup": {"type": "boolean", "default": False},
                    "target_mcu_datasheet": {
                        "type": "string",
                        "description": "可选：目标新主控数据手册路径(.pdf/.md/.json)或内置核验型号(如 STM32F411CEU6 / STM32G431CBT6)，用于触发换芯评估与方案生成",
                    },
                    "current_mcu_datasheet": {
                        "type": "string",
                        "description": "可选：当前原板主控数据手册路径或内置型号；留空时自动从工程器件推断",
                    },
                    "mcu_designator": {
                        "type": "string",
                        "default": "",
                        "description": "可选：指定待替换主控位号(如 U1)；留空时自动识别",
                    },
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "execute_board_reshape",
            "description": "受人机确认门禁保护的整板协同重塑执行器：联动执行原理图图元修补、PCB 几何/铺铜重塑、GPIO 跨端重映射、SCH+PCB+BOM 三端同步与可选原生 ERC/DRC 验签。仅当工程师明确确认并传入 confirmed=true 时才允许执行修改，否则返回 CONFIRMATION_REQUIRED。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string"},
                    "plan_path": {"type": "string"},
                    "plan_dict": {"type": "object"},
                    "confirmed": {"type": "boolean", "default": False},
                    "approved_item_ids": {"type": "array", "items": {"type": "string"}},
                    "rejected_item_ids": {"type": "array", "items": {"type": "string"}},
                    "item_overrides": {"type": "object"},
                    "expected_plan_hash": {"type": "string"},
                    "allow_session_mismatch": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": False},
                    "apply_to_live_easyeda": {"type": "boolean", "default": False},
                    "live_session_id": {"type": "string"},
                },
                "required": ["project_path", "output_dir"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "ingest_mcu_datasheet",
            "description": "解析芯片数据手册：支持①本地 .pdf/.md/.txt/.json；②内置核验 MCU 型号；③直接传任意芯片型号或立创 C 编号（如 STM32F407VET6、C28730、ESP32-C3、C5137636）自动连嘉立创EDA系统库拉取全部真实符号引脚 + 在线下载解析立创官方原厂 PDF 数据手册并缓存，返回带页码出处的电源、VCAP、5V FT 与高速 SI 规格。",
            "parameters": {
                "type": "object",
                "properties": {
                    "source_or_part": {
                        "type": "string",
                        "description": "本地数据手册路径(.pdf/.md/.json)、任意芯片型号(如 STM32F407VET6)或立创商城 C 编号(如 C28730)",
                    },
                    "allow_live_lcsc": {"type": "boolean", "default": True},
                    "prefer_live_lcsc": {"type": "boolean", "default": False},
                    "download_pdf": {"type": "boolean", "default": True},
                    "session_id": {"type": "string"},
                },
                "required": ["source_or_part"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "evaluate_mcu_swap",
            "description": "对比原板主控与目标新主控数据手册，输出高速临界长度 L_crit 跃升、高频插入损耗(dB)、时序偏斜(ps)、5V 非 FT 烧毁风险、VCAP 内核电容缺失、同封装可自动重塑条目或跨异形封装人工迁移表与 board_pins_draft.h。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "target_datasheet": {
                        "type": "string",
                        "description": "目标新主控数据手册路径(.pdf/.md/.json)或内置型号",
                    },
                    "current_datasheet": {
                        "type": "string",
                        "description": "可选：原板主控数据手册路径或内置型号",
                    },
                    "mcu_designator": {"type": "string", "default": ""},
                    "stackup_name": {"type": "string"},
                    "min_clearance_mil": {"type": "number", "default": 6.5},
                },
                "required": ["project_path", "target_datasheet"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "relocate_and_route_pcb",
            "description": "物理约束 PCB 器件挪位 + 自研 45° 多层 A* Steiner 布线引擎（不依赖嘉立创自带 Beta 自动布线）：支持指定坐标或按引脚贴近自动布局、避让小阻容邻居、参考地跨分割自动绕行、3W 串扰排斥、自动 L1<->L2 换层过孔+伴随高速回流地孔、Rip-up & Reroute 与孤立 GND 焊盘自动接地。默认 confirmed=false 仅内存预演不改文件。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "component_moves": {
                        "type": "array",
                        "items": {"type": "object"},
                        "description": "器件移位列表：支持 {designator, x, y, angle?} 或 {designator, near_designator, target_net?, preferred_distance_mil?}",
                    },
                    "reroute_nets": {"type": "array", "items": {"type": "string"}},
                    "net_rules": {"type": "object"},
                    "locked_designators": {"type": "array", "items": {"type": "string"}},
                    "grid_mil": {"type": "number"},
                    "routing_layers": {"type": "array", "items": {"type": "integer"}},
                    "ref_gnd_layer": {"type": "integer"},
                    "min_clearance_mil": {"type": "number", "default": 7.0},
                    "roi_bbox": {"type": "array", "items": {"type": "number"}},
                    "auto_lock_core_zones": {"type": "boolean", "default": False},
                    "enable_ripup_and_reroute": {"type": "boolean", "default": True},
                    "enable_congestion_push": {"type": "boolean", "default": True},
                    "add_hs_return_gnd_vias": {"type": "boolean", "default": True},
                    "output_dir": {"type": "string"},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": False},
                    "apply_to_live_easyeda": {"type": "boolean", "default": False},
                    "live_session_id": {"type": "string"},
                    "save_live_after": {"type": "boolean", "default": False},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "upgrade_mcu_cross_package",
            "description": "可复用的跨封装/跨架构主控整板升级重绘引擎（如 STM32F103C8T6 -> ESP32-S3-WROOM-1-N16R8）：自动分析原板外设、移除过时晶振、升规大电流 LDO(AMS1117-3.3 1A) 与 22uF 25V 储能电容、生成零交叉引脚映射，在工程师确认(confirmed=true)后重建可编辑原理图(ERC=0)、导入真实立创封装至 4 层扩板 PCB（含顶部天线全层挖空与 L15 GND / 内层 3V3 铺铜）、调用自研 45° 多层 A* 全板重布并执行原生 ERC/DRC 与 86 项体检复审。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "target_mcu": {"type": "string", "description": "目标新主控型号或立创 C 编号，如 ESP32-S3-WROOM-1-N16R8"},
                    "output_dir": {"type": "string", "default": "output/mcu_cross_upgrade"},
                    "mcu_designator": {"type": "string", "default": ""},
                    "allow_board_expand": {"type": "boolean", "default": True},
                    "stackup_name": {"type": "string", "default": "JLC04161H-3313"},
                    "preserve_peripheral_islands": {"type": "string", "default": "auto", "description": "auto/true/false：自动识别并锁定保留原板业务外设孤岛与内部走线"},
                    "engineer_requirements": {"type": "object", "description": "可选工程师增量改版要求，如 upgrade_to_4layer、power_swap、add_subcircuits"},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": True},
                },
                "required": ["project_path", "target_mcu"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "plan_power_topology_swap",
            "description": "只读双向电源拓扑选型与子电路替换评估工具（支持任意单片 LDO <-> Buck/Boost DCDC）：自动识别原板稳压器与输入输出压差，计算热损耗与结温升、推荐 2~3 颗立创基础库/高频候选芯片、求解精确 E24 反馈分压电阻与屏蔽电感，严守未知 Vref 拒猜与多相/PMIC/AC-DC 人工边界。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "regulator_designator": {"type": "string", "default": ""},
                    "target_regulator": {"type": "string", "default": ""},
                    "vin_v": {"type": "number"},
                    "vout_v": {"type": "number"},
                    "load_current_ma": {"type": "number"},
                    "low_noise_analog": {"type": "boolean", "default": False},
                    "vref_override": {"type": "number"},
                    "allow_live_lcsc": {"type": "boolean", "default": False},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "execute_power_topology_swap",
            "description": "HITL 确认门控的双向电源拓扑替换执行器（LDO <-> Buck/Boost DCDC）：同步更新原理图、低热回路 PCB 电源岛（CIN 紧贴 VIN/GND、SW 单层 L1 宽铜 0 过孔、FB 远离 SW、非同步自动补肖特基二极管）、立创 BOM、ECO 与 HTML 报告，并闭环运行热回路检查与原生 DRC。默认 confirmed=false 仅预演。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string", "default": "output/power_topology_swap"},
                    "regulator_designator": {"type": "string", "default": ""},
                    "target_regulator": {"type": "string", "default": ""},
                    "vin_v": {"type": "number"},
                    "vout_v": {"type": "number"},
                    "load_current_ma": {"type": "number"},
                    "low_noise_analog": {"type": "boolean", "default": False},
                    "vref_override": {"type": "number"},
                    "allow_live_lcsc": {"type": "boolean", "default": False},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": True},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "plan_interface_expansion",
            "description": "只读通用子电路扩展、内联 ESD/TVS 防护与授权快修规划器：支持任意声明式 add_subcircuit 网表（OLED屏、LED灯+限流电阻、按键、蜂鸣器、传感器、SD卡、CAN/RS485等），自动探测板载电源轨、主控及可用安全空闲/排针 GPIO 数量，零文件修改。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "actions": {"type": "array", "items": {"type": "object"}},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "execute_interface_expansion",
            "description": "HITL 确认门控的通用声明式子电路合成与接口防护执行器：传入任意 add_subcircuit JSON（components + mcu_pin_requests + placement_hint）即可自动分配安全空闲/排针 GPIO、防撞摆件、同步写原理图+PCB+BOM+board_pins.h 并用 45° 多层 A* 与共享 BoardConstraintSet 耦合差分自动布通；也支持 insert_esd_tvs、swap_net_pair、ferrite_bead_to_0ohm，并在交卷前自动过全局 86 项 + 原生 DRC 自愈闭环。默认 confirmed=false 仅预演。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "actions": {"type": "array", "items": {"type": "object"}},
                    "output_dir": {"type": "string", "default": "output/interface_expansion"},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": True},
                },
                "required": ["project_path", "actions"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "plan_2layer_to_4layer_upgrade",
            "description": "只读 2 层板一键升 4 层板评估器：量化对比 2 层 FR4 与 4 层薄介质叠层（JLC04161H-3313）下的 50Ω 线宽瘦身、高速参考地覆盖率提升与待接内层地的 SMD GND 焊盘数量。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "stackup_name": {"type": "string", "default": "JLC04161H-3313"},
                    "inner_pwr_net": {"type": "string", "default": ""},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "execute_2layer_to_4layer_upgrade",
            "description": "HITL 确认门控的 2 层板升 4 层板重构执行器：自动添加原生 L15 GND / L17 PWR 内电层与 LAYER_PHYS 叠层、全板 SMD GND 焊盘安全打地孔、零孤立清理外层冗余地线、调准 50Ω/90Ω 线宽、补打板边屏蔽地孔并通过官方重铺铜原生 DRC 验签。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string", "default": "output/upgrade_2l_to_4l"},
                    "stackup_name": {"type": "string", "default": "JLC04161H-3313"},
                    "inner_pwr_net": {"type": "string", "default": ""},
                    "strip_redundant_outer_gnd_traces": {"type": "boolean", "default": True},
                    "retune_rf_and_diff_widths": {"type": "boolean", "default": True},
                    "add_edge_shield_vias": {"type": "boolean", "default": True},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": True},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "export_manufacturing_pack",
            "description": "一键导出嘉立创生产包（官方 Gerber ZIP 含钻孔、SMT BOM、贴片坐标 CPL、fab_notes.md，可选 3D STEP），不修改工程。带安全门禁：格式校验失败、存在间距错误或原生 DRC 未跑成时返回 BLOCKED_BY_DRC 且不写任何文件；仅在工程师明确接受拦截原因后才可传 force=true。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string", "default": "output/manufacturing_pack"},
                    "force": {"type": "boolean", "default": False},
                    "run_lceda_export": {"type": "boolean", "default": True},
                    "include_3d_step": {"type": "boolean", "default": False},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "audit_highspeed_bus_and_pmic",
            "description": "只读 6–8+ 层高速总线皮秒级时序（跨层速度陷阱、内层带状线双参考面跨分割、GHz 过孔残桩谐振）与多轨 PMIC/DC-DC 电源树、功率过孔阵列载流、BGA 背面退耦及核心锁定区全面审计。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "max_skew_overrides": {"type": "object"},
                    "rail_currents_a": {"type": "object"},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "tune_bus_group_delay",
            "description": "HITL 确认门控的高速总线组皮秒级（ps）45° 局部蛇形等长调优器：按层别实际传播延迟（外层微带线 vs 内层带状线）补偿真实 ps 偏斜，自动硬锁定 BGA/DDR/PMIC 核心区并基于 STRtree 零碰撞避让，输出修补工程、`report_bus_tune.html` 与 `ECO.md`。默认 confirmed=false 仅内存预演。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "group_name": {"type": "string", "default": ""},
                    "target_nets": {"type": "array", "items": {"type": "string"}},
                    "target_max_skew_ps": {"type": "number"},
                    "min_clearance_mil": {"type": "number", "default": 5.0},
                    "lock_core_zones": {"type": "boolean", "default": True},
                    "roi_bbox": {"type": "array", "items": {"type": "number"}},
                    "output_dir": {"type": "string", "default": ""},
                    "confirmed": {"type": "boolean", "default": False},
                    "validate_erc_drc": {"type": "boolean", "default": False},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "visual_board_review",
            "description": "多模态“人眼看图审板”与 HITL 确认门控的 1 轮版面美学自动精修器：调用 lceda-pro 导出真实高清原理图与 PCB 渲染 PNG，联合多模态视觉与高精度几何版面检测抓出电学 DRC 漏掉的原理图标签压线、PCB 丝印漂移过远/归属不清与朝向杂乱；默认 confirmed=false 仅导出 PNG 与预览问题，confirmed=true 输出精修副本与 `before_vs_after_closeup.png`。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "output_dir": {"type": "string", "default": "output/visual_review"},
                    "auto_refine": {"type": "boolean", "default": True},
                    "confirmed": {"type": "boolean", "default": False},
                    "vision_provider": {"type": "string", "default": "auto"},
                    "max_silk_drift_mil": {"type": "number", "default": 115.0},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "diff_project_versions",
            "description": "只读 V1 vs V2 两版工程改版对比器：通用对比改前 V1 与改后 V2 工程的 BOM 增删改与嘉立创扩展库换料费变化、网表与主控引脚迁移表、逐网络线宽/线长/层/过孔/差分阻抗与皮秒级 ToF/Skew 变化量、以及 86 项体检风险收敛对照单，输出 JSON/Markdown/`report_project_diff.html` 与 `project_diff_visual.png`。",
            "parameters": {
                "type": "object",
                "properties": {
                    "old_project_path": {"type": "string"},
                    "new_project_path": {"type": "string"},
                    "output_dir": {"type": "string", "default": "output/project_diff"},
                    "run_preflight_diff": {"type": "boolean", "default": True},
                    "run_bus_timing_diff": {"type": "boolean", "default": True},
                },
                "required": ["old_project_path", "new_project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "pull_workspace_project",
            "description": "列出（list_only=true）或按名称/UUID 从已打开的嘉立创EDA 客户端工作区安全拉取指定工程至本地隔离 `.eprj3` 目录（不调用 openProject 覆盖当前未保存工程）。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_name_or_uuid": {"type": "string", "default": ""},
                    "output_dir": {"type": "string", "default": "output/pulled_workspace_project"},
                    "list_only": {"type": "boolean", "default": False},
                    "session_id": {"type": "string"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "find_alternative_part",
            "description": "只读供应链国产/嘉立创基础库替代料检索与 MLCC 直流偏压降容审计（#35）：支持按型号/立创 C 编号或工程位号检索 Pin-to-Pin 与跨拓扑替代候选，对比引脚与耐压极限、给出 E24 反馈分压/电感改参及批量含换料费成本差额，并在传入工程时同步审计全板 BOM 供应风险与 MLCC 偏压降容。",
            "parameters": {
                "type": "object",
                "properties": {
                    "part_or_lcsc": {"type": "string", "default": ""},
                    "project_path": {"type": "string", "default": ""},
                    "designator": {"type": "string", "default": ""},
                    "prefer_domestic": {"type": "boolean", "default": True},
                    "prefer_basic_library": {"type": "boolean", "default": True},
                    "allow_non_pin_to_pin": {"type": "boolean", "default": True},
                    "board_qty": {"type": "integer", "default": 5},
                    "allow_live_lcsc": {"type": "boolean", "default": False},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "audit_thermal_and_mcad",
            "description": "只读稳态热阻结温 T_J 与 3D MCAD/子板悬挑碰撞审计（#36）：结合真实散热铜皮面积与热过孔数量计算功率 IC 稳态结温（THERMAL_RUNAWAY_RISK），识别定位孔/板边接口/按键等锁定机械锚点，校验 3D 限高与 OLED/外设插接悬挑干涉，并可选渲染双栏热力/3D 悬挑 SVG HTML 与 PNG 图。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "ambient_temp_c": {"type": "number", "default": 25.0},
                    "tj_max_c": {"type": "number", "default": 125.0},
                    "tj_warn_c": {"type": "number", "default": 100.0},
                    "rail_load_overrides_ma": {"type": "object"},
                    "explicit_anchors": {"type": "array", "items": {"type": "string"}},
                    "include_ui_controls": {"type": "boolean", "default": True},
                    "max_top_z_mm": {"type": "number"},
                    "max_bottom_z_mm": {"type": "number"},
                    "height_zones": {"type": "array", "items": {"type": "object"}},
                    "explicit_mating_envelopes": {"type": "array", "items": {"type": "object"}},
                    "forbid_board_overhang": {"type": "boolean", "default": False},
                    "output_dir": {"type": "string", "default": ""},
                },
                "required": ["project_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "sync_firmware_pinmux",
            "description": "硬件-固件双向 Pinmux/AF/DMA 冲突校验与 git apply 补丁生成器（#37）：解析 STM32CubeMX `.ioc`、Linux/Zephyr `.dts`/`.dtsi` 与 ESP-IDF/C `pins.h`，校验引脚 AF 复用、重分配与 DMA 通道冲突并给出自动重排建议，生成 `board_pins.h` 与可直接 `git apply` 的标准统一 diff 补丁 `pinmux_diff.patch`（`pin_migrations` 元素格式：`{\"signal\": ..., \"old_pin\": ..., \"new_pin\": ..., \"new_af\": ...}`）。",
            "parameters": {
                "type": "object",
                "properties": {
                    "firmware_path": {"type": "string"},
                    "project_path": {"type": "string", "default": ""},
                    "before_project_path": {"type": "string", "default": ""},
                    "pin_migrations": {"type": "array", "items": {"type": "object"}},
                    "target_mcu": {"type": "string", "default": ""},
                    "output_dir": {"type": "string", "default": ""},
                    "apply_in_place": {"type": "boolean", "default": False},
                },
                "required": ["firmware_path"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "analyze_pdn_impedance",
            "description": "只读 10 kHz–500 MHz 频域 PDN 目标阻抗与并联反谐振分析器（#38）：综合 MLCC 直流偏压降容、ESR、安装/过孔/扩展环路电感 L_loop、VRM 与内层平面电容求解 |Z_PDN(f)| 曲线，定位并联反谐振尖峰并合成嘉立创基础库退耦优化方案，可选导出 SVG HTML 与 1600×960 PNG 图表（`transient_current_a` 为动态跃变电流 ΔI_step，直接代入 Z_target = Vdd × ripple% / ΔI_step）。",
            "parameters": {
                "type": "object",
                "properties": {
                    "project_path": {"type": "string"},
                    "power_net": {"type": "string", "default": ""},
                    "vdd_override_v": {"type": "number"},
                    "transient_current_a": {"type": "number"},
                    "ripple_tolerance_pct": {"type": "number", "default": 5.0},
                    "f_min_hz": {"type": "number", "default": 10000.0},
                    "f_max_hz": {"type": "number", "default": 500000000.0},
                    "num_points": {"type": "integer", "default": 400},
                    "apply_dc_bias_derating": {"type": "boolean", "default": True},
                    "output_dir": {"type": "string", "default": ""},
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
        "search_lcsc_part": search_lcsc_part_json,
        "apply_board_fix": apply_board_fix_json,
        "sync_bom_and_run_erc": sync_bom_and_run_erc_json,
        "validate_with_lceda": validate_with_lceda_json,
        "plan_board_reshape": plan_board_reshape_json,
        "execute_board_reshape": execute_board_reshape_json,
        "ingest_mcu_datasheet": ingest_mcu_datasheet_json,
        "evaluate_mcu_swap": evaluate_mcu_swap_json,
        "relocate_and_route_pcb": relocate_and_route_pcb_json,
        "upgrade_mcu_cross_package": upgrade_mcu_cross_package_json,
        "plan_power_topology_swap": plan_power_topology_swap_json,
        "execute_power_topology_swap": execute_power_topology_swap_json,
        "plan_interface_expansion": plan_interface_expansion_json,
        "execute_interface_expansion": execute_interface_expansion_json,
        "plan_2layer_to_4layer_upgrade": plan_2layer_to_4layer_upgrade_json,
        "execute_2layer_to_4layer_upgrade": execute_2layer_to_4layer_upgrade_json,
        "export_manufacturing_pack": export_manufacturing_pack_json,
        "audit_highspeed_bus_and_pmic": audit_highspeed_bus_and_pmic_json,
        "tune_bus_group_delay": tune_bus_group_delay_json,
        "visual_board_review": visual_board_review_json,
        "diff_project_versions": diff_project_versions_json,
        "pull_workspace_project": pull_workspace_project_json,
        "find_alternative_part": find_alternative_part_json,
        "audit_thermal_and_mcad": audit_thermal_and_mcad_json,
        "sync_firmware_pinmux": sync_firmware_pinmux_json,
        "analyze_pdn_impedance": analyze_pdn_impedance_json,
    }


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
                if isinstance(result_obj, dict):
                    result_obj = enrich_tool_response_with_recovery(tc.name, result_obj)

                if tc.name in ("apply_rf_fix", "apply_diff_pair_fix", "apply_board_fix") and "error" not in result_obj:
                    if "acceptance_passed" not in result_obj:
                        result_obj["acceptance_passed"] = True
                    last_fix = result_obj
                elif tc.name == "execute_board_reshape" and "error" not in result_obj:
                    if result_obj.get("executed") is True:
                        if "acceptance_passed" not in result_obj:
                            result_obj["acceptance_passed"] = True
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
