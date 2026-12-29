"""Single Source of Truth Tool Registry for all 42 RF-Pilot MCP & Agent tools.

Both `rf_pilot.mcp_server` (FastMCP / MCPServer tool registration) and
`rf_pilot.agent.orchestrator` (OpenAI function-calling `TOOL_SCHEMAS` &
`_default_tool_dispatch`) derive their tool names, JSON Schemas, parameter types,
defaults, required fields, and descriptions from this single registry plus the
canonical Python handler signatures in `rf_pilot.mcp_server`.

This structurally eliminates schema drift between MCP hosts and the ReAct Agent.
"""

from __future__ import annotations

import inspect
import types
import typing
from dataclasses import dataclass, field
from typing import Any, Callable, Union, get_args, get_origin


@dataclass(frozen=True)
class ToolSpec:
    """Canonical specification for one RF-Pilot tool."""

    name: str
    handler_attr: str
    mcp_attr: str
    cli_command: str
    category: str
    read_only: bool
    requires_confirmation: bool
    description: str
    agent_description: str = ""
    param_hints: dict[str, dict[str, Any]] = field(default_factory=dict)


TOOL_REGISTRY: tuple[ToolSpec, ...] = (
    ToolSpec(
        name='inspect_active_easyeda',
        handler_attr='inspect_active_easyeda_json',
        mcp_attr='mcp_inspect_active_easyeda',
        cli_command='inspect-live',
        category='live_eda',
        read_only=True,
        requires_confirmation=False,
        description='Directly capture the active PCB (read-only, with 60s session cache, optional run_drc/force_refresh, and timing_breakdown_ms) from the currently open EasyEDA client window and run preflight, RF chain discovery, RF/differential diagnosis, compact First-Principles review_packet, and single-pass live native DRC.',
        agent_description='直接从用户当前打开的嘉立创EDA客户端窗口只读抓取活跃 PCB（含未保存画布、内嵌器件库、60s 会话缓存与 timing_breakdown_ms），一键执行上电防呆前置体检、通用第一性原理审板卷宗 review_packet、射频链追踪、射频/差分诊断与单遍实时原生 DRC（支持 run_drc/force_refresh）。',
        param_hints={},
    ),
    ToolSpec(
        name='highlight_in_easyeda',
        handler_attr='highlight_in_easyeda_json',
        mcp_attr='mcp_highlight_in_easyeda',
        cli_command='highlight',
        category='live_eda',
        read_only=True,
        requires_confirmation=False,
        description="Fly the camera of the currently open EasyEDA PCB window directly to target component designators (e.g. ['U3','C4']), nets (e.g. ['VCC+3.3V']), primitive IDs, or (x, y) mil coordinates, highlight/select them, draw a non-destructive radar target marker, and display an in-app toast alert.",
        agent_description="遥控当前打开的嘉立创EDA客户端 PCB 画布：将镜头自动缩放飞到指定器件位号(如 ['U3','C4'])、网络走线(如 ['VCC+3.3V'])、图元ID或(x,y) mil 坐标处，高亮选中目标并绘制无损雷达定位圈与吐司提示。",
        param_hints={'designators': {'items': {'type': 'string'}}, 'nets': {'items': {'type': 'string'}}, 'primitive_ids': {'items': {'type': 'string'}}, 'location_mil': {'items': {'type': 'number'}}},
    ),
    ToolSpec(
        name='inspect_project',
        handler_attr='inspect_project_overview',
        mcp_attr='mcp_inspect_project',
        cli_command='inspect',
        category='inspection',
        read_only=True,
        requires_confirmation=False,
        description='Inspect nets, components, copper layers, and stackup status of an EasyEDA .eprj3/.epcb2 project.',
        agent_description='查看 .eprj3/.epcb2 工程的网络列表、器件、铜层以及 LAYER_PHYS 物理叠层是否填写。',
        param_hints={},
    ),
    ToolSpec(
        name='extract_circuit_digest',
        handler_attr='extract_circuit_digest_json',
        mcp_attr='mcp_extract_circuit_digest',
        cli_command='digest',
        category='inspection',
        read_only=True,
        requires_confirmation=False,
        description='Extract a compact, zero-coordinate-noise whole-board circuit topology, R/L/C value digest, and universal First-Principles `review_packet` (active IC pin functions, true power-tree drivers, op-amp capacitive loading, decoupling cap spatial clustering, and pitfall memory hits) for AI Agent schematic-level reasoning.',
        agent_description='提取整板浓缩电路拓扑摘要与通用第一性原理审板卷宗 `review_packet`（有源芯片真实符号引脚名、修正驱动源的电源树与运放容性负载、无源退耦电容空间距离/扎堆矩阵、射频匹配 ABCD 与命中踩坑提示），供总工级自由盲审使用。',
        param_hints={},
    ),
    ToolSpec(
        name='preflight_check',
        handler_attr='preflight_check_json',
        mcp_attr='mcp_preflight_check',
        cli_command='preflight',
        category='inspection',
        read_only=True,
        requires_confirmation=False,
        description='Run Pre-Flight Board Bring-Up Audit (unrouted nets, decoupling cap distance, crystal layout, boot/USB/UART pins, module PCB antenna keepout) and optionally generate SVG report.html.',
        agent_description='执行 103 项上电启动、电路语义、Wave-2 物理与团队规范前置防呆体检（铜皮断路/飞线、LDO与芯片退耦电容距离、晶振保护、EN/USB极性/UART收发错接、无线模组板载天线净空、MLCC偏压/热阻MCAD/跨页语义与 rfpilot.rules.yaml），并可选输出交互式 SVG `report.html`。',
        param_hints={},
    ),
    ToolSpec(
        name='trace_rf_chain',
        handler_attr='trace_rf_chain_json',
        mcp_attr='mcp_trace_rf_chain',
        cli_command='trace-rf',
        category='inspection',
        read_only=True,
        requires_confirmation=False,
        description='Auto-discover RF signal chains (connectors -> matching passives -> RF IC), even when RF nets have anonymous names like $23N14149.',
        agent_description='从天线座(IPEX/SMA/ANT)或射频芯片(AP6212/ESP32/SX1262等)自动顺藤摸瓜追踪整条射频链，自动识别匿名射频网络(如 $23N14149)和 π/T 型匹配元件。',
        param_hints={},
    ),
    ToolSpec(
        name='list_stackups',
        handler_attr='list_stackups_and_materials',
        mcp_attr='mcp_list_stackups',
        cli_command='list-stackups',
        category='inspection',
        read_only=True,
        requires_confirmation=False,
        description='List verified JLCPCB and Rogers stackups and dielectric material constants.',
        agent_description='查询内置的嘉立创官方 2/4/6 层叠层与 Rogers 射频板材介电参数库。',
        param_hints={},
    ),
    ToolSpec(
        name='calculate_impedance',
        handler_attr='calculate_transmission_line',
        mcp_attr='mcp_calculate_impedance',
        cli_command='calc-impedance',
        category='rf_diff',
        read_only=True,
        requires_confirmation=False,
        description='Calculate PCB transmission-line width/impedance/loss for microstrip, cpwg, cpw, stripline, coupled_microstrip, or coupled_stripline.',
        agent_description='使用确定性物理引擎计算微带线/CPWG/带状线/差分线的精确阻抗、推荐线宽与插损(dB/cm)。',
        param_hints={'mode': {'enum': ['microstrip', 'cpwg', 'cpw', 'stripline', 'coupled_microstrip', 'coupled_stripline']}},
    ),
    ToolSpec(
        name='diagnose_rf_pcb',
        handler_attr='diagnose_rf_pcb_json',
        mcp_attr='mcp_diagnose_rf_pcb',
        cli_command='diagnose',
        category='rf_diff',
        read_only=True,
        requires_confirmation=False,
        description='Run all 10 deterministic RF electromagnetic & geometric PCB health checks.',
        agent_description='对指定射频网络执行全部 10 项确定性电磁与几何体检，返回结构化缺陷列表与评分。',
        param_hints={},
    ),
    ToolSpec(
        name='apply_rf_fix',
        handler_attr='apply_rf_fix_json',
        mcp_attr='mcp_apply_rf_fix',
        cli_command='fix',
        category='rf_diff',
        read_only=False,
        requires_confirmation=False,
        description='Apply collision-safe RF width tuning, 45° chamfering, SUTURE stitching/return vias, keepout REGION, and HTML report.',
        agent_description='执行碰撞安全避让修补（50Ω调宽、45°倒角、SUTURE缝合孔与回流地孔、天线净空REGION）并输出交互式 HTML 报告。',
        param_hints={},
    ),
    ToolSpec(
        name='diagnose_diff_pair',
        handler_attr='diagnose_diff_pair_json',
        mcp_attr='mcp_diagnose_diff_pair',
        cli_command='diagnose-diff',
        category='rf_diff',
        read_only=True,
        requires_confirmation=False,
        description='Diagnose high-speed differential pair (USB 90Ω / HDMI 100Ω) impedance, length skew, splits, and return vias.',
        agent_description='对高速差分对（如 USB 90Ω / HDMI 100Ω）进行耦合阻抗、长度失配、跨分割与换层回流地过孔体检。',
        param_hints={},
    ),
    ToolSpec(
        name='apply_diff_pair_fix',
        handler_attr='apply_diff_pair_fix_json',
        mcp_attr='mcp_apply_diff_pair_fix',
        cli_command='fix-diff',
        category='rf_diff',
        read_only=False,
        requires_confirmation=False,
        description='Tune differential pair trace widths to target Zdiff and auto-place missing GND return-path vias.',
        agent_description='自动调优高速差分对线宽至目标差分阻抗（如 90Ω）并在换层过孔旁对称补齐 GND 回流地过孔。',
        param_hints={},
    ),
    ToolSpec(
        name='search_lcsc_part',
        handler_attr='search_lcsc_part_json',
        mcp_attr='mcp_search_lcsc_part',
        cli_command='search-lcsc',
        category='live_eda',
        read_only=True,
        requires_confirmation=False,
        description="Search real LCSC Mall components (`Cxxxxxx`) in EasyEDA's System Library by value, SMD package (0402/0603/0805), minimum voltage rating, and keyword, prioritizing JLCPCB SMT Basic Parts.",
        agent_description='在嘉立创EDA系统器件库/立创商城中检索真实可买的元器件 C 编号（如 C96446、C25905），支持按阻容值(value)、贴片封装(0402/0603/0805)、最低额定耐压(min_voltage_v)过滤，并默认优先排序嘉立创 SMT 基础库(Basic Part)免换料费型号。',
        param_hints={},
    ),
    ToolSpec(
        name='apply_board_fix',
        handler_attr='apply_board_fix_json',
        mcp_attr='mcp_apply_board_fix',
        cli_command='fix-board',
        category='live_eda',
        read_only=False,
        requires_confirmation=False,
        description='Execute board-level collision-safe repairs (all-layer PROHIBIT cutout for onboard PCB antennas like ESP32, power trunk widening, high-speed clock return vias, LAYER_PHYS stackup write-back), generate `ECO.md` (with LCSC Mall C-numbers) & `board_pins.h`, and optionally apply directly to the open EasyEDA window.',
        agent_description='执行整板级碰撞安全自动修补与工程改版交付：①无线模组(ESP32等)板载天线全层自动写入 PROHIBIT 挖空禁布区；②细脖子电源干路空间感知防撞加粗；③单端高速时钟换层自动补伴随回流地过孔；④可选将目标叠层写入 LAYER_PHYS；自动生成《ECO.md 工程变更单》(含立创商城 C 料号替换表)、单片机引脚头文件 `board_pins.h` 与 SVG `report.html`，并可选直接在打开的嘉立创EDA画布实时执行与重铺铜。',
        param_hints={},
    ),
    ToolSpec(
        name='sync_bom_and_run_erc',
        handler_attr='sync_bom_and_run_erc_json',
        mcp_attr='mcp_sync_bom_and_run_erc',
        cli_command='sync-bom',
        category='live_eda',
        read_only=False,
        requires_confirmation=False,
        description='Synchronize LCSC Mall component replacements (`Cxxxxxx`, Value, Voltage Rating, MPN, Manufacturer) across 3 endpoints — Schematic (`.esch2`/`SCH_PAGE`), PCB (`.epcb2`), and JLCPCB SMT production BOM (`bom_jlcpcb_smt.csv`) + `ECO.md` — and optionally run official EasyEDA native Schematic ERC (`eda.sch_Drc.check`) + PCB DRC (`eda.pcb_Drc.check`) dual sign-off.',
        agent_description='执行【原理图 + PCB + 嘉立创 SMT 生产 BOM 表】三端无损器件换料联动回写与官方原生原理图 ERC + PCB DRC 双重验签：将立创商城 Cxxxxxx 替换型号（Value、耐压 Voltage Rating、Supplier Part、Manufacturer Part）同时写回 .esch2 原理图与 .epcb2 PCB（或实时同步打开的嘉立创窗口），导出可直接上传嘉立创 SMT 贴片的 `bom_jlcpcb_smt.csv` 与 `ECO.md`，并调用 `eda.sch_Drc.check` + `eda.pcb_Drc.check` 完成双端合规验签。',
        param_hints={'replacements': {'description': "可选显式换料清单，如 [{'designator':'C1','lcsc_id':'C3038124','value':'10uF','voltage_rating':'25V','reason':'12V电源轨升级25V耐压'}]", 'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='validate_with_lceda',
        handler_attr='validate_with_lceda_json',
        mcp_attr='mcp_validate_with_lceda',
        cli_command='validate-lceda',
        category='live_eda',
        read_only=True,
        requires_confirmation=False,
        description='Run official EasyEDA Pro (lceda-pro) format validate, headless copper repour, native PCB DRC, and optional native Schematic ERC check.',
        agent_description='调用本机嘉立创EDA专业版 CLI (lceda-pro) 执行官方格式校验、后台重新铺铜保存与原生 DRC（及可选原理图 ERC）检查。',
        param_hints={},
    ),
    ToolSpec(
        name='plan_board_reshape',
        handler_attr='plan_board_reshape_json',
        mcp_attr='mcp_plan_board_reshape',
        cli_command='reshape-plan',
        category='reshape_hitl',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only whole-board audit + tiered Human-in-the-Loop (HITL) reshape proposal across 103 preflight checks (incl. Wave-2 & team rules), JLCPCB Basic Library cost-down, power supply upgrade, safe GPIO auto-remapping, and optional datasheet-driven MCU swap evaluation. Writes `reshape_plan.json`, `reshape_plan.md`, and interactive `report_reshape_plan.html` without mutating any design files.',
        agent_description='只读全板体检与分级重塑方案规划器（绝不改动工程文件或画布）：整合 103 项防呆体检（含 Wave-2 偏压/热阻/ADC分压/PDN 与团队规则）、嘉立创基础库降本换料、供电升规与安全 GPIO 重映射，输出 P0/P1/P2/人工核对 四级清单、`plan_hash`、大白话说明及交互式 `report_reshape_plan.html` 供工程师确认。',
        param_hints={'project_path': {'description': "工程路径；传空或 'live' 表示只读抓取当前打开的嘉立创EDA窗口"}, 'goals': {'items': {'type': 'string'}}, 'remap_requests': {'items': {'type': 'object'}}, 'new_signal_nets': {'items': {'type': 'string'}}, 'upgrade_requests': {'items': {'type': 'object'}}, 'target_mcu_datasheet': {'description': '可选：目标新主控数据手册路径(.pdf/.md/.json)或内置核验型号(如 STM32F411CEU6 / STM32G431CBT6)，用于触发换芯评估与方案生成'}, 'current_mcu_datasheet': {'description': '可选：当前原板主控数据手册路径或内置型号；留空时自动从工程器件推断'}, 'mcu_designator': {'description': '可选：指定待替换主控位号(如 U1)；留空时自动识别'}},
    ),
    ToolSpec(
        name='execute_board_reshape',
        handler_attr='execute_board_reshape_json',
        mcp_attr='mcp_execute_board_reshape',
        cli_command='reshape-apply',
        category='reshape_hitl',
        read_only=False,
        requires_confirmation=True,
        description='Execute engineer-confirmed whole-board reshape items (SCH primitives, PCB geometry/pours, GPIO remap, 3-way BOM sync, ECO.md, board_pins.h, optional ERC/DRC, live EasyEDA sync, and optional `firmware_path` git-apply `pinmux_diff.patch` generation). Strictly refuses mutation (`CONFIRMATION_REQUIRED`) unless `confirmed=True` is explicitly provided.',
        agent_description='受人机确认门禁保护的整板协同重塑执行器：联动执行原理图图元修补、PCB 几何/铺铜重塑、GPIO 跨端重映射、SCH+PCB+BOM 三端同步、可选固件引脚补丁同步（`firmware_path` 生成 `git apply` 兼容 `pinmux_diff.patch`）与可选原生 ERC/DRC 验签。仅当工程师明确确认并传入 confirmed=true 时才允许执行修改，否则返回 CONFIRMATION_REQUIRED。',
        param_hints={
            'approved_item_ids': {'items': {'type': 'string'}},
            'rejected_item_ids': {'items': {'type': 'string'}},
            'firmware_path': {'description': '可选：固件引脚定义文件（.ioc / .dts / .dtsi / pins.h），在执行 GPIO 重映射后自动生成 git-apply 兼容的 pinmux_diff.patch 与更新版 board_pins.h（不改动原固件文件）'},
        },
    ),
    ToolSpec(
        name='ingest_mcu_datasheet',
        handler_attr='ingest_mcu_datasheet_json',
        mcp_attr='mcp_ingest_mcu_datasheet',
        cli_command='ingest-datasheet',
        category='reshape_hitl',
        read_only=True,
        requires_confirmation=False,
        description="Ingest a chip datasheet from: (1) local .pdf/.md/.txt/.json file, (2) built-in verified catalog, or (3) LIVE EasyEDA System Library + official LCSC PDF auto-download by ANY part number or LCSC C-number (e.g. 'STM32F407VET6', 'C28730', 'ESP32-C3', 'C5137636')! Returns complete pinout, VDD, VCAP, 5V FT flags, high-speed SI specs, datasheet_url, cached PDF path, and page citations.",
        agent_description='解析芯片数据手册：支持①本地 .pdf/.md/.txt/.json；②内置核验 MCU 型号；③直接传任意芯片型号或立创 C 编号（如 STM32F407VET6、C28730、ESP32-C3、C5137636）自动连嘉立创EDA系统库拉取全部真实符号引脚 + 在线下载解析立创官方原厂 PDF 数据手册并缓存，返回带页码出处的电源、VCAP、5V FT 与高速 SI 规格。',
        param_hints={'source_or_part': {'description': '本地数据手册路径(.pdf/.md/.json)、任意芯片型号(如 STM32F407VET6)或立创商城 C 编号(如 C28730)'}},
    ),
    ToolSpec(
        name='evaluate_mcu_swap',
        handler_attr='evaluate_mcu_swap_json',
        mcp_attr='mcp_evaluate_mcu_swap',
        cli_command='mcu-swap',
        category='reshape_hitl',
        read_only=True,
        requires_confirmation=False,
        description="Evaluate an MCU swap against the board's existing PCB/schematic: computes L_crit shift, high-frequency dB insertion loss, timing skew, 5V non-FT burn hazards, VCAP requirements, and same-package vs cross-package reshape items + board_pins_draft.h.",
        agent_description='对比原板主控与目标新主控数据手册，输出高速临界长度 L_crit 跃升、高频插入损耗(dB)、时序偏斜(ps)、5V 非 FT 烧毁风险、VCAP 内核电容缺失、同封装可自动重塑条目或跨异形封装人工迁移表与 board_pins_draft.h。',
        param_hints={'target_datasheet': {'description': '目标新主控数据手册路径(.pdf/.md/.json)或内置型号'}, 'current_datasheet': {'description': '可选：原板主控数据手册路径或内置型号'}},
    ),
    ToolSpec(
        name='relocate_and_route_pcb',
        handler_attr='relocate_and_route_pcb_json',
        mcp_attr='mcp_relocate_and_route_pcb',
        cli_command='layout-route',
        category='reshape_hitl',
        read_only=False,
        requires_confirmation=True,
        description='Constraint-aware PCB component relocation + custom physics-aware 45° multi-layer A* Steiner router (GND split avoidance, 3W crosstalk repulsion, automatic L1<->L2 crossing vias + HS return GND vias, Rip-up & Reroute, neighbor congestion push, orphan GND reconnection, ROI windowing & core-zone hard locking). Runs read-only in-memory preview (`CONFIRMATION_REQUIRED`) unless `confirmed=True`.',
        agent_description='物理约束 PCB 器件挪位 + 自研 45° 多层 A* Steiner 布线引擎（不依赖嘉立创自带 Beta 自动布线）：支持指定坐标或按引脚贴近自动布局、避让小阻容邻居、参考地跨分割自动绕行、3W 串扰排斥、自动 L1<->L2 换层过孔+伴随高速回流地孔、Rip-up & Reroute 与孤立 GND 焊盘自动接地。默认 confirmed=false 仅内存预演不改文件。',
        param_hints={'component_moves': {'description': '器件移位列表：支持 {designator, x, y, angle?} 或 {designator, near_designator, target_net?, preferred_distance_mil?}', 'items': {'type': 'object'}}, 'reroute_nets': {'items': {'type': 'string'}}, 'locked_designators': {'items': {'type': 'string'}}, 'routing_layers': {'items': {'type': 'integer'}}, 'roi_bbox': {'items': {'type': 'number'}}},
    ),
    ToolSpec(
        name='upgrade_mcu_cross_package',
        handler_attr='upgrade_mcu_cross_package_json',
        mcp_attr='mcp_upgrade_mcu_cross_package',
        cli_command='upgrade-mcu',
        category='reshape_hitl',
        read_only=False,
        requires_confirmation=True,
        description='Reusable cross-package / cross-architecture MCU upgrade engine: automatically preserves custom source peripheral islands (`preserve_peripheral_islands="auto"` / `"true"`, freezing business peripherals & internal copper traces while executing hardware-capability pinmux + incremental surgery + optional `engineer_requirements` like `upgrade_to_4layer` / `power_swap` / `add_subcircuits`), or builds framed directly-wired hierarchical schematics + tight macro-cell River-Routed & Glossed 4-layer PCBs on dev boards, verified via native EasyEDA ERC/DRC + 103-rule preflight. Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`.',
        agent_description='可复用的跨封装/跨架构主控整板升级重绘引擎（如 STM32F103C8T6 -> ESP32-S3-WROOM-1-N16R8）：自动分析原板外设、移除过时晶振、升规大电流 LDO(AMS1117-3.3 1A) 与 22uF 25V 储能电容、生成零交叉引脚映射，在工程师确认(confirmed=true)后重建可编辑原理图(ERC=0)、导入真实立创封装至 4 层扩板 PCB（含顶部天线全层挖空与 L15 GND / 内层 3V3 铺铜）、调用自研 45° 多层 A* 全板重布并执行原生 ERC/DRC 与 103 项体检复审。',
        param_hints={'target_mcu': {'description': '目标新主控型号或立创 C 编号，如 ESP32-S3-WROOM-1-N16R8'}, 'preserve_peripheral_islands': {'description': 'auto/true/false：自动识别并锁定保留原板业务外设孤岛与内部走线'}, 'engineer_requirements': {'description': '可选工程师增量改版要求，如 upgrade_to_4layer、power_swap、add_subcircuits'}},
    ),
    ToolSpec(
        name='plan_power_topology_swap',
        handler_attr='plan_power_topology_swap_json',
        mcp_attr='mcp_plan_power_topology_swap',
        cli_command='power-swap',
        category='power_interface',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only bidirectional power topology advisor (`LDO -> Buck/Boost DCDC` or `DCDC -> low-noise LDO`): detects regulator IC & Vin/Vout rails, computes thermal loss & junction temperature rise, ranks verified LCSC Basic/Extended candidates, solves exact E24 feedback divider & shielded power inductor, and enforces Vref/PMIC safety guards without modifying disk.',
        agent_description='只读双向电源拓扑选型与子电路替换评估工具（支持任意单片 LDO <-> Buck/Boost DCDC）：自动识别原板稳压器与输入输出压差，计算热损耗与结温升、推荐 2~3 颗立创基础库/高频候选芯片、求解精确 E24 反馈分压电阻与屏蔽电感，严守未知 Vref 拒猜与多相/PMIC/AC-DC 人工边界。',
        param_hints={},
    ),
    ToolSpec(
        name='execute_power_topology_swap',
        handler_attr='execute_power_topology_swap_json',
        mcp_attr='mcp_execute_power_topology_swap',
        cli_command='power-swap',
        category='power_interface',
        read_only=False,
        requires_confirmation=True,
        description='Execute bidirectional `LDO <-> Buck/Boost DCDC` sub-circuit replacement (schematic + low-hot-loop PCB island + single-layer SW copper + E24 FB divider + shielded inductor + Schottky diode for async DCDC + JLCPCB BOM/ECO/HTML + official `lceda-pro` format validate & native DRC). Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`.',
        agent_description='HITL 确认门控的双向电源拓扑替换执行器（LDO <-> Buck/Boost DCDC）：同步更新原理图、低热回路 PCB 电源岛（CIN 紧贴 VIN/GND、SW 单层 L1 宽铜 0 过孔、FB 远离 SW、非同步自动补肖特基二极管）、立创 BOM、ECO 与 HTML 报告，并闭环运行热回路检查与原生 DRC。默认 confirmed=false 仅预演。',
        param_hints={},
    ),
    ToolSpec(
        name='plan_interface_expansion',
        handler_attr='plan_interface_expansion_json',
        mcp_attr='mcp_plan_interface_expansion',
        cli_command='expand-interface',
        category='power_interface',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only planner for UNIVERSAL declarative sub-circuit expansion (`add_subcircuit` for ANY peripheral: I2C OLED, LED + current-limiting resistor, tactile button, buzzer driver, sensor, SD card, CAN, RS485, etc.), inline ESD/TVS (`USBLC6-2SC6`, `SRV05-4`, `SM712`), `swap_net_pair`, and `ferrite_bead_to_0ohm`. Reports detected power rails, primary MCU, safe idle & breakout-tap GPIO counts without modifying disk.',
        agent_description='只读通用子电路扩展、内联 ESD/TVS 防护与授权快修规划器：支持任意声明式 add_subcircuit 网表（OLED屏、LED灯+限流电阻、按键、蜂鸣器、传感器、SD卡、CAN/RS485等），自动探测板载电源轨、主控及可用安全空闲/排针 GPIO 数量，零文件修改。',
        param_hints={'actions': {'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='execute_interface_expansion',
        handler_attr='execute_interface_expansion_json',
        mcp_attr='mcp_execute_interface_expansion',
        cli_command='expand-interface',
        category='power_interface',
        read_only=False,
        requires_confirmation=True,
        description='HITL-gated UNIVERSAL declarative sub-circuit synthesizer (`{"type":"add_subcircuit","name":...,"placement_hint":"board_edge|near_mcu|auto","mcu_pin_requests":[{"net":...}],"components":[{"role":...,"prefix":...,"value":...,"package":...,"lcsc_id":...,"pins":{...}}]}` — supports ANY peripheral: OLED, LED, button, sensor, buzzer, SD card, CAN, RS485...), plus inline ESD/TVS, `swap_net_pair`, and `ferrite_bead_to_0ohm`. Automatically allocates safe MCU GPIOs (never stealing Flash/PSRAM/Strapping/SWD/USB), updates SCH + PCB + BOM + `board_pins.h`, routes via shared `BoardConstraintSet` + 45° A*, and runs the global unified 103-rule + native DRC self-healing delivery gate (`self_heal_rounds`). Strictly read-only unless `confirmed=True`.',
        agent_description='HITL 确认门控的通用声明式子电路合成与接口防护执行器：传入任意 add_subcircuit JSON（components + mcu_pin_requests + placement_hint）即可自动分配安全空闲/排针 GPIO、防撞摆件、同步写原理图+PCB+BOM+board_pins.h 并用 45° 多层 A* 与共享 BoardConstraintSet 耦合差分自动布通；也支持 insert_esd_tvs、swap_net_pair、ferrite_bead_to_0ohm，并在交卷前自动过全局 103 项 + 原生 DRC 自愈闭环。默认 confirmed=false 仅预演。',
        param_hints={'actions': {'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='plan_2layer_to_4layer_upgrade',
        handler_attr='plan_2layer_to_4layer_upgrade_json',
        mcp_attr='mcp_plan_2layer_to_4layer_upgrade',
        cli_command='upgrade-4layer',
        category='power_interface',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only evaluator comparing current 2-layer board against 4-layer stackup (`JLC04161H-3313` / `7628`): reports 50Ω RF width slimming, HS reference-GND coverage gain, SMD GND pads to via-attach, and primary power net for `L17`.',
        agent_description='只读 2 层板一键升 4 层板评估器：量化对比 2 层 FR4 与 4 层薄介质叠层（JLC04161H-3313）下的 50Ω 线宽瘦身、高速参考地覆盖率提升与待接内层地的 SMD GND 焊盘数量。',
        param_hints={},
    ),
    ToolSpec(
        name='execute_2layer_to_4layer_upgrade',
        handler_attr='execute_2layer_to_4layer_upgrade_json',
        mcp_attr='mcp_execute_2layer_to_4layer_upgrade',
        cli_command='upgrade-4layer',
        category='power_interface',
        read_only=False,
        requires_confirmation=True,
        description='Upgrade a 2-layer EasyEDA Pro PCB to a 4-layer stackup (`L1 / L15 GND / L17 PWR / L2`, `JLC04161H-3313` `LAYER_PHYS`, full inner pours honoring `PROHIBIT` keepouts, collision-free SMD GND vias, safe outer GND trace stripping with 0 orphans, 50Ω/90Ω width slimming, perimeter `SUTURE` fence, and official `lceda-pro` format validate + repour + native DRC). Strictly read-only unless `confirmed=True`.',
        agent_description='HITL 确认门控的 2 层板升 4 层板重构执行器：自动添加原生 L15 GND / L17 PWR 内电层与 LAYER_PHYS 叠层、全板 SMD GND 焊盘安全打地孔、零孤立清理外层冗余地线、调准 50Ω/90Ω 线宽、补打板边屏蔽地孔并通过官方重铺铜原生 DRC 验签。',
        param_hints={},
    ),
    ToolSpec(
        name='export_manufacturing_pack',
        handler_attr='export_manufacturing_pack_json',
        mcp_attr='mcp_export_manufacturing_pack',
        cli_command='export-mfg',
        category='highspeed_visual',
        read_only=True,
        requires_confirmation=False,
        description='Export a JLCPCB manufacturing pack (official Gerber ZIP + drill, SMT BOM, CPL, `fab_notes.md`, optional 3D STEP) from an `.eprj3` project without modifying it. Safety gate: returns `BLOCKED_BY_DRC` and writes nothing when format validation fails, clearance errors exist, or the native DRC could not run. Set `force=True` ONLY after the engineer explicitly accepts the reported blocking reasons.',
        agent_description='一键导出嘉立创生产包（官方 Gerber ZIP 含钻孔、SMT BOM、贴片坐标 CPL、fab_notes.md，可选 3D STEP），不修改工程。带安全门禁：格式校验失败、存在间距错误或原生 DRC 未跑成时返回 BLOCKED_BY_DRC 且不写任何文件；仅在工程师明确接受拦截原因后才可传 force=true。',
        param_hints={},
    ),
    ToolSpec(
        name='audit_highspeed_bus_and_pmic',
        handler_attr='audit_highspeed_bus_and_pmic_json',
        mcp_attr='mcp_audit_highspeed_bus_and_pmic',
        cli_command='audit-bus-pmic',
        category='highspeed_visual',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only 6–8+ layer High-Speed Bus Timing & PMIC/BGA Power Auditor: computes exact stackup layer propagation delay (ps/mil), catches cross-layer velocity traps, inner stripline dual-reference-plane splits, GHz via-stub quarter-wave resonances, multi-rail PMIC/DC-DC power trees, core power via-array ampacity, BGA backside HF decoupling coverage, and hard-locked BGA/DDR/PMIC core zones.',
        agent_description='只读 6–8+ 层高速总线皮秒级时序（跨层速度陷阱、内层带状线双参考面跨分割、GHz 过孔残桩谐振）与多轨 PMIC/DC-DC 电源树、功率过孔阵列载流、BGA 背面退耦及核心锁定区全面审计。',
        param_hints={},
    ),
    ToolSpec(
        name='tune_bus_group_delay',
        handler_attr='tune_bus_group_delay_json',
        mcp_attr='mcp_tune_bus_group_delay',
        cli_command='tune-bus',
        category='highspeed_visual',
        read_only=False,
        requires_confirmation=True,
        description='HITL-gated picosecond-domain (ps) 45° serpentine bus delay tuner: compensates true layer-dependent Time-of-Flight skew across outer microstrip and inner stripline layers using STRtree collision avoidance, automatically hard-locks BGA/DDR/PMIC core zones (`lock_core_zones=True`), and emits `report_bus_tune.html` + `ECO.md`. Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`.',
        agent_description='HITL 确认门控的高速总线组皮秒级（ps）45° 局部蛇形等长调优器：按层别实际传播延迟（外层微带线 vs 内层带状线）补偿真实 ps 偏斜，自动硬锁定 BGA/DDR/PMIC 核心区并基于 STRtree 零碰撞避让，输出修补工程、`report_bus_tune.html` 与 `ECO.md`。默认 confirmed=false 仅内存预演。',
        param_hints={'target_nets': {'items': {'type': 'string'}}, 'roi_bbox': {'items': {'type': 'number'}}},
    ),
    ToolSpec(
        name='visual_board_review',
        handler_attr='visual_board_review_json',
        mcp_attr='mcp_visual_board_review',
        cli_command='visual-review',
        category='highspeed_visual',
        read_only=False,
        requires_confirmation=True,
        description="Multimodal 'Human-Eye' Visual Board Review & 1-Pass Aesthetic Auto-Refiner: exports real high-res Schematic & rendered PCB PNGs via `lceda-pro`, combines multimodal vision + deterministic geometric aesthetic inspection to catch schematic text-on-wire overlaps, drifted/ambiguous PCB silkscreen designators, and chaotic silkscreen orientation missed by electrical DRC. Runs read-only (`CONFIRMATION_REQUIRED` / `AUDIT_ONLY`) unless `confirmed=True`, and emits `before_vs_after_closeup.png` + `report_visual_review.html`.",
        agent_description='多模态“人眼看图审板”与 HITL 确认门控的 1 轮版面美学自动精修器：调用 lceda-pro 导出真实高清原理图与 PCB 渲染 PNG，联合多模态视觉与高精度几何版面检测抓出电学 DRC 漏掉的原理图标签压线、PCB 丝印漂移过远/归属不清与朝向杂乱；默认 confirmed=false 仅导出 PNG 与预览问题，confirmed=true 输出精修副本与 `before_vs_after_closeup.png`。',
        param_hints={},
    ),
    ToolSpec(
        name='diff_project_versions',
        handler_attr='diff_project_versions_json',
        mcp_attr='mcp_diff_project_versions',
        cli_command='diff',
        category='highspeed_visual',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only V1 vs V2 Engineering Revision Diff: compares any two EasyEDA revisions (AI-reshaped or human-edited) across BOM add/remove/modify + JLCPCB Extended Feeder fee delta, netlist & MCU pin migration table, per-net trace width/length/layer/via/impedance & picosecond ToF/Skew delta, and 103-rule preflight risk convergence, emitting JSON, Markdown, dual-pane `report_project_diff.html`, and `project_diff_visual.png`.',
        agent_description='只读 V1 vs V2 两版工程改版对比器：通用对比改前 V1 与改后 V2 工程的 BOM 增删改与嘉立创扩展库换料费变化、网表与主控引脚迁移表、逐网络线宽/线长/层/过孔/差分阻抗与皮秒级 ToF/Skew 变化量、以及 103 项体检风险收敛对照单，输出 JSON/Markdown/`report_project_diff.html` 与 `project_diff_visual.png`。',
        param_hints={},
    ),
    ToolSpec(
        name='pull_workspace_project',
        handler_attr='pull_workspace_project_json',
        mcp_attr='mcp_pull_workspace_project',
        cli_command='pull-project',
        category='live_eda',
        read_only=True,
        requires_confirmation=False,
        description='List (`list_only=True`) or pull a project by name/UUID from the currently open EasyEDA desktop workspace (`dmt_Team` / `dmt_Project` / `getProjectFileByProjectUuid`) into an isolated local `.eprj3` folder without calling `openProject()` over unsaved user tabs.',
        agent_description='列出（list_only=true）或按名称/UUID 从已打开的嘉立创EDA 客户端工作区安全拉取指定工程至本地隔离 `.eprj3` 目录（不调用 openProject 覆盖当前未保存工程）。',
        param_hints={},
    ),
    ToolSpec(
        name='find_alternative_part',
        handler_attr='find_alternative_part_json',
        mcp_attr='mcp_find_alternative_part',
        cli_command='find-alt',
        category='wave2_defense',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only Supply-Chain Alternative Part & MLCC DC-Bias Auditor (#35): ranks verified domestic/JLCPCB Basic drop-in and cross-topology substitutes (pinout diff, board Vin/Vout gating, Vref/fsw E24 feedback & inductor retuning, batch BOM + feeder fee delta CNY), and when `project_path` is provided also audits whole-board BOM supply-chain concentration and Class-II MLCC DC-bias derating (`MLCC_DC_BIAS_DERATING_CRITICAL`).',
        agent_description='只读供应链国产/嘉立创基础库替代料检索与 MLCC 直流偏压降容审计（#35）：支持按型号/立创 C 编号或工程位号检索 Pin-to-Pin 与跨拓扑替代候选，对比引脚与耐压极限、给出 E24 反馈分压/电感改参及批量含换料费成本差额，并在传入工程时同步审计全板 BOM 供应风险与 MLCC 偏压降容。',
        param_hints={},
    ),
    ToolSpec(
        name='audit_thermal_and_mcad',
        handler_attr='audit_thermal_and_mcad_json',
        mcp_attr='mcp_audit_thermal_and_mcad',
        cli_command='thermal-mcad',
        category='wave2_defense',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only Steady-State Thermal Physics & 3D MCAD / Daughterboard Overhang Auditor (#36): computes power IC copper heatsink area, thermal via counts, effective Theta_JA and steady-state junction temperature T_J (`THERMAL_RUNAWAY_RISK`), detects locked mechanical anchors (mounting holes, edge USB/SMA/DC jacks, buttons), audits 3D Z-height envelopes (`MCAD_Z_HEIGHT_EXCEEDED`), and checks 3D plug-in OLED/daughterboard overhang & UI actuation collisions (`MCAD_MATING_OVERHANG_COLLISION`, `UI_ACTUATION_BLOCKED_BY_OVERHANG`, `MCAD_CONNECTOR_MATING_BLOCKED`), optionally rendering dual-pane SVG HTML + Pillow PNG maps.',
        agent_description='只读稳态热阻结温 T_J 与 3D MCAD/子板悬挑碰撞审计（#36）：结合真实散热铜皮面积与热过孔数量计算功率 IC 稳态结温（THERMAL_RUNAWAY_RISK），识别定位孔/板边接口/按键等锁定机械锚点，校验 3D 限高与 OLED/外设插接悬挑干涉，并可选渲染双栏热力/3D 悬挑 SVG HTML 与 PNG 图。',
        param_hints={'explicit_anchors': {'items': {'type': 'string'}}, 'height_zones': {'items': {'type': 'object'}}, 'explicit_mating_envelopes': {'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='sync_firmware_pinmux',
        handler_attr='sync_firmware_pinmux_json',
        mcp_attr='mcp_sync_firmware_pinmux',
        cli_command='sync-fw',
        category='wave2_defense',
        read_only=False,
        requires_confirmation=False,
        description='Hardware-Firmware Bidirectional Pinmux, AF/DMA Conflict Validator & `git apply` Patch Engine (#37): parses STM32CubeMX `.ioc`, Linux/Zephyr DeviceTree `.dts`/`.dtsi`, and ESP-IDF/C `pins.h`, validates datasheet AF multiplexing (`FW_PIN_AF_INCOMPATIBLE`), double-assigned pins (`FW_PIN_DOUBLE_ASSIGNED`), bus instance splits (`FW_PERIPHERAL_INSTANCE_SPLIT`), and DMA stream/channel collisions (`FW_DMA_CHANNEL_CONFLICT`) with automatic collision-free stream reallocation, and emits `board_pins.h` + standard `git apply`-compatible `pinmux_diff.patch` (never mutates original firmware file unless `apply_in_place=True`).',
        agent_description='硬件-固件双向 Pinmux/AF/DMA 冲突校验与 git apply 补丁生成器（#37）：解析 STM32CubeMX `.ioc`、Linux/Zephyr `.dts`/`.dtsi` 与 ESP-IDF/C `pins.h`，校验引脚 AF 复用、重分配与 DMA 通道冲突并给出自动重排建议，生成 `board_pins.h` 与可直接 `git apply` 的标准统一 diff 补丁 `pinmux_diff.patch`（`pin_migrations` 元素格式：`{"signal": ..., "old_pin": ..., "new_pin": ..., "new_af": ...}`）。',
        param_hints={'pin_migrations': {'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='analyze_pdn_impedance',
        handler_attr='analyze_pdn_impedance_json',
        mcp_attr='mcp_analyze_pdn_impedance',
        cli_command='pdn-analyze',
        category='wave2_defense',
        read_only=True,
        requires_confirmation=False,
        description='Strictly read-only 10 kHz – 500 MHz Frequency-Domain PDN Target Impedance & Anti-Resonance Solver (#38): extracts shunt decoupling capacitors with MLCC DC-bias derating C_eff(Vdd), ESR(f), mounting/via/spreading loop inductance L_loop, VRM RL branch, and inter-plane capacitance C_plane, locates parallel anti-resonance spikes (`PDN_ANTI_RESONANCE_SPIKE`, `PDN_TARGET_IMPEDANCE_EXCEEDED`), synthesizes LCSC Basic Part bridging decoupling plans, and optionally exports dark-mode SVG HTML + 1600x960 Pillow PNG impedance profiles. Note: `transient_current_a` is the dynamic step current `Delta_I_step` (A) used directly in `Z_target = Vdd * ripple_tolerance_pct% / Delta_I_step`.',
        agent_description='只读 10 kHz–500 MHz 频域 PDN 目标阻抗与并联反谐振分析器（#38）：综合 MLCC 直流偏压降容、ESR、安装/过孔/扩展环路电感 L_loop、VRM 与内层平面电容求解 |Z_PDN(f)| 曲线，定位并联反谐振尖峰并合成嘉立创基础库退耦优化方案，可选导出 SVG HTML 与 1600×960 PNG 图表（`transient_current_a` 为动态跃变电流 ΔI_step，直接代入 Z_target = Vdd × ripple% / ΔI_step）。',
        param_hints={},
    ),
    ToolSpec(
        name='manage_pitfall_memory',
        handler_attr='manage_pitfall_memory_json',
        mcp_attr='mcp_manage_pitfall_memory',
        cli_command='pitfalls',
        category='wave4_intelligence',
        read_only=False,
        requires_confirmation=False,
        description='Manage evolvable personal/team hardware pitfall memory (YAML rules + Okapi BM25 case retrieval + board audit) and zero-hardcoded infinite custom engineer profiles (`list`, `search`, `add`, `disable`, `enable`, `audit`, `list_profiles`, `resolve_profile`, `save_profile`, `delete_profile`) (#39).',
        agent_description='管理可进化硬件踩坑记忆库（确定性 YAML 规则 + BM25 案例检索 + 板级核查）与零硬编码无限自定义工程师画像（支持 list/search/add/disable/enable/audit 与 list_profiles/resolve_profile/save_profile/delete_profile 多继承组合）（#39）。',
        param_hints={'action': {'enum': ['list', 'search', 'add', 'disable', 'enable', 'audit', 'list_profiles', 'resolve_profile', 'save_profile', 'delete_profile']}},
    ),
    ToolSpec(
        name='diagnose_lab_symptom',
        handler_attr='diagnose_lab_symptom_json',
        mcp_attr='mcp_diagnose_lab_symptom',
        cli_command='diagnose-lab',
        category='wave4_intelligence',
        read_only=True,
        requires_confirmation=False,
        description='Multimodal & text-only compatible lab bench symptom & instrument file root-cause attribution engine (#40): parses VNA Touchstone `.s1p`/`.s2p` (RI/MA/DB, S11/S21/VSWR/resonance shift), oscilloscope CSVs (Vpp/DC/clipping/crossover deadband/ringing), and Pillow+NumPy waveform screenshots (honestly flagging `needs_scale_confirmation=True` when uncalibrated), mapping measured anomalies to exact PCB nets, suspect parts, pitfall memory matches, and ECO proposals.',
        agent_description='全模型兼容实测现象与仪器波形归因引擎（#40）：零外网解析网分 Touchstone `.s1p/.s2p`、示波器 CSV 及 Pillow+NumPy 波形截图（未传刻度诚实标 `needs_scale_confirmation=True`），结合电路摘要与踩坑库输出排序根因假设、嫌疑位号及可转入 `plan_board_reshape` 的定向 ECO 建议。',
        param_hints={},
    ),
    ToolSpec(
        name='simulate_circuit_bode',
        handler_attr='simulate_circuit_bode_json',
        mcp_attr='mcp_simulate_circuit_bode',
        cli_command='sim-bode',
        category='wave4_intelligence',
        read_only=True,
        requires_confirmation=False,
        description='Pure-Python MNA/ABCD general filter & active op-amp Bode plot simulator with optional ngspice/LTspice `.cir` bridge (#41): extracts RC/LC/RLC filters and active op-amp stages directly from EasyEDA projects or explicit netlists, computes Before vs After magnitude (dB), phase (deg), -3 dB cutoff, passband ripple & stopband attenuation, renders crisp PNG + SVG Bode charts, and exports standard `.cir` netlists with transparent `engine="python_mna_exact"` fallback when SPICE CLI is not installed.',
        agent_description='纯 Python 通用滤波器与运放电路 Bode 图复算及可选 SPICE `.cir` 桥（#41）：自动从嘉立创EDA 工程或显式网表求解改前 vs 改后幅频(dB)/相频(°)、-3dB 截止频率与阻带抑制，输出高清 PNG + 交互 SVG 与 `.cir` 网表（未装 ngspice/LTspice 时透明回退 `python_mna_exact`）。',
        param_hints={'netlist': {'items': {'type': 'object'}}, 'modified_netlist': {'items': {'type': 'object'}}},
    ),
    ToolSpec(
        name='apply_dfm_and_thermal_fix',
        handler_attr='apply_dfm_and_thermal_fix_json',
        mcp_attr='mcp_apply_dfm_and_thermal_fix',
        cli_command='fix-dfm-thermal',
        category='wave4_execution',
        read_only=False,
        requires_confirmation=True,
        description='HITL confirmation-gated L1/L2 DFM, RF Antipad, Thermal Via Array & Analog Quick-Patch executor (#42): collision-safely cuts reference-layer antipads under oversized SMA/RF pads (quantifying parasitic C reduction), grids GND thermal via arrays under hot power ICs (quantifying Theta_JA & T_J drop), sets SMD thermal relief (`connectMode="DIVERGENCE"` + `copperRegion` rule), adds board-edge polarity/function `STRING` silkscreen labels, and applies unused op-amp voltage-follower termination — closed by the unified `self_heal.py` gate & Before/After SVG report. Strictly requires `confirmed=True`.',
        agent_description='人机确认门禁（`confirmed=True`）DFM/反焊盘/热过孔阵列与模拟补丁执行器（#42）：自动防撞挖空大 RF/SMA 焊盘下参考地反焊盘并量化寄生电容降幅、在发热芯片下生成 GND 散热过孔阵列并回算结温 `T_J` 降幅、批量设置贴片发散连接（`DIVERGENCE`）、补齐板边极性/功能丝印（`STRING`）及闲置运放改接电压跟随器，统一过 `self_heal.py` 自愈门并输出双栏前后 SVG 报告。',
        param_hints={'actions': {'items': {'type': 'string'}}, 'target_designators': {'items': {'type': 'string'}}},
    ),
)

TOOL_REGISTRY_BY_NAME: dict[str, ToolSpec] = {spec.name: spec for spec in TOOL_REGISTRY}


def _annotation_to_json_schema(ann: Any) -> dict[str, Any]:
    """Convert a Python type annotation into an OpenAI/JSON-Schema property dict."""
    if ann is inspect.Parameter.empty or ann is Any:
        return {}
    origin = get_origin(ann)
    args = get_args(ann)

    # Unwrap Optional[T] / T | None
    if origin in (Union, types.UnionType):
        non_none = [a for a in args if a is not type(None)]
        if len(non_none) == 1:
            return _annotation_to_json_schema(non_none[0])
        if len(non_none) > 1:
            # Prefer array/sequence types first so `list[T] | str | None` emits valid array JSON Schema
            for cand in non_none:
                c_org = get_origin(cand)
                if cand is list or c_org in (list, tuple, set):
                    return _annotation_to_json_schema(cand)
            # Next prefer object/dict when combined with str
            for cand in non_none:
                if cand is dict or get_origin(cand) is dict:
                    return _annotation_to_json_schema(cand)
            if str in non_none:
                return {"type": "string"}
            return _annotation_to_json_schema(non_none[0])
        return {}

    if ann is bool:
        return {"type": "boolean"}
    if ann is int:
        return {"type": "integer"}
    if ann is float:
        return {"type": "number"}
    if ann is str:
        return {"type": "string"}
    if ann is dict or origin is dict:
        return {"type": "object"}
    if ann is list or origin in (list, tuple, set):
        schema: dict[str, Any] = {"type": "array"}
        if args:
            item_schema = _annotation_to_json_schema(args[0])
            if item_schema:
                schema["items"] = item_schema
        return schema
    if origin is typing.Literal and args:
        base = _annotation_to_json_schema(type(args[0]))
        base["enum"] = list(args)
        return base
    return {}


def build_json_schema_from_callable(
    fn: Callable[..., Any],
    *,
    param_hints: dict[str, dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Deterministically build OpenAI-compatible JSON Schema from a Python handler signature."""
    sig = inspect.signature(fn)
    try:
        hints = typing.get_type_hints(fn)
    except (NameError, TypeError, AttributeError):
        hints = {}
    properties: dict[str, dict[str, Any]] = {}
    required: list[str] = []
    extra_hints = param_hints or {}

    for pname, param in sig.parameters.items():
        ann = hints.get(pname, param.annotation)
        prop = _annotation_to_json_schema(ann)
        if pname in extra_hints:
            for hk, hv in extra_hints[pname].items():
                prop[hk] = hv
        if param.default is inspect.Parameter.empty:
            required.append(pname)
        elif param.default is not None:
            prop["default"] = param.default
        properties[pname] = prop

    return {
        "type": "object",
        "properties": properties,
        "required": required,
    }


def _make_mcp_wrapper(
    spec: ToolSpec,
    handler_fn: Callable[..., dict[str, Any]],
    module_ns: dict[str, Any],
    trace_fn: Callable[[str, dict[str, Any], Callable[[], dict[str, Any]]], str],
) -> Callable[..., str]:
    """Create a signature-preserving MCP wrapper that resolves `handler_attr` dynamically (monkeypatch-safe)."""
    sig = inspect.signature(handler_fn)
    try:
        resolved_hints = typing.get_type_hints(handler_fn)
    except (NameError, TypeError, AttributeError):
        resolved_hints = {}

    new_params = [
        p.replace(annotation=resolved_hints.get(p.name, p.annotation))
        for p in sig.parameters.values()
    ]
    wrapper_sig = inspect.Signature(parameters=new_params, return_annotation=str)

    def _wrapper(*args: Any, **kwargs: Any) -> str:
        bound = wrapper_sig.bind(*args, **kwargs)
        bound.apply_defaults()
        kw = dict(bound.arguments)
        live_handler = module_ns[spec.handler_attr]
        return trace_fn(spec.name, kw, lambda: live_handler(**kw))

    _wrapper.__name__ = spec.mcp_attr
    _wrapper.__qualname__ = spec.mcp_attr
    _wrapper.__doc__ = spec.description
    _wrapper.__signature__ = wrapper_sig  # type: ignore[attr-defined]
    _wrapper.__annotations__ = {
        **{p.name: resolved_hints.get(p.name, Any) for p in new_params},
        "return": str,
    }
    return _wrapper


def register_mcp_tools(
    mcp_server_obj: Any,
    module_ns: dict[str, Any],
    trace_fn: Callable[[str, dict[str, Any], Callable[[], dict[str, Any]]], str],
) -> dict[str, Callable[..., str]]:
    """Register all 38 tools onto `mcp_server_obj` and bind `mcp_<name>` functions into `module_ns`."""
    wrappers: dict[str, Callable[..., str]] = {}
    for spec in TOOL_REGISTRY:
        handler_fn = module_ns[spec.handler_attr]
        wrapper = _make_mcp_wrapper(spec, handler_fn, module_ns, trace_fn)
        module_ns[spec.mcp_attr] = wrapper
        mcp_server_obj.add_tool(wrapper, name=spec.name, description=spec.description)
        wrappers[spec.name] = wrapper
    return wrappers


def build_orchestrator_tool_schemas(module_ns: dict[str, Any]) -> list[dict[str, Any]]:
    """Generate all 38 OpenAI function-calling tool schemas directly from `TOOL_REGISTRY` + Python signatures."""
    schemas: list[dict[str, Any]] = []
    for spec in TOOL_REGISTRY:
        handler_fn = module_ns[spec.handler_attr]
        params_schema = build_json_schema_from_callable(handler_fn, param_hints=spec.param_hints)
        schemas.append(
            {
                "type": "function",
                "function": {
                    "name": spec.name,
                    "description": spec.agent_description or spec.description,
                    "parameters": params_schema,
                },
            }
        )
    return schemas


def build_tool_dispatch(module_ns: dict[str, Any]) -> dict[str, Callable[..., dict[str, Any]]]:
    """Generate the runtime tool dispatch dictionary from `TOOL_REGISTRY`."""
    return {spec.name: module_ns[spec.handler_attr] for spec in TOOL_REGISTRY}


def verify_registry_parity(
    mcp_server_obj: Any,
    orchestrator_schemas: list[dict[str, Any]],
    dispatch: dict[str, Callable[..., dict[str, Any]]],
) -> list[str]:
    """Verify 100% consistency across `TOOL_REGISTRY`, MCP tools, Orchestrator schemas, and dispatch."""
    issues: list[str] = []
    reg_names = {spec.name for spec in TOOL_REGISTRY}
    mcp_tools = {t.name: t for t in mcp_server_obj._tool_manager.list_tools()}
    orch_tools = {s["function"]["name"]: s["function"] for s in orchestrator_schemas}
    disp_names = set(dispatch.keys())

    if reg_names != set(mcp_tools.keys()):
        issues.append(f"MCP name mismatch: missing={sorted(reg_names - set(mcp_tools))}, extra={sorted(set(mcp_tools) - reg_names)}")
    if reg_names != set(orch_tools.keys()):
        issues.append(f"Orchestrator name mismatch: missing={sorted(reg_names - set(orch_tools))}, extra={sorted(set(orch_tools) - reg_names)}")
    if reg_names != disp_names:
        issues.append(f"Dispatch name mismatch: missing={sorted(reg_names - disp_names)}, extra={sorted(disp_names - reg_names)}")

    for spec in TOOL_REGISTRY:
        if spec.name not in mcp_tools or spec.name not in orch_tools:
            continue
        m_params = mcp_tools[spec.name].parameters
        o_params = orch_tools[spec.name]["parameters"]
        m_props = m_params.get("properties") or {}
        o_props = o_params.get("properties") or {}
        if set(m_props.keys()) != set(o_props.keys()):
            issues.append(f"Property drift on {spec.name}: mcp={sorted(m_props)} vs orch={sorted(o_props)}")
        if set(m_params.get("required") or []) != set(o_params.get("required") or []):
            issues.append(f"Required drift on {spec.name}: mcp={m_params.get('required')} vs orch={o_params.get('required')}")
        for pname, o_prop in o_props.items():
            p_type = o_prop.get("type")
            if "items" in o_prop and p_type != "array":
                issues.append(f"Invalid JSON Schema on {spec.name}.{pname}: 'items' present on type={p_type!r} (must be 'array')")
            if p_type == "array":
                it_s = o_prop.get("items")
                if not isinstance(it_s, dict) or not it_s.get("type"):
                    issues.append(f"Invalid JSON Schema on {spec.name}.{pname}: array missing typed 'items' schema ({it_s!r})")
        for pname in m_props:
            m_def = m_props[pname].get("default")
            o_def = o_props[pname].get("default")
            if m_def is not None and o_def is not None and m_def != o_def:
                issues.append(f"Default drift on {spec.name}.{pname}: mcp={m_def!r} vs orch={o_def!r}")
    return issues
