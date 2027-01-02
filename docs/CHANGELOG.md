# RF-Pilot for EasyEDA — 工程演进与版本变更日志 (CHANGELOG)

本文档归档 **RF-Pilot for EasyEDA** 自立项以来各阶段（Wave-0 至 Wave-4.6）的详细研发里程碑、架构重构数据、双盲对照评测、野生开源真板压测记录与独立红军对抗终审签收日志。产品概览与 30 秒离线开箱指南请返回 [README.md](../README.md)。

---

## Wave-4.6 — 6 大全栈能力补齐（供应链与降本/多方案推演与 Bring-up/PathFinder 拥塞布线/3D MCAD DXF 禁区/Specctra+Freerouting 桥/SPICE 大信号瞬态仿真）

> 严守 **`42/42` 规范工具 + `8/8` 精简门面零漂移**；新增 **7 个反屎山短模块（全部 `<= 750` 行）** 纳入 `test_code_health_guards.py` 永久守护；经独立 **`Gemini Neon (XHigh)`** 红军 **3 轮对抗审查**（首轮 7 P0 + 7 P1 + 6 P2 → 二轮 0 P0 + 1 P1 → 三轮 **`VERDICT: APPROVED (P0=0, P1=0)`**）；`pyflakes = 0`、`git diff --check = 0`、`cases/` 零污染。

- **1. A1 供应链风险 + 多批量阶梯成本 + 阻容安规合并降本 (`supply_chain_audit.py`, 731 行)**：
  - 接入 `audit_board(include_supply_chain=True)` 与 `audit_board_json`；输出 `5/50/500/1000` 片阶梯 BOM 成本与立创 SMT 换料费（Extended Feeder Fee）；
  - 严格离线诚实不编造库存，支持可选 DigiKey / Mouser EOL/NRND 实时生命周期探测（零外网依赖且调试日志自动脱敏 API Key）；
  - 阻容种类合并严格守卫：自动豁免 RF 匹配/运放反馈/精密 C0G/Type-C CC，严禁未知耐压电容降额合并（`<25V`）、严禁电阻封装缩水（`1206 -> 0402`）、严禁介质降级（`X7R -> X5R/Y5V`）、严禁 `>=1µF` 大容缩封装及跨检测器链式吞并。
- **2. A2 三方案改版代价同步推演 + 分段上电 `BRINGUP_CHECKLIST.md` (`scenario_tradeoff.py`, 615 行; `bringup_checklist.py`, 665 行)**：
  - `plan_board_reshape(compare_scenarios=True)` 一键并排推演「稳妥保底版 / 降本精简版 / 高可靠可调试版」的 `5/50/500` 片成本、板面积、风险分与推荐理由；
  - `execute_board_reshape` 与 `export_manufacturing_pack(include_bringup_checklist=True)` 自动随板生成四阶段实操上电排查清单 `BRINGUP_CHECKLIST.md`（Stage 0 断电冷测防短路与隔离地保护 → Stage 1 仅焊电源级限流预估 → Stage 2 逐颗补焊 `0Ω` 电源分段电阻，自动排除 `BOOT0`/`ADDR*` 数字配置跳线 → Stage 3 功能/热/极性复查）。
- **3. A3 纯 Python PathFinder 协商拥塞多网布线器 (`router_pathfinder.py`, 687 行)**：
  - 接入 `relocate_and_route_pcb(routing_strategy="auto"|"astar"|"pathfinder"|"freerouting")`；实现历史拥塞罚分 + 实时共享罚分迭代协商（rip-up & reroute）、Shapely 精确间距终验、`locked_zones` 反穿墙拦截与原子未收敛回滚（`"auto"` 回退未收敛时自动恢复 A* 已布通网络，绝不清空前序成果）；
  - 支持原生 V3 `ARC` 拐角输出，并在同步嘉立创EDA 实时画布与 HTML 预览时自动将 `ARC` 离散为 8 段连续弦线（`0.0000 mil` 端点误差，零断口）。
- **4. A4 3D MCAD 实体禁区/限高包络引擎 + 零依赖纯 Python ASCII DXF 解析 (`mcad_keepout.py`, 700 行)**：
  - 接入 `audit_thermal_and_mcad`、`audit_board`、`plan_board_reshape` 与 `relocate_and_route_pcb`；支持 JSON 与标准 DXF（`LWPOLYLINE` 含凸度圆弧、`POLYLINE`/`VERTEX`、`CIRCLE`、`LINE`/`ARC` 自动成环、`INSUNITS` 单位换算、畸形图元与未闭合折线容错告警）；
  - 布局移动/推挤按每颗器件真实 Z 高度与顶/底层逐件校验 `height_limit`/`no_component`/`enclosure_wall`/`fixture_probe_keepout`，布线器自动避开 `no_copper`/`no_via`/`enclosure_wall`。
- **5. B1 Specctra `.dsn/.ses` 双向标准桥 + 可选 Freerouting 专业布线机联动 (`specctra_bridge.py`, 694 行)**：
  - 自动探测本机 `freerouting`（未装时零报错无缝降级回 PathFinder）；默认锁定射频/差分/电源主轨（支持 `3V3_PWR`/`+12V_PROT` 带后缀电源轨）并在目标显式解锁时自动回写 `.ses` 线段与过孔，含反斜杠/引号转义、连字符位号清洗与临时目录自动清理。
- **6. B2 大信号 SPICE 瞬态仿真 (`startup_inrush` / `reverse_polarity` / `load_step`) + 可选 `ngspice` 桥 (`spice_transient_bridge.py`, 697 行)**：
  - 接入 `simulate_circuit_bode(include_transient=True, transient_stimulus=...)`；优先调用本机 `ngspice`（相对路径 `cwd=td` 防空格路径报错），未装时自动使用内置非线性 MNA 后向欧拉瞬态求解器并生成 `.cir` + SVG/PNG 波形图；
  - Mode A 精确保留 PMOS 防反接（如 `AO3401A`）栅极偏置电阻与稳压管钳位（防 BFS 劫持门极网），Mode B 兼容 `0Ω`/`0R` 跳线电阻并对纯 AC `OPAMP` 网表优雅跳过不崩溃。

---

## Wave-4.5.1 — 嘉立创EDA 实时桌面窗口 4 大现场硬伤硬化 + V3 事务/EOF 根治

> 严守 **`42/42` 规范工具 + `8/8` 精简门面零漂移**；新增统一实时桥接短模块 [`lceda_live_helpers.py`](../src/rf_pilot/eda/lceda_live_helpers.py)，`pyflakes = 0`、`test_code_health_guards` **7/7 全绿**、真实无头 `lceda-pro` 双实机 E2E（PCB + 原理图）**0 跳过全过**。

- **1. 破孔安装孔转 NPTH 实时桥接 + 扎孔旧铜线自动扫除 (`mounting_hole_fixer.py`, `board_expansion.py`, `dfm_thermal_fixer.py`, `lceda_live_canvas.py`, `lceda_live_helpers.py`)**：
  - `repair_broken_mounting_holes_in_doc` 新增输出结构化 `live_pcb_ops`（`modify_pads` + 全部待删/裁短铜线、弧线与过孔），并打通 `fix_broken_mounting_holes` / `apply_dfm_and_thermal_fix` / `execute_board_reshape` 的实时推送；
  - 实时 JS 端新增 `modifyPads`（兼容独立焊盘与器件通孔焊盘的 `enlarge_pad` / `convert_npth`）与 NPTH 几何安全清扫，自动清除/截断扎入 NPTH 钻孔内的残余铜线（实机 4 颗破孔 + 8 段 GND 扎孔线一次推送即达 **`DRC = 0`**）。
- **2. 实时原理图 Y 轴坐标自动对齐与图框内安全钳位 (`lceda_live_helpers.py`, `lceda_live_sch_js.py`, `reshape_executor.py`)**：
  - 实测校准 `.esch2` 文件 Y 轴向下为负与嘉立创EDA 实时 API Y 轴向上为正的符号差异；新增 `_measureLiveSchCoordFrame` / `_toLiveSchY` / `_clampSchToFrame` / `_convertWireLineToLive` 与 `coord_space="file"|"live"|"auto"` 标记，彻底杜绝新增电容/导线/网络标签被扔出原理图图框外。
- **3. `importChanges` 匿名网重命名 (`$1N6 -> $1N391`) 自动追平 + 过孔参数多版本兼容 (`lceda_live_helpers.py`, `lceda_live_sch_js.py`, `lceda_live_canvas.py`)**：
  - 在 `importChanges` 前后自动快照全板焊盘网络，识别被嘉立创EDA 重命名或拆分的匿名网（`^\$\d*N\d+$`），通过连通岛匹配同步更新实时画布上已有 `LINE`/`VIA`/`ARC`/`POUR` 的网络名，并把 `net_rename_map` 回传 Python 侧自动重映射待推 PCB 操作；
  - 新增 `_createViaCompat` 归一化 `hole_mil`/`drill_mil`、`diameter_mil`/`via_diameter` 与数值枚举 `viaType`（`0`/`2`，严禁字符串 `"suture"` 及非地网络误用缝合孔），配合 9 参 → 6 参 → 5 参渐进兜底。
- **4. 单次备份 + 显式缓存复用 + 合并单次 PCB 推送 (`lceda_live_helpers.py`, `lceda_bridge.py`, `lceda_live_canvas.py`, `lceda_live_sch.py`, `reshape_executor.py`)**：
  - 提炼 `execute_unified_live_push`，全程仅在最开始抓取 **1 次 `run_drc=False, reuse_any_cached=True` 轻量备份**（优先命中 60s 已有工程/PCB 快照缓存，零多余冷启动与废弃前导 DRC），通过 `existing_backup_path` 贯通 SCH/PCB 阶段，并将 `pour_updates` / `create_pours` / `pad_net_updates` 合并进同一次 PCB 调用（仅 **1 次重铺铜 + 1 次终检 DRC**）。
- **5. 实机顺手根治的 3 个隐蔽底坑 (`live_tx_guard.py`, `self_heal.py`, `sch_erc_cleaner.py`, `pcb_reader.py`)**：
  - 修复 `lceda-pro` v4.1.70+ `commitCommandGroup(groupId)` / `rollbackCommandGroup(groupId)` 必须传 `beginCommandGroup` 返回的非空 `groupId`；
  - 修复 `.epcb2`/`.esch2` 末尾缺 `|` 却带 `\n`（`}\n`）导致 `format validate=0` 却被嘉立创EDA 静默丢弃末条记录的 V3 暗坑；
  - 防止 `pcb_reader.py` 聚合子 `ATTR` 时被封装模板占位符（`"U?"`/`"C?"`/`"={...}"`）覆盖真实位号与属性值。

---

## Wave-4.5 — 电力电子/隔离审板硬化 + 4 大高频外科手术 + CAM/ARC/通道预算/双轨草图/中文模块原理图全栈升级 (`wip/v45-full-upgrade`)

> 严守 **`42/42` 规范工具 + `8/8` 精简门面零漂移**，新增 **17 个短模块（均 `<= 900` 行）** 零反屎山膨胀；全仓 **893 项回归全覆盖通过**（`pyflakes = 0`、`git diff --check = 0`、`test_code_health_guards` 7/7 全绿），Phase A 与 Phase B 均通过独立 **`Gemini Neon (XHigh)`** 红军对抗终审并签发 **`VERDICT: APPROVED (P0=0, P1=0)`**。

### 1. Phase A：电力电子/隔离审板精度升级 + 4 大通用外科手术 + 自动推荐与默认三栏报告（Commit `6617c6c`）
- **A1 电力电子/隔离板审板排雷 (`power_isolation_audit.py`, `thermal_mcad.py`, `sch_pcb_parity.py`, `rf_chain.py`)**：
  - **电气隔离地分割白名单 (`ISOLATED_GROUND_BOUNDARY`, `INFO`)**：识别隔离驱动（`UCC21520`/`SI823x`）、光耦（`PC817`/`TLP*`）、数字隔离器（`ADuM*`/`ISO*`）、隔离电源（`B0505S`/`B1515S`）及变压器分隔的 `GND`/`PGND`，彻底杜绝误报 `CRITICAL` 与危险 `0Ω` 短接建议；
  - **二极管 `SMA (DO-214AC)` 与射频 SMA 同轴座解耦**：排除 `D*`/`TVS*` 及 `DO-214AC/AB/AA`，避免工频功率板被误判为 `2.45 GHz` 射频板；
  - **同母线电容耐压断崖检查 (`CAP_SAME_RAIL_VOLTAGE_CLIFF`)**（且不与已报 `CRITICAL CAP_VOLTAGE_OVERSTRESS` 重复计数）、**功率 MOSFET/IGBT（`TO-220`/`TO-252`/`DFN5x6`）纳入热评估**、**同导线多重网络标签识别 (`SCH_MULTI_LABEL_SAME_WIRE`)** 消除伪 `SCH_PCB_NETLIST_MISMATCH`。
- **A2 四大高频自动改版外科手术执行器 (`pin_rewire_surgery.py`, `neg_rail_protection.py`, `mounting_hole_fixer.py`, `dfm_thermal_fixer.py`)**：
  - `rewire_component_pins`（白名单引脚安全换网重连，SCH+PCB 拆残线重布 + `mutation_guard` 锁死防误伤）；
  - 负电源轨（`-12V`/`-5V`/`VEE`）防反接与保护拓扑（自动切换 NMOS `AO3400A`+稳压管 或 肖特基 `SS14`/`SS34` + 磁珠 + `0Ω` 分段调试 + 退耦）；
  - 破孔安装孔自动修复（接管 `PTH_PAD_ANNULAR_RING_VIOLATION`，有净空自动扩盘，无净空或纯机械孔转标准 NPTH）；
  - 双面/多层大铺铜板自动打 GND 缝合过孔网格（接管 `GND_PLANES_NO_STITCHING_VIAS`，避障批量打 0.3/0.5 mm 过孔阵列）。
- **A3 `plan_board_reshape` 自动推荐整合与默认过滤后三栏正式报告 (`reshape_recommendations.py`, `audit_board.py`, `SKILL.md`)**：
  - `plan_board_reshape` 一次扫描即可自动推荐防反接（正/负轨）、指示灯、磁珠、`0Ω` 分段、运放 `R_iso`、修破孔安装孔与 0 地孔缝合网格；`audit_board` 自动将未过滤 Track-1 底稿留档至临时路径并默认直接交付过滤后的三栏正式报告。
- **真板验收**：《三相全桥》`0 CRITICAL`、`GND`/`PGND` 正确降级 `INFO` 隔离边界、二极管 `SMA` 0 误射频检出；《二阶低通滤波》全自动改版（双轨正负电源防护 + `C1`/`C2` 换网 + 4 破孔转 NPTH + GND 网格）官方 `lceda-pro` **`format=0 / ERC=0 / DRC=0`**。

### 2. Phase B：CAM Gerber 实铜质检 + 原生圆弧布线 + 通道预算 + 双轨声明式草图 + 中文功能框原理图
- **B1 纯 Python RS-274X Gerber & Excellon 视觉/几何质检 (`cam_gerber_parser.py`, `cam_gerber_audit.py`)**：
  - AST 安全 `%AM` 宏光圈求值器（完整支持 `%AMRoundRect`、`$N` 变量运算、极性 `1/0`）、嘉立创双 `.DRL` 文件去重（`93 -> 55` 精确钻孔）、钻后实铜细颈剥蚀检查、阻焊开窗撞丝印检测、底层水平翻转装配图与 CJK 中文字体渲染；薄接入 `export_manufacturing_pack(run_cam_audit=True)`（DRC 拦截零落盘）与 `visual_board_review(include_cam_views=True)`。
- **B2 原生 EasyEDA V3 `ARC` 切线圆弧/波浪等长与 4 项工艺美学规则 (`router_arc_geom.py`, `router_arc_tune.py`, `layout_quality_geom.py`, `layout_quality_rules.py`)**：
  - `relocate_and_route_pcb` 与 `tune_bus_group_delay` 新增 `corner_style="arc"`，输出原生 V3 相切 `ARC` 与连续圆弧波浪等长（含碰撞校验与 SVG 预览）；
  - 新增 `COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER`（8-mil 对称边界幽灵哈希精确消除 `.5 mil` 跨格漏检）、`SAME_LAYER_ACUTE_PAD_EXIT_OR_BRIDGE`、`HS_GROUP_LAYER_SYNC_VIOLATION`（剔除低速异步 UART）、`KELVIN_FOUR_WIRE_ASYMMETRY`，并将 `H610` 1,060 器件 `cad_dfm` 审计压至 **`0.889s < 1.0s`**（含 `_build_pad_to_comp` O(1) 提速）。
- **B3 布线前 BGA 通道截面/内层残铜预算与贴盘合法换层门禁 (`channel_budget.py`, `channel_fanout_gate.py`)**：
  - 接入 `audit_highspeed_bus_and_pmic` 输出 `plane_web_budget`（含紧凑内电层 `sig_area` 切断检测）并在布线前强制核验贴盘最短合法扇出过孔。
- **B4 双轨声明式局部布线草图与实机画布事务安全盾 (`declarative_sketch.py`, `live_tx_guard.py`, `lceda_live_canvas.py`)**：
  - 为旗舰多模态模型开放受物理规则、`fanout_gate`、`mutation_guard` 与破坏性目录拦截（绝不误删源 `.epro2`/祖先目录）护航的 `declarative_plan` 通道；为实机画布补齐原生规则同步回读、双哈希乐观锁、原子 `CommandGroup` 回滚与中心线回读一致性校验。
- **B5 中文功能框原理图引脚扇出生成器 (`sch_fanout_symbols.py`, `sch_fanout_builder.py`)**：
  - 接入 `execute_interface_expansion`（`modular_fanout_schematic` / `add_subcircuit(layout_style="modular_fanout")`），支持按封装区分 MOSFET 脚序（`TO-220/TO-252` vs `SOT-23`）、IEEE 上正下负电源排布与完整内嵌封装，实测 3 模块中文原理图官方 `lceda-pro` **`format=0 / 原生 ERC=0 errors`**。
- **全仓实机收口修复**：补齐 `parse_esch2` 伴随原版 `FOOTPRINT` 块逐字复用（根治 Case 5 双向电源替换 `REF_DANGLING` 与叠焊盘）、`bridge_ref_gnd_splits` 感知新增缝合孔防 `Hole to Hole`、`router_astar` 首轮严格 45° + 密间距 QFN/LQFP 1 格通道高罚分 90° 自动脱困回退、以及 `self_heal.py` `sync_from_sch=True` 原子字节快照防误写回滚。

---

## Wave-4.4 — 通用自主改版引擎 + 7 项信任加固 (`wip/redesign-engine-v44`)

### 1. Part 1：通用无硬编码改版引擎与 LAB1–LAB5 全量闭环（Commit `1e643a5`）
- **通用原理图模块化框图与零重叠布局 (`sch_functional_frames.py`, `sch_symbol_art.py`, `sch_label_layout.py`, `sch_erc_cleaner.py`, `net_split_surgery.py`, `sch_parser.py`)**：自动扩幅图框 + 中文字功能子框 + 真实 PMOS/稳压管/GND 原生 `NetFlag` 符号图元 + 图感知共线批量拆网 + 2D 零遮挡标签偏移。
- **通用 PCB 改版、扩板与 0° 正向丝印优化 (`board_expansion.py`, `bom_reconcile.py`, `pour_cleanup.py`, `rf_board_polish.py`, `router_silkscreen.py`, `router_astar.py`)**：板边连接器防埋避让扩板、45° 无直角 A* 走线、`LINE ↔ POLY` 50Ω RF 统一与密集缝合地孔、`0°` 绝对正向严格归属防碰撞丝印全局优化、跨盘/跨文档 BOM-SCH-PCB 双向一致性校验；全部配备与 LAB1–LAB5 无关的异构合成单测（`test_v44_*.py` 6 套 122 tests）。
- **LAB1–LAB5 实机闭环（严格隔离 `output/labs_v44_batch/`）**：全 5 块板从 `00_original/` 洁净生成 `01_revised/`，通过 `mutation_guard`、官方 `lceda-pro format=0 / ERC=0 errors / 重铺铜 DRC=0`、`SCH↔PCB` 100% 一致，并在独立三方双盲 Gate C（Skill + 裸 `Gemini Neon XHigh` + `Gemini Carbon High`）下锁定全 5 板电气与结构 `P0 = 0`。

### 2. Part 2：`v44-trust-hardening` 7 项信任与工程体验升级
- **Track 1 — 4 级阻容感值回退链与词边界 `DNP` 剔除 (`passive_value_parser.py`)**：`Value/Resistance/Capacitance/Inductance/阻值/容值/感值` → `Comment` → `Name`（严格排除 `01005..2512` 标准 SMD 封装代号误解析）→ `DeviceName`/`LCSC Part Name`/`Manufacturer Part`（含 4 位 EIA 码）；`\b(DNP|DNI|NC|NM|NF|DO NOT POPULATE)\b` + `不焊|空贴` 词边界判定（`LM358NC`/`NTC` 零误伤），同步从 `pdn_impedance.py` 与 `circuit_sim.py` 剔除 `DNP` 器件。
- **Track 2 — `.epro2` 全工具路径打通与 JLCPCB 官方工艺能力真值表 (`data/jlcpcb_capabilities.yaml`, `jlcpcb_capabilities.py`, `cad_dfm_rules.py`, `router_astar.py`)**：彻底打通 `.epro2/.epru/.eprj3/.epcb2`（含 `audit_thermal_and_mcad`）；按 JLCPCB 官方 `2L/4L/6L+` 标准严格区分 **Via** 与 **PTH Pad**，4L `0.30/0.40 mm`（`0.05 mm` 孔环）等官方合法档位 `0` 误报，仅在过孔孔环 `< 0.048 mm` 或破孔时报 `CRITICAL`。
- **Track 3 — 全引脚双向 `SCH↔PCB` 一致性审计 (`sch_pcb_parity.py`, `preflight.py`, `circuit_digest.py`)**：自动接入跨页原理图解析，使用连通分量引脚集合同构消除 `$1Nxx` 匿名网假报警，精准捕获真不一致并输出 `SCH_PCB_NETLIST_MISMATCH` (`CRITICAL`) 与 IC/连接器引脚对照摘要。
- **Track 4 — `review_packet` 三项低 Token 工程体检 (`review_packet_vitals.py`, `review_packet.py`)**：注入 `board_physical_vitals`（尺寸/层数/过孔分档/逐层铜皮占比与空层提示/连接器引脚表/SCH↔PCB 摘要）、`raw_anomaly_radar`（非标层图元/自定义 `RULE`/孤立图元/缺丝印接口）与 `board_engineering_profile`。
- **Track 5 — 统一 `audit_board` + 正式 Markdown/深色 HTML 审计报告导出 (`audit_report_export.py`, `audit_board.py`, `cli.py`, `mcp_server.py`)**：保持 **`42/42` 规范工具 + `8/8` 精简门面零漂移**，新增 `rf-pilot audit-board`、`--report-output-path` 与 `preflight_check(..., audit_board_mode=True, report_output_path=...)` 一键输出 MD+HTML 正式工程审计报告。

### 3. Part 3：通用原理图/版图视觉与 RF 硬件精修封版（Commit `d90cea5`）
- **原生 EasyEDA V3 原理图标签与 NetFlag 精确求解 (`sch_parser.py`, `sch_label_layout.py`, `sch_symbol_art.py`, `visual_review.py`)**：`split_sch_net_pins` 按连通岛（`tol=0.25`, `snap_grid=False` 保非栅格拐角）每岛仅发 1 枚主 `NET` 标、同岛支线原生 `value=""`；`_hide_wire_net_attr` 清 `value=""` 适配嘉立创EDA忽略 `valueVisible:false` 的渲染机制；`_text_bbox` 与 `_sch_attr_polygon` 全链路对齐 `y_down / y_up` 坐标系并引入 `own_body_boxes` 与 NetFlag 跨线跳字惩罚（`+1500`）。
- **紧凑齐边中文功能框与动态图幅标题栏解析 (`sch_parser.py`, `sch_functional_frames.py`)**：支持放大图幅（A4→A3/A2）后标题栏 `TABLE` 自动右对齐锚定；消除 A4 升 A3 时的左侧阶梯外凸与跨宽框孤立偏框。
- **错位去耦电容 HITL 迁位、共线 RF 地孔围栏与已有焊盘质心锚定 (`decap_relocator.py`, `router_orchestrator.py`, `rf_board_polish.py`, `fixer.py`, `router_silkscreen.py`, `interface_expansion.py`)**：新增通用错位去耦电容自动识别与就近重布（`auto_relocate_misplaced_decaps=False` 默认严格 HITL）；修复 RF 线宽双倍膨胀导致地孔散射；新增端口丝印精确锚定与 `strokeWidth` 可读性钳位；`add_subcircuit` 无 MCU 引脚锚点时自动回退目标非地网络已有 PCB 焊盘质心。
- **封版实测**：全仓离线回归 **`712 / 712` 通过**（`pyflakes = 0`、`git diff --check = 0`、`42/42 + 8/8` 工具零漂移）、陌生真板 `ProDoc_if_codex` 零脚本 `audit_board` **`766.6 ms`**、`LAB1`–`LAB5` 5/5 Gate A 全绿（`P0=0`）、代码红军 (`Neon XHigh` 第 5 轮) 与硬件布局红军均签发 **`VERDICT: APPROVED (P0=0, P1=0)`**。

---

## Wave-4.3 — 5 块真实雷达板「Skill vs 裸 AI」双盲打磨、13 项通用物理引擎升维与 `Gemini Carbon (High)` 红军终审 (`wip/skill-vs-raw-ai-polishing`)

### 1. 严格双盲 A/B 实测对照（`Lab1`–`LAB5` 全 5 块真实板子，`53` 项独立核实真缺陷）
- 在 `Lab1`（LM317 电源+虚地+SPI DAC）、`LAB2`（TL972 前置放大+4 阶 Bessel 有源滤波）、`LAB3`（ERA-3SM+ 宽带 MMIC 射频放大）、`LAB4`（MAX2750 2.45GHz VCO）、`LAB5`（ADE-25MH+ 混频器）5 块真实板上开展 **Group A（Skill）vs Group B（裸旗舰 AI，零 `rf_pilot` 工具）vs Group C（独立 `Gemini Carbon (High)` 物理裁判）** 严格双盲评测；
- 裸旗舰 AI 首轮检出 `48/53 (90.6%)`，但犯下 **`3 CRITICAL + 1 WARNING` 几何与手册幻觉及 `4` 条有害改板建议**（矩形近似误报 `OVAL` 焊盘 `0.86/1.34 mil` 假短路、误称内置隔直电容的 `MAX2750` Pin 7 缺隔直、将 `ERA-3SM+` 偏置误算为 `43Ω` 导致过流）；
- 严禁任何针对单板的硬编码特化，提炼 13 项全场景通用根因升级（`UPG-001`–`UPG-013`）+ 3 项非阻断 `P2` 抛光，使确定性规则代码升至 **154 项**，独立 `Gemini Carbon (High)` Round-2 终审签发 **`VERDICT: APPROVED (P0=0, P1=0)`**：
  - **Skill 仅确定性 Track-1 引擎**：从 `25/53 (47.2%)` 跃升至 **`51/53 (96.2%)`**（`LAB2`/`LAB3`/`LAB4`/`LAB5` 均达 **`100%`**），**`0 CRITICAL` 误报**；
  - **Skill 双轨 Track 1+2（确定性引擎 + `review_packet` 第一性原理盲审）**：跃升至 **`52/53 (98.1%)`**，**`0` 误报、`0` 手册幻觉、`0` 有害建议**，全面超越裸旗舰 AI。

### 2. 13 项通用根因升级 (`UPG-001`–`UPG-013`) 与野板自检根治
- **原理图解析与跨页语义 (`sch_parser.py`, `sch_semantic_graph.py`, `sch_semantic_audit.py`)**：修正 EasyEDA 顺时针 `-rotation` + `yAxisDirection=="up"` 变换与多单元 `PIN.partId` 过滤（根治 `TL972IDR.1/.2` 混拼与电源短地）；新增 `SCH_ORPHAN_WIRE_GRAPHIC_LINE`（精准检出 `LAB2` 残留导线假短路，并在开源野板 `gh_esp32s31`/`gh_fresnel_laser_evm` 上实锤揪出真实断网/短路残留线）。
- **物理空间封装脚序与射频 SMA 感知 (`package_pinout_geom.py`, `pitfall_memory.py`, `default_pitfalls.yaml`)**：按真实物理散热片（TAB）+ 左右引脚空间投影验证脚序（支持正反面手性翻转），彻底消灭 `DPAK`/`SOT-223` 焊盘编号习惯导致的误报同时稳抓真实错脚；`through_hole_sma_rf` 联动 RF 链并区分 90° 弯插/直插与直流调谐口。
- **精确几何内核与 12 项通用 CAD/DFM/模拟/接口规则 (`geometry.py`, `pcb_reader.py`, `cad_dfm_rules.py`)**：`OVAL` 精确体育场（stadium）建模、`ELLIPSE` 缩放、圆角 `RECT` 与 `FOOTPRINT CANVAS (originX, originY)` 原点扣除（根治 `gh_ra6e2` / `gh_x86_pc` 封装原点偏移）；新增 `MISSING_BOARD_OUTLINE`、`FLOATING_UNASSIGNED_VIA`、`UNPLUGGED_VIA_IN_SMD_PAD`、`COPPER_CLEARANCE_DRC_VIOLATION`、`SOLDER_MASK_OPENING_BRIDGE_RISK`、`ASYMMETRIC_CUSTOM_RULE_BINDING`、`OPAMP_CAPACITIVE_LOAD_STABILITY_RISK`、`OPAMP_HIGH_DC_GAIN_OFFSET_RISK`、`OUTPUT_PORT_HIGH_SERIES_IMPEDANCE`、`DIGITAL_CONNECTOR_MISSING_GND_RETURN`、`SPARSE_GND_STITCHING_VIAS`、`PORT_LABEL_SILKSCREEN_MISPLACED`、`BOM_FOOTPRINT_INCONSISTENCY`。
- **射频 Bias-Tee / 铜皮 POLY / SRF / 缝合孔统一 (`rf_chain.py`, `rlc_audit.py`, `analyzer.py`, `cost_down.py`, `power_topology.py`)**：Bias-Tee 直流馈电支路自动隔离与并联 ABCD 建模（新增 `RF_BIAS_TEE_BYPASS_OR_SRF_RISK`、`RF_DECAP_EXCEEDS_SRF`、`RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE`、`NON_STANDARD_COPPER_POLY_TRACK`）；统一 `stitching_via_count` 与 `stitching_coverage_pct`；新增 `BOM_VALUE_MPN_MISMATCH`（支持 Uni-Royal `J/K/L/M` 小数倍乘码与 `±` 容差词剥离，并修复内置表 `C22977 → C22984` 30kΩ 料号）、`POTENTIOMETER_FLOATING_TERMINAL`、`REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD` 与 `cost_down` `0.2%` 精密 E96 保护；消除串联隔直电容两端共线走线假 3W 串扰与无板框悬飞丝印漏检。
- **热阻 / PDN / MMIC 偏置降额 (`thermal_mcad.py`, `pdn_impedance.py`, `analog_dfm_audit.py`)**：稳压器动态散热焊盘网络过孔与宽铜条面积计入、`Vout/Vin` 真实推理与披露；虚地参考输入轨 PDN 豁免；MMIC 偏置电阻功耗 50% 降额审计。
- **25 块野板回归与全仓实机签收**：25/25 零崩溃、`0` 新增误报 `CRITICAL`、`H610` 1,060 器件全板预检 **`18.16s <= 25s`**；全仓实机 **`575 passed, 0 skipped, 0 failed`**、`pyflakes = 0`。

---

## Wave-4.2 — 通用审板卷宗、地平面排雷加固、视觉与文档抛光 (`wip/lab1-hardening-v42`)

### 核心增强与修复
- **通用语义/空间审板卷宗 (`review_packet`) 与第一性原理自由盲审**：
  - 将全板连接拓扑、关键器件引脚语义、铜皮/过孔空间几何与高风险区域结构化提炼为低噪音通用审板卷宗，支持大模型结合确定性引擎结果开展第一性原理独立盲审，补齐纯规则漏网的电路级与布局级隐患。
- **地平面叠罗汉与 0 地孔排雷加固（总规则 `119+` 项）**：
  - 扩充多层板参考地平面完整性与高频回流路径规则，精准拦截叠罗汉式浮空地岛、关键器件/模块 `0` 接地过孔回流陷阱等隐蔽实板故障。
- **Wave-4 Bode 图视觉与排版修复 (`src/rf_pilot/engine/circuit_sim.py`)**：
  - 将 `render_bode_png` / `render_bode_svg` 统一升级为与 PDN、热力 3D MCAD、V1/V2 Diff 图一致的深色工程主题（`#0B1020` 画布、`#0F172A` 绘区、高对比青/玫红/翠绿/琥珀曲线）；
  - 引入曲线与图例碰撞规避布局算法（优先置于左下角空白区，`-3 dB` 截止频率标注胶囊自动避开曲线、截止圆点与图例框），彻底根治旧版右上角图例遮挡 `-3 dB` 文字的排版缺陷。
- **基准测试日志洁净度防护 (`src/rf_pilot/agent/benchmark.py`)**：
  - 在 `archive_mcp_host_benchmark` 中过滤含 `pytest-of-`、`\temp\pytest`、`/tmp/pytest`、`pytest_cache` 的临时测试轨迹，防止 `pytest` 沙盒路径污染 `benchmarks/runs/` 真实评测归档。
- **产品文档瘦身与全仓口径统一 (`README.md` + `docs/CHANGELOG.md`)**：
  - 将历史开发流水账与红军轮次记录迁入本文件，`README.md` 瘦身至 20–30 KB 评委速读规格；全仓统一 `42` 核心工具 / `8` 紧凑门面 / `119+` 规则 / SMT 扩展库换料费 `¥20/款`（按去重后真实 Extended Part 料号种类核算）与 `project_diff_case5.png`（`9 → 3`、`-20 CNY`）图注口径。

---

## Wave-4.1 — 全板焊盘防误伤回滚门禁与中小模型精简工具路由 (`0daafcf` ~ `4dba6c8`)

### 1. 全板焊盘防误伤保险、签名级 Diff 与同封装几何预检 (`src/rf_pilot/engine/mutation_guard.py`, 835L)
- 零新增 MCP 工具，薄接入 `self_heal.py`、`reshape_executor.py` 与 `dfm_thermal_fixer.py`；
- **全板 `(DESIGNATOR, PIN) -> NET` O(N) 快照回滚**：在 1,060 器件 / 6,529 焊盘的 `H610` 主板上仅耗时 **`38.2 ms`**；一旦检出未授权器件焊盘网络漂移或误删，立即原子回滚并阻断实机写回；
- **ERC / DRC / 体检签名级多重集差集**：识别“总报错数下降（如 `2 → 1`）却暗藏新增错误”的 `masked_regression` 假健康陷阱；
- **同封装 4 旋转角焊盘几何兼容预检**：严格区分 `PAD_GEOMETRY_MISMATCH` 与 `PIN_ORDER_PERMUTATION`，杜绝旋转/错脚导致上电短路。

### 2. 中小模型防选错工具双轨架构（100% 覆盖 42 工具与全部 HITL 门禁）
- **8 工具正交紧凑门面 (`src/rf_pilot/compact_tools.py`, 759L)**：支持 `RF_PILOT_TOOLSET=compact` 与 `rf-pilot mcp/agent/bench --toolset compact`；工具数 `42 → 8`（`-81.0%`）、参数 `316 → 27`（`-91.5%`）、开场 Prompt+Schema 由 `39,355 → 6,666` 字符（**Token 估算 `13,552 → 2,165`，直降 `84.0%`**）；
- **0ms BM25 动态工具路由 (`src/rf_pilot/agent/tool_router.py`, 553L)**：支持 `rf-pilot agent/bench --toolset dynamic`，20 类工程意图 **100% 命中**、平均路由耗时 **`0.083 ms`**、上下文均值压缩 **`79.7%`**，配合 `discover_tools` 按需解锁；
- 配套交付 3 分钟实机演示分镜稿 [docs/DEMO_VIDEO_3MIN.md](DEMO_VIDEO_3MIN.md)（179.8s 精确控时）、12 厂商零密钥配置模板 [.env.example](../.env.example)，并在 `0c63451` 完成 Google Antigravity MCP 宿主 `benchmarks/LEADERBOARD.md` 实机刷新。

---

## Wave-4 — 14 项高阶改版能力、20 块野生板硬化与红军终审 (`d7e3baa` ~ `84caf17`)

### 1. 七大模块化引擎与 42/42 零漂移工具集
- **`pitfall_memory.py` + `default_pitfalls.yaml` + `default_profiles.yaml`**（MCP `#39 manage_pitfall_memory`）：可进化 YAML + Okapi BM25 踩坑记忆库、零硬编码无限自定义多继承工程师画像（5 套预置模板）、原图封装脚序错位核查（`PACKAGE_PINOUT_MISMATCH`）；
- **`analog_dfm_audit.py`**：全板贴片电阻 50% 功率降额、模拟三大深审（运放交越死区/虚地偏置/输入共模越轨）、射频级联功率预算、DFM 手工焊与可测性三大审计（含焊盘-铜皮精确几何立碑判定）；
- **`lab_diagnostics.py`**（MCP `#40 diagnose_lab_symptom`）：全模型兼容实测波形归因（Touchstone `.s1p/.s2p`、示波器 CSV、Pillow+NumPy 波形截图启发式解析与防编造标尺诚实门禁）；
- **`circuit_sim.py`**（MCP `#41 simulate_circuit_bode`）：纯 Python 精确 MNA 频域 Bode 仿真（支持从 EasyEDA PCB 自动提取拓扑与显式网表 Before↔After 对比）+ 标准 SPICE `.cir` 导出及可选 `ngspice` 桥接；
- **`outline_geom.py` + `dfm_thermal_fixer.py`**（MCP `#42 apply_dfm_and_thermal_fix`）：圆弧/L/U 凹异形板框精确几何内核（O(1) 缓存）、L1 模拟快捷补丁、L2 RF 反焊盘挖空、L2 散热过孔阵列（Case 5 `U2` 结温实测 `121.1°C → 89.3°C`，直降 `-31.8°C`）、贴片 `DIVERGENCE` 发散连接与极性丝印执行器；
- **`lcsc_pricing.py`**：立创商城实时库存与阶梯价回填（活跃 `lceda-pro` + 短 TTL 缓存 + 诚实离线回退 `stock_status="unverified_offline"`）；
- **8 标签页离线交互展示页 (`showcase_wave4.py`)**：新增 Tab 8 集中展示 MNA Bode 改前/改后、VNA `.s2p` 归因、BM25 踩坑记忆/多继承画像与散热过孔降温对比。

### 2. 20 块野生开源真板压测 & 独立首席红军两轮终审
- **20 块野生真板回归（15 块既有野板 + 5 块新拉取 GitHub `.epro2` 野生板，含 8 层凹异形可穿戴 `gh_loop0_wearable` `convexity=0.858`）**：**20/20 零崩溃、0 误报 `CRITICAL`**；`H610`（1,060 器件 / 34 页原理图）全板预检经 GEOS 线程池并行重叠与 O(1) 缓存稳压至 **`18.66s`**；在 `local_watch_board` 上实测揪出并经立创系统库 `C968586` 核实 `CH340K` ESSOP-10 官方脚序；
- **独立 `Gemini Neon (XHigh)` 首席红军两轮对抗复审**：Round-1 查出 `P0=5, P1=7, P2=8`（含 `LM317`/`CH340E/X` 脚序纠偏、热过孔多地网防 `PGND↔GND` 短路、非显式双轨电阻防误报、运放 `VP/VN` 保护、畸形 `FILL` 容错、`orientTwoPin` 旋转角对齐、`C7171` 钽电容替换等）；逐条根治并沉淀离线回归后，Round-2 签发 **`VERDICT: APPROVED (P0=0, P1=0)`**；
- **隔离实机与全仓签收**：凹 L 型异形板框内缩铺铜与沿轮廓缝合孔实机 `format=0 / DRC=0`；Case 5 热过孔 + 发散连接 + 极性丝印实机 `format=0 / ERC=0 / DRC=0`；Wave-4 结项基准 **`418 passed, 0 skipped, 0 failed`**，全仓 `pyflakes=0`。

---

## Wave-3 / Wave-3.5 — 架构瘦身、工程闭环补齐与双线红军终审 (`707740b`)

### 1. 4 大超胖老文件拆瘦为薄门面 + 静态 AST 健康守护
- `src/rf_pilot/eda/lceda_cli.py`：`4,104 → 78` 行（拆出 `lceda_bridge` / `lceda_drc` / `lceda_lcsc` / `lceda_live_canvas` / `lceda_live_sch` / `lceda_live_sch_js`）；
- `src/rf_pilot/engine/layout_router.py`：`4,195 → 92` 行（拆出 `router_astar` / `router_diff_tune` / `router_silkscreen` / `router_orchestrator`）；
- `src/rf_pilot/eprj3/parser.py`：`3,221 → 72` 行（拆出 `pcb_reader` / `pcb_patcher` / `pcb_patcher_footprints`）；
- `src/rf_pilot/engine/cross_pkg_upgrade.py`：`3,168 → 64` 行（拆出 `upgrade_sch_builder` / `upgrade_pcb_helpers` / `upgrade_pcb_layout` / `upgrade_orchestrator`）；
- `src/rf_pilot/engine/reshape_planner.py`：`2,400 → 879` 行 + `reshape_executor.py`（1,682 行），保留 100% 向后兼容与 `monkeypatch` 钩子；
- 全仓业务静默宽泛 `except: pass|continue` 从 **`38 → 0`**，全仓 `pyflakes` 警告从 **`95 → 0`**，并在 `tests/test_code_health_guards.py` 永久写入 AST 与行数红线守护。

### 2. 单一工具真值表、团队规则本与高 ROI 闭环
- 新增 `src/rf_pilot/tool_registry.py` 统一驱动 MCP / ReAct Agent Orchestrator / CLI 全对称注册，消灭三端 Schema 漂移；
- 新增零依赖 YAML 解析与团队规则本 `src/rf_pilot/engine/team_rules.py` + [rfpilot.rules.example.yaml](../rfpilot.rules.example.yaml)；
- 新增 7 大嵌入式器件真值表联合校验 `src/rf_pilot/data/verified_parts.py`，根治跨表料号/封装/耐压漂移；
- 打通 `wave2_reshape_bridge.py` 与 `execute_board_reshape(..., firmware_path=...)`（`rf-pilot reshape-apply --firmware` 自动输出 `git apply` 兼容 `pinmux_diff.patch`）；
- 为 PDN / 热阻 / IR-Drop 引入 `model_transparency`（严格区分实测几何与估算假设）；将 `SKILL.md` 瘦身为渐进式低 Token 入口 + `references/` 按需手册；
- 双线独立红军终审达成 **`P0=0, P1=0`**；主力机实机 **`357 passed, 0 skipped, 0 failed`**，15 块野生开源板 0 崩溃 0 误报 `CRITICAL`（检出 10 处真实 `MLCC_DC_BIAS_DERATING_CRITICAL`）。

> 详细 6 维迭代评估过程见 [docs/WAVE3_ITERATION_LOG.md](WAVE3_ITERATION_LOG.md)。

---

## Wave-2 — 五大深度硬件工程防线与双独立红军对抗验签 (`6f25336`)

### 五大核心引擎（MCP `#35`–`#38` + 跨页语义规则）
1. **供应链与 MLCC 直流偏压降容 (`supply_chain_alt.py`, `#35 find_alternative_part`)**：Class-II/III MLCC（`X5R`/`X7R`/`Y5V`）直流偏压有效容值衰减建模（`MLCC_DC_BIAS_DERATING_CRITICAL`）+ 已核验立创基础库与芯片精确脚位平替分级（严防脚位不兼容电源/CAN 芯片误替）；
2. **频域 PDN 目标阻抗与反谐振优化 (`pdn_impedance.py`, `#38 analyze_pdn_impedance`)**：10 kHz–500 MHz 向量化 NumPy 求解（融合直流偏压、ESR、4L 双过孔回路电感 $L_{\text{loop}}$、VRM 与平面电容），定位并联反谐振尖峰并自动合成嘉立创基础库退耦方案（含 50V 高压轨基础库），导出深色 SVG/PNG；
3. **稳态热阻结温与 3D MCAD 审校 (`thermal_mcad.py`, `#36 audit_thermal_and_mcad`)**：按实测铜皮面积与热过孔数估算功率器件稳态 `T_J`、锁死板边机械锚点（USB/RJ45/SMA/电源座/安装孔）、检出外壳限高与插接子板/OLED 3D 悬挑碰撞，并接入布局布线与子电路扩展引擎；
4. **跨多页原理图语义图谱 (`sch_semantic_graph.py` + `sch_semantic_audit.py`)**：跨多页 `.esch2` 电气图谱与 4 大语义规则（跨电压域/常电倒灌、I2C 7-bit 地址碰撞、PMIC `PG→EN` 死锁与上电时序、ADC 分压超量程/运放越轨输入/无滤波 `VREF+`）；
5. **硬件↔固件引脚与 DMA 双向同步 (`fw_pinmux_sync.py`, `#37 sync_firmware_pinmux`)**：解析 STM32CubeMX `.ioc`、Linux/Zephyr `.dts/.dtsi` 与 ESP-IDF/C `pins.h`，校核 AF 复用与 DMA Stream/Channel 冲突（支持二分图增广路径重分配），输出通过 `git apply` 实测的 `pinmux_diff.patch` 与 `board_pins.h`。

### 双独立红军审计闭环
- 两支独立红军对抗审阅共提出 **18 项 P0 + 22 项 P1** 物理/料号/语义/补丁缺陷，全部就地根治并沉淀 3 组高对抗回归单测（`tests/test_wave2_engineering_defenses.py`），Wave-2 离线阶段 `307 passed, 27 skipped, 0 failed`。

---

## Wave-1 — 保原板外设孤岛增量换芯与开源美学蒸馏 (`Gemini Neon XHigh` 3 轮红军 `APPROVED`)

### 核心模块（严格单模块 `<= 1,500` 行）
- `island_partition.py` / `island_pinmux.py` / `circuit_islands.py`：将定制工程切分为 `Surgery Island` 与 `Frozen Peripheral Islands`（**`100%` 锁定外设器件坐标与内部铜线 `max Δxy = 0.0 mil`**），执行外设实例级连贯匈牙利引脚复用匹配与跨页多标签网络别名归一化；
- `open_pattern_distill.py` + `distilled_open_priors.json` + `sch_block_layout.py` + `pcb_gloss_river.py`：从 10 块真实开源工程（13 页 `.esch2`）蒸馏原理图与 PCB 审美先验（直连率中位数 `96.15%`、阻容正交率 `99.81%`），生成层次化图框原理图、紧耦合无源宏单元、45° 平行 `River-Routing` 线束与路由后 `Glossing` 理线。

### 4 块实机基准验收签收（3 轮红军 `VERDICT: APPROVED`）
- **`WIFI3`**（`ESP32-S3 → STM32F405RGT6 C15742`）：25/25 (`100%`) 外设与 152/152 (`100%`) 内部铜线锁定（`max Δxy=0.0 mil`），`38/38` 布通、0 飞线、`format=0 / ERC=0 / DRC=0`、美学分 **`75.5 → 88.7`**；
- **`AD9833`**（DDS + 7 阶 Chebyshev + 4×SMA → `STM32F405RGT6` + 2L→4L）：77/77 (`100%`) 外设与 336/336 (`100%`) 内部铜线锁定、`33/33` 布通、0 飞线、`format=0 / ERC=0 / new_surgery_drc_clearance=0`、美学分 **`83.5`**；
- **开发板美学升级**：`STM32 → STM32F405RGT6`（美学 **`92.7`**）与 `STM32 → ESP32-C3-WROOM-02D-N4`（美学 **`88.7`**），均达成 `format=0 / ERC=0 / DRC=0 / 0 CRITICAL / 0 WARNING / pixel_findings=0`。

---

## Stage-2 & Wave-0 — 底层基座、核心改版场景 A–N 与 8 层商业大板验证

### 底层引擎与基础能力（场景 A–E）
- **V3 追加日志解析与安全补丁**：完整回放 `.eprj3`/`.epcb2`/`.esch2`/`.elib2`/`.epru`/`.epro2`，支持 `ARC` 圆弧、世界坐标焊盘展开、`POURED` `10 mil` 归一化、`FILL` 散热铜皮、标准 MPN 解码与 `DNP/NC` 识别；
- **TXLINE 级 6 拓扑传输线求解器**：微带线、带状线、CPW、CPWG、耦合微带差分、耦合带状线差分色散阻抗/插损引擎 + 嘉立创/Rogers 叠层库 + 含微带电长度的二端口复数 ABCD 匹配；
- **射频 10 项体检、差分对调优与 HITL 整板重塑**：覆盖基础库降本（71 颗内置验证器件）、供电升规与新补电容自动短线+地孔直连（Case 5 `Connection Error=0`）、ESP32/STM32 安全 GPIO 重映射、芯片数据手册（在线系统库+官方 PDF / 本地 PDF）驱动的主控换芯与二次收敛复验；
- **自研 45° 多层 A\* Steiner 与耦合差分蛇形等长路由器**：完全自主实现，支持 90Ω/100Ω 紧耦合并行 45° 走线、45° 倒角蛇形等长（Skew `≤ 0.01 mil`）、参考地跨分割自动绕行、3W 串扰排斥、Rip-up & Reroute 与拥塞小阻容自愈微调。

### 通用硬件拓展与商业大板硬化（场景 F–N）
- **零硬编码五域主控契约 (`mcu_contract.py`)**：通过虚构芯片 `AETHER_RV32_X77` 盲测及乐鑫 `ESP32-C3`、ST `STM32F405RGT6`（多单元 `U1.1+U1.2`）、沁恒 `CH32V203G6U6` 三厂商实机闭环（`100%` 布通、`format=0 / ERC=0 / DRC=0`）；
- **双向单片 `LDO ↔ Buck/Boost DCDC` 电源拓扑替换 (`power_topology.py`)**：实机往返 `AMS1117 → TPS54302DDCR (3.298V) → ME6211C33M5G` 及异步 `MP1584EN (+SS34)` 均 `hot_loop=0 / format=0 / DRC clearance=0`；
- **通用声明式任意外设子电路合成 (`interface_expansion.py`) & 2L→4L 升层 (`layer_upgrade.py`) & 生产包门禁 (`manufacturing.py`)**：全有或全无事务性扩展（实机单次同时挂入 OLED + LED `format=0 / ERC=0 / DRC=0`），DRC/连通/本体重叠三重门禁导出 Gerber ZIP + BOM + CPL + STEP；
- **全局统一出厂自愈质量门 (`self_heal.py`)**：覆盖全部改板引擎，交卷前自动完成离线体检自愈与可选 `lceda-pro` 重铺铜/原生 DRC 终审；
- **6–8 层 Linux SoC 核心锁区体检与皮秒调优 (`bus_timing.py` / `pmic_audit.py`)**：在立创·泰山派 `RK3566`（8 层、497 器件、16,761 图元）隔离副本上 `0.57s` 聚类 16 组高速总线与 23 条 RK809-5 电源树，硬锁 5 大核心区（4,771 根线 / 721 颗孔哈希零改动）将 `RGMII_PHY_RX` 偏斜从 `35.32 → 24.52 ps (-30.6%)` 压入 PASS，`format validate` 新增 `0` 错；
- **多模态视觉审板 (`visual_review.py`)、V1/V2 工程对比 (`project_diff.py`)、工作区拉取 (`workspace_pull.py`) 与 14 块野生真板压测**：Stage-2 独立 `Gemini Neon (XHigh)` 红军两轮终审 **10/10 整改工单全 PASS**。
