# AI 跨平台无缝交接档案 (`AI_HANDOFF.md`)

> **用途**：当你切换到**任何一个新对话窗口**或**换另一家 AI 工具**（如 Claude Code、Cursor、Trae、嘉立创官方 Agent、ChatGPT、DeepSeek、豆包等）继续开发或使用本项目时，只需让新 AI 先读本文件与 `README.md`、`SKILL.md`，它就能在 30 秒内 100% 接上当前进度，零记忆丢失。

---

## 一、项目身份与赛事锚点

- **项目名称**：`RF-Pilot for EasyEDA`
- **GitHub 仓库**：`https://github.com/wcywhat/rf-pilot-easyeda`
- **本地工作目录**：`<workspace>/rf-pilot-easyeda`
- **目标赛事**：嘉立创EDA「AI驱动硬件开发—工具生态热身赛」（截止 `2027-02-12`，冲击特等奖）
  - **已报名赛道**：**AI Agent 赛道**（核心对标选题：**《AI 辅助工程改版》**，同时深耕射频/高速物理、电源防呆与嵌入式协同）
  - **官方必填话题**：`#嘉立创EDA AI生态热身赛`
- **本地运行环境铁律**：
  - Python 虚拟环境：`.venv\Scripts\python.exe`（执行 CLI 或 `pytest` 时设 `$env:PYTHONPATH="src"`）
  - 桌面端实机引擎：本机已安装 **嘉立创EDA 专业版 `lceda-pro`（v4.1.128+）**，`LcedaCli` 会通过注册表/PATH 自动发现，严禁写死个人路径。
  - **安全红线**：未经确认（`confirmed=True`）严禁修改工程；对用户当前打开的嘉立创 GUI 窗口做测试时必须保持只读或先导出 `.epru` 备份；严禁伪造任何未实跑的大模型跑分或夸大物理能力边界。

---

## 二、当前已完成的核心架构与功能（42 个 MCP/Agent/CLI 100% 对称工具 + 8 个中小模型紧凑门面；165+ 项确定性工程规则；全仓 `pyflakes = 0`）

> **Wave-4.5（`wip/v45-full-upgrade`，全仓 893 项回归全覆盖通过 / Phase A & Phase B 双独立 `Gemini Neon XHigh` 红军 `VERDICT: APPROVED (P0=0, P1=0)`）**：
> - **Phase A（Commit `6617c6c`）**：电力电子/隔离审板硬化（`power_isolation_audit.py`：隔离地 `GND`/`PGND` 白名单、二极管 `SMA DO-214AC` 排除射频、同母线电容耐压断崖、功率 MOSFET/IGBT 热评估、同导线多标签 `SCH_MULTI_LABEL_SAME_WIRE`）、4 大高频外科手术执行器（`pin_rewire_surgery.py` 授权换网重连、`neg_rail_protection.py` 负轨防反接、`mounting_hole_fixer.py` 破孔修复/NPTH、0 地孔全局缝合网格）、`reshape_recommendations.py` 自动推荐整合，以及 `audit_board` 默认留档未过滤底稿并直接交付三栏正式报告。
> - **Phase B（12 个 `<=900` 行短模块 + 薄接线）**：① 纯 Python CAM RS-274X（含 `%AM` 宏求值与双 `.DRL` 去重）实铜细颈/阻焊撞丝印/底层翻面装配图审计（`cam_gerber_parser.py` / `cam_gerber_audit.py`）；② 原生 V3 `ARC` 切线圆弧与连续圆弧波浪等长（`router_arc_geom.py` / `router_arc_tune.py`）+ 4 项 PCB 工艺美学规则（`layout_quality_geom.py` / `layout_quality_rules.py`，H610 `0.889s < 1.0s`）；③ 布线前 BGA 通道/内层残铜预算与贴盘合法换层门禁（`channel_budget.py` / `channel_fanout_gate.py`）；④ 双轨声明式局部布线草图与实机画布事务盾（`declarative_sketch.py` / `live_tx_guard.py`）；⑤ 中文功能框原理图引脚扇出生成器（`sch_fanout_symbols.py` / `sch_fanout_builder.py`，实机 `format=0 / ERC=0`）。

> **Wave-4.4（已合入 `main`，全仓 `712` 离线测试全绿 / `ProDoc_if_codex` `766.6 ms` / 代码与硬件红军双 `APPROVED`）**：
> - **Part 1 通用无硬编码自动改版引擎**：模块化中文原理图功能框 (`sch_functional_frames.py`)、IEEE 标准 PMOS/稳压管/`NetFlag` 符号图元 (`sch_symbol_art.py`)、图感知共线批量拆网 (`net_split_surgery.py`)、板边连接器保护智能扩板 (`board_expansion.py`)、跨端 BOM-SCH-PCB 同步 (`bom_reconcile.py`)、`45°` 无直角 A* 布线与 RF `LINE ↔ POLY` 50Ω 统一及 `0°` 绝对正向丝印全局防碰撞 (`rf_board_polish.py` / `router_silkscreen.py`)。
> - **Part 2 `v44-trust-hardening` 7 项信任升级**：4 级阻容感回退链与词边界 `DNP` 剔除 (`passive_value_parser.py`)、`.epro2` 全工具路径打通与 JLCPCB 官方 `2L/4L/6L+` Via-vs-PTH 工艺表 (`jlcpcb_capabilities.yaml/.py`)、全引脚双向 `SCH↔PCB` 同构一致性 (`sch_pcb_parity.py`)、`review_packet_vitals.py` (`board_physical_vitals` / `raw_anomaly_radar` / `board_engineering_profile`)，以及统一 `audit_board` + Markdown/深色 HTML 审计报告导出 (`audit_board.py` / `audit_report_export.py`，保持 `42/42 + 8/8` 工具数不变)。
> - **Part 3 视觉与 RF 硬件精修封版 (`d90cea5`)**：原生 EasyEDA V3 `value=""` 连通岛单标与 `y_down / y_up` 文本碰撞全对齐、放大图幅标题栏动态右对齐、紧凑无阶梯框排布、HITL 错位去耦电容迁位器 (`decap_relocator.py`)、共线 RF 缝合地孔围栏、端口丝印锚定，以及 `add_subcircuit` 非地网络已有焊盘质心锚定。

1. **全工程 V3 解析与无损图元补丁（`src/rf_pilot/eprj3/`）**
   - `parser.py`：解析 `.eprj3` / `.epcb2` / `.epru` / `.epro2`（自动加载 `*.elib2` 封装库与 `*.esch2` 原理图），支持直线/圆弧 `ARC`、`POURED`（`10 mil` 单位归一化）、`FILL` 散热铜、世界坐标焊盘展开、标准阻容感 MPN 解码、`DNP/NC` 识别；`SafeEpcb2Patcher` 支持单调递增 `ticket` 改线宽、切 45° 防撞倒角、打/删 `SUTURE`/`NORMAL` 过孔、写 `PROHIBIT` 禁布区、写 `LAYER_PHYS` 物理叠层、重塑裁切 `POUR` 铺铜、无损挪动/旋转已有器件（`move_component` 同步平移子 `ATTR` 丝印与世界坐标焊盘）、新增贴片阻容封装与 `PAD_NET`。
   - `sch_parser.py`：解析 `.esch2` / `SCH_PAGE`；`SafeEschPatcher` 支持原理图新增阻容元件、多分支 `WIRE`/`LINE`/`ATTR(NET)` 断线重连、引脚重映射与属性同步。
2. **TXLINE 级 6 拓扑电磁物理与分布 ABCD 匹配引擎（`src/rf_pilot/physics/` & `rlc_audit.py`）**
   - 微带线、带状线、CPW、CPWG、耦合微带差分、耦合带状线差分的色散阻抗与导体/介质损耗（dB/cm）正逆向求解；嘉立创 2/4/6/8 层及 Rogers 叠层库（缺 `LAYER_PHYS` 显式告警绝不盲猜）；串入微带线真实电长度相位的二端口复数 ABCD 矩阵 $Z_{\text{in}}$ 与 $S_{11}/S_{21}$ 核算。
3. **86 条确定性排雷与版面体检规则 + 单一共享约束中心（`src/rf_pilot/engine/` + `constraints.py` + `bus_timing.py` + `pmic_audit.py`）**
   - `constraints.py`（`BoardConstraintSet`）：将裁判与布线器统一至同一份约束源，自动发现全板差分对（`USB/DP/DM/CAN_H/L/RS485/MIPI/HDMI` 等）并反解叠层 `(W, S)`，按 `IPC-2152` 与目标主控峰值电流动态计算电源干路最小线宽与过孔数，汇总单端高速时钟、板框安全区、全层天线 `PROHIBIT` 与丝印禁压区；
   - 上电防呆与 `R/L/C` 耐压防爆（电源短路/断路、电容耐压过载、稳压 `FB/ADJ` 分压、漏标 `Value`、板框外悬空器件）；
   - **ESP32 + STM32 全家族主控引脚防呆**（ESP32-S3 Octal PSRAM `GPIO35~37` / `GPIO45` Strapping；STM32 `PA13/14 SWD` 占用、`BOOT0` 悬空、`PB3/4/PA15 JTAG` 陷阱、`PC13~15` `3mA` 弱驱动与晶振复用）；
   - 射频 10 项体检、无线模组板载天线全层铜皮入侵、**自动高速差分对巡检（`DIFF_PAIR_UNCOUPLED` / `DIFF_PAIR_LENGTH_SKEW` / `DIFF_PAIR_IMPEDANCE_MISMATCH`）**、**版面与丝印质检（`SILKSCREEN_OUT_OF_BOARD` / `SILKSCREEN_OVERLAP_PAD` / `POUR_COVERAGE_ANOMALY`）**、单端高速时钟紧邻参考面跨分割与换层回流孔/缝合电容、`AGND/DGND/PGND` 多域接地架构审计、IPC-2152 电源载流、DC-DC 热回路面积、TVS 先后顺序、板边屏蔽地孔。
4. **人机协同（HITL）整板重塑与三大改版场景（`reshape_planner.py`、`cost_down.py`、`power_upgrade.py`、`gpio_remap.py`）**
   - `plan_board_reshape` 只读输出四级重塑菜单（`P0_CRITICAL` / `P1_RECOMMENDED` / `P2_OPTIMIZE` / `MANUAL_REVIEW`）及交互式网页 `report_reshape_plan.html`；
   - `execute_board_reshape` 硬性校验 `confirmed is True`、`plan_hash`、`source_fingerprint` 与 `live_session_id`；
   - 支持 **全板扩展库转嘉立创 SMT 基础库降本**（豁免射频/C0G/≤1%/跨封装）、**供电升规**（补退耦/储能电容并通过 `plan_added_passive_auto_connections` 自动生成防撞短铜线 + `NORMAL` `GND` 过孔，实现原生 DRC **`Connection Error = 0` 零飞线**）、**空闲安全 GPIO 自动重映射**，同步输出 `.esch2` + `.epcb2` + `bom_jlcpcb_smt.csv` + `board_pins.h` + `ECO.md`。
5. **芯片数据手册（嘉立创系统库在线抓取原厂 PDF + 本地 PDF/MD）解析驱动的主控换型与二次迭代（`datasheet_ingest.py`、`mcu_swap.py`）**
   - `ingest_mcu_datasheet`：支持①直接报立创商城任意型号/`C` 编号（如 `STM32F407VET6`、`C28730`、`ESP32-C3`、`C5137636`）通过嘉立创官方 `eda.lib_Device.search` + `eda.lib_Symbol.getDocumentSource` + `eda.sys_ClientUrl.request` 自动提取全引脚表并下载缓存原厂官方 PDF 融合解析；②纯 Python 确定性提取本地 PDF（真实 `/Pages /Kids` 树形页码）/MD 数据手册引脚表、`FT` 5V 耐受、`VCAP` 内核电容、最快上升沿 $t_r$、最大插损预算（dB）（带页码出处）；
   - `evaluate_mcu_swap`：计算换芯后临界传输线长 $L_{\text{crit}} = (t_r \cdot v_p)/6$ 缩短导致的新晋高速敏感线、高频衰减（dB）、`5V` 非 FT 烧毁风险与 `VCAP` 需求；**同封装换芯**全自动闭环并触发第二轮 `post_swap_verification` 收敛复验；**跨异形封装换芯**自动输出一对一引脚迁移表与 `board_pins_draft.h` 并诚实归入 `MANUAL_REVIEW`。
6. **物理约束 PCB 器件挪位 + 自研 45° 多层 A\* Steiner 与耦合差分 45° 蛇形等长布线引擎（`layout_router.py`）**
   - `relocate_and_route_pcb`（MCP 工具 #21 / CLI `rf-pilot layout-route`）：**不调用嘉立创自带 Beta 自动布线**，自研向量化 8 方向（45°）多层 A\* Steiner 路由器 + **耦合差分对与 45° 蛇形等长绕线引擎（`route_diff_pair_coupled` + `tune_diff_pair_length_serpentine`）**；按真实叠层反解 90Ω/100Ω 耦合线宽线距并行走线（支持 Type-C 翻转焊盘防撞桥接），并对较短线防撞自动绕 45° 倒角蛇形等长波（Skew 压至 `≤ 0.01 mil`）；同时支持指定坐标或按引脚贴近自动布局、板框/禁布区/锁定件保护与小阻容邻居推挤、封装多层定位槽孔（`layerId=12` NPTH/Slot Region）展开与避让、通孔防重叠钻孔保护、参考地跨分割自动绕行（`100%` 完整地覆盖）、3W 串扰排斥、自动 `L1↔L2` `NORMAL` 过孔换层 + 高速伴随回流地孔、Rip-up & Reroute 拆线重布、拥塞小阻容自愈推挤、共享地线拆除后的孤立 `GND` 焊盘全板检测与接地闭环、前后对比 `report_layout_route.html`、`confirmed=True` 安全门禁、`--live` 实机画布移位/画线同步及 `lceda-pro` 原生 `DRC = 0` 验签。
7. **跨架构/跨封装主控升级整板重绘 + 全分支 3 阶段自检返工闭环（`cross_pkg_upgrade.py`）**
   - `upgrade_mcu_cross_package`（MCP 工具 #22 / CLI `rf-pilot upgrade-mcu`）：由 `BoardConstraintSet` 统一驱动并内置 **完整 3 阶段交卷前自检返工闭环（`self_heal_rounds`：阶段 1 摆件/禁布区/退耦电容自动拉近门禁 → 阶段 2 差分物理门禁含 `≤ 54 mil` 伴随回流地孔与 45° 蛇形 → `auto_place_clean_silkscreen` 在线避让 → 阶段 3 重铺铜 81 项体检 + `POUR_COVERAGE_ANOMALY` 铺铜扩边 + `BOARD_EDGE_RADIATION` 板边屏蔽地孔 + `POWER_TRUNK_TOO_NARROW` IPC-2152 加粗 + 原生 `DRC > 0` 冲突走线 7.5mil 拆线重布）**；已在真实 `STM32最小系统板子` 及开源 `Case 5` 两块不同源板上实测收敛：29 颗器件重绘原理图（`ERC=0`）、`importChanges` 导入 4 层圆角板框（`45.7×66.0 mm`、四层满铺铜仅挖中置天线窗 + 边角防孤岛 `SUTURE` 过孔）、自动发现双路 USB 90Ω 耦合 45° 蛇形等长（偏斜 `0.01 / 0.00 mil`，`MISSING_RETURN_VIA = 0`，`USB_D` 评分 `98/100`、`USB_P/N` 评分 `59→79/100`）、丝印 0 压盘 0 出框、**`40/40 (100.0%)` 全板布通**、`format=0`、四层重铺铜原生 **`DRC = 0`**、81 项体检 **`0 CRITICAL / 0 WARNING`**。
8. **通用双向单片 `LDO ↔ Buck/Boost DCDC` 电源拓扑顾问与子电路替换（`power_topology.py`，MCP #23/#24，CLI `rf-pilot power-swap`）**
   - 零硬编码引脚语义抽象（`VIN/GND/VOUT/SW/FB/BST/EN/SS/COMP/NC`）+ 已验证立创目录/在线系统库与官方 PDF 解析；自动检测板载稳压器与输入/输出压差，计算热损耗与结温升并推荐 2~3 颗最优立创基础库/高频候选，自动求解精确 E24 反馈分压电阻（误差 `< 2.5%`）与屏蔽功率电感；严守未知 `Vref` 绝不瞎猜（`NEEDS_VREF_CONFIRMATION`）及多相/PMIC/强电隔离 `MANUAL_REVIEW_REQUIRED` 边界；`confirmed=True` 后按实际引脚坐标生成紧凑低热回路电源岛（`LDO → 同步/非同步 Buck/Boost`，非同步如 `MP1584EN` 自动补 `SS34` 肖特基二极管，`SW` 单层 L1 0 过孔且 `check_dcdc_sw_and_hot_loop == 0`），并支持反向 `DCDC → 低噪 LDO` 拆电感/分压简化，原理图+PCB+BOM 三端同步且实机双向往返 `format validate = 0`、`DRC clearance = 0`。
9. **通用声明式任意外设子电路合成（`add_subcircuit`）、内联 ESD/TVS 防护与授权快修（`interface_expansion.py`，MCP #25/#26，CLI `rf-pilot expand-interface`）**
   - **彻底零外设硬编码** + 严格 HITL 门禁（`confirmed=True`）：支持① **通用 `add_subcircuit`**（AI 大脑查立创料号并组合任意声明式网表 JSON——如 `0.96寸 I2C OLED + 2×4.7kΩ + 100nF`、`LED + 1kΩ`、按键、蜂鸣器三极管驱动、传感器、SD 卡槽、`CAN`/`RS485` 等；两级安全主控 GPIO 分配：空闲脚 → 开发板排针安全分接，绝不误占 Flash/PSRAM/Strapping/SWD/USB；Phase A 整簇 → Phase B 密集板缝隙灵活摆件；SCH+PCB+BOM+`board_pins.h` 三端合成 + 45° 多层 A\* 与自动发现耦合差分对布线；已在真实 4 层高密 `STM32_to_ESP32-S3-WROOM-1-N16R8.eprj3` 上单次实测同时挂入 OLED + LED：分配 `IO1/IO2/IO4`、100% 布通、81 项体检 `0 CRITICAL / 0 WARNING`、`format=0`、原生 DRC `clearance=0` & `Connection Error=0`）、② `insert_esd_tvs`（严格连接器→TVS→芯片零 T-Stub，`check_esd_tvs_routing_order == 0`）、③ 授权快修 `swap_net_pair` 与 `ferrite_bead_to_0ohm`（分地磁珠改 `0R` 基础库桥接消除 `GROUND_SPLIT_FERRITE_BEAD_TRAP`）。
10. **2 层板一键升 4 层板重构引擎（`layer_upgrade.py`，MCP #27/#28）与全局统一 81 项 + 原生 DRC 自愈质量门（`self_heal.py`）**
   - `layer_upgrade.py`：严格 HITL 门禁与 `ALREADY_MULTILAYER` 保护；自动为 2 层板添加原生 V3 `L15 Inner1_GND` + `L17 Inner2_PWR` 内电层与 `JLC04161H-3313` `LAYER_PHYS` 叠层、全板内层铺铜（自动裁切 `PROHIBIT` 天线净空）、SMD `GND` 焊盘防撞打地孔、零孤立清理外层冗余地线、调细 50Ω/差分线宽、补打板边 `SUTURE` 屏蔽地孔。
   - **全局统一出厂自愈质量门（`src/rf_pilot/engine/self_heal.py`）**：已接入**全部 5 个修改 PCB 的引擎**（`interface_expansion` / `power_topology` / `layer_upgrade` / `layout_router` / `cross_pkg_upgrade`），交卷前自动执行离线优先极速自愈（81 项体检 + 差分物理 + Shapely 净距：丝印自动避让、板边屏蔽地孔、细电源干路 IPC-2152 加粗、差分回流地孔与 45° 蛇形、DRC 间距冲突拆线重布）再跑官方 `lceda-pro` 重铺铜 + 原生 DRC 终审，透明输出 `self_heal_rounds` 与诚实 `remaining_findings`。
11. **31 个标准 MCP 工具 + 6~8 层 Linux SoC 核心锁区体检/外科手术引擎 + 5 个开源复现案例 + 实机 `ERC=0 & DRC=0` 闭环**
   - `bus_timing.py`（规则 #82~#84：`BUS_GROUP_TIMING_SKEW` / `STRIPLINE_DUAL_REF_PLANE_SPLIT` / `HS_VIA_STUB_RESONANCE`）与 `pmic_audit.py`（规则 #85~#86：`PMIC_POWER_VIA_ARRAY_UNDERSIZED` / `BGA_BACKSIDE_DECOUPLING_SPARSE` + `detect_locked_core_zones`）；
   - `audit_highspeed_bus_and_pmic`（#30 / `rf-pilot audit-bus-pmic`）与 `tune_bus_group_delay`（#31 / `rf-pilot tune-bus`），配合 `layout_router.py` 的 Shapely `STRtree` 空间索引、任意 N 层自动信号层探测、`roi_bbox` 与 `auto_lock_core_zones` 硬锁定；
   - `export_manufacturing_pack`（#29 / `rf-pilot export-mfg`，`manufacturing.py`）：带门禁的嘉立创生产包导出；原生 DRC 没跑成时会拦截，不再当作通过；
   - `ir_drop.py`：第 80 项体检 `POWER_IR_DROP_EXCESSIVE`；`preflight.py::_check_component_body_overlap`：第 81 项体检 `COMPONENT_BODY_OVERLAP`；`subcircuit_report.py`：接口扩展与电源替换的改版前后双栏 SVG 报告；
   - `cases/` 内置 5 个完整案例：`esp32_2g4_4layer`、`lora_subg_split_gnd`、`usb_hs_diff_4layer`、`crowded_rf_self_heal_4layer`（7628 钳位 -> 自主切 3313 叠层多轮自纠）、**`full_board_reshape_4layer`（含完整 `.esch2` 原理图 + `.epcb2` 4层板的多域三端重塑、双向电源替换、CAN 接口扩展与 2L→4L 升级复现样板）**，外加 `cases/datasheets/` 数据手册样本。

---

## 三、新 AI 接手后的标准验证命令

```powershell
# 1. 跑全套 418 项自动化与实机测试（主力机 lceda-pro 实机 418 passed, 0 skipped, 0 failed）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest -q

# 1b. 一键生成零构建 8 标签页离线交互式 HTML5+SVG+JS 评委展示页（不改动 cases/）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli showcase --out output/showcase

# 2. 一键跑嘉立创客户端三步实机闭环核验（只读巡检 + Case 5 零飞线全绿 + 同封装换芯二次收敛）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe scripts\verify_live_reshape.py --out output/live_reshape_verification

# 3. 查看 12 家大模型跑分排行榜就绪状态 / 批量跑分
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli bench --status
```

---

## 四、2026-12-24 收尾记录（换机完成，`lceda-pro 4.1.140`）

- **2026-12-25 6~8 层 Linux SoC（立创·泰山派 RK3566）专项升级实测**：
  - 确定性体检规则升至 **86 条**（+5：`BUS_GROUP_TIMING_SKEW` / `STRIPLINE_DUAL_REF_PLANE_SPLIT` / `HS_VIA_STUB_RESONANCE` / `PMIC_POWER_VIA_ARRAY_UNDERSIZED` / `BGA_BACKSIDE_DECOUPLING_SPARSE`），MCP/Agent/CLI 升至 **31 个工具**（+#30 `audit_highspeed_bus_and_pmic`、+#31 `tune_bus_group_delay`）。
  - 在隔离副本 `output/rk3566_surgical_demo/`（原 `output/taishanpi_rk3566/PCB_RK3566.epcb2` SHA-256 零修改）完成 8 层实机审计与核心锁区外科手术：0.57s 识别 16 组高速总线 / 31 处双参考面跨分割 / 4 处 USB3 Via Stub 谐振 / 23 条 RK809-5 多级电源树 / 5 大硬锁定核心区（4,771 根线 + 721 颗孔 100% 哈希零改动），完成 `C258` 10V→25V 修复、2 颗 0402 100nF 异网换层缝合电容补齐、`RGMII_PHY_RX` 皮秒偏斜 `35.32→24.52 ps (PASS, -30.6%)` 与 `EMMC_BUS` `135.01→121.84 ps`，`lceda-pro format validate` 新增 0 错（`8→8`），Shapely 8 层 0 碰撞；另在 `cases/usb_hs_diff_4layer` 实机验证 `tune_bus_group_delay` `format=0` + 原生 `DRC total=0 / clearance=0`。
  - **全仓 `pytest`（231 项）**：230 通过、1 跳过（需打开客户端窗口）、0 失败（含 2 项无头 `lceda-pro` 瞬时加载超时单跑复测通过）。
- **2026-12-24 实机结果**：在备份 `STM32_to_ESP32-S3-WROOM-1-N16R8.eprj3` 上同时加 OLED（`C42391438`）与蓝光 LED（`C72041`），`real_lcsc_sync=True`、`format=0`、`ERC=0`、原生 `DRC total=0`；随后真实导出 Gerber ZIP（17 个文件）与 STEP。
- **全仓 `pytest`（含实机，约 14～17 分钟）**：219 项中 218 通过、1 跳过（需打开客户端窗口）、0 失败（2026-12-25 单独运行）。实机测试期间不要并行其他重任务：曾因同时跑别的测试导致跨封装实机项超时失败，单独重跑即通过。
- **~~`LEADERBOARD.md` 未刷新~~（已于第十节实机刷新）**：旧 `47a0a60` 成绩已由 Google Antigravity MCP 宿主在最终代码提交 `707740b` 上实机重跑 Cases 1–3 并完成归档。
- **修掉的真实缺陷**：
  1. 摆件只避焊盘、不避器件本体，曾把 LED 放到 ESP32 模组底下而 DRC 仍为 0。现在用封装 48 层外形（`footprint_shape_bboxes` / `component_body_box`）避障，电源岛选址同步处理；
  2. 生产包门禁在 DRC 没跑成时照样放行，已改为拦截；
  3. `4.1.140` 写出的页面 `TEXT` 缺必填 `strikeout`，`sanitize_v3_schema_files` 已补齐（含文件末行无结尾 `|` 的情况）；
  4. 真实板 STEP 超过 `invoke` 的 8 MiB 上限，改为 gzip 传输；
  5. 测试里的 `C124377` 实为 1×40P 排针，改为真正的 1×4P `C42391438`。
  6. 工程保存时若铺铜未填充，旧版导出的 Gerber **没有地平面**（`Case 5` 即如此，旧测试没检查）。现改为在临时副本中修补格式、重新铺铜后再导出，测试断言内层有填充铜且源工程逐字节不变；
  7. 生产包门禁新增拦截：`Connection Error > 0`、器件本体重叠（第 81 项）；
  8. 接口扩展改为全有或全无：任一动作放不下就返回 `NOT_APPLIED` 且不写工程（以前会把已导入的器件留在板框外，仍标 `APPLIED`）；
  9. `insert_esd_tvs` 选点避开器件本体与禁布区，先选好点再拆线，没有空位就拒绝。
- **可选本地实机样本**：全仓测试中部分增强样本位于未入库的 `output/` 隔离目录（或通过 `RF_PILOT_PRIVATE_LABS_DIR` 环境变量指定），缺失时自动跳过或不阻塞核心公共用例。
- **已知边界**：客户端冷启动数秒内元件库未就绪，`search_lcsc_devices` 会吞掉该错误并返回 0 条；第 81 项只判断带 48 层外形的封装，不判断高度；IR-Drop 的负载电流是按器件类型估算的，结论需人工核对。

---

## 六、Stage-2 全功能硬化与 `Gemini Neon (XHigh)` 红军两轮终审签收记录（2026-12-25 完成）

- **已全部落盘并通过 301 项测试（34 个 MCP / Agent Orchestrator 工具 100% Schema 对齐；87 条确定性体检规则）**：
  1. **数据手册驱动的零硬编码通用主控契约与三厂商跨封装重构（`src/rf_pilot/engine/mcu_contract.py` + `cross_pkg_upgrade.py`）**：
     - 彻底杜绝按芯片型号写 `if/elif` 特化模板，统一抽象 5 大硬件契约域（供电域、`VCAP`/`RBIAS` 专用外挂无源引脚、内置天线 vs 裸片外部晶振/Flash、Reset/Boot/Debug、IO 与差分/总线复用矩阵）；
     - 支持**多单元符号（`.1`, `.2`, ...）零网络按未覆盖引脚自动展开并行放置**与 `_assert_imported_mcu_power_ground_nets` 强制电源/地连通校验，并在 `preflight.py` 新增第 87 条 `CRITICAL` 规则 `IC_MISSING_POWER_OR_GROUND_RAIL`（兼容双电源模拟运放 `+/-V` 与光电负载，14 块野板 0 误报）；
     - 双重反作弊验证 100% 通过：① 虚构未知芯片 `AETHER_RV32_X77` 零先验盲测；② **乐鑫 `ESP32-C3-WROOM-02D-N4`（`C2980301` 模组）、ST `STM32F405RGT6`（`C15742` LQFP-64 `U1.1+U1.2` 双单元 + 双 `VCAP` + `8MHz` 晶振）、沁恒 `CH32V203G6U6`（`C5142280` 0.4mm QFN-28 RISC-V）**三厂商实机闭环均达成 `format=0`、原生 `ERC=0`、4 层重铺铜原生 `DRC=0`、`100%` 布通、87 项体检 `0 CRITICAL / 0 WARNING`、原理图与 PCB 视觉美学缺陷 `= 0`；同时在预览与 `ECO.md` 第四节诚实披露 `dropped_unmodeled_peripherals`。
  2. **多模态“人眼看图审板”与 1 轮自动版面精修（`src/rf_pilot/engine/visual_review.py` + MCP `#32 visual_board_review` / CLI `rf-pilot visual-review`）**：
     - 支持 `.eprj3` 文件/目录自动定位、导出前强制切回顶层 `Layer 1`（告别底铜遮顶）、按需选择性刷新 `ATTR` 矢量路径（使 6 层 `ESP32-S31` 与 8 层 `RK3566` 均实现 `lceda_pro_native_headless` 原生 WebGL 高清出图）；新增 `PCB_SILKSCREEN_OVERLAP_VIA` 检测与严格“零过孔压盖退化”不变量，特写框自动对焦真实高密修复簇（`before_vs_after_closeup.png` + `report_visual_review.html`）。
  3. **V1 / V2 工程改版对比器（`src/rf_pilot/engine/project_diff.py` + MCP `#33 diff_project_versions` / CLI `rf-pilot diff`）**：
     - 输出 BOM 增删改与扩展库换料费变化、引脚迁移、走线/阻抗/皮秒时序变化、`REGION` 禁布区与铺铜轮廓变化、87 项风险收敛单（双栏 SVG `report_project_diff.html` + TrueType 防叠字胶囊与 `[AUTO-FIT]` 独立视口 `project_diff_visual.png`）。
  4. **嘉立创工作区拉取、中小模型自救提示与 14 块野生开源真板硬化（`src/rf_pilot/eda/workspace_pull.py` + `src/rf_pilot/agent/recovery_hints.py` + MCP `#34 pull_workspace_project` / CLI `rf-pilot pull-project` & `rf-pilot init`）**：
     - 14 块跨 2~6 层、0~1,066 器件真实野生板 100% 跑通；根治了 `parser.py` 就地重编号连接器 `PAD_NET` 优先级倒置（消灭 6 层 `ESP32-S31` `FPC1` 21 条假断路）、`geometry.py` 整条 `POURED` 10× 铜岛统一归一化（恢复 `RA6E2` 20/20 铜岛）、`self_heal.py` `dr.z_diff_ohm` 与事务式 DRC 拆线回滚、`gpio_remap.py` 欧氏距离就近引脚重映射（消灭 `AD9833` 75mm 跨板巨斜线）、以及 `STRtree` + O(1) 桶索引使 1,060 器件 `H610` 主板体检从 `60~100s` 降至 **`13.86s`**。
  5. **独立 `Gemini Neon (XHigh)` 首席红军两轮终审签收**：Round-1 开出 `RT-001`..`RT-010` 十张整改工单与 7 大维度下一代演进提案；研发团队逐条根因修复并重导 20+ 张高清真机 PNG 后，Round-2 独立复审 **10/10 工单全 PASS**，裁决 `APPROVED_WITH_MINOR_HOUSEKEEPING`，随后 `H1`~`H3` 收尾清理已全部清零。


## 五、后续待推进的高价值事项（供下一棒 AI 接力）

1. **点亮多厂商大模型兼容性排行榜（`benchmarks/LEADERBOARD.md`）**：当前代码底座已锁定（Google Antigravity MCP 宿主已于 `707740b` 完成真实实机刷新），配置 DeepSeek / 豆包（Volcengine Ark）/ 通义千问 / Kimi / GLM 的 `.env` API Key 或本地 Ollama 后，运行 `rf-pilot bench --vendors configured --out benchmarks`（或在 Trae / Claude Code / Cursor 宿主跑完后运行 `rf-pilot archive-host-bench`）将通过厂商数从 `1 / 12` 提升至 `4~6 / 12`。
2. **补充视觉截图与实机演示视频**：将 `report_reshape_plan.html`、改版前后 SVG 对比图及嘉立创客户端飞镜头高亮/实时重塑录屏放入文档与赛事提交页。
3. **实物 PCB 打样回板测试（2027-01）**：嘉立创打样改版前后对比板，补充上电与 VNA $S_{11}/S_{21}$ 实测数据。


## 七、Wave-1 结项验收记录（保原板外设孤岛增量换芯 + 开源规范蒸馏颜值重塑，`Gemini Neon (XHigh)` 3 轮红军终审 `VERDICT: APPROVED`）

- **Final Completed Checkpoint（已全部落盘、模块化重构并经 `Gemini Neon (XHigh)` 3 轮红军终审签收 `VERDICT: APPROVED`，全仓 321 项测试通过）**：
  - **6 大新增模块化核心文件（外设孤岛模块严格 `<= 1,500` 行）**：
    1. `src/rf_pilot/engine/island_partition.py`（`1,488` 行）：网表图分割 + 铜线图叶子剪枝，将定制工程切分为 `Surgery Island` 与 `Frozen Peripheral Islands`（`100%` 锁定外设器件坐标与内部铜线 `max Δxy=0.0 mil`），统一跨页多标签原理图网络别名，并在 L2 高速时钟下方保护内电层参考平面；
    2. `src/rf_pilot/engine/island_pinmux.py`（`1,486` 行）：硬件外设实例级连贯匈牙利引脚复用匹配（`USB`、`I2C1/2/3`、`SPI1/2/3`、`I2S2/3`、`UART`、`ADC`、`DAC`、`PWM`、`TIM`、Camera 总线）及 `engineer_requirements` 约束注入；
    3. `src/rf_pilot/engine/circuit_islands.py`（`1,489` 行）：保原板外设孤岛就地增量换芯执行器（`preserve_peripheral_islands="true"|"auto"`），与 `cross_pkg_upgrade.py`（`preserve_peripheral_islands="false"` 通用五域开发板重绘）无缝双模协同，全链路接入 `self_heal.py` 与 `visual_review.py::inspect_rendered_png_pixels`；
    4. `src/rf_pilot/engine/open_pattern_distill.py` + `src/rf_pilot/data/distilled_open_priors.json`：从 10 块真实开源/工程板（13 页 `.esch2`）确定性蒸馏原理图与 PCB 审美先验（直连率中位数 `96.15%`、阻容正交率 `99.81%`、退耦间距分位数 `72.2/102.5/157.0 mil`）及 `0..100` 量化评分器 `compute_board_aesthetic_score`；
    5. `src/rf_pilot/engine/sch_block_layout.py`：自适应双线工程图框 + 标题栏 + 功能分区虚线框 + 粗体标题 + `Power-up (+Y)/GND-down (-Y)` 直连走线与 16 种直连子电路拓扑；
    6. `src/rf_pilot/engine/pcb_gloss_river.py`：主控紧耦合无源宏单元排阵、共线扇出过孔排、等距 45° 半角斜接 `River-Routing` 平行线束及路由后 `Glossing` 理线器 `gloss_pcb_routes`。
  - **4 块实机基准验收签收指标（`Gemini Neon (XHigh)` 3 轮红军终审 `VERDICT: APPROVED`）**：
    - **`WIFI3`**（27→37 器件，`ESP32-S3 -> STM32F405RGT6 C15742`）：25/25 (`100%`) 外设与 152/152 (`100%`) 内部铜线锁定（`max Δxy=0.0 mil`），`38/38` (`100%`) 布通，`0` 飞线，`format=0`、原生 `ERC=0`、原生 `DRC=0`、87 项预检 `0 CRITICAL`，美学评分 **`75.5 → 88.7`**；
    - **`AD9833`**（DDS + 7 阶 Chebyshev 滤波器 + 4×SMA，`L2` 载板 → `STM32F405RGT6 C15742` + 2L→4L）：77/77 (`100%`) 外设与 336/336 (`100%`) 内部铜线锁定（`max Δxy=0.0 mil`），`33/33` (`100%`) 布通，`0` 飞线，`format=0`、原生 `ERC=0`、`drc_non_clearance=0`、`new_surgery_drc_clearance=0`、87 项预检 `0 CRITICAL`，美学评分 **`83.5`**；
    - **开发板美学升级 `STM32 -> STM32F405RGT6`**：`format=0`、`ERC=0`、`DRC=0`、`0 CRITICAL / 0 WARNING`、`pixel_findings=0`，美学评分 **`92.7`**；
    - **开发板美学升级 `STM32 -> ESP32-C3-WROOM-02D-N4`**：`format=0`、`ERC=0`、`DRC=0`、`0 CRITICAL / 0 WARNING`、`pixel_findings=0`，美学评分 **`88.7`**。
  - **Wave-2 演进路线（`Gemini Neon (XHigh)` 红军终审备注的 4 项非阻断优化方向）**：① 背面高密板晶振赋予最高优先级抢占 `OSC_IN/OSC_OUT` 紧邻法向槽位（进一步压短 `AD9833` 背面晶振线长）；② 底层镜像位号丝印文字包围盒对未接线 `NC` 焊盘微距外扩避让；③ 异网参考面换层自动就近补缝合退耦电容与外设岛缺失 I2C 上拉电阻一键联动注入；④ `visual_review.py` 多页原理图导出 PNG 文件名后缀与 `lceda-pro` 实际标签页序严格对齐。

---

## 八、Wave-2 收尾开发与双独立红军对抗验签记录（`wip/wave2-handoff`，纯 Python 离线开发完成）

- **交付状态**：全部 5 大 Wave-2 深度工程防线模块落地完毕，MCP / CLI / `agent/orchestrator.py` / `agent/recovery_hints.py` 扩展至 **38 个工具（100% Schema 对齐）**，Wave-2 离线阶段全仓 **334 项测试**实测 **`307 passed, 27 skipped, 0 failed`**（`cases/` 零修改；6 大 Wave-2 新模块 `pyflakes` `0` 警告、`0` 静默 `except Exception: pass`）。（后续 15 块野生板回归与 `lceda-pro` 实机终审已于第十节在主力机全部签收通过。）
- **Wave-2 五大核心模块与新增工具（#35–#38）**：
  1. `src/rf_pilot/engine/supply_chain_alt.py` + MCP `#35 find_alternative_part`（CLI `rf-pilot find-alt`）：Class-II/III MLCC 直流偏压有效容值降额物理模型（`MLCC_DC_BIAS_DERATING_CRITICAL`）与已验证嘉立创基础库/精确脚位芯片替料检索；
  2. `src/rf_pilot/engine/pdn_impedance.py` + MCP `#38 analyze_pdn_impedance`（CLI `rf-pilot pdn-analyze`）：10 kHz–500 MHz 频域 PDN 目标阻抗求解、反谐振尖峰定位（`PDN_ANTI_RESONANCE_SPIKE` / `PDN_TARGET_IMPEDANCE_EXCEEDED`）、真实嘉立创基础库退耦方案合成及纯 Python SVG/PNG 渲染（`render_pdn_png`）；
  3. `src/rf_pilot/engine/thermal_mcad.py` + MCP `#36 audit_thermal_and_mcad`（CLI `rf-pilot thermal-mcad`）：稳态热阻结温 `T_J` 估算（`THERMAL_RUNAWAY_RISK`）、连接器/安装孔机械锚点锁定（`MECHANICAL_ANCHOR_SHIFTED` 接入 `layout_router.py`/`circuit_islands.py`）、外壳限高（`MCAD_Z_HEIGHT_EXCEEDED`）与 3D 外设/OLED 插接悬挑立体碰撞避让（接入 `interface_expansion.py`）及纯 Python SVG/PNG 渲染（`render_thermal_mcad_png`）；
  4. `src/rf_pilot/engine/sch_semantic_graph.py` + `sch_semantic_audit.py`：跨多页 `.esch2` 电气图谱 + 4 大电路语义规则（`CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT` / `I2C_SLAVE_ADDRESS_COLLISION` / `PMIC_POWER_SEQUENCING_VIOLATION` / `ANALOG_ADC_FRONTEND_LOGIC_ERROR`）接入 `preflight.py`；
  5. `src/rf_pilot/engine/fw_pinmux_sync.py` + MCP `#37 sync_firmware_pinmux`（CLI `rf-pilot sync-fw`）：完整支持 STM32CubeMX `.ioc`、Linux/Zephyr `.dts`/`.dtsi` 与 ESP-IDF/C `pins.h` 解析、STM32F1/F4/G4/H7 + ESP32/S3/C3 + RK3566 AF/DMA 冲突检测与二分图增广路径自动重分配、`board_pins.h` + 实测通过 `git apply --check` / `git apply` 的标准统一 diff 补丁 `pinmux_diff.patch` 生成，并将可选 `firmware_constraints_path` / `firmware_constraints` 接入 `gpio_remap.py` 与 `island_pinmux.py`。
- **双独立红军对抗审阅与当场修复闭环（18 项 P0 + 22 项 P1 全部根治并补 3 组高对抗回归测试）**：
  - **供应链/MLCC**：修复 `_VERIFIED_XREF_DB` 芯片脚位与立创料号幻觉（`SCT2432STER` 修正真实脚位归为 `NON_PIN_TO_PIN_REDESIGN` 防电源短路、替换错误封装的 `ETA1471`/`JW5068` 为已核验 `SY8088AAC`/`SY8113BADC`、拆分 3.3V/5V CAN 收发器与 `TJA1050T` Pin 8）；移除模糊家族别名误匹配；无 `board_vin_v` 时仍校验耐压区间重叠并加入 MCU ISA 兼容性校验；守护 `C0G/NP0`、`≤1%` 精密电阻、60V 高压轨降容不截断、TDK 公制 `C0603→0201` 映射、显式 `Y5V` `<1nF` 不豁免、以及缺失路径立即抛 `FileNotFoundError` 防扫盘。
  - **PDN 阻抗**：全面校准 `_LCSC_DECAP_CATALOG` 与基础库一致并补齐 50V 基础库（`C307331`/`C15849`/`C440198`）；修复 via-in-pad `dist=0.0` falsy 漏洞、4 层 PWR+GND 双过孔回路电感建模、`f_min > f_pdn_max` 空频段与 NaN 渲染崩溃、以及多轨覆写静默丢弃问题。
  - **热阻与 3D MCAD**：修复 `TPS5430DDAR` `Vref=1.221V`；提取统一 `_resolve_overhang_polygon_unified` 并修正竖排排针 0°/180°/90°/270° 局部坐标系朝向判定；移除静默截断 LDO 电流掩盖 `XC6206` 过流热失控的钳位并上游折算 PMIC 输入电流；排除非连接器器件（如 `DC1` Buck、`ANT_L1` 电感）误锁锚点与 `CONN_H4` 误判限高；`circuit_islands.py` 冻结校验纳入 `CRITICAL` 限高失败。
  - **跨页语义审计**：修复 Rule 4b 负压/运放越轨死代码（`LM358 +IN=-5V` 现必报 `CRITICAL`）；修复 Rule 3 经电源轨误桥接产生的 `PG→EN` 假死锁；Rule 1/4 改为按规范引脚名查数据手册解决 LQFP-48/64 错位；过滤 `3V3_I2C_SCL`/`VDD3V3_EN` 等带电压前缀信号网名；调整 `_EXTRA_DCDC_RE`/`_EXTRA_LDO_RE` 优先级并排除比较器 `TLV70x`；修复防反接 P-MOSFET（`G=GND`）误判、Rule 1 钳位二极管须带 `≥1kΩ` 串阻、Rule 2 `FAN53555`/`TCS4525` 地址分离与 `AT24C16C` 8 地址块碰撞、Rule 3b 低压 EN 过压、以及 Rule 4a ADC 正则边界与 E24 分压下调 `R_bot`。
  - **固件同步与重映射联动**：修复 STM32F4 二分图 DMA 增广路径未回写被顶替请求导致 `post_validation` 失败；隔离 LQFP-48 内置引脚表避免误拒 LQFP-64/100 引脚；按官方手册重校 STM32F1/F405/F411/G4/H7 AF 表；修复 `.ioc` 文件尾无换行拼接损坏、混合 LF/CRLF 与 UTF-8 BOM 补丁；修复 C 宏括号/强转、DTS 连字符属性、Rockchip `RK_FUNC_GPIO`、ESP32 GDMA TX/RX 隔离与 STM32H7 D3 `BDMA` 隔离；加固 `gpio_remap.py`（字典键归一化、斜杠多令牌 `MTDO/IO40`、Section 1 自动迁移锁死与 `esp32_s3` 映射）及 `island_pinmux.py`（DMA 惩罚 `420→150` 防硬件 SPI 降级软模拟、Phase 1b 继承锁定总线外设实例）。
  - **MCP / CLI / 自救提示**：补齐 `OSError`/`BadZipFile` 捕获、`cli.py sync-fw --migrations-json` 容错、清空剩余静默 `except Exception: pass` 并补齐 Wave-2 `recovery_hints.py` 恢复指引。

---

## 九、Wave-3 离线架构瘦身、工程闭环补齐与双线独立红军 `P0=0 / P1=0` 终审签收记录（`wip/wave3-done`）

- **交付状态**：基于 `checkpoint/wave2-done` (`6f25336`) 完成全部 Wave-3 & Wave-3.5 架构重构、高 ROI 工程闭环补齐、7 标签页 Showcase 2.0 升级与双线独立红军多轮对抗复审；离线无 `lceda-pro` 环境 **`330 passed, 27 skipped, 0 failed`**，主力机 `lceda-pro` 实机终审已达成全量 **`357 passed, 0 skipped, 0 failed`**（详见第十节；**全仓 `pyflakes src tests = 0`**、`0` 业务静默 `except: pass`、`0` `SyntaxWarning`）。
- **核心落地清单**：
  1. **4 个超胖老文件拆瘦为薄门面（100% 向后兼容与 monkeypatch 路径保留）**：
     - `src/rf_pilot/eda/lceda_cli.py`：`4,104 → 78` 行（拆出 `lceda_bridge` / `lceda_drc` / `lceda_lcsc` / `lceda_live_canvas` / `lceda_live_sch` / `lceda_live_sch_js`）
     - `src/rf_pilot/engine/layout_router.py`：`4,195 → 92` 行（拆出 `router_astar` / `router_diff_tune` / `router_silkscreen` / `router_orchestrator`）
     - `src/rf_pilot/eprj3/parser.py`：`3,221 → 72` 行（拆出 `pcb_reader` / `pcb_patcher` / `pcb_patcher_footprints`）
     - `src/rf_pilot/engine/cross_pkg_upgrade.py`：`3,168 → 64` 行（拆出 `upgrade_sch_builder` / `upgrade_pcb_helpers` / `upgrade_pcb_layout` / `upgrade_orchestrator`，消除 ~240 行重复自愈代码并统一委托 `self_heal.verify_and_self_heal_pcb`）
  2. **静默吞错清零与静态 AST 守护**：清剿 `src/rf_pilot/` 全部 `38` 处宽泛静默 `except: pass|continue`（`38 → 0`），新增 `tests/test_code_health_guards.py` 永久守护零静默吞错（含 `ast.Tuple`）、文件行数红线、零 `SyntaxWarning`、4 门面向后兼容、38/38 工具注册零漂移与 7 大器件表零冲突。
  3. **单一工具真值注册中心 & 38/38 CLI 对称**：新增 `src/rf_pilot/tool_registry.py`（708 行）统一生成 `mcp_server.py`（`2,242 → 1,447` 行）与 `agent/orchestrator.py`（`1,122 → 272` 行）全部 38 工具 Schema 与动态分发；补齐 5 个缺失 CLI 命令（`inspect` / `list-stackups` / `calc-impedance` / `diagnose-diff` / `validate-lceda`）与 `rf-pilot showcase`。
  4. **精简低 Token `SKILL.md` + `references/` + 团队规则本 `rfpilot.rules.yaml`**：根目录 `SKILL.md` 瘦身至 77 行（意图路由 + 核心流 + 铁律 + 按需索引 `references/tools_catalog.md` / `rules_and_physics.md` / `workflows.md`）；新增零依赖确定性 YAML 解析器与团队规则本 `src/rf_pilot/engine/team_rules.py` + `rfpilot.rules.example.yaml`（5 项团队规则注入 `preflight.py`、`BoardConstraintSet` 严格单向收紧及 `cost_down.py` 白/黑名单联动）。
  5. **高 ROI 闭环补齐（Phase 2）**：
     - 7 大嵌入式器件真值表联合核验 `src/rf_pilot/data/verified_parts.py`（根治 `C23182` `47Ω` vs `C23196` `51kΩ`、`C51118` `Extended Part`、`C14259` `MP1584EN` `1000kHz` + `SOIC-8-EP` 9 脚 `EP_GND` 跨表漂移）；
     - Wave-2 → `reshape_planner` 提案桥 `src/rf_pilot/engine/wave2_reshape_bridge.py`（MLCC 偏压/ADC E24 分压三端同步/热失控/PDN 退耦接入 HITL 提案与无料号改值安全门）；
     - 物理透明度分层 `model_transparency`（`pdn_impedance.py`、`thermal_mcad.py`、`ir_drop.py` 严格区分 `measured_geometry` 与 `assumed_parameters` + `override_hints`）；
     - 零构建 7 标签页离线交互式展示页 `src/rf_pilot/report/showcase_report.py` + `showcase_demos.py`（`rf-pilot showcase`，含板级铜皮 Before↔After SVG 对比器、悬停 PDN 曲线、热力/3D 锚点、HITL+V1/V2 Diff、跨页 4 语义+团队规则 YAML、STM32 固件 Pinmux/DMA `git apply` 彩色 Diff）及 `docs/assets/*.png` 视觉导览升级；
  6. **Wave-3.5 深度抛光（全仓 `pyflakes=0` + `reshape_planner` 二级拆分 + 固件重映射闭环 + 团队规则 P2 清零）**：
     - 根治 `src/rf_pilot/physics/stackups.py:334` 潜在 `undefined name 'Any'` 缺陷并清零全仓 `src/` + `tests/` 全部 `95` 条历史 `pyflakes` 警告，在 `tests/test_code_health_guards.py` 永久写入全仓 `pyflakes = 0` 守护；
     - 拆分 `src/rf_pilot/engine/reshape_planner.py`（`2,400 → 879` 行）+ `reshape_executor.py`（`1,682` 行，动态经 `reshape_planner` 保留全部 `monkeypatch` 钩子）并将 `verify_post_mcu_swap_convergence` 归位 `mcu_swap.py`；
     - 打通 `execute_board_reshape(..., firmware_path=...)` / MCP / `rf-pilot reshape-apply --firmware`：GPIO 重映射后自动非破坏式调用 `sync_firmware_pinmux` 输出 `git apply` 兼容 `pinmux_diff.patch` 与 `board_pins.h`；
     - 清零 `team_rules.py` / `preflight.py` 遗留 P2：`FILL` 铜皮（含 `fill.width > 0` 扩边、空白网名过滤与畸形几何容错）纳入异网间距审计、超 4000 图元密集层输出 `WARNING` 日志并附带结构化 `INFO` `min_space_mil_skipped_dense` 发现、`preflight.py` 串/并行双路径单次计算并复用 `ThermalAuditReport` 消除重复热阻求解。
- **主力机实机收尾状态**：原 4 项收尾清单已于下方第十节在主力机全部实机签收完成。

---

## 十、主力机实机终审签收记录（Wave-2 / Wave-3 / Wave-3.5 全量闭环，commit `707740b`）

- **全仓实机 `pytest` 与 `verify_live_reshape.py` 签收**：
  - 主力机 `lceda-pro` 实机全量测试通过：**`357 passed, 0 skipped, 0 failed`**（全部 27 项嘉立创EDA 实机测试 100% 激活并通过；无客户端离线环境 `330 passed, 27 skipped, 0 failed`）。
  - `scripts/verify_live_reshape.py` 100% PASS（`format=0`、`ERC=0`、`DRC=0`、`Connection Error=0`）。
  - `Gemini Neon (XHigh)` 首席红军对主力机实机加固与性能优化 Diff 二次复核签收：`P0=0, P1=0, P2=0`（`VERDICT: APPROVED`）。
- **15 块野生开源真板 Wave-2 / Wave-3 全量回归**：
  - 覆盖 72 页原理图 `x86_pc`、34 页 1,060 器件 `H610`（经 `pi_emc.py` + `sch_semantic_graph.py` 字节预筛与 `preflight.py` 4 线程 GIL 减争优化，全板预检耗时由 `28.34s` 降至 **`19.41s`**）与 8 层 497 器件 `RK3566`（耗时 **`2.88s`**）；
  - 实测 **15/15 零崩溃、0 误报 `CRITICAL`**，真实检出 **10 处 `MLCC_DC_BIAS_DERATING_CRITICAL`** 直流偏压降容隐患；`rfpilot.rules.example.yaml` 团队规则本回归验证通过。
- **7 标签页 Showcase 2.0 发行包验签**：`rf-pilot showcase --out output/showcase_release` 生成 7 标签页离线交互式展示页验签通过（`ok=true`）。
- **全局 Agent Skill 逐字节同步**：本机全局技能目录 `<user_home>\.gemini\config\skills\rf-pilot-easyeda\` 中的精简 `SKILL.md`（77 行）与 `references/` 已与仓库逐字节同步一致。
- **`benchmarks/LEADERBOARD.md` 真实实机刷新**：在最终代码提交 `707740b` 上通过 Google Antigravity MCP 宿主真实重跑 Cases 1–3 并完成归档刷新。

---

## 十一、Wave-4 开发进度断点记录（`wip/wave4-done`）

- **Phase 1 Checkpoint（5 条独立文件赛道并行完成，59 项新单测+健康守护全绿，`pyflakes=0`）**：
  - Track A (`pitfall_memory.py` 1,126L + `default_pitfalls.yaml` 326L + `default_profiles.yaml` 171L)：可进化踩坑记忆（YAML + BM25）、数据驱动无限自定义工程师画像（5 套模板 + 多继承）与 `PACKAGE_PINOUT_MISMATCH` 封装脚序核查（#14, #2）。
  - Track B (`analog_dfm_audit.py` 1,137L)：全板贴片电阻 50% 功率降额、模拟三大深审、射频级联功率预算与 DFM 手工焊/可测性三大审计（#3, #4, #5, #6）。
  - Track C (`lab_diagnostics.py` 1,138L + `circuit_sim.py` 1,097L)：全模型兼容实测波形归因（`.s1p/.s2p`、示波器 CSV、Pillow+NumPy 兜底像素分析）与纯 Python MNA Bode 图 + 可选 SPICE `.cir` 桥（#1, #13）。
  - Track D (`outline_geom.py` 574L + `dfm_thermal_fixer.py` 1,025L)：复杂异形板框几何引擎（圆/弧/L/U 缺口）、L1 模拟快捷补丁、L2 反焊盘挖空、L2 散热过孔阵列与 DFM 发散连接/极性丝印执行器（#8, #9, #10, #11, #12）。
  - Track E (`lcsc_pricing.py` 882L)：实时立创库存与阶梯价回填（活跃 `lceda-pro` + 短 TTL 缓存 + 诚实离线回退）（#7）。
- **Phase 2 Checkpoint（统一薄接线、42 工具三端对称、8 标签页 Showcase 与隔离实机 `format=0 / ERC=0 / DRC=0` 闭环）**：
  - `tool_registry.py` 扩展至 **42 工具**（+#39 `manage_pitfall_memory` / +#40 `diagnose_lab_symptom` / +#41 `simulate_circuit_bode` / +#42 `apply_dfm_and_thermal_fix`），MCP / ReAct Orchestrator / 42/42 CLI 零漂移，`recovery_hints.py` 补齐 Wave-4 自救指引。
  - `preflight.py` + `team_rules.py` 接入 `analog_dfm_audit`、`pitfall_memory`（含 `PACKAGE_PINOUT_MISMATCH`）与 `engineer_profile` / `fast_scan`；`outline_geom.py` 接入 `fixer.py`、`pcb_patcher.py`、`pcb_patcher_footprints.py`、`router_silkscreen.py`、`self_heal.py`；`wave2_reshape_bridge.py` + `reshape_planner.py` 接入 Wave-4 提案与 `lcsc_pricing.py` 库存/阶梯价；`interface_expansion.py` 接入 `virtual_gnd_dummy_load` 与 `power_input_protection` 声明式宏。
  - Showcase 升级至 **8 标签页**（`showcase_wave4.py` 渲染真实 MNA Bode 改前/改后、VNA `.s2p` 归因、BM25 踩坑记忆/多继承画像及 `Case 5 U2` 热过孔结温降幅）。
  - 隔离实机验签全绿：多阶有源滤波示例（MNA Bode 复算 + `.cir`）、射频前端示例（RF 反焊盘 + 极性丝印）、`Case 5`（散热过孔阵列 + `DIVERGENCE` 发散连接 + 极性丝印：`format=0`、`ERC=0`、`DRC=0`）、凹 L 型异形板框（精确内缩铺铜 + 沿轮廓 `SUTURE` 地孔：`format=0`、`DRC=0`）。
- **Phase 2b 野生开源板对抗压测与硬化 Checkpoint（15 块既有野板 + 5 块新拉取 GitHub `.epro2` 野生板全过）**：
  - 通过 OSHWHub 自主筛选低星专业版工程并配合 GitHub 公开 `.epro2` 拉取 5 块全新野生板（含 8 层凹异形可穿戴 `gh_loop0_wearable` `convexity=0.858`、`gh_feedback_sticky`、`gh_sensing_sticky`、`gh_tactile_mux_fpcb`、`gh_easyeda_viewer`）至隔离目录 `output/wave4_wild_boards/` 实跑全套 Wave-4 体检、异形轮廓、改版规划、DFM/热过孔执行与 `lceda-pro format validate`（全部 0 新增格式错、0 崩溃、0 误报 `CRITICAL`）。
  - 实测撞出并当场根治 4 项硬伤 + 沉淀离线回归单测 `tests/test_wave4_wild_hardening.py`：① `outline_geom.py` 增加板框多边形缓存键；② `preflight.py` 200+ 器件大板将 `analog_dfm_audit` + `pitfall_memory` 与 GEOS 线程池并行重叠，使 1,060 器件 `H610` 全板预检稳压至 **`18.71s`**（低于 Wave-3 的 `19.41s` 与 `25s` 红线）；③ `pitfall_memory.py` 豁免 `FUSB303BTMX` 等主动 USB-PD 控制器（消灭 `gh_esp32s31` 2 处假 `CRITICAL`，保留 `watch_board` 真短接 `CC1==CC2` 拦截）；④ `decap_solid_pour_tombstoning` 升级为焊盘-铜皮精确几何包含判定 + 批量聚合防刷屏。
- **Phase 3 独立 `Gemini Neon (XHigh)` 首席红军对抗终审 & 实机闭环签收（最终代码提交 `d7e3baa`，已合入 `main`）**：
  - **独立首席红军两轮对抗复审**：Round-1 查出 `P0=5, P1=7, P2=8`（含 `LM317` SOIC-8 与 `CH340E/X` 脚序表纠偏、热过孔多地网隔离防 `PGND↔GND` 短路、非显式电压双轨电阻降额防误报、运放 `VP/VN` 电源脚防覆写、`default_profiles.yaml` 补齐 Wave-4 分类、桥接与 Showcase 字段对齐、异形板框原地变异缓存键强化、PCB-only 电压跟随器披露、多 IC 干跑 `max` 结温、科学计数法 YAML 序列化与隐私路径脱敏）；逐条根治并沉淀回归测试后，Round-2 复审签发 **`VERDICT: APPROVED (P0=0, P1=0)`**，其余 3 项非阻断 P2 亦已顺手清零。
  - **20 块野生开源真板回归 + 实机闭环加固**：15 块既有野板 + 5 块新拉取 GitHub 野生板实跑 **20/20 零崩溃、0 误报 `CRITICAL`**（实测在 `local_watch_board` 上揪出并经立创系统库 `C968586` 核实 `CH340K` ESSOP-10 官方脚序 `7=VCC, 8=TXD, 9=RXD, 10=V3`；`H610` 1,060 器件全板预检优化至 **`18.66s`**，通过 O(1) `outline_geom` 缓存与 O(1) 前缀桶匹配）；同步根治畸形 `FILL` 容错、`sch_block_layout.py::orientTwoPin` 实测旋转角对齐、为 `mcu_contract.py` `AMS1117-3.3` 输出换装已验极性立创基础库钽电容 `C7171`（`TAJA106K016RNJ`, `10uF 16V 3Ω ESR`），并将板边极性丝印接入 `self_heal.py`。
  - **全仓单次实机 `pytest -q` 全绿**：**`418 passed, 0 skipped, 0 failed`**（全部 `lceda-pro` 实机测试 100% 激活通过，含四套跨封装 E2E 零告警签收）；`pyflakes src tests = 0`、`git diff --check = 0`、`cases/` 与 `pyproject.toml` 零改动。
  - **最终交付同步**：全局 Skill（83 行 `SKILL.md` + `references/`）与本机全局目录 SHA-256 逐字节一致；`rf-pilot showcase --out output/showcase_release`（8 标签页 `ok=true`）验签通过；在最终代码提交 `d7e3baa` 上通过 Google Antigravity MCP 宿主实机重跑 Cases 1–3 并刷新 `benchmarks/LEADERBOARD.md`。

---

## 十二、Wave-4.1 防误伤安全保险与中小模型低 Token 工具路由升级（`mutation_guard` + `compact_tools` + `tool_router`）

- **全板焊盘网络防误伤保险、签名级 Diff 与同封装几何预检（`src/rf_pilot/engine/mutation_guard.py`, 835L）**：
  - 零新增 MCP 工具，薄接入 `self_heal.py`、`reshape_executor.py`（`1697/1700` 行）与 `dfm_thermal_fixer.py`（`1134/1200` 行）；
  - 全板 `(DESIGNATOR, PIN) -> NET` O(N) 快照比对（`H610` 1,060 器件 / 6,529 焊盘仅 **38.2 ms**），未授权器件漂移或误删自动原子回滚并阻断实机写入；
  - ERC/DRC/体检签名级多重集差集，揪出总数下降（如 `2 → 1`）却藏有新错的 `masked_regression`；
  - 同封装 4 旋转角焊盘几何兼容预检，明确区分 `PAD_GEOMETRY_MISMATCH` 与 `PIN_ORDER_PERMUTATION`。
- **中小模型防选错工具双轨架构（0 功能缩水，100% 覆盖全部 42 工具与 HITL 门禁）**：
  - **8 工具正交门面模式（`src/rf_pilot/compact_tools.py`, 759L）**：支持 `RF_PILOT_TOOLSET=compact` 与 `rf-pilot mcp/agent/bench --toolset compact`；`42 → 8` 工具（`-81.0%`）、`316 → 27` 参数（`-91.5%`）、开场 Prompt+Schema 由 `39,355 → 6,666` 字符（**Token 估算 `13,552 → 2,165`，直降 `84.0%`**）。
  - **0ms 动态 BM25 渐进式工具路由（`src/rf_pilot/agent/tool_router.py`, 553L）**：支持 `rf-pilot agent/bench --toolset dynamic`；16+4 场景 **100% 命中**、平均耗时 **`0.083 ms`**、上下文均值压缩 **`79.7%`**，配合 `discover_tools` 按需动态解锁工具。
- **大赛演示与多厂商开箱就绪**：新增 3 分钟逐字分镜脚本 `docs/DEMO_VIDEO_3MIN.md`（179.8s 精确控时）与 12 厂商零密钥模板 `.env.example`（`.gitignore` 放行 `!.env.example`）。

---

## 十三、Wave-4.2 `Lab1` 真板实战硬化、嘉立创极速访问与第一性原理通用审板卷宗（`wip/lab1-hardening-v42`）

- **P0 嘉立创EDA 访问极速重构（`lceda_bridge.py`、`lceda_live_canvas.py`、`lceda_drc.py`、`workspace_pull.py`）**：
  - 进程级缓存 `detect_lceda_executable()`（消除反复扫 3 棵 Windows 注册表树）；15s 进程级会话缓存 + 显式 `session_id` 直连 `invoke`（跳过冗余 `session list` 子进程冷启动，仅会话失效时重查）；
  - 删除重复第一遍 `eda.pcb_Drc.check(true,false,false)`，仅跑单遍详细 DRC 并支持 `run_drc: bool = True` 参数；
  - 单次 `invoke` 内优先 `getProjectFileByProjectUuid(uuid)` 抓取含 `.esch2` 与内嵌器件库的完整 `.epro2` 归档，并**强制用内存 `livePcbSource` 覆盖归档包旧 PCB 块**（绝不覆盖未 `Ctrl+S` 保存的手改走线），保底 `fallbackPads` 读取真实焊盘形状/尺寸/孔径；`workspace_pull` 优先直拉当前打开工程并用 `Promise.all` + 内存 `zipfile` 直解；
  - 60s 进程级实时快照会话缓存（支持 `inspect_active_easyeda` -> `plan_board_reshape("live")` 跨缓存 0ms IPC 复用，写画布/改图操作 `try/finally` 自动失效，支持 `force_refresh=True`），全 live 工具返回 `timing_breakdown_ms`；校准 `highlight_in_easyeda` 10-mil 视口换算与无损定位 Toast 文案。
- **P0 工程底线硬伤与 `Lab1` 真 Bug 根治（`pyproject.toml`、`cost_down.py`、`lcsc_pricing.py`、`pdn_impedance.py`、`analyzer.py`、`rlc_audit.py`、`grounding_si.py`、`preflight.py`）**：
  - 补全 `pyproject.toml` 缺失依赖 `pillow`、`pypdf` 与 dev `pyflakes`；
  - 换料刚性三门控：拦截焊盘数 `!= 2` 的电位器/排阻（如 3 脚 `R2 JT3296X-1-502LF`）、电位器关键词与非标准贴片/空封装；全仓统一 `¥20/款` 扩展库换料费参考口径，按去重真实 `Extended Part` SKU 核算（缺失料号仅推荐补齐基础库，不虚算省钱，`cost_down.py` 与 `lcsc_pricing.py` 100% 一致）；
  - `pdn_impedance.py` 识别运放输出（`LM321/LM358/...`）与精密基准源（`LT1009/TL431/...`）驱动轨，豁免数字大容值低 ESR MLCC 补容并告警 `OPAMP_CAPACITIVE_LOAD_STABILITY_RISK`，按板载芯片动态设定模拟板评估带宽；
  - `analyzer.py` 将同网 `L12` 通孔 GND 焊盘纳入顶底层直通地通路（消灭 `inf mil`），`REF_GND_SPLIT` 通孔反焊盘豁免严卡 `<= pad_radius + 15 mil`（严守 `Case 2` 跨分割回归防线）；`rlc_audit.py` 补齐裸 MPN `FRC0603F3601TS` 4 位 EIA 码识别；
  - `preflight.py` 校准嘉立创默认矢量丝印字宽包围框（消灭 `Lab1` `U4/C7/C9` 压盘误报，保留 `U5` 出框检出）并接入 `native_drc` 交叉核验仲裁；`grounding_si.py` 新增 `DUPLICATE_OVERLAPPING_POUR`（同层叠罗汉铺铜/出框垃圾）与 `GND_PLANES_NO_STITCHING_VIAS`（双面大铜皮 0 地孔）。
- **核心架构升维 — 通用第一性原理审板卷宗（`src/rf_pilot/engine/review_packet.py`, `circuit_digest.py`, `SKILL.md`, `references/workflows.md`）**：
  - 0 新增 MCP 工具（严守 42/42 与 8/8 紧凑覆盖），`extract_circuit_digest(..., include_review_packet=True)` 与 `inspect_active_easyeda()` 直接吐出零坐标垃圾、自动控容 `<= 12 KB` 的 `review_packet`（有源引脚符号功能拓扑、修正驱动源的电源树与运放直挂容值/隔离电阻、无源电容空间距离与同值扎堆矩阵、踩坑记忆命中），配合双轨自由盲审 + 反幻觉交叉验真门禁。
- **P1 视觉与门面收口**：修复 `wave4_bode_demo.png` 深色主题与图例避让；`benchmark.py` 归档自动过滤 `pytest` 临时脏日志；主 `README.md` 瘦身至 25.5 KB 并拆出 `docs/CHANGELOG.md`，全篇口径统一。
- **独立红军两轮签收与全量实机闭环**：`Chief Red-Team Adversary v42` 两轮对抗复审（Round-1 揪出 6 P1 + 4 P2 并逐条根治 + 25 块野板复测，Round-2 签发 **`VERDICT: APPROVED (P0=0, P1=0)`**）；`Lab1` 实机冷抓完整归档+单遍 DRC+`review_packet` **`3.31s`**、紧接 `plan_board_reshape("live")` 命中跨缓存 **`265ms`**；全新干净 venv `pip install -e ".[dev]"` → `rf-pilot showcase` → 离线 `443 passed`；全仓实机 **`511 passed, 0 skipped, 0 failed`**、`pyflakes = 0`。

---

## 十四、Wave-4.3 5 块真实雷达板「Skill vs 裸 AI」双盲打磨与 `Gemini Carbon (High)` 红军终审（`wip/skill-vs-raw-ai-polishing`）

- **双盲对照评测与 13 项通用根因升级（`UPG-001`–`UPG-013` + 3 项 `P2` 抛光，0 单板硬编码）**：
  - 在 `Lab1`–`LAB5` 5 块真实板子（共 `53` 项由独立 `Gemini Carbon (High)` 物理核实的真实缺陷）上完成 Skill vs 裸旗舰 AI 双盲评测，逐条根治原理图顺时针旋转与多单元 `PIN.partId`、`SCH_ORPHAN_WIRE_GRAPHIC_LINE`、Bias-Tee 直流支路隔离与 `RF_BIAS_TEE_BYPASS_OR_SRF_RISK`/`RF_DECAP_EXCEEDS_SRF`/`RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE`、铜层 `POLY` RF 走线、物理空间 TAB/引脚脚序 (`package_pinout_geom.py`)、精确 `OVAL`/`ELLIPSE`/`RECT` + `FOOTPRINT CANVAS (originX, originY)` 原点扣除、12 项通用 CAD/DFM/模拟/接口规则 (`cad_dfm_rules.py`)、Uni-Royal `J/K/L/M` + `±` 容差剥离 + `C22977→C22984` 料号修复、`BOM_VALUE_MPN_MISMATCH`/`POTENTIOMETER_FLOATING_TERMINAL`/`REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD`、`cost_down` `0.2%` 精密 E96 保护、热阻过孔/宽铜条计入、虚地 PDN 豁免与 MMIC 偏置电阻降额；
  - 独立 `Gemini Carbon (High)` Round-2 红军终审签发 **`VERDICT: APPROVED (P0=0, P1=0)`**，并已顺手清零全部 3 项非阻断 `P2`：确定性规则代码达 **154 项**，**Track-1 仅确定性引擎召回 `51/53 (96.2%)`（`LAB2`–`LAB5` 全 `100%`）、Track 1+2 达 `52/53 (98.1%)`、`0 CRITICAL` 误报 / `0` 手册幻觉 / `0` 有害建议**（对比裸 AI `48/53 [90.6%]` 且伴随 `3 CRITICAL + 1 WARNING` 幻觉与 `4` 条有害建议）；
  - 25 块野板回归 0 崩溃 0 新增误报 `CRITICAL`（`H610` `18.16s <= 25s`）；全仓实机 **`575 passed, 0 skipped, 0 failed`**、`pyflakes = 0`、`42/42` + `8/8` 工具零漂移、`cases/` 零改动。
