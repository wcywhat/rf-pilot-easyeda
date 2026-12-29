# RF-Pilot for EasyEDA

**统一参赛话题：`#嘉立创EDA AI生态热身赛`**

> **嘉立创EDA「AI驱动硬件开发—工具生态热身赛」参赛作品（AI Agent 赛道 ·《AI 辅助工程改版》+《电源设计 AI 助手》双融合）**
>
> 面向 2/4/6/8 层与异形板框真实硬件工程的确定性工程 Copilot：**42 个确定性核心工具（MCP / ReAct Agent / CLI 100% 零漂移对称）+ 8 个中小模型紧凑门面工具（`RF_PILOT_TOOLSET=compact`，Token 直降 84%）+ 0ms BM25 动态路由（`--toolset dynamic`）**、**154 项确定性硬件工程规则**、**全板焊盘防误伤回滚 (`mutation_guard`)**、**通用语义/空间审板卷宗 (`review_packet`) 与第一性原理自由盲审**，以及 **嘉立创EDA (`lceda-pro v4.1.70+`) 原生 `ERC + 重铺铜 DRC` 实机闭环**。

---

## ⚡ 30 秒评委离线开箱体验（无需安装嘉立创EDA 客户端）

```powershell
# 1. 安装纯 Python 零编译依赖环境（Python 3.11+，Windows PowerShell 5.1）
python -m venv .venv
.\.venv\Scripts\pip.exe install -e ".[dev]"

# 2. 一键生成 8 标签页离线交互式 HTML5 + SVG + JS 评委展示页（自动实跑 Cases 1/2/3/5 + 跨页语义 + 固件补丁 + Wave-4 Bode/VNA/踩坑画像/热过孔，不改动 cases/）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli showcase --out output/showcase
# 浏览器打开 output/showcase/showcase_index.html 即可交互浏览 8 大面板：
#   Tab 1 全案 KPI 与架构 | Tab 2 RF & 差分板级铜皮 Before↔After SVG 对比器 | Tab 3 悬停 log-log PDN 曲线 |
#   Tab 4 热力图与 3D 机械锚点 | Tab 5 HITL 四级重塑提案 + V1/V2 Diff |
#   Tab 6 跨多页原理图语义 & rfpilot.rules.yaml 团队宪章 | Tab 7 STM32 固件 Pinmux/DMA 重排 & git apply 彩色 Diff |
#   Tab 8 实测 VNA/MNA Bode 曲线、BM25 踩坑记忆与自定义画像、热过孔阵降温对比

# 3. 运行全仓自动化测试、AST 代码健康守护与全仓 pyflakes=0 校验（无客户端时实机项自动 skip，离线测试 0 失败）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest -q

# 4. 中小模型（DeepSeek / 通义千问 / Kimi / GLM / Ollama 7B–32B）防选错工具紧凑模式与动态路由
Copy-Item .env.example .env   # 填入任意厂商 API Key（.env 已 gitignore 保护）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli mcp --toolset compact
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors configured --toolset dynamic --out benchmarks
```

> 🎬 **3 分钟演示视频分镜脚本**：[docs/DEMO_VIDEO_3MIN.md](docs/DEMO_VIDEO_3MIN.md) ｜ 💬 **工程师大白话提示词手册**：[docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md) ｜ 🏆 **多厂商排行榜**：[benchmarks/LEADERBOARD.md](benchmarks/LEADERBOARD.md) ｜ 📜 **完整演进与红军终审日志**：[docs/CHANGELOG.md](docs/CHANGELOG.md) ｜ 🤖 **Agent Skill 规范**：[SKILL.md](SKILL.md)

---

## 📊 真实引擎视觉成果一览（由 `cases/full_board_reshape_4layer` 纯 Python 离线实算生成）

| 10 kHz–500 MHz 频域 PDN 目标阻抗与反谐振优化 (`pdn-analyze`) | 稳态热阻结温 `T_J` 与 3D 机械锚点锁定 (`thermal-mcad`) |
| :---: | :---: |
| ![PDN Impedance Curve](docs/assets/pdn_impedance_case5.png) | ![Thermal & 3D MCAD Audit](docs/assets/thermal_mcad_case5.png) |
| *自动定位 `22.9 MHz` 处 `71 Ω` 并联反谐振尖峰，合成嘉立创基础库退耦方案压低 `-47.6 dB` 至 `296 mΩ ≤ 330 mΩ`* | *实测 `U2` 铜皮面积 `7 mm²` / `1` 热过孔，估算稳态结温 `121.1°C`（告警），同时锁死板边机械锚点 `ANT1` / `DC1`* |

<p align="center">
  <img src="docs/assets/project_diff_case5.png" alt="V1 vs V2 Engineering Revision Visual Diff" width="94%" />
  <br />
  <em>V1 → V2 工程改版可视化 Diff（<code>rf-pilot diff</code>）：直观对照加粗 <code>+12V</code> 干路、新增退耦电容 <code>C5/C6</code>、耐压升级 <code>C1</code>、新增全层 <code>PROHIBIT</code> 禁布区、预检收敛 <code>9 → 3</code>（<code>-6/+0</code>），以及 SMT 扩展库换料费变化 <code>-20 CNY</code>（按 <code>¥20/款</code> 去重 Extended Part 料号种类核算）</em>
</p>

---

## 🏗️ 系统架构与安全护栏

普通通用大模型直接改 PCB 往往面临三大痛点：**不懂电磁场/电路物理容易胡猜参数、不理解 `.eprj3`/`.epcb2`/`.esch2` 追加日志结构易造成短路或三端脱节、缺少确认门禁与防误伤机制易改坏原板**。

**RF-Pilot for EasyEDA** 采用 **「确定性物理/几何引擎 + 通用审板卷宗第一性原理盲审 + HITL 分级确认与全板焊盘防误伤回滚 + 嘉立创EDA 原生 ERC/DRC 闭环」** 架构：

```mermaid
flowchart LR
  subgraph L1["1. V3 解析、异形板框与安全补丁层"]
    P1["parser.py 薄门面 (72L)"] --> P2["pcb_reader / pcb_patcher / outline_geom"]
    P1 --> P3["sch_parser / sch_semantic_graph"]
  end
  subgraph L2["2. 154 项规则、物理仿真与通用审板卷宗"]
    E1["TXLINE 6拓扑阻抗 + 纯Python MNA Bode / SPICE桥"]
    E2["154 项确定性规则 (精确OVAL/开窗连锡 · 空间脚序 · Bias-Tee/SRF · 模拟/DFM · PDN · 热阻/MCAD · 跨页语义)"]
    E3["review_packet 通用审板卷宗 + rfpilot.rules.yaml + pitfall_memory (BM25/无限自定义画像)"]
  end
  subgraph L3["3. HITL 协同重塑、自研布线与防误伤回滚门"]
    R1["reshape_planner + reshape_executor + lcsc_pricing 库存阶梯价"]
    R2["layout_router (45° 多层 A* / 差分蛇形) + power_topology + interface_expansion + cross_pkg_upgrade"]
    R3["dfm_thermal_fixer (反焊盘/热过孔阵/DIVERGENCE) + self_heal + mutation_guard 全板焊盘回滚"]
  end
  subgraph L4["4. 零漂移接口与中小模型优化层"]
    I1["tool_registry.py 单一真值表 (42/42)"] --> I2["MCP (42) / ReAct Agent (42) / CLI (42)"]
    I1 --> I3["compact_tools (8 门面, -84% Token) + tool_router (0ms BM25)"]
    I4["lceda_cli 薄门面 (78L) → 嘉立创EDA 实机桥接 / ERC / 重铺铜 DRC"]
  end
  L1 --> L2 --> L3 --> L4
```

### 三重硬核安全底线
1. **HITL 分级确认门禁**：所有改板工具（`execute_board_reshape`、`relocate_and_route_pcb`、`upgrade_mcu_cross_package`、`execute_power_topology_swap`、`execute_interface_expansion`、`execute_2layer_to_4layer_upgrade`、`tune_bus_group_delay`、`visual_board_review`、`apply_dfm_and_thermal_fix`）严格校验 `confirmed=True`、`plan_hash` 与 `live_session_id`，未获确认零文件/画布写入；
2. **全板焊盘防误伤回滚 (`mutation_guard`)**：改前/改后 O(N) 比对全板 `(DESIGNATOR, PIN) -> NET` 快照（1,060 器件 / 6,529 焊盘的 `H610` 主板仅 **`38.2 ms`**），一旦发现未授权器件漂移或误删自动原子回滚；叠加 ERC/DRC 签名级多重集差集与同封装 4 旋转角焊盘几何预检，拦截“总数下降却藏新错”的假健康回归；
3. **原生实机与生产包门禁**：离线修改均通过统一 `self_heal.py` 自愈门；实机自动备份 `.epru` 并由 `lceda-pro` 执行 `format validate` + 原生原理图 `ERC` + 重铺铜原生 PCB `DRC`；生产包导出（`export_manufacturing_pack`）遇到 DRC 未通过、未连通网络或器件本体重叠自动拦截 `BLOCKED_BY_DRC`。

---

## 🧩 核心能力矩阵

| 能力域 | 核心模块与代表工具 | 解决的工程痛点 | 关键量化指标 / 工程底线 |
| :--- | :--- | :--- | :--- |
| **1. V3 底层解析与异形板框** | `parser.py` + `pcb_reader` / `pcb_patcher` / `sch_parser` / `outline_geom` | 解析 `.eprj3`/`.epcb2`/`.esch2`/`.elib2`/`.epru`/`.epro2` 追加日志、圆弧 `ARC`、`FILL` 铜皮、世界坐标焊盘与圆/L/U 凹异形轮廓 | `format validate` 0 新增报错；20 块野生开源真板（含 72 页 `x86_pc`、34 页 1,060 器件 `H610`、8 层凹异形穿戴板）零崩溃 |
| **2. 154 项规则与通用审板卷宗** | `preflight.py` + `cad_dfm_rules` / `package_pinout_geom` / `rlc_audit` / `pi_emc` / `bus_timing` / `pmic_audit` / `analog_dfm_audit` / `pitfall_memory` / `team_rules` / `review_packet` | 涵盖 TXLINE 6 拓扑阻抗、精确体育场 OVAL 铜皮/阻焊开窗 DRC、空间物理脚序、Bias-Tee/SRF、地平面叠罗汉/0地孔、50% 电阻降额、模拟/接口深审、跨页孤立导线残留、团队 `rfpilot.rules.yaml` 与通用审板卷宗盲审 | `H610` 1,060 器件全板扫描 **`18.16s`**、8 层 `RK3566` **`1.99s`**；5 块真实雷达板双盲评测召回 **`96.2%`（Track 1）/ `98.1%`（Track 1+2）** 且 **`0 CRITICAL` 误报** |
| **3. 频域 PDN · 热阻/3D MCAD · 供应链 · 固件同步** | `analyze_pdn_impedance` / `audit_thermal_and_mcad` / `find_alternative_part` / `sync_firmware_pinmux` | 10 kHz–500 MHz PDN 反谐振与基础库退耦、稳态 `T_J` 与 3D 悬挑/机械锚点锁死、MLCC 直流偏压与精确脚位替料、STM32 `.ioc`/`.dts`/`pins.h` AF 与 DMA 双向同步 | 全部直连 HITL 提案；`reshape-apply --firmware` 输出 `git apply` 实测通过补丁；SMT 扩展库换料费严格按去重 Extended Part 料号种类以 **`¥20/款`** 核算 |
| **4. HITL 协同重塑与自研 45° 多层 A\* 布线** | `plan/execute_board_reshape` / `relocate_and_route_pcb` / `upgrade_mcu_cross_package` / `power_topology` / `interface_expansion` / `layer_upgrade` | 基础库降本、供电升规（新补电容自动连线打孔 0 飞线）、GPIO 安全重映射、保原板外设孤岛跨封装换芯、双向 `LDO ↔ Buck/Boost`、任意声明式外设扩展、2L→4L 升层 | 自研 45° 多层 A\* + 90Ω/100Ω 耦合差分 45° 蛇形等长（Skew `≤ 0.01 mil`）；保孤岛换芯锁定外设 `max Δxy = 0.0 mil` |
| **5. 实测波形归因 · 离线 Bode · DFM/热执行** | `diagnose_lab_symptom` / `simulate_circuit_bode` / `apply_dfm_and_thermal_fix` / `manage_pitfall_memory` / `lcsc_pricing` | 喂入 VNA `.s1p/.s2p` / 示波器 CSV / 波形图自动归因、纯 Python MNA Bode（改前↔改后 + SPICE `.cir` 桥）、RF 反焊盘、散热过孔阵列、发散连接与极性丝印、实时立创库存阶梯价 | 无标尺截图诚实触发 `needs_scale_confirmation` 绝不编造；Case 5 `U2` 散热过孔实测降温 **`121.1 → 89.3°C (-31.8°C)`** |
| **6. 实机闭环 · 视觉审板 · 版本对比 · 生产包** | `inspect_active_easyeda` / `highlight_in_easyeda` / `pull_workspace_project` / `visual_board_review` / `diff_project_versions` / `export_manufacturing_pack` | 直连活跃嘉立创EDA 画布只读巡检/飞镜头高亮/云端拉取、原生 WebGL 高清视觉审板精修、V1↔V2 工程 Diff、DRC 门禁导出 Gerber/BOM/CPL/STEP | 改前自动备份 `.epru`；原生 `ERC=0` + 重铺铜 `DRC=0` 未跑通自动拦截 `BLOCKED_BY_DRC` |
| **7. 防误伤回滚与中小模型友好架构** | `mutation_guard` + `tool_registry` (42) + `compact_tools` (8) + `tool_router` (0ms BM25) + `recovery_hints` | 全板焊盘网络防误伤原子回滚、统一结构化 `error_code` + `recovery_hint` 自救提示、中小模型低上下文防选错工具 | `42/42` 零漂移；`compact` 8 门面 **Token `-84.0%`**；`dynamic` BM25 **`0.083 ms`** 100% 命中；全仓 `pyflakes = 0` |

---

## 🎯 量化验收基准总览

| 验收维度 | 测试工程 / 对象 | 核心量化实测结果 | 状态 |
| :--- | :--- | :--- | :---: |
| **Case 1：4 层 2.45GHz ESP32 射频板** | `cases/esp32_2g4_4layer` | `Z0: 69.16 → 50.00Ω`、90° 拐角 `2 → 0`、缝合孔覆盖 `11.8% → 100%`、写入天线 `PROHIBIT`、`format=0`、原生 `DRC=0`、评分 `41 → 100` | ✅ PASS |
| **Case 2：4 层 868MHz LoRa 跨分割板** | `cases/lora_subg_split_gnd` | 检出跨分割/缺叠层/3W 串扰/Stub/并联电感；Stub `1 → 0`、拐角 `3 → 0`、`Z0: 73.96 → 50.00Ω`、覆盖 `20% → 100%`、原生 `DRC=0`、评分 `14 → 90` | ✅ PASS |
| **Case 3：4 层 USB 2.0 90Ω 差分板** | `cases/usb_hs_diff_4layer` | `Zdiff: 151.90 → 89.99Ω`（误差 `< 0.1%`）、漏伴随回流地孔 `2 → 0`、`format=0`、原生 `DRC=0`、评分 `45 → 100` | ✅ PASS |
| **Case 4：高密拥挤通道多轮自纠** | `cases/crowded_rf_self_heal_4layer` | 首轮 7628 叠层被邻线钳位（`7.2 mil / ~67Ω`）→ Agent 自主查表切 `JLC04161H-3313` 重修收敛至 `50.0Ω`、拐角 `2 → 0`、原生 `DRC=0` | ✅ PASS |
| **Case 5：4 层全板多域协同重塑样板** | `cases/full_board_reshape_4layer` | 四域协同（RF + `+12V` 耐压/加粗 + `3V3` 自动补容直连打孔 + 基础库降本 `-¥20` + GPIO 迁移）：预检 **`9 → 3`**、`format=0`、原生 `ERC=0`、`DRC=0`、**`Connection Error=0`（0 飞线）**；热过孔 `U2` 结温 `121.1 → 89.3°C` | ✅ PASS |
| **跨封装主控升级（保孤岛 + 三厂商通用五域）** | `WIFI3` / `AD9833` / 虚构芯片 `AETHER_RV32_X77` / `ESP32-C3` / `STM32F405RGT6` / `CH32V203G6U6` | 保孤岛锁定外设 `100%`（`max Δxy = 0.0 mil`）；三厂商实机闭环均 `100%` 布通、`format=0`、原生 `ERC=0`、重铺铜原生 `DRC=0`、美学分 `83.5–92.7` | ✅ PASS |
| **双向电源 · 声明式外设 · 2L→4L · 生产包** | `Case 5` + 4 层高密 `ESP32-S3` 板 + 凹 L 异形板 | `LDO → TPS54302DDCR Buck → ME6211 LDO` 往返 `hot_loop=0`；单次同时扩展 OLED+LED `5/5` 布通；2L→4L & 凹 L 异形板 `format=0 / DRC=0`；生产包真实导出 Gerber ZIP + CPL + STEP | ✅ PASS |
| **8 层 Linux SoC 商业大板核心锁区外科手术** | 立创·泰山派 `RK3566`（8 层、497 器件，隔离副本零破坏） | `0.57s` 聚类 16 组总线 & 23 条 RK809-5 电源树；硬锁 5 大核心区（4,771 线 / 721 孔哈希零改动）调优 `RGMII_PHY_RX` `35.32 → 24.52 ps (-30.6%)`，`format` 新增 `0` 错 | ✅ PASS |
| **5 块真实 2.4GHz 雷达实板「Skill vs 裸 AI」双盲对照** | `Lab1`–`LAB5`（电源/滤波/MMIC/VCO/混频器，共 `53` 项真实缺陷，独立 `Gemini Carbon (High)` 仲裁） | **Skill 仅确定性 Track 1 `51/53 (96.2%)`、Track 1+2 `52/53 (98.1%)`，`0 CRITICAL` 误报 / `0` 手册幻觉 / `0` 有害建议**（对比裸旗舰 AI `48/53 [90.6%]` 但出现 `3 CRITICAL + 1 WARNING` 几何/手册幻觉及 `4` 条有害改板建议） | ✅ PASS |
| **25 块野生开源真板回归、Lab1 极速实机与全仓测试门禁** | 25 块跨 2–8 层真板（含 `H610` 1,060 器件 & `Lab1` 实机）+ 干净 venv + 全仓实机 `pytest` | 25/25 零崩溃、0 新增误报 `CRITICAL`（`H610` `18.16s`，`Lab1` 冷抓完整归档+单遍DRC+卷宗 `3.31s` / 缓存复用 `265ms`）；全仓实机 **`575 passed, 0 skipped, 0 failed`**、`pyflakes = 0`、`42/42` + `8/8` 零漂移 | ✅ PASS |
| **多厂商大模型同版本兼容性评测** | 同一 Git Commit + Cases 1–3 | Google Antigravity MCP 宿主已通过同版本全套 Cases 1–3 实机归档（详见 [benchmarks/LEADERBOARD.md](benchmarks/LEADERBOARD.md)）；其余厂商支持 `.env` 一键复现 | 🚧 持续扩展 |
| **物理仪器打样回板实测闭环** | 4 层 2.45GHz 对比打样板（VNA + SA） | 规划嘉立创打样改版前后对比板，补充 S11/S21 与频谱杂散实测 | 📋 计划中 |

---

## 🚀 核心复现与高频 CLI 命令速查

> Windows PowerShell 5.1 请先设置 `$env:PYTHONPATH="src"`，以下均使用 `.venv\Scripts\python.exe -m rf_pilot.cli`（安装后也可直接运行 `rf-pilot`）。

### 1. 一键全案验证与基准案例复现

```powershell
# 一键批量验证 Cases 1–3 射频与差分核心案例
.venv\Scripts\python.exe -m rf_pilot.cli verify-all --cases-dir cases --out output/verify_all

# Case 1 (2.45GHz ESP32) / Case 2 (868MHz LoRa 跨分割+Stub) / Case 3 (USB 90Ω 差分)
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/esp32_2g4_4layer --net RF_ANT --freq-ghz 2.45 --stackup JLC04161H-7628 --out output/case1_fixed --native-drc
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/lora_subg_split_gnd --net LORA_RF --freq-ghz 0.868 --stackup JLC04161H-7628 --out output/case2_fixed --native-drc
.venv\Scripts\python.exe -m rf_pilot.cli fix-diff cases/usb_hs_diff_4layer --pos USB_DP --neg USB_DM --zdiff 90 --stackup JLC04161H-7628 --out output/case3_fixed

# Case 4 高密通道多轮自纠对照（7628 被钳位 -> 切 3313 收敛至 50.0Ω）
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/crowded_rf_self_heal_4layer --net RF_ANT --freq-ghz 2.45 --stackup JLC04161H-3313 --out output/case4_healed --native-drc

# Case 5 全板多域 HITL 重塑闭环（先只读规划，再带 --confirm --erc-drc 确认执行）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan cases/full_board_reshape_4layer --out output/case5_plan
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply cases/full_board_reshape_4layer --plan output/case5_plan/reshape_plan.json --confirm --erc-drc --out output/case5_applied

# 实机三步闭环核验脚本（只读巡检 + Case 5 0 飞线全绿 + STM32 同封装换芯二次收敛）
.venv\Scripts\python.exe scripts\verify_live_reshape.py --out output/live_reshape_verification
```

### 2. 42/42 全对称高频工程命令

```powershell
# 154 项体检 / 电路摘要 / 匿名射频链追踪 / V1↔V2 Diff / 多模态视觉审板
.venv\Scripts\python.exe -m rf_pilot.cli preflight cases/full_board_reshape_4layer --out output/pf_case5
.venv\Scripts\python.exe -m rf_pilot.cli digest cases/esp32_2g4_4layer
.venv\Scripts\python.exe -m rf_pilot.cli trace-rf cases/esp32_2g4_4layer
.venv\Scripts\python.exe -m rf_pilot.cli diff cases/full_board_reshape_4layer output/case5_applied/patched_project --out output/case5_diff
.venv\Scripts\python.exe -m rf_pilot.cli visual-review cases/full_board_reshape_4layer --confirm --out output/visual_review

# PDN 频域分析 / 热阻与 3D MCAD / 供应链替料 / 硬件↔固件 Pinmux & DMA 补丁
.venv\Scripts\python.exe -m rf_pilot.cli pdn-analyze cases/full_board_reshape_4layer --out output/pdn_case5
.venv\Scripts\python.exe -m rf_pilot.cli thermal-mcad cases/full_board_reshape_4layer --out output/thermal_case5
.venv\Scripts\python.exe -m rf_pilot.cli find-alt AMS1117-3.3 --project cases/full_board_reshape_4layer
.venv\Scripts\python.exe -m rf_pilot.cli sync-fw path/to/project.ioc --migrations-json migrations.json --out output/fw_sync

# 实测波形归因 / 离线 MNA Bode 图 / 反焊盘·散热过孔·DFM 执行 / 踩坑记忆与自定义画像
.venv\Scripts\python.exe -m rf_pilot.cli diagnose-lab --project cases/esp32_2g4_4layer --touchstone demo.s2p --target-freq-ghz 2.45 --out output/lab_diag
.venv\Scripts\python.exe -m rf_pilot.cli sim-bode --project <含滤波工程> --out output/bode_demo
.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions thermal_vias,thermal_relief,polarity_silkscreen --targets U2 --confirm --out output/dfm_thermal
.venv\Scripts\python.exe -m rf_pilot.cli pitfalls search --query "LM321 虚地 交越死区"

# 器件挪位自研 A* 布线 / 双向电源替换 / 外设扩展 / 2L→4L 升层 / 8 层总线与 PMIC / 生产包导出
.venv\Scripts\python.exe -m rf_pilot.cli layout-route cases/full_board_reshape_4layer --move C2:560:290 --nets SPI_CS,+12V,3V3 --confirm --out output/layout_route
.venv\Scripts\python.exe -m rf_pilot.cli power-swap cases/full_board_reshape_4layer --load-ma 500 --target TPS54302DDCR --confirm --out output/power_swap
.venv\Scripts\python.exe -m rf_pilot.cli expand-interface cases/full_board_reshape_4layer --bus CAN --confirm --out output/can_expand
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-4layer <2层板路径> --stackup JLC04161H-3313 --confirm --out output/upgrade_4l
.venv\Scripts\python.exe -m rf_pilot.cli export-mfg cases/full_board_reshape_4layer --step --out output/mfg_pack

# 嘉立创EDA 客户端实时巡检 / 镜头高亮 / 云端拉取 / 立创搜料 / 数据手册抓取 / 多厂商评测 / 环境向导
.venv\Scripts\python.exe -m rf_pilot.cli inspect-live --out output/active_easyeda
.venv\Scripts\python.exe -m rf_pilot.cli highlight --designators U2,C1 --message "RF-Pilot 已定位风险区域"
.venv\Scripts\python.exe -m rf_pilot.cli pull-project --list
.venv\Scripts\python.exe -m rf_pilot.cli search-lcsc --value 10uF --package 0603 --min-voltage 25
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet STM32F407VET6
.venv\Scripts\python.exe -m rf_pilot.cli bench --status
.venv\Scripts\python.exe -m rf_pilot.cli init
```

> 完整 42 个 MCP 工具与 CLI 参数对照表见 [references/tools_catalog.md](references/tools_catalog.md)。

---

## 🤖 在 AI Agent 宿主中接入（MCP + Skill）

将以下配置写入宿主（**Google Antigravity、Claude Code、Cursor、Trae、嘉立创官方 Agent**）的 `mcp_config.json`，并加载 [SKILL.md](SKILL.md)：

```json
{
  "mcpServers": {
    "rf-pilot-easyeda": {
      "command": "<你的仓库路径>/.venv/Scripts/python.exe",
      "args": ["-m", "rf_pilot.cli", "mcp"],
      "env": {
        "PYTHONPATH": "<你的仓库路径>/src",
        "RF_PILOT_TOOLSET": "full"
      }
    }
  }
}
```

- **大上下文旗舰模型**（Gemini / Claude / GPT）：使用 `"RF_PILOT_TOOLSET": "full"` 直接挂载全部 **42 个确定性工具**；
- **中小模型或低 Token 场景**（DeepSeek / 通义千问 / Kimi / GLM / 本地 Ollama）：切换 `"RF_PILOT_TOOLSET": "compact"`，自动暴露 **8 个正交门面工具（Token 直降 84%，100% 保留全部 42 项底层能力与 HITL 门禁）**；
- 接入后即可用自然语言直接发令（完整场景模板见 [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)）：
  > “用 `plan_board_reshape` 对当前打开的嘉立创EDA 工程做全板排雷体检并给出四级改版方案，等我确认后再联动执行并跑原生 ERC/DRC。”

---

## 📁 目录结构

```text
rf-pilot-easyeda/
├── benchmarks/                  # 多厂商大模型同版本评测排行榜 LEADERBOARD.md 与真实可复现日志
├── cases/                       # 5 个可复现基准测试工程 (.eprj3 / .epcb2) + datasheets/ 芯片手册样本
├── docs/
│   ├── assets/                  # 纯 Python 离线导出的 Case 5 PDN / 热力 3D MCAD / V1-V2 Diff 高清图
│   ├── CHANGELOG.md             # Wave-0 至 Wave-4.3 完整研发演进、双盲评测与红军终审日志
│   ├── DEMO_VIDEO_3MIN.md       # 3 分钟（180s）高燃实机演示视频分镜脚本与逐字稿
│   ├── ENGINEER_PROMPTS.md      # 工程师大白话提示词模板与能力边界对照表
│   ├── AI_HANDOFF.md            # AI 跨平台无缝交接档案
│   └── WAVE3_ITERATION_LOG.md   # Wave-3 多轮 6 维演进评估日志
├── references/                  # 渐进式低 Token 按需参考手册（tools_catalog / rules_and_physics / workflows）
├── scripts/                     # Case 5 生成器与嘉立创EDA 实机三步闭环核验脚本
├── src/rf_pilot/
│   ├── data/                    # verified_parts.py / default_pitfalls.yaml / default_profiles.yaml / distilled_open_priors.json
│   ├── eprj3/                   # parser.py 薄门面 → pcb_reader / pcb_patcher / sch_parser / sch_semantic_graph
│   ├── physics/                 # TXLINE 6 拓扑传输线阻抗与损耗求解器 + 嘉立创/Rogers 叠层库
│   ├── engine/                  # 154 项确定性规则、通用审板卷宗 review_packet、全板焊盘防误伤回滚 mutation_guard、Wave-2/4/4.3 引擎、HITL 重塑、自研 45° 多层 A* 布线、保孤岛/跨封装换芯与全局自愈门 self_heal
│   ├── eda/                     # lceda_cli.py 薄门面 → 嘉立创EDA 客户端桥接 / ERC / DRC / 立创商城 / 实时画布 / 云端拉取
│   ├── report/                  # 射频/差分/防呆/重塑 SVG 报告 + 8 标签页离线交互展示页 (showcase_*)
│   ├── agent/                   # 12 厂商 OpenAI-Compat 适配、ReAct Orchestrator、0ms BM25 路由 (tool_router)、recovery_hints 与 benchmark
│   ├── tool_registry.py         # 42 个核心工具单一真值注册中心（MCP / Agent / CLI 零漂移）
│   ├── compact_tools.py         # 中小模型 8 工具正交门面（Token -84%，100% 覆盖 42 能力）
│   ├── mcp_server.py            # 标准 MCP Server（支持 full / compact 模式与宿主调用留痕）
│   └── cli.py                   # rf-pilot 命令行入口（42/42 全对称子命令 + 8-Tab showcase / init / bench）
├── tests/                       # 全仓离线 + 实机自动化测试与 AST/pyflakes=0 代码健康守护
├── .env.example                 # 12 厂商零密钥环境变量配置模板
├── rfpilot.rules.example.yaml   # 项目/团队级硬件规范记忆模板（禁封/板厂红线/白黑名单/丝印/热上限/画像）
└── SKILL.md                     # 精简低 Token Agent Skill 操作手册（含意图路由与铁律）
```

---

## ⚠️ 现有限制（Known Limitations）

为方便评委与硬件工程师客观评估工程边界，当前版本如实披露以下限制：

1. **裸单文件 `.epcb2` 的外部封装依赖**：输入完整 `.eprj3` / `.epru` / `.epro2` 工程或使用 `inspect_active_easyeda` 在线直连时可 100% 展开焊盘几何与原理图属性；若仅拷贝脱离 `library/*.elib2` 的孤立 `.epcb2`，离线模式下无法获取外部封装焊盘多边形（仍可完成阻抗、射频链与 MPN 阻容核验）。
2. **准静态电磁模型的频段边界**：内置 6 拓扑色散求解器与分布 ABCD 矩阵适用于 `DC ~ 12 GHz` 准 TEM 主模板级设计，不能替代毫米波（`> 24 GHz`）、腔体谐振或 3D 天线远场方向图的全波电磁仿真（如 HFSS / CST）。
3. **复杂大板与特种电源的安全边界**：面对 **多相外置 MOS 开关电源 / 多路 PMIC / 强电隔离 AC-DC（反激/PFC/LLC）**、**未知基准电压 `Vref` 的可调电源（强制 `NEEDS_VREF_CONFIRMATION` 绝不瞎猜）**、**跨封装扩焊盘**及 **500+ 器件 8 层 BGA/DDR4 商业主板全板重布**，系统严守安全底线，仅输出分级 `MANUAL_REVIEW` 检查清单、引脚迁移表与 `ECO.md`（8 层大板仅支持硬锁核心区外围局部外科手术，绝不破坏 BGA/DDR 扇出）。
4. **实机闭环环境依赖**：`validate_with_lceda`（无头重铺铜与原生 `ERC/DRC`）、`inspect_active_easyeda`、`highlight_in_easyeda` 及 `--live` 实时画布同步需本机安装 **嘉立创EDA 专业版客户端（v4.1.70+）**；无桌面 CI 环境自动回退至内置 Shapely 离线几何安全 DRC 与全套离线单测。

---

## License

MIT License — 详见 [LICENSE](LICENSE)。  
参赛话题：`#嘉立创EDA AI生态热身赛`
