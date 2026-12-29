# RF-Pilot for EasyEDA

**统一参赛话题：`#嘉立创EDA AI生态热身赛`**

> **嘉立创EDA「AI驱动硬件开发—工具生态热身赛」参赛作品（AI Agent 赛道 ·《AI 辅助工程改版》+《电源设计 AI 助手》双融合）** | `#嘉立创EDA AI生态热身赛`  
> 面向 2/4/6/8 层及异形板框真实硬件工程的 **113 项前置物理/模拟/DFM/封装脚序/踩坑记忆/电路语义/团队规范排雷体检 + 6 项 PDN/固件协同规则（共 119 项确定性规则）**、**42 个零漂移统一注册工具（MCP · ReAct Agent · CLI 100% 对称）**、**Wave-2 五大深度工程防线**、**Wave-3 模块化架构与 `rfpilot.rules.yaml` 团队规则本**，以及 **Wave-4 全链路 14 项高阶改版能力（实测 VNA/示波器/波形图归因、纯 Python MNA Bode 图与可选 SPICE 桥、可进化 YAML+BM25 踩坑记忆库与零硬编码无限自定义工程师画像、原图封装脚序错位核查、全板电阻 50% 功率降额/模拟深审/射频级联预算/DFM 手工焊体检、ECO 实时立创库存与阶梯价回填、L1 模拟快捷补丁/L2 反焊盘挖空与散热过孔阵列/DFM 一键美化执行器、L3 圆弧/L/U 凹异形板框几何引擎）**。

### ⚡ 30 秒评委离线开箱体验（无需安装嘉立创EDA 客户端）

```powershell
# 1. 安装纯 Python 零编译依赖环境
python -m venv .venv
.\.venv\Scripts\pip.exe install -e ".[dev]"

# 2. 一键生成离线 8 标签页交互式 HTML5 + SVG + JS 聚合展示页（自动运行 Cases 1/2/3/5 + 跨页语义 + 固件补丁 + Wave-4 Bode/VNA/踩坑画像/热过孔，不修改 cases/）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli showcase --out output/showcase
# 用浏览器打开 output/showcase/showcase_index.html 即可交互浏览 8 大面板：
#   Tab 1 全案 KPI 与架构 | Tab 2 RF & 差分板级铜皮 Before↔After SVG 对比器 | Tab 3 悬停 log-log PDN 曲线与透明度 |
#   Tab 4 热力图与 3D 机械锚点 | Tab 5 HITL 四级重塑提案 + V1/V2 Diff |
#   Tab 6 跨多页原理图 4 大语义规则 & rfpilot.rules.yaml 团队宪章 | Tab 7 STM32 固件 Pinmux/DMA 重排 & git apply 彩色 Diff |
#   Tab 8 Wave-4 实测 VNA/MNA Bode 曲线、BM25 踩坑记忆与自定义画像、热过孔阵降温对比

# 3. 运行全仓离线自动化测试、AST 代码健康度守护与全仓 pyflakes=0 校验（无 lceda-pro 时实机测试自动 skip，离线测试 0 失败）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest -q

# 4. 中小模型（DeepSeek / 千问 / Kimi / Ollama 7B~32B）防选错工具紧凑模式（8 个正交门面覆盖全部 42 能力，上下文直降 84%）
Copy-Item .env.example .env   # 填入任意厂商 API Key（.env 已 gitignore 保护）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli mcp --toolset compact
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors configured --toolset dynamic --out benchmarks
```

> 🎬 **3 分钟参赛演示视频逐字分镜脚本**：[docs/DEMO_VIDEO_3MIN.md](docs/DEMO_VIDEO_3MIN.md) ｜ ⚙️ **12 厂商零密钥配置模板**：[.env.example](.env.example)

### 📊 真实引擎视觉成果一览（由本仓库 `cases/full_board_reshape_4layer` 纯 Python 离线生成）

| 10 kHz–500 MHz 频域 PDN 目标阻抗与反谐振优化 (`pdn-analyze`) | 稳态热阻结温 `T_J` 与 3D 机械锚点锁定 (`thermal-mcad`) |
| :---: | :---: |
| ![PDN Impedance Curve](docs/assets/pdn_impedance_case5.png) | ![Thermal & 3D MCAD Audit](docs/assets/thermal_mcad_case5.png) |
| *自动定位 `22.9 MHz` 处 `71 Ω` 并联反谐振尖峰，合成嘉立创基础库退耦方案压低 `-47.6 dB` 至 `296 mΩ ≤ 330 mΩ`* | *实测 `U2` 铜皮面积 `7 mm²` / `1` 热过孔，估算稳态结温 `121.1°C`（告警），同时锁死板边机械锚点 `ANT1` / `DC1`* |

<p align="center">
  <img src="docs/assets/project_diff_case5.png" alt="V1 vs V2 Engineering Revision Visual Diff" width="94%" />
  <br />
  <em>V1 → V2 工程改版可视化 Diff（<code>rf-pilot diff</code>）：直观对照加粗 <code>+12V</code> 干路、新增退耦电容 <code>C5/C6</code>、耐压升级 <code>C1</code>、新增天线全层 <code>PROHIBIT</code> 禁布区与预检收敛 <code>9 → 3</code>（扩展库换料费 <code>-20 CNY</code>）</em>
</p>

### 🏗️ Wave-4 模块化架构总览（零业务静默吞错 · 42/42 单一工具真值表）

```mermaid
flowchart LR
  subgraph L1["1. 解析、异形板框与安全补丁层 (eprj3/ + outline_geom)"]
    P1["parser.py 薄门面 (72L)"] --> P2["pcb_reader.py / pcb_patcher.py / outline_geom.py"]
    P1 --> P3["sch_parser.py / sch_semantic_graph.py"]
  end
  subgraph L2["2. 物理仿真与 119 项规则层 (physics/ + engine/)"]
    E1["TXLINE 6拓扑阻抗 + 纯Python MNA Bode / SPICE桥"]
    E2["113项预检 (Wave-2 PDN/热阻/偏压/跨页 + Wave-4 封装脚序/模拟/RF级联/DFM)"]
    E3["rfpilot.rules.yaml + pitfall_memory (YAML+BM25+无限自定义画像)"]
  end
  subgraph L3["3. HITL 协同重塑、DFM/热过孔与布线自愈层"]
    R1["reshape_planner + reshape_executor + lcsc_pricing 库存阶梯价"]
    R2["dfm_thermal_fixer (反焊盘/热过孔阵/DIVERGENCE/丝印) + lab_diagnostics"]
    R3["layout_router + cross_pkg_upgrade + self_heal 全局自愈门"]
  end
  subgraph L4["4. 统一对外接口层 (42/42 零漂移 · 全仓 pyflakes=0)"]
    I1["tool_registry.py 单一数据源"] --> I2["MCP Server (42) / ReAct Orchestrator (42)"]
    I1 --> I3["CLI (42/42 对称 + 8-Tab showcase) / 精简 SKILL.md"]
    I4["lceda_cli 薄门面 (78L) → 实机桥接/ERC/DRC"]
  end
  L1 --> L2 --> L3 --> L4
```

---

## 一、项目背景与核心痛点

在真实的硬件工程改版（V1 样板升 V2 量产、SMT 降本换型、供电升规、主控扩接口）以及射频（Wi-Fi / BLE / LoRa / GNSS）与高速（USB / SDIO / Camera）PCB 设计中，普通通用大模型直接操作 EDA 存在三大硬伤：
1. **不懂真实电磁场与电路物理参数**：容易凭空猜错阻抗线宽（忽略同层共面间距 $G(x)$、色散、介质厚 $H$ 与 $\varepsilon_r$），也查不出 `12V` 轨贴 `10V` 电容防爆、数模分地串磁珠、ESP32-S3 内部 PSRAM 引脚死机等原理级隐患；
2. **看不懂 `.eprj3`（`.esch2` + `.epcb2`）底层结构与空间防撞**：直接改文件极易破坏 V3 追加日志 `ticket` 一致性，或在加粗电源线、打缝合孔、补电容时撞上邻近异网焊盘导致满屏短路，甚至出现原理图、PCB 与导出 BOM 三端对不上的生产事故；
3. **缺少人机协同安全锁与官方原生 `ERC + DRC` 闭环**：没有分级确认门禁极易越权改坏原图，离线改完未触发嘉立创EDA 重新铺铜（Repour）及原生原理图 `ERC` + PCB `DRC` 终审，无法保证真实可打样。

**RF-Pilot for EasyEDA** 采用 **「确定性物理/几何与三端改版引擎（Python） + 人机协同确认门禁（HITL） + 标准化 38 工具 MCP / Skill（内置中小模型 `recovery_hint` 自救提示） + 多模态视觉审板闭环」** 架构：
- **103 项前置物理、电路语义与团队规范体检（含 `rfpilot.rules.yaml` 团队规则本、Wave-2 MLCC 直流偏压降容、稳态热阻结温 `T_J` / 3D 机械锚点与外设悬挑碰撞、跨多页 `.esch2` 跨电压域倒灌/I2C 地址碰撞/PMIC 上电时序/模拟与 ADC 前端语义、多脚有源芯片漏接电源/地 `IC_MISSING_POWER_OR_GROUND_RAIL`、6~8+ 层高速总线皮秒级时序/双参考面跨分割/Via Stub 谐振、多路 PMIC 电源树/过孔阵列载流与 BGA 背面高频退耦、自动差分对审计、丝印越界/压焊盘与铺铜异常留白检测）+ 6 项频域 PDN 目标阻抗/反谐振与固件引脚/DMA 规则（共 109 项确定性规则）+ 供应链精确脚位替代料检索 + 硬件↔固件 `.ioc`/`.dts`/`pins.h` 引脚与 DMA 双向同步补丁、单一共享约束中心（`BoardConstraintSet` 统一驱动裁判与布线器）、五域通用芯片硬件契约解析与跨厂商换芯合成（`McuHardwareContract`）、多模态高清渲染视觉审板与 V1/V2 工程 Diff、空间碰撞避让（含 Shapely `STRtree` 千器件板加速、8 层核心锁区 ROI/N 层路由与局部皮秒级 45° 蛇形等长 `tune_bus_group_delay`）、原理图/PCB/BOM 三端无损写回与 `board_pins.h` / `ECO.md` 生成**全部由确定性 Python 工具完成（零幻觉、可复现、未获工程师 `confirmed=true` 绝不越权动刀）；
- **改版意图理解、四级重塑方案汇报、拥挤通道叠层切换多轮自纠与 `ERC/DRC` 复验**交给 AI Agent 自主编排，天然兼容 **Google Antigravity、Claude Code、Cursor、Trae、嘉立创官方 Agent** 及全球主流大模型厂商。

---

## 二、核心能力一览（2 分钟速览矩阵）

| 能力域 | 核心模块与代表工具 | 解决的关键工程痛点 | 关键量化指标 / 安全底线 |
| :--- | :--- | :--- | :--- |
| **1. V3 底层解析与无损补丁** | `parser.py` (72L 门面) + `pcb_reader` / `pcb_patcher` / `sch_parser` | 吃透 `.eprj3`/`.epcb2`/`.esch2`/`.elib2` 追加日志、世界坐标焊盘、`FILL` 铜皮与 `LAYER_PHYS` | `format validate` 0 新增错；15 块野生板（含 72 页 `x86_pc`、34 页 1,060 器件 `H610` 与 8 层 `RK3566`）零崩溃解析 |
| **2. 电磁物理与 109 项排雷** | `physics/` + `preflight.py` + `rlc_audit` / `pi_emc` / `bus_timing` / `pmic_audit` / `team_rules` | TXLINE 6 拓扑阻抗、103 项前置排雷（含 `rfpilot.rules.yaml` 团队红线）+ 6 项 PDN/固件规则 | 缺 `LAYER_PHYS` 显式告警；`model_transparency` 严格分离实测几何与估算假设 |
| **3. Wave-2 五大工程防线** | `supply_chain_alt` / `pdn_impedance` / `thermal_mcad` / `sch_semantic_*` / `fw_pinmux_sync` | MLCC 直流偏压与精准脚位替料、10kHz–500MHz PDN、稳态 `T_J` 与 3D 悬挑、跨页 4 语义规则、`.ioc`/`.dts`/`pins.h` `git apply` | 全部接入 `reshape_planner` HITL 提案与 `reshape-apply --firmware` 自动补丁闭环 |
| **4. HITL 协同重塑与自研布线** | `reshape_planner` (879L) + `reshape_executor` (1682L) + `layout_router` (92L 门面) + `self_heal` | 确认门禁下联动改 SCH+PCB+BOM+`board_pins.h`+`pinmux_diff.patch`；自研 45° 多层 A\*、差分蛇形、LDO↔Buck、2L→4L、保孤岛跨封装换芯 | 未传 `confirmed=True` 一律 `CONFIRMATION_REQUIRED`；所有改板过统一 `self_heal` 自愈门 |
| **5. 实机闭环、看图审板与对比** | `lceda_cli` (78L 门面) + `visual_review` + `project_diff` + `manufacturing` | 直连 `lceda-pro` 在线巡检/飞镜头高亮/立创商城搜料/拉取工作区、高清 PNG 视觉审板、V1↔V2 Diff、DRC 门禁生产包 | 改前自动备份 `.epru`；原生 `ERC=0` + 重铺铜 `DRC=0` 未跑通自动拦截 `BLOCKED_BY_DRC` |
| **6. Wave-4 实测归因、仿真与 DFM/热执行** | `pitfall_memory` / `analog_dfm_audit` / `lab_diagnostics` / `circuit_sim` / `dfm_thermal_fixer` / `outline_geom` / `lcsc_pricing` | 踩坑记忆 YAML+BM25 与无限自定义画像、封装脚序核查、VNA/示波器/波形图归因、纯 Python MNA Bode+SPICE 桥、反焊盘/热过孔阵/DIVERGENCE/异形板框与 ECO 实时库存价 | 20 块野板 0 崩溃 0 误报 `CRITICAL`（`H610` `18.66s`）；`Case 5` 热过孔 `T_J 121.1→89.3°C` + 凹 L 异形板实机 `format=0 / DRC=0` |
| **7. 防误伤回滚门禁与中小模型精简路由** | `mutation_guard` + `compact_tools` (8 门面) + `tool_router` (0ms BM25) + `tool_registry` (42/42) + `SKILL.md` | 全板焊盘网络防误伤自动回滚（`H610` 6,529 焊盘仅 `38.2 ms`）、ERC/DRC 签名级假健康差集、同封装焊盘几何预检；`RF_PILOT_TOOLSET=compact`（`-84%` Token）与 `dynamic` 0ms 路由根治中小模型选错工具 | 42/42 零漂移、8 门面 100% 覆盖、全仓 `pyflakes = 0`、业务静默 `except: pass = 0` |

<details>
<summary><strong>📖 展开查看完整底层技术细节（V3 解析 · TXLINE 6 拓扑 · 109 项规则 · Wave-1/2/3 全场景 A~O 说明）</strong></summary>

### 1. 底层 `.eprj3` 全工程联动解析与安全补丁引擎（`src/rf_pilot/eprj3/`）
- 完整支持嘉立创EDA V3 追加日志压缩回放（`(type, id, max ticket)`、`|||` 删除回放、LF 换行符与文件尾保护），自动联动加载 `.eprj3` / `.epru` / `.epro2` 工程下的外部封装库（`*.elib2`/`.efoo2`/`.edev2`/`.esym2`）与原理图页（`*.esch2`），消灭单读 `.epcb2` 时 `pads=0` 与缺省阻容值的盲区；
- 提取立创商城 `DEVICE.META` 官方分类标签（`DeviceTags`）、电气额定参数及原理图 `Value` 覆写，并内置三星/国巨/风华/村田/厚声/TDK/顺络等工业标准贴片阻容感料号（MPN）EIA 数值解码器与 `NC`/`DNP` 空贴识别，按引脚表与官方标签区分芯片、座子、三极管与晶振（不被接插件起名 `U*` 或芯片起名 `P*` 误导）；
- 支持 `LINE` 直线与 **`ARC` 圆弧导线**（精确圆弧长度、折线几何、调宽补丁与**沿圆弧射频线双侧自动补打缝合地过孔**），切 45° 倒角前执行**内侧异网障碍物渐进防撞检查**；
- 支持 `DEVICE` → `FOOTPRINT` → `PAD` + `PAD_NET` 世界坐标焊盘展开（旋转/底层镜像），保证改线打孔不撞异网 SMD 焊盘；
- 自动兼容嘉立创EDA v4.1 `POURED.pourFill` 的 `10 mil` 单位归一化、**`FILL` 实心/网格散热填充铜皮连通与异网避让解析**、`NET` 高速网络属性、`POLY` 圆角矩形板框解析与 `LAYER_PHYS` 物理介质厚度叠层排序；
- 追加写入 100% 符合 `lceda-pro v4.1.128` 规范的 `SUTURE` 缝合过孔与 `PROHIBIT` 净空区（`format validate` 0 新增报错）。

### 2. TXLINE 级 6 拓扑阻抗与损耗求解器（`src/rf_pilot/physics/`）
- 内置 **6 种传输线物理求解器**：微带线（Hammerstad-Jensen + Kirschning-Jansen 频率色散）、带状线（Wheeler 1978）、无地共面波导 CPW（Gauss AGM 椭圆积分）、接地共面波导 CPWG（Ghione-Naldi + 侧壁电容修正）、耦合微带差分对（Kirschning-Jansen 1984）、耦合带状线差分对（Cohn）；
- 同步计算导体/介质插入损耗（dB/cm）、电长度（°）、$\lambda_g/20$ 缝合过孔最大间距；
- 内置嘉立创官方 2/4/6/8 层（1.6mm / 1.2mm / 1.0mm）及 Rogers RO4350B / RO4003C / RT5880 / F4BM-220 叠层材料库，并在 `.epcb2` 缺失 `LAYER_PHYS` 时显式告警，绝不静默瞎猜。

### 3. 10 项射频体检 + Stub 剪除 / 匹配地孔 + 高速差分对 + 前置防呆（`src/rf_pilot/engine/`）
- **10 项确定性射频体检与安全修补**：实测同层间隙 $G(x)$ 自动判别 CPWG/微带线（含短引脚扇出豁免）、L2 参考地跨分割、90°/锐角拐弯（自动过滤 `<15°` 折返微线段）、$\lambda_g/20$ 缝合过孔覆盖率、天线辐射净空区 `REGION`、叠层未声明告警、3W/3H 邻线串扰隔离、**悬空 T 型射频枝节 Stub 检测与自动安全剪除**、换层信号孔伴随回流地孔补齐、**并联匹配器件 GND 焊盘就近防撞地过孔与短接铜带自动生成**；
- **高速差分对（90Ω / 100Ω）诊断与调优**：中位数耦合间距测量、$Z_{\text{diff}}$ 保持中心距防碰撞调宽、含圆弧精确 P/N 等长偏斜（mil / ps）、对称回流地过孔自动补齐与**单文件 SVG 前后对比 `report.html`**；
- **自动顺藤摸瓜发现射频链（`trace_rf_chain`）与整板电路摘要（`extract_circuit_digest`）**：从天线座（`IPEX`/`SMA`/`ANT`）穿过 π/T 型匹配元件自动追踪到射频芯片（自动区分高频射频载波链、MMIC Bias-Tee 直流偏置扼流圈支路与 VCO `TUNE` 直流调谐端口）；并可将全板电源树、稳压器规格、芯片引脚接线、射频二端口复数 ABCD 矩阵阻抗匹配与全板 `R/L/C` 物理数值浓缩为零坐标噪音的结构化摘要供 AI Agent 做原理级推理；
- **上电启动、阻容感物理参数（`R/L/C`）、多域接地与 SI/PI/EMC 前置签核（`preflight_check` + `rlc_audit.py` + `pi_emc.py` + `grounding_si.py`）**：100% 确定性检查：
  - **连通与上电防呆**：**板框外漏摆悬空器件分离告警（`COMPONENT_OUTSIDE_BOARD_OUTLINE`）**、兼容 `FILL` 散热铜皮的未连通断路/飞线子网检测（不将正常电源散热铜误报为“孤铜”）、正电源脚悬空或对地短路、芯片供电脚就近退耦距离、晶振过长/下方穿线、主控 `EN`/`NRST` 死锁、USB `D+/D-` 极性接反、Type-C `CC1/CC2` 共用下拉、串口 `TX-TX` 撞车、无线模组板载 PCB 天线全层净空入侵；
  - **15 项 `R / L / C` 真实物理参数核验**：射频隔直耦合电容容抗 $|X_C|$ 与大容量低 SRF 拦截、射频电感 `nH` 误贴 `μH` 拦截（自动豁免 Bias-Tee 扼流圈与 `NC`/`DNP` 空贴占位）、**串入相邻元件间真实微带线传输线矩阵（含电长度相位旋转 $\theta=\beta l$ 与损耗 $\alpha$）的 2×2 复数 ABCD 矩阵 $Z_{\text{in}}$ 与 $S_{11}/S_{21}$ 求解**、**电源轨电容额定耐压（Voltage Rating）击穿防爆与降额裕量核查**、**阻容感漏标 `Value` 的 SMT 生产防呆告警**、电源干路误串高阻电阻、DC-DC 功率电感误选 `nH`、`FB/ADJ` 反馈分压比输出电压核验、退耦误用 `pF` 小电容与 LDO 输出 `μF` 储能电容配对、无源晶振负载电容误贴 `nF/μF`、`EN/NRST` 上电延时 $\tau = R \cdot C$ 时间常数、Type-C `CC` 精确 `5.1kΩ` 核验、I2C 上拉阻值区间（`1kΩ~15kΩ`）及 LED 限流电阻欧姆定律烧灯/不亮核查；
  - **自适应多域接地（单点/多点/混合分地）、版面制造防呆与高速信号回流/差分/PI/EMC 规则**：自动识别全板接地架构（高频多点接地 / 低频模拟单点接地 / 统一地平面混合信号 / `AGND·DGND·PGND` 多地域分地），兼容任意地域命名参考面；精准拦截**数模分地串磁珠高频地弹陷阱**、**分地多点桥接地环路**、**非隔离分地悬空失参（自动豁免 `PC817`/`ADUM` 等光耦与数字隔离器）**、**信号线跨分地割槽未紧贴单点 `0Ω` 桥接电阻上方走线**；**自动发现全板高速差分对（`USB_P/N`、`USB_D_P/N`、`DP/DM`、`CAN_H/L`、`RS485_A/B`、`HDMI/MIPI` 等）并审计同层紧耦合间距（`DIFF_PAIR_UNCOUPLED`）、P/N 长度偏斜 `>50 mil`（`DIFF_PAIR_LENGTH_SKEW`）与 Kirschning-Jansen 实测差分阻抗偏差（`DIFF_PAIR_IMPEDANCE_MISMATCH`）**；**新增版面与制造防呆 3 项硬规则**：可见位号丝印越出板框（`SILKSCREEN_OUT_OF_BOARD`）、丝印压盖裸铜焊盘（`SILKSCREEN_OVERLAP_PAD`）与全板铺铜异常留白（`POUR_COVERAGE_ANOMALY`）；对单端高速时钟与同步总线（`SPI_CLK`/`SDIO_CLK`/`EMMC_CLK`/`CAM_PCLK`/`CAM_XCLK`/`I2S_MCLK` 等）依据 `LAYER_PHYS` 真实介质厚度检查**紧邻参考面完整性与跨分割空洞**，并在换层过孔处物理区分 **`GND↔GND` 伴随回流地过孔** 与 **`GND↔PWR` 异网参考面切换就近高频缝合退耦电容**；同步覆盖 IPC-2152 电源干路载流瓶颈、DC-DC `SW` 动点与高频热回路面积（$\text{mm}^2$）、ESD/TVS 先后走线顺序及板边 GND 屏蔽过孔栅栏，输出**带 8 维 KPI 与全板坐标风险标号的 SVG `report.html`**。

### 4. 嘉立创EDA 官方客户端实机闭环、画布实时动手改板、立创商城真实选型与镜头高亮（`src/rf_pilot/eda/lceda_cli.py`）
- **活跃窗口一键只读巡检（`inspect_active_easyeda` / `rf-pilot inspect-live`）**：无需手工导出文件，直接连上用户当前打开的嘉立创EDA 客户端窗口，只读抓取实时画布与内嵌器件库，一键输出前置防呆 SVG 报告、射频链/差分对诊断及实时原生 DRC 结果；
- **立创商城真实 `Cxxxxxx` 器件库搜索 + 全引脚符号提取 + 官方 PDF 数据手册自动拉取（`search_lcsc_part` & `ingest_mcu_datasheet` / `rf-pilot ingest-datasheet`）**：调用嘉立创系统库 `eda.lib_Device.search / getByLcscIds` 按数值、封装与耐压检索真实可采购料号（自动过滤 `C99*` 伪料号，优先推荐 **嘉立创 SMT 基础库 Basic Part**，并返回官方 `datasheet_url`）；更进一步，直接报**任意芯片型号或立创 `C` 编号**（如 `STM32F407VET6`、`C28730`、`ESP32-C3-WROOM-02`、`C5137636`），即可通过 `eda.lib_Symbol.getDocumentSource` 拉取 100% 精准全引脚表，再经 `eda.sys_ClientUrl.request` 自动下载缓存立创官方原厂 PDF 数据手册并融合解析带真实页码出处的电源、VCAP、5V FT 与高速上升沿参数；
- **整板级综合手术、实时画布改板与《ECO 工程变更单》/ 单片机引脚头文件生成（`apply_board_fix` / `rf-pilot fix-board`）**：支持无线模组（如 ESP32）板载天线**全层自动写入 `PROHIBIT` 挖空区**、**细脖子电源干路空间感知防撞加粗**、**单端高速时钟换层自动补伴随回流地孔**、**物理叠层 `LAYER_PHYS` 写回工程**，自动输出包含立创商城替换料号的标准 **`ECO.md`** 与零抄写错误的单片机 C 头文件 **`board_pins.h`**，并支持 `--live` **直接在打开的嘉立创EDA 画布上实时改线/打孔/挖空+重铺铜**（修改前自动备份 `.epru` 快照，且支持画布 `Ctrl+Z` 撤销）；
- **原理图 + PCB + 嘉立创 SMT 生产 BOM 三端无损联动回写与原生 `ERC + DRC` 双重验签（`sync_bom_and_run_erc` / `rf-pilot sync-bom`）**：在不破坏原理图连线拓扑的前提下，将立创商城 `Cxxxxxx` 替换料号、阻容数值、额定耐压（`Voltage Rating`）及制造商型号（MPN）通过单调递增 `ticket` 同步无损写回原理图（`.esch2` / `SCH_PAGE`）与 PCB（`.epcb2`），一键导出可直接上传嘉立创 SMT 贴片下单的 **`bom_jlcpcb_smt.csv`**（自动剔除 `DNP/NC` 空贴件）与 `ECO.md`，并同时调用官方原生原理图 **`eda.sch_Drc.check`（ERC）** 与 PCB **`eda.pcb_Drc.check`（DRC）** 完成双端验签（同样支持 `--live` 实时同步打开的嘉立创窗口）；
- **画布镜头自动跳转与雷达高亮（`highlight_in_easyeda` / `rf-pilot highlight`）**：查出问题器件、网络或违规坐标后，AI 可直接遥控当前打开的嘉立创EDA 窗口自动缩放飞到目标位置、高亮选中问题器件/走线、绘制无损三环十字准星雷达定位标记并弹出客户端内提示条；
- **无头重铺铜与原生 ERC/DRC 终审闭环**：自动定位本机 `lceda-pro`（v4.1.70+），依次执行官方 `format validate`（同时校验 `.esch2` 与 `.epcb2`）→ 无头模式调用 `eda.pcb_PrimitivePour.rebuildAllCopperRegions()` 重新铺铜 + `save()` → 执行原生 `eda.sch_Drc.check`（ERC）与 `eda.pcb_Drc.check`（DRC）并将报错树归类统计。

### 5. 人机协同（HITL）整板重塑、通用五域主控契约跨封装重构、Wave-2 深度工程防线、多模态看图审板、V1/V2 改版 Diff、8 层核心锁区调优与标准 MCP Server（38 个工具）
- **报告驱动的人机协同整板重塑闭环（`plan_board_reshape` / `execute_board_reshape`｜`rf-pilot reshape-plan` / `reshape-apply`）**：
  - 将 **103 项确定性前置排雷规则（含 Wave-2 MLCC 偏压/ADC E24 分压/热阻/PDN 提案桥接与 `rfpilot.rules.yaml` 团队规则本）**、整板电路摘要、射频/差分诊断以及可选的**芯片数据手册换芯物理评估**整合为四级提案（`P0_CRITICAL` / `P1_RECOMMENDED` / `P2_OPTIMIZE` / `MANUAL_REVIEW`），输出通俗大白话说明、交互式勾选改参页 `report_reshape_plan.html` 与 `plan_hash` / `source_fingerprint`；
  - **硬性确认门禁**：严格要求 `confirmed is True`（或 CLI `--confirm`），未确认一律返回 `CONFIRMATION_REQUIRED` 且零文件/画布改动；实机同步绑定 `live_session_id` + `pcb_uuid`（`LIVE_SESSION_MISMATCH` 防串台），执行前自动备份 `.epru` 并采用“半路出错立即中止且不 `save()`”保护；
  - **原理图图元级修补 + PCB 铺铜重塑 + 新补电容“最后一厘米自动连线打孔” + 四大核心改版场景**：支持 `sch_parser.py` 原理图新增阻容与连线（`SYMBOL`/`DEVICE`/`COMPONENT`/`WIRE`/`LINE`/`ATTR(NET)`）、引脚重映射、PCB `POUR` 铺铜整形（自动裁切越界/禁布区并清理旧 `POURED` 缓存）、以及 `plan_added_passive_auto_connections` 对新增退耦/`VCAP` 电容做 Shapely 防撞摆位 + `auto_lines` 短铜线直连 + `NORMAL` `GND` `auto_vias` 打入内层地铺铜（无障碍场景实现 **0 飞线**；彻底封死则诚实降级保留飞线并在 `eco_warnings` 提醒）：
    - **场景 A（基础库降本）**：离线内置 **71 颗已验证器件（含 68 颗嘉立创 SMT 基础库 Basic Part）** 并可联机查系统库，跳过 `DNP`，严格豁免 RF 链/`C0G`/`<100pF`/`≤1%`/nH 电感及跨封装变更（转 `MANUAL_REVIEW`），且遵循供电升规耐压优先；
    - **场景 B（供电升规）**：电容耐压升级、SCH+PCB 同步补增退耦/储能电容（自动就近连线打孔消灭飞线）、电源干路加粗、并联 `NORMAL` 电源过孔与电源铺铜重塑；对未知 `Vref` 的 FB 分压与 **3 脚 LDO 换 6 脚开关 Buck（如扩展库 `TPS54302DDCR C8598` + 配套基础库阻容）** 诚实输出人工重构清单与参考料号，不强行乱连芯片；
    - **场景 C（空闲安全 GPIO 自动重映射）**：覆盖 ESP32-S3 Octal PSRAM（GPIO33–37）/Flash（GPIO26–32）/Strapping（0/3/45/46）/UART0（43/44 默认保留）、经典 ESP32 Flash（6–11）/只读脚（34–39）及 **STM32 全系列 `SWD` / `BOOT0` 悬空 / `JTAG` 默认复用 / `PC13~15` 弱驱动与晶振脚防呆**；先清 PCB 旧铜线再改 `PAD_NET`、防撞布线（受阻则保留飞线并在 `ECO.md` 提醒）并同步生成 `board_pins.h`；
    - **场景 D（芯片数据手册驱动的主控换芯与二次迭代复验：`ingest_mcu_datasheet` + `evaluate_mcu_swap`）**：支持**三种数据源**——① 直接报立创商城任意芯片型号/`C` 编号（如 `STM32F407VET6`、`C28730`、`ESP32-C3`）通过嘉立创官方 API 自动抓取 100% 精准符号引脚表并在线下载缓存原厂官方 PDF 融合解析；② 本地 `.pdf`/`.md`/`.txt`/`.json` 数据手册（带真实 PDF 树形页码出处）；③ 内置核验芯片库（`STM32F103C8T6` / `STM32F411CEU6` / `STM32G431CBT6` / `STM32H750VBT6` / `ESP32-S3-WROOM-1-N16R8`）；量化评估高速边沿临界线长 $L_{\text{crit}}$ 缩短、高频插入损耗（dB）、时序偏斜、`5V` 非 FT 烧毁风险、`VCAP` 内核电容缺失与引脚冲突、晶振负载电容 $C_L$ 失配；同封装换芯（`package_compatible=True`）自动联动写回 `LAYER_PHYS`（如 `JLC04161H-3313`）、调宽高速线、`5V`/`VCAP` 安全重映射与 `VCAP` 电容自动连线打孔，并在执行后自动跑第二轮 `post_swap_verification` 复验；跨异形封装（`package_compatible=False`）绝不强行拆毁 PCB 焊盘，只转 `MANUAL_REVIEW` 并输出 `pin_migration_table` 与 `board_pins_draft.h`；
    - **场景 E（物理约束 PCB 器件挪位 + 自研 45° 多层 A\* Steiner 与耦合差分蛇形等长布线：`relocate_and_route_pcb` / `rf-pilot layout-route`）**：**完全自主编写（不依赖嘉立创自带 Beta 自动布线）**，支持指定坐标或“贴近目标芯片引脚自动寻位”（带板框/禁布区/锁定件保护与小阻容自动避让推挤），删净旧走线后自动识别**所有因移位失去共享地线的孤立 `GND` 焊盘**，随后按 `高速差分对 → 射频/时钟 → 电源 → 普通信号` 优先级执行：**① 耦合差分对（`route_diff_pair_coupled` + `tune_diff_pair_length_serpentine`）**——按板材叠层实时反解 `90Ω/100Ω` 线宽线距（如 `JLC04161H-3313` 上 `W=7.38 mil / S=7.0 mil → Zdiff=90.0Ω`），单层紧耦合并行 45° 走线（含 Type-C 翻转镜像焊盘 `B6/B7` 防撞桥接），并对较短线防撞自动绕 **45° 倒角蛇形等长波（Skew 压至 `≤ 0.01 mil`）**；**② 普通/高速单端网**——向量化 8 方向（45°）多层 A\* 真 **Steiner 45° T 型分支**、**参考地跨分割槽自动绕行（实测 `100%` 完整地覆盖）**、**3W 串扰排斥**、**自动 `L1 ↔ NORMAL 过孔 ↔ L2` 换层跨线 + 高速伴随回流地孔**、**封装多层定位槽孔（Slot Region）避让与通孔防重叠钻孔**、**Rip-up & Reroute 拆线重布**与**拥塞小阻容自愈微调**；支持 `confirmed=False` 纯内存预演、交互式 `report_layout_route.html` 前后可视化对比、离线 `.eprj3` 落盘、`--live` 实机画布移位与画线同步及 `lceda-pro` 原生 `DRC = 0` 验签；
    - **场景 F（双模主控跨封装重构：`preserve_peripheral_islands="auto"|"true"|"false"` + `engineer_requirements`｜`upgrade_mcu_cross_package` / `rf-pilot upgrade-mcu --preserve-islands auto|true|false --requirements-json ...`）**：支持两种无缝切换模式，共享 `BoardConstraintSet`、`self_heal.py` 自愈门与像素域视觉巡检（`inspect_rendered_png_pixels` in `visual_review.py`）：
      - **① 保原板外设孤岛增量就地换芯（Frozen-Island Incremental In-Place MCU Surgery，`island_partition.py` + `island_pinmux.py` + `circuit_islands.py`，单模块均 `<= 1,500` 行）**：将任意定制工程自动分割为 `Surgery Island`（旧主控 + 私有晶振/退耦/启动复位）与 `Frozen Peripheral Islands`（**`100%` 锁定外设器件坐标与内部铜线 `max Δxy = 0.0 mil`**），执行外设实例级连贯匈牙利引脚复用求解（`USB`/`I2C1~3`/`SPI1~3`/`I2S2~3`/`UART`/`ADC`/`DAC`/`PWM`/`TIM`/Camera 总线）并统一跨页多标签原理图网络别名；按开源工程审美蒸馏先验（`open_pattern_distill.py` + `distilled_open_priors.json`）合成带自适应双线工程图框+标题栏+功能虚线模块与 `Power-up (+Y)/GND-down (-Y)` 直连走线的层次化原理图（`sch_block_layout.py`），在 PCB 侧完成紧耦合无源宏单元摆位、45° 平行 `River-Routing` 线束与路由后 `Glossing` 理线（`pcb_gloss_river.py`），并对 L2 高速时钟下方内电层做参考平面屏蔽保护；
      - **② 通用五域开发板/最小系统跨封装重构（`preserve_peripheral_islands="false"`，`mcu_contract.py`）**：彻底废除按芯片型号写 `if/elif` 特化模板！从任意目标主控数据手册与立创真实符号中统一提取 5 类硬件契约（供电域与退耦、`VCAP`/`RBIAS` 专用无源引脚、内置天线 vs 外部晶振/Flash、复位/Boot/烧录口、通用 IO 与差分/总线复用矩阵）；支持**多单元符号（`.1`, `.2`, ... 如 `STM32F405RGT6` 的 `U1.1` I/O + `U1.2` 电源/地）零漏放展开与 `_assert_imported_mcu_power_ground_nets` 强制上电校验**、原理图 `SCH_LABEL_OVERLAPS_WIRE_OR_PIN = 0`、4 层 PCB 耦合差分 45° 蛇形等长 + 100% 布通 + 丝印零压盘/零压孔 + 87 项体检与原生 `ERC=0 / DRC=0` 自愈闭环；已通过**虚构芯片 `AETHER_RV32_X77` 盲测**及 **Espressif `ESP32-C3`、ST `STM32F405RGT6`、沁恒 `CH32V203G6U6` 三厂商实机闭环**，并在预览与 `ECO.md` 第四节诚实披露 `dropped_unmodeled_peripherals`；
    - **场景 L（多模态“人眼看图审板”与 1 轮自动版面精修：`visual_board_review` #32 / `rf-pilot visual-review`）**：调用 `lceda-pro` 导出高清原理图 PNG 与切回顶层（`Layer 1`）的原生 WebGL PCB 渲染图（按需增量刷新丝印路径，6 层 291 器件与 8 层 500+ 器件大板均零超时原生高清出图），联合多模态视觉与高精度几何版面美学规则专抓电学 DRC 看不见的“丑”（原理图标签压线叠字、丝印压过孔 `PCB_SILKSCREEN_OVERLAP_VIA`、丝印压邻件归属不清 `AMBIGUOUS_SILKSCREEN_OWNERSHIP`、丝印倒置/飞远），在 `confirmed=True` 下执行严守“零过孔压盖退化”不变量的 1 轮自动精修并输出 `before_vs_after_closeup.png` 与 `report_visual_review.html`；
    - **场景 M（V1 / V2 两版工程改版对比器：`diff_project_versions` #33 / `rf-pilot diff`）**：通用对比任意改前 V1 与改后 V2 两版嘉立创工程（AI 自动改板或工程师手改板均可），输出 BOM 增删改与嘉立创扩展库换料费增减、主控引脚迁移表、逐网络线宽/线长/过孔/差分阻抗与皮秒级 `ToF/Skew` 变化、新增/移除 `REGION` 禁布区与铺铜轮廓变化、以及 103 项体检风险消长对照单（含双栏交互 `report_project_diff.html` 与高清 TrueType 防叠字 `project_diff_visual.png`）；
    - **场景 N（嘉立创工作区一键安全拉取、中小模型自救提示与 14 块野生开源真板压测硬化：`pull_workspace_project` #34 / `rf-pilot pull-project` + `rf-pilot init` + `recovery_hints.py`）**：支持从已登录嘉立创EDA 客户端工作区只读列出或按名导出工程至本地隔离目录；为全部 38 个 MCP/Agent 工具统一注入结构化 `error_code` + `recovery_hint` 自救指引；并在跨 2~6 层、0~1,066 器件的 **14 块真实野生开源真板**（含 1,060 器件 6 层 `H610` 电脑主板，`STRtree` 加速后全板体检仅 **`13.86s`**）上完成解析、误报清零与改版闭环硬化；
    - **场景 O（Wave-2 五大深度工程防线：`find_alternative_part` #35 / `audit_thermal_and_mcad` #36 / `sync_firmware_pinmux` #37 / `analyze_pdn_impedance` #38 + 跨多页原理图语义审计）**：
      - **`supply_chain_alt.py`（`find_alternative_part` #35 / `rf-pilot find-alt`）**：Class-II/III MLCC（`X5R`/`X7R`/`Y5V`）直流偏压有效容值衰减核算（`MLCC_DC_BIAS_DERATING_CRITICAL`）+ 已验证立创基础库与芯片精确脚位平替检索（严格区分 `PIN_TO_PIN_DROP_IN` / `PIN_COMPATIBLE_PASSIVE_RETUNE` / `NON_PIN_TO_PIN_REDESIGN` / `INCOMPATIBLE_FOR_BOARD`，严防脚位不兼容电源/CAN 芯片误替，严守 `C0G/NP0`、`≤1%` 精度、耐压裕量与 MCU 指令集边界）；
      - **`pdn_impedance.py`（`analyze_pdn_impedance` #38 / `rf-pilot pdn-analyze`）**：纯 Python/NumPy 10 kHz–500 MHz 频域 PDN 目标阻抗求解（融合 MLCC 直流偏压降容、ESR、安装/4L 双过孔环路电感 $L_{\text{loop}}$、VRM 输出阻抗与内层平面电容），定位并联反谐振尖峰（`PDN_ANTI_RESONANCE_SPIKE` / `PDN_TARGET_IMPEDANCE_EXCEEDED`），自动合成真实已验证嘉立创基础库退耦方案（含 50V 高压轨基础库电容），并支持纯 Python 导出 SVG `report_pdn_impedance.html` 与 `pdn_impedance_curve.png`；
      - **`thermal_mcad.py`（`audit_thermal_and_mcad` #36 / `rf-pilot thermal-mcad`）**：按实际铜皮面积与热过孔数估算功率器件稳态热阻与结温 `T_J`（含 LDO 过流热失控 `THERMAL_RUNAWAY_RISK`，不截断真实负载电流）、锁死物理机械锚点（USB/RJ45/SMA/电源座/安装孔，`MECHANICAL_ANCHOR_SHIFTED`，同步接入 `layout_router.py` 与 `circuit_islands.py`）、外壳限高（`MCAD_Z_HEIGHT_EXCEEDED`）与插接子板/OLED 3D 悬挑立体碰撞与 4 角度避让（`MCAD_MATING_OVERHANG_COLLISION` / `MCAD_CONNECTOR_MATING_BLOCKED` / `UI_ACTUATION_BLOCKED_BY_OVERHANG`，同步接入 `interface_expansion.py`），支持导出 SVG `report_thermal_mcad.html` 与 `thermal_mcad_overview.png`；
      - **`sch_semantic_graph.py` + `sch_semantic_audit.py`**：跨多页 `.esch2` 电气图谱 + 4 大深层电路语义规则接入 `preflight.py`：① 跨电压域与常电→关断域倒灌（`CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT`）；② I2C 从机 7-bit 地址碰撞与阻值拨码/多路开关隔离（`I2C_SLAVE_ADDRESS_COLLISION`）；③ PMIC `PG→EN` 死锁/过压/先核后 IO 上电时序（`PMIC_POWER_SEQUENCING_VIOLATION`）；④ ADC 分压超量程（附 E24 修复建议）/运放越轨输入/无滤波外接 `VREF+`（`ANALOG_ADC_FRONTEND_LOGIC_ERROR`）；
      - **`fw_pinmux_sync.py`（`sync_firmware_pinmux` #37 / `rf-pilot sync-fw`）**：解析 STM32CubeMX `.ioc`、Linux/Zephyr `.dts`/`.dtsi` 与 ESP-IDF/C `pins.h`，校核 datasheet 精确 AF 复用（STM32F1/F4/G4/H7、ESP32/S3/C3、RK3566）、双分配与 DMA Stream/Channel/GDMA/BDMA 冲突（支持二分图增广路径重分配），输出 `board_pins.h`、可接入 `gpio_remap.py` / `island_pinmux.py` 的固件锁定约束，以及保留原文件 LF/CRLF/BOM 且实测通过 `git apply --check` 与 `git apply` 的标准统一 diff 补丁 `pinmux_diff.patch`；
    - **场景 G（通用双向单片 `LDO ↔ Buck/Boost DCDC` 电源拓扑顾问与子电路替换：`plan_power_topology_swap` / `execute_power_topology_swap`｜`rf-pilot power-swap`）**：彻底打通《电源设计 AI 助手》方向，基于零硬编码引脚语义抽象（`VIN/GND/VOUT/SW/FB/BST/EN/SS/COMP/NC`）+ 已验证立创目录及在线系统库/PDF 解析：自动检测板载稳压器与输入输出压差，量化计算 LDO 热功耗与结温升并推荐 2~3 颗立创基础库/高频候选，自动求解精确 E24 反馈分压电阻（误差 `< 2.5%`）与屏蔽功率电感；严守未知 `Vref` 拒猜（`NEEDS_VREF_CONFIRMATION`）及多相/PMIC/强电隔离 `MANUAL_REVIEW_REQUIRED` 边界；工程师 `confirmed=True` 后按实际引脚坐标生成紧凑低热回路电源岛（`LDO → 同步/非同步 Buck/Boost`，如 `MP1584EN` 自动补 `SS34` 肖特基二极管、`SW` 单层 L1 宽铜 0 过孔且 `check_dcdc_sw_and_hot_loop == 0`），并支持反向 `DCDC → 低噪 LDO` 自动拆除电感/分压网络简化；三端同步更新原理图、PCB 与立创 BOM，实机双向往返 `LDO → TPS54302DDCR Buck → ME6211C33M5G LDO` 均达成 `format validate = 0`、`DRC clearance = 0`；
    - **场景 H（通用声明式任意外设子电路合成、内联 ESD/TVS 防护与授权快修：`plan_interface_expansion` / `execute_interface_expansion`｜`rf-pilot expand-interface`）**：**彻底零外设硬编码**！支持① **通用 `add_subcircuit`**——AI 大脑先查立创 `Cxxxxxx` 料号并组合任意声明式网表 JSON（`0.96寸 I2C OLED 屏 + 4.7kΩ 上拉`、`LED 指示灯 + 限流电阻`、按键、蜂鸣器三极管驱动、MPU6050/温湿度传感器、SD 卡槽、`CAN`/`RS485` 等），引擎自动执行两级安全主控引脚分配（空闲脚 → 开发板排针安全分接，绝不盗用 Flash/PSRAM/Strapping/SWD/USB）、Phase A 整簇 → Phase B 密集板缝隙灵活摆件（避让天线 `PROHIBIT`/焊盘/过孔）、原理图+PCB+BOM+`board_pins.h` 三端合成、共享 `BoardConstraintSet` 差分对自动发现与 45° 多层 A\* 布线（原有 `expand_bus_interface` `CAN`/`RS485` 已作为快捷宏直接下沉至 `add_subcircuit`）；② `insert_esd_tvs`（严格连接器→TVS→芯片零 T-Stub，`check_esd_tvs_routing_order == 0`）；③ 授权快修 `swap_net_pair`（极性/TX-TX 对调重布）与 `ferrite_bead_to_0ohm`（分地磁珠换 `0R` 基础库桥接消除 `GROUND_SPLIT_FERRITE_BEAD_TRAP`）；
    - **场景 I（2 层高密 PCB 一键升 4 层板：`plan_2layer_to_4layer_upgrade` / `execute_2layer_to_4layer_upgrade`｜`rf-pilot upgrade-4layer`）**：带 `ALREADY_MULTILAYER` 保护与 `confirmed=True` 门禁，自动添加原生 V3 `L15 Inner1_GND` + `L17 Inner2_PWR` 内电层与 `JLC04161H-3313` `LAYER_PHYS` 叠层、全板内层铺铜（自动挖空 `PROHIBIT` 天线净空）、全板 SMD `GND` 焊盘防撞打地孔、零孤立清理外层冗余地线、按 4 层叠层自动调细 50Ω 射频与差分线宽、补打板边 `SUTURE` 屏蔽地孔，实机 `format validate = 0` + 重铺铜原生 `DRC clearance = 0`；
    - **全局统一出厂自愈质量门（`src/rf_pilot/engine/self_heal.py`）**：不再仅限于跨封装换芯！**所有修改 PCB 的工具（`execute_interface_expansion`、`execute_power_topology_swap`、`execute_2layer_to_4layer_upgrade`、`relocate_and_route_pcb`、`upgrade_mcu_cross_package`）在交卷前全部自动过同一道 103 项体检 + 差分物理审计 + 离线优先极速自愈 + 官方 `lceda-pro` 重铺铜/原生 DRC 闭环门禁**，自动修复可修项（丝印出框/压焊盘、板边辐射屏蔽地孔、细电源干路 IPC-2152 加粗、差分回流地孔与 45° 蛇形、DRC 间距冲突拆线重布），透明输出每轮 `self_heal_rounds` 日志与诚实 `remaining_findings`；
    - **场景 J（一键导出嘉立创生产包：`export_manufacturing_pack`｜`rf-pilot export-mfg`）**：不修改源工程，在临时副本里重新铺铜后调用官方客户端导出 Gerber ZIP（含钻孔）、官方坐标/BOM，并生成 `bom_jlcpcb_smt.csv`、`cpl_jlcpcb_smt.csv`、`fab_notes.md`，可选 3D STEP；格式校验失败、存在间距错误或未连通网络、器件本体重叠，或原生 DRC **没有跑成**时返回 `BLOCKED_BY_DRC` 且不写文件，只有显式 `force` 才放行；
    - **第 80 项体检（直流 IR-Drop，`ir_drop.py`）**：按走线/过孔电阻网络估算电源轨压降与温升（`POWER_IR_DROP_EXCESSIVE`）。负载电流来自器件类型估算，模型为一维走线+过孔加铺铜旁路，不是三维铜皮有限元；
    - **第 81 项体检（器件本体重叠，`COMPONENT_BODY_OVERLAP`）**：用封装 48 层外形判断同面器件是否占用同一空间。原生 DRC 只查铜皮，查不出器件被压在模组底下；没有 48 层外形的封装不参与判断；
    - **场景 K（6~8+ 层 Linux SoC 商业大板：高速总线皮秒级时序 + 多路 PMIC/BGA 审计 + 核心锁区局部蛇形调优：`audit_highspeed_bus_and_pmic` #30 / `tune_bus_group_delay` #31｜`rf-pilot audit-bus-pmic` / `tune-bus`）**：
      - **`bus_timing.py`（规则 #82~#84）**：自动按拓扑聚类 LPDDR4/DDR Byte Lane & CA、eMMC 8-bit、SDMMC/SDIO、MIPI DSI/CSI、HDMI、RGMII、USB3/PCIe 总线组；逐段区分外层微带线（$\varepsilon_{\text{eff}}$）、内层带状线（$\varepsilon_r$）与换层过孔 Z 轴延时，核算真实皮秒级 `ToF (ps)` 揪出“等长但跨层导致速度陷阱”的隐蔽偏斜（`BUS_GROUP_TIMING_SKEW`）；检查 8 层内层带状线上下**双参考面**同步跨分割（`STRIPLINE_DUAL_REF_PLANE_SPLIT`）；基于 `LAYER_PHYS` 估算高速通孔残桩长度与 GHz $\lambda/4$ 陷波 / $\lambda/16$ 劣化频率（`HS_VIA_STUB_RESONANCE`）；
      - **`pmic_audit.py`（规则 #85~#86）**：自动提取多路 PMIC（如 `RK809-5`）+ 外置 DC-DC + 电感构成的多级电源树（自动排除 DNP），依据 IPC-2152 内层/成簇过孔降额模型审计大电流核心轨过孔阵列载流（`PMIC_POWER_VIA_ARRAY_UNDERSIZED`），核查 BGA/SoC/DDR 背面高频退耦覆盖率（`BGA_BACKSIDE_DECOUPLING_SPARSE`），并自动生成 BGA/DDR/PMIC/eMMC 硬锁定只读核心区（`detect_locked_core_zones` / `build_locked_core_union`）；
      - **`layout_router.py` 8 层性能与外科手术升级**：全链路引入 Shapely `STRtree` 空间索引、任意 N 层信号层自动探测（如 8 层板 `[1, 16, 19, 2]` 自动跳过整层地/电平面）、`roi_bbox` 与 `auto_lock_core_zones` 硬锁；新增 `tune_bus_group_delay` 局部安全皮秒级 45° 蛇形等长调优（自动硬锁核心区绝不破坏 BGA/DDR 扇出，在宽敞外围直线段按真实层速补 45° 蛇形压低 `ps` 偏斜，输出双栏 SVG `report_bus_tune.html` + `ECO.md`）；
  - 完整大白话提示词模板与能力边界对照表见 **[docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)**。
- **暴露 38 个标准 MCP 工具（100% 与 Agent Orchestrator Schema 对齐）**：`plan_board_reshape`、`execute_board_reshape`、`ingest_mcu_datasheet`（#19）、`evaluate_mcu_swap`（#20）、`relocate_and_route_pcb`（#21）、`upgrade_mcu_cross_package`（#22）、`plan_power_topology_swap`（#23）、`execute_power_topology_swap`（#24）、`plan_interface_expansion`（#25）、`execute_interface_expansion`（#26）、`plan_2layer_to_4layer_upgrade`（#27）、`execute_2layer_to_4layer_upgrade`（#28）、`export_manufacturing_pack`（#29）、`audit_highspeed_bus_and_pmic`（#30）、`tune_bus_group_delay`（#31）、`visual_board_review`（#32）、`diff_project_versions`（#33）、`pull_workspace_project`（#34）、**`find_alternative_part`（#35）、`audit_thermal_and_mcad`（#36）、`sync_firmware_pinmux`（#37）、`analyze_pdn_impedance`（#38）**、`inspect_active_easyeda`、`highlight_in_easyeda`、`search_lcsc_part`、`apply_board_fix`、`sync_bom_and_run_erc`、`inspect_project`、`extract_circuit_digest`、`preflight_check`、`trace_rf_chain`、`list_stackups`、`calculate_impedance`、`diagnose_rf_pcb`、`apply_rf_fix`、`diagnose_diff_pair`、`apply_diff_pair_fix`、`validate_with_lceda`；
- 全面支持官方规则三大模型接入通道：**① 云端 API（12 家主流厂商适配）**、**② Agent 宿主 MCP 自动留痕（Google Antigravity / Trae / Claude Code / 嘉立创专用 Agent）**、**③ 本地模型（Ollama）**，自动归档同一版本下的 `trace.jsonl` / `run_record.json` 并生成 [benchmarks/LEADERBOARD.md](benchmarks/LEADERBOARD.md)。

</details>

---

## 三、目标验收表（量化验收指标）

| 验收维度 | 测试样例 / 对象 | 量化通过标准 | 当前实测结果 | 状态 |
| :--- | :--- | :--- | :--- | :--- |
| **Case 1：4层 2.45GHz ESP32 射频板** | `cases/esp32_2g4_4layer` | 阻抗误差 ≤ 5%、90° 拐角 = 0、缝合孔覆盖率 ≥ 90%、具备天线净空、格式校验 = 0 错、原生 DRC = 0 错 | `Z0: 69.16 → 50.0Ω`、拐角 `2 → 0`、过孔覆盖 `11.8% → 100%`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `41 → 100` | ✅ PASS |
| **Case 2：4层 868MHz LoRa 跨分割板** | `cases/lora_subg_split_gnd` | 检出跨分割/3W串扰/Stub/并联电感/叠层缺失；剪除 Stub、补匹配地孔、调优至 50Ω±5%、拐角=0、覆盖≥90%、原生 DRC=0 | `Z0: 73.96 → 50.0Ω`、Stub `1 → 0`、拐角 `3 → 0`、过孔覆盖 `20% → 100%`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `14 → 90` | ✅ PASS |
| **Case 3：4层 USB 90Ω 差分板** | `cases/usb_hs_diff_4layer` | 差分阻抗 90Ω±10%、补齐全部漏回流地过孔（=0）、格式校验 = 0 错、原生 DRC = 0 错 | `Zdiff: 151.9 → 89.99Ω`、漏回流孔 `2 → 0`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `45 → 100` | ✅ PASS |
| **Case 4：高密度拥挤板多轮自纠** | `cases/crowded_rf_self_heal_4layer` | 首轮 7628 叠层被邻线钳位在 7.2mil (`~67Ω` 未过) → Agent 自主查叠层切换 3313 薄介质重修达 50Ω±5% 且原生 DRC=0 | 首轮钳位拦截 → 二轮自主切换 `JLC04161H-3313` 写回 `LAYER_PHYS`，`Z0 → 50.0Ω`、拐角 `2 → 0`、真机原生 DRC **`0` 间距报错** | ✅ PASS |
| **Case 5：4层全板多域协同重塑样板** | `cases/full_board_reshape_4layer` | RF + `+12V`加粗/升耐压 + `3V3`补电容自动连线打孔 + 基础库降本 + `ESP32-S3` GPIO重映射；`format validate`=0 错、原生 `ERC`=0 错、重铺铜 `DRC` 零间距且 **`Connection Error = 0`** | 四域协同执行，新补退耦电容自动 `auto_lines` + `NORMAL` `auto_vias` 连入 `L15 GND` 铺铜；`.esch2`/`.epcb2` `format validate` `0` 错、原生 `ERC error_count=0`、原生 `DRC clearance_error_count=0`、**`Connection Error=0`（0 飞线全绿）** | ✅ PASS |
| **跨架构主控升级整板重绘（真实最小系统板 + Case 5 双板实测）** | `STM32最小系统板子` (`U3=STM32F103C8T6`) & `Case 5` (`U1=STM32F103C8T6`) → `ESP32-S3-WROOM-1-N16R8 (C2913202)` | `BoardConstraintSet` 统一驱动 + 重绘原理图 + 4层圆角板框（`45.7×66.0mm`）+ 四层满铺铜仅挖中置天线窗 + 自动耦合差分 45° 蛇形等长 + 伴随回流地孔（`MISSING_RETURN_VIA=0`）+ 丝印 0 压盘 0 出框 + 3 阶段自检返工闭环 + `format=0` + `ERC=0` + `DRC=0` + 81 项体检 `0 CRITICAL / 0 WARNING` | 两块不同架构源板一次性收敛：29 颗立创器件全自动重绘，`BoardConstraintSet` 自动发现双路 USB 差分并按 `W=7.38/S=7.0 mil (90Ω)` 紧耦合并行 + 45° 蛇形等长（偏斜 **`0.01 / 0.00 mil`**，`MISSING_RETURN_VIA = 0`，`USB_D` 评分 `98/100`、`USB_P/N` 评分 `59→79/100`），`auto_place_clean_silkscreen` 自动重排 17 处丝印（**0 压盘 / 0 出框**），**`40 / 40 (100.0%)` 全板布通**，`format=0`、`ERC=0`、四层重铺铜原生 **`DRC=0`**、81 项体检 **`0 CRITICAL / 0 WARNING`** | ✅ PASS |
| **通用声明式子电路扩展 + 生产包导出实机实测（2026-12-24，`lceda-pro 4.1.140`）** | 真实 4 层高密 `STM32_to_ESP32-S3-WROOM-1-N16R8.eprj3`（29 器件）& `Case 5` | 单次指令同时挂入 OLED 排针 (`C42391438` + 2×4.7kΩ + 100nF) 与蓝光 LED (`C72041` + 1kΩ)，立创真实封装 `SCH → importChanges → PCB` 同步，再导出生产包 | `real_lcsc_sync=True`，分配 `IO1/IO2/IO4`，5/5 网络布通，`format=0`、`ERC=0`、原生 `DRC total=0`、81 项体检 `0 CRITICAL / 0 WARNING`，器件本体零重叠；导出 17 个文件的 Gerber ZIP、24 MB STEP，自产 CPL 与官方坐标 35/35 一致。**边界**：该板边缘已满，OLED 排针落在板子中下部而非板边；未实际打样 | ✅ PASS |
| **双向电源拓扑替换 + 接口扩展/内联ESD + 2L→4L 升层实机闭环** | `cases/full_board_reshape_4layer` (`U2 AMS1117 12V→3.3V`) & `cases/usb_hs_diff_4layer` | `LDO→Sync/Async Buck→LDO` 往返 `hot_loop=0`、内联 ESD `esd_order=0`、CAN `120Ω` 自动发现、2L→4L 升层 `GND ref≥95%`；全部过 `self_heal.py` 自愈门且 `.esch2`/`.epcb2` `format=0`、原生 `DRC clearance=0` | 双向往返 `AMS1117 → TPS54302DDCR (3.298V) → ME6211C33M5G` 及异步 `MP1584EN (+SS34)` 均 `hot_loop=0`、`format=0`、`DRC clearance=0`；内联 `USBLC6-2SC6` `esd_order=0`；CAN `120.0Ω` 自动发现耦合布线；2L→4L `L15/L17` 参考地 `≥95%`、`format=0`、`DRC clearance=0` | ✅ PASS |
| **零硬编码五域主控契约盲测 + 三厂商跨封装实机闭环** | 虚构芯片 `AETHER_RV32_X77` 盲测 + **乐鑫 `ESP32-C3-WROOM-02D-N4 (C2980301)` / 意法 `STM32F405RGT6 (C15742 LQFP-64 双单元)` / 沁恒 `CH32V203G6U6 (C5142280 0.4mm QFN-28)`** | 零芯片名 `if/elif`；多单元符号 `U1.1+U1.2` 电源脚 100% 接通；`format=0`、原生 `ERC=0`、4 层重铺铜原生 `DRC=0`、100% 布通、87 项体检 `0 CRITICAL / 0 WARNING`、原理图与 PCB 视觉美学缺陷 `= 0` | 虚构芯片 `AETHER_RV32_X77`（`VCORE_FLT`/`R_USB_CAL`/`26MHz` 晶振）零先验 100% 合成；三家不同架构与封装真实立创主控（含 `STM32F405RGT6` `U1.1` 55 脚 I/O + `U1.2` 9 脚电源/地 + 双 `VCAP 2.2uF` + `8MHz` 晶振）全部达成 **`100%` 布通、`format=0`、原生 `ERC=0`、重铺铜原生 `DRC=0`、87 项体检 `0 CRITICAL / 0 WARNING`、原理图与 PCB 视觉审板 `0` 叠字/`0` 压孔**，并在 `ECO.md` 诚实披露未迁移非标外设 | ✅ PASS |
| **14 块野生开源真板批量压测 + 多模态视觉审板 + V1/V2 工程 Diff** | 6 块本机真实工程 + 8 块 GitHub 开源真板（2~6 层、0~1,066 器件，含 1,060 器件 6 层 `H610` 主板与 6 层 `ESP32-S31`） | 14/14 零崩溃解析；`H610` 千器件板体检 `< 20s`；消灭 `PAD_NET` 反接/`POURED` 10× 小铜岛丢弃/LDO 与分压采样误报；6L/8L 原生 WebGL 高清出图与 1 轮零压孔精修 | **14/14 真板 100% 解析与体检通过**，`H610`（1,060 器件 / 3.24 万线段）体检由 `60~100s` 降至 **`13.86s`（提速 4.3×~7.2×）**；`ESP32-S31` 21 条假断路与 `RA6E2` 15 个缩尺铜岛全部清零；`AD9833` 视觉精修 56 处丝印零压孔退化；6 层 `ESP32-S31` 与 8 层 `RK3566` 均实现 `lceda-pro` 原生 WebGL 高清渲染 | ✅ PASS |
| **Wave-1 保孤岛增量换芯 + 开源美学蒸馏实机终审（`Gemini Neon (XHigh)` 3 轮红军 `VERDICT: APPROVED`）** | `WIFI3` (`ESP32-S3 -> STM32F405RGT6 C15742`)、`AD9833` (DDS + 7 阶 Chebyshev + 4×SMA -> `STM32F405RGT6 C15742` + 2L->4L)、开发板美观度升级 (`STM32 -> STM32F405RGT6` & `STM32 -> ESP32-C3-WROOM-02D-N4`) | `100%` 锁定原板外设岛与内部铜线（`max Δxy=0.0 mil`）；`100%` 布通、0 飞线、`format=0`、原生 `ERC=0`、手术区/全板 `DRC=0`、87 项体检 `0 CRITICAL`、`pixel_findings=0`、美学评分提升 | **`WIFI3`**：27→37 器件，**25/25 (100%)** 外设与 **152/152 (100%)** 内部铜线锁定（`max Δxy=0.0 mil`），**38/38 (100%)** 布通，0 飞线，`format=0`、`ERC=0`、`DRC=0`、87 项 `0 CRITICAL`，美学评分 **`75.5 → 88.7`**；**`AD9833`**：**77/77 (100%)** 外设与 **336/336 (100%)** 内部铜线锁定（`max Δxy=0.0 mil`），**33/33 (100%)** 布通，0 飞线，`format=0`、`ERC=0`、`drc_non_clearance=0`、`new_surgery_drc_clearance=0`、87 项 `0 CRITICAL`，美学评分 **`83.5`**；**开发板美学升级**：`STM32 → STM32F405RGT6`（`format=0, ERC=0, DRC=0, 0 CRITICAL / 0 WARNING, pixel_findings=0`，美学 **`92.7`**）与 `STM32 → ESP32-C3-WROOM-02D-N4`（`format=0, ERC=0, DRC=0, 0 CRITICAL / 0 WARNING, pixel_findings=0`，美学 **`88.7`**） | ✅ PASS |
| **Wave-2 五大深度工程防线 + 双独立红军对抗验签** | `tests/test_wave2_engineering_defenses.py`（13 组综合与红军回归） | MLCC 直流偏压与精准脚位替料、10kHz–500MHz PDN 反谐振与基础库优化、稳态 `T_J` 与 3D 机械锚点/OLED 悬挑避让、跨页原理图 4 语义规则、`.ioc`/`.dts`/`pins.h` 真实 `git apply` 补丁与固件约束联动、38 工具 Schema 100% 对齐 | Wave-2 阶段达成离线 **`307 passed, 27 skipped, 0 failed`**；双独立红军审计揪出的 18 项 P0 + 22 项 P1 物理/料号/语义/补丁缺陷全部就地根治并新增 3 组高对抗回归测试 | ✅ PASS |
| **Wave-3 / 3.5 架构瘦身、工程闭环补齐与双线红军终审（`P0=0, P1=0`）** | 全仓 **357 项测试** + `tests/test_code_health_guards.py` AST/pyflakes 守护 + 7 标签页 `rf-pilot showcase` + `rfpilot.rules.yaml` | 4 大老文件拆瘦至薄门面（≤ 92 行）+ `reshape_planner` 拆分（`2400→879L` + `reshape_executor 1686L`）且 100% 向后兼容、业务静默吞错 `38→0`、全仓 `pyflakes=0`、`tool_registry.py` 单一数据源 38/38 MCP/Agent/CLI 零漂移、7 大器件真值表零冲突、Wave-2→`reshape_planner` + `reshape-apply --firmware` 闭环、`model_transparency` 实测/假设分离、精简 `SKILL.md` (77L) + `references/`、双线独立红军 `P0=0, P1=0` | 全仓 **357 项测试主力机 `lceda-pro` 实机 `357 passed, 0 skipped, 0 failed`**（无客户端离线环境 `330 passed, 27 skipped, 0 failed`）；`lceda_cli.py` `4104→78L`、`layout_router.py` `4195→92L`、`parser.py` `3221→72L`、`cross_pkg_upgrade.py` `3168→64L`、`reshape_planner.py` `2400→879L`；业务静默 `except: pass` `38→0`；全仓 `pyflakes src tests = 0`；7 标签页零构建交互展示页（含板级铜皮 Before↔After SVG、跨页语义与团队宪章、STM32 固件 Pinmux/DMA `git apply` 彩色 Diff） | ✅ PASS |
| **官方客户端实机闭环（357 项全仓测试）** | 全部 5 个基准工程 + Wave-3/3.5 架构与闭环测试 + Wave-2 深度工程防线 + Wave-1 保孤岛换芯/开源美学蒸馏 + 三厂商通用换芯 + 15 块野生真板回归硬化 + 多模态看图审板 + V1/V2 Diff + 工作区拉取/自救提示 + 8 层总线时序/PMIC 审计与 `tune_bus_group_delay` + `lceda-pro v4.1.128+` | `.esch2`+`.epcb2` `format validate` 0 错、无头重铺铜保存成功、真机原生 `ERC + DRC` 验签通过、全部 27 项实机测试激活且全仓 `pytest` 0 失败 0 跳过 | 主力机 `lceda-pro` 实机全量 **`357 passed, 0 skipped, 0 failed`**（全部 27 项嘉立创EDA 实机测试 100% 激活通过；离线无客户端环境 `330 passed, 27 skipped, 0 failed`；含 Stage-2/Wave-1 `Gemini Neon (XHigh)` 终审及 Wave-2/Wave-3/Wave-3.5 双线独立红军对抗验签） | ✅ PASS |
| **主力机 Wave-2 / Wave-3 实机终审汇总（commit `707740b`）** | 全仓实机 `pytest` + `scripts/verify_live_reshape.py` + **15 块野生开源真板** + `rf-pilot showcase --out output/showcase_release` + 全局 Skill 同步 + `benchmarks/LEADERBOARD.md` | 27/27 实机 `lceda-pro` 测试全绿；`verify_live_reshape.py` 0 错；15 块野板 Wave-2/3 回归 0 崩溃 0 误报 `CRITICAL`；Showcase 2.0 `ok=true`；全局 Skill 逐字节一致；`LEADERBOARD.md` 按最终提交实机刷新 | ① 全量 `pytest` **`357 passed, 0 skipped, 0 failed`** + `verify_live_reshape.py` 100% PASS（`format=0`, `ERC=0`, `DRC=0`, `Connection Error=0`）；② **15/15 野生板零崩溃、0 误报 `CRITICAL`**（含 72 页 `x86_pc`、34 页 1,060 器件 `H610` 耗时 `28.34s → 19.41s`、8 层 497 器件 `RK3566` 耗时 `2.88s`），检出 **10 处真实 `MLCC_DC_BIAS_DERATING_CRITICAL`**，`rfpilot.rules.example.yaml` 验签通过；③ `rf-pilot showcase --out output/showcase_release` 7 标签页 Showcase 2.0 `ok=true`；④ 全局 `SKILL.md`（77L）+ `references/` 逐字节同步；⑤ `benchmarks/LEADERBOARD.md` 已在 `707740b` 由 Google Antigravity MCP 宿主真实实机重跑刷新 | ✅ PASS |
| **人机协同整板重塑与换芯实机脚本** | `scripts/verify_live_reshape.py`（`Lab1` 只读巡检 + `full_board_reshape_4layer` 隔离闭环 + 同封装 STM32 换芯 Case A/B） | `Lab1` 100% 只读零破坏；隔离闭环 `format validate`=0、原生 `ERC=0`、原生 `DRC clearance=0` & `Connection Error=0`；同封装换芯 `post_swap_verification.converged=True` | `Lab1` 只读零破坏巡检通过；`cases/full_board_reshape_4layer` 离线+实机验证 `format validate=0`、`ERC=0`、`DRC clearance=0`、`Connection Error=0`；同封装 `STM32F103->G431` 与 `UFQFPN-48->F411 VCAP` 均达成 `post_swap_verification.converged=True` | ✅ PASS |
| **8 层真实商业大板审计与核心锁区外科手术闭环** | 立创·泰山派 RK3566（6.7MB, 8层 `1.59mm`, 497器件, 16,761图元，**仅操作隔离副本 `output/rk3566_surgical_demo/`，原文件 SHA-256 零修改**） | 1 秒内完成 8 层总线皮秒审计 + 多路 PMIC 电源树/BGA 退耦审计；硬锁 5 大核心区（0 改动）完成耐压修复 + 异网换层缝合电容 + `ps` 蛇形调优；官方 `format validate` 0 新增报错且 8 层 Shapely 0 碰撞 | 总线审计耗时 **`0.57s`**，自动聚类 **16 组高速总线**（4×LPDDR4 Byte Lane/MIPI/HDMI/USB3 PASS；揪出 `LPDDR4_CA` / `RGMII_PHY_RX` 跨层速度陷阱、31 处双参考面跨分割、4 处 USB3 Via Stub 谐振 `27.9 GHz`）、抽出 **23 条 RK809-5/TCS4525 多级电源树**、29 路过孔阵列与 U20/U22 背面高频退耦（0 误报）；硬锁 5 大核心区（4,771 根线 / 721 颗孔 100% 哈希零改动）完成 `C258` 10V→25V 修复（`1→0`）、补放 2 颗 0402 100nF 异网换层缝合电容与 6/10mil 过孔（`4→2`）、`RGMII_PHY_RX` 皮秒调优 **`35.32→24.52 ps (PASS, -30.6%, min_clr=5.90 mil)`** 与 `EMMC_BUS` `135.01→121.84 ps (min_clr=6.89 mil)`，86 项预检 `53→49`，官方 `format validate` **新增 0 错（`8→8`）**、8 层 0 碰撞。**边界**：严禁重画 BGA/LPDDR4 核心扇出区 | ✅ PASS |
| **多厂商模型兼容性评测** | 同一代码版本 + Cases 1–3 | 接入并实测通过多家全球主流模型厂商，附完整可复现日志 | Google Antigravity MCP 宿主已在最终提交 `707740b` 上真实实机重跑通过并刷新 `benchmarks/LEADERBOARD.md`；其余多厂商批量评测持续推进中 | 🚧 进行中 |
| **物理仪器实测闭环** | 4 层 2.45GHz 对比打样板（VNA + SA） | 嘉立创打样前后对比板，实测 S11/S21 与频谱杂散对比验证 | 规划中（2027-01 打样实测） | 📋 计划中 |

---

## 四、快速开始与三大测试案例逐项复现说明

### 1. 环境安装（Python 3.11+）

```powershell
python -m venv .venv
.venv\Scripts\pip.exe install -e ".[dev]"
```

### 2. 运行全部自动化测试与一键全案总验收

```powershell
# 运行全部 357 项测试（主力机 lceda-pro 实机 357 passed, 0 skipped, 0 failed；无客户端离线环境 330 passed, 27 skipped, 0 failed；覆盖 Wave-3/3.5 AST+pyflakes 守护/团队规则本/7-Tab 离线交互展示页/固件补丁闭环、Wave-2 五大深度工程防线、Wave-1 保孤岛增量换芯与开源美学蒸馏、三厂商通用换芯、15 块野生真板回归硬化、多模态视觉审板、V1/V2 工程 Diff、8 层总线/PMIC 审计与 lceda-pro 实机闭环）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest -q

# 运行离线快速测试（无需启动桌面客户端）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest tests -k "not test_lceda_cli and not test_live_isolated and not test_r3_full_board_reshape" -v

# 若本机已安装嘉立创EDA专业版 v4.1.70+，运行实机闭环与重铺铜/ERC/DRC 测试
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m pytest tests\test_lceda_cli.py tests\test_lceda_live_sch_sync.py tests\test_full_reshape_e2e.py -v

# 一键批量验证 3 个可运行核心测试案例
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli verify-all --cases-dir cases --out output/verify_all

# 一键复现人机协同整板重塑实机闭环验证（Lab1 只读巡检 + Case 5 实机闭环 + STM32 同封装换芯二次迭代收敛）
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe scripts\verify_live_reshape.py --out output/live_reshape_verification
```

**`verify-all` 预期控制台输出：**
```text
[PASS] Case 1 (ESP32 2.45GHz 4L): Z0 69.16->50.0Ω, Corners [2, 0], ViaCov [11.8, 100.0], Score 41->100
[PASS] Case 2 (LoRa 868MHz Split-GND): Z0 73.96->50.0Ω, Corners [3, 0], ViaCov [20.0, 100.0], Score 14->90
[PASS] Case 3 (USB 90Ω Diff Pair): Zdiff 151.9->89.99Ω, MissingRetVia [2, 0], Score 45->100
```

### 3. 三个可运行测试案例的独立运行命令与预期结果

#### ▶ 案例 1：`cases/esp32_2g4_4layer`（4层 2.45GHz ESP32 Wi-Fi/BLE 射频馈线综合调优）
- **预设缺陷**：射频线 `RF_ANT` 误画为 `8 mil`（实测 CPWG 阻抗 `69.16 Ω`，严重失配）、存在 `2` 处 90° 直角拐弯、两侧 $\lambda_g/20$ 缝合地过孔覆盖率仅 `11.8%`、天线辐射区缺少禁铺铜 `PROHIBIT` 净空区。
- **独立运行命令**：
  ```powershell
  .venv\Scripts\python.exe -m rf_pilot.cli fix cases/esp32_2g4_4layer --net RF_ANT --freq-ghz 2.45 --stackup JLC04161H-7628 --out output/case1_fixed --native-drc
  ```
- **预期结果**：
  - 线宽自动调优至 `12.54 mil`，特性阻抗从 `69.16 Ω` 收敛至 **`50.00 Ω`**（误差 `0.0% <= 5%`）；
  - `2` 处 90° 拐角全部安全切为 45° 倒角（残留直角 `0` 处）；
  - 自动避让焊盘补打 `SUTURE` 缝合地过孔，覆盖率从 `11.8%` 提升至 **`100.0%`**，并写入天线 `PROHIBIT` 净空区；
  - 射频健康评分从 **`41` → `100`**；生成 `output/case1_fixed/report.html`；嘉立创EDA `format validate` 0 错误、重铺铜后原生 DRC **`totalErrors=0`（0 报错）**。

#### ▶ 案例 2：`cases/lora_subg_split_gnd`（4层 868MHz LoRa 跨分割 + 悬空 Stub + 并联匹配地孔修复）
- **预设缺陷**：空白 `LAYER_PHYS` 未声明叠层、L2 参考地平面被电源槽切开（**参考地跨分割**）、`6 mil` 细线（`73.96 Ω`）、`3` 处直角拐弯、存在悬空开路射频枝节 **Stub**、邻近 `SPI_CLK` 违反 3W 串扰间距、并联匹配元件接地焊盘缺少就近回流地过孔。
- **独立运行命令**：
  ```powershell
  .venv\Scripts\python.exe -m rf_pilot.cli fix cases/lora_subg_split_gnd --net LORA_RF --freq-ghz 0.868 --stackup JLC04161H-7628 --out output/case2_fixed --native-drc
  ```
- **预期结果**：
  - 诊断阶段 100% 检出未声明叠层、L2 参考地跨分割坐标段、3W 串扰、悬空 Stub 与并联接地寄生电感；
  - 自动安全剪除悬空射频 Stub（`1 → 0`），为并联匹配元件 GND 焊盘自动生成防撞接地过孔与 `12 mil` 短接铜带；
  - 阻抗从 `73.96 Ω` 收敛至 **`50.00 Ω`**，直角拐弯 `3 → 0`，缝合地孔覆盖率 `20.0% → 100.0%`；
  - 射频健康评分从 **`14` → `90`**（保留跨分割告警提醒工程师补修 L2 内电层割槽，绝不掩盖物理隐患）；生成 `output/case2_fixed/report.html`；真机重铺铜后原生 DRC **`totalErrors=0`（0 报错）**。

#### ▶ 案例 3：`cases/usb_hs_diff_4layer`（4层 USB 2.0 High-Speed 90Ω 耦合差分对调优）
- **预设缺陷**：`USB_DP / USB_DM` 线宽过细导致差分阻抗高达 `151.90 Ω`（偏离 `90 Ω` 达 `+68.8%`），且差分换层过孔旁缺少 `2` 组对称伴随回流地过孔。
- **独立运行命令**：
  ```powershell
  .venv\Scripts\python.exe -m rf_pilot.cli fix-diff cases/usb_hs_diff_4layer --pos USB_DP --neg USB_DM --zdiff 90 --stackup JLC04161H-7628 --out output/case3_fixed
  ```
- **预期结果**：
  - 保持耦合中心距不变安全调宽，差分阻抗从 `151.90 Ω` 收敛至 **`89.99 Ω`**（误差 `< 0.1%`），并输出含圆弧精确 P/N 等长偏斜（mil / ps）；
  - 自动在换层信号过孔旁补齐对称伴随回流地过孔（缺失回流孔 `2 → 0`）；
  - 差分健康评分从 **`45` → `100`**；生成 `output/case3_fixed/report.html`；真机重铺铜后原生 DRC **`totalErrors=0`（0 报错）**。

#### ▶ 案例 5：`cases/full_board_reshape_4layer`（4层开源全板多域重塑样板：0 飞线全绿 ERC/DRC 闭环）
- **预设多域复合缺陷**（可通过 `scripts/build_full_board_reshape_case.py` 确定性重建）：
  - **射频与天线净空**：`RF_ANT` 走线 `6 mil` 严重失配、含 2 处 90° 直角拐角、缺 $\lambda_g/20$ 缝合地孔、`ANT1` 与 `U1` 板载天线缺全层 `PROHIBIT` 净空区；
  - **供电安全与无障碍自动补容**：`+12V` 干路 `6 mil` 细脖子瓶颈、`C1` 在 `+12V` 上误贴 `10V` 电容（`CAP_VOLTAGE_OVERSTRESS` `P0_CRITICAL`）、`U1`/`U2` `3V3` 电源轨缺失 `100nF`/`10uF` 退耦与储能电容（旁留充足无障碍净空供自动短铜线直连 + `NORMAL` `GND` 过孔打入 L15 地铺铜）；
  - **基础库降本与豁免边界**：扩展库 `C2 (100nF)` / `R1 (10k)` 转基础库 `C14663` / `C25744`；RF/C0G `C3 (10pF)` 与 `L1 (3.9nH)`、跨封装 `C4 (0402 10uF)` 转 `MANUAL_REVIEW`；`DNP` `R2` 自动跳过；
  - **主控引脚冲突**：`U1` (`ESP32-S3-WROOM-1-N16R8`) 引脚 `#1 (GPIO36)` Octal PSRAM 冲突占用 `SPI_CS`，自动迁至安全空闲脚 `#3 (GPIO10)` 并保持铜网完整连通。
- **独立运行复现命令**：
  ```powershell
  # （可选）确定性重新生成标准样板工程
  $env:PYTHONPATH="src"; .\.venv\Scripts\python.exe scripts\build_full_board_reshape_case.py

  # 第 1 步：只读体检与四级重塑方案规划（生成 report_reshape_plan.html）
  $env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan cases/full_board_reshape_4layer --out output/case5_plan

  # 第 2 步：确认执行全部可自动项 + 官方 format validate / 原生 ERC / 重铺铜 + 原生 DRC
  $env:PYTHONPATH="src"; .\.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply cases/full_board_reshape_4layer `
    --plan output/case5_plan/reshape_plan.json `
    --approve RSH-001,RSH-002,RSH-003,RSH-004,RSH-005,RSH-006,RSH-007,RSH-008,RSH-009,RSH-010 `
    --confirm --erc-drc --out output/case5_applied
  ```
- **预期结果**：
  - 源工程与改版后 `output/case5_applied/patched_project` 的 `.esch2` / `.epcb2` `format validate` 均为 **`0` 错误**；
  - 官方原生原理图 **`ERC` `passed=True` (`error_count=0`)**；
  - 官方重铺铜后原生 PCB **`DRC` `passed=True`**、**`clearance_error_count=0`**、且 **`Connection Error=0`（`total_leaf_errors=0`，0 飞线全绿通过）**；同步产出 `bom_jlcpcb_smt.csv`、`board_pins.h`、`ECO.md` 与 `report_reshape_result.html`。

#### ▶ 条件变化、多轮自纠与异常边界处理演示命令
```powershell
# Case 4 高密度通道多轮自纠对照：首轮按 7628 厚介质修补因邻线仅距 9.6mil 被安全钳位在 7.2mil (~67Ω)；切换 JLC04161H-3313 薄介质后精准收敛至 50.0Ω 且原生 DRC 0 冲突
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/crowded_rf_self_heal_4layer --net RF_ANT --freq-ghz 2.45 --stackup JLC04161H-7628 --out output/case4_clamped
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/crowded_rf_self_heal_4layer --net RF_ANT --freq-ghz 2.45 --stackup JLC04161H-3313 --out output/case4_healed --native-drc

# 整板级综合修补 + 立创商城换料推荐 + 输出《ECO.md 工程变更单》、`bom_jlcpcb_smt.csv` 与单片机 `board_pins.h`（加 --live 可直接实时修改打开的嘉立创窗口）
.venv\Scripts\python.exe -m rf_pilot.cli fix-board cases/esp32_2g4_4layer --out output/board_eco

# 原理图 + PCB + 嘉立创 SMT 生产 BOM 表三端无损换料同步 + 官方原生 ERC & DRC 双重验签
.venv\Scripts\python.exe -m rf_pilot.cli sync-bom cases/esp32_2g4_4layer --set C1=C3038124:10uF:25V --erc-drc --out output/bom_sync

# 检索立创商城真实元器件 C 料号（优先嘉立创 SMT 基础库免换料费型号）
.venv\Scripts\python.exe -m rf_pilot.cli search-lcsc --value 10uF --package 0603 --min-voltage 25

# 异常拦截演示：不指定叠层直接诊断缺失 LAYER_PHYS 的 Case 2，引擎显式抛出 STACKUP_NOT_SPECIFIED 告警，拒绝静默瞎猜
.venv\Scripts\python.exe -m rf_pilot.cli diagnose cases/lora_subg_split_gnd --net LORA_RF --freq-ghz 0.868
```

### 4. 其他常用 CLI 命令（人机协同整板重塑、实时巡检、画布高亮、多模型评测）

```powershell
# 人机协同整板重塑：第1步只读生成四级方案与交互式确认页 report_reshape_plan.html（加 --live 可直连当前打开的嘉立创窗口，加 --target-mcu 可带入换芯评估）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan cases/esp32_2g4_4layer --out output/reshape_demo
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan <工程路径> --target-mcu cases/datasheets/STM32G431CBT6_datasheet.pdf --out output/swap_plan

# 解析本地芯片数据手册 (.pdf/.md/.json) 或直接报任意型号/立创 C 编号由嘉立创系统库自动拉取全引脚表+官方 PDF 融合解析
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet cases/datasheets/STM32G431CBT6_datasheet.pdf
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet STM32F407VET6
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet C5137636

# 独立评估主控换芯物理边界（L_crit 跃升、dB 插损、5V 非 FT、VCAP 碰撞、同/跨封装）并导出 board_pins_draft.h
.venv\Scripts\python.exe -m rf_pilot.cli mcu-swap <工程路径> --target cases/datasheets/STM32F411CEU6_VCAP_datasheet.md --header-out output/board_pins_draft.h

# 物理约束 PCB 器件挪位 + 自研 45° 多层 A* 布线（不加 --confirm 仅纯内存预演；加 --confirm --native-drc 落盘并跑嘉立创原生 DRC，加 --live 实时同步画布）
.venv\Scripts\python.exe -m rf_pilot.cli layout-route cases/full_board_reshape_4layer --move C2:560:290 --pull-near R1:U1:SPI_CS --nets SPI_CS,+12V,3V3 --confirm --native-drc --out output/layout_route_demo

# 双向电源拓扑顾问与子电路替换（12V->3.3V 过热 LDO 改 6 脚 Buck TPS54302DDCR，或反向 Buck 简化回低噪 LDO；不加 --confirm 仅只读预演）
.venv\Scripts\python.exe -m rf_pilot.cli power-swap cases/full_board_reshape_4layer --load-ma 500 --target TPS54302DDCR --confirm --out output/power_swap_demo

# 通信接口扩展与内联 ESD/TVS 防护（内联插装 USBLC6-2SC6 或扩出 120Ω 耦合 CAN/RS485 总线；不加 --confirm 仅只读预演）
.venv\Scripts\python.exe -m rf_pilot.cli expand-interface cases/full_board_reshape_4layer --bus CAN --confirm --out output/can_expand_demo

# 导出嘉立创生产包（Gerber ZIP + BOM + 坐标 + 工艺说明；--step 附带 3D 模型，--offline 不启动客户端也不出 Gerber）
.venv\Scripts\python.exe -m rf_pilot.cli export-mfg cases/full_board_reshape_4layer --step --out output/mfg_demo

# 2 层板一键升 4 层板（L15 GND + L17 PWR + JLC04161H-3313 叠层 + 50Ω 瘦身 + 板边地孔；不加 --confirm 仅只读预演）
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-4layer <2层板工程路径> --stackup JLC04161H-3313 --confirm --out output/upgrade_4l_demo

# 人机协同整板重塑：第2步带 --confirm 确认执行（支持 --approve / --reject / --set / --firmware 生成 git-apply 固件补丁 / --erc-drc / --live）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply cases/esp32_2g4_4layer --plan output/reshape_demo/reshape_plan.json --confirm --firmware path/to/pins.h --erc-drc --out output/reshape_applied

# 直接对当前打开的嘉立创EDA客户端窗口执行只读抓取、上电+阻容耐压防呆体检、射频/差分诊断与实时 DRC
.venv\Scripts\python.exe -m rf_pilot.cli inspect-live --out output/active_easyeda

# 遥控当前打开的嘉立创EDA窗口：把画布镜头缩放飞到指定问题器件/网络/坐标处，高亮选中并绘制无损雷达圈
.venv\Scripts\python.exe -m rf_pilot.cli highlight --designators U3,USB2 --nets "USB-D+,USB-D-" --location "639.1,-142.0" --message "RF-Pilot 已定位风险区域"

# 上电启动、R/L/C 耐压/漏参、PI/EMC 前置防呆体检（输出带全板坐标风险标号的 8 维 KPI SVG report.html）
.venv\Scripts\python.exe -m rf_pilot.cli preflight cases/esp32_2g4_4layer --out output/pf_esp32

# 提取整板结构化电路连接摘要（电源树、芯片引脚连接、含微带电长度的分布 ABCD 匹配、全板 R/L/C 与耐压清单）
.venv\Scripts\python.exe -m rf_pilot.cli digest cases/esp32_2g4_4layer

# 自动追踪板子里的匿名射频链（支持 IPEX/SMA -> π型匹配 -> 射频芯片）
.venv\Scripts\python.exe -m rf_pilot.cli trace-rf cases/esp32_2g4_4layer

# 多厂商大模型同版本兼容性自动跑分与排行榜生成（查看 12 家厂商就绪状态 / 批量执行）
.venv\Scripts\python.exe -m rf_pilot.cli bench --status
.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors configured --out benchmarks

# 多模态“人眼看图审板”与 1 轮版面自动精修（默认开启精修，加 --audit-only 为纯只读；导出原生高清原理图/PCB PNG + before_vs_after_closeup.png + report_visual_review.html）
.venv\Scripts\python.exe -m rf_pilot.cli visual-review cases/full_board_reshape_4layer --confirm --out output/visual_review_demo

# V1 vs V2 两版工程改版对比器（输出 BOM/换料费、引脚迁移、走线/皮秒时序、禁布区与 103 项风险消长双栏 HTML + 高清 PNG）
.venv\Scripts\python.exe -m rf_pilot.cli diff cases/full_board_reshape_4layer output/case5_applied/patched_project --out output/case5_diff

# Wave-2 深度工程防线 4 大新命令：供应链/MLCC 偏压替代、10kHz-500MHz PDN 阻抗、热阻与 3D MCAD、硬件↔固件引脚 DMA 补丁
.venv\Scripts\python.exe -m rf_pilot.cli find-alt AMS1117-3.3 --project cases/full_board_reshape_4layer
.venv\Scripts\python.exe -m rf_pilot.cli pdn-analyze cases/full_board_reshape_4layer --out output/wave2_pdn
.venv\Scripts\python.exe -m rf_pilot.cli thermal-mcad cases/full_board_reshape_4layer --out output/wave2_thermal
.venv\Scripts\python.exe -m rf_pilot.cli sync-fw path/to/project.ioc --migrations-json migrations.json --out output/wave2_fw

# Wave-4 高阶硬件工程 4 大新命令：踩坑记忆/自定义画像、实测波形归因、纯 Python MNA Bode/SPICE 仿真、反焊盘/散热过孔/DFM 执行器
.venv\Scripts\python.exe -m rf_pilot.cli pitfalls search --query "LM321 虚地 交越死区"
.venv\Scripts\python.exe -m rf_pilot.cli pitfalls list-profiles
.venv\Scripts\python.exe -m rf_pilot.cli diagnose-lab --project cases/esp32_2g4_4layer --touchstone demo.s2p --target-freq-ghz 2.45 --out output/wave4_lab
.venv\Scripts\python.exe -m rf_pilot.cli sim-bode --project <含滤波工程> --out output/wave4_bode
.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions thermal_vias,thermal_relief,polarity_silkscreen --confirm --out output/wave4_dfm

# 42/42 对称基础物理与工程查验命令 + 一键 8 标签页离线交互式评委展示页
.venv\Scripts\python.exe -m rf_pilot.cli inspect cases/esp32_2g4_4layer
.venv\Scripts\python.exe -m rf_pilot.cli list-stackups
.venv\Scripts\python.exe -m rf_pilot.cli calc-impedance --mode cpwg --z0 50 --stackup JLC04161H-7628
.venv\Scripts\python.exe -m rf_pilot.cli diagnose-diff cases/usb_hs_diff_4layer --pos USB_DP --neg USB_DM
.venv\Scripts\python.exe -m rf_pilot.cli validate-lceda cases/esp32_2g4_4layer
.venv\Scripts\python.exe -m rf_pilot.cli showcase --cases-dir cases --out output/showcase

# 从已登录的嘉立创EDA 客户端工作区列出工程或按名只读拉取到本地隔离目录
.venv\Scripts\python.exe -m rf_pilot.cli pull-project --list
.venv\Scripts\python.exe -m rf_pilot.cli pull-project "WIFI3" --out output/pulled_wifi3

# 一键环境自检与 MCP 客户端配置生成向导
.venv\Scripts\python.exe -m rf_pilot.cli init

# 启动标准 MCP Server（供 Google Antigravity / Claude Code / Cursor / Trae / 嘉立创官方 Agent 接入）
.venv\Scripts\python.exe -m rf_pilot.cli mcp
```

---

## 五、在 AI Agent 宿主中接入（MCP + Skill）

将以下配置加入宿主（如 Google Antigravity、Claude Code、Cursor）的 `mcp_config.json`，并加载本仓库的 [SKILL.md](SKILL.md)：

```json
{
  "mcpServers": {
    "rf-pilot-easyeda": {
      "command": "<你的项目路径>/.venv/Scripts/python.exe",
      "args": ["-m", "rf_pilot.cli", "mcp"],
      "env": {
        "PYTHONPATH": "<你的项目路径>/src"
      }
    }
  }
}
```

配置完成后，直接在对话框用自然语言下达指令即可，例如（更多场景模板见 [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)）：
> “帮我用 `plan_board_reshape` 对当前工程做全板体检并输出分级重塑方案，等我勾选确认后再联动执行。”

---

## 六、目录结构

```text
rf-pilot-easyeda/
├── benchmarks/                  # 多厂商大模型同版本评测排行榜 LEADERBOARD.md 与可复现日志
├── cases/                       # 5 个可复现基准测试工程 (.eprj3 / .epcb2) + datasheets/ 芯片数据手册库
│   └── full_board_reshape_4layer/ # Case 5：4层全板多域协同重塑标准样板 (ERC=0, DRC=0, Connection Error=0)
├── docs/
│   ├── assets/                  # 纯 Python 离线导出的真实 Case 5 PDN / 热力 3D MCAD / V1-V2 Diff 高清 PNG 预览图
│   ├── ENGINEER_PROMPTS.md      # 工程师大白话使用指南、可复制提示词模板与能力边界对照表
│   ├── AI_HANDOFF.md            # AI 跨平台无缝交接档案（含 Wave-1/2/3/4 全历程与主力机实机终审签收记录）
│   └── WAVE3_ITERATION_LOG.md   # Wave-3 多轮 6 维自评演进与双线独立红军对抗验签日志
├── references/                  # 渐进式低 Token 按需参考手册（tools_catalog.md / rules_and_physics.md / workflows.md）
├── scripts/
│   ├── build_full_board_reshape_case.py # Case 5 标准样板工程确定性生成脚本
│   └── verify_live_reshape.py   # lceda-pro --live 非破坏式巡检 + Case 5 实机闭环 + STM32 同封装换芯核验脚本
├── src/rf_pilot/
│   ├── data/                    # verified_parts.py（7 大嵌入式器件表）+ default_pitfalls.yaml + default_profiles.yaml + distilled_open_priors.json
│   ├── eprj3/                   # parser.py 薄门面 (72L) → pcb_reader.py / pcb_patcher.py / pcb_patcher_footprints.py + sch_parser.py
│   ├── physics/                 # 6 拓扑传输线阻抗/损耗引擎 + 嘉立创/Rogers 叠层材料库
│   ├── engine/                  # 113 项前置体检 + 6 项 PDN/固件规则（共 119 项）：含 Wave-4 七大核心模块（pitfall_memory / analog_dfm_audit / lab_diagnostics / circuit_sim / dfm_thermal_fixer / outline_geom / lcsc_pricing）、team_rules.py、wave2_reshape_bridge.py、reshape_planner + reshape_executor、Wave-2 五大模块、layout_router、cross_pkg_upgrade、self_heal.py 全局自愈门、mcu_contract.py 与 8 层总线/PMIC 审计
│   ├── eda/                     # lceda_cli.py 薄门面 (78L) → lceda_bridge / lceda_drc / lceda_lcsc / lceda_live_canvas / lceda_live_sch / lceda_live_sch_js + workspace_pull.py
│   ├── report/                  # 射频/差分/防呆 SVG 报告、report_reshape_plan.html 与 8 标签页零构建交互展示页 (showcase_report + showcase_demos + showcase_wave4)
│   ├── agent/                   # 12 厂商 OpenAI 兼容适配层、由 tool_registry.py 自动驱动的 ReAct Orchestrator (272L) 与 recovery_hints.py
│   ├── tool_registry.py         # 42 个工具单一真值注册中心（MCP / Orchestrator / 42/42 CLI 零漂移）
│   ├── mcp_server.py            # 标准 MCP Server（42 个确定性工具 + 结构化 recovery_hint + 宿主调用自动留痕）
│   └── cli.py                   # rf-pilot 命令行入口（42/42 全对称子命令 + 8-Tab showcase / init / verify-all / bench）
├── tests/                       # 418 项测试（主力机 lceda-pro 实机 418 passed, 0 skipped, 0 failed）：含全仓 pyflakes=0 & AST 代码健康守护 (test_code_health_guards.py)、Wave-4 全部 14 项能力与野板/红军回归、Wave-2/3/3.5 闭环、Wave-1 保孤岛与开源美学蒸馏、三厂商通用换芯、20 块野生真板回归硬化、多模态视觉审板、V1/V2 Diff 与 lceda-pro 实机测试
├── rfpilot.rules.example.yaml   # 项目/团队级硬件规范记忆模板（禁封/板厂红线/白黑名单/丝印/热上限/engineer_profile）
├── SKILL.md                     # 精简低 Token Agent Skill 操作手册（83 行 + 42 工具意图路由表 + references/ 索引）
└── vendors.example.yaml         # 多厂商模型配置模板（不含密钥）
```

---

## 七、现有限制（Known Limitations）

为方便评委与工程师客观评估工具能力边界，当前版本存在以下已知限制：

1. **离线“裸单文件 `.epcb2`”的外部封装焊盘依赖**：当输入完整 `.eprj3` 工程目录、`.epru`/`.epro2` 工程包或使用 `inspect_active_easyeda` 在线直连时，引擎可 100% 展开焊盘几何与原理图属性；若仅单独拷贝了脱离 `library/*.elib2` 外部库的单个 `.epcb2` 文件，离线模式下无法获取外部封装焊盘多边形（但仍可通过走线、过孔、`PAD_NET` 及标准 MPN 料号完成阻抗、射频链与阻容耐压核验）。
2. **准静态电磁模型与分布 ABCD 矩阵的频段边界**：内置 6 拓扑传输线色散公式与级联微带 ABCD 矩阵面向常见板级射频与高速数字频段（`DC ~ 12 GHz` 准 TEM 主模），不能替代毫米波（`> 24 GHz`）、腔体谐振或 3D 天线远场辐射方向图的全波三维电磁仿真（如 HFSS / CST）。
3. **自动改板与自研布局布线的规模边界**：当前确定性重塑与修补器已支持单端射频与耦合差分走线的碰撞安全调宽、防撞 45° 倒角、悬空 Stub 剪除、缝合地孔/换层回流地孔/并联匹配地孔/板边屏蔽地孔补打、无线模组板载天线全层禁布区挖空、细电源干路防撞加粗、**电源 `POUR` 铺铜整形裁切与实机重铺铜**、**原理图增补阻容/连线/新增电容就近短铜线与 `NORMAL` 地孔直连（`Connection Error = 0`）/安全 GPIO 跨端重映射（含 `board_pins.h` 与 `ECO.md`）**、**同封装主控换芯联动改版与 `post_swap_verification` 二次迭代复验**、**通用单片 `LDO ↔ Buck/Boost DCDC` 双向电源拓扑替换（含热功耗选型、精确 E24 分压、屏蔽电感、异步肖特基二极管与低热回路单层 SW 布线）**、**内联 ESD/TVS 防护、`120Ω` CAN/RS485 接口扩展与 2 层板一键升 4 层板**、**中小型开发板跨架构主控升级重绘（含单一约束中心、耦合差分 45° 蛇形等长、丝印自动避让与全分支 3 阶段自动返工闭环）**，以及**【原理图 `.esch2` + PCB `.epcb2` + 嘉立创 SMT 生产 BOM 表】三端属性无损联动回写与原生 `ERC + DRC` 验签**；对于 **多相外置 MOS 开关电源 / 多路 PMIC（如 RK809/AXP 系列）/ 强电隔离 AC-DC（如反激/PFC/LLC）**、**未知基准电压 `Vref` 的可调开关电源（强制 `NEEDS_VREF_CONFIRMATION` 绝不猜测）**、**跨封装扩焊盘**，以及 **500+ 器件 8 层 DDR4/BGA 复杂商业主板的全板跨封装自动布局布线**，系统严守工程安全底线，输出分级 `MANUAL_REVIEW` 检查清单、引脚迁移表、`board_pins_draft.h` 与 `ECO.md` 改版建议，绝不越权乱改（详见 [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md) 边界对照表）。
4. **桌面客户端实机闭环的环境要求**：`validate_with_lceda`（无头重铺铜与官方原生 DRC）、`inspect_active_easyeda`、`highlight_in_easyeda` 与 `execute_board_reshape(..., apply_to_live_easyeda=True)` 需本机已安装 **嘉立创EDA 专业版客户端（v4.1.70+）**；在无图形桌面的纯服务器 CI 环境中，引擎自动切换至内置 Shapely 离线几何安全 DRC 与离线测试套件运行。

---

## License

MIT License — 详见 [LICENSE](LICENSE)。  
参赛话题：`#嘉立创EDA AI生态热身赛`
