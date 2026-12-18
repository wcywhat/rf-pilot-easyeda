# RF-Pilot for EasyEDA

> **嘉立创EDA「AI驱动硬件开发—工具生态热身赛」参赛作品（AI Agent 赛道）**  
> 面向 2/4/6/8 层射频与高速 PCB 的**电磁感知诊断 + 碰撞安全 `.eprj3`/`.epcb2` 调优 + 嘉立创EDA 官方原生重铺铜与 DRC 闭环** AI Agent。

---

## 一、项目背景与核心痛点

在射频（Wi-Fi / BLE / LoRa / GNSS）与高速（USB / MIPI / HDMI）PCB 设计中，普通通用大模型直接修改 PCB 存在三大硬伤：
1. **不懂真实电磁场物理**：容易凭空估算错误线宽，忽略真实同层共面间距 $G(x)$、频率色散、介质高度 $H$ 与介电常数 $\varepsilon_r$；
2. **看不懂 `.epcb2` V3 底层结构**：直接改文件极易破坏追加日志的 `ticket` 一致性，或打出的缝合过孔/调宽走线撞上器件焊盘导致满屏 DRC 报错；
3. **缺少原生软件闭环**：离线脚本改完线宽后未触发嘉立创EDA 重新铺铜（Repour）与原生 DRC 终审，无法保证真实可打样。

**RF-Pilot for EasyEDA** 采用 **「确定性电磁物理与几何引擎（Python） + 标准化 MCP / Skill + 多厂商 AI Agent 编排」** 架构：
- **所有精确计算、空间碰撞避让和文件安全写回**交给确定性 Python 工具完成（零幻觉、可复现）；
- **意图理解、匿名射频链追踪、叠层确认与原生 DRC 报错自纠迭代**交给 AI Agent 自主编排，并天然兼容 **Google Antigravity、Claude Code、Cursor、Trae、嘉立创官方 Agent** 及全球主流大模型厂商。

---

## 二、核心能力一览

### 1. 底层 `.epcb2` V3 解析与安全补丁引擎（`src/rf_pilot/eprj3/`）
- 完整支持嘉立创EDA V3 追加日志压缩回放（`(type, id, max ticket)`、`|||` 删除回放、LF 换行符与文件尾保护）；
- 支持 `LINE` 直线与 **`ARC` 圆弧导线**（精确圆弧长度、折线几何与调宽补丁）；
- 支持 `DEVICE` → `FOOTPRINT` → `PAD` + `PAD_NET` 世界坐标焊盘展开（旋转/底层镜像），保证改线打孔不撞异网 SMD 焊盘；
- 自动兼容嘉立创EDA v4.1 `POURED.pourFill` 的 `10 mil` 单位归一化与 `LAYER_PHYS.zIndex` 物理叠层排序；
- 追加写入 100% 符合 `lceda-pro v4.1.128` 规范的 `SUTURE` 缝合过孔与 `PROHIBIT` 净空区（`format validate` 0 新增报错）。

### 2. TXLINE 级 6 拓扑阻抗与损耗求解器（`src/rf_pilot/physics/`）
- 内置 **6 种传输线物理求解器**：微带线（Hammerstad-Jensen + Kirschning-Jansen 频率色散）、带状线（Wheeler 1978）、无地共面波导 CPW（Gauss AGM 椭圆积分）、接地共面波导 CPWG（Ghione-Naldi + 侧壁电容修正）、耦合微带差分对（Kirschning-Jansen 1984）、耦合带状线差分对（Cohn）；
- 同步计算导体/介质插入损耗（dB/cm）、电长度（°）、$\lambda_g/20$ 缝合过孔最大间距；
- 内置嘉立创官方 2/4/6/8 层（1.6mm / 1.2mm / 1.0mm）及 Rogers RO4350B / RO4003C / RT5880 / F4BM-220 叠层材料库，并在 `.epcb2` 缺失 `LAYER_PHYS` 时显式告警，绝不静默瞎猜。

### 3. 10 项射频体检 + Stub 剪除 / 匹配地孔 + 高速差分对 + 前置防呆（`src/rf_pilot/engine/`）
- **10 项确定性射频体检与安全修补**：实测同层间隙 $G(x)$ 自动判别 CPWG/微带线（含短引脚扇出豁免）、L2 参考地跨分割、90°/锐角拐弯（自动过滤 `<15°` 折返微线段）、$\lambda_g/20$ 缝合过孔覆盖率、天线辐射净空区 `REGION`、叠层未声明告警、3W/3H 邻线串扰隔离、**悬空 T 型射频枝节 Stub 检测与自动安全剪除**、换层信号孔伴随回流地孔补齐、**并联匹配器件 GND 焊盘就近防撞地过孔与短接铜带自动生成**；
- **高速差分对（90Ω / 100Ω）诊断与调优**：中位数耦合间距测量、$Z_{\text{diff}}$ 保持中心距防碰撞调宽、含圆弧精确 P/N 等长偏斜（mil / ps）、对称回流地过孔自动补齐与**单文件 SVG 前后对比 `report.html`**；
- **自动顺藤摸瓜发现射频链（`trace_rf_chain`）**：从天线座（`IPEX`/`SMA`/`ANT`）穿过 π/T 型匹配元件自动追踪到射频芯片（`AP6212`/`ESP32`/`SX1262`/`ERA-3SM+`/`MAX2750`/`ADE-25MH+` 等），自动区分“高频射频链”与“低频模拟链（运放/DAC）”；
- **上电启动、致命走线与 PI/EMC 前置签核（`preflight_check` + `pi_emc.py`）**：基于 2D+跨层铜皮连通性并查集、最大瓶颈容量图算法、内嵌 `SYMBOL` 官方引脚表与几何距离，100% 确定性检查：未连通断路/飞线、正电源脚悬空或对地短路、LDO 输入输出滤波、芯片供电脚就近退耦电容距离、晶振过长/下方穿线、主控 `EN`/`NRST` 死锁、USB `D+/D-` 极性接反、Type-C `CC1/CC2` 漏下拉或共用电阻、串口 `TX-TX` 撞车、**`ESP32-WROOM` 等无线模组板载 PCB 天线全层净空入侵**，以及 **4 项实用 PI/EMC 规则**（**IPC-2152 电源干路细脖子/过孔载流瓶颈**、**DC-DC 开关电源 `SW` 动点与高频热回路面积 $\text{mm}^2$ 审计**、**接口 ESD/TVS 走线先后顺序与 T 型分叉 Stub 最短路检查**、**板边高速/射频辐射与板边 GND 屏蔽过孔栅栏检查及自动补孔**），并输出**带真实圆角板框与全板坐标风险标号的 SVG `report.html`**。

### 4. 嘉立创EDA 官方客户端实机闭环与活跃窗口只读直连（`src/rf_pilot/eda/lceda_cli.py`）
- **活跃窗口一键只读巡检（`inspect_active_easyeda` / `rf-pilot inspect-live`）**：无需手工导出文件，直接连上用户当前打开的嘉立创EDA 客户端窗口，只读抓取实时画布与内嵌器件库，一键输出前置防呆 SVG 报告、射频链/差分对诊断及实时原生 DRC 结果；
- **无头重铺铜与原生 DRC 终审闭环**：自动定位本机 `lceda-pro`（v4.1.70+），依次执行官方 `format validate` → 无头模式调用 `eda.pcb_PrimitivePour.rebuildAllCopperRegions()` 重新铺铜 + `save()` → 执行原生 `eda.pcb_Drc.check(true, false, true)` 并将嵌套报错树归类统计。

### 5. 标准 MCP Server（11 个工具）+ 多厂商模型同版本跑分套件（`rf-pilot bench`）
- 暴露 11 个标准 MCP 工具：`inspect_active_easyeda`、`inspect_project`、`preflight_check`、`trace_rf_chain`、`list_stackups`、`calculate_impedance`、`diagnose_rf_pcb`、`apply_rf_fix`、`diagnose_diff_pair`、`apply_diff_pair_fix`、`validate_with_lceda`；
- 已在 **Google Antigravity** 宿主实机接入并通过端到端自动诊断修复验证；内置零第三方 HTTP 依赖的 12 家全球主流厂商 OpenAI 兼容适配层与 **`rf-pilot bench` 批量评测套件**，支持同一 Git Commit 对 Cases 1–3 自动跑分、归档 `trace.jsonl` / `run_record.json` 并生成 [benchmarks/LEADERBOARD.md](benchmarks/LEADERBOARD.md)。

---

## 三、目标验收表（量化验收指标）

| 验收维度 | 测试样例 / 对象 | 量化通过标准 | 当前实测结果 | 状态 |
| :--- | :--- | :--- | :--- | :--- |
| **Case 1：4层 2.45GHz ESP32 射频板** | `cases/esp32_2g4_4layer` | 阻抗误差 ≤ 5%、90° 拐角 = 0、缝合孔覆盖率 ≥ 90%、具备天线净空、格式校验 = 0 错、原生 DRC = 0 错 | `Z0: 69.16 → 50.0Ω`、拐角 `2 → 0`、过孔覆盖 `11.8% → 100%`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `41 → 100` | ✅ PASS |
| **Case 2：4层 868MHz LoRa 跨分割板** | `cases/lora_subg_split_gnd` | 检出跨分割/3W串扰/Stub/并联电感/叠层缺失；剪除 Stub、补匹配地孔、调优至 50Ω±5%、拐角=0、覆盖≥90%、原生 DRC=0 | `Z0: 73.96 → 50.0Ω`、Stub `1 → 0`、拐角 `3 → 0`、过孔覆盖 `20% → 100%`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `14 → 90` | ✅ PASS |
| **Case 3：4层 USB 90Ω 差分板** | `cases/usb_hs_diff_4layer` | 差分阻抗 90Ω±10%、补齐全部漏回流地过孔（=0）、格式校验 = 0 错、原生 DRC = 0 错 | `Zdiff: 151.9 → 89.99Ω`、漏回流孔 `2 → 0`、格式校验 `0` 错、真机原生 DRC **`0` 报错（全绿）**、评分 `45 → 100` | ✅ PASS |
| **官方客户端实机闭环** | 全部 3 个基准工程 + 活跃窗口直连 + `lceda-pro v4.1.128` | `format validate` 0 错误 0 警告、无头重铺铜保存成功、全部 3 案真机原生 DRC = 0 报错 | 全部通过（45 项测试全绿，含 `lceda-pro` 实机、PI/EMC 与多厂商跑分测试） | ✅ PASS |
| **8 层真实商业大板压测** | 立创·泰山派 RK3566（6.7MB, 8层, 497器件, 5339条弧线） | 1 秒内完成扫描；自动发现匿名 Wi-Fi 射频链；USB 差分与 Wi-Fi 阻抗/等长解析准确无误报 | `0.006s` 发现 `BWIPX <-> $23N14128 -> $23N14149 <-> AP6212`；Wi-Fi `50.64Ω`；USB `88.84Ω` / 偏斜 `4.4mil`（耗时 `0.63s`） | ✅ PASS |
| **多厂商模型兼容性评测** | 同一代码版本 + Cases 1–3 | 接入并实测通过多家全球主流模型厂商，附完整可复现日志 | Google Antigravity 宿主实测通过；多厂商批量评测持续推进中 | 🚧 进行中 |
| **物理仪器实测闭环** | 4 层 2.45GHz 对比打样板（VNA + SA） | 嘉立创打样前后对比板，实测 S11/S21 与频谱杂散对比验证 | 规划中（2027-01 打样实测） | 📋 计划中 |

---

## 四、快速开始

### 1. 环境安装（Python 3.11+）

```powershell
python -m venv .venv
.venv\Scripts\pip.exe install -e ".[dev]"
```

### 2. 运行全部自动化测试与三大核心基准验收

```powershell
# 运行单元测试与集成测试（29 项快速测试）
.venv\Scripts\pytest.exe tests -k "not test_lceda_cli" -v

# 若本机已安装嘉立创EDA专业版 v4.1.70+，运行官方 CLI 实机闭环测试
.venv\Scripts\pytest.exe tests\test_lceda_cli.py -v

# 一键验证 3 个可复现核心测试案例
.venv\Scripts\python.exe -m rf_pilot.cli verify-all --cases-dir cases --out output/verify_all
```

### 3. 常用 CLI 命令

```powershell
# 直接对当前打开的嘉立创EDA客户端窗口执行只读抓取、上电防呆体检、射频/差分诊断与实时 DRC
.venv\Scripts\python.exe -m rf_pilot.cli inspect-live --out output/active_easyeda

# 上电启动与致命走线前置防呆体检（自动输出带全板坐标标号的 SVG report.html）
.venv\Scripts\python.exe -m rf_pilot.cli preflight cases/esp32_2g4_4layer --out output/pf_esp32

# 自动追踪板子里的匿名射频链（支持 IPEX/SMA -> π型匹配 -> 射频芯片）
.venv\Scripts\python.exe -m rf_pilot.cli trace-rf cases/esp32_2g4_4layer

# 单端射频诊断 + 安全自动修补（含 Stub 剪除/匹配地孔）+ 生成交互式前后对比 report.html
.venv\Scripts\python.exe -m rf_pilot.cli fix cases/lora_subg_split_gnd --net LORA_RF --freq-ghz 0.868 --stackup JLC04161H-7628 --out output/lora_fixed

# 高速差分对诊断与优化（90Ω USB，自动生成前后对比 SVG report.html）
.venv\Scripts\python.exe -m rf_pilot.cli fix-diff cases/usb_hs_diff_4layer --pos USB_DP --neg USB_DM --zdiff 90 --stackup JLC04161H-7628 --out output/usb_fixed

# 多厂商大模型同版本兼容性自动跑分与排行榜生成（查看 12 家厂商就绪状态 / 批量执行）
.venv\Scripts\python.exe -m rf_pilot.cli bench --status
.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors configured --out benchmarks

# 启动标准 MCP Server（供 Google Antigravity / Claude Code / Cursor / Trae 接入）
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

配置完成后，直接在对话框用自然语言下达指令即可，例如：
> “帮我用 RF-Pilot 检查并修复 `cases/lora_subg_split_gnd` 这块 868MHz LoRa 4层板，按嘉立创 7628 叠层修到 50Ω，并生成对比报告。”

---

## 六、目录结构

```text
rf-pilot-easyeda/
├── benchmarks/                  # 多厂商大模型同版本评测排行榜 LEADERBOARD.md 与可复现日志
├── cases/                       # 3 个可复现核心测试工程 (.eprj3 / .epcb2)
├── src/rf_pilot/
│   ├── eprj3/                   # .epcb2/.epru/.epro2 解析器、ARC/多边形几何转换、安全补丁器
│   ├── physics/                 # 6 拓扑传输线阻抗/损耗引擎 + 嘉立创/Rogers 叠层材料库
│   ├── engine/                  # 10 项射频体检、Stub剪除/防撞修补、差分优化、前置防呆、射频链发现
│   ├── eda/                     # 嘉立创EDA 官方 lceda-pro 活跃窗口抓取、无头重铺铜与原生 DRC 闭环
│   ├── report/                  # 单端射频 / 高速差分 / 上电防呆零依赖 SVG HTML 报告生成器
│   ├── agent/                   # 12 厂商 OpenAI 兼容适配层、ReAct 自纠编排与批量跑分套件
│   ├── mcp_server.py            # 标准 MCP Server（11 个确定性工具）
│   └── cli.py                   # rf-pilot 命令行入口
├── tests/                       # 45 项单元、PI/EMC、集成与官方 lceda-pro 实机测试
├── SKILL.md                     # Agent Skill 标准操作手册
└── vendors.example.yaml         # 多厂商模型配置模板（不含密钥）
```

## License

MIT License — 详见 [LICENSE](LICENSE)。
