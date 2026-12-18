# RF-Pilot for EasyEDA 工程师实战指南与大白话提示词手册（AI 辅助工程改版）

> **一句话看懂怎么用**：把 `rf-pilot-easyeda` 当成一个**会算电磁物理、懂立创基础库、但动手改板前必须先让你点头**的硬件助理。  
> 完整流程永远是三步：**① 只读体检出分级方案（不改原文件） → ② 你勾选条目、微调料号或引脚参数 → ③ 你明确确认后，再联动改原理图、PCB、嘉立创 SMT BOM 并跑官方 ERC/DRC 核验。**

---

## 一、核心工作流：60+ 项体检 → 分级重塑方案 → 勾选改参 → 确认执行

系统内置 **73 条确定性排雷规则代码**（覆盖连通性、上电与电源耐压、LDO/DC-DC 参数、主控引脚冲突、射频/差分对、多域接地、SI/PI/EMC）以及 **71 颗离线已验证立创商城器件目录（含 68 颗嘉立创 SMT 基础库 Basic Part，支持在线查嘉立创系统库补充）**。

调用 `plan_board_reshape`（或 `rf-pilot reshape-plan`）后，所有问题与改版建议会按风险与边界分成四级：

| 分级 | 含义（大白话） | 默认勾选 | 系统行为 |
| :--- | :--- | :---: | :--- |
| **`P0_CRITICAL`** | **致命排雷**：不改可能上电冒烟、断路、烧录死机或天线被屏蔽 | ✅ 默认勾选 | 确认后自动执行 |
| **`P1_RECOMMENDED`** | **工程升规**：电源余量加固、补退耦、射频 50Ω/差分 90Ω、扩接口安全分配 | ✅ 默认勾选 | 确认后自动执行（可取消） |
| **`P2_OPTIMIZE`** | **降本换料**：把扩展库阻容换成同封装嘉立创 SMT 基础库（省 3 元/种换料费） | ⬜ 默认不选 | 怕动你原有指定料号，需你明确勾选才改 |
| **`MANUAL_REVIEW`** | **人工边界项**：LDO 换 Buck、跨封装扩焊盘、RF/C0G 电容、零空闲 GPIO 等 | 🚫 不可自动 | **只给排查方案与参考料号，绝不越权自动改板** |

### 🔒 硬性安全门禁（防止 AI 擅自改板）
1. **未确认绝不动手**：调用 `execute_board_reshape` 时，`confirmed` 必须是布尔值 `True`（传 `False`、`"true"`、`1` 或不加 CLI `--confirm` 一律返回 `CONFIRMATION_REQUIRED`，零文件修改、零客户端写入）。
2. **防过期防篡改**：方案自带 12 位 `plan_hash` 和源工程 `source_fingerprint`。如果你在看方案期间自己手动改了原理图或 PCB，执行时会立刻拦截并提示 `STALE_SOURCE_MISMATCH`，防止旧方案覆盖你的新改动。
3. **跨窗口防串台**：实机同步时绑定 `live_session_id` 和 `source_pcb_uuid`，防止把针对工程 A 的修改误写入你开着的另一个窗口（如 `Lab1`）。

### 📋 提示词模板 1：整板体检 + 分级提案 + 确认执行（两轮对话）

**第 1 轮（让 AI 只读体检并出方案，先别改板）：**
```text
帮我用 plan_board_reshape 对工程 `<工程路径，例如 cases/esp32_2g4_4layer>` 做一次全板体检和整板重塑规划（结果输出到 output/reshape_plan）。
请按 P0 致命、P1 推荐、P2 降本、人工核对 四个级别，用大白话告诉我：
1. 哪些条目必须改、改什么、为什么要改；
2. 哪些条目有可调参数（比如料号、线宽、目标引脚）；
3. 哪些属于人工核对边界项，你不会自动改。
生成方案后立刻停下来等我确认，在我明确回复确认前不要调用 execute_board_reshape 改动任何文件。
```

**第 2 轮（审阅 `report_reshape_plan.html` 或清单后，勾选/改参并确认执行）：**
```text
我已核对方案（plan_hash=<粘贴plan_hash>），确认执行以下修改：
- 执行全部 P0 和 P1 条目，并额外勾选 P2 降本条目 `RSH-005, RSH-006`；
- 跳过 `RSH-003`；
- 把 `RSH-005` 的替换料号改成 `C96446`（其他参数保持不变）。
请调用 execute_board_reshape（confirmed=true），同时输出原理图、PCB、bom_jlcpcb_smt.csv、board_pins.h 和 ECO.md，并跑完格式校验与原生 ERC/DRC 核验。
```

**对应 CLI 命令：**
```powershell
# 1. 生成交互式 HTML 确认单 (report_reshape_plan.html) 与 JSON/MD 清单
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan cases/esp32_2g4_4layer --out output/reshape_demo

# 2. 工程师打开 output/reshape_demo/report_reshape_plan.html 勾选/改参后，复制或手写命令确认执行
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply cases/esp32_2g4_4layer `
  --plan output/reshape_demo/reshape_plan.json `
  --approve RSH-001,RSH-002,RSH-005 `
  --set RSH-005.lcsc_id=C96446 `
  --confirm --erc-drc --out output/reshape_applied
```

---

## 二、场景 A：全板扩展库换嘉立创 SMT 基础库降本

### 它帮你做什么（大白话）
遍历板子上所有**实际贴片**的器件（自动跳过标了 `DNP` / `NC` / `Add into BOM=no` 的空贴位），把用了**扩展库（Extended Part）**或漏填料号的普通阻容，匹配为**同封装、同阻容值、满足耐压余量**的嘉立创 SMT **基础库（Basic Part）**，帮你省掉 3 元/种的换料费，并三端同步写回原理图 `.esch2`、PCB `.epcb2` 和可上传下单的 `bom_jlcpcb_smt.csv`。

### 三条铁律保护（不会瞎换）
1. **供电安全优先**：如果同一颗电容同时被“供电升规”判了耐压不足（比如 12V 轨用了 6.3V 电容），由供电升规接管升级为 ≥25V 型号，降本引擎**绝不会把它降回低耐压基础库**；电容耐压下限按 `max(原耐压, 1.5 × 所在电源轨电压, 供电升规要求)` 卡死。
2. **射频与精密器件豁免**：只要器件在**射频匹配链路上**、介质标了 `C0G`/`NP0`、容值 `< 100pF`、电阻精度 `≤ 1%`、或属于 `nH` 级高频电感，即使基础库有相近规格也**绝不自动替换**，一律放入 `MANUAL_REVIEW` 提醒你核对介质损耗（Q 值）和温漂。
3. **跨封装不偷换**：比如 `0402 10uF 25V` 在基础库没有同封装现货、只有 `0603` 基础库（如 `C96446`），系统会**直接标红提示 `package_change_required=True` 并转入 `MANUAL_REVIEW`**，绝不会出现“BOM 改成了 0603、PCB 焊盘还是 0402”的贴片事故。

### 📋 提示词模板 2：全板基础库降本换料
```text
帮我只对工程 `<工程路径>` 做一次“嘉立创 SMT 基础库降本换型”分析（仅聚焦 cost_down，不自动改任何文件）。
要求：
1. 统计当前有多少颗基础库、扩展库、缺料号器件，自动跳过 DNP 空贴件；
2. 列出可安全同封装替换成 Basic Part 的 P2 清单（含原/新 C 料号、规格、耐压）；
3. 射频链、C0G/NP0、<100pF、<=1% 精密电阻以及需要改封装的器件全部单独列在人工核对区，绝不静默替换；
4. 给我确认后，我再让你同步回写原理图、PCB 和 bom_jlcpcb_smt.csv。
```

**对应 CLI 命令：**
```powershell
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan <工程路径> --goals cost_down --out output/cost_down_plan
```

---

## 三、场景 B：供电升规改版（补电容 / 升耐压 / 加宽电源 / 重塑铺铜）

### 它能自动做什么
1. **电容耐压防爆升级**：检出 `CAP_VOLTAGE_OVERSTRESS` / `CAP_VOLTAGE_DERATING_INSUFFICIENT` 后，同封装三端同步升级为高耐压料号（如 `10uF 6.3V -> 10uF 25V C96446`）。
2. **原理图 + PCB 同步补增退耦/储能电容**：检出 `LDO_MISSING_CAP`、`LDO_OUTPUT_BULK_CAP_MISSING`、`MISSING_DECOUPLING_CAP`、`DCDC_MISSING_HOT_LOOP_CAP` 时，自动在**原理图新增电容元件并连好 `WIRE`/`ATTR(NET)`**，同时在 **PCB 芯片附近空白安全区放置对应封装焊盘与 `PAD_NET` 飞线**（保留 `Unique ID` 一一对应），并同步写进 BOM。
   - *诚实提示*：PCB 端新增电容会先落下不碰撞的焊盘并带网络飞线，方便你后续按实际布局就近拉短线打过孔接电源/地。
3. **小电容/错单位修复**：把退耦误用的 `pF` 电容三端升为 `100nF`，把 DC-DC 功率电感误标 `nH` 提醒/修正为 `μH` 级，把电源干路误串高阻替换为 `0Ω` 跨接电阻。
4. **FB 反馈分压保护**：只有**芯片基准电压 `Vref` 明确已知**（如内置表含 `TPS54302`/`LM1117`/`AMS1117-ADJ`/`MP1584`/`SY8088` 等）或**上下电阻明显贴反**时，才给自动对调/修正方案；未知 `Vref` 绝不瞎猜阻值，直接转 `MANUAL_REVIEW`。
5. **电源走线、过孔与铺铜重塑**：
   - `POWER_TRUNK_NECKDOWN`：沿线测算周边异网安全距离后防撞加粗电源主干；
   - `POWER_VIA_CURRENT_BOTTLENECK`：在安全净空区并联补打 `NORMAL` 标准电源过孔；
   - `pcb_pour_reshape`：自动裁切越出板框或撞入天线 `PROHIBIT` 区的电源 `POUR` 铺铜（并清除旧 `POURED` 缓存），或按需扩展/新增指定电源层铺铜，接入实机时自动执行重铺铜。

### 🧱 真实能力边界：LDO 换开关 Buck（只给清单，不乱连芯片）
如果你在需求里想把 **3 脚线性稳压器（如 `AMS1117 SOT-223`）换成 6 脚同步降压开关电源（如 `TPS54302DDCR`）**，这属于**跨封装、跨电路拓扑结构改版**（必须新增功率电感、BOOT 自举电容、FB 反馈分压电阻、重新控制 `SW` 高频热回路面积）。  
系统**不会假装通过改 BOM 去强行乱连芯片引脚**，而是输出一条 `MANUAL_REVIEW` 人工重构清单（含完整原理图拓扑步骤、反馈电阻公式以及已验证立创商城参考料号：`TPS54302DDCR C8598` [**Extended Part 扩展库**] 及 4 颗配套 **Basic Part 基础库**阻容：`C15850`、`C307331`、`C45783`、`C25744`）。

### 📋 提示词模板 3：供电升规改版
```text
帮我对 `<工程路径>` 做供电升规改版规划（goals=["power_upgrade"]）：
1. 检查并提出电容耐压升级、缺漏 LDO/IC 退耦电容补增（原理图+PCB同步加件）、细电源线防撞加粗、以及电源铺铜越界裁切/扩边方案；
2. 如果发现稳压器 FB 分压异常，未知 Vref 时不要猜阻值，直接放人工核对；
3. 另外我想评估把 U2 (12V->3.3V LDO) 升级成开关 Buck 芯片（TPS54302DDCR C8598，扩展库），请在 upgrade_requests 中给出人工重构清单和配套基础库外围阻容料号（不要强行自动连线）；
4. 先展示方案让我确认，确认后再执行并跑 ERC/DRC。
```

---

## 四、场景 C：主控升级或扩接口时的空闲安全 GPIO 自动重映射

### 它帮你做什么（大白话）
无论是体检抓到主控踩坑（比如 ESP32-S3-N8R8 把外设接到了内部 Octal PSRAM 的 `GPIO35/36/37`、启动 Strapping 脚 `GPIO45/46`、或经典 ESP32 内部 Flash 脚 `GPIO6~11`），还是你主动要“把某个信号迁走”或“给新扩的外设分配安全空闲脚”，引擎都会按芯片手册避坑规则挑选安全空闲脚：

- **ESP32-S3**：自动避开 `GPIO26–32`（内部 Flash）、`GPIO33–37`（Octal PSRAM）、`GPIO0/3/45/46`（Strapping）、`GPIO19–20`（板子用到 USB 时）以及默认避开 `GPIO43/44`（UART0 下载串口，除非你传 `--allow-uart0`）。
- **经典 ESP32**：自动避开 `GPIO6–11`（内部 Flash）、`GPIO0/2/5/12/15`（Strapping），对输出/双向信号避开只读脚 `GPIO34–39`。
- **通用 MCU（STM32 / RP2040 等）**：自动避开 `BOOT0/1`、`NRST`、`SWDIO/SWCLK`、`OSC_IN/OUT`、`VDD/VSS`、`USB_DP/DM` 以及所有已有连接网络的引脚。
- **零可用引脚兜底**：如果芯片已经没有满足安全规则的空闲脚，系统绝不强塞保留脚，直接报 `MANUAL_REVIEW`（`GPIO_NO_SAFE_IDLE_PIN`）。

### 跨端联动修改顺序（避免触发 DRC 短路）
确认执行后，系统会严格按安全顺序同步四端：
1. **原理图 `.esch2`**：在不破坏共享总线其他器件的前提下，把信号从旧引脚剥离并连到新安全引脚；
2. **PCB `.epcb2`**：**先删除/清理旧焊盘上相连的旧铜皮走线，再清空旧焊盘 `PAD_NET`**（防止先改网络引发铜皮短路 DRC），然后给新焊盘写入 `PAD_NET`，并尝试在空闲层走一条防撞的 45°/折线铜线接通目标网络（若局部走线太密实在绕不过，会保留干净的 `PAD_NET` 飞线并在 `ECO.md` 明确标注提醒手拉）；
3. **固件与变更单**：自动重新生成零抄写错误的 C 头文件 **`board_pins.h`** 与 **`ECO.md`**。

### 📋 提示词模板 4：踩坑引脚纠错或扩接口分配 GPIO
```text
帮我检查 `<工程路径>` 的主控引脚分配（goals=["gpio_remap"]）：
1. 如果有 ESP32-S3 Octal PSRAM (GPIO35-37) 或 Strapping 引脚冲突，自动挑选安全空闲 GPIO 生成重映射方案（默认避开 UART0 GPIO43/44）；
2. 我还打算新增两个外设信号 `I2C_SDA_EXT` 和 `LED_STATUS`，请通过 new_signal_nets 一并推荐安全空闲引脚；
3. 先输出方案让我确认引脚编号（如果需要换到别的脚我再微调），确认后再联动改原理图、PCB、board_pins.h 和 ECO.md。
```

**对应 CLI 命令：**
```powershell
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan <工程路径> `
  --goals gpio_remap `
  --remap-pin U1:GPIO36:"避开Octal PSRAM冲突" `
  --new-net I2C_SDA_EXT,LED_STATUS `
  --out output/gpio_plan
```

---

## 五、连接正在运行的嘉立创EDA 客户端（只读巡检 → 确认 → `--live` 实机闭环）

当你已经在电脑上打开了 **嘉立创EDA 专业版（v4.1.70+）** 时，不用手工导出文件，可以直接让 AI 连上正在运行的窗口：

1. **第 1 步（绝对只读巡检）**：调用 `plan_board_reshape(project_path="live", ...)` 或 `inspect_active_easyeda`（CLI：`rf-pilot reshape-plan --live`），系统会只读抓取你当前打开工程的原理图和 PCB（包括画布上还没按 `Ctrl+S` 保存的修改），记住当前窗口的 `live_session_id` 和 `source_pcb_uuid`。
2. **第 2 步（你审阅确认）**：你在聊天窗口或 `report_reshape_plan.html` 核对无误后，明确确认执行。
3. **第 3 步（实机安全写回 + 原生检查）**：
   - 执行前**先导出完整 `.epru` 快照备份**到 `output/.../live_backup/`；
   - 若你打开工程的 `.eprj3` 具有 `dmt_Board` 原理图↔PCB 绑定关系，系统按单源真值原则在原理图改完后调用 `eda.sch_Document.save()` + 读回校验 + `eda.sch_Drc.check`（ERC）+ `eda.pcb_Document.importChanges()` 同步到 PCB，再执行 PCB 调宽/打孔/重塑铺铜 + `rebuildAllCopperRegions()` + `eda.pcb_Drc.check`（DRC）；
   - **半路出错零破坏**：只要原理图或 PCB 实时操作任何一步失败，系统**立刻中止且不调用 `save()`**，并返回备份 `.epru` 路径和 `Ctrl+Z` 撤销提示；
   - **不串台**：如果你同时开着 `Lab1` 和另一个工程窗口，传错了 `live_session_id` 或切换了页签会直接被 `LIVE_SESSION_MISMATCH` 拦截。

### 📋 提示词模板 5：直接对当前打开的嘉立创EDA 窗口做改版闭环
```text
我已经在电脑上打开了嘉立创EDA专业版窗口。
第一步：请先调用 plan_board_reshape(project_path="live", output_dir="output/live_plan") 只读抓取我当前打开的工程并做全板体检（不要修改我打开的窗口），告诉我当前绑定的是哪个窗口标题和 sessionId，并把分级改版方案用大白话列给我。
等我确认后，第二步你再通过 execute_board_reshape(confirmed=true, apply_to_live_easyeda=true, live_session_id=<绑定的sessionId>, validate_erc_drc=true) 实时写回客户端并跑通重铺铜和原生 ERC/DRC。
```

**对应 CLI 命令：**
```powershell
# 1. 只读抓取当前打开的嘉立创EDA 窗口出方案
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan --live --out output/live_plan

# 2. 确认后实机同步执行（可同时查看 output/live_plan/report_reshape_plan.html 中自动生成的带 --live 与 --session-id 命令）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply output/live_plan/live_snapshot/<快照工程文件> `
  --plan output/live_plan/reshape_plan.json `
  --confirm --erc-drc --live --session-id <sessionId> --out output/live_applied
```

---

## 六、真实能力边界对照表（100% 对齐当前代码实测行为）

| 能力维度 | ✅ 系统当前能自动做到什么 | 🛑 只给清单/方案，绝不越权自动乱动什么 |
| :--- | :--- | :--- |
| **人机协同门禁** | 只读出四级方案、`plan_hash`、工程指纹校验；交互式 HTML 勾选与参数微调 | 未传 `confirmed=True` 绝不生成改版工程或动客户端；源文件变更或窗口页签不匹配时直接拒执行 |
| **基础库降本 (场景 A)** | 自动跳过 DNP；保留供电升规电容耐压要求；同封装扩展库阻容三端换为 Basic Part | 射频链路器件、`C0G/NP0`、`<100pF`、`≤1%` 精密电阻、`nH` 电感、以及需变更封装尺寸（如 0402→0603）的器件只进 `MANUAL_REVIEW` |
| **供电升规 (场景 B)** | 电容耐压同封装升级；原理图+PCB 同步补增退耦/储能电容；电源主干防撞加粗；并联 `NORMAL` 电源过孔；越界电源 `POUR` 裁切/扩边与实机重铺铜 | 未知基准电压 `Vref` 且非贴反的 FB 分压不猜测阻值；**3 脚 LDO 换 6 脚开关 Buck（如 `TPS54302DDCR C8598` 扩展库芯片 + 基础库配套阻容）仅输出人工改版清单与参考料号**，不强行拆改主芯片电路 |
| **安全 GPIO 重映射 (场景 C)** | ESP32-S3/ESP32/通用 MCU 安全空闲脚识别；原理图剥离与重连；先清 PCB 旧焊盘走线再改 `PAD_NET`；尝试防撞折线拉线；生成 `board_pins.h` 与 `ECO.md` | 剩余 0 个安全空闲 GPIO 时绝不强占 Flash/PSRAM/Strapping/已占用脚；局部走线过密受阻时保留干净 `PAD_NET` 飞线并在 `ECO.md` 提醒人工拉线，不推挤全板其它信号总线 |
| **原理图与 PCB 协同** | 原理图追加 V3 记录与活体 API 新增阻容、加减改 `WIRE`/`LINE`/`ATTR(NET)`、重映射引脚；PCB 改线宽/过孔/禁布区/铺铜、`bom_jlcpcb_smt.csv` 三端同步 | 不做整板自动布局布线（Auto-Place/Auto-Route）或大规模推挤 BGA 扇出扇入总线；不替代三维全波电磁仿真（HFSS/CST） |
| **实机闭环与验签** | 连接 `lceda-pro v4.1.70+`；`.epru` 备份；单源真值 `importChanges` 同步；`format validate`；`rebuildAllCopperRegions()`；原生 `ERC + DRC` 验签 | 无桌面客户端纯服务器环境不运行原生 ERC/DRC（自动回退至离线 Shapely DRC）；实机同步途中遇错立即中止且不调用 `save()` |

---

## 七、实机可复现验证记录（本地 `lceda-pro v4.1.128` 实测）

可通过脚本 `scripts/verify_live_reshape.py` 一键复现“活跃 GUI 只读巡检 + 隔离多域工程（场景 A+B+C）实机闭环 + 原生 ERC/DRC 核验”：

```powershell
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe scripts\verify_live_reshape.py --out output/live_reshape_verification
```

**最近一次本地实测核验结果（`EXIT_CODE=0`，`clearance_clean_and_erc_passed=True`，`strict_native_drc_passed=False`）：**
- **Step 1（活跃 GUI 只读巡检，零破坏）**：连接正在运行的 `Lab1 | 嘉立创EDA(专业版) - V4.1.128`（`pcb_uuid=b4240107b73fe0ae`），只读抓取体检发现 `1` 项（致命 `1` 项），实时原生 DRC `passed=True`、`totalErrors=0, clearanceErrors=0`（未对用户窗口执行任何写入）。
- **Step 2（隔离多域 `.eprj3` 实机闭环）**：
  - 方案规划：`P0_CRITICAL=3`、`P1_RECOMMENDED=4`、`P2_OPTIMIZE=2`、`MANUAL_REVIEW=3`（含 C3 C0G/RF、L1 nH 电感、C4 扩封装警示等人工边界）；
  - 门禁拦截：`confirmed=False` 时返回 `CONFIRMATION_REQUIRED`，零文件修改；
  - 确认执行 `9` 项（基础库换型 `C2/R1`、电容耐压升级 `C1`、原理图+PCB 同步补电容 `C5`、供电主干/过孔与 `pour_12v_bot` 铺铜重塑、ESP32-S3 安全 GPIO 重映射 `GPIO36->GPIO10`、RF 线宽/缝合地孔/天线禁空 `PROHIBIT` 等），体检总数 `5 -> 2`，致命问题 `3 -> 1`；
  - 格式与原生 ERC/DRC 实测明细（1:1 真实上报，不隐瞒未布线飞线）：
    - `format validate`：`.epcb2` 与 `.esch2` 均为 `0` 错误（`all_ok=True`）；
    - 离线改版工程原生 ERC：`passed=True`、`error_count=0`、`warning_count=8`（`ATTRMATCHCODE=5`, `CHECKFLOATPIN=3`）；
    - 离线改版工程原生 DRC：`ran=True`、`passed=False`、`clearance_error_count=0`、`total_leaf_errors=5`、`by_category={'Connection Error': 4, 'Netlist Error': 1}`；
    - 实机 `dmt_Board` 双向同步（`apply_to_live_easyeda=True`）：`ok=True`、`sch_saved=True`、`imported_to_pcb=True`（`0` 个重复替换组件）、`repour_executed=True`、`pcb_saved=True`；实时原生 ERC `passed=True`（`error_count=0`, `warning_count=8`）；实时原生 DRC `ran=True`、`passed=False`、`clearance_error_count=0`、`total_leaf_errors=4`、`by_category={'Connection Error': 4}`（`Netlist Error` 已归 `0`，仅余新补增的 `C5` 退耦电容 `3V3`/`GND` 待人工手拉飞线 4 条）；
  - 产物留档：`output/live_reshape_verification/live_reshape_verification.json`、`LIVE_VERIFICATION_REPORT.md`、`reshape_plan.json`、`report_reshape_plan.html`、`report_reshape_result.html`、`bom_jlcpcb_smt.csv`、`board_pins.h`、`ECO.md`。
