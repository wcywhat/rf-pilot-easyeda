# RF-Pilot for EasyEDA 工程师实战指南与大白话提示词手册（AI 辅助工程改版）

> **一句话看懂怎么用**：把 `rf-pilot-easyeda` 当成一个**会算电磁物理、懂立创基础库、能读芯片 PDF 数据手册算高速换芯、但动手改板前必须先让你点头**的硬件助理。  
> 完整流程永远是三步：**① 只读体检出分级方案（不改原文件） → ② 你勾选条目、微调料号或引脚参数 → ③ 你明确确认后，再联动改原理图、PCB、嘉立创 SMT BOM 并跑官方 ERC/DRC 核验（换主控时自动执行第二轮收敛复验）。**

---

## 一、核心工作流：103 项前置体检 → 分级重塑方案 → 勾选改参 → 确认执行

系统内置 **103 条确定性前置排雷规则（含 5 条 `rfpilot.rules.yaml` 团队规则；外加 2 条频域 PDN 与 4 条固件引脚/DMA 协同审计规则，共 109 条）**（覆盖连通性与多单元芯片漏接电源/地 `IC_MISSING_POWER_OR_GROUND_RAIL`、上电与电源耐压、MLCC 直流偏压降容 `MLCC_DC_BIAS_DERATING_CRITICAL`、稳态热阻结温与 3D 机械锚点/限高/外设悬挑碰撞、跨多页原理图四大电路语义审计（跨电压域倒灌/I2C 地址碰撞/PMIC 时序/模拟与 ADC 前端）、LDO/DC-DC 参数、STM32 全系列 SWD/BOOT0/JTAG/PC13~15 及 ESP32 主控引脚冲突、射频/自动差分对、丝印/铺铜版面质检、多域接地、SI/PI/EMC，以及 **6~8+ 层高速总线皮秒级时序/双参考面跨分割/Via Stub 谐振与多路 PMIC/BGA 电源审计**）、**38 个标准 MCP / Agent / CLI 100% 对称工具**（单一数据源 `tool_registry.py` 统一生成）以及 **71 颗离线已验证立创商城器件目录（含 68 颗嘉立创 SMT 基础库 Basic Part，7 大嵌入式器件表联合零漂移核验，支持在线查嘉立创系统库补充）**。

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

# 2. 工程师打开 output/reshape_demo/report_reshape_plan.html 勾选/改参后，复制或手写命令确认执行（可选传 --firmware 自动生成 git-apply 固件补丁）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply cases/esp32_2g4_4layer `
  --plan output/reshape_demo/reshape_plan.json `
  --approve RSH-001,RSH-002,RSH-005 `
  --set RSH-005.lcsc_id=C96446 `
  --firmware path/to/pins.h `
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
2. **原理图 + PCB 同步补增退耦/储能电容（自动就近连线打孔消灭飞线）**：检出 `LDO_MISSING_CAP`、`LDO_OUTPUT_BULK_CAP_MISSING`、`MISSING_DECOUPLING_CAP`、`DCDC_MISSING_HOT_LOOP_CAP`（以及换芯新增 `VCAP` 内核电容）时，自动在**原理图新增电容元件并连好 `WIRE`/`ATTR(NET)`**，同时在 **PCB 芯片附近空白安全区放置对应封装焊盘与 `PAD_NET`**（保留 `Unique ID` 一一对应），并由 `plan_added_passive_auto_connections` 计算防撞短铜线 `auto_lines` 与 `NORMAL` 连通性 `GND` `auto_vias` 直连电源线与内层 `GND` 铺铜，实现 **0 飞线（`Connection Error = 0`）**；同步写进 BOM。
   - *诚实降级边界*：仅当目标芯片电源焊盘被异网铜皮彻底“封死”无合法走廊时，才诚实保留干净的 `PAD_NET` 飞线并把原因写入 `eco_warnings` 与 `ECO.md` 提醒人工打孔拉线，绝不撞线硬连。
3. **小电容/错单位修复**：把退耦误用的 `pF` 电容三端升为 `100nF`，把 DC-DC 功率电感误标 `nH` 提醒/修正为 `μH` 级，把电源干路误串高阻替换为 `0Ω` 跨接电阻。
4. **FB 反馈分压保护**：只有**芯片基准电压 `Vref` 明确已知**（如内置表含 `TPS54302`/`LM1117`/`AMS1117-ADJ`/`MP1584`/`SY8088` 等）或**上下电阻明显贴反**时，才给自动对调/修正方案；未知 `Vref` 绝不瞎猜阻值，直接转 `MANUAL_REVIEW`。
5. **电源走线、过孔与铺铜重塑**：
   - `POWER_TRUNK_NECKDOWN`：沿线测算周边异网安全距离后防撞加粗电源主干；
   - `POWER_VIA_CURRENT_BOTTLENECK`：在安全净空区并联补打 `NORMAL` 标准电源过孔；
   - `pcb_pour_reshape`：自动裁切越出板框或撞入天线 `PROHIBIT` 区的电源 `POUR` 铺铜（并清除旧 `POURED` 缓存），或按需扩展/新增指定电源层铺铜，接入实机时自动执行重铺铜。

### 🚀 升级突破：通用双向单片 `LDO ↔ Buck/Boost DCDC` 拓扑替换（`plan_power_topology_swap` / `execute_power_topology_swap`）
过去普通重塑工具只能把 **3 脚 LDO 换 6 脚 Buck** 标成 `MANUAL_REVIEW`；现在已通过零硬编码引脚语义抽象（`VIN/GND/VOUT/SW/FB/BST/EN`）升级为独立双向电源设计 Skill：
- **正向（过热 LDO → 任意单片 Buck/Boost）**：自动算压差温升、推荐 `TPS54302DDCR` / `SY8089AAAC` / `MP1584EN` / `MT3608` 等立创料号、算精确 E24 反馈分压电阻与屏蔽电感（非同步芯片自动补 `SS34` 肖特基二极管），在 `confirmed=True` 后按引脚坐标合成低热回路单层宽铜 `SW` 电源岛（`dcdc_hot_loop_issues=0`）并同步原理图+PCB+BOM+原生 DRC；
- **反向（轻载/低噪 DCDC → 任意单片 LDO）**：自动拆除多余功率电感、FB 分压电阻、自举电容与使能上拉，简化换回 `ME6211C33M5G` / `AMS1117-3.3` 低噪 LDO；
- **真实安全底线**：未知 `Vref` 绝不瞎猜（强制返回 `NEEDS_VREF_CONFIRMATION`），多相控制器 / 多路 PMIC（`RK809`/`AXP`） / 强电隔离 AC-DC 诚实归入 `MANUAL_REVIEW_REQUIRED`。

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

## 五、场景 D：换主控 + 自动拉取立创官方 PDF 数据手册（或丢入本地 PDF）做高速敏感度评估与二次改版迭代

当你把旧主控（例如 `STM32F103C8T6`）升级为高速新主控（例如 `STM32G431CBT6`、`STM32F411CEU6` 或跨封装 `STM32F407VET6` / `STM32H750VBT6`）时，**只要电脑开着嘉立创EDA，直接报新芯片型号或立创 `C` 编号（如 `STM32F407VET6`、`C28730`、`ESP32-C3`）即可由系统自动从嘉立创系统库抓取全引脚表并在线下载缓存原厂官方 PDF 融合解析**（离线时依然支持丢入本地 PDF/MD）；表面上“同封装脚位一样”往往藏着五大隐蔽翻车点：
1. **高速边沿突变（`L_crit` 急剧缩短）**：新芯片 I/O 上升沿 `tr` 从 `8ns` 缩到 `1.5ns` 甚至 `0.5ns`，原本低速安全的 `60mm` SPI/CLK 走线瞬间跨过临界长度 $L_{\text{crit}}$，立刻需要按传输线控 50Ω、补 `SUTURE` 回流地孔或切换薄介质叠层（如 `JLC04161H-3313`）；
2. **高频插入损耗超标（dB）**：长距离走线在新芯片高频带宽下的介质+导体衰减超出数据手册预算上限，需要写回低损/薄介质 `LAYER_PHYS`；
3. **5V 非容忍引脚（Non-FT）烧毁**：旧芯片某些脚支持 `5V` 容忍（FT），新芯片同脚变成 `TT_a`（仅耐 `3.6V`），外接 5V 上拉会直接烧坏 IO，必须自动重映射到新芯片的安全 `FT` 空闲脚；
4. **`VCAP` 内核电容脚位碰撞**：新芯片把某个原普通 GPIO 脚变成了内核稳压电容脚 `VCAP_1`（如 `STM32F411CEU6` 的 Pin 22），必须先把原信号迁走，再就近补齐 `4.7uF` `VCAP` 电容并自动短线直连+打 `NORMAL` 过孔入地；
5. **晶振负载电容 `C_L` 失配**：新芯片推荐晶振负载电容改变时，三端同步调整外部起振电容值。

### 📋 提示词模板 5：换主控 + 丢入 PDF 数据手册（两步走评估与二次迭代）

**第 1 轮（丢入 PDF/MD 手册，只读评估高速敏感度与换芯方案，先别改板）：**
```text
我想把工程 `<工程路径>` 上的主控 `U1` 换成新芯片，这是目标新芯片的数据手册：`<PDF或MD路径，例如 cases/datasheets/STM32G431CBT6_datasheet.pdf>`（或型号 `STM32F411CEU6`）。
第一步请先做只读评估，不要改动任何工程文件：
1. 调用 `ingest_mcu_datasheet` 解析数据手册，列出带页码出处的电源范围、峰值电流、5V 容忍(FT)/非 FT 引脚、VCAP 需求、晶振 C_L 与高速上升沿 tr / 最大插损 dB；
2. 调用 `plan_board_reshape(..., target_mcu_datasheet=...)`（或 `evaluate_mcu_swap`）对比原板走线与叠层，用大白话告诉我：
   - 是同封装兼容（可自动改版）还是跨异形封装（仅人工核对）；
   - 高速临界线长 L_crit 缩短了多少，哪些原有走线新晋成了高速敏感线、需不需要切换 `JLC04161H-3313` 薄介质叠层；
   - 有没有 5V 非 FT 烧引脚风险或 VCAP 脚位冲突需要自动重映射与补电容；
   - 附上 `plan_hash` 与 `board_pins_draft.h` 草案，然后立刻停下来等我确认。
```

**第 2 轮（核对 `plan_hash` 后确认执行 + 查看换芯二次迭代收敛结果）：**
```text
我已核对换芯重塑方案（plan_hash=<粘贴plan_hash>），确认执行所有勾选条目（含写回物理叠层、安全 GPIO 重映射、补增 VCAP/退耦电容自动连线打孔、晶振电容与 BOM 三端同步）。
请调用 `execute_board_reshape(..., confirmed=true, validate_erc_drc=true)` 执行改版，并把返回的 `post_swap_verification` 二次迭代复验结果（`L_crit` 变化、`vcap_resolved`、`non_ft_5v_resolved`、`converged` 状态与残留边界项）汇报给我。
```

**对应 CLI 命令：**
```powershell
# 1. 直接报任意芯片型号/立创 C 编号由嘉立创在线抓取全引脚表+下载原厂 PDF 解析（也支持传本地 PDF 路径）
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet STM32F407VET6
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet C5137636
.venv\Scripts\python.exe -m rf_pilot.cli ingest-datasheet cases/datasheets/STM32G431CBT6_datasheet.pdf

# 2. 单独做换芯物理与引脚边界评估，并导出新版引脚头文件草案
.venv\Scripts\python.exe -m rf_pilot.cli mcu-swap <工程路径> --target cases/datasheets/STM32G431CBT6_datasheet.pdf --header-out output/board_pins_draft.h

# 3. 将换芯评估纳入整板四级方案（只读生成 report_reshape_plan.html）
.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan <工程路径> --target-mcu cases/datasheets/STM32G431CBT6_datasheet.pdf --out output/swap_plan

# 4. 工程师确认后执行换芯改版，并自动完成第二轮 post_swap_verification 复验
.venv\Scripts\python.exe -m rf_pilot.cli reshape-apply <工程路径> --plan output/swap_plan/reshape_plan.json --confirm --erc-drc --out output/swap_applied
```

---

## 六、连接正在运行的嘉立创EDA 客户端（只读巡检 → 确认 → `--live` 实机闭环）

当你已经在电脑上打开了 **嘉立创EDA 专业版（v4.1.70+）** 时，不用手工导出文件，可以直接让 AI 连上正在运行的窗口：

1. **第 1 步（绝对只读巡检）**：调用 `plan_board_reshape(project_path="live", ...)` 或 `inspect_active_easyeda`（CLI：`rf-pilot reshape-plan --live`），系统会只读抓取你当前打开工程的原理图和 PCB（包括画布上还没按 `Ctrl+S` 保存的修改），记住当前窗口的 `live_session_id` 和 `source_pcb_uuid`。
2. **第 2 步（你审阅确认）**：你在聊天窗口或 `report_reshape_plan.html` 核对无误后，明确确认执行。
3. **第 3 步（实机安全写回 + 原生检查）**：
   - 执行前**先导出完整 `.epru` 快照备份**到 `output/.../live_backup/`；
   - 若你打开工程的 `.eprj3` 具有 `dmt_Board` 原理图↔PCB 绑定关系，系统按单源真值原则在原理图改完后调用 `eda.sch_Document.save()` + 读回校验 + `eda.sch_Drc.check`（ERC）+ `eda.pcb_Document.importChanges()` 同步到 PCB，再执行 PCB 调宽/打孔/重塑铺铜 + `rebuildAllCopperRegions()` + `eda.pcb_Drc.check`（DRC）；
   - **半路出错零破坏**：只要原理图或 PCB 实时操作任何一步失败，系统**立刻中止且不调用 `save()`**，并返回备份 `.epru` 路径和 `Ctrl+Z` 撤销提示；
   - **不串台**：如果你同时开着 `Lab1` 和另一个工程窗口，传错了 `live_session_id` 或切换了页签会直接被 `LIVE_SESSION_MISMATCH` 拦截。

### 📋 提示词模板 6：直接对当前打开的嘉立创EDA 窗口做改版闭环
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

### 📋 提示词模板 7：挪动 PCB 器件布局 + 自研 45° 多层 A\* 物理感知重布线（不依赖嘉立创自带自动布线）

**第 1 轮（纯内存预演移位与 45° 避跨分割/自动换层布线方案，不改动文件）：**
```text
帮我用 `relocate_and_route_pcb`（先传 `confirmed=false` 仅内存预演）调整 `<工程路径>` 的 PCB 布局并重布受影响走线：
1. 把退耦电容 `C2` 拉近到 `U2` 的 `+12V` 引脚附近（如果旁边有未锁定的小阻容挡路允许自动避让推挤），并把 `R1` 挪到 `(130, 330)`；
2. 对 `SPI_CS`（按高速线，避开内层地跨分割槽且自动补回流地孔）、`+12V`（20 mil）和 `3V3`（18 mil，遇挡路自动打 `NORMAL` 过孔切底层 L2 跨线）用自研 45° 多层 A* 引擎重布，并自动接回所有失去地线的孤立 `GND` 焊盘；
3. 告诉我移位后坐标、每条网的布通率、换层过孔数、参考地覆盖率和耗时，等我确认后再落盘或同步画布。
```

**第 2 轮（确认后落盘并跑嘉立创原生 DRC 验签）：**
```text
预演方案确认无误，请调用 `relocate_and_route_pcb(..., confirmed=true, validate_erc_drc=true)` 生成改版工程、`report_layout_route.html` 前后可视化对比图与 `ECO.md`，并把官方 `format validate` 和重铺铜后原生 `DRC` 结果发给我。
```

**对应 CLI 命令：**
```powershell
# 1. 纯内存零落盘预演
.venv\Scripts\python.exe -m rf_pilot.cli layout-route cases/full_board_reshape_4layer --move C2:560:290 --move R1:130:330 --nets SPI_CS,+12V,3V3

# 2. 工程师确认后落盘 + 官方 lceda-pro 格式校验 + 重铺铜 + 原生 DRC（加 --live 可实时同步打开的嘉立创窗口）
.venv\Scripts\python.exe -m rf_pilot.cli layout-route cases/full_board_reshape_4layer --move C2:560:290 --move R1:130:330 --nets SPI_CS,+12V,3V3 --confirm --native-drc --out output/layout_route_demo
```

---

### 📋 提示词模板 8：跨架构 / 跨封装主控升级整板重绘（原理图 + 4 层 PCB + 自研 45° A\* 全板布线 + 0 ERC / 0 DRC）

**第 1 轮（只读架构拆解与扩板方案预演，零文件修改）：**
```text
我想把 `<原工程路径，例如 STM32最小系统板子.epru>` 的主控从 STM32F103 跨架构升级成 `ESP32-S3-WROOM-1-N16R8`（支持 Wi-Fi/BLE），允许自动扩板并保持 4 层板（JLC04161H-3313）。
第一步请调用 `upgrade_mcu_cross_package(project_path=..., target_mcu="ESP32-S3-WROOM-1-N16R8", allow_board_expand=true, confirmed=false)` 做只读拓扑拆解与方案预演，把：
1) 需要拆除的旧晶振/电阻与升级的 1A 电源 LDO + 25V 基础库储能电容清单；
2) 避开 Octal PSRAM (GPIO35~37) 和 Strapping 脚的零交叉左右排针映射表；
3) 扩板尺寸与新版 `board_pins.h` 草案；
用大白话发给我审核，先不要生成或改动文件。
```

**第 2 轮（确认后执行全自动原理图重绘 + 4 层板布线 + 官方 ERC/DRC 终审）：**
```text
方案确认无误，请携带 `confirmed=true` 执行 `upgrade_mcu_cross_package`，自动重绘可编辑原理图、导入 4 层板并加四层天线净空区与 L15 地 / L17 电源内层、用自研 45° 多层 A* 引擎全板布通，跑完嘉立创官方 `format validate` + 重铺铜原生 `ERC / DRC` + 103 项体检复审，把新版可编辑 `.eprj3` 工程、`bom_jlcpcb_smt.csv`、`board_pins.h`、`ECO.md` 和 `report_upgrade.html` 路径与实测指标发给我。
```

**对应 CLI 命令：**
```powershell
# 1. 只读预演（CONFIRMATION_REQUIRED，零落盘）
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-mcu <原工程路径> --target ESP32-S3-WROOM-1-N16R8 --out output/esp32_s3_upgrade

# 2. 确认后执行整板重绘 + 官方 ERC/DRC 终审
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-mcu <原工程路径> --target ESP32-S3-WROOM-1-N16R8 --confirm --out output/esp32_s3_upgrade
```

---

### 📋 提示词模板 8B：保原板外设孤岛增量跨封装换主控（`preserve_peripheral_islands="true"` + `engineer_requirements`，100% 锁定模拟/射频/传感器外设）

> 适用场景：板子上已经有调好的模拟前端、射频链路、传感器或高压功率孤岛（如 DDS+Chebyshev 滤波器+SMA 射频口、Wi-Fi 传感器模组），只想**原地只换主控芯片+私有晶振/退耦/复位**，同时把外设器件坐标与内部铜线 `100%` 锁死不动（`max Δxy = 0.0 mil`）。

**第 1 轮（只读分区、外设实例匈牙利引脚映射与约束预览，零文件修改）：**
```text
我想把 `<工程路径，例如 cases/wifi3_custom_board.eprj3>` 的主控原地跨封装升级为 `<目标主控型号或C编号，例如 STM32F405RGT6 / C15742>`，但必须 **100% 锁死原板外设电路与走线不动**。
我的工程需求（`engineer_requirements`）是：`<例如：保留 USB、I2C1 传感器总线与 SPI1 射频模块各自独立硬件外设实例，2 层升 4 层并在 L2 高速时钟下方保护参考平面>`。
第一步请调用 `upgrade_mcu_cross_package(project_path=..., target_mcu=..., preserve_peripheral_islands="true", engineer_requirements=..., confirmed=false)` 做只读预演，告诉我：
1) 划分出的 `Surgery Island`（仅替换旧主控及私有晶振/退耦/复位）与 `Frozen Peripheral Islands`（锁定的外设器件数与内部铜线数）；
2) 硬件外设实例连贯的引脚复用映射表（USB/I2C/SPI/UART/ADC/PWM 等）及跨页网络别名统一结果；
3) 如需将 2 层载板升至 4 层或追加器件时的改动范围；
先不要修改任何文件，等我确认后再动手。
```

**第 2 轮（确认后执行保孤岛增量换芯 + 45° River-Routing/Glossing + 自愈与像素级审板闭环）：**
```text
孤岛划分与引脚映射确认无误，请调用 `upgrade_mcu_cross_package(..., preserve_peripheral_islands="true", engineer_requirements=..., confirmed=true)` 执行增量手术：
- 保持 `Frozen Peripheral Islands` 器件坐标与内部铜线 100% 零偏移（`max Δxy = 0.0 mil`）；
- 生成带双线工程图框与 `Power-up/GND-down` 直连走线的层次化原理图、45° `River-Routing` + `Glossing` PCB 布线；
- 跑完 `self_heal.py` 自愈、像素域视觉巡检 `inspect_rendered_png_pixels` 及官方 `format validate + ERC + DRC` 后，把冻结校验指标、布通率、美学前后评分与改版工程路径发给我。
```

**对应 CLI 命令：**
```powershell
# 1. 只读预演孤岛分区与匈牙利外设引脚复用（不传 --confirm，零落盘）
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-mcu <工程路径> --target STM32F405RGT6 --preserve-islands true --requirements-json requirements.json --out output/island_surgery

# 2. 确认后执行保孤岛增量换芯（也支持 --preserve-islands auto 自动识别定制板 vs 开发板）
.venv\Scripts\python.exe -m rf_pilot.cli upgrade-mcu <工程路径> --target STM32F405RGT6 --preserve-islands true --requirements-json requirements.json --confirm --out output/island_surgery
```

---

### 📋 提示词模板 9：通用声明式任意外设扩展（以给 ESP32-S3 板加 0.96 寸 I2C OLED 屏 + 状态 LED 为例，全局 103 项体检自动自愈）

> 原理：**零外设硬编码**！无论是 OLED 屏、LED 指示灯、独立按键、蜂鸣器三极管驱动、温湿度/IMU 传感器、SD 卡槽还是 CAN/RS485，都走同一套通用声明式 `add_subcircuit` 引擎，并且改完自动过全局 103 项体检 + 嘉立创原生 DRC 自愈交卷门（`self_heal.py`）。

**第 1 轮（AI 自主查立创基础库料号 + 组合声明式网表做只读预演，零文件修改）：**
```text
我想给 `<工程路径，例如 output/stm32_min_sys_upgrade/esp32_s3_result/upgraded_project/STM32_to_ESP32-S3-WROOM-1-N16R8.eprj3>` 这块板子加两个外设：
1) 一个 0.96 寸 I2C OLED 4 针排针接口（带两颗 4.7kΩ I2C 上拉电阻和一颗 100nF 50V 退耦电容）；
2) 一颗 0603 蓝光状态 LED 指示灯（串一颗 1kΩ 限流电阻防过流烧灯）。
第一步请先调用 `search_lcsc_part` 核对真实立创基础库 `Cxxxxxx` 料号，再用 `plan_interface_expansion`（动作类型 `add_subcircuit`）做只读预演，把分配的安全 GPIO 引脚（避开 Flash/PSRAM/Strapping/USB）、器件 BOM 清单和 `plan_hash` 用大白话汇报给我，先不要改文件。
```

**第 2 轮（确认后执行三端合成 + 自动布线 + 全局 103 项体检与原生 DRC 自愈）：**
```text
方案确认无误，请调用 `execute_interface_expansion(..., confirmed=true, validate_erc_drc=true)` 执行原理图+PCB+BOM+`board_pins.h` 三端合成、无碰撞布局与 45° 多层 A* 自动布线，跑完全局 103 项体检与嘉立创原生 DRC 自愈闭环后，把最终分配的 `board_pins.h` 宏定义、每轮自愈日志 `self_heal_rounds`、原生 DRC 结果和改版工程路径发给我。
```

### 📋 提示词模板 10：一键导出嘉立创生产包

```text
请对 `<工程路径>` 调用 `export_manufacturing_pack(include_3d_step=true)` 导出生产包。如果返回 `BLOCKED_BY_DRC`，把拦截原因用大白话告诉我并停下来，不要自己加 `force=true`。成功后告诉我 Gerber ZIP 路径、`drc_total`、BOM/坐标器件数，以及还有哪些需要人工核对。
```

> 下单前仍需人工核对：Gerber 预览、器件旋转方向（以嘉立创下单页预览为准）、板厚与表面工艺。DRC 为 0 只代表铜皮间距和连接没问题；器件本体重叠由第 81 项体检另外检查，但高度干涉、插拔空间等仍要人工看。

### 📋 提示词模板 11：6~8 层 Linux SoC 大板核心锁区体检与皮秒级总线调优（以立创·泰山派 RK3566 为例）

**第 1 轮（只读 8 层高速总线皮秒时序 + 多路 PMIC/BGA 电源体检，零文件修改）：**
```text
请对 `<8层工程路径，例如 output/taishanpi_rk3566/PCB_RK3566.epcb2>` 调用 `audit_highspeed_bus_and_pmic` 和 `preflight_check`，帮我用大白话梳理：
1) 哪些高速总线组（LPDDR4/eMMC/SDMMC/MIPI/HDMI/RGMII/USB3）皮秒级（ps）偏斜超标或存在“等长但跨层导致的速度陷阱”；
2) 内层带状线有哪些双参考面跨分割和 GHz Via Stub 谐振风险；
3) 多路 PMIC（如 RK809）电源树、大电流核心轨过孔阵列与 BGA 背面高频退耦是否达标；
4) 哪些核心区（BGA/DDR/PMIC/eMMC）已被自动硬锁定不可破坏，哪些外围超偏斜总线适合做局部安全 `ps` 蛇形调优。
先只读汇报，不要改动任何文件。
```

**第 2 轮（确认后在隔离副本执行核心锁区局部皮秒级蛇形调优）：**
```text
确认不动任何 BGA/DDR/PMIC 核心锁定区，请对 `<工程路径>` 的 `RGMII_PHY_RX` 总线组调用 `tune_bus_group_delay(group_name="RGMII_PHY_RX", lock_core_zones=true, confirmed=true, validate_erc_drc=true)` 输出到隔离目录，把调优前后皮秒偏斜、新增 45° 蛇形波、实测最小净距、核心区零触碰证明、双栏 SVG 报告 `report_bus_tune.html` 与 `ECO.md` 路径汇报给我。
```

**对应 CLI 命令：**
```powershell
# 1. 只读 8 层总线皮秒时序 + 多路 PMIC/BGA 审计
.venv\Scripts\python.exe -m rf_pilot.cli audit-bus-pmic output/taishanpi_rk3566/PCB_RK3566.epcb2

# 2. 只读预演皮秒级蛇形等长（CONFIRMATION_REQUIRED，零落盘）
.venv\Scripts\python.exe -m rf_pilot.cli tune-bus output/taishanpi_rk3566/PCB_RK3566.epcb2 --group RGMII_PHY_RX

# 3. 确认后在隔离目录执行（自动硬锁 5 大核心区 + 输出双栏 SVG 与 ECO.md）
.venv\Scripts\python.exe -m rf_pilot.cli tune-bus output/taishanpi_rk3566/PCB_RK3566.epcb2 --group RGMII_PHY_RX --confirm --out output/rk3566_rgmii_tuned
```

### 📋 提示词模板 12：多模态“人眼看图审板”版面精修 + V1 / V2 工程改版对比单

```text
我刚改完一版板子（旧版路径 `<V1路径>`，新版路径 `<V2路径>`）：
1) 请先对新版调用 `visual_board_review(project_path=..., auto_refine=true, confirmed=false)` 导出真实原理图和顶层 WebGL PCB 高清 PNG，检查有没有原理图标签压线叠字、PCB 丝印压过孔、丝印压在邻居器件上归属不清或倒置的问题，先发给我确认，我同意后再传 `confirmed=true` 自动精修并生成 `before_vs_after_closeup.png`；
2) 同时调用 `diff_project_versions(old_project_path=..., new_project_path=...)` 生成 V1 vs V2 工程改版对比报告（含 BOM 增删改与立创扩展库换料费变化、引脚迁移表、每条网线宽/长度/皮秒偏斜变化、禁布区变化及 103 项风险消长清单）。
```

**对应 CLI 命令：**
```powershell
# 1. 多模态视觉与版面美学审板 + 1 轮自动精修（默认开启精修，加 --audit-only 为纯只读；导出原生高清 PNG 与局部前后对比图）
.venv\Scripts\python.exe -m rf_pilot.cli visual-review <工程路径> --confirm --out output/visual_review

# 2. V1 vs V2 两版工程改版对比（输出 JSON + Markdown + report_project_diff.html + project_diff_visual.png）
.venv\Scripts\python.exe -m rf_pilot.cli diff <V1旧版工程路径> <V2新版工程路径> --out output/v1_v2_diff

# 3. 从已登录的嘉立创EDA 客户端工作区列出或只读拉取云端工程至本地隔离目录
.venv\Scripts\python.exe -m rf_pilot.cli pull-project --list
.venv\Scripts\python.exe -m rf_pilot.cli pull-project "WIFI3" --out output/pulled_wifi3
```

### 📋 提示词模板 13：Wave-2 五大工程深度防线（MLCC 直流偏压换料 / 10kHz–500MHz PDN 反谐振 / 稳态热阻与 3D 悬挑碰撞 / 固件 `.ioc`/`.dts`/`pins.h` 双向补丁）

```text
请对 `<工程路径>` 运行 Wave-2 深度工程体检与协同分析（全部只读，不修改原工程文件）：
1) 调用 `analyze_pdn_impedance(project_path=..., output_dir="output/wave2_pdn")` 检查各电源轨 10 kHz–500 MHz 目标阻抗与并联反谐振尖峰，自动输出 `pdn_impedance_curve.png`、`model_transparency`（实测几何 vs 假设参数）与嘉立创基础库退耦优化方案；
2) 调用 `audit_thermal_and_mcad(project_path=..., max_top_z_mm=12.0, output_dir="output/wave2_thermal")` 核算稳态结温 T_J、识别机械锚点（USB/SMA/安装孔）并检查外壳限高及 OLED/子板 3D 悬挑碰撞，自动输出 `thermal_mcad_overview.png`；
3) 对需要替料或 MLCC 降容严重的器件调用 `find_alternative_part(part_or_lcsc="AMS1117-3.3", project_path=...)`，按引脚精确匹配度（PIN_TO_PIN_DROP_IN / PIN_COMPATIBLE_PASSIVE_RETUNE / NON_PIN_TO_PIN_REDESIGN）推荐立创基础库或同脚位平替；
4) 若项目配套了固件引脚文件（如 STM32CubeMX `.ioc`、Linux/Zephyr `.dts` 或 ESP-IDF `pins.h`），调用 `sync_firmware_pinmux(firmware_path=..., pin_migrations=[...], output_dir="output/wave2_fw")` 校核 AF 复用与 DMA 通道冲突，输出 `board_pins.h` 与可直接 `git apply` 的标准补丁 `pinmux_diff.patch`。
```

**对应 CLI 命令：**
```powershell
# 1. MLCC 直流偏压降容与供应链平替检索（支持按型号或叠加整板上下文）
.venv\Scripts\python.exe -m rf_pilot.cli find-alt AMS1117-3.3 --project cases/full_board_reshape_4layer

# 2. 10 kHz–500 MHz 频域 PDN 目标阻抗与反谐振求解（传 --out 自动导出 SVG HTML + PNG 图表）
.venv\Scripts\python.exe -m rf_pilot.cli pdn-analyze cases/full_board_reshape_4layer --out output/wave2_pdn

# 3. 稳态热阻结温 T_J、机械锚点锁死与 3D 限高/悬挑碰撞审计（传 --out 自动导出 SVG HTML + PNG 图表）
.venv\Scripts\python.exe -m rf_pilot.cli thermal-mcad cases/full_board_reshape_4layer --max-top-z 12.0 --out output/wave2_thermal

# 4. 硬件↔固件引脚与 DMA 双向同步（支持 .ioc / .dts / pins.h，输出 board_pins.h 与可 git apply 的 pinmux_diff.patch）
.venv\Scripts\python.exe -m rf_pilot.cli sync-fw path/to/project.ioc --migrations-json migrations.json --out output/wave2_fw

# 5. 团队规范本 rfpilot.rules.yaml 与一键 8 标签页离线交互式聚合展示页（含板级铜皮 SVG、跨页语义、固件 Diff、Wave-4 Bode/VNA/热过孔）
Copy-Item rfpilot.rules.example.yaml <工程目录>\rfpilot.rules.yaml   # 按团队工艺/禁封/黑名单/engineer_profile 定制后自动生效
.venv\Scripts\python.exe -m rf_pilot.cli showcase --cases-dir cases --out output/showcase
```

### 📋 提示词模板 14：Wave-4 可进化踩坑记忆库、无限自定义工程师画像与原图封装脚序核查

```text
我是一名做电机驱动与手工焊创客板的工程师，平时特别怕 0201 封装、LM317/CH340 封装脚序画反和运放交越死区：
1) 请调用 `manage_pitfall_memory(action="save_profile", ...)` 帮我创建一个继承自 `power` 和 `test_dfm` 的自定义画像 `motor_hand_solder`（禁用 `0201`，置顶 `package_pinout` / `analog_circuit` / `dfm_manufacturability`）；
2) 用该画像对 `<工程路径>` 运行 `preflight_check(engineer_profile="motor_hand_solder", fast_scan=true)`，重点揪出封装脚序错位（`PACKAGE_PINOUT_MISMATCH`）、0402 电阻 50% 功率降额超标、手工焊缺发散焊盘与历史踩坑库命中项；
3) 把我今天新踩的一个坑记录进项目 `rfpilot.pitfalls.yaml`（`manage_pitfall_memory(action="add", scope="project", ...)`），以后每次审板自动拦截。
```

### 📋 提示词模板 15：Wave-4 实测波形 / VNA `.s2p` 归因 + 纯 Python MNA Bode 改前改后复算

```text
我刚在实验室测完板子：
1) 请调用 `diagnose_lab_symptom(project_path=..., touchstone_path="antenna_2g4.s2p", target_freq_ghz=2.45)`（或传入示波器导出的 CSV / 截图 `waveform_image_path`），结合工程网表与踩坑记忆库给我排序后的根因假设、嫌疑器件/网络以及可直接转入 `plan_board_reshape` 的定向 ECO 建议（若截图未提供刻度，请先向我确认每格电压或扫频范围，不要编造绝对读数）；
2) 请调用 `simulate_circuit_bode(project_path=..., value_overrides={"C1": "220pF", "C2": "470pF"}, out_dir="output/bode_sim")` 用纯 Python MNA 复算改前 vs 改后的 `-3dB` 截止频率、通带纹波与阻带衰减，同时导出高清 Bode 图 PNG/SVG 和标准 SPICE `.cir` 网表。
```

### 📋 提示词模板 16：Wave-4 HITL 射频反焊盘挖空、发热芯片散热过孔阵列与 DFM 一键美化（支持圆形 / L / U 凹异形板框）

```text
请先对 `<工程路径>` 调用 `apply_dfm_and_thermal_fix(project_path=..., actions=["antipad", "thermal_vias", "thermal_relief", "polarity_silkscreen"], confirmed=false)` 做只读预演：
- 告诉我每个大尺寸射频/SMA 焊盘下在参考层挖反焊盘后寄生电容降低多少 pF；
- 告诉我发热 IC 按自身所属地网（GND/PGND/AGND，绝不跨地短路）补打热过孔阵列后 `Theta_JA` 与稳态结温 `T_J` 下降多少 °C；
- 列出需要设为 `DIVERGENCE` 发散连接的贴片焊盘和板边待补极性/射频丝印。
等我核对无误后，我再让你传 `confirmed=true` 落盘并通过 `self_heal.py` 与嘉立创EDA 原生 `format validate + DRC` 验签。
```

**对应 Wave-4 CLI 命令：**
```powershell
# 1. 踩坑记忆库 BM25 检索 / 自定义画像管理 / 专项审计
.venv\Scripts\python.exe -m rf_pilot.cli pitfalls search --query "CH340 V3 5V"
.venv\Scripts\python.exe -m rf_pilot.cli pitfalls list-profiles

# 2. 实测 VNA Touchstone (.s1p/.s2p) / 示波器 CSV / 波形图归因
.venv\Scripts\python.exe -m rf_pilot.cli diagnose-lab --project cases/esp32_2g4_4layer --touchstone demo.s2p --target-freq-ghz 2.45 --out output/lab_diag

# 3. 纯 Python MNA 滤波器/运放改前 vs 改后 Bode 曲线复算 + 可选 ngspice/LTspice .cir 导出
.venv\Scripts\python.exe -m rf_pilot.cli sim-bode --project <含滤波工程> --out output/bode_sim

# 4. HITL 反焊盘挖空 + 散热过孔阵列 + DIVERGENCE 发散连接 + 极性丝印（不加 --confirm 仅只读预演）
.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions antipad,thermal_vias,thermal_relief,polarity_silkscreen --confirm --out output/dfm_thermal_fix
```

---

## 七、真实能力边界对照表 & 42 工具速查

### 1. 真实能力边界对照表（100% 对齐当前代码实测行为）

| 能力维度 | ✅ 系统当前能自动做到什么 | 🛑 只给清单/方案，绝不越权自动乱动什么 |
| :--- | :--- | :--- |
| **人机协同门禁** | 只读出四级方案、`plan_hash`、工程指纹校验；交互式 HTML 勾选与参数微调 | 未传 `confirmed=True` 绝不生成改版工程或动客户端；源文件变更或窗口页签不匹配时直接拒执行 |
| **基础库降本 (场景 A)** | 自动跳过 DNP；保留供电升规电容耐压要求；同封装扩展库阻容三端换为 Basic Part | 射频链路器件、`C0G/NP0`、`<100pF`、`≤1%` 精密电阻、`nH` 电感、以及需变更封装尺寸（如 0402→0603）的器件只进 `MANUAL_REVIEW` |
| **供电升规与双向电源拓扑替换 (`plan/execute_power_topology_swap`)** | 电容耐压升级、补增退耦/储能电容自动短铜线+`NORMAL`地孔直连（0飞线）、电源干路加粗与铺铜重塑；**通用双向单片 `LDO ↔ Buck/Boost DCDC` 选型、E24 分压/电感/肖特基二极管合成、低热回路单层 SW 电源岛与反向拆 DCDC 换低噪 LDO（SCH+PCB+BOM 三端同步 + `DRC clearance=0`）** | 未知基准电压 `Vref` 的可调芯片强制返回 `NEEDS_VREF_CONFIRMATION` 绝不瞎猜；多相外置 MOS 控制器 / 多路 PMIC（如 RK809）/ 强电隔离 AC-DC 诚实转 `MANUAL_REVIEW_REQUIRED` |
| **通用声明式任意外设扩展 (`add_subcircuit`)、内联 ESD 与 2L→4L 升层** | **零外设硬编码**：AI 组合任意网表（OLED/LED/按键/蜂鸣器/传感器/SD/CAN/RS485 等）→ 自动两级安全 GPIO 分配（空闲脚→开发板排针安全分接）+ Phase A/B 防撞摆件 + 三端合成 + `board_pins.h` + 45° 多层 A\* 与自动发现耦合差分对布线；内联插装 `USBLC6-2SC6`/`SRV05-4`/`SM712`（零 T-Stub，`esd_order=0`）；授权 `swap_net_pair` 与 `ferrite_bead_to_0ohm`；**2 层板一键升 4 层板（`L15 GND + L17 PWR + JLC04161H-3313` + SMD GND 过孔 + 50Ω 瘦身 + 板边地孔）**；全部强制过全局 103 项 + 原生 DRC 自愈门（`self_heal.py`） | 有任何一项放不下就整体返回 `NOT_APPLIED`，不输出半成品工程；板面无足够净空时说明 `SPACE_EXHAUSTED`、主控无安全可用 GPIO 时返回 `NO_SAFE_IDLE_GPIO`（绝不硬塞撞焊盘或盗用 PSRAM/Flash/Strapping 脚）；4 层及以上板自动触发 `ALREADY_MULTILAYER` 保护；未经 `confirmed=True` 零文件写入 |
| **一键生产包 (`export_manufacturing_pack`)** | 官方 Gerber ZIP（含钻孔）、官方与自产 BOM/坐标、`fab_notes.md`、可选 3D STEP；在临时副本里重新铺铜后导出，不修改源工程 | 格式错误、间距错误、未连通、器件本体重叠或原生 DRC 没跑成时拒绝导出（`BLOCKED_BY_DRC`）；其余 DRC 类别只在 `drc_total` 中报告；不代替下单 |
| **安全 GPIO 重映射 (场景 C)** | ESP32-S3/ESP32/STM32 全系列/RP2040 安全空闲脚识别（含 STM32 SWD/BOOT0/JTAG/PC13~15 防呆）；原理图剥离与重连；先清 PCB 旧焊盘走线再改 `PAD_NET`；尝试防撞折线拉线；生成 `board_pins.h` 与 `ECO.md` | 剩余 0 个安全空闲 GPIO 时绝不强占 Flash/PSRAM/Strapping/SWD/BOOT0/已占用脚；局部走线过密受阻时保留干净 `PAD_NET` 飞线并在 `ECO.md` 提醒人工拉线，不推挤全板其它信号总线 |
| **主控换芯：同封装 (`package_compatible=True`)** | 解析本地 `.pdf`/`.md`/`.json` 手册、内置库或立创系统库在线抓取原厂 PDF；量化 `L_crit` 缩短、dB 插损、时序偏斜、`5V` 非 FT 与 `VCAP` 风险；自动三端换芯 + 晶振 `C_L` 调整 + 写回 `LAYER_PHYS`（如 `JLC04161H-3313`）+ 高速走线调宽补缝合孔 + `5V` 非 FT / `VCAP` 冲突引脚安全重映射 + `VCAP` 电容自动连线打孔 + 执行后自动触发 **`post_swap_verification` 二次迭代收敛复验** | 非自动类电气极限风险（如 `MCU_SWAP_VDD_OVERSTRESS` 供电超压、超长高速线在薄介质下仍超出 dB/偏斜预算）如实留在 `remaining_findings` 并置 `converged=False` 提醒人工改拓扑或缩短布局距离 |
| **主控换芯：双模跨封装重构（`upgrade_mcu_cross_package`）** | **模式 ① 保原板外设孤岛增量换芯**（`preserve_peripheral_islands="true"\|"auto"` + `engineer_requirements`）：`island_partition.py` + `island_pinmux.py` + `circuit_islands.py` 将定制板切分为 `Surgery Island` 与 `Frozen Peripheral Islands`（**`100%` 锁定外设器件坐标与内部铜线 `max Δxy=0.0 mil`**），执行外设实例级匈牙利引脚映射、跨页网名统一、开源美学蒸馏层次化直连原理图（`sch_block_layout.py`）与 45° `River-Routing` + `Glossing`（`pcb_gloss_river.py`）及 L2 高速时钟参考面屏蔽；**模式 ② 通用五域开发板重绘**（`preserve_peripheral_islands="false"`，`mcu_contract.py`）：零芯片硬编码提取 5 域契约、多单元符号全放置与电源脚连通校验、4 层耦合差分 45° 蛇形等长 + 100% 布通 + `self_heal.py` + `inspect_rendered_png_pixels` + 原生 `ERC=0 / DRC=0` | 在 `preserve_peripheral_islands="false"` 模式下，原板非标行业外设（如电机桥、专用模拟前端、摄像头座）不会静默假装保留，而是显式列入预览与 `ECO.md` 第四节 `dropped_unmodeled_peripherals`（若需保留定制模拟/射频/传感器外设，请使用 `preserve_peripheral_islands="true"` 或 `"auto"`）；对 500 器件 8 层 DDR4/BGA 大板诚实转 `MANUAL_REVIEW` |
| **多模态看图审板与 V1/V2 工程 Diff (`visual_board_review` + `diff_project_versions`)** | 导出真实 `lceda-pro` 顶层 WebGL PCB 与原理图高清 PNG（6L/8L 大板原生极速出图），抓原理图叠字与 PCB 丝印压孔/归属不清/倒置并在 `confirmed=True` 下执行零压孔退化的 1 轮自动精修；通用对比任意 V1 vs V2 工程的 BOM/换料费、引脚迁移、走线/皮秒时序、禁布区与风险消长 | `visual_board_review` 在未传 `confirmed=True` 时绝不修改工程；无外部多模态视觉 API Key 时自动使用内置高精几何版面美学规则稳定运行（不伪造大模型视觉评语） |
| **Wave-2 深度工程防线（`find_alternative_part` / `analyze_pdn_impedance` / `audit_thermal_and_mcad` / `sync_firmware_pinmux` + 跨页语义审计）** | 核算 Class-II/III MLCC 直流偏压有效容值衰减并检索真实立创基础库/精确脚位芯片替代料（严禁错误引脚兼容替代，守住 `C0G`/`≤1%`/耐压裕量/ISA 边界）；10 kHz–500 MHz 频域 PDN 求解、反谐振定位与基础库退耦合成（导 SVG+PNG）；稳态热阻 `T_J` 估算、连接器/安装孔机械锚点锁定、外壳限高与 3D 子板/OLED 悬挑避让（导 SVG+PNG）；跨多页 `.esch2` 电气图谱 4 规则（跨电压域倒灌/I2C 地址碰撞/PMIC 时序/模拟 ADC 前端）；解析 `.ioc`/`.dts`/`pins.h` 校核 AF 与 DMA（含二分图增广路径冲突消解），输出可 `git apply` 统一 diff 与固件锁定约束接入硬件重映射 | PDN 为集总网络 + 平面腔体解析模型，不替代 3D 全波电源完整性 FEM 仿真（如 SIwave）；稳态热阻为单板铜皮+热过孔解析估算（未计入强制风冷/复杂 3D 散热器 CFD）；跨页原理图语义图谱依赖工程携带 `.esch2` 原理图页，缺页时自动降级并显式披露；固件同步只生成补丁文件与 `board_pins.h`，不直接覆写原固件源码仓库 |
| **6~8+ 层 Linux SoC 大板审计与核心锁区局部外科手术 (`audit_highspeed_bus_and_pmic` + `tune_bus_group_delay`)** | 1 秒内完成 16 组高速总线皮秒 `ToF`（区分外层微带/内层带状线/过孔 Z 延时）与跨层速度陷阱检出、8 层双参考面跨分割、Via Stub $\lambda/4$ 谐振、多路 PMIC 电源树/过孔阵列载流/BGA 背面高频退耦审计；自动硬锁定 BGA/DDR/PMIC/eMMC 核心区（0 破坏），在外围宽敞走廊完成局部安全 45° 皮秒级蛇形等长（如 RK3566 `RGMII_PHY_RX` `35.32→24.52 ps PASS`）、耐压修复与异网换层缝合电容补齐，过官方 `format validate` 0 新增错与 8 层 0 碰撞复验 | **绝不宣称全自动推倒重画 565 球 BGA / LPDDR4 扇出与 8 层全板布线**：所有位于核心锁定区内的 DDR/BGA 走线保持 100% 哈希零改动；外围走廊确实无碰撞空位时诚实保留并汇报，绝不强塞引发短路 |
| **物理约束 PCB 挪位与 45° 多层 A\* 布线 (`relocate_and_route_pcb`)** | 指定坐标或贴近目标引脚自动挪位（带板框/禁布区/锁定件与 `auto_lock_core_zones` 保护、小阻容推挤）；自研 `STRtree` 加速 45° 任意 N 层（`routing_layers="auto"` + `roi_bbox`）Steiner A\* 与耦合差分 45° 蛇形等长重布；生成 `report_layout_route.html`、`ECO.md`、支持 `--live` 实时同步画布及 `lceda-pro` 原生 `DRC = 0` | 定位为 **2~4 层工程改版中小板全板布线与 6~8 层大板 ROI 锁区局部修正**，不是 500 器件 8 层 DDR4/BGA 全板自动布线器；默认未传 `confirmed=True` 绝不改动文件 |
| **实机闭环与验签** | 连接 `lceda-pro v4.1.70+`；`.epru` 备份；单源真值 `importChanges` 同步；`format validate`；`rebuildAllCopperRegions()`；原生 `ERC + DRC` 验签 | 无桌面客户端纯服务器环境不运行原生 ERC/DRC（自动回退至离线 Shapely DRC）；实机同步途中遇错立即中止且不调用 `save()` |

### 2. 42 个标准 MCP 工具速查

- **体检与摘要（5）**：`inspect_project`、`extract_circuit_digest`、`preflight_check`、`trace_rf_chain`、`list_stackups`
- **射频/差分物理求解与防撞调优（5）**：`calculate_impedance`、`diagnose_rf_pcb`、`apply_rf_fix`、`diagnose_diff_pair`、`apply_diff_pair_fix`
- **客户端实时巡检/高亮/选型/手术/三端同步/工作区拉取（7）**：`inspect_active_easyeda`、`highlight_in_easyeda`、`search_lcsc_part`、`apply_board_fix`、`sync_bom_and_run_erc`、`validate_with_lceda`、`pull_workspace_project`（#34）
- **人机协同整板重塑、数据手册换芯、45° 多层布局布线与通用五域主控跨封装重构（6）**：`plan_board_reshape`、`execute_board_reshape`、`ingest_mcu_datasheet`（#19）、`evaluate_mcu_swap`（#20）、`relocate_and_route_pcb`（#21）、`upgrade_mcu_cross_package`（#22）
- **双向电源拓扑替换、接口扩展/内联 ESD 与 2L→4L 升层（6）**：`plan_power_topology_swap`（#23）、`execute_power_topology_swap`（#24）、`plan_interface_expansion`（#25）、`execute_interface_expansion`（#26）、`plan_2layer_to_4layer_upgrade`（#27）、`execute_2layer_to_4layer_upgrade`（#28）
- **生产包导出、6~8 层 Linux SoC 高速总线/PMIC 审计调优、多模态看图审板与 V1/V2 工程 Diff（5）**：`export_manufacturing_pack`（#29）、`audit_highspeed_bus_and_pmic`（#30）、`tune_bus_group_delay`（#31）、`visual_board_review`（#32）、`diff_project_versions`（#33）
- **Wave-2 深度工程防线：供应链替代/MLCC 直流偏压、热阻/3D MCAD、硬件↔固件引脚 DMA 同步与频域 PDN 阻抗（4）**：`find_alternative_part`（#35）、`audit_thermal_and_mcad`（#36）、`sync_firmware_pinmux`（#37）、`analyze_pdn_impedance`（#38）
- **Wave-4 高阶改版智能与执行：可进化踩坑记忆库/自定义画像、实测波形/VNA 归因、纯 Python MNA Bode/SPICE 仿真、反焊盘/热过孔/DFM 执行器（4）**：`manage_pitfall_memory`（#39）、`diagnose_lab_symptom`（#40）、`simulate_circuit_bode`（#41）、`apply_dfm_and_thermal_fix`（#42）

---

## 八、标准多域样板 (`cases/full_board_reshape_4layer/`) 与实机验证记录

Git 仓库内自带开源可复现 4 层全板多域样板工程 `cases/full_board_reshape_4layer/`（可通过 `scripts/build_full_board_reshape_case.py` 确定性生成），预设了射频 `RF_ANT` 90°直角与非 50Ω、细脖子 `+12V`、`C1` 耐压不足、`3V3` 缺失退耦电容、扩展库 `C2/R1` 与 `C3(C0G)/L1(3.9nH)/C4(0402)/R2(DNP)` 豁免边界，以及 `ESP32-S3` `GPIO36` 冲突重映射。

在 `cases/full_board_reshape_4layer/` 上执行 `plan_board_reshape` → `execute_board_reshape(confirmed=True, validate_erc_drc=True)` 实测结果（**0 飞线全绿通过**）：
- **源工程与改版工程 `lceda-pro format validate`**：`.esch2` 与 `.epcb2` 均为 **`0` 错误**（`all_ok=True`）；
- **官方原生原理图 `ERC` (`eda.sch_Drc.check`)**：`ran=True`、**`passed=True` (`error_count=0`)**；
- **官方重铺铜 + 原生 PCB `DRC` (`eda.pcb_Drc.check`)**：`ran=True`、**`passed=True`**、**`clearance_error_count=0`**、**`Connection Error=0`**（新补 `C5/C6` 电容已通过 `auto_lines` + `NORMAL` `GND` `auto_vias` 完全连通，**`total_leaf_errors=0`**！）。

一键运行实机复现验证脚本（保持 `Lab1` GUI 窗口 100% 只读零破坏，并验证隔离闭环 + 同封装 STM32 换芯二次迭代收敛）：
```powershell
$env:PYTHONPATH="src"; .\.venv\Scripts\python.exe scripts\verify_live_reshape.py --out output/live_reshape_verification
```
