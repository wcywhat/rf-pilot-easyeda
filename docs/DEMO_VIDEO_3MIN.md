# RF-Pilot for EasyEDA — 3 分钟（180s）赛事高燃演示视频拍摄脚本与分镜手册

> **适用赛事**：嘉立创EDA「AI驱动硬件开发—工具生态热身赛」（AI Agent 赛道）  
> **必填参赛话题**：`#嘉立创EDA AI生态热身赛`  
> **核心理念**：不念空洞概念、不堆营销词——开场前 20 秒直接甩出硬件工程师最痛的真实翻车现场（静默误伤邻近焊盘网络 + 钽电容旋转 90° 极性短路），全程用可复现的真实工程数据、实机终端与嘉立创EDA 客户端原生 `ERC=0 / DRC=0` 闭环说话。

---

## 一、视频元信息与节奏总览

### 1. 推荐标题（任选其一，发布时必带话题 `#嘉立创EDA AI生态热身赛`）
- **硬核痛点款（推荐首选）**：`AI 改 PCB 差点把主板改冒烟？我给嘉立创EDA 装了防误伤回滚+自研 A* 布线引擎！#嘉立创EDA AI生态热身赛`
- **战绩直给款**：`18 秒扫完千器件主板、散热直降 31.8°C、一句换主控 0 飞线：RF-Pilot for EasyEDA 3 分钟实机演示 #嘉立创EDA AI生态热身赛`
- **评委速览款**：`42 个物理工具 + 119 条排雷规则 + 防误伤回滚：让 AI 在嘉立创EDA 里敢改板、改得对 #嘉立创EDA AI生态热身赛`

### 2. 目标受众与核心参数
- **目标受众**：赛事硬件评委、PCB / 射频 / 嵌入式硬件工程师、开源硬件创客
- **总时长**：严格 `180 秒`（3 分 00 秒）
- **口播语速**：约 `240 字/分钟`（每秒约 4 字，自然工程师聊天语感，留足停顿与转场气口）
- **核心核验基准**：**42 个确定性工具**（MCP / ReAct Agent / CLI 三端对称）、**119 条确定性规则**（113 条前置体检 + 6 条 PDN/固件协同）、**433 项测试全绿**（418 项 Wave-4 实机全绿基准 + 15 项 `mutation_guard` 回归测试，全仓 `pyflakes = 0`）

### 3. 180 秒分镜节奏地图

| 场次 | 时间段 | 时长 | 镜头核心任务 | 必出震撼实证 | 预计口播字数 |
| :---: | :---: | :---: | :--- | :--- | :---: |
| **Scene 1** | `0:00–0:20` | 20s | **Hook 炸场**：直击 AI 盲改板两大噩梦 | 邻近焊盘静默漂移 + `C7171` 钽电容转 90° 极性短路 | ~80 字 |
| **Scene 2** | `0:20–0:55` | 35s | **闪电审板 + 波形归因 & Bode 曲线** | 18.66s 扫千器件 H610 / 1.99s 扫 8 层 RK3566 / `.s2p` 归因 + Bode 对比 | ~140 字 |
| **Scene 3** | `0:55–1:30` | 35s | **三重安全锁 + 人机确认热/工艺修复** | HITL 门禁 + 38.2ms 核 6,529 焊盘防回滚 + 散热过孔直降 `-31.8°C` | ~145 字 |
| **Scene 4** | `1:30–2:10` | 40s | **核武器**：跨封装换主控 + 自研 A* 布线 | STM32→ESP32-S3 / 45° 多层 A* / 100% 布通 0 飞线 / `ERC=0, DRC=0` | ~155 字 |
| **Scene 5** | `2:10–2:40` | 30s | **10 秒离线 Showcase + 中小模型友好架构** | 8 标签页交互页 + `RF_PILOT_TOOLSET=compact` 省 70%–80% Token + 12 厂商 Bench | ~120 字 |
| **Scene 6** | `2:40–3:00` | 20s | **开源收口 + 3 行命令即刻体验** | 42 工具 / 119 规则 / 433 测试全绿 / Antigravity 实机全通 + GitHub 仓库 | ~72 字 |
| **合计** | **`0:00–3:00`** | **180s** | **全片 6 场完整闭环** | **240 字/分钟自然语速实测 179.8s 读完** | **719 音节**（纯汉字 627 / 去标点 759） |

---

## 二、开拍前准备清单（PowerShell 一键预热）

> **原则**：把耗时超过 5 秒的离线产出提前生成到 `output/`，录屏时“终端真跑 + 结果页秒切”，保证 180 秒节奏丝滑零冷场。所有命令均适用于 Windows PowerShell 5.1（不使用 `&&`）。

1. **环境与 Showcase 预生成（确保离线 8 标签页与波形样本已就位）**：
   ```powershell
   Set-Location 'c:\Users\Lenovo\.gemini\antigravity\scratch\rf_hardware_journey\rf-pilot-easyeda'
   $env:PYTHONPATH = "src"

   # 1) 一键生成 8 标签页离线交互展示页（同时生成 demo_2g4.s2p 与 Bode 对比图，不改动 cases/）
   .\.venv\Scripts\python.exe -m rf_pilot.cli showcase --out output/showcase
   Start-Process output\showcase\showcase_index.html

   # 2) 提前生成 Case 5 HITL 提案与散热过孔实机修复产物，方便录屏前后对照
   .\.venv\Scripts\python.exe -m rf_pilot.cli reshape-plan cases/full_board_reshape_4layer --out output/demo_plan
   .\.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions thermal_vias,thermal_relief,polarity_silkscreen --targets U2 --out output/demo_thermal --confirm --erc-drc

   # 3) 核验多厂商环境变量模板与状态（确保屏幕绝不露出真实 API Key！）
   .\.venv\Scripts\python.exe -m rf_pilot.cli bench --status
   ```

2. **嘉立创EDA 客户端窗口预热**：
   - 提前打开 **嘉立创EDA 专业版（v4.1.128+）**，加载一份跨封装升级后的工程（或隔离副本，切勿直接动 `cases/` 源文件）；
   - 将终端窗口与嘉立创EDA 窗口排成 **左 40% 终端 / 右 60% 嘉立创EDA 画布** 分屏，字体调至 `15pt–16pt`（等宽字体，高对比深色主题）；
   - 提前测试一次 `inspect-live` 确认客户端桥接在线：
     ```powershell
     $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli inspect-live --out output/demo_live
     ```
   - 提前关闭通知弹窗、微信/QQ 悬浮窗与浏览器无关标签页，确认 `.env` 文件未在编辑器中打开。

---

## 三、分镜拍摄脚本与口播逐字稿（共 6 场 · 180 秒）

---

### Scene 1（`0:00–0:20` · 20s）｜Hook：AI 改板最怕什么？静默误伤 + 极性反接

- **画面内容（Screen / B-Roll）**
  - `0:00–0:08`：快切红框特写——① 终端高亮展示 `mutation_guard` 拦截报告（授权只动 `U4`，却抓出未授权器件 `D3 / D4 / R8 / R9` 焊盘网络静默漂移）；② 嘉立创EDA 画布镜头飞到 `C7171` 钽电容特写，叠加红色箭头示意“旋转 90° 极性短路”对比修正后的正极丝印与零报错。
  - `0:08–0:20`：切回双屏主画面（左终端 + 右嘉立创EDA 4 层板渲染图），左下角弹出项目名片 `RF-Pilot for EasyEDA`。
- **实操命令 / 操作步骤**
  ```powershell
  # 展示防误伤单元测试瞬间全绿（15 passed）与客户端雷达定位高亮
  $env:PYTHONPATH = "src"; .\.venv\Scripts\pytest.exe tests/test_mutation_guard.py -q
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli highlight --designators C7171 --message "已拦截极性旋转冲突并修正"
  ```
- **字幕高亮金句**
  - `AI 改 PCB 最大噩梦：动 U4，却静默改乱 D3/D4/R8/R9！`
  - `真实拦截：C7171 钽电容旋转 90° 极性短路 → 自动修正 ERC=0 / DRC=0`
- **口播逐字稿（约 80 字 / 20s）**
  > 用 AI 改 PCB 最怕什么？改一颗芯片，静默改乱旁边好几颗器件的网络；或者像这颗 C7171 钽电容，转错九十度直接极性短路，上电就冒烟。今天三分钟，看 RF-Pilot 怎么在嘉立创EDA 里既快又稳地改板。

---

### Scene 2（`0:20–0:55` · 35s）｜闪电审板 + 实测波形归因 & Bode 曲线

- **画面内容（Screen / B-Roll）**
  - `0:20–0:35`：左侧终端运行 `preflight`，屏幕右侧叠加大板性能标牌：`H610 电脑主板（1,060 器件 / 34 页原理图）→ 18.66s`、`8 层泰山派 RK3566 → 1.99s`；鼠标快速滑过 `report.html` 中的 119 项确定性规则审计结果（直流偏压降容、跨页电压域、封装脚序错位核查）。
  - `0:35–0:55`：切入 Wave-4 实验室实测归因画面——终端喂入 `.s2p` 网分文件（演示同套接口也兼容示波器 CSV / 波形截图），定位 `2.45 GHz` 谐振频偏并生成 ECO 建议；右侧放大 **纯 Python MNA 滤波器改前 vs 改后 Bode 曲线**（幅度/相位双曲线同屏对比）。
- **实操命令 / 操作步骤**
  ```powershell
  # 1) 一键 119 项规则体检（生成全板坐标标注 SVG report.html）
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli preflight cases/full_board_reshape_4layer --out output/demo_preflight

  # 2) Wave-4 实测 VNA .s2p 归因（亦支持 --scope-csv 与 --waveform-image）
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli diagnose-lab --project cases/esp32_2g4_4layer --symptom "2.45GHz 回波损耗差，谐振频偏" --touchstone output/showcase/wave4_demos/demo_2g4.s2p --target-freq-ghz 2.45 --out output/demo_lab
  ```
  - 紧接着在浏览器切到 `output/showcase/showcase_index.html` 的 **Tab 8**，放大展示纯 Python MNA 滤波器改前/改后 Bode 曲线图。
- **字幕高亮金句**
  - `1,060 器件 / 34 页 H610 主板：18.66 秒扫完 119 条规则`
  - `8 层泰山派 RK3566：仅 1.99 秒 ｜ 全程物理引擎零幻觉`
  - `网分 .s2p / 示波器 CSV / 截图 → 自动归因 + 离线 Bode 曲线`
- **口播逐字稿（约 140 字 / 35s）**
  > 先看体检有多快。一千零六十颗器件、三十四页原理图的 H610 主板，一百一十九条确定性规则扫完只要十八点六六秒；八层泰山派 RK3566 只要一点九九秒。算阻抗、查偏压、核封装脚序全靠物理引擎，不靠大模型猜。调试卡壳时，直接喂进网分 S2P、示波器数据或波形截图，自动反推病灶网络，再离线跑一遍滤波器 Bode 曲线，改前改后一眼看清。

---

### Scene 3（`0:55–1:30` · 35s）｜三重安全锁 & 人机确认改板：HITL + 防误伤回滚 + 散热直降 31.8°C

- **画面内容（Screen / B-Roll）**
  - `0:55–1:05`：展示 `reshape-plan` 生成的 `report_reshape_plan.html` 四级提案界面（`P0_CRITICAL` / `P1` / `P2` / `MANUAL_REVIEW`），终端故意不加 `--confirm` 触发硬拦截 `CONFIRMATION_REQUIRED`，证明绝不越权动原图。
  - `1:05–1:18`：切出 `mutation_guard` 三项防御卡片叠加动画：① 同封装异焊盘几何预检（0°/90°/180°/270° 焊盘坐标尺寸比对）；② `38.2 ms` 全板扫描 H610 **6,529 个焊盘**防误伤回滚；③ ERC/DRC 签名级集合 Diff——揪出“总数从 `2 → 1` 却偷偷藏了新错”的假健康回归。
  - `1:18–1:30`：终端加 `--confirm --erc-drc` 执行 `fix-dfm-thermal`，屏幕右侧放大 `U2` 发热芯片改前 vs 改后：**散热过孔阵列实测结温 `121.1°C → 89.3°C（直降 -31.8°C）`**，同步标注 RF 反焊盘挖空与贴片 `DIVERGENCE` 发散连接，底栏亮出 `format=0 | ERC=0 | DRC=0`。
- **实操命令 / 操作步骤**
  ```powershell
  # 1) 不带 --confirm 运行：严格只读预演，零文件修改
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions thermal_vias,thermal_relief,polarity_silkscreen --targets U2 --out output/demo_thermal_preview

  # 2) 带 --confirm --erc-drc 执行：打散热过孔阵 + 贴片发散连接 + 极性丝印 + 嘉立创EDA 原生验签
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli fix-dfm-thermal cases/full_board_reshape_4layer --actions thermal_vias,thermal_relief,polarity_silkscreen --targets U2 --out output/demo_thermal --confirm --erc-drc
  ```
- **字幕高亮金句**
  - `三重硬保险：HITL 确认锁 + 38.2 ms 全板 6,529 焊盘回滚 + 同封装几何预检`
  - `抓出假健康：DRC 总数 2→1 却藏新错？签名级 Diff 当场回滚！`
  - `实测降温：U2 散热过孔阵直降 -31.8°C（121.1°C → 89.3°C）`
- **口播逐字稿（约 145 字 / 35s）**
  > 改板怎么防翻车？三重硬保险。第一，人机确认门禁，未经同意绝不动原图。第二，防误伤回滚：改前预检同封装焊盘几何，改后三十八点二毫秒比对全板六千五百二十九个焊盘，哪怕 DRC 从二降到一却藏新错，立刻回滚。第三，热与工艺自动修：给发热芯片打散热过孔阵，结温直降三十一点八度，同步搞定 RF 反焊盘挖空、贴片发散连接和 C7171 极性修正。

---

### Scene 4（`1:30–2:10` · 40s）｜核武器展示：跨封装换主控 + 自研 45° 多层 A* 0 飞线 + 原生 ERC/DRC=0

- **画面内容（Screen / B-Roll）**
  - `1:30–1:42`：右侧嘉立创EDA 窗口打开原 STM32 工程，左侧终端输入跨封装换芯指令（目标：`ESP32-S3-WROOM-1-N16R8`）；快进（3× 速）展示自动提取芯片引脚契约、立创系统库拉取真实封装、重建原理图与 4 层板框 + 天线全层 `PROHIBIT` 净空挖空。
  - `1:42–1:58`：放大自研布线器成果细节——清晰特写 **45° 多层 A* 走线**、自动绕开参考地跨分割、**USB 90Ω 耦合差分对 45° 蛇形等长**、以及换层伴随 `GND` 回流地孔。
  - `1:58–2:10`：切到嘉立创EDA 专业版原生检查面板与终端终审输出——依次亮出绿灯：**`100% 布通`、`0 飞线`、`format validate = 0`、`原生 ERC = 0`、`重铺铜原生 DRC = 0`**，最后 2 秒滑过 `rf-pilot diff` 改前/改后工程对比图。
- **实操命令 / 操作步骤**
  ```powershell
  # 跨封装换主控（STM32 -> ESP32-S3-WROOM-1-N16R8，自动 4 层叠层 + 自研 45° A* + 原生 ERC/DRC）
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli upgrade-mcu cases/full_board_reshape_4layer --target ESP32-S3-WROOM-1-N16R8 --stackup JLC04161H-3313 --confirm --out output/demo_mcu_upgrade

  # 一键生成 V1 -> V2 可视化工程 Diff
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli diff cases/full_board_reshape_4layer output/demo_mcu_upgrade --out output/demo_diff
  ```
- **字幕高亮金句**
  - `一句话跨封装换芯：STM32 → ESP32-S3-WROOM-1-N16R8`
  - `不靠 Beta 自动布线：自研 45° 多层 A* + 差分蛇形等长 + 伴随回流地孔`
  - `实机交付：100% 布通 · 0 飞线 · 嘉立创EDA 原生 ERC=0 / DRC=0`
- **口播逐字稿（约 155 字 / 40s）**
  > 接下来看硬菜：一句话把 STM32 主板跨封装升级为 ESP32-S3-WROOM-1-N16R8。引擎自动读手册、重绘原理图、立创商城拉真实封装并建四层板。布线不靠 Beta 自动工具，而是自研四十五度多层 A 星引擎，自动绕开地分割、给差分对蛇形等长并补回流地孔。看结果：全板百分百布通、零飞线，调起嘉立创EDA 原生重铺铜终审，格式、ERC 和 DRC 全为零，直接交付生产包。

---

### Scene 5（`2:10–2:40` · 30s）｜10 秒零门槛离线 Showcase + 中小模型 8 工具紧凑模式

- **画面内容（Screen / B-Roll）**
  - `2:10–2:24`：浏览器丝滑点击 `output/showcase/showcase_index.html` 的 **8 个标签页**：快速拖动 Tab 2 铜皮 Before↔After 对比滑块 → 悬停 Tab 3 log-log PDN 阻抗曲线 → 扫过 Tab 4 热力图/3D 锚点、Tab 7 STM32 固件 `git apply` 彩色 Diff 与 Tab 8 Wave-4 Bode/VNA 面板。
  - `2:24–2:40`：切回编辑器展示 `.env.example` 与 `RF_PILOT_TOOLSET=compact` 配置，叠加柱状图对比：**`full`（42 工具 ~13.4k tokens）→ `compact`（8 工具正交门面 + 0ms BM25 路由，直降 70%–80%）**；终端底部展示 `rf-pilot bench --status` 列出 12 家厂商就绪面板（如实标注 Google Antigravity MCP Cases 1–3 已实机全通，DeepSeek / 通义千问 / Kimi / 本地 Ollama 复制 `.env.example` 即可一键开跑）。
- **实操命令 / 操作步骤**
  ```powershell
  # 1) 离线零构建 8 标签页交互展示页（无需安装嘉立创EDA客户端即可体验）
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli showcase --out output/showcase

  # 2) 复制环境变量模板并启用中小模型紧凑模式，一键查看 12 厂商就绪状态
  Copy-Item .env.example .env
  $env:RF_PILOT_TOOLSET = "compact"
  $env:PYTHONPATH = "src"; .\.venv\Scripts\python.exe -m rf_pilot.cli bench --status
  ```
- **字幕高亮金句**
  - `无需客户端！一行命令秒开 8 标签页离线交互 Showcase`
  - `RF_PILOT_TOOLSET=compact：8 工具 + 0ms BM25 路由，省 70%–80% 上下文`
  - `DeepSeek / 通义千问 / Kimi / 本地 Ollama 稳准调工具 · 12 厂商 Bench 就绪`
- **口播逐字稿（约 125 字 / 30s）**
  > 想马上体验？不用装客户端，一行命令秒开八标签页离线展示页，铜皮对比、Bode 曲线、热力图和固件补丁全能点着看。针对中小模型，四十二个工具还做了八工具紧凑模式与零毫秒路由，上下文省掉七到八成，DeepSeek、千问、Kimi、本地 Ollama 都好用；复制配置模板填密钥，就能一键跑多厂商基准评测。

---

### Scene 6（`2:40–3:00` · 20s）｜开源地址、3 行命令体验 & 结语

- **画面内容（Screen / B-Roll）**
  - `2:40–2:52`：全屏卡片定格核心核验战绩与三行开箱命令，配合 `pytest` 全绿收尾画面。
  - `2:52–3:00`：清晰展示 GitHub 开源地址、项目徽标与赛事话题标签 `#嘉立创EDA AI生态热身赛`，画面停留 3 秒方便观众扫码/抄链接。
- **实操命令 / 操作步骤（屏幕定格展示的 3 行体验命令）**
  ```powershell
  git clone https://github.com/wcywhat/rf-pilot-easyeda.git
  pip install -e ".[dev]"
  rf-pilot showcase --out output/showcase
  ```
- **字幕高亮金句**
  - `42 个确定性工具 · 119 条规则 · 433 项测试全绿 · pyflakes = 0`
  - `GitHub 开源：https://github.com/wcywhat/rf-pilot-easyeda`
  - `#嘉立创EDA AI生态热身赛`
- **口播逐字稿（约 78 字 / 20s）**
  > 四十二个工具、一百一十九条规则、四百三十三项测试全绿，核心用例已在 Google Antigravity 实机通过。项目已开源，三行命令就能本地体验。欢迎 Star，一起共建嘉立创EDA AI 生态！

---

## 四、拍摄避坑与剪辑节奏建议

1. **分辨率与字体（防手机小屏糊成马赛克）**：
   - 统一以 `1920×1080`（60fps）录制，Windows 显示缩放设为 `125%` 或 `150%`；PowerShell 字体放大到 `16pt`，关键报错与 `ERC=0 / DRC=0` 绿标在剪辑时务必做 `130%–160%` 局部放大特写。
2. **真跑命令 + 合理倍速（绝不硬等 30 秒加载条）**：
   - Scene 4 跨封装换主控与 `lceda-pro` 无头重铺铜过程可在剪辑时加 `3×–4×` 加速并挂右上角真实计时器，关键的 `100% 布通 / 0 飞线 / ERC=0 / DRC=0` 终审输出切回 `1×` 原速停顿 1.5 秒。
3. **隐私与诚实底线自检（发布前逐帧核查）**：
   - 录屏展示配置时**只打开 `.env.example`**，绝不切到真实 `.env` 或暴露任何 API Key / 本机绝对隐私路径；
   - 字幕与口播中严守实事求是：Google Antigravity 宿主 MCP 已实机通过 Cases 1–3，其余 11 家厂商如实展示为“`.env` 模板与 `rf-pilot bench` 框架已就绪”，绝不伪造未执行的跑分数字。
4. **声音与字幕节奏**：
   - 建议先按逐字稿一镜录完干净干声（总时长控制在 `2:52–2:58`），再按音频剪辑画面对拍；BGM 选用轻科技节奏纯音乐并压低至 `-22 dB` 以下，确保工程师人声清晰锐利；
   - 关键数字（`18.66s`、`1.99s`、`38.2 ms`、`6,529 焊盘`、`-31.8°C`、`0 飞线`、`ERC=0 / DRC=0`、`70%–80%`）用高饱和黄/青大字弹幕卡片同步弹出，完播率提升最明显。
5. **命名规范检查**：
   - 全片中文字幕、封面与简介统一使用 **嘉立创EDA**，英文标题/代码注释统一使用 **EasyEDA**，并确保视频标题与简介正文均包含赛事官方话题 `#嘉立创EDA AI生态热身赛`。
