# RF-Pilot 多厂商大模型同版本兼容性评测排行榜 (Leaderboard)

> **遵循赛事多模型兼容性评分规则**：
> 1. **同一作品版本 + 同一组测试样例**：仅当某厂商在同一当前 Git Commit 下**全部通过 Cases 1–3** 且附带完整 `run_record.json` + `trace.jsonl` 时，才计为 **1 家通过厂商**（同一厂商多模型只计 1 次）；
> 2. **100% 真实日志、零伪造**：尚未在本机配置 API Key 的厂商均如实标记为 `⏳ 待配置密钥`，绝不伪造未执行的 API 跑分。

- **当前评测绑定代码版本 (Git Commit)**：`1f6b48e`
- **生成时间**：`2026-12-18 11:00:49 UTC`
- **当前同版本 API 全通厂商数**：**`0 / 12`**
- **MCP 宿主实机验证备注**：已在 **Google Antigravity** 宿主通过标准 MCP stdio 协议完成端到端实机调用验证（宿主会话独立于下方直连 HTTP API 跑分计数）。

---

## 一、统一基准测试集与量化通过判据 (Cases 1–3)

| 用例 ID | 测试工程 | 考察场景 | 自动化判定通过标准 (`acceptance_passed == true`) |
| :--- | :--- | :--- | :--- |
| `case1_esp32_2g4` | `cases/esp32_2g4_4layer` | Case 1: 4层 2.45GHz ESP32 射频馈线综合调优 | Z0=50Ω±5%, 90°拐角=0, 缝合孔覆盖率>=90%, 写入天线净空 REGION, DRC=0 |
| `case2_lora_split_gnd` | `cases/lora_subg_split_gnd` | Case 2: 4层 868MHz LoRa 跨分割/Stub/匹配地孔修复 | 检出缺叠层/跨分割/串扰/Stub/并联电感；按 JLC04161H-7628 修至 50Ω±5%, Stub=0, 拐角=0, 覆盖>=90%, DRC=0 |
| `case3_usb_diff_90r` | `cases/usb_hs_diff_4layer` | Case 3: 4层 USB 2.0 High-Speed 90Ω 耦合差分对调优 | 差分阻抗 Zdiff=90Ω±5%, 换层过孔漏伴随回流地孔=0, DRC=0 |

---

## 二、全球主流大模型厂商同版本实测总榜

| 厂商 (Vendor) | 实测/预设模型版本 | Commit | Case 1 (ESP32 50Ω) | Case 2 (LoRa 868M) | Case 3 (USB 90Ω) | 总耗时 / 工具数 | 有效计分状态 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Google Gemini** (`google`) | `gemini-2.5-flash` | — | — | — | — | — | ⏳ 待配置 (`GEMINI_API_KEY`) |
| **OpenAI** (`openai`) | `gpt-4.1-mini` | — | — | — | — | — | ⏳ 待配置 (`OPENAI_API_KEY`) |
| **DeepSeek** (`deepseek`) | `deepseek-chat` | — | — | — | — | — | ⏳ 待配置 (`DEEPSEEK_API_KEY`) |
| **阿里云通义千问 (Qwen)** (`alibaba_qwen`) | `qwen-plus` | — | — | — | — | — | ⏳ 待配置 (`DASHSCOPE_API_KEY`) |
| **智谱 AI (GLM)** (`zhipu_glm`) | `glm-4-plus` | — | — | — | — | — | ⏳ 待配置 (`ZHIPU_API_KEY`) |
| **月之暗面 Moonshot (Kimi)** (`moonshot_kimi`) | `moonshot-v1-8k` | — | — | — | — | — | ⏳ 待配置 (`MOONSHOT_API_KEY`) |
| **字节跳动豆包 (Volcengine Ark)** (`bytedance_doubao`) | `doubao-1-5-pro-32k` | — | — | — | — | — | ⏳ 待配置 (`ARK_API_KEY`) |
| **MiniMax** (`minimax`) | `MiniMax-Text-01` | — | — | — | — | — | ⏳ 待配置 (`MINIMAX_API_KEY`) |
| **xAI (Grok)** (`xai_grok`) | `grok-3-mini` | — | — | — | — | — | ⏳ 待配置 (`XAI_API_KEY`) |
| **Mistral AI** (`mistral`) | `mistral-large-latest` | — | — | — | — | — | ⏳ 待配置 (`MISTRAL_API_KEY`) |
| **Anthropic Claude (OpenAI-Compat Proxy / Native)** (`anthropic`) | `claude-sonnet-4-20250514` | — | — | — | — | — | ⏳ 待配置 (`ANTHROPIC_API_KEY`) |
| **Ollama Local Open-Weights** (`ollama_local`) | `qwen2.5:14b` | — | — | — | — | — | ⏳ 待配置 (`OLLAMA_API_KEY`) |

---

## 三、一键复现命令与新增厂商接入指南

1. 在项目根目录创建本地 `.env` 文件（已被 `.gitignore` 严格忽略，绝不会上传密钥），填入任意多家厂商的 API Key：

```ini
GEMINI_API_KEY=your_key_here
DEEPSEEK_API_KEY=your_key_here
DASHSCOPE_API_KEY=your_key_here
ZHIPU_API_KEY=your_key_here
MOONSHOT_API_KEY=your_key_here
ARK_API_KEY=your_key_here
OPENAI_API_KEY=your_key_here
```

2. 查看本机已就绪厂商并一键跑满全部已配置厂商（自动对 Cases 1–3 执行 Agent 闭环并刷新本排行榜）：

```powershell
# 查看 12 家厂商密钥就绪状态
.venv\Scripts\python.exe -m rf_pilot.cli bench --status

# 对所有已配置 API Key 的厂商统一运行 Cases 1–3 并更新 benchmarks/LEADERBOARD.md
.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors configured --out benchmarks

# 指定单家厂商与具体模型版本评测（可选开启 --native-drc 联动嘉立创EDA真机终审）
.venv\Scripts\python.exe -m rf_pilot.cli bench --vendors deepseek --model deepseek-chat --native-drc --out benchmarks
```
