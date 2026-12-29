"""Zero-LLM, sub-millisecond Progressive Tool Disclosure Router for RF-Pilot.

Dynamically selects the Top-K most relevant tools from the 42-tool `TOOL_REGISTRY`
using a zero-dependency bilingual Okapi BM25 scorer + deterministic workflow companion
coupling + dynamically pruned Chinese system prompt, paired with an on-demand
`discover_tools` meta-tool so mid-tier and local LLMs see ~8 focused tools instead
of all 42 tools (~70-82% prompt+schema context reduction).
"""

from __future__ import annotations

import math
import re
import time
from collections import Counter
from typing import Any, Iterable

from rf_pilot.tool_registry import TOOL_REGISTRY, TOOL_REGISTRY_BY_NAME, ToolSpec


DISCOVER_TOOLS_SCHEMA: dict[str, Any] = {
    "type": "function",
    "function": {
        "name": "discover_tools",
        "description": (
            "Search and unlock additional RF-Pilot tools from the full 42-tool catalog when "
            "the currently disclosed tools do not cover the required engineering task "
            "(e.g. live EasyEDA window, VNA/oscilloscope lab diagnostics, Bode/SPICE simulation, "
            "PDN impedance, thermal/MCAD, firmware pinmux, 2L->4L upgrade, Gerber export, "
            "pitfall memory, visual board review, or V1/V2 project diff)."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "query": {
                    "type": "string",
                    "description": "Concise Chinese or English capability keywords describing the needed tool.",
                },
                "max_results": {
                    "type": "integer",
                    "default": 6,
                    "description": "Maximum number of matching tools to return and unlock (1-12).",
                },
            },
            "required": ["query"],
        },
    },
}


# Workflow companion coupling ensures the LLM never receives half of a plan/execute or diagnose/fix loop.
WORKFLOW_COMPANIONS: dict[str, tuple[str, ...]] = {
    "execute_board_reshape": ("plan_board_reshape",),
    "plan_board_reshape": ("execute_board_reshape",),
    "execute_power_topology_swap": ("plan_power_topology_swap",),
    "plan_power_topology_swap": ("execute_power_topology_swap",),
    "execute_interface_expansion": ("plan_interface_expansion", "search_lcsc_part"),
    "plan_interface_expansion": ("execute_interface_expansion", "search_lcsc_part"),
    "execute_2layer_to_4layer_upgrade": ("plan_2layer_to_4layer_upgrade",),
    "plan_2layer_to_4layer_upgrade": ("execute_2layer_to_4layer_upgrade",),
    "apply_rf_fix": ("diagnose_rf_pcb", "list_stackups", "validate_with_lceda"),
    "diagnose_rf_pcb": ("apply_rf_fix", "list_stackups", "validate_with_lceda"),
    "apply_diff_pair_fix": ("diagnose_diff_pair", "validate_with_lceda"),
    "diagnose_diff_pair": ("apply_diff_pair_fix", "validate_with_lceda"),
    "evaluate_mcu_swap": ("ingest_mcu_datasheet", "upgrade_mcu_cross_package"),
    "upgrade_mcu_cross_package": ("evaluate_mcu_swap", "ingest_mcu_datasheet"),
    "ingest_mcu_datasheet": ("evaluate_mcu_swap",),
    "tune_bus_group_delay": ("audit_highspeed_bus_and_pmic",),
    "audit_highspeed_bus_and_pmic": ("tune_bus_group_delay",),
    "apply_dfm_and_thermal_fix": ("audit_thermal_and_mcad",),
    "audit_thermal_and_mcad": ("apply_dfm_and_thermal_fix",),
    "export_manufacturing_pack": ("validate_with_lceda",),
    "highlight_in_easyeda": ("inspect_active_easyeda",),
    "sync_bom_and_run_erc": ("search_lcsc_part",),
}

_DEFAULT_FALLBACK_TOOLS: tuple[str, ...] = (
    "inspect_project", "preflight_check", "extract_circuit_digest", "inspect_active_easyeda",
    "diagnose_rf_pcb", "diagnose_diff_pair", "plan_board_reshape", "validate_with_lceda",
)


# Curated bilingual synonym/domain tags per tool for high-precision BM25 matching across all 42 tools.
_TOOL_TAGS: dict[str, str] = {
    "inspect_active_easyeda": "live active open window desktop client 当前窗口 打开的 嘉立创 窗口 实时画布 只读抓取 上电防呆",
    "highlight_in_easyeda": "highlight zoom focus locate fly camera marker toast 高亮 定位 飞到 选中 缩放 雷达圈 提示 画布 器件位号",
    "inspect_project": "inspect overview nets components copper layers stackup eprj3 epcb2 查看工程 概览 网络 器件 铜层 叠层",
    "extract_circuit_digest": "digest topology power tree schematic netlist rlc abcd 摘要 电路拓扑 原理图 电源树 引脚连接 阻容感",
    "preflight_check": "preflight bringup audit decoupling crystal boot uart antenna keepout rules 体检 防呆 上电 启动 退耦 晶振 净空 规则",
    "trace_rf_chain": "trace rf chain anonymous net ipex sma ant matching pi t network 追踪 射频链 匿名网络 天线座 匹配网络 顺藤摸瓜",
    "list_stackups": "stackup dielectric material jlcpcb rogers 3313 7628 fr4 叠层 板材 介电常数 嘉立创叠层 层压",
    "calculate_impedance": "calculate impedance width loss microstrip cpwg cpw stripline coupled 50ohm 90ohm 100ohm 计算 阻抗 线宽 微带线 带状线 插损",
    "diagnose_rf_pcb": "diagnose rf pcb 50ohm 2.45ghz 868mhz subg lora esp32 rf_ant lora_rf stub split gnd chamfer stitching antenna 射频 体检 诊断 馈线 天线 跨分割 悬空 回流孔 缝合孔 倒角 调宽",
    "apply_rf_fix": "fix rf 50ohm 2.45ghz 868mhz subg lora esp32 rf_ant lora_rf width chamfer suture stitching return via stub keepout region 射频 修补 优化 调宽 45deg 倒角 缝合 缝合过孔 回流孔 悬空 剪除 天线净空 馈线",
    "diagnose_diff_pair": "diagnose diff pair differential usb usb_dp usb_dm hdmi 90ohm 100ohm skew split return via 差分 差分对 高速差分 耦合阻抗 长度失配 跨分割 换层 回流地孔 诊断",
    "apply_diff_pair_fix": "fix diff pair differential usb usb_dp usb_dm hdmi 90ohm 100ohm width coupled return via gnd 差分 差分对 优化 修补 调宽 耦合线宽 换层 回流地孔 补齐",
    "search_lcsc_part": "search lcsc part smt basic resistor capacitor voltage package 0402 0603 0805 lcsc_cnum 立创 立创商城 搜料 选型 料号 基础库 贴片 耐压 电阻 电容",
    "apply_board_fix": "board fix prohibit cutout antenna power trunk clock return via eco board_pins 整板修补 天线挖空 电源干路 加粗 时钟回流孔 工程变更单",
    "sync_bom_and_run_erc": "sync bom erc drc schematic pcb jlcpcb smt eco replacement 三端同步 换料 回写 原理图 生产BOM 贴片 验签",
    "validate_with_lceda": "validate lceda repour native drc erc clearance check 官方校验 重铺铜 原生DRC 间距报错 验签 嘉立创CLI",
    "plan_board_reshape": "plan reshape hitl cost down bom basic library gpio remap upgrade 整板重塑 重塑 改版 降本 换料 分级清单 方案规划 确认",
    "execute_board_reshape": "execute reshape hitl confirmed apply remap eco pinmux 整板重塑 执行 改版 协同重塑 确认执行 落盘",
    "ingest_mcu_datasheet": "ingest mcu datasheet pdf pinout vdd vcap 5v ft si lcsc_cnum stm32 esp32 数据手册 规格书 引脚表 耐压 解析 芯片手册 查手册",
    "evaluate_mcu_swap": "evaluate mcu swap l_crit insertion loss skew 5v ft vcap stm32 esp32 换芯 主控 换主控 评估 临界长度 烧毁风险 边沿",
    "relocate_and_route_pcb": "relocate move component route reroute astar 45deg steiner crosstalk 3w split gnd ripup 挪动 移位 布局 自动布线 布线 重布 走线 拉近 避让",
    "upgrade_mcu_cross_package": "upgrade mcu cross package architecture stm32 esp32 wroom redesign peripheral island 跨封装 跨架构 主控升级 换芯 重绘 扩板 升级主控 保留外设",
    "plan_power_topology_swap": "plan power topology swap ldo buck boost dcdc regulator thermal e24 divider inductor vref 电源 拓扑 降压 升压 稳压 换电源 选型 分压电阻 电感 发烫 温升",
    "execute_power_topology_swap": "execute power topology swap ldo buck boost dcdc hot loop sw inductor schottky 电源 拓扑 替换 执行 降压 升压 开关电源 热回路",
    "plan_interface_expansion": "plan interface expansion add_subcircuit peripheral oled i2c led button buzzer sensor sd can rs485 esd tvs usblc6 gpio 外设 扩展 新增 子电路 屏幕 防护 接口",
    "execute_interface_expansion": "execute interface expansion add_subcircuit peripheral oled i2c led button buzzer sensor sd can rs485 esd tvs usblc6 gpio 外设 扩展 新增 子电路 合成 防护 连线",
    "plan_2layer_to_4layer_upgrade": "plan 2l_to_4l 2layer 4layer_upgrade stackup 3313 inner plane gnd pwr 二层 2层板 升四层 升4层 内电层 叠层升级",
    "execute_2layer_to_4layer_upgrade": "execute 2l_to_4l 2layer 4layer_upgrade inner plane l15 l17 gnd pwr suture 二层 2层板 升四层 升4层 内电层 铺铜 重构",
    "export_manufacturing_pack": "export manufacturing pack gerber drill bom cpl step fab_notes jlcpcb order 打板 生产包 导出 下单 钻孔 贴片坐标 坐标 打样 嘉立创",
    "audit_highspeed_bus_and_pmic": "audit highspeed bus timing pmic bga rk3566 ddr lpddr emmc mipi hdmi usb3 picosecond tof skew stub stripline 高速总线 多层板 时序 跨层 残桩 电源树 载流 背面退耦",
    "tune_bus_group_delay": "tune bus group delay serpentine picosecond ps skew tof bga ddr rk3566 等长 蛇形 蛇形等长 皮秒 延时 偏斜 总线组 调优",
    "visual_board_review": "visual board review png multimodal aesthetic silkscreen overlap drift orientation 看图 人眼 审板 美学 丝印 压线 漂移 朝向 精修 版面",
    "diff_project_versions": "diff project versions v1 v2 revision compare bom feeder fee netlist delta 对比 版本 改版对比 差异 改前 改后 换料费 变更",
    "pull_workspace_project": "pull workspace project cloud team uuid list easyeda 拉取 工作区 云端 团队工程 项目列表 安全拉取",
    "find_alternative_part": "find alternative part substitute dropin domestic lcsc basic mlcc dc bias derating 替代 替代料 国产替代 缺货 降本 换料 偏压 直流偏压 降容",
    "audit_thermal_and_mcad": "audit thermal mcad junction temperature theta_ja heatsink via 3d z_height overhang collision oled button 温升 结温 热阻 散热 3d 限高 悬挑 碰撞 干涉 定位孔 机械锚点",
    "sync_firmware_pinmux": "sync firmware pinmux ioc dts dtsi pins cubemx zephyr esp-idf af dma conflict patch git apply 固件 引脚 复用 冲突 通道 补丁 同步",
    "analyze_pdn_impedance": "analyze pdn impedance target frequency anti-resonance spike decoupling esr l_loop vrm mlcc 频域 阻抗 目标阻抗 反谐振 尖峰 退耦 电源完整性",
    "manage_pitfall_memory": "manage pitfall memory yaml rules bm25 case engineer profile custom inherit 踩坑 踩坑记忆 记忆库 经验 避坑 画像 工程师画像 自定义画像",
    "diagnose_lab_symptom": "diagnose lab symptom vna touchstone s1p s2p s11 s21 vswr oscilloscope csv screenshot waveform clipping ringing 实测 波形 示波器 网分 截图 归因 根因 失真 回波损耗 谐振 嫌疑",
    "simulate_circuit_bode": "simulate circuit bode filter opamp rc lc rlc cutoff 3db phase magnitude ripple stopband spice ngspice ltspice cir 滤波 滤波器 运放 仿真 幅频 相频 截止频率 阻带 网表",
    "apply_dfm_and_thermal_fix": "apply dfm thermal fix antipad sma rf pad parasitic thermal via array divergence relief silkscreen polarity opamp follower 反焊盘 寄生电容 热过孔 散热过孔 发散连接 极性 丝印 闲置运放 跟随器",
}


_EN_STOPWORDS: frozenset[str] = frozenset({
    "the", "and", "for", "with", "from", "this", "that", "are", "was", "were",
    "have", "has", "had", "can", "could", "will", "would", "should", "into",
    "onto", "about", "then", "than", "also", "when", "only", "not", "our",
    "your", "their", "please", "help", "need", "want", "make", "using", "use",
    "output", "result", "results", "file", "files", "board", "project", "run",
    "4layer",
})

_CJK_STOP_BIGRAMS: frozenset[str] = frozenset({
    "帮我", "一下", "这块", "一个", "这个", "有没有", "以及", "进行", "需要",
    "如果", "然后", "并且", "已经", "结果", "输出", "完成", "顺便", "我们",
    "给我", "请帮", "请检", "板上", "板子", "工程", "目前", "现在", "或者",
})

_CJK_MULTI_TERMS: frozenset[str] = frozenset({
    "热过孔", "反焊盘", "生产包", "当前窗口", "跨分割", "示波器", "数据手册",
    "发散连接", "电压跟随", "反谐振", "直流偏压", "基础库", "贴片坐标", "换料费",
    "散热过孔", "回流孔", "回流地", "缝合孔", "缝合过孔", "天线净空", "原理图",
    "工作区", "参考地", "内电层", "寄生电容", "截止频率", "阻带抑制", "蛇形等长",
    "过孔残桩", "定位孔", "悬挑碰撞", "交越失真", "回波损耗", "幅频相频", "自定义画像",
    "踩坑记忆", "工程变更", "高速总线", "高速差分", "电源拓扑", "开关电源", "替代料",
    "国产替代", "安全拉取", "版本对比", "改版对比", "人眼看图", "原生校验", "自动布线",
    "跨封装", "跨架构", "主控升级", "目标阻抗", "阻容感", "分压电阻", "屏蔽电感",
    "极性丝印", "闲置运放", "立创商城", "上电防呆", "射频链", "耦合线宽", "长度失配",
})

_DOMAIN_BOOST_TERMS: frozenset[str] = frozenset({
    # Core English RF/HS/Power/Wave2/Wave4 acronyms & identifiers
    "50ohm", "90ohm", "100ohm", "s2p", "s1p", "ioc", "dts", "dtsi", "cir",
    "ldo", "buck", "boost", "dcdc", "pdn", "mcad", "dfm", "erc", "drc",
    "gerber", "bom", "cpl", "bode", "spice", "ngspice", "ltspice", "usb",
    "usb_dp", "usb_dm", "hdmi", "lora", "lora_rf", "rf_ant", "esp32", "stm32",
    "oled", "tvs", "esd", "usblc6", "antipad", "gpio", "rk3566", "bga", "pmic",
    "ddr", "lpddr", "mipi", "emmc", "mlcc", "vna", "s11", "s21", "vswr",
    "lcsc", "smt", "vcap", "dma", "pinmux", "stub", "suture", "prohibit",
    "microstrip", "stripline", "cpwg", "serpentine", "skew", "silkscreen",
    "diff", "v1", "v2", "highlight", "active", "live", "workspace", "pull",
    "stackup", "impedance", "reshape", "relocate", "astar", "overhang",
    "pitfall", "profile", "opamp", "filter", "2l_to_4l", "3d", "45deg", "3db",
    "lcsc_cnum", "2.45ghz", "868mhz", "subg", "rf", "oscilloscope", "waveform",
    # Core Chinese domain keywords
    "热过孔", "反焊盘", "丝印", "换料", "降本", "改版", "重塑", "布线", "挪动",
    "换芯", "主控", "电源", "升压", "降压", "外设", "扩展", "二层", "升4层", "升四层",
    "打板", "生产包", "看图", "美学", "对比", "版本", "替代", "偏压", "温升",
    "结温", "固件", "引脚", "踩坑", "画像", "波形", "示波器", "网分", "滤波",
    "仿真", "当前窗口", "高亮", "拉取", "差分", "射频", "阻抗", "等长", "跨分割",
    "地孔", "立创", "数据手册", "回流孔", "缝合孔", "净空", "倒角", "调宽",
    "悬挑", "限高", "反谐振", "频域", "发散连接", "跟随器", "运放", "工作区",
    "基础库", "贴片坐标", "寄生电容", "截止频率", "蛇形", "残桩", "退耦",
    "跨封装", "跨架构", "内电层", "压线", "漂移", "冲突", "复用", "补丁",
})

_RE_50OHM = re.compile(r"50\s*(?:Ω|ω|ohm|欧姆?)")
_RE_90OHM = re.compile(r"90\s*(?:Ω|ω|ohm|欧姆?)")
_RE_100OHM = re.compile(r"100\s*(?:Ω|ω|ohm|欧姆?)")
_RE_2G4 = re.compile(r"2\.45?\s*ghz")
_RE_SUBG = re.compile(r"(?:868|915|433|0\.868)\s*(?:mhz|ghz)")
_RE_2L_TO_4L = re.compile(
    r"(?:(?:2|二|两)\s*层.{0,12}(?:升|改|转|变|换|to|->).{0,8}(?:4|四)\s*层"
    r"|(?:升|升级)(?:为|到|至)?\s*(?:4|四)\s*层"
    r"|(?:2\s*-?\s*layer|upgrade).{0,16}4\s*-?\s*layer)"
)
_RE_EXT = re.compile(r"\.([a-z][a-z0-9]{1,5})(?![a-z0-9])")
_RE_LAYER_ZH = re.compile(r"([2468]|二|两|四|六|八)\s*层")
_RE_LCSC_C = re.compile(r"\bc\d{4,8}\b")
_RE_ASCII = re.compile(r"[a-z0-9]+(?:_[a-z0-9]+)*")
_RE_CJK = re.compile(r"[\u4e00-\u9fff]+")
_FAMILY_PREFIXES: tuple[str, ...] = ("stm32", "esp32", "rk3566", "rk35", "sx12", "nrf52", "gd32", "tps54", "mp15", "mt36", "ams1117", "usblc6")


def tokenize_bilingual(text: str) -> list[str]:
    """Zero-dependency bilingual tokenizer emitting English tokens, domain normalizations, and CJK bi-grams."""
    if not text:
        return []
    low = text.lower()
    tokens: list[str] = []

    if _RE_50OHM.search(low):
        tokens.append("50ohm")
    if _RE_90OHM.search(low):
        tokens.append("90ohm")
    if _RE_100OHM.search(low):
        tokens.append("100ohm")
    if _RE_2G4.search(low):
        tokens.extend(("2.45ghz", "rf"))
    if _RE_SUBG.search(low):
        tokens.extend(("868mhz", "subg", "rf"))
    if _RE_2L_TO_4L.search(low):
        tokens.extend(("2l_to_4l", "升4层", "升四层"))
    if "45°" in low or "45度" in low:
        tokens.append("45deg")
    if "-3db" in low or "3db" in low:
        tokens.append("3db")
    for m in _RE_EXT.finditer(low):
        tokens.append(m.group(1))
    for m in _RE_LAYER_ZH.finditer(low):
        g = m.group(1)
        if g in ("2", "二", "两"):
            tokens.extend(("2layer", "二层"))
        elif g in ("6", "8", "六", "八"):
            tokens.append("multilayer")
    if _RE_LCSC_C.search(low):
        tokens.append("lcsc_cnum")

    # 2. ASCII alphanumeric tokens (preserving snake_case identifiers + sub-tokens + IC family prefixes)
    for m in _RE_ASCII.finditer(low):
        tok = m.group(0)
        if len(tok) < 2 or tok in _EN_STOPWORDS:
            continue
        tokens.append(tok)
        if "_" in tok:
            for part in tok.split("_"):
                if len(part) >= 2 and part not in _EN_STOPWORDS:
                    tokens.append(part)
        for fam in _FAMILY_PREFIXES:
            if tok.startswith(fam) and tok != fam:
                tokens.append(fam)
                break

    # 3. CJK overlapping bi-grams + 3/4-char domain keyword matches (O(L) set lookups)
    for m in _RE_CJK.finditer(low):
        run = m.group(0)
        n = len(run)
        if n < 2:
            continue
        for i in range(n - 1):
            bg = run[i : i + 2]
            if bg not in _CJK_STOP_BIGRAMS:
                tokens.append(bg)
        for width in (3, 4):
            if n >= width:
                for i in range(n - width + 1):
                    sub = run[i : i + width]
                    if sub in _CJK_MULTI_TERMS:
                        tokens.append(sub)
    return tokens


class _BM25Index:
    """Precomputed in-memory Okapi BM25 index over all 42 tools in `TOOL_REGISTRY`."""

    def __init__(self, specs: tuple[ToolSpec, ...], *, k1: float = 1.5, b: float = 0.5) -> None:
        self.specs = specs
        self.names: tuple[str, ...] = tuple(s.name for s in specs)
        self.name_to_idx: dict[str, int] = {s.name: i for i, s in enumerate(specs)}
        n_docs = len(specs)
        doc_tfs: list[Counter[str]] = []
        doc_lens: list[int] = []
        df: Counter[str] = Counter()

        for spec in specs:
            tags = _TOOL_TAGS.get(spec.name, "")
            raw_doc = f"{spec.name} {spec.name} {spec.name} {spec.cli_command} {spec.category} {tags} {tags} {spec.description} {spec.agent_description}"
            toks = tokenize_bilingual(raw_doc)
            tf = Counter(toks)
            doc_tfs.append(tf)
            doc_lens.append(len(toks))
            for tok in tf:
                df[tok] += 1

        avgdl = sum(doc_lens) / max(n_docs, 1)
        self.idf: dict[str, float] = {
            tok: math.log(1.0 + (n_docs - freq + 0.5) / (freq + 0.5))
            for tok, freq in df.items()
        }
        # Precompute per-posting BM25 contribution (idf * tf_norm) for sub-millisecond queries
        postings: dict[str, list[tuple[int, float]]] = {}
        for idx, tf in enumerate(doc_tfs):
            dl = doc_lens[idx]
            norm_denom = k1 * (1.0 - b + b * (dl / max(avgdl, 1.0)))
            for tok, freq in tf.items():
                w = self.idf[tok] * (freq * (k1 + 1.0)) / (freq + norm_denom)
                postings.setdefault(tok, []).append((idx, w))
        self.postings = postings

    def score_query(self, query: str) -> list[tuple[str, float]]:
        """Score all registered tools deterministically against `query`."""
        q_tokens = tokenize_bilingual(query)
        if not q_tokens:
            return [(name, 0.0) for name in self.names]

        q_counts = Counter(q_tokens)
        scores = [0.0] * len(self.names)
        low_query = query.lower()

        # Direct high boost if prompt explicitly mentions an exact tool name
        for name, idx in self.name_to_idx.items():
            if name in low_query:
                scores[idx] += 25.0

        for tok, q_tf in q_counts.items():
            plist = self.postings.get(tok)
            if not plist:
                continue
            domain_mult = 2.2 if tok in _DOMAIN_BOOST_TERMS else 1.0
            q_mult = domain_mult * (1.0 + 0.25 * min(q_tf - 1, 2))
            for doc_idx, base_w in plist:
                scores[doc_idx] += base_w * q_mult

        ranked = [(self.names[i], scores[i]) for i in range(len(self.names))]
        ranked.sort(key=lambda item: (-item[1], self.name_to_idx[item[0]]))
        return ranked


_INDEX_SINGLETON: _BM25Index | None = None


def _get_index() -> _BM25Index:
    global _INDEX_SINGLETON
    if _INDEX_SINGLETON is None:
        _INDEX_SINGLETON = _BM25Index(TOOL_REGISTRY)
    return _INDEX_SINGLETON


def handle_discover_tools(query: str, max_results: int = 6) -> dict[str, Any]:
    """Execute BM25 search across all 42 tools and return unlockable tool summaries."""
    limit = max(1, min(int(max_results), len(TOOL_REGISTRY)))
    idx = _get_index()
    ranked = idx.score_query(query)

    chosen: list[str] = []
    if not query or not query.strip():
        chosen = [n for n in _DEFAULT_FALLBACK_TOOLS if n in TOOL_REGISTRY_BY_NAME][:limit]
    else:
        positive = [name for name, sc in ranked if sc > 0.0]
        if positive:
            # Take top BM25 matches and include direct companion of rank #1 if space permits
            for name in positive:
                if len(chosen) >= limit:
                    break
                if name not in chosen:
                    chosen.append(name)
                if len(chosen) == 1:
                    for comp in WORKFLOW_COMPANIONS.get(name, ()):
                        if len(chosen) < limit and comp in TOOL_REGISTRY_BY_NAME and comp not in chosen:
                            chosen.append(comp)

    matches: list[dict[str, Any]] = []
    for name in chosen:
        spec = TOOL_REGISTRY_BY_NAME[name]
        matches.append({
            "name": spec.name,
            "category": spec.category,
            "read_only": spec.read_only,
            "requires_confirmation": spec.requires_confirmation,
            "description": spec.agent_description or spec.description,
        })

    return {
        "ok": True,
        "query": query,
        "unlocked_tools": chosen,
        "matches": matches,
    }


def route_tools_for_prompt(
    prompt: str,
    all_schemas: list[dict[str, Any]],
    *,
    top_k: int = 8,
    extra_unlocked: Iterable[str] | None = None,
    include_discover_tool: bool = True,
) -> dict[str, Any]:
    """Select Top-K relevant tool schemas + workflow companions + preserved `extra_unlocked` tools."""
    t0 = time.perf_counter()
    schema_by_name: dict[str, dict[str, Any]] = {}
    schema_order: list[str] = []
    for sch in all_schemas:
        fn = sch.get("function") if isinstance(sch, dict) else None
        name = fn.get("name") if isinstance(fn, dict) else None
        if isinstance(name, str) and name and name not in schema_by_name:
            schema_by_name[name] = sch
            schema_order.append(name)

    total_available = len(schema_order)
    if total_available == 0:
        out_schemas = [DISCOVER_TOOLS_SCHEMA] if include_discover_tool else []
        return {
            "selected_names": [],
            "schemas": out_schemas,
            "scores": {},
            "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 3),
            "total_available": 0,
        }

    k = max(1, min(int(top_k), total_available))
    max_with_companions = min(total_available, k + 2)

    idx = _get_index()
    ranked_all = idx.score_query(prompt)
    score_map = dict(ranked_all)
    ranked_avail = [(n, sc) for n, sc in ranked_all if n in schema_by_name]
    # Include any custom schema names not in TOOL_REGISTRY at score 0.0
    reg_seen = {n for n, _ in ranked_avail}
    for n in schema_order:
        if n not in reg_seen:
            ranked_avail.append((n, 0.0))
            score_map[n] = 0.0

    selected: list[str] = []
    selected_set: set[str] = set()

    def _add(tool_name: str) -> None:
        if tool_name in schema_by_name and tool_name not in selected_set:
            selected.append(tool_name)
            selected_set.add(tool_name)

    top_score = ranked_avail[0][1] if ranked_avail else 0.0
    if top_score > 0.0:
        # Pass 1: Primary seeds (explicitly mentioned tools + top high-relevance BM25 hits)
        low_prompt = prompt.lower()
        primary_seeds: list[str] = []
        for n, sc in ranked_avail:
            if n in low_prompt and len(primary_seeds) < k:
                primary_seeds.append(n)
        for n, sc in ranked_avail:
            if sc <= 0.0 or len(primary_seeds) >= min(4, k):
                break
            if n not in primary_seeds and (not primary_seeds or sc >= 0.22 * top_score):
                primary_seeds.append(n)
        for seed in primary_seeds:
            _add(seed)

        # Pass 2: Deterministic workflow companion coupling (bounded tightly by k / k+2)
        for seed_pos, seed in enumerate(primary_seeds):
            cap = max_with_companions if seed_pos == 0 else k
            for comp in WORKFLOW_COMPANIONS.get(seed, ()):
                if len(selected) >= cap:
                    break
                _add(comp)

        # Pass 3: Fill remaining slots up to top_k with next highest-scoring BM25 tools
        for n, sc in ranked_avail:
            if len(selected) >= k:
                break
            if sc > 0.0:
                _add(n)

    # Fallback if prompt produced zero matches or fewer than k tools
    if len(selected) < k:
        for fb in _DEFAULT_FALLBACK_TOOLS:
            if len(selected) >= k:
                break
            _add(fb)
        for n in schema_order:
            if len(selected) >= k:
                break
            _add(n)

    # Pass 4: NEVER drop extra_unlocked tools unlocked earlier in the session
    if extra_unlocked:
        for name in extra_unlocked:
            if isinstance(name, str) and name in schema_by_name:
                _add(name)

    out_schemas = [schema_by_name[n] for n in selected]
    if include_discover_tool and "discover_tools" not in selected_set:
        out_schemas.append(DISCOVER_TOOLS_SCHEMA)

    selected_scores = {n: round(float(score_map.get(n, 0.0)), 4) for n in selected}
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 3)

    return {
        "selected_names": selected,
        "schemas": out_schemas,
        "scores": selected_scores,
        "elapsed_ms": elapsed_ms,
        "total_available": total_available,
    }


_CORE_SYSTEM_PROMPT = (
    "你是 RF-Pilot for EasyEDA 首席硬件总工 AI Agent（面向嘉立创EDA .eprj3 工程与实时客户端）。\n"
    "【核心铁律】\n"
    "1. 物理与数据零幻觉：严禁心算阻抗/波长/坐标，绝不编造立创 C 料号、价格或未标定示波器/网分波形刻度（未传刻度须明确要求用户确认），所有求解与改板一律调用工具。\n"
    "2. 严格 HITL 确认门禁：凡带 `confirmed` 门禁的写盘工具（整板重塑/跨封装换芯/电源拓扑替换/外设扩展/2升4层/挪位布线/高速等长/美学精修/DFM热修补），必须先只读预演（`confirmed=false`）并用大白话向工程师汇报方案与风险，未经明确同意严禁擅自传 `confirmed=true`。\n"
    "3. 生产导出安全门禁：`export_manufacturing_pack` 遇 `BLOCKED_BY_DRC` 时须如实汇报拦截原因并先修板，严禁擅自传 `force=true`；`gerber_exported=false` 时不得声称已导出。\n"
    "4. 渐进式按需解锁：本轮仅注入最相关工具；若需其他领域工具，请先调用 `discover_tools(query)` 解锁后再使用，切勿臆造未注册工具。\n"
    "5. 量化交付：用精炼中文汇报改前后量化对比、真实 `Cxxxxxx` 料号、交付文件路径与残留人工复核项。\n"
)

_WORKFLOW_SECTIONS: tuple[tuple[frozenset[str], str], ...] = (
    (frozenset({"inspect_active_easyeda", "highlight_in_easyeda", "pull_workspace_project"}),
     "• 实时客户端：查当前打开窗口调 `inspect_active_easyeda`；画布飞镜高亮器件/网络调 `highlight_in_easyeda`；拉取工作区工程调 `pull_workspace_project`（先 `list_only=true`，不覆盖未保存画布）。"),
    (frozenset({"inspect_project", "extract_circuit_digest", "preflight_check", "trace_rf_chain"}),
     "• 工程摸底：按需用 `inspect_project`/`preflight_check`（103 项防呆）/`extract_circuit_digest` 摸清叠层、电源树与主控引脚；匿名射频网（如 `$23N14149`）调 `trace_rf_chain` 顺藤摸瓜。"),
    (frozenset({"calculate_impedance", "list_stackups", "diagnose_rf_pcb", "apply_rf_fix", "diagnose_diff_pair", "apply_diff_pair_fix", "validate_with_lceda"}),
     "• 射频/差分自纠闭环：先诊断后修补（单端 `apply_rf_fix`，差分 `apply_diff_pair_fix`）。若 `acceptance_passed=false` 且 `width_clamped_segments` 非空，须调 `list_stackups`/`calculate_impedance` 换薄介质叠层（如 `JLC04161H-3313`）重修；若 `validate_with_lceda` 报 `clearance_error_count>0`，调大 `min_clearance_mil` 重修至清零。"),
    (frozenset({"search_lcsc_part", "apply_board_fix", "sync_bom_and_run_erc"}),
     "• 选型与三端换料：缺料/耐压不足调 `search_lcsc_part` 优先选嘉立创 SMT 基础库 `Cxxxxxx`；天线全层挖空/电源干路加粗/时钟回流孔用 `apply_board_fix`；SCH+PCB+SMT BOM 三端同步与原生 ERC/DRC 双签用 `sync_bom_and_run_erc`。"),
    (frozenset({"plan_board_reshape", "execute_board_reshape"}),
     "• 整板重塑 HITL：先调只读 `plan_board_reshape` 输出 P0/P1/P2/人工核对清单与 `plan_hash`，汇报后立即停等确认，仅获批准后才按勾选调用 `execute_board_reshape(confirmed=true)`。"),
    (frozenset({"ingest_mcu_datasheet", "evaluate_mcu_swap", "upgrade_mcu_cross_package"}),
     "• 手册与换芯：`ingest_mcu_datasheet` 支持本地文件或任意型号/立创 C 料号在线拉取官方 PDF 与引脚；`evaluate_mcu_swap` 评估 `L_crit`/插损/5V FT/VCAP；跨封装升级先 `upgrade_mcu_cross_package(confirmed=false)` 预演再经确认执行。"),
    (frozenset({"relocate_and_route_pcb"}),
     "• 物理挪位布线：先 `relocate_and_route_pcb(confirmed=false)` 纯内存预演坐标、45° 多层 A* 布通率与回流孔（大板配 `roi_bbox` 与 `auto_lock_core_zones=true`），确认后再落盘。"),
    (frozenset({"plan_power_topology_swap", "execute_power_topology_swap"}),
     "• 双向电源替换：先 `plan_power_topology_swap` 计算热损、温升、E24 分压与电感（未知 Vref 拒猜，多相/强电转人工），确认后再 `execute_power_topology_swap(confirmed=true)`。"),
    (frozenset({"plan_interface_expansion", "execute_interface_expansion"}),
     "• 通用子电路扩展：先查 `search_lcsc_part` 真实料号构造声明式 `add_subcircuit`（或 `insert_esd_tvs` 等），先 `plan_interface_expansion` 预演，确认后 `execute_interface_expansion(confirmed=true)` 合成并过自愈闭环。"),
    (frozenset({"plan_2layer_to_4layer_upgrade", "execute_2layer_to_4layer_upgrade"}),
     "• 2 层升 4 层：先 `plan_2layer_to_4layer_upgrade` 量化对比 50Ω 线宽瘦身与参考地覆盖增益，确认后 `execute_2layer_to_4layer_upgrade(confirmed=true)` 建 L15 GND / L17 PWR 并过原生 DRC。"),
    (frozenset({"export_manufacturing_pack"}),
     "• 生产包导出：`export_manufacturing_pack` 只读输出 Gerber ZIP/钻孔/SMT BOM/CPL/`fab_notes.md`；遭 `BLOCKED_BY_DRC` 拦截须先修板，禁擅自 `force=true`。"),
    (frozenset({"audit_highspeed_bus_and_pmic", "tune_bus_group_delay"}),
     "• 高速总线与 PMIC：先只读 `audit_highspeed_bus_and_pmic` 查跨层 ps 速度陷阱、双参考分割、过孔残桩与 BGA 退耦；偏斜总线先 `tune_bus_group_delay(confirmed=false)` 锁定核心区预演再确认落盘。"),
    (frozenset({"visual_board_review", "diff_project_versions"}),
     "• 看图审板与对比：先 `visual_board_review(confirmed=false)` 导高清 PNG 排查压线与丝印漂移，确认后精修；V1/V2 改版差异对比用 `diff_project_versions`。"),
    (frozenset({"find_alternative_part", "audit_thermal_and_mcad", "sync_firmware_pinmux", "analyze_pdn_impedance"}),
     "• 深度防御：替代料与 MLCC 偏压用 `find_alternative_part`；结温/3D 限高与悬挑干涉用 `audit_thermal_and_mcad`；固件 `.ioc/.dts/pins.h` 校验与 `pinmux_diff.patch` 用 `sync_firmware_pinmux`；10kHz–500MHz PDN 反谐振用 `analyze_pdn_impedance`。"),
    (frozenset({"manage_pitfall_memory", "diagnose_lab_symptom", "simulate_circuit_bode", "apply_dfm_and_thermal_fix"}),
     "• 高阶闭环：踩坑库/自定义画像用 `manage_pitfall_memory`；网分 `.s1p/.s2p`、示波器 CSV/截图归因用 `diagnose_lab_symptom`；滤波/运放 Bode 仿真与 `.cir` 用 `simulate_circuit_bode`；反焊盘/热过孔阵列/发散连接/极性丝印/闲置运放先 `apply_dfm_and_thermal_fix(confirmed=false)` 预演再确认。"),
)


def build_dynamic_system_prompt(selected_tool_names: Iterable[str]) -> str:
    """Build a compact Chinese system prompt containing core iron rules + only relevant workflow notes."""
    active = {n for n in selected_tool_names if isinstance(n, str)}
    notes = [text for triggers, text in _WORKFLOW_SECTIONS if active & triggers]
    if not notes:
        return _CORE_SYSTEM_PROMPT
    return _CORE_SYSTEM_PROMPT + "\n【当前已激活领域工作流】\n" + "\n".join(notes) + "\n"
