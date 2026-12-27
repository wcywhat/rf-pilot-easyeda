"""Tiered Whole-Board Reshape Planner, Human Confirmation Gate & Linked Executor.

Integrates 60+ deterministic preflight findings, whole-board circuit digest, RF & diff-pair
diagnostics, Scenario A (`cost_down`), Scenario B (`power_upgrade`), and Scenario C (`gpio_remap`)
into a human-in-the-loop (HITL) proposal (`plan_board_reshape`) and strict confirmation-gated
executor (`execute_board_reshape`).
"""

from __future__ import annotations

import hashlib
import json
import logging
import math
import re
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Literal

from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable, search_lcsc_components
from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument, SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, SchematicDocument, find_esch2_files, parse_esch2
from rf_pilot.physics.impedance import max_stitching_via_pitch_mil, solve_width_for_impedance_mil
from rf_pilot.physics.stackups import JLCPCB_STACKUPS, resolve_stackup
from rf_pilot.report.html_report import generate_preflight_html_report
from .analyzer import analyze_rf_pcb, detect_antenna_zone
from .board_surgery import (
    _compute_module_antenna_keepout_targets,
    _render_eco_markdown,
    export_jlcpcb_smt_bom_csv,
    generate_firmware_pin_header,
)
from .circuit_digest import extract_circuit_digest
from .cost_down import build_cost_down_reshape_items
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .gpio_remap import apply_gpio_remap_item, build_gpio_remap_reshape_items
from .grounding_si import audit_high_speed_return_paths
from .mcu_swap import evaluate_mcu_swap
from .power_upgrade import (
    _pick_free_sch_spot,
    build_power_upgrade_reshape_items,
    plan_added_passive_auto_connections,
)
from .preflight import PreflightReport, run_preflight_audit
from .rf_chain import _build_comp_net_maps, discover_rf_chains
from .rlc_audit import classify_component_role, parse_capacitance_farad


TierType = Literal["P0_CRITICAL", "P1_RECOMMENDED", "P2_OPTIMIZE", "MANUAL_REVIEW"]
ExecutionMode = Literal[
    "sch_primitive_patch",
    "bom_3way_sync",
    "pcb_geometry_fix",
    "pcb_pour_reshape",
    "gpio_remap",
    "rf_or_diff_fix",
    "manual_only",
]

_TIER_RANK = {
    "P0_CRITICAL": 0,
    "P1_RECOMMENDED": 1,
    "P2_OPTIMIZE": 2,
    "MANUAL_REVIEW": 3,
}

_TRACKED_EXTS = {".epcb2", ".esch2", ".epru", ".epro2", ".eprj3", ".elib2", ".efoo2", ".edev2", ".esym2"}


@dataclass
class ReshapeItem:
    item_id: str
    tier: TierType
    domain: str
    title: str
    plain_summary: str
    finding_codes: list[str]
    designators: list[str]
    nets: list[str]
    automatable: bool
    selected_by_default: bool
    execution_mode: ExecutionMode
    params: dict[str, Any] = field(default_factory=dict)
    adjustable_fields: list[str] = field(default_factory=list)
    risk_note: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ReshapePlan:
    plan_id: str
    plan_hash: str
    source_fingerprint: str
    project_path: str
    project_name: str
    source_mode: Literal["offline_project", "live_easyeda"]
    live_session_id: str | None = None
    source_pcb_uuid: str = ""
    preflight_summary: dict[str, Any] = field(default_factory=dict)
    circuit_summary: dict[str, Any] = field(default_factory=dict)
    tier_counts: dict[str, int] = field(default_factory=dict)
    items: list[ReshapeItem] = field(default_factory=list)
    mcu_swap_summary: dict[str, Any] | None = None
    confirmation_required: bool = True
    confirmation_instructions: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def compute_source_fingerprint(project_path: str | Path) -> str:
    """Compute a deterministic 12-char SHA-256 fingerprint across all project V3 design files."""
    p = Path(project_path)
    if not p.exists():
        return ""
    h = hashlib.sha256()
    if p.is_file():
        h.update(p.name.encode("utf-8"))
        h.update(p.read_bytes())
        return h.hexdigest()[:12]

    files = sorted(
        (f for f in p.rglob("*") if f.is_file() and f.suffix.lower() in _TRACKED_EXTS),
        key=lambda f: f.relative_to(p).as_posix(),
    )
    for f in files:
        # Ignore output/backup folders if nested inside a workspace root
        rel = f.relative_to(p).as_posix()
        if rel.startswith(("patched_project/", "live_backup/")):
            continue
        h.update(rel.encode("utf-8"))
        h.update(b"\x00")
        h.update(f.read_bytes())
        h.update(b"\x00")
    return h.hexdigest()[:12]


def _compute_plan_hash(core_payload: dict[str, Any]) -> str:
    canon = json.dumps(core_payload, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
    return hashlib.sha256(canon.encode("utf-8")).hexdigest()[:12]


def _try_parse_sch(project_path: str | Path) -> SchematicDocument | None:
    try:
        sch_files = find_esch2_files(project_path)
        if sch_files:
            return parse_esch2(sch_files[0])
    except FileNotFoundError:
        return None
    except Exception:
        return None
    return None


def _sch_spot_collides_with_pins_or_wires(
    sch_doc: SchematicDocument | None,
    cx: float,
    cy: float,
    *,
    page_uuid: str | None = None,
) -> bool:
    """Return True if placing a 2-pin passive (+ +/-40 stub) at (cx, cy) collides with centers, pins, or wires."""
    if sch_doc is None:
        return False
    footprint_box = box(cx - 48.0, cy - 14.0, cx + 48.0, cy + 14.0)
    for comp in sch_doc.components.values():
        if comp.is_drawing_frame:
            continue
        if page_uuid and comp.page_uuid and comp.page_uuid != page_uuid:
            continue
        if math.hypot(cx - comp.x, cy - comp.y) < 45.0:
            return True
        for px, py in sch_doc.get_component_pin_tips(comp.id).values():
            if cx - 48.0 <= px <= cx + 48.0 and cy - 14.0 <= py <= cy + 14.0:
                return True
    for wg in sch_doc.wires.values():
        if page_uuid and wg.page_uuid and wg.page_uuid != page_uuid:
            continue
        for seg in wg.segments:
            if (cx - 48.0 <= seg.start_x <= cx + 48.0 and cy - 14.0 <= seg.start_y <= cy + 14.0) or (
                cx - 48.0 <= seg.end_x <= cx + 48.0 and cy - 14.0 <= seg.end_y <= cy + 14.0
            ):
                return True
            if LineString([(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]).intersects(footprint_box):
                return True
    return False


def _render_plan_markdown(plan: ReshapePlan) -> str:
    lines = [
        f"# 整板智能重塑方案提案 (`{plan.project_name}`)",
        "",
        f"- **方案编号 (`plan_id`)**: `{plan.plan_id}`",
        f"- **防篡改校验 (`plan_hash`)**: `{plan.plan_hash}`",
        f"- **工程指纹 (`source_fingerprint`)**: `{plan.source_fingerprint}`",
        f"- **来源模式**: `{plan.source_mode}`"
        + (f" (live_session_id=`{plan.live_session_id}`)" if plan.live_session_id else ""),
        f"- **分级统计**: `P0_CRITICAL={plan.tier_counts.get('P0_CRITICAL', 0)}`, "
        f"`P1_RECOMMENDED={plan.tier_counts.get('P1_RECOMMENDED', 0)}`, "
        f"`P2_OPTIMIZE={plan.tier_counts.get('P2_OPTIMIZE', 0)}`, "
        f"`MANUAL_REVIEW={plan.tier_counts.get('MANUAL_REVIEW', 0)}`",
        "",
        f"> **人机协同门禁**：{plan.confirmation_instructions}",
        "",
    ]

    if isinstance(plan.mcu_swap_summary, dict) and plan.mcu_swap_summary:
        ms = plan.mcu_swap_summary
        phys = dict(ms.get("physics_summary") or {})
        lines.extend(
            [
                "## 数据手册驱动换主控评估摘要 (MCU Swap)",
                "",
                f"- **主控替换**: `{ms.get('mcu_designator', '')}`: `{ms.get('current_mcu', '')}` ({ms.get('current_package', '')}) -> `{ms.get('target_mcu', '')}` ({ms.get('target_package', '')})",
                f"- **封装物理兼容**: `{'是 (同封装 Pin-to-Pin 可自动化)' if ms.get('package_compatible') else '否 (跨异形封装，仅生成映射表与 MANUAL_REVIEW)'}`",
                f"- **高速临界线长变化**: `L_crit`: `{phys.get('l_crit_old_mm', 0)} mm` -> `{phys.get('l_crit_new_mm', 0)} mm`（新晋敏感高速线 `{phys.get('newly_sensitive_hs_net_count', 0)}` 条）",
                f"- **叠层评估**: 当前 `{phys.get('stackup_used', '')}`" + (f"，建议切换 `{phys.get('recommended_stackup')}`" if phys.get("recommended_stackup") else ""),
                f"- **换芯风险数**: `{ms.get('findings_count', len(ms.get('findings') or []))}` 项",
                "",
            ]
        )
        mig_rows = list(ms.get("pin_migration_table") or [])
        if mig_rows:
            lines.append("### 引脚迁移对照亮点（前 12 项）")
            lines.append("")
            lines.append("| 原引脚 | 网络 | 目标引脚 | 状态 |")
            lines.append("|---|---|---|---|")
            for r in mig_rows[:12]:
                lines.append(
                    f"| #{r.get('old_pin_number', '')} ({r.get('old_pin_name', '')}) | `{r.get('net_name', '')}` | "
                    f"#{r.get('target_pin_number', '')} ({r.get('target_pin_name', '')}) | `{r.get('status', '')}` |"
                )
            lines.append("")
        draft_h = str(ms.get("board_pins_draft_h") or "").strip()
        if draft_h:
            lines.extend(["### `board_pins_draft.h` 草案", "", "```c", draft_h, "```", ""])

    tier_labels = {
        "P0_CRITICAL": "一、P0 致命排雷（强烈建议优先修复）",
        "P1_RECOMMENDED": "二、P1 工程升规与体验优化（默认勾选，可按需取消）",
        "P2_OPTIMIZE": "三、P2 降本换料与可选项（默认不自动勾选，按需勾选）",
        "MANUAL_REVIEW": "四、需工程师人工核对边界项（只给排查方案，不自动越权改板）",
    }
    for tier_key in ("P0_CRITICAL", "P1_RECOMMENDED", "P2_OPTIMIZE", "MANUAL_REVIEW"):
        group = [it for it in plan.items if it.tier == tier_key]
        lines.append(f"## {tier_labels[tier_key]}")
        lines.append("")
        if not group:
            lines.append("- （本级无待处理项）")
            lines.append("")
            continue
        for it in group:
            chk = "x" if it.selected_by_default else " "
            auto_tag = f"可自动执行 `{it.execution_mode}`" if it.automatable else "仅人工确认"
            lines.append(f"- [{chk}] **`{it.item_id}`** `{it.title}` （{auto_tag}）")
            lines.append(f"  - 大白话说明：{it.plain_summary}")
            if it.designators:
                lines.append(f"  - 涉及位号：`{', '.join(it.designators)}`")
            if it.nets:
                lines.append(f"  - 涉及网络：`{', '.join(it.nets)}`")
            if it.adjustable_fields:
                lines.append(f"  - 工程师可调参数：`{', '.join(it.adjustable_fields)}`")
            if it.risk_note:
                lines.append(f"  - 边界与风险提示：{it.risk_note}")
        lines.append("")
    return "\n".join(lines) + "\n"


def _detect_diff_pairs(doc: PcbDocument) -> list[tuple[str, str]]:
    """Detect routed differential pairs (e.g. USB_DP/USB_DM, *_P/*_N) for optional optimization."""
    all_nets = {ln.net_name for ln in doc.lines.values() if ln.net_name} | {
        ar.net_name for ar in doc.arcs.values() if ar.net_name
    }
    upper_map = {n.upper(): n for n in all_nets}
    pairs: list[tuple[str, str]] = []
    if "USB_DP" in upper_map and "USB_DM" in upper_map:
        pairs.append((upper_map["USB_DP"], upper_map["USB_DM"]))
    for nu, orig_p in sorted(upper_map.items()):
        if nu.endswith("_P") and (nu[:-2] + "_N") in upper_map:
            pair = (orig_p, upper_map[nu[:-2] + "_N"])
            if pair not in pairs:
                pairs.append(pair)
    return pairs


def _build_preflight_and_rf_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    covered_keys: set[tuple[str, str, str]],
    *,
    include_preflight: bool,
    include_rf: bool,
) -> tuple[list[dict[str, Any]], set[str]]:
    """Convert remaining preflight findings + RF/diff-pair defects into ReshapeItems and protected designators."""
    items: list[dict[str, Any]] = []
    extra_protected_des: set[str] = set()

    if include_preflight:
        # Module antenna keepouts -> P0_CRITICAL pcb_geometry_fix
        ant_targets = _compute_module_antenna_keepout_targets(doc)
        if ant_targets:
            for des, dev, coords, missing_lids in ant_targets:
                covered_keys.add(("MODULE_ANTENNA_KEEPOUT_VIOLATION", des.upper(), ""))
                items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "rf_si_emc",
                        "title": f"为无线模组 {des} 板载天线添加全层 PROHIBIT 净空挖空区",
                        "plain_summary": (
                            f"无线模组 {des} ({dev}) 的板载天线辐射区下方存在铜皮/走线侵入；"
                            f"确认后将在铜层 {missing_lids} 自动添加 PROHIBIT 禁铺铜区（重铺铜后自动退让）。"
                        ),
                        "finding_codes": ["MODULE_ANTENNA_KEEPOUT_VIOLATION"],
                        "designators": [des],
                        "nets": [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "add_module_antenna_keepout",
                            "designator": des,
                            "layers": missing_lids,
                            "coords": [[x, y] for x, y in coords],
                        },
                        "adjustable_fields": [],
                        "risk_note": "仅禁止铜皮与铺铜侵入天线下方，不删除既有信号焊盘。",
                    }
                )

        # High-speed return vias -> P1_RECOMMENDED pcb_geometry_fix
        hs_issues = [it for it in audit_high_speed_return_paths(doc) if it.code == "HS_VIA_MISSING_RETURN_VIA"]
        if hs_issues:
            for it in hs_issues:
                covered_keys.add(("HS_VIA_MISSING_RETURN_VIA", "", (it.net_name or "").upper()))
            items.append(
                {
                    "tier": "P1_RECOMMENDED",
                    "domain": "rf_si_emc",
                    "title": f"高速信号换层过孔旁补打伴随回流地过孔 ({len(hs_issues)} 处)",
                    "plain_summary": (
                        f"检测到 {len(hs_issues)} 处高速时钟换层过孔 90 mil 内缺乏伴随 GND 回流地孔；"
                        f"确认后将在防撞安全间距内自动补打 SUTURE 回流地孔。"
                    ),
                    "finding_codes": ["HS_VIA_MISSING_RETURN_VIA"],
                    "designators": [],
                    "nets": sorted({it.net_name for it in hs_issues if it.net_name}),
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "pcb_geometry_fix",
                    "params": {
                        "op": "add_hs_return_vias",
                        "min_clearance_mil": 6.5,
                    },
                    "adjustable_fields": ["min_clearance_mil"],
                }
            )

        # Type-C CC wrong resistor -> P0_CRITICAL bom_3way_sync
        # I2C pullup wrong resistor -> P1_RECOMMENDED bom_3way_sync
        for f in preflight_report.findings:
            des = f.designators[0] if f.designators else ""
            fkey = (f.code, des.upper(), (f.net_name or "").upper())
            if fkey in covered_keys:
                continue

            if f.code in ("TYPEC_CC_WRONG_RESISTOR_VALUE", "TYPEC_CC_RESISTOR_WRONG_VALUE") and len(f.designators) >= 2:
                covered_keys.add(fkey)
                r_des = f.designators[1]
                extra_protected_des.add(r_des.upper())
                items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "bom_rlc",
                        "title": f"修正 Type-C CC 下拉电阻 {r_des} -> 5.1kΩ ±1% (C23186)",
                        "plain_summary": (
                            f"Type-C 配置脚下拉电阻 {r_des} 阻值不符合 5.1kΩ 规范，会导致 C-to-C 线无法供电；"
                            f"确认后三端同步替换为 5.1kΩ 基础库电阻。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [r_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": r_des,
                            "lcsc_id": "C23186",
                            "mpn": "0603WAF5101T5E",
                            "manufacturer": "UNI-ROYAL",
                            "value": "5.1kΩ",
                            "jlcpcb_part_class": "Basic Part",
                            "reason": "USB Type-C CC 下拉电阻修正为 5.1kΩ ±1%",
                        },
                        "adjustable_fields": ["lcsc_id", "value", "mpn"],
                    }
                )
            elif f.code in ("I2C_PULLUP_WRONG_VALUE", "I2C_PULLUP_OUT_OF_RANGE") and f.designators:
                covered_keys.add(fkey)
                r_des = f.designators[0]
                extra_protected_des.add(r_des.upper())
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "bom_rlc",
                        "title": f"修正 I2C 上拉电阻 {r_des} -> 4.7kΩ ±1% (C23162)",
                        "plain_summary": f"I2C 总线上拉电阻 {r_des} 偏离标准范围，建议三端同步替换为 4.7kΩ 基础库电阻。",
                        "finding_codes": [f.code],
                        "designators": [r_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": r_des,
                            "lcsc_id": "C23162",
                            "mpn": "0603WAF4701T5E",
                            "manufacturer": "UNI-ROYAL",
                            "value": "4.7kΩ",
                            "jlcpcb_part_class": "Basic Part",
                            "reason": "I2C 总线上拉电阻修正为标准 4.7kΩ",
                        },
                        "adjustable_fields": ["lcsc_id", "value", "mpn"],
                    }
                )

    # RF & Diff-Pair diagnostics -> P1_RECOMMENDED rf_or_diff_fix
    if include_rf:
        rf_chains = discover_rf_chains(doc, max_hops=6)
        rf_nets_seen: set[str] = set()
        for ch in rf_chains.get("chains") or []:
            if ch.get("chain_category") != "rf_high_freq":
                continue
            for ninfo in ch.get("nets") or []:
                nname = str(ninfo.get("net_name") or "") if isinstance(ninfo, dict) else str(ninfo or "")
                lcnt = int(ninfo.get("line_count", 0)) if isinstance(ninfo, dict) else len(doc.net_lines(nname))
                if nname and lcnt > 0 and nname not in rf_nets_seen:
                    rf_nets_seen.add(nname)
                    try:
                        rep = analyze_rf_pcb(doc, net_name=nname)
                        if rep.defects:
                            items.append(
                                {
                                    "tier": "P1_RECOMMENDED",
                                    "domain": "rf_si_emc",
                                    "title": f"射频 50Ω 微带/CPWG 线宽、45°倒角与缝合地过孔优化 ({nname})",
                                    "plain_summary": (
                                        f"射频网络 '{nname}' 当前健康分 {rep.health_score}/100，存在 {len(rep.defects)} 项问题"
                                        f"（当前均值 {rep.avg_z0_ohm:.1f}Ω，目标 50Ω 推荐线宽 {rep.recommended_width_mil:.2f} mil）；"
                                        f"确认后将防撞调宽、倒角 45°、剪除悬空枝节并补打 λ/20 伴随地过孔。"
                                    ),
                                    "finding_codes": sorted({d.code for d in rep.defects}),
                                    "designators": [],
                                    "nets": [nname],
                                    "automatable": True,
                                    "selected_by_default": True,
                                    "execution_mode": "rf_or_diff_fix",
                                    "params": {
                                        "kind": "rf",
                                        "net_name": nname,
                                        "freq_ghz": rep.freq_ghz,
                                        "target_z0_ohm": 50.0,
                                        "min_clearance_mil": 6.0,
                                    },
                                    "adjustable_fields": ["target_z0_ohm", "freq_ghz", "min_clearance_mil"],
                                }
                            )
                    except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
                        logging.getLogger(__name__).warning("RF chain analysis skipped during reshape plan: %s", exc)

        for p_net, n_net in _detect_diff_pairs(doc):
            try:
                drep = analyze_diff_pair(doc, pos_net=p_net, neg_net=n_net)
                if drep.defects:
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "rf_si_emc",
                            "title": f"高速差分对 ({p_net}/{n_net}) 90Ω 阻抗调宽与回流过孔优化",
                            "plain_summary": (
                                f"差分对 ({p_net}/{n_net}) 当前健康分 {drep.health_score}/100，Zdiff={drep.z_diff_ohm:.1f}Ω"
                                f"（推荐线宽 {drep.recommended_width_mil:.2f} mil）；确认后将防撞调宽并补齐回流地过孔。"
                            ),
                            "finding_codes": sorted({d.code for d in drep.defects}),
                            "designators": [],
                            "nets": [p_net, n_net],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "rf_or_diff_fix",
                            "params": {
                                "kind": "diff_pair",
                                "pos_net": p_net,
                                "neg_net": n_net,
                                "target_zdiff_ohm": 90.0,
                                "min_clearance_mil": 5.5,
                            },
                            "adjustable_fields": ["target_zdiff_ohm", "min_clearance_mil"],
                        }
                    )
            except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
                logging.getLogger(__name__).warning("Diff-pair analysis skipped for %s/%s during reshape plan: %s", p_net, n_net, exc)

    # Remaining non-automatable Preflight findings -> MANUAL_REVIEW
    if include_preflight:
        for f in preflight_report.findings:
            des = f.designators[0] if f.designators else ""
            fkey = (f.code, des.upper(), (f.net_name or "").upper())
            if fkey in covered_keys:
                continue
            covered_keys.add(fkey)
            cat_domain = "connectivity" if f.category == "connectivity" else (
                "rf_si_emc" if "rf" in f.category or "emc" in f.category or "si" in f.category else "bom_rlc"
            )
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": cat_domain,
                    "title": f"[{f.severity}] {f.code} ({', '.join(f.designators) or f.net_name or '全板'})",
                    "plain_summary": f.message,
                    "finding_codes": [f.code],
                    "designators": list(f.designators),
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": dict(f.metrics),
                    "adjustable_fields": [],
                    "risk_note": "该问题涉及布线拓扑/结构或原理图人工判定，不会自动改板，请人工处理后复查。",
                }
            )

    return items, extra_protected_des


def _item_dedup_key(it: dict[str, Any]) -> tuple[str, tuple[str, ...], tuple[str, ...], str, str]:
    params = it.get("params") or {}
    return (
        str(it.get("execution_mode") or ""),
        tuple(str(x) for x in (it.get("designators") or [])),
        tuple(str(x) for x in (it.get("nets") or [])),
        str(params.get("op") or ""),
        str(params.get("from_pin") or ""),
    )


def _serialize_datasheet_ref(val: Any) -> Any:
    if val is None:
        return None
    if isinstance(val, dict):
        return val
    if hasattr(val, "to_dict"):
        return val.to_dict()
    return str(val)


def plan_board_reshape(
    project_path: str | Path | None = None,
    output_dir: str | Path | None = None,
    goals: list[str] | None = None,
    include_cost_down: bool = True,
    include_power_upgrade: bool = True,
    include_gpio_remap: bool = True,
    live_session_id: str | None = None,
    remap_requests: list[dict[str, Any]] | None = None,
    new_signal_nets: list[str] | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
    allow_uart0_pins: bool = False,
    allow_live_lcsc_lookup: bool = False,
    target_mcu_datasheet: str | Path | dict[str, Any] | None = None,
    current_mcu_datasheet: str | Path | dict[str, Any] | None = None,
    mcu_designator: str = "",
) -> dict[str, Any]:
    """Strictly read-only whole-board audit + tiered reshape proposal generator."""
    norm_goals = {str(g).strip().lower() for g in goals if str(g).strip()} if goals else None
    if norm_goals is not None and "mcu_swap" in norm_goals and not target_mcu_datasheet:
        raise ValueError("goals 包含 'mcu_swap' 时必须提供 target_mcu_datasheet 参数")

    want_power = include_power_upgrade and (norm_goals is None or "power_upgrade" in norm_goals or "power" in norm_goals or "all" in norm_goals)
    want_gpio = include_gpio_remap and (norm_goals is None or "gpio_remap" in norm_goals or "gpio" in norm_goals or "all" in norm_goals)
    want_cost = include_cost_down and (norm_goals is None or "cost_down" in norm_goals or "bom" in norm_goals or "all" in norm_goals)
    want_preflight = norm_goals is None or "preflight" in norm_goals or "all" in norm_goals
    want_rf = norm_goals is None or "rf" in norm_goals or "rf_si_emc" in norm_goals or "preflight" in norm_goals or "all" in norm_goals
    want_mcu_swap = bool(target_mcu_datasheet) and (norm_goals is None or "all" in norm_goals or "mcu_swap" in norm_goals)

    source_mode: Literal["offline_project", "live_easyeda"] = "offline_project"
    resolved_sid = live_session_id
    source_pcb_uuid = ""
    actual_project_path: Path

    is_live_req = project_path is None or str(project_path).strip().lower() in ("", "live", "active")
    if is_live_req:
        source_mode = "live_easyeda"
        snap_root = Path(output_dir) / "live_snapshot" if output_dir else Path(tempfile.mkdtemp(prefix="rf_pilot_plan_"))
        cli = LcedaCli()
        snap = cli.export_active_project_snapshot(snap_root, session_id=live_session_id)
        resolved_sid = snap.session_id
        source_pcb_uuid = snap.pcb_uuid
        actual_project_path = Path(snap.pcb_snapshot_path or snap.snapshot_path)
    else:
        actual_project_path = Path(project_path)

    epcb2_path = find_epcb2_files(actual_project_path)[0]
    doc = parse_epcb2(epcb2_path)
    if not source_pcb_uuid:
        source_pcb_uuid = doc.doc_uuid
    sch_doc = _try_parse_sch(actual_project_path)
    src_fp = compute_source_fingerprint(actual_project_path)

    preflight_report = run_preflight_audit(doc)
    digest = extract_circuit_digest(doc)

    # Always compute power_upgrade voltage protections so cost_down never downgrades capacitor ratings
    power_items, prot_min_v, prot_des, covered_keys = build_power_upgrade_reshape_items(
        doc,
        preflight_report,
        sch_doc=sch_doc,
        upgrade_requests=upgrade_requests if want_power else None,
        allow_live_lookup=allow_live_lcsc_lookup,
        live_session_id=resolved_sid,
    )

    raw_items: list[dict[str, Any]] = []
    if want_power:
        raw_items.extend(power_items)

    if want_gpio or remap_requests or new_signal_nets:
        gpio_items, gpio_covered = build_gpio_remap_reshape_items(
            doc,
            preflight_report,
            remap_requests=remap_requests,
            new_signal_nets=new_signal_nets,
            allow_uart0_pins=allow_uart0_pins,
        )
        covered_keys |= gpio_covered
        raw_items.extend(gpio_items)

    if want_preflight or want_rf or want_power or want_cost:
        from .wave2_reshape_bridge import build_wave2_reshape_items

        w2_items, w2_prot = build_wave2_reshape_items(
            doc,
            preflight_report,
            covered_keys,
            protected_designators=prot_des,
            include_pdn_bridge=want_power,
        )
        # Always propagate MLCC / ADC divider protections BEFORE cost_down runs
        prot_des |= w2_prot
        if want_preflight or want_rf:
            raw_items.extend(w2_items)
        elif want_power:
            raw_items.extend(it for it in w2_items if it.get("domain") == "power_upgrade")

    if want_preflight or want_rf:
        pf_rf_items, extra_prot = _build_preflight_and_rf_items(
            doc,
            preflight_report,
            covered_keys,
            include_preflight=want_preflight,
            include_rf=want_rf,
        )
        prot_des |= extra_prot
        raw_items.extend(pf_rf_items)

    cost_down_summary: dict[str, Any] = {}
    if want_cost:
        cd_items, cd_rep = build_cost_down_reshape_items(
            doc,
            protected_min_voltage_by_des=prot_min_v,
            protected_designators=prot_des,
            allow_live_lookup=allow_live_lcsc_lookup,
            live_session_id=resolved_sid,
        )
        raw_items.extend(cd_items)
        cost_down_summary = {
            "total_populated": cd_rep.total_populated,
            "dnp_skipped_count": cd_rep.dnp_skipped_count,
            "basic_part_count": cd_rep.basic_part_count,
            "extended_part_count": cd_rep.extended_part_count,
            "missing_part_count": cd_rep.missing_part_count,
            "auto_swappable_count": cd_rep.auto_swappable_count,
            "manual_review_count": cd_rep.manual_review_count,
            "skipped_protected_count": cd_rep.skipped_protected_count,
        }

    mcu_swap_summary: dict[str, Any] | None = None
    if want_mcu_swap:
        stackup_name_resolved = resolve_stackup(doc, None).name
        mcu_swap_res = evaluate_mcu_swap(
            doc,
            sch_doc,
            target_datasheet=target_mcu_datasheet,  # type: ignore[arg-type]
            current_datasheet=current_mcu_datasheet,
            mcu_designator=mcu_designator,
            stackup_name=stackup_name_resolved if stackup_name_resolved in JLCPCB_STACKUPS else None,
            min_clearance_mil=6.5,
        )
        seen_dedup_keys = {_item_dedup_key(it) for it in raw_items}
        seen_widen_nets = {
            str((it.get("params") or {}).get("net") or (it.get("nets") or [""])[0]).strip().upper()
            for it in raw_items
            if it.get("execution_mode") == "pcb_geometry_fix"
            and (it.get("params") or {}).get("op") == "widen_power_trunk"
        }
        seen_gpio_remaps = {
            (
                str(
                    (it.get("params") or {}).get("mcu")
                    or (it.get("params") or {}).get("mcu_designator")
                    or ((it.get("designators") or [""])[0])
                ).strip().upper(),
                str((it.get("params") or {}).get("from_pin") or "").strip(),
            )
            for it in raw_items
            if it.get("execution_mode") == "gpio_remap" and (it.get("params") or {}).get("from_pin")
        }
        for ms_it in mcu_swap_res.get("reshape_items") or []:
            dkey = _item_dedup_key(ms_it)
            if dkey in seen_dedup_keys:
                continue
            ms_mode = str(ms_it.get("execution_mode") or "")
            ms_params = ms_it.get("params") or {}
            ms_op = str(ms_params.get("op") or "")
            if ms_mode == "pcb_geometry_fix" and ms_op == "widen_power_trunk":
                w_net = str(ms_params.get("net") or (ms_it.get("nets") or [""])[0]).strip().upper()
                if w_net and w_net in seen_widen_nets:
                    continue
                if w_net:
                    seen_widen_nets.add(w_net)
            if ms_mode == "gpio_remap" and ms_params.get("from_pin"):
                g_mcu = str(
                    ms_params.get("mcu")
                    or ms_params.get("mcu_designator")
                    or ((ms_it.get("designators") or [""])[0])
                ).strip().upper()
                g_pin = str(ms_params.get("from_pin") or "").strip()
                if (g_mcu, g_pin) in seen_gpio_remaps:
                    continue
                seen_gpio_remaps.add((g_mcu, g_pin))
            seen_dedup_keys.add(dkey)
            raw_items.append(ms_it)

        ms_findings = list(mcu_swap_res.get("findings") or [])
        mcu_swap_summary = {
            "mcu_designator": mcu_swap_res.get("mcu_designator", ""),
            "current_mcu": mcu_swap_res.get("current_mcu", ""),
            "current_package": mcu_swap_res.get("current_package", ""),
            "target_mcu": mcu_swap_res.get("target_mcu", ""),
            "target_package": mcu_swap_res.get("target_package", ""),
            "package_compatible": bool(mcu_swap_res.get("package_compatible")),
            "physics_summary": dict(mcu_swap_res.get("physics_summary") or {}),
            "findings_count": len(ms_findings),
            "findings": ms_findings,
            "pin_migration_table": list(mcu_swap_res.get("pin_migration_table") or []),
            "board_pins_draft_h": str(mcu_swap_res.get("board_pins_draft_h") or ""),
            "target_mcu_datasheet": _serialize_datasheet_ref(target_mcu_datasheet),
            "current_mcu_datasheet": _serialize_datasheet_ref(current_mcu_datasheet),
        }

    # Sort deterministically by tier rank then title/designator
    raw_items.sort(key=lambda it: (_TIER_RANK.get(it["tier"], 9), it["domain"], it["title"]))

    items: list[ReshapeItem] = []
    for idx, raw in enumerate(raw_items, start=1):
        items.append(
            ReshapeItem(
                item_id=f"RSH-{idx:03d}",
                tier=raw["tier"],
                domain=raw["domain"],
                title=raw["title"],
                plain_summary=raw["plain_summary"],
                finding_codes=list(raw.get("finding_codes") or []),
                designators=list(raw.get("designators") or []),
                nets=list(raw.get("nets") or []),
                automatable=bool(raw.get("automatable", False)),
                selected_by_default=bool(raw.get("selected_by_default", False)),
                execution_mode=raw["execution_mode"],
                params=dict(raw.get("params") or {}),
                adjustable_fields=list(raw.get("adjustable_fields") or []),
                risk_note=str(raw.get("risk_note") or ""),
            )
        )

    tier_counts = {
        "P0_CRITICAL": sum(1 for it in items if it.tier == "P0_CRITICAL"),
        "P1_RECOMMENDED": sum(1 for it in items if it.tier == "P1_RECOMMENDED"),
        "P2_OPTIMIZE": sum(1 for it in items if it.tier == "P2_OPTIMIZE"),
        "MANUAL_REVIEW": sum(1 for it in items if it.tier == "MANUAL_REVIEW"),
    }

    hash_core: dict[str, Any] = {
        "project_path": str(actual_project_path),
        "source_fingerprint": src_fp,
        "source_pcb_uuid": source_pcb_uuid,
        "live_session_id": resolved_sid,
        "items": [it.to_dict() for it in items],
    }
    if want_mcu_swap and mcu_swap_summary is not None:
        hash_core["mcu_swap"] = {
            "mcu_designator": mcu_swap_summary.get("mcu_designator"),
            "current_mcu": mcu_swap_summary.get("current_mcu"),
            "target_mcu": mcu_swap_summary.get("target_mcu"),
            "package_compatible": mcu_swap_summary.get("package_compatible"),
            "target_mcu_datasheet": mcu_swap_summary.get("target_mcu_datasheet"),
            "current_mcu_datasheet": mcu_swap_summary.get("current_mcu_datasheet"),
        }
    plan_hash = _compute_plan_hash(hash_core)
    plan_id = f"plan_{plan_hash}"

    preflight_summary = {
        "total_findings": len(preflight_report.findings),
        "confirmed_critical_count": preflight_report.confirmed_critical_count,
        "needs_manual_check_count": preflight_report.needs_manual_check_count,
        "bringup_ready": preflight_report.bringup_ready,
        "cost_down_summary": cost_down_summary,
    }
    circuit_summary = {
        "board_overview": digest.get("board_overview", {}),
        "grounding_architecture": digest.get("grounding_architecture", {}).get("architecture"),
        "power_rail_count": len(digest.get("power_tree") or []),
        "rf_chain_count": len(digest.get("rf_chains") or []),
    }

    plan = ReshapePlan(
        plan_id=plan_id,
        plan_hash=plan_hash,
        source_fingerprint=src_fp,
        project_path=str(actual_project_path),
        project_name=preflight_report.project_name,
        source_mode=source_mode,
        live_session_id=resolved_sid,
        source_pcb_uuid=source_pcb_uuid,
        preflight_summary=preflight_summary,
        circuit_summary=circuit_summary,
        tier_counts=tier_counts,
        items=items,
        mcu_swap_summary=mcu_swap_summary,
        confirmation_required=True,
        confirmation_instructions=(
            "请工程师审阅上述分级方案并勾选/微调参数后，传入 confirmed=True（及可选 approved_item_ids / item_overrides）"
            "调用 execute_board_reshape 执行改版。未明确确认前不会改动任何文件或画布。"
        ),
    )

    plan_dict = plan.to_dict()
    if output_dir is not None:
        out_root = Path(output_dir)
        out_root.mkdir(parents=True, exist_ok=True)
        plan_json_path = out_root / "reshape_plan.json"
        plan_md_path = out_root / "reshape_plan.md"
        plan_json_path.write_text(json.dumps(plan_dict, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
        plan_md_path.write_text(_render_plan_markdown(plan), encoding="utf-8", newline="\n")
        plan_dict["plan_json_path"] = str(plan_json_path)
        plan_dict["plan_markdown_path"] = str(plan_md_path)
        # Optional rich HTML hook (implemented in Milestone M4)
        try:
            from rf_pilot.report.reshape_report import generate_reshape_plan_html_report  # type: ignore

            html_path = generate_reshape_plan_html_report(plan_dict, out_root / "report_reshape_plan.html")
            plan_dict["plan_html_path"] = str(html_path)
        except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
            logging.getLogger(__name__).warning("Failed generating reshape plan HTML report: %s", exc)
            plan_dict.setdefault("warnings", []).append(f"plan_html_report_failed: {type(exc).__name__}: {exc}")

    return plan_dict


def _apply_rf_or_diff_to_patcher(
    doc: PcbDocument,
    pcb_patcher: SafeEpcb2Patcher,
    params: dict[str, Any],
    live_pcb_ops: dict[str, list[Any]],
) -> tuple[str, dict[str, Any]]:
    """Apply collision-safe RF or differential pair optimizations directly onto `pcb_patcher`."""
    kind = str(params.get("kind") or "rf").lower()
    if kind == "diff_pair":
        pos_net = str(params.get("pos_net") or "USB_DP")
        neg_net = str(params.get("neg_net") or "USB_DM")
        target_z = float(params.get("target_zdiff_ohm") or 90.0)
        min_clr = float(params.get("min_clearance_mil") or 5.5)
        diag = analyze_diff_pair(doc, pos_net=pos_net, neg_net=neg_net, target_zdiff_ohm=target_z)
        target_w = diag.recommended_width_mil
        updated = 0
        for net_n in (pos_net, neg_net):
            for ln in doc.net_lines(net_n):
                if ln.locked:
                    continue
                f_obs = _build_foreign_obstacles(doc, {pos_net, neg_net}, ln.layer_id)
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                safe_w = target_w
                if not f_obs.is_empty:
                    max_w = 2.0 * (seg_ls.distance(f_obs) - min_clr)
                    if max_w < safe_w:
                        safe_w = max(ln.width, round(max(4.0, max_w), 2))
                if abs(ln.width - safe_w) > 0.2:
                    pcb_patcher.update_line(ln, width=round(safe_w, 4))
                    live_pcb_ops["line_width_updates"].append(
                        {
                            "id": ln.id,
                            "net": ln.net_name,
                            "layer": ln.layer_id,
                            "start_x": ln.start_x,
                            "start_y": ln.start_y,
                            "end_x": ln.end_x,
                            "end_y": ln.end_y,
                            "width_mil": round(safe_w, 4),
                        }
                    )
                    updated += 1
        return f"差分对 ({pos_net}/{neg_net}) 调宽 {updated} 段至目标 {target_z:g}Ω", {"updated_segments": updated}

    net_name = str(params.get("net_name") or "RF_ANT")
    freq_ghz = float(params.get("freq_ghz") or 2.45)
    target_z0 = float(params.get("target_z0_ohm") or 50.0)
    min_clr = float(params.get("min_clearance_mil") or 6.0)
    rep = analyze_rf_pcb(doc, net_name=net_name, freq_ghz=freq_ghz, target_z0_ohm=target_z0)
    target_w = round(rep.recommended_width_mil, 2)
    rf_lines = doc.net_lines(net_name)
    primary_layer = rf_lines[0].layer_id if rf_lines else 1
    foreign_top = _build_foreign_obstacles(doc, {net_name}, primary_layer)
    tuned = 0
    for ln in rf_lines:
        if ln.locked:
            continue
        seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        safe_w = target_w
        if not foreign_top.is_empty:
            max_w = 2.0 * (seg.distance(foreign_top) - min_clr)
            if max_w < safe_w:
                safe_w = max(ln.width, round(max(4.0, max_w), 2))
        if abs(safe_w - ln.width) > 0.2:
            pcb_patcher.update_line(ln, width=round(safe_w, 4))
            live_pcb_ops["line_width_updates"].append(
                {
                    "id": ln.id,
                    "net": ln.net_name,
                    "layer": ln.layer_id,
                    "start_x": ln.start_x,
                    "start_y": ln.start_y,
                    "end_x": ln.end_x,
                    "end_y": ln.end_y,
                    "width_mil": round(safe_w, 4),
                }
            )
            tuned += 1

    # Add antenna keepout if missing (skip for digital HS single-ended `rf_single` mode)
    ant_added = 0
    if str(params.get("mode") or "").strip().lower() != "rf_single" and not rep.has_antenna_keepout:
        ant_rect = detect_antenna_zone(doc)
        if ant_rect is not None:
            pcb_patcher.add_keepout_region(layer_id=primary_layer, rect_xywh=ant_rect, name="RF_ANT_KEEPOUT")
            ax, ay, aw, ah = ant_rect
            live_pcb_ops["create_keepout_regions"].append(
                {"name": "RF_ANT_KEEPOUT", "layers": [primary_layer], "coords": [[ax, ay], [ax + aw, ay], [ax + aw, ay + ah], [ax, ay + ah]]}
            )
            ant_added = 1

    # Add stitching vias if missing (check foreign obstacles across ALL copper layers for through-hole vias)
    stackup = resolve_stackup(doc, None)
    imp = solve_width_for_impedance_mil(target_z0, stackup, freq_ghz=freq_ghz)
    pitch = min(max_stitching_via_pitch_mil(freq_ghz, imp.er_eff, fraction=20.0) * 0.72, 85.0)
    board_poly = _board_bounds_polygon(doc)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    gnd_all_layer_obs = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in copper_layers]
    existing_gnd = [Point(v.center_x, v.center_y) for v in doc.net_vias("GND")]
    vias_added = 0
    for ln in rf_lines:
        ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if ls.length < 30.0:
            continue
        for k in range(max(1, int(ls.length / pitch)) + 1):
            d = min(18.0 + k * pitch, ls.length - 12.0)
            if d <= 0 or d >= ls.length:
                continue
            pt = ls.interpolate(d)
            dx = (ln.end_x - ln.start_x) / ls.length
            dy = (ln.end_y - ln.start_y) / ls.length
            nx, ny = -dy, dx
            offset = max(target_w, ln.width) / 2.0 + 8.0 + 11.811 + 2.0
            for side in (-1.0, 1.0):
                cx, cy = pt.x + side * offset * nx, pt.y + side * offset * ny
                cand = Point(cx, cy)
                if board_poly is not None and not board_poly.buffer(-15.0).contains(cand.buffer(12.0)):
                    continue
                if any((not obs.is_empty and cand.buffer(12.0).distance(obs) < min_clr) for obs in gnd_all_layer_obs):
                    continue
                if any(cand.distance(ep) < 35.0 for ep in existing_gnd):
                    continue
                pcb_patcher.add_stitching_via(cx, cy, net_name="GND")
                existing_gnd.append(cand)
                live_pcb_ops["create_vias"].append({"net": "GND", "x": round(cx, 2), "y": round(cy, 2), "suture": True})
                vias_added += 1

    return (
        f"射频网络 '{net_name}' 优化: 调宽 {tuned} 段 -> {target_w} mil, 缝合过孔 +{vias_added}, 天线禁区 +{ant_added}",
        {"tuned_segments": tuned, "vias_added": vias_added, "antenna_keepouts_added": ant_added},
    )


def execute_board_reshape(
    project_path: str | Path,
    output_dir: str | Path,
    plan_path: str | Path | None = None,
    plan_dict: dict[str, Any] | None = None,
    confirmed: bool = False,
    approved_item_ids: list[str] | None = None,
    rejected_item_ids: list[str] | None = None,
    item_overrides: dict[str, dict[str, Any]] | None = None,
    expected_plan_hash: str | None = None,
    allow_session_mismatch: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """Execute engineer-confirmed reshape items across SCH + PCB + BOM with strict safety gates."""
    # Load plan (read-only) so CONFIRMATION_REQUIRED can return pending_items & plan_hash
    if plan_dict is not None:
        plan = dict(plan_dict)
    elif plan_path is not None:
        plan = json.loads(Path(plan_path).read_text(encoding="utf-8"))
    else:
        plan = plan_board_reshape(project_path, live_session_id=live_session_id)

    items_list: list[dict[str, Any]] = [dict(it) for it in (plan.get("items") or [])]

    # 1. MANDATORY STRICT CONFIRMATION GATE (must be literal bool True!)
    if confirmed is not True:
        pending = [
            {
                "item_id": it.get("item_id"),
                "tier": it.get("tier"),
                "title": it.get("title"),
                "automatable": it.get("automatable"),
                "selected_by_default": it.get("selected_by_default"),
            }
            for it in items_list
        ]
        return {
            "status": "CONFIRMATION_REQUIRED",
            "executed": False,
            "message": (
                "未检测到工程师显式确认（confirmed 必须为布尔值 True）。"
                "系统已拦截本次执行，未对工程文件或嘉立创EDA画布做任何修改。"
            ),
            "plan_id": plan.get("plan_id"),
            "plan_hash": plan.get("plan_hash"),
            "pending_items": pending,
        }

    # 2. Plan hash guard
    actual_hash = str(plan.get("plan_hash") or "").strip()
    if expected_plan_hash is not None and str(expected_plan_hash).strip() != actual_hash:
        return {
            "status": "PLAN_HASH_MISMATCH",
            "executed": False,
            "message": f"方案校验哈希不一致（期望 {expected_plan_hash} != 方案 {actual_hash}），请重新生成或核对重塑方案。",
            "expected_plan_hash": expected_plan_hash,
            "actual_plan_hash": actual_hash,
        }

    # 3. Source fingerprint freshness guard
    proj_p = Path(project_path)
    expected_fp = str(plan.get("source_fingerprint") or "").strip()
    if plan.get("source_mode", "offline_project") == "offline_project" and expected_fp and proj_p.exists():
        current_fp = compute_source_fingerprint(proj_p)
        if current_fp and current_fp != expected_fp:
            return {
                "status": "STALE_SOURCE_MISMATCH",
                "executed": False,
                "message": (
                    f"源工程文件在生成方案后发生了变更（规划时指纹 {expected_fp} != 当前指纹 {current_fp}），"
                    f"请重新运行 plan_board_reshape 以防覆盖最新改动。"
                ),
                "expected_source_fingerprint": expected_fp,
                "current_source_fingerprint": current_fp,
            }

    # 4. Live session & tab mismatch guard
    target_sid = live_session_id or plan.get("live_session_id")
    if apply_to_live_easyeda and not allow_session_mismatch:
        plan_sid = plan.get("live_session_id")
        plan_pcb_uuid = str(plan.get("source_pcb_uuid") or "").strip()
        if not target_sid:
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": "开启 apply_to_live_easyeda=True 时必须指定明确的 live_session_id（或使用 allow_session_mismatch=True）。",
            }
        if plan_sid and str(target_sid) != str(plan_sid):
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": f"实机目标会话不匹配：方案绑定会话 '{plan_sid}'，但请求写入 '{target_sid}'，已拒绝跨窗口修改。",
                "plan_live_session_id": plan_sid,
                "requested_live_session_id": target_sid,
            }
        try:
            cli_chk = LcedaCli()
            alive = [s for s in cli_chk.list_sessions() if s.get("status") == "alive"]
            matched_sess = next((s for s in alive if str(s.get("sessionId")) == str(target_sid)), None)
            if matched_sess is None:
                return {
                    "status": "LIVE_SESSION_MISMATCH",
                    "executed": False,
                    "message": f"目标嘉立创EDA会话 '{target_sid}' 未处于运行状态。",
                    "requested_live_session_id": target_sid,
                }
            if plan_pcb_uuid:
                probe = cli_chk.invoke(
                    str(target_sid),
                    "const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) ? await eda.dmt_Pcb.getAllPcbsInfo() : []; "
                    "const cur = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo) ? await eda.dmt_SelectControl.getCurrentDocumentInfo() : null; "
                    "return { pcbs: (pcbs||[]).map(p=>p.uuid), curUuid: cur ? cur.uuid : '' };",
                    timeout=20,
                )
                pval = probe.get("value") or {}
                pcb_uuids = [str(u) for u in (pval.get("pcbs") or [])]
                if pcb_uuids and plan_pcb_uuid not in pcb_uuids:
                    return {
                        "status": "LIVE_SESSION_MISMATCH",
                        "executed": False,
                        "message": f"活跃会话 '{target_sid}' 打开的工程 PCB UUID ({pcb_uuids}) 与方案记录 ({plan_pcb_uuid}) 不一致，已阻止误改其他页签！",
                        "plan_pcb_uuid": plan_pcb_uuid,
                        "active_pcb_uuids": pcb_uuids,
                    }
        except Exception as exc:
            return {
                "status": "LIVE_SESSION_MISMATCH",
                "executed": False,
                "message": f"无法校验目标嘉立创EDA会话 '{target_sid}': {exc}",
            }

    # 5. Item selection & parameter override validation (before any mutation)
    items_by_id = {str(it.get("item_id")): it for it in items_list}
    rejected_set = {str(x).strip() for x in (rejected_item_ids or [])}
    skipped_items: list[dict[str, Any]] = []

    if approved_item_ids is not None:
        approved_order = [str(x).strip() for x in approved_item_ids]
        candidate_items: list[dict[str, Any]] = []
        for aid in approved_order:
            if aid not in items_by_id:
                skipped_items.append({"item_id": aid, "reason": "item_id_not_found"})
                continue
            if aid in rejected_set:
                skipped_items.append({"item_id": aid, "reason": "explicitly_rejected"})
                continue
            candidate_items.append(dict(items_by_id[aid]))
    else:
        candidate_items = []
        for it in items_list:
            iid = str(it.get("item_id"))
            if iid in rejected_set:
                skipped_items.append({"item_id": iid, "reason": "explicitly_rejected"})
                continue
            if it.get("selected_by_default"):
                candidate_items.append(dict(it))

    selected_items: list[dict[str, Any]] = []
    for it in candidate_items:
        if not it.get("automatable") or it.get("execution_mode") == "manual_only":
            skipped_items.append(
                {
                    "item_id": it.get("item_id"),
                    "title": it.get("title"),
                    "reason": "manual_only_not_automatable",
                }
            )
            continue
        selected_items.append(it)

    # Validate item_overrides strictly against each item's adjustable_fields
    if item_overrides:
        selected_by_id = {str(it["item_id"]): it for it in selected_items}
        for ov_id, ov_vals in item_overrides.items():
            if ov_id not in items_by_id:
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"参数覆盖目标条目 '{ov_id}' 不存在。",
                    "item_id": ov_id,
                }
            target_it = selected_by_id.get(ov_id) or items_by_id[ov_id]
            allowed = set(target_it.get("adjustable_fields") or [])
            if not isinstance(ov_vals, dict):
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"条目 '{ov_id}' 的覆盖参数必须为字典。",
                    "item_id": ov_id,
                }
            bad_keys = [k for k in ov_vals.keys() if k not in allowed]
            if bad_keys:
                return {
                    "status": "INVALID_ITEM_OVERRIDE",
                    "executed": False,
                    "message": f"条目 '{ov_id}' 不允许覆盖参数 {bad_keys}（仅允许：{sorted(allowed)}）。",
                    "item_id": ov_id,
                    "invalid_keys": bad_keys,
                    "allowed_fields": sorted(allowed),
                }
            orig_params = dict(target_it.get("params") or {})
            new_params = dict(orig_params)
            new_params.update(ov_vals)
            # If engineer overrode lcsc_id on bom_3way_sync, refresh catalog specs when not explicitly overridden
            if "lcsc_id" in ov_vals and target_it.get("execution_mode") == "bom_3way_sync":
                cid_over = str(ov_vals["lcsc_id"]).strip().upper()
                srch = search_lcsc_components(keyword=cid_over, limit=3)
                hit = next((c for c in (srch.get("candidates") or []) if str(c.get("lcsc_id", "")).upper() == cid_over), None)
                if hit:
                    for k_src, k_dst in (
                        ("mpn", "mpn"),
                        ("manufacturer", "manufacturer"),
                        ("value", "value"),
                        ("voltage_rating", "voltage_rating"),
                        ("jlcpcb_part_class", "jlcpcb_part_class"),
                    ):
                        if k_dst not in ov_vals and hit.get(k_src):
                            new_params[k_dst] = hit[k_src]
            changed_keys = {k for k in ov_vals.keys() if new_params.get(k) != orig_params.get(k)}
            target_it["_changed_override_fields"] = sorted(
                set(target_it.get("_changed_override_fields") or []) | changed_keys
            )
            target_it["params"] = new_params

    # 6. Execute offline deterministic patching pipeline
    epcb2_src = find_epcb2_files(proj_p)[0]
    doc = parse_epcb2(epcb2_src)
    sch_doc = _try_parse_sch(proj_p)
    before_rep = run_preflight_audit(doc)

    pcb_patcher = SafeEpcb2Patcher(doc)
    sch_patcher = SafeEschPatcher(sch_doc) if sch_doc is not None else None

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    des_to_comp = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}
    sch_replacements_by_des: dict[str, dict[str, str]] = {}

    live_sch_ops: dict[str, list[Any]] = {
        "update_component_attrs": [],
        "add_components": [],
        "add_wires": [],
        "remap_component_pins": [],
    }
    live_pcb_ops: dict[str, list[Any]] = {
        "line_width_updates": [],
        "delete_line_ids": [],
        "delete_line_specs": [],
        "create_lines": [],
        "create_vias": [],
        "create_keepout_regions": [],
    }
    live_pour_sync_ops: dict[str, Any] = {
        "pour_updates": [],
        "create_pours": [],
        "pad_net_updates": [],
        "import_changes_from_sch": False,
    }

    executed_items: list[dict[str, Any]] = []
    eco_actions: list[dict[str, Any]] = []
    eco_warnings: list[str] = []
    bom_recs: list[dict[str, Any]] = []
    stackup_written: str | None = None

    # Sort execution order: bom_3way_sync -> gpio_remap -> sch_primitive_patch -> pcb_geometry_fix -> pcb_pour_reshape -> rf_or_diff_fix
    exec_order = {
        "bom_3way_sync": 0,
        "gpio_remap": 1,
        "sch_primitive_patch": 2,
        "pcb_geometry_fix": 3,
        "pcb_pour_reshape": 4,
        "rf_or_diff_fix": 5,
    }
    selected_sorted = sorted(selected_items, key=lambda it: exec_order.get(str(it.get("execution_mode")), 9))

    for it in selected_sorted:
        mode = str(it.get("execution_mode"))
        params = dict(it.get("params") or {})
        iid = str(it.get("item_id"))

        if mode == "bom_3way_sync":
            des = str(params.get("designator") or "").strip()
            if not des:
                skipped_items.append({"item_id": iid, "reason": "missing_designator"})
                continue
            comp = des_to_comp.get(des.upper())
            new_val = str(params.get("value") or "").strip()
            new_lcsc = str(params.get("lcsc_id") or "").strip()
            cur_val = str((comp.attrs.get("Value") if comp is not None else "") or "").strip()
            cur_lcsc = str(
                (comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or comp.attrs.get("LCSC") or "")
                if comp is not None
                else ""
            ).strip()
            if new_val and cur_val and new_val.upper() != cur_val.upper() and not new_lcsc and cur_lcsc:
                skipped_items.append({"item_id": iid, "reason": "value_change_requires_matching_lcsc_id"})
                eco_warnings.append(
                    f"[{iid}] 拒绝无匹配 LCSC 料号直接改写 {des} Value ({cur_val} → {new_val})，防止保留旧料号 {cur_lcsc} 导致 SMT 错贴。"
                )
                continue
            attr_updates: dict[str, str] = {}
            if new_val:
                attr_updates["Value"] = new_val
            if params.get("voltage_rating"):
                attr_updates["Voltage Rating"] = str(params["voltage_rating"])
            if new_lcsc:
                attr_updates["Supplier Part"] = new_lcsc
                attr_updates["Supplier"] = "LCSC"
            if params.get("mpn"):
                attr_updates["Manufacturer Part"] = str(params["mpn"])
            if params.get("manufacturer"):
                attr_updates["Manufacturer"] = str(params["manufacturer"])
            if params.get("jlcpcb_part_class"):
                attr_updates["JLCPCB Part Class"] = str(params["jlcpcb_part_class"])

            if comp is not None and attr_updates:
                pcb_patcher.update_component_attrs(comp, attr_updates)
                for ak, av in attr_updates.items():
                    comp.attrs[ak] = av

            if sch_patcher is not None and sch_patcher.doc.get_component(des) is not None:
                sch_patcher.update_component_attrs(des, attr_updates)
            elif attr_updates:
                sch_replacements_by_des[des] = attr_updates

            live_sch_ops["update_component_attrs"].append(
                {
                    "designator": des,
                    "value": params.get("value", ""),
                    "voltage_rating": params.get("voltage_rating", ""),
                    "lcsc_id": params.get("lcsc_id", ""),
                    "mpn": params.get("mpn", ""),
                    "manufacturer": params.get("manufacturer", ""),
                    "jlcpcb_part_class": params.get("jlcpcb_part_class", ""),
                }
            )
            if params.get("lcsc_id"):
                bom_recs.append(
                    {
                        "finding_code": (it.get("finding_codes") or ["THREE_WAY_BOM_SYNC"])[0],
                        "designator": des,
                        "net_name": (it.get("nets") or [""])[0],
                        "reason": str(params.get("reason") or it.get("title")),
                        "candidates": [
                            {
                                "lcsc_id": params.get("lcsc_id", ""),
                                "mpn": params.get("mpn", "-"),
                                "package": params.get("package", ""),
                                "value": params.get("value", ""),
                                "voltage_rating": params.get("voltage_rating", ""),
                                "is_basic_part": "BASIC" in str(params.get("jlcpcb_part_class", "")).upper(),
                            }
                        ],
                    }
                )
            eco_actions.append(
                {
                    "action": "BOM_3WAY_SYNC",
                    "detail": f"[{iid}] 器件 {des} 三端同步更新: {', '.join(f'{k}={v}' for k, v in attr_updates.items() if k != 'Supplier')}",
                }
            )
            executed_items.append({"item_id": iid, "execution_mode": mode, "designator": des, "status": "applied"})

        elif mode == "sch_primitive_patch":
            op = str(params.get("op") or "add_passive_component")
            if op == "add_passive_component":
                prefix = str(params.get("prefix") or "C").strip() or "C"
                net_a_val = str(params.get("net_a") or "3V3")
                net_b_val = str(params.get("net_b") or "GND")
                pkg_val = str(params.get("package") or "0402")
                layer_id_val = int(params["layer_id"]) if params.get("layer_id") is not None else 1
                anchor_des = str(params.get("anchor_designator") or "").strip()

                # VCAP pin net binding prerequisite (PCB + SCH) BEFORE auto-connection placement
                if anchor_des:
                    m_vcap = re.match(rf"^{re.escape(anchor_des)}_VCAP_(.+)$", net_a_val.strip(), re.IGNORECASE)
                    if m_vcap:
                        vpin = m_vcap.group(1).strip()
                        mcu_comp = des_to_comp.get(anchor_des.upper())
                        if vpin and mcu_comp is not None:
                            cur_pcb_net = (doc.component_pin_nets.get(mcu_comp.id, {}).get(vpin) or "").strip()
                            if not cur_pcb_net:
                                from ..eprj3.parser import pad_belongs_to_comp_id

                                for p_obj in doc.pads.values():
                                    if pad_belongs_to_comp_id(p_obj.id, mcu_comp.id) and str(p_obj.num).strip() == vpin:
                                        cur_pcb_net = (p_obj.net_name or "").strip()
                                        break
                            if cur_pcb_net == "":
                                pcb_patcher.update_pad_net(mcu_comp.id, vpin, pad_eid="", new_net=net_a_val)
                                live_pour_sync_ops["pad_net_updates"].append(
                                    {"designator": anchor_des, "pad_number": vpin, "net": net_a_val}
                                )
                            if sch_patcher is not None and sch_patcher.doc.get_component_pin_info(anchor_des, vpin)[0] is not None:
                                sch_patcher.remap_pin_net(anchor_des, vpin, "", net_a_val)
                                live_sch_ops["remap_component_pins"].append(
                                    {
                                        "designator": anchor_des,
                                        "from_pin": "",
                                        "pin_number": vpin,
                                        "signal_net": net_a_val,
                                        "new_net": net_a_val,
                                    }
                                )

                changed_ov = set(it.get("_changed_override_fields") or [])
                # Schematic coordinates (preserve explicit 0.0 via `is not None`)
                sch_x_raw = params.get("sch_x")
                sch_y_raw = params.get("sch_y")
                if sch_x_raw is None or sch_y_raw is None:
                    picked_sx, picked_sy = (
                        _pick_free_sch_spot(sch_patcher.doc, anchor_des=anchor_des)
                        if sch_patcher is not None
                        else (260.0, -220.0)
                    )
                    sch_x = float(sch_x_raw) if sch_x_raw is not None else float(picked_sx)
                    sch_y = float(sch_y_raw) if sch_y_raw is not None else float(picked_sy)
                else:
                    sch_x = float(sch_x_raw)
                    sch_y = float(sch_y_raw)

                if sch_patcher is not None and not (changed_ov & {"sch_x", "sch_y"}):
                    target_sch_pg = sch_patcher._target_page(None)
                    if _sch_spot_collides_with_pins_or_wires(
                        sch_patcher.doc, sch_x, sch_y, page_uuid=target_sch_pg
                    ):
                        found_safe: tuple[float, float] | None = None
                        for dy in (0.0, -60.0, 60.0, -120.0, 120.0, -180.0, 180.0):
                            for dx in (0.0, 60.0, 120.0, 180.0, -60.0, -120.0):
                                cand_x = round(sch_x + dx, 2)
                                cand_y = round(sch_y + dy, 2)
                                if not _sch_spot_collides_with_pins_or_wires(
                                    sch_patcher.doc, cand_x, cand_y, page_uuid=target_sch_pg
                                ):
                                    found_safe = (cand_x, cand_y)
                                    break
                            if found_safe is not None:
                                break
                        if found_safe is None:
                            max_x = max(
                                [c.x for c in sch_patcher.doc.components.values() if not c.is_drawing_frame]
                                + [
                                    max(s.start_x, s.end_x)
                                    for wg in sch_patcher.doc.wires.values()
                                    for s in wg.segments
                                ],
                                default=sch_x,
                            )
                            found_safe = (round(max_x + 120.0, 2), round(sch_y, 2))
                        sch_x, sch_y = found_safe

                # Dynamic auto-connection calculation when missing or overridden
                ov_triggers_recalc = bool(
                    changed_ov & {"package", "net_a", "net_b", "anchor_designator", "preferred_xy"}
                )
                missing_auto_fields = (
                    params.get("auto_lines") is None
                    or params.get("auto_vias") is None
                    or params.get("pcb_x") is None
                    or params.get("pcb_y") is None
                )
                auto_conn: dict[str, Any] | None = None
                if missing_auto_fields or ov_triggers_recalc:
                    if (changed_ov & {"package", "net_a", "net_b", "anchor_designator"}) and (
                        "preferred_xy" not in changed_ov
                    ):
                        pref_xy = None
                    elif params.get("preferred_xy") is not None:
                        pxy = params["preferred_xy"]
                        pref_xy = (float(pxy[0]), float(pxy[1]))
                    elif params.get("pcb_x") is not None and params.get("pcb_y") is not None:
                        pref_xy = (float(params["pcb_x"]), float(params["pcb_y"]))
                    else:
                        pref_xy = None

                    auto_conn = plan_added_passive_auto_connections(
                        doc,
                        anchor_designator=anchor_des,
                        package=pkg_val,
                        layer_id=layer_id_val,
                        net_a=net_a_val,
                        net_b=net_b_val,
                        preferred_xy=pref_xy,
                        min_clearance_mil=float(params["min_clearance_mil"])
                        if params.get("min_clearance_mil") is not None
                        else 6.5,
                        trace_width_mil=float(params["trace_width_mil"])
                        if params.get("trace_width_mil") is not None
                        else 12.0,
                    )
                    pcb_x = float(auto_conn["pcb_x"])
                    pcb_y = float(auto_conn["pcb_y"])
                    angle = float(auto_conn["angle"])
                    layer_id_val = int(auto_conn["layer_id"])
                    pad1_xy = list(auto_conn["pad1_xy"]) if auto_conn.get("pad1_xy") is not None else None
                    pad2_xy = list(auto_conn["pad2_xy"]) if auto_conn.get("pad2_xy") is not None else None
                    auto_lines = list(auto_conn.get("auto_lines") or [])
                    auto_vias = list(auto_conn.get("auto_vias") or [])
                    fully_connected = bool(auto_conn.get("fully_connected", True))
                    fallback_note = str(auto_conn.get("fallback_ratline_note") or "")
                else:
                    pcb_x = float(params["pcb_x"])
                    pcb_y = float(params["pcb_y"])
                    angle = float(params["angle"]) if params.get("angle") is not None else 0.0
                    pad1_xy = list(params["pad1_xy"]) if params.get("pad1_xy") is not None else None
                    pad2_xy = list(params["pad2_xy"]) if params.get("pad2_xy") is not None else None
                    auto_lines = list(params.get("auto_lines") or [])
                    auto_vias = list(params.get("auto_vias") or [])
                    fully_connected = bool(params.get("fully_connected", True))
                    fallback_note = str(params.get("fallback_ratline_note") or "")

                pcb_des_set = {c.designator for c in doc.components.values() if c.designator}
                if sch_patcher is not None:
                    new_des = sch_patcher.next_designator(prefix, pcb_des_set)
                    sch_res = sch_patcher.add_passive_component(
                        designator=new_des,
                        value=str(params.get("value") or "100nF"),
                        package=pkg_val,
                        lcsc_id=str(params.get("lcsc_id") or ""),
                        mpn=str(params.get("mpn") or ""),
                        x=sch_x,
                        y=sch_y,
                        net_a=net_a_val,
                        net_b=net_b_val,
                        role=str(params.get("role") or "capacitor"),
                        voltage_rating=str(params.get("voltage_rating") or ""),
                        manufacturer=str(params.get("manufacturer") or ""),
                    )
                    uid_val = sch_res["unique_id"]
                    dev_uuid = sch_res["device_uuid"]
                else:
                    # PCB-only fallback designator allocation
                    max_n = 0
                    for d in pcb_des_set:
                        if d.upper().startswith(prefix.upper()) and d[len(prefix):].isdigit():
                            max_n = max(max_n, int(d[len(prefix):]))
                    new_des = f"{prefix.upper()}{max_n + 1}"
                    uid_val = ""
                    dev_uuid = None

                pcb_res = pcb_patcher.add_passive_component_pcb(
                    designator=new_des,
                    value=str(params.get("value") or "100nF"),
                    package=pkg_val,
                    lcsc_id=str(params.get("lcsc_id") or ""),
                    mpn=str(params.get("mpn") or ""),
                    x=pcb_x,
                    y=pcb_y,
                    net_a=net_a_val,
                    net_b=net_b_val,
                    voltage_rating=str(params.get("voltage_rating") or ""),
                    unique_id=uid_val,
                    device_uuid=dev_uuid,
                    angle=angle,
                    layer_id=layer_id_val,
                    manufacturer=str(params.get("manufacturer") or ""),
                )
                des_to_comp[new_des.upper()] = doc.components[pcb_res["component_id"]]

                added_line_ids: list[str] = []
                for ln in auto_lines:
                    ln_net = str(ln["net"])
                    ln_layer = int(ln["layer"])
                    sx = float(ln["start_x"])
                    sy = float(ln["start_y"])
                    ex = float(ln["end_x"])
                    ey = float(ln["end_y"])
                    w_mil = float(ln["width_mil"])
                    lid = pcb_patcher.add_line(
                        net_name=ln_net,
                        layer_id=ln_layer,
                        start_x=sx,
                        start_y=sy,
                        end_x=ex,
                        end_y=ey,
                        width=w_mil,
                    )
                    added_line_ids.append(lid)
                    live_pcb_ops["create_lines"].append(
                        {
                            "net": ln_net,
                            "layer": ln_layer,
                            "start_x": sx,
                            "start_y": sy,
                            "end_x": ex,
                            "end_y": ey,
                            "width_mil": w_mil,
                        }
                    )

                added_via_ids: list[str] = []
                for v in auto_vias:
                    v_net = str(v["net"])
                    vx = float(v["x"])
                    vy = float(v["y"])
                    hole_mil = float(v.get("hole_mil", 11.811))
                    dia_mil = float(v.get("diameter_mil", 23.622))
                    is_suture = bool(v.get("suture", False))
                    vid = pcb_patcher.add_via(
                        center_x=vx,
                        center_y=vy,
                        net_name=v_net,
                        hole_diameter=hole_mil,
                        via_diameter=dia_mil,
                        via_type="SUTURE" if is_suture else "NORMAL",
                    )
                    added_via_ids.append(vid)
                    live_pcb_ops["create_vias"].append(
                        {
                            "net": v_net,
                            "x": vx,
                            "y": vy,
                            "hole_mil": hole_mil,
                            "diameter_mil": dia_mil,
                            "suture": is_suture,
                        }
                    )

                if (not fully_connected) and fallback_note.strip():
                    eco_warnings.append(fallback_note.strip())

                live_add_entry: dict[str, Any] = {
                    "designator": new_des,
                    "value": str(params.get("value") or "100nF"),
                    "voltage_rating": str(params.get("voltage_rating") or ""),
                    "lcsc_id": str(params.get("lcsc_id") or ""),
                    "mpn": str(params.get("mpn") or ""),
                    "manufacturer": str(params.get("manufacturer") or ""),
                    "x": sch_x,
                    "y": sch_y,
                    "pcb_x": pcb_x,
                    "pcb_y": pcb_y,
                    "angle": float(angle),
                    "layer_id": int(layer_id_val),
                    "connect_pins": [
                        {"pin": "1", "net": net_a_val},
                        {"pin": "2", "net": net_b_val},
                    ],
                }
                if pad1_xy is not None:
                    live_add_entry["pad1_xy"] = pad1_xy
                if pad2_xy is not None:
                    live_add_entry["pad2_xy"] = pad2_xy
                live_sch_ops["add_components"].append(live_add_entry)

                eco_actions.append(
                    {
                        "action": "ADD_SYNCHRONIZED_PASSIVE",
                        "detail": (
                            f"[{iid}] 三端同步新增器件 {new_des} ({pkg_val} {params.get('value')} "
                            f"{params.get('voltage_rating', '')}, LCSC={params.get('lcsc_id')}), 连接 {net_a_val}↔{net_b_val}, "
                            f"PCB 放置于 ({pcb_res['x']:.1f}, {pcb_res['y']:.1f}) mil (angle={angle:g}°, L{layer_id_val}), "
                            f"自动连线 {len(added_line_ids)} 段 / 过孔 {len(added_via_ids)} 颗"
                        ),
                    }
                )
                executed_items.append(
                    {
                        "item_id": iid,
                        "execution_mode": mode,
                        "designator": new_des,
                        "unique_id": pcb_res["unique_id"],
                        "pcb_xy": [pcb_res["x"], pcb_res["y"]],
                        "angle": float(angle),
                        "layer_id": int(layer_id_val),
                        "auto_lines_count": len(added_line_ids),
                        "auto_vias_count": len(added_via_ids),
                        "fully_connected": fully_connected,
                        "status": "applied",
                    }
                )

        elif mode == "gpio_remap":
            norm_params = dict(params)
            if not norm_params.get("mcu") and norm_params.get("mcu_designator"):
                norm_params["mcu"] = norm_params["mcu_designator"]
            pre_lines_snap = {
                lid: {
                    "id": ln.id,
                    "net": ln.net_name,
                    "layer": ln.layer_id,
                    "start_x": ln.start_x,
                    "start_y": ln.start_y,
                    "end_x": ln.end_x,
                    "end_y": ln.end_y,
                }
                for lid, ln in doc.lines.items()
            }
            g_res = apply_gpio_remap_item(doc, sch_doc, pcb_patcher, sch_patcher, norm_params)
            if g_res.get("ratline_warning"):
                eco_warnings.append(g_res["ratline_warning"])
            live_sch_ops["remap_component_pins"].append(
                {
                    "designator": g_res["mcu"],
                    "from_pin": g_res["from_pin"],
                    "to_pin": g_res["to_pin"],
                    "signal_net": g_res["signal_net"],
                    "new_net": g_res["signal_net"],
                }
            )
            if g_res["deleted_line_ids"]:
                live_pcb_ops["delete_line_ids"].extend(g_res["deleted_line_ids"])
                for dlid in g_res["deleted_line_ids"]:
                    if dlid in pre_lines_snap:
                        live_pcb_ops["delete_line_specs"].append(pre_lines_snap[dlid])
            for lid in g_res["created_line_ids"]:
                ln_obj = doc.lines.get(lid)
                if ln_obj is not None:
                    live_pcb_ops["create_lines"].append(
                        {
                            "net": ln_obj.net_name,
                            "layer": ln_obj.layer_id,
                            "start_x": ln_obj.start_x,
                            "start_y": ln_obj.start_y,
                            "end_x": ln_obj.end_x,
                            "end_y": ln_obj.end_y,
                            "width_mil": ln_obj.width,
                        }
                    )
            for vid in g_res.get("created_via_ids") or []:
                v_obj = doc.vias.get(vid)
                if v_obj is not None:
                    live_pcb_ops["create_vias"].append(
                        {
                            "net": v_obj.net_name,
                            "x": v_obj.center_x,
                            "y": v_obj.center_y,
                            "hole_mil": v_obj.hole_diameter,
                            "diameter_mil": v_obj.via_diameter,
                            "via_type": v_obj.via_type,
                        }
                    )
            if g_res["from_pin"]:
                live_pour_sync_ops["pad_net_updates"].append(
                    {"designator": g_res["mcu"], "pad_number": g_res["from_pin"], "net": ""}
                )
            live_pour_sync_ops["pad_net_updates"].append(
                {"designator": g_res["mcu"], "pad_number": g_res["to_pin"], "net": g_res["signal_net"]}
            )
            eco_actions.append(
                {
                    "action": "GPIO_AUTO_REMAP",
                    "detail": (
                        f"[{iid}] 主控 {g_res['mcu']} 引脚重映射: "
                        f"{'#' + g_res['from_pin'] + ' -> ' if g_res['from_pin'] else ''}#{g_res['to_pin']} "
                        f"[{g_res['signal_net']}]（删除旧线 {len(g_res['deleted_line_ids'])} 段，新建安全走线 {len(g_res['created_line_ids'])} 段）"
                    ),
                }
            )
            executed_items.append({"item_id": iid, "execution_mode": mode, **g_res, "status": "applied"})

        elif mode == "pcb_geometry_fix":
            op = str(params.get("op") or "")
            if op == "add_module_antenna_keepout":
                coords = [(float(p[0]), float(p[1])) for p in (params.get("coords") or [])]
                layers = [int(l) for l in (params.get("layers") or [])]
                des = str(params.get("designator") or "U1")
                for lid in layers:
                    pcb_patcher.add_keepout_polygon(
                        layer_id=lid,
                        coords=coords,
                        name=f"ANT_KEEPOUT_{des}_L{lid}",
                        prohibit_types=["TRACK", "COPPER", "PLANE"],
                    )
                live_pcb_ops["create_keepout_regions"].append(
                    {"name": f"ANT_KEEPOUT_{des}", "layers": layers, "coords": [[x, y] for x, y in coords]}
                )
                eco_actions.append({"action": "ADD_MODULE_ANTENNA_KEEPOUT", "detail": f"[{iid}] 为 {des} 添加铜层 {layers} 天线净空 PROHIBIT 区"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "layers": layers, "status": "applied"})

            elif op == "widen_power_trunk":
                rail = str(params.get("net") or "")
                req_w = float(params.get("target_width_mil") or 20.0)
                min_clr = float(params.get("min_clearance_mil") or 6.5)
                obs_cache: dict[int, Any] = {}
                widened = 0
                for ln in list(doc.lines.values()):
                    if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= req_w - 0.2:
                        continue
                    seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                    if seg_ls.length < 18.0:
                        continue
                    if ln.layer_id not in obs_cache:
                        obs_cache[ln.layer_id] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                    f_obs = obs_cache[ln.layer_id]
                    d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
                    cand_w = round(min(req_w, 2.0 * (d_obs - min_clr)), 2)
                    if cand_w >= ln.width + 1.5 and cand_w >= 14.0:
                        pcb_patcher.update_line(ln, width=cand_w)
                        ln.width = cand_w
                        live_pcb_ops["line_width_updates"].append(
                            {
                                "id": ln.id,
                                "net": ln.net_name,
                                "layer": ln.layer_id,
                                "start_x": ln.start_x,
                                "start_y": ln.start_y,
                                "end_x": ln.end_x,
                                "end_y": ln.end_y,
                                "width_mil": cand_w,
                            }
                        )
                        widened += 1
                eco_actions.append({"action": "WIDEN_POWER_TRUNK", "detail": f"[{iid}] 电源干路 '{rail}' 安全加粗 {widened} 段细导线至 ≤{req_w:g} mil"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "widened_segments": widened, "status": "applied"})

            elif op == "add_parallel_power_vias":
                rail = str(params.get("net") or "")
                hole_mil = float(params.get("hole_diameter_mil") or 11.811)
                dia_mil = float(params.get("via_diameter_mil") or 23.622)
                want_cnt = int(params.get("via_count") or 2)
                coords = [(float(p[0]), float(p[1])) for p in (params.get("via_coords") or [])][:want_cnt]
                for cx, cy in coords:
                    pcb_patcher.add_via(cx, cy, net_name=rail, hole_diameter=hole_mil, via_diameter=dia_mil, via_type="NORMAL")
                    live_pcb_ops["create_vias"].append(
                        {"net": rail, "x": cx, "y": cy, "hole_mil": hole_mil, "diameter_mil": dia_mil, "suture": False}
                    )
                eco_actions.append({"action": "ADD_PARALLEL_POWER_VIAS", "detail": f"[{iid}] 在 '{rail}' 并联补打 {len(coords)} 颗 NORMAL 电源过孔"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "vias_added": len(coords), "status": "applied"})

            elif op == "add_hs_return_vias":
                min_clr = float(params.get("min_clearance_mil") or 6.5)
                hs_issues = [x for x in audit_high_speed_return_paths(doc) if x.code == "HS_VIA_MISSING_RETURN_VIA"]
                copper_layers = doc.copper_layer_ids() or [1, 2]
                placed_pts = [(v.center_x, v.center_y) for v in doc.vias.values()]
                board_poly = _board_bounds_polygon(doc)
                added = 0
                for issue in hs_issues:
                    if issue.location_mil is None:
                        continue
                    vx, vy = issue.location_mil
                    ref_net = str(issue.metrics.get("ref_net") or "GND")
                    obs_l = [_build_foreign_obstacles(doc, {ref_net}, lid) for lid in copper_layers]
                    best_pt = None
                    for rad_dist in (42.0, 54.0, 66.0, 78.0):
                        for deg in range(0, 360, 30):
                            cx = round(vx + rad_dist * math.cos(math.radians(deg)), 2)
                            cy = round(vy + rad_dist * math.sin(math.radians(deg)), 2)
                            disc = Point(cx, cy).buffer(11.811 + min_clr)
                            if board_poly is not None and not board_poly.buffer(-15.0).contains(Point(cx, cy)):
                                continue
                            if any(math.hypot(cx - px, cy - py) < 23.622 + min_clr for px, py in placed_pts):
                                continue
                            if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_l):
                                continue
                            best_pt = (cx, cy)
                            break
                        if best_pt:
                            break
                    if best_pt:
                        pcb_patcher.add_stitching_via(best_pt[0], best_pt[1], net_name=ref_net)
                        placed_pts.append(best_pt)
                        live_pcb_ops["create_vias"].append({"net": ref_net, "x": best_pt[0], "y": best_pt[1], "suture": True})
                        added += 1
                eco_actions.append({"action": "ADD_HS_RETURN_VIAS", "detail": f"[{iid}] 补打 {added} 颗高速回流地过孔"})
                executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "vias_added": added, "status": "applied"})

            elif op == "write_stackup_layer_phys":
                stackup_name = str(params.get("stackup_name") or "").strip()
                if stackup_name in JLCPCB_STACKUPS:
                    st = JLCPCB_STACKUPS[stackup_name]
                    written_ids = pcb_patcher.write_stackup_layer_phys(
                        prepreg_h_mil=st.prepreg_h_mm / MIL_TO_MM,
                        er=st.er,
                        loss_tangent=st.loss_tangent,
                        material_label=stackup_name,
                        outer_cu_mil=st.outer_copper_mm / MIL_TO_MM,
                        inner_cu_mil=st.inner_copper_mm / MIL_TO_MM,
                        total_board_mil=st.board_thickness_mm / MIL_TO_MM,
                    )
                    stackup_written = stackup_name
                    eco_actions.append(
                        {
                            "action": "WRITE_STACKUP_LAYER_PHYS",
                            "detail": (
                                f"[{iid}] 写入物理叠层 {stackup_name} "
                                f"(H={st.prepreg_h_mm}mm, Er={st.er}, tanδ={st.loss_tangent}, {len(written_ids)} 条 LAYER_PHYS)"
                            ),
                        }
                    )
                    executed_items.append(
                        {
                            "item_id": iid,
                            "execution_mode": mode,
                            "op": op,
                            "stackup_name": stackup_name,
                            "written_layer_phys_count": len(written_ids),
                            "status": "applied",
                        }
                    )
                else:
                    eco_warnings.append(f"[{iid}] 未知叠层预设 '{stackup_name}'，已跳过 LAYER_PHYS 写入。")
                    skipped_items.append(
                        {"item_id": iid, "title": it.get("title"), "reason": f"unknown_stackup:{stackup_name}"}
                    )

        elif mode == "pcb_pour_reshape":
            op = str(params.get("op") or "reshape_pour")
            net = str(params.get("net") or "3V3")
            lid = int(params.get("layer_id") or 2)
            coords = [(float(p[0]), float(p[1])) for p in (params.get("coords") or [])]
            base_exp = float(params.get("base_expand_mil") or 0.0)
            exp = float(params.get("expand_mil") if params.get("expand_mil") is not None else base_exp)
            base_coords_raw = params.get("base_coords")
            has_base = isinstance(base_coords_raw, list) and len(base_coords_raw) >= 3
            if abs(exp - base_exp) > 1e-6:
                src_pts = [(float(p[0]), float(p[1])) for p in base_coords_raw] if has_base else coords
                expand_amt = exp if has_base else (exp - base_exp)
                if src_pts:
                    if abs(expand_amt) > 1e-6:
                        xs = [p[0] for p in src_pts]
                        ys = [p[1] for p in src_pts]
                        coords = [
                            (min(xs) - expand_amt, min(ys) - expand_amt),
                            (max(xs) + expand_amt, min(ys) - expand_amt),
                            (max(xs) + expand_amt, max(ys) + expand_amt),
                            (min(xs) - expand_amt, max(ys) + expand_amt),
                        ]
                    elif has_base:
                        coords = src_pts
            if op == "reshape_pour" and params.get("pour_id") in doc.pours:
                pour_obj = doc.pours[str(params["pour_id"])]
                pcb_patcher.reshape_pour(pour_obj, coords, net_name=net)
                live_pour_sync_ops["pour_updates"].append(
                    {"id": pour_obj.id, "net": net, "layer": lid, "coords_mil": [[x, y] for x, y in coords]}
                )
                eco_actions.append({"action": "RESHAPE_POWER_POUR", "detail": f"[{iid}] 重塑电源铺铜 '{net}' (L{lid}, pour_id={pour_obj.id}) 并清除旧 POURED 缓存"})
            else:
                new_pid = pcb_patcher.add_pour(net, lid, coords, name=f"PWR_{net}_L{lid}")
                live_pour_sync_ops["create_pours"].append(
                    {"net": net, "layer": lid, "coords_mil": [[x, y] for x, y in coords], "pour_name": f"PWR_{net}_L{lid}"}
                )
                eco_actions.append({"action": "ADD_POWER_POUR", "detail": f"[{iid}] 新增电源铺铜 '{net}' (L{lid}, id={new_pid})"})
            executed_items.append({"item_id": iid, "execution_mode": mode, "op": op, "net": net, "layer_id": lid, "status": "applied"})

        elif mode == "rf_or_diff_fix":
            detail_msg, metrics = _apply_rf_or_diff_to_patcher(doc, pcb_patcher, params, live_pcb_ops)
            eco_actions.append({"action": "RF_OR_DIFF_FIX", "detail": f"[{iid}] {detail_msg}"})
            executed_items.append({"item_id": iid, "execution_mode": mode, **metrics, "status": "applied"})

    # Write patched project
    out_epcb2 = pcb_patcher.write_to_project(
        patched_proj_dir,
        sch_replacements_by_des=sch_replacements_by_des or None,
        sch_patchers=sch_patcher,
    )
    patched_esch_files = sorted(patched_proj_dir.rglob("*.esch2"))

    # Re-parse & post-audit
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    bom_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    fw_text = generate_firmware_pin_header(after_doc)
    fw_path = out_root / "board_pins.h"
    fw_path.write_text(fw_text, encoding="utf-8", newline="\n")
    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")

    # Optional format validate + native ERC/DRC
    format_validation: dict[str, Any] = {"available": False}
    native_erc_dict: dict[str, Any] | None = None
    native_drc_dict: dict[str, Any] | None = None

    if validate_erc_drc and detect_lceda_executable() is not None:
        cli = LcedaCli()
        pcb_fv = cli.format_validate(out_epcb2)
        sch_fvs: dict[str, Any] = {}
        for esch in patched_esch_files:
            sfv = cli.format_validate(esch)
            sch_fvs[esch.name] = {"ok": sfv.ok, "error_count": sfv.error_count, "warning_count": sfv.warning_count}
        format_validation = {
            "available": True,
            "pcb_ok": pcb_fv.ok,
            "pcb_error_count": pcb_fv.error_count,
            "schematic_files": sch_fvs,
            "all_ok": pcb_fv.ok and all(v["ok"] for v in sch_fvs.values()),
        }
        open_candidates = (
            sorted(patched_proj_dir.glob("*.eprj3"))
            or sorted(patched_proj_dir.glob("*.epru"))
            or sorted(patched_proj_dir.glob("*.epro2"))
        )
        if open_candidates:
            erc_res = cli.run_native_erc(open_candidates[0], headless=True)
            native_erc_dict = erc_res.to_dict()
            has_sch_mutations = bool(patched_esch_files) and any(
                it.get("execution_mode") in ("sch_primitive_patch", "gpio_remap", "bom_3way_sync")
                for it in executed_items
            )
            drc_res = cli.run_native_drc(
                open_candidates[0],
                headless=True,
                rebuild_copper=True,
                save_after_rebuild=True,
                sync_from_sch=has_sch_mutations,
            )
            native_drc_dict = {
                "ran": drc_res.ran,
                "passed": drc_res.passed,
                "clearance_error_count": drc_res.clearance_error_count,
                "total_leaf_errors": drc_res.total_leaf_errors,
                "by_category": drc_res.by_category,
                "summary": drc_res.summary,
            }

    # Optional live EasyEDA execution with pre-edit backup & abort-without-save on failure
    live_res: dict[str, Any] | None = None
    has_live_sch = any(bool(live_sch_ops[k]) for k in live_sch_ops)
    has_live_pcb = any(bool(live_pcb_ops[k]) for k in live_pcb_ops)
    has_live_pour = bool(live_pour_sync_ops["pour_updates"] or live_pour_sync_ops["create_pours"] or live_pour_sync_ops["pad_net_updates"])

    if apply_to_live_easyeda and (has_live_sch or has_live_pcb or has_live_pour):
        cli = LcedaCli()
        backup_dir = out_root / "live_backup"
        pre_snap = cli.export_active_project_snapshot(backup_dir, session_id=str(target_sid))
        has_board_link = any(
            isinstance(b, dict) and b.get("schematicUuid") and b.get("pcbUuid")
            for b in (pre_snap.boards or [])
        )
        # Single-source-of-truth: only apply standalone pad_net_updates if NO dmt_Board link exists!
        pour_ops_filtered = dict(live_pour_sync_ops)
        if has_board_link:
            pour_ops_filtered["pad_net_updates"] = []
        will_run_live_pour = bool(
            pour_ops_filtered.get("pour_updates")
            or pour_ops_filtered.get("create_pours")
            or pour_ops_filtered.get("pad_net_updates")
        )
        live_sch_res: dict[str, Any] | None = None
        live_pcb_res: dict[str, Any] | None = None
        live_pour_res: dict[str, Any] | None = None

        if has_live_sch and pre_snap.schematic_pages:
            # Single-source-of-truth: if dmt_Board link exists and we added/remapped SCH items, importChanges handles PCB pads
            need_import = has_board_link and bool(live_sch_ops["add_components"] or live_sch_ops["remap_component_pins"])
            try:
                live_sch_res = cli.apply_live_schematic_operations(
                    live_sch_ops,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    run_erc=True,
                    import_to_pcb=need_import,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": f"修改前工程快照已备份至 {pre_snap.snapshot_path}；原理图实时操作异常已中止且未调用 save()。",
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }
            if not live_sch_res.get("ok"):
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": live_sch_res.get("backup_snapshot_path") or pre_snap.snapshot_path,
                    "undo_hint": live_sch_res.get("undo_hint"),
                    "errors": live_sch_res.get("errors"),
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        if has_live_pcb:
            try:
                live_pcb_res = cli.apply_live_canvas_operations(
                    live_pcb_ops,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    rebuild_copper=not will_run_live_pour,
                    run_drc=not will_run_live_pour,
                    highlight_after=True,
                    save_after=not will_run_live_pour,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": (
                        f"修改前工程快照已备份至 {pre_snap.snapshot_path}；"
                        "PCB 实时画布修改失败已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                    ),
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        if will_run_live_pour:
            try:
                live_pour_res = cli.apply_live_pcb_pour_and_sync_operations(
                    pour_ops_filtered,
                    session_id=str(target_sid),
                    backup_dir=backup_dir,
                    rebuild_copper=True,
                    run_drc=True,
                    save_after=True,
                )
            except Exception as exc:
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": pre_snap.snapshot_path,
                    "undo_hint": (
                        f"修改前工程快照已备份至 {pre_snap.snapshot_path}；"
                        "PCB 铺铜/同步修改失败已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                    ),
                    "errors": [str(exc)],
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }
            if not live_pour_res.get("ok"):
                return {
                    "status": "LIVE_EXECUTION_FAILED",
                    "executed": False,
                    "aborted_without_save": True,
                    "backup_snapshot_path": live_pour_res.get("backup_snapshot_path") or pre_snap.snapshot_path,
                    "undo_hint": live_pour_res.get("undo_hint"),
                    "errors": live_pour_res.get("errors"),
                    "patched_project_dir": str(patched_proj_dir),
                    "patched_epcb2": str(out_epcb2),
                }

        live_res = {
            "ok": True,
            "session_id": pre_snap.session_id,
            "backup_snapshot_path": pre_snap.snapshot_path,
            "has_dmt_board_link": has_board_link,
            "schematic_ops": live_sch_res,
            "pcb_canvas_ops": live_pcb_res,
            "pcb_pour_sync_ops": live_pour_res,
            "native_erc": (live_sch_res or {}).get("native_erc"),
            "native_drc": (live_pour_res or live_pcb_res or {}).get("native_drc"),
        }

    # Second-pass MCU swap verification (post_swap_verification)
    post_swap_verification: dict[str, Any] | None = None
    is_mcu_swap_run = (plan.get("mcu_swap_summary") is not None) or any(
        str(it.get("domain") or "") == "mcu_swap" for it in items_list
    )
    if is_mcu_swap_run:
        ms_summary = dict(plan.get("mcu_swap_summary") or {})
        mcu_des_sw = str(ms_summary.get("mcu_designator") or "")
        if not mcu_des_sw:
            ms_it0 = next((it for it in items_list if str(it.get("domain") or "") == "mcu_swap" and it.get("designators")), None)
            if ms_it0:
                mcu_des_sw = str((ms_it0.get("designators") or [""])[0])
        target_ds = ms_summary.get("target_mcu_datasheet") or ms_summary.get("target_mcu") or ""
        if not target_ds:
            ms_bom = next(
                (
                    it
                    for it in items_list
                    if str(it.get("domain") or "") == "mcu_swap" and str(it.get("execution_mode") or "") == "bom_3way_sync"
                ),
                None,
            )
            if ms_bom:
                target_ds = (ms_bom.get("params") or {}).get("mpn") or (ms_bom.get("params") or {}).get("value") or ""

        if target_ds:
            after_sch_doc = _try_parse_sch(patched_proj_dir)
            after_stackup = resolve_stackup(after_doc, None).name
            after_swap = evaluate_mcu_swap(
                after_doc,
                after_sch_doc,
                target_datasheet=target_ds,
                current_datasheet=target_ds,
                mcu_designator=mcu_des_sw,
                stackup_name=after_stackup if after_stackup in JLCPCB_STACKUPS else None,
                min_clearance_mil=6.5,
            )
            after_eff_des = str(after_swap.get("mcu_designator") or mcu_des_sw)
            raw_after_findings = list(after_swap.get("findings") or [])
            after_swap_items = list(after_swap.get("reshape_items") or [])

            after_comp_pins, _ = _build_comp_net_maps(after_doc)
            after_roles = {cid: classify_component_role(after_doc, cid, after_comp_pins) for cid in after_doc.components}
            vcap_req_pins = {
                str(f.get("pin_number") or "").strip()
                for f in raw_after_findings
                if str(f.get("code") or "") == "MCU_SWAP_VCAP_REQUIRED"
            }

            def _is_vcap_collision_exempt(finding: dict[str, Any]) -> bool:
                if str(finding.get("code") or "") != "MCU_SWAP_VCAP_PIN_COLLISION":
                    return False
                pnum = str(finding.get("pin_number") or "").strip()
                if not pnum or pnum in vcap_req_pins:
                    return False
                f_net = str(finding.get("net_name") or "").strip()
                if not f_net:
                    return False
                f_net_u = f_net.upper()
                norm_f = re.sub(r"[^A-Z0-9]+", "_", f_net_u).strip("_")
                norm_exp = re.sub(r"[^A-Z0-9]+", "_", f"{after_eff_des.upper()}_VCAP_{pnum}").strip("_")
                if norm_f != norm_exp:
                    return False
                mcu_cid = next(
                    (
                        cid
                        for cid, c in after_doc.components.items()
                        if (c.designator or "").strip().upper() == after_eff_des.strip().upper()
                    ),
                    None,
                )
                if mcu_cid is None:
                    return False
                saw_mcu_pin = False
                valid_cap_cnt = 0
                for cid, pmap in after_comp_pins.items():
                    for p_k, n_val in pmap.items():
                        if str(n_val or "").strip().upper() != f_net_u:
                            continue
                        if cid == mcu_cid:
                            if str(p_k).strip() != pnum:
                                return False
                            saw_mcu_pin = True
                        else:
                            if after_roles.get(cid) != "capacitor":
                                return False
                            cap_f = parse_capacitance_farad(after_doc.components[cid])
                            if cap_f is None or cap_f < 1.0e-6:
                                return False
                            valid_cap_cnt += 1
                from ..eprj3.parser import pad_belongs_to_comp_id

                for pad in after_doc.pads.values():
                    if (pad.net_name or "").strip().upper() == f_net_u and pad_belongs_to_comp_id(pad.id, mcu_cid):
                        if str(pad.num).strip() != pnum:
                            return False
                        saw_mcu_pin = True
                return saw_mcu_pin and valid_cap_cnt >= 1

            remaining_findings = [f for f in raw_after_findings if not _is_vcap_collision_exempt(f)]

            def _is_swap_finding_automatable(f: dict[str, Any]) -> bool:
                code = str(f.get("code") or "")
                net_u = str(f.get("net_name") or "").strip().upper()
                for s_it in after_swap_items:
                    if bool(s_it.get("automatable")) and code in (s_it.get("finding_codes") or []):
                        s_nets = {str(n).strip().upper() for n in (s_it.get("nets") or [])}
                        if not net_u or not s_nets or net_u in s_nets:
                            return True
                if code in {
                    "MCU_SWAP_VDD_OVERSTRESS",
                    "MCU_SWAP_CROSS_PACKAGE_MANUAL_LAYOUT",
                    "MCU_SWAP_SKEW_EXCEEDED",
                    "MCU_SWAP_5V_NON_FT_HAZARD",
                }:
                    return False
                return code in {
                    "MCU_SWAP_VCAP_REQUIRED",
                    "MCU_SWAP_VCAP_PIN_COLLISION",
                    "MCU_SWAP_RESERVED_PIN_CONFLICT",
                    "MCU_SWAP_NEWLY_SENSITIVE_HS_LINE",
                    "MCU_SWAP_INSERTION_LOSS_EXCEEDED",
                    "MCU_SWAP_POWER_CURRENT_UPGRADE",
                    "MCU_SWAP_CRYSTAL_CL_MISMATCH",
                }

            vcap_resolved = not any(
                str(f.get("code") or "") in ("MCU_SWAP_VCAP_REQUIRED", "MCU_SWAP_VCAP_PIN_COLLISION")
                for f in remaining_findings
            )
            non_ft_5v_resolved = not any(
                str(f.get("code") or "") == "MCU_SWAP_5V_NON_FT_HAZARD" for f in remaining_findings
            )
            remaining_critical_codes = sorted(
                {str(f.get("code") or "") for f in remaining_findings if str(f.get("severity") or "") == "CRITICAL"}
            )
            remaining_auto_critical = [
                f
                for f in remaining_findings
                if str(f.get("severity") or "") == "CRITICAL" and _is_swap_finding_automatable(f)
            ]
            converged = bool(vcap_resolved and non_ft_5v_resolved and len(remaining_auto_critical) == 0)

            after_phys = dict(after_swap.get("physics_summary") or {})
            before_phys = dict(ms_summary.get("physics_summary") or {})
            l_crit_old = (
                before_phys.get("l_crit_old_mm")
                if before_phys.get("l_crit_old_mm") is not None
                else after_phys.get("l_crit_old_mm", 0.0)
            )
            post_swap_verification = {
                "ran": True,
                "mcu_designator": after_eff_des,
                "target_mcu": str(after_swap.get("target_mcu") or ms_summary.get("target_mcu") or ""),
                "stackup_written": stackup_written,
                "after_stackup": after_stackup,
                "l_crit_old_mm": float(l_crit_old or 0.0),
                "l_crit_new_mm": float(after_phys.get("l_crit_new_mm") or 0.0),
                "before_findings_count": int(
                    ms_summary.get("findings_count")
                    if ms_summary.get("findings_count") is not None
                    else len(ms_summary.get("findings") or [])
                ),
                "after_findings_count": len(remaining_findings),
                "before_preflight_critical_count": int(before_rep.confirmed_critical_count),
                "after_preflight_critical_count": int(after_rep.confirmed_critical_count),
                "vcap_resolved": vcap_resolved,
                "non_ft_5v_resolved": non_ft_5v_resolved,
                "remaining_critical_codes": remaining_critical_codes,
                "remaining_findings": remaining_findings,
                "converged": converged,
            }

    # Render ECO.md (including any GPIO/cap ratline warnings & post-swap second-pass verification)
    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=eco_actions,
        bom_recs=bom_recs,
        out_epcb2=out_epcb2,
        fw_header_path=fw_path,
        bom_csv_path=Path(bom_info["bom_csv_path"]),
        live_res=live_res,
        native_erc=native_erc_dict,
        native_drc=native_drc_dict,
    )
    if eco_warnings:
        eco_md += "\n## 四、GPIO / 补容飞线与布线受阻人工提醒\n\n" + "\n".join(f"- ⚠️ {w}" for w in eco_warnings) + "\n"
    if post_swap_verification is not None:
        eco_md += (
            "\n## 五、换主控二次迭代复验 (`post_swap_verification`)\n\n"
            f"- **主控位号**: `{post_swap_verification['mcu_designator']}` -> `{post_swap_verification['target_mcu']}`\n"
            f"- **写入叠层 / 复验叠层**: `{post_swap_verification['stackup_written'] or '未变更'}` / `{post_swap_verification['after_stackup']}`\n"
            f"- **高速临界线长变化 (`L_crit`)**: `{post_swap_verification['l_crit_old_mm']} mm` -> `{post_swap_verification['l_crit_new_mm']} mm`\n"
            f"- **换芯风险数收敛**: `{post_swap_verification['before_findings_count']}` -> `{post_swap_verification['after_findings_count']}`\n"
            f"- **全板致命项收敛**: `{post_swap_verification['before_preflight_critical_count']}` -> `{post_swap_verification['after_preflight_critical_count']}`\n"
            f"- **VCAP 核电容闭环**: `{post_swap_verification['vcap_resolved']}` ｜ **5V 非 FT 防烧闭环**: `{post_swap_verification['non_ft_5v_resolved']}`\n"
            f"- **剩余 CRITICAL 码**: `{post_swap_verification['remaining_critical_codes']}`\n"
            f"- **二次迭代收敛状态 (`converged`)**: `{post_swap_verification['converged']}`\n"
        )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    result: dict[str, Any] = {
        "status": "EXECUTED",
        "executed": True,
        "plan_id": plan.get("plan_id"),
        "plan_hash": actual_hash,
        "project_name": before_rep.project_name,
        "applied_count": len(executed_items),
        "executed_count": len(executed_items),
        "executed_item_ids": [it["item_id"] for it in executed_items],
        "executed_items": executed_items,
        "skipped_items": skipped_items,
        "eco_warnings": eco_warnings,
        "patched_project_dir": str(patched_proj_dir),
        "patched_epcb2": str(out_epcb2),
        "patched_schematic_files": [str(p) for p in patched_esch_files],
        "bom_jlcpcb_smt": bom_info,
        "board_pins_h_path": str(fw_path),
        "eco_markdown_path": str(eco_path),
        "report_html": str(report_html),
        "before_findings_count": len(before_rep.findings),
        "after_findings_count": len(after_rep.findings),
        "before_critical_count": before_rep.confirmed_critical_count,
        "after_critical_count": after_rep.confirmed_critical_count,
        "format_validation": format_validation,
        "native_erc": native_erc_dict,
        "native_drc": native_drc_dict,
        "live_easyeda_sync": live_res,
        "post_swap_verification": post_swap_verification,
    }

    res_json_path = out_root / "reshape_result.json"
    res_json_path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
    result["result_json_path"] = str(res_json_path)

    # Optional rich result HTML hook (implemented in Milestone M4)
    try:
        from rf_pilot.report.reshape_report import generate_reshape_result_html_report  # type: ignore

        rhtml = generate_reshape_result_html_report(result, out_root / "report_reshape_result.html")
        result["result_html_path"] = str(rhtml)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        logging.getLogger(__name__).warning("Failed generating reshape result HTML report: %s", exc)
        result.setdefault("warnings", []).append(f"result_html_report_failed: {type(exc).__name__}: {exc}")

    return result
