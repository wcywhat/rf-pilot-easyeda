"""Tiered Whole-Board Reshape Planner, Human Confirmation Gate & Linked Executor.

Integrates 60+ deterministic preflight findings, whole-board circuit digest, RF & diff-pair
diagnostics, Scenario A (`cost_down`), Scenario B (`power_upgrade`), and Scenario C (`gpio_remap`)
into a human-in-the-loop (HITL) proposal (`plan_board_reshape`) and strict confirmation-gated
executor (`execute_board_reshape`).
"""

from __future__ import annotations

import hashlib
import inspect
import json
import logging
import math
import tempfile
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Literal

from shapely.errors import GEOSException
from shapely.geometry import LineString, box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable, search_lcsc_components
from rf_pilot.eprj3.parser import PcbDocument, find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import SchematicDocument, find_esch2_files, parse_esch2
from rf_pilot.physics.stackups import JLCPCB_STACKUPS, resolve_stackup
from .analyzer import analyze_rf_pcb
from .board_surgery import _compute_module_antenna_keepout_targets
from .circuit_digest import extract_circuit_digest
from .cost_down import build_cost_down_reshape_items
from .diff_pair import analyze_diff_pair
from .gpio_remap import build_gpio_remap_reshape_items
from .grounding_si import audit_high_speed_return_paths
from .mcu_swap import evaluate_mcu_swap
from .power_upgrade import (
    build_power_upgrade_reshape_items,
    plan_added_passive_auto_connections,
)
from .preflight import PreflightReport, run_preflight_audit
from .rf_chain import discover_rf_chains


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
            elif f.code == "DUPLICATE_OVERLAPPING_POUR":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "deduplicate_pours" for it in items):
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "pcb_layout",
                            "title": "清理重叠冗余铜皮并按板框边界裁剪规范铺铜",
                            "plain_summary": "检测到同层同网络存在高度重叠或超界铺铜，确认后将保留 1 个主铺铜并清除冗余 POUR/POURED 缓存。",
                            "finding_codes": ["DUPLICATE_OVERLAPPING_POUR"],
                            "designators": [],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_pour_reshape",
                            "params": {"op": "deduplicate_pours", "net": f.net_name or "GND"},
                            "adjustable_fields": [],
                        }
                    )
            elif f.code == "BOM_VALUE_MPN_MISMATCH" and f.designators:
                from .bom_reconcile import build_bom_reconciliation_spec

                spec_bom = build_bom_reconciliation_spec(doc, dict(f.metrics or {}), f.designators[0])
                if spec_bom is not None:
                    covered_keys.add(fkey)
                    extra_protected_des.add(f.designators[0].upper())
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "bom_rlc",
                            "title": (
                                f"统一 BOM 料号 {f.designators[0]} 至标称 {spec_bom['new_value']} "
                                f"({spec_bom['new_mpn']} / {spec_bom['new_lcsc_id']})"
                            ),
                            "plain_summary": (
                                f"器件 {f.designators[0]} 原理图 Value='{spec_bom['new_value']}' 与当前 LCSC 料号 "
                                f"{spec_bom['old_lcsc_id'] or '未知'} 实值冲突；确认后三端同步替换为匹配料号 {spec_bom['new_lcsc_id']}。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [f.designators[0]],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                **spec_bom,
                                "lcsc_id": spec_bom["new_lcsc_id"],
                                "mpn": spec_bom["new_mpn"],
                                "manufacturer": spec_bom["new_manufacturer"],
                                "value": spec_bom["new_value"],
                                "reason": f"BOM Value/MPN 冲突自动对账为 {spec_bom['new_lcsc_id']}",
                            },
                            "adjustable_fields": ["lcsc_id", "value", "mpn"],
                        }
                    )
            elif f.code == "SCH_ORPHAN_WIRE_GRAPHIC_LINE":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "clean_sch_orphan_wire_graphic_lines" for it in items):
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "connectivity",
                            "title": "清理原理图非电气孤立 WIRE 线段 (`LINE` without `WIRE`)",
                            "plain_summary": "检测到失去 WIRE 主记录的孤立非电气原理图线段（易在图面造成伪连接误导）；确认后安全清除。",
                            "finding_codes": [f.code],
                            "designators": list(f.designators),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "sch_primitive_patch",
                            "params": {"op": "clean_sch_orphan_wire_graphic_lines"},
                            "adjustable_fields": [],
                        }
                    )
            elif f.code == "SPARSE_GND_STITCHING_VIAS":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "gnd_stitching" for it in items):
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "rf_si_emc",
                            "title": "补打多层地平面防撞 GND 缝合过孔 (`SPARSE_GND_STITCHING_VIAS`)",
                            "plain_summary": "多层地铜之间缝合过孔偏稀疏；确认后在避让所有异网络铜皮与焊盘前提下均匀补打 SUTURE GND 过孔。",
                            "finding_codes": [f.code],
                            "designators": [],
                            "nets": ["GND"],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_geometry_fix",
                            "params": {"op": "gnd_stitching", "min_clearance_mil": 7.5},
                            "adjustable_fields": ["min_clearance_mil"],
                        }
                    )
            elif f.code == "SOLDER_MASK_OPENING_BRIDGE_RISK":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "solder_mask_bridge" for it in items):
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "rf_si_emc",
                            "title": "清除跨异网络连桥阻焊开窗 (`SOLDER_MASK_OPENING_BRIDGE_RISK`)",
                            "plain_summary": "检测到手动阻焊开窗暴露相邻异网络铜皮存在桥连风险；确认后移除违规手动开窗图元，保留正常焊盘阻焊。",
                            "finding_codes": [f.code],
                            "designators": list(f.designators or []),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_geometry_fix",
                            "params": {"op": "solder_mask_bridge"},
                        }
                    )
            elif f.code == "FLOATING_UNASSIGNED_VIA":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "floating_via" for it in items):
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "rf_si_emc",
                            "title": "清理或绑定无网络悬浮过孔 (`FLOATING_UNASSIGNED_VIA`)",
                            "plain_summary": "检测到无网络悬浮过孔；确认后将位于 GND 铜皮且满足安全间距的过孔绑定至 GND，删除冲突或悬浮信号旁过孔。",
                            "finding_codes": [f.code],
                            "designators": list(f.designators or []),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_geometry_fix",
                            "params": {"op": "floating_via", "min_clearance_mil": 7.0},
                            "adjustable_fields": ["min_clearance_mil"],
                        }
                    )
            elif f.code == "ASYMMETRIC_CUSTOM_RULE_BINDING":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "custom_rule_binding" for it in items):
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "rf_si_emc",
                            "title": "对称修复自定义安全间距规则绑定 (`ASYMMETRIC_CUSTOM_RULE_BINDING`)",
                            "plain_summary": "自定义 DRC 间距规则仅单侧绑定局部网络；确认后自动对称补全关联射频/高速网络选择器。",
                            "finding_codes": [f.code],
                            "designators": list(f.designators or []),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_geometry_fix",
                            "params": {"op": "custom_rule_binding"},
                        }
                    )
            elif f.code == "PORT_LABEL_SILKSCREEN_MISPLACED":
                covered_keys.add(fkey)
                if not any((it.get("params") or {}).get("op") == "port_silkscreen" for it in items):
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "rf_si_emc",
                            "title": "重定位压焊盘/错位端口丝印文本 (`PORT_LABEL_SILKSCREEN_MISPLACED`)",
                            "plain_summary": "自由端口/接口丝印压在焊盘上或偏离对应连接器；确认后以 0° 正向重定位到对应端口旁无碰撞区。",
                            "finding_codes": [f.code],
                            "designators": list(f.designators or []),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_geometry_fix",
                            "params": {"op": "port_silkscreen"},
                        }
                    )
            elif f.code == "POTENTIOMETER_FLOATING_TERMINAL" and f.designators:
                covered_keys.add(fkey)
                pot_des = f.designators[0]
                m_pot = dict(f.metrics or {})
                fpin = str(m_pot.get("floating_pin") or "3")
                conn_pins = dict(m_pot.get("connected_pins") or {})
                wpin = "2" if "2" in conn_pins else next((str(k) for k in conn_pins if str(k) != fpin), "2")
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "bom_rlc",
                        "title": f"电位器 {pot_des} 悬空端脚 Pin {fpin} 短接至抽头 Pin {wpin}",
                        "plain_summary": f"电位器 {pot_des} 第 {fpin} 脚悬空，滑片跳动时存在开路风险；确认后在 SCH 与 PCB 同步短接至 Pin {wpin}。",
                        "finding_codes": [f.code],
                        "designators": [pot_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "sch_primitive_patch",
                        "params": {
                            "op": "tie_floating_pot_terminal",
                            "designator": pot_des,
                            "floating_pin": fpin,
                            "wiper_pin": wpin,
                            "target_net": str(conn_pins.get(wpin) or f.net_name or ""),
                        },
                        "adjustable_fields": [],
                    }
                )
            elif f.code == "REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD" and (f.metrics or {}).get("r_top_ohm"):
                covered_keys.add(fkey)
                m_tr = dict(f.metrics or {})
                pot_list = list(m_tr.get("trimmer_designators") or [])
                items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "power_upgrade",
                        "title": f"为可调稳压器 {des or 'REG'} 电位器增加拓扑限幅电阻 (Vout_max <= {m_tr.get('downstream_abs_max_v', 5.5)}V)",
                        "plain_summary": "微调电位器满量程可拉高输出电压导致后级过压；确认后按上下分压腿拓扑自动并/串联限幅电阻。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "sch_primitive_patch",
                        "params": {
                            "op": "trimmer_overvoltage_clamp",
                            "pot_leg": "lower_leg",
                            "v_ref_v": float(m_tr.get("vref_v") or 1.25),
                            "r_top_ohm": float(m_tr.get("r_top_ohm") or 240.0),
                            "r_pot_ohm": float(m_tr.get("r_bot_max_ohm") or 20000.0),
                            "v_out_nominal_v": float(m_tr.get("nominal_rail_v") or 5.0),
                            "v_downstream_abs_max_v": float(m_tr.get("downstream_abs_max_v") or 5.5),
                            "adj_net": str(m_tr.get("fb_net") or "ADJ"),
                            "pot_designator": str(pot_list[0] if pot_list else ""),
                        },
                        "adjustable_fields": ["v_downstream_abs_max_v"],
                    }
                )
            elif f.code == "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK" and f.designators and f.net_name:
                covered_keys.add(fkey)
                oa_des = f.designators[0]
                oa_comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == oa_des.upper()), None)
                oa_upstream_pins: list[list[str]] = []
                oa_out_pin = ""
                oa_neg_pin = ""
                if oa_comp is not None:
                    from rf_pilot.eprj3.parser import pad_belongs_to_comp_id

                    pmeta = doc.component_pin_meta.get(oa_comp.id, {})
                    for p_obj in doc.pads.values():
                        if pad_belongs_to_comp_id(p_obj.id, oa_comp.id) and (p_obj.net_name or "").strip().upper() == f.net_name.upper():
                            pnum_s = str(p_obj.num).strip()
                            oa_upstream_pins.append([oa_des, pnum_s])
                            pname_u = str((pmeta.get(pnum_s) or {}).get("name") or "").upper()
                            if "OUT" in pname_u and not oa_out_pin:
                                oa_out_pin = pnum_s
                            elif ("-IN" in pname_u or "IN-" in pname_u or "INV" in pname_u) and not oa_neg_pin:
                                oa_neg_pin = pnum_s
                oa_params: dict[str, Any] = {
                    "op": "opamp_r_iso",
                    "opamp_designator": oa_des,
                    "out_net": f.net_name,
                    "r_iso_ohm": 10.0,
                }
                if oa_upstream_pins:
                    oa_params["upstream_pins"] = oa_upstream_pins
                if oa_out_pin:
                    oa_params["out_pin"] = oa_out_pin
                if oa_neg_pin:
                    oa_params["neg_in_pin"] = oa_neg_pin
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "analog_circuit",
                        "title": f"运放 {oa_des} 输出 {f.net_name} 插入环外隔离电阻 R_iso",
                        "plain_summary": f"运放 {oa_des} 输出直驱容性负载存在自激风险；确认后保持 OUT/-IN 反馈在环内，在输出端串入环外 R_iso。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "sch_primitive_patch",
                        "params": oa_params,
                        "adjustable_fields": ["r_iso_ohm"],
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
    run_drc: bool = True,
    force_refresh: bool = False,
    pin_rewire_ops: list[dict[str, Any]] | None = None,
    compare_scenarios: bool = False,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
) -> dict[str, Any]:
    """Strictly read-only whole-board audit + tiered reshape proposal generator."""
    t_total0 = time.perf_counter()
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
    live_snap: Any = None
    lceda_ipc_ms = 0.0

    is_live_req = project_path is None or str(project_path).strip().lower() in ("", "live", "active")
    if is_live_req:
        source_mode = "live_easyeda"
        snap_root = Path(output_dir) / "live_snapshot" if output_dir else Path(tempfile.mkdtemp(prefix="rf_pilot_plan_"))
        cli = LcedaCli()
        t_ipc0 = time.perf_counter()
        proj_snap_kwargs: dict[str, Any] = {"session_id": live_session_id}
        try:
            sig_params = inspect.signature(cli.export_active_project_snapshot).parameters
            has_varkw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in sig_params.values())
            if has_varkw or "run_drc" in sig_params:
                proj_snap_kwargs["run_drc"] = run_drc
            if has_varkw or "force_refresh" in sig_params:
                proj_snap_kwargs["force_refresh"] = force_refresh
            if has_varkw or "allow_pcb_snapshot_reuse" in sig_params:
                proj_snap_kwargs["allow_pcb_snapshot_reuse"] = True
        except (TypeError, ValueError):
            pass
        live_snap = cli.export_active_project_snapshot(snap_root, **proj_snap_kwargs)
        lceda_ipc_ms = (time.perf_counter() - t_ipc0) * 1000.0
        resolved_sid = live_snap.session_id
        source_pcb_uuid = live_snap.pcb_uuid
        actual_project_path = Path(live_snap.pcb_snapshot_path or live_snap.snapshot_path)
    else:
        actual_project_path = Path(project_path)

    t_parse0 = time.perf_counter()
    epcb2_path = find_epcb2_files(actual_project_path)[0]
    doc = parse_epcb2(epcb2_path)
    if not source_pcb_uuid:
        source_pcb_uuid = doc.doc_uuid
    sch_doc = _try_parse_sch(actual_project_path)
    src_fp = compute_source_fingerprint(actual_project_path)
    parse_ms = (time.perf_counter() - t_parse0) * 1000.0

    t_ana0 = time.perf_counter()
    live_native_drc = getattr(live_snap, "native_drc", None) if live_snap is not None else None
    preflight_report = run_preflight_audit(doc, native_drc=live_native_drc)
    digest = extract_circuit_digest(doc)

    from .rf_board_polish import is_purely_passive_rf_board

    passive_rf_only = is_purely_passive_rf_board(doc) and not upgrade_requests
    eff_want_power = want_power and not passive_rf_only

    # Always compute power_upgrade voltage protections so cost_down never downgrades capacitor ratings
    power_items, prot_min_v, prot_des, covered_keys = build_power_upgrade_reshape_items(
        doc,
        preflight_report,
        sch_doc=sch_doc,
        upgrade_requests=upgrade_requests if eff_want_power else None,
        allow_live_lookup=allow_live_lcsc_lookup,
        live_session_id=resolved_sid,
    )

    raw_items: list[dict[str, Any]] = []
    if eff_want_power:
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

    if want_preflight or eff_want_power or pin_rewire_ops or upgrade_requests:
        from .reshape_recommendations import build_v45_auto_reshape_items

        raw_items.extend(
            build_v45_auto_reshape_items(
                doc,
                preflight_report,
                sch_doc=sch_doc,
                existing_items=raw_items,
                covered_keys=covered_keys,
                include_preflight=want_preflight,
                include_proactive_power=eff_want_power,
                pin_rewire_ops=pin_rewire_ops,
                upgrade_requests=upgrade_requests,
            )
        )

    if want_preflight or want_rf or eff_want_power or want_cost:
        from .wave2_reshape_bridge import build_wave2_reshape_items

        w2_items, w2_prot = build_wave2_reshape_items(
            doc,
            preflight_report,
            covered_keys,
            protected_designators=prot_des,
            include_pdn_bridge=eff_want_power,
        )
        # Always propagate MLCC / ADC divider protections BEFORE cost_down runs
        prot_des |= w2_prot
        if want_preflight or want_rf:
            raw_items.extend(w2_items)
        elif eff_want_power:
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
            "unique_extended_parts_total": cd_rep.unique_extended_parts_total,
            "unique_extended_parts_eliminated": cd_rep.unique_extended_parts_eliminated,
            "eliminated_extended_part_keys": list(cd_rep.eliminated_extended_part_keys),
            "missing_part_fill_count": cd_rep.missing_part_fill_count,
            "feeder_fee_per_part_cny": cd_rep.feeder_fee_per_part_cny,
            "estimated_feeder_savings_cny": cd_rep.estimated_feeder_savings_cny,
            "feeder_fee_note": cd_rep.feeder_fee_note,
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

    from .reshape_recommendations import REWIRE_CONFIRMATION_HINT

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
            + REWIRE_CONFIRMATION_HINT
        ),
    )

    plan_dict = plan.to_dict()
    if live_snap is not None:
        analysis_ms = (time.perf_counter() - t_ana0) * 1000.0
        total_ms = (time.perf_counter() - t_total0) * 1000.0
        snap_dict = live_snap.to_dict() if hasattr(live_snap, "to_dict") else {}
        plan_dict["cache_hit"] = bool(getattr(live_snap, "cache_hit", False))
        plan_dict["force_refresh_hint"] = (
            "若刚刚在嘉立创EDA中修改了 PCB 或未保存原理图并希望忽略 60s 会话缓存重新抓取最新画布，请传 force_refresh=True。"
        )
        if isinstance(snap_dict.get("native_drc"), dict):
            plan_dict["native_drc"] = snap_dict["native_drc"]
        plan_dict["timing_breakdown_ms"] = {
            "lceda_ipc_ms": round(lceda_ipc_ms, 2),
            "parse_ms": round(parse_ms, 2),
            "analysis_ms": round(analysis_ms, 2),
            "total_ms": round(total_ms, 2),
            "cache_hit": bool(getattr(live_snap, "cache_hit", False)),
            "snapshot_timing_ms": dict(getattr(live_snap, "timing_breakdown_ms", {}) or {}),
        }
    try:
        from .lcsc_pricing import enrich_reshape_items_with_lcsc_pricing, format_eco_pricing_markdown

        pricing_summary = enrich_reshape_items_with_lcsc_pricing(
            plan_dict["items"],
            board_qty=5,
            allow_live=bool(allow_live_lcsc_lookup),
            session_id=resolved_sid,
        )
        plan_dict["lcsc_pricing_summary"] = pricing_summary
        pricing_md = format_eco_pricing_markdown(plan_dict["items"], pricing_summary)
    except (ValueError, TypeError, OSError, RuntimeError) as exc:
        logging.getLogger(__name__).warning("LCSC pricing enrichment skipped: %s", exc)
        pricing_md = ""

    scenario_md = ""
    if compare_scenarios:
        from .scenario_tradeoff import compare_reshape_scenarios, format_scenario_tradeoff_markdown

        tradeoff = compare_reshape_scenarios(doc, plan_dict)
        plan_dict["scenario_tradeoff"] = tradeoff
        scenario_md = format_scenario_tradeoff_markdown(tradeoff)

    if mcad_constraints is not None:
        from .mcad_keepout import audit_mcad_keepout_constraints

        plan_dict["mcad_keepout_audit"] = audit_mcad_keepout_constraints(doc, mcad_constraints)

    if output_dir is not None:
        out_root = Path(output_dir)
        out_root.mkdir(parents=True, exist_ok=True)
        plan_json_path = out_root / "reshape_plan.json"
        plan_md_path = out_root / "reshape_plan.md"
        plan_json_path.write_text(json.dumps(plan_dict, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
        md_body = _render_plan_markdown(plan)
        if pricing_md:
            md_body = md_body.rstrip() + "\n\n" + pricing_md.strip() + "\n"
        if scenario_md:
            md_body = md_body.rstrip() + "\n\n" + scenario_md.strip() + "\n"
        plan_md_path.write_text(md_body, encoding="utf-8", newline="\n")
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



from .reshape_executor import _apply_rf_or_diff_to_patcher, execute_board_reshape

__all__ = [
    "TierType",
    "ExecutionMode",
    "ReshapeItem",
    "ReshapePlan",
    "compute_source_fingerprint",
    "plan_board_reshape",
    "execute_board_reshape",
    "_apply_rf_or_diff_to_patcher",
    "LcedaCli",
    "detect_lceda_executable",
    "search_lcsc_components",
    "plan_added_passive_auto_connections",
]
