"""Deterministic Multi-Domain Grounding (Single-Point / Multi-Point / Hybrid) & High-Speed Return-Path Engine.

Implements advanced SI/EMC grounding & return-current physics:
1. Out-of-outline unplaced component detection (`COMPONENT_OUTSIDE_BOARD_OUTLINE`), separating misplaced
   floating components outside the board edge from thermal heatsink copper pours (`FILL` / `POUR`).
2. Board grounding architecture auto-profiler (`classify_grounding_topology`): distinguishes RF/high-speed
   multi-point grounding, low-frequency analog single-point star grounding, and mixed-signal split-ground boards.
3. Multi-domain split-ground (`AGND` / `DGND` / `PGND`) EMC checks:
   - `GROUND_SPLIT_FERRITE_BEAD_TRAP`: catches high-Z ferrite beads/inductors bridging `AGND<->DGND` when
     digital/mixed-signal signals cross between domains (causes 100MHz ground bounce & common-mode EMI).
   - `SPLIT_GROUND_MULTI_POINT_LOOP`: catches accidental distant multi-point bridges defeating star grounding.
   - `SPLIT_GROUND_UNBRIDGED_FLOATING`: catches unbridged split grounds sharing non-isolated signals (exempting
     optocouplers / digital isolators / transformers).
   - `SIGNAL_CROSSES_SPLIT_GROUND_MOAT`: catches signal traces crossing an `AGND<->DGND` moat far from the
     single-point `0Ω` bridge resistor.
4. Single-ended high-speed clock/bus reference-plane & layer-transition return-path checks:
   - `HS_SIGNAL_REF_PLANE_SPLIT`: checks continuous adjacent AC reference plane (GND or solid PWR plane)
     directly underneath single-ended clocks (`SPI_CLK`, `SDIO_CLK`, `CAM_XCLK`, `I2S_BCLK`, `RMII_REF_CLK`, etc.).
   - `HS_VIA_MISSING_RETURN_VIA`: checks `GND<->GND` layer transitions for a nearby return via (`<= 90 mil`).
   - `HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP`: checks `GND<->PWR` reference-plane transitions (e.g. L1[ref L2=GND]
     -> L4[ref L3=3V3]) for a nearby high-frequency stitching decoupling capacitor (`<= 180 mil`)!
5. Ground-plane integrity & stitching-via referee (`audit_ground_plane_integrity`):
   - `DUPLICATE_OVERLAPPING_POUR`: flags redundant heavily overlapping same-net pours on the same copper layer
     (and highlights pour outlines grossly exceeding the board outline).
   - `GND_PLANES_NO_STITCHING_VIAS`: flags multi-layer substantial ground pours with zero GND stitching vias.
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Any

from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    build_layer_copper_geometry,
    build_layer_ground_domains,
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, ArcPrimitive, LinePrimitive, PcbDocument
from .outline_geom import build_board_outline_polygon
from .pi_emc import _is_power_net
from .power_isolation_audit import (
    RULE_ISOLATED_GROUND_BOUNDARY,
    find_isolation_boundaries,
    is_purely_isolated_ground_topology,
)
from .rf_chain import RF_TRANSCEIVER_KEYWORDS, _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role,
    is_component_dnp,
    parse_capacitance_farad,
    parse_resistance_ohm,
)


ISOLATOR_KEYWORDS = (
    "PC817",
    "EL817",
    "LTV-817",
    "TLP",
    "6N137",
    "HCPL",
    "ADUM",
    "ISO7",
    "ISO1",
    "SI86",
    "CA-IS",
    "NVE",
    "B0505",
    "B1205",
    "OPT",
    "OPTO",
    "光耦",
    "数字隔离",
    "隔离器",
    "隔离电源",
)

HS_SINGLE_ENDED_TOKENS = (
    "SPI_CLK",
    "SPI0_CLK",
    "SPI1_CLK",
    "SPI2_CLK",
    "QSPI_CLK",
    "QSPI_SCK",
    "SDIO_CLK",
    "MMC_CLK",
    "SDMMC_CLK",
    "EMMC_CLK",
    "CAM_XCLK",
    "CAM_PCLK",
    "CSI_MCLK",
    "CSI_PCLK",
    "I2S_BCLK",
    "I2S_MCLK",
    "I2S_SCLK",
    "I2S0_MCLK",
    "I2S1_MCLK",
    "I2S_MIC_SCK",
    "RMII_REF_CLK",
    "ETH_CLK",
    "RGMII_TXCLK",
    "RGMII_RXCLK",
    "CLK_OUT",
    "MCO",
    "SYS_CLK",
)

HS_CLK_SUFFIXES = (
    "_CLK",
    "_SCK",
    "_SCLK",
    "_BCLK",
    "_MCLK",
    "_PCLK",
    "_XCLK",
    "_PIXCLK",
    "_REFCLK",
)

SLOW_OR_DIFF_EXCLUDE = (
    "_EN",
    "_RST",
    "_RESET",
    "_DET",
    "_KEY",
    "_BTN",
    "_INT",
    "_IRQ",
    "_PWDN",
    "REG_ON",
    "_LED",
    "SWCLK",
    "TCK",
    "I2C_SCL",
    "CAM_SCL",
)


@dataclass
class GroundingSiIssue:
    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "connectivity" | "emc_grounding" | "si_return_path"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# 1. Out-of-Outline Unplaced Component Check
# ---------------------------------------------------------------------------
def check_out_of_outline_components(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[GroundingSiIssue]:
    """Detect components left floating outside the PCB board outline (e.g. C5/C9 dragged outside Lab1)."""
    issues: list[GroundingSiIssue] = []
    if not doc.board_outline or not doc.components:
        return issues

    xs = [ln.start_x for ln in doc.board_outline] + [ln.end_x for ln in doc.board_outline]
    ys = [ln.start_y for ln in doc.board_outline] + [ln.end_y for ln in doc.board_outline]
    if not xs or not ys:
        return issues
    bx0, by0, bx1, by1 = min(xs), min(ys), max(xs), max(ys)
    if (bx1 - bx0) < 200.0 or (by1 - by0) < 200.0:
        return issues

    board_env = box(bx0 - 45.0, by0 - 45.0, bx1 + 45.0, by1 + 45.0)
    pads_by_comp: dict[str, list[Any]] = defaultdict(list)
    for pid, pad in doc.pads.items():
        cid = pad_to_comp.get(pid)
        if cid:
            pads_by_comp[cid].append(pad)

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        pt_c = Point(comp.x, comp.y)
        if board_env.contains(pt_c):
            continue
        cpads = pads_by_comp.get(cid, [])
        if cpads and any(board_env.intersects(pad_to_geometry(p)) for p in cpads):
            # Edge-overhanging connector / antenna module whose pads sit inside the board -> valid!
            continue
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        dist_out = pt_c.distance(box(bx0, by0, bx1, by1))
        issues.append(
            GroundingSiIssue(
                code="COMPONENT_OUTSIDE_BOARD_OUTLINE",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="connectivity",
                message=(
                    f"器件漏摆防呆：{des} ({dev}) 位于 PCB 板框边界之外 {dist_out:.0f} mil ({dist_out * MIL_TO_MM:.1f} mm) "
                    f"@ ({comp.x:.1f}, {comp.y:.1f}) mil，尚未摆入板内完成布局连线！"
                ),
                designators=[des],
                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                metrics={"distance_outside_mil": round(dist_out, 1)},
            )
        )
    return issues


# ---------------------------------------------------------------------------
# 2. Grounding Topology Classifier & Multi-Domain Split-Ground Auditor
# ---------------------------------------------------------------------------
def _collect_board_ground_domains(doc: PcbDocument, comp_pins: dict[str, dict[str, str]]) -> dict[str, str]:
    """Return {UPPER_GND_NAME: display_name} for all ground domains present on the board."""
    domains: dict[str, str] = {}
    for pmap in comp_pins.values():
        for n in pmap.values():
            if is_ground_net_name(n):
                domains.setdefault(n.strip().upper(), n.strip())
    for pr in doc.pours.values():
        if is_ground_net_name(pr.net_name):
            domains.setdefault(pr.net_name.strip().upper(), pr.net_name.strip())
    for fl in doc.fills.values():
        if is_ground_net_name(fl.net_name):
            domains.setdefault(fl.net_name.strip().upper(), fl.net_name.strip())
    for ln in doc.lines.values():
        if is_ground_net_name(ln.net_name):
            domains.setdefault(ln.net_name.strip().upper(), ln.net_name.strip())
    for v in doc.vias.values():
        if is_ground_net_name(v.net_name):
            domains.setdefault(v.net_name.strip().upper(), v.net_name.strip())
    return domains


def classify_grounding_topology(doc: PcbDocument) -> dict[str, Any]:
    """Classify board grounding architecture (single-point / multi-point / hybrid split-ground) and list bridges."""
    comp_pins, _ = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    gnd_domains = _collect_board_ground_domains(doc, comp_pins)

    bridges: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        role = roles.get(cid, "")
        if role not in ("resistor", "ferrite_bead", "inductor", "testpoint_or_jumper"):
            continue
        pmap = comp_pins.get(cid, {})
        gnets = sorted({n.strip() for n in pmap.values() if is_ground_net_name(n)})
        ugnets = {n.upper() for n in gnets}
        if len(ugnets) != 2:
            continue
        if role == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None and rv > 20.0:
                continue
        bridges.append(
            {
                "designator": comp.designator or cid,
                "role": role,
                "domains": gnets,
                "location_mil": [round(comp.x, 1), round(comp.y, 1)],
            }
        )

    has_rf_or_hs = any(
        any(kw in _extract_device_name(c).upper() for kw in RF_TRANSCEIVER_KEYWORDS)
        or "CH340" in _extract_device_name(c).upper()
        or "RK35" in _extract_device_name(c).upper()
        for c in doc.components.values()
    ) or any("USB" in ln.net_name.upper() for ln in doc.lines.values() if ln.net_name)
    has_analog_or_motor = any(
        any(k in _extract_device_name(c).upper() for k in ("MCP49", "TL972", "LM321", "LM358", "OPA", "ADS11"))
        for c in doc.components.values()
    ) or any("MOTOR" in p for pmap in comp_pins.values() for p in (n.upper() for n in pmap.values() if n))

    if len(gnd_domains) >= 2:
        pure_iso, iso_des = is_purely_isolated_ground_topology(doc, comp_pins, roles, gnd_domains, bridges)
        if pure_iso:
            arch = "isolated_split_ground"
            desc = f"电气隔离分地架构 ({list(gnd_domains.values())})：检测到隔离边界器件 {iso_des}"
            rec_strategy = "保持原副边地网电气独立并复核爬电距离与电气间隙（严禁短接 0Ω 电阻破坏隔离耐压）"
        else:
            arch = "hybrid_split_ground"
            desc = f"多地域分区架构 ({list(gnd_domains.values())})：检测到 {len(bridges)} 处跨地桥接点"
            rec_strategy = "单点低感桥接（0Ω 宽铜桥，禁串高频高阻磁珠跨高速区）且所有跨区信号线须紧贴桥接点上方通过"
    elif has_rf_or_hs and has_analog_or_motor:
        arch = "hybrid_unified_plane"
        desc = "统一地平面混合信号/功率架构（射频/高速主控 + 模拟或电机功率负载共用 GND）"
        rec_strategy = "维持完整连续 GND 平面多点低感下地，严格实施物理分区布局，避免电机/开关电源大电流回流横穿主控与敏感区下方"
    elif has_rf_or_hs or len(doc.copper_layer_ids()) >= 4:
        arch = "multi_point_hf"
        desc = "高频射频/高速数字多点接地架构"
        rec_strategy = "多点低感接地（完整连续紧邻参考地平面 + 密集缝合地过孔 + 元件 GND 焊盘就近打孔下地）"
    else:
        arch = "single_point_or_lf_analog"
        desc = "低频模拟/基础电源接地架构"
        rec_strategy = "大电流回路与小信号模拟参考地宜在电源滤波入口处汇接，贴片接地焊盘需确保过孔可靠连通底层地铜"

    return {
        "architecture": arch,
        "description": desc,
        "ground_domains": list(gnd_domains.values()),
        "domain_bridges": bridges,
        "recommended_strategy": rec_strategy,
    }


def audit_multi_domain_grounding(doc: PcbDocument) -> list[GroundingSiIssue]:
    """Audit AGND/DGND/PGND split-ground bridges, ferrite-bead traps, ground loops, and moat-crossing traces."""
    issues: list[GroundingSiIssue] = []
    if not doc.components:
        return issues

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    gnd_domains = _collect_board_ground_domains(doc, comp_pins)
    if len(gnd_domains) < 2:
        return issues

    # Identify galvanic isolator components & boundaries (isolated gate drivers, optocouplers, isolators, DC-DC, xfmrs)
    iso_info = find_isolation_boundaries(doc, comp_pins)
    isolator_cids: set[str] = set(iso_info["isolator_cids"])
    iso_boundaries: dict[tuple[str, str], list[dict[str, Any]]] = iso_info["boundaries"]

    # Map each component -> which ground domain(s) (UPPER) it directly touches
    comp_gnds: dict[str, set[str]] = defaultdict(set)
    for cid, pmap in comp_pins.items():
        for n in pmap.values():
            if is_ground_net_name(n):
                comp_gnds[cid].add(n.strip().upper())

    # Collect 2-pin conductive bridges between distinct ground domains: pair (U1, U2) -> list of (cid, role, x, y)
    pair_bridges: dict[tuple[str, str], list[tuple[str, str, float, float]]] = defaultdict(list)
    bridge_adj: dict[str, set[str]] = defaultdict(set)
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or cid in isolator_cids:
            continue
        role = roles.get(cid, "")
        if role not in ("resistor", "ferrite_bead", "inductor", "testpoint_or_jumper"):
            continue
        pmap = comp_pins.get(cid, {})
        nets = [n.strip() for n in pmap.values() if n and n.strip()]
        if len(nets) != 2 or not (is_ground_net_name(nets[0]) and is_ground_net_name(nets[1])):
            continue
        u0, u1 = nets[0].upper(), nets[1].upper()
        if u0 == u1:
            continue
        if role == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None and rv > 20.0:
                continue
        pkey = (min(u0, u1), max(u0, u1))
        pair_bridges[pkey].append((cid, role, comp.x, comp.y))
        bridge_adj[u0].add(u1)
        bridge_adj[u1].add(u0)

    # Determine which ground domain pairs exchange non-isolated electrical signals (or share a non-isolator IC)
    coupled_domain_pairs: dict[tuple[str, str], list[str]] = defaultdict(list)  # pair -> sample signal/IC evidence
    for cid, gs in comp_gnds.items():
        if len(gs) >= 2 and cid not in isolator_cids and roles.get(cid) in ("ic", "ldo", "dcdc"):
            g_sorted = sorted(gs)
            des = doc.components[cid].designator or cid
            for i in range(len(g_sorted)):
                for j in range(i + 1, len(g_sorted)):
                    coupled_domain_pairs[(g_sorted[i], g_sorted[j])].append(f"芯片{des}")

    for net_name, cids in net_to_comps.items():
        if not net_name or is_ground_net_name(net_name) or _is_power_net(net_name):
            continue
        non_iso = [c for c in cids if c not in isolator_cids and comp_gnds.get(c)]
        doms_on_net = sorted({g for c in non_iso for g in comp_gnds[c]})
        if len(doms_on_net) >= 2:
            for i in range(len(doms_on_net)):
                for j in range(i + 1, len(doms_on_net)):
                    ev_list = coupled_domain_pairs[(doms_on_net[i], doms_on_net[j])]
                    if len(ev_list) < 5 and net_name not in ev_list:
                        ev_list.append(net_name)

    # Rule A & Rule B on bridged pairs
    for (u_a, u_b), blist in sorted(pair_bridges.items()):
        disp_a, disp_b = gnd_domains.get(u_a, u_a), gnd_domains.get(u_b, u_b)
        # Rule A: Ferrite bead / inductor bridging AGND<->DGND when signals cross between domains!
        beads = [it for it in blist if it[1] in ("ferrite_bead", "inductor")]
        low_z_bridges = [it for it in blist if it[1] in ("resistor", "testpoint_or_jumper")]
        coupling_ev = coupled_domain_pairs.get((u_a, u_b), [])
        if beads and not low_z_bridges and coupling_ev:
            b_cid, _, bx, by = beads[0]
            b_des = doc.components[b_cid].designator or b_cid
            issues.append(
                GroundingSiIssue(
                    code="GROUND_SPLIT_FERRITE_BEAD_TRAP",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="emc_grounding",
                    message=(
                        f"数模分地磁珠高频地弹陷阱：地网络 '{disp_a}' 与 '{disp_b}' 之间存在跨区信号/芯片耦合 ({coupling_ev[:4]})，"
                        f"却使用高频高阻磁珠/电感 {b_des} 跨接！快速数字边沿的高频回流（10~300MHz）会被磁珠阻断，"
                        f"引发严重共模地弹压差 ΔV=L·di/dt 与辐射超标（建议改用 0Ω 电阻单点宽铜桥接，或改用统一完整地平面+物理分区）"
                    ),
                    designators=[b_des],
                    net_name=disp_a,
                    location_mil=(round(bx, 1), round(by, 1)),
                    metrics={"domain_a": disp_a, "domain_b": disp_b, "coupled_signals": coupling_ev[:5]},
                )
            )

        # Rule B: Multiple distant bridges (> 300 mil apart) defeating single-point star grounding!
        if len(blist) >= 2:
            max_d = 0.0
            pair_far = (blist[0], blist[1])
            for i in range(len(blist)):
                for j in range(i + 1, len(blist)):
                    d_ij = math.hypot(blist[i][2] - blist[j][2], blist[i][3] - blist[j][3])
                    if d_ij > max_d:
                        max_d = d_ij
                        pair_far = (blist[i], blist[j])
            if max_d > 300.0:
                des_all = [doc.components[it[0]].designator or it[0] for it in blist]
                issues.append(
                    GroundingSiIssue(
                        code="SPLIT_GROUND_MULTI_POINT_LOOP",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="emc_grounding",
                        message=(
                            f"单点分地失效（形成低频地环路）：分地网络 '{disp_a}' 与 '{disp_b}' 在相距 {max_d:.0f} mil "
                            f"({max_d * MIL_TO_MM:.1f} mm) 的多处器件 {des_all} 同时跨接导通，破坏了单点星型接地并构成大面积共阻抗地环路！"
                        ),
                        designators=des_all,
                        net_name=disp_a,
                        location_mil=(round(pair_far[0][2], 1), round(pair_far[0][3], 1)),
                        metrics={"bridge_distance_mil": round(max_d, 1), "bridges": des_all},
                    )
                )

    # Rule C: Unbridged floating split grounds that directly exchange non-isolated electrical signals
    def _domains_connected(start_u: str, goal_u: str) -> bool:
        seen = {start_u}
        stack = [start_u]
        while stack:
            cur = stack.pop()
            if cur == goal_u:
                return True
            for nxt in bridge_adj.get(cur, ()):
                if nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        return False

    for (u_a, u_b), ev in sorted(coupled_domain_pairs.items()):
        if not ev or _domains_connected(u_a, u_b):
            continue
        disp_a, disp_b = gnd_domains.get(u_a, u_a), gnd_domains.get(u_b, u_b)
        issues.append(
            GroundingSiIssue(
                code="SPLIT_GROUND_UNBRIDGED_FLOATING",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="emc_grounding",
                message=(
                    f"分地网络悬空失参危险：'{disp_a}' 与 '{disp_b}' 之间存在非隔离信号耦合 ({ev[:4]})，"
                    f"但全板未检测到任何跨接它们的 0Ω 电阻/单点桥接器件！两地电位悬空漂移会导致信号参考丢失甚至损坏芯片引脚！"
                ),
                net_name=disp_a,
                metrics={"domain_a": disp_a, "domain_b": disp_b, "coupled_signals": ev[:5]},
            )
        )

    for (u_a, u_b), iso_recs in sorted(iso_boundaries.items()):
        if not iso_recs or _domains_connected(u_a, u_b) or coupled_domain_pairs.get((u_a, u_b)):
            continue
        disp_a, disp_b = gnd_domains.get(u_a, u_a), gnd_domains.get(u_b, u_b)
        iso_des = [r["designator"] for r in iso_recs]
        issues.append(GroundingSiIssue(
            code=RULE_ISOLATED_GROUND_BOUNDARY, severity="INFO", confidence="CONFIRMED", category="emc_grounding",
            message=f"检测到电气隔离边界（隔离器件 {', '.join(iso_des)}），地网络 '{disp_a}' 与 '{disp_b}' 由隔离器件跨接，请保持原副边地网独立并复核爬电距离与电气间隙。",
            designators=iso_des, net_name=disp_a, location_mil=iso_recs[0].get("location_mil"),
            metrics={"domain_a": disp_a, "domain_b": disp_b, "isolators": iso_des, "isolation_kinds": sorted({r["kind"] for r in iso_recs})},
        ))

    # Rule D: Signal trace crossing an AGND <-> DGND/PGND split moat far from the single-point bridge (> 180 mil)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    domains_by_layer: dict[int, dict[str, Any]] = {}
    for lid in copper_layers:
        dmap = build_layer_ground_domains(doc, lid)
        if len(dmap) >= 2:
            domains_by_layer[lid] = dmap
    if not domains_by_layer:
        return issues

    all_bridge_pts: dict[tuple[str, str], list[tuple[str, float, float]]] = {
        pk: [(doc.components[cid].designator or cid, x, y) for cid, _, x, y in bl]
        for pk, bl in pair_bridges.items()
    }

    flagged_moat_nets: set[str] = set()
    for ln in list(doc.lines.values()) + list(doc.arcs.values()):
        net = ln.net_name
        if not net or net in flagged_moat_nets or is_ground_net_name(net) or _is_power_net(net):
            continue
        ls = arc_to_linestring(ln) if isinstance(ln, ArcPrimitive) else LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if ls.length < 25.0:
            continue
        # Check adjacent reference layer(s)
        if ln.layer_id in copper_layers:
            idx_l = copper_layers.index(ln.layer_id)
            cand_refs = [copper_layers[i] for i in (idx_l - 1, idx_l + 1) if 0 <= i < len(copper_layers)]
        else:
            cand_refs = copper_layers
        for rlid in cand_refs:
            dom_map = domains_by_layer.get(rlid, {})
            if len(dom_map) < 2:
                continue
            touched_doms: list[tuple[str, Any]] = []
            for dname, dpoly in dom_map.items():
                inter = ls.intersection(dpoly)
                if not inter.is_empty and inter.length >= 6.0:
                    touched_doms.append((dname, inter))
            if len(touched_doms) < 2:
                continue
            d1_name, inter1 = touched_doms[0]
            d2_name, inter2 = touched_doms[1]
            u1, u2 = d1_name.upper(), d2_name.upper()
            pkey = (min(u1, u2), max(u1, u2))
            c1 = inter1.centroid
            c2 = inter2.centroid
            mx, my = 0.5 * (c1.x + c2.x), 0.5 * (c1.y + c2.y)
            bpts = all_bridge_pts.get(pkey, [])
            if bpts:
                nearest_b, bx, by = min(bpts, key=lambda it: math.hypot(it[1] - mx, it[2] - my))
                b_dist = math.hypot(bx - mx, by - my)
            else:
                nearest_b, b_dist = "(无桥接器)", float("inf")

            if b_dist > 180.0:
                flagged_moat_nets.add(net)
                detour_txt = f"距单点桥接器件 {nearest_b} 达 {b_dist:.0f} mil ({b_dist * MIL_TO_MM:.1f} mm)" if math.isfinite(b_dist) else "且两地之间无桥接点"
                issues.append(
                    GroundingSiIssue(
                        code="SIGNAL_CROSSES_SPLIT_GROUND_MOAT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="emc_grounding",
                        message=(
                            f"信号跨分地沟槽违规：走线 '{net}' 在参考层 L{rlid} ({mx:.1f}, {my:.1f}) mil 处直接横跨了 "
                            f"'{d1_name}' ↔ '{d2_name}' 分地割槽（{detour_txt}），高频镜像回流被割槽切断被迫绕大圈，"
                            f"形成强辐射环路天线！所有跨区信号必须紧贴单点桥接电阻上方走线"
                        ),
                        designators=[nearest_b] if math.isfinite(b_dist) else [],
                        net_name=net,
                        location_mil=(round(mx, 1), round(my, 1)),
                        metrics={"domain_a": d1_name, "domain_b": d2_name, "bridge_distance_mil": round(b_dist, 1) if math.isfinite(b_dist) else None},
                    )
                )
                break

    return issues


# ---------------------------------------------------------------------------
# 3. Single-Ended High-Speed Reference Plane Split & Via Return-Path Audit
# ---------------------------------------------------------------------------
def _select_single_ended_hs_nets(doc: PcbDocument) -> list[str]:
    """Identify single-ended high-speed clock/synchronous bus nets (excluding diff pairs & slow control lines)."""
    all_nets: set[str] = set()
    for ln in doc.lines.values():
        if ln.net_name:
            all_nets.add(ln.net_name)
    for ar in doc.arcs.values():
        if ar.net_name:
            all_nets.add(ar.net_name)

    selected: list[str] = []
    for net in sorted(all_nets):
        u = net.strip().upper()
        if not u or is_ground_net_name(u) or _is_power_net(u):
            continue
        if any(ex in u for ex in SLOW_OR_DIFF_EXCLUDE):
            continue
        # Exclude obvious differential pairs (_P/_N, +/-, DP/DM) which are audited by analyze_diff_pair
        if u.endswith(("_P", "_N", "+", "-", "DP", "DM")) or "USB_D" in u or "USB-" in u or "USB+" in u:
            continue
        explicit_hs = str(doc.net_types.get(net, "")).strip().upper() == "HIGH SPEED"
        token_hs = any(tok in u for tok in HS_SINGLE_ENDED_TOKENS) or u.endswith(HS_CLK_SUFFIXES)
        if explicit_hs or token_hs:
            selected.append(net)
    return selected


def _primary_adjacent_ref_layer(doc: PcbDocument, sig_layer: int, copper_layers: list[int]) -> int | None:
    """Return the closest adjacent copper layer to `sig_layer` in physical stack order."""
    if len(copper_layers) < 2 or sig_layer not in copper_layers:
        return None
    idx = copper_layers.index(sig_layer)
    if idx == 0:
        return copper_layers[1]
    if idx == len(copper_layers) - 1:
        return copper_layers[-2]
    # Inner signal layer: sum physical dielectric thickness_mil from LAYER_PHYS between copper layers when available
    up_l = copper_layers[idx - 1]
    dn_l = copper_layers[idx + 1]
    if sig_layer in doc.layer_phys and up_l in doc.layer_phys and dn_l in doc.layer_phys:
        z_up = doc.layer_phys[up_l].z_index
        z_s = doc.layer_phys[sig_layer].z_index
        z_dn = doc.layer_phys[dn_l].z_index
        d_up = sum(
            lp.thickness_mil
            for lp in doc.layer_phys.values()
            if min(z_up, z_s) < lp.z_index < max(z_up, z_s) and lp.thickness_mil > 0
        )
        d_dn = sum(
            lp.thickness_mil
            for lp in doc.layer_phys.values()
            if min(z_s, z_dn) < lp.z_index < max(z_s, z_dn) and lp.thickness_mil > 0
        )
        if d_up > 0 and d_dn > 0:
            return dn_l if d_dn < d_up else up_l
        if abs(z_s - z_dn) < abs(z_s - z_up):
            return dn_l
    return up_l


def audit_high_speed_return_paths(doc: PcbDocument) -> list[GroundingSiIssue]:
    """Audit single-ended high-speed clock/bus nets for reference-plane splits and layer-transition return vias/caps."""
    issues: list[GroundingSiIssue] = []
    copper_layers = doc.copper_layer_ids() or [1, 2]
    if len(copper_layers) < 2:
        return issues

    hs_nets = _select_single_ended_hs_nets(doc)
    if not hs_nets:
        return issues

    # Build AC reference planes per layer: {layer_id: (union_ac_plane_poly, {net_name: poly})}
    ac_planes_by_layer: dict[int, tuple[Any, dict[str, Any]]] = {}
    any_plane_exists = False
    for lid in copper_layers:
        net_polys: dict[str, Any] = {}
        # All ground domains on lid
        for gname, gpoly in build_layer_ground_domains(doc, lid).items():
            net_polys[gname] = gpoly
        # Large solid power planes (>= 40,000 mil^2 ~ 5mm x 5mm) also serve as AC reference planes
        pwr_names = {
            pr.net_name for pr in doc.pours.values() if pr.layer_id == lid and _is_power_net(pr.net_name)
        } | {
            fl.net_name for fl in doc.fills.values() if fl.layer_id == lid and _is_power_net(fl.net_name)
        }
        for pname in sorted(pwr_names):
            ppoly = build_layer_copper_geometry(doc, lid, pname)
            if not ppoly.is_empty and ppoly.area >= 40000.0:
                net_polys[pname] = ppoly
        union_p = unary_union(list(net_polys.values())) if net_polys else Polygon()
        if not union_p.is_empty:
            any_plane_exists = True
        ac_planes_by_layer[lid] = (union_p, net_polys)

    if not any_plane_exists:
        return issues

    # Pre-index all vias by UPPER net name and all decoupling capacitors (>= 1nF or unvalued) bridging two nets
    vias_by_unet: dict[str, list[tuple[float, float]]] = defaultdict(list)
    all_gnd_via_pts: list[tuple[float, float]] = []
    for v in doc.vias.values():
        if v.net_name:
            vias_by_unet[v.net_name.strip().upper()].append((v.center_x, v.center_y))
            if is_ground_net_name(v.net_name):
                all_gnd_via_pts.append((v.center_x, v.center_y))

    comp_pins, _ = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    stitch_caps_by_pair: dict[tuple[str, str], list[tuple[str, float, float]]] = defaultdict(list)
    for cid, comp in doc.components.items():
        if roles.get(cid) != "capacitor" or is_component_dnp(comp):
            continue
        cv = parse_capacitance_farad(comp)
        if cv is not None and cv < 1.0e-9:
            continue
        nets = [n.strip().upper() for n in comp_pins.get(cid, {}).values() if n and n.strip()]
        if len(nets) == 2 and nets[0] != nets[1]:
            pk = (min(nets[0], nets[1]), max(nets[0], nets[1]))
            stitch_caps_by_pair[pk].append((comp.designator or cid, comp.x, comp.y))

    for net in hs_nets:
        nlines = doc.net_lines(net)
        narcs = doc.net_arcs(net)
        prims: list[LinePrimitive | ArcPrimitive] = list(nlines) + list(narcs)
        tot_len = sum(
            (p.length_mil if isinstance(p, ArcPrimitive) else math.hypot(p.end_x - p.start_x, p.end_y - p.start_y))
            for p in prims
        )
        if tot_len < 120.0:
            continue

        # Exempt normal 28-mil pad/via clearance antipads at trace endpoints
        net_vias = doc.net_vias(net)
        exempt_zones = [Point(p.center_x, p.center_y).buffer(28.0) for p in doc.pads.values() if p.net_name == net] + [
            Point(v.center_x, v.center_y).buffer(28.0) for v in net_vias
        ]
        exempt_union = unary_union(exempt_zones) if exempt_zones else Polygon()

        # 3A. Reference Plane Completeness & Split Crossing under High-Speed Net
        worst_gap_len = 0.0
        total_uncov_mil = 0.0
        worst_loc: tuple[float, float] | None = None
        worst_ref_lid = 0
        for p in prims:
            ref_lid = _primary_adjacent_ref_layer(doc, p.layer_id, copper_layers)
            if ref_lid is None:
                continue
            ref_union, _ = ac_planes_by_layer.get(ref_lid, (Polygon(), {}))
            ls = arc_to_linestring(p) if isinstance(p, ArcPrimitive) else LineString([(p.start_x, p.start_y), (p.end_x, p.end_y)])
            if not exempt_union.is_empty:
                ls = ls.difference(exempt_union)
            if ls.is_empty or ls.length < 10.0:
                continue
            uncov = ls if ref_union.is_empty else ls.difference(ref_union)
            if uncov.is_empty or uncov.length <= 15.0:
                continue
            parts = [uncov] if isinstance(uncov, LineString) else list(getattr(uncov, "geoms", []))
            for gp in parts:
                if gp.length > 35.0:
                    total_uncov_mil += gp.length
                    if gp.length > worst_gap_len:
                        worst_gap_len = gp.length
                        c_pt = gp.centroid
                        worst_loc = (round(c_pt.x, 1), round(c_pt.y, 1))
                        worst_ref_lid = ref_lid

        if worst_gap_len >= 45.0 and worst_loc is not None:
            issues.append(
                GroundingSiIssue(
                    code="HS_SIGNAL_REF_PLANE_SPLIT",
                    severity="CRITICAL" if total_uncov_mil >= 150.0 else "WARNING",
                    confidence="CONFIRMED",
                    category="si_return_path",
                    message=(
                        f"高速信号参考平面跨分割/缺失：时钟或高速线 '{net}' 在紧邻参考层 L{worst_ref_lid} 正下方出现 "
                        f"{total_uncov_mil:.0f} mil ({total_uncov_mil * MIL_TO_MM:.1f} mm，单段最大缺口 {worst_gap_len:.0f} mil) "
                        f"参考平面空洞/割槽 @ {worst_loc} mil！高频镜像回流被迫绕行会产生强烈地弹串扰与辐射发射"
                    ),
                    net_name=net,
                    location_mil=worst_loc,
                    metrics={
                        "ref_layer": worst_ref_lid,
                        "total_uncovered_mil": round(total_uncov_mil, 1),
                        "max_gap_mil": round(worst_gap_len, 1),
                    },
                )
            )

        # 3B. Layer-Transition Via Return-Path Audit (GND<->GND Return Via vs GND<->PWR Stitching Cap!)
        for sv in net_vias:
            vpt = Point(sv.center_x, sv.center_y)
            touched_sig_layers = sorted(
                {
                    p.layer_id
                    for p in prims
                    if (
                        arc_to_linestring(p)
                        if isinstance(p, ArcPrimitive)
                        else LineString([(p.start_x, p.start_y), (p.end_x, p.end_y)])
                    ).distance(vpt)
                    <= max(sv.via_diameter, 24.0)
                }
            )
            if len(touched_sig_layers) < 2:
                continue
            la, lb = touched_sig_layers[0], touched_sig_layers[-1]
            ra = _primary_adjacent_ref_layer(doc, la, copper_layers)
            rb = _primary_adjacent_ref_layer(doc, lb, copper_layers)
            if ra is None or rb is None or ra == rb:
                continue

            probe_disc = vpt.buffer(35.0)
            _, polys_a = ac_planes_by_layer.get(ra, (Polygon(), {}))
            _, polys_b = ac_planes_by_layer.get(rb, (Polygon(), {}))
            net_a = next((n for n, pl in polys_a.items() if pl.intersects(probe_disc)), "")
            net_b = next((n for n, pl in polys_b.items() if pl.intersects(probe_disc)), "")
            if not net_a or not net_b:
                continue

            ua, ub = net_a.upper(), net_b.upper()
            vloc = (round(sv.center_x, 1), round(sv.center_y, 1))
            if ua == ub and is_ground_net_name(ua):
                cand_vias = vias_by_unet.get(ua, []) or all_gnd_via_pts
                d_ret = min((math.hypot(vx - sv.center_x, vy - sv.center_y) for vx, vy in cand_vias), default=float("inf"))
                if d_ret > 90.0:
                    near_txt = f"{d_ret:.0f} mil" if math.isfinite(d_ret) else "全板无同网地孔"
                    issues.append(
                        GroundingSiIssue(
                            code="HS_VIA_MISSING_RETURN_VIA",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="si_return_path",
                            message=(
                                f"高速信号换层缺伴随回流地过孔：'{net}' 在 {vloc} mil 处由 L{la}(参考 L{ra}:{net_a}) "
                                f"换层至 L{lb}(参考 L{rb}:{net_b})，周围 90 mil 内无 '{net_a}' 回流地过孔（最近距离: {near_txt}），"
                                f"无法将上下两层参考地平面就近接通！"
                            ),
                            net_name=net,
                            location_mil=vloc,
                            metrics={"nearest_return_via_mil": round(d_ret, 1) if math.isfinite(d_ret) else None, "ref_net": net_a},
                        )
                    )
            elif ua != ub:
                # Reference plane switches net across layers (e.g. L2=GND -> L3=3V3 power plane!) -> needs nearby stitching decoupling cap!
                pk = (min(ua, ub), max(ua, ub))
                cand_caps = stitch_caps_by_pair.get(pk, [])
                if cand_caps:
                    near_c, cx, cy = min(cand_caps, key=lambda it: math.hypot(it[1] - sv.center_x, it[2] - sv.center_y))
                    d_cap = math.hypot(cx - sv.center_x, cy - sv.center_y)
                else:
                    near_c, d_cap = "", float("inf")

                if d_cap > 180.0:
                    cap_txt = f"最近电容 {near_c} 远在 {d_cap:.0f} mil 外" if near_c else f"无跨接 '{net_a}↔{net_b}' 的退耦电容"
                    issues.append(
                        GroundingSiIssue(
                            code="HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="si_return_path",
                            message=(
                                f"高速信号换层切换异网参考面缺回流电容：'{net}' 在 {vloc} mil 处由 L{la}(参考 L{ra}:'{net_a}') "
                                f"换层至 L{lb}(参考 L{rb}:'{net_b}')！因两参考层网络不同，打地过孔无效，高频位移回流必须经退耦电容跨接，"
                                f"但周围 180 mil 内{cap_txt}，建议在换层孔旁就近放置 10nF~100nF 高频缝合电容"
                            ),
                            designators=[near_c] if near_c else [],
                            net_name=net,
                            location_mil=vloc,
                            metrics={
                                "ref_a": f"L{ra}:{net_a}",
                                "ref_b": f"L{rb}:{net_b}",
                                "nearest_stitch_cap_mil": round(d_cap, 1) if math.isfinite(d_cap) else None,
                            },
                        )
                    )

    return issues


# ---------------------------------------------------------------------------
# 4. Ground-Plane Integrity Audit (Duplicate Overlapping Pours & Stitching Vias)
# ---------------------------------------------------------------------------
def _natural_pour_sort_key(label: str) -> list[tuple[int, int | str]]:
    """Sort pour names naturally so POUR2 precedes POUR12."""
    parts = re.split(r"(\d+)", label.strip().upper())
    return [(0, int(p)) if p.isdigit() else (1, p) for p in parts if p]


def _native_drc_connection_clean(native_drc: dict[str, Any] | Any | None) -> bool:
    """Return True iff EasyEDA native DRC ran and reported zero connection / unrouted / incomplete net errors."""
    if native_drc is None:
        return False
    is_d = isinstance(native_drc, dict)
    if not (bool(native_drc.get("ran", False)) if is_d else bool(getattr(native_drc, "ran", False))):
        return False
    by_cat = native_drc.get("by_category") if is_d else getattr(native_drc, "by_category", None)
    if not isinstance(by_cat, dict):
        return False
    passed = bool(native_drc.get("passed", False)) if is_d else bool(getattr(native_drc, "passed", False))
    total_leaf = int((native_drc.get("total_leaf_errors", 0) if is_d else getattr(native_drc, "total_leaf_errors", 0)) or 0)
    categorized_total = sum(int(v or 0) for v in by_cat.values())
    # Never treat an uncategorized failed DRC (e.g. boolean-only failure with by_category={}) as connection-clean
    if not passed and (categorized_total <= 0 or (total_leaf > 0 and categorized_total < total_leaf)):
        return False
    for k in ("Connection Error", "Unrouted Net", "Incomplete Net", "Ratline Error", "Net Open"):
        if int(by_cat.get(k, 0) or 0) != 0:
            return False
    for k, v in by_cat.items():
        ku = str(k).strip().lower()
        if int(v or 0) != 0 and any(
            t in ku
            for t in (
                "connection error",
                "unrouted",
                "incomplete net",
                "incomplete connection",
                "incomplete",
                "ratline",
                "net open",
                "open net",
                "open error",
                "未连接",
                "飞线",
                "连线",
                "开路",
                "断开",
            )
        ):
            return False
    return True


def reconcile_unrouted_findings_with_native_drc(
    report_or_findings: Any,
    native_drc: dict[str, Any] | Any | None,
    out_of_outline_designators: set[str] | list[str] | tuple[str, ...] | None = None,
) -> Any:
    """Downgrade offline `UNROUTED_NET` to `INFO` + `NEEDS_MANUAL_CHECK` when native DRC confirms 0 Connection Errors
    and none of the net's components sit outside the board outline.

    Accepts a `PreflightReport`, a serialized report `dict`, or a `list` of findings (`PreflightFinding` / `dict`).
    """
    if not _native_drc_connection_clean(native_drc):
        return report_or_findings

    is_report_obj = hasattr(report_or_findings, "findings") and hasattr(report_or_findings, "bringup_ready")
    is_report_dict = isinstance(report_or_findings, dict) and "findings" in report_or_findings
    findings = (
        report_or_findings.findings
        if is_report_obj
        else (report_or_findings.get("findings") or [])
        if is_report_dict
        else report_or_findings
    )
    out_upper = {str(d).strip().upper() for d in (out_of_outline_designators or ()) if str(d).strip()}
    for f in findings:
        f_code = f.get("code") if isinstance(f, dict) else getattr(f, "code", "")
        if f_code == "COMPONENT_OUTSIDE_BOARD_OUTLINE":
            f_des_list = f.get("designators") if isinstance(f, dict) else getattr(f, "designators", ())
            out_upper.update(str(d).strip().upper() for d in (f_des_list or ()) if str(d).strip())

    note = " [官方原生 DRC 交叉复核：Connection Error=0，离线铜皮连通图差异已降级为 INFO，建议人工复核]"
    for f in findings:
        is_d = isinstance(f, dict)
        code = f.get("code") if is_d else getattr(f, "code", "")
        sev = f.get("severity") if is_d else getattr(f, "severity", "")
        if code != "UNROUTED_NET" or sev != "CRITICAL":
            continue
        des_list = (f.get("designators") if is_d else getattr(f, "designators", ())) or ()
        if {str(d).strip().upper() for d in des_list if str(d).strip()} & out_upper:
            continue
        if is_d:
            f["severity"] = "INFO"
            f["confidence"] = "NEEDS_MANUAL_CHECK"
            metrics_d = f.get("metrics") if isinstance(f.get("metrics"), dict) else {}
            metrics_d["drc_cross_verified"] = True
            f["metrics"] = metrics_d
            if "官方原生 DRC" not in str(f.get("message") or ""):
                f["message"] = str(f.get("message") or "") + note
        else:
            f.severity = "INFO"
            f.confidence = "NEEDS_MANUAL_CHECK"
            f.metrics["drc_cross_verified"] = True
            if "官方原生 DRC" not in f.message:
                f.message += note

    if is_report_obj:
        report_or_findings.confirmed_critical_count = sum(
            1 for f in findings if f.severity == "CRITICAL" and f.confidence == "CONFIRMED"
        )
        report_or_findings.needs_manual_check_count = sum(
            1 for f in findings if f.confidence == "NEEDS_MANUAL_CHECK"
        )
        report_or_findings.unrouted_net_count = sum(
            1 for f in findings if f.category == "connectivity" and f.severity != "INFO"
        )
        report_or_findings.bringup_ready = report_or_findings.confirmed_critical_count == 0
    elif is_report_dict:
        crit_cnt = sum(
            1
            for f in findings
            if (f.get("severity") if isinstance(f, dict) else f.severity) == "CRITICAL"
            and (f.get("confidence") if isinstance(f, dict) else f.confidence) == "CONFIRMED"
        )
        report_or_findings["confirmed_critical_count"] = crit_cnt
        report_or_findings["needs_manual_check_count"] = sum(
            1 for f in findings if (f.get("confidence") if isinstance(f, dict) else f.confidence) == "NEEDS_MANUAL_CHECK"
        )
        report_or_findings["unrouted_net_count"] = sum(
            1
            for f in findings
            if (f.get("category") if isinstance(f, dict) else f.category) == "connectivity"
            and (f.get("severity") if isinstance(f, dict) else f.severity) != "INFO"
        )
        report_or_findings["bringup_ready"] = crit_cnt == 0
    return report_or_findings


def audit_ground_plane_integrity(doc: PcbDocument) -> list[GroundingSiIssue]:
    """Audit copper-pour stacking duplication and multi-layer ground-plane stitching vias.

    Rule A (`DUPLICATE_OVERLAPPING_POUR`, WARNING):
      Flags copper layers carrying >= 2 heavily overlapping pours on the same net
      (`intersection.area / min(a.area, b.area) >= 0.80`), noting oversized outlines (`> 1.20 * board_area`).
    Rule B (`GND_PLANES_NO_STITCHING_VIAS`, WARNING):
      Flags boards where >= 2 copper layers have substantial ground copper
      (`area >= 0.30 * board_area` AND `>= 100,000 mil²`) yet total GND vias == 0.
    """
    issues: list[GroundingSiIssue] = []
    copper_layers = doc.copper_layer_ids() or [1, 2]
    copper_layer_set = set(copper_layers)

    board_poly = build_board_outline_polygon(doc)
    board_area = float(board_poly.area) if (board_poly is not None and not board_poly.is_empty) else 0.0

    # --- Rule A: DUPLICATE_OVERLAPPING_POUR ---
    pours_by_layer_net: dict[tuple[int, str], list[tuple[str, str, Polygon, float]]] = defaultdict(list)
    for pid, pr in doc.pours.items():
        net_disp = (pr.net_name or "").strip()
        if not net_disp or pr.layer_id not in copper_layer_set:
            continue
        pg = parse_complex_polygon(pr.path)
        if pg is None or pg.is_empty:
            continue
        if not pg.is_valid:
            try:
                pg = pg.buffer(0)
            except (GEOSException, ValueError):
                continue
        if pg.is_empty or pg.area < 1000.0:
            continue
        label = (pr.name or pid).strip()
        pours_by_layer_net[(pr.layer_id, net_disp.upper())].append((label, net_disp, pg, float(pg.area)))

    for (lid, _unet), items in sorted(pours_by_layer_net.items()):
        if len(items) < 2:
            continue
        bounds_list = [it[2].bounds for it in items]
        ov_indices: set[int] = set()
        max_ov_ratio = 0.0
        for i in range(len(items)):
            bi = bounds_list[i]
            pg_i, area_i = items[i][2], items[i][3]
            for j in range(i + 1, len(items)):
                bj = bounds_list[j]
                if bi[2] < bj[0] or bj[2] < bi[0] or bi[3] < bj[1] or bj[3] < bi[1]:
                    continue
                pg_j, area_j = items[j][2], items[j][3]
                try:
                    if not pg_i.intersects(pg_j):
                        continue
                    ov_area = float(pg_i.intersection(pg_j).area)
                except (GEOSException, ValueError):
                    continue
                ratio = ov_area / max(min(area_i, area_j), 1.0)
                union_area = max(area_i + area_j - ov_area, 1.0)
                iou = ov_area / union_area
                # Require mutual overlap (IoU >= 0.50) in addition to >= 80% containment so small intentional
                # nested thermal/shield pours inside a full-board GND plane are not flagged as stacked duplicates.
                if ratio >= 0.80 and iou >= 0.50:
                    ov_indices.add(i)
                    ov_indices.add(j)
                    if ratio > max_ov_ratio:
                        max_ov_ratio = ratio

        if not ov_indices:
            continue

        ov_items = sorted((items[idx] for idx in ov_indices), key=lambda it: _natural_pour_sort_key(it[0]))
        ov_names = [it[0] for it in ov_items]
        display_net = ov_items[0][1]
        oversized_names = [
            it[0] for it in ov_items if board_area > 0.0 and it[3] > 1.20 * board_area
        ]
        max_board_ratio = (
            max((it[3] / board_area for it in ov_items), default=0.0) if board_area > 0.0 else 0.0
        )
        c_pt = ov_items[0][2].centroid
        oversized_note = ""
        if oversized_names:
            oversized_note = (
                f"；且外框严重超出板框范围（最大达板面积 {max_board_ratio * 100:.0f}% > 120%："
                f"{'/'.join(oversized_names)}）"
            )
        issues.append(
            GroundingSiIssue(
                code="DUPLICATE_OVERLAPPING_POUR",
                severity="WARNING",
                confidence="CONFIRMED",
                category="emc_grounding",
                message=(
                    f"同层重复叠铜警告：L{lid} 层网络 '{display_net}' 存在 {len(ov_names)} 个高度重叠的重复铺铜区 "
                    f"({'/'.join(ov_names)}，最高重叠率 {max_ov_ratio * 100:.0f}%){oversized_note}，"
                    f"易造成铺铜优先级混乱、重铺耗时或孤岛异常，建议删除冗余铺铜并仅保留单个贴合板框内缩的完整铺铜"
                ),
                net_name=display_net,
                location_mil=(round(c_pt.x, 1), round(c_pt.y, 1)),
                metrics={
                    "layer_id": lid,
                    "net_name": display_net,
                    "overlapping_pour_count": len(ov_names),
                    "pour_names": ov_names,
                    "max_overlap_ratio": round(max_ov_ratio, 3),
                    "oversized_pour_names": oversized_names,
                    "max_pour_to_board_ratio": round(max_board_ratio, 2) if board_area > 0.0 else None,
                },
            )
        )

    # --- Rule B: GND_PLANES_NO_STITCHING_VIAS ---
    if board_poly is not None and not board_poly.is_empty and board_area > 0.0 and len(copper_layers) >= 2:
        substantial_gnd_layers: list[tuple[int, float, float]] = []
        for lid in copper_layers:
            ggeom = build_layer_any_ground_geometry(doc, lid)
            if ggeom.is_empty:
                continue
            eff_area = float(ggeom.area)
            if eff_area > board_area:
                try:
                    eff_area = float(ggeom.intersection(board_poly).area)
                except (GEOSException, ValueError):
                    eff_area = min(eff_area, board_area)
            if eff_area >= 0.30 * board_area and eff_area >= 100000.0:
                substantial_gnd_layers.append((lid, round(100.0 * eff_area / board_area, 1), round(eff_area, 1)))

        if len(substantial_gnd_layers) >= 2:
            gnd_via_count = sum(1 for v in doc.vias.values() if is_ground_net_name(v.net_name))
            if gnd_via_count == 0:
                bc = board_poly.centroid
                layer_summary = "、".join(f"L{lid} ({pct:.1f}%)" for lid, pct, _ in substantial_gnd_layers)
                issues.append(
                    GroundingSiIssue(
                        code="GND_PLANES_NO_STITCHING_VIAS",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="emc_grounding",
                        message=(
                            f"多层地平面缺失缝合过孔：{layer_summary} 共 {len(substantial_gnd_layers)} 个铜层均存在大面积地铜，"
                            f"但全板 GND 过孔数为 0！上下/内层地平面仅靠零散插件引脚互连会导致高频回流阻抗升高与腔体谐振，"
                            f"建议按 <= λ/20 或 300~500 mil 网格均匀添加 GND 缝合过孔（并在芯片/连接器地焊盘旁就近打孔）"
                        ),
                        net_name="GND",
                        location_mil=(round(bc.x, 1), round(bc.y, 1)),
                        metrics={
                            "gnd_via_count": 0,
                            "gnd_layers": [lid for lid, _, _ in substantial_gnd_layers],
                            "layer_coverage_pct": {f"L{lid}": pct for lid, pct, _ in substantial_gnd_layers},
                            "board_area_mil2": round(board_area, 1),
                        },
                    )
                )

    return issues
