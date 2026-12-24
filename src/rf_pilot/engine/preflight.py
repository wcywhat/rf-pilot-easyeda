"""Deterministic Pre-Flight Board Bring-Up & Fatal Routing Checker.

Checks whether a PCB can safely power up, boot, and communicate BEFORE or ALONGSIDE
RF/High-Speed electromagnetic optimization — strictly using deterministic netlist,
embedded SYMBOL pin tables, and 2D+layer Shapely copper connectivity (zero LLM guessing):

1. UNROUTED_NET — 2D + multi-layer copper Union-Find across PADs, LINEs, ARCs, VIAs, and POURs
   to catch broken/unrouted traces, missing vias, or isolated GND/power islands.
2. POWER_PIN_HAZARD & LDO_SANITY — power-to-GND shorts, floating IC power pins, LDO input/output caps.
3. DECOUPLING_CAP_AUDIT — Euclidean distance from every active IC power pad to nearest same-net C* pad.
4. CRYSTAL_LAYOUT_AUDIT — crystal trace length (<= 500 mil) and foreign noisy trace intrusion under crystal.
5. INTERFACE_AND_BOOT_SANITY — ESP32/MCU EN/NRST floating/GND check, USB D+/D- swap check, UART TX-TX check.
6. MODULE_ANTENNA_KEEPOUT — onboard PCB-antenna copper/trace intrusion across all layers.

Every finding explicitly labels `confidence`:
- `"CONFIRMED"`: 100% deterministically proven from PCB geometry / netlist / embedded SYMBOL pins.
- `"NEEDS_MANUAL_CHECK"`: Flagged anomaly that requires engineer schematic/intent confirmation.
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely.geometry import LineString, Point, Polygon

from rf_pilot.eprj3.geometry import (
    arc_to_geometry,
    arc_to_linestring,
    build_layer_copper_geometry,
    fill_to_geometry,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument
from .analyzer import audit_module_antenna_keepouts
from .grounding_si import (
    audit_high_speed_return_paths,
    audit_multi_domain_grounding,
    check_out_of_outline_components,
)
from .bus_timing import check_highspeed_bus_timing
from .ir_drop import check_power_ir_drop
from .pi_emc import (
    check_board_edge_radiation,
    check_dcdc_sw_and_hot_loop,
    check_esd_tvs_routing_order,
    check_power_trunk_capacity,
)
from .pmic_audit import check_pmic_and_bga_power
from .rlc_audit import classify_component_role, parse_capacitance_farad, run_rlc_parameter_audit
from .rf_chain import GROUND_NET_EXACT, POWER_PREFIXES, _build_comp_net_maps, _extract_device_name


CONNECTOR_OR_PASSIVE_PREFIXES = (
    "C",
    "R",
    "L",
    "FB",
    "D",
    "LED",
    "Q",
    "SW",
    "KEY",
    "H",
    "P",
    "J",
    "USB",
    "TP",
    "TEST",
    "ANT",
    "RF",
    "M",
    "O",
    "F",
)

LDO_KEYWORDS = ("AMS1117", "LM317", "LM1117", "ME6211", "XC6206", "RT9013", "TLV1117", "AP2112", "HT7333", "LDO")
CRYSTAL_KEYWORDS = ("XTAL", "CRYSTAL", "MHZ", "32.768K", "OSC")


@dataclass
class PreflightFinding:
    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "connectivity" | "power_decoupling" | "clock_crystal" | "boot_interface" | "rf_module_keepout"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


@dataclass
class PreflightReport:
    project_name: str
    has_embedded_symbol_pins: bool
    total_nets_checked: int
    unrouted_net_count: int
    power_decoupling_issue_count: int
    crystal_issue_count: int
    boot_interface_issue_count: int
    module_keepout_issue_count: int
    pi_emc_issue_count: int = 0
    rlc_value_issue_count: int = 0
    hs_bus_timing_issue_count: int = 0
    pmic_power_issue_count: int = 0
    confirmed_critical_count: int = 0
    needs_manual_check_count: int = 0
    bringup_ready: bool = True
    findings: list[PreflightFinding] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _is_gnd(net: str) -> bool:
    u = net.strip().upper()
    return (u in GROUND_NET_EXACT and u != "") or u.endswith("_GND") or u.startswith("GND")


def _is_power_rail(net: str) -> bool:
    u = net.strip().upper()
    if not u or _is_gnd(u):
        return False
    if u.startswith(POWER_PREFIXES):
        return True
    if any(tok in u for tok in ("3V3", "3.3V", "5V", "1V8", "2.5V", "12V", "VCC", "VDD", "VBAT", "VBUS")):
        return True
    return False


def _match_pad_to_comp(doc: PcbDocument) -> dict[str, str]:
    """Map world PadPrimitive.id -> owning ComponentPrimitive.id."""
    pad_to_comp: dict[str, str] = {}
    comp_ids_sorted = sorted(doc.components.keys(), key=len, reverse=True)
    for pid, pad in doc.pads.items():
        matched = None
        for cid in comp_ids_sorted:
            if pid.startswith(cid) and len(pid) > len(cid):
                matched = cid
                break
        if matched is None:
            best_d = 60.0
            for cid, c in doc.components.items():
                d = math.hypot(pad.center_x - c.x, pad.center_y - c.y)
                if d < best_d:
                    best_d = d
                    matched = cid
        if matched is not None:
            pad_to_comp[pid] = matched
    return pad_to_comp


def _check_copper_connectivity(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
    out_of_outline_cids: set[str] | None = None,
) -> tuple[int, list[PreflightFinding]]:
    """Verify 2D + multi-layer physical copper connectivity across all nets with >= 2 pads."""
    findings: list[PreflightFinding] = []
    copper_layers = set(doc.copper_layer_ids() or [1, 2])
    skip_cids = out_of_outline_cids or set()

    pads_by_net: dict[str, list[PadPrimitive]] = {}
    display_net_name: dict[str, str] = {}
    for pad in doc.pads.values():
        if pad.net_name:
            if pad_to_comp.get(pad.id) in skip_cids:
                continue
            ukey = pad.net_name.upper()
            display_net_name.setdefault(ukey, pad.net_name)
            pads_by_net.setdefault(ukey, []).append(pad)

    pours_by_net_layer: dict[tuple[str, int], Any] = {}
    pour_pairs = {(pr.net_name, pr.layer_id) for pr in doc.pours.values() if pr.net_name}
    for net_n, lid in pour_pairs:
        geom = build_layer_copper_geometry(doc, lid, net_n)
        ukey = net_n.upper()
        if (ukey, lid) in pours_by_net_layer:
            pours_by_net_layer[(ukey, lid)] = pours_by_net_layer[(ukey, lid)].union(geom)
        else:
            pours_by_net_layer[(ukey, lid)] = geom

    fills_by_unet: dict[str, list[Any]] = {}
    for fl in doc.fills.values():
        if fl.net_name and fl.layer_id in copper_layers and fl.fill_style in (0, 1, 2):
            fills_by_unet.setdefault(fl.net_name.upper(), []).append(fl)

    lines_by_unet: dict[str, list[Any]] = {}
    for ln in doc.lines.values():
        if ln.net_name:
            lines_by_unet.setdefault(ln.net_name.upper(), []).append(ln)
    arcs_by_unet: dict[str, list[Any]] = {}
    for arc in doc.arcs.values():
        if arc.net_name:
            arcs_by_unet.setdefault(arc.net_name.upper(), []).append(arc)
    vias_by_unet: dict[str, list[Any]] = {}
    for via in doc.vias.values():
        if via.net_name:
            vias_by_unet.setdefault(via.net_name.upper(), []).append(via)

    nets_checked = 0
    for unet, net_pads in sorted(pads_by_net.items()):
        if len(net_pads) < 2:
            continue
        net_name = display_net_name[unet]
        nets_checked += 1

        # Build list of conductive items: (geom, set_of_layers, is_pad_idx_or_None)
        items: list[tuple[Any, set[int], int | None]] = []
        for idx, pad in enumerate(net_pads):
            p_layers = copper_layers if (pad.layer_id == 12 or pad.hole is not None) else {pad.layer_id}
            items.append((pad_to_geometry(pad).buffer(2.0), p_layers, idx))

        for ln in lines_by_unet.get(unet, []):
            items.append((line_to_geometry(ln).buffer(1.5), {ln.layer_id}, None))
        for arc in arcs_by_unet.get(unet, []):
            items.append((arc_to_geometry(arc).buffer(1.5), {arc.layer_id}, None))
        for via in vias_by_unet.get(unet, []):
            items.append((via_to_geometry(via).buffer(2.0), copper_layers, None))
        for fl in fills_by_unet.get(unet, []):
            fgeom = fill_to_geometry(fl)
            if not fgeom.is_empty:
                items.append((fgeom.buffer(2.0), {fl.layer_id}, None))
        for (pn_u, plid), pgeom in pours_by_net_layer.items():
            if pn_u == unet and not pgeom.is_empty:
                # Bridge standard 10-20 mil thermal-relief spoke moat for same-net copper pours
                items.append((pgeom.buffer(22.0), {plid}, None))

        n_items = len(items)
        parent = list(range(n_items))

        def _find(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def _union(a: int, b: int) -> None:
            ra, rb = _find(a), _find(b)
            if ra != rb:
                parent[ra] = rb

        bboxes = [it[0].bounds for it in items]
        for i in range(n_items):
            gi, li, _ = items[i]
            bi = bboxes[i]
            for j in range(i + 1, n_items):
                if _find(i) == _find(j):
                    continue
                _, lj, _ = items[j]
                if not (li & lj):
                    continue
                bj = bboxes[j]
                if bi[2] < bj[0] or bj[2] < bi[0] or bi[3] < bj[1] or bj[3] < bi[1]:
                    continue
                if gi.intersects(items[j][0]):
                    _union(i, j)

        pad_roots: dict[int, list[PadPrimitive]] = {}
        for item_idx, (_, _, pad_idx) in enumerate(items):
            if pad_idx is not None:
                pad_roots.setdefault(_find(item_idx), []).append(net_pads[pad_idx])

        if len(pad_roots) > 1:
            islands = sorted(pad_roots.values(), key=len, reverse=True)
            isolated_sample = islands[-1][0]
            comp_id = pad_to_comp.get(isolated_sample.id, "")
            des = doc.components[comp_id].designator if comp_id in doc.components else isolated_sample.id
            involved_des = sorted(
                {
                    doc.components[pad_to_comp[p.id]].designator
                    for grp in islands
                    for p in grp
                    if p.id in pad_to_comp and pad_to_comp[p.id] in doc.components and doc.components[pad_to_comp[p.id]].designator
                }
            )
            findings.append(
                PreflightFinding(
                    code="UNROUTED_NET",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="connectivity",
                    message=(
                        f"网络 '{net_name}' 存在未连通断路/飞线！板内共 {len(net_pads)} 个焊盘分裂为 {len(islands)} 个互不导通的飞线子网 "
                        f"(例如器件 {des} 焊盘#{isolated_sample.num} @ ({isolated_sample.center_x:.1f}, {isolated_sample.center_y:.1f}) mil 未打过孔或走线连通)"
                    ),
                    designators=involved_des[:8],
                    net_name=net_name,
                    location_mil=(round(isolated_sample.center_x, 1), round(isolated_sample.center_y, 1)),
                    metrics={"total_pads": len(net_pads), "copper_islands": len(islands)},
                )
            )
    return nets_checked, findings


def _check_power_and_decoupling(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[PreflightFinding]:
    """Audit active IC power-pin decoupling capacitor proximity and LDO rail sanity."""
    findings: list[PreflightFinding] = []
    comp_pins, _ = _build_comp_net_maps(doc)

    # Collect valid decoupling capacitor pads (>= 1nF if capacitance is known; exclude pF crystal/RF caps!)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    cap_pads_by_net: dict[str, list[tuple[str, float, float]]] = {}
    any_cap_pads_by_net: dict[str, list[tuple[str, float, float]]] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if not cid or cid not in doc.components or not pad.net_name:
            continue
        if roles.get(cid) == "capacitor" or doc.components[cid].designator.upper().startswith("C"):
            c_obj = doc.components[cid]
            any_cap_pads_by_net.setdefault(pad.net_name, []).append((c_obj.designator, pad.center_x, pad.center_y))
            cv = parse_capacitance_farad(c_obj)
            if cv is None or cv >= 1.0e-9:
                cap_pads_by_net.setdefault(pad.net_name, []).append((c_obj.designator, pad.center_x, pad.center_y))

    # Map (comp_id, pad_num) -> PadPrimitive
    comp_pad_objs: dict[tuple[str, str], PadPrimitive] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if cid and pad.num:
            comp_pad_objs[(cid, pad.num)] = pad

    for cid, comp in doc.components.items():
        des = (comp.designator or cid).strip()
        u_des = des.upper()
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})

        role = roles.get(cid, "other")

        # 1. LDO regulator sanity check
        if role == "ldo" or any(kw in u_dev for kw in LDO_KEYWORDS):
            non_gnd_nets = sorted({n for n in pmap.values() if n and not _is_gnd(n)})
            if len(non_gnd_nets) < 2:
                findings.append(
                    PreflightFinding(
                        code="LDO_RAIL_ANOMALY",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"稳压芯片 {des} ({dev_name}) 非地电源网络不足 2 个 ({non_gnd_nets})，疑似输入/输出短路或漏接",
                        designators=[des],
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
            else:
                for rail in non_gnd_nets:
                    if _is_power_rail(rail) and rail not in any_cap_pads_by_net and doc.pads:
                        findings.append(
                            PreflightFinding(
                                code="LDO_MISSING_CAP",
                                severity="WARNING",
                                confidence="CONFIRMED",
                                category="power_decoupling",
                                message=f"稳压芯片 {des} ({dev_name}) 的电源轨 '{rail}' 未检测到滤波/退耦电容，易导致 LDO 自激振荡",
                                designators=[des],
                                net_name=rail,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            )
                        )

        # 2. Active multi-pin IC decoupling proximity (>= 5 pins, classified as true IC/DCDC — never U5 connector/switch!)
        if len(pmap) < 5 or role not in ("ic", "dcdc"):
            continue

        checked_rails_for_ic: set[str] = set()
        for pnum, net_val in sorted(pmap.items()):
            info = pmeta.get(pnum, {})
            pname = info.get("name", "").upper()
            ptype = info.get("type", "").upper()

            # Check if a dedicated positive supply pin (VDD/VCC/VIN, excluding single-supply VCC-/VEE/VSS!) is floating or shorted to GND
            is_neg_rail_pin = pname in ("VCC-", "VDD-", "VEE", "VSS", "AVSS", "DVSS", "PGND", "AGND", "GND", "V-")
            is_supply_pin_name = (not is_neg_rail_pin) and pname.startswith(
                ("VDD", "VCC", "AVDD", "DVDD", "PVDD", "VBAT", "3V3", "3.3V", "V3", "5V", "VBUS")
            )
            if is_supply_pin_name and not net_val:
                findings.append(
                    PreflightFinding(
                        code="IC_POWER_PIN_FLOATING",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"芯片 {des} ({dev_name}) 电源引脚 #{pnum}({pname}) 未接任何网络（悬空）！",
                        designators=[des],
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
                continue
            if is_supply_pin_name and _is_gnd(net_val):
                findings.append(
                    PreflightFinding(
                        code="IC_POWER_PIN_TIED_TO_GND",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=f"芯片 {des} ({dev_name}) 正电源引脚 #{pnum}({pname}) 被直连到了 '{net_val}'（上电短路/无法供电）！",
                        designators=[des],
                        net_name=net_val,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )
                continue

            if is_neg_rail_pin:
                continue
            # If embedded SYMBOL pin metadata exists, only audit decoupling on true supply pins (not op-amp inputs biased at 2.5V!)
            if pname:
                if not (is_supply_pin_name or ptype == "POWER"):
                    continue
            elif not _is_power_rail(net_val):
                continue
            if not net_val or net_val in checked_rails_for_ic or not doc.pads:
                continue
            checked_rails_for_ic.add(net_val)

            pad_obj = comp_pad_objs.get((cid, pnum))
            px, py = (pad_obj.center_x, pad_obj.center_y) if pad_obj else (comp.x, comp.y)
            cand_caps = cap_pads_by_net.get(net_val, [])
            if not cand_caps:
                # If pF-only caps exist on this rail, rlc_audit emits DECOUPLING_CAP_VALUE_TOO_SMALL instead of duplicating
                if net_val in any_cap_pads_by_net:
                    continue
                findings.append(
                    PreflightFinding(
                        code="MISSING_DECOUPLING_CAP",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="power_decoupling",
                        message=(
                            f"芯片 {des} ({dev_name}) 供电脚 #{pnum}({pname or net_val}) 所在电源轨 '{net_val}' "
                            f"全板未找到任何退耦电容 (C*)"
                        ),
                        designators=[des],
                        net_name=net_val,
                        location_mil=(round(px, 1), round(py, 1)),
                    )
                )
            else:
                nearest_cap, cx, cy = min(cand_caps, key=lambda item: math.hypot(item[1] - px, item[2] - py))
                dist_mil = math.hypot(cx - px, cy - py)
                if dist_mil > 240.0:
                    findings.append(
                        PreflightFinding(
                            code="DECOUPLING_CAP_TOO_FAR",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="power_decoupling",
                            message=(
                                f"芯片 {des} ({dev_name}) 供电脚 #{pnum}({pname or net_val}) 距最近的同网退耦电容 {nearest_cap} "
                                f"达 {dist_mil:.0f} mil ({dist_mil * MIL_TO_MM:.1f} mm > 240 mil 建议上限)，高频退耦效果显著下降"
                            ),
                            designators=[des, nearest_cap],
                            net_name=net_val,
                            location_mil=(round(px, 1), round(py, 1)),
                            metrics={"distance_mil": round(dist_mil, 1), "nearest_cap": nearest_cap},
                        )
                    )
    return findings


def _check_crystal_layout(doc: PcbDocument) -> list[PreflightFinding]:
    """Audit crystal/oscillator components (X*/Y*) for long traces or noisy signal crossings."""
    findings: list[PreflightFinding] = []
    comp_pins, _ = _build_comp_net_maps(doc)

    for cid, comp in doc.components.items():
        if classify_component_role(doc, cid, comp_pins) != "crystal":
            continue
        des = (comp.designator or cid).strip()
        dev_name = _extract_device_name(comp)

        xtal_nets = sorted({n for n in comp_pins.get(cid, {}).values() if n and not _is_gnd(n) and not _is_power_rail(n)})
        for xnet in xtal_nets:
            xlines = doc.net_lines(xnet)
            xarcs = doc.net_arcs(xnet)
            xlen = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in xlines) + sum(
                a.length_mil for a in xarcs
            )
            if xlen > 500.0:
                findings.append(
                    PreflightFinding(
                        code="CRYSTAL_TRACE_TOO_LONG",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="clock_crystal",
                        message=(
                            f"晶振 {des} ({dev_name}) 时钟线 '{xnet}' 总长达 {xlen:.0f} mil ({xlen * MIL_TO_MM:.1f} mm > 500 mil)，"
                            f"易受寄生电容影响导致频偏或起振困难"
                        ),
                        designators=[des],
                        net_name=xnet,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"length_mil": round(xlen, 1)},
                    )
                )

        # Check foreign non-GND traces passing right under the crystal body (radius 60 mil)
        xtal_zone = Point(comp.x, comp.y).buffer(60.0)
        allowed_nets = set(xtal_nets) | {"GND", ""}
        intruders: set[str] = set()
        for ln in doc.lines.values():
            if ln.layer_id == comp.layer_id and ln.net_name not in allowed_nets and not _is_gnd(ln.net_name):
                if LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).intersects(xtal_zone):
                    intruders.add(ln.net_name)
        if intruders:
            findings.append(
                PreflightFinding(
                    code="CRYSTAL_UNDERNEATH_ROUTING",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="clock_crystal",
                    message=f"晶振 {des} ({dev_name}) 本体下方同层穿过了异网信号线 {sorted(intruders)}，易引入时钟抖动与杂散耦合",
                    designators=[des],
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"intruder_nets": sorted(intruders)},
                )
            )
    return findings


def _check_boot_and_interfaces(doc: PcbDocument) -> list[PreflightFinding]:
    """Check MCU/ESP32 EN/NRST boot pins, USB D+/D- pin polarity, and UART TX/RX wiring."""
    findings: list[PreflightFinding] = []
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    if not doc.component_pin_meta:
        return findings

    usb_dp_endpoints: list[tuple[str, str, str]] = []  # (des, pin_name, net)
    usb_dm_endpoints: list[tuple[str, str, str]] = []
    uart_tx_by_net: dict[str, list[tuple[str, str]]] = {}
    typec_cc_nets_by_comp: dict[str, dict[str, str]] = {}  # des -> {CC1: net, CC2: net}

    for cid, comp in doc.components.items():
        des = (comp.designator or cid).strip()
        u_des = des.upper()
        dev_name = _extract_device_name(comp)
        u_dev = dev_name.upper()
        pmeta = doc.component_pin_meta.get(cid, {})
        if not pmeta:
            continue

        role_b = classify_component_role(doc, cid, comp_pins)
        is_active_ic = len(pmeta) >= 6 and role_b in ("ic", "dcdc", "ldo")
        is_usb_conn = "TYPE-C" in u_dev or "USB" in u_des or "USB" in u_dev

        for pnum, info in pmeta.items():
            pname = info.get("name", "").strip().upper()
            net_val = info.get("net", "").strip()
            if not pname:
                continue

            # 1. ESP32 / MCU Enable or Reset pin check
            if is_active_ic and pname in ("EN", "CHIP_PU", "NRST", "RESETN", "RSTN"):
                if not net_val:
                    findings.append(
                        PreflightFinding(
                            code="ENABLE_OR_RESET_FLOATING",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"主控芯片 {des} ({dev_name}) 使能/复位引脚 #{pnum}({pname}) 完全悬空，上电可能无法启动！",
                            designators=[des],
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                elif _is_gnd(net_val):
                    findings.append(
                        PreflightFinding(
                            code="ENABLE_OR_RESET_TIED_LOW",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"主控芯片 {des} ({dev_name}) 低有效复位/高有效使能脚 #{pnum}({pname}) 直连到了 '{net_val}'，芯片将永久处于复位死锁状态！",
                            designators=[des],
                            net_name=net_val,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                else:
                    connected_des = [
                        doc.components[oc].designator.upper()
                        for oc in net_to_comps.get(net_val, set())
                        if oc in doc.components
                    ]
                    has_pullup_r = any(d.startswith("R") for d in connected_des)
                    if not has_pullup_r and "ESP32" in u_dev:
                        findings.append(
                            PreflightFinding(
                                code="ESP32_EN_MISSING_RC_PULLUP",
                                severity="WARNING",
                                confidence="NEEDS_MANUAL_CHECK",
                                category="boot_interface",
                                message=(
                                    f"ESP32 模组 {des} 的使能脚 #{pnum}({pname}, 网络 '{net_val}') 未检测到上拉电阻 R*，"
                                    f"请人工核对原理图是否具备 10kΩ 上拉与 0.1~1uF 延时电容（否则无法自动上电复位）"
                                ),
                                designators=[des],
                                net_name=net_val,
                                location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            )
                        )

            # 2. Collect USB D+ / D- endpoints for polarity cross-check
            if (is_usb_conn or is_active_ic) and net_val:
                if pname in ("DP1", "DP2", "D+", "UD+", "USB_D+", "USBD+", "IO20", "GPIO20"):
                    usb_dp_endpoints.append((des, pname, net_val))
                elif pname in ("DN1", "DN2", "D-", "UD-", "USB_D-", "USBD-", "IO19", "GPIO19"):
                    usb_dm_endpoints.append((des, pname, net_val))

            # 2b. USB Type-C CC1 / CC2 5.1k pull-down check (floating CC1/CC2 -> 0V on C-to-C cable!)
            if is_usb_conn and pname in ("CC1", "CC2", "CC"):
                if not net_val:
                    findings.append(
                        PreflightFinding(
                            code="TYPEC_CC_FLOATING",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=(
                                f"Type-C 接口 {des} 的配置脚 #{pnum}({pname}) 悬空未接 5.1kΩ 下拉电阻！"
                                f"使用双头 Type-C (C-to-C) 数据线接电脑或 PD 充电器时将无法握手供电 (0V 不开机，仅 A-to-C 线有电)"
                            ),
                            designators=[des],
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                elif _is_gnd(net_val):
                    findings.append(
                        PreflightFinding(
                            code="TYPEC_CC_SHORTED_TO_GND",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=f"Type-C 接口 {des} 的 #{pnum}({pname}) 未经 5.1kΩ 电阻直接短接到了 GND，违反 Type-C 规范",
                            designators=[des],
                            net_name=net_val,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        )
                    )
                else:
                    typec_cc_nets_by_comp.setdefault(des, {})[pname] = net_val

            # 3. Collect UART TX output pins on active ICs
            if is_active_ic and net_val and pname in ("TXD", "TX", "TXD0", "U0TXD", "USART1_TX"):
                uart_tx_by_net.setdefault(net_val, []).append((des, pname))

    # Check Type-C CC1 & CC2 shorted together onto a single shared pull-down resistor
    for tc_des, cc_map in typec_cc_nets_by_comp.items():
        if "CC1" in cc_map and "CC2" in cc_map and cc_map["CC1"] == cc_map["CC2"]:
            findings.append(
                PreflightFinding(
                    code="TYPEC_CC1_CC2_SHARED_RESISTOR",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="boot_interface",
                    message=(
                        f"Type-C 接口 {tc_des} 的 CC1 与 CC2 被并接在同一网络 '{cc_map['CC1']}' 共用单颗下拉电阻！"
                        f"普通 C-to-C 线可用，但遇到带 E-Marker 芯片的 5A/100W 快充线会因内部 Ra(1kΩ) 分压导致 PD 充电器拒绝供电 (0V)，规范要求 CC1/CC2 各自独立接 5.1kΩ 到 GND"
                    ),
                    designators=[tc_des],
                    net_name=cc_map["CC1"],
                )
            )

    # Cross-check USB D+ nets vs D- nets (must NEVER intersect!)
    dp_nets = {n: (des, pn) for des, pn, n in usb_dp_endpoints}
    for dm_des, dm_pn, dm_net in usb_dm_endpoints:
        if dm_net in dp_nets:
            dp_des, dp_pn = dp_nets[dm_net]
            if dp_des != dm_des:
                findings.append(
                    PreflightFinding(
                        code="USB_DP_DM_POLARITY_SWAP",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"致命接线错误：USB 正负差分极性接反！{dp_des} 的正极脚 ({dp_pn}) 与 "
                            f"{dm_des} 的负极脚 ({dm_pn}) 连在了同一网络 '{dm_net}' 上，USB 枚举必败！"
                        ),
                        designators=[dp_des, dm_des],
                        net_name=dm_net,
                    )
                )

    # Cross-check UART TX-to-TX direct collision between two active ICs
    for unet, tx_owners in uart_tx_by_net.items():
        distinct_ics = {des for des, _ in tx_owners}
        if len(distinct_ics) >= 2:
            desc = ", ".join(f"{d}.{p}" for d, p in tx_owners)
            findings.append(
                PreflightFinding(
                    code="UART_TX_TO_TX_COLLISION",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="boot_interface",
                    message=(
                        f"串口收发直连冲突：两颗芯片的发送脚 ({desc}) 同时接在同一网络 '{unet}' 上（TX 撞 TX，未交叉接 RX），串口无法通信！"
                    ),
                    designators=sorted(distinct_ics),
                    net_name=unet,
                )
            )
    return findings


_DIFF_PREFIX_RE = re.compile(
    r"^(USB|MIPI|HDMI|LVDS|PCIE|ETH|MDI|CAN|RS485|DIFF|DSI|CSI|SGMII|SATA|DP\d|TX\d?|RX\d?|CLK)",
    re.IGNORECASE,
)
_DIFF_SUFFIX_PAIRS: tuple[tuple[str, str], ...] = (
    ("_D_P", "_D_N"),
    ("_DP", "_DM"),
    ("_D+", "_D-"),
    ("_P", "_N"),
    ("_H", "_L"),
    ("_A", "_B"),
    ("DP", "DM"),
    ("H", "L"),
    ("+", "-"),
)


def discover_differential_pairs(
    doc: PcbDocument,
    *,
    include_unrouted_pads: bool = False,
) -> list[tuple[str, str, float]]:
    """Auto-discover high-speed differential pairs `(pos_net, neg_net, target_zdiff_ohm)` on `doc`.

    When `include_unrouted_pads=False` (default, used during post-routing audits), only scans routed `LINE`/`ARC` nets.
    When `include_unrouted_pads=True` (used by `BoardConstraintSet` before routing), also scans all multi-pad nets in `doc.pads`.
    """
    routed_nets: dict[str, str] = {}
    for ln in doc.lines.values():
        if ln.net_name and ln.layer_id != 11:
            routed_nets.setdefault(ln.net_name.strip().upper(), ln.net_name.strip())
    for ac in doc.arcs.values():
        if ac.net_name and ac.layer_id != 11:
            routed_nets.setdefault(ac.net_name.strip().upper(), ac.net_name.strip())
    if include_unrouted_pads:
        pad_counts: dict[str, int] = {}
        pad_disp: dict[str, str] = {}
        for pad in doc.pads.values():
            if pad.net_name:
                uk = pad.net_name.strip().upper()
                pad_counts[uk] = pad_counts.get(uk, 0) + 1
                pad_disp.setdefault(uk, pad.net_name.strip())
        for uk, cnt in pad_counts.items():
            if cnt >= 2:
                routed_nets.setdefault(uk, pad_disp[uk])

    pairs: list[tuple[str, str, float]] = []
    used: set[str] = set()
    for u_name in sorted(routed_nets.keys()):
        if u_name in used:
            continue
        if is_ground_net_name(u_name) or any(k in u_name for k in ("VCC", "VDD", "VBAT", "VBUS", "3V3", "5V", "12V", "LED", "SW")):
            continue
        for sp, sn in _DIFF_SUFFIX_PAIRS:
            if not u_name.endswith(sp) or len(u_name) <= len(sp):
                continue
            prefix = u_name[: -len(sp)]
            if sp in ("_H", "H"):
                if not re.match(r"^(CAN\d*|RS485\d*|LIN\d*)$", prefix):
                    continue
            elif sp == "_A":
                if not re.match(r"^(RS485\d*|MODBUS\d*)$", prefix):
                    continue
            elif sp in ("+", "-") and not _DIFF_PREFIX_RE.match(prefix):
                continue
            elif sp == "DP" and prefix and not _DIFF_PREFIX_RE.match(prefix):
                continue
            elif sp == "_P" and not _DIFF_PREFIX_RE.match(prefix):
                continue
            cand_n = prefix + sn
            if cand_n in routed_nets and cand_n != u_name and cand_n not in used:
                p_real, n_real = routed_nets[u_name], routed_nets[cand_n]
                if "USB" in prefix or u_name.startswith("USB"):
                    tz = 90.0
                elif "CAN" in prefix or "RS485" in prefix or "MODBUS" in prefix:
                    tz = 120.0
                else:
                    tz = 100.0
                pairs.append((p_real, n_real, tz))
                used.add(u_name)
                used.add(cand_n)
                break
    return pairs


def _check_differential_pairs(doc: PcbDocument) -> list[PreflightFinding]:
    """Audit every auto-discovered differential pair for uncoupled routing, split layers, length skew, and Zdiff."""
    from .diff_pair import analyze_diff_pair

    findings: list[PreflightFinding] = []
    pairs = discover_differential_pairs(doc)
    for pos_net, neg_net, target_zdiff in pairs:
        p_lines = [l for l in doc.lines.values() if l.net_name == pos_net]
        n_lines = [l for l in doc.lines.values() if l.net_name == neg_net]
        p_arcs = [a for a in doc.arcs.values() if a.net_name == pos_net]
        n_arcs = [a for a in doc.arcs.values() if a.net_name == neg_net]
        if (len(p_lines) + len(p_arcs)) == 0 or (len(n_lines) + len(n_arcs)) == 0:
            continue

        # 1. Layer-coupling & pointwise P-to-N edge spacing audit
        p_len_by_layer: dict[int, float] = {}
        n_len_by_layer: dict[int, float] = {}
        for l in p_lines:
            p_len_by_layer[l.layer_id] = p_len_by_layer.get(l.layer_id, 0.0) + math.hypot(l.end_x - l.start_x, l.end_y - l.start_y)
        for a in p_arcs:
            p_len_by_layer[a.layer_id] = p_len_by_layer.get(a.layer_id, 0.0) + a.length_mil
        for l in n_lines:
            n_len_by_layer[l.layer_id] = n_len_by_layer.get(l.layer_id, 0.0) + math.hypot(l.end_x - l.start_x, l.end_y - l.start_y)
        for a in n_arcs:
            n_len_by_layer[a.layer_id] = n_len_by_layer.get(a.layer_id, 0.0) + a.length_mil

        tot_p = sum(p_len_by_layer.values())
        tot_n = sum(n_len_by_layer.values())
        if max(tot_p, tot_n) < 40.0:
            continue

        split_layer_len = sum(
            abs(p_len_by_layer.get(lid, 0.0) - n_len_by_layer.get(lid, 0.0))
            for lid in (set(p_len_by_layer) | set(n_len_by_layer))
        )
        split_layer_pct = 100.0 * split_layer_len / max(tot_p + tot_n, 1.0)

        avg_w = sum(l.width for l in (p_lines + n_lines)) / max(len(p_lines) + len(n_lines), 1)
        sep_limit = max(28.0, 3.5 * avg_w)
        n_geoms_by_layer: dict[int, list[LineString]] = {}
        for nl in n_lines:
            n_geoms_by_layer.setdefault(nl.layer_id, []).append(LineString([(nl.start_x, nl.start_y), (nl.end_x, nl.end_y)]))

        sample_edges: list[float] = []
        uncoupled_len = 0.0
        worst_pt: tuple[float, float] | None = None
        worst_edge = -1.0
        for pl in p_lines:
            seg_len = math.hypot(pl.end_x - pl.start_x, pl.end_y - pl.start_y)
            if seg_len < 1.0:
                continue
            same_n = n_geoms_by_layer.get(pl.layer_id) or []
            p_ls = LineString([(pl.start_x, pl.start_y), (pl.end_x, pl.end_y)])
            n_s = max(1, int(math.ceil(seg_len / 50.0)))
            step_len = seg_len / n_s
            for k in range(n_s):
                pt = p_ls.interpolate((k + 0.5) / n_s, normalized=True)
                if not same_n:
                    d_edge = 999.0
                else:
                    d_ctr = min(pt.distance(ng) for ng in same_n)
                    d_edge = max(0.0, d_ctr - avg_w)
                if d_edge < 900.0:
                    sample_edges.append(d_edge)
                if d_edge > sep_limit:
                    uncoupled_len += step_len
                    if d_edge > worst_edge:
                        worst_edge = d_edge
                        worst_pt = (round(pt.x, 1), round(pt.y, 1))

        uncoupled_pct = 100.0 * uncoupled_len / max(tot_p, 1.0)
        avg_edge = round(sum(sample_edges) / len(sample_edges), 1) if sample_edges else 999.0
        max_edge = round(max(sample_edges), 1) if sample_edges else 999.0

        if uncoupled_pct >= 35.0 or (set(p_len_by_layer) != set(n_len_by_layer) and split_layer_pct >= 20.0):
            sev = "CRITICAL" if (uncoupled_pct >= 60.0 or split_layer_pct >= 30.0) else "WARNING"
            findings.append(
                PreflightFinding(
                    code="DIFF_PAIR_UNCOUPLED",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="high_speed_diff",
                    message=(
                        f"差分对 {pos_net}/{neg_net} 严重解耦分家或跨异层走线："
                        f"同层沿程平均边间距 {avg_edge} mil（最大 {max_edge} mil，超 {sep_limit:.1f} mil 解耦比例 {uncoupled_pct:.0f}%），"
                        f"层分布 P={sorted(p_len_by_layer)} vs N={sorted(n_len_by_layer)}（应同层紧耦合并行布线！）"
                    ),
                    net_name=f"{pos_net}/{neg_net}",
                    location_mil=worst_pt,
                    metrics={
                        "pos_net": pos_net,
                        "neg_net": neg_net,
                        "avg_edge_spacing_mil": avg_edge,
                        "max_edge_spacing_mil": max_edge,
                        "uncoupled_pct": round(uncoupled_pct, 1),
                        "pos_layers": sorted(p_len_by_layer),
                        "neg_layers": sorted(n_len_by_layer),
                    },
                )
            )

        # 2. Intra-pair length skew audit (recommends 45° serpentine length matching!)
        skew_mil = round(abs(tot_p - tot_n), 1)
        if skew_mil > 50.0:
            shorter = pos_net if tot_p < tot_n else neg_net
            sev = "CRITICAL" if skew_mil > 150.0 else "WARNING"
            findings.append(
                PreflightFinding(
                    code="DIFF_PAIR_LENGTH_SKEW",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="high_speed_diff",
                    message=(
                        f"差分对 {pos_net}/{neg_net} 长度严重失配 {skew_mil:.1f} mil ({skew_mil*0.0254:.2f} mm > 50 mil 红线)："
                        f"{pos_net}={tot_p:.1f} mil, {neg_net}={tot_n:.1f} mil，需对较短线 {shorter} 补 45° 蛇形绕等长！"
                    ),
                    net_name=f"{pos_net}/{neg_net}",
                    location_mil=worst_pt,
                    metrics={
                        "pos_net": pos_net,
                        "neg_net": neg_net,
                        "pos_length_mil": round(tot_p, 1),
                        "neg_length_mil": round(tot_n, 1),
                        "skew_mil": skew_mil,
                        "shorter_net": shorter,
                    },
                )
            )

        # 3. Coupled differential impedance audit via Kirschning-Jansen solver
        try:
            dr = analyze_diff_pair(doc, pos_net, neg_net, target_zdiff_ohm=target_zdiff, freq_ghz=0.48)
            if dr.z_diff_error_pct > 15.0 and (dr.stackup_source == "epcb2_layer_phys" or dr.z_diff_error_pct > 25.0):
                sev = "CRITICAL" if dr.z_diff_error_pct > 25.0 else "WARNING"
                findings.append(
                    PreflightFinding(
                        code="DIFF_PAIR_IMPEDANCE_MISMATCH",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="high_speed_diff",
                        message=(
                            f"差分对 {pos_net}/{neg_net} 实测差分阻抗 Zdiff={dr.z_diff_ohm:.1f}Ω "
                            f"(目标 {target_zdiff:.0f}Ω，偏差 {dr.z_diff_error_pct:.1f}% > 15%，"
                            f"推荐紧耦合线宽 {dr.recommended_width_mil:.2f} mil / 间距 {dr.recommended_spacing_mil:.2f} mil)"
                        ),
                        net_name=f"{pos_net}/{neg_net}",
                        location_mil=worst_pt,
                        metrics={
                            "pos_net": pos_net,
                            "neg_net": neg_net,
                            "z_diff_ohm": dr.z_diff_ohm,
                            "target_zdiff_ohm": target_zdiff,
                            "error_pct": dr.z_diff_error_pct,
                            "recommended_width_mil": dr.recommended_width_mil,
                            "recommended_spacing_mil": dr.recommended_spacing_mil,
                        },
                    )
                )
        except Exception:
            pass

    return findings


def designator_text_polygon(attr_data: dict[str, Any]) -> Polygon | None:
    """Compute approximate world-space bounding polygon (mil) of an EasyEDA Pro silkscreen Designator ATTR."""
    if not isinstance(attr_data, dict):
        return None
    val = str(attr_data.get("value") or "").strip()
    if not val:
        return None
    xv, yv = attr_data.get("x"), attr_data.get("y")
    if xv is None or yv is None:
        return None
    try:
        x = float(xv)
        y = float(yv)
        fs = max(20.0, float(attr_data.get("fontSize") or 45.0))
        ang = float(attr_data.get("angle") or 0.0)
    except (TypeError, ValueError):
        return None

    w = max(fs * 0.65, len(val) * fs * 0.60)
    h = fs * 0.92
    origin = str(attr_data.get("origin") or "LEFT_BOTTOM").upper()
    if "CENTER" in origin and "LEFT" not in origin and "RIGHT" not in origin:
        lx0, lx1 = -0.5 * w, 0.5 * w
    elif "RIGHT" in origin:
        lx0, lx1 = -w, 0.0
    else:
        lx0, lx1 = 0.0, w
    if "TOP" in origin:
        ly0, ly1 = -h, 0.0
    elif "MIDDLE" in origin or origin == "CENTER":
        ly0, ly1 = -0.5 * h, 0.5 * h
    else:
        ly0, ly1 = 0.0, h

    rad = math.radians(ang)
    ca, sa = math.cos(rad), math.sin(rad)
    corners = []
    for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1)):
        wx = x + lx * ca - ly * sa
        wy = y + lx * sa + ly * ca
        corners.append((wx, wy))
    poly = Polygon(corners)
    return poly if (not poly.is_empty and poly.is_valid) else None


def _check_silkscreen_and_pour_layout(
    doc: PcbDocument,
    out_of_outline_cids: set[str] | None = None,
) -> list[PreflightFinding]:
    """Deterministic visual/DFM layout referee rules (#77-#79):
    77. SILKSCREEN_OUT_OF_BOARD: visible Designator silkscreen extending outside board outline;
    78. SILKSCREEN_OVERLAP_PAD: visible Designator silkscreen overlapping exposed copper pads;
    79. POUR_COVERAGE_ANOMALY: full-board copper pour missing large pourable regions outside PROHIBIT zones.
    """
    from shapely.ops import unary_union
    from .fixer import _board_bounds_polygon
    from ..eprj3.geometry import pad_to_geometry, parse_complex_polygon

    findings: list[PreflightFinding] = []
    skip_cids = out_of_outline_cids or set()
    board_poly = _board_bounds_polygon(doc)
    board_ok_zone = board_poly.buffer(5.0) if (board_poly is not None and not board_poly.is_empty) else None

    top_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)]
    bot_pads = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    top_pad_u = unary_union(top_pads) if top_pads else Polygon()
    bot_pad_u = unary_union(bot_pads) if bot_pads else Polygon()

    for rec in doc.compacted_records.values():
        if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
            continue
        ad = rec.data
        if str(ad.get("key") or "") != "Designator":
            continue
        if ad.get("valueVisible") is False:
            continue
        pid = str(ad.get("parentId") or "")
        if pid in skip_cids:
            continue
        des = str(ad.get("value") or "").strip()
        tpoly = designator_text_polygon(ad)
        if tpoly is None:
            continue
        tc = tpoly.centroid
        loc = (round(tc.x, 1), round(tc.y, 1))

        # Rule #77: SILKSCREEN_OUT_OF_BOARD
        if board_ok_zone is not None and not board_ok_zone.contains(tpoly):
            outside_part = tpoly.difference(board_ok_zone)
            if outside_part.area >= 20.0:
                ax, ay = float(ad["x"]), float(ad["y"])
                anchor_far = not board_poly.buffer(25.0).contains(Point(ax, ay))
                sev = "CRITICAL" if anchor_far else "WARNING"
                findings.append(
                    PreflightFinding(
                        code="SILKSCREEN_OUT_OF_BOARD",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="layout_silkscreen",
                        message=(
                            f"器件 {des} 可见位号丝印位于 ({loc[0]}, {loc[1]}) mil，已越出板框外 "
                            f"({outside_part.area:.0f} mil²)，制板切边会被截断丢失"
                        ),
                        designators=[des],
                        location_mil=loc,
                        metrics={"designator": des, "outside_area_mil2": round(outside_part.area, 1)},
                    )
                )

        # Rule #78: SILKSCREEN_OVERLAP_PAD
        comp_obj = doc.components.get(pid)
        lid_attr = int(ad.get("layerId") or (4 if (comp_obj and comp_obj.layer_id == 2) else 3))
        if lid_attr == 3:
            pad_u = top_pad_u
        elif lid_attr == 4:
            pad_u = bot_pad_u
        else:
            continue
        if not pad_u.is_empty and tpoly.intersects(pad_u):
            ov_area = tpoly.intersection(pad_u).area
            if ov_area >= 15.0:
                findings.append(
                    PreflightFinding(
                        code="SILKSCREEN_OVERLAP_PAD",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="layout_silkscreen",
                        message=(
                            f"器件 {des} 位号丝印 ({loc[0]}, {loc[1]}) mil 压盖裸铜焊盘 "
                            f"(重叠面积 {ov_area:.0f} mil²)，阻焊开窗会导致丝印残缺不可读"
                        ),
                        designators=[des],
                        location_mil=loc,
                        metrics={"designator": des, "overlap_area_mil2": round(ov_area, 1), "layer_id": lid_attr},
                    )
                )

    # Rule #79: POUR_COVERAGE_ANOMALY
    if board_poly is not None and not board_poly.is_empty and board_poly.area > 200000.0 and doc.pours:
        inset_board = board_poly.buffer(-22.0)
        if not inset_board.is_empty and inset_board.area > 100000.0:
            pours_by_layer: dict[int, list[Any]] = {}
            for pr in doc.pours.values():
                if pr.layer_id in (1, 2, 15, 17):
                    pg = parse_complex_polygon(pr.path)
                    if pg is not None and not pg.is_empty:
                        pours_by_layer.setdefault(pr.layer_id, []).append(pg)

            for lid, pgeoms in sorted(pours_by_layer.items()):
                declared_u = unary_union(pgeoms)
                if declared_u.area / max(inset_board.area, 1.0) < 0.35:
                    continue
                prohibits = []
                for rg in doc.regions.values():
                    if (rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT") and rg.layer_id in (lid, 0, 12):
                        kg = parse_complex_polygon(rg.path)
                        if kg is not None and not kg.is_empty:
                            prohibits.append(kg.buffer(20.0))
                pourable = inset_board.difference(unary_union(prohibits)) if prohibits else inset_board
                if pourable.is_empty or pourable.area < 50000.0:
                    continue
                uncovered = pourable.difference(declared_u.buffer(12.0))
                if uncovered.is_empty:
                    continue
                uncov_pct = 100.0 * uncovered.area / max(pourable.area, 1.0)
                pieces = list(uncovered.geoms) if hasattr(uncovered, "geoms") else [uncovered]
                biggest = max(pieces, key=lambda g: g.area)
                if biggest.area >= 60000.0 and uncov_pct >= 10.0:
                    bc = biggest.centroid
                    miss_mm2 = round(uncovered.area * (0.0254 ** 2), 1)
                    findings.append(
                        PreflightFinding(
                            code="POUR_COVERAGE_ANOMALY",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="layout_silkscreen",
                            message=(
                                f"L{lid} 全板铺铜边界在禁布区之外异常留白 {uncov_pct:.1f}% ({miss_mm2} mm²)，"
                                f"最大缺铜区中心 ({bc.x:.1f}, {bc.y:.1f}) mil，建议扩充铺铜至整板边缘仅挖空禁布窗"
                            ),
                            location_mil=(round(bc.x, 1), round(bc.y, 1)),
                            metrics={
                                "layer_id": lid,
                                "uncovered_pct": round(uncov_pct, 1),
                                "uncovered_mm2": miss_mm2,
                                "largest_void_mil2": round(biggest.area, 1),
                            },
                        )
                    )

    return findings


def _check_component_body_overlap(doc: PcbDocument) -> list[PreflightFinding]:
    """Rule #81 COMPONENT_BODY_OVERLAP: two parts on one side occupy the same space (native DRC only checks copper)."""
    from ..eprj3.geometry import component_shape_polygon

    bodies = [(c, g) for c in doc.components.values() if (g := component_shape_polygon(doc, c)) is not None and g.area > 0]
    findings: list[PreflightFinding] = []
    for i, (a, ga) in enumerate(bodies):
        for b, gb in bodies[i + 1 :]:
            if a.layer_id != b.layer_id or not ga.intersects(gb):
                continue
            inter = ga.intersection(gb)
            pct = 100.0 * inter.area / min(ga.area, gb.area)
            if pct < 5.0:  # touching outlines / silkscreen-width tolerance
                continue
            da, db = a.designator or a.id, b.designator or b.id
            findings.append(
                PreflightFinding(
                    code="COMPONENT_BODY_OVERLAP",
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="layout_assembly",
                    message=f"器件 {da} 与 {db} 的本体重叠（占较小器件的 {pct:.0f}%），无法同时焊接；原生 DRC 只查铜皮，不会报告此问题",
                    designators=[da, db],
                    location_mil=(round(inter.centroid.x, 1), round(inter.centroid.y, 1)),
                    metrics={"overlap_pct_of_smaller": round(pct, 1)},
                )
            )
    return findings


def run_preflight_audit(doc: PcbDocument) -> PreflightReport:
    """Execute full deterministic Pre-Flight Board Bring-Up & Fatal Routing Audit."""
    pad_to_comp = _match_pad_to_comp(doc)
    has_sym_pins = any(
        bool(info.get("name"))
        for cmeta in doc.component_pin_meta.values()
        for info in cmeta.values()
    )

    raw_outline = check_out_of_outline_components(doc, pad_to_comp)
    out_des_set = {d for it in raw_outline for d in it.designators}
    out_cids = {
        cid for cid, comp in doc.components.items() if (comp.designator or cid) in out_des_set
    }
    outline_findings = [
        PreflightFinding(
            code=it.code,
            severity=it.severity,
            confidence=it.confidence,
            category=it.category,
            message=it.message,
            designators=it.designators,
            net_name=it.net_name,
            location_mil=it.location_mil,
            metrics=it.metrics,
        )
        for it in raw_outline
    ]

    nets_checked, inner_conn_findings = _check_copper_connectivity(doc, pad_to_comp, out_of_outline_cids=out_cids)
    conn_findings = outline_findings + inner_conn_findings
    pwr_findings = _check_power_and_decoupling(doc, pad_to_comp)
    from .board_surgery import audit_mcu_pinmux_traps

    xtal_findings = _check_crystal_layout(doc)
    boot_findings = _check_boot_and_interfaces(doc) + audit_mcu_pinmux_traps(doc)

    mod_defects = audit_module_antenna_keepouts(doc)
    mod_findings = [
        PreflightFinding(
            code=d.code,
            severity=d.severity,
            confidence="CONFIRMED",
            category="rf_module_keepout",
            message=d.message,
            designators=[str(d.metrics.get("designator"))] if d.metrics.get("designator") else [],
            location_mil=d.location_mil,
            metrics=d.metrics,
        )
        for d in mod_defects
    ]

    raw_pi_emc = (
        check_power_trunk_capacity(doc, pad_to_comp)
        + check_power_ir_drop(doc, pad_to_comp)
        + check_dcdc_sw_and_hot_loop(doc, pad_to_comp)
        + check_esd_tvs_routing_order(doc, pad_to_comp)
        + check_board_edge_radiation(doc)
        + audit_multi_domain_grounding(doc)
        + audit_high_speed_return_paths(doc)
    )
    pi_emc_findings = [
        PreflightFinding(
            code=it.code,
            severity=it.severity,
            confidence=it.confidence,
            category=it.category,
            message=it.message,
            designators=it.designators,
            net_name=it.net_name,
            location_mil=it.location_mil,
            metrics=it.metrics,
        )
        for it in raw_pi_emc
    ]

    raw_rlc = run_rlc_parameter_audit(doc, pad_to_comp)
    rlc_findings = [
        PreflightFinding(
            code=rf.code,
            severity=rf.severity,
            confidence=rf.confidence,
            category=rf.category,
            message=rf.message,
            designators=rf.designators,
            net_name=rf.net_name,
            location_mil=rf.location_mil,
            metrics=rf.metrics,
        )
        for rf in raw_rlc
    ]

    diff_findings = _check_differential_pairs(doc)
    pi_emc_findings.extend(diff_findings)
    layout_findings = _check_silkscreen_and_pour_layout(doc, out_of_outline_cids=out_cids)
    pi_emc_findings.extend(layout_findings)
    pi_emc_findings.extend(_check_component_body_overlap(doc))

    def _convert_issues(raw_issues: list[Any]) -> list[PreflightFinding]:
        return [
            PreflightFinding(
                code=it.code,
                severity=it.severity,
                confidence=it.confidence,
                category=it.category,
                message=it.message,
                designators=list(it.designators),
                net_name=it.net_name,
                location_mil=it.location_mil,
                metrics=dict(it.metrics),
            )
            for it in raw_issues
        ]

    hs_bus_timing_findings = _convert_issues(check_highspeed_bus_timing(doc))
    pmic_power_findings = _convert_issues(check_pmic_and_bga_power(doc, pad_to_comp))

    all_findings = (
        conn_findings
        + pwr_findings
        + xtal_findings
        + boot_findings
        + mod_findings
        + pi_emc_findings
        + rlc_findings
        + hs_bus_timing_findings
        + pmic_power_findings
    )
    confirmed_crit = sum(1 for f in all_findings if f.severity == "CRITICAL" and f.confidence == "CONFIRMED")
    manual_cnt = sum(1 for f in all_findings if f.confidence == "NEEDS_MANUAL_CHECK")

    project_name = (
        doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem
    )
    return PreflightReport(
        project_name=project_name,
        has_embedded_symbol_pins=has_sym_pins,
        total_nets_checked=nets_checked,
        unrouted_net_count=len(conn_findings),
        power_decoupling_issue_count=len(pwr_findings),
        crystal_issue_count=len(xtal_findings),
        boot_interface_issue_count=len(boot_findings),
        module_keepout_issue_count=len(mod_findings),
        pi_emc_issue_count=len(pi_emc_findings),
        rlc_value_issue_count=len(rlc_findings),
        hs_bus_timing_issue_count=len(hs_bus_timing_findings),
        pmic_power_issue_count=len(pmic_power_findings),
        confirmed_critical_count=confirmed_crit,
        needs_manual_check_count=manual_cnt,
        bringup_ready=(confirmed_crit == 0),
        findings=all_findings,
    )
