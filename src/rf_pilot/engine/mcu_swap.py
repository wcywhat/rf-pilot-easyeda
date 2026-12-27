"""Datasheet-Driven MCU Swap Risk Evaluator & Secondary PCB Optimization Planner.

Evaluates 4 physics & electrical risk dimensions when upgrading or substituting an MCU using
citation-backed `McuDatasheetProfile` objects:
1. High-speed edge sensitivity shift (`L_crit = (tr * v_p) / 6`) — identifies existing traces
   that become distributed high-reflection/crosstalk transmission lines under a faster new MCU;
2. High-frequency channel attenuation (skin-effect + dielectric tan(delta) + via insertion loss dB)
   and bus/diff timing skew (ps) against the new datasheet's SI budget;
3. Supply overvoltage (`VDD > VDD_max`), `5V` signal on non-FT (`3.6V` max) pins, and `VCAP`
   internal core-regulator capacitor requirements;
4. Dynamic peak current power-trunk / decoupling upgrades and crystal `C_L` load cap matching.

Strictly enforces physical package boundaries:
- Same-package Pin-to-Pin swaps (`LQFP-48 <-> LQFP-48`, `ESP32-S3-WROOM-1 N8 -> N16R8`): emits
  engineer-confirmable (`confirmed=True`) 3-way SCH+PCB+BOM reshape items + secondary PCB fixes.
- Cross-package swaps (`LQFP-48 -> LQFP-100`): emits a complete 1-to-1 pin migration table,
  SI/attenuation secondary audit, peripheral Basic-Part BOM, and `board_pins_draft.h`, while
  marking PCB footprint placement & fanout honestly as `MANUAL_REVIEW` (`automatable=False`).
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString

from rf_pilot.eprj3.geometry import arc_to_linestring, build_layer_copper_geometry, is_ground_net_name
from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument, pad_belongs_to_comp_id
from rf_pilot.eprj3.sch_parser import SchematicDocument
from rf_pilot.physics.impedance import (
    C0_MM_PER_NS,
    _conductor_loss_db_per_m,
    _dielectric_loss_db_per_m,
    microstrip_impedance,
    solve_width_for_impedance_mil,
)
from rf_pilot.physics.stackups import JLCPCB_STACKUPS, resolve_stackup
from .datasheet_ingest import (
    McuDatasheetProfile,
    McuPinSpec,
    ingest_mcu_datasheet,
    normalize_mcu_package,
)
from .fixer import _build_foreign_obstacles
from .pi_emc import _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    classify_component_role,
    parse_capacitance_farad,
)


@dataclass
class McuSwapFinding:
    code: str
    severity: str  # CRITICAL | WARNING | INFO
    net_name: str
    pin_number: str
    message: str
    metrics: dict[str, Any] = field(default_factory=dict)
    datasheet_citation: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _select_primary_mcu(doc: PcbDocument, requested_des: str = "") -> tuple[str, Any] | None:
    comp_pins, _ = _build_comp_net_maps(doc)
    if requested_des.strip():
        want = requested_des.strip().upper()
        for cid, comp in doc.components.items():
            if (comp.designator or "").strip().upper() == want:
                return cid, comp
    best: tuple[int, str, Any] | None = None
    for cid, comp in doc.components.items():
        if classify_component_role(doc, cid, comp_pins) != "ic":
            continue
        p_cnt = max(len(doc.component_pin_meta.get(cid, {})), len(comp_pins.get(cid, {})))
        dev_u = f"{_extract_device_name(comp)} {comp.attrs.get('Value', '')}".upper()
        bonus = 50 if any(k in dev_u for k in ("STM32", "ESP32", "GD32", "CH32", "NRF52", "RP2040", "RK35")) else 0
        score = p_cnt + bonus
        if p_cnt >= 8 and (best is None or score > best[0]):
            best = (score, cid, comp)
    return (best[1], best[2]) if best else None


def _infer_current_mcu_profile(
    doc: PcbDocument,
    cid: str,
    explicit_current: str | Path | dict[str, Any] | McuDatasheetProfile | None,
) -> McuDatasheetProfile:
    if explicit_current is not None:
        return ingest_mcu_datasheet(explicit_current)
    comp = doc.components[cid]
    dev_str = f"{_extract_device_name(comp)} {comp.attrs.get('Manufacturer Part', '')} {comp.attrs.get('Value', '')}".strip()
    for token in re.split(r"[\s,/()]+", dev_str):
        if len(token) >= 6:
            try:
                return ingest_mcu_datasheet(token)
            except FileNotFoundError:
                continue
    # Synthesize conservative baseline profile from PCB metadata
    pmeta = doc.component_pin_meta.get(cid, {})
    fp_str = str(comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "LQFP-48")
    pkg = normalize_mcu_package(fp_str)
    m_cnt = re.search(r"(\d+)$", pkg)
    pcnt = int(m_cnt.group(1)) if m_cnt else max(len(pmeta), 48)
    pins: dict[str, McuPinSpec] = {}
    for pn, info in pmeta.items():
        pname = str(info.get("name") or f"PIN_{pn}")
        u = pname.upper()
        etype = "GND" if _is_gnd_net(u) else ("POWER" if _is_power_net(u) else "IO")
        pins[str(pn)] = McuPinSpec(
            pin_number=str(pn),
            pin_name=pname,
            electrical_type=etype,
            five_volt_tolerant=True,
            functions=["GPIO"],
        )
    return McuDatasheetProfile(
        part_number=_extract_device_name(comp) or (comp.designator or "CURRENT_MCU"),
        manufacturer="InferredFromBoard",
        package=pkg,
        pin_count=pcnt,
        pins=pins,
    )


def _measure_net_geometry(doc: PcbDocument, net_name: str) -> dict[str, Any]:
    lines = doc.net_lines(net_name)
    arcs = doc.net_arcs(net_name)
    vias = doc.net_vias(net_name)
    total_mil = 0.0
    weighted_w = 0.0
    layers: set[int] = set()
    segs: list[tuple[int, LineString, float]] = []
    for ln in lines:
        ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if ls.length > 0.01:
            total_mil += ls.length
            weighted_w += ls.length * ln.width
            layers.add(ln.layer_id)
            segs.append((ln.layer_id, ls, ln.width))
    for ac in arcs:
        ls = arc_to_linestring(ac)
        if ls.length > 0.01:
            total_mil += ls.length
            weighted_w += ls.length * ac.width
            layers.add(ac.layer_id)
            segs.append((ac.layer_id, ls, ac.width))
    avg_w_mil = (weighted_w / total_mil) if total_mil > 0 else 8.0
    return {
        "length_mil": round(total_mil, 2),
        "length_mm": round(total_mil * MIL_TO_MM, 3),
        "avg_width_mil": round(avg_w_mil, 2),
        "via_count": len(vias),
        "vias": vias,
        "layers": sorted(layers) or [1],
        "segments": segs,
    }


def _net_touches_5v_domain(
    doc: PcbDocument,
    net_name: str,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
) -> tuple[bool, str]:
    u = net_name.strip().upper()
    if any(k in u for k in ("5V", "VBUS", "+5")):
        return True, f"网络名 '{net_name}' 属于 5V 电平域"
    for cid in net_to_comps.get(net_name, set()):
        role = roles.get(cid, "")
        p_nets = [n for n in comp_pins.get(cid, {}).values() if n and n != net_name]
        if role == "resistor":
            for onet in p_nets:
                rv = _infer_nominal_rail_voltage(onet)
                if rv is not None and rv >= 4.5:
                    des = doc.components[cid].designator or cid
                    return True, f"经上拉电阻 {des} 上拉至 {onet} (~{rv:g}V)"
        elif role in ("ic", "connector"):
            for onet in p_nets:
                if _is_power_net(onet):
                    rv = _infer_nominal_rail_voltage(onet)
                    # Only flag 5V-only devices that have no 3.3V IO rail
                    has_3v3 = any((_infer_nominal_rail_voltage(x) or 0) in (1.8, 2.5, 3.0, 3.3) for x in p_nets)
                    if rv is not None and rv >= 4.5 and not has_3v3 and role == "ic":
                        des = doc.components[cid].designator or cid
                        return True, f"直连纯 5V 供电芯片 {des} (供电轨 {onet})"
    return False, ""


def _infer_net_required_function(net_name: str) -> str:
    u = net_name.strip().upper()
    if any(k in u for k in ("SDA", "SCL", "I2C")):
        return "I2C"
    if any(k in u for k in ("QSPI", "OSPI")):
        return "QSPI"
    if any(k in u for k in ("SDIO", "SDMMC")):
        return "SDIO"
    if any(k in u for k in ("MOSI", "MISO", "SCK", "SCLK", "SPI", "CS", "NSS")):
        return "SPI"
    if any(k in u for k in ("TX", "RX", "UART", "USART")):
        return "UART"
    if any(k in u for k in ("USB_D", "USBD", "DP", "DM")):
        return "USB"
    if any(k in u for k in ("CAN_H", "CAN_L", "CANTX", "CANRX")):
        return "CAN"
    if any(k in u for k in ("ADC", "AIN", "SENSE", "V_BAT_ADC")):
        return "ADC"
    if any(k in u for k in ("PWM", "TIM", "BUZZ", "SERVO")):
        return "PWM"
    return "GPIO"


def _pick_safe_target_pin(
    target_profile: McuDatasheetProfile,
    occupied_pins: set[str],
    *,
    require_ft: bool = False,
    preferred_func: str = "GPIO",
) -> McuPinSpec | None:
    candidates: list[tuple[int, int, McuPinSpec]] = []
    for pnum, pspec in target_profile.pins.items():
        if pnum in occupied_pins:
            continue
        if pspec.electrical_type != "IO" or pspec.is_reserved_or_trap:
            continue
        if require_ft and not pspec.five_volt_tolerant:
            continue
        funcs_u = {f.upper() for f in pspec.functions}
        func_bonus = 0 if (preferred_func in funcs_u or preferred_func == "GPIO") else 1
        ft_bonus = 0 if pspec.five_volt_tolerant else 1
        num_key = int(pnum) if pnum.isdigit() else 999
        candidates.append((func_bonus, ft_bonus * 1000 + num_key, pspec))
    if not candidates:
        return None
    candidates.sort(key=lambda t: (t[0], t[1]))
    return candidates[0][2]


def _select_low_loss_or_thin_stackup(
    doc: PcbDocument,
    current_stackup_name: str,
    *,
    loss_exceeded: bool,
    width_clamped: bool,
) -> str | None:
    n_cu = len(doc.copper_layer_ids() or [1, 2])
    if n_cu == 2 and loss_exceeded:
        return "ROGERS_RO4350B_20MIL" if "ROGERS_RO4350B_20MIL" in JLCPCB_STACKUPS else None
    if n_cu == 4:
        if loss_exceeded and "ROGERS_RO4350B_20MIL" in JLCPCB_STACKUPS and "3313" in current_stackup_name:
            return "ROGERS_RO4350B_20MIL"
        if (width_clamped or loss_exceeded) and current_stackup_name != "JLC04161H-3313":
            return "JLC04161H-3313"
    if n_cu == 6 and current_stackup_name != "JLC06161H-3313":
        return "JLC06161H-3313" if "JLC06161H-3313" in JLCPCB_STACKUPS else None
    return None


def _render_board_pins_draft_h(
    mcu_des: str,
    target_profile: McuDatasheetProfile,
    migration_rows: list[dict[str, Any]],
) -> str:
    lines = [
        "/**",
        " * @file board_pins_draft.h",
        f" * @brief Datasheet-verified MCU migration header for {mcu_des} -> {target_profile.part_number} ({target_profile.package})",
        " */",
        "#pragma once",
        "",
        f"/* Target MCU: {target_profile.part_number} | Package: {target_profile.package} | VDD: {target_profile.vdd_min_v}V..{target_profile.vdd_max_v}V */",
    ]
    used_macros: set[str] = set()
    for row in migration_rows:
        net = str(row.get("net_name") or "").strip()
        new_pin = str(row.get("target_pin_number") or "")
        new_name = str(row.get("target_pin_name") or "")
        if not net or _is_gnd_net(net) or _is_power_net(net) or not new_pin:
            continue
        clean = re.sub(r"[^A-Z0-9]+", "_", net.upper()).strip("_") or "SIG"
        if clean[0].isdigit():
            clean = f"NET_{clean}"
        macro = f"PIN_{clean}"
        if macro in used_macros:
            macro = f"PIN_{clean}_{new_pin}"
        used_macros.add(macro)
        m_gpio = re.search(r"G?P?IO_?(\d{1,2})\b", new_name.upper())
        m_port = re.search(r"\b(P[A-K]\d{1,2})\b", new_name.upper())
        val_tok = m_gpio.group(1) if m_gpio else (f'"{m_port.group(1)}"' if m_port else new_pin)
        lines.append(
            f"#define {macro:<32} {val_tok}  // Pin #{new_pin} ({new_name}) <- old Pin #{row.get('old_pin_number')} ({row.get('status')})"
        )
    return "\n".join(lines) + "\n"


def evaluate_mcu_swap(
    doc: PcbDocument,
    sch_doc: SchematicDocument | None = None,
    *,
    target_datasheet: str | Path | dict[str, Any] | McuDatasheetProfile,
    current_datasheet: str | Path | dict[str, Any] | McuDatasheetProfile | None = None,
    mcu_designator: str = "",
    stackup_name: str | None = None,
    min_clearance_mil: float = 6.5,
) -> dict[str, Any]:
    """Evaluate all electrical/SI/PI/package risks of swapping the board's MCU to `target_datasheet` and build reshape items."""
    target_prof = ingest_mcu_datasheet(target_datasheet)
    picked = _select_primary_mcu(doc, mcu_designator)
    if picked is None:
        raise ValueError(f"工程中未找到可换型的主控芯片（请求位号: '{mcu_designator or '自动识别'}'）")
    mcu_cid, mcu_comp = picked
    mcu_des = mcu_comp.designator or mcu_cid
    curr_prof = _infer_current_mcu_profile(doc, mcu_cid, current_datasheet)

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    mcu_pin_nets: dict[str, str] = {}
    for pn, info in doc.component_pin_meta.get(mcu_cid, {}).items():
        if info.get("net"):
            mcu_pin_nets[str(pn)] = str(info["net"]).strip()
    for pn, nname in comp_pins.get(mcu_cid, {}).items():
        if nname:
            mcu_pin_nets[str(pn)] = str(nname).strip()

    package_compatible = (
        normalize_mcu_package(curr_prof.package) == normalize_mcu_package(target_prof.package)
        and curr_prof.pin_count == target_prof.pin_count
    )

    stackup = resolve_stackup(doc, stackup_name)
    f_knee_new_ghz = round(
        max(0.5 / max(target_prof.high_speed_si.fastest_rise_time_ns, 0.2), target_prof.high_speed_si.max_bus_freq_mhz / 1000.0),
        4,
    )
    z0_ref, er_eff = microstrip_impedance(0.25, stackup, freq_ghz=f_knee_new_ghz)
    vp_mm_per_ns = C0_MM_PER_NS / math.sqrt(max(er_eff, 1.0))

    l_crit_old_mm = round((curr_prof.high_speed_si.fastest_rise_time_ns * vp_mm_per_ns) / 6.0, 2)
    l_crit_new_mm = round((target_prof.high_speed_si.fastest_rise_time_ns * vp_mm_per_ns) / 6.0, 2)

    findings: list[McuSwapFinding] = []
    reshape_items: list[dict[str, Any]] = []
    occupied_target_pins: set[str] = set(mcu_pin_nets.keys()) if package_compatible else set()

    # Precompute adjacent reference ground geometry on L2 (or bottom for 2-layer)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    ref_gnd_lid = copper_layers[1] if len(copper_layers) >= 2 else copper_layers[-1]
    gnd_nets = [n for n in {p.net_name for p in doc.pours.values()} if is_ground_net_name(n)] or ["GND"]
    ref_gnd_geom = build_layer_copper_geometry(doc, ref_gnd_lid, gnd_nets[0])
    all_gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]

    # 1. Primary MCU BOM 3-Way Upgrade Item (Same-package -> automatable P0; Cross-package -> MANUAL_REVIEW)
    if package_compatible:
        reshape_items.append(
            {
                "tier": "P0_CRITICAL",
                "domain": "mcu_swap",
                "title": f"同封装主控升级 {mcu_des}: {curr_prof.part_number} -> {target_prof.part_number} ({target_prof.package})",
                "plain_summary": (
                    f"主控 {mcu_des} 封装同为 {target_prof.package} ({target_prof.pin_count} 脚)，确认后将原理图、PCB 与嘉立创贴片 BOM "
                    f"三端无损切换为 {target_prof.part_number} (LCSC: {target_prof.lcsc_id or '待选'})，并联动执行数据手册兼容性二次优化。"
                ),
                "finding_codes": ["MCU_SWAP_PRIMARY_DEVICE"],
                "designators": [mcu_des],
                "nets": [],
                "automatable": True,
                "selected_by_default": True,
                "execution_mode": "bom_3way_sync",
                "params": {
                    "designator": mcu_des,
                    "lcsc_id": target_prof.lcsc_id,
                    "mpn": target_prof.part_number,
                    "manufacturer": target_prof.manufacturer,
                    "value": target_prof.part_number,
                    "package": target_prof.package,
                    "jlcpcb_part_class": target_prof.jlcpcb_part_class,
                    "reason": f"主控换型升级至 {target_prof.part_number}",
                },
                "adjustable_fields": ["lcsc_id", "mpn", "value"],
                "risk_note": f"新主控 IO 最快上升沿 tr={target_prof.high_speed_si.fastest_rise_time_ns}ns，临界高速线长由 {l_crit_old_mm}mm 缩短至 {l_crit_new_mm}mm。",
            }
        )

    # 2. Pin-by-Pin Voltage, 5V Non-FT, VCAP & Conflict Audit
    for pnum, net in sorted(mcu_pin_nets.items(), key=lambda kv: int(kv[0]) if kv[0].isdigit() else 999):
        if not net:
            continue
        tps = target_prof.pins.get(pnum)
        if _is_power_net(net):
            rail_v = _infer_nominal_rail_voltage(net)
            if rail_v is not None and rail_v > target_prof.vdd_max_v + 0.05:
                findings.append(
                    McuSwapFinding(
                        code="MCU_SWAP_VDD_OVERSTRESS",
                        severity="CRITICAL",
                        net_name=net,
                        pin_number=pnum,
                        message=(
                            f"主控供电超压烧毁风险：原板电源轨 '{net}' (~{rail_v:g}V) 接在引脚 #{pnum}，"
                            f"超出新主控 {target_prof.part_number} 数据手册上限 VDD_max={target_prof.vdd_max_v:g}V！"
                        ),
                        metrics={"rail_voltage_v": rail_v, "vdd_max_v": target_prof.vdd_max_v},
                        datasheet_citation=target_prof.high_speed_si.citation,
                    )
                )
            continue

        if _is_gnd_net(net):
            continue

        # Check 5V signal driving non-FT pin on target MCU
        is_5v, why_5v = _net_touches_5v_domain(doc, net, comp_pins, net_to_comps, roles)
        if is_5v and package_compatible and tps is not None and not tps.five_volt_tolerant:
            alt_ft = _pick_safe_target_pin(
                target_prof,
                occupied_target_pins,
                require_ft=True,
                preferred_func=_infer_net_required_function(net),
            )
            findings.append(
                McuSwapFinding(
                    code="MCU_SWAP_5V_NON_FT_HAZARD",
                    severity="CRITICAL",
                    net_name=net,
                    pin_number=pnum,
                    message=(
                        f"5V 电平烧毁非 FT 引脚风险：信号 '{net}' ({why_5v}) 原接引脚 #{pnum} ({tps.pin_name})，"
                        f"但在新主控 {target_prof.part_number} 数据手册中该脚非 5V 耐受 (FT=False, 最大 VDD+0.3V)！"
                        + (f" 已自动规划迁移至空闲 5V 耐受脚 #{alt_ft.pin_number} ({alt_ft.pin_name})。" if alt_ft else " 需加电平转换或分压！")
                    ),
                    metrics={"five_volt_source": why_5v, "recommended_ft_pin": alt_ft.pin_number if alt_ft else None},
                    datasheet_citation=tps.citation,
                )
            )
            if alt_ft is not None:
                occupied_target_pins.add(alt_ft.pin_number)
                reshape_items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "mcu_swap",
                        "title": f"5V 信号 '{net}' 移出非耐压脚 #{pnum} -> 5V 耐受脚 #{alt_ft.pin_number} ({alt_ft.pin_name})",
                        "plain_summary": (
                            f"信号 '{net}' 含 5V 电平（{why_5v}），新主控 #{pnum}({tps.pin_name}) 不耐 5V 上电必烧；"
                            f"确认后联动重映射至空闲 5V 耐受脚 #{alt_ft.pin_number}({alt_ft.pin_name}) 并更新 board_pins.h。"
                        ),
                        "finding_codes": ["MCU_SWAP_5V_NON_FT_HAZARD"],
                        "designators": [mcu_des],
                        "nets": [net],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "gpio_remap",
                        "params": {
                            "mcu_designator": mcu_des,
                            "from_pin": pnum,
                            "from_pin_name": tps.pin_name,
                            "to_pin": alt_ft.pin_number,
                            "to_pin_name": alt_ft.pin_name,
                            "signal_net": net,
                        },
                        "adjustable_fields": ["to_pin"],
                        "risk_note": f"数据手册依据: {tps.citation}",
                    }
                )
            else:
                reshape_items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "mcu_swap",
                        "title": f"5V 信号 '{net}' (引脚 #{pnum}) 无空闲 FT 脚，需加电平转换",
                        "plain_summary": f"新主控无剩余空闲 5V 耐受引脚供 '{net}' 迁移，请串接分压电阻或电平转换芯片。",
                        "finding_codes": ["MCU_SWAP_5V_NON_FT_HAZARD"],
                        "designators": [mcu_des],
                        "nets": [net],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {"pin": pnum, "net": net},
                        "adjustable_fields": [],
                    }
                )

        # Check newly reserved / trap pin on same-package upgrade (e.g. ESP32-S3 N8 -> N16R8 IO35/36/37 or VCAP pin!)
        if package_compatible and tps is not None and tps.is_reserved_or_trap and tps.electrical_type in ("IO", "VCAP"):
            alt_safe = _pick_safe_target_pin(
                target_prof,
                occupied_target_pins,
                require_ft=is_5v,
                preferred_func=_infer_net_required_function(net),
            )
            code_here = "MCU_SWAP_VCAP_PIN_COLLISION" if tps.electrical_type == "VCAP" else "MCU_SWAP_RESERVED_PIN_CONFLICT"
            findings.append(
                McuSwapFinding(
                    code=code_here,
                    severity="CRITICAL",
                    net_name=net,
                    pin_number=pnum,
                    message=(
                        f"换芯引脚功能冲突：原信号 '{net}' 接在引脚 #{pnum}，但在新主控 {target_prof.part_number} 中该脚为 "
                        f"{tps.pin_name}（{tps.trap_reason}）！"
                    ),
                    metrics={"trap_reason": tps.trap_reason, "recommended_pin": alt_safe.pin_number if alt_safe else None},
                    datasheet_citation=tps.citation,
                )
            )
            if alt_safe is not None:
                occupied_target_pins.add(alt_safe.pin_number)
                reshape_items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "mcu_swap",
                        "title": f"迁出新主控禁用/专用脚 #{pnum} ({tps.pin_name}) 上的 '{net}' -> #{alt_safe.pin_number} ({alt_safe.pin_name})",
                        "plain_summary": (
                            f"新主控引脚 #{pnum} 已被手册定义为 {tps.pin_name} ({tps.trap_reason})，不能继续走 '{net}'；"
                            f"确认后自动改派至安全空闲脚 #{alt_safe.pin_number} ({alt_safe.pin_name})。"
                        ),
                        "finding_codes": [code_here],
                        "designators": [mcu_des],
                        "nets": [net],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "gpio_remap",
                        "params": {
                            "mcu_designator": mcu_des,
                            "from_pin": pnum,
                            "from_pin_name": tps.pin_name,
                            "to_pin": alt_safe.pin_number,
                            "to_pin_name": alt_safe.pin_name,
                            "signal_net": net,
                        },
                        "adjustable_fields": ["to_pin"],
                        "risk_note": f"数据手册依据: {tps.citation}",
                    }
                )

    # Check VCAP required kernel capacitor pins on target MCU
    for vpin in target_prof.peripherals.vcap_pins:
        v_net = mcu_pin_nets.get(vpin, "")
        has_vcap_cap = False
        if v_net and not _is_power_net(v_net) and not _is_gnd_net(v_net):
            for oc in net_to_comps.get(v_net, set()):
                if roles.get(oc) == "capacitor":
                    cv = parse_capacitance_farad(doc.components[oc])
                    if cv is not None and cv >= 1.0e-6:
                        has_vcap_cap = True
        if not has_vcap_cap:
            vcap_uf = target_prof.peripherals.vcap_capacitance_uf or 2.2
            val_str = "4.7uF" if vcap_uf >= 4.0 else "2.2uF"
            lcsc_vcap = "C19666" if vcap_uf >= 4.0 else "C23630"
            vcap_net_name = f"{mcu_des}_VCAP_{vpin}"
            findings.append(
                McuSwapFinding(
                    code="MCU_SWAP_VCAP_REQUIRED",
                    severity="CRITICAL",
                    net_name=v_net or vcap_net_name,
                    pin_number=vpin,
                    message=(
                        f"新主控内核稳压 VCAP 必配电容缺失：{target_prof.part_number} 引脚 #{vpin} 必须外接 "
                        f"{val_str} 低 ESR 陶瓷电容至 GND，否则内部内核供电不稳必死机！"
                    ),
                    metrics={"vcap_pin": vpin, "required_uf": vcap_uf, "recommended_lcsc": lcsc_vcap},
                    datasheet_citation=target_prof.peripherals.citation,
                )
            )
            if package_compatible:
                reshape_items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "mcu_swap",
                        "title": f"为新主控 VCAP 引脚 #{vpin} 补增 {val_str} 内核稳压电容 ({lcsc_vcap})",
                        "plain_summary": (
                            f"按 {target_prof.part_number} 数据手册要求，为引脚 #{vpin} 自动补增 {val_str} 16V X5R 陶瓷电容 "
                            f"({lcsc_vcap} 基础库) 至 GND，并在 PCB 就近防撞放置与接通。"
                        ),
                        "finding_codes": ["MCU_SWAP_VCAP_REQUIRED"],
                        "designators": [mcu_des],
                        "nets": [vcap_net_name, "GND"],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "sch_primitive_patch",
                        "params": {
                            "op": "add_passive_component",
                            "role": "capacitor",
                            "prefix": "C",
                            "value": val_str,
                            "package": "0603",
                            "lcsc_id": lcsc_vcap,
                            "mpn": "CL10A475KO8NNNC" if vcap_uf >= 4.0 else "CL10A225KO8NNNC",
                            "manufacturer": "Samsung",
                            "voltage_rating": "16V",
                            "net_a": vcap_net_name,
                            "net_b": "GND",
                            "anchor_designator": mcu_des,
                        },
                        "adjustable_fields": ["value", "package", "lcsc_id"],
                        "risk_note": f"数据手册依据: {target_prof.peripherals.citation}",
                    }
                )

    # 3. High-Speed Edge Sensitivity Shift (`L > L_crit_new`) & Signal Attenuation (Insertion Loss dB) Audit
    any_loss_exceeded = False
    any_width_clamped = False
    newly_sensitive_nets: list[dict[str, Any]] = []
    target_z0 = target_prof.high_speed_si.target_single_ended_z0_ohm
    target_w_mil = round(solve_width_for_impedance_mil(target_z0, stackup, freq_ghz=f_knee_new_ghz).width_mil, 2)

    seen_sig_nets: set[str] = set()
    bus_lengths_mm: dict[str, list[tuple[str, float]]] = {}

    for pnum, net in sorted(mcu_pin_nets.items(), key=lambda kv: kv[0]):
        if not net or net in seen_sig_nets or _is_power_net(net) or _is_gnd_net(net):
            continue
        seen_sig_nets.add(net)
        g = _measure_net_geometry(doc, net)
        l_mm = g["length_mm"]
        if l_mm <= 0.1:
            continue

        # Track bus groups for skew check (USB DP/DM, SPI, QSPI, SDIO)
        u_net = net.upper()
        if any(k in u_net for k in ("USB_D", "USBD", "_DP", "_DM")):
            bus_lengths_mm.setdefault("USB_DIFF", []).append((net, l_mm))
        elif any(k in u_net for k in ("QSPI", "OSPI")):
            bus_lengths_mm.setdefault("QSPI_BUS", []).append((net, l_mm))
        elif any(k in u_net for k in ("SDIO", "SDMMC")):
            bus_lengths_mm.setdefault("SDIO_BUS", []).append((net, l_mm))
        elif any(k in u_net for k in ("SPI", "SCK", "MOSI", "MISO")):
            bus_lengths_mm.setdefault("SPI_BUS", []).append((net, l_mm))

        w_mm = max(g["avg_width_mil"] * MIL_TO_MM, 0.10)
        z0_act, er_act = microstrip_impedance(w_mm, stackup, freq_ghz=f_knee_new_ghz)
        ac_db_m = _conductor_loss_db_per_m(f_knee_new_ghz, z0_act, w_mm)
        ad_db_m = _dielectric_loss_db_per_m(f_knee_new_ghz, stackup.er, er_act, stackup.loss_tangent)
        via_loss_db = g["via_count"] * 0.15 * math.sqrt(max(f_knee_new_ghz, 0.1))
        total_loss_db = round(((ac_db_m + ad_db_m) / 100.0) * (l_mm / 10.0) + via_loss_db, 3)

        # Check high-speed edge sensitivity threshold `L > L_crit_new`
        if l_mm > l_crit_new_mm:
            newly_promoted = l_mm <= l_crit_old_mm
            # Check reference plane split, 3W crosstalk, missing return vias, and obstacle clamping
            ref_split = False
            crosstalk_3w = False
            clamped_here = False
            for lid, seg_ls, seg_w in g["segments"]:
                if not ref_gnd_geom.is_empty:
                    cov = seg_ls.intersection(ref_gnd_geom.buffer(2.0)).length / max(seg_ls.length, 1e-3)
                    if cov < 0.85:
                        ref_split = True
                f_obs = _build_foreign_obstacles(doc, {net}, lid)
                if not f_obs.is_empty:
                    d_obs = float(seg_ls.distance(f_obs))
                    edge_gap = max(0.0, d_obs - seg_w / 2.0)
                    if edge_gap < 2.0 * seg_w:
                        crosstalk_3w = True
                    if 2.0 * (d_obs - min_clearance_mil) < target_w_mil - 0.3:
                        clamped_here = True

            missing_ret_vias: list[tuple[float, float]] = []
            for sv in g["vias"]:
                if not any(math.hypot(sv.center_x - gv.center_x, sv.center_y - gv.center_y) <= 110.0 for gv in all_gnd_vias):
                    missing_ret_vias.append((sv.center_x, sv.center_y))

            if clamped_here:
                any_width_clamped = True

            z_err_pct = round(abs(z0_act - target_z0) / max(target_z0, 1.0) * 100.0, 1)
            newly_sensitive_nets.append(
                {
                    "net_name": net,
                    "length_mm": l_mm,
                    "l_crit_old_mm": l_crit_old_mm,
                    "l_crit_new_mm": l_crit_new_mm,
                    "newly_promoted_by_swap": newly_promoted,
                    "actual_z0_ohm": round(z0_act, 2),
                    "target_z0_ohm": target_z0,
                    "insertion_loss_db": total_loss_db,
                    "ref_plane_split": ref_split,
                    "crosstalk_3w_violation": crosstalk_3w,
                    "missing_return_via_count": len(missing_ret_vias),
                    "recommended_series_damping_ohm": target_prof.high_speed_si.recommended_series_damping_ohm,
                }
            )
            findings.append(
                McuSwapFinding(
                    code="MCU_SWAP_NEWLY_SENSITIVE_HS_LINE",
                    severity="CRITICAL" if (ref_split or missing_ret_vias or z_err_pct > 25.0) else "WARNING",
                    net_name=net,
                    pin_number=pnum,
                    message=(
                        f"换芯高速边沿敏感度跃升：新主控 {target_prof.part_number} 上升沿 tr={target_prof.high_speed_si.fastest_rise_time_ns}ns "
                        f"使临界传输线长从 {l_crit_old_mm}mm 缩短至 {l_crit_new_mm}mm；现存走线 '{net}' ({l_mm}mm) "
                        + ("原在旧芯片下属安全短线，现已跃升为高速传输线！" if newly_promoted else "处于高速传输线区！")
                        + f" 实测 Z0={z0_act:.1f}Ω (偏差 {z_err_pct}%)，跨分割={ref_split}，3W串扰风险={crosstalk_3w}，缺回流孔={len(missing_ret_vias)}。"
                    ),
                    metrics=newly_sensitive_nets[-1],
                    datasheet_citation=target_prof.high_speed_si.citation,
                )
            )

            if package_compatible and (z_err_pct > 10.0 or missing_ret_vias):
                reshape_items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "mcu_swap",
                        "title": f"按新主控数据手册优化新晋敏感高速线 '{net}' (调优 {target_z0:g}Ω + 补回流/缝合地孔)",
                        "plain_summary": (
                            f"走线 '{net}' ({l_mm}mm > 新临界长 {l_crit_new_mm}mm) 在换上 {target_prof.part_number} 后对阻抗反射高度敏感；"
                            f"确认后将防撞调优线宽至目标 {target_z0:g}Ω (~{target_w_mil} mil) 并补齐伴随 GND 回流/缝合过孔"
                            + (f"（建议同时在源端预留 {target_prof.high_speed_si.recommended_series_damping_ohm:g}Ω 串联阻尼电阻）。" if target_prof.high_speed_si.recommended_series_damping_ohm else "。")
                        ),
                        "finding_codes": ["MCU_SWAP_NEWLY_SENSITIVE_HS_LINE"],
                        "designators": [mcu_des],
                        "nets": [net],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "rf_or_diff_fix",
                        "params": {
                            "mode": "rf_single",
                            "net_name": net,
                            "freq_ghz": f_knee_new_ghz,
                            "target_z0_ohm": target_z0,
                            "min_clearance_mil": min_clearance_mil,
                        },
                        "adjustable_fields": ["target_z0_ohm", "min_clearance_mil"],
                        "risk_note": f"数据手册依据: {target_prof.high_speed_si.citation}",
                    }
                )

        # Check high-frequency insertion loss (signal attenuation) budget
        if total_loss_db > target_prof.high_speed_si.max_insertion_loss_db:
            any_loss_exceeded = True
            findings.append(
                McuSwapFinding(
                    code="MCU_SWAP_INSERTION_LOSS_EXCEEDED",
                    severity="CRITICAL",
                    net_name=net,
                    pin_number=pnum,
                    message=(
                        f"换芯高频信号衰减超标：网络 '{net}' (长 {l_mm}mm, 过孔 {g['via_count']} 颗) 在新主控等效高频 "
                        f"{f_knee_new_ghz:.2f}GHz 及当前叠层 {stackup.name} (tanδ={stackup.loss_tangent}) 下总插入损耗达 "
                        f"{total_loss_db:.2f} dB，超出数据手册预算上限 {target_prof.high_speed_si.max_insertion_loss_db:.2f} dB！"
                    ),
                    metrics={
                        "insertion_loss_db": total_loss_db,
                        "max_budget_db": target_prof.high_speed_si.max_insertion_loss_db,
                        "freq_ghz": f_knee_new_ghz,
                        "stackup": stackup.name,
                    },
                    datasheet_citation=target_prof.high_speed_si.citation,
                )
            )

    # Check bus / differential timing skew against new datasheet max_skew_ps
    for bus_name, members in bus_lengths_mm.items():
        if len(members) >= 2:
            lens = [m[1] for m in members]
            skew_mm = max(lens) - min(lens)
            skew_ps = round((skew_mm / vp_mm_per_ns) * 1000.0, 2)
            if skew_ps > target_prof.high_speed_si.max_skew_ps:
                findings.append(
                    McuSwapFinding(
                        code="MCU_SWAP_SKEW_EXCEEDED",
                        severity="WARNING",
                        net_name=",".join(m[0] for m in members[:4]),
                        pin_number="",
                        message=(
                            f"换芯高速时序偏斜超限：总线 {bus_name} 最大线长差 {skew_mm:.2f}mm (传播时延差 {skew_ps:.1f} ps)，"
                            f"超出新主控数据手册窗口 {target_prof.high_speed_si.max_skew_ps:.1f} ps，需蛇形绕线等长补偿。"
                        ),
                        metrics={"bus": bus_name, "skew_mm": round(skew_mm, 2), "skew_ps": skew_ps, "max_skew_ps": target_prof.high_speed_si.max_skew_ps},
                        datasheet_citation=target_prof.high_speed_si.citation,
                    )
                )

    # Recommend / write low-loss or thin-prepreg stackup when attenuation or obstacle clamping demands it
    rec_stackup = _select_low_loss_or_thin_stackup(
        doc, stackup.name, loss_exceeded=any_loss_exceeded, width_clamped=any_width_clamped
    )
    if rec_stackup and package_compatible:
        st_obj = JLCPCB_STACKUPS[rec_stackup]
        reshape_items.append(
            {
                "tier": "P1_RECOMMENDED",
                "domain": "mcu_swap",
                "title": f"切换低损耗/薄介质叠层 {stackup.name} -> {rec_stackup} (写回 LAYER_PHYS)",
                "plain_summary": (
                    f"新主控高速信号在当前 {stackup.name} (tanδ={stackup.loss_tangent}) 下存在{'衰减超预算' if any_loss_exceeded else '窄通道阻抗调宽受阻'}；"
                    f"确认后自动切换为 {rec_stackup} (介质厚 {st_obj.prepreg_h_mm}mm, tanδ={st_obj.loss_tangent}) 并写入工程 LAYER_PHYS。"
                ),
                "finding_codes": ["MCU_SWAP_STACKUP_UPGRADE"],
                "designators": [mcu_des],
                "nets": [],
                "automatable": True,
                "selected_by_default": True,
                "execution_mode": "pcb_geometry_fix",
                "params": {
                    "op": "write_stackup_layer_phys",
                    "stackup_name": rec_stackup,
                },
                "adjustable_fields": ["stackup_name"],
                "risk_note": "切换板材叠层后，在嘉立创下单打样时请选择对应的阻抗叠层编号。",
            }
        )

    # 4. Dynamic Peak Current Power Trunk / Decoupling Upgrade & Crystal Load Cap Matching
    if target_prof.peak_current_ma >= max(curr_prof.peak_current_ma * 1.4, 110.0):
        pwr_nets = [n for n in set(mcu_pin_nets.values()) if _is_power_net(n)]
        for pnet in pwr_nets:
            skinny = [ln.id for ln in doc.net_lines(pnet) if not ln.locked and ln.width < 18.0]
            if skinny and package_compatible:
                findings.append(
                    McuSwapFinding(
                        code="MCU_SWAP_POWER_CURRENT_UPGRADE",
                        severity="WARNING",
                        net_name=pnet,
                        pin_number="",
                        message=(
                            f"新主控峰值电流跃升 ({curr_prof.peak_current_ma:g}mA -> {target_prof.peak_current_ma:g}mA)："
                            f"供电轨 '{pnet}' 现有 {len(skinny)} 段细线 (<18 mil) 压降与电感偏大，建议防撞加粗并核增高频退耦。"
                        ),
                        metrics={"old_peak_ma": curr_prof.peak_current_ma, "new_peak_ma": target_prof.peak_current_ma, "skinny_segments": len(skinny)},
                        datasheet_citation=target_prof.peripherals.citation,
                    )
                )
                reshape_items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "mcu_swap",
                        "title": f"按新主控 {target_prof.peak_current_ma:g}mA 峰值功耗加粗供电轨 '{pnet}' ({len(skinny)} 段)",
                        "plain_summary": f"新主控动态电流提升至 {target_prof.peak_current_ma:g}mA，自动在安全净距下将 '{pnet}' 干路防撞加粗至最高 24 mil。",
                        "finding_codes": ["MCU_SWAP_POWER_CURRENT_UPGRADE"],
                        "designators": [mcu_des],
                        "nets": [pnet],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "widen_power_trunk",
                            "net": pnet,
                            "target_width_mil": 24.0,
                            "min_clearance_mil": min_clearance_mil,
                            "line_ids": skinny,
                        },
                        "adjustable_fields": ["target_width_mil", "min_clearance_mil"],
                    }
                )

    if target_prof.peripherals.crystal_load_cap_pf is not None:
        want_cl = target_prof.peripherals.crystal_load_cap_pf
        for cid_c, c_comp in doc.components.items():
            if roles.get(cid_c) != "capacitor":
                continue
            cnets = [n for n in comp_pins.get(cid_c, {}).values() if n]
            if any(any(k in n.upper() for k in ("OSC", "XTAL", "HSE")) for n in cnets):
                cf = parse_capacitance_farad(c_comp)
                if cf is not None and 4e-12 <= cf <= 68e-12:
                    act_pf = cf * 1e12
                    # Standard load cap relation: C_ext ≈ 2 * (CL - C_stray~3pF) -> check direct or matched deviation
                    expected_ext_pf = max(8.0, round(2.0 * (want_cl - 3.0)))
                    if abs(act_pf - want_cl) / want_cl > 0.35 and abs(act_pf - expected_ext_pf) / expected_ext_pf > 0.35:
                        cdes = c_comp.designator or cid_c
                        rec_val = "18pF" if expected_ext_pf >= 15.0 else "12pF"
                        rec_lcsc = "C1554" if rec_val == "18pF" else "C1547"
                        findings.append(
                            McuSwapFinding(
                                code="MCU_SWAP_CRYSTAL_CL_MISMATCH",
                                severity="WARNING",
                                net_name=cnets[0],
                                pin_number="",
                                message=(
                                    f"换芯晶振匹配电容偏差：新主控手册要求晶振 CL={want_cl:g}pF（推荐外接负载电容 ~{rec_val}），"
                                    f"现存 {cdes} 为 {act_pf:g}pF，存在频偏或过驱不起振风险。"
                                ),
                                metrics={"designator": cdes, "actual_pf": act_pf, "target_cl_pf": want_cl, "recommended_ext_cap": rec_val},
                                datasheet_citation=target_prof.peripherals.citation,
                            )
                        )
                        if package_compatible:
                            reshape_items.append(
                                {
                                    "tier": "P1_RECOMMENDED",
                                    "domain": "mcu_swap",
                                    "title": f"按新主控晶振 CL={want_cl:g}pF 调整负载电容 {cdes} -> {rec_val} ({rec_lcsc})",
                                    "plain_summary": f"将晶振负载电容 {cdes} 三端同步更换为 {rec_val} 50V C0G 基础库电容 ({rec_lcsc})，匹配新主控起振裕量。",
                                    "finding_codes": ["MCU_SWAP_CRYSTAL_CL_MISMATCH"],
                                    "designators": [cdes],
                                    "nets": [cnets[0]],
                                    "automatable": True,
                                    "selected_by_default": True,
                                    "execution_mode": "bom_3way_sync",
                                    "params": {
                                        "designator": cdes,
                                        "lcsc_id": rec_lcsc,
                                        "mpn": "CL05C180JB5NNNC" if rec_val == "18pF" else "CL05C120JB5NNNC",
                                        "manufacturer": "Samsung",
                                        "value": rec_val,
                                        "voltage_rating": "50V",
                                        "jlcpcb_part_class": "Basic Part",
                                        "reason": f"匹配新主控 {target_prof.part_number} 晶振负载电容",
                                    },
                                    "adjustable_fields": ["value", "lcsc_id"],
                                }
                            )

    # 5. Cross-Package Heterogeneous Migration Table & Honest MANUAL_REVIEW Boundary
    pin_migration_table: list[dict[str, Any]] = []
    cross_occ: set[str] = set()
    for pnum, net in sorted(mcu_pin_nets.items(), key=lambda kv: int(kv[0]) if kv[0].isdigit() else 999):
        if not net:
            continue
        old_ps = curr_prof.pins.get(pnum)
        old_name = old_ps.pin_name if old_ps else f"PIN_{pnum}"
        if package_compatible:
            tps = target_prof.pins.get(pnum)
            pin_migration_table.append(
                {
                    "old_pin_number": pnum,
                    "old_pin_name": old_name,
                    "net_name": net,
                    "target_pin_number": pnum,
                    "target_pin_name": tps.pin_name if tps else old_name,
                    "status": "CONFLICT_REMAP_REQUIRED" if (tps and tps.is_reserved_or_trap and not _is_power_net(net) and not _is_gnd_net(net)) else "PIN_TO_PIN_COMPATIBLE",
                }
            )
        else:
            if _is_power_net(net):
                tp = next((p for p in target_prof.pins.values() if p.electrical_type == "POWER" and p.pin_number not in cross_occ), None)
            elif _is_gnd_net(net):
                tp = next((p for p in target_prof.pins.values() if p.electrical_type == "GND" and p.pin_number not in cross_occ), None)
            else:
                req_ft, _ = _net_touches_5v_domain(doc, net, comp_pins, net_to_comps, roles)
                req_fn = _infer_net_required_function(net)
                # Prefer exact port-name match (e.g. PA9 -> PA9) if safe, else function-matched pin
                tp = next(
                    (
                        p
                        for p in target_prof.pins.values()
                        if p.pin_number not in cross_occ
                        and p.electrical_type == "IO"
                        and not p.is_reserved_or_trap
                        and (not req_ft or p.five_volt_tolerant)
                        and p.pin_name.split("/")[0].upper() == old_name.split("/")[0].upper()
                    ),
                    None,
                ) or _pick_safe_target_pin(target_prof, cross_occ, require_ft=req_ft, preferred_func=req_fn)
            if tp is not None:
                cross_occ.add(tp.pin_number)
            pin_migration_table.append(
                {
                    "old_pin_number": pnum,
                    "old_pin_name": old_name,
                    "net_name": net,
                    "target_pin_number": tp.pin_number if tp else "",
                    "target_pin_name": tp.pin_name if tp else "UNMAPPED_MANUAL",
                    "status": "CROSS_PACKAGE_MAPPED" if tp else "MANUAL_PIN_ASSIGN_NEEDED",
                }
            )

    board_pins_draft_h = _render_board_pins_draft_h(mcu_des, target_prof, pin_migration_table)

    if not package_compatible:
        peripheral_bom = [
            {
                "role": "Target MCU",
                "lcsc_id": target_prof.lcsc_id,
                "mpn": target_prof.part_number,
                "package": target_prof.package,
                "class": target_prof.jlcpcb_part_class,
            },
            {
                "role": "VDD 高频退耦电容",
                "lcsc_id": "C1525",
                "mpn": "CL05B104KO5NNNC",
                "package": "0402",
                "spec": f"{target_prof.peripherals.min_decoupling_caps}x 100nF 16V Basic Part",
            },
        ]
        if target_prof.peripherals.vcap_pins:
            v_uf = target_prof.peripherals.vcap_capacitance_uf or 2.2
            peripheral_bom.append(
                {
                    "role": f"VCAP 内核稳压电容 (引脚 {','.join(target_prof.peripherals.vcap_pins)})",
                    "lcsc_id": "C19666" if v_uf >= 4.0 else "C23630",
                    "mpn": "CL10A475KO8NNNC" if v_uf >= 4.0 else "CL10A225KO8NNNC",
                    "package": "0603",
                    "spec": f"{len(target_prof.peripherals.vcap_pins)}x {v_uf:g}uF 16V Basic Part",
                }
            )
        reshape_items.append(
            {
                "tier": "MANUAL_REVIEW",
                "domain": "mcu_swap",
                "title": (
                    f"跨异形封装主控迁移规划 {mcu_des}: {curr_prof.part_number} ({curr_prof.package}) -> "
                    f"{target_prof.part_number} ({target_prof.package})"
                ),
                "plain_summary": (
                    f"原主控封装 {curr_prof.package} ({curr_prof.pin_count}脚) 与新主控 {target_prof.package} ({target_prof.pin_count}脚) 物理焊盘不兼容，"
                    f"为避免盲塞大封装压毁周围阻容焊盘造成短路，系统不越权自动覆盖 PCB 封装；已根据新数据手册自动生成完整《{len(pin_migration_table)} 脚一对一迁移映射表》、"
                    f"高速敏感度/衰减二次评估单（新临界长 {l_crit_new_mm}mm，敏感线 {len(newly_sensitive_nets)} 条）、外围基础库 BOM 与 board_pins_draft.h。"
                ),
                "finding_codes": ["MCU_SWAP_CROSS_PACKAGE_MANUAL_LAYOUT"],
                "designators": [mcu_des],
                "nets": [r["net_name"] for r in pin_migration_table if r["net_name"]][:12],
                "automatable": False,
                "selected_by_default": False,
                "execution_mode": "manual_only",
                "params": {
                    "old_mcu": curr_prof.part_number,
                    "old_package": curr_prof.package,
                    "target_mcu": target_prof.part_number,
                    "target_package": target_prof.package,
                    "pin_migration_table": pin_migration_table,
                    "peripheral_bom": peripheral_bom,
                    "recommended_stackup": rec_stackup or stackup.name,
                    "board_pins_draft_h": board_pins_draft_h,
                },
                "adjustable_fields": [],
                "risk_note": "能力边界说明：跨异形封装需工程师在 PCB 中摆放新主控封装并扇出布线，切勿原位强行覆盖。",
            }
        )

    return {
        "mcu_designator": mcu_des,
        "current_mcu": curr_prof.part_number,
        "current_package": curr_prof.package,
        "target_mcu": target_prof.part_number,
        "target_package": target_prof.package,
        "package_compatible": package_compatible,
        "physics_summary": {
            "stackup_used": stackup.name,
            "recommended_stackup": rec_stackup,
            "effective_knee_freq_ghz": f_knee_new_ghz,
            "propagation_velocity_mm_per_ns": round(vp_mm_per_ns, 2),
            "old_rise_time_ns": curr_prof.high_speed_si.fastest_rise_time_ns,
            "new_rise_time_ns": target_prof.high_speed_si.fastest_rise_time_ns,
            "l_crit_old_mm": l_crit_old_mm,
            "l_crit_new_mm": l_crit_new_mm,
            "newly_sensitive_hs_net_count": len(newly_sensitive_nets),
            "newly_sensitive_hs_nets": newly_sensitive_nets,
        },
        "findings": [f.to_dict() for f in findings],
        "reshape_items": reshape_items,
        "pin_migration_table": pin_migration_table,
        "board_pins_draft_h": board_pins_draft_h,
    }


def verify_post_mcu_swap_convergence(
    after_doc: PcbDocument,
    after_sch_doc: SchematicDocument | None,
    plan: dict[str, Any],
    items_list: list[dict[str, Any]],
    *,
    stackup_written: str | None,
    before_preflight_critical_count: int,
    after_preflight_critical_count: int,
    evaluate_fn: Any | None = None,
) -> dict[str, Any] | None:
    """Second-pass MCU swap verification after `execute_board_reshape` patches SCH/PCB/BOM."""
    is_mcu_swap_run = (plan.get("mcu_swap_summary") is not None) or any(
        str(it.get("domain") or "") == "mcu_swap" for it in items_list
    )
    if not is_mcu_swap_run:
        return None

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

    if not target_ds:
        return None

    after_stackup = resolve_stackup(after_doc, None).name
    eval_callable = evaluate_fn or evaluate_mcu_swap
    after_swap = eval_callable(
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
    return {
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
        "before_preflight_critical_count": int(before_preflight_critical_count),
        "after_preflight_critical_count": int(after_preflight_critical_count),
        "vcap_resolved": vcap_resolved,
        "non_ft_5v_resolved": non_ft_5v_resolved,
        "remaining_critical_codes": remaining_critical_codes,
        "remaining_findings": remaining_findings,
        "converged": converged,
    }
