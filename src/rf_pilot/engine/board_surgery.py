"""Board-Level Autonomous Surgery, MCU Pinmux Trap Auditor, Firmware `board_pins.h` & `ECO.md` Generator.

Bridges the gap between whole-board diagnosis and actionable engineering revision (AI 辅助工程改版):
1. `audit_mcu_pinmux_traps`: Datasheet-verified MCU special pin traps (e.g. ESP32-S3 N16R8/N8R8 Octal PSRAM
   internal occupation of GPIO35/36/37, VDD_SPI 1.8V strapping trap on GPIO45, ESP32 Flash GPIO6..11).
2. `generate_firmware_pin_header`: Exports ready-to-compile `board_pins.h` C macros from real MCU pin-net wiring.
3. `apply_board_level_surgery`: Collision-safe board-wide repairs beyond single RF traces:
   - All-layer `PROHIBIT` copper/track keepout cutouts for onboard PCB-antenna modules (ESP32-WROOM, etc.);
   - Obstacle-aware power trunk widening for `POWER_TRUNK_NECKDOWN` rails;
   - Companion ground return-path `SUTURE` vias for single-ended high-speed clock layer transitions;
   - Optional physical dielectric stackup (`LAYER_PHYS`) write-back into `.epcb2`;
   - Produces `ECO.md` (with real LCSC `Cxxxxxx` BOM replacement candidates), `board_pins.h`, SVG `report.html`,
     and `live_canvas_operations` for real-time execution on an open EasyEDA window.
"""

from __future__ import annotations

import csv
import json
import math
import re
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable, search_lcsc_components
from rf_pilot.eprj3.geometry import build_layer_copper_geometry, is_ground_net_name, parse_complex_polygon
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PcbDocument, SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.physics.stackups import JLCPCB_STACKUPS
from rf_pilot.report.html_report import generate_preflight_html_report
from .analyzer import PCB_ANTENNA_MODULE_KEYWORDS
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .grounding_si import audit_high_speed_return_paths
from .pi_emc import _is_gnd_net, _is_power_net, check_power_trunk_capacity
from .preflight import PreflightFinding, PreflightReport, _match_pad_to_comp, run_preflight_audit
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role, parse_resistance_ohm


# ---------------------------------------------------------------------------
# 1. Datasheet-Verified MCU Special Pin Traps & Firmware `board_pins.h`
# ---------------------------------------------------------------------------
def _extract_gpio_number(pin_name: str) -> int | None:
    """Extract canonical GPIO index from pin names like 'IO35', 'GPIO36', 'IO0/BOOT', 'MTDO/IO40'."""
    u = pin_name.strip().upper()
    m = re.search(r"(?:^|/|_)G?P?IO(\d{1,2})(?:\b|/|_|[^0-9])", u)
    if m:
        return int(m.group(1))
    m2 = re.match(r"^IO(\d{1,2})$", u)
    if m2:
        return int(m2.group(1))
    return None


def _audit_stm32_component_traps(
    doc: PcbDocument,
    cid: str,
    comp: ComponentPrimitive,
    full_u: str,
    subseries: str,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
) -> list[PreflightFinding]:
    """Deterministic datasheet pinmux & boot/debug/backup-domain checks for STM32 family MCUs."""
    findings: list[PreflightFinding] = []
    des = comp.designator or cid
    dev_disp = _extract_device_name(comp)
    pmeta = doc.component_pin_meta.get(cid, {})
    pmap = comp_pins.get(cid, {})
    from ..eprj3.parser import pad_belongs_to_comp_id

    comp_pad_nums = {
        str(p.num).strip()
        for p in doc.pads.values()
        if pad_belongs_to_comp_id(p.id, cid) and str(p.num).strip()
    }
    fb_48 = infer_stm32_48pin_table(full_u)
    has_named_pmeta = any(bool(str(v.get("name") or "").strip()) for v in pmeta.values())
    used_pin_tokens = {
        extract_stm32_port_pin(str(v.get("name") or "")) or str(v.get("name") or "").strip().upper()
        for v in pmeta.values()
        if str(v.get("name") or "").strip()
    }

    all_pnums_set = set(pmeta.keys()) | set(pmap.keys()) | comp_pad_nums
    if not has_named_pmeta and fb_48 is not None and len(all_pnums_set) >= 6:
        for fpn, fpname in fb_48.items():
            if "BOOT0" in fpname.upper():
                all_pnums_set.add(fpn)

    def _resolve_pname(pnum: str) -> str:
        raw = str(pmeta.get(pnum, {}).get("name") or "").strip()
        if raw:
            return raw
        if fb_48 is not None and pnum in fb_48:
            cand = fb_48[pnum]
            cand_tok = extract_stm32_port_pin(cand) or cand.upper()
            if not has_named_pmeta or cand_tok not in used_pin_tokens:
                return cand
        return ""

    # Pre-collect all nets on this MCU whose pin is an OSC/OSC32 pin (for crystal feedback resistor recognition)
    mcu_osc_nets: set[str] = set()
    for pn_pre in all_pnums_set:
        pn_name_u = _resolve_pname(pn_pre).upper()
        pn_port = extract_stm32_port_pin(pn_name_u)
        pn_net = (pmap.get(pn_pre) or pmeta.get(pn_pre, {}).get("net", "")).strip()
        if pn_net and ("OSC" in pn_name_u or pn_port in ("PC14", "PC15", "PD0", "PD1", "PH0", "PH1", "PF0", "PF1")):
            mcu_osc_nets.add(pn_net)

    for pn in sorted(all_pnums_set, key=lambda s: (len(s), s)):
        net = (pmap.get(pn) or pmeta.get(pn, {}).get("net", "")).strip()
        pname = _resolve_pname(pn)
        if not pname:
            continue
        pname_u = pname.upper()
        sub_tokens = [tok for tok in re.split(r"[/\-\s,;|()+]+", pname_u) if tok]
        port = extract_stm32_port_pin(pname_u)
        other_cids = [oc for oc in net_to_comps.get(net, set()) if oc != cid and oc in doc.components] if net else []

        # Rule 2: STM32_BOOT0_FLOATING_HAZARD (CRITICAL)
        if "BOOT0" in sub_tokens:
            is_terminated = bool(net) and (_is_gnd_net(net) or _is_power_net(net) or len(other_cids) > 0)
            if not is_terminated:
                findings.append(
                    PreflightFinding(
                        code="STM32_BOOT0_FLOATING_HAZARD",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"STM32 启动模式引脚悬空致命风险：{des} ({dev_disp}) 的 #{pn}({pname}) "
                            + (f"所连网络 '{net}' 未接任何上下拉电阻、跳线或电源/地" if net else "完全悬空未连接")
                            + "！上电复位瞬间引脚高阻态拾取噪声必导致随机卡死在系统 Bootloader 无法运行用户固件，请通过 10kΩ 电阻下拉至 GND"
                        ),
                        designators=[des],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"pin": pn, "pin_name": pname, "port": port or "BOOT0", "remap_eligible": False},
                    )
                )

        if not net:
            continue

        # Rule 1: STM32_SWD_DEBUG_PIN_CONFLICT (PA13=SWDIO, PA14=SWCLK)
        is_swd_pin = port in ("PA13", "PA14") or any(t in ("SWDIO", "SWCLK", "JTMS", "JTCK") for t in sub_tokens)
        if is_swd_pin:
            if _is_gnd_net(net) or _is_power_net(net):
                findings.append(
                    PreflightFinding(
                        code="STM32_SWD_DEBUG_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"STM32 SWD 烧录调试口被死锁：{des} ({dev_disp}) 的 #{pn}({pname}) 被直接短接至电源/地网络 '{net}'，"
                            f"ST-Link 无法翻转调试时钟/数据线（上电即变砖）！"
                        ),
                        designators=[des],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"pin": pn, "port": port or pname, "pin_name": pname, "remap_eligible": False},
                    )
                )
            elif other_cids:
                is_swd_net = any(k in net.upper() for k in _STM32_SWD_NET_KEYWORDS)
                is_neutral_breakout_net = net.upper() in ("PA13", "PA14") or net.upper().startswith(("$", "NET", "N$"))
                bad_swd_des: list[str] = []
                for oc in other_cids:
                    r_oc = roles.get(oc, "other")
                    oc_comp = doc.components[oc]
                    oc_des = oc_comp.designator or oc
                    oc_full = f"{_extract_device_name(oc_comp)} {oc_des} {oc_comp.attrs.get('Value', '')}".upper()
                    if r_oc == "testpoint_or_jumper":
                        continue
                    if r_oc == "tvs_esd" and is_swd_net:
                        continue
                    if r_oc == "connector":
                        if any(k in oc_full for k in ("TYPE-C", "TYPE_C", "USB", "SMA", "IPEX", "U.FL", "RJ45")):
                            bad_swd_des.append(oc_des)
                        elif is_swd_net or any(k in oc_full for k in _STM32_SWD_NET_KEYWORDS) or is_neutral_breakout_net:
                            continue
                        else:
                            bad_swd_des.append(oc_des)
                        continue
                    if r_oc == "resistor":
                        rv = parse_resistance_ohm(oc_comp)
                        far_nets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                        if far_nets and (_is_gnd_net(far_nets[0]) or _is_power_net(far_nets[0])):
                            if (rv is not None and rv < 4700.0) or (not is_swd_net and rv is None):
                                bad_swd_des.append(oc_des)
                            continue
                        if far_nets:
                            far_cids = [fc for fc in net_to_comps.get(far_nets[0], set()) if fc not in (cid, oc) and fc in doc.components]
                            if (
                                is_swd_net
                                and (rv is None or rv <= 220.0)
                                and far_cids
                                and all(roles.get(fc) in ("connector", "testpoint_or_jumper", "tvs_esd") for fc in far_cids)
                            ):
                                continue
                            bad_swd_des.append(oc_des)
                            for fc in far_cids:
                                bad_swd_des.append(doc.components[fc].designator or fc)
                            continue
                    bad_swd_des.append(oc_des)

                if bad_swd_des:
                    uniq_bad = sorted(set(bad_swd_des))
                    findings.append(
                        PreflightFinding(
                            code="STM32_SWD_DEBUG_PIN_CONFLICT",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=(
                                f"STM32 SWD 烧录调试引脚冲突：{des} ({dev_disp}) 的 #{pn}({pname}) 被外设器件 {uniq_bad} "
                                f"(网络 '{net}') 占用或强拉！这将导致 ST-Link 无法连接烧录与单步调试（变砖风险），请将外设迁移至普通空闲 GPIO"
                            ),
                            designators=[des, *uniq_bad[:4]],
                            net_name=net,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            metrics={
                                "pin": pn,
                                "port": port or pname,
                                "pin_name": pname,
                                "connected_to": uniq_bad,
                                "remap_eligible": True,
                            },
                        )
                    )

        # Rule 3: STM32_JTAG_DEFAULT_PIN_TRAP (PB3=JTDO, PB4=NJTRST, PA15=JTDI on Full-SWJ STM32 series)
        has_full_swj = subseries not in ("F0", "G0", "L0", "C0")
        is_jtag_pin = (not is_swd_pin) and (
            (has_full_swj and port in ("PA15", "PB3", "PB4"))
            or any(t in ("JTDI", "JTDO", "NJTRST", "JTRST") for t in sub_tokens)
        )
        if is_jtag_pin and other_cids and not _is_gnd_net(net) and not _is_power_net(net):
            is_jtag_net = any(k in net.upper() for k in _STM32_JTAG_NET_KEYWORDS)
            bad_jtag_des: list[str] = []
            for oc in other_cids:
                r_oc = roles.get(oc, "other")
                oc_comp = doc.components[oc]
                oc_des = oc_comp.designator or oc
                if r_oc == "testpoint_or_jumper":
                    continue
                if is_jtag_net and r_oc in ("connector", "tvs_esd"):
                    continue
                if is_jtag_net and r_oc == "resistor":
                    rv = parse_resistance_ohm(oc_comp)
                    far_nets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                    if far_nets and (_is_gnd_net(far_nets[0]) or _is_power_net(far_nets[0])) and (rv is None or rv >= 4700.0):
                        continue
                bad_jtag_des.append(oc_des)
                if r_oc == "resistor":
                    for fn in comp_pins.get(oc, {}).values():
                        if fn and fn != net and not _is_gnd_net(fn) and not _is_power_net(fn):
                            for fc in net_to_comps.get(fn, set()):
                                if fc not in (cid, oc) and fc in doc.components:
                                    bad_jtag_des.append(doc.components[fc].designator or fc)
            if bad_jtag_des:
                uniq_jtag = sorted(set(bad_jtag_des))
                findings.append(
                    PreflightFinding(
                        code="STM32_JTAG_DEFAULT_PIN_TRAP",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"STM32 JTAG 复位默认复用陷阱：{des} ({dev_disp}) 的 #{pn}({pname}) 上电复位默认处于 JTAG 调试态并带内部上下拉，"
                            f"外部连接了功能器件 {uniq_jtag} (网络 '{net}')！上电瞬间会产生电平毛刺且不关闭 JTAG 将无法驱动外设，建议改派至普通 PA/PB 引脚"
                        ),
                        designators=[des, *uniq_jtag[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={
                            "pin": pn,
                            "port": port or pname,
                            "pin_name": pname,
                            "connected_to": uniq_jtag,
                            "remap_eligible": True,
                        },
                    )
                )

        # Rule 4a: STM32_BACKUP_DOMAIN_WEAK_DRIVE (PC13, PC14/OSC32_IN, PC15/OSC32_OUT <= 3mA & LSE crystal)
        is_bkp_pin = port in ("PC13", "PC14", "PC15") or "OSC32" in pname_u
        if is_bkp_pin and other_cids and not _is_gnd_net(net) and not _is_power_net(net):
            has_xtal = any(roles.get(oc) == "crystal" for oc in other_cids)
            if has_xtal:
                non_xtal_des: list[str] = []
                for oc in other_cids:
                    r_oc = roles.get(oc, "other")
                    if r_oc in ("crystal", "testpoint_or_jumper"):
                        continue
                    if r_oc == "capacitor":
                        fnets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                        if fnets and _is_gnd_net(fnets[0]):
                            continue
                    if r_oc == "resistor":
                        fnets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                        if fnets and (fnets[0] in mcu_osc_nets or any(roles.get(fc) == "crystal" for fc in net_to_comps.get(fnets[0], set()))):
                            continue
                    non_xtal_des.append(doc.components[oc].designator or oc)
                if non_xtal_des:
                    uniq_ext = sorted(set(non_xtal_des))
                    findings.append(
                        PreflightFinding(
                            code="STM32_BACKUP_DOMAIN_WEAK_DRIVE",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=(
                                f"STM32 LSE 32.768kHz 晶振引脚复用冲突：{des} ({dev_disp}) 的 #{pn}({pname}, 网络 '{net}') "
                                f"已挂载 RTC 晶振，却同时被外设 {uniq_ext} 复用，必导致 32.768kHz 停振！"
                            ),
                            designators=[des, *uniq_ext[:4]],
                            net_name=net,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            metrics={
                                "pin": pn,
                                "port": port or pname,
                                "pin_name": pname,
                                "connected_to": uniq_ext,
                                "has_crystal": True,
                                "remap_eligible": False,
                            },
                        )
                    )
            else:
                # Inspect connected load (button input vs >=2.2k low-current LED vs <1.5k high-current LED / relay / buzzer / power gate)
                has_switch = any(roles.get(oc) == "switch" for oc in other_cids)
                bkp_sev: str | None = None
                bkp_reason = ""
                involved_des: list[str] = []
                min_series_r: float | None = None

                for oc in other_cids:
                    r_oc = roles.get(oc, "other")
                    oc_comp = doc.components[oc]
                    oc_des = oc_comp.designator or oc
                    oc_u_des = oc_des.upper()
                    oc_full = f"{_extract_device_name(oc_comp)} {oc_des} {oc_comp.attrs.get('Value', '')}".upper()
                    if r_oc in ("testpoint_or_jumper", "switch", "capacitor", "tvs_esd"):
                        continue
                    if oc_u_des.startswith(("K", "RLY", "BZ", "LS", "SPK")) or any(kw in oc_full for kw in _STM32_HEAVY_LOAD_KEYWORDS) or r_oc == "inductor":
                        bkp_sev = "CRITICAL"
                        bkp_reason = f"直驱大电流/感性负载 {oc_des}"
                        involved_des.extend([oc_des])
                        continue
                    if r_oc == "transistor":
                        bkp_sev = "CRITICAL"
                        bkp_reason = f"无栅/基极限流直驱功率管 {oc_des}"
                        involved_des.append(oc_des)
                        continue
                    if r_oc == "led":
                        # Check series current-limiting resistor on the OTHER side of the LED (e.g. +3V3 -> R_lim -> LED -> PC13)
                        led_far_nets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                        series_r_vals: list[float] = []
                        series_r_found = False
                        for lfn in led_far_nets:
                            if _is_gnd_net(lfn) or _is_power_net(lfn):
                                continue
                            for fc in net_to_comps.get(lfn, set()):
                                if fc != oc and fc in doc.components and roles.get(fc) == "resistor":
                                    series_r_found = True
                                    rv_fc = parse_resistance_ohm(doc.components[fc])
                                    involved_des.append(doc.components[fc].designator or fc)
                                    if rv_fc is not None:
                                        series_r_vals.append(rv_fc)
                        if not series_r_found:
                            bkp_sev = "CRITICAL"
                            bkp_reason = f"无限流电阻直驱发光二极管 {oc_des} (电流远超 3mA 极限)"
                            involved_des.append(oc_des)
                        elif series_r_vals:
                            r_min = min(series_r_vals)
                            min_series_r = r_min if min_series_r is None else min(min_series_r, r_min)
                            if r_min < 1500.0:
                                bkp_sev = "CRITICAL"
                                bkp_reason = f"经低阻限流电阻 ({r_min:g}Ω < 1.5kΩ) 驱动 {oc_des}，拉/灌电流逼近或超出 3mA 极限"
                                involved_des.append(oc_des)
                            elif r_min < 2200.0 and bkp_sev != "CRITICAL":
                                bkp_sev = "WARNING"
                                bkp_reason = f"经 {r_min:g}Ω (< 2.2kΩ) 电阻驱动 {oc_des}，备份域电流偏大"
                                involved_des.append(oc_des)
                        elif bkp_sev != "CRITICAL":
                            bkp_sev = "WARNING"
                            bkp_reason = f"驱动 LED {oc_des}（未标明限流阻值，需确保电流 < 3mA）"
                            involved_des.append(oc_des)
                        continue
                    if r_oc == "resistor":
                        rv = parse_resistance_ohm(oc_comp)
                        far_nets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                        if far_nets and (_is_gnd_net(far_nets[0]) or _is_power_net(far_nets[0])):
                            if rv is not None and rv < 1500.0 and not has_switch:
                                bkp_sev = "CRITICAL"
                                min_series_r = rv
                                bkp_reason = f"挂载强上下拉/低阻负载电阻 {oc_des} ({rv:g}Ω < 1.5kΩ)"
                                involved_des.append(oc_des)
                            continue
                        for fn in far_nets:
                            for fc in net_to_comps.get(fn, set()):
                                if fc in (cid, oc) or fc not in doc.components:
                                    continue
                                r_fc = roles.get(fc, "other")
                                fc_comp = doc.components[fc]
                                fc_des = fc_comp.designator or fc
                                fc_full = f"{_extract_device_name(fc_comp)} {fc_des}".upper()
                                if r_fc == "led":
                                    if rv is not None:
                                        min_series_r = rv if min_series_r is None else min(min_series_r, rv)
                                        if rv < 1500.0:
                                            bkp_sev = "CRITICAL"
                                            bkp_reason = f"经 {oc_des} ({rv:g}Ω < 1.5kΩ) 驱动 LED {fc_des}，灌/拉电流超出备份域安全裕量"
                                            involved_des.extend([oc_des, fc_des])
                                        elif rv < 2200.0 and bkp_sev != "CRITICAL":
                                            bkp_sev = "WARNING"
                                            bkp_reason = f"经 {oc_des} ({rv:g}Ω < 2.2kΩ) 驱动 LED {fc_des}"
                                            involved_des.extend([oc_des, fc_des])
                                    elif bkp_sev != "CRITICAL":
                                        bkp_sev = "WARNING"
                                        bkp_reason = f"经 {oc_des} 驱动 LED {fc_des}"
                                        involved_des.extend([oc_des, fc_des])
                                elif r_fc == "transistor" or fc_des.upper().startswith(("K", "RLY", "BZ")) or any(kw in fc_full for kw in _STM32_HEAVY_LOAD_KEYWORDS):
                                    if rv is not None and rv < 1500.0:
                                        bkp_sev = "CRITICAL"
                                    elif bkp_sev != "CRITICAL":
                                        bkp_sev = "WARNING"
                                    bkp_reason = f"经 {oc_des} 驱动功率开关/负载 {fc_des}"
                                    involved_des.extend([oc_des, fc_des])
                                elif r_fc in ("ic", "dcdc") and bkp_sev != "CRITICAL":
                                    bkp_sev = "WARNING"
                                    bkp_reason = f"经 {oc_des} 连接外部功能芯片 {fc_des}"
                                    involved_des.extend([oc_des, fc_des])
                        continue
                    if not has_switch and bkp_sev != "CRITICAL":
                        bkp_sev = "WARNING"
                        bkp_reason = f"连接外部外设器件 {oc_des}"
                        involved_des.append(oc_des)

                if bkp_sev is not None:
                    uniq_inv = sorted(set(involved_des)) or sorted({doc.components[oc].designator or oc for oc in other_cids})
                    metrics_bkp: dict[str, Any] = {
                        "pin": pn,
                        "port": port or pname,
                        "pin_name": pname,
                        "connected_to": uniq_inv,
                        "remap_eligible": True,
                    }
                    if min_series_r is not None:
                        metrics_bkp["series_resistor_ohm"] = min_series_r
                    findings.append(
                        PreflightFinding(
                            code="STM32_BACKUP_DOMAIN_WEAK_DRIVE",
                            severity=bkp_sev,
                            confidence="CONFIRMED",
                            category="boot_interface",
                            message=(
                                f"STM32 备份域引脚弱驱动违规：{des} ({dev_disp}) 的 #{pn}({pname}, 网络 '{net}') "
                                f"手册限制最大灌/拉电流 ≤ 3mA 且翻转频率受限，当前{bkp_reason}！易损伤备份域电源开关并干扰 RTC，请迁移至普通 GPIO"
                            ),
                            designators=[des, *uniq_inv[:4]],
                            net_name=net,
                            location_mil=(round(comp.x, 1), round(comp.y, 1)),
                            metrics=metrics_bkp,
                        )
                    )

        # Rule 4b: STM32_OSC_PIN_CONFLICT (Main HSE crystal pins OSC_IN/OSC_OUT simultaneously wired to non-crystal peripherals)
        is_hse_pin = ("OSC32" not in pname_u) and (
            "OSC_IN" in pname_u or "OSC_OUT" in pname_u or port in ("PD0", "PD1", "PH0", "PH1", "PF0", "PF1")
        )
        if is_hse_pin and other_cids and any(roles.get(oc) == "crystal" for oc in other_cids):
            osc_bad_des: list[str] = []
            for oc in other_cids:
                r_oc = roles.get(oc, "other")
                if r_oc in ("crystal", "testpoint_or_jumper"):
                    continue
                if r_oc == "capacitor":
                    fnets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                    if fnets and _is_gnd_net(fnets[0]):
                        continue
                if r_oc == "resistor":
                    fnets = [fn for fn in comp_pins.get(oc, {}).values() if fn and fn != net]
                    if fnets and (fnets[0] in mcu_osc_nets or any(roles.get(fc) == "crystal" for fc in net_to_comps.get(fnets[0], set()))):
                        continue
                osc_bad_des.append(doc.components[oc].designator or oc)
            if osc_bad_des:
                uniq_osc = sorted(set(osc_bad_des))
                findings.append(
                    PreflightFinding(
                        code="STM32_OSC_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"STM32 主晶振引脚复用冲突：{des} ({dev_disp}) 的 #{pn}({pname}, 网络 '{net}') "
                            f"已接外部无源晶振，同时又误连了外设器件 {uniq_osc}，必导致 HSE 主时钟无法起振！"
                        ),
                        designators=[des, *uniq_osc[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={
                            "pin": pn,
                            "port": port or pname,
                            "pin_name": pname,
                            "connected_to": uniq_osc,
                            "has_crystal": True,
                            "remap_eligible": False,
                        },
                    )
                )

    return findings
_STM32F103CX_48_PINMAP: dict[str, str] = {
    "1": "VBAT", "2": "PC13-TAMPER-RTC", "3": "PC14-OSC32_IN", "4": "PC15-OSC32_OUT",
    "5": "PD0-OSC_IN", "6": "PD1-OSC_OUT", "7": "NRST", "8": "VSSA", "9": "VDDA",
    "10": "PA0-WKUP", "11": "PA1", "12": "PA2", "13": "PA3", "14": "PA4", "15": "PA5",
    "16": "PA6", "17": "PA7", "18": "PB0", "19": "PB1", "20": "PB2/BOOT1",
    "21": "PB10", "22": "PB11", "23": "VSS", "24": "VDD", "25": "PB12", "26": "PB13",
    "27": "PB14", "28": "PB15", "29": "PA8", "30": "PA9", "31": "PA10", "32": "PA11",
    "33": "PA12", "34": "PA13/SWDIO", "35": "VSS", "36": "VDD", "37": "PA14/SWCLK",
    "38": "PA15/JTDI", "39": "PB3/JTDO", "40": "PB4/NJTRST", "41": "PB5", "42": "PB6",
    "43": "PB7", "44": "BOOT0", "45": "PB8", "46": "PB9", "47": "VSS", "48": "VDD",
}

_STM32G431CT_LQFP48_PINMAP: dict[str, str] = {
    "1": "VBAT", "2": "PC13", "3": "PC14-OSC32_IN", "4": "PC15-OSC32_OUT",
    "5": "PF0-OSC_IN", "6": "PF1-OSC_OUT", "7": "PG10-NRST", "8": "PA0", "9": "PA1",
    "10": "PA2", "11": "PA3", "12": "PA4", "13": "PA5", "14": "PA6", "15": "PA7",
    "16": "PB0", "17": "PB1", "18": "PB2", "19": "VSSA", "20": "VREF+", "21": "VDDA",
    "22": "PB10", "23": "VSS", "24": "VDD", "25": "PB11", "26": "PB12", "27": "PB13",
    "28": "PB14", "29": "PB15", "30": "PA8", "31": "PA9", "32": "PA10", "33": "PA11",
    "34": "PA12", "35": "VSS", "36": "VDD", "37": "PA13/SWDIO", "38": "PA14/SWCLK",
    "39": "PA15/JTDI", "40": "PB3/JTDO", "41": "PB4/NJTRST", "42": "PB5", "43": "PB6",
    "44": "PB7", "45": "PB8-BOOT0", "46": "PB9", "47": "VSS", "48": "VDD",
}

_STM32G431CU_UFQFPN48_PINMAP: dict[str, str] = {
    "1": "VBAT", "2": "PC13", "3": "PC14-OSC32_IN", "4": "PC15-OSC32_OUT",
    "5": "PF0-OSC_IN", "6": "PF1-OSC_OUT", "7": "PG10-NRST", "8": "PA0", "9": "PA1",
    "10": "PA2", "11": "PA3", "12": "PA4", "13": "PA5", "14": "PA6", "15": "PA7",
    "16": "PC4", "17": "PB0", "18": "PB1", "19": "PB2", "20": "VREF+", "21": "VDDA",
    "22": "PB10", "23": "VDD", "24": "PB11", "25": "PB12", "26": "PB13", "27": "PB14",
    "28": "PB15", "29": "PC6", "30": "PA8", "31": "PA9", "32": "PA10", "33": "PA11",
    "34": "PA12", "35": "VDD", "36": "PA13/SWDIO", "37": "PA14/SWCLK", "38": "PA15/JTDI",
    "39": "PC10", "40": "PC11", "41": "PB3/JTDO", "42": "PB4/NJTRST", "43": "PB5",
    "44": "PB6", "45": "PB7", "46": "PB8-BOOT0", "47": "PB9", "48": "VDD", "49": "VSS",
}

_STM32_SWD_NET_KEYWORDS = (
    "SWD", "SWDIO", "SWCLK", "JTMS", "JTCK", "STLINK", "ST_LINK", "ST-LINK", "DBG", "DEBUG",
)
_STM32_JTAG_NET_KEYWORDS = (
    "JTAG", "JTDI", "JTDO", "NJTRST", "JTRST", "TRACESWO", "SWO", "TDI", "TDO", "TRST", "STLINK", "DBG", "DEBUG",
)
_STM32_HEAVY_LOAD_KEYWORDS = ("RELAY", "继电器", "BUZZER", "蜂鸣器", "SOLENOID", "电磁阀", "MOTOR", "SPEAKER", "喇叭")


def extract_stm32_port_pin(pin_name: str) -> str | None:
    """Extract canonical STM32 GPIO port token `PA0..PK15` from pin names like 'PA13/SWDIO', 'PC13-TAMPER-RTC'."""
    u = pin_name.strip().upper()
    if not u:
        return None
    m = re.search(r"(?:^|[^A-Z0-9])(P[A-K](?:1[0-5]|[0-9]))(?=$|[^A-Z0-9])", u)
    return m.group(1) if m else None


def infer_stm32_48pin_table(full_u: str) -> dict[str, str] | None:
    """Return exact 48-pin datasheet pinmap ONLY for explicit 48-pin STM32F10xCx / STM32G4xxCx models."""
    u = full_u.upper()
    if re.search(r"\bSTM32F10[123]C[468B][TU][0-9A-Z]*\b", u):
        return _STM32F103CX_48_PINMAP
    if re.search(r"\bSTM32G4(?:31|41|73|74|91)C[68BC]T[0-9A-Z]*\b", u):
        return _STM32G431CT_LQFP48_PINMAP
    if re.search(r"\bSTM32G4(?:31|41|73|74|91)C[68BC]U[0-9A-Z]*\b", u):
        return _STM32G431CU_UFQFPN48_PINMAP
    return None


def _is_stm32_device(full_u: str) -> tuple[bool, str]:
    """Return (is_stm32, subseries_tag like 'F1', 'F4', 'G4', 'H7', or '')."""
    u = full_u.upper()
    m = re.search(r"\bSTM32([CFGHLMUW][0-9B-Z])", u)
    if m:
        return True, m.group(1)
    if "STM32" in u:
        return True, ""
    return False, ""


def audit_mcu_pinmux_traps(doc: PcbDocument) -> list[PreflightFinding]:
    """Check MCU modules/SoCs for datasheet-prohibited pin usages & strapping pull-up traps."""
    findings: list[PreflightFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if roles.get(cid) != "ic":
            continue
        des = comp.designator or cid
        dev_u = _extract_device_name(comp).upper()
        lcsc_name_u = str(comp.attrs.get("LCSC Part Name") or "").upper()
        val_u = str(comp.attrs.get("Value") or "").upper()
        full_u = f"{dev_u} {lcsc_name_u} {val_u}"

        is_stm32, stm32_sub = _is_stm32_device(full_u)
        if is_stm32:
            findings.extend(
                _audit_stm32_component_traps(
                    doc, cid, comp, full_u, stm32_sub, comp_pins, net_to_comps, roles
                )
            )
            continue

        is_esp32s3 = "ESP32-S3" in full_u or "ESP32S3" in full_u
        has_octal_psram = is_esp32s3 and bool(re.search(r"(?:N\d+R8|N\d+R16|-R8\b|-R16\b)", full_u))
        is_classic_esp32 = ("ESP32-WROOM-32" in full_u or "ESP32-D0WD" in full_u) and not is_esp32s3

        if not (is_esp32s3 or is_classic_esp32):
            continue

        pmeta = doc.component_pin_meta.get(cid, {})
        pmap = comp_pins.get(cid, {})
        all_pnums = sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s))

        for pn in all_pnums:
            net = (pmap.get(pn) or pmeta.get(pn, {}).get("net", "")).strip()
            pname = str(pmeta.get(pn, {}).get("name") or "").strip()
            if not net or not pname:
                continue
            gpio_n = _extract_gpio_number(pname)
            if gpio_n is None:
                continue

            other_cids = [oc for oc in net_to_comps.get(net, set()) if oc != cid]
            has_traces = bool(doc.net_lines(net) or doc.net_arcs(net))
            if not other_cids and not has_traces:
                continue
            other_des = sorted(
                {
                    doc.components[oc].designator or oc
                    for oc in other_cids
                    if oc in doc.components and roles.get(oc) != "testpoint_or_jumper"
                }
            )

            # Rule 1: ESP32-S3 R8/R16 Octal PSRAM internal GPIO35 / GPIO36 / GPIO37 conflict!
            if has_octal_psram and gpio_n in (35, 36, 37) and other_des:
                findings.append(
                    PreflightFinding(
                        code="MCU_OCTAL_PSRAM_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"嵌入式主控致命引脚冲突：{des} ({_extract_device_name(comp)}) 内置八线 Octal PSRAM，"
                            f"引脚 #{pn}({pname}/GPIO{gpio_n}) 已被模组内部 PSRAM 总线占用，外部却连接了器件 {other_des} "
                            f"(网络 '{net}')！开启 PSRAM 后必引发总线冲突死机，请改派至空闲 GPIO"
                        ),
                        designators=[des, *other_des[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"gpio": gpio_n, "pin": pn, "connected_to": other_des},
                    )
                )

            # Rule 2: ESP32-S3 GPIO45 (VDD_SPI voltage strapping) / GPIO46 hard external pull-up trap!
            if is_esp32s3 and gpio_n in (45, 46):
                for oc in other_cids:
                    if roles.get(oc) == "resistor":
                        onets = [n for n in comp_pins.get(oc, {}).values() if n and n != net]
                        if onets and _is_power_net(onets[0]):
                            rv = parse_resistance_ohm(doc.components[oc])
                            if rv is None or rv <= 50_000.0:
                                r_des = doc.components[oc].designator or oc
                                findings.append(
                                    PreflightFinding(
                                        code="MCU_STRAPPING_PIN_HAZARD",
                                        severity="CRITICAL" if gpio_n == 45 else "WARNING",
                                        confidence="CONFIRMED",
                                        category="boot_interface",
                                        message=(
                                            f"ESP32-S3 启动 Strapping 引脚陷阱：{des} 的 GPIO{gpio_n} (网络 '{net}') "
                                            f"被电阻 {r_des} 上拉至电源轨 '{onets[0]}'！"
                                            + (
                                                "GPIO45 上电为高会将内部 VDD_SPI 切换为 1.8V，导致 3.3V Flash/PSRAM 无法启动！"
                                                if gpio_n == 45
                                                else "GPIO46 严禁外部硬上拉，否则影响 ROM 启动模式判定！"
                                            )
                                        ),
                                        designators=[des, r_des],
                                        net_name=net,
                                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                        metrics={"gpio": gpio_n, "pullup_resistor": r_des, "rail": onets[0]},
                                    )
                                )

            # Rule 3: Classic ESP32 internal SPI Flash pins GPIO6..11 exposed to external circuitry
            if is_classic_esp32 and 6 <= gpio_n <= 11 and other_des:
                findings.append(
                    PreflightFinding(
                        code="MCU_INTERNAL_FLASH_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"ESP32 内部 Flash 总线冲突：{des} 的 GPIO{gpio_n} (引脚 #{pn}, 网络 '{net}') "
                            f"直连模组内部 SPI Flash，外部误接了 {other_des}，上电必无法从 Flash 启动！"
                        ),
                        designators=[des, *other_des[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )

    return findings


def generate_firmware_pin_header(doc: PcbDocument) -> str:
    """Generate a ready-to-compile C/C++ `board_pins.h` firmware header from actual PCB MCU wiring."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    project_name = (
        doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem
    )

    lines = [
        "/**",
        f" * @file board_pins.h",
        f" * @brief Auto-generated by RF-Pilot for EasyEDA from PCB netlist ({project_name})",
        " *        Zero manual transcription error — directly reflects physical PCB routing.",
        " */",
        "#pragma once",
        "",
    ]

    macro_used: set[str] = set()
    stm32_ports_guarded: set[str] = set()
    mcu_count = 0
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if roles.get(cid) != "ic":
            continue
        pmeta = doc.component_pin_meta.get(cid, {})
        pmap = comp_pins.get(cid, {})
        if len(pmeta) + len(pmap) < 8:
            continue
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        full_u = f"{dev} {comp.attrs.get('LCSC Part Name', '')} {comp.attrs.get('Value', '')}".upper()
        fb_48 = infer_stm32_48pin_table(full_u)
        has_named_pmeta = any(bool(str(v.get("name") or "").strip()) for v in pmeta.values())
        mcu_count += 1
        lines.append(f"/* === {des}: {dev} === */")
        all_pnums = sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s))
        mcu_define_lines: list[str] = []
        mcu_new_ports: list[str] = []
        for pn in all_pnums:
            net = (pmap.get(pn) or pmeta.get(pn, {}).get("net", "")).strip()
            pname = str(pmeta.get(pn, {}).get("name") or "").strip()
            if not pname and fb_48 is not None and not has_named_pmeta:
                pname = fb_48.get(pn, "")
            if not net or _is_gnd_net(net) or _is_power_net(net) or net.startswith("$"):
                continue
            gpio_n = _extract_gpio_number(pname)
            stm32_port = extract_stm32_port_pin(pname) if gpio_n is None else None
            if gpio_n is not None:
                val_tok = str(gpio_n)
                comment_pin = pname or f"pin {pn}"
            elif stm32_port is not None:
                val_tok = stm32_port
                if stm32_port not in stm32_ports_guarded:
                    stm32_ports_guarded.add(stm32_port)
                    mcu_new_ports.append(stm32_port)
                comment_pin = f"{stm32_port}, pin {pn}" if pname.upper() == stm32_port else f"{pname}, pin {pn}"
            else:
                val_tok = f"/* Pin {pn} ({pname or '?'}) */ {pn if pn.isdigit() else 0}"
                comment_pin = pname or f"pin {pn}"
            clean_net = re.sub(r"[^A-Z0-9]+", "_", net.upper()).strip("_")
            if not clean_net or clean_net[0].isdigit():
                clean_net = f"NET_{clean_net}"
            macro = f"PIN_{clean_net}"
            if macro in macro_used:
                macro = f"PIN_{re.sub(r'[^A-Z0-9]+', '_', des.upper())}_{clean_net}"
            macro_used.add(macro)
            peers = sorted(
                {
                    doc.components[oc].designator or oc
                    for oc in net_to_comps.get(net, set())
                    if oc != cid and oc in doc.components
                }
            )
            peer_comment = f"  // -> {', '.join(peers[:5])} ({comment_pin})" if peers else f"  // ({comment_pin})"
            mcu_define_lines.append(f"#define {macro:<32} {val_tok}{peer_comment}")
        for pt in mcu_new_ports:
            p_bank = pt[1]
            p_idx = int(pt[2:])
            hex_id = ((ord(p_bank) - ord("A")) << 4) | p_idx
            lines.append(f"#ifndef {pt}")
            lines.append(f"#define {pt:<8} 0x{hex_id:02X}  /* GPIO{p_bank}, GPIO_PIN_{p_idx} */")
            lines.append("#endif")
        lines.extend(mcu_define_lines)
        lines.append("")

    if mcu_count == 0:
        lines.append("/* No multi-pin MCU/SoC with named GPIO signals detected in this PCB snapshot. */")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 2. Board-Level Multi-Domain Surgical Fixer + LCSC BOM + ECO Generator
# ---------------------------------------------------------------------------
@dataclass
class BoardSurgeryResult:
    project_name: str
    output_epcb2: str
    report_html: str
    eco_markdown_path: str
    firmware_header_path: str
    before_findings_count: int
    after_findings_count: int
    before_critical_count: int
    after_critical_count: int
    bom_csv_path: str = ""
    antenna_keepouts_added: int = 0
    power_segments_widened: int = 0
    hs_return_vias_added: int = 0
    stackup_written: str | None = None
    lcsc_bom_recommendations: list[dict[str, Any]] = field(default_factory=list)
    actions: list[dict[str, Any]] = field(default_factory=list)
    live_canvas_applied: dict[str, Any] | None = None
    live_canvas_operations: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _compute_module_antenna_keepout_targets(doc: PcbDocument) -> list[tuple[str, str, list[tuple[float, float]], list[int]]]:
    """Return [(designator, dev_name, polygon_coords, missing_layer_ids)] for modules needing keepout regions."""
    copper_layers = doc.copper_layer_ids() or [1, 2]
    keepout_polys_by_layer: dict[int, list[Any]] = {}
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane:
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty:
                if rg.layer_id == 12:
                    for cl in copper_layers:
                        keepout_polys_by_layer.setdefault(cl, []).append(gp)
                else:
                    keepout_polys_by_layer.setdefault(rg.layer_id, []).append(gp)

    pour_nets_by_layer: dict[int, set[str]] = {}
    for pr in doc.pours.values():
        if pr.net_name:
            pour_nets_by_layer.setdefault(pr.layer_id, set()).add(pr.net_name)

    targets: list[tuple[str, str, list[tuple[float, float]], list[int]]] = []
    for comp in doc.components.values():
        dev_str = str(comp.attrs.get("DeviceName") or comp.attrs.get("Name") or "").upper()
        fp_str = str(comp.attrs.get("FootprintName") or "").upper()
        combined = f"{dev_str} {fp_str}"
        if not any(kw in combined for kw in PCB_ANTENNA_MODULE_KEYWORDS):
            continue
        if any(ext_tag in combined for ext_tag in ("WROOM-1U", "WROOM-32U", "WROOM-02U", "-1U-", "-32U")):
            continue

        fp_uuid = str(comp.attrs.get("Footprint") or "")
        pad_bb = doc.footprint_pad_bboxes.get(fp_uuid)
        body_bb = doc.footprint_body_bboxes.get(fp_uuid)
        local_ant_box: Polygon | None = None
        if pad_bb and body_bb:
            px0, py0, px1, py1 = pad_bb
            bx0, by0, bx1, by1 = body_bb
            overhangs = [
                ("+Y", by1 - py1, box(bx0, py1 + 15.0, bx1, by1)),
                ("-Y", py0 - by0, box(bx0, by0, bx1, py0 - 15.0)),
                ("+X", bx1 - px1, box(px1 + 15.0, by0, bx1, by1)),
                ("-X", px0 - bx0, box(bx0, by0, px0 - 15.0, by1)),
            ]
            _, best_ov, cand_box = max(overhangs, key=lambda item: item[1])
            if best_ov >= 120.0:
                local_ant_box = cand_box
        if local_ant_box is None:
            local_ant_box = box(-340.0, 355.0, 340.0, 620.0)

        world_ant = local_ant_box
        if comp.layer_id == 2:
            world_ant = affinity.scale(world_ant, xfact=1.0, yfact=-1.0, origin=(0.0, 0.0))
        if abs(comp.angle) > 1e-6:
            world_ant = affinity.rotate(world_ant, comp.angle, origin=(0.0, 0.0))
        world_ant = affinity.translate(world_ant, xoff=comp.x, yoff=comp.y)
        ant_area = max(world_ant.area, 1.0)

        missing_layers: list[int] = []
        has_any_pour_intrusion = False
        for lid in copper_layers:
            kpolys = keepout_polys_by_layer.get(lid, [])
            has_k = any(kp.intersection(world_ant).area / ant_area >= 0.5 for kp in kpolys)
            if not has_k:
                missing_layers.append(lid)
                for pnet in pour_nets_by_layer.get(lid, set()):
                    cgeom = build_layer_copper_geometry(doc, lid, pnet)
                    if not cgeom.is_empty and cgeom.intersects(world_ant):
                        if cgeom.intersection(world_ant).area / ant_area >= 0.05:
                            has_any_pour_intrusion = True

        if has_any_pour_intrusion and missing_layers:
            coords = [(round(float(x), 3), round(float(y), 3)) for x, y in list(world_ant.exterior.coords)[:-1]]
            targets.append((comp.designator or comp.id, _extract_device_name(comp), coords, missing_layers))
    return targets


def _recommend_lcsc_bom_for_findings(doc: PcbDocument, findings: list[PreflightFinding]) -> list[dict[str, Any]]:
    """Automatically query real LCSC Mall replacement parts for component-value / voltage-rating findings."""
    recs: list[dict[str, Any]] = []
    seen_keys: set[tuple[str, str]] = set()
    des_to_comp = {(c.designator or cid): c for cid, c in doc.components.items()}

    for f in findings:
        des = f.designators[0] if f.designators else ""
        if (f.code, des) in seen_keys:
            continue

        comp = des_to_comp.get(des)
        fp_raw = str((comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "") if comp else "")
        pkg = next((p for p in ("0402", "0603", "0805", "1206") if p in fp_raw), "0603")

        if f.code in ("CAP_VOLTAGE_OVERSTRESS", "CAP_VOLTAGE_DERATING_INSUFFICIENT"):
            seen_keys.add((f.code, des))
            rail_v = float(f.metrics.get("rail_voltage_v") or 12.0)
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            val_s = str((comp.attrs.get("Value") or "10uF") if comp else "10uF").strip()
            if val_s.startswith("={") or not val_s:
                val_s = "10uF"
            srch = search_lcsc_components(value=val_s, package=pkg, min_voltage_v=req_v, prefer_basic=True, limit=3)
            if not srch.get("candidates") and pkg == "0603":
                srch = search_lcsc_components(value=val_s, package="0805", min_voltage_v=req_v, prefer_basic=True, limit=3)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des,
                    "net_name": f.net_name,
                    "reason": f"电源轨 '{f.net_name}' (~{rail_v:g}V) 需耐压 ≥ {req_v:g}V 的可靠 MLCC 电容",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code in ("TYPEC_CC1_CC2_SHARED_RESISTOR", "TYPEC_CC_RESISTOR_WRONG_VALUE"):
            seen_keys.add((f.code, des))
            srch = search_lcsc_components(value="5.1kΩ", package=pkg, prefer_basic=True, limit=3)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des,
                    "net_name": f.net_name,
                    "reason": "USB Type-C Sink 规范要求 CC1 与 CC2 各自独立配置 1 颗 5.1kΩ ±1% 下拉电阻至 GND",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code in ("I2C_PULLUP_MISSING", "I2C_PULLUP_OUT_OF_RANGE") and len(recs) < 6:
            seen_keys.add((f.code, f.net_name))
            srch = search_lcsc_components(value="4.7kΩ", package="0603", prefer_basic=True, limit=2)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des or f.net_name,
                    "net_name": f.net_name,
                    "reason": f"I2C 开漏总线 '{f.net_name}' 标准外部上拉电阻（4.7kΩ，嘉立创 SMT 基础库免换料费）",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code == "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP" and len(recs) < 8:
            seen_keys.add((f.code, f.net_name))
            srch = search_lcsc_components(value="100nF", package="0402", min_voltage_v=16.0, prefer_basic=True, limit=2)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": f.net_name,
                    "net_name": f.net_name,
                    "reason": f"高速信号 '{f.net_name}' 异网参考面换层孔旁就近跨接 {f.metrics.get('ref_a')}↔{f.metrics.get('ref_b')} 的高频缝合电容",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
    return recs


def apply_board_level_surgery(
    doc: PcbDocument,
    output_dir: str | Path,
    *,
    fix_module_antennas: bool = True,
    fix_power_trunks: bool = True,
    fix_hs_return_vias: bool = True,
    write_stackup_name: str | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> BoardSurgeryResult:
    """Execute collision-safe board-level repairs, LCSC BOM matching, `board_pins.h`, and `ECO.md` generation."""
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    before_rep: PreflightReport = run_preflight_audit(doc)
    patcher = SafeEpcb2Patcher(doc)
    pad_to_comp = _match_pad_to_comp(doc)
    board_poly = _board_bounds_polygon(doc)

    actions: list[dict[str, Any]] = []
    live_ops: dict[str, Any] = {
        "line_width_updates": [],
        "delete_line_ids": [],
        "create_lines": [],
        "create_vias": [],
        "create_keepout_regions": [],
    }

    # 1. Optional physical stackup LAYER_PHYS write-back
    stackup_written: str | None = None
    if write_stackup_name:
        if write_stackup_name not in JLCPCB_STACKUPS:
            raise ValueError(f"Unknown stackup '{write_stackup_name}'. Available: {list(JLCPCB_STACKUPS)}")
        st = JLCPCB_STACKUPS[write_stackup_name]
        pp_mil = st.prepreg_h_mm / MIL_TO_MM
        tot_mil = (1.0 if "0410" in write_stackup_name else (1.2 if "12" in write_stackup_name else 1.6)) / MIL_TO_MM
        written_lids = patcher.write_stackup_layer_phys(
            prepreg_h_mil=pp_mil,
            er=st.er,
            loss_tangent=st.loss_tangent,
            material_label=write_stackup_name,
            total_board_mil=tot_mil,
        )
        if written_lids:
            stackup_written = write_stackup_name
            actions.append(
                {
                    "action": "WRITE_STACKUP_LAYER_PHYS",
                    "detail": f"已将板厂真实叠层 {write_stackup_name} (介质厚 {st.prepreg_h_mm} mm, Er={st.er}) 写入 .epcb2 LAYER_PHYS ({len(written_lids)} 条物理层记录)",
                }
            )

    # 2. Wireless module onboard PCB-antenna all-layer PROHIBIT keepouts
    ant_added = 0
    if fix_module_antennas:
        for des, dev, coords, missing_lids in _compute_module_antenna_keepout_targets(doc):
            for lid in missing_lids:
                patcher.add_keepout_polygon(
                    layer_id=lid,
                    coords=coords,
                    name=f"ANT_KEEPOUT_{des}_L{lid}",
                    prohibit_types=["TRACK", "COPPER", "PLANE"],
                )
                ant_added += 1
            live_ops["create_keepout_regions"].append(
                {
                    "name": f"ANT_KEEPOUT_{des}",
                    "layers": missing_lids,
                    "coords": [[x, y] for x, y in coords],
                }
            )
            actions.append(
                {
                    "action": "ADD_MODULE_ANTENNA_KEEPOUT",
                    "detail": f"已为无线模组 {des} ({dev}) 板载天线辐射区在铜层 {missing_lids} 自动写入全层 PROHIBIT 禁铺铜/禁走线挖空区（重铺铜后自动退回入侵铜皮）",
                }
            )

    # 3. Collision-safe widening of skinny power trunk segments (`POWER_TRUNK_NECKDOWN`)
    pwr_widened = 0
    if fix_power_trunks:
        neckdowns = [it for it in check_power_trunk_capacity(doc, pad_to_comp) if it.code == "POWER_TRUNK_NECKDOWN"]
        flagged_rails = sorted({it.net_name for it in neckdowns if it.net_name})
        obs_cache: dict[tuple[str, int], Any] = {}
        for rail in flagged_rails:
            rail_widened_here = 0
            for ln in list(doc.lines.values()):
                if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= target_power_width_mil - 0.2:
                    continue
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if seg_ls.length < 18.0:
                    continue
                okey = (rail.upper(), ln.layer_id)
                if okey not in obs_cache:
                    obs_cache[okey] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                f_obs = obs_cache[okey]
                d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
                max_safe_w = 2.0 * (d_obs - min_clearance_mil)
                cand_w = round(min(target_power_width_mil, max_safe_w), 2)
                if cand_w >= ln.width + 1.5 and cand_w >= 14.0:
                    patcher.update_line(ln, width=cand_w)
                    live_ops["line_width_updates"].append({"id": ln.id, "width_mil": cand_w})
                    pwr_widened += 1
                    rail_widened_here += 1
            if rail_widened_here > 0:
                actions.append(
                    {
                        "action": "WIDEN_POWER_TRUNK",
                        "detail": f"电源干路 '{rail}' 共 {rail_widened_here} 段细导线已在确保异网安全间距 ≥ {min_clearance_mil} mil 前提下自动防撞加粗至最高 {target_power_width_mil} mil",
                    }
                )

    # 4. Companion ground return-path SUTURE vias for single-ended high-speed clock layer transitions
    hs_vias_added = 0
    if fix_hs_return_vias:
        hs_issues = [it for it in audit_high_speed_return_paths(doc) if it.code == "HS_VIA_MISSING_RETURN_VIA"]
        copper_layers = doc.copper_layer_ids() or [1, 2]
        placed_pts: list[tuple[float, float]] = [(v.center_x, v.center_y) for v in doc.vias.values()]
        via_rad = 23.622 / 2.0
        for issue in hs_issues:
            if issue.location_mil is None:
                continue
            vx, vy = issue.location_mil
            ref_net = str(issue.metrics.get("ref_net") or "GND")
            all_layer_obs = [_build_foreign_obstacles(doc, {ref_net}, lid) for lid in copper_layers]
            best_pt: tuple[float, float] | None = None
            for radius in (42.0, 54.0, 66.0, 78.0):
                for deg in range(0, 360, 30):
                    rad = math.radians(deg)
                    cx = round(vx + radius * math.cos(rad), 2)
                    cy = round(vy + radius * math.sin(rad), 2)
                    cand_disc = Point(cx, cy).buffer(via_rad + min_clearance_mil)
                    if board_poly is not None and not board_poly.buffer(-15.0).contains(Point(cx, cy)):
                        continue
                    if any(math.hypot(cx - px, cy - py) < 23.622 + min_clearance_mil for px, py in placed_pts):
                        continue
                    if any((not obs.is_empty and obs.intersects(cand_disc)) for obs in all_layer_obs):
                        continue
                    best_pt = (cx, cy)
                    break
                if best_pt is not None:
                    break
            if best_pt is not None:
                patcher.add_stitching_via(best_pt[0], best_pt[1], net_name=ref_net)
                placed_pts.append(best_pt)
                live_ops["create_vias"].append(
                    {"net": ref_net, "x": best_pt[0], "y": best_pt[1], "hole_mil": 11.811, "diameter_mil": 23.622, "suture": True}
                )
                hs_vias_added += 1
                actions.append(
                    {
                        "action": "ADD_HS_RETURN_VIA",
                        "detail": f"已在高速时钟 '{issue.net_name}' 换层孔 ({vx:.1f}, {vy:.1f}) 旁 ({best_pt[0]:.1f}, {best_pt[1]:.1f}) mil 自动补打防撞伴随 '{ref_net}' 回流地过孔",
                    }
                )

    out_epcb2 = patcher.write_to_project(patched_proj_dir)
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")
    fw_header_text = generate_firmware_pin_header(after_doc)
    fw_header_path = out_root / "board_pins.h"
    fw_header_path.write_text(fw_header_text, encoding="utf-8", newline="\n")

    bom_csv_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    bom_recs = _recommend_lcsc_bom_for_findings(after_doc, before_rep.findings)

    # Optional live canvas execution in user's open EasyEDA Pro window!
    live_res: dict[str, Any] | None = None
    has_live_ops = any(bool(live_ops[k]) for k in ("line_width_updates", "delete_line_ids", "create_lines", "create_vias", "create_keepout_regions"))
    if apply_to_live_easyeda and has_live_ops:
        cli = LcedaCli()
        live_res = cli.apply_live_canvas_operations(
            live_ops,
            session_id=live_session_id,
            backup_dir=out_root / "live_backup",
            rebuild_copper=True,
            run_drc=True,
            highlight_after=True,
        )

    # Render clean Markdown Engineering Change Order (`ECO.md`)
    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=actions,
        bom_recs=bom_recs,
        out_epcb2=out_epcb2,
        fw_header_path=fw_header_path,
        bom_csv_path=Path(bom_csv_info["bom_csv_path"]),
        live_res=live_res,
    )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    return BoardSurgeryResult(
        project_name=before_rep.project_name,
        output_epcb2=str(out_epcb2),
        report_html=str(report_html),
        eco_markdown_path=str(eco_path),
        firmware_header_path=str(fw_header_path),
        bom_csv_path=str(bom_csv_info["bom_csv_path"]),
        before_findings_count=len(before_rep.findings),
        after_findings_count=len(after_rep.findings),
        before_critical_count=before_rep.confirmed_critical_count,
        after_critical_count=after_rep.confirmed_critical_count,
        antenna_keepouts_added=ant_added,
        power_segments_widened=pwr_widened,
        hs_return_vias_added=hs_vias_added,
        stackup_written=stackup_written,
        lcsc_bom_recommendations=bom_recs,
        actions=actions,
        live_canvas_applied=live_res,
        live_canvas_operations=live_ops,
    )


def _render_eco_markdown(
    *,
    project_name: str,
    before_rep: PreflightReport,
    after_rep: PreflightReport,
    actions: list[dict[str, Any]],
    bom_recs: list[dict[str, Any]],
    out_epcb2: Path,
    fw_header_path: Path | None = None,
    bom_csv_path: Path | None = None,
    live_res: dict[str, Any] | None = None,
    native_erc: dict[str, Any] | None = None,
    native_drc: dict[str, Any] | None = None,
) -> str:
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    lines = [
        f"# 工程变更记录单 (Engineering Change Order — `{project_name}`)",
        "",
        f"- **生成时间**：`{ts}`",
        f"- **交付新版工程文件**：`{out_epcb2}`",
    ]
    if fw_header_path is not None:
        lines.append(f"- **配套嵌入式引脚头文件**：`{fw_header_path}`")
    if bom_csv_path is not None:
        lines.append(f"- **嘉立创 SMT 生产 BOM 表**：`{bom_csv_path}`")
    lines.append(
        f"- **全板风险项收敛**：`{len(before_rep.findings)} 项` → **`{len(after_rep.findings)} 项`**（致命 CRITICAL：`{before_rep.confirmed_critical_count}` → **`{after_rep.confirmed_critical_count}`**）"
    )
    if native_erc and native_erc.get("ran"):
        lines.append(
            f"- **嘉立创EDA 原生原理图 ERC 验签**：`passed={native_erc.get('passed')}`（errors=`{native_erc.get('error_count', 0)}`, warnings=`{native_erc.get('warning_count', 0)}`）"
        )
    if native_drc and native_drc.get("ran"):
        lines.append(
            f"- **嘉立创EDA 原生 PCB DRC 验签**：`passed={native_drc.get('passed')}`（间距冲突=`{native_drc.get('clearance_error_count', 0)}`）"
        )
    if live_res:
        drc_info = live_res.get("native_drc") or {}
        lines.append(
            f"- **嘉立创EDA 活跃窗口实时同步**：✅ 已实时写入画布（原生 DRC 通过=`{drc_info.get('passed')}`, 备份快照=`{live_res.get('backup_snapshot_path')}`）"
        )
    lines.extend(["", "## 一、已自动执行的版图与叠层变更 (PCB Layout & Stackup Changes)", ""])
    if actions:
        for idx, act in enumerate(actions, start=1):
            lines.append(f"{idx}. **`{act['action']}`**：{act['detail']}")
    else:
        lines.append("- 本次无需自动修改 PCB 几何图元。")

    lines.extend(["", "## 二、立创商城真实元器件选型与 BOM 替换清单 (LCSC Mall BOM ECO)", ""])
    if bom_recs:
        lines.append("| 关联问题 | 涉及位号/网络 | 改版原因 | 推荐立创商城料号 (`Cxxxxxx`) | 型号 (MPN) | 封装 / 规格 | 嘉立创 SMT 库别 |")
        lines.append("| :--- | :--- | :--- | :--- | :--- | :--- | :--- |")
        for rec in bom_recs:
            cands = rec.get("candidates") or []
            if cands:
                top = cands[0]
                cls_badge = "✅ 基础库 (免换料费)" if top.get("is_basic_part") else "扩展库"
                spec = f"{top.get('package', '')} / {top.get('value', '')} {top.get('voltage_rating', '')}".strip()
                lines.append(
                    f"| `{rec['finding_code']}` | `{rec['designator']}` | {rec['reason']} | **`{top['lcsc_id']}`** | `{top['mpn']}` | `{spec}` | {cls_badge} |"
                )
    else:
        lines.append("- 当前 BOM 阻容感与耐压参数均达标，无需替换元器件。")

    lines.extend(["", "## 三、残留需人工结合原理图/结构确认事项 (Residual Manual Review)", ""])
    if after_rep.findings:
        for f in after_rep.findings:
            lines.append(f"- **[{f.severity} / `{f.code}`]** (`{f.net_name or ','.join(f.designators)}`): {f.message}")
    else:
        lines.append("- ✅ 全板确定性防呆与电磁检查全部清零通过！")

    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 3. 3-Way Schematic + PCB + JLCPCB SMT BOM Sync & Native ERC/DRC Sign-Off
# ---------------------------------------------------------------------------
_DNP_TOKENS = frozenset({"DNP", "NC", "DNS", "NM", "DO NOT POPULATE", "NOT MOUNTED", "不贴", "空贴"})


def _natural_des_key(des: str) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z_]+)(\d+)(.*)$", des.strip())
    if m:
        return (m.group(1).upper(), int(m.group(2)), m.group(3))
    return (des.strip().upper(), 0, "")


def _is_dnp_component(comp: ComponentPrimitive) -> bool:
    add_bom = str(comp.attrs.get("Add into BOM") or comp.attrs.get("BOM") or "yes").strip().lower()
    if add_bom in ("no", "false", "0"):
        return True
    mounted = str(comp.attrs.get("Mounted") or "yes").strip().lower()
    if mounted in ("no", "false", "0", "dnp", "nc"):
        return True
    val_u = str(comp.attrs.get("Value") or "").strip().upper()
    if val_u in _DNP_TOKENS:
        return True
    return False


def export_jlcpcb_smt_bom_csv(doc: PcbDocument, out_csv: str | Path) -> dict[str, Any]:
    """Export production-ready JLCPCB SMT BOM CSV (`Comment,Designator,Footprint,LCSC Part #`), excluding DNP parts."""
    csv_path = Path(out_csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    comp_pins, _ = _build_comp_net_maps(doc)
    grouped: dict[tuple[str, str, str], list[str]] = {}
    skipped_dnp: list[str] = []
    missing_lcsc: list[str] = []
    populated_cnt = 0
    lcsc_cnt = 0

    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_des_key(kv[1].designator or kv[0])):
        des = (comp.designator or "").strip()
        if not des or des.startswith("={"):
            continue
        role = classify_component_role(doc, cid, comp_pins)
        if role == "testpoint_or_jumper":
            fp_u = str(comp.attrs.get("FootprintName") or "").upper()
            if any(k in fp_u for k in ("TESTPOINT", "TP-", "FIDUCIAL", "HOLE", "MOUNT")):
                continue
        if _is_dnp_component(comp):
            skipped_dnp.append(des)
            continue

        val_s = str(comp.attrs.get("Value") or "").strip()
        if val_s.startswith("={"):
            val_s = ""
        v_rat = str(comp.attrs.get("Voltage Rating") or "").strip()
        if v_rat.startswith("={"):
            v_rat = ""
        mpn_s = str(comp.attrs.get("Manufacturer Part") or "").strip()
        if mpn_s.startswith("={"):
            mpn_s = ""
        comment = val_s or mpn_s or _extract_device_name(comp) or des
        if role == "capacitor" and v_rat and v_rat.upper() not in comment.upper():
            comment = f"{comment} {v_rat}".strip()

        fp_s = str(
            comp.attrs.get("Supplier Footprint")
            or comp.attrs.get("Package")
            or comp.attrs.get("FootprintName")
            or ""
        ).strip()
        if fp_s.startswith("={"):
            fp_s = str(comp.attrs.get("FootprintName") or "").strip()

        raw_lcsc = str(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or "").strip().upper()
        lcsc_id = raw_lcsc if re.match(r"^C[1-9]\d{1,8}$", raw_lcsc) else ""

        populated_cnt += 1
        if lcsc_id:
            lcsc_cnt += 1
        else:
            missing_lcsc.append(des)

        grouped.setdefault((comment, fp_s, lcsc_id), []).append(des)

    with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (comment, fp_s, lcsc_id), des_list in sorted(
            grouped.items(), key=lambda kv: _natural_des_key(kv[1][0])
        ):
            des_sorted = sorted(des_list, key=_natural_des_key)
            writer.writerow([comment, ",".join(des_sorted), fp_s, lcsc_id])

    return {
        "bom_csv_path": str(csv_path),
        "total_populated_parts": populated_cnt,
        "grouped_bom_rows": len(grouped),
        "lcsc_matched_parts": lcsc_cnt,
        "missing_lcsc_designators": missing_lcsc,
        "skipped_dnp_designators": skipped_dnp,
    }


def _enrich_replacement_item(item: dict[str, Any], comp: ComponentPrimitive | None) -> dict[str, Any]:
    """Normalize and enrich a component replacement specification from LCSC catalog if needed."""
    des = str(item.get("designator") or "").strip()
    lcsc_id = str(item.get("lcsc_id") or item.get("supplier_part") or "").strip().upper()
    val = str(item.get("value") or "").strip()
    v_rat = str(item.get("voltage_rating") or "").strip()
    mpn = str(item.get("mpn") or item.get("manufacturer_part") or "").strip()
    mfg = str(item.get("manufacturer") or "").strip()
    pclass = str(item.get("jlcpcb_part_class") or "").strip()
    reason = str(item.get("reason") or "工程改版三端联动器件参数升级").strip()
    min_v = item.get("min_voltage_v")
    min_v_f = float(min_v) if min_v is not None else None

    fp_raw = str((comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "") if comp else "")
    pkg = str(item.get("package") or next((p for p in ("0201", "0402", "0603", "0805", "1206") if p in fp_raw), "")).strip()

    # Enrich missing fields from live/verified LCSC library when lcsc_id or value/min_voltage_v is given
    if (lcsc_id and not mpn) or (not lcsc_id and (val or min_v_f is not None)):
        srch = search_lcsc_components(
            keyword=lcsc_id,
            value=val if not lcsc_id else "",
            package=pkg if not lcsc_id else "",
            min_voltage_v=min_v_f if not lcsc_id else None,
            prefer_basic=True,
            limit=4,
        )
        cands = srch.get("candidates") or []
        chosen = next((c for c in cands if lcsc_id and str(c.get("lcsc_id", "")).upper() == lcsc_id), None) or (
            cands[0] if cands else None
        )
        if chosen:
            lcsc_id = lcsc_id or str(chosen.get("lcsc_id") or "")
            val = val or str(chosen.get("value") or "")
            v_rat = v_rat or str(chosen.get("voltage_rating") or "")
            mpn = mpn or str(chosen.get("mpn") or "")
            mfg = mfg or str(chosen.get("manufacturer") or "")
            pclass = pclass or str(chosen.get("jlcpcb_part_class") or "")

    attr_map: dict[str, str] = {}
    if val:
        attr_map["Value"] = val
    if v_rat:
        attr_map["Voltage Rating"] = v_rat
    if lcsc_id:
        attr_map["Supplier Part"] = lcsc_id
        attr_map["Supplier"] = "LCSC"
    if mpn:
        attr_map["Manufacturer Part"] = mpn
    if mfg:
        attr_map["Manufacturer"] = mfg
    if pclass:
        attr_map["JLCPCB Part Class"] = pclass
    extra = item.get("extra_attrs")
    if isinstance(extra, dict):
        for ek, ev in extra.items():
            if ev is not None and str(ev) != "":
                attr_map[str(ek)] = str(ev)

    return {
        "designator": des,
        "lcsc_id": lcsc_id,
        "value": val,
        "voltage_rating": v_rat,
        "mpn": mpn,
        "manufacturer": mfg,
        "jlcpcb_part_class": pclass,
        "reason": reason,
        "attr_updates": attr_map,
    }


def sync_bom_sch_pcb_and_verify(
    project_path: str | Path,
    output_dir: str | Path,
    *,
    replacements: list[dict[str, Any]] | None = None,
    auto_from_findings: bool = True,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """3-Way Schematic + PCB + JLCPCB SMT BOM component upgrade write-back with native EasyEDA ERC + DRC sign-off."""
    epcb2_list = find_epcb2_files(project_path)
    src_epcb2 = epcb2_list[0]
    doc = parse_epcb2(src_epcb2)
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    before_rep = run_preflight_audit(doc)
    des_to_comp = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}

    merged_specs: list[dict[str, Any]] = []
    explicit_des: set[str] = set()
    for raw_item in replacements or []:
        des_u = str(raw_item.get("designator") or "").strip().upper()
        if not des_u:
            continue
        explicit_des.add(des_u)
        merged_specs.append(_enrich_replacement_item(raw_item, des_to_comp.get(des_u)))

    if auto_from_findings:
        auto_recs = _recommend_lcsc_bom_for_findings(doc, before_rep.findings)
        for rec in auto_recs:
            if rec["finding_code"] not in (
                "CAP_VOLTAGE_OVERSTRESS",
                "CAP_VOLTAGE_DERATING_INSUFFICIENT",
                "TYPEC_CC_RESISTOR_WRONG_VALUE",
                "I2C_PULLUP_OUT_OF_RANGE",
            ):
                continue
            des_u = str(rec.get("designator") or "").strip().upper()
            if not des_u or des_u in explicit_des or des_u not in des_to_comp:
                continue
            cands = rec.get("candidates") or []
            if not cands:
                continue
            top = cands[0]
            explicit_des.add(des_u)
            merged_specs.append(
                _enrich_replacement_item(
                    {
                        "designator": des_to_comp[des_u].designator,
                        "lcsc_id": top.get("lcsc_id", ""),
                        "value": top.get("value", ""),
                        "voltage_rating": top.get("voltage_rating", ""),
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                        "reason": rec.get("reason", ""),
                    },
                    des_to_comp[des_u],
                )
            )

    patcher = SafeEpcb2Patcher(doc)
    sch_replacements_by_des: dict[str, dict[str, str]] = {}
    pcb_updated_designators: list[str] = []
    actions: list[dict[str, Any]] = []
    eco_bom_recs: list[dict[str, Any]] = []

    for spec in merged_specs:
        des = spec["designator"]
        des_u = des.upper()
        attr_updates = spec["attr_updates"]
        if not attr_updates:
            continue
        sch_replacements_by_des[des] = attr_updates
        comp = des_to_comp.get(des_u)
        if comp is not None:
            patcher.update_component_attrs(comp, attr_updates)
            pcb_updated_designators.append(comp.designator or des)
        summary_kv = ", ".join(f"{k}={v}" for k, v in attr_updates.items() if k != "Supplier")
        actions.append(
            {
                "action": "SYNC_SCH_PCB_BOM_COMPONENT",
                "designator": des,
                "detail": f"器件 `{des}` 已完成原理图 + PCB + BOM 三端属性无损同步（{summary_kv}；原因：{spec['reason']}）",
            }
        )
        if spec["lcsc_id"]:
            eco_bom_recs.append(
                {
                    "finding_code": "THREE_WAY_BOM_SYNC",
                    "designator": des,
                    "net_name": "",
                    "reason": spec["reason"],
                    "candidates": [
                        {
                            "lcsc_id": spec["lcsc_id"],
                            "mpn": spec["mpn"] or "-",
                            "package": str(
                                (comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "")
                                if comp
                                else ""
                            ),
                            "value": spec["value"],
                            "voltage_rating": spec["voltage_rating"],
                            "is_basic_part": "BASIC" in spec["jlcpcb_part_class"].upper(),
                        }
                    ],
                }
            )

    out_epcb2 = patcher.write_to_project(patched_proj_dir, sch_replacements_by_des=sch_replacements_by_des)
    patched_esch_files = sorted(patched_proj_dir.rglob("*.esch2"))
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    bom_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")

    format_validation: dict[str, Any] = {"available": False}
    native_erc_dict: dict[str, Any] | None = None
    native_drc_dict: dict[str, Any] | None = None

    if validate_erc_drc:
        if detect_lceda_executable() is not None:
            cli = LcedaCli()
            pcb_fv = cli.format_validate(out_epcb2)
            sch_fvs: dict[str, Any] = {}
            for esch in patched_esch_files:
                sfv = cli.format_validate(esch)
                sch_fvs[esch.name] = {
                    "ok": sfv.ok,
                    "error_count": sfv.error_count,
                    "warning_count": sfv.warning_count,
                }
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
                drc_res = cli.run_native_drc(
                    open_candidates[0],
                    headless=True,
                    rebuild_copper=False,
                    save_after_rebuild=False,
                )
                native_drc_dict = {
                    "ran": drc_res.ran,
                    "passed": drc_res.passed,
                    "clearance_error_count": drc_res.clearance_error_count,
                    "total_leaf_errors": drc_res.total_leaf_errors,
                    "by_category": drc_res.by_category,
                    "summary": drc_res.summary,
                }

    live_res: dict[str, Any] | None = None
    if apply_to_live_easyeda and merged_specs:
        cli = LcedaCli()
        live_res = cli.sync_live_components_and_verify(
            merged_specs,
            session_id=live_session_id,
            backup_dir=out_root / "live_backup",
            run_erc=True,
            run_drc=True,
        )

    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=actions,
        bom_recs=eco_bom_recs,
        out_epcb2=out_epcb2,
        bom_csv_path=Path(bom_info["bom_csv_path"]),
        live_res=live_res,
        native_erc=native_erc_dict,
        native_drc=native_drc_dict,
    )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    return {
        "project_name": before_rep.project_name,
        "patched_project_dir": str(patched_proj_dir),
        "patched_epcb2": str(out_epcb2),
        "patched_schematic_files": [str(p) for p in patched_esch_files],
        "bom_jlcpcb_smt": bom_info,
        "eco_markdown_path": str(eco_path),
        "report_html": str(report_html),
        "synced_components_count": len(actions),
        "pcb_updated_designators": pcb_updated_designators,
        "schematic_requested_designators": list(sch_replacements_by_des.keys()),
        "replacements_applied": merged_specs,
        "before_findings_count": len(before_rep.findings),
        "after_findings_count": len(after_rep.findings),
        "before_critical_count": before_rep.confirmed_critical_count,
        "after_critical_count": after_rep.confirmed_critical_count,
        "format_validation": format_validation,
        "native_erc": native_erc_dict,
        "native_drc": native_drc_dict,
        "live_easyeda_sync": live_res,
    }
