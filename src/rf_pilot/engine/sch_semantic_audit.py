"""Deterministic Cross-Page Schematic Electrical Semantics Auditor (Rules 1..5).

Enforces 5 deep hardware logic & schematic integrity rules over `CrossPageSemanticGraph` (`sch_semantic_graph.py`):
1. `CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT` (3.3V<->1.8V I/O mismatch, 5V->non-FT 3.3V, ALWAYS_ON->SWITCHED back-powering)
2. `I2C_SLAVE_ADDRESS_COLLISION` (7-bit slave address table + resistor strap tracing + TCA9548A mux isolation)
3. `PMIC_POWER_SEQUENCING_VIOLATION` (PG->EN cycles, V_EN > V_IN + 0.5V LV CMOS hazard, core-before-IO order)
4. `ANALOG_ADC_FRONTEND_LOGIC_ERROR` (ADC divider over-range + E24 fix, over-rail op-amp/ADC input, unfiltered external VREF+)
5. `SCH_ORPHAN_WIRE_GRAPHIC_LINE` (orphaned `LINE` records referencing deleted `WIRE`s that create deceptive visual schematic shorts)
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.parser import PcbDocument
from rf_pilot.eprj3.sch_parser import (
    SchematicDocument,
    _point_on_segment,
    filter_symbol_pins_for_component,
    transform_symbol_pin,
)
from .datasheet_ingest import McuDatasheetProfile, ingest_mcu_datasheet
from .rlc_audit import format_resistance
from .sch_semantic_graph import (
    RULE_ANALOG_FRONTEND,
    RULE_CROSS_DOMAIN,
    RULE_I2C_COLLISION,
    RULE_PMIC_SEQUENCE,
    CrossPageNet,
    CrossPageSemanticGraph,
    SchematicSemanticReport,
    SemanticAuditIssue,
    SemanticDevice,
    _CORE_FIRST_SOC_RE,
    _CURRENT_SENSE_AMP_RE,
    _DUAL_DOMAIN_TRANSCEIVER_RE,
    _E24_MANTISSAS,
    _INTEGRATED_PMIC_RE,
    _LEVEL_SHIFTER_OR_IOFF_RE,
    _STRICT_NON_FT_FAMILIES_RE,
    _WIDE_VIN_REG_RE,
    _UnionFind,
    _device_capacitance_farad,
    _extract_net_connector_label,
    _extract_resistor_pairs,
    _find_regulator_pins,
    _normalize_base_designator,
    _resolve_inputs,
    build_cross_page_schematic_graph,
)

RULE_ORPHAN_WIRE_GRAPHIC_LINE = "SCH_ORPHAN_WIRE_GRAPHIC_LINE"

__all__ = [
    "RULE_ANALOG_FRONTEND",
    "RULE_CROSS_DOMAIN",
    "RULE_I2C_COLLISION",
    "RULE_ORPHAN_WIRE_GRAPHIC_LINE",
    "RULE_PMIC_SEQUENCE",
    "CrossPageNet",
    "CrossPageSemanticGraph",
    "SchematicSemanticReport",
    "SemanticAuditIssue",
    "SemanticDevice",
    "audit_schematic_semantics",
    "build_cross_page_schematic_graph",
    "check_schematic_semantics_for_preflight",
]

# ---------------------------------------------------------------------------
# Rule 1: CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT
# ---------------------------------------------------------------------------

def _load_offline_mcu_profile(part_name: str, profile_cache: dict[str, McuDatasheetProfile | None]) -> McuDatasheetProfile | None:
    key = part_name.strip().upper()
    if key in profile_cache:
        return profile_cache[key]
    if not key or "/" in key or "\\" in key:
        profile_cache[key] = None
        return None
    try:
        prof = ingest_mcu_datasheet(key, allow_live_lcsc=False)
    except FileNotFoundError:
        prof = None
    profile_cache[key] = prof
    return prof


def _is_pin_5v_tolerant(
    dev: SemanticDevice,
    pnum: str,
    pname: str,
    net_name: str,
    profile_cache: dict[str, McuDatasheetProfile | None],
) -> tuple[bool, str]:
    """Return `(is_5v_tolerant, citation_or_reason)` for a `3.3V`-domain IC pin."""
    up_pin = pname.strip().upper()
    up_net = net_name.strip().upper()
    up_part = f"{dev.part_name} {dev.value}".upper()

    # 1. Explicit 5.5V-tolerant logic / VBUS sense / open-drain sink pins
    if _LEVEL_SHIFTER_OR_IOFF_RE.search(up_part):
        return True, "74LVC/AVC/translator overvoltage-tolerant Ioff input"
    if any(k in up_pin for k in ("VBUS", "USB_VBUS", "P407")) or (
        "VBUS" in up_net and any(k in up_pin for k in ("PA9", "VBUS", "DET", "SENSE", "P407"))
    ):
        return True, "Dedicated 5V-tolerant USB VBUS sense pin"
    if dev.role in ("ldo", "dcdc", "load_switch", "pmic") and any(
        up_pin.startswith(k) for k in ("VIN", "IN", "EN", "CE", "ON", "SHDN")
    ):
        return True, "Regulator/switch high-voltage input/enable pin"

    # 2. Check built-in verified MCU datasheet profile (match pin NAME first to avoid LQFP-48 vs LQFP-64 pin-number mismatch!)
    prof = _load_offline_mcu_profile(dev.part_name, profile_cache)
    if prof is not None and prof.pins:
        pin_tok = up_pin.split("/")[0].split("-")[0].strip()
        pspec = None
        if pin_tok and pin_tok != pnum.strip().upper():
            pspec = next(
                (ps for ps in prof.pins.values() if ps.pin_name.upper().split("/")[0].split("-")[0].strip() == pin_tok),
                None,
            )
        if pspec is None and (len(dev.pin_nets) <= prof.pin_count + 4):
            cand_ps = prof.pins.get(pnum)
            if cand_ps is not None:
                cand_tok = cand_ps.pin_name.upper().split("/")[0].split("-")[0].strip()
                if (not pin_tok) or pin_tok == pnum.strip().upper() or cand_tok == pin_tok:
                    pspec = cand_ps
        if pspec is not None:
            return pspec.five_volt_tolerant, pspec.citation or prof.part_number

    # 3. Deterministic silicon family rules
    if _STRICT_NON_FT_FAMILIES_RE.search(up_part):
        return False, f"{dev.part_name} 3.3V CMOS absolute max Vin = VDD + 0.3V (NOT 5V-tolerant)"

    if "STM32" in up_part or "GD32" in up_part:
        base_tok = up_pin.split("/")[0].split("-")[0].strip()
        if base_tok in ("NRST", "BOOT0", "OSC_IN", "OSC_OUT", "OSC32_IN", "OSC32_OUT", "VDDA", "VREF+", "PC13", "PC14", "PC15"):
            return False, f"{dev.part_name} {base_tok} is NOT 5V-tolerant (max VDD + 0.3V)"
        if re.search(r"(?:STM32|GD32)(?:F[247]|H7)", up_part):
            if base_tok in ("PA4", "PA5") and "F411" not in up_part:
                return False, f"{dev.part_name} DAC TTa pin {base_tok} is NOT 5V-tolerant"
        elif re.fullmatch(r"PA[0-7]|PB[015]|PC[0-5]", base_tok):
            return False, f"{dev.part_name} analog/TC pin {base_tok} is NOT 5V-tolerant"
        if re.fullmatch(r"P[A-I]\d{1,2}", base_tok):
            return True, f"{dev.part_name} digital FT I/O {base_tok}"

    return False, f"{dev.part_name} @ 3.3V supply (unverified 5V tolerance; max Vin = VDD + 0.3V)"


def _pin_effective_io_voltages(dev: SemanticDevice, pnum: str, pname: str, graph: CrossPageSemanticGraph) -> list[float]:
    """Return allowed I/O voltage(s) for `(dev, pnum)`, honoring dual-supply translator `VCCA`/`VCCB` banks."""
    up = pname.strip().upper()
    # Dual-supply level translators (TXS010x, TXB010x, PCA9306, 74LVCxT45): bind A-port -> VCCA, B-port -> VCCB
    if dev.role == "level_shifter":
        vcca: float | None = None
        vccb: float | None = None
        for pn, nname in dev.pin_nets.items():
            pnu = (dev.pin_names.get(pn) or "").strip().upper()
            v = graph.rail_voltages.get(nname)
            if v is None or v <= 0:
                continue
            if pnu in ("VCCA", "VREF1", "VDDA"):
                vcca = v
            elif pnu in ("VCCB", "VREF2", "VDDB"):
                vccb = v
        if vcca is not None and vccb is not None:
            if re.fullmatch(r"A\d+|SDA1|SCL1|1A\d*|OE", up):
                return [vcca]
            if re.fullmatch(r"B\d+|SDA2|SCL2|2B\d*", up):
                return [vccb]

    # Explicit pin-bank voltage suffix on multi-rail SoCs (e.g. GPIO1_A0_1V8, PMUIO_1V8, IO_3V3)
    if len(dev.io_voltages) >= 2 and up != pnum.strip().upper():
        if re.search(r"(?:^|_)(?:1V8|1\.8V)(?:$|_)", up):
            return [1.8]
        if re.search(r"(?:^|_)(?:1V2|1\.2V)(?:$|_)", up):
            return [1.2]
        if re.search(r"(?:^|_)(?:3V3|3\.3V)(?:$|_)", up):
            return [3.3]

    return list(dev.io_voltages)


def _is_pure_input_pin(dev: SemanticDevice, pnum: str, pname: str) -> bool:
    ptype = (dev.pin_types.get(pnum) or "").strip().upper()
    if ptype == "INPUT":
        return True
    if ptype in ("OUTPUT", "IO", "BIDIRECTIONAL", "OPEN_COLLECTOR", "OPEN_EMITTER"):
        return False
    up = pname.strip().upper()
    if dev.role == "dac" and up in ("CS#", "CS", "SYNC#", "SYNC", "SCLK", "SCK", "CLK", "SDI", "DIN", "MOSI", "LDAC#", "CLR#", "RESET#"):
        return True
    if up in ("IN", "INA", "INB", "IN0", "IN1", "IN2", "SDI", "DIN", "CLKIN", "STEP", "DIR", "ENABLE", "EN", "EN#", "~EN", "OE#", "CE", "CTRL", "SHDN", "SHDN#"):
        return True
    if re.fullmatch(r"[1-4]?A|[1-4]?OE#", up):
        return True
    return False


def _is_active_driver_pin(dev: SemanticDevice, pnum: str, pname: str) -> bool:
    ptype = (dev.pin_types.get(pnum) or "").strip().upper()
    if ptype == "OUTPUT":
        return True
    up = pname.strip().upper()
    if up in ("OUT", "OUTPUT", "OUTY", "Y", "1Y", "2Y", "3Y", "4Y", "TX", "TXD", "MOSI", "SDO", "DOUT", "SCK", "SCLK", "MCLK", "BCLK", "LRCK", "CLKOUT"):
        return True
    return False


def _is_exempt_phy_or_power_pin(dev: SemanticDevice, pnum: str, pname: str, net_name: str) -> bool:
    up = pname.strip().upper()
    unet = net_name.strip().upper()
    ptype = (dev.pin_types.get(pnum) or "").strip().upper()
    if ptype == "POWER":
        return True
    if any(
        up == k or up.startswith(k)
        for k in (
            "VDD", "VCC", "VSS", "GND", "AGND", "DGND", "PGND", "AVDD", "DVDD", "PVDD", "VIO", "IOVDD", "IOVCC",
            "VBAT", "VSYS", "VBUS", "VIN", "VOUT", "SW", "LX", "FB", "VFB", "COMP", "BST", "BOOT", "SS",
            "VREF", "REF+", "REF-", "AREF", "VCAP", "VCL", "EP", "EPAD",
        )
    ):
        return True
    # Differential / PHY / JEDEC memory / analog pins have dedicated physical-layer voltage levels
    if any(
        k in up or k in unet
        for k in (
            "USB_D", "USB-D", "USB+", "USB-", "UD+", "UD-", "DP1", "DP2", "DN1", "DN2", "CC1", "CC2",
            "HDMI", "MIPI", "PCIE", "SATA", "MDI", "RGMII", "ANT", "RF_",
            "LPDDR", "DDR3_", "DDR4_", "DDR5_", "MDQ", "MDQS",
        )
    ):
        return True
    if _DUAL_DOMAIN_TRANSCEIVER_RE.search(f"{dev.part_name} {dev.value}") and any(
        up == k or up.startswith(k)
        for k in ("DOUT", "RIN", "TOUT", "CANH", "CANL", "RS485", "AOUT", "BOUT", "OUT1", "OUT2", "OUT3", "OUT4", "OUT5", "OUT6", "OUT7", "OUT8", "1C", "2C", "3C", "4C", "5C", "6C", "7C")
    ):
        return True
    if dev.role in ("opamp", "voltage_ref", "load_switch", "ldo", "dcdc"):
        return True
    return False


def _audit_rule1_cross_domain_and_backpower(graph: CrossPageSemanticGraph) -> list[SemanticAuditIssue]:
    issues: list[SemanticAuditIssue] = []
    profile_cache: dict[str, McuDatasheetProfile | None] = {}
    resistor_pairs = _extract_resistor_pairs(graph.devices)
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]] = defaultdict(list)
    for rdes, na, nb, rohm, is_disc in resistor_pairs:
        r_by_net[na].append((rdes, rohm, nb, is_disc))
        r_by_net[nb].append((rdes, rohm, na, is_disc))

    seen_keys: set[tuple[str, str, str]] = set()

    for nname, cnet in sorted(graph.nets.items()):
        if cnet.is_ground or cnet.is_power_rail:
            continue

        # Gather active IC signal pins on this net
        active_pins: list[tuple[SemanticDevice, str, str, list[float]]] = []
        has_3v3_clamp_diode = False
        for des, pnum, pname in cnet.pins:
            dev = graph.devices.get(des)
            if dev is None:
                continue
            if dev.role in ("diode", "tvs_esd") and any(
                graph.rail_voltages.get(on, 0.0) in (3.3,) for on in dev.pin_nets.values() if on != nname
            ):
                has_3v3_clamp_diode = True
            if dev.role not in ("ic", "adc", "dac", "pmic", "level_shifter"):
                continue
            if _is_exempt_phy_or_power_pin(dev, pnum, pname, nname):
                continue
            p_vs = _pin_effective_io_voltages(dev, pnum, pname, graph)
            if p_vs:
                active_pins.append((dev, pnum, pname, p_vs))

        if not active_pins:
            continue

        # Check pull-up / pull-down / series current-limiting resistors attached to this net
        pullups: list[tuple[str, float, str, float]] = []  # (r_des, r_ohm, rail_net, rail_v)
        pulldowns: list[tuple[str, float]] = []
        has_series_r_ge_1k = False
        for rdes, rohm, other_net, _ in r_by_net.get(nname, []):
            eff_r = rohm if rohm is not None else 4700.0
            ov = graph.rail_voltages.get(other_net)
            if ov is None:
                if eff_r >= 1000.0:
                    has_series_r_ge_1k = True
                continue
            if eff_r > 150_000.0:
                continue
            if ov == 0.0:
                pulldowns.append((rdes, eff_r))
            elif ov > 0.5:
                pullups.append((rdes, eff_r, other_net, ov))
        has_current_limited_3v3_clamp = has_3v3_clamp_diode and has_series_r_ge_1k

        # (1a) & (1b-direct): Pairwise active IC I/O level checks on `nname`
        for i in range(len(active_pins)):
            for j in range(i + 1, len(active_pins)):
                dev_a, pnum_a, pname_a, vs_a = active_pins[i]
                dev_b, pnum_b, pname_b, vs_b = active_pins[j]
                if dev_a.designator == dev_b.designator:
                    continue
                min_diff = min(abs(va - vb) for va in vs_a for vb in vs_b)
                if min_diff >= 1.1:
                    # Identify higher-voltage side and lower-voltage side
                    max_a, max_b = max(vs_a), max(vs_b)
                    if max_a >= max_b:
                        hi_dev, hi_pnum, hi_pname, hi_v = dev_a, pnum_a, pname_a, max_a
                        lo_dev, lo_pnum, lo_pname, lo_v = dev_b, pnum_b, pname_b, min(vs_b)
                    else:
                        hi_dev, hi_pnum, hi_pname, hi_v = dev_b, pnum_b, pname_b, max_b
                        lo_dev, lo_pnum, lo_pname, lo_v = dev_a, pnum_a, pname_a, min(vs_a)

                    # Skip overvoltage-tolerant single-supply 74LVC / 74AVC / isolator inputs (NOT dual-supply level_shifter port mismatches!)
                    is_5v_to_3v3 = (4.5 <= hi_v <= 5.6 and 2.9 <= lo_v <= 3.6)
                    if is_5v_to_3v3 and has_current_limited_3v3_clamp:
                        continue
                    if (
                        lo_dev.role != "level_shifter"
                        and not (is_5v_to_3v3 and _is_pure_input_pin(hi_dev, hi_pnum, hi_pname))
                        and _LEVEL_SHIFTER_OR_IOFF_RE.search(f"{lo_dev.part_name} {lo_dev.value}")
                    ):
                        continue

                    # Special handling for (5.0V <-> 3.3V) interface
                    if is_5v_to_3v3:
                        if _is_pure_input_pin(hi_dev, hi_pnum, hi_pname):
                            # 3.3V output -> 5.0V TTL-compatible input is safe unless strict CMOS 74HC (not 74HCT)
                            u_hi_part = hi_dev.part_name.upper()
                            if re.search(r"74HC(?!T)\d+", u_hi_part):
                                key = ("1a_vih", nname, f"{lo_dev.designator}:{hi_dev.designator}")
                                if key not in seen_keys:
                                    seen_keys.add(key)
                                    issues.append(
                                        SemanticAuditIssue(
                                            code=RULE_CROSS_DOMAIN,
                                            severity="WARNING",
                                            confidence="CONFIRMED",
                                            message=(
                                                f"跨电压域阈值裕量不足：{lo_dev.designator}.{lo_pname} ({lo_v:.1f}V) 直接驱动 "
                                                f"5V 标准 CMOS 芯片 {hi_dev.designator}.{hi_pname} ({hi_dev.part_name}, V_IH_min = 0.7×5V = 3.5V > 3.3V)，"
                                                f"建议改用 74HCT / 74LVC1T45 电平转换器"
                                            ),
                                            designators=[lo_dev.designator, hi_dev.designator],
                                            net_name=nname,
                                            location_mil=lo_dev.location_mil or hi_dev.location_mil,
                                            metrics={"sub_rule": "3v3_into_5v_cmos_vih", "v_driver": lo_v, "v_receiver": hi_v},
                                        )
                                    )
                            continue

                        is_ft, ft_reason = _is_pin_5v_tolerant(lo_dev, lo_pnum, lo_pname, nname, profile_cache)
                        if is_ft:
                            continue
                        pair_sig = ":".join(sorted([hi_dev.designator, lo_dev.designator]))
                        key = ("1b_direct", nname, pair_sig)
                        if key not in seen_keys:
                            seen_keys.add(key)
                            issues.append(
                                SemanticAuditIssue(
                                    code=RULE_CROSS_DOMAIN,
                                    severity="CRITICAL",
                                    confidence="CONFIRMED",
                                    message=(
                                        f"5V 信号直连非耐压 3.3V 引脚：网络 '{nname}' 上 {hi_dev.designator}.{hi_pname} "
                                        f"({hi_dev.part_name}, {hi_v:.1f}V 域) 直接连接到非 5V 耐压引脚 "
                                        f"{lo_dev.designator}.{lo_pname} ({lo_v:.1f}V 域；依据：{ft_reason})，将击穿/正向导通 ESD 钳位二极管！"
                                    ),
                                    designators=[hi_dev.designator, lo_dev.designator],
                                    net_name=nname,
                                    location_mil=lo_dev.location_mil or hi_dev.location_mil,
                                    metrics={
                                        "sub_rule": "5v_into_non_ft_3v3",
                                        "v_high": hi_v,
                                        "v_low": lo_v,
                                        "ft_citation": ft_reason,
                                    },
                                )
                            )
                    else:
                        pair_sig = ":".join(sorted([hi_dev.designator, lo_dev.designator]))
                        key = ("1a", nname, pair_sig)
                        if key not in seen_keys:
                            seen_keys.add(key)
                            issues.append(
                                SemanticAuditIssue(
                                    code=RULE_CROSS_DOMAIN,
                                    severity="CRITICAL",
                                    confidence="CONFIRMED",
                                    message=(
                                        f"跨电压域 I/O 电平冲突：网络 '{nname}' 直接互连 {hi_dev.designator}.{hi_pname} "
                                        f"({hi_dev.part_name}, {hi_v:.2g}V I/O 域) 与 {lo_dev.designator}.{lo_pname} "
                                        f"({lo_dev.part_name}, {lo_v:.2g}V I/O 域，压差 {abs(hi_v - lo_v):.2g}V >= 1.1V)，且中间无电平转换芯片！"
                                    ),
                                    designators=[hi_dev.designator, lo_dev.designator],
                                    net_name=nname,
                                    location_mil=lo_dev.location_mil or hi_dev.location_mil,
                                    metrics={
                                        "sub_rule": "cross_voltage_io_mismatch",
                                        "v_io_high": hi_v,
                                        "v_io_low": lo_v,
                                        "delta_v": round(abs(hi_v - lo_v), 3),
                                    },
                                )
                            )

        # (1b-pullup): Pull-up resistor to higher-voltage rail (e.g. 5V -> 3.3V non-FT, or 3.3V -> 1.8V!)
        for rdes, rohm, pu_rail, pu_v in pullups:
            # Check if a pulldown resistor forms a safe voltage divider
            eff_thevenin_v = pu_v
            if pulldowns:
                r_pd = min(rp for _, rp in pulldowns)
                if (rohm + r_pd) > 0.0:
                    eff_thevenin_v = pu_v * (r_pd / (rohm + r_pd))
            for dev, pnum, pname, p_vs in active_pins:
                max_pv = max(p_vs)
                if eff_thevenin_v >= max_pv + 0.6 and not (has_current_limited_3v3_clamp and max_pv >= 2.8 and eff_thevenin_v <= 5.6):
                    is_ft, ft_reason = (
                        _is_pin_5v_tolerant(dev, pnum, pname, nname, profile_cache)
                        if (2.8 <= max_pv <= 3.6 and eff_thevenin_v <= 5.6)
                        else (False, f"{dev.part_name} @ {max_pv:.2g}V LV CMOS (max Vin <= {max_pv + 0.3:.2g}V)")
                    )
                    if not is_ft:
                        key = ("1b_pu", nname, dev.designator)
                        if key not in seen_keys:
                            seen_keys.add(key)
                            issues.append(
                                SemanticAuditIssue(
                                    code=RULE_CROSS_DOMAIN,
                                    severity="CRITICAL",
                                    confidence="CONFIRMED",
                                    message=(
                                        f"跨压上拉电阻直灌非耐压引脚：网络 '{nname}' 通过上拉电阻 {rdes} ({format_resistance(rohm)}) "
                                        f"上拉至 '{pu_rail}' ({pu_v:.2g}V)，直接灌入 {dev.designator}.{pname} "
                                        f"({max_pv:.2g}V 域；依据：{ft_reason})！"
                                    ),
                                    designators=[rdes, dev.designator],
                                    net_name=nname,
                                    location_mil=dev.location_mil,
                                    metrics={
                                        "sub_rule": "5v_pullup_into_non_ft" if pu_v >= 4.5 else "higher_rail_pullup_into_lv_domain",
                                        "pullup_rail": pu_rail,
                                        "pullup_v": pu_v,
                                        "pin_domain_v": max_pv,
                                    },
                                )
                            )

        # (1c): Power-Off Back-Powering Leakage (`ALWAYS_ON -> SWITCHED`)
        switched_targets = [
            (dev, pnum, pname)
            for dev, pnum, pname, _ in active_pins
            if dev.power_domain == "SWITCHED"
            and not _LEVEL_SHIFTER_OR_IOFF_RE.search(f"{dev.part_name} {dev.value}")
            and pname.strip().upper() not in ("EN", "EN#", "~EN", "SHDN", "SHDN#", "CE", "CTRL", "ON", "PWREN")
        ]
        if not switched_targets:
            continue

        ao_pullups = [
            (rdes, rohm, pu_rail, pu_v)
            for rdes, rohm, pu_rail, pu_v in pullups
            if graph.rail_domains.get(pu_rail) == "ALWAYS_ON"
        ]
        ao_drivers = [
            (dev, pnum, pname)
            for dev, pnum, pname, _ in active_pins
            if dev.power_domain == "ALWAYS_ON" and not _is_pure_input_pin(dev, pnum, pname)
        ]

        for sw_dev, sw_pnum, sw_pname in switched_targets:
            sw_rails_str = "/".join(sw_dev.positive_rails)
            if ao_pullups:
                rdes, rohm, pu_rail, pu_v = ao_pullups[0]
                key = ("1c_pu", nname, sw_dev.designator)
                if key not in seen_keys:
                    seen_keys.add(key)
                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_CROSS_DOMAIN,
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            message=(
                                f"关断域倒灌漏电隐患 (ALWAYS_ON -> SWITCHED)：受控断电芯片 {sw_dev.designator}.{sw_pname} "
                                f"(仅由受控电源轨 '{sw_rails_str}' 供电) 所连网络 '{nname}' 被电阻 {rdes} ({format_resistance(rohm)}) "
                                f"硬上拉至常电轨 '{pu_rail}' ({pu_v:.2g}V)，关断时电流将经 ESD 钳位二极管持续倒灌进断电轨！"
                            ),
                            designators=[rdes, sw_dev.designator],
                            net_name=nname,
                            location_mil=sw_dev.location_mil,
                            metrics={
                                "sub_rule": "always_on_backpower_switched",
                                "always_on_source": pu_rail,
                                "switched_rails": sw_dev.positive_rails,
                            },
                        )
                    )
            elif ao_drivers:
                valid_ao = [(d, pn, pnm) for d, pn, pnm in ao_drivers if d.designator != sw_dev.designator]
                if not valid_ao:
                    continue
                hard_ao = next(((d, pn, pnm) for d, pn, pnm in valid_ao if _is_active_driver_pin(d, pn, pnm)), None)
                ao_dev, ao_pnum, ao_pname = hard_ao if hard_ao is not None else valid_ao[0]
                is_hard_pushpull = hard_ao is not None
                sev = "CRITICAL" if is_hard_pushpull else "WARNING"
                key = ("1c_drv", nname, f"{ao_dev.designator}:{sw_dev.designator}")
                if key not in seen_keys:
                    seen_keys.add(key)
                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_CROSS_DOMAIN,
                            severity=sev,
                            confidence="CONFIRMED",
                            message=(
                                f"关断域 I/O 倒灌风险 (ALWAYS_ON -> SWITCHED)：常电芯片 {ao_dev.designator}.{ao_pname} "
                                f"({ao_dev.part_name}) 无串联限流电阻 (>=1kΩ) 或 Ioff 隔离缓冲器直连受控断电芯片 "
                                f"{sw_dev.designator}.{sw_pname} (受控轨 '{sw_rails_str}')，当受控轨关断而常电端输出高电平时将经 ESD 二极管倒灌！"
                            ),
                            designators=[ao_dev.designator, sw_dev.designator],
                            net_name=nname,
                            location_mil=sw_dev.location_mil or ao_dev.location_mil,
                            metrics={
                                "sub_rule": "always_on_backpower_switched",
                                "driver": f"{ao_dev.designator}.{ao_pname}",
                                "victim": f"{sw_dev.designator}.{sw_pname}",
                                "switched_rails": sw_dev.positive_rails,
                            },
                        )
                    )

    return issues


# ---------------------------------------------------------------------------
# Rule 2: I2C_SLAVE_ADDRESS_COLLISION (45+ Citation-Backed Peripheral Catalog)
# ---------------------------------------------------------------------------

def _trace_i2c_strap_state(
    dev: SemanticDevice,
    strap_names: tuple[str, ...],
    scl_net: str,
    sda_net: str,
    graph: CrossPageSemanticGraph,
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]],
    default_state: str = "GND",
) -> tuple[str, str]:
    """Trace an I2C strap pin (`ADDR`, `AD0`, `SA0`, `SDO`, `A0..A2`) to `'GND'|'VDD'|'SDA'|'SCL'`."""
    want_set = {s.upper() for s in strap_names}
    strap_net = ""
    matched_pin = ""
    for pnum, net in dev.pin_nets.items():
        pname_raw = (dev.pin_names.get(pnum) or "").strip().upper()
        tokens = [t.strip() for t in re.split(r"[/|]", pname_raw) if t.strip()]
        if pname_raw in want_set or any(t in want_set for t in tokens):
            strap_net = net
            matched_pin = pname_raw or pnum
            break

    if not strap_net:
        return default_state, f"default({default_state})"
    if strap_net == scl_net:
        return "SCL", f"{matched_pin}->SCL"
    if strap_net == sda_net:
        return "SDA", f"{matched_pin}->SDA"

    sv = graph.rail_voltages.get(strap_net)
    if sv is not None:
        if sv == 0.0:
            return "GND", f"{matched_pin}->{strap_net}(GND)"
        if sv > 0.5:
            return "VDD", f"{matched_pin}->{strap_net}(VDD)"
    if strap_net in dev.positive_rails:
        return "VDD", f"{matched_pin}->{strap_net}(VDD)"
    if strap_net in dev.ground_or_neg_rails:
        return "GND", f"{matched_pin}->{strap_net}(GND)"

    # Trace through single pull-up / pull-down resistor (R <= 100 kΩ)
    to_gnd = False
    to_vdd = False
    to_sda = False
    to_scl = False
    via_r = ""
    for rdes, rohm, onet, _ in r_by_net.get(strap_net, []):
        if rohm is not None and rohm > 100_000.0:
            continue
        if onet == scl_net and (rohm is None or rohm <= 100.0):
            to_scl = True
            via_r = rdes
        elif onet == sda_net and (rohm is None or rohm <= 100.0):
            to_sda = True
            via_r = rdes
        else:
            ov = graph.rail_voltages.get(onet)
            if ov == 0.0 or onet in dev.ground_or_neg_rails:
                to_gnd = True
                via_r = rdes
            elif (ov is not None and ov > 0.5) or onet in dev.positive_rails:
                to_vdd = True
                via_r = rdes

    if to_scl and not (to_gnd or to_vdd or to_sda):
        return "SCL", f"{matched_pin}->{via_r}->SCL"
    if to_sda and not (to_gnd or to_vdd or to_scl):
        return "SDA", f"{matched_pin}->{via_r}->SDA"
    if to_vdd and not to_gnd:
        return "VDD", f"{matched_pin}->{via_r}->VDD"
    if to_gnd and not to_vdd:
        return "GND", f"{matched_pin}->{via_r}->GND"
    return default_state, f"{matched_pin}=floating->{default_state}"


def _resolve_device_i2c_address(
    dev: SemanticDevice,
    scl_net: str,
    sda_net: str,
    graph: CrossPageSemanticGraph,
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]],
) -> tuple[int, str, str] | None:
    """Return `(addr_7bit, strap_summary, datasheet_options_note)` if `dev` is a known/annotated I2C slave."""
    # 1. Honor explicit component attribute `I2C_Address` / `Slave Address`
    for attr_k in ("I2C_Address", "I2C Address", "Slave Address", "Slave_Address", "I2C_ADDR"):
        raw_a = dev.attrs.get(attr_k)
        if raw_a is not None and str(raw_a).strip():
            sa = str(raw_a).strip()
            try:
                val = int(sa, 16) if sa.lower().startswith("0x") else int(sa)
                if 0x03 <= val <= 0x77:
                    return val, f"attr:{attr_k}={sa}", "Explicit component attribute"
            except ValueError:
                continue

    u = f"{dev.part_name} {dev.value} {dev.attrs.get('LCSC Part Name') or ''}".upper()

    def _bit(pins: tuple[str, ...], default: str = "GND") -> tuple[int, str]:
        st, desc = _trace_i2c_strap_state(dev, pins, scl_net, sda_net, graph, r_by_net, default_state=default)
        return (1 if st == "VDD" else 0), desc

    def _quad(pins: tuple[str, ...], default: str = "GND") -> tuple[int, str]:
        st, desc = _trace_i2c_strap_state(dev, pins, scl_net, sda_net, graph, r_by_net, default_state=default)
        mapping = {"GND": 0, "VDD": 1, "SDA": 2, "SCL": 3}
        return mapping.get(st, 0), desc

    # Display / OLED
    if any(k in u for k in ("SSD1306", "SH1106", "SSD1309", "SSD1315")) or (
        "OLED" in u and len(dev.pin_nets) == 4
    ):
        b0, d0 = _bit(("SA0", "D/C#", "D/C", "DC", "ADDR"), "GND")
        return 0x3C + b0, d0, "SSD1306/SH1106: SA0=GND->0x3C, SA0=VDD->0x3D"

    # Environmental sensors
    if any(k in u for k in ("BME280", "BMP280", "BME680")):
        b0, d0 = _bit(("SDO", "ADDR"), "GND")
        return 0x76 + b0, d0, "Bosch BME280/BMP280: SDO=GND->0x76, SDO=VDDIO->0x77"
    if any(k in u for k in ("BMP180", "BMP085")):
        return 0x77, "fixed", "Bosch BMP180 fixed 0x77"
    if re.search(r"SHT3[015]", u):
        b0, d0 = _bit(("ADDR", "ADR"), "GND")
        return 0x44 + b0, d0, "Sensirion SHT3x: ADDR=GND->0x44, ADDR=VDD->0x45"
    if re.search(r"SHT4[015]", u):
        return 0x44, "fixed", "Sensirion SHT4x fixed 0x44"
    if re.search(r"AHT(?:10|20|21|30)", u):
        return 0x38, "fixed", "ASAIR AHT10/20/21 fixed 0x38 (requires I2C mux TCA9548A for multi-sensor)"
    if "BH1750" in u:
        b0, d0 = _bit(("ADDR", "ADD"), "GND")
        return (0x5C if b0 else 0x23), d0, "ROHM BH1750: ADDR=LOW->0x23, ADDR=HIGH->0x5C"
    if "HDC1080" in u:
        return 0x40, "fixed", "TI HDC1080 fixed 0x40"
    if "OPT3001" in u:
        q, dq = _quad(("ADDR",), "GND")
        return 0x44 + q, dq, "TI OPT3001: ADDR=GND(0x44)/VDD(0x45)/SDA(0x46)/SCL(0x47)"

    # IMUs / Magnetometers / ToF
    if any(k in u for k in ("MPU6050", "MPU6000", "MPU6500", "MPU9250", "ICM20689", "ICM20602", "ICM42688")):
        b0, d0 = _bit(("AD0", "SDO", "AP_AD0"), "GND")
        return 0x68 + b0, d0, "MPU6050/ICM206xx: AD0=GND->0x68, AD0=VDD->0x69"
    if any(k in u for k in ("LSM6DS3", "LSM6DSL", "LSM6DSO", "LSM6DSR")):
        b0, d0 = _bit(("SA0", "SDO", "SDO/SA0"), "VDD")
        return 0x6A + b0, d0, "ST LSM6DSx: SA0=GND->0x6A, SA0=VDD->0x6B"
    if any(k in u for k in ("LIS3DH", "LIS2DH12")):
        b0, d0 = _bit(("SA0", "SDO", "SDO/SA0"), "VDD")
        return 0x18 + b0, d0, "ST LIS3DH: SA0=GND->0x18, SA0=VDD->0x19"
    if "BNO055" in u:
        b0, d0 = _bit(("COM3", "ADR", "ADDR"), "GND")
        return 0x28 + b0, d0, "Bosch BNO055: COM3/ADR=LOW->0x28, HIGH->0x29"
    if "QMC5883" in u:
        return 0x0D, "fixed", "QST QMC5883L fixed 0x0D"
    if "HMC5883" in u:
        return 0x1E, "fixed", "Honeywell HMC5883L fixed 0x1E"
    if any(k in u for k in ("VL53L0X", "VL53L1X", "VL53L4")):
        return 0x29, "boot-default(0x29)", "ST VL53L0X/L1X default 0x29 (use independent XSHUT GPIOs or TCA9548A)"

    # EEPROMs (AT24Cxx / 24LCxx / BL24Cxx / CAT24Cxx / FM24Cxx)
    if re.search(r"(?:AT|BL|CAT|FM|M|BR)?24(?:C|LC|AA)\d{1,3}", u):
        if re.search(r"24(?:C|LC|AA)16(?![0-9])", u):
            return 0x50, "24C16(0x50..0x57)", "24C16 occupies all 8 block addresses 0x50..0x57 (A0..A2 are NC)"
        b0, d0 = _bit(("A0", "E0"), "GND")
        b1, d1 = _bit(("A1", "E1"), "GND")
        b2, d2 = _bit(("A2", "E2"), "GND")
        return 0x50 + ((b2 << 2) | (b1 << 1) | b0), f"{d2},{d1},{d0}", "24Cxx EEPROM: 0x50 + (A2<<2 | A1<<1 | A0)"

    # GPIO Expanders & I2C Muxes
    if "PCF8574A" in u:
        b0, d0 = _bit(("A0",), "GND")
        b1, d1 = _bit(("A1",), "GND")
        b2, d2 = _bit(("A2",), "GND")
        return 0x38 + ((b2 << 2) | (b1 << 1) | b0), f"{d2},{d1},{d0}", "NXP PCF8574A: 0x38..0x3F via A2..A0"
    if any(k in u for k in ("PCF8574", "PCA9555", "TCA9555", "PCA9535", "TCA9535", "MCP23017", "MCP23008")):
        b0, d0 = _bit(("A0",), "GND")
        b1, d1 = _bit(("A1",), "GND")
        b2, d2 = _bit(("A2",), "GND")
        return 0x20 + ((b2 << 2) | (b1 << 1) | b0), f"{d2},{d1},{d0}", "GPIO Expander: 0x20..0x27 via A2..A0"
    if any(k in u for k in ("TCA9548", "PCA9548", "TCA9546", "PCA9546", "TCA9544", "PCA9544")):
        b0, d0 = _bit(("A0",), "GND")
        b1, d1 = _bit(("A1",), "GND")
        b2, d2 = _bit(("A2",), "GND")
        return 0x70 + ((b2 << 2) | (b1 << 1) | b0), f"{d2},{d1},{d0}", "TCA9548A/PCA9548A I2C Mux: 0x70..0x77 via A2..A0"

    # Power monitors / ADCs / DACs / Temp sensors
    if any(k in u for k in ("INA219", "INA226", "INA230", "INA231")):
        has_a1 = any((pn or "").strip().upper() == "A1" for pn in dev.pin_names.values())
        if has_a1:
            q0, d0 = _quad(("A0",), "GND")
            q1, d1 = _quad(("A1",), "GND")
            return 0x40 + (q1 * 4) + q0, f"{d1},{d0}", "TI INA219/226: 0x40..0x4F via 4-state A1,A0 (GND/VS/SDA/SCL)"
        q0, d0 = _quad(("ADDR", "A0"), "GND")
        return 0x40 + q0, d0, "TI INA226/231: ADDR=GND(0x40)/VS(0x41)/SDA(0x42)/SCL(0x43)"
    if "INA3221" in u:
        q0, d0 = _quad(("A0", "ADDR"), "GND")
        return 0x40 + q0, d0, "TI INA3221: A0=GND(0x40)/VS(0x41)/SDA(0x42)/SCL(0x43)"
    if any(k in u for k in ("ADS1115", "ADS1015")):
        q0, d0 = _quad(("ADDR",), "GND")
        return 0x48 + q0, d0, "TI ADS1115/1015: ADDR=GND(0x48)/VDD(0x49)/SDA(0x4A)/SCL(0x4B)"
    if any(k in u for k in ("TMP102", "TMP112")):
        q0, d0 = _quad(("ADD0", "ADDR", "A0"), "GND")
        return 0x48 + q0, d0, "TI TMP102/TMP112: ADD0=GND(0x48)/V+(0x49)/SDA(0x4A)/SCL(0x4B)"
    if any(k in u for k in ("LM75", "PCT2075", "TMP75")):
        b0, d0 = _bit(("A0",), "GND")
        b1, d1 = _bit(("A1",), "GND")
        b2, d2 = _bit(("A2",), "GND")
        return 0x48 + ((b2 << 2) | (b1 << 1) | b0), f"{d2},{d1},{d0}", "LM75/TMP75/PCT2075: 0x48..0x4F via A2..A0"
    if "MCP4725" in u:
        b0, d0 = _bit(("A0", "ADDR"), "GND")
        return 0x60 + b0, d0, "Microchip MCP4725A0: A0=GND->0x60, A0=VDD->0x61"

    # RTCs, Clocks, Bio, Audio Codecs, PMICs
    if any(k in u for k in ("DS3231", "DS1307")):
        return 0x68, "fixed", "Maxim DS3231/DS1307 RTC fixed 0x68"
    if any(k in u for k in ("PCF8563", "BM8563", "HYM8563")):
        return 0x51, "fixed", "PCF8563/BM8563 RTC fixed 0x51"
    if "RX8130" in u or "RX8025" in u:
        return 0x32, "fixed", "Epson RX8130CE/RX8025 RTC fixed 0x32"
    if "SI5351" in u:
        return 0x60, "fixed", "Skyworks Si5351A clock generator fixed 0x60"
    if "MAX30102" in u or "MAX30100" in u:
        return 0x57, "fixed", "MAX30102 pulse oximeter fixed 0x57"
    if "ES8311" in u:
        b0, d0 = _bit(("CE", "AD0", "ADDR"), "GND")
        return 0x18 + b0, d0, "Everest ES8311: CE/AD0=LOW->0x18, HIGH->0x19"
    if "ES8388" in u or "ES8389" in u:
        b0, d0 = _bit(("CE", "AD0", "ADDR"), "GND")
        return 0x10 + b0, d0, "Everest ES8388/8389: CE/AD0=LOW->0x10, HIGH->0x11"
    if "WM8960" in u:
        return 0x1A, "fixed", "Cirrus/Wolfson WM8960 fixed 0x1A"
    if "RK809" in u or "RK817" in u:
        return 0x20, "fixed", "Rockchip RK809/RK817 PMIC fixed 0x20"
    if "RK808" in u:
        return 0x1B, "fixed", "Rockchip RK808 PMIC fixed 0x1B"
    if "TCS4525" in u:
        return 0x1C, "fixed", "TCS4525 DVS Buck fixed 0x1C"
    if "FAN53555" in u:
        return 0x60, "fixed", "ON Semi FAN53555 DVS Buck default 0x60 (Option 04 = 0x40)"
    if any(k in u for k in ("AXP192", "AXP2101", "AXP209")):
        return 0x34, "fixed", "X-Powers AXP192/AXP2101 PMIC fixed 0x34"

    return None


def _device_i2c_bus_pair(
    dev: SemanticDevice,
    graph: CrossPageSemanticGraph,
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]] | None = None,
) -> tuple[str, str] | None:
    """Return `(scl_net, sda_net)` if `dev` attaches to an I2C bus (excluding SPI buses with `CS`/`DC`/`RES`!)."""
    if dev.role in ("resistor", "resistor_array", "capacitor", "inductor", "ferrite_bead", "crystal", "led", "diode", "tvs_esd", "transistor"):
        return None

    # Exclude SPI mode: active signal on CS/CS#/CSB/NSS (not tied or pulled up to VDD) or presence of DC+RES SPI display nets
    has_spi_dc_or_res = False
    for pnum, net in dev.pin_nets.items():
        if not net:
            continue
        up = (dev.pin_names.get(pnum) or "").strip().upper()
        un = net.strip().upper()
        if un.startswith(("SPI_", "QSPI_", "OSPI_")):
            has_spi_dc_or_res = True
        if up in ("DC", "D/C", "RS") and any((dev.pin_names.get(k) or "").strip().upper() in ("CS", "CS#", "NSS") for k in dev.pin_nets):
            has_spi_dc_or_res = True
        if up in ("CS", "CS#", "CSB", "NSS", "~CS"):
            v_cs = graph.rail_voltages.get(net)
            if v_cs is None and r_by_net is not None:
                # Recognize I2C-mode pull-up resistor (<= 100kΩ) on CSB/CS# when no active MCU drives it
                cnet_cs = graph.nets.get(net)
                has_active_cs_drv = bool(
                    cnet_cs
                    and any(
                        d_des != dev.designator and (graph.devices.get(d_des) is not None and graph.devices[d_des].role in ("ic", "pmic"))
                        for d_des, _, _ in cnet_cs.pins
                    )
                )
                if not has_active_cs_drv:
                    for _, rohm, onet, _ in r_by_net.get(net, []):
                        ov_cs = graph.rail_voltages.get(onet)
                        if ov_cs is not None and ov_cs > 0.5 and (rohm is None or rohm <= 100_000.0):
                            v_cs = ov_cs
                            break
            if v_cs is None or v_cs == 0.0:
                # Driven by SPI chip-select signal or tied low -> device is in SPI mode, not I2C!
                return None
    if has_spi_dc_or_res:
        return None

    scl_net = ""
    sda_net = ""
    # For TCA9548A / PCA9548A mux, ONLY match upstream `SCL` and `SDA` (NEVER `SC0..SC7` / `SD0..SD7`)!
    is_mux = bool(re.search(r"(?:TCA|PCA)954[468]", f"{dev.part_name} {dev.value}", re.IGNORECASE))

    for pnum, net in dev.pin_nets.items():
        if not net or graph.rail_voltages.get(net) is not None:
            continue
        up = (dev.pin_names.get(pnum) or "").strip().upper()
        un = net.strip().upper()
        if un.startswith(("SPI_", "I2S", "UART")):
            continue
        if is_mux:
            if up == "SCL":
                scl_net = net
            elif up == "SDA":
                sda_net = net
            continue

        tokens = [t.strip() for t in re.split(r"[/|]", up) if t.strip()]
        if not scl_net and (
            up in ("SCL", "I2C_SCL", "SCK", "CCLK", "TWCK", "SMBCLK")
            or any(t in ("SCL", "I2C_SCL") for t in tokens)
            or bool(re.search(r"(?:^|[_.\-])(?:I2C\d*[_.\-]*)?SCL\d*(?:$|[_.\-])", un))
        ):
            scl_net = net
        elif not sda_net and (
            up in ("SDA", "I2C_SDA", "SDI", "CDATA", "TWD", "SMBDAT")
            or any(t in ("SDA", "I2C_SDA") for t in tokens)
            or bool(re.search(r"(?:^|[_.\-])(?:I2C\d*[_.\-]*)?SDA\d*(?:$|[_.\-])", un))
        ):
            sda_net = net

    if scl_net and sda_net and scl_net != sda_net:
        return (scl_net, sda_net)
    return None


def _audit_rule2_i2c_collisions(
    graph: CrossPageSemanticGraph,
) -> tuple[list[SemanticAuditIssue], list[dict[str, Any]]]:
    issues: list[SemanticAuditIssue] = []
    resistor_pairs = _extract_resistor_pairs(graph.devices)
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]] = defaultdict(list)
    for rdes, na, nb, rohm, is_disc in resistor_pairs:
        r_by_net[na].append((rdes, rohm, nb, is_disc))
        r_by_net[nb].append((rdes, rohm, na, is_disc))

    # Discover TCA9548A / PCA9548A mux downstream channels `(SCx, SDx)` as isolated bus segments
    mux_downstream_meta: dict[tuple[str, str], str] = {}
    for des, dev in graph.devices.items():
        if re.search(r"(?:TCA|PCA)954[468]", f"{dev.part_name} {dev.value}", re.IGNORECASE):
            sc_ch: dict[str, str] = {}
            sd_ch: dict[str, str] = {}
            for pnum, net in dev.pin_nets.items():
                if not net:
                    continue
                up = (dev.pin_names.get(pnum) or "").strip().upper()
                m_sc = re.fullmatch(r"(?:SC|SCL|CH_?SCL)_?([0-7])", up)
                m_sd = re.fullmatch(r"(?:SD|SDA|CH_?SDA)_?([0-7])", up)
                if m_sc:
                    sc_ch[m_sc.group(1)] = net
                elif m_sd:
                    sd_ch[m_sd.group(1)] = net
            for ch_idx, sc_n in sc_ch.items():
                sd_n = sd_ch.get(ch_idx, "")
                if sc_n and sd_n:
                    mux_downstream_meta[(sc_n, sd_n)] = f"{des}.CH{ch_idx}"

    # Group devices by `(scl_net, sda_net)`
    buses: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    bus_masters: dict[tuple[str, str], list[str]] = defaultdict(list)

    for des, dev in sorted(graph.devices.items()):
        bpair = _device_i2c_bus_pair(dev, graph, r_by_net=r_by_net)
        if bpair is None:
            continue
        scl_net, sda_net = bpair
        resolved = _resolve_device_i2c_address(dev, scl_net, sda_net, graph, r_by_net)
        if resolved is None:
            if dev.role in ("ic", "connector"):
                bus_masters[bpair].append(f"{des}({dev.part_name})")
            continue
        addr, strap_desc, note = resolved
        xshut_net = ""
        if "VL53L" in dev.part_name.upper():
            for pnum, net in dev.pin_nets.items():
                if (dev.pin_names.get(pnum) or "").strip().upper() in ("XSHUT", "XSDN", "SHDN"):
                    xshut_net = net
                    break
        addr_span = list(range(0x50, 0x58)) if strap_desc == "24C16(0x50..0x57)" else [addr]
        buses[bpair].append(
            {
                "designator": des,
                "part_name": dev.part_name,
                "address_7bit": f"0x{addr:02X}",
                "address_int": addr,
                "address_ints": addr_span,
                "strap": strap_desc,
                "datasheet_note": note,
                "xshut_net": xshut_net,
                "location_mil": dev.location_mil,
            }
        )

    i2c_bus_summaries: list[dict[str, Any]] = []
    all_pairs = sorted(set(buses.keys()) | set(mux_downstream_meta.keys()))
    for bpair in all_pairs:
        scl_net, sda_net = bpair
        slaves = buses.get(bpair, [])
        if not slaves and bpair not in mux_downstream_meta:
            continue
        by_addr: dict[int, list[dict[str, Any]]] = defaultdict(list)
        for sl in slaves:
            for a_i in sl.get("address_ints", [int(sl["address_int"])]):
                by_addr[int(a_i)].append(sl)

        collisions_hex: list[str] = []
        for addr_int, group in sorted(by_addr.items()):
            if len(group) < 2:
                continue
            addr_hex = f"0x{addr_int:02X}"
            des_list = [str(g["designator"]) for g in group]

            # Special VL53L0X / VL53L1X independent XSHUT GPIO boot reassignment check (must be actively driven by an IC/MCU pin!)
            all_vl53 = all("VL53L" in str(g["part_name"]).upper() for g in group)
            driven_xshuts: list[str] = []
            for g in group:
                xn = str(g["xshut_net"] or "")
                if xn and graph.rail_voltages.get(xn) is None:
                    x_cnet = graph.nets.get(xn)
                    if x_cnet and any(
                        od != str(g["designator"]) and (graph.devices.get(od) is not None and graph.devices[od].role in ("ic", "pmic"))
                        for od, _, _ in x_cnet.pins
                    ):
                        driven_xshuts.append(xn)
            if all_vl53 and len(driven_xshuts) == len(group) and len(set(driven_xshuts)) == len(group):
                xshut_nets = driven_xshuts
                issues.append(
                    SemanticAuditIssue(
                        code=RULE_I2C_COLLISION,
                        severity="INFO",
                        confidence="CONFIRMED",
                        message=(
                            f"I2C 总线 ({scl_net} / {sda_net}) 上 {len(group)} 颗 {group[0]['part_name']} ({des_list}) "
                            f"默认上电地址同为 {addr_hex}，但已分别配置独立 XSHUT 控制线 {xshut_nets}，请确保固件按序拉高 XSHUT 动态重分配地址"
                        ),
                        designators=des_list,
                        net_name=sda_net,
                        location_mil=group[0]["location_mil"],
                        metrics={"address": addr_hex, "scl_net": scl_net, "sda_net": sda_net, "xshut_nets": xshut_nets},
                    )
                )
                continue

            collisions_hex.append(addr_hex)
            detail_parts = [f"{g['designator']} ({g['part_name']}, {g['strap']})" for g in group]
            fix_notes = sorted({str(g["datasheet_note"]) for g in group if g.get("datasheet_note")})
            issues.append(
                SemanticAuditIssue(
                    code=RULE_I2C_COLLISION,
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    message=(
                        f"I2C 从机 7-bit 地址冲突 ({addr_hex})：同一 I2C 总线 ({scl_net} / {sda_net}) 上 "
                        f"{' 与 '.join(detail_parts)} 解析到相同从机地址 {addr_hex}！解决方案：{'；'.join(fix_notes)}"
                    ),
                    designators=des_list,
                    net_name=sda_net,
                    location_mil=group[0]["location_mil"],
                    metrics={
                        "address": addr_hex,
                        "address_int": addr_int,
                        "scl_net": scl_net,
                        "sda_net": sda_net,
                        "colliding_devices": [
                            {"designator": g["designator"], "part_name": g["part_name"], "strap": g["strap"]}
                            for g in group
                        ],
                    },
                )
            )

        i2c_bus_summaries.append(
            {
                "scl_net": scl_net,
                "sda_net": sda_net,
                "mux_channel": mux_downstream_meta.get(bpair, ""),
                "controllers_or_connectors": bus_masters.get(bpair, []),
                "slaves": [
                    {
                        "designator": s["designator"],
                        "part_name": s["part_name"],
                        "address_7bit": s["address_7bit"],
                        "strap": s["strap"],
                    }
                    for s in slaves
                ],
                "collisions": collisions_hex,
            }
        )

    return issues, i2c_bus_summaries


# ---------------------------------------------------------------------------
# Rule 3: PMIC_POWER_SEQUENCING_VIOLATION
# ---------------------------------------------------------------------------

def _audit_rule3_pmic_sequencing(
    graph: CrossPageSemanticGraph,
) -> tuple[list[SemanticAuditIssue], list[dict[str, Any]]]:
    issues: list[SemanticAuditIssue] = []
    edges: list[dict[str, Any]] = []

    resistor_pairs = _extract_resistor_pairs(graph.devices)
    r_by_net: dict[str, list[tuple[str, float | None, str, bool]]] = defaultdict(list)
    for rdes, na, nb, rohm, is_disc in resistor_pairs:
        r_by_net[na].append((rdes, rohm, nb, is_disc))
        r_by_net[nb].append((rdes, rohm, na, is_disc))

    shunt_caps_by_net: dict[str, list[tuple[str, float]]] = defaultdict(list)
    inductor_bridges: dict[str, list[tuple[str, str]]] = defaultdict(list)
    for des, dev in graph.devices.items():
        pnets = list({n for n in dev.pin_nets.values() if n})
        if len(pnets) != 2:
            continue
        if dev.role == "inductor":
            inductor_bridges[pnets[0]].append((des, pnets[1]))
            inductor_bridges[pnets[1]].append((des, pnets[0]))
        elif dev.role == "capacitor":
            cv = _device_capacitance_farad(dev)
            if cv is not None and cv > 0:
                if graph.rail_voltages.get(pnets[0]) == 0.0:
                    shunt_caps_by_net[pnets[1]].append((des, cv))
                elif graph.rail_voltages.get(pnets[1]) == 0.0:
                    shunt_caps_by_net[pnets[0]].append((des, cv))

    # Extract discrete regulators / load switches (excluding integrated OTP-sequenced PMICs from false alarms)
    reg_nodes: dict[str, dict[str, Any]] = {}
    rail_to_source_reg: dict[str, str] = {}

    for des, dev in sorted(graph.devices.items()):
        if dev.role not in ("ldo", "dcdc", "load_switch"):
            continue
        if _INTEGRATED_PMIC_RE.search(f"{dev.part_name} {dev.value}"):
            continue
        rinfo = _find_regulator_pins(dev, graph.rail_voltages, inductor_bridges)
        vins = rinfo["vin_nets"]
        vouts = rinfo["vout_nets"]
        en_pins = rinfo["en_pins"]
        pg_pins = rinfo["pg_pins"]

        # Compute RC delay tau = R_en * C_en on EN pin if present
        tau_en_s: float | None = None
        en_drive_rails: set[str] = set()
        for _, _, enet in en_pins:
            if enet in graph.rail_voltages and graph.rail_voltages[enet] > 0:
                en_drive_rails.add(enet)
            r_up: list[tuple[float, str]] = []
            for _, rohm, onet, _ in r_by_net.get(enet, []):
                if rohm is not None and rohm > 0 and graph.rail_voltages.get(onet, 0.0) > 0:
                    r_up.append((rohm, onet))
                    en_drive_rails.add(onet)
            caps = shunt_caps_by_net.get(enet, [])
            if r_up and caps:
                tau_en_s = r_up[0][0] * sum(c for _, c in caps)

        reg_nodes[des] = {
            "dev": dev,
            "vins": vins,
            "vouts": vouts,
            "en_nets": [enet for _, _, enet in en_pins],
            "en_pins": en_pins,
            "pg_nets": [pnet for _, _, pnet in pg_pins],
            "tau_en_s": tau_en_s,
            "en_drive_rails": en_drive_rails,
        }
        for onet in vouts:
            rail_to_source_reg.setdefault(onet, des)

    # Build directed sequencing graph `upstream_reg -> downstream_reg`
    seq_adj: dict[str, list[tuple[str, str]]] = defaultdict(list)
    seen_edges: set[tuple[str, str, str]] = set()

    def _add_edge(up_reg: str, dn_reg: str, mech: str, extra: dict[str, Any] | None = None) -> None:
        if up_reg == dn_reg or (up_reg, dn_reg, mech) in seen_edges:
            return
        seen_edges.add((up_reg, dn_reg, mech))
        seq_adj[up_reg].append((dn_reg, mech))
        payload: dict[str, Any] = {
            "upstream": up_reg,
            "downstream": dn_reg,
            "mechanism": mech,
            "upstream_rails": reg_nodes[up_reg]["vouts"],
            "downstream_rails": reg_nodes[dn_reg]["vouts"],
        }
        if extra:
            payload.update(extra)
        edges.append(payload)

    for a_des, a_info in reg_nodes.items():
        a_pg_set = set(a_info["pg_nets"])
        a_vout_set = set(a_info["vouts"])
        for b_des, b_info in reg_nodes.items():
            if a_des == b_des:
                continue
            b_en_set = set(b_info["en_nets"])
            b_vin_set = set(b_info["vins"])

            # 1) PG -> EN (direct or through series/divider resistor — never bridge through a power rail!)
            pg_to_en = bool(a_pg_set & b_en_set)
            if not pg_to_en and a_pg_set and b_en_set:
                for pgn in a_pg_set:
                    if any(
                        onet in b_en_set and onet not in graph.rail_voltages
                        for _, rohm, onet, _ in r_by_net.get(pgn, [])
                        if rohm is None or rohm <= 100_000.0
                    ):
                        pg_to_en = True
                        break
            if pg_to_en:
                _add_edge(a_des, b_des, "PG_TO_EN")

            # 2) VOUT -> VIN
            if a_vout_set & b_vin_set:
                _add_edge(a_des, b_des, "VOUT_TO_VIN")

            # 3) VOUT -> EN (when VOUT of A gates EN of B across separate input rails)
            if (a_vout_set & b_en_set or (a_vout_set & b_info["en_drive_rails"])) and not (a_vout_set & b_vin_set):
                _add_edge(a_des, b_des, "VOUT_TO_EN")

            # 4) RC delay ordering on shared VIN
            tau_a, tau_b = a_info["tau_en_s"], b_info["tau_en_s"]
            if tau_a is not None and tau_b is not None and (set(a_info["vins"]) & b_vin_set):
                if tau_b >= 2.0 * tau_a and tau_b - tau_a >= 0.5e-3:
                    _add_edge(
                        a_des,
                        b_des,
                        "RC_DELAY_ORDER",
                        {"tau_upstream_ms": round(tau_a * 1e3, 3), "tau_downstream_ms": round(tau_b * 1e3, 3)},
                    )

    # (3a) Detect Enable / Supply Deadlock Cycles (`Reg_A -> ... -> Reg_B -> ... -> Reg_A`)
    reported_cycles: set[tuple[str, ...]] = set()
    hard_mechs = {"PG_TO_EN", "VOUT_TO_VIN", "VOUT_TO_EN"}
    for start_reg in sorted(reg_nodes):
        stack: list[tuple[str, list[str], list[str]]] = [(start_reg, [start_reg], [])]
        while stack:
            cur, path, mechs = stack.pop()
            for nxt, mech in seq_adj.get(cur, []):
                if mech not in hard_mechs:
                    continue
                if nxt == start_reg and len(path) >= 2:
                    canon_cyc = tuple(sorted(path))
                    if canon_cyc not in reported_cycles:
                        reported_cycles.add(canon_cyc)
                        chain_str = " -> ".join(path + [start_reg])
                        issues.append(
                            SemanticAuditIssue(
                                code=RULE_PMIC_SEQUENCE,
                                severity="CRITICAL",
                                confidence="CONFIRMED",
                                message=(
                                    f"电源时序死锁环路 (Enable Deadlock)：稳压器之间存在循环上电依赖 {chain_str} "
                                    f"({' / '.join(mechs + [mech])})，上电时互锁无法启动！"
                                ),
                                designators=list(path),
                                net_name=reg_nodes[start_reg]["en_nets"][0] if reg_nodes[start_reg]["en_nets"] else "",
                                location_mil=reg_nodes[start_reg]["dev"].location_mil,
                                metrics={"sub_rule": "sequencing_deadlock_cycle", "cycle": path + [start_reg], "mechanisms": mechs + [mech]},
                            )
                        )
                elif nxt not in path and len(path) < 6:
                    stack.append((nxt, path + [nxt], mechs + [mech]))

    # (3b-1) Enable-Before-Input / EN Overvoltage Hazard on LV CMOS regulators (`V_EN > V_IN + 0.5V` or `V_EN > 6.0V` on 5.5V-max buck/LDO)
    for des, rinfo in reg_nodes.items():
        dev = rinfo["dev"]
        if dev.role == "load_switch" or _WIDE_VIN_REG_RE.search(f"{dev.part_name} {dev.value}"):
            continue
        vin_vs = [graph.rail_voltages[n] for n in rinfo["vins"] if n in graph.rail_voltages and graph.rail_voltages[n] > 0]
        if not vin_vs:
            continue
        v_in = max(vin_vs)
        if v_in > 5.6:
            continue  # Wide-input >= 6V buck/LDO
        vin_rail = rinfo["vins"][0]
        vin_is_downstream = any(
            (n in rail_to_source_reg) or (graph.rail_domains.get(n) == "SWITCHED")
            for n in rinfo["vins"]
        )
        is_5v_lv_reg = v_in > 3.7

        for _, epname, enet in rinfo["en_pins"]:
            act_low = epname.strip().upper().startswith(("~", "/")) or epname.strip().upper().endswith("#")
            if act_low:
                continue
            v_en = graph.rail_voltages.get(enet)
            en_rail = enet
            if v_en is None:
                # Check single pull-up without voltage-divider pulldown
                has_pd = any(graph.rail_voltages.get(on) == 0.0 for _, _, on, _ in r_by_net.get(enet, []))
                if not has_pd:
                    for _, rohm, on, _ in r_by_net.get(enet, []):
                        ov = graph.rail_voltages.get(on)
                        if ov is not None and ov > 0 and (rohm is None or rohm <= 47_000.0):
                            v_en = ov
                            en_rail = on
                            break
            if v_en is None:
                continue
            ov_5v_part = is_5v_lv_reg and v_en > 6.0
            ov_lv_part = (not is_5v_lv_reg) and (v_en > v_in + 0.5) and (vin_is_downstream or v_en > 6.0) and graph.rail_domains.get(en_rail) == "ALWAYS_ON"
            if ov_5v_part or ov_lv_part:
                issues.append(
                    SemanticAuditIssue(
                        code=RULE_PMIC_SEQUENCE,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        message=(
                            f"使能早于输入 / EN 过压隐患：低压稳压器 {des} ({dev.part_name}) 输入轨 '{vin_rail}' ({v_in:.2g}V) "
                            f"为下级/受控电源，但其 {epname} 脚却硬连接至更高电压常电轨 '{en_rail}' ({v_en:.2g}V > V_IN + 0.5V)，"
                            f"在 '{vin_rail}' 未建立时违反 LV CMOS 稳压器 V_EN <= V_IN + 0.3V 极限耐压并导致反序抢先使能！"
                        ),
                        designators=[des],
                        net_name=enet,
                        location_mil=dev.location_mil,
                        metrics={"sub_rule": "enable_before_input_hazard", "v_in": v_in, "v_en": v_en, "vin_rail": vin_rail, "en_rail": en_rail},
                    )
                )

    # (3b-2) Reversed Core-Before-IO Power Sequence on SoCs / FPGAs
    reachable_from: dict[str, set[str]] = defaultdict(set)
    for r_start in reg_nodes:
        q = [nxt for nxt, _ in seq_adj.get(r_start, [])]
        while q:
            cur = q.pop()
            if cur not in reachable_from[r_start]:
                reachable_from[r_start].add(cur)
                q.extend(nxt for nxt, _ in seq_adj.get(cur, []))

    for des, dev in sorted(graph.devices.items()):
        if dev.role != "ic":
            continue
        seq_attr = str(
            dev.attrs.get("Power_Sequence")
            or dev.attrs.get("Power_Sequence_Order")
            or dev.attrs.get("Power Sequence")
            or ""
        ).strip().upper()
        requires_core_first = (
            "CORE_BEFORE_IO" in seq_attr
            or ("CORE" in seq_attr and "IO" in seq_attr and seq_attr.find("CORE") < seq_attr.find("IO"))
            or bool(_CORE_FIRST_SOC_RE.search(f"{dev.part_name} {dev.value}"))
        )
        # Also detect explicit core + IO pin naming when discrete regulators explicitly sequence IO -> Core!
        core_rails: list[str] = []
        io_rails: list[str] = []
        for pnum, rn in dev.pin_nets.items():
            rv = graph.rail_voltages.get(rn)
            if rv is None or rv <= 0:
                continue
            pnu = (dev.pin_names.get(pnum) or "").strip().upper()
            combined_tag = f"{pnu} {rn.upper()}"
            if rv <= 1.30 and any(k in combined_tag for k in ("CORE", "VCCINT", "VDD_CPU", "VDD_LOGIC", "VCORE", "VDD_1V0", "VDD_0V9", "VDD_1V2")):
                if rn not in core_rails:
                    core_rails.append(rn)
            elif rv >= 1.75 and any(k in combined_tag for k in ("VDDIO", "VCCIO", "VDD_IO", "VCC_IO", "VCCO", "IOVDD", "VDD_3V3", "VCC_3V3")):
                if rn not in io_rails:
                    io_rails.append(rn)

        if not core_rails or not io_rails:
            continue
        for c_rail in core_rails:
            reg_core = rail_to_source_reg.get(c_rail)
            if not reg_core:
                continue
            for i_rail in io_rails:
                reg_io = rail_to_source_reg.get(i_rail)
                if not reg_io or reg_io == reg_core:
                    continue
                io_drives_core = reg_core in reachable_from.get(reg_io, set())
                if io_drives_core and (requires_core_first or "CORE" in c_rail.upper()):
                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_PMIC_SEQUENCE,
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            message=(
                                f"核心/IO 上电时序倒置：{des} ({dev.part_name}) 要求核电源 '{c_rail}' ({graph.rail_voltages[c_rail]:.2g}V, 由 {reg_core} 供电) "
                                f"先于 I/O 电源 '{i_rail}' ({graph.rail_voltages[i_rail]:.2g}V, 由 {reg_io} 供电) 建立，但当前电路将 {reg_io} 时序置于 {reg_core} 之前！"
                            ),
                            designators=[des, reg_io, reg_core],
                            net_name=c_rail,
                            location_mil=dev.location_mil,
                            metrics={"sub_rule": "reversed_core_io_sequence", "core_rail": c_rail, "io_rail": i_rail, "reg_core": reg_core, "reg_io": reg_io},
                        )
                    )

    return issues, edges


# ---------------------------------------------------------------------------
# Rule 4: ANALOG_ADC_FRONTEND_LOGIC_ERROR
# ---------------------------------------------------------------------------

def _recommend_e24_divider(v_src: float, v_ref: float, r_bot_target: float = 10_000.0) -> tuple[float, float, float]:
    """Choose standard E24 `(r_top_ohm, r_bot_ohm, v_out_max)` placing full-scale output in `[0.78*V_ref, 0.92*V_ref]`."""
    bot_vals = [m * d for d in (1e3, 1e4, 1e5) for m in _E24_MANTISSAS]
    top_vals = [m * d for d in (1e3, 1e4, 1e5, 1e6) for m in _E24_MANTISSAS]
    r_bot_pref = min(bot_vals, key=lambda r: abs(r - max(1e3, min(r_bot_target, 1e5))))
    v_goal = 0.86 * v_ref
    # First try preferred r_bot; if even max r_top cannot keep v_out <= 0.95*v_ref, search across lower r_bot decades too
    rb_cands = [r_bot_pref] + sorted((r for r in bot_vals if r != r_bot_pref), key=lambda r: abs(math.log10(r / r_bot_pref)))
    best_pair: tuple[float, float, float] | None = None
    best_score = (999.0, 999.0)
    for rb in rb_cands:
        found_for_rb = False
        for rt in top_vals:
            v_out = v_src * (rb / (rt + rb))
            if v_out <= 0.95 * v_ref:
                found_for_rb = True
                score = (abs(v_out - v_goal) / max(v_ref, 0.1), abs(math.log10(rb / r_bot_pref)) * 0.05)
                if score < best_score:
                    best_score = score
                    best_pair = (rt, rb, v_out)
        if found_for_rb and rb == r_bot_pref and best_score[0] <= 0.08:
            break
    if best_pair is not None:
        return best_pair
    return (top_vals[-1], bot_vals[0], v_src * bot_vals[0] / (top_vals[-1] + bot_vals[0]))


def _resolve_adc_vref(dev: SemanticDevice, graph: CrossPageSemanticGraph) -> float:
    """Determine ADC full-scale / upper-rail limit `V_ref` for `dev`."""
    for pnum, net in dev.pin_nets.items():
        up = (dev.pin_names.get(pnum) or "").strip().upper()
        if up in ("VREF", "VREF+", "AREF", "VREFP", "REF+"):
            v = graph.rail_voltages.get(net)
            if v is not None and v > 0.5:
                return v
    for pnum, net in dev.pin_nets.items():
        up = (dev.pin_names.get(pnum) or "").strip().upper()
        if up in ("VDDA", "AVDD", "AVDD1", "VCCA"):
            v = graph.rail_voltages.get(net)
            if v is not None and v > 0.5:
                return v
    if dev.io_voltages:
        return max(dev.io_voltages)
    if dev.supply_max_v is not None and dev.supply_max_v > 0:
        return dev.supply_max_v
    return 3.3


def _is_adc_sense_pin(
    dev: SemanticDevice,
    pnum: str,
    pname: str,
    net_name: str,
    profile_cache: dict[str, McuDatasheetProfile | None],
) -> bool:
    if dev.role == "adc":
        up = pname.strip().upper()
        return any(up.startswith(k) for k in ("AIN", "IN+", "IN0", "IN1", "IN2", "IN3", "IN4", "IN5", "IN6", "IN7", "CH"))
    if dev.role != "ic":
        return False
    up = pname.strip().upper()
    un = net_name.strip().upper()
    if any(up.startswith(k) for k in ("VDD", "VCC", "VSS", "GND", "EN", "CE", "NRST", "RST", "BOOT", "SWD", "OSC", "XTAL", "VBUS")):
        return False
    if "VBUS" in un and any(k in up for k in ("PA9", "P407", "VBUS")):
        return False
    if any(k in up or k in un for k in ("ADC", "AIN", "VSENSE", "VBAT_DET", "BAT_SENSE", "ANALOG")):
        return True
    prof = _load_offline_mcu_profile(dev.part_name, profile_cache)
    if prof is not None and prof.pins:
        pin_tok = up.split("/")[0].split("-")[0].strip()
        ps = None
        if pin_tok and pin_tok != pnum.strip().upper():
            ps = next(
                (cand for cand in prof.pins.values() if cand.pin_name.upper().split("/")[0].split("-")[0].strip() == pin_tok),
                None,
            )
        if ps is None and (len(dev.pin_nets) <= prof.pin_count + 4):
            cand_ps = prof.pins.get(pnum)
            if cand_ps is not None:
                cand_tok = cand_ps.pin_name.upper().split("/")[0].split("-")[0].strip()
                if (not pin_tok) or pin_tok == pnum.strip().upper() or cand_tok == pin_tok:
                    ps = cand_ps
        if ps and "ADC" in ps.functions:
            return True
    if re.search(r"(?:^|[^A-Z0-9])(?:PA[0-7]|PB[01]|PC[0-5]|IO(?:[1-9]|1\d|20)|GPIO2[6-9])(?=$|[^A-Z0-9])", up):
        return True
    return False


def _audit_rule4_analog_and_adc_frontend(graph: CrossPageSemanticGraph) -> list[SemanticAuditIssue]:
    issues: list[SemanticAuditIssue] = []
    profile_cache: dict[str, McuDatasheetProfile | None] = {}
    resistor_pairs = _extract_resistor_pairs(graph.devices)
    disc_r_by_net: dict[str, list[tuple[str, float, str]]] = defaultdict(list)
    for rdes, na, nb, rohm, is_disc in resistor_pairs:
        if is_disc and rohm is not None and rohm > 0:
            disc_r_by_net[na].append((rdes, rohm, nb))
            disc_r_by_net[nb].append((rdes, rohm, na))

    shunt_caps_by_net: dict[str, list[tuple[str, float | None]]] = defaultdict(list)
    for des, dev in graph.devices.items():
        if dev.role == "capacitor":
            pnets = list({n for n in dev.pin_nets.values() if n})
            if len(pnets) == 2:
                cv = _device_capacitance_farad(dev)
                if graph.rail_voltages.get(pnets[0]) == 0.0:
                    shunt_caps_by_net[pnets[1]].append((des, cv))
                elif graph.rail_voltages.get(pnets[1]) == 0.0:
                    shunt_caps_by_net[pnets[0]].append((des, cv))

    # Precompute resistive voltage-divider nodes: `net -> (v_div, v_src, src_rail, r_top_des, r_top, r_bot_des, r_bot)`
    dividers: dict[str, tuple[float, float, str, str, float, str, float]] = {}
    for nname, cnet in graph.nets.items():
        if cnet.is_ground or cnet.is_power_rail:
            continue
        r_legs = disc_r_by_net.get(nname, [])
        if len(r_legs) < 2:
            continue
        top_legs = [(rd, rv, on) for rd, rv, on in r_legs if graph.rail_voltages.get(on, 0.0) > 0.5]
        bot_legs = [(rd, rv, on) for rd, rv, on in r_legs if graph.rail_voltages.get(on) == 0.0]
        other_dc_legs = [
            (rd, rv, on) for rd, rv, on in r_legs
            if (rd, rv, on) not in top_legs and (rd, rv, on) not in bot_legs and graph.rail_voltages.get(on) is not None
        ]
        if len(top_legs) == 1 and len(bot_legs) == 1 and not other_dc_legs:
            rt_des, r_top, src_rail = top_legs[0]
            rb_des, r_bot, _ = bot_legs[0]
            v_src = graph.rail_voltages[src_rail]
            v_div = v_src * (r_bot / (r_top + r_bot))
            dividers[nname] = (v_div, v_src, src_rail, rt_des, r_top, rb_des, r_bot)

    # (4a) ADC Input Divider Over-Range (direct on divider midpoint OR via single RC anti-aliasing resistor!)
    seen_4a: set[tuple[str, str]] = set()
    for des, dev in sorted(graph.devices.items()):
        if dev.role not in ("ic", "adc"):
            continue
        v_ref = _resolve_adc_vref(dev, graph)
        for pnum, net in dev.pin_nets.items():
            if not net:
                continue
            pname = dev.pin_names.get(pnum, pnum)
            if not _is_adc_sense_pin(dev, pnum, pname, net, profile_cache):
                continue

            div_info = dividers.get(net)
            if div_info is None:
                # Check 1-hop series RC filter resistor from divider midpoint -> ADC pin
                r_attached = disc_r_by_net.get(net, [])
                if len(r_attached) == 1 and r_attached[0][2] in dividers:
                    div_info = dividers[r_attached[0][2]]

            if div_info is not None:
                v_adc, v_src, src_rail, rt_des, r_top, rb_des, r_bot = div_info
                if v_adc > v_ref + 0.15 and (des, net) not in seen_4a:
                    seen_4a.add((des, net))
                    rt_rec, rb_rec, v_rec = _recommend_e24_divider(v_src, v_ref, r_bot_target=r_bot)
                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_ANALOG_FRONTEND,
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            message=(
                                f"ADC 采样分压超量程：电源轨 '{src_rail}' ({v_src:.3g}V) 经 {rt_des}={format_resistance(r_top)} / "
                                f"{rb_des}={format_resistance(r_bot)} 分压后送到 {des}.{pname} 的电压达 "
                                f"V_adc = {v_adc:.2f}V > V_ref/VDDA ({v_ref:.2f}V)！建议改为 E24 标准阻值 "
                                f"R_top={format_resistance(rt_rec)} / R_bot={format_resistance(rb_rec)} (满量程 {v_rec:.2f}V)"
                            ),
                            designators=[des, rt_des, rb_des],
                            net_name=net,
                            location_mil=dev.location_mil,
                            metrics={
                                "sub_rule": "adc_divider_overrange",
                                "v_source": v_src,
                                "r_top_ohm": r_top,
                                "r_bot_ohm": r_bot,
                                "v_adc_calculated": round(v_adc, 3),
                                "v_ref_limit": round(v_ref, 3),
                                "recommended_r_top_ohm": rt_rec,
                                "recommended_r_bot_ohm": rb_rec,
                                "recommended_v_adc": round(v_rec, 3),
                            },
                        )
                    )

    # (4b) Direct Over-Rail Analog Input into Op-Amp / ADC & Negative Rail into Single-Supply Op-Amp `+IN`
    for des, dev in sorted(graph.devices.items()):
        if dev.role not in ("opamp", "adc"):
            continue
        if _CURRENT_SENSE_AMP_RE.search(f"{dev.part_name} {dev.value}"):
            continue
        v_pos = dev.supply_max_v if dev.supply_max_v is not None else (_resolve_adc_vref(dev, graph) if dev.role == "adc" else None)
        v_neg = dev.supply_min_v  # 0.0 for single-supply GND, < 0.0 for dual-supply VEE/-5V/-12V

        for pnum, net in dev.pin_nets.items():
            if not net:
                continue
            pname = (dev.pin_names.get(pnum) or "").strip()
            up = pname.upper()
            is_non_inv = any(
                up == k or up.startswith(k)
                for k in ("+IN", "IN+", "VIN+", "INP", "+INA", "INA+", "+INB", "INB+", "IN1+", "IN2+", "IN3+", "IN4+")
            )
            is_inv = any(
                up == k or up.startswith(k)
                for k in ("-IN", "IN-", "IN–", "VIN-", "INN", "-INA", "INA-", "-INB", "INB-", "IN1-", "IN2-", "IN3-", "IN4-")
            )
            is_adc_in = dev.role == "adc" and any(up.startswith(k) for k in ("AIN", "IN+", "IN0", "IN1", "IN2", "IN3"))
            if not (is_non_inv or is_inv or is_adc_in):
                continue

            v_direct = graph.rail_voltages.get(net)
            # Check direct DC rail or over-rail divider above V_CC+ + 0.3V
            v_eff_pos: float | None = v_direct
            if v_eff_pos is None and (is_non_inv or is_adc_in) and net in dividers:
                v_eff_pos = dividers[net][0]

            if v_pos is not None and v_eff_pos is not None and v_eff_pos > v_pos + 0.3:
                issues.append(
                    SemanticAuditIssue(
                        code=RULE_ANALOG_FRONTEND,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        message=(
                            f"模拟前端输入超正电源轨：{des}.{pname} ({dev.part_name}, 正电源 V+ = {v_pos:.2f}V) "
                            f"输入端 '{net}' 直流电压达 {v_eff_pos:.2f}V > V+ + 0.3V，超出共模输入上限并导致闩锁/削顶！"
                        ),
                        designators=[des],
                        net_name=net,
                        location_mil=dev.location_mil,
                        metrics={"sub_rule": "analog_input_exceeds_supply_rail", "v_input": round(v_eff_pos, 3), "v_supply_pos": v_pos},
                    )
                )
                continue

            # Check negative DC rail feeding single-supply (`V- = GND`) non-inverting `+IN` or unipolar ADC input
            # (NEVER flag dual-supply op-amps with V_neg < -0.5V, and NEVER flag inverting `-IN` virtual-ground summing nodes!)
            if v_neg >= -0.1 and (is_non_inv or is_adc_in):
                neg_src_rail = ""
                neg_v = 0.0
                if v_direct is not None and v_direct < -0.3:
                    neg_src_rail = net
                    neg_v = v_direct
                else:
                    r_legs = disc_r_by_net.get(net, [])
                    neg_legs = [(rd, rv, on) for rd, rv, on in r_legs if (graph.rail_voltages.get(on) or 0.0) < -0.3]
                    pos_bias_legs = [(rd, rv, on) for rd, rv, on in r_legs if (graph.rail_voltages.get(on) or 0.0) > 0.3]
                    if neg_legs and not pos_bias_legs:
                        neg_src_rail = neg_legs[0][2]
                        neg_v = graph.rail_voltages[neg_src_rail]

                if neg_src_rail:
                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_ANALOG_FRONTEND,
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            message=(
                                f"单电源运放/ADC 负压输入错误：{des}.{pname} ({dev.part_name}) 负电源脚接单电源 GND (V- = 0V)，"
                                f"但其同相/采样输入端 '{net}' 接入负电源轨 '{neg_src_rail}' ({neg_v:.2f}V) 且无正偏置抬升，将导致输入钳位失效与相位反转！"
                            ),
                            designators=[des],
                            net_name=net,
                            location_mil=dev.location_mil,
                            metrics={"sub_rule": "negative_input_into_single_supply_analog", "v_input_neg": neg_v, "v_supply_neg": v_neg},
                        )
                    )

    # (4c) Unfiltered Dedicated External `VREF+` / `AREF` / `VREFP` Pin (`0` caps `>= 10 nF` to GND)
    checked_vref_nets: set[str] = set()
    for des, dev in sorted(graph.devices.items()):
        if dev.role not in ("ic", "adc", "dac"):
            continue
        for pnum, net in dev.pin_nets.items():
            if not net or net in checked_vref_nets or graph.rail_voltages.get(net) == 0.0:
                continue
            up = (dev.pin_names.get(pnum) or "").strip().upper()
            is_ext_vref = up in ("VREF+", "AREF", "VREFP", "VREF_P", "REF+", "EXT_VREF") or (
                up == "VREF" and dev.role in ("adc", "dac")
            )
            if not is_ext_vref:
                continue

            # Exempt if tied directly to an already-decoupled main supply rail (3V3 / VDDA / VCC / +5V)
            cnet = graph.nets.get(net)
            feeds_main_vdd = False
            driven_by_kelvin_opamp = False
            if cnet is not None:
                for odes, opnum, opname in cnet.pins:
                    odev = graph.devices.get(odes)
                    if odev is None:
                        continue
                    oup = opname.strip().upper()
                    if odev.role == "opamp" and any(oup.startswith(k) for k in ("OUT", "VOUT")):
                        driven_by_kelvin_opamp = True
                    if any(oup.startswith(k) for k in ("VDD", "VCC", "AVDD", "DVDD", "3V3")) and not oup.startswith("VREF"):
                        feeds_main_vdd = True

            caps_on_vref = shunt_caps_by_net.get(net, [])
            has_10nf_or_unlabelled = any((cv is None or cv >= 10e-9) for _, cv in caps_on_vref)
            if feeds_main_vdd and has_10nf_or_unlabelled:
                continue
            if driven_by_kelvin_opamp:
                continue

            if not has_10nf_or_unlabelled:
                checked_vref_nets.add(net)
                issues.append(
                    SemanticAuditIssue(
                        code=RULE_ANALOG_FRONTEND,
                        severity="WARNING",
                        confidence="CONFIRMED",
                        message=(
                            f"外部基准源引脚缺少退耦滤波电容：{des}.{up} ({dev.part_name}) 所连专用基准网络 '{net}' "
                            f"未检测到对地滤波电容 (>= 10nF)，基准高频噪声将直接劣化 ADC/DAC 有效位数 (ENOB)，建议就近并联 100nF + 1μF 陶瓷电容"
                        ),
                        designators=[des],
                        net_name=net,
                        location_mil=dev.location_mil,
                        metrics={"sub_rule": "unfiltered_external_vref", "pin_name": up, "cap_count_ge_10nf": 0},
                    )
                )

    return issues


# ---------------------------------------------------------------------------
# Rule 5: SCH_ORPHAN_WIRE_GRAPHIC_LINE (Orphaned Deleted-Wire Graphic Shorts)
# ---------------------------------------------------------------------------

def _segments_touch_or_cross(
    ax1: float,
    ay1: float,
    ax2: float,
    ay2: float,
    bx1: float,
    by1: float,
    bx2: float,
    by2: float,
    tol: float = 0.6,
) -> tuple[bool, bool]:
    """Return `(touches_or_crosses, is_endpoint_or_collinear_touch)` for two 2D segments."""
    if max(ax1, ax2) + tol < min(bx1, bx2) or max(bx1, bx2) + tol < min(ax1, ax2):
        return False, False
    if max(ay1, ay2) + tol < min(by1, by2) or max(by1, by2) + tol < min(ay1, ay2):
        return False, False
    if (
        _point_on_segment(ax1, ay1, bx1, by1, bx2, by2, tol=tol)
        or _point_on_segment(ax2, ay2, bx1, by1, bx2, by2, tol=tol)
        or _point_on_segment(bx1, by1, ax1, ay1, ax2, ay2, tol=tol)
        or _point_on_segment(bx2, by2, ax1, ay1, ax2, ay2, tol=tol)
    ):
        return True, True
    o1 = (ax2 - ax1) * (by1 - ay1) - (ay2 - ay1) * (bx1 - ax1)
    o2 = (ax2 - ax1) * (by2 - ay1) - (ay2 - ay1) * (bx2 - ax1)
    o3 = (bx2 - bx1) * (ay1 - by1) - (by2 - by1) * (ax1 - bx1)
    o4 = (bx2 - bx1) * (ay2 - by1) - (by2 - by1) * (ax2 - bx1)
    if (o1 * o2 < 0.0) and (o3 * o4 < 0.0):
        return True, False
    return False, False


def _audit_rule5_orphan_wire_graphic_lines(
    sch_docs: list[SchematicDocument],
    graph: CrossPageSemanticGraph,
) -> list[SemanticAuditIssue]:
    """Detect orphaned `SCH_PAGE` `LINE` records whose `lineGroup` references a deleted `WIRE`
    and geometrically bridge distinct electrical nets / live pins (deceptive visual schematic short)."""
    if not sch_docs:
        return []

    merged_sym_pins = {}
    merged_sym_meta = {}
    merged_dev_meta = {}
    all_raw_des_upper: set[str] = set()
    for sd in sch_docs:
        merged_sym_pins.update(sd.symbol_pins)
        merged_sym_meta.update(sd.symbol_meta)
        merged_dev_meta.update(sd.device_meta)
        for sc in sd.components.values():
            if sc.designator and "?" not in sc.designator:
                all_raw_des_upper.add(sc.designator.strip().upper())
    graph_des_upper = set(graph.devices.keys())
    passive_drop_roles = {
        "resistor",
        "capacitor",
        "inductor",
        "ferrite_bead",
        "diode",
        "led",
        "testpoint_or_jumper",
    }

    issues: list[SemanticAuditIssue] = []
    tol = 0.6

    for sd in sch_docs:
        page_ids = list(sd.pages.keys())
        for p_uuid in page_ids:
            pinfo = sd.pages[p_uuid]
            live_wire_ids = {
                rec.rec_id
                for rec in pinfo.compacted_records.values()
                if rec.rec_type == "WIRE" and rec.data is not None
            }
            live_non_line_ids = {
                rec.rec_id
                for rec in pinfo.compacted_records.values()
                if rec.rec_type not in ("LINE", "ATTR") and rec.data is not None
            }

            orphans_by_lg: dict[str, list[tuple[str, float, float, float, float]]] = defaultdict(list)
            for rec in pinfo.compacted_records.values():
                if rec.rec_type != "LINE" or rec.data is None:
                    continue
                lg = str(rec.data.get("lineGroup") or "").strip()
                if not lg or lg in live_wire_ids or lg in live_non_line_ids:
                    continue
                sx = float(rec.data.get("startX", 0.0) or 0.0)
                sy = float(rec.data.get("startY", 0.0) or 0.0)
                ex = float(rec.data.get("endX", 0.0) or 0.0)
                ey = float(rec.data.get("endY", 0.0) or 0.0)
                if math.hypot(ex - sx, ey - sy) < 1e-3:
                    continue
                orphans_by_lg[lg].append((rec.rec_id, sx, sy, ex, ey))

            if not orphans_by_lg:
                continue

            # Build true page-level electrical net identity across live wires, NetFlags & component pins
            p_comps = [
                c
                for c in sd.components.values()
                if not c.is_drawing_frame
                and merged_sym_meta.get(c.symbol_uuid, {}).get("docType") != 20
                and (not c.page_uuid or c.page_uuid == p_uuid or len(page_ids) == 1)
            ]
            p_wires = [
                w
                for w in sd.wires.values()
                if (not w.page_uuid or w.page_uuid == p_uuid or len(page_ids) == 1)
            ]

            local_uf = _UnionFind()
            wire_segs: list[tuple[str, float, float, float, float]] = []
            point_nodes: list[tuple[str, float, float]] = []
            node_pref_net: dict[str, tuple[int, str]] = {}

            def _set_pref(nid: str, prio: int, name: str) -> None:
                if not name:
                    return
                cur = node_pref_net.get(nid)
                if cur is None or (prio, name) < cur:
                    node_pref_net[nid] = (prio, name)

            for wg in p_wires:
                wnode = f"W:{wg.id}"
                local_uf.add(wnode)
                wnet = (wg.resolved_net or wg.net_name or "").strip()
                if wnet:
                    _set_pref(wnode, 2, wnet)
                for seg in wg.segments:
                    wire_segs.append((wnode, seg.start_x, seg.start_y, seg.end_x, seg.end_y))
                    point_nodes.append((wnode, seg.start_x, seg.start_y))
                    point_nodes.append((wnode, seg.end_x, seg.end_y))

            # Track component pins & NetFlags on this page
            # (wx, wy, base_des, pnum, pname, comp_id, pnode, unit_pin_count, is_netflag, nf_label)
            page_pin_entries: list[
                tuple[float, float, str, str, str, str, str, int, bool, str]
            ] = []

            for comp in p_comps:
                nf_label = _extract_net_connector_label(comp, merged_sym_meta, merged_dev_meta)
                sym_pins = filter_symbol_pins_for_component(
                    merged_sym_pins.get(comp.symbol_uuid, {}), comp
                )
                if nf_label:
                    nf_node = f"NF:{comp.id}"
                    local_uf.add(nf_node)
                    _set_pref(nf_node, 1, nf_label)
                    pts = (
                        [
                            transform_symbol_pin(
                                pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                            )
                            for pin in sym_pins.values()
                        ]
                        if sym_pins
                        else [(comp.x, comp.y)]
                    )
                    for px, py in pts:
                        point_nodes.append((nf_node, px, py))
                        page_pin_entries.append((px, py, "", "", nf_label, comp.id, nf_node, 1, True, nf_label))
                    continue

                if not comp.designator or "?" in comp.designator:
                    continue
                base_des = _normalize_base_designator(
                    comp.designator, comp.part_id, all_raw_des_upper, graph_des_upper
                )
                if not base_des:
                    continue
                dev_g = graph.devices.get(base_des)
                unit_pin_cnt = len(sym_pins)
                for pin in sym_pins.values():
                    pnum = (pin.pin_number or pin.pin_id).strip()
                    pname = (pin.pin_name or pnum).strip()
                    pnode = f"P:{comp.id}:{pnum}"
                    local_uf.add(pnode)
                    if dev_g is not None and dev_g.pin_nets.get(pnum):
                        _set_pref(pnode, 0, dev_g.pin_nets[pnum])
                    px, py = transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
                    point_nodes.append((pnode, px, py))
                    page_pin_entries.append(
                        (px, py, base_des, pnum, pname, comp.id, pnode, unit_pin_cnt, False, "")
                    )

            # Join touching live points & wire segments on this page via O(N) spatial grid
            pt_grid: dict[tuple[int, int], list[tuple[str, float, float]]] = defaultdict(list)
            for nid, px, py in point_nodes:
                gx, gy = int(math.floor(px / 4.0)), int(math.floor(py / 4.0))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for onid, opx, opy in pt_grid.get((gx + dx, gy + dy), ()):
                            if nid != onid and math.hypot(px - opx, py - opy) <= tol:
                                local_uf.union(nid, onid)
                pt_grid[(gx, gy)].append((nid, px, py))
            for wnode, sx, sy, ex, ey in wire_segs:
                x0 = int(math.floor((min(sx, ex) - tol) / 4.0))
                x1 = int(math.floor((max(sx, ex) + tol) / 4.0))
                y0 = int(math.floor((min(sy, ey) - tol) / 4.0))
                y1 = int(math.floor((max(sy, ey) + tol) / 4.0))
                if (x1 - x0 + 1) * (y1 - y0 + 1) <= 2500:
                    for gx in range(x0, x1 + 1):
                        for gy in range(y0, y1 + 1):
                            for nid, px, py in pt_grid.get((gx, gy), ()):
                                if nid != wnode and _point_on_segment(px, py, sx, sy, ex, ey, tol=tol):
                                    local_uf.union(wnode, nid)
                else:
                    for nid, px, py in point_nodes:
                        if nid != wnode and _point_on_segment(px, py, sx, sy, ex, ey, tol=tol):
                            local_uf.union(wnode, nid)

            island_best_net: dict[str, tuple[int, str]] = {}
            for nid, cand in node_pref_net.items():
                rt = local_uf.find(nid)
                cur = island_best_net.get(rt)
                if cur is None or cand < cur:
                    island_best_net[rt] = cand

            def _node_net(nid: str) -> str:
                rt = local_uf.find(nid)
                best = island_best_net.get(rt)
                return best[1] if best is not None else f"__LOCAL:{rt}"

            page_title = pinfo.title or sd.source_path.stem

            for lg, segs in sorted(orphans_by_lg.items()):
                # Partition segments inside `lg` into geometrically connected polylines
                seg_uf = _UnionFind()
                for idx_s in range(len(segs)):
                    seg_uf.add(str(idx_s))
                for i in range(len(segs)):
                    _, ax1, ay1, ax2, ay2 = segs[i]
                    for j in range(i + 1, len(segs)):
                        _, bx1, by1, bx2, by2 = segs[j]
                        touches, _ = _segments_touch_or_cross(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2, tol=tol)
                        if touches:
                            seg_uf.union(str(i), str(j))
                poly_groups: dict[str, list[tuple[str, float, float, float, float]]] = defaultdict(list)
                for idx_s, s_rec in enumerate(segs):
                    poly_groups[seg_uf.find(str(idx_s))].append(s_rec)

                for poly_segs in poly_groups.values():
                    touched_real_pins: list[tuple[str, str, str, str, str, int]] = []
                    touched_real_comp_ids: set[str] = set()
                    touched_nf_nets: set[str] = set()
                    touched_wire_nets_ep: set[str] = set()
                    seen_pin_keys: set[tuple[str, str]] = set()

                    for _, sx, sy, ex, ey in poly_segs:
                        for px, py, bdes, pnum, pname, cid, pnode, upin_cnt, is_nf, _ in page_pin_entries:
                            if not _point_on_segment(px, py, sx, sy, ex, ey, tol=tol):
                                continue
                            pnet = _node_net(pnode)
                            if is_nf:
                                if pnet:
                                    touched_nf_nets.add(pnet)
                            else:
                                pk = (cid, pnum)
                                if pk not in seen_pin_keys:
                                    seen_pin_keys.add(pk)
                                    touched_real_pins.append((bdes, pnum, pname, cid, pnet, upin_cnt))
                                    touched_real_comp_ids.add(cid)

                        for wnode, wx1, wy1, wx2, wy2 in wire_segs:
                            hits, is_ep = _segments_touch_or_cross(
                                sx, sy, ex, ey, wx1, wy1, wx2, wy2, tol=tol
                            )
                            if hits and is_ep:
                                touched_wire_nets_ep.add(_node_net(wnode))

                    pin_nets_set = {p[4] for p in touched_real_pins if p[4]}
                    # Require actual pin/NetFlag/wire-endpoint/T-junction contact on >= 2 distinct electrical nets
                    # (perpendicular mid-segment wire crossovers without a junction dot do not visually short in schematics).
                    distinct_nets = pin_nets_set | touched_nf_nets | touched_wire_nets_ep

                    if len(distinct_nets) < 2:
                        continue
                    if not touched_real_pins and len(touched_wire_nets_ep | touched_nf_nets) < 2:
                        continue

                    # Exclude EasyEDA's wire-split-on-2-pin-passive-drop residue:
                    # a single straight orphaned LINE strictly collinear with and only bridging the 2 pins
                    # of one 2-pin passive component (e.g., dropping an R/C/L onto an existing straight wire).
                    if (
                        len(poly_segs) == 1
                        and len(touched_real_comp_ids) == 1
                        and not touched_nf_nets
                        and len(touched_real_pins) == 2
                    ):
                        sole_des = touched_real_pins[0][0]
                        sole_upins = touched_real_pins[0][5]
                        sole_dev = graph.devices.get(sole_des)
                        is_2pin_passive = (
                            sole_upins == 2
                            and sole_dev is not None
                            and sole_dev.role in passive_drop_roles
                        )
                        if is_2pin_passive and distinct_nets <= pin_nets_set:
                            continue

                    des_list = sorted({p[0] for p in touched_real_pins if p[0]})
                    pin_labels = sorted(
                        {
                            f"{p[0]}.{p[1]} ({p[4]})" if p[4] and not p[4].startswith("__") else f"{p[0]}.{p[1]}"
                            for p in touched_real_pins
                        }
                    )
                    readable_nets = sorted(n for n in distinct_nets if not n.startswith("__LOCAL:"))
                    if not readable_nets:
                        readable_nets = sorted(distinct_nets)
                    all_xs = [coord for _, x1, _, x2, _ in poly_segs for coord in (x1, x2)]
                    all_ys = [coord for _, _, y1, _, y2 in poly_segs for coord in (y1, y2)]
                    mid_x = 0.5 * (min(all_xs) + max(all_xs))
                    mid_y = 0.5 * (min(all_ys) + max(all_ys))
                    pins_summary = " <-> ".join(pin_labels) if pin_labels else " / ".join(readable_nets[:3])

                    issues.append(
                        SemanticAuditIssue(
                            code=RULE_ORPHAN_WIRE_GRAPHIC_LINE,
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="sch_semantics",
                            message=(
                                f"原理图页 '{page_title}' 存在孤立的已删除导线残留图形 LINE "
                                f"(lineGroup='{lg}', {len(poly_segs)} 段，无对应有效 WIRE 记录)，"
                                f"其几何线段触碰/跨越了不同电气网络的引脚或导线 ({pins_summary}，"
                                f"涉及网络 {', '.join(readable_nets[:4])})，在原理图上构成极具误导性的视觉短路假象，建议清理该孤立 LINE！"
                            ),
                            designators=des_list,
                            net_name=" / ".join(readable_nets[:3]),
                            location_mil=(round(mid_x * 10.0, 1), round(mid_y * 10.0, 1)),
                            metrics={
                                "line_group": lg,
                                "line_ids": [s[0] for s in poly_segs],
                                "segment_count": len(poly_segs),
                                "touched_pins": pin_labels,
                                "distinct_nets": readable_nets,
                                "page_title": page_title,
                            },
                        )
                    )

    return issues


# ---------------------------------------------------------------------------
# Public Entry Points
# ---------------------------------------------------------------------------

def audit_schematic_semantics(
    project_or_doc: str | Path | PcbDocument,
    sch_docs: list[SchematicDocument] | None = None,
) -> SchematicSemanticReport:
    """Run all 5 deterministic cross-page schematic electrical semantic checks and return full report."""
    pcb_doc, loaded_sch_docs, _ = _resolve_inputs(project_or_doc, sch_docs=sch_docs)
    graph = build_cross_page_schematic_graph(
        pcb_doc if pcb_doc is not None else project_or_doc,
        sch_docs=loaded_sch_docs,
    )

    r1_issues = _audit_rule1_cross_domain_and_backpower(graph)
    r2_issues, i2c_buses = _audit_rule2_i2c_collisions(graph)
    r3_issues, seq_edges = _audit_rule3_pmic_sequencing(graph)
    r4_issues = _audit_rule4_analog_and_adc_frontend(graph)
    r5_issues = _audit_rule5_orphan_wire_graphic_lines(loaded_sch_docs, graph)

    all_issues = r1_issues + r2_issues + r3_issues + r4_issues + r5_issues
    crit_cnt = sum(1 for it in all_issues if it.severity == "CRITICAL")
    warn_cnt = sum(1 for it in all_issues if it.severity == "WARNING")
    info_cnt = sum(1 for it in all_issues if it.severity == "INFO")

    device_domains = [
        {
            "designator": dev.designator,
            "part_name": dev.part_name,
            "role": dev.role,
            "unit_count": dev.unit_count,
            "positive_rails": dev.positive_rails,
            "ground_or_neg_rails": dev.ground_or_neg_rails,
            "io_voltages": dev.io_voltages,
            "supply_max_v": dev.supply_max_v,
            "supply_min_v": dev.supply_min_v,
            "power_domain": dev.power_domain,
            "pages": dev.pages,
        }
        for dev in sorted(graph.devices.values(), key=lambda d: d.designator)
        if dev.power_domain != "PASSIVE"
    ]

    return SchematicSemanticReport(
        project_name=graph.project_name,
        source_mode=graph.source_mode,
        sch_file_count=graph.sch_file_count,
        page_count=graph.page_count,
        device_count=len(graph.devices),
        net_count=len(graph.nets),
        cross_page_nets_bridged=graph.cross_page_nets_bridged,
        i2c_buses=i2c_buses,
        power_sequence_edges=seq_edges,
        device_domains=device_domains,
        critical_count=crit_cnt,
        warning_count=warn_cnt,
        info_count=info_cnt,
        passed=(crit_cnt == 0),
        issues=all_issues,
    )


def check_schematic_semantics_for_preflight(doc: PcbDocument) -> list[SemanticAuditIssue]:
    """Preflight integration hook: audit companion `.esch2` + `doc` and return `SemanticAuditIssue` list."""
    return audit_schematic_semantics(doc).issues
