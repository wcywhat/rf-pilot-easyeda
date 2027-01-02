"""Zero-Hardcoding Semantic + Spatial Design Review Packet (`build_design_review_packet`).

Distills any EasyEDA Pro `.epcb2`/`.epru` board into 4 universal, first-principles views:
1. `active_device_topology` — prioritized active devices with categories, official tags,
   exact mm coordinates, semantic pin roles, and attached non-GND passives.
2. `power_and_analog_loops` — true driver vs load vs external header classification,
   op-amp unity-gain feedback detection, direct capacitive load sum, and series R_iso check.
3. `spatial_passive_placement_matrix` — exact mm distances from each rail's decoupling/filter
   capacitors to nearest active IC pins & connectors, plus spatial cluster detection.
4. `pitfall_hints` — concise matched summaries from read-only `audit_board_pitfalls(doc)`.
"""

from __future__ import annotations

import json
import math
import re
from collections import deque
from typing import Any

from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument, pad_belongs_to_comp_id
from .pi_emc import DCDC_IC_KEYWORDS, _is_gnd_net, _is_power_net
from .pitfall_memory import RULE_PACKAGE_PINOUT_MISMATCH, audit_board_pitfalls
from .review_packet_vitals import build_review_packet_enhancements
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    classify_component_role,
    format_capacitance,
    format_inductance,
    format_resistance,
    is_component_dnp,
    parse_capacitance_farad,
    parse_inductance_henry,
    parse_resistance_ohm,
)

_ACTIVE_IC_CATS = frozenset({"ldo_regulator", "dcdc_regulator", "opamp", "voltage_reference", "dac_adc", "mcu_soc", "ic"})
_ALL_ACTIVE_CATS = _ACTIVE_IC_CATS | frozenset({"connector", "transistor", "diode"})
_CAT_PRIO = {
    "dcdc_regulator": 0, "ldo_regulator": 0, "opamp": 1, "voltage_reference": 1,
    "dac_adc": 2, "mcu_soc": 2, "ic": 3, "connector": 5, "transistor": 6, "diode": 7,
}

_OPAMP_RE = re.compile(
    r"(?i)(?<![A-Z0-9])(?:LM321|LM358|LM324|LM393|LM339|TL07[124]|TL08[124]|TL97[124]|OPA\d{3,4}|"
    r"TLV(?:2\d{3}|3\d{3}|9\d{3})|MCP60\d{1,2}|AD8\d{2,3}|ADA4\d{3}|NE5532|OP07|OP27|INA\d{3}|MAX4\d{3}|SGM8\d{2,3}|GS8\d{2,3}|COS\d{3,4}|TP1\d{3})(?![A-Z0-9])"
)
_VREF_RE = re.compile(
    r"(?i)(?<![A-Z0-9])(?:TL431|TL432|TLV431|LM4040|LM4041|LM385|LM336|LT1009|LT1004|LT1021|LT1236|REF\d{2,4}|ADR\d{3,4}|MAX6\d{3}|MCP15\d{2}|LM41\d{2}|ISL21\d{3})(?![A-Z0-9])"
)
_LDO_RE = re.compile(
    r"(?i)(?<![A-Z0-9])(?:AMS1117|LM1117|LD1117|NCP1117|TLV1117|AZ1117|LM317|LM337|(?:LM|L|MC|UA|CJ)?78L?\d{2}|"
    r"(?:LM|L|MC|UA)?79\d{2}|XC6206|ME6206|ME6211|AP2112|RT9013|RT9193|LP2985|TPS7\d{2,4}|HT73\d{2}|HT75\d{2}|MIC52\d{2}|SGM20\d{2})(?![A-Z0-9])"
)
_DAC_ADC_RE = re.compile(
    r"(?i)(?<![A-Z0-9])(?:MCP4[789]\d{2}|MCP3[024]\d{2}|ADS1\d{3}|ADS8\d{3}|DAC\d{3,4}|AD5\d{3}|AD7\d{3}|AD9\d{3}|CS43\d{2}|PCM5\d{2}|HX711|MAX11\d{2})(?![A-Z0-9])"
)
_MCU_SOC_RE = re.compile(
    r"(?i)(?<![A-Z0-9])(?:STM32|GD32|ESP32|ESP8266|RP2040|NRF5\d|ATMEGA|ATTINY|PIC1\d|PIC2\d|PIC32|MSP430|CH32|HK32|MM32|"
    r"LPC\d{3,4}|SAMD\d{2}|RK3\d{3}|IMX\d|ALLWINNER|H616|H610|XC7|ICE40|EP4CE|CC26\d{2}|SX12\d{2})(?=[A-Z0-9_-]|$)"
)

_PIN_INP_RE = re.compile(r"^(?:\+IN|IN\+|IN[1-4A-D]\+|INP\d*|V_?IN\+|NONINV)$")
_PIN_INM_RE = re.compile(r"^(?:-IN|IN-|IN[1-4A-D]-|INN\d*|V_?IN-|INV)$")
_PIN_OP_OUT_RE = re.compile(r"^(?:V?OUT|VO|OUTPUT)[1-4A-D]?$")
_PIN_SW_RE = re.compile(r"^(?:SW|LX|PH|PHASE|VSW|SWOUT)\d*$")
_PIN_REG_OUT_RE = re.compile(r"^(?:V?OUT|VO|OUTPUT|VREG|LDO_OUT|3V3_OUT|5V_OUT)\d*$")
_PIN_FB_RE = re.compile(r"^(?:V?FB|ADJ|VADJ|ADJUST|SENSE|VSENSE|COMP)\d*$")
_PIN_PWR_IN_RE = re.compile(
    r"^(?:VIN|IN|VI|VDD|VCC|VBAT|VBUS|V\+|VS\+|VCC\+|VDD\+|PWR|SUPPLY|(?:A|D|P|I|O)?V(?:DD|CC|IN|BAT|BUS|SUP)\w*|\+?\d+(?:\.\d+)?V\d*|\d+V\d+)$"
)
_PIN_GND_EXACT = frozenset({"GND", "VSS", "AGND", "DGND", "PGND", "SGND", "COM", "EP", "EPAD", "GND_PAD"})
_PIN_SIG_IN_EXACT = frozenset({
    "EN", "CE", "SHDN", "CS", "CS#", "NCS", "SS", "SDI", "MOSI", "SCK", "SCLK", "CLK", "LDAC", "LDAC#",
    "RX", "RXD", "RST", "NRST", "RESET", "NRESET", "BOOT", "BOOT0", "VREF", "VREF+", "VREFP", "AREF", "REF_IN", "VREF_IN", "RF_IN", "RFIN", "DIN",
})
_INPUT_CONN_KW = (
    "KF128", "KF301", "接线端子", "TERMINAL", "DC_JACK", "DC-005", "BARREL", "POWER_JACK",
    "TYPE-C", "TYPE_C", "USBC", "USB", "VBAT", "BAT", "XT30", "XT60", "PH2.0", "XH2.54", "JST", "PWR_IN", "VIN", "DC_IN",
)
_PRIO_CONN_KW = _INPUT_CONN_KW + ("SMA", "IPEX", "U.FL", "UFL", "COAX", "ANT", "RJ45", "HDMI")

_CLUSTER_DIST_MM = 5.0
_CLUSTER_VAL_TOL = 0.15
_DISTANT_HEADER_MM = 10.0
_R_ISO_MIN_OHM = 0.5
_R_ISO_MAX_OHM = 1000.0
_COMPACT_BYTE_BUDGET = 11_800


def _nat_key(text: str) -> tuple[Any, ...]:
    return tuple((0, int(p)) if p.isdigit() else (1, p.upper()) for p in re.split(r"(\d+)", text or ""))


def _clean_attr(comp: ComponentPrimitive, key: str) -> str:
    raw = comp.attrs.get(key)
    s = "" if raw is None else str(raw).strip()
    return "" if (not s or s.startswith("={") or s == "-") else s


def _collect_topology_maps(
    doc: PcbDocument,
) -> tuple[dict[str, dict[str, str]], dict[str, set[str]], dict[str, list[PadPrimitive]]]:
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    comp_pads: dict[str, list[PadPrimitive]] = {cid: [] for cid in doc.components}
    b4: dict[str, list[str]] = {}
    short_ids: list[str] = []
    for cid in sorted(doc.components.keys(), key=len, reverse=True):
        (b4.setdefault(cid[:4], []) if len(cid) >= 4 else short_ids).append(cid)
    for pad in doc.pads.values():
        cands = (b4.get(pad.id[:4], []) if len(pad.id) > 4 else []) + short_ids
        if (mcid := next((c for c in cands if pad_belongs_to_comp_id(pad.id, c)), None)) is None:
            continue
        comp_pads.setdefault(mcid, []).append(pad)
        pnum = str(pad.num or "").strip()
        if pnum and pad.net_name and pnum not in comp_pins.get(mcid, {}):
            comp_pins.setdefault(mcid, {})[pnum] = pad.net_name
            net_to_comps.setdefault(pad.net_name, set()).add(mcid)
    return comp_pins, net_to_comps, comp_pads


def _extract_official_tags(comp: ComponentPrimitive, part_name: str, mpn: str) -> list[str]:
    tags: list[str] = []
    seen: set[str] = set()
    for t in (comp.attrs.get("DeviceTags") or []):
        if (st := str(t).strip()) and st.lower() not in seen:
            seen.add(st.lower())
            tags.append(st)
    if (ln := _clean_attr(comp, "LCSC Part Name")) and ln.lower() not in seen and ln.lower() not in (part_name.lower(), mpn.lower()):
        tags.append(ln[:64])
    return tags


def _extract_lcsc_id(comp: ComponentPrimitive) -> str:
    sp = _clean_attr(comp, "Supplier Part")
    if re.fullmatch(r"C\d{4,}", sp, re.IGNORECASE):
        return sp.upper()
    m = re.search(r"_(C\d{4,})$", _extract_device_name(comp), re.IGNORECASE)
    return m.group(1).upper() if m else ""


def classify_device_category(
    doc: PcbDocument, cid: str, base_role: str, comp_pins: dict[str, dict[str, str]]
) -> str:
    """Classify a component into a universal semantic device category (zero board hardcoding)."""
    comp = doc.components.get(cid)
    if comp is None:
        return "other"
    if base_role in ("resistor", "capacitor", "inductor", "ferrite_bead", "crystal", "led", "switch", "testpoint_or_jumper", "transistor", "connector"):
        return base_role
    if base_role in ("diode", "tvs_esd"):
        return "diode"

    dev, mpn = _extract_device_name(comp), _clean_attr(comp, "Manufacturer Part")
    tags_lcsc_u = f"{' '.join(str(t) for t in (comp.attrs.get('DeviceTags') or []))} {_clean_attr(comp, 'LCSC Part Name')}".upper()
    meta_u = f"{tags_lcsc_u} {_clean_attr(comp, 'Description')}".upper()
    part_u = f"{dev} {mpn}".upper()
    fp_u = f"{_clean_attr(comp, 'FootprintName')} {_clean_attr(comp, 'Supplier Footprint')}".upper()
    pnames = {str(i.get("name") or "").strip().upper() for i in doc.component_pin_meta.get(cid, {}).values() if str(i.get("name") or "").strip()}
    pcnt = max(len(comp_pins.get(cid, {})), len(pnames))

    # Check explicit DC-DC / LDO regulators BEFORE prose voltage-reference hints (LDO/Buck descriptions often mention "内置电压基准")
    has_sw, has_vin = any(_PIN_SW_RE.fullmatch(p) for p in pnames), any(p in ("VIN", "IN", "VI", "PVIN") for p in pnames)
    has_vout = any(_PIN_REG_OUT_RE.fullmatch(p) for p in pnames)
    if base_role == "dcdc" or any(k in meta_u for k in ("DC-DC", "开关稳压", "降压", "升压", "BUCK", "BOOST", "PMIC")) or any(k in part_u for k in DCDC_IC_KEYWORDS) or (has_sw and (has_vin or any(_PIN_FB_RE.fullmatch(p) for p in pnames))):
        return "dcdc_regulator"
    if base_role == "ldo" or any(k in meta_u for k in ("线性稳压", "LDO", "三端稳压")) or _LDO_RE.search(part_u):
        return "ldo_regulator"
    if any(k in tags_lcsc_u for k in ("电压基准", "基准电压", "基准源", "VOLTAGE REF", "SHUNT REF")) or _VREF_RE.search(part_u) or (pcnt <= 8 and "CATHODE" in pnames and "ANODE" in pnames and bool(pnames & {"ADJ", "REF", "VREF"})):
        return "voltage_reference"
    if any(k in meta_u for k in ("运算放大器", "OPAMP", "OP-AMP", "OP AMP", "OPERATIONAL AMPLIFIER", "比较器", "COMPARATOR", "仪表放大器")) or _OPAMP_RE.search(part_u) or (any(_PIN_INP_RE.fullmatch(p) for p in pnames) and any(_PIN_INM_RE.fullmatch(p) for p in pnames) and any(_PIN_OP_OUT_RE.fullmatch(p) for p in pnames)):
        return "opamp"
    if any(k in meta_u for k in ("数模转换", "模数转换", "数据转换", "DAC", "ADC", "CODEC")) or _DAC_ADC_RE.search(part_u) or ("VREF" in pnames and bool(pnames & {"SDI", "SDO", "MOSI", "MISO", "SCK", "SCLK"}) and has_vout):
        return "dac_adc"
    if pcnt <= 8 and has_vin and has_vout and (bool(pnames & _PIN_GND_EXACT) or any(_PIN_FB_RE.fullmatch(p) for p in pnames)):
        return "ldo_regulator"
    if any(k in meta_u for k in ("单片机", "微控制器", "处理器", "无线模块", "WIFI", "蓝牙", "MCU", "SOC", "FPGA", "DSP")) or _MCU_SOC_RE.search(part_u) or sum(1 for p in pnames if re.match(r"^(?:GPIO|PA\d|PB\d|PC\d|PD\d|PE\d|IO\d)", p)) >= 4:
        return "mcu_soc"
    if any(k in f"{part_u} {fp_u} {meta_u}" for k in ("HEADER", "BARREL", "DC_JACK", "TERMINAL", "CONN", "USB", "RECEPTACLE")):
        return "connector"
    return "ic" if base_role == "ic" else "other"


def _classify_pin_role(category: str, func_name: str, pin_type: str, net_name: str) -> str:
    fn, pt = (func_name or "").strip().upper(), (pin_type or "").strip().upper()
    net_gnd, is_num = bool(net_name) and _is_gnd_net(net_name), (not fn or fn.isdigit())
    if fn in _PIN_GND_EXACT or fn.startswith(("GND", "VSS")) or fn.endswith(("_GND", "_VSS")):
        return "gnd"
    if category == "opamp" and fn in ("V-", "VEE", "VS-", "VCC-", "VDD-"):
        return "gnd" if (net_gnd or not net_name) else "power_in"
    if (category == "voltage_reference" and fn in ("ANODE", "A") and net_gnd) or (is_num and net_gnd):
        return "gnd"
    if fn in ("NC", "N/C", "DNC", "UNUSED"):
        return "passive"
    if (
        (category in ("ldo_regulator", "dcdc_regulator") and (_PIN_REG_OUT_RE.fullmatch(fn) or _PIN_SW_RE.fullmatch(fn)))
        or (category == "opamp" and (_PIN_OP_OUT_RE.fullmatch(fn) or pt == "OUT"))
        or (category == "voltage_reference" and fn in ("VREF", "REF", "OUT", "VOUT", "VO", "K", "CATHODE", "VK"))
        or (category == "dac_adc" and re.fullmatch(r"^(?:V?OUT|AOUT|DAC_OUT)[A-D0-9]*$", fn))
        or (category in ("ic", "mcu_soc") and fn in ("VOUT", "VREG", "LDO_OUT", "V3", "V33"))
    ):
        return "driver_output"
    if (category == "opamp" and _PIN_INM_RE.fullmatch(fn)) or (category in ("ldo_regulator", "dcdc_regulator", "voltage_reference") and _PIN_FB_RE.fullmatch(fn)):
        return "feedback_in"
    if (category == "opamp" and _PIN_INP_RE.fullmatch(fn)) or fn in _PIN_SIG_IN_EXACT or re.fullmatch(r"^(?:AIN|ADC_?IN|CH)\d+$", fn):
        return "signal_in"
    if _PIN_PWR_IN_RE.fullmatch(fn) or (pt == "POWER" and not net_gnd):
        return "power_in"
    if category in ("connector", "diode", "transistor") or is_num:
        return "passive"
    return "signal_in" if pt == "IN" else "signal_io"


def _apply_symbolless_regulator_roles(category: str, pins: list[dict[str, Any]]) -> None:
    """Infer driver_output/power_in for symbol-less LDOs when pin names are purely numeric."""
    if category != "ldo_regulator" or any(p["pin_role"] == "driver_output" for p in pins):
        return
    rvols = [(v, p) for p in pins if p["net"] and not _is_gnd_net(p["net"]) and (v := _infer_nominal_rail_voltage(p["net"])) is not None and v > 0.0]
    dvs = sorted({round(v, 3) for v, _ in rvols})
    if len(dvs) >= 2:
        for v, p in rvols:
            p["pin_role"] = "driver_output" if abs(v - dvs[0]) < 1e-3 else ("power_in" if abs(v - dvs[-1]) < 1e-3 else p["pin_role"])


def _is_power_input_connector(comp: ComponentPrimitive, part_name: str, rail_name: str, pins: list[dict[str, Any]]) -> bool:
    blob = " ".join([part_name, _clean_attr(comp, "Manufacturer Part"), _clean_attr(comp, "FootprintName"), _clean_attr(comp, "LCSC Part Name"), " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or []))]).upper()
    u_rail = (rail_name or "").strip().upper()
    return (
        any(k in blob for k in _INPUT_CONN_KW)
        or any(u_rail.startswith(p) for p in ("VIN", "VBUS", "VBAT", "DC_IN", "+12V", "12V", "+24V", "24V", "PWR_IN"))
        or any((p.get("func_name") or "").strip().upper() in ("VBUS", "VIN", "VBAT", "+12V", "+24V", "DC_IN") for p in pins if (p.get("net") or "").upper() == u_rail)
    )


def _build_passive_index(
    doc: PcbDocument, roles: dict[str, str], comp_pins: dict[str, dict[str, str]]
) -> tuple[dict[str, str], dict[str, dict[str, Any]]]:
    labels: dict[str, str] = {}
    info: dict[str, dict[str, Any]] = {}
    for cid, comp in doc.components.items():
        if (role := roles[cid]) not in ("resistor", "capacitor", "inductor", "ferrite_bead"):
            continue
        des, dnp, val_si = comp.designator or cid, is_component_dnp(comp), None
        val_fmt = "DNP" if dnp else _clean_attr(comp, "Value")
        if not dnp:
            if role == "resistor" and (val_si := parse_resistance_ohm(comp)) is not None:
                val_fmt = format_resistance(val_si)
            elif role == "capacitor" and (val_si := parse_capacitance_farad(comp)) is not None:
                val_fmt = format_capacitance(val_si)
            elif role == "inductor" and (val_si := parse_inductance_henry(comp)) is not None:
                val_fmt = format_inductance(val_si)
        val_fmt = val_fmt or _clean_attr(comp, "LCSC Part Name") or _extract_device_name(comp) or "?"
        labels[cid] = f"{des}({val_fmt})"
        info[cid] = {"cid": cid, "designator": des, "role": role, "dnp": dnp, "value": val_fmt, "value_si": val_si, "nets": [n for n in comp_pins.get(cid, {}).values() if n]}
    return labels, info


def _pin_coords_mil(
    cid: str, comp: ComponentPrimitive, rail: str, pins: list[dict[str, Any]], comp_pads: dict[str, list[PadPrimitive]]
) -> list[tuple[str, float, float]]:
    rail_u = rail.upper()
    pad_map = {str(p.num or "").strip(): p for p in comp_pads.get(cid, []) if str(p.num or "").strip()}
    pts = [
        (str(pe.get("func_name") or pe.get("pin") or ""), float(pad.center_x), float(pad.center_y))
        if (pad := pad_map.get(str(pe.get("pin") or ""))) is not None
        else (str(pe.get("func_name") or pe.get("pin") or ""), float(comp.x), float(comp.y))
        for pe in pins if (pe.get("net") or "").upper() == rail_u
    ]
    return pts or [("", float(comp.x), float(comp.y))]


def _detect_cap_clusters(
    doc: PcbDocument,
    rail_caps: list[dict[str, Any]],
    rail_ic_pts: list[tuple[str, str, float, float]],
    rail_headers: list[tuple[str, float, float]],
) -> list[dict[str, Any]]:
    """Find connected components of same-rail, same-value (<=15%) caps within <=5.0 mm."""
    n = len(rail_caps)
    if n < 2:
        return []
    coords = [(float(doc.components[c["cid"]].x), float(doc.components[c["cid"]].y)) for c in rail_caps]
    adj: list[list[int]] = [[] for _ in range(n)]
    for i in range(n):
        v_i, f_i = rail_caps[i]["value_si"], rail_caps[i]["value"]
        for j in range(i + 1, n):
            v_j, f_j = rail_caps[j]["value_si"], rail_caps[j]["value"]
            same_v = (abs(v_i - v_j) / max(v_i, v_j) <= _CLUSTER_VAL_TOL) if (v_i and v_j and v_i > 0 and v_j > 0) else (f_i == f_j)
            if same_v and math.hypot(coords[i][0] - coords[j][0], coords[i][1] - coords[j][1]) * MIL_TO_MM <= _CLUSTER_DIST_MM:
                adj[i].append(j)
                adj[j].append(i)

    visited, clusters = [False] * n, []
    for start in range(n):
        if visited[start] or not adj[start]:
            continue
        idxs, q, visited[start] = [], deque([start]), True
        while q:
            cur = q.popleft()
            idxs.append(cur)
            for nb in adj[cur]:
                if not visited[nb]:
                    visited[nb] = True
                    q.append(nb)
        if len(idxs) < 2:
            continue
        members = sorted((rail_caps[i] for i in idxs), key=lambda m: _nat_key(m["designator"]))
        mc = [(float(doc.components[m["cid"]].x), float(doc.components[m["cid"]].y)) for m in members]
        cx, cy = sum(x for x, _ in mc) / len(mc), sum(y for _, y in mc) / len(mc)
        span_mm = max(math.hypot(mc[a][0] - mc[b][0], mc[a][1] - mc[b][1]) * MIL_TO_MM for a in range(len(mc)) for b in range(a + 1, len(mc)))
        hdr_dists = [(hd, math.hypot(cx - hx, cy - hy) * MIL_TO_MM) for hd, hx, hy in rail_headers]
        clusters.append({
            "value": members[0]["value"], "designators": [m["designator"] for m in members], "count": len(members),
            "cluster_span_mm": round(span_mm, 1), "centroid_mm": [round(cx * MIL_TO_MM, 1), round(cy * MIL_TO_MM, 1)],
            "nearest_ic_mm": round(min(math.hypot(cx - ix, cy - iy) * MIL_TO_MM for _, _, ix, iy in rail_ic_pts), 1) if rail_ic_pts else None,
            "nearest_header_mm": round(min(d for _, d in hdr_dists), 1) if hdr_dists else None,
            "distant_headers_over_10mm": sorted((hd for hd, d in hdr_dists if d > _DISTANT_HEADER_MM), key=_nat_key),
        })
    clusters.sort(key=lambda cl: (-cl["count"], _nat_key(cl["designators"][0])))
    return clusters


def _build_pitfall_hints(doc: PcbDocument, *, limit: int) -> list[dict[str, Any]]:
    raw = audit_board_pitfalls(doc, include_pinout_audit=True)
    sev_rank = {"CRITICAL": 0, "WARNING": 1, "INFO": 2}
    raw.sort(key=lambda f: (sev_rank.get(f.severity, 9), f.code, f.designators[0] if f.designators else ""))
    hints: list[dict[str, Any]] = []
    for f in raw[:limit]:
        if f.code == RULE_PACKAGE_PINOUT_MISMATCH:
            fam, pkg = str(f.metrics.get("family") or "unknown"), str(f.metrics.get("package") or "")
            reasons = "; ".join(str(r) for r in (f.metrics.get("reasons") or [])[:2])
            pid, title = f"package_pinout_mismatch:{fam.lower()}", (f"{fam} ({pkg}) pinout mismatch: {reasons}" if reasons else f"{fam} ({pkg}) pinout mismatch")
        else:
            pid, title = str(f.metrics.get("pitfall_id") or f.code), str(f.metrics.get("pitfall_title") or f.message[:140])
        hints.append({"id": pid, "severity": f.severity, "title": title, "designators": list(f.designators), "net_name": f.net_name})
    return hints


def _enforce_compact_budget(packet: dict[str, Any], byte_limit: int = _COMPACT_BYTE_BUDGET) -> dict[str, Any]:
    """Deterministically trim secondary verbose fields if a large board exceeds the compact byte budget."""
    def _sz() -> int:
        return len(json.dumps(packet, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))

    if _sz() <= byte_limit:
        return packet
    devs = packet.get("active_device_topology") or []
    loops = packet.get("power_and_analog_loops") or []
    mat = packet.get("spatial_passive_placement_matrix") or []
    for dev in devs:
        dev["official_tags"] = (dev.get("official_tags") or [])[:2]
        for pin in dev.get("pins") or []:
            pin.pop("net_passives", None)
    if _sz() <= byte_limit:
        return packet
    for row in mat:
        row["capacitors"] = (row.get("capacitors") or [])[:3]
        for cl in row.get("clusters") or []:
            if len(ds := cl.get("designators") or []) > 8:
                cl["designators"] = ds[:6] + [f"+{len(ds) - 6} more"]
    if _sz() <= byte_limit:
        return packet
    for dev in devs:
        dev["pins"] = (dev.get("pins") or [])[:4]
    if (vitals := packet.get("board_physical_vitals")) and isinstance(vitals, dict):
        if len(ct := vitals.get("connector_pin_tables") or []) > 8:
            vitals["connector_pin_tables"] = [{**c, "pins": (c.get("pins") or [])[:4]} for c in ct[:8]]
        elif ct:
            vitals["connector_pin_tables"] = [{**c, "pins": (c.get("pins") or [])[:6]} for c in ct]
        if isinstance(par := vitals.get("sch_pcb_parity"), dict) and len(rows := par.get("ic_and_connector_pins") or []) > 8:
            mism = [r for r in rows if r.get("sch_pins") and r.get("pcb_pins") and r["sch_pins"] != r["pcb_pins"]]
            par["ic_and_connector_pins"] = (mism + [r for r in rows if r not in mism])[:8]
    if (radar := packet.get("raw_anomaly_radar")) and isinstance(radar, dict):
        if isinstance(orph := radar.get("orphan_primitives"), dict) and len(ms := orph.get("connectors_missing_silkscreen") or []) > 8:
            orph["connectors_missing_silkscreen"] = ms[:8]
    for lp in loops:
        lp["capacitors_on_rail"] = (lp.get("capacitors_on_rail") or [])[:3]
        lp["ic_loads"] = (lp.get("ic_loads") or [])[:4]
        lp["external_headers"] = (lp.get("external_headers") or [])[:8]
    while len(devs) > 8 and _sz() > byte_limit:
        devs.pop()
    if _sz() > byte_limit:
        for row in mat:
            row["capacitors"] = []
        if isinstance(vitals := packet.get("board_physical_vitals"), dict):
            vitals["connector_pin_tables"] = (vitals.get("connector_pin_tables") or [])[:4]
            if isinstance(par := vitals.get("sch_pcb_parity"), dict):
                par["ic_and_connector_pins"] = (par.get("ic_and_connector_pins") or [])[:4]
    while len(devs) > 4 and _sz() > byte_limit:
        devs.pop()
    while len(loops) > 4 and _sz() > byte_limit:
        loops.pop()
    while len(mat) > 4 and _sz() > byte_limit:
        mat.pop()
    if _sz() > byte_limit:
        for lp in loops:
            lp["external_headers"] = (lp.get("external_headers") or [])[:3]
            lp["ic_loads"] = (lp.get("ic_loads") or [])[:2]
        for row in mat:
            for cl in row.get("clusters") or []:
                cl["distant_headers_over_10mm"] = (cl.get("distant_headers_over_10mm") or [])[:3]
    if _sz() > byte_limit:
        if isinstance(hints := packet.get("pitfall_hints"), list) and len(hints) > 6:
            packet["pitfall_hints"] = hints[:6]
        if isinstance(radar := packet.get("raw_anomaly_radar"), dict) and isinstance(orph := radar.get("orphan_primitives"), dict):
            if len(ms := orph.get("connectors_missing_silkscreen") or []) > 4:
                orph["connectors_missing_silkscreen"] = ms[:4]
    if _sz() > byte_limit and isinstance(vitals := packet.get("board_physical_vitals"), dict):
        vitals["connector_pin_tables"] = []
        if isinstance(par := vitals.get("sch_pcb_parity"), dict):
            par["ic_and_connector_pins"] = []
    if _sz() > byte_limit and isinstance(hints := packet.get("pitfall_hints"), list):
        packet["pitfall_hints"] = hints[:3]
    packet.setdefault("meta", {})["budget_compacted"] = True
    return packet


def _has_gnd_cap_on_net(net: str, net_to_comps: dict[str, set[str]], passive_info: dict[str, dict[str, Any]]) -> bool:
    return any(
        o in passive_info and passive_info[o]["role"] == "capacitor" and not passive_info[o]["dnp"] and any(_is_gnd_net(x) for x in passive_info[o]["nets"])
        for o in net_to_comps.get(net, ())
    )


def _build_loops_and_spatial(
    doc: PcbDocument,
    categories: dict[str, str],
    all_pins: dict[str, list[dict[str, Any]]],
    net_to_comps: dict[str, set[str]],
    comp_pads: dict[str, list[PadPrimitive]],
    passive_labels: dict[str, str],
    passive_info: dict[str, dict[str, Any]],
    *,
    large_board: bool,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    series_res: dict[str, list[tuple[str, str, float]]] = {}
    series_ind: dict[str, list[tuple[str, str]]] = {}
    for pcid, pi in passive_info.items():
        if pi["dnp"] or len(unets := sorted({n for n in pi["nets"] if n and not _is_gnd_net(n)})) != 2:
            continue
        if pi["role"] == "resistor" and pi["value_si"] is not None and _R_ISO_MIN_OHM <= pi["value_si"] <= _R_ISO_MAX_OHM:
            series_res.setdefault(unets[0], []).append((pcid, unets[1], pi["value_si"]))
            series_res.setdefault(unets[1], []).append((pcid, unets[0], pi["value_si"]))
        elif pi["role"] == "inductor":
            series_ind.setdefault(unets[0], []).append((pcid, unets[1]))
            series_ind.setdefault(unets[1], []).append((pcid, unets[0]))

    direct_drivers: dict[str, list[tuple[str, list[str], bool]]] = {}
    cand_rails: set[str] = {n for n in net_to_comps if n and _is_power_net(n)}
    for cid, pins in all_pins.items():
        if (cat := categories[cid]) not in _ACTIVE_IC_CATS:
            continue
        out_m: dict[str, list[str]] = {}
        fb_m: dict[str, list[str]] = {}
        for p in pins:
            if not (net := p["net"]) or _is_gnd_net(net):
                continue
            if p["pin_role"] == "driver_output":
                out_m.setdefault(net, []).append(p["func_name"] or p["pin"])
                cand_rails.add(net)
                if cat == "dcdc_regulator":
                    cand_rails.update(n2 for _, n2 in series_ind.get(net, ()))
                if cat in ("opamp", "voltage_reference", "dac_adc", "ldo_regulator"):
                    cand_rails.update(n2 for _, n2, _ in series_res.get(net, ()) if _has_gnd_cap_on_net(n2, net_to_comps, passive_info))
            elif p["pin_role"] == "feedback_in":
                fb_m.setdefault(net, []).append(p["func_name"] or p["pin"])
            elif p["pin_role"] == "power_in" and cat in ("ldo_regulator", "dcdc_regulator"):
                cand_rails.add(net)
        for net, opins in out_m.items():
            fbs = fb_m.get(net, [])
            direct_drivers.setdefault(net, []).append((cid, list(dict.fromkeys(opins + fbs)), cat == "opamp" and bool(fbs)))

    def _drv_dict(dcid: str, dpins: list[str], role: str, *, ufb: bool = False, via: str = "") -> dict[str, Any]:
        ddes, dpart = doc.components[dcid].designator or dcid, _extract_device_name(doc.components[dcid])
        lbl = f"{ddes}({dpart})[{', '.join(dpins)}]" + (f" via {via}" if via else "")
        d: dict[str, Any] = {"designator": ddes, "part_name": dpart, "device_category": categories[dcid], "driver_role": role, "pins": dpins, "label": lbl}
        if via:
            d["via"] = via
        if ufb:
            d["unity_gain_feedback"] = True
        return d

    loops: list[dict[str, Any]] = []
    rail_caps_idx: dict[str, list[dict[str, Any]]] = {}
    for rail in sorted(cand_rails, key=_nat_key):
        cids_on = sorted((c for c in net_to_comps.get(rail, ()) if c in doc.components), key=lambda c: _nat_key(doc.components[c].designator or c))
        drivers: list[dict[str, Any]] = []
        drv_cids: set[str] = set()
        via_iso = False

        for dcid, dpins, ufb in sorted(direct_drivers.get(rail, ()), key=lambda t: _nat_key(doc.components[t[0]].designator or t[0])):
            drivers.append(_drv_dict(dcid, dpins, "driver", ufb=ufb))
            drv_cids.add(dcid)
        if not drivers:
            for lcid, n_up in series_ind.get(rail, ()):
                for dcid, dpins, _ in direct_drivers.get(n_up, ()):
                    if categories[dcid] == "dcdc_regulator" and dcid not in drv_cids:
                        drivers.append(_drv_dict(dcid, dpins, "driver", via=passive_labels[lcid]))
                        drv_cids.add(dcid)
        if not drivers:
            for rcid, n_up, _ in series_res.get(rail, ()):
                for dcid, dpins, ufb in direct_drivers.get(n_up, ()):
                    if categories[dcid] in ("opamp", "voltage_reference", "dac_adc", "ldo_regulator") and dcid not in drv_cids:
                        drivers.append(_drv_dict(dcid, dpins, "series_isolated_driver", ufb=ufb, via=passive_labels[rcid]))
                        drv_cids.add(dcid)
                        via_iso = True

        conns = [c for c in cids_on if categories[c] == "connector" and not is_component_dnp(doc.components[c])]
        if drivers:
            ext_headers = [doc.components[c].designator or c for c in conns]
        elif conns:
            chosen = [c for c in conns if _is_power_input_connector(doc.components[c], _extract_device_name(doc.components[c]), rail, all_pins.get(c, []))] or conns
            for ccid in chosen:
                cpins = [p["func_name"] or p["pin"] for p in all_pins.get(ccid, []) if (p["net"] or "").upper() == rail.upper()]
                drivers.append(_drv_dict(ccid, cpins, "external_input_connector"))
                drv_cids.add(ccid)
            ext_headers = [doc.components[c].designator or c for c in conns if c not in set(chosen)]
        else:
            ext_headers = []

        ic_loads = [
            {
                "designator": (ldes := doc.components[lc].designator or lc),
                "part_name": (lpart := _extract_device_name(doc.components[lc])),
                "device_category": categories[lc],
                "pins": (lp := list(dict.fromkeys(p["func_name"] or p["pin"] for p in all_pins.get(lc, []) if (p["net"] or "").upper() == rail.upper() and p["pin_role"] != "gnd"))),
                "label": f"{ldes}({lpart})[{', '.join(lp)}]",
            }
            for lc in cids_on if lc not in drv_cids and categories[lc] in _ACTIVE_IC_CATS and not is_component_dnp(doc.components[lc])
        ]

        rail_caps = sorted(
            (p for c in cids_on if (p := passive_info.get(c)) and not p["dnp"] and p["role"] == "capacitor" and any(_is_gnd_net(n) for n in p["nets"])),
            key=lambda c: _nat_key(c["designator"]),
        )
        rail_caps_idx[rail] = rail_caps
        caps_out = [{"designator": c["designator"], "value": c["value"], "cap_uf": round(c["value_si"] * 1e6, 6) if c["value_si"] is not None else None} for c in rail_caps]
        total_uf = round(sum(c["cap_uf"] for c in caps_out if c["cap_uf"] is not None), 4)

        r_iso_notes: list[str] = []
        has_r_iso = via_iso
        if not via_iso and any(d["driver_role"] == "driver" for d in drivers) and total_uf < 0.005:
            for rcid, n2, _ in series_res.get(rail, ()):
                n2_c = net_to_comps.get(n2, set())
                own_fb_only = any(dc in n2_c and any(p["net"].upper() == n2.upper() and p["pin_role"] == "feedback_in" for p in all_pins.get(dc, [])) for dc in drv_cids) and not _has_gnd_cap_on_net(n2, net_to_comps, passive_info)
                if not own_fb_only and any((o in passive_info and passive_info[o]["role"] == "capacitor" and not passive_info[o]["dnp"]) or (o not in drv_cids and categories.get(o) in (_ACTIVE_IC_CATS | {"connector"})) for o in n2_c):
                    has_r_iso = True
                    r_iso_notes.append(f"{passive_labels[rcid]}->{n2}")

        loop_ent: dict[str, Any] = {
            "rail": rail, "nominal_v": _infer_nominal_rail_voltage(rail), "drivers": drivers, "ic_loads": ic_loads,
            "external_headers": sorted(ext_headers, key=_nat_key), "direct_capacitance_uf": 0.0 if via_iso else total_uf,
            "has_series_isolation_resistor": has_r_iso, "capacitors_on_rail": caps_out,
        }
        if via_iso and total_uf > 0.0:
            loop_ent["isolated_capacitance_uf"] = total_uf
        if r_iso_notes:
            loop_ent["series_isolation_resistors"] = r_iso_notes
        loops.append(loop_ent)

    loops.sort(key=lambda lp: (0 if any(d["driver_role"] in ("driver", "series_isolated_driver") for d in lp["drivers"]) else (1 if lp["drivers"] else 2), -len(lp["capacitors_on_rail"]), _nat_key(lp["rail"])))
    if large_board and len(loops) > 16:
        loops = loops[:16]

    spatial: list[dict[str, Any]] = []
    for lp in loops:
        if not (rail_caps := rail_caps_idx.get(rail := lp["rail"], [])):
            continue
        cids_on = net_to_comps.get(rail, set())
        ic_pts = [
            (doc.components[ic].designator or ic, pn, px, py)
            for ic in sorted(cids_on, key=lambda c: _nat_key(doc.components[c].designator or c))
            if categories[ic] in _ACTIVE_IC_CATS and not is_component_dnp(doc.components[ic])
            for pn, px, py in _pin_coords_mil(ic, doc.components[ic], rail, all_pins.get(ic, []), comp_pads)
        ]
        hdrs = [
            (doc.components[h].designator or h, float(doc.components[h].x), float(doc.components[h].y))
            for h in sorted(cids_on, key=lambda c: _nat_key(doc.components[c].designator or c))
            if categories[h] == "connector" and not is_component_dnp(doc.components[h])
        ]
        cap_rows = []
        for ci in rail_caps:
            cx, cy = float(doc.components[ci["cid"]].x), float(doc.components[ci["cid"]].y)
            nic = min(((math.hypot(cx - ix, cy - iy) * MIL_TO_MM, ides, ipin) for ides, ipin, ix, iy in ic_pts), key=lambda t: (t[0], _nat_key(t[1]), t[2])) if ic_pts else None
            nhd = min(((math.hypot(cx - hx, cy - hy) * MIL_TO_MM, hdes) for hdes, hx, hy in hdrs), key=lambda t: (t[0], _nat_key(t[1]))) if hdrs else None
            cap_rows.append({
                "designator": ci["designator"], "value": ci["value"], "xy_mm": [round(cx * MIL_TO_MM, 1), round(cy * MIL_TO_MM, 1)],
                "nearest_active_ic_pin": {"designator": nic[1], "pin_name": nic[2], "dist_mm": round(nic[0], 1)} if nic else None,
                "nearest_header_or_conn": {"designator": nhd[1], "dist_mm": round(nhd[0], 1)} if nhd else None,
            })
        emitted = sorted(cap_rows, key=lambda r: (-(r["nearest_active_ic_pin"]["dist_mm"] if r["nearest_active_ic_pin"] else 0.0), _nat_key(r["designator"])))[:8] if (large_board and len(cap_rows) > 8) else cap_rows
        spatial.append({"rail": rail, "total_cap_count": len(cap_rows), "capacitors": emitted, "clusters": _detect_cap_clusters(doc, rail_caps, ic_pts, hdrs)})
    return loops, (spatial[:12] if large_board and len(spatial) > 12 else spatial)


def build_design_review_packet(
    doc: PcbDocument, *, compact_for_live: bool = False, max_active_ics: int = 24
) -> dict[str, Any]:
    """Build the 4-section zero-hardcoding Semantic + Spatial Design Review Packet."""
    comp_pins, net_to_comps, comp_pads = _collect_topology_maps(doc)
    base_roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    for cid, comp in doc.components.items():
        if base_roles[cid] != "other" or len(comp_pins.get(cid, {})) > 3:
            continue
        ud = (comp.designator or "").strip().upper()
        if ud.startswith("R_") and parse_resistance_ohm(comp) is not None:
            base_roles[cid] = "resistor"
        elif ud.startswith("C_") and parse_capacitance_farad(comp) is not None:
            base_roles[cid] = "capacitor"
        elif ud.startswith("L_") and parse_inductance_henry(comp) is not None:
            base_roles[cid] = "inductor"
    categories = {cid: classify_device_category(doc, cid, base_roles[cid], comp_pins) for cid in doc.components}
    passive_labels, passive_info = _build_passive_index(doc, base_roles, comp_pins)

    total_comps = len(doc.components)
    large_board = total_comps > 150
    eff_compact = compact_for_live or large_board
    eff_max = min(max_active_ics, 16 if (compact_for_live and large_board) else (20 if large_board else max_active_ics))
    max_npass = 5 if eff_compact else 8
    net_pass_strs = {
        n: [passive_labels[c] for c in sorted((x for x in cids if x in passive_labels), key=lambda x: _nat_key(doc.components[x].designator or x))]
        for n, cids in net_to_comps.items() if n and not _is_gnd_net(n)
    }

    active_recs: list[tuple[int, tuple[Any, ...], dict[str, Any]]] = []
    all_pins: dict[str, list[dict[str, Any]]] = {}
    for cid, comp in doc.components.items():
        if (cat := categories[cid]) not in _ALL_ACTIVE_CATS or is_component_dnp(comp):
            continue
        des, part_name, mpn = comp.designator or cid, _extract_device_name(comp), _clean_attr(comp, "Manufacturer Part")
        pmeta, pmap = doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {})
        full_pins: list[dict[str, Any]] = []
        for pn in sorted(set(pmeta.keys()) | set(pmap.keys()), key=_nat_key):
            net_v = (pmap.get(pn) or pmeta.get(pn, {}).get("net") or "").strip()
            fname = str(pmeta.get(pn, {}).get("name") or pn).strip()
            pe: dict[str, Any] = {"pin": pn, "func_name": fname, "pin_role": _classify_pin_role(cat, fname, str(pmeta.get(pn, {}).get("type") or ""), net_v), "net": net_v}
            if net_v and not _is_gnd_net(net_v) and (np := net_pass_strs.get(net_v)):
                pe["net_passives"] = np[:max_npass] + [f"+{len(np) - max_npass} more"] if len(np) > max_npass else list(np)
            full_pins.append(pe)
        _apply_symbolless_regulator_roles(cat, full_pins)
        all_pins[cid] = full_pins

        emitted = [p for p in full_pins if p["net"] or p["pin_role"] in ("driver_output", "feedback_in", "power_in")] if eff_compact else list(full_pins)
        omitted = 0
        if large_board and len(emitted) > 12:
            rr = {"driver_output": 0, "feedback_in": 1, "power_in": 2, "signal_in": 3, "gnd": 4, "signal_io": 5, "passive": 6}
            emitted.sort(key=lambda p: (rr.get(p["pin_role"], 9), _nat_key(p["pin"])))
            omitted, emitted = len(emitted) - 12, emitted[:12]

        conn_blob = f"{part_name} {_clean_attr(comp, 'FootprintName')} {' '.join(str(t) for t in (comp.attrs.get('DeviceTags') or []))}".upper()
        prio = (4 if any(k in conn_blob for k in _PRIO_CONN_KW) else 5) if cat == "connector" else _CAT_PRIO.get(cat, 8)
        dev_obj: dict[str, Any] = {
            "designator": des, "part_name": part_name, "mpn": mpn, "lcsc_id": _extract_lcsc_id(comp),
            "device_category": cat, "official_tags": _extract_official_tags(comp, part_name, mpn),
            "xy_mm": [round(comp.x * MIL_TO_MM, 1), round(comp.y * MIL_TO_MM, 1)], "pins": emitted,
        }
        if omitted:
            dev_obj["omitted_pins"] = omitted
        active_recs.append((prio, _nat_key(des), dev_obj))

    active_recs.sort(key=lambda t: (t[0], t[1]))
    active_topology = [r[2] for r in active_recs[:eff_max]]
    loops, spatial = _build_loops_and_spatial(doc, categories, all_pins, net_to_comps, comp_pads, passive_labels, passive_info, large_board=large_board)
    packet: dict[str, Any] = {
        "meta": {"total_components": total_comps, "total_active_devices": len(active_recs), "included_active_devices": len(active_topology), "compact_mode": eff_compact},
        "active_device_topology": active_topology,
        "power_and_analog_loops": loops,
        "spatial_passive_placement_matrix": spatial,
        "pitfall_hints": _build_pitfall_hints(doc, limit=16 if eff_compact else 32),
    }
    packet.update(build_review_packet_enhancements(doc, active_topology, spatial))
    return _enforce_compact_budget(packet) if eff_compact else packet
