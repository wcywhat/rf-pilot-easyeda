"""Hardware-Engineer-Grade Staged Board Bring-Up & First-Power-On Checklist Generator (v4.6).

Auto-extracts real physical circuit facts directly from `PcbDocument` (zero board hardcoding):
  1. Positive & negative power rails, inferred nominal voltages, local reference ground
     domains (respecting galvanic `PGND` boundaries via `power_isolation_audit`),
     bulk/decoupling caps, and exact physical probe pads (`designator.pin`, `(x_mm, y_mm)`).
  2. Populated `0Ω` / `0R` debug isolation jumpers (`parse_resistance_ohm(comp) == 0.0`)
     bridging power rail segments and their downstream IC loads.
  3. 4-Stage bring-up runbook (`BRINGUP_CHECKLIST.md`):
       Stage 0 (断电冷测防短路) -> Stage 1 (电源与防反接级) -> Stage 2 (逐个补焊 0Ω 跳线)
       -> Stage 3 (模拟/数字/射频功能、热成像与极性/Pin-1 目检表).
"""

from __future__ import annotations

import re
from collections import Counter, defaultdict, deque
from pathlib import Path
from typing import Any

from rf_pilot.engine.analog_dfm_audit import _classify_role, _infer_signed_dc_rail_voltage
from rf_pilot.engine.ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from rf_pilot.engine.neg_rail_protection import is_negative_power_rail
from rf_pilot.engine.pmic_audit import _build_comp_maps, _infer_effective_rail_voltage
from rf_pilot.engine.power_isolation_audit import (
    classify_power_switch_thermal_devices,
    find_isolation_boundaries,
    parse_capacitor_voltage_v,
)
from rf_pilot.engine.rf_chain import _extract_device_name, _is_rf_connector, _is_rf_transceiver, classify_coax_connector_domains
from rf_pilot.engine.rlc_audit import format_capacitance, is_component_dnp, parse_capacitance_farad, parse_resistance_ohm
from rf_pilot.eprj3.geometry import is_ground_net_name
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument

__all__ = ["generate_bringup_checklist", "render_bringup_checklist_markdown"]

_POLARIZED_CAP_RE = re.compile(r"(?:TANT|ELECTRO|ALUM|CAP[-_]?(?:POL|TH|SMD[-_]?D)|CPOL|CASE[-_]?[ABCD]|SMD[-_]?D\d|RADIAL|铝电解|钽电容|电解电容|有极性)", re.I)
_REV_PROT_KW = ("AO3401", "AO3400", "SI2301", "SI2302", "SS14", "SS34", "SS54", "1N5819", "B5819", "SMBJ", "SMAJ", "PMEG", "TVS", "SCHOTTKY", "FUSE", "PTC", "PPTC", "PMOS", "NMOS")
_OPAMP_RE = re.compile(r"(?:NE5532|LM358|LM324|LM321|TL07|TL08|TL97|OPA\d|MCP60|AD80|AD86|TLV23|TLV90|INA\d|运放|放大器)", re.I)
_MCU_RE = re.compile(r"(?:ESP32|ESP8266|STM32|GD32|RP2040|NRF52|NRF53|CH32|ATMEGA|RK35|IMX|FPGA|单片机|微控制器)", re.I)
_RF_MMIC_RE = re.compile(r"(?:ERA-3|SPF5189|MAR-6|PGA-103|GALI-|BGA28|SBB5089|MAX275|ADF435|HMC|QPA|SKY6|LNA|PA_)", re.I)
_DOWNSTREAM_HINT_RE = re.compile(r"(?:_DBG|_LOAD|_ANA|_DIG|_RF|_STAGE|_SUB|_ISO|_FILT|_PROT|_OUT|_CORE|_VDD|_VCC)$", re.I)
_LAYER_LABEL = {1: "Top", 2: "Bottom", 12: "TH/Multi"}
_ROLE_PROBE_PRIO = {
    "testpoint_or_jumper": 0, "connector": 1, "capacitor": 2, "inductor": 3,
    "ferrite_bead": 3, "resistor": 4, "diode": 4, "ldo": 5, "dcdc": 5, "transistor": 5, "ic": 6,
}


def _natural_key(text: str) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z_]+)(\d+)(.*)$", (text or "").strip())
    return (m.group(1).upper(), int(m.group(2)), m.group(3)) if m else ((text or "").upper(), 0, "")


def _comp_blob_u(comp: ComponentPrimitive) -> str:
    parts = [comp.designator or "", _extract_device_name(comp)] + [
        str(v) for k in ("Value", "FootprintName", "Supplier Footprint", "Package", "Manufacturer Part", "LCSC Part Name", "Description")
        if (v := comp.attrs.get(k)) and not str(v).startswith("={")
    ]
    if isinstance(comp.attrs.get("DeviceTags"), list):
        parts.extend(str(t) for t in comp.attrs["DeviceTags"] if t)
    return " ".join(parts).upper()


def _comp_package(comp: ComponentPrimitive) -> str:
    return next((str(comp.attrs.get(k)).strip() for k in ("Supplier Footprint", "Package", "FootprintName") if comp.attrs.get(k) and not str(comp.attrs.get(k)).startswith("={")), "")


def _infer_rail_polarity_and_v(net_name: str) -> tuple[str | None, float | None]:
    s = (net_name or "").strip()
    if not s or s.startswith("$") or is_ground_net_name(s):
        return None, None
    v_signed, _ = _infer_signed_dc_rail_voltage(s)
    if v_signed is not None and abs(v_signed) > 0.1:
        return ("negative" if v_signed < 0 else "positive"), round(v_signed, 3)
    if is_negative_power_rail(s):
        return "negative", None
    if is_positive_power_rail(s):
        v_pos = _infer_effective_rail_voltage(s) or infer_rail_nominal_voltage(s)
        return "positive", (round(float(v_pos), 3) if v_pos is not None else None)
    return None, None


def _is_zero_ohm_part(comp: ComponentPrimitive, role: str) -> bool:
    if is_component_dnp(comp):
        return False
    if role == "resistor":
        return parse_resistance_ohm(comp) == 0.0
    if role == "testpoint_or_jumper":
        return re.sub(r"\s+", "", str(comp.attrs.get("Value") or "")).upper() in ("0R", "0Ω", "0OHM", "0", "000", "0R0")
    return False


def _find_probe_points(
    doc: PcbDocument, net_u: str, comp_pins: dict[str, dict[str, str]],
    net_u_to_comps: dict[str, set[str]], comp_pads: dict[str, list[PadPrimitive]], roles: dict[str, str], *, limit: int = 3,
) -> list[dict[str, Any]]:
    """Rank accessible physical probe pads (`designator.pin`, `(x_mm, y_mm)`), avoiding RF antennas for power/GND."""
    cands: list[tuple[int, tuple[str, int, str], dict[str, Any]]] = []
    seen: set[str] = set()
    for cid in net_u_to_comps.get(net_u, ()):
        comp = doc.components.get(cid)
        if comp is None or is_component_dnp(comp):
            continue
        des, role = (comp.designator or cid).strip(), roles.get(cid, "other")
        prio = _ROLE_PROBE_PRIO.get(role, 7)
        if role == "connector" and (des.upper().startswith("ANT") or _is_rf_connector(comp, _extract_device_name(comp))):
            prio = 6
        pads_hit = [p for p in comp_pads.get(cid, ()) if (p.net_name or "").strip().upper() == net_u]
        if pads_hit:
            pad = sorted(pads_hit, key=lambda p: _natural_key(str(p.num)))[0]
            pin = str(pad.num or "1").strip()
            x_mm, y_mm = round(pad.center_x * MIL_TO_MM, 2), round(pad.center_y * MIL_TO_MM, 2)
            layer = _LAYER_LABEL.get(int(pad.layer_id), f"L{pad.layer_id}")
        else:
            pin = next((str(pn) for pn, pn_net in sorted(comp_pins.get(cid, {}).items()) if pn_net.strip().upper() == net_u), "1")
            x_mm, y_mm = round(comp.x * MIL_TO_MM, 2), round(comp.y * MIL_TO_MM, 2)
            layer = _LAYER_LABEL.get(int(comp.layer_id), f"L{comp.layer_id}")
        ref = f"{des}.{pin}"
        if ref not in seen:
            seen.add(ref)
            cands.append((prio, _natural_key(des), {"pad_ref": ref, "designator": des, "pin": pin, "x_mm": x_mm, "y_mm": y_mm, "layer": layer, "role": role}))
    cands.sort(key=lambda item: (item[0], item[1]))
    return [c[2] for c in cands[:limit]]


def _extract_ground_domains_and_isolation(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_u_to_comps: dict[str, set[str]], net_u_disp: dict[str, str],
) -> tuple[dict[str, str], dict[str, str], list[dict[str, Any]], set[str]]:
    gnd_disp = {nu: disp for nu, disp in net_u_disp.items() if is_ground_net_name(disp)}
    for p in doc.pads.values():
        if p.net_name and is_ground_net_name(p.net_name):
            gnd_disp.setdefault(p.net_name.strip().upper(), p.net_name.strip())

    iso_info = find_isolation_boundaries(doc, comp_pins)
    isolator_cids: set[str] = set(iso_info.get("isolator_cids") or set())
    iso_bounds = [
        {"gnd_a": gnd_disp.get(ga, ga), "gnd_b": gnd_disp.get(gb, gb), "isolators": [r["designator"] for r in recs], "kinds": sorted({r["kind"] for r in recs})}
        for (ga, gb), recs in sorted((iso_info.get("boundaries") or {}).items())
    ]
    primary_gnd = gnd_disp.get("GND") or (sorted(gnd_disp.values(), key=_natural_key)[0] if gnd_disp else "GND")

    comp_gnds: dict[str, set[str]] = defaultdict(set)
    for cid, pmap in comp_pins.items():
        if cid not in isolator_cids and (cid not in doc.components or not is_component_dnp(doc.components[cid])):
            for n in pmap.values():
                if n and is_ground_net_name(n):
                    comp_gnds[cid].add(gnd_disp.get(n.strip().upper(), n.strip()))

    net_ref_gnd: dict[str, str] = {}
    for nu, cids in net_u_to_comps.items():
        if is_ground_net_name(net_u_disp.get(nu, nu)):
            continue
        votes: Counter[str] = Counter(g for cid in cids if cid not in isolator_cids for g in comp_gnds.get(cid, ()))
        net_ref_gnd[nu] = sorted(votes.items(), key=lambda kv: (-kv[1], 0 if kv[0].upper() == "GND" else 1, kv[0]))[0][0] if votes else primary_gnd
    return gnd_disp, net_ref_gnd, iso_bounds, isolator_cids


def _upstream_rail_score(doc: PcbDocument, net_u: str, net_u_to_comps: dict[str, set[str]], roles: dict[str, str], *, exclude_cid: str) -> float:
    score = (-1.5 if _DOWNSTREAM_HINT_RE.search(net_u) else 0.0) + (1.5 if any(t in net_u for t in ("RAW", "IN", "PROT", "FILT", "MAIN", "SYS", "BUS")) else 0.0)
    for cid in net_u_to_comps.get(net_u, ()):
        if cid == exclude_cid or cid not in doc.components or is_component_dnp(doc.components[cid]):
            continue
        comp, role = doc.components[cid], roles.get(cid, "other")
        if role == "connector" and not _is_rf_connector(comp, _extract_device_name(comp)):
            score += 6.0
        elif role in ("ldo", "dcdc"):
            score += 4.5
        elif role in ("transistor", "diode") and any(k in _comp_blob_u(comp) for k in _REV_PROT_KW):
            score += 3.5
        elif role == "ferrite_bead":
            score += 2.0
        elif role == "ic":
            score -= 2.5
    return score


def _trace_downstream_loads(
    doc: PcbDocument, start_u: str, blocked_u: str, comp_pins: dict[str, dict[str, str]],
    net_u_to_comps: dict[str, set[str]], roles: dict[str, str], isolator_cids: set[str], *, exclude_cid: str,
) -> list[dict[str, str]]:
    visited, q, loads = {start_u, blocked_u}, deque([start_u]), {}
    while q:
        for cid in net_u_to_comps.get(q.popleft(), ()):
            if cid == exclude_cid or cid in isolator_cids or cid not in doc.components or is_component_dnp(doc.components[cid]):
                continue
            comp, role = doc.components[cid], roles.get(cid, "other")
            des = (comp.designator or cid).strip()
            if role in ("ic", "ldo", "dcdc", "led"):
                loads.setdefault(des, {"designator": des, "device_name": _extract_device_name(comp), "role": role})
            elif role in ("ferrite_bead", "inductor") or _is_zero_ohm_part(comp, role):
                for nxt in comp_pins.get(cid, {}).values():
                    nu = (nxt or "").strip().upper()
                    if nu and not is_ground_net_name(nu) and nu not in visited:
                        visited.add(nu)
                        q.append(nu)
    return [loads[k] for k in sorted(loads, key=_natural_key)]


def _estimate_delta_i_ma(dn_loads: list[dict[str, str]]) -> tuple[int, int]:
    if not dn_loads:
        return 2, 20
    lo = hi = 0
    for ld in dn_loads:
        blob, role = f"{ld['designator']} {ld['device_name']}".upper(), ld["role"]
        d_lo, d_hi = (
            (1, 10) if role == "led"
            else (25, 120) if _RF_MMIC_RE.search(blob)
            else (15, 120) if _MCU_RE.search(blob)
            else (4, 25) if _OPAMP_RE.search(blob)
            else (5, 40) if role in ("ldo", "dcdc")
            else (5, 35)
        )
        lo, hi = lo + d_lo, hi + d_hi
    return min(lo, 300), min(max(hi, lo + 15), 500)


_DIGITAL_STRAP_NET_RE = re.compile(
    r"(?:^|_)(?:BOOT\d*|ADDR\d*|A[0-3]|CFG\d*|CONF\d*|MODE\d*|SEL\d*|STRAP\d*|EN\d*|ENABLE|RST\d*|RESET|NRST|SHDN|PDN|CE\d*|CS\d*|WP|HOLD|IRQ|INT\d*|GPIO\d*|IO\d*|SWD|JTAG|TX\d*|RX\d*|SDA\d*|SCL\d*)(?:$|_)",
    re.IGNORECASE,
)
_POWER_SUBNET_HINT_RE = re.compile(
    r"(?:VDD|VCC|VBUS|VIN|VOUT|VSYS|VBAT|VEE|VSS|PWR|FILT|BIAS|AVDD|DVDD|PVDD|VCO|LNA|PA|ANA|DIG|REG|RAIL|\d+V\d*)",
    re.IGNORECASE,
)


def _is_digital_strap_net(
    net_name: str, net_u: str, doc: PcbDocument, comp_pins: dict[str, dict[str, str]],
    net_u_to_comps: dict[str, set[str]], roles: dict[str, str],
) -> bool:
    if not _DIGITAL_STRAP_NET_RE.search(net_name) or _POWER_SUBNET_HINT_RE.search(net_name):
        return False
    for cid in net_u_to_comps.get(net_u, ()):
        comp = doc.components.get(cid)
        if comp is not None and not is_component_dnp(comp) and roles.get(cid) == "capacitor":
            if any(is_ground_net_name(n) for n in comp_pins.get(cid, {}).values() if n):
                return False
    return True


def _discover_rails_and_zero_ohm_jumpers(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_u_to_comps: dict[str, set[str]], net_u_disp: dict[str, str],
    comp_pads: dict[str, list[PadPrimitive]], roles: dict[str, str], net_ref_gnd: dict[str, str],
    isolator_cids: set[str], iso_bounds: list[dict[str, Any]],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    rail_info: dict[str, dict[str, Any]] = {}
    for nu, disp in sorted(net_u_disp.items()):
        pol, v_nom = _infer_rail_polarity_and_v(disp)
        if pol is not None:
            rail_info[nu] = {"net_name": disp, "polarity": pol, "nominal_v": v_nom}

    raw_zero_ohms: list[tuple[str, ComponentPrimitive, str, str]] = []
    bridge_edges: list[tuple[str, str]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_key(kv[1].designator or kv[0])):
        if is_component_dnp(comp) or cid in isolator_cids:
            continue
        role = roles.get(cid, "other")
        non_gnd = sorted({n.strip() for n in comp_pins.get(cid, {}).values() if n and n.strip() and not is_ground_net_name(n)})
        if len(non_gnd) != 2:
            continue
        if _is_zero_ohm_part(comp, role):
            if any(_is_digital_strap_net(nn, nn.upper(), doc, comp_pins, net_u_to_comps, roles) for nn in non_gnd):
                continue
            raw_zero_ohms.append((cid, comp, non_gnd[0], non_gnd[1]))
            bridge_edges.append((non_gnd[0], non_gnd[1]))
        elif role in ("ferrite_bead", "diode", "inductor") or (role == "transistor" and any(k in _comp_blob_u(comp) for k in _REV_PROT_KW)):
            bridge_edges.append((non_gnd[0], non_gnd[1]))

    for _ in range(4):
        changed = False
        for na, nb in bridge_edges:
            ua, ub = na.upper(), nb.upper()
            for u_src, u_dst, dst_name in ((ua, ub, nb), (ub, ua, na)):
                if u_src in rail_info and not dst_name.startswith("$"):
                    if u_dst not in rail_info:
                        rail_info[u_dst] = {"net_name": dst_name, "polarity": rail_info[u_src]["polarity"], "nominal_v": rail_info[u_src]["nominal_v"]}
                        changed = True
                    elif rail_info[u_dst]["nominal_v"] is None and rail_info[u_src]["nominal_v"] is not None and rail_info[u_dst]["polarity"] == rail_info[u_src]["polarity"]:
                        rail_info[u_dst]["nominal_v"] = rail_info[u_src]["nominal_v"]
                        changed = True
        if not changed:
            break

    prim_u = "GND" if any(g.upper() == "GND" for g in net_ref_gnd.values()) else ""
    sec_gnds = {
        (b["gnd_b"].upper() if b["gnd_a"].upper() == prim_u else (b["gnd_a"].upper() if b["gnd_b"].upper() == prim_u else max(b["gnd_a"].upper(), b["gnd_b"].upper())))
        for b in iso_bounds
    }

    power_rails: list[dict[str, Any]] = []
    for nu, info in sorted(rail_info.items(), key=lambda kv: (0 if kv[1]["polarity"] == "positive" else 1, -(abs(kv[1]["nominal_v"] or 0.0)), kv[0])):
        disp, ref_gnd = info["net_name"], net_ref_gnd.get(nu, "GND")
        bulk_caps, dec_caps, sources, loads = [], [], [], []
        for cid in sorted(net_u_to_comps.get(nu, ()), key=lambda c: _natural_key(doc.components[c].designator if c in doc.components else c)):
            comp = doc.components.get(cid)
            if comp is None or is_component_dnp(comp):
                continue
            des, role = (comp.designator or cid).strip(), roles.get(cid, "other")
            if role == "capacitor" and any(is_ground_net_name(n) for n in comp_pins.get(cid, {}).values() if n):
                c_f = parse_capacitance_farad(comp)
                cap_rec = {"designator": des, "value": format_capacitance(c_f) if c_f else str(comp.attrs.get("Value") or ""), "voltage_rating_v": parse_capacitor_voltage_v(comp)}
                (bulk_caps if (c_f is not None and c_f >= 1e-6) else dec_caps).append(cap_rec)
            elif (role == "connector" and not _is_rf_connector(comp, _extract_device_name(comp))) or role in ("ldo", "dcdc") or (role == "transistor" and any(k in _comp_blob_u(comp) for k in _REV_PROT_KW)):
                sources.append(des)
            elif role == "ic":
                loads.append(des)
        v_nom = info["nominal_v"]
        tol = sorted([round(v_nom * 0.95, 2), round(v_nom * 1.05, 2)]) if v_nom is not None else None
        rail_rec = {
            "net_name": disp, "polarity": info["polarity"], "nominal_v": v_nom, "tolerance_range_v": tol,
            "ref_gnd": ref_gnd, "is_isolated_domain": ref_gnd.upper() in sec_gnds,
            "bulk_caps": bulk_caps, "decoupling_caps": dec_caps,
            "sources": sorted(set(sources), key=_natural_key), "loads": sorted(set(loads), key=_natural_key),
            "probe_points": _find_probe_points(doc, nu, comp_pins, net_u_to_comps, comp_pads, roles, limit=3),
        }
        power_rails.append(rail_rec)
        rail_info[nu] = rail_rec

    zero_ohm_jumpers: list[dict[str, Any]] = []
    for cid, comp, na, nb in raw_zero_ohms:
        if na.upper() not in rail_info and nb.upper() not in rail_info:
            continue
        sa = _upstream_rail_score(doc, na.upper(), net_u_to_comps, roles, exclude_cid=cid)
        sb = _upstream_rail_score(doc, nb.upper(), net_u_to_comps, roles, exclude_cid=cid)
        up_net, dn_net = (na, nb) if sa >= sb else (nb, na)
        dn_u = dn_net.upper()
        dn_loads = _trace_downstream_loads(doc, dn_u, up_net.upper(), comp_pins, net_u_to_comps, roles, isolator_cids, exclude_cid=cid)
        r_meta = rail_info.get(dn_u) or rail_info.get(up_net.upper()) or {}
        ref_gnd = str(r_meta.get("ref_gnd") or net_ref_gnd.get(dn_u) or "GND")
        des = (comp.designator or cid).strip()
        exp_lo, exp_hi = _estimate_delta_i_ma(dn_loads)
        probes = _find_probe_points(doc, dn_u, comp_pins, net_u_to_comps, comp_pads, roles, limit=1)
        load_str = "、".join(ld["designator"] for ld in dn_loads[:5]) or f"'{dn_net}' 侧滤波/负载器件"
        zero_ohm_jumpers.append({
            "designator": des, "value": str(comp.attrs.get("Value") or "0Ω").strip(),
            "package": _comp_package(comp) or "0603", "upstream_net": up_net, "downstream_net": dn_net,
            "nominal_v": r_meta.get("nominal_v"), "polarity": r_meta.get("polarity", "positive"), "ref_gnd": ref_gnd,
            "x_mm": round(comp.x * MIL_TO_MM, 2), "y_mm": round(comp.y * MIL_TO_MM, 2),
            "downstream_loads": dn_loads, "expected_delta_i_ma": [exp_lo, exp_hi],
            "probe_pad": probes[0]["pad_ref"] if probes else f"{des}.2",
            "rollback_action": f"若电流突升超 {exp_hi + 40} mA 或电源跌落：立即断电，拆除 {des}，复测 '{dn_net}' 对 '{ref_gnd}' 阻值，重点排查 {load_str}。",
        })
    zero_ohm_jumpers.sort(key=lambda j: (0 if j["polarity"] == "positive" else 1, -(abs(j["nominal_v"] or 0.0)), _natural_key(j["designator"])))
    return power_rails, zero_ohm_jumpers


def _build_stage_0_cold_checks(
    doc: PcbDocument, power_rails: list[dict[str, Any]], gnd_disp: dict[str, str], iso_bounds: list[dict[str, Any]],
    comp_pins: dict[str, dict[str, str]], net_u_to_comps: dict[str, set[str]], comp_pads: dict[str, list[PadPrimitive]], roles: dict[str, str],
) -> list[dict[str, Any]]:
    gnd_probe = {
        gu: (f"{gp[0]['pad_ref']} ({gp[0]['x_mm']}, {gp[0]['y_mm']} mm)" if (gp := _find_probe_points(doc, gu, comp_pins, net_u_to_comps, comp_pads, roles, limit=1)) else gname)
        for gu, gname in gnd_disp.items()
    }
    checks: list[dict[str, Any]] = []
    for r in power_rails:
        pp = r["probe_points"][0] if r["probe_points"] else None
        v_abs = abs(r["nominal_v"]) if r["nominal_v"] is not None else 5.0
        suspects = [c["designator"] for c in (r["bulk_caps"][:3] + r["decoupling_caps"][:3])] + r["sources"][:2] + r["loads"][:3]
        checks.append({
            "check_type": "rail_to_gnd", "net_a": r["net_name"], "net_b": r["ref_gnd"],
            "probe_pad_a": f"{pp['pad_ref']} ({pp['x_mm']}, {pp['y_mm']} mm)" if pp else r["net_name"],
            "probe_pad_b": gnd_probe.get(r["ref_gnd"].upper(), r["ref_gnd"]),
            "expected_diode_mode": "红笔接参考地、黑笔接正轨：0.30~0.85 V" if r["polarity"] == "positive" else "黑笔接参考地、红笔接负轨：0.30~0.85 V",
            "expected_resistance": "> 50 Ω（低电压核电正常偏低，严禁 < 5 Ω）" if v_abs < 1.8 else "> 1 kΩ（电容充电后上升，严禁 < 10 Ω）",
            "suspect_components": list(dict.fromkeys(suspects))[:8],
            "isolated_domain_note": f"属于隔离参考地 '{r['ref_gnd']}'，严禁相对主地跨区短测" if r["is_isolated_domain"] else "",
        })

    by_gnd: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in power_rails:
        by_gnd[r["ref_gnd"].upper()].append(r)
    for _gu, rlist in sorted(by_gnd.items()):
        added = 0
        for i in range(len(rlist)):
            for j in range(i + 1, len(rlist)):
                if added >= 4:
                    break
                ra, rb = rlist[i], rlist[j]
                if ra["nominal_v"] is not None and rb["nominal_v"] is not None and abs(ra["nominal_v"] - rb["nominal_v"]) < 0.2:
                    continue
                shared = sorted(
                    {doc.components[c].designator or c for c in (net_u_to_comps.get(ra["net_name"].upper(), set()) & net_u_to_comps.get(rb["net_name"].upper(), set())) if c in doc.components and not is_component_dnp(doc.components[c])},
                    key=_natural_key,
                )
                checks.append({
                    "check_type": "inter_rail", "net_a": ra["net_name"], "net_b": rb["net_name"],
                    "probe_pad_a": ra["probe_points"][0]["pad_ref"] if ra["probe_points"] else ra["net_name"],
                    "probe_pad_b": rb["probe_points"][0]["pad_ref"] if rb["probe_points"] else rb["net_name"],
                    "expected_diode_mode": "双向 > 0.5 V / OL（无直通短路）",
                    "expected_resistance": "> 10 kΩ（稳压器/双电源运放跨轨严禁 < 100 Ω）",
                    "suspect_components": shared[:6] or (ra["loads"][:2] + rb["loads"][:2]),
                    "isolated_domain_note": "",
                })
                added += 1

    for b in iso_bounds:
        checks.append({
            "check_type": "isolation_barrier", "net_a": b["gnd_a"], "net_b": b["gnd_b"],
            "probe_pad_a": gnd_probe.get(b["gnd_a"].upper(), b["gnd_a"]),
            "probe_pad_b": gnd_probe.get(b["gnd_b"].upper(), b["gnd_b"]),
            "expected_diode_mode": "双向 OL（完全电气隔离）",
            "expected_resistance": "> 10 MΩ / OL（严禁跨隔离带短接或共地夹示波器！）",
            "suspect_components": list(b["isolators"]),
            "isolated_domain_note": f"隔离器件：{', '.join(b['isolators'])} ({', '.join(b['kinds'])})",
        })
    return checks


def _build_stage_1_power_stage(
    doc: PcbDocument, power_rails: list[dict[str, Any]], zero_ohm_jumpers: list[dict[str, Any]],
    comp_pins: dict[str, dict[str, str]], net_u_to_comps: dict[str, set[str]], roles: dict[str, str],
    preflight_report: Any | None, plan_dict: dict[str, Any] | None,
) -> dict[str, Any]:
    rail_u = {r["net_name"].upper() for r in power_rails}
    rev_prot, regulators, power_leds, ferrites = [], [], [], []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_key(kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        des, role, dev = (comp.designator or cid).strip(), roles.get(cid, "other"), _extract_device_name(comp)
        nets = [n.strip() for n in comp_pins.get(cid, {}).values() if n and n.strip()]
        nets_u = {n.upper() for n in nets}
        if role in ("ldo", "dcdc"):
            regulators.append({"designator": des, "role": role.upper(), "device_name": dev, "rails": sorted({n for n in nets if n.upper() in rail_u})})
        elif role == "ferrite_bead" and (nets_u & rail_u):
            ferrites.append({"designator": des, "device_name": dev, "nets": " <-> ".join(sorted(set(nets)))})
        elif (role in ("transistor", "diode", "tvs_esd") or any(k in _comp_blob_u(comp) for k in _REV_PROT_KW)) and (nets_u & rail_u):
            rev_prot.append({"designator": des, "role": role, "device_name": dev, "rails": ", ".join(sorted({n for n in nets if not is_ground_net_name(n)}))})
        elif role == "led":
            hit_rail = next((n for n in nets if n.upper() in rail_u), "")
            series_r = ""
            if not hit_rail:
                for n in nets:
                    if is_ground_net_name(n):
                        continue
                    for oc in net_u_to_comps.get(n.upper(), ()):
                        if oc != cid and roles.get(oc) == "resistor" and oc in doc.components and not is_component_dnp(doc.components[oc]):
                            if r_hit := next((x.strip() for x in comp_pins.get(oc, {}).values() if x and x.strip().upper() in rail_u), ""):
                                hit_rail, series_r = r_hit, (doc.components[oc].designator or oc).strip()
                                break
            if hit_rail:
                power_leds.append({"designator": des, "rail": hit_rail, "series_resistor": series_r or "直连/内置"})

    base_ma = 30 * max(1, len(power_rails)) + 25 * len(regulators)
    i_limit_ma = min(150, max(50, base_ma)) if zero_ohm_jumpers else min(180, max(80, base_ma))

    blockers: list[str] = []
    if preflight_report is not None:
        raw_f = getattr(preflight_report, "findings", None) or (preflight_report.get("findings") if isinstance(preflight_report, dict) else [])
        for f in raw_f or ():
            is_d = isinstance(f, dict)
            sev = str(f.get("severity") if is_d else getattr(f, "severity", "")).upper()
            code = str(f.get("code") if is_d else getattr(f, "code", ""))
            des_l = list((f.get("designators") if is_d else getattr(f, "designators", None)) or [])
            if sev == "CRITICAL" and code:
                blockers.append(f"`{code}` ({', '.join(des_l) or '全板'})")
    elif isinstance(plan_dict, dict):
        blockers = [
            f"`{', '.join(it.get('finding_codes') or []) or it.get('item_id')}`: {it.get('title', '')}"
            for it in (plan_dict.get("items") or []) if isinstance(it, dict) and str(it.get("tier") or "").upper() == "P0_CRITICAL"
        ]

    return {
        "recommended_psu_current_limit_ma": i_limit_ma, "leave_unpopulated_jumpers": [j["designator"] for j in zero_ohm_jumpers],
        "reverse_polarity_parts": rev_prot, "regulators": regulators, "power_leds": power_leds, "ferrite_beads": ferrites,
        "expected_rails": [{"net_name": r["net_name"], "ref_gnd": r["ref_gnd"], "nominal_v": r["nominal_v"], "tolerance_range_v": r["tolerance_range_v"], "probe_pad": r["probe_points"][0]["pad_ref"] if r["probe_points"] else r["net_name"]} for r in power_rails],
        "pre_power_blockers": list(dict.fromkeys(blockers))[:8],
    }


def _build_stage_3(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], comp_pads: dict[str, list[PadPrimitive]], roles: dict[str, str],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    functional, hotspots, polarity_parts = [], [], []
    pwr_sw = {sw["cid"]: sw for sw in classify_power_switch_thermal_devices(doc, comp_pins, roles, comp_pads=comp_pads)}
    coax_domains = classify_coax_connector_domains(doc)

    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_key(kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        des, role, dev, blob = (comp.designator or cid).strip(), roles.get(cid, "other"), _extract_device_name(comp), _comp_blob_u(comp)
        x_mm, y_mm = round(comp.x * MIL_TO_MM, 2), round(comp.y * MIL_TO_MM, 2)
        layer = _LAYER_LABEL.get(int(comp.layer_id), f"L{comp.layer_id}")
        pmap = comp_pins.get(cid, {})
        pin_cnt = max(len(pmap), len(comp_pads.get(cid, ())))
        non_gnd = sorted({n.strip() for n in pmap.values() if n and n.strip() and not is_ground_net_name(n)})

        if role == "ic":
            dom, hint = (
                ("模拟/运放", f"空载测输出直流偏置与供电轨（{', '.join(non_gnd[:4])}），示波器确认无高频自激") if _OPAMP_RE.search(blob)
                else ("射频芯片/模组", f"核对 RF 偏置电流、通信及天线匹配（{', '.join(non_gnd[:4])}）") if (_is_rf_transceiver(comp, dev) or _RF_MMIC_RE.search(blob))
                else ("MCU/数字主控", "检查复位脚电平、SWD/UART 烧录识别及电源纹波 (< 50 mVpp)") if _MCU_RE.search(blob)
                else ("功能 IC", f"核查供电、使能脚与关键信号网络（{', '.join(non_gnd[:4])}）")
            )
            functional.append({"designator": des, "domain": dom, "device_name": dev, "x_mm": x_mm, "y_mm": y_mm, "check_hint": hint})
        elif role == "connector" and _is_rf_connector(comp, dev):
            cinfo = coax_domains.get(cid) or {}
            functional.append({
                "designator": des,
                "domain": str(cinfo.get("bringup_domain") or "射频 SMA/天线端口"),
                "device_name": dev,
                "x_mm": x_mm,
                "y_mm": y_mm,
                "check_hint": str(cinfo.get("bringup_hint") or "断电确认中心针与外屏蔽壳无短路，上电后 VNA/频谱仪复测 S11"),
            })
        elif role == "crystal":
            functional.append({"designator": des, "domain": "时钟/晶振", "device_name": dev, "x_mm": x_mm, "y_mm": y_mm, "check_hint": "用 10× 高阻探头在输出侧确认起振频率与幅值正常"})

        if role in ("ldo", "dcdc"):
            hotspots.append({"designator": des, "device_name": dev, "kind": role.upper(), "x_mm": x_mm, "y_mm": y_mm, "watch_criteria": "空载/带载运行 5 min，红外测温壳温 < 85°C（高压差 LDO 防热关断）"})
        elif cid in pwr_sw:
            hotspots.append({"designator": des, "device_name": dev, "kind": pwr_sw[cid]["reg_kind"], "x_mm": x_mm, "y_mm": y_mm, "watch_criteria": f"估算耗散 ~{pwr_sw[cid]['p_diss_w']:.2f} W，满载复查温升 < 40°C"})
        elif _RF_MMIC_RE.search(blob):
            hotspots.append({"designator": des, "device_name": dev, "kind": "RF_MMIC", "x_mm": x_mm, "y_mm": y_mm, "watch_criteria": "连续波偏置发热显著，确认散热焊盘吃锡饱满且壳温 < 85°C"})

        pol_hint = (
            "核对阴极 (K / 绿色圆点或切角) 与丝印缺口一致" if role == "led"
            else "核对阴极丝印横杠 (K) 方向，防反接管贴反会直接短路" if role in ("diode", "tvs_esd")
            else "有极性电容（电解/钽电容）：严核正负极条纹，反接上电有爆裂风险" if (role == "capacitor" and _POLARIZED_CAP_RE.search(blob))
            else "核对 SOT-23/TO-252/DFN 管脚 (G/D/S 或 B/C/E) 方向与封装旋转角" if role == "transistor"
            else ("核对 Pin-1 圆点/斜边标记与 PCB 丝印一脚方向完全一致" if (role in ("ic", "ldo", "dcdc") or (pin_cnt >= 4 and role not in ("connector", "switch", "resistor", "capacitor", "inductor"))) else "")
        )
        if pol_hint:
            polarity_parts.append({
                "designator": des, "role": role, "device_name": dev, "package": _comp_package(comp) or "-",
                "layer": layer, "angle_deg": round(float(comp.angle), 1), "x_mm": x_mm, "y_mm": y_mm, "polarity_check_hint": pol_hint,
            })
    return functional, hotspots, polarity_parts


def _md_table(headers: list[str], rows: list[list[str]]) -> list[str]:
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join(["---"] * len(headers)) + "|"]
    out.extend("| " + " | ".join(r) + " |" for r in rows)
    return out


def render_bringup_checklist_markdown(data: dict[str, Any]) -> str:
    """Render structured bring-up checklist dict into clean UTF-8 Markdown (`BRINGUP_CHECKLIST.md`)."""
    sm, stages = dict(data.get("summary") or {}), dict(data.get("stages") or {})
    rails, jumpers = list(data.get("power_rails") or []), list(data.get("zero_ohm_jumpers") or [])
    cold_checks, pol_parts = list(data.get("cold_checks") or []), list(data.get("polarity_parts") or [])
    iso_bounds = list(data.get("isolated_ground_boundaries") or [])
    st1, st2, st3 = dict(stages.get("stage_1_power_stage") or {}), dict(stages.get("stage_2_zero_ohm_bringup") or {}), dict(stages.get("stage_3_functional_thermal_polarity") or {})

    lines = [
        f"# 首板分段上电与硬件调试核查清单 (`{sm.get('project_name', 'PCB')}`)", "",
        f"- **板卡概况**: 贴装器件 `{sm.get('populated_component_count', 0)}` 颗 | 电源轨 `{len(rails)}` 条 | `0Ω` 分段跳线 `{len(jumpers)}` 颗 | 极性/一脚目检器件 `{len(pol_parts)}` 颗 | 电气隔离带 `{len(iso_bounds)}` 处",
        f"- **Stage 1 推荐可调电源限流**: **`{st1.get('recommended_psu_current_limit_ma', 100)} mA`**（确认无异常后再逐级上调）", "",
    ]
    if st1.get("pre_power_blockers"):
        lines.append("> **上电前阻断警示（Pre-Power Blockers）**：以下 P0/CRITICAL 问题须先确认已整改再通电：")
        lines.extend(f"> - {blk}" for blk in st1["pre_power_blockers"])
        lines.append("")

    lines.extend(["## 电源轨与实测探针点总览", ""])
    if rails:
        rail_rows = []
        for r in rails:
            v_s = f"{r['nominal_v']:+g} V" if r["nominal_v"] is not None else "待核"
            tol = f"{r['tolerance_range_v'][0]:+.2f} ~ {r['tolerance_range_v'][1]:+.2f} V" if r.get("tolerance_range_v") else "-"
            pp = r["probe_points"][0] if r.get("probe_points") else None
            p_s = f"`{pp['pad_ref']}` ({pp['x_mm']}, {pp['y_mm']})" if pp else "-"
            caps = ", ".join(f"{c['designator']}({c['value']})" for c in (r["bulk_caps"] + r["decoupling_caps"])[:4]) or "无"
            gnd = f"`{r['ref_gnd']}` (隔离域)" if r.get("is_isolated_domain") else f"`{r['ref_gnd']}`"
            rail_rows.append([f"`{r['net_name']}`", r["polarity"], v_s, tol, gnd, p_s, caps])
        lines.extend(_md_table(["电源轨", "极性", "标称电压", "合格区间 (±5%)", "参考地", "推荐探针焊盘 (mm)", "储能/退耦电容"], rail_rows))
    else:
        lines.append("- （未识别到命名电源轨，请核对原理图电源网络命名。）")
    lines.append("")

    lines.extend(["## Stage 0：断电冷测防短路（通电前必做，万用表蜂鸣/二极管/电阻档）", ""])
    if iso_bounds:
        iso_txt = "；".join(f"`{b['gnd_a']}` ⇎ `{b['gnd_b']}`（隔离器件：{', '.join(b['isolators'])}）" for b in iso_bounds)
        lines.extend([f"> **隔离地边界提醒**：检测到电气隔离带 {iso_txt}，各域电源仅相对本域参考地测量！", ""])
    if cold_checks:
        cmap = {"rail_to_gnd": "对地冷测", "inter_rail": "轨间防串", "isolation_barrier": "隔离耐压/阻值"}
        cold_rows = [
            ["[ ]", cmap.get(c["check_type"], c["check_type"]), f"`{c['net_a']}` ↔ `{c['net_b']}`", f"{c['probe_pad_a']} / {c['probe_pad_b']}", c["expected_resistance"], ", ".join(c.get("suspect_components") or []) or "-"]
            for c in cold_checks
        ]
        lines.extend(_md_table(["勾选", "测量项", "网络 A ↔ 网络 B", "推荐表笔焊盘", "阻值与二极管档预期", "短路首要排查器件"], cold_rows))
    else:
        lines.append("- （无电源轨冷测条目。）")
    lines.append("")

    lines.extend(["## Stage 1：仅焊电源与防反接级（暂空贴 `0Ω` 调试跳线，限流首通电）", ""])
    unpop = st1.get("leave_unpopulated_jumpers") or []
    lines.append(f"- [ ] **空贴隔离跳线**：`{', '.join(unpop) if unpop else '当前板卡无 0Ω 隔离跳线（可先空贴后级磁珠或小限流直接试电）'}`")
    lines.append(f"- [ ] **直流稳压源限流设定**：设定恒流限流 **`{st1.get('recommended_psu_current_limit_ma', 100)} mA`**，严禁无限流直连首通电。")
    if st1.get("reverse_polarity_parts"):
        lines.append("- [ ] **防反接/入口保护核验**：" + "、".join(f"`{p['designator']}` ({p['device_name']})" for p in st1["reverse_polarity_parts"]))
    if st1.get("regulators"):
        lines.append("- [ ] **稳压器输出核验 (±5%)**：" + "、".join(f"`{r['designator']}` ({r['role']} {r['device_name']}: {', '.join(r['rails'])})" for r in st1["regulators"]))
    if st1.get("power_leds"):
        lines.append("- [ ] **电源指示灯确认**：" + "、".join(f"`{ld['designator']}` (轨 `{ld['rail']}`, 限流 `{ld['series_resistor']}`)" for ld in st1["power_leds"]))
    lines.append("")

    lines.extend(["## Stage 2：逐个补焊 `0Ω` 调试电阻分段上电", ""])
    if steps := list(st2.get("steps") or []):
        s2_rows = [
            ["[ ]", f"Step {s['step_index']}", f"`{s['designator']}` ({s['x_mm']}, {s['y_mm']} mm)", f"`{s['upstream_net']}` → `{s['downstream_net']}`", ", ".join(f"{x['designator']}({x['device_name']})" for x in s["downstream_loads"][:4]) or "-", f"+{s['expected_delta_i_ma'][0]}~{s['expected_delta_i_ma'][1]} mA", s["rollback_action"]]
            for s in steps
        ]
        lines.extend(_md_table(["勾选", "顺序", "`0Ω` 跳线", "上游轨 → 下游轨", "下游负载器件", "预期增量电流", "异常回退动作"], s2_rows))
    else:
        lines.append(f"- {st2.get('note', '当前板卡未检测到 0Ω 电源分段跳线。')}")
    lines.append("")

    lines.extend(["## Stage 3：模拟/数字/射频功能、热成像与极性/一脚目检", ""])
    if funcs := list(st3.get("functional_checkpoints") or []):
        lines.extend(["### 3.1 关键功能域复查点", ""] + _md_table(["勾选", "位号", "功能域", "器件型号", "坐标 (mm)", "调试检查要点"], [["[ ]", f"`{fc['designator']}`", fc["domain"], fc["device_name"], f"({fc['x_mm']}, {fc['y_mm']})", fc["check_hint"]] for fc in funcs]) + [""])
    if hots := list(st3.get("thermal_hotspots") or []):
        lines.extend(["### 3.2 热成像重点监控器件", ""] + _md_table(["勾选", "位号", "类型", "器件型号", "坐标 (mm)", "温升判据"], [["[ ]", f"`{h['designator']}`", f"`{h['kind']}`", h["device_name"], f"({h['x_mm']}, {h['y_mm']})", h["watch_criteria"]] for h in hots]) + [""])
    lines.extend(["### 3.3 极性与 Pin-1 方向目检表（贴片/焊接后必查）", ""])
    if pol_parts:
        lines.extend(_md_table(["勾选", "位号", "类别", "器件型号", "封装", "层面 / 角度", "坐标 (mm)", "方向核查要点"], [["[ ]", f"`{p['designator']}`", f"`{p['role']}`", p["device_name"], p["package"], f"{p['layer']} / {p['angle_deg']}°", f"({p['x_mm']}, {p['y_mm']})", p["polarity_check_hint"]] for p in pol_parts]))
    else:
        lines.append("- （未检测到有极性或一脚方向敏感器件。）")
    return "\n".join(lines).rstrip() + "\n"


def generate_bringup_checklist(
    doc: PcbDocument, *, output_path: str | Path | None = None, plan_dict: dict[str, Any] | None = None,
    preflight_report: Any | None = None, sch_docs: list[Any] | None = None,
) -> dict[str, Any]:
    """Generate a deterministic, hardware-engineer-grade 4-stage board bring-up checklist."""
    _p2c, comp_pins, net_to_comps, comp_pads = _build_comp_maps(doc)
    net_u_to_comps: dict[str, set[str]] = defaultdict(set)
    net_u_disp: dict[str, str] = {}
    for nk, cids in net_to_comps.items():
        if nk and nk.strip():
            nu = nk.strip().upper()
            net_u_disp.setdefault(nu, nk.strip())
            net_u_to_comps[nu].update(cids)

    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}
    gnd_disp, net_ref_gnd, iso_bounds, isolator_cids = _extract_ground_domains_and_isolation(doc, comp_pins, net_u_to_comps, net_u_disp)
    power_rails, zero_ohm_jumpers = _discover_rails_and_zero_ohm_jumpers(doc, comp_pins, net_u_to_comps, net_u_disp, comp_pads, roles, net_ref_gnd, isolator_cids, iso_bounds)
    cold_checks = _build_stage_0_cold_checks(doc, power_rails, gnd_disp, iso_bounds, comp_pins, net_u_to_comps, comp_pads, roles)
    stage_1 = _build_stage_1_power_stage(doc, power_rails, zero_ohm_jumpers, comp_pins, net_u_to_comps, roles, preflight_report, plan_dict)
    stage_2_steps = [{"step_index": i, "psu_limit_ma": min(500, stage_1["recommended_psu_current_limit_ma"] + j["expected_delta_i_ma"][1] + 50), **j} for i, j in enumerate(zero_ohm_jumpers, start=1)]
    stage_2_note = (
        f"共识别 {len(stage_2_steps)} 颗 0Ω 电源分段跳线，请按顺序逐颗补焊并观察电流增量。" if stage_2_steps
        else "当前板卡未检测到贴装 0Ω 电源隔离跳线；如需分段上电，可暂空贴电源入口磁珠/电感，或在下次改版勾选 `power_rail_protection` 自动增补 0Ω 调试电阻。"
    )
    functional, hotspots, polarity_parts = _build_stage_3(doc, comp_pins, comp_pads, roles)
    src_path = getattr(doc, "source_path", None)
    project_name = str((plan_dict.get("project_name") if isinstance(plan_dict, dict) else None) or getattr(preflight_report, "project_name", None) or (src_path.stem if src_path is not None else "board"))
    result: dict[str, Any] = {
        "ok": True, "output_path": None,
        "stages": {
            "stage_0_cold_checks": {"title": "Stage 0（断电冷测防短路）", "checks": cold_checks, "isolated_ground_boundaries": iso_bounds},
            "stage_1_power_stage": {"title": "Stage 1（仅焊电源与防反接级，暂空贴 0Ω 跳线）", **stage_1},
            "stage_2_zero_ohm_bringup": {"title": "Stage 2（逐个补焊 0Ω 调试电阻分段上电）", "steps": stage_2_steps, "note": stage_2_note},
            "stage_3_functional_thermal_polarity": {"title": "Stage 3（模拟/数字/射频功能与热复查）", "functional_checkpoints": functional, "thermal_hotspots": hotspots, "polarity_parts": polarity_parts},
        },
        "power_rails": power_rails, "zero_ohm_jumpers": zero_ohm_jumpers, "polarity_parts": polarity_parts,
        "cold_checks": cold_checks, "isolated_ground_boundaries": iso_bounds,
        "summary": {
            "project_name": project_name, "populated_component_count": sum(1 for c in doc.components.values() if not is_component_dnp(c)),
            "power_rail_count": len(power_rails), "zero_ohm_jumper_count": len(zero_ohm_jumpers), "cold_check_count": len(cold_checks),
            "polarity_part_count": len(polarity_parts), "thermal_hotspot_count": len(hotspots), "isolation_boundary_count": len(iso_bounds),
            "recommended_psu_current_limit_ma": stage_1["recommended_psu_current_limit_ma"],
            "sch_pages_referenced": sum(len(getattr(sd, "pages", {}) or {}) or 1 for sd in (sch_docs or ())),
        },
    }
    result["markdown"] = render_bringup_checklist_markdown(result)
    if output_path is not None:
        out_p = Path(output_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(result["markdown"], encoding="utf-8", newline="\n")
        result["output_path"] = str(out_p)
    return result
