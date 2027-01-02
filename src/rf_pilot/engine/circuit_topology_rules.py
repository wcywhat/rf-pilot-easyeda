"""Deterministic First-Principles Circuit Topology Rules (v4.6.1).

Three zero-hallucination, netlist- & datasheet-grounded CRITICAL checks promoted
from Track-2 hardware reviews into Track-1 deterministic preflight:

1. `IC_POWER_PIN_SERIES_CAP_BLOCKED`: Detects active multi-pin IC power pins
   (`VDD`, `VDDA`, `VDD_1`, `VCC`, ...) connected to a power rail ONLY through
   series capacitor(s) with zero DC-conductive path (guaranteed dead/unpowered IC).
2. `CLAMP_OR_SHUNT_REF_REVERSED`: Detects polarity reversal on well-defined
   standard parts (`BAT54S`/`BAV99`/`BAS40-04` dual series clamp diodes where
   Pin 1 `A1` is tied to a positive rail and Pin 2 `K2` to `GND`; or precision
   shunt references `LT1009`/`LM336`/`LM4040`/`TL431`/`TLV431` where `ANODE`
   is tied to a positive rail/LDO output and `CATHODE` to `GND`).
3. `SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE`: Detects non-inverting 2nd-order
   Sallen-Key low-pass op-amp stages whose closed-loop DC gain `K = 1 + Rf/Rgn`
   meets or exceeds the KCL stability limit `K_crit = 1 + (C2/C1)*(1 + G_ext*Rb)`,
   yielding right-half-plane poles (`a1 <= 0`, guaranteed self-oscillation).
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any

from rf_pilot.eprj3.geometry import is_ground_net_name
from rf_pilot.eprj3.parser import PcbDocument
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from .neg_rail_protection import is_negative_power_rail
from .pi_emc import _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role,
    format_capacitance,
    format_resistance,
    is_component_dnp,
    parse_capacitance_farad,
    parse_resistance_ohm,
)

RULE_IC_POWER_PIN_SERIES_CAP_BLOCKED = "IC_POWER_PIN_SERIES_CAP_BLOCKED"
RULE_CLAMP_OR_SHUNT_REF_REVERSED = "CLAMP_OR_SHUNT_REF_REVERSED"
RULE_SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE = "SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE"

_POWER_INPUT_PIN_RE = re.compile(
    r"^(?:VDD(?:A|IO|CORE|USB|BAT|RF|PLL|_\d+|\d+)?|VCC(?:A|IO|CORE|\+|_\d+|\d+)?|"
    r"AVDD\d*|DVDD\d*|PVDD\d*|AVCC\d*|DVCC\d*|VPOS\d*|V\+|VS\+)$",
    re.IGNORECASE,
)
_DUAL_SERIES_CLAMP_RE = re.compile(r"(?<![A-Z0-9])(?:BAT54S|BAV99|BAS40-04|BAS4004|BAT54S-7-F)(?![A-Z0-9])", re.IGNORECASE)
_SHUNT_REF_RE = re.compile(r"(?<![A-Z0-9])(?:LT1009|LM336|LM4040|TL431|TLV431|AZ431|CJ431)(?![0-9])", re.IGNORECASE)
_DC_BIAS_RAIL_TOKEN_RE = re.compile(r"(?:^|[_\-\s+])(?:VREF|VGND|VMID|VCOM|2\.5V|2V5|1\.65V|1V65|3\.3V|3V3|5V|VCC|VDD)(?:$|[_\-\s])", re.IGNORECASE)

_PIN_POS_RE = re.compile(r"^(?:\+IN([1-4A-D])?|IN([1-4A-D])?\+|IN\+([1-4A-D])?|IN([1-4A-D])P|NONINV([1-4A-D])?)$", re.IGNORECASE)
_PIN_NEG_RE = re.compile(r"^(?:-IN([1-4A-D])?|IN([1-4A-D])?-|IN-([1-4A-D])?|IN([1-4A-D])N|INV([1-4A-D])?)$", re.IGNORECASE)
_PIN_OUT_RE = re.compile(r"^(?:V?OUT([1-4A-D])?|VO([1-4A-D])?)$", re.IGNORECASE)


@dataclass
class TopologyFinding:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str
    confidence: str
    category: str
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _comp_blob(doc: PcbDocument, cid: str) -> str:
    comp = doc.components[cid]
    parts = [_extract_device_name(comp)] + [
        str(comp.attrs.get(k) or "")
        for k in ("Value", "LCSC Part Name", "Manufacturer Part", "FootprintName", "Supplier Part")
    ]
    if isinstance(comp.attrs.get("DeviceTags"), list):
        parts.extend(str(t) for t in comp.attrs["DeviceTags"])
    return " ".join(p for p in parts if p and not p.startswith("={")).upper()


def _is_confirmed_positive_rail(net_name: str, ldo_out_nets: set[str]) -> bool:
    s = (net_name or "").strip()
    if not s or is_ground_net_name(s) or is_negative_power_rail(s):
        return False
    if s in ldo_out_nets:
        return True
    if is_positive_power_rail(s):
        return True
    v = infer_rail_nominal_voltage(s)
    return v is not None and v >= 1.0


def _collect_regulator_output_nets(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    roles: dict[str, str],
) -> set[str]:
    out_nets: set[str] = set()
    for cid, role in roles.items():
        if role not in ("ldo", "dcdc") or is_component_dnp(doc.components[cid]):
            continue
        pmeta = doc.component_pin_meta.get(cid, {})
        for pnum, pnet in comp_pins.get(cid, {}).items():
            if not pnet or is_ground_net_name(pnet) or is_negative_power_rail(pnet):
                continue
            pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
            if any(tok in pname for tok in ("VOUT", "OUT", "SW", "LX")) and "FB" not in pname:
                out_nets.add(pnet)
    return out_nets


def check_ic_power_pin_series_cap_blocked(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
) -> list[TopologyFinding]:
    """Catch IC/MCU `VDD`/`VDDA`/`VCC` pins fed ONLY through series capacitor(s) with zero DC path."""
    findings: list[TopologyFinding] = []
    ldo_out_nets = _collect_regulator_output_nets(doc, comp_pins, roles)

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})
        if len(pmap) < 4 or not pmeta:
            continue
        if roles.get(cid) in ("connector", "resistor", "capacitor", "inductor", "ferrite_bead", "diode", "testpoint_or_jumper"):
            continue

        blocked_pins: list[dict[str, str]] = []
        blocking_caps: list[str] = []
        upstream_rails: set[str] = set()

        for pnum, pnet in sorted(pmap.items()):
            if not pnet or is_ground_net_name(pnet) or _is_power_net(pnet) or pnet in ldo_out_nets:
                continue
            pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
            if not pname or not _POWER_INPUT_PIN_RE.fullmatch(pname):
                continue

            # Inspect every OTHER non-DNP component touching this pin's net
            other_cids = [oc for oc in net_to_comps.get(pnet, ()) if oc != cid and oc in doc.components and not is_component_dnp(doc.components[oc])]
            if not other_cids:
                continue
            has_dc_path = False
            series_caps_here: list[tuple[str, str]] = []
            for oc in other_cids:
                orole = roles.get(oc, "other")
                if orole != "capacitor":
                    has_dc_path = True
                    break
                onets = sorted({n for n in comp_pins.get(oc, {}).values() if n and n != pnet})
                if len(onets) == 1 and _is_confirmed_positive_rail(onets[0], ldo_out_nets):
                    series_caps_here.append((doc.components[oc].designator or oc, onets[0]))
            if not has_dc_path and series_caps_here:
                blocked_pins.append({"pin": pnum, "name": pname, "net": pnet})
                for cdes, rail in series_caps_here:
                    if cdes not in blocking_caps:
                        blocking_caps.append(cdes)
                    upstream_rails.add(rail)

        if blocked_pins:
            des = comp.designator or cid
            dev = _extract_device_name(comp)
            pin_desc = ", ".join(f"#{p['pin']}({p['name']}={p['net']})" for p in blocked_pins)
            rails_s = ", ".join(sorted(upstream_rails))
            caps_s = ", ".join(sorted(blocking_caps))
            findings.append(
                TopologyFinding(
                    code=RULE_IC_POWER_PIN_SERIES_CAP_BLOCKED,
                    severity="CRITICAL",
                    confidence="CONFIRMED",
                    category="power",
                    message=(
                        f"供电脚被电容串联隔断直流！器件 {des} ({dev}) 的电源引脚 {pin_desc} "
                        f"仅经串联电容 ({caps_s}) 接至电源轨 ({rails_s})，无任何直流供电通路，上电无法开机！"
                        f"请将电源引脚直接连至 {rails_s}，再将 {caps_s} 改为并联在 {rails_s} 与 GND 之间退耦。"
                    ),
                    designators=[des] + sorted(blocking_caps),
                    net_name=sorted(upstream_rails)[0] if upstream_rails else blocked_pins[0]["net"],
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={
                        "device": dev,
                        "blocked_pin_count": len(blocked_pins),
                        "blocked_pins": blocked_pins,
                        "series_capacitors": sorted(blocking_caps),
                        "upstream_rails": sorted(upstream_rails),
                    },
                )
            )
    return findings


def check_clamp_or_shunt_ref_reversed(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    roles: dict[str, str],
) -> list[TopologyFinding]:
    """Catch reversed `BAT54S`/`BAV99` clamp diodes and reversed `LT1009`/`TL431` shunt references."""
    findings: list[TopologyFinding] = []
    ldo_out_nets = _collect_regulator_output_nets(doc, comp_pins, roles)
    has_neg_board_rail = any(
        is_negative_power_rail(n)
        for pmap in comp_pins.values()
        for n in pmap.values()
        if n
    )

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        blob = _comp_blob(doc, cid)
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})

        # 1. Dual series Schottky clamp diode (BAT54S / BAV99 / BAS40-04): Pin 1 = A1 (GND), Pin 2 = K2 (VDD)
        if _DUAL_SERIES_CLAMP_RE.search(blob) and "1" in pmap and "2" in pmap:
            n1, n2 = pmap.get("1", ""), pmap.get("2", "")
            if _is_confirmed_positive_rail(n1, ldo_out_nets) and is_ground_net_name(n2):
                findings.append(
                    TopologyFinding(
                        code=RULE_CLAMP_OR_SHUNT_REF_REVERSED,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="power",
                        message=(
                            f"双串联钳位二极管极性反接短路！{des} ({dev}) 标准引脚为 Pin 1 = 下管阳极(A1 应接 GND)、"
                            f"Pin 2 = 上管阴极(K2 应接正电源)，当前 Pin 1 误接正电源 '{n1}' 且 Pin 2 误接地 '{n2}'，"
                            f"两颗二极管将正向导通把 '{n1}' 直接对地钳死短路（~0.6V）并过热烧毁！请对调 Pin 1 与 Pin 2。"
                        ),
                        designators=[des],
                        net_name=n1,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"part": dev, "kind": "dual_series_clamp_reversed", "pin1_net": n1, "pin2_net": n2},
                    )
                )
                continue

        # 2. Precision shunt voltage reference (LT1009 / LM336 / LM4040 / TL431): ANODE -> GND, CATHODE -> positive via R
        if _SHUNT_REF_RE.search(blob) and not has_neg_board_rail and pmeta:
            anode_nets: list[tuple[str, str]] = []
            cathode_nets: list[tuple[str, str]] = []
            for pnum, pnet in pmap.items():
                if not pnet:
                    continue
                pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
                if pname in ("ANODE", "A", "ANO"):
                    anode_nets.append((pnum, pnet))
                elif pname in ("CATHODE", "K", "CATH", "CAT"):
                    cathode_nets.append((pnum, pnet))
            pos_anodes = [(p, n) for p, n in anode_nets if _is_confirmed_positive_rail(n, ldo_out_nets)]
            gnd_cathodes = [(p, n) for p, n in cathode_nets if is_ground_net_name(n)]
            if pos_anodes and gnd_cathodes:
                a_p, a_n = pos_anodes[0]
                k_p, k_n = gnd_cathodes[0]
                findings.append(
                    TopologyFinding(
                        code=RULE_CLAMP_OR_SHUNT_REF_REVERSED,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="analog_circuit",
                        message=(
                            f"并联稳压基准芯片极性反接短路！{des} ({dev}) 的阳极 ANODE (Pin {a_p}) 误接正电源/稳压输出 '{a_n}'，"
                            f"而阴极 CATHODE (Pin {k_p}) 误接 '{k_n}'，内部 PN 结正向导通将把 '{a_n}' 死钳在 ~0.7V 并存在烧毁风险！"
                            f"正确接法应为 ANODE 接 GND、CATHODE 经限流电阻接正电源输出基准电压。"
                        ),
                        designators=[des],
                        net_name=a_n,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={
                            "part": dev,
                            "kind": "shunt_reference_reversed",
                            "anode_pin": a_p,
                            "anode_net": a_n,
                            "cathode_pin": k_p,
                            "cathode_net": k_n,
                        },
                    )
                )
    return findings


def _is_ac_gnd_net(net: str) -> bool:
    return bool(net) and (is_ground_net_name(net) or _is_power_net(net) or bool(_DC_BIAS_RAIL_TOKEN_RE.search(net)))


def check_sallen_key_positive_feedback_stability(
    doc: PcbDocument,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    roles: dict[str, str],
) -> list[TopologyFinding]:
    """Detect non-inverting 2nd-order Sallen-Key LPF op-amp stages whose gain `K >= K_crit` (RHP poles)."""
    findings: list[TopologyFinding] = []
    # Index 2-pin resistors and capacitors by unordered net pair
    res_edges: dict[str, list[tuple[str, str, float]]] = defaultdict(list)  # net -> [(cid, other_net, r_ohm)]
    cap_edges: dict[str, list[tuple[str, str, float]]] = defaultdict(list)  # net -> [(cid, other_net, c_f)]

    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        r = roles.get(cid, "")
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})
        if len(nets) != 2:
            continue
        n1, n2 = nets
        if r == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None and rv > 0.0:
                res_edges[n1].append((cid, n2, rv))
                res_edges[n2].append((cid, n1, rv))
        elif r == "capacitor":
            cv = parse_capacitance_farad(comp)
            if cv is not None and cv > 0.0:
                cap_edges[n1].append((cid, n2, cv))
                cap_edges[n2].append((cid, n1, cv))

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})
        if not pmeta or len(pmap) > 16:
            continue

        channels: dict[str, dict[str, str]] = defaultdict(dict)
        for pnum in sorted(set(pmap.keys()) | set(pmeta.keys())):
            net = pmap.get(pnum) or pmeta.get(pnum, {}).get("net", "")
            pname = str(pmeta.get(pnum, {}).get("name") or "").strip()
            if not net or not pname:
                continue
            for kind, pat in (("inp", _PIN_POS_RE), ("inm", _PIN_NEG_RE), ("out", _PIN_OUT_RE)):
                m = pat.fullmatch(pname)
                if m:
                    ch = next((g for g in m.groups() if g), "1")
                    channels[ch][kind] = net
                    break

        des = comp.designator or cid
        dev = _extract_device_name(comp)
        for ch, ch_nets in sorted(channels.items()):
            if not all(k in ch_nets for k in ("inp", "inm", "out")):
                continue
            n_inp, n_inm, n_out = ch_nets["inp"], ch_nets["inm"], ch_nets["out"]
            if len({n_inp, n_inm, n_out}) < 3:
                continue

            # 1. Non-inverting gain divider on -IN: Rf(n_out <-> n_inm) and Rgn(n_inm <-> ac_gnd)
            rf_list = [(rcid, rv) for rcid, onet, rv in res_edges.get(n_inm, ()) if onet == n_out]
            rgn_list = [(rcid, rv) for rcid, onet, rv in res_edges.get(n_inm, ()) if onet != n_out and _is_ac_gnd_net(onet)]
            if len(rf_list) != 1 or len(rgn_list) != 1:
                continue
            rf_cid, rf_ohm = rf_list[0]
            rgn_cid, rgn_ohm = rgn_list[0]
            k_gain = 1.0 + rf_ohm / rgn_ohm

            # 2. Shunt cap C2 on +IN to AC-GND
            c2_list = [(ccid, cv) for ccid, onet, cv in cap_edges.get(n_inp, ()) if _is_ac_gnd_net(onet)]
            if not c2_list:
                continue
            c2_total = sum(cv for _, cv in c2_list)

            # 3. Series resistor Rb from +IN to intermediate node Nx, AND feedback cap C1 from OUT to Nx
            for rb_cid, nx_net, rb_ohm in res_edges.get(n_inp, ()):
                if nx_net in (n_out, n_inm) or _is_ac_gnd_net(nx_net):
                    continue
                c1_list = [(ccid, cv) for ccid, onet, cv in cap_edges.get(nx_net, ()) if onet == n_out]
                if not c1_list:
                    continue
                c1_total = sum(cv for _, cv in c1_list)
                # External conductances leaving Nx to nodes other than +IN and OUT (input Ra + optional bias Rg)
                ext_r = [(rcid, rv) for rcid, onet, rv in res_edges.get(nx_net, ()) if rcid != rb_cid and onet not in (n_inp, n_out)]
                if not ext_r:
                    continue
                g_ext = sum(1.0 / rv for _, rv in ext_r)
                k_crit = 1.0 + (c2_total / c1_total) * (1.0 + g_ext * rb_ohm)
                a2 = rb_ohm * c1_total * c2_total
                a1 = g_ext * rb_ohm * c2_total + c2_total + c1_total * (1.0 - k_gain)
                if k_gain < k_crit or a1 > 0.0:
                    continue

                f0_hz = math.sqrt(g_ext / max(a2, 1e-30)) / (2.0 * math.pi)
                q_val = math.sqrt(max(a2 * g_ext, 0.0)) / a1 if abs(a1) > 1e-30 else float("-inf")
                rf_des = doc.components[rf_cid].designator or rf_cid
                rgn_des = doc.components[rgn_cid].designator or rgn_cid
                c1_des = doc.components[c1_list[0][0]].designator or c1_list[0][0]
                c2_des = doc.components[c2_list[0][0]].designator or c2_list[0][0]
                k_swapped = 1.0 + rgn_ohm / rf_ohm
                swap_hint = (
                    f"若对调 {rf_des} 与 {rgn_des}，增益降至 K={k_swapped:.2f} (< {k_crit:.2f}) 即可恢复稳定！"
                    if k_swapped < k_crit
                    else f"请重新核对反馈分压电阻 {rf_des}/{rgn_des} 使闭环增益 K < {k_crit:.2f}。"
                )
                findings.append(
                    TopologyFinding(
                        code=RULE_SALLEN_KEY_POSITIVE_FEEDBACK_UNSTABLE,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="analog_circuit",
                        message=(
                            f"Sallen-Key 有源滤波器正反馈增益超稳定极限，必自激振荡！"
                            f"{des} ({dev}, CH{ch}) 闭环增益 K = 1 + {rf_des}({format_resistance(rf_ohm)})/{rgn_des}({format_resistance(rgn_ohm)}) "
                            f"= {k_gain:.2f} >= 临界上限 K_crit = {k_crit:.2f}（f0≈{f0_hz:.0f} Hz, 阻尼 Q={q_val:.3f} < 0，右半平面极点），"
                            f"经 {c1_des}({format_capacitance(c1_total)})/{c2_des}({format_capacitance(c2_total)}) 构成正反馈振荡器！{swap_hint}"
                        ),
                        designators=[des, rf_des, rgn_des, c1_des, c2_des],
                        net_name=n_out,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={
                            "device": dev,
                            "channel": f"CH{ch}",
                            "gain_k": round(k_gain, 3),
                            "k_crit": round(k_crit, 3),
                            "f0_hz": round(f0_hz, 1),
                            "q_factor": round(q_val, 4),
                            "rf_designator": rf_des,
                            "rgn_designator": rgn_des,
                            "swapped_k": round(k_swapped, 3),
                            "swapped_stable": k_swapped < k_crit,
                        },
                    )
                )
                break
    return findings


def run_circuit_topology_rules(doc: PcbDocument) -> list[TopologyFinding]:
    """Run all 3 deterministic first-principles circuit topology rules on `doc`."""
    if not doc.components:
        return []
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    return (
        check_ic_power_pin_series_cap_blocked(doc, comp_pins, net_to_comps, roles)
        + check_clamp_or_shunt_ref_reversed(doc, comp_pins, roles)
        + check_sallen_key_positive_feedback_stability(doc, comp_pins, net_to_comps, roles)
    )
