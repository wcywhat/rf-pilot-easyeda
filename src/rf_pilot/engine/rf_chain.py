"""Automatic RF Chain Discovery across anonymous nets (e.g., $23N14149 -> Pi-match -> $23N14128).

Real-world EasyEDA Pro boards frequently leave RF traces between an RF transceiver
(AP6212, ESP32, SX1262, nRF52, ...) and an antenna connector (IPEX/U.FL/SMA) with
auto-generated anonymous net names. This module deterministically traverses COMPONENT
+ PAD_NET connectivity from RF connectors/antennas across 2-pin passive matching networks
(Pi/T/L matching, DC blocking caps, filters) to reconstruct complete RF signal chains.
"""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import asdict, dataclass, field
from typing import Any

from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument


RF_CONNECTOR_KEYWORDS = (
    "IPEX",
    "BWIPX",
    "U.FL",
    "UFL",
    "SMA",
    "MMCX",
    "MCX",
    "COAX",
    "ANTENNA",
    "RF_CON",
    "ANT_CON",
)

RF_TRANSCEIVER_KEYWORDS = (
    "AP6212",
    "AP6256",
    "AP6398",
    "ESP32",
    "ESP8266",
    "SX126",
    "SX127",
    "SX128",
    "NRF52",
    "NRF53",
    "NRF24",
    "CC25",
    "CC26",
    "CC1101",
    "RTL87",
    "RTL88",
    "CYW43",
    "AT86RF",
    "BL602",
    "SIM7",
    "EC20",
    "ATGM",
    "MAX-M",
    "NEO-M",
    "ERA-",
    "MAX275",
    "ADE-",
    "ADF4",
    "HMC",
    "BGA2",
    "SPF5",
    "PGA-",
    "GPS",
    "GNSS",
    "LORA",
    "WIFI",
)

LOW_FREQ_ANALOG_KEYWORDS = (
    "MCP49",
    "MCP47",
    "DAC",
    "AD983",
    "AD985",
    "AD991",
    "AD995",
    "SI5351",
    "CDCE",
    "DDS",
    "TL972",
    "TL07",
    "TL08",
    "LM321",
    "LM358",
    "LM324",
    "LM317",
    "NE5532",
    "OPA",
    "OP07",
    "AD8",
    "THS",
    "LMH",
    "BUF6",
    "ADS11",
    "INA2",
    "CH340",
    "AMS1117",
)

PASSIVE_DEVICE_HINTS = (
    "CC0201",
    "CC0402",
    "CC0603",
    "RC0201",
    "RC0402",
    "RC0603",
    "0201",
    "0402",
    "0603",
    "CAP",
    "IND",
    "RES",
    "FERRITE",
    "BEAD",
    "FILTER",
    "BALUN",
    "SAW",
)

GROUND_NET_EXACT = {"GND", "AGND", "DGND", "PGND", "RF_GND", "VSS", "GND_RF", ""}
POWER_PREFIXES = ("VCC", "VDD", "3V3", "3.3V", "5V", "1V8", "1.8V", "2V8", "VBAT", "VBUS", "VIN", "PWR", "+3V", "+5V")
RF_NET_KEYWORDS = ("RF_", "RF_ANT", "ANT", "WIFI_RF", "BT_RF", "LORA_RF", "50R", "50OHM", "RFOUT", "RFIN")


@dataclass
class RfChainComponent:
    comp_id: str
    designator: str
    device_name: str
    role: str  # "connector" | "transceiver" | "series_passive" | "shunt_passive"
    x: float
    y: float
    value: str = ""
    connected_nets: list[str] = field(default_factory=list)


@dataclass
class RfChainNetInfo:
    net_name: str
    line_count: int
    arc_count: int
    total_length_mil: float
    avg_width_mil: float
    layers: list[int] = field(default_factory=list)


@dataclass
class RfChain:
    chain_id: str
    anchor_component: RfChainComponent
    chain_category: str = "rf_high_freq"  # "rf_high_freq" | "low_freq_analog"
    endpoint_components: list[RfChainComponent] = field(default_factory=list)
    nets: list[RfChainNetInfo] = field(default_factory=list)
    series_components: list[RfChainComponent] = field(default_factory=list)
    shunt_components: list[RfChainComponent] = field(default_factory=list)
    summary: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _extract_device_name(comp: ComponentPrimitive) -> str:
    for key in ("DeviceName", "DeviceTitle", "Manufacturer Part", "LCSC Part Name", "Name"):
        raw = comp.attrs.get(key)
        if isinstance(raw, str) and raw.strip() and not raw.strip().startswith("={"):
            s = raw.strip()
            if s.startswith("{"):
                try:
                    obj = json.loads(s)
                    if isinstance(obj, dict) and obj.get("name"):
                        return str(obj["name"])
                except json.JSONDecodeError:
                    pass
            return s
    return str(comp.designator or comp.id)


def _is_ground_or_power(net_name: str) -> bool:
    u = net_name.strip().upper()
    if u in GROUND_NET_EXACT:
        return True
    if u.startswith(POWER_PREFIXES) or u.endswith("_GND") or u.startswith("GND_"):
        return True
    return False


def _is_rf_connector(comp: ComponentPrimitive, dev_name: str) -> bool:
    u_dev = dev_name.upper()
    u_fp = str(comp.attrs.get("FootprintName") or "").upper()
    u_des = comp.designator.upper()
    if u_des.startswith(("ANT", "J_ANT", "J_RF", "RF", "SMA")):
        return True
    return any(kw in u_dev or kw in u_fp for kw in RF_CONNECTOR_KEYWORDS)


def _is_rf_transceiver(comp: ComponentPrimitive, dev_name: str) -> bool:
    u_dev = dev_name.upper()
    u_des = comp.designator.upper()
    if any(kw in u_dev for kw in RF_TRANSCEIVER_KEYWORDS):
        return True
    if any(kw in u_des for kw in ("RF", "WIFI", "LORA", "BLE", "GNSS")):
        return True
    return False


def _is_two_pin_passive(comp: ComponentPrimitive, dev_name: str, pin_nets: dict[str, str]) -> bool:
    distinct_pins = len(pin_nets)
    distinct_sig_nets = {n for n in pin_nets.values() if not _is_ground_or_power(n)}
    if distinct_pins == 0 or distinct_pins > 4:
        return False
    if len(distinct_sig_nets) > 2:
        return False
    u_des = comp.designator.upper()
    u_dev = dev_name.upper()
    if u_des.startswith(("C", "L", "R", "FB", "FL")) and distinct_pins <= 3:
        return True
    if any(h in u_dev for h in PASSIVE_DEVICE_HINTS) and distinct_pins <= 3:
        return True
    # Pure 2-pin component without designator (e.g., stripped PCB export)
    return distinct_pins == 2


def _summarize_net(doc: PcbDocument, net_name: str) -> RfChainNetInfo:
    lines = doc.net_lines(net_name)
    arcs = doc.net_arcs(net_name)
    total_len = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in lines) + sum(
        a.length_mil for a in arcs
    )
    widths = [l.width for l in lines] + [a.width for a in arcs]
    avg_w = (sum(widths) / len(widths)) if widths else 0.0
    layers = sorted({l.layer_id for l in lines} | {a.layer_id for a in arcs})
    return RfChainNetInfo(
        net_name=net_name,
        line_count=len(lines),
        arc_count=len(arcs),
        total_length_mil=round(total_len, 2),
        avg_width_mil=round(avg_w, 2),
        layers=layers,
    )


def _build_comp_net_maps(doc: PcbDocument) -> tuple[dict[str, dict[str, str]], dict[str, set[str]]]:
    """Return (comp_id -> {pin: net}, net -> set(comp_id))."""
    comp_pins: dict[str, dict[str, str]] = {
        cid: dict(pmap) for cid, pmap in doc.component_pin_nets.items()
    }
    # Fallback for synthetic .epcb2 files that only have top-level PAD records near COMPONENTs
    if not comp_pins and doc.components and doc.pads:
        for pad in doc.pads.values():
            if not pad.net_name:
                continue
            best_cid = None
            best_d = 90.0
            for cid, comp in doc.components.items():
                d = math.hypot(pad.center_x - comp.x, pad.center_y - comp.y)
                if d < best_d:
                    best_d = d
                    best_cid = cid
            if best_cid is not None:
                comp_pins.setdefault(best_cid, {})[pad.num or pad.id] = pad.net_name

    net_to_comps: dict[str, set[str]] = {}
    for cid, pmap in comp_pins.items():
        for net in pmap.values():
            if net:
                net_to_comps.setdefault(net, set()).add(cid)
    return comp_pins, net_to_comps


def discover_rf_chains(doc: PcbDocument, max_hops: int = 6) -> dict[str, Any]:
    """Automatically discover RF signal chains (including anonymous nets) in a PcbDocument."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    dev_names = {cid: _extract_device_name(c) for cid, c in doc.components.items()}

    connector_ids = [
        cid for cid, c in doc.components.items() if _is_rf_connector(c, dev_names[cid])
    ]
    transceiver_ids = {
        cid for cid, c in doc.components.items() if _is_rf_transceiver(c, dev_names[cid])
    }

    chains: list[RfChain] = []
    visited_global_nets: set[str] = set()

    def _make_comp_info(cid: str, role: str) -> RfChainComponent:
        c = doc.components[cid]
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})
        return RfChainComponent(
            comp_id=cid,
            designator=c.designator or cid,
            device_name=dev_names[cid],
            role=role,
            x=round(c.x, 2),
            y=round(c.y, 2),
            value=str(c.attrs.get("Value") or ""),
            connected_nets=nets,
        )

    for idx, anchor_id in enumerate(connector_ids, start=1):
        anchor_sig_nets = sorted(
            {n for n in comp_pins.get(anchor_id, {}).values() if not _is_ground_or_power(n)}
        )
        if not anchor_sig_nets:
            continue

        queue: deque[tuple[str, int]] = deque((n, 0) for n in anchor_sig_nets)
        chain_nets_order: list[str] = []
        seen_nets: set[str] = set()
        series_comps: dict[str, RfChainComponent] = {}
        shunt_comps: dict[str, RfChainComponent] = {}
        endpoint_comps: dict[str, RfChainComponent] = {}

        while queue:
            net, depth = queue.popleft()
            if net in seen_nets or depth > max_hops:
                continue
            seen_nets.add(net)
            visited_global_nets.add(net)
            chain_nets_order.append(net)

            for cid in sorted(net_to_comps.get(net, set())):
                if cid == anchor_id or cid not in doc.components:
                    continue
                pmap = comp_pins.get(cid, {})
                all_nets = set(pmap.values())
                sig_nets = {n for n in all_nets if not _is_ground_or_power(n)}
                has_gnd = any(n.strip().upper() in GROUND_NET_EXACT and n.strip() != "" for n in all_nets)

                if cid in transceiver_ids:
                    endpoint_comps[cid] = _make_comp_info(cid, "transceiver")
                    continue

                if _is_two_pin_passive(doc.components[cid], dev_names[cid], pmap):
                    other_sig = sorted(sig_nets - {net})
                    if other_sig:
                        series_comps[cid] = _make_comp_info(cid, "series_passive")
                        for nxt_net in other_sig:
                            if nxt_net not in seen_nets:
                                queue.append((nxt_net, depth + 1))
                    elif has_gnd:
                        shunt_comps[cid] = _make_comp_info(cid, "shunt_passive")
                else:
                    # Multi-pin IC reached at the far end of the RF chain
                    if len(pmap) >= 4:
                        endpoint_comps[cid] = _make_comp_info(cid, "transceiver")

        net_infos = [_summarize_net(doc, n) for n in chain_nets_order]
        anchor_info = _make_comp_info(anchor_id, "connector")
        ep_names = [ep.device_name for ep in endpoint_comps.values()] or ["(unknown IC)"]
        ep_upper = " ".join(ep_names).upper()
        has_rf_ep = any(kw in ep_upper for kw in RF_TRANSCEIVER_KEYWORDS)
        has_lf_ep = any(kw in ep_upper for kw in LOW_FREQ_ANALOG_KEYWORDS)

        # Check schematic SYMBOL pin names on endpoint ICs: e.g. MAX2750 pin #2 'TUNE' connected to SMA is a DC tuning voltage input, NOT a 50Ω RF carrier port!
        dc_tune_pin_only = False
        chain_net_set = set(chain_nets_order)
        ep_pin_names: list[str] = []
        for ep_cid in endpoint_comps:
            pmeta = doc.component_pin_meta.get(ep_cid, {})
            for pinfo in pmeta.values():
                if pinfo.get("net") in chain_net_set and pinfo.get("name"):
                    ep_pin_names.append(str(pinfo["name"]).strip().upper())
        if ep_pin_names and all(
            pn in {"TUNE", "VTUNE", "VCTRL", "VCONT", "BYP", "SHDN", "EN", "CE", "LE", "CLK", "DATA", "SCLK", "SDATA", "MUXOUT", "LD", "VREF"}
            for pn in ep_pin_names
        ):
            dc_tune_pin_only = True

        if dc_tune_pin_only:
            category = "low_freq_analog"
            cat_tag = f"[直流调谐/控制端口 ({','.join(ep_pin_names)})：非 50Ω 射频载波链路] "
        elif (has_lf_ep and not has_rf_ep) or len(series_comps) >= 6:
            category = "low_freq_analog"
            cat_tag = "[低频模拟/混合链路：无需强套 GHz 50Ω 规则] "
        else:
            category = "rf_high_freq"
            cat_tag = "[高频射频链路] "
        summary = (
            f"{cat_tag}{anchor_info.device_name}({anchor_info.designator}) <-> "
            f"{' -> '.join(chain_nets_order)} <-> {', '.join(ep_names)} "
            f"(串联匹配 {len(series_comps)} 颗, 并联匹配 {len(shunt_comps)} 颗)"
        )
        chains.append(
            RfChain(
                chain_id=f"rf_chain_{idx}",
                anchor_component=anchor_info,
                chain_category=category,
                endpoint_components=list(endpoint_comps.values()),
                nets=net_infos,
                series_components=list(series_comps.values()),
                shunt_components=list(shunt_comps.values()),
                summary=summary,
            )
        )

    # Fallback: surface named RF nets that were not already discovered via connector traversal
    all_routed_nets = {l.net_name for l in doc.lines.values() if l.net_name} | {
        a.net_name for a in doc.arcs.values() if a.net_name
    }
    named_rf_nets = [
        _summarize_net(doc, n)
        for n in sorted(all_routed_nets)
        if n not in visited_global_nets and any(kw in n.upper() for kw in RF_NET_KEYWORDS)
    ]

    return {
        "project_name": doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem,
        "discovered_chain_count": len(chains),
        "chains": [c.to_dict() for c in chains],
        "additional_named_rf_nets": [asdict(n) for n in named_rf_nets],
        "detected_connectors": [
            {"comp_id": cid, "designator": doc.components[cid].designator, "device_name": dev_names[cid]}
            for cid in connector_ids
        ],
        "detected_transceivers": [
            {"comp_id": cid, "designator": doc.components[cid].designator, "device_name": dev_names[cid]}
            for cid in sorted(transceiver_ids)
        ],
    }
