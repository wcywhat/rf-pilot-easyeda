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

from rf_pilot.eprj3.parser import (
    ArcPrimitive,
    ComponentPrimitive,
    LinePrimitive,
    PcbDocument,
)
from .power_isolation_audit import is_diode_not_rf_sma


RF_CONNECTOR_KEYWORDS = (
    "IPEX",
    "BWIPX",
    "U.FL",
    "UFL",
    "SMA",
    "SMB-K",
    "SMB_K",
    "SMB-J",
    "SMB_J",
    "SMC-K",
    "SMC_K",
    "SMC-J",
    "SMC_J",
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
    "MAX268",
    "ADL55",
    "AD835",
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
    "HGV60",
    "TLV90",
    "TLV23",
    "MCP60",
    "SGM8",
    "GS85",
    "STM32",
    "GD32",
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
    role: str  # "connector" | "transceiver" | "series_passive" | "shunt_passive" | "bias_feed_passive"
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
    bias_feed_components: list[RfChainComponent] = field(default_factory=list)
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


def _is_rf_connector(comp: ComponentPrimitive, dev_name: str, *, pin_nets: dict[str, str] | None = None) -> bool:
    u_dev = dev_name.upper()
    u_fp = str(comp.attrs.get("FootprintName") or "").upper()
    u_des = comp.designator.upper()
    matched = u_des.startswith(("ANT", "J_ANT", "J_RF", "RF", "SMA")) or any(
        kw in u_dev or kw in u_fp for kw in RF_CONNECTOR_KEYWORDS
    )
    if not matched:
        return False
    return not is_diode_not_rf_sma(comp, pad_count=len(pin_nets) if pin_nets else None, pin_nets=pin_nets)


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


def _parse_poly_subpath_segments(
    tokens: list[Any],
    *,
    rec_id: str,
    ticket: int,
    net_name: str,
    layer_id: int,
    width: float,
    locked: bool,
    raw: dict[str, Any],
    seg_offset: int,
) -> tuple[list[LinePrimitive], list[ArcPrimitive], int]:
    """Extract straight LINE and ARC centerline primitives from a single EasyEDA V3 POLY path stream."""
    lines_out: list[LinePrimitive] = []
    arcs_out: list[ArcPrimitive] = []
    if not tokens:
        return lines_out, arcs_out, seg_offset
    head = tokens[0]
    if head in ("R", "CIRCLE"):
        return lines_out, arcs_out, seg_offset

    eff_w = width if width > 0.0 else 6.0
    cur_pt: tuple[float, float] | None = None
    i = 0
    n = len(tokens)
    seg_idx = seg_offset
    while i < n:
        tok = tokens[i]
        if isinstance(tok, str):
            mode = tok.upper()
            i += 1
            if mode in ("ARC", "CARC") and i + 2 < n and cur_pt is not None:
                try:
                    angle = float(tokens[i])
                    ex, ey = float(tokens[i + 1]), float(tokens[i + 2])
                except (TypeError, ValueError):
                    i += 3
                    continue
                if math.hypot(ex - cur_pt[0], ey - cur_pt[1]) > 1e-4:
                    arcs_out.append(
                        ArcPrimitive(
                            id=f"poly:{rec_id}:{seg_idx}",
                            ticket=ticket,
                            net_name=net_name,
                            layer_id=layer_id,
                            start_x=cur_pt[0],
                            start_y=cur_pt[1],
                            end_x=ex,
                            end_y=ey,
                            angle=angle,
                            width=eff_w,
                            locked=locked,
                            raw=raw,
                        )
                    )
                    seg_idx += 1
                cur_pt = (ex, ey)
                i += 3
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            try:
                nx, ny = float(tok), float(tokens[i + 1])
            except (TypeError, ValueError):
                i += 2
                continue
            if cur_pt is not None and math.hypot(nx - cur_pt[0], ny - cur_pt[1]) > 1e-4:
                lines_out.append(
                    LinePrimitive(
                        id=f"poly:{rec_id}:{seg_idx}",
                        ticket=ticket,
                        net_name=net_name,
                        layer_id=layer_id,
                        start_x=cur_pt[0],
                        start_y=cur_pt[1],
                        end_x=nx,
                        end_y=ny,
                        width=eff_w,
                        locked=locked,
                        raw=raw,
                    )
                )
                seg_idx += 1
            cur_pt = (nx, ny)
            i += 2
        else:
            i += 1
    return lines_out, arcs_out, seg_idx


def extract_copper_poly_segments(
    doc: PcbDocument,
    net_name: str,
) -> tuple[list[LinePrimitive], list[ArcPrimitive], list[dict[str, Any]]]:
    """Extract stroked centerline LINE/ARC segments and metadata from copper-layer POLY primitives on `net_name`."""
    copper_layers = set(doc.copper_layer_ids() or [1, 2])
    poly_lines: list[LinePrimitive] = []
    poly_arcs: list[ArcPrimitive] = []
    poly_meta: list[dict[str, Any]] = []

    net_pads = [p for p in doc.pads.values() if p.net_name == net_name]

    for (rt, rec_id), rec in sorted(doc.compacted_records.items(), key=lambda kv: kv[0][1]):
        if rt != "POLY" or not isinstance(rec.data, dict):
            continue
        pnet = str(rec.data.get("netName") or "").strip()
        if pnet != net_name:
            continue
        plid = int(rec.data.get("layerId", 0) or 0)
        ptype = str(rec.data.get("polyType") or "").upper()
        if plid not in copper_layers or ptype == "BOARD_OUTLINE":
            continue
        raw_path = list(rec.data.get("path") or [])
        if not raw_path:
            continue
        width = float(rec.data.get("width", 0.0) or 0.0)
        locked = bool(rec.data.get("locked", False))
        subpaths = raw_path if isinstance(raw_path[0], list) else [raw_path]

        rec_lines: list[LinePrimitive] = []
        rec_arcs: list[ArcPrimitive] = []
        seg_idx = 0
        for sp in subpaths:
            if not isinstance(sp, list):
                continue
            ls, arcs, seg_idx = _parse_poly_subpath_segments(
                sp,
                rec_id=rec_id,
                ticket=rec.ticket,
                net_name=pnet,
                layer_id=plid,
                width=width,
                locked=locked,
                raw=rec.data,
                seg_offset=seg_idx,
            )
            rec_lines.extend(ls)
            rec_arcs.extend(arcs)

        if not rec_lines and not rec_arcs:
            continue

        poly_lines.extend(rec_lines)
        poly_arcs.extend(rec_arcs)
        tot_len = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in rec_lines) + sum(
            a.length_mil for a in rec_arcs
        )
        all_prims: list[LinePrimitive | ArcPrimitive] = list(rec_lines) + list(rec_arcs)
        endpoints: list[tuple[float, float]] = [
            (all_prims[0].start_x, all_prims[0].start_y),
            (all_prims[-1].end_x, all_prims[-1].end_y),
        ]
        eff_w = width if width > 0.0 else 6.0
        off_center_pads: list[dict[str, Any]] = []
        for pad in net_pads:
            dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
            pad_r = max(float(dp.get("width", 0.0) or 0.0), float(dp.get("height", 0.0) or 0.0)) / 2.0
            nearest_ep = min(endpoints, key=lambda ep: math.hypot(ep[0] - pad.center_x, ep[1] - pad.center_y))
            ep_dist = math.hypot(nearest_ep[0] - pad.center_x, nearest_ep[1] - pad.center_y)
            # Check pads near the POLY endpoint whose center is missed by > 10 mil
            if 10.0 < ep_dist <= pad_r + eff_w / 2.0 + 30.0:
                off_center_pads.append(
                    {
                        "pad_id": pad.id,
                        "pad_num": pad.num,
                        "pad_center_mil": [round(pad.center_x, 2), round(pad.center_y, 2)],
                        "poly_endpoint_mil": [round(nearest_ep[0], 2), round(nearest_ep[1], 2)],
                        "center_offset_mil": round(ep_dist, 2),
                    }
                )
        poly_meta.append(
            {
                "poly_id": rec_id,
                "layer_id": plid,
                "width_mil": round(eff_w, 2),
                "segment_count": len(all_prims),
                "total_length_mil": round(tot_len, 2),
                "start_mil": [round(endpoints[0][0], 2), round(endpoints[0][1], 2)],
                "end_mil": [round(endpoints[1][0], 2), round(endpoints[1][1], 2)],
                "off_center_pad_landings": off_center_pads,
            }
        )
    return poly_lines, poly_arcs, poly_meta


def _summarize_net(doc: PcbDocument, net_name: str) -> RfChainNetInfo:
    lines = list(doc.net_lines(net_name))
    arcs = list(doc.net_arcs(net_name))
    poly_lines, poly_arcs, _ = extract_copper_poly_segments(doc, net_name)
    lines.extend(poly_lines)
    arcs.extend(poly_arcs)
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


_DC_BIAS_PIN_NAMES = frozenset(
    {
        "VCC",
        "VCC1",
        "VCC2",
        "VCC+",
        "V+",
        "VPOS",
        "VDD",
        "VDD1",
        "VDD2",
        "AVDD",
        "DVDD",
        "PVDD",
        "PA_VDD",
        "RF_VDD",
        "VBIAS",
        "BIAS",
        "PWR",
        "VIN",
        "VBAT",
        "VBUS",
        "5V",
        "3V3",
        "3.3V",
        "SHDN",
        "EN",
        "ENABLE",
        "CE",
        "CS",
        "RST",
        "NRST",
        "BYP",
        "TUNE",
        "VTUNE",
        "VCTRL",
    }
)


def is_bias_feed_passive_branch(
    doc: PcbDocument,
    cid: str,
    rf_side_net: str,
    far_side_net: str,
    *,
    comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]],
    connector_ids: set[str],
    transceiver_ids: set[str],
    roles: dict[str, str],
    seen_rf_nets: set[str] | None = None,
    max_depth: int = 5,
) -> tuple[bool, set[str]]:
    """Return `(True, dc_branch_nets)` if 2-pin passive `cid` feeds a DC bias-tee branch rather than RF signal path.

    Universal physical criteria (zero board-specific hardcoding):
    - `cid` must be a 2-pin choke inductor (`L >= 15 nH`), bias resistor (`R >= 15 Ω`), or ferrite bead.
    - Walking the far-side branch (`far_side_net`) reaches a power rail, regulator (`LDO`/`DC-DC`),
      non-RF DC header/connector, or `>= 10 nF` bypass/decoupling capacitor to `GND`.
    - Walking the far-side branch across any 2-pin passives does NOT reach any RF connector or RF IC signal pin.
    """
    from .pi_emc import _is_gnd_net, _is_power_net
    from .rlc_audit import (
        is_component_dnp,
        parse_capacitance_farad,
        parse_inductance_henry,
        parse_resistance_ohm,
    )

    comp = doc.components.get(cid)
    if comp is None or is_component_dnp(comp):
        return False, set()

    role = roles.get(cid, "")
    is_choke_or_bias = False
    if role == "ferrite_bead":
        is_choke_or_bias = True
    elif role == "inductor":
        lv = parse_inductance_henry(comp)
        if lv is not None and lv >= 15e-9:
            is_choke_or_bias = True
    elif role == "resistor":
        rv = parse_resistance_ohm(comp)
        if rv is not None and rv >= 15.0:
            is_choke_or_bias = True
    if not is_choke_or_bias:
        return False, set()

    if not far_side_net or _is_gnd_net(far_side_net):
        return False, set()
    if _is_power_net(far_side_net):
        return True, {far_side_net}
    far_u = far_side_net.upper()
    if any(kw in far_u for kw in RF_NET_KEYWORDS):
        return False, set()

    rf_side_u = rf_side_net.upper()
    seen_rf_u = {n.upper() for n in (seen_rf_nets or set())} | {rf_side_u}

    def _is_rf_ic_signal_contact(ic_cid: str, target_net_u: str) -> bool:
        pmeta = doc.component_pin_meta.get(ic_cid, {})
        pmap = comp_pins.get(ic_cid, {})
        matched_pins = [pnum for pnum, nv in pmap.items() if nv and nv.upper() == target_net_u]
        if not matched_pins:
            return False
        if not pmeta:
            return True
        all_power_bias = True
        for pnum in matched_pins:
            info = pmeta.get(pnum, {})
            pname = str(info.get("name") or "").strip().upper()
            pname_norm = pname.rstrip("#*~/").strip()
            ptype = str(info.get("type") or "").strip().upper()
            if ptype == "POWER" or pname in _DC_BIAS_PIN_NAMES or pname_norm in _DC_BIAS_PIN_NAMES:
                continue
            all_power_bias = False
            break
        return not all_power_bias

    # Pass A: DC-conductive traversal from far_side_net
    dc_visited: set[str] = {far_side_net}
    dc_visited_u: set[str] = {far_side_net.upper()}
    dc_queue: deque[tuple[str, int]] = deque([(far_side_net, 0)])
    has_dc_termination = False

    while dc_queue:
        cur_net, depth = dc_queue.popleft()
        cur_u = cur_net.upper()
        if _is_power_net(cur_net):
            has_dc_termination = True
            continue

        for oc in sorted(net_to_comps.get(cur_net, set())):
            if oc == cid or oc not in doc.components:
                continue
            ocomp = doc.components[oc]
            if is_component_dnp(ocomp):
                continue
            orole = roles.get(oc, "")
            opmap = comp_pins.get(oc, {})

            if oc in connector_ids:
                return False, set()
            if oc in transceiver_ids or orole == "ic":
                if _is_rf_ic_signal_contact(oc, cur_u):
                    return False, set()
                has_dc_termination = True
                continue
            if orole in ("ldo", "dcdc"):
                has_dc_termination = True
                continue
            if orole == "connector" and oc not in connector_ids:
                has_dc_termination = True
                continue
            if orole == "capacitor":
                onets = sorted({n for n in opmap.values() if n})
                if len(onets) == 2 and any(_is_gnd_net(n) for n in onets):
                    cv = parse_capacitance_farad(ocomp)
                    if cv is not None and cv >= 10e-9:
                        has_dc_termination = True
                continue
            if orole in ("resistor", "inductor", "ferrite_bead", "diode", "switch") and depth < max_depth:
                for nxt in sorted({n for n in opmap.values() if n}):
                    nxt_u = nxt.upper()
                    if _is_gnd_net(nxt) or nxt_u == cur_u or nxt_u in seen_rf_u:
                        continue
                    if _is_power_net(nxt):
                        has_dc_termination = True
                        dc_visited.add(nxt)
                        dc_visited_u.add(nxt_u)
                    elif nxt_u not in dc_visited_u:
                        dc_visited.add(nxt)
                        dc_visited_u.add(nxt_u)
                        dc_queue.append((nxt, depth + 1))

    if not has_dc_termination:
        return False, set()

    # Pass B: verify no RF connector or RF transceiver signal pin is reachable from far_side_net via any 2-pin passive
    rf_chk_visited_u: set[str] = {far_side_net.upper()}
    rf_chk_queue: deque[tuple[str, int]] = deque([(far_side_net, 0)])
    while rf_chk_queue:
        cur_net, depth = rf_chk_queue.popleft()
        cur_u = cur_net.upper()
        if _is_power_net(cur_net) or _is_gnd_net(cur_net):
            continue
        for oc in sorted(net_to_comps.get(cur_net, set())):
            if oc == cid or oc not in doc.components:
                continue
            ocomp = doc.components[oc]
            if is_component_dnp(ocomp):
                continue
            if oc in connector_ids:
                return False, set()
            orole = roles.get(oc, "")
            if (oc in transceiver_ids or orole == "ic") and _is_rf_ic_signal_contact(oc, cur_u):
                return False, set()
            if orole in ("resistor", "capacitor", "inductor", "ferrite_bead") and depth < max_depth:
                opmap = comp_pins.get(oc, {})
                for nxt in sorted({n for n in opmap.values() if n}):
                    nxt_u = nxt.upper()
                    if _is_gnd_net(nxt) or _is_power_net(nxt) or nxt_u == cur_u or nxt_u in seen_rf_u:
                        continue
                    if nxt_u not in rf_chk_visited_u:
                        rf_chk_visited_u.add(nxt_u)
                        rf_chk_queue.append((nxt, depth + 1))

    return True, dc_visited


def _build_comp_net_maps(doc: PcbDocument) -> tuple[dict[str, dict[str, str]], dict[str, set[str]]]:
    """Return (comp_id -> {pin: net}, net -> set(comp_id))."""
    comp_pins: dict[str, dict[str, str]] = {
        cid: dict(pmap) for cid, pmap in doc.component_pin_nets.items() if cid in doc.components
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
    from .pi_emc import _is_power_net
    from .rlc_audit import classify_component_role

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    dev_names = {cid: _extract_device_name(c) for cid, c in doc.components.items()}
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    connector_ids = [
        cid for cid, c in doc.components.items() if _is_rf_connector(c, dev_names[cid], pin_nets=comp_pins.get(cid))
    ]
    connector_id_set = set(connector_ids)
    transceiver_ids = {
        cid for cid, c in doc.components.items() if _is_rf_transceiver(c, dev_names[cid])
    }

    _PURE_PWR_PIN_NAMES = frozenset({
        "VCC", "VCC1", "VCC2", "VCC+", "V+", "VPOS", "VDD", "VDD1", "VDD2",
        "AVCC", "AVDD", "DVDD", "VDDA", "PVDD", "VBAT", "VBUS", "VIN",
    })

    def _is_power_net_by_pins(net_name: str) -> bool:
        if _is_power_net(net_name):
            return True
        nu = (net_name or "").strip().upper()
        if not nu:
            return False
        has_pwr_pin = False
        for oc in net_to_comps.get(net_name, ()):
            if oc in connector_id_set or oc not in doc.components:
                continue
            pmeta = doc.component_pin_meta.get(oc, {})
            for pnum, pnet in comp_pins.get(oc, {}).items():
                if (pnet or "").strip().upper() != nu:
                    continue
                info = pmeta.get(pnum, {})
                pn = str(info.get("name") or "").strip().upper().rstrip("#*~/")
                pt = str(info.get("type") or "").strip().upper()
                if pt == "POWER" or pn in _PURE_PWR_PIN_NAMES:
                    has_pwr_pin = True
                elif pn and any(k in pn for k in ("RFIN", "RFOUT", "RF_IN", "RF_OUT", "ANT", "LO")):
                    return False
        return has_pwr_pin

    def _has_opamp_pin_signature(ic_cid: str) -> bool:
        pnames = {
            str(info.get("name") or "").strip().upper()
            for info in doc.component_pin_meta.get(ic_cid, {}).values()
            if info.get("name")
        }
        if not pnames:
            return False
        has_inp = any(p in {"+IN", "IN+", "IN1+", "+IN1", "INP", "NONINV"} for p in pnames)
        has_inm = any(p in {"-IN", "IN-", "IN1-", "-IN1", "INN", "INV"} for p in pnames)
        has_out = any(p in {"OUT", "VOUT", "OUT1", "VOUT1"} for p in pnames)
        return has_inp and has_inm and has_out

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
        bias_feed_comps: dict[str, RfChainComponent] = {}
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
                other_pwr = sorted(n for n in all_nets if n and n != net and _is_power_net(n))

                if cid in transceiver_ids:
                    endpoint_comps[cid] = _make_comp_info(cid, "transceiver")
                    continue

                if _is_two_pin_passive(doc.components[cid], dev_names[cid], pmap):
                    other_sig = sorted(sig_nets - {net})
                    if other_sig:
                        # UPG-003: isolate RF bias-tee / DC-feed branches (L >= 15 nH, R >= 15 Ω, FB)
                        if len(other_sig) == 1:
                            is_bias, _ = is_bias_feed_passive_branch(
                                doc,
                                cid,
                                net,
                                other_sig[0],
                                comp_pins=comp_pins,
                                net_to_comps=net_to_comps,
                                connector_ids=connector_id_set,
                                transceiver_ids=transceiver_ids,
                                roles=roles,
                                seen_rf_nets=seen_nets,
                            )
                            if is_bias or _is_power_net_by_pins(other_sig[0]):
                                bias_feed_comps[cid] = _make_comp_info(cid, "bias_feed_passive")
                                continue
                        series_comps[cid] = _make_comp_info(cid, "series_passive")
                        for nxt_net in other_sig:
                            if nxt_net not in seen_nets:
                                queue.append((nxt_net, depth + 1))
                    elif other_pwr:
                        is_bias, _ = is_bias_feed_passive_branch(
                            doc,
                            cid,
                            net,
                            other_pwr[0],
                            comp_pins=comp_pins,
                            net_to_comps=net_to_comps,
                            connector_ids=connector_id_set,
                            transceiver_ids=transceiver_ids,
                            roles=roles,
                            seen_rf_nets=seen_nets,
                        )
                        if is_bias:
                            bias_feed_comps[cid] = _make_comp_info(cid, "bias_feed_passive")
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
        has_lf_ep = any(kw in ep_upper for kw in LOW_FREQ_ANALOG_KEYWORDS) or any(
            _has_opamp_pin_signature(ep_cid) for ep_cid in endpoint_comps
        )

        # Check schematic SYMBOL pin names on endpoint ICs: e.g. MAX2750 pin #2 'TUNE' connected to SMA is a DC tuning voltage input, NOT a 50Ω RF carrier port!
        dc_tune_pin_only = False
        if_baseband_only = False
        chain_net_set = set(chain_nets_order)
        ep_pin_names: list[str] = []
        for ep_cid in endpoint_comps:
            pmeta = doc.component_pin_meta.get(ep_cid, {})
            for pinfo in pmeta.values():
                if pinfo.get("net") in chain_net_set and pinfo.get("name"):
                    ep_pin_names.append(str(pinfo["name"]).strip().upper().rstrip("#*~/"))
        if ep_pin_names and all(
            pn in {"TUNE", "VTUNE", "VCTRL", "VCONT", "BYP", "SHDN", "EN", "CE", "LE", "CLK", "DATA", "SCLK", "SDATA", "MUXOUT", "LD", "VREF"}
            for pn in ep_pin_names
        ):
            dc_tune_pin_only = True
        elif ep_pin_names and all(pn in {"IFOUT", "IF_OUT", "IF", "BB", "BASEBAND"} for pn in ep_pin_names):
            from .rlc_audit import parse_capacitance_farad, parse_inductance_henry

            has_lf_if_c = any(
                (parse_capacitance_farad(doc.components[sc_id]) or 0.0) >= 47e-9
                for sc_id in series_comps
                if sc_id in doc.components
            )
            has_lf_if_l = any(
                (parse_inductance_henry(doc.components[bc_id]) or 0.0) >= 200e-9
                for bc_id in bias_feed_comps
                if bc_id in doc.components
            )
            if has_lf_if_c or has_lf_if_l:
                if_baseband_only = True

        if dc_tune_pin_only:
            category = "low_freq_analog"
            cat_tag = f"[直流调谐/控制端口 ({','.join(ep_pin_names)})：非 50Ω 射频载波链路] "
        elif if_baseband_only:
            category = "low_freq_analog"
            cat_tag = f"[低频中频/基带输出端口 ({','.join(ep_pin_names)})：非 GHz 射频载波链路] "
        elif (has_lf_ep and not has_rf_ep) or len(series_comps) >= 6:
            category = "low_freq_analog"
            cat_tag = "[低频模拟/混合链路：无需强套 GHz 50Ω 规则] "
        else:
            category = "rf_high_freq"
            cat_tag = "[高频射频链路] "
        bias_note = f", 直流偏置馈电 {len(bias_feed_comps)} 颗" if bias_feed_comps else ""
        summary = (
            f"{cat_tag}{anchor_info.device_name}({anchor_info.designator}) <-> "
            f"{' -> '.join(chain_nets_order)} <-> {', '.join(ep_names)} "
            f"(串联匹配 {len(series_comps)} 颗, 并联匹配 {len(shunt_comps)} 颗{bias_note})"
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
                bias_feed_components=list(bias_feed_comps.values()),
                summary=summary,
            )
        )

    # Fallback: surface named RF nets that were not already discovered via connector traversal
    copper_layers = set(doc.copper_layer_ids() or [1, 2])
    poly_routed_nets = {
        str(rec.data.get("netName") or "").strip()
        for (rt, _), rec in doc.compacted_records.items()
        if rt == "POLY"
        and isinstance(rec.data, dict)
        and str(rec.data.get("netName") or "").strip()
        and int(rec.data.get("layerId", 0) or 0) in copper_layers
        and str(rec.data.get("polyType") or "").upper() != "BOARD_OUTLINE"
    }
    all_routed_nets = (
        {l.net_name for l in doc.lines.values() if l.net_name}
        | {a.net_name for a in doc.arcs.values() if a.net_name}
        | poly_routed_nets
    )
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


_COAX_IN_PIN_NAMES = frozenset({
    "IN", "IN+", "+IN", "IN1+", "+IN1", "IN2+", "+IN2", "IN-", "-IN", "IN1-", "-IN1", "IN2-", "-IN2",
    "INP", "INN", "AIN", "AIN1", "AIN2", "VIN", "NONINV", "INV", "SIG_IN", "RFIN", "IFIN", "IF_IN",
    "TUNE", "VTUNE", "VCTRL", "VCONT",
})
_COAX_OUT_PIN_NAMES = frozenset({
    "OUT", "OUT1", "OUT2", "VOUT", "VOUT1", "VOUT2", "AOUT", "AOUT1", "AOUT2", "SIG_OUT", "RFOUT", "IFOUT", "IF_OUT",
})


def classify_coax_connector_domains(doc: PcbDocument) -> dict[str, dict[str, Any]]:
    """Classify each coaxial/SMA connector by its actual connected signal domain (RF vs low-freq analog vs DC control)."""
    rf_info = discover_rf_chains(doc)
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    dev_names = {cid: _extract_device_name(c) for cid, c in doc.components.items()}
    conn_ids = {c["comp_id"] for c in rf_info.get("detected_connectors") or ()}
    out: dict[str, dict[str, Any]] = {}

    def _infer_direction(anchor_cid: str) -> str:
        sig_nets = sorted({n for n in comp_pins.get(anchor_cid, {}).values() if n and not _is_ground_or_power(n)})
        # Shortest-hop BFS through 2-pin passives to nearest multi-pin IC pin(s) (physical pin role beats upstream net names like LAB5OUT!)
        q: deque[tuple[str, int]] = deque((n, 0) for n in sig_nets)
        seen: set[str] = set()
        best_depth: int | None = None
        pin_votes: set[str] = set()
        while q:
            net, d = q.popleft()
            if net in seen or d > 4 or (best_depth is not None and d > best_depth):
                continue
            seen.add(net)
            for oc in sorted(net_to_comps.get(net, ())):
                if oc == anchor_cid or oc in conn_ids or oc not in doc.components:
                    continue
                pmap = comp_pins.get(oc, {})
                if _is_two_pin_passive(doc.components[oc], dev_names[oc], pmap):
                    for nxt in sorted({x for x in pmap.values() if x and x != net and not _is_ground_or_power(x)}):
                        if nxt not in seen:
                            q.append((nxt, d + 1))
                elif len(pmap) >= 4:
                    pmeta = doc.component_pin_meta.get(oc, {})
                    matched_here = False
                    for pnum, pnet in pmap.items():
                        if pnet != net:
                            continue
                        pn = str((pmeta.get(pnum) or {}).get("name") or "").strip().upper().rstrip("#*~/")
                        if pn in _COAX_IN_PIN_NAMES:
                            pin_votes.add("in")
                            matched_here = True
                        elif pn in _COAX_OUT_PIN_NAMES:
                            pin_votes.add("out")
                            matched_here = True
                    if matched_here and best_depth is None:
                        best_depth = d
        if len(pin_votes) == 1:
            return next(iter(pin_votes))
        # Fallback to explicit net-name hints only when symbol pin metadata is unavailable or ambiguous
        votes: set[str] = set()
        for n in sig_nets:
            nu = n.upper()
            if any(k in nu for k in ("OUT", "TX")):
                votes.add("out")
            elif any(k in nu for k in ("IN", "RX", "TUNE", "CTRL")):
                votes.add("in")
        return next(iter(votes)) if len(votes) == 1 else "io"

    for ch in rf_info.get("chains") or ():
        anchor = ch.get("anchor_component") or {}
        cid = str(anchor.get("comp_id") or "")
        if not cid:
            continue
        cat = str(ch.get("chain_category") or "rf_high_freq")
        summary = str(ch.get("summary") or "")
        is_dc_ctrl = cat == "low_freq_analog" and "直流调谐/控制端口" in summary
        is_if_bb = cat == "low_freq_analog" and "低频中频/基带输出端口" in summary
        direction = _infer_direction(cid)

        if is_dc_ctrl:
            port_kind = "dc_control"
            silk_label = "VTUNE" if "TUNE" in summary.upper() else "DC CTRL"
            b_domain = "直流调谐/控制同轴端口"
            b_hint = "断电确认中心针与外屏蔽壳无短路；此为直流调谐/控制口（非 50Ω 射频载波），上电用可调直流源/DAC 施加控制电压并核对调谐响应，勿接射频 VNA 测 S11"
        elif cat == "low_freq_analog":
            port_kind = "low_freq_analog"
            if is_if_bb:
                silk_label = "IF OUT" if direction == "out" else ("IF IN" if direction == "in" else "IF BB")
            else:
                silk_label = "SIG IN" if direction == "in" else ("SIG OUT" if direction == "out" else "SIG I/O")
            dir_cn = "（输入）" if direction == "in" else ("（输出）" if direction == "out" else "")
            b_domain = f"低频模拟/基带同轴端口{dir_cn}"
            b_hint = "断电确认中心针与外屏蔽壳无短路；此为低频模拟/基带口（非 50Ω 射频载波），上电用函数信号发生器（高阻小信号）+ 示波器（1 MΩ 高阻输入 / FRA 波特图）核对通带增益、截止频率与直流偏置，勿接 50Ω 射频 VNA 测 S11"
        else:
            port_kind = "rf_high_freq"
            silk_label = None
            b_domain = "射频 SMA/天线端口"
            b_hint = "断电确认中心针与外屏蔽壳无短路，上电后 VNA/频谱仪复测 S11"

        out[cid] = {
            "port_kind": port_kind,
            "direction": direction,
            "is_if_baseband": is_if_bb,
            "silk_label": silk_label,
            "bringup_domain": b_domain,
            "bringup_hint": b_hint,
        }
    return out
