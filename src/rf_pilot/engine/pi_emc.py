"""Deterministic PI (Power Integrity) & EMC (Electromagnetic Compatibility) Geometry & Topology Checks.

Implements 4 zero-hallucination physical & graph-theoretic PCB sign-off rules:
1. PI Power Trunk Neckdown & Via Current Capacity (IPC-2152 + Max-Min Widest-Path Graph Bottleneck,
   automatically exempting low-current pull-up branches, poured planes, and short pin fanout dogbones).
2. EMC DC-DC Switching Regulator `SW/LX` Node & High-di/dt Hot-Loop Area (mm²) Audit.
3. EMC Interface ESD/TVS Protection Inline Routing Order & T-Branch Stub Shortest-Path Audit.
4. EMC Board-Edge High-Speed / RF Radiation & Edge GND Shielding Via Fence Audit.
"""

from __future__ import annotations

import heapq
import math
import re
from dataclasses import dataclass, field
from typing import Any

from shapely.geometry import LineString, MultiLineString, Point, Polygon
from shapely.ops import nearest_points, unary_union
from shapely.strtree import STRtree

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_copper_geometry,
    line_to_geometry,
    pad_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, ArcPrimitive, LinePrimitive, PadPrimitive, PcbDocument
from .rf_chain import GROUND_NET_EXACT, POWER_PREFIXES, _build_comp_net_maps, _extract_device_name, discover_rf_chains


DCDC_IC_KEYWORDS = (
    "TPS54",
    "TPS56",
    "TPS61",
    "TPS62",
    "TPS63",
    "MP1584",
    "MP23",
    "MP24",
    "MP14",
    "MP21",
    "SY80",
    "SY81",
    "SY82",
    "SY7",
    "MT2492",
    "MT3608",
    "XL1509",
    "XL40",
    "XL60",
    "LM2596",
    "LM2576",
    "AOZ12",
    "ETA8",
    "ETA1",
    "JW5",
    "SCT2",
    "RK809",
    "AXP",
    "IP53",
    "DCDC",
    "BUCK",
    "BOOST",
)

SW_PIN_EXACT = {"SW", "LX", "PH", "PHASE", "SW1", "SW2", "SW3", "SWOUT", "VSW", "LX1", "LX2"}

LDO_OR_PMIC_KEYWORDS = (
    "AMS1117",
    "LM317",
    "LM1117",
    "ME6211",
    "XC6206",
    "RT9013",
    "TLV1117",
    "AP2112",
    "HT7333",
    "LDO",
) + DCDC_IC_KEYWORDS

TVS_KEYWORDS = (
    "TVS",
    "ESD",
    "USBLC6",
    "SRV05",
    "RCLAMP",
    "TPD2E",
    "TPD4E",
    "PESD",
    "SMF05",
    "SMF3V3",
    "PRTR5V",
    "LESD",
    "SD05",
    "CDSOT",
    "SP05",
    "AZC",
)

CONNECTOR_DES_PREFIXES = ("USB", "J", "P", "CON", "CN", "ANT", "RF", "SMA", "HDMI", "ETH", "DC", "BAT", "PWR")
CONNECTOR_DEV_KEYWORDS = ("TYPE-C", "TYPE_C", "USB", "CONNECTOR", "SMA", "IPEX", "U.FL", "RJ45", "HDMI", "HEADER", "JACK")


@dataclass
class PiEmcIssue:
    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str  # "pi_power" | "emc_dcdc" | "emc_esd" | "emc_edge"
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


def _is_gnd_net(net: str) -> bool:
    u = net.strip().upper()
    return (u in GROUND_NET_EXACT and u != "") or u.endswith("_GND") or u.startswith("GND")


def _is_power_net(net: str) -> bool:
    u = net.strip().upper()
    if not u or _is_gnd_net(u):
        return False
    if u.endswith(("-", "#")) or u.startswith("FB_") or re.match(r"^VIN\d+$", u):
        return False
    # Exclude power-control / clock / sync / reference / sense / ADC / button GPIO signals
    # (e.g. PWRON_KEY, PWR_SYNC_CLK_N, DAC_VREF_5V, USB_OTG0_VBUSDET, SARADC_VIN0, VCCST_PWRGD, 5VSB_CTRL)
    if any(
        bad in u
        for bad in (
            "PWRON",
            "PWR_ON",
            "PWRKEY",
            "PWR_KEY",
            "PWR_EN",
            "PWREN",
            "PGOOD",
            "PWRGOOD",
            "PWRGD",
            "_PGD",
            "_BTN",
            "_CTRL",
            "OVERRIDE",
            "VBUSDET",
            "SARADC",
            "ADC_VIN",
            "ADC_IN",
            "CLK",
            "CLOCK",
            "SYNC",
            "VREF",
            "REF_",
            "_REF",
            "PWM",
            "MOSI",
            "MISO",
            "SCLK",
            "SDA",
            "SCL",
            "TXD",
            "RXD",
        )
    ) or u.endswith(("_DET", "_KEY", "_BTN", "_EN", "_RST", "_INT", "_SENSE", "_MON", "_FAULT", "_PG", "_OK", "_RDY", "_CS")):
        return False
    if (
        u.startswith(POWER_PREFIXES)
        or re.match(r"^\+\d+(?:\.\d+)?V(?:_|$)", u)
        or re.match(r"^\+V?\d+[P.]\d+V?(?:_|ALW|STBY|DUAL|AUX|A|D|S|$)", u)
    ):
        return True
    if re.search(r"(?<![A-Z0-9])\d+P\d+V(?:_|OUT|IN|ALW|STBY|DUAL|AUX|A|D|S|$)", u):
        return True
    if re.search(r"(?<![A-Z0-9])(?:9|10|12|15|18|19|20|24|28|36|48)V(?:_|OUT|IN|BUS|SYS|DC|PWR|$)", u):
        return True
    return any(tok in u for tok in ("3V3", "3.3V", "5V", "1V8", "1.8V", "2.5V", "12V", "VCC", "VDD", "VBAT", "VBUS", "VIN", "VSYS"))


def _is_inductor_des(u_des: str) -> bool:
    return bool(re.match(r"^L\d+", u_des))


def ipc2152_trace_current_amp(width_mil: float, copper_thk_mil: float = 1.378, is_internal: bool = False, delta_t_c: float = 10.0) -> float:
    """IPC-2152 / IPC-2221 conservative trace current capacity (Amps) for given width and copper thickness."""
    area_mil2 = max(width_mil, 0.5) * max(copper_thk_mil, 0.35)
    k = 0.024 if is_internal else 0.048
    return k * (delta_t_c ** 0.44) * (area_mil2 ** 0.725)


def ipc2152_min_trace_width_mil(
    current_amp: float,
    copper_thk_mil: float = 1.378,
    is_internal: bool = False,
    delta_t_c: float = 10.0,
) -> float:
    """Exact inverse of `ipc2152_trace_current_amp`: minimum trace width (mil) carrying `current_amp` at `delta_t_c`."""
    cur = max(float(current_amp), 0.05)
    k = 0.024 if is_internal else 0.048
    denom = k * (max(float(delta_t_c), 1.0) ** 0.44)
    area_mil2 = (cur / denom) ** (1.0 / 0.725)
    return round(area_mil2 / max(float(copper_thk_mil), 0.35), 2)


def ipc_via_current_amp(hole_dia_mil: float, plating_thk_mil: float = 0.7, delta_t_c: float = 10.0) -> float:
    """Conservative plated-through-hole via current capacity (Amps) assuming ~18um (0.7 mil) barrel copper."""
    area_mil2 = math.pi * max(hole_dia_mil, 4.0) * plating_thk_mil
    return 0.048 * (delta_t_c ** 0.44) * (area_mil2 ** 0.725)


# ---------------------------------------------------------------------------
# 1. PI: Power Trunk Neckdown & Via Bottleneck Check (Max-Min Widest Path)
# ---------------------------------------------------------------------------
def check_power_trunk_capacity(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[PiEmcIssue]:
    """Check main power rails for skinny trace neckdowns or single-via current bottlenecks between sources & major ICs."""
    issues: list[PiEmcIssue] = []
    if not doc.pads or not doc.components:
        return issues

    copper_layers = doc.copper_layer_ids() or [1, 2]
    outer_layers = {copper_layers[0], copper_layers[-1]} if len(copper_layers) >= 2 else set(copper_layers)
    comp_pins, _ = _build_comp_net_maps(doc)

    # Group pads, lines, arcs, vias by upper-case power net
    pads_by_unet: dict[str, list[PadPrimitive]] = {}
    net_disp: dict[str, str] = {}
    for p in doc.pads.values():
        if p.net_name and _is_power_net(p.net_name):
            uk = p.net_name.upper()
            net_disp.setdefault(uk, p.net_name)
            pads_by_unet.setdefault(uk, []).append(p)

    # Pre-detect 2/3-pin Power-Rail Bridge components (switches SW*, fuses F*, diodes D*, shunts R* bridging two power nets)
    power_bridge_cids: set[str] = set()
    for cid in doc.components:
        c_pwr_nets = {n.upper() for n in comp_pins.get(cid, {}).values() if n and _is_power_net(n)}
        if len(c_pwr_nets) >= 2:
            power_bridge_cids.add(cid)

    # Pre-bucket lines, arcs, vias, and pours by upper-case power net ONCE (O(N) instead of O(P*N))
    lines_by_unet: dict[str, list[LinePrimitive]] = {}
    for ln in doc.lines.values():
        if ln.net_name:
            uk = ln.net_name.upper()
            if uk in pads_by_unet:
                lines_by_unet.setdefault(uk, []).append(ln)
    arcs_by_unet: dict[str, list[ArcPrimitive]] = {}
    for ar in doc.arcs.values():
        if ar.net_name:
            uk = ar.net_name.upper()
            if uk in pads_by_unet:
                arcs_by_unet.setdefault(uk, []).append(ar)
    vias_by_unet: dict[str, list[Any]] = {}
    for v in doc.vias.values():
        if v.net_name:
            uk = v.net_name.upper()
            if uk in pads_by_unet:
                vias_by_unet.setdefault(uk, []).append(v)
    pours_by_unet: dict[str, list[Any]] = {}
    for pr in doc.pours.values():
        if pr.net_name:
            uk = pr.net_name.upper()
            if uk in pads_by_unet:
                pours_by_unet.setdefault(uk, []).append(pr)

    def _pt_seg_dist_sq(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
        dx = x2 - x1
        dy = y2 - y1
        l2 = dx * dx + dy * dy
        if l2 <= 1e-12:
            return (px - x1) * (px - x1) + (py - y1) * (py - y1)
        t = ((px - x1) * dx + (py - y1) * dy) / l2
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        cx = x1 + t * dx
        cy = y1 + t * dy
        return (px - cx) * (px - cx) + (py - cy) * (py - cy)

    for unet, net_pads in sorted(pads_by_unet.items()):
        net_name = net_disp[unet]
        is_primary_high_curr = any(k in unet for k in ("5V", "VBUS", "VBAT", "VSYS", "12V", "VIN", "24V", "MOTOR"))
        has_wireless_or_big_soc = any(
            (pad_to_comp.get(p.id, "") in doc.components)
            and (
                any(
                    w in _extract_device_name(doc.components[pad_to_comp[p.id]]).upper()
                    for w in ("ESP32", "ESP8266", "AP62", "SX12", "RK35", "STM32")
                )
                or len(comp_pins.get(pad_to_comp[p.id], {})) >= 16
            )
            for p in net_pads
        )
        min_req_width_mil = 16.0 if is_primary_high_curr else (15.0 if has_wireless_or_big_soc else 11.5)
        min_req_amp = ipc2152_trace_current_amp(min_req_width_mil - 0.3, copper_thk_mil=1.378, is_internal=False)

        # Multi-stage power tree hierarchy:
        # Connector (USB/DC/BAT) -> Power Bridge (Switch/Fuse/Shunt) -> Regulator (LDO/DC-DC) -> Major Load (IC / Motor)
        from .rlc_audit import classify_component_role

        conn_pads: list[int] = []
        bridge_pads: list[int] = []
        reg_pads: list[int] = []
        ic_or_motor_pads: list[int] = []
        for idx, pad in enumerate(net_pads):
            cid = pad_to_comp.get(pad.id, "")
            comp = doc.components.get(cid)
            if comp is None:
                continue
            des = (comp.designator or "").strip()
            u_des = des.upper()
            u_dev = _extract_device_name(comp).upper()
            pin_cnt = len(comp_pins.get(cid, {}))
            role_c = classify_component_role(doc, cid, comp_pins)

            is_Dedicated_pwr_conn = (
                role_c == "connector" and u_des.startswith(("USB", "DC", "BAT", "PWR"))
            ) or any(k in u_dev for k in ("TYPE-C", "USB", "JACK", "BATTERY"))
            is_motor_terminal = ("MOTOR" in unet) and (role_c == "connector" or u_des.startswith(("M", "H", "J", "P", "CON")))
            is_reg = role_c in ("ldo", "dcdc", "inductor", "ferrite_bead") or any(k in u_dev for k in LDO_OR_PMIC_KEYWORDS)

            if is_Dedicated_pwr_conn:
                conn_pads.append(idx)
            elif cid in power_bridge_cids:
                bridge_pads.append(idx)
            elif is_reg:
                reg_pads.append(idx)
            elif is_motor_terminal or (pin_cnt >= 8 and role_c == "ic"):
                ic_or_motor_pads.append(idx)

        if conn_pads:
            source_pad_indices = conn_pads
            load_pad_indices = bridge_pads + reg_pads + ic_or_motor_pads
        elif reg_pads:
            source_pad_indices = reg_pads
            load_pad_indices = ic_or_motor_pads + bridge_pads
        elif bridge_pads:
            source_pad_indices = bridge_pads
            load_pad_indices = reg_pads + ic_or_motor_pads
        else:
            continue

        if not source_pad_indices or not load_pad_indices:
            continue

        net_lines = lines_by_unet.get(unet, [])
        net_arcs = arcs_by_unet.get(unet, [])
        net_vias = vias_by_unet.get(unet, [])
        if not net_lines and not net_arcs and not net_vias:
            continue

        # Build same-net copper pours by layer (a pour acts as a 999A supernode!)
        pours_by_layer: dict[int, Any] = {}
        seen_pour_layers: set[int] = set()
        for pr in pours_by_unet.get(unet, []):
            if pr.layer_id in seen_pour_layers:
                continue
            seen_pour_layers.add(pr.layer_id)
            g = build_layer_copper_geometry(doc, pr.layer_id, pr.net_name)
            if not g.is_empty:
                pours_by_layer[pr.layer_id] = g

        # Build conductive item nodes for Max-Min Widest-Path capacity analysis:
        # Each node i has (geom, layers_set, node_capacity_amp, meta_dict)
        INF_AMP = 999.0
        nodes: list[tuple[Any, set[int], float, dict[str, Any]]] = []

        for idx, pad in enumerate(net_pads):
            p_layers = set(copper_layers) if (pad.layer_id == 12 or pad.hole is not None) else {pad.layer_id}
            nodes.append((pad_to_geometry(pad).buffer(2.5, quad_segs=3), p_layers, INF_AMP, {"kind": "pad", "pad_idx": idx}))

        pour_node_indices: list[tuple[int, int, Any]] = []
        for lid, pgeom in pours_by_layer.items():
            p_node_idx = len(nodes)
            nodes.append((pgeom, {lid}, INF_AMP, {"kind": "pour", "layer": lid}))
            pour_node_indices.append((p_node_idx, lid, pgeom))

        # Precompute IC pad coords for fast O(1)-float short QFN/BGA fanout dogbone exemption (<= 65 mil)
        ic_pad_xy = [(net_pads[i].center_x, net_pads[i].center_y) for i in load_pad_indices + source_pad_indices]

        for ln in net_lines:
            x1, y1, x2, y2 = ln.start_x, ln.start_y, ln.end_x, ln.end_y
            seg_len = math.hypot(x2 - x1, y2 - y1)
            seg_ls = LineString([(x1, y1), (x2, y2)])
            # Check if trace is already flooded inside a same-layer copper pour (>= 65% covered)
            p_same = pours_by_layer.get(ln.layer_id)
            in_pour = False
            if p_same is not None and not p_same.is_empty and p_same.intersects(seg_ls):
                lg = seg_ls.buffer(max(ln.width, 0.5) / 2.0, quad_segs=3)
                in_pour = (lg.intersection(p_same).area / max(lg.area, 1.0)) >= 0.65
            # Exempt short pin-escape dogbones (<= 65 mil right next to an IC/regulator pad)
            is_short_fanout = False
            if not in_pour and seg_len <= 65.0 and ic_pad_xy:
                min_x = (x1 if x1 < x2 else x2) - 25.0
                max_x = (x2 if x2 > x1 else x1) + 25.0
                min_y = (y1 if y1 < y2 else y2) - 25.0
                max_y = (y2 if y2 > y1 else y1) + 25.0
                for px, py in ic_pad_xy:
                    if min_x <= px <= max_x and min_y <= py <= max_y and _pt_seg_dist_sq(px, py, x1, y1, x2, y2) <= 625.0:
                        is_short_fanout = True
                        break
            if in_pour or is_short_fanout:
                cap_amp = INF_AMP
            else:
                cu_thk = (
                    doc.layer_phys[ln.layer_id].thickness_mil
                    if (ln.layer_id in doc.layer_phys and doc.layer_phys[ln.layer_id].thickness_mil > 0.3)
                    else (1.378 if ln.layer_id in outer_layers else 0.689)
                )
                cap_amp = ipc2152_trace_current_amp(ln.width, copper_thk_mil=cu_thk, is_internal=(ln.layer_id not in outer_layers))
            nodes.append(
                (
                    seg_ls.buffer(max(ln.width, 0.5) / 2.0 + 1.8, quad_segs=3),
                    {ln.layer_id},
                    cap_amp,
                    {
                        "kind": "line",
                        "id": ln.id,
                        "width_mil": ln.width,
                        "length_mil": round(seg_len, 1),
                        "layer": ln.layer_id,
                        "mid": ((x1 + x2) / 2.0, (y1 + y2) / 2.0),
                    },
                )
            )

        for ar in net_arcs:
            als = arc_to_linestring(ar)
            cap_amp = INF_AMP if ar.length_mil <= 65.0 else ipc2152_trace_current_amp(
                ar.width, is_internal=(ar.layer_id not in outer_layers)
            )
            nodes.append(
                (
                    als.buffer(ar.width / 2.0 + 1.8, quad_segs=3),
                    {ar.layer_id},
                    cap_amp,
                    {
                        "kind": "arc",
                        "id": ar.id,
                        "width_mil": ar.width,
                        "length_mil": round(ar.length_mil, 1),
                        "layer": ar.layer_id,
                        "mid": ((ar.start_x + ar.end_x) / 2.0, (ar.start_y + ar.end_y) / 2.0),
                    },
                )
            )

        # Group nearby parallel vias (within 85 mil of each other) so stitched dual/quad power vias sum their capacity!
        via_caps: list[float] = [ipc_via_current_amp(v.hole_diameter) for v in net_vias]
        for vi, v in enumerate(net_vias):
            vx, vy = v.center_x, v.center_y
            group_amp = sum(
                via_caps[vj]
                for vj, ov in enumerate(net_vias)
                if abs(vx - ov.center_x) <= 85.0 and abs(vy - ov.center_y) <= 85.0 and math.hypot(vx - ov.center_x, vy - ov.center_y) <= 85.0
            )
            nodes.append(
                (
                    Point(vx, vy).buffer(max(v.via_diameter, v.hole_diameter, 8.0) / 2.0 + 2.2, quad_segs=3),
                    set(copper_layers),
                    group_amp,
                    {
                        "kind": "via",
                        "id": v.id,
                        "hole_mil": round(v.hole_diameter, 1),
                        "group_amp": round(group_amp, 2),
                        "mid": (vx, vy),
                    },
                )
            )

        # Build adjacency list via Shapely STRtree spatial index (O(N log N) instead of O(N^2))
        n_total = len(nodes)
        adj: list[list[int]] = [[] for _ in range(n_total)]
        if n_total >= 2:
            node_geoms = [nd[0] for nd in nodes]
            node_layers = [nd[1] for nd in nodes]
            tree = STRtree(node_geoms)
            qa, qb = tree.query(node_geoms, predicate="intersects")
            mask = qa < qb
            for ia, ib in zip(qa[mask].tolist(), qb[mask].tolist()):
                if node_layers[ia] & node_layers[ib]:
                    adj[ia].append(ib)
                    adj[ib].append(ia)
            # Bridge 20-mil thermal-relief spoke moat between pads/vias and same-layer copper pours without buffering giant pours
            if pour_node_indices:
                pv_indices = [
                    idx_n for idx_n, nd in enumerate(nodes) if nd[3].get("kind") in ("pad", "via")
                ]
                if pv_indices:
                    pv_spoke_geoms = [nodes[idx_n][0].buffer(20.0, quad_segs=3) for idx_n in pv_indices]
                    pv_tree = STRtree(pv_spoke_geoms)
                    for p_node_idx, p_lid, pgeom in pour_node_indices:
                        existing_nbrs = set(adj[p_node_idx])
                        for hit_k in pv_tree.query(pgeom, predicate="intersects").tolist():
                            orig_idx = pv_indices[hit_k]
                            if orig_idx not in existing_nbrs and p_lid in node_layers[orig_idx]:
                                adj[p_node_idx].append(orig_idx)
                                adj[orig_idx].append(p_node_idx)
                                existing_nbrs.add(orig_idx)

        # Multi-source Max-Min Widest-Path Dijkstra from ALL power source pads simultaneously!
        best_cap = [0.0] * n_total
        bottleneck_node: list[int | None] = [None] * n_total
        pq: list[tuple[float, int, int | None]] = []
        for s_pad_idx in source_pad_indices:
            best_cap[s_pad_idx] = INF_AMP
            heapq.heappush(pq, (-INF_AMP, s_pad_idx, None))

        while pq:
            neg_c, u, b_idx = heapq.heappop(pq)
            cur_c = -neg_c
            if cur_c < best_cap[u] - 1e-6:
                continue
            for v in adj[u]:
                v_cap = nodes[v][2]
                if v_cap < cur_c:
                    cand_c = v_cap
                    cand_b = v
                else:
                    cand_c = cur_c
                    cand_b = b_idx
                if cand_c > best_cap[v] + 1e-6:
                    best_cap[v] = cand_c
                    bottleneck_node[v] = cand_b
                    heapq.heappush(pq, (-cand_c, v, cand_b))

        # Group load pads by owning Major Load IC: an IC is healthy if AT LEAST ONE of its supply pads on this rail gets full capacity!
        loads_by_comp: dict[str, list[int]] = {}
        for l_idx in load_pad_indices:
            cid = pad_to_comp.get(net_pads[l_idx].id, "")
            if cid:
                loads_by_comp.setdefault(cid, []).append(l_idx)

        reported_bottlenecks: set[str] = set()
        for load_cid, pad_idxs in loads_by_comp.items():
            # Pick the best-fed pad of this IC on this rail
            best_pad_idx = max(pad_idxs, key=lambda pi: best_cap[pi])
            ic_cap = best_cap[best_pad_idx]
            if ic_cap <= 0.0:
                continue  # Disconnected net is already reported by UNROUTED_NET
            if ic_cap >= min_req_amp:
                continue
            b_node_idx = bottleneck_node[best_pad_idx]
            if b_node_idx is None:
                continue
            meta = nodes[b_node_idx][3]
            b_id = str(meta.get("id") or b_node_idx)
            if b_id in reported_bottlenecks:
                continue
            reported_bottlenecks.add(b_id)

            load_des = doc.components[load_cid].designator or load_cid
            src_des_list = sorted(
                {
                    doc.components[pad_to_comp[net_pads[si].id]].designator
                    for si in source_pad_indices
                    if net_pads[si].id in pad_to_comp and pad_to_comp[net_pads[si].id] in doc.components
                }
            )
            loc = meta.get("mid")
            loc_tuple = (round(loc[0], 1), round(loc[1], 1)) if loc else None

            if meta.get("kind") == "via":
                issues.append(
                    PiEmcIssue(
                        code="POWER_VIA_CURRENT_BOTTLENECK",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="pi_power",
                        message=(
                            f"主电源轨 '{net_name}' 向主控/射频芯片 {load_des} 供电的换层瓶颈仅靠小过孔 {b_id} "
                            f"(钻孔 {meta['hole_mil']} mil, 并联载流约 {ic_cap:.2f}A < {min_req_amp:.2f}A 建议裕量)，"
                            f"易引起电源压降与过孔发热，建议并联 2~4 颗 ≥0.3mm 电源过孔"
                        ),
                        designators=([src_des_list[0]] if src_des_list else []) + [load_des],
                        net_name=net_name,
                        location_mil=loc_tuple,
                        metrics={
                            "via_id": b_id,
                            "hole_diameter_mil": meta["hole_mil"],
                            "estimated_max_current_amp": round(ic_cap, 2),
                            "recommended_min_amp": min_req_amp,
                        },
                    )
                )
            else:
                w_mil = float(meta.get("width_mil", 0.0))
                if w_mil >= min_req_width_mil:
                    continue
                sev = "CRITICAL" if (is_primary_high_curr and w_mil <= 8.0) else "WARNING"
                issues.append(
                    PiEmcIssue(
                        code="POWER_TRUNK_NECKDOWN",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="pi_power",
                        message=(
                            f"主电源干路 '{net_name}' 存在细脖子瓶颈：连接电源 ({'/'.join(src_des_list[:2])}) → {load_des} "
                            f"的必经线段 {b_id} (长 {meta.get('length_mil')} mil) 线宽仅 {w_mil:.1f} mil "
                            f"(IPC-2152 10°C 温升载流仅 {ic_cap:.2f}A < 建议干路线宽 ≥{min_req_width_mil:.0f} mil)，易引起供电跌压与纹波恶化"
                        ),
                        designators=([src_des_list[0]] if src_des_list else []) + [load_des],
                        net_name=net_name,
                        location_mil=loc_tuple,
                        metrics={
                            "line_id": b_id,
                            "bottleneck_width_mil": round(w_mil, 2),
                            "segment_length_mil": meta.get("length_mil"),
                            "ipc2152_max_current_amp": round(ic_cap, 2),
                            "recommended_min_width_mil": min_req_width_mil,
                        },
                    )
                )
    return issues


# ---------------------------------------------------------------------------
# 2. EMC: DC-DC Switching Regulator SW/LX Node & High-di/dt Hot-Loop Audit
# ---------------------------------------------------------------------------
def check_dcdc_sw_and_hot_loop(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[PiEmcIssue]:
    """Audit Buck/Boost switching regulators for long/via-crossed SW nodes and oversized high-di/dt hot loops (mm²)."""
    issues: list[PiEmcIssue] = []
    if not doc.components or not doc.pads:
        return issues

    comp_pins, net_to_comps = _build_comp_net_maps(doc)

    # Index pads by (comp_id, net_upper) -> list[PadPrimitive] and by (comp_id, pin_num) -> PadPrimitive
    pads_by_comp_unet: dict[tuple[str, str], list[PadPrimitive]] = {}
    pad_by_comp_pin: dict[tuple[str, str], PadPrimitive] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if not cid:
            continue
        if pad.net_name:
            pads_by_comp_unet.setdefault((cid, pad.net_name.upper()), []).append(pad)
        if pad.num:
            pad_by_comp_pin[(cid, pad.num)] = pad

    # Pre-collect 2-pin ceramic capacitors C* bridging (rail_unet, GND)
    caps_by_rail_unet: dict[str, list[tuple[str, PadPrimitive, PadPrimitive, int]]] = {}
    for cid, comp in doc.components.items():
        des = (comp.designator or "").strip()
        if not re.match(r"^C\d+", des.upper()):
            continue
        c_pads = [p for p in doc.pads.values() if pad_to_comp.get(p.id) == cid and p.net_name]
        gnd_p = next((p for p in c_pads if _is_gnd_net(p.net_name)), None)
        pwr_p = next((p for p in c_pads if not _is_gnd_net(p.net_name)), None)
        if gnd_p is not None and pwr_p is not None:
            caps_by_rail_unet.setdefault(pwr_p.net_name.upper(), []).append((des, pwr_p, gnd_p, comp.layer_id))

    from .rlc_audit import classify_component_role, is_component_dnp

    _LDO_NET_TOKENS = ("ALDO", "DLDO", "BLDO", "VLDO", "ELDO", "LDO")
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    audited_sw_pairs: set[tuple[str, str]] = set()
    for l_cid, l_comp in doc.components.items():
        if is_component_dnp(l_comp):
            continue
        l_des = (l_comp.designator or "").strip()
        if not _is_inductor_des(l_des.upper()):
            continue
        # Exclude ferrite beads placed under L* designators (e.g. L6 = BLM18KG601SN1D filtering an LDO rail!)
        if roles.get(l_cid) != "inductor":
            continue
        l_nets = sorted({n for n in comp_pins.get(l_cid, {}).values() if n and not _is_gnd_net(n)})
        if len(l_nets) != 2:
            continue

        for idx_sw, cand_sw_net in enumerate(l_nets):
            u_cand_sw = cand_sw_net.strip().upper()
            if any(tok in u_cand_sw for tok in _LDO_NET_TOKENS):
                continue
            other_rail = l_nets[1 - idx_sw]
            connected_cids = net_to_comps.get(cand_sw_net, set()) - {l_cid}
            for ic_cid in sorted(connected_cids):
                ic_comp = doc.components.get(ic_cid)
                if ic_comp is None or is_component_dnp(ic_comp):
                    continue
                ic_des = (ic_comp.designator or ic_cid).strip()
                if not ic_des.upper().startswith(("U", "IC", "PMU", "PWR")):
                    continue
                ic_dev = _extract_device_name(ic_comp)
                u_ic_dev = ic_dev.upper()
                ic_pmap = comp_pins.get(ic_cid, {})
                if len(ic_pmap) < 5:
                    continue

                # Check deterministic DC-DC signature (prevent false-triggering on RF matching inductors or LDO pins!)
                ic_pmeta = doc.component_pin_meta.get(ic_cid, {})
                sw_pin_nums = [pn for pn, nv in ic_pmap.items() if nv == cand_sw_net]
                sw_pin_names = [
                    ic_pmeta.get(pn, {}).get("name", "").strip().upper()
                    for pn in sw_pin_nums
                    if ic_pmeta.get(pn, {}).get("name", "").strip()
                ]
                has_sw_pin_name = any(pn_name in SW_PIN_EXACT for pn_name in sw_pin_names)
                if not has_sw_pin_name and sw_pin_names and any("LDO" in pn_name for pn_name in sw_pin_names):
                    continue
                has_dcdc_model = any(kw in u_ic_dev for kw in DCDC_IC_KEYWORDS)
                is_compact_power_sw_node = (
                    _is_power_net(other_rail)
                    and not _is_power_net(cand_sw_net)
                    and len(net_to_comps.get(cand_sw_net, set())) <= 4
                    and any(_is_power_net(n) and n != other_rail for n in ic_pmap.values())
                )
                if not (has_sw_pin_name or has_dcdc_model or is_compact_power_sw_node):
                    continue

                pair_key = (ic_cid, cand_sw_net.upper())
                if pair_key in audited_sw_pairs:
                    continue
                audited_sw_pairs.add(pair_key)

                # 2A. Audit SW switching node trace length, copper area, and layer-transition vias
                sw_lines = doc.net_lines(cand_sw_net)
                sw_arcs = doc.net_arcs(cand_sw_net)
                sw_vias = doc.net_vias(cand_sw_net)
                sw_len_mil = sum(math.hypot(l.end_x - l.start_x, l.end_y - l.start_y) for l in sw_lines) + sum(
                    a.length_mil for a in sw_arcs
                )
                sw_geoms = [line_to_geometry(l) for l in sw_lines]
                for pr in doc.pours.values():
                    if pr.net_name.upper() == cand_sw_net.upper():
                        pg = build_layer_copper_geometry(doc, pr.layer_id, pr.net_name)
                        if not pg.is_empty:
                            sw_geoms.append(pg)
                sw_area_mm2 = (unary_union(sw_geoms).area * (MIL_TO_MM ** 2)) if sw_geoms else 0.0

                ic_sw_pads = pads_by_comp_unet.get((ic_cid, cand_sw_net.upper()), [])
                l_sw_pads = pads_by_comp_unet.get((l_cid, cand_sw_net.upper()), [])
                sw_loc = (
                    (round(ic_sw_pads[0].center_x, 1), round(ic_sw_pads[0].center_y, 1))
                    if ic_sw_pads
                    else (round(ic_comp.x, 1), round(ic_comp.y, 1))
                )
                pad_gap_mil = (
                    min(
                        math.hypot(ip.center_x - lp.center_x, ip.center_y - lp.center_y)
                        for ip in ic_sw_pads
                        for lp in l_sw_pads
                    )
                    if (ic_sw_pads and l_sw_pads)
                    else 0.0
                )

                sw_reasons: list[str] = []
                if len(sw_vias) > 0:
                    sw_reasons.append(f"高频开关节点穿过了 {len(sw_vias)} 颗换层过孔（易将强 dV/dt 开关噪声耦合进内层/背面）")
                if sw_len_mil > 320.0 or pad_gap_mil > 260.0:
                    eff_len = max(sw_len_mil, pad_gap_mil)
                    sw_reasons.append(f"SW 节点走线/焊盘间距达 {eff_len:.0f} mil ({eff_len * MIL_TO_MM:.1f} mm > 6.5 mm 建议上限)")
                if sw_area_mm2 > 35.0:
                    sw_reasons.append(f"SW 动点铜皮面积达 {sw_area_mm2:.1f} mm² (> 35 mm²，形成宽带电场辐射贴片)")

                if sw_reasons:
                    issues.append(
                        PiEmcIssue(
                            code="DCDC_SW_NODE_EMI_RISK",
                            severity="CRITICAL" if (len(sw_vias) > 0 and max(sw_len_mil, pad_gap_mil) > 400.0) else "WARNING",
                            confidence="CONFIRMED",
                            category="emc_dcdc",
                            message=(
                                f"DC-DC 开关电源 {ic_des} ({ic_dev}) → 电感 {l_des} 的开关节点 '{cand_sw_net}' 存在百MHz级辐射风险: "
                                f"{'; '.join(sw_reasons)}。建议电感紧贴芯片 SW 脚同层短粗直连，严禁过度铺大铜皮或穿层"
                            ),
                            designators=[ic_des, l_des],
                            net_name=cand_sw_net,
                            location_mil=sw_loc,
                            metrics={
                                "sw_trace_length_mil": round(sw_len_mil, 1),
                                "sw_pad_distance_mil": round(pad_gap_mil, 1),
                                "sw_copper_area_mm2": round(sw_area_mm2, 2),
                                "sw_via_count": len(sw_vias),
                            },
                        )
                    )

                # 2B. Audit High-di/dt Input/Output Switching Hot-Loop Area (mm²)
                ic_gnd_pads = [
                    p
                    for (cid_k, un_k), plist in pads_by_comp_unet.items()
                    if cid_k == ic_cid and _is_gnd_net(un_k)
                    for p in plist
                ]
                cand_hot_rails = sorted(
                    {
                        nv
                        for nv in ic_pmap.values()
                        if nv
                        and not _is_gnd_net(nv)
                        and nv.upper() not in {cand_sw_net.upper(), other_rail.upper()}
                        and (_is_power_net(nv) or nv.upper() in caps_by_rail_unet)
                    }
                )
                if not ic_gnd_pads or not cand_hot_rails:
                    continue

                hot_rail = cand_hot_rails[0]
                ic_vin_pads = pads_by_comp_unet.get((ic_cid, hot_rail.upper()), [])
                if not ic_vin_pads:
                    continue
                rail_caps = caps_by_rail_unet.get(hot_rail.upper(), [])
                if not rail_caps:
                    issues.append(
                        PiEmcIssue(
                            code="DCDC_MISSING_HOT_LOOP_CAP",
                            severity="CRITICAL",
                            confidence="CONFIRMED",
                            category="emc_dcdc",
                            message=(
                                f"DC-DC 开关电源 {ic_des} ({ic_dev}) 的输入/热回路电源轨 '{hot_rail}' 未检测到紧邻去耦电容 (C*)，"
                                f"高频开关脉冲电流无局部闭合回路，将引发剧烈 SW 振铃与传导/辐射超标！"
                            ),
                            designators=[ic_des],
                            net_name=hot_rail,
                            location_mil=(round(ic_vin_pads[0].center_x, 1), round(ic_vin_pads[0].center_y, 1)),
                        )
                    )
                    continue

                # Find the 4-pad tuple (ic_vin_pad, cap_vin_pad, cap_gnd_pad, ic_gnd_pad) with minimal loop perimeter
                best_tuple = None
                best_perim_mil = float("inf")
                for c_des, c_vp, c_gp, c_layer in rail_caps:
                    for ivp in ic_vin_pads:
                        for igp in ic_gnd_pads:
                            perim = (
                                math.hypot(ivp.center_x - c_vp.center_x, ivp.center_y - c_vp.center_y)
                                + math.hypot(c_vp.center_x - c_gp.center_x, c_vp.center_y - c_gp.center_y)
                                + math.hypot(c_gp.center_x - igp.center_x, c_gp.center_y - igp.center_y)
                                + math.hypot(igp.center_x - ivp.center_x, igp.center_y - ivp.center_y)
                            )
                            if perim < best_perim_mil:
                                best_perim_mil = perim
                                best_tuple = (c_des, c_vp, c_gp, c_layer, ivp, igp)

                if best_tuple is not None:
                    c_des, c_vp, c_gp, c_layer, ivp, igp = best_tuple
                    quad_pts = [
                        (ivp.center_x, ivp.center_y),
                        (c_vp.center_x, c_vp.center_y),
                        (c_gp.center_x, c_gp.center_y),
                        (igp.center_x, igp.center_y),
                    ]
                    loop_area_mm2 = Polygon(quad_pts).convex_hull.area * (MIL_TO_MM ** 2)
                    perim_mm = best_perim_mil * MIL_TO_MM
                    cross_layer = c_layer != ic_comp.layer_id

                    if loop_area_mm2 > 15.0 or best_perim_mil > 750.0 or cross_layer:
                        sev = "CRITICAL" if (loop_area_mm2 > 35.0 or best_perim_mil > 1200.0) else "WARNING"
                        layer_note = "，且电容与芯片隔层放置（过孔寄生电感直接串入热回路）" if cross_layer else ""
                        issues.append(
                            PiEmcIssue(
                                code="DCDC_HOT_LOOP_TOO_LARGE",
                                severity=sev,
                                confidence="CONFIRMED",
                                category="emc_dcdc",
                                message=(
                                    f"DC-DC 开关电源 {ic_des} ({ic_dev}) 与高频退耦电容 {c_des} 构成的 VIN-GND 开关热回路偏大："
                                    f"包围面积 {loop_area_mm2:.1f} mm²、环路周长 {perim_mm:.1f} mm ({best_perim_mil:.0f} mil){layer_note}，"
                                    f"易产生强磁场环路辐射与 SW 电压尖峰（建议同面紧贴芯片 VIN/PGND 引脚，面积控制在 <15 mm²）"
                                ),
                                designators=[ic_des, c_des, l_des],
                                net_name=hot_rail,
                                location_mil=(round(ivp.center_x, 1), round(ivp.center_y, 1)),
                                metrics={
                                    "hot_loop_area_mm2": round(loop_area_mm2, 2),
                                    "hot_loop_perimeter_mm": round(perim_mm, 2),
                                    "hot_loop_perimeter_mil": round(best_perim_mil, 1),
                                    "capacitor": c_des,
                                    "opposite_pcb_side": cross_layer,
                                },
                            )
                        )
    return issues


# ---------------------------------------------------------------------------
# 3. EMC: Interface ESD/TVS Routing Sequence & T-Branch Stub Graph Audit
# ---------------------------------------------------------------------------
def _shortest_path_on_net_copper(
    doc: PcbDocument,
    net_name: str,
    anchor_pts: list[tuple[float, float, int]],  # (x, y, layer_id; layer_id==12 means all layers)
) -> list[list[float]]:
    """Compute pairwise copper trace shortest-path distances (mil) among anchor_pts on `net_name`."""
    unet = net_name.upper()
    lines = [l for l in doc.lines.values() if l.net_name.upper() == unet]
    arcs = [a for a in doc.arcs.values() if a.net_name.upper() == unet]
    vias = [v for v in doc.vias.values() if v.net_name.upper() == unet]

    # Collect raw 3D nodes: (x, y, layer_id). Multi-layer pads/vias bind across all active layers.
    active_layers = sorted(
        {l.layer_id for l in lines}
        | {a.layer_id for a in arcs}
        | {lid for _, _, lid in anchor_pts if lid != 12}
    ) or [1, 2]

    nodes: list[tuple[float, float, int]] = []
    adj: list[list[tuple[int, float]]] = []

    def _get_node(x: float, y: float, lid: int, tol: float = 3.5) -> int:
        for idx, (nx, ny, nl) in enumerate(nodes):
            if nl == lid and math.hypot(x - nx, y - ny) <= tol:
                return idx
        idx = len(nodes)
        nodes.append((x, y, lid))
        adj.append([])
        return idx

    def _add_edge(u: int, v: int, w: float) -> None:
        if u != v:
            adj[u].append((v, w))
            adj[v].append((u, w))

    # Register anchor points first
    anchor_node_groups: list[list[int]] = []
    all_interest_xy: list[tuple[float, float, set[int]]] = []
    for ax, ay, alid in anchor_pts:
        ls = active_layers if alid == 12 else [alid]
        grp = [_get_node(ax, ay, l) for l in ls]
        for i in range(len(grp) - 1):
            _add_edge(grp[i], grp[i + 1], 1.0)
        anchor_node_groups.append(grp)
        all_interest_xy.append((ax, ay, set(ls)))

    for v in vias:
        vgrp = [_get_node(v.center_x, v.center_y, l) for l in active_layers]
        for i in range(len(vgrp) - 1):
            _add_edge(vgrp[i], vgrp[i + 1], 4.0)  # small via barrel length
        all_interest_xy.append((v.center_x, v.center_y, set(active_layers)))

    for l in lines:
        all_interest_xy.append((l.start_x, l.start_y, {l.layer_id}))
        all_interest_xy.append((l.end_x, l.end_y, {l.layer_id}))

    # Split each LINE at any intermediate pad / via / T-junction touching the segment!
    for l in lines:
        sx, sy, ex, ey = l.start_x, l.start_y, l.end_x, l.end_y
        dx, dy = ex - sx, ey - sy
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-4:
            continue
        seg_ls = LineString([(sx, sy), (ex, ey)])
        snap_tol = max(l.width * 0.85, 10.0)
        t_splits: list[tuple[float, int]] = [
            (0.0, _get_node(sx, sy, l.layer_id)),
            (seg_len, _get_node(ex, ey, l.layer_id)),
        ]
        for px, py, plids in all_interest_xy:
            if l.layer_id not in plids:
                continue
            pt = Point(px, py)
            if seg_ls.distance(pt) <= snap_tol:
                proj_d = float(seg_ls.project(pt))
                nd = _get_node(px, py, l.layer_id)
                t_splits.append((proj_d, nd))
        t_splits.sort(key=lambda item: item[0])
        for k in range(len(t_splits) - 1):
            d0, n0 = t_splits[k]
            d1, n1 = t_splits[k + 1]
            if n0 != n1:
                _add_edge(n0, n1, max(0.0, d1 - d0))

    for a in arcs:
        als = arc_to_linestring(a)
        coords = list(als.coords)
        for k in range(len(coords) - 1):
            x0, y0 = coords[k]
            x1, y1 = coords[k + 1]
            n0 = _get_node(x0, y0, a.layer_id)
            n1 = _get_node(x1, y1, a.layer_id)
            _add_edge(n0, n1, math.hypot(x1 - x0, y1 - y0))

    # Run Dijkstra from each anchor group
    m = len(anchor_pts)
    dist_mat = [[float("inf")] * m for _ in range(m)]
    for src_i in range(m):
        d_arr = [float("inf")] * len(nodes)
        pq: list[tuple[float, int]] = []
        for start_n in anchor_node_groups[src_i]:
            d_arr[start_n] = 0.0
            heapq.heappush(pq, (0.0, start_n))
        while pq:
            cd, u = heapq.heappop(pq)
            if cd > d_arr[u] + 1e-6:
                continue
            for v, w in adj[u]:
                nd = cd + w
                if nd < d_arr[v] - 1e-6:
                    d_arr[v] = nd
                    heapq.heappush(pq, (nd, v))
        for dst_j in range(m):
            dist_mat[src_i][dst_j] = min(d_arr[n] for n in anchor_node_groups[dst_j])
    return dist_mat


def check_esd_tvs_routing_order(
    doc: PcbDocument,
    pad_to_comp: dict[str, str],
) -> list[PiEmcIssue]:
    """Check whether interface ESD/TVS diodes are routed inline BEFORE protected ICs without long T-stubs."""
    issues: list[PiEmcIssue] = []
    if not doc.components or not doc.pads:
        return issues

    comp_pins, net_to_comps = _build_comp_net_maps(doc)

    # Identify all TVS / ESD protection components
    tvs_cids: set[str] = set()
    for cid, comp in doc.components.items():
        u_des = (comp.designator or "").strip().upper()
        u_dev = _extract_device_name(comp).upper()
        u_fp = str(comp.attrs.get("FootprintName") or "").upper()
        u_val = str(comp.attrs.get("Value") or "").upper()
        combined = f"{u_dev} {u_fp} {u_val}"
        if u_des.startswith(("TVS", "ESD")) or (
            u_des.startswith(("D", "U", "VR", "Z")) and any(kw in combined for kw in TVS_KEYWORDS)
        ):
            tvs_cids.add(cid)

    if not tvs_cids:
        return issues

    # Index pads by (comp_id, net_upper)
    pads_by_comp_unet: dict[tuple[str, str], list[PadPrimitive]] = {}
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id)
        if cid and pad.net_name:
            pads_by_comp_unet.setdefault((cid, pad.net_name.upper()), []).append(pad)

    audited_tvs_nets: set[tuple[str, str]] = set()
    for t_cid in sorted(tvs_cids):
        t_comp = doc.components[t_cid]
        t_des = (t_comp.designator or t_cid).strip()
        t_nets = sorted({n for n in comp_pins.get(t_cid, {}).values() if n and not _is_gnd_net(n)})

        for net_name in t_nets:
            unet = net_name.upper()
            if (t_cid, unet) in audited_tvs_nets:
                continue
            audited_tvs_nets.add((t_cid, unet))

            tvs_pads = pads_by_comp_unet.get((t_cid, unet), [])
            if not tvs_pads:
                continue

            # Find external connector pad and downstream protected IC (or series damping resistor feeding an IC)
            conn_candidates: list[tuple[str, PadPrimitive]] = []
            ic_candidates: list[tuple[str, PadPrimitive]] = []

            for ocid in sorted(net_to_comps.get(net_name, set())):
                if ocid == t_cid or ocid in tvs_cids:
                    continue
                ocomp = doc.components.get(ocid)
                if ocomp is None:
                    continue
                odes = (ocomp.designator or ocid).strip()
                u_odes = odes.upper()
                u_odev = _extract_device_name(ocomp).upper()
                opads = pads_by_comp_unet.get((ocid, unet), [])
                if not opads:
                    continue

                is_conn = u_odes.startswith(CONNECTOR_DES_PREFIXES) or any(
                    kw in u_odev for kw in CONNECTOR_DEV_KEYWORDS
                )
                if is_conn:
                    conn_candidates.append((odes, opads[0]))
                    continue

                if u_odes.startswith(("U", "IC", "MOD")) and len(comp_pins.get(ocid, {})) >= 5:
                    ic_candidates.append((odes, opads[0]))
                    continue

                # Also follow a 2-pin series resistor/ferrite bead/AC-coupling cap leading into an IC
                if u_odes.startswith(("R", "FB", "C", "L")) and len(comp_pins.get(ocid, {})) == 2:
                    other_nets = [n for n in comp_pins[ocid].values() if n and n.upper() != unet and not _is_gnd_net(n)]
                    if other_nets:
                        downstream = net_to_comps.get(other_nets[0], set()) - {ocid}
                        has_ic_downstream = any(
                            dc in doc.components
                            and (doc.components[dc].designator or "").upper().startswith(("U", "IC", "MOD"))
                            and len(comp_pins.get(dc, {})) >= 5
                            for dc in downstream
                        )
                        if has_ic_downstream:
                            ic_candidates.append((odes, opads[0]))

            if not conn_candidates or not ic_candidates:
                continue

            conn_des, conn_pad = conn_candidates[0]
            ic_des, ic_pad = ic_candidates[0]
            tvs_pad = tvs_pads[0]

            anchors = [
                (conn_pad.center_x, conn_pad.center_y, 12 if conn_pad.hole else conn_pad.layer_id),
                (tvs_pad.center_x, tvs_pad.center_y, 12 if tvs_pad.hole else tvs_pad.layer_id),
                (ic_pad.center_x, ic_pad.center_y, 12 if ic_pad.hole else ic_pad.layer_id),
            ]
            dmat = _shortest_path_on_net_copper(doc, net_name, anchors)
            d_conn_tvs = dmat[0][1]
            d_conn_ic = dmat[0][2]
            d_tvs_ic = dmat[1][2]
            if not (math.isfinite(d_conn_tvs) and math.isfinite(d_conn_ic) and math.isfinite(d_tvs_ic)):
                continue

            # Closed-form tree T-branch stub length & branch-point distance from connector
            stub_len_mil = max(0.0, 0.5 * (d_conn_tvs + d_tvs_ic - d_conn_ic))
            d_conn_to_junction = max(0.0, d_conn_tvs - stub_len_mil)

            # Violation 1: Connector trace reaches the protected IC BEFORE branching/continuing to TVS!
            if d_conn_tvs > d_conn_ic + 25.0 and d_conn_to_junction >= d_conn_ic - 12.0:
                issues.append(
                    PiEmcIssue(
                        code="ESD_TVS_ORDER_BYPASSED",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="emc_esd",
                        message=(
                            f"ESD 防护顺序颠倒：接口 {conn_des} 在网络 '{net_name}' 上的走线先到达被保护端 {ic_des} "
                            f"(路径 {d_conn_ic:.0f} mil)，随后才绕到 TVS {t_des} (路径 {d_conn_tvs:.0f} mil)！"
                            f"静电浪涌将直接冲击芯片引脚，必须改为 '{conn_des} → {t_des} (穿心经过焊盘) → {ic_des}'"
                        ),
                        designators=[conn_des, t_des, ic_des],
                        net_name=net_name,
                        location_mil=(round(tvs_pad.center_x, 1), round(tvs_pad.center_y, 1)),
                        metrics={
                            "conn_to_ic_mil": round(d_conn_ic, 1),
                            "conn_to_tvs_mil": round(d_conn_tvs, 1),
                            "tvs_stub_mil": round(stub_len_mil, 1),
                        },
                    )
                )
            # Violation 2: TVS placed on a long T-branch stub (> 60 mil / 1.5 mm) instead of inline pass-through
            elif stub_len_mil > 60.0:
                stub_mm = stub_len_mil * MIL_TO_MM
                est_l_nh = round(stub_mm * 0.8, 2)
                sev = "CRITICAL" if stub_len_mil > 130.0 else "WARNING"
                issues.append(
                    PiEmcIssue(
                        code="ESD_TVS_LONG_STUB",
                        severity=sev,
                        confidence="CONFIRMED",
                        category="emc_esd",
                        message=(
                            f"ESD 防护分叉支路过长：TVS {t_des} 在网络 '{net_name}' 上并非穿心式走线，"
                            f"而是挂在长 {stub_len_mil:.0f} mil ({stub_mm:.2f} mm, 寄生电感约 {est_l_nh} nH) 的 T 型分支上，"
                            f"1ns 级静电尖峰下会产生显著残压 $V = L \\cdot \\mathrm{{d}}i/\\mathrm{{d}}t$，建议主干走线直接穿心压过 {t_des} 焊盘"
                        ),
                        designators=[conn_des, t_des, ic_des],
                        net_name=net_name,
                        location_mil=(round(tvs_pad.center_x, 1), round(tvs_pad.center_y, 1)),
                        metrics={
                            "tvs_stub_mil": round(stub_len_mil, 1),
                            "tvs_stub_mm": round(stub_mm, 2),
                            "est_stub_inductance_nh": est_l_nh,
                            "conn_to_tvs_mil": round(d_conn_tvs, 1),
                            "conn_to_ic_mil": round(d_conn_ic, 1),
                        },
                    )
                )
    return issues


# ---------------------------------------------------------------------------
# 4. EMC: Board-Edge High-Speed / RF Radiation & Edge GND Shielding Fence
# ---------------------------------------------------------------------------
def _collect_high_speed_or_rf_nets(doc: PcbDocument) -> set[str]:
    """Identify candidate RF, crystal, clock, and high-speed differential nets for board-edge EMC audit."""
    targets: set[str] = set()

    # 1. Discovered high-frequency RF chains
    chains = discover_rf_chains(doc, max_hops=6)
    for ch in chains.get("chains") or []:
        if ch.get("chain_category") == "rf_high_freq":
            for raw_n in ch.get("nets") or []:
                n = str(raw_n.get("net_name") or "") if isinstance(raw_n, dict) else str(raw_n or "")
                if n and not _is_gnd_net(n) and not _is_power_net(n):
                    targets.add(n)

    # 2. Crystal nets (X* / Y*)
    comp_pins, _ = _build_comp_net_maps(doc)
    for cid, comp in doc.components.items():
        u_des = (comp.designator or "").strip().upper()
        u_dev = _extract_device_name(comp).upper()
        if u_des.startswith(("X", "Y")) or any(k in u_dev for k in ("XTAL", "CRYSTAL", "OSC")):
            for n in comp_pins.get(cid, {}).values():
                if n and not _is_gnd_net(n) and not _is_power_net(n):
                    targets.add(n)

    # 3. Explicitly named RF / Clock / High-Speed Differential nets (excluding static DC control GPIOs like WIFI_REG_ON_H!)
    hs_keywords = ("RF", "ANT", "WIFI", "BLE", "LORA", "GNSS", "GPS", "50R", "CLK", "USB_D", "USB-D", "UD+", "UD-", "D+", "D-", "HDMI", "MIPI", "PCIE", "LVDS", "MDI")
    dc_gpio_tokens = (
        "REG_ON",
        "_ON_",
        "_EN",
        "EN_",
        "_RST",
        "RESET",
        "WAKE",
        "_DET",
        "_INT",
        "_IRQ",
        "_HPD",
        "_CEC",
        "_PWR",
        "BUSY",
        "_LED",
        "_SEL",
        "_ID",
        "VBUS",
    )
    all_routed = {l.net_name for l in doc.lines.values() if l.net_name} | {a.net_name for a in doc.arcs.values() if a.net_name}
    for n in all_routed:
        u = n.upper()
        if _is_gnd_net(u) or _is_power_net(u):
            continue
        if any(tok in u for tok in dc_gpio_tokens) or u.endswith(("_H", "_L")):
            continue
        if u in ("D+", "D-", "DP", "DM", "DP1", "DN1", "DP2", "DN2") or any(k in u for k in hs_keywords):
            targets.add(n)
    return targets


def check_board_edge_radiation(
    doc: PcbDocument,
    target_nets: set[str] | None = None,
    edge_threshold_mil: float = 45.0,
) -> list[PiEmcIssue]:
    """Check whether RF / high-speed / clock traces run close to the PCB edge without an outer GND via fence."""
    issues: list[PiEmcIssue] = []
    if not doc.board_outline:
        return issues

    outline_segs = [
        LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        for ln in doc.board_outline
        if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 1.0
    ]
    if not outline_segs:
        return issues
    outline_geom = unary_union(outline_segs)

    nets_to_check = target_nets if target_nets is not None else _collect_high_speed_or_rf_nets(doc)
    if not nets_to_check:
        return issues
    target_unets = {n.upper(): n for n in nets_to_check if n}

    gnd_via_pts = [Point(v.center_x, v.center_y) for v in doc.vias.values() if _is_gnd_net(v.net_name)]

    # Build fanout exemption zones (85 mil radius) around edge-mounted connector/antenna pads so normal SMA/USB launches don't false-alarm!
    edge_launch_pads = [
        Point(p.center_x, p.center_y).buffer(85.0)
        for p in doc.pads.values()
        if p.net_name.upper() in target_unets and outline_geom.distance(Point(p.center_x, p.center_y)) <= 70.0
    ]
    exempt_zone = unary_union(edge_launch_pads) if edge_launch_pads else Polygon()

    for ln in doc.lines.values():
        unet = ln.net_name.upper()
        if unet not in target_unets:
            continue
        raw_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        if raw_ls.length < 25.0:
            continue
        trimmed = raw_ls.difference(exempt_zone) if not exempt_zone.is_empty else raw_ls
        if trimmed.is_empty:
            continue
        sub_segs = list(trimmed.geoms) if isinstance(trimmed, MultiLineString) else ([trimmed] if isinstance(trimmed, LineString) else [])
        for seg in sub_segs:
            if seg.length < 25.0:
                continue
            center_to_edge_mil = float(seg.distance(outline_geom))
            edge_clearance_mil = max(0.0, center_to_edge_mil - ln.width / 2.0)
            if edge_clearance_mil >= edge_threshold_mil:
                continue

            # Sample along the near-edge segment to check if an outer GND via fence shields it from the board edge
            n_samples = max(2, int(seg.length / 70.0) + 1)
            shielded = 0
            for k in range(n_samples):
                pt = seg.interpolate((k / max(n_samples - 1, 1)) * seg.length)
                d_pt_edge = float(outline_geom.distance(pt))
                edge_pt = nearest_points(outline_geom, pt)[0]
                has_outer_gnd_via = any(
                    vp.distance(edge_pt) < d_pt_edge + 4.0 and vp.distance(pt) <= 95.0
                    for vp in gnd_via_pts
                )
                if has_outer_gnd_via:
                    shielded += 1

            fence_cov_pct = (shielded / n_samples) * 100.0
            if fence_cov_pct >= 65.0 and edge_clearance_mil >= 18.0:
                continue

            mid_pt = seg.interpolate(0.5 * seg.length)
            # Space needed to fit a 0.3/0.5mm (19.685 mil) via between 8 mil board margin and 6 mil trace clearance: ~33.7 mil
            can_fit_fence = edge_clearance_mil >= 33.5
            sev = "CRITICAL" if edge_clearance_mil < 20.0 else "WARNING"
            issues.append(
                PiEmcIssue(
                    code="BOARD_EDGE_RADIATION_NO_FENCE",
                    severity=sev,
                    confidence="CONFIRMED",
                    category="emc_edge",
                    message=(
                        f"板边边缘辐射风险：高频/高速走线 '{ln.net_name}' (线段 {ln.id}, 长 {seg.length:.0f} mil) "
                        f"距 PCB 板框边缘仅 {edge_clearance_mil:.1f} mil ({edge_clearance_mil * MIL_TO_MM:.2f} mm < {edge_threshold_mil:.0f} mil)，"
                        f"且外侧缺少 GND 屏蔽过孔栅栏 (当前遮挡率 {fence_cov_pct:.0f}%)，易产生边缘杂散辐射与 ESD 耦合"
                        + ("（空间充足，可由 fixer 自动补打板边屏蔽地孔）" if can_fit_fence else "（距板边过近无法塞下过孔，建议向板内平移走线）")
                    ),
                    net_name=ln.net_name,
                    location_mil=(round(mid_pt.x, 1), round(mid_pt.y, 1)),
                    metrics={
                        "line_id": ln.id,
                        "edge_clearance_mil": round(edge_clearance_mil, 2),
                        "center_to_edge_mil": round(center_to_edge_mil, 2),
                        "exposed_length_mil": round(seg.length, 1),
                        "fence_coverage_pct": round(fence_cov_pct, 1),
                        "can_auto_place_fence": can_fit_fence,
                    },
                )
            )
    return issues
