"""Four deterministic v4.5 High-Speed & PCB Craftsmanship Layout Quality Rules.

Clean-room zero-hallucination geometric audit rules returning `CadDfmIssue` objects:
1. `COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER` — trace-to-trace (LINE+ARC) & copper POUR/FILL
   acute acid-trap corners (`< 85°`, WARNING) and RF/high-speed 90° bends (`88°..92°`, INFO),
   exempting intentional collinear-plus-perpendicular T-junctions.
2. `SAME_LAYER_ACUTE_PAD_EXIT_OR_BRIDGE` — sharp acute oblique trace exits (`< 38°`,
   allowing standard 45°/90° exits) off rotated rectangular/oval SMD pad edges/corners, plus
   direct solder-bridge ties across narrow gaps between adjacent fine-pitch (`<= 35 mil`)
   same-net IC pads.
3. `HS_GROUP_LAYER_SYNC_VIOLATION` — differential pair & coupled high-speed bus layer
   distribution mismatch (`> 25%`) or unsynchronized single-ended vias (`> 150 mil`, exempting
   verified USB Type-C receptacle escape within `120 mil`).
4. `KELVIN_FOUR_WIRE_ASYMMETRY` — low-ohm current-sense shunt (`0 < R <= 0.5 Ω`) Kelvin sense
   routing audit flagging downstream power-bus tapping (`> 40 mil`) or length asymmetry (`> 2.5x`).
"""

from __future__ import annotations

import heapq
import math
import re
from collections import defaultdict
from typing import TYPE_CHECKING, Any
from shapely.geometry import Point, Polygon
from rf_pilot.eprj3.geometry import is_ground_net_name, pad_to_geometry
from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, ViaPrimitive
from .analog_dfm_audit import _build_pad_to_comp, _classify_role, _comp_text_upper
from .pi_emc import _is_power_net
from .rf_chain import _build_comp_net_maps
from .rlc_audit import is_component_dnp, parse_resistance_ohm
from .layout_quality_geom import (
    _DIFF_SUFFIXES,
    _DIFF_HS_PREFIX_RE,
    _SPI_SIG_RE,
    _TYPEC_KW_RE,
    _SHUNT_KW_RE,
    _MILLIOHM_RE,
    _SENSE_IC_RE,
    _SENSE_NET_RE,
    _make_issue,
    check_copper_acute_or_right_angle_corners,
    check_same_layer_acute_pad_exit_or_bridge,
)

if TYPE_CHECKING:
    from .cad_dfm_rules import CadDfmIssue

__all__ = [
    "check_copper_acute_or_right_angle_corners",
    "check_same_layer_acute_pad_exit_or_bridge",
    "check_hs_group_layer_sync",
    "check_kelvin_four_wire_asymmetry",
    "run_v45_layout_quality_audit",
]


def _discover_hs_sync_groups(
    routed_nets: dict[str, str],
) -> list[tuple[str, str, list[str]]]:
    """Discover differential pairs and coupled UART/SPI groups -> `(group_name, group_type, [net_names])`."""
    groups: list[tuple[str, str, list[str]]] = []
    used_diff: set[str] = set()

    # 1. Differential pairs (USB, ETH, CAN, RS485, HDMI, MIPI, PCIE, LVDS, DP/DM)
    for u_name in sorted(routed_nets):
        if u_name in used_diff or is_ground_net_name(u_name) or _is_power_net(u_name):
            continue
        if u_name == "DP" and "DM" in routed_nets and "DM" not in used_diff:
            used_diff.update({"DP", "DM"})
            groups.append(("USB_DP_DM", "diff_pair", [routed_nets["DP"], routed_nets["DM"]]))
            continue
        for sp, sn in _DIFF_SUFFIXES:
            if not u_name.endswith(sp) or len(u_name) < len(sp):
                continue
            prefix = u_name[: -len(sp)]
            if sp == "_H" and not re.match(r"^(?:CAN\d*|RS485\d*|LIN\d*)$", prefix):
                continue
            if sp == "_A" and not re.match(r"^(?:RS485\d*|485\d*|MODBUS\d*)$", prefix):
                continue
            if sp in ("_P", "+", "_A", "_H") and not _DIFF_HS_PREFIX_RE.match(prefix):
                continue
            if sp == "D+" and prefix and not _DIFF_HS_PREFIX_RE.match(prefix):
                continue
            cand_n = prefix + sn
            if cand_n in routed_nets and cand_n != u_name and cand_n not in used_diff:
                used_diff.update({u_name, cand_n})
                gname = prefix.rstrip("_") or f"{u_name}_{cand_n}"
                groups.append((gname, "diff_pair", [routed_nets[u_name], routed_nets[cand_n]]))
                break
        if u_name not in used_diff:
            # Handle bare CANH/CANL or RS485A/RS485B
            for pa, pb in (("CANH", "CANL"), ("RS485A", "RS485B")):
                if u_name.endswith(pa):
                    cand = u_name[: -len(pa)] + pb
                    if cand in routed_nets and cand not in used_diff:
                        used_diff.update({u_name, cand})
                        groups.append((u_name[: -len(pa)] + pa[:-1], "diff_pair", [routed_nets[u_name], routed_nets[cand]]))
                        break

    # 2. Synchronous SPI/QSPI CLK/MOSI/MISO groups (low-speed async UART excluded to avoid non-HS noise)
    spi_buckets: dict[str, dict[str, str]] = defaultdict(dict)
    for u_name in sorted(routed_nets):
        if u_name in used_diff or is_ground_net_name(u_name) or _is_power_net(u_name):
            continue
        m = _SPI_SIG_RE.match(u_name)
        if not m:
            continue
        pfx = (m.group(1) or "SPI").upper()
        sig = "CLK" if m.group(2).upper() in ("CLK", "SCLK", "SCK") else m.group(2).upper()
        spi_buckets[pfx].setdefault(sig, routed_nets[u_name])
    for pfx, smap in sorted(spi_buckets.items()):
        if len(smap) >= 2 and ("CLK" in smap or ("MOSI" in smap and "MISO" in smap)):
            groups.append((f"{pfx}_BUS", "spi_group", [smap[k] for k in sorted(smap)]))

    return groups


def _collect_typec_pad_points(doc: PcbDocument, pad_to_comp: dict[str, str]) -> list[tuple[float, float]]:
    """Collect coordinates of all pads belonging to verified USB Type-C receptacles."""
    comp_pads: dict[str, list[PadPrimitive]] = defaultdict(list)
    for pad in doc.pads.values():
        cid = pad_to_comp.get(pad.id, "")
        if cid:
            comp_pads[cid].append(pad)

    pts: list[tuple[float, float]] = []
    for cid, comp in doc.components.items():
        cpads = comp_pads.get(cid, [])
        text = f"{comp.designator} {_comp_text_upper(comp)}"
        pnums = {str(p.num).strip().upper() for p in cpads}
        is_typec = bool(_TYPEC_KW_RE.search(text)) or (
            len(cpads) >= 12 and {"A6", "B6", "A7", "B7"}.issubset(pnums)
        )
        if is_typec:
            for p in cpads:
                pts.append((p.center_x, p.center_y))
    return pts


def check_hs_group_layer_sync(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> list[CadDfmIssue]:
    """Audit coupled high-speed groups for >25% layer mismatch or unsynchronized vias (>150 mil)."""
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    if pad_to_comp is None:
        pad_to_comp, _ = _build_pad_to_comp(doc)

    # Fast pre-discovery: collect unique named copper nets BEFORE measuring per-line lengths!
    cand_nets: dict[str, str] = {}
    for ln in doc.lines.values():
        if ln.layer_id in cu_layers and (n := ln.net_name) and not n.startswith("$"):
            ns = n.strip()
            if ns:
                cand_nets.setdefault(ns.upper(), ns)
    for ar in doc.arcs.values():
        if ar.layer_id in cu_layers and (n := ar.net_name) and not n.startswith("$"):
            ns = n.strip()
            if ns:
                cand_nets.setdefault(ns.upper(), ns)
    cand_groups = _discover_hs_sync_groups(cand_nets)
    if not cand_groups:
        return []

    cand_u_set = {n.upper() for _, _, m_nets in cand_groups for n in m_nets}
    len_by_net_layer: dict[str, dict[int, float]] = defaultdict(lambda: defaultdict(float))
    for ln in doc.lines.values():
        if ln.layer_id in cu_layers and (n := ln.net_name) and not n.startswith("$"):
            nu = n.strip().upper()
            if nu in cand_u_set:
                len_by_net_layer[nu][ln.layer_id] += math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
    for ar in doc.arcs.values():
        if ar.layer_id in cu_layers and (n := ar.net_name) and not n.startswith("$"):
            nu = n.strip().upper()
            if nu in cand_u_set:
                len_by_net_layer[nu][ar.layer_id] += ar.length_mil

    routed_nets = {
        nu: cand_nets[nu]
        for nu, lmap in len_by_net_layer.items()
        if sum(lmap.values()) >= 15.0
    }
    groups = _discover_hs_sync_groups(routed_nets)
    if not groups:
        return []

    grp_net_u_set = {n.upper() for _, _, m_nets in groups for n in m_nets}
    vias_by_u: dict[str, list[ViaPrimitive]] = defaultdict(list)
    for v in doc.vias.values():
        if (n := (v.net_name or "").strip()) and n.upper() in grp_net_u_set:
            vias_by_u[n.upper()].append(v)

    typec_pts = _collect_typec_pad_points(doc, pad_to_comp) if vias_by_u else []

    def _is_typec_exempt(v: ViaPrimitive) -> bool:
        return any(math.hypot(v.center_x - px, v.center_y - py) <= 120.0 for px, py in typec_pts)

    issues: list[CadDfmIssue] = []
    for gname, gtype, member_nets in groups:
        member_u = [n.upper() for n in member_nets]
        layer_fracs: dict[str, dict[int, float]] = {}
        layer_pct_report: dict[str, dict[int, float]] = {}
        all_layers: set[int] = set()
        for disp, nu in zip(member_nets, member_u):
            lmap = len_by_net_layer[nu]
            tot = max(sum(lmap.values()), 1e-6)
            layer_fracs[nu] = {lid: val / tot for lid, val in lmap.items() if val > 0.5}
            layer_pct_report[disp] = {lid: round(val / tot * 100.0, 1) for lid, val in sorted(lmap.items()) if val > 0.5}
            all_layers.update(layer_fracs[nu].keys())

        max_mismatch_pct = 0.0
        for i in range(len(member_u)):
            for j in range(i + 1, len(member_u)):
                fa, fb = layer_fracs[member_u[i]], layer_fracs[member_u[j]]
                tvd = 0.5 * sum(abs(fa.get(lid, 0.0) - fb.get(lid, 0.0)) for lid in all_layers) * 100.0
                if tvd > max_mismatch_pct:
                    max_mismatch_pct = tvd

        # Check unsynchronized single-ended transition vias (> 150 mil from any partner via, Type-C 120 mil exempt)
        unsynced_vias: list[dict[str, Any]] = []
        typec_exempt_cnt = 0
        for disp, nu in zip(member_nets, member_u):
            partner_vias = [v for pu in member_u if pu != nu for v in vias_by_u.get(pu, ())]
            for v in vias_by_u.get(nu, ()):
                if _is_typec_exempt(v):
                    typec_exempt_cnt += 1
                    continue
                nearest = min(
                    (math.hypot(v.center_x - pv.center_x, v.center_y - pv.center_y) for pv in partner_vias),
                    default=float("inf"),
                )
                if nearest > 150.0:
                    unsynced_vias.append(
                        {
                            "net": disp,
                            "via_id": v.id,
                            "x": round(v.center_x, 1),
                            "y": round(v.center_y, 1),
                            "nearest_partner_via_mil": round(nearest, 1) if math.isfinite(nearest) else None,
                        }
                    )

        if max_mismatch_pct > 25.0 or unsynced_vias:
            reasons: list[str] = []
            if max_mismatch_pct > 25.0:
                reasons.append(f"同组走线层分布失配 {max_mismatch_pct:.1f}% (> 25%)")
            if unsynced_vias:
                u0 = unsynced_vias[0]
                reasons.append(
                    f"存在 {len(unsynced_vias)} 颗单端孤立换层过孔 (如 {u0['net']} @ ({u0['x']}, {u0['y']}) mil，150 mil 内无同组伴随换层孔)"
                )
            loc = (unsynced_vias[0]["x"], unsynced_vias[0]["y"]) if unsynced_vias else None
            if loc is None:
                first_ln = next((l for l in doc.lines.values() if l.net_name.strip().upper() == member_u[0]), None)
                if first_ln is not None:
                    loc = (round(0.5 * (first_ln.start_x + first_ln.end_x), 1), round(0.5 * (first_ln.start_y + first_ln.end_y), 1))
            issues.append(
                _make_issue(
                    code="HS_GROUP_LAYER_SYNC_VIOLATION",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="hs_si",
                    message=(
                        f"高速耦合组换层/同层不同步：组 {gname} ({', '.join(member_nets)}) "
                        f"{'；'.join(reasons)}，各网络层分布={layer_pct_report}；建议同步同层走线并成对布置换层过孔"
                    ),
                    net_name=member_nets[0],
                    location_mil=loc,
                    metrics={
                        "group_name": gname,
                        "group_type": gtype,
                        "nets": member_nets,
                        "layer_mismatch_pct": round(max_mismatch_pct, 2),
                        "layer_breakdown_pct": layer_pct_report,
                        "unsynced_vias": unsynced_vias[:12],
                        "typec_exempted_via_count": typec_exempt_cnt,
                    },
                )
            )
    return issues


def _parse_shunt_resistance_ohm(comp: ComponentPrimitive) -> float | None:
    raw_val = re.sub(r"\s+", "", str(comp.attrs.get("Value") or comp.attrs.get("Resistance") or "")).upper()
    if raw_val in ("0", "0R", "0Ω", "0OHM", "0.0R", "000", "0R0", "0R00"):
        return 0.0
    parsed = parse_resistance_ohm(comp)
    if parsed is not None:
        return parsed
    for key in ("Value", "Resistance", "LCSC Part Name", "Comment", "Manufacturer Part"):
        s = str(comp.attrs.get(key) or "").strip()
        if not s or s.startswith("={"):
            continue
        m = _MILLIOHM_RE.search(s)
        if m:
            return float(m.group(1)) * 1e-3
    return None


def _build_net_copper_graph(
    doc: PcbDocument,
    net_u: str,
) -> tuple[list[tuple[int, float, float]], dict[int, list[tuple[int, float, float]]]]:
    """Build node-edge trace graph for `net_u` splitting thick trunks at interior T-junctions.

    Returns `(nodes, adj)` where `nodes[i] = (layer_id, x, y)` and `adj[u]` has `(v, seg_len_mil, width_mil)`.
    """
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    nlines = [ln for ln in doc.lines.values() if ln.layer_id in cu_layers and ln.net_name.strip().upper() == net_u]
    narcs = [ar for ar in doc.arcs.values() if ar.layer_id in cu_layers and ar.net_name.strip().upper() == net_u]
    nvias = [v for v in doc.vias.values() if v.net_name.strip().upper() == net_u]

    nodes: list[tuple[int, float, float]] = []
    adj: dict[int, list[tuple[int, float, float]]] = defaultdict(list)

    def _get_node(lid: int, x: float, y: float, tol: float = 2.0) -> int:
        for idx, (nl, nx, ny) in enumerate(nodes):
            if nl == lid and math.hypot(nx - x, ny - y) <= tol:
                return idx
        idx = len(nodes)
        nodes.append((lid, x, y))
        return idx

    # Collect all endpoint points per layer to split straight trunks at interior T-junction taps
    pts_by_layer: dict[int, list[tuple[float, float]]] = defaultdict(list)
    for ln in nlines:
        pts_by_layer[ln.layer_id].extend([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
    for ar in narcs:
        pts_by_layer[ar.layer_id].extend([(ar.start_x, ar.start_y), (ar.end_x, ar.end_y)])
    for v in nvias:
        for lid in cu_layers:
            pts_by_layer[lid].append((v.center_x, v.center_y))
    for p in doc.pads.values():
        if p.net_name.strip().upper() == net_u:
            for lid in (cu_layers if p.layer_id == 12 else {p.layer_id}):
                pts_by_layer[lid].append((p.center_x, p.center_y))

    for ln in nlines:
        dx, dy = ln.end_x - ln.start_x, ln.end_y - ln.start_y
        seg_len = math.hypot(dx, dy)
        if seg_len < 0.2:
            continue
        ux, uy = dx / seg_len, dy / seg_len
        w_eff = max(ln.width, 4.0)
        splits: list[float] = [0.0, seg_len]
        lat_tol = max(0.5 * w_eff + 2.0, 4.0)
        for px, py in pts_by_layer.get(ln.layer_id, ()):
            proj = (px - ln.start_x) * ux + (py - ln.start_y) * uy
            if 2.0 < proj < seg_len - 2.0:
                lat = abs((px - ln.start_x) * (-uy) + (py - ln.start_y) * ux)
                if lat <= lat_tol:
                    splits.append(proj)
        splits.sort()
        dedup_s = [splits[0]]
        for sv in splits[1:]:
            if sv - dedup_s[-1] > 1.5:
                dedup_s.append(sv)
        if seg_len - dedup_s[-1] > 0.5:
            dedup_s.append(seg_len)
        for k in range(len(dedup_s) - 1):
            s0, s1 = dedup_s[k], dedup_s[k + 1]
            u = _get_node(ln.layer_id, ln.start_x + ux * s0, ln.start_y + uy * s0)
            v = _get_node(ln.layer_id, ln.start_x + ux * s1, ln.start_y + uy * s1)
            if u != v:
                d_sub = s1 - s0
                adj[u].append((v, d_sub, w_eff))
                adj[v].append((u, d_sub, w_eff))

    for ar in narcs:
        alen = ar.length_mil
        if alen < 0.2:
            continue
        u = _get_node(ar.layer_id, ar.start_x, ar.start_y)
        v = _get_node(ar.layer_id, ar.end_x, ar.end_y)
        w_eff = max(ar.width, 4.0)
        if u != v:
            adj[u].append((v, alen, w_eff))
            adj[v].append((u, alen, w_eff))

    # Connect vias vertically across copper layers
    for v in nvias:
        v_nodes = [
            idx
            for idx, (_lid, nx, ny) in enumerate(nodes)
            if math.hypot(nx - v.center_x, ny - v.center_y) <= max(v.via_diameter * 0.5 + 2.0, 12.0)
        ]
        for i in range(len(v_nodes)):
            for j in range(i + 1, len(v_nodes)):
                adj[v_nodes[i]].append((v_nodes[j], 0.5, 10.0))
                adj[v_nodes[j]].append((v_nodes[i], 0.5, 10.0))

    return nodes, adj


def _trace_kelvin_path_metrics(
    doc: PcbDocument,
    net_u: str,
    shunt_pad: PadPrimitive,
    sense_pads: list[PadPrimitive],
) -> tuple[float, float] | None:
    """Return `(total_path_len_mil, downstream_power_tap_mil)` from `shunt_pad` to nearest `sense_pads`."""
    nodes, adj = _build_net_copper_graph(doc, net_u)
    if not nodes:
        return None
    sp_geom = pad_to_geometry(shunt_pad).buffer(4.0)
    src_nodes = [
        i for i, (lid, x, y) in enumerate(nodes)
        if (shunt_pad.layer_id in (lid, 12)) and sp_geom.contains(Point(x, y))
    ]
    if not src_nodes:
        # Fallback: nearest node on compatible layer within 25 mil
        cands = [
            (math.hypot(x - shunt_pad.center_x, y - shunt_pad.center_y), i)
            for i, (lid, x, y) in enumerate(nodes)
            if shunt_pad.layer_id in (lid, 12)
        ]
        cands = [c for c in cands if c[0] <= 25.0]
        if not cands:
            return None
        src_nodes = [min(cands)[1]]

    dst_nodes: set[int] = set()
    for tp in sense_pads:
        tg = pad_to_geometry(tp).buffer(4.0)
        matched = [
            i for i, (lid, x, y) in enumerate(nodes)
            if (tp.layer_id in (lid, 12)) and tg.contains(Point(x, y))
        ]
        if not matched:
            cands = [
                (math.hypot(x - tp.center_x, y - tp.center_y), i)
                for i, (lid, x, y) in enumerate(nodes)
                if tp.layer_id in (lid, 12)
            ]
            cands = [c for c in cands if c[0] <= 25.0]
            if cands:
                matched = [min(cands)[1]]
        dst_nodes.update(matched)
    if not dst_nodes:
        return None

    # Dijkstra shortest copper path from shunt pad to sense IC pad
    dist: dict[int, float] = {}
    prev: dict[int, tuple[int, float, float]] = {}
    pq: list[tuple[float, int]] = []
    for s in src_nodes:
        dist[s] = 0.0
        heapq.heappush(pq, (0.0, s))

    hit_dst: int | None = None
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float("inf")) + 1e-9:
            continue
        if u in dst_nodes:
            hit_dst = u
            break
        for v, w_len, tr_w in adj.get(u, ()):
            nd = d + w_len
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = (u, w_len, tr_w)
                heapq.heappush(pq, (nd, v))

    if hit_dst is None:
        return None

    # Reconstruct path edges `[(u, v, seg_len, width_mil), ...]` from shunt_pad -> sense_pad
    edges: list[tuple[int, int, float, float]] = []
    cur = hit_dst
    while cur in prev:
        pu, slen, tr_w = prev[cur]
        edges.append((pu, cur, slen, tr_w))
        cur = pu
    edges.reverse()
    if not edges:
        return (0.0, 0.0)

    total_len = sum(e[2] for e in edges)
    widths = [e[3] for e in edges if e[2] >= 1.5]
    min_sense_w = min(widths) if widths else 8.0

    # Measure prefix length spent on thick shared high-current power trunk before tapping off to sense trace
    tap_offset = 0.0
    cum_len = 0.0
    for idx_e, (u_idx, v_idx, slen, tr_w) in enumerate(edges):
        is_thick_bus = tr_w >= 25.0 or (tr_w >= 18.0 and tr_w >= 1.5 * min_sense_w)
        if not is_thick_bus:
            break
        cum_len += slen
        next_v = edges[idx_e + 1][1] if idx_e + 1 < len(edges) else -1
        has_continuing_thick_branch = any(
            nb != u_idx and nb != next_v and nb_w >= 25.0
            for nb, _nb_l, nb_w in adj.get(v_idx, ())
        )
        narrows_later = any(e2[3] <= 0.7 * tr_w for e2 in edges[idx_e + 1 :])
        if has_continuing_thick_branch or narrows_later:
            tap_offset = cum_len
    return round(total_len, 2), round(tap_offset, 2)


def check_kelvin_four_wire_asymmetry(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> list[CadDfmIssue]:
    """Audit low-ohm current-sense shunts (`0 < R <= 0.5 Ω`) for downstream bus tapping or Kelvin asymmetry."""
    if not doc.components or not doc.pads:
        return []
    # Fast pre-filter before building full-board net maps (saves ~90ms on 1,000-part motherboards with 0 shunts!)
    shunt_cands: list[tuple[str, ComponentPrimitive, float | None]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        des = (comp.designator or cid).strip()
        text_all = f"{des} {_comp_text_upper(comp)} {comp.attrs.get('Comment') or ''}"
        kw_match = bool(_SHUNT_KW_RE.search(text_all))
        if not (kw_match or re.match(r"^R(?:SENSE|\d|_)", des.upper())):
            continue
        r_ohm = _parse_shunt_resistance_ohm(comp)
        if r_ohm is not None and r_ohm == 0.0:
            continue
        if (r_ohm is not None and 0.0 < r_ohm <= 0.5) or (kw_match and (r_ohm is None or 0.0 < r_ohm <= 0.5)):
            shunt_cands.append((cid, comp, r_ohm))
    if not shunt_cands:
        return []

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    if pad_to_comp is None:
        pad_to_comp, comp_pads_map = _build_pad_to_comp(doc)
    else:
        comp_pads_map: dict[str, list[PadPrimitive]] = defaultdict(list)
        for p in doc.pads.values():
            cid = pad_to_comp.get(p.id, "")
            if cid:
                comp_pads_map[cid].append(p)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}

    issues: list[CadDfmIssue] = []
    for cid, comp, r_ohm in shunt_cands:
        des = (comp.designator or cid).strip()
        is_res = roles.get(cid) == "resistor" or bool(re.match(r"^R(?:SENSE|\d|_)", des.upper()))
        if not is_res:
            continue

        spads = [p for p in comp_pads_map.get(cid, []) if (p.net_name or "").strip()]
        by_net: dict[str, list[PadPrimitive]] = defaultdict(list)
        for p in spads:
            by_net[p.net_name.strip().upper()].append(p)
        if len(by_net) != 2:
            continue
        net_u_a, net_u_b = sorted(by_net.keys())
        pad_a, pad_b = by_net[net_u_a][0], by_net[net_u_b][0]
        net_a, net_b = pad_a.net_name.strip(), pad_b.net_name.strip()

        # Find sense destination pads on net_a and net_b (shared sense IC directly or via 1-hop filter resistor)
        def _sense_targets_for(target_net: str, target_u: str) -> tuple[list[PadPrimitive], set[str]]:
            targets: list[PadPrimitive] = []
            ic_cids: set[str] = set()
            for oc in net_to_comps.get(target_net, ()):
                if oc == cid or is_component_dnp(doc.components[oc]):
                    continue
                ocomp = doc.components[oc]
                otext = f"{ocomp.designator} {_comp_text_upper(ocomp)}"
                if roles.get(oc) in ("ic", "mcu_soc") or _SENSE_IC_RE.search(otext):
                    ic_cids.add(oc)
                    targets.extend(p for p in comp_pads_map.get(oc, []) if p.net_name.strip().upper() == target_u)
                elif roles.get(oc) == "resistor":
                    # Check 1-hop series sense filter resistor leading to a sense IC
                    other_nets = [n for n in comp_pins.get(oc, {}).values() if n and n.strip().upper() != target_u]
                    for onet in other_nets:
                        for ic2 in net_to_comps.get(onet, ()):
                            if ic2 not in (cid, oc) and not is_component_dnp(doc.components[ic2]):
                                ic2_text = f"{doc.components[ic2].designator} {_comp_text_upper(doc.components[ic2])}"
                                if roles.get(ic2) in ("ic", "mcu_soc") or _SENSE_IC_RE.search(ic2_text):
                                    ic_cids.add(ic2)
                                    targets.extend(p for p in comp_pads_map.get(oc, []) if p.net_name.strip().upper() == target_u)
            return targets, ic_cids

        tgts_a, ics_a = _sense_targets_for(net_a, net_u_a)
        tgts_b, ics_b = _sense_targets_for(net_b, net_u_b)
        shared_ics = ics_a & ics_b
        has_sense_naming = bool(_SENSE_NET_RE.search(net_a) or _SENSE_NET_RE.search(net_b))
        if not shared_ics and not (has_sense_naming and tgts_a and tgts_b):
            continue

        # Prefer pads belonging to shared sense IC(s) when present
        if shared_ics:
            s_a = [p for p in tgts_a if pad_to_comp.get(p.id, "") in shared_ics] or tgts_a
            s_b = [p for p in tgts_b if pad_to_comp.get(p.id, "") in shared_ics] or tgts_b
        else:
            s_a, s_b = tgts_a, tgts_b
        if not s_a or not s_b:
            continue

        # Evaluate all same-net shunt pads (supports 4-terminal Kelvin shunts with dedicated sense pads)
        cands_a = [m for p_s in by_net[net_u_a] if (m := _trace_kelvin_path_metrics(doc, net_u_a, p_s, s_a)) is not None]
        cands_b = [m for p_s in by_net[net_u_b] if (m := _trace_kelvin_path_metrics(doc, net_u_b, p_s, s_b)) is not None]
        met_a = min(cands_a, key=lambda t: (t[1], t[0])) if cands_a else None
        met_b = min(cands_b, key=lambda t: (t[1], t[0])) if cands_b else None
        if met_a is None or met_b is None:
            continue

        len_a, tap_a = met_a
        len_b, tap_b = met_b
        lo_len, hi_len = min(len_a, len_b), max(len_a, len_b)
        ratio = hi_len / max(lo_len, 1.0)
        max_tap = max(tap_a, tap_b)

        reasons: list[str] = []
        if max_tap > 40.0:
            reasons.append(f"采样线自粗大电流母线外延 {max_tap:.1f} mil (> 40 mil) 处才分叉引出，串入大电流铜箔压降误差")
        if (lo_len >= 15.0 or hi_len >= 60.0) and ratio > 2.5:
            reasons.append(f"双端采样路径长度严重失衡 ({len_a:.1f} vs {len_b:.1f} mil, 比值 {ratio:.2f}x > 2.5x)")

        if reasons:
            ic_des = sorted({doc.components[ic].designator or ic for ic in (shared_ics or (ics_a | ics_b)) if ic in doc.components})
            r_label = f"{r_ohm * 1e3:.1f}mΩ" if r_ohm is not None else "low-Ω"
            issues.append(
                _make_issue(
                    code="KELVIN_FOUR_WIRE_ASYMMETRY",
                    severity="WARNING",
                    confidence="CONFIRMED",
                    category="analog_precision",
                    message=(
                        f"电流采样电阻四线开尔文 (Kelvin) 走线不对称：分流电阻 {des} ({r_label}, "
                        f"网络 '{net_a}'/'{net_b}' -> {', '.join(ic_des) or 'Sense'}) "
                        f"{'；'.join(reasons)}；建议直接从分流电阻内侧焊盘对称引出差分采样线直连检流芯片"
                    ),
                    designators=[des] + ic_des[:4],
                    net_name=net_a,
                    location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={
                        "shunt_designator": des,
                        "resistance_ohm": r_ohm,
                        "sense_ics": ic_des,
                        "net_a": net_a,
                        "net_b": net_b,
                        "path_len_a_mil": len_a,
                        "path_len_b_mil": len_b,
                        "length_ratio": round(ratio, 2),
                        "tap_offset_a_mil": tap_a,
                        "tap_offset_b_mil": tap_b,
                    },
                )
            )
    return issues


def run_v45_layout_quality_audit(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
    board_poly: Polygon | None = None,
) -> list[CadDfmIssue]:
    """Run all 4 deterministic v4.5 high-speed & craftsmanship layout quality rules."""
    _ = board_poly  # Reserved for board-edge extensions & uniform audit hook signature
    if pad_to_comp is None:
        pad_to_comp, _ = _build_pad_to_comp(doc)
    return (
        check_copper_acute_or_right_angle_corners(doc)
        + check_same_layer_acute_pad_exit_or_bridge(doc, pad_to_comp=pad_to_comp)
        + check_hs_group_layer_sync(doc, pad_to_comp=pad_to_comp)
        + check_kelvin_four_wire_asymmetry(doc, pad_to_comp=pad_to_comp)
    )


__all__ = [
    "check_copper_acute_or_right_angle_corners",
    "check_hs_group_layer_sync",
    "check_kelvin_four_wire_asymmetry",
    "check_same_layer_acute_pad_exit_or_bridge",
    "run_v45_layout_quality_audit",
]
