"""Exact Complex MNA Frequency-Domain Bode Simulator & Optional SPICE Bridge (`simulate_circuit_bode`).

Pure-Python + NumPy + Pillow frequency-domain circuit simulator requiring ZERO matplotlib or scipy:
1. Auto-extracts passive LC/RC/RLC filter chains AND active op-amp stages (single-pole finite-GBW
   open-loop gain model `A(s) = A0 / (1 + s / wp)`) directly from EasyEDA Pro `.epcb2`/`.epru`/`.eprj3`
   projects, OR simulates explicit user-supplied netlists (`R`, `L`, `C`, `OPAMP`).
2. Supports instant `value_overrides` / `modified_netlist` Before-vs-After Bode comparisons.
3. Generates crisp dual-panel Magnitude + Phase plots in BOTH standalone SVG (`bode_plot.svg`)
   and 2x-supersampled Pillow PNG (`bode_plot.png`), plus standard SPICE `.cir` netlist export
   and optional auto-detected `ngspice` / `LTspice` batch execution.
"""

from __future__ import annotations

import html
import io
import json
import logging
import math
import os
import re
import shutil
import subprocess
import tempfile
from collections import defaultdict, deque
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from rf_pilot.eprj3.parser import PcbDocument, find_epcb2_files, parse_epcb2
from .pi_emc import _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role,
    is_component_dnp,
    parse_capacitance_farad,
    parse_inductance_henry,
    parse_resistance_ohm,
)

logger = logging.getLogger(__name__)

_OPAMP_SPEC_DB: tuple[tuple[str, float, float], ...] = (
    ("TL972", 12e6, 80.0), ("TL971", 12e6, 80.0), ("TL974", 12e6, 80.0),
    ("LM321", 1.0e6, 100.0), ("LM358", 1.0e6, 100.0), ("LM324", 1.2e6, 100.0), ("LM2904", 1.0e6, 100.0),
    ("NE5532", 10.0e6, 100.0), ("TL072", 3.0e6, 106.0), ("TL082", 3.0e6, 106.0),
    ("OPA2376", 5.5e6, 120.0), ("OPA376", 5.5e6, 120.0), ("OPA2134", 8.0e6, 120.0),
    ("TLV9061", 10.0e6, 110.0), ("TLV9062", 10.0e6, 110.0), ("TLV9002", 1.0e6, 100.0),
    ("HGV6001", 1.0e6, 100.0), ("MCP6001", 1.0e6, 112.0), ("MCP6002", 1.0e6, 112.0), ("MCP6022", 10.0e6, 110.0),
    ("AD8065", 145.0e6, 103.0), ("AD8605", 10.0e6, 110.0), ("OPA", 10.0e6, 110.0),
)
_OPAMP_KEYWORDS = (
    "TL972", "TL971", "TL974", "LM321", "LM358", "LM324", "LM2904", "NE5532", "HGV60",
    "TL072", "TL082", "OPA", "TLV9", "TLV2", "MCP60", "AD80", "AD86", "SGM8", "GS85", "OPAMP", "运算放大器",
)
_NON_OPAMP_EXCL = ("LM317", "AMS1117", "MP158", "TPS54", "TPS6", "SY80", "ME621", "XC620", "STM32", "ESP32", "CH340", "MAX275", "MAX268", "ADL55")


# ---------------------------------------------------------------------------
# 1. SI Value Parsing & Formatting Helpers
# ---------------------------------------------------------------------------

def parse_si_value(raw: str | float | int, elem_type: str = "R") -> float:
    """Parse numeric or SI-suffixed component value (e.g. '22pF', '470nH', '4k7', '20k', '1Meg')."""
    if isinstance(raw, (int, float)):
        return float(raw)
    s = str(raw).strip().replace("Ω", "").replace("ohm", "").replace("OHM", "").strip()
    if not s:
        raise ValueError(f"Empty value string for element type '{elem_type}'")
    et = elem_type.upper()
    try:
        return float(s)
    except ValueError:
        pass

    m_euro = re.fullmatch(r"(\d+)([pPnNuUμmMkKrR])(\d+)[fFhH]?", s)
    if m_euro:
        whole, sep, frac = m_euro.groups()
        num = float(f"{whole}.{frac}")
        if et == "R":
            return num * (1.0 if sep in "rR" else (1e3 if sep in "kK" else (1e6 if sep == "M" else 1e-3)))
        mult = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "μ": 1e-6, "m": 1e-3, "k": 1e3, "r": 1.0}
        return num * mult.get(sep.lower(), 1.0)

    m = re.fullmatch(r"([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)\s*(meg|MEG|Meg|[pPnNuUμmMkKgGrR])?\s*([fFhH])?", s)
    if not m:
        raise ValueError(f"Cannot parse SI value '{raw}' for element type '{elem_type}'")
    num, pfx, unit = float(m.group(1)), m.group(2) or "", (m.group(3) or "").upper()
    if pfx.lower() == "meg":
        return num * 1e6
    if pfx == "M":
        return num * (1e-3 if (et in ("C", "L") or unit in ("F", "H")) else 1e6)
    if pfx == "m":
        return num * 1e-3
    table = {"": 1.0, "r": 1.0, "p": 1e-12, "n": 1e-9, "u": 1e-6, "μ": 1e-6, "k": 1e3, "g": 1e9}
    return num * table[pfx.lower()]


def _format_freq_label(freq_hz: float) -> str:
    if freq_hz >= 1e9:
        return f"{freq_hz / 1e9:.3g} GHz"
    if freq_hz >= 1e6:
        return f"{freq_hz / 1e6:.3g} MHz"
    if freq_hz >= 1e3:
        return f"{freq_hz / 1e3:.3g} kHz"
    return f"{freq_hz:.3g} Hz"


def _format_freq_tick(freq_hz: float) -> str:
    if freq_hz >= 1e9:
        return f"{freq_hz / 1e9:g}G"
    if freq_hz >= 1e6:
        return f"{freq_hz / 1e6:g}M"
    if freq_hz >= 1e3:
        return f"{freq_hz / 1e3:g}k"
    return f"{freq_hz:g}"


def _spice_safe_node(net: str) -> str:
    if net == "0":
        return "0"
    cleaned = re.sub(r"[^A-Za-z0-9_]", "_", str(net).strip()) or "N_UNK"
    return f"N_{cleaned}" if cleaned[0].isdigit() else cleaned


def _lookup_opamp_specs(part_blob: str) -> tuple[float, float]:
    u = part_blob.upper()
    for key, gbw_hz, a0_db in _OPAMP_SPEC_DB:
        if key in u:
            return gbw_hz, a0_db
    return 10.0e6, 100.0


# ---------------------------------------------------------------------------
# 2. EasyEDA PCB Auto-Extraction (Mode A)
# ---------------------------------------------------------------------------

def _extract_opamp_units(doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]]) -> list[dict[str, Any]]:
    comp = doc.components[cid]
    des, dev = comp.designator or cid, _extract_device_name(comp)
    blob = f"{dev} {comp.attrs.get('LCSC Part Name', '')} {' '.join(str(t) for t in (comp.attrs.get('DeviceTags') or []))}".upper()
    pmap, pmeta = comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
    if any(k in blob for k in _NON_OPAMP_EXCL) or len(pmap) > 16:
        return []
    is_known = any(k in blob for k in _OPAMP_KEYWORDS)
    gbw_hz, a0_db = _lookup_opamp_specs(blob)
    channels: dict[str, dict[str, str]] = defaultdict(dict)

    for pnum in sorted(set(pmap.keys()) | set(pmeta.keys())):
        net = pmap.get(pnum) or pmeta.get(pnum, {}).get("net", "")
        pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
        if not net or not pname:
            continue
        for kind, pat in (
            ("n_pos", r"(?:\+IN([1-4A-D])?|IN([1-4A-D])?\+|IN\+([1-4A-D])?|IN([1-4A-D])P|NONINV([1-4A-D])?)"),
            ("n_neg", r"(?:-IN([1-4A-D])?|IN([1-4A-D])?-|IN-([1-4A-D])?|IN([1-4A-D])N|INV([1-4A-D])?)"),
            ("n_out", r"(?:V?OUT([1-4A-D])?|VO([1-4A-D])?)"),
        ):
            m = re.fullmatch(pat, pname)
            if m:
                ch = next((g for g in m.groups() if g), "")
                channels[ch][kind] = net
                break

    units = [
        {
            "type": "OPAMP", "ref": f"{des}_{ch}" if ch else des, "source_designator": des,
            "part": dev, "n_pos": pins["n_pos"], "n_neg": pins["n_neg"], "n_out": pins["n_out"],
            "gbw_hz": gbw_hz, "a0_db": a0_db,
        }
        for ch, pins in sorted(channels.items())
        if all(k in pins for k in ("n_pos", "n_neg", "n_out"))
    ]
    if not units and is_known:
        if "LM321" in blob and all(pmap.get(p) for p in ("1", "3", "4")):
            units.append({"type": "OPAMP", "ref": des, "source_designator": des, "part": dev, "n_pos": pmap["1"], "n_neg": pmap["3"], "n_out": pmap["4"], "gbw_hz": gbw_hz, "a0_db": a0_db})
        elif len(pmap) == 8 and any(k in blob for k in ("LM358", "TL972", "NE5532", "TL072", "OPA2", "TLV9062", "MCP6002")):
            for ch, (pp, pn, po) in (("1", ("3", "2", "1")), ("2", ("5", "6", "7"))):
                if all(pmap.get(p) for p in (pp, pn, po)):
                    units.append({"type": "OPAMP", "ref": f"{des}_{ch}", "source_designator": des, "part": dev, "n_pos": pmap[pp], "n_neg": pmap[pn], "n_out": pmap[po], "gbw_hz": gbw_hz, "a0_db": a0_db})
    return units


def _graph_reach(
    seeds: set[str], passives: list[dict[str, Any]], opamps: list[dict[str, Any]],
    ac_gnd_nets: set[str], *, directed: bool,
) -> set[str]:
    adj: dict[str, set[str]] = defaultdict(set)
    for el in passives:
        n1, n2 = el["n1"], el["n2"]
        if n1 not in ac_gnd_nets and n2 not in ac_gnd_nets:
            adj[n1].add(n2)
            adj[n2].add(n1)
    for op in opamps:
        if directed:
            if op["n_out"] not in ac_gnd_nets:
                for nin in (op["n_pos"], op["n_neg"]):
                    if nin not in ac_gnd_nets:
                        adj[nin].add(op["n_out"])
        else:
            nodes = [n for n in (op["n_pos"], op["n_neg"], op["n_out"]) if n not in ac_gnd_nets]
            for a in nodes:
                for b in nodes:
                    if a != b:
                        adj[a].add(b)
    visited = set(seeds) - ac_gnd_nets
    q: deque[str] = deque(visited)
    while q:
        cur = q.popleft()
        for nxt in adj.get(cur, ()):
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)
    return visited


def extract_circuit_netlist_from_pcb(
    project_path: str | Path | PcbDocument, *, input_net: str | None = None, output_net: str | None = None,
) -> dict[str, Any]:
    """Extract a simulatable passive/active AC small-signal netlist directly from an EasyEDA PCB project."""
    if isinstance(project_path, PcbDocument):
        doc, pcb_file = project_path, project_path.source_path
    else:
        p = Path(project_path).resolve()
        pcb_file = p if (p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2")) else find_epcb2_files(p.parent if p.is_file() else p)[0]
        doc = parse_epcb2(pcb_file)
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    all_passives: list[dict[str, Any]] = []
    all_opamps: list[dict[str, Any]] = []
    sig_conns: list[tuple[str, str, str]] = []
    power_source_nets: set[str] = set()

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp):
            continue
        role, des, pmap = roles[cid], comp.designator or cid, comp_pins.get(cid, {})
        if role in ("ldo", "dcdc"):
            power_source_nets.update(n for n in pmap.values() if n and _is_power_net(n))
        elif role == "connector":
            non_gnd = sorted({n for n in pmap.values() if n and not _is_gnd_net(n)})
            if len(non_gnd) == 1:
                if _is_power_net(non_gnd[0]):
                    power_source_nets.add(non_gnd[0])
                else:
                    sig_conns.append((des, _extract_device_name(comp), non_gnd[0]))
        elif role == "ic":
            all_opamps.extend(_extract_opamp_units(doc, cid, comp_pins))
        elif role in ("resistor", "capacitor", "inductor"):
            unique_nets = list(dict.fromkeys(n for _, n in sorted(pmap.items()) if n))
            if len(unique_nets) < 2:
                continue
            n1, n2 = unique_nets[0], unique_nets[1]
            if role == "resistor":
                val = parse_resistance_ohm(comp)
                if val is not None:
                    all_passives.append({"type": "R", "ref": des, "n1": n1, "n2": n2, "value": float(val)})
            elif role == "capacitor":
                val = parse_capacitance_farad(comp)
                if val is not None and val > 0:
                    all_passives.append({"type": "C", "ref": des, "n1": n1, "n2": n2, "value": float(val)})
            elif role == "inductor":
                val = parse_inductance_henry(comp)
                if val is not None and val > 0:
                    all_passives.append({"type": "L", "ref": des, "n1": n1, "n2": n2, "value": float(val)})

    protected = {n for n in (input_net, output_net) if n}
    ac_gnd_nets: set[str] = set()
    ac_grounded_rails: list[str] = []
    for net in net_to_comps:
        if not net or net in protected:
            continue
        if _is_gnd_net(net):
            ac_gnd_nets.add(net)
        elif _is_power_net(net) or net in power_source_nets:
            ac_gnd_nets.add(net)
            ac_grounded_rails.append(net)

    in_net, out_net, note = input_net, output_net, "user_specified"
    if not in_net or not out_net:
        best_pair: tuple[str, str] | None = None
        for i, (des_a, _, net_a) in enumerate(sig_conns):
            reach_a = _graph_reach({net_a}, all_passives, all_opamps, ac_gnd_nets, directed=True)
            for j, (des_b, _, net_b) in enumerate(sig_conns):
                if i == j or net_b not in reach_a:
                    continue
                reach_b = _graph_reach({net_b}, all_passives, all_opamps, ac_gnd_nets, directed=True)
                if net_a not in reach_b:
                    best_pair, note = (net_a, net_b), f"auto_directed_connectors({des_a}->{des_b})"
                    break
                if best_pair is None:
                    best_pair = (net_b, net_a) if ("OUT" in net_a.upper() and "IN" in net_b.upper()) else (net_a, net_b)
                    note = f"auto_passive_connectors({des_a}->{des_b})"
            if best_pair is not None and "directed" in note:
                break
        if best_pair:
            in_net, out_net = in_net or best_pair[0], out_net or best_pair[1]

    if not in_net or not out_net:
        series_adj: dict[str, set[str]] = defaultdict(set)
        shunt_nodes: set[str] = set()
        for el in all_passives:
            n1, n2 = el["n1"], el["n2"]
            if n1 in ac_gnd_nets and n2 not in ac_gnd_nets:
                shunt_nodes.add(n2)
            elif n2 in ac_gnd_nets and n1 not in ac_gnd_nets:
                shunt_nodes.add(n1)
            elif n1 not in ac_gnd_nets and n2 not in ac_gnd_nets:
                series_adj[n1].add(n2)
                series_adj[n2].add(n1)
        best_sc, best_ends = (-1, -1), None
        for src in sorted(series_adj):
            dist: dict[str, int] = {src: 0}
            q_b: deque[str] = deque([src])
            while q_b:
                u = q_b.popleft()
                for v in series_adj[u]:
                    if v not in dist:
                        dist[v] = dist[u] + 1
                        q_b.append(v)
            shunts_hit = sum(1 for k in dist if k in shunt_nodes)
            for dst, d in dist.items():
                if d >= 1 and (d + shunts_hit, d) > best_sc:
                    best_sc, best_ends = (d + shunts_hit, d), (src, dst)
        if best_ends:
            in_net, out_net = in_net or best_ends[0], out_net or best_ends[1]
            note = f"auto_passive_ladder({in_net}->{out_net})"

    if not in_net or not out_net:
        raise ValueError(f"Could not auto-identify input_net -> output_net in {pcb_file.name}. Pass explicit `input_net` and `output_net`.")

    active_nets = _graph_reach({in_net, out_net}, all_passives, all_opamps, ac_gnd_nets, directed=False)
    m_node = lambda n: "0" if n in ac_gnd_nets else n  # noqa: E731
    extracted = [
        {**el, "n1": m_node(el["n1"]), "n2": m_node(el["n2"])}
        for el in all_passives
        if (el["n1"] in active_nets or el["n2"] in active_nets) and m_node(el["n1"]) != m_node(el["n2"])
    ]
    extracted.extend(
        {**op, "n_pos": m_node(op["n_pos"]), "n_neg": m_node(op["n_neg"]), "n_out": m_node(op["n_out"])}
        for op in all_opamps
        if any(op[k] in active_nets for k in ("n_pos", "n_neg", "n_out"))
    )
    return {
        "pcb_file": str(pcb_file), "input_net": in_net, "output_net": out_net,
        "discovery_note": note, "ac_grounded_power_rails": sorted(set(ac_grounded_rails)), "netlist": extracted,
    }


# ---------------------------------------------------------------------------
# 3. Exact Complex MNA AC Solver & Bode Metrics
# ---------------------------------------------------------------------------

def _normalize_netlist(netlist: list[dict[str, Any]]) -> list[dict[str, Any]]:
    norm: list[dict[str, Any]] = []
    g_map = lambda n: "0" if (_is_gnd_net(n) or n == "0") else n  # noqa: E731
    for idx, raw in enumerate(netlist):
        et = str(raw.get("type") or "").strip().upper()
        ref = str(raw.get("ref") or f"{et}{idx + 1}").strip()
        if et in ("R", "L", "C"):
            val = float(parse_si_value(raw["value"], et))
            if not math.isfinite(val) or val <= 0.0:
                raise ValueError(f"Circuit element '{ref}' ({et}) must have a positive finite value, got {val!r}.")
            norm.append({
                "type": et, "ref": ref,
                "n1": g_map(str(raw["n1"]).strip()), "n2": g_map(str(raw["n2"]).strip()),
                "value": val,
            })
        elif et == "OPAMP":
            norm.append({
                "type": "OPAMP", "ref": ref,
                "n_pos": g_map(str(raw["n_pos"]).strip()), "n_neg": g_map(str(raw["n_neg"]).strip()),
                "n_out": g_map(str(raw["n_out"]).strip()),
                "gbw_hz": float(raw.get("gbw_hz") or 10.0e6), "a0_db": float(raw.get("a0_db") or 100.0),
                "part": str(raw.get("part") or "OPAMP"),
            })
        else:
            raise ValueError(f"Unsupported circuit element type '{et}' in netlist entry {raw}")
    return norm


def _apply_value_overrides(
    netlist: list[dict[str, Any]], value_overrides: dict[str, str | float],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    ov_u = {k.strip().upper(): v for k, v in value_overrides.items()}
    updated, applied = [], []
    for el in netlist:
        ec = dict(el)
        if el["ref"].upper() in ov_u and el["type"] in ("R", "L", "C"):
            nv = float(parse_si_value(ov_u[el["ref"].upper()], el["type"]))
            if not math.isfinite(nv) or nv <= 0.0:
                raise ValueError(f"Override for '{el['ref']}' ({el['type']}) must be a positive finite value, got {nv!r}.")
            applied.append({"ref": el["ref"], "type": el["type"], "old_value": el["value"], "new_value": nv})
            ec["value"] = nv
        updated.append(ec)
    return updated, applied


def _auto_frequency_bounds(netlist: list[dict[str, Any]]) -> tuple[float, float]:
    rs = [el["value"] for el in netlist if el["type"] == "R" and el["value"] > 0]
    cs = [el["value"] for el in netlist if el["type"] == "C" and el["value"] > 0]
    ls = [el["value"] for el in netlist if el["type"] == "L" and el["value"] > 0]
    cf = [1.0 / (2.0 * math.pi * math.sqrt(lv * cv)) for lv in ls for cv in cs]
    if rs and cs:
        r_med = float(np.median(rs))
        cf.extend(1.0 / (2.0 * math.pi * r_med * cv) for cv in cs)
    if rs and ls and not cs:
        r_med = float(np.median(rs))
        cf.extend(r_med / (2.0 * math.pi * lv) for lv in ls)
    if not cf:
        return 10.0, 1.0e7
    p0 = math.floor(math.log10(max(min(cf), 1e-2)) - 1.5)
    p1 = math.ceil(math.log10(max(max(cf), 1.0)) + 2.0)
    if p1 - p0 < 4:
        p0, p1 = p0 - 1, p1 + 1
    f_start = max(0.1, min(1.0e8, 10.0 ** p0))
    return float(f_start), float(max(f_start * 1e3, min(1.0e10, 10.0 ** p1)))


def _solve_mna_ac(
    netlist: list[dict[str, Any]],
    *,
    input_net: str,
    output_net: str,
    freqs_hz: np.ndarray,
    source_impedance_ohm: float,
    load_impedance_ohm: float | None,
    inductor_q: float | None = None,
    capacitor_esr_ohm: float | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Solve exact complex Modified Nodal Analysis `A(jw) x = b` across `freqs_hz`."""
    node_set: set[str] = {input_net, output_net}
    opamps = [el for el in netlist if el["type"] == "OPAMP"]
    passives = [el for el in netlist if el["type"] != "OPAMP"]
    for el in passives:
        node_set.update((el["n1"], el["n2"]))
    for op in opamps:
        node_set.update((op["n_pos"], op["n_neg"], op["n_out"]))

    use_src_res = source_impedance_ohm > 0.0
    src_node = "__RF_PILOT_SRC__" if use_src_res else input_net
    if use_src_res:
        node_set.add(src_node)
    node_set.discard("0")

    nodes = sorted(node_set)
    n_idx = {name: i for i, name in enumerate(nodes)}
    if output_net not in n_idx:
        raise ValueError(f"output_net '{output_net}' is shorted to ground or absent from netlist.")

    n_nodes = len(nodes)
    dim = n_nodes + 1 + len(opamps)
    vsrc_row, out_col = n_nodes, n_idx[output_net]
    h_out = np.zeros(len(freqs_hz), dtype=np.complex128)
    rhs = np.zeros(dim, dtype=np.complex128)
    rhs[vsrc_row] = 1.0 + 0.0j

    def _stamp_y(mat: np.ndarray, a: str, b: str, y_val: complex) -> None:
        ia, ib = n_idx.get(a), n_idx.get(b)
        if ia is not None:
            mat[ia, ia] += y_val
        if ib is not None:
            mat[ib, ib] += y_val
        if ia is not None and ib is not None:
            mat[ia, ib] -= y_val
            mat[ib, ia] -= y_val

    for fi, f_hz in enumerate(freqs_hz):
        w = 2.0 * math.pi * float(f_hz)
        s = complex(0.0, w)
        mat = np.zeros((dim, dim), dtype=np.complex128)
        for i in range(n_nodes):
            mat[i, i] += 1.0e-12  # SPICE-standard GMIN prevents singular matrices on floating nodes

        i_src = n_idx[src_node]
        mat[i_src, vsrc_row] += 1.0
        mat[vsrc_row, i_src] += 1.0
        if use_src_res:
            _stamp_y(mat, src_node, input_net, 1.0 / float(source_impedance_ohm))
        if load_impedance_ohm and load_impedance_ohm > 0.0 and math.isfinite(load_impedance_ohm):
            _stamp_y(mat, output_net, "0", 1.0 / float(load_impedance_ohm))

        for el in passives:
            et, val = el["type"], el["value"]
            if et == "R":
                yv = complex(1.0 / max(val, 1e-4), 0.0)
            elif et == "C":
                yv = 1.0 / ((capacitor_esr_ohm or 0.0) + (1.0 / (s * val)))
            else:
                r_ser = (w * val / float(inductor_q)) if (inductor_q and inductor_q > 0) else 0.0
                yv = 1.0 / complex(max(r_ser, 1e-6), w * val)
            _stamp_y(mat, el["n1"], el["n2"], yv)

        # Op-amp single-pole VCVS: V(n_pos) - V(n_neg) - (1/A0 + j*f/GBW)*V(n_out) = 0
        for k, op in enumerate(opamps):
            row = n_nodes + 1 + k
            inv_a = complex(10.0 ** (-float(op["a0_db"]) / 20.0), float(f_hz) / max(float(op["gbw_hz"]), 1.0))
            ip, im, io_ = n_idx.get(op["n_pos"]), n_idx.get(op["n_neg"]), n_idx.get(op["n_out"])
            if io_ is not None:
                mat[io_, row] += 1.0
                mat[row, io_] -= inv_a
            if ip is not None:
                mat[row, ip] += 1.0
            if im is not None:
                mat[row, im] -= 1.0

        try:
            sol = np.linalg.solve(mat, rhs)
        except np.linalg.LinAlgError:
            sol, _, _, _ = np.linalg.lstsq(mat, rhs, rcond=None)
        h_out[fi] = sol[out_col]

    return 20.0 * np.log10(np.maximum(np.abs(h_out), 1e-15)), np.degrees(np.unwrap(np.angle(h_out)))


def _interp_log_f(freqs_hz: np.ndarray, ys: np.ndarray, target_f: float) -> float | None:
    if target_f < float(freqs_hz[0]) or target_f > float(freqs_hz[-1]):
        return None
    return float(np.interp(math.log10(target_f), np.log10(freqs_hz), ys))


def _find_crossing_log_f(
    freqs_hz: np.ndarray, mag_db: np.ndarray, threshold_db: float, start_idx: int, direction: int,
) -> float | None:
    rng = range(start_idx, len(freqs_hz) - 1) if direction > 0 else range(start_idx, 0, -1)
    step = 1 if direction > 0 else -1
    for i in rng:
        y0, y1 = float(mag_db[i]), float(mag_db[i + step])
        if y0 >= threshold_db > y1:
            frac = (threshold_db - y0) / (y1 - y0) if abs(y1 - y0) > 1e-12 else 0.5
            lf0, lf1 = math.log10(float(freqs_hz[i])), math.log10(float(freqs_hz[i + step]))
            return 10.0 ** (lf0 + frac * (lf1 - lf0))
    return None


def _compute_bode_metrics(freqs_hz: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray) -> dict[str, Any]:
    dc_gain = float(mag_db[0])
    peak_idx = int(np.argmax(mag_db))
    peak_gain, peak_freq, min_gain = float(mag_db[peak_idx]), float(freqs_hz[peak_idx]), float(np.min(mag_db))
    low_drop, high_drop = peak_gain - dc_gain, peak_gain - float(mag_db[-1])

    if (peak_gain - min_gain) < 3.0:
        resp_type = "flat_or_allpass"
    elif low_drop > 3.0 and high_drop > 3.0:
        resp_type = "bandpass"
    elif high_drop > 3.0:
        resp_type = "lowpass"
    elif low_drop > 3.0:
        resp_type = "highpass"
    else:
        resp_type = "bandstop"

    cutoff_low: float | None = None
    cutoff_high: float | None = None
    if resp_type == "lowpass":
        pb_gain = dc_gain
        cutoff_high = _find_crossing_log_f(freqs_hz, mag_db, pb_gain - 3.0, 0, +1) or _find_crossing_log_f(freqs_hz, mag_db, peak_gain - 3.0, peak_idx, +1)
        fc = cutoff_high
    elif resp_type == "highpass":
        pb_gain = float(mag_db[-1])
        cutoff_low = _find_crossing_log_f(freqs_hz, mag_db, pb_gain - 3.0, len(freqs_hz) - 1, -1)
        fc = cutoff_low
    elif resp_type == "bandpass":
        near = mag_db[mag_db >= peak_gain - 1.5]
        pb_gain = float(np.median(near)) if len(near) else peak_gain
        cutoff_low = _find_crossing_log_f(freqs_hz, mag_db, pb_gain - 3.0, peak_idx, -1)
        cutoff_high = _find_crossing_log_f(freqs_hz, mag_db, pb_gain - 3.0, peak_idx, +1)
        fc = cutoff_high or cutoff_low
    else:
        pb_gain, fc = dc_gain, None

    if resp_type == "lowpass" and cutoff_high:
        pb_mask = freqs_hz <= 0.85 * cutoff_high
    elif resp_type == "highpass" and cutoff_low:
        pb_mask = freqs_hz >= 1.2 * cutoff_low
    elif resp_type == "bandpass" and cutoff_low and cutoff_high and cutoff_high > cutoff_low * 2.5:
        pb_mask = (freqs_hz >= 1.8 * cutoff_low) & (freqs_hz <= 0.85 * cutoff_high)
    else:
        pb_mask = mag_db >= (pb_gain - 3.0)
    pb_vals = mag_db[pb_mask]
    ripple_db = float(np.max(pb_vals) - np.min(pb_vals)) if len(pb_vals) >= 2 else 0.0

    atten_2fc: float | None = None
    atten_10fc: float | None = None
    if resp_type in ("lowpass", "bandpass") and cutoff_high:
        g2, g10 = _interp_log_f(freqs_hz, mag_db, 2.0 * cutoff_high), _interp_log_f(freqs_hz, mag_db, 10.0 * cutoff_high)
        atten_2fc = round(max(0.0, pb_gain - g2), 3) if g2 is not None else None
        atten_10fc = round(max(0.0, pb_gain - g10), 3) if g10 is not None else None
        atten_edge = round(max(0.0, pb_gain - float(mag_db[-1])), 3)
    elif resp_type == "highpass" and cutoff_low:
        g2, g10 = _interp_log_f(freqs_hz, mag_db, 0.5 * cutoff_low), _interp_log_f(freqs_hz, mag_db, 0.1 * cutoff_low)
        atten_2fc = round(max(0.0, pb_gain - g2), 3) if g2 is not None else None
        atten_10fc = round(max(0.0, pb_gain - g10), 3) if g10 is not None else None
        atten_edge = round(max(0.0, pb_gain - float(mag_db[0])), 3)
    else:
        atten_edge = round(max(0.0, pb_gain - min_gain), 3)

    phase_fc = _interp_log_f(freqs_hz, phase_deg, fc) if fc else None
    return {
        "response_type": resp_type, "dc_gain_db": round(dc_gain, 3), "passband_gain_db": round(pb_gain, 3),
        "peak_gain_db": round(peak_gain, 3), "peak_freq_hz": round(peak_freq, 3),
        "cutoff_3db_hz": round(fc, 3) if fc is not None else None,
        "cutoff_low_3db_hz": round(cutoff_low, 3) if cutoff_low is not None else None,
        "cutoff_high_3db_hz": round(cutoff_high, 3) if cutoff_high is not None else None,
        "passband_ripple_db": round(ripple_db, 3),
        "stopband_attenuation_db": atten_10fc if atten_10fc is not None else atten_edge,
        "stopband_attenuation_2fc_db": atten_2fc, "stopband_attenuation_10fc_db": atten_10fc,
        "stopband_attenuation_edge_db": atten_edge,
        "phase_at_cutoff_deg": round(phase_fc, 2) if phase_fc is not None else None,
        "min_phase_deg": round(float(np.min(phase_deg)), 2), "max_phase_deg": round(float(np.max(phase_deg)), 2),
    }


# ---------------------------------------------------------------------------
# 4. External Open-Source SPICE Bridge (ngspice / LTspice)
# ---------------------------------------------------------------------------

def detect_spice_engines() -> dict[str, Any]:
    """Auto-detect locally installed ngspice or LTspice binaries without network calls."""
    ng = next(
        (str(Path(c)) for c in (
            shutil.which("ngspice_con"), shutil.which("ngspice"),
            r"C:\Spice64\bin\ngspice_con.exe", r"C:\Spice64\bin\ngspice.exe", r"C:\Program Files\Spice64\bin\ngspice_con.exe",
        ) if c and Path(c).is_file()),
        None,
    )
    lt = next(
        (str(Path(c)) for c in (
            shutil.which("LTspice"), shutil.which("XVIIx64"),
            r"C:\Program Files\ADI\LTspice\LTspice.exe", r"C:\Program Files\LTC\LTspiceXVII\XVIIx64.exe",
            os.path.expandvars(r"%LOCALAPPDATA%\Programs\ADI\LTspice\LTspice.exe"),
        ) if c and Path(c).is_file()),
        None,
    )
    pref = ng or lt
    return {"available": pref is not None, "ngspice": ng, "ltspice": lt, "preferred": pref}


def export_spice_netlist(
    netlist: list[dict[str, Any]],
    *,
    input_net: str,
    output_net: str,
    f_start_hz: float,
    f_stop_hz: float,
    num_points: int = 301,
    source_impedance_ohm: float = 50.0,
    load_impedance_ohm: float | None = 50.0,
    title: str = "RF-Pilot SPICE Netlist",
) -> str:
    """Export a standard SPICE3 / ngspice / LTspice `.cir` AC-sweep netlist."""
    in_n, out_n = _spice_safe_node(input_net), _spice_safe_node(output_net)
    decades = max(1.0, math.log10(max(f_stop_hz, f_start_hz * 10.0) / max(f_start_hz, 1e-3)))
    pts_per_dec = max(10, int(round(num_points / decades)))
    lines = [f"* {title}", "* Generated by rf-pilot-easyeda (compatible with ngspice & LTspice)", ""]
    if source_impedance_ohm > 0:
        lines.extend(["Vin __src 0 AC 1", f"Rsrc __src {in_n} {source_impedance_ohm:.6g}"])
    else:
        lines.append(f"Vin {in_n} 0 AC 1")
    if load_impedance_ohm and load_impedance_ohm > 0 and math.isfinite(load_impedance_ohm):
        lines.append(f"Rload {out_n} 0 {load_impedance_ohm:.6g}")

    has_opamp = False
    for el in netlist:
        et, ref_clean = el["type"], re.sub(r"[^A-Za-z0-9_]", "_", el["ref"])
        if et in ("R", "L", "C"):
            spice_ref = ref_clean if ref_clean.upper().startswith(et) else f"{et}_{ref_clean}"
            lines.append(f"{spice_ref} {_spice_safe_node(el['n1'])} {_spice_safe_node(el['n2'])} {max(el['value'], 1e-15):.6g}")
        elif et == "OPAMP":
            has_opamp = True
            a0 = 10.0 ** (float(el["a0_db"]) / 20.0)
            c_pole = 1.0 / max(2.0 * math.pi * float(el["gbw_hz"]) / a0 * 1000.0, 1e-12)
            lines.append(
                f"X_{ref_clean} {_spice_safe_node(el['n_pos'])} {_spice_safe_node(el['n_neg'])} "
                f"{_spice_safe_node(el['n_out'])} RF_OPAMP A0={a0:.6g} CPOLE={c_pole:.6g}"
            )
    if has_opamp:
        lines.extend([
            "", ".subckt RF_OPAMP inp inn out PARAMS: A0=100000 CPOLE=1.5915e-7",
            "G1 0 mid inp inn {A0/1000}", "R1 mid 0 1000", "C1 mid 0 {CPOLE}", "E1 out 0 mid 0 1", ".ends RF_OPAMP",
        ])
    lines.extend(["", f".ac dec {pts_per_dec} {f_start_hz:.6g} {f_stop_hz:.6g}", f".print ac vdb({out_n}) vp({out_n})", ".end", ""])
    return "\n".join(lines)


def _run_ngspice_ac(ngspice_exe: str, cir_text: str, output_net: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    out_n = _spice_safe_node(output_net)
    with tempfile.TemporaryDirectory(prefix="rf_pilot_spice_") as td:
        cir_p, dat_p = Path(td) / "sim.cir", Path(td) / "ac_out.dat"
        ctrl = f".control\nset wr_vecnames\nrun\nwrdata {dat_p.as_posix()} vdb({out_n}) vp({out_n})\nquit\n.endc\n"
        cir_p.write_text(re.sub(r"\.end\s*$", ctrl + ".end\n", cir_text.strip(), flags=re.IGNORECASE), encoding="utf-8")
        proc = subprocess.run([ngspice_exe, "-b", str(cir_p)], capture_output=True, text=True, timeout=20, check=False)
        if proc.returncode != 0 or not dat_p.is_file():
            raise RuntimeError(f"ngspice failed (rc={proc.returncode}): {proc.stderr.strip()[:240]}")
        freqs, mags, phases = [], [], []
        for ln in dat_p.read_text(encoding="utf-8", errors="replace").splitlines():
            toks = ln.split()
            if len(toks) < 4:
                continue
            try:
                freqs.append(float(toks[0]))
                mags.append(float(toks[1]))
                phases.append(math.degrees(float(toks[3])))
            except ValueError:
                continue
        if len(freqs) < 4:
            raise RuntimeError("ngspice produced insufficient AC frequency points.")
        return (
            np.asarray(freqs, dtype=np.float64),
            np.asarray(mags, dtype=np.float64),
            np.degrees(np.unwrap(np.radians(np.asarray(phases, dtype=np.float64)))),
        )


# ---------------------------------------------------------------------------
# 5. Pure-Python High-Res Dual-Panel SVG & Pillow PNG Bode Plot Renderer
# ---------------------------------------------------------------------------

def _load_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    px = max(10, int(size_px))
    for name in ("segoeui.ttf", "arial.ttf", "consola.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=px)
    except TypeError:
        return ImageFont.load_default()


def _nice_range(vals: list[np.ndarray], *, min_span: float, step_choices: tuple[float, ...]) -> tuple[float, float, float]:
    lo, hi = min(float(np.min(v)) for v in vals), max(float(np.max(v)) for v in vals)
    if hi - lo < min_span:
        mid = 0.5 * (hi + lo)
        lo, hi = mid - 0.5 * min_span, mid + 0.5 * min_span
    span = hi - lo
    step = next((c for c in step_choices if span / c <= 7.0), step_choices[-1])
    y_min = math.floor((lo - 0.06 * span) / step) * step
    y_max = max(y_min + step, math.ceil((hi + 0.08 * span) / step) * step)
    return float(y_min), float(y_max), float(step)


def _pick_bode_boxes(
    freqs_hz: np.ndarray, ys_list: list[np.ndarray], x_fn: Any, y_fn: Any,
    ml: int, pw: int, y0: int, y1: int, lw: int, lh: int, scale: int,
    *, fc_pt: tuple[float, float] | None = None, callout_size: tuple[int, int] | None = None,
) -> tuple[tuple[int, int], tuple[int, int] | None]:
    """Choose curve- & legend-collision-free boxes (bottom-left preferred for LPF/BPF)."""
    pts = [(float(x_fn(fx)), float(y_fn(fy))) for ys in ys_list for fx, fy in zip(freqs_hz, ys)]
    pad = 8 * scale
    _hits = lambda bx, by, bw, bh: sum(1 for px, py in pts if (bx - pad) <= px <= (bx + bw + pad) and (by - pad) <= py <= (by + bh + pad))
    _ov = lambda a, b, g: not (a[2] + g < b[0] or b[2] + g < a[0] or a[3] + g < b[1] or b[3] + g < a[1])
    corners = [(ml + 14 * scale, y1 - lh - 12 * scale), (ml + pw - lw - 14 * scale, y1 - lh - 12 * scale), (ml + 14 * scale, y0 + 12 * scale), (ml + pw - lw - 14 * scale, y0 + 12 * scale)]
    lx, ly = min(corners, key=lambda c: _hits(c[0], c[1], lw, lh))
    if fc_pt is None or callout_size is None:
        return (lx, ly), None
    xfc, ym3 = fc_pt
    cw, ch = callout_size
    leg_box = (lx, ly, lx + lw, ly + lh)
    dot_box = (int(xfc) - 10 * scale, int(ym3) - 10 * scale, int(xfc) + 10 * scale, int(ym3) + 10 * scale)
    cands = [(int(round(xfc)) - cw - 16 * scale, int(round(ym3)) + 16 * scale), (int(round(xfc)) - cw - 16 * scale, int(round(ym3)) - ch - 16 * scale), (int(round(xfc)) + 16 * scale, int(round(ym3)) + 16 * scale), (int(round(xfc)) + 16 * scale, int(round(ym3)) - ch - 16 * scale)]
    best_c, best_cost = cands[0], 10**9
    for cx0, cy0 in cands:
        cx, cy = max(ml + 10 * scale, min(ml + pw - cw - 10 * scale, cx0)), max(y0 + 10 * scale, min(y1 - ch - 10 * scale, cy0))
        cbox = (cx, cy, cx + cw, cy + ch)
        cost = _hits(cx, cy, cw, ch) * 10 + (10000 if _ov(cbox, leg_box, 10 * scale) else 0) + (5000 if _ov(cbox, dot_box, 6 * scale) else 0)
        if cost < best_cost:
            best_c, best_cost = (cx, cy), cost
    return (lx, ly), best_c


def _prepare_bode_plot_layout(
    freqs_hz: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray, metrics: dict[str, Any],
    mod_mag_db: np.ndarray | None, mod_phase_deg: np.ndarray | None, mod_metrics: dict[str, Any] | None,
    engine_label: str, scale: int = 1,
) -> dict[str, Any]:
    w, h, ml, mr = 1100 * scale, 760 * scale, 92 * scale, 36 * scale
    top_y0, top_y1, bot_y0, bot_y1 = 104 * scale, 396 * scale, 446 * scale, 702 * scale
    pw = w - ml - mr
    f_min, f_max = float(freqs_hz[0]), float(freqs_hz[-1])
    lf_min, lf_max = math.log10(f_min), math.log10(f_max)
    m_min, m_max, m_step = _nice_range([mag_db] + ([mod_mag_db] if mod_mag_db is not None else []), min_span=20.0, step_choices=(5.0, 10.0, 20.0, 40.0))
    p_min, p_max, p_step = _nice_range([phase_deg] + ([mod_phase_deg] if mod_phase_deg is not None else []), min_span=90.0, step_choices=(30.0, 45.0, 90.0, 180.0))
    p0, p1 = int(math.floor(lf_min)), int(math.ceil(lf_max))
    dec_ticks = [10.0 ** p for p in range(p0, p1 + 1) if f_min * 0.999 <= 10.0 ** p <= f_max * 1.001] or [f_min, f_max]
    fc = metrics.get("cutoff_3db_hz")
    fc_str = _format_freq_label(fc) if fc else "N/A"
    mfc_str = _format_freq_label(mod_metrics["cutoff_3db_hz"]) if (mod_metrics and mod_metrics.get("cutoff_3db_hz")) else "N/A"
    x_fn = lambda f: ml + (math.log10(max(float(f), 1e-12)) - lf_min) / max(lf_max - lf_min, 1e-9) * pw
    ym_fn = lambda v: top_y1 - (float(v) - m_min) / max(m_max - m_min, 1e-9) * (top_y1 - top_y0)
    yp_fn = lambda v: bot_y1 - (float(v) - p_min) / max(p_max - p_min, 1e-9) * (bot_y1 - bot_y0)
    has_fc = fc is not None and f_min <= fc <= f_max
    fc_txt = f"-3 dB: {fc_str}"
    cw, ch = max(136, len(fc_txt) * 8 + 22) * scale, 26 * scale
    lw, lh = 240 * scale, (54 if mod_mag_db is not None else 32) * scale
    fc_pt = (x_fn(fc), ym_fn(metrics["passband_gain_db"] - 3.0)) if has_fc else None
    mag_leg, fc_box = _pick_bode_boxes(
        freqs_hz, [mag_db] + ([mod_mag_db] if mod_mag_db is not None else []), x_fn, ym_fn,
        ml, pw, top_y0, top_y1, lw, lh, scale, fc_pt=fc_pt, callout_size=(cw, ch) if has_fc else None,
    )
    plw, plh = 186 * scale, (50 if mod_phase_deg is not None else 28) * scale
    ph_leg, _ = _pick_bode_boxes(
        freqs_hz, [phase_deg] + ([mod_phase_deg] if mod_phase_deg is not None else []), x_fn, yp_fn,
        ml, pw, bot_y0, bot_y1, plw, plh, scale,
    )
    kpi = (
        f"Passband: {metrics['passband_gain_db']:+.2f} dB  |  -3 dB Cutoff: {fc_str}  |  "
        f"Ripple: {metrics['passband_ripple_db']:.2f} dB  |  Stopband: {metrics['stopband_attenuation_db']:.1f} dB  |  Engine: {engine_label}"
    )
    return {
        "w": w, "h": h, "ml": ml, "pw": pw, "top_y0": top_y0, "top_y1": top_y1, "bot_y0": bot_y0, "bot_y1": bot_y1,
        "f_min": f_min, "f_max": f_max, "dec_ticks": dec_ticks, "m_range": (m_min, m_max, m_step), "p_range": (p_min, p_max, p_step),
        "x_fn": x_fn, "ym_fn": ym_fn, "yp_fn": yp_fn, "fc_str": fc_str, "mfc_str": mfc_str, "fc_txt": fc_txt,
        "fc_pt": fc_pt, "fc_box": fc_box, "csize": (cw, ch), "mag_leg": (*mag_leg, lw, lh), "ph_leg": (*ph_leg, plw, plh), "kpi": kpi,
    }


def render_bode_svg(
    freqs_hz: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray, metrics: dict[str, Any],
    *,
    mod_mag_db: np.ndarray | None = None, mod_phase_deg: np.ndarray | None = None,
    mod_metrics: dict[str, Any] | None = None,
    title: str = "Circuit Frequency Response (Bode Plot)", engine_label: str = "python_mna_exact",
) -> str:
    """Render a crisp dark-theme standalone SVG dual-panel Bode plot (Magnitude + Phase)."""
    L = _prepare_bode_plot_layout(freqs_hz, mag_db, phase_deg, metrics, mod_mag_db, mod_phase_deg, mod_metrics, engine_label, scale=1)
    w, h, ml, pw, top_y0, top_y1, bot_y0, bot_y1 = L["w"], L["h"], L["ml"], L["pw"], L["top_y0"], L["top_y1"], L["bot_y0"], L["bot_y1"]
    _x, _ym, _yp = L["x_fn"], L["ym_fn"], L["yp_fn"]
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" style="font-family:Segoe UI,Arial,sans-serif;background:#0b1020;">',
        f'<rect x="0" y="0" width="{w}" height="{h}" fill="#0b1020"/>',
        f'<rect x="0" y="0" width="{w}" height="74" fill="#111827"/><line x1="0" y1="74" x2="{w}" y2="74" stroke="#1e293b"/>',
        f'<text x="24" y="32" font-size="19" font-weight="700" fill="#f8fafc">{html.escape(title)}</text>',
        f'<text x="24" y="56" font-size="12.5" fill="#94a3b8">{html.escape(L["kpi"])}</text>',
        f'<text x="{ml}" y="{top_y0 - 8}" font-size="12.5" font-weight="600" fill="#e2e8f0">Magnitude Response (dB)</text>',
        f'<text x="{ml}" y="{bot_y0 - 8}" font-size="12.5" font-weight="600" fill="#e2e8f0">Phase Response (deg)</text>',
    ]
    for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
        parts.append(f'<rect x="{ml}" y="{y0}" width="{pw}" height="{y1 - y0}" fill="#0f172a" stroke="#334155" stroke-width="1.2"/>')
    for ft in L["dec_ticks"]:
        xv = _x(ft)
        for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
            parts.append(f'<line x1="{xv:.1f}" y1="{y0}" x2="{xv:.1f}" y2="{y1}" stroke="#263449"/>')
        parts.append(f'<text x="{xv:.1f}" y="{bot_y1 + 20}" text-anchor="middle" font-size="11.5" fill="#94a3b8">{_format_freq_tick(ft)}</text>')
        for sub in (2, 3, 4, 5, 6, 7, 8, 9):
            if L["f_min"] < ft * sub < L["f_max"]:
                xs = _x(ft * sub)
                for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
                    parts.append(f'<line x1="{xs:.1f}" y1="{y0}" x2="{xs:.1f}" y2="{y1}" stroke="#162134" stroke-width="0.8"/>')
    for (y_min, y_max, y_step), y_fn, unit in ((L["m_range"], _ym, " dB"), (L["p_range"], _yp, "°")):
        yv = y_min
        while yv <= y_max + 1e-6:
            py = y_fn(yv)
            parts.append(f'<line x1="{ml}" y1="{py:.1f}" x2="{ml + pw}" y2="{py:.1f}" stroke="#1e293b"/>')
            parts.append(f'<text x="{ml - 10}" y="{py + 4:.1f}" text-anchor="end" font-size="11.5" fill="#94a3b8">{yv:g}{unit}</text>')
            yv += y_step
    parts.append(f'<text x="{ml + pw / 2:.1f}" y="{h - 14}" text-anchor="middle" font-size="13" font-weight="600" fill="#cbd5e1">Frequency (Hz — Log Scale)</text>')

    def _poly(ys: np.ndarray, y_fn: Any, color: str, dash: str, label: str) -> str:
        pts = " ".join(f"{_x(fx):.1f},{y_fn(fy):.1f}" for fx, fy in zip(freqs_hz, ys))
        da = f' stroke-dasharray="{dash}"' if dash else ""
        return f'<polyline fill="none" stroke="{color}" stroke-width="2.5"{da} points="{pts}"><title>{html.escape(label)}</title></polyline>'

    parts.extend([_poly(mag_db, _ym, "#38bdf8", "", "Baseline Magnitude (dB)"), _poly(phase_deg, _yp, "#10b981", "", "Baseline Phase (deg)")])
    if mod_mag_db is not None and mod_phase_deg is not None:
        parts.extend([_poly(mod_mag_db, _ym, "#fb7185", "7,5", "Modified Magnitude (dB)"), _poly(mod_phase_deg, _yp, "#f59e0b", "7,5", "Modified Phase (deg)")])
    if L["fc_pt"] is not None and L["fc_box"] is not None:
        xfc, ym3 = L["fc_pt"]
        cx, cy = L["fc_box"]
        cw, ch = L["csize"]
        for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
            parts.append(f'<line x1="{xfc:.1f}" y1="{y0}" x2="{xfc:.1f}" y2="{y1}" stroke="#10b981" stroke-width="1.3" stroke-dasharray="4,4" opacity="0.85"/>')
        parts.extend([
            f'<line x1="{xfc:.1f}" y1="{ym3:.1f}" x2="{cx + cw / 2:.1f}" y2="{cy + ch / 2:.1f}" stroke="#10b981" stroke-width="1.2" opacity="0.8"/>',
            f'<rect x="{cx}" y="{cy}" width="{cw}" height="{ch}" rx="5" fill="#062e26" fill-opacity="0.95" stroke="#10b981" stroke-width="1.3"/>',
            f'<text x="{cx + cw / 2:.1f}" y="{cy + 17}" text-anchor="middle" font-size="11.5" font-weight="700" fill="#6ee7b7">{html.escape(L["fc_txt"])}</text>',
            f'<circle cx="{xfc:.1f}" cy="{ym3:.1f}" r="5.5" fill="#10b981" stroke="#f8fafc" stroke-width="1.5"><title>{html.escape(L["fc_txt"])}</title></circle>',
        ])
    for (bx, by, bw, bh), items in (
        (L["mag_leg"], [("#38bdf8", False, f"Baseline ({L['fc_str']})")] + ([("#fb7185", True, f"Modified ({L['mfc_str']})")] if mod_mag_db is not None else [])),
        (L["ph_leg"], [("#10b981", False, "Baseline Phase")] + ([("#f59e0b", True, "Modified Phase")] if mod_phase_deg is not None else [])),
    ):
        parts.append(f'<rect x="{bx}" y="{by}" width="{bw}" height="{bh}" rx="6" fill="#0b1020" fill-opacity="0.94" stroke="#334155"/>')
        for idx_i, (col, dsh, txt) in enumerate(items):
            yy = by + 16 + idx_i * 22
            da = ' stroke-dasharray="6,4"' if dsh else ""
            parts.append(f'<line x1="{bx + 12}" y1="{yy}" x2="{bx + 40}" y2="{yy}" stroke="{col}" stroke-width="2.5"{da}/>')
            parts.append(f'<text x="{bx + 48}" y="{yy + 4}" font-size="11.5" fill="#e2e8f0">{html.escape(txt)}</text>')
    parts.append("</svg>")
    return "\n".join(parts)


def render_bode_png(
    freqs_hz: np.ndarray, mag_db: np.ndarray, phase_deg: np.ndarray, metrics: dict[str, Any],
    *,
    mod_mag_db: np.ndarray | None = None, mod_phase_deg: np.ndarray | None = None,
    mod_metrics: dict[str, Any] | None = None,
    title: str = "Circuit Frequency Response (Bode Plot)", engine_label: str = "python_mna_exact",
) -> bytes:
    """Render a crisp 2x-supersampled dark-theme Pillow PNG dual-panel Bode plot (ZERO matplotlib)."""
    scale = 2
    L = _prepare_bode_plot_layout(freqs_hz, mag_db, phase_deg, metrics, mod_mag_db, mod_phase_deg, mod_metrics, engine_label, scale=scale)
    w, h, ml, pw, top_y0, top_y1, bot_y0, bot_y1 = L["w"], L["h"], L["ml"], L["pw"], L["top_y0"], L["top_y1"], L["bot_y0"], L["bot_y1"]
    _x, _ym, _yp = L["x_fn"], L["ym_fn"], L["yp_fn"]
    img = Image.new("RGB", (w, h), (11, 16, 32))
    draw = ImageDraw.Draw(img)
    f_title, f_kpi, f_tick, f_axis, f_panel = _load_font(19 * scale), _load_font(12 * scale), _load_font(11 * scale), _load_font(13 * scale), _load_font(12 * scale)
    _tw = lambda txt, fnt: int(draw.textbbox((0, 0), txt, font=fnt)[2] - draw.textbbox((0, 0), txt, font=fnt)[0])

    draw.rectangle([0, 0, w, 74 * scale], fill=(17, 24, 39))
    draw.line([(0, 74 * scale), (w, 74 * scale)], fill=(30, 41, 59), width=scale)
    draw.text((24 * scale, 13 * scale), title, fill=(248, 250, 252), font=f_title)
    draw.text((24 * scale, 44 * scale), L["kpi"], fill=(148, 163, 184), font=f_kpi)
    draw.text((ml, top_y0 - 20 * scale), "Magnitude Response (dB)", fill=(226, 232, 240), font=f_panel)
    draw.text((ml, bot_y0 - 20 * scale), "Phase Response (deg)", fill=(226, 232, 240), font=f_panel)
    for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
        draw.rectangle([ml, y0, ml + pw, y1], fill=(15, 23, 42))
    for ft in L["dec_ticks"]:
        xv = int(round(_x(ft)))
        for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
            draw.line([(xv, y0), (xv, y1)], fill=(38, 52, 73), width=scale)
        tlbl = _format_freq_tick(ft)
        draw.text((xv - _tw(tlbl, f_tick) // 2, bot_y1 + 8 * scale), tlbl, fill=(148, 163, 184), font=f_tick)
        for sub in (2, 3, 4, 5, 6, 7, 8, 9):
            if L["f_min"] < ft * sub < L["f_max"]:
                xs = int(round(_x(ft * sub)))
                for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
                    draw.line([(xs, y0), (xs, y1)], fill=(22, 33, 52), width=1)
    for (y_min, y_max, y_step), y_fn, unit in ((L["m_range"], _ym, " dB"), (L["p_range"], _yp, " deg")):
        yv = y_min
        while yv <= y_max + 1e-6:
            py = int(round(y_fn(yv)))
            draw.line([(ml, py), (ml + pw, py)], fill=(30, 41, 59), width=scale)
            ylbl = f"{yv:g}{unit}"
            draw.text((ml - 10 * scale - _tw(ylbl, f_tick), py - 7 * scale), ylbl, fill=(148, 163, 184), font=f_tick)
            yv += y_step
    for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
        draw.rectangle([ml, y0, ml + pw, y1], outline=(51, 65, 85), width=scale)

    def _draw_curve(ys: np.ndarray, y_fn: Any, color: tuple[int, int, int], dashed: bool) -> None:
        pts = [(float(_x(fx)), float(y_fn(fy))) for fx, fy in zip(freqs_hz, ys)]
        if not dashed:
            draw.line(pts, fill=color, width=int(2.6 * scale))
        else:
            for idx in range(0, len(pts) - 1, 2):
                draw.line([pts[idx], pts[idx + 1]], fill=color, width=int(2.6 * scale))

    _draw_curve(mag_db, _ym, (56, 189, 248), False)
    _draw_curve(phase_deg, _yp, (16, 185, 129), False)
    if mod_mag_db is not None and mod_phase_deg is not None:
        _draw_curve(mod_mag_db, _ym, (251, 113, 133), True)
        _draw_curve(mod_phase_deg, _yp, (245, 158, 11), True)

    if L["fc_pt"] is not None and L["fc_box"] is not None:
        xfc, ym3 = int(round(L["fc_pt"][0])), int(round(L["fc_pt"][1]))
        cx, cy = L["fc_box"]
        cw, ch = L["csize"]
        for y0, y1 in ((top_y0, top_y1), (bot_y0, bot_y1)):
            for yd in range(y0, y1, 12 * scale):
                draw.line([(xfc, yd), (xfc, min(y1, yd + 6 * scale))], fill=(16, 185, 129), width=scale)
        draw.line([(xfc, ym3), (cx + cw // 2, cy + ch // 2)], fill=(16, 185, 129), width=scale)
        draw.rounded_rectangle([cx, cy, cx + cw, cy + ch], radius=5 * scale, fill=(6, 46, 38), outline=(16, 185, 129), width=scale)
        draw.text((cx + (cw - _tw(L["fc_txt"], f_kpi)) // 2, cy + 5 * scale), L["fc_txt"], fill=(110, 231, 183), font=f_kpi)
        r = 6 * scale
        draw.ellipse([xfc - r, ym3 - r, xfc + r, ym3 + r], fill=(16, 185, 129), outline=(248, 250, 252), width=scale)

    xlbl = "Frequency (Hz — Log Scale)"
    draw.text((ml + (pw - _tw(xlbl, f_axis)) // 2, h - 26 * scale), xlbl, fill=(203, 213, 225), font=f_axis)
    for (bx, by, bw, bh), items in (
        (L["mag_leg"], [((56, 189, 248), False, f"Baseline ({L['fc_str']})")] + ([((251, 113, 133), True, f"Modified ({L['mfc_str']})")] if mod_mag_db is not None else [])),
        (L["ph_leg"], [((16, 185, 129), False, "Baseline Phase")] + ([((245, 158, 11), True, "Modified Phase")] if mod_phase_deg is not None else [])),
    ):
        draw.rounded_rectangle([bx, by, bx + bw, by + bh], radius=6 * scale, fill=(11, 16, 32), outline=(51, 65, 85), width=scale)
        for idx_i, (col, dsh, txt) in enumerate(items):
            yy = by + (16 + idx_i * 22) * scale
            if not dsh:
                draw.line([(bx + 12 * scale, yy), (bx + 40 * scale, yy)], fill=col, width=int(2.6 * scale))
            else:
                for xd in range(bx + 12 * scale, bx + 38 * scale, 8 * scale):
                    draw.line([(xd, yy), (min(bx + 40 * scale, xd + 5 * scale), yy)], fill=col, width=int(2.6 * scale))
            draw.text((bx + 48 * scale, yy - 7 * scale), txt, fill=(226, 232, 240), font=f_tick)

    buf = io.BytesIO()
    img.resize((w // scale, h // scale), Image.Resampling.LANCZOS).save(buf, format="PNG")
    return buf.getvalue()


# ---------------------------------------------------------------------------
# 6. Public Entrypoint (`simulate_circuit_bode`)
# ---------------------------------------------------------------------------

def simulate_circuit_bode(
    project_path: str | Path | None = None,
    *,
    netlist: list[dict[str, Any]] | None = None,
    modified_netlist: list[dict[str, Any]] | None = None,
    input_net: str | None = None,
    output_net: str | None = None,
    value_overrides: dict[str, str | float] | None = None,
    f_start_hz: float | None = None,
    f_stop_hz: float | None = None,
    num_points: int = 301,
    source_impedance_ohm: float | None = None,
    load_impedance_ohm: float | None = None,
    inductor_q: float | None = None,
    capacitor_esr_ohm: float | None = None,
    use_spice: bool | str = "auto",
    out_dir: str | Path | None = None,
    title: str | None = None,
    include_transient: bool = False,
    transient_stimulus: str = "startup_inrush",
    transient_v_nom: float = 5.0,
) -> dict[str, Any]:
    """Run exact AC frequency-domain Bode simulation on an EasyEDA project or explicit netlist."""
    if project_path is None and netlist is None:
        raise ValueError("Provide either `project_path` (EasyEDA project) or explicit `netlist`.")

    extraction_info: dict[str, Any] = {"source_mode": "explicit_netlist"}
    use_pcb = project_path is not None and netlist is None
    if use_pcb:
        ext = extract_circuit_netlist_from_pcb(project_path, input_net=input_net, output_net=output_net)
        base_netlist, in_net, out_net = _normalize_netlist(ext["netlist"]), ext["input_net"], ext["output_net"]
        extraction_info = {
            "source_mode": "easyeda_pcb_auto_extracted", "pcb_file": ext["pcb_file"],
            "discovery_note": ext["discovery_note"], "ac_grounded_power_rails": ext["ac_grounded_power_rails"],
        }
    else:
        base_netlist = _normalize_netlist(netlist or [])
        in_net, out_net = input_net or "IN", output_net or "OUT"

    has_opamp = any(el["type"] == "OPAMP" for el in base_netlist)
    r_src = 50.0 if source_impedance_ohm is None else float(source_impedance_ohm)
    r_load = (1.0e6 if has_opamp else 50.0) if load_impedance_ohm is None else float(load_impedance_ohm)

    auto_f0, auto_f1 = _auto_frequency_bounds(base_netlist)
    f0 = float(f_start_hz) if f_start_hz is not None else auto_f0
    f1 = float(f_stop_hz) if f_stop_hz is not None else auto_f1
    if not math.isfinite(f0) or not math.isfinite(f1) or f0 <= 0.0 or f1 <= 0.0:
        raise ValueError(f"Frequency bounds must be positive finite values (got f_start_hz={f0}, f_stop_hz={f1}).")
    if f1 <= f0:
        raise ValueError(f"f_stop_hz ({f1}) must be greater than f_start_hz ({f0}).")
    n_pts = max(21, int(num_points))
    freqs_hz = np.geomspace(f0, f1, n_pts)

    spice_info = detect_spice_engines()
    cir_text = export_spice_netlist(
        base_netlist, input_net=in_net, output_net=out_net, f_start_hz=f0, f_stop_hz=f1,
        num_points=n_pts, source_impedance_ohm=r_src, load_impedance_ohm=r_load,
        title=title or f"RF-Pilot Bode ({in_net} -> {out_net})",
    )

    engine_used, warnings = "python_mna_exact", []
    want_spice = (use_spice is True) or (str(use_spice).lower() == "auto")
    if want_spice and spice_info["ngspice"] and inductor_q is None and capacitor_esr_ohm is None:
        try:
            freqs_hz, mag_db, phase_deg = _run_ngspice_ac(spice_info["ngspice"], cir_text, out_net)
            engine_used = "ngspice_ac"
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            warnings.append(f"ngspice execution failed ({exc}); fell back to python_mna_exact.")
            mag_db, phase_deg = _solve_mna_ac(
                base_netlist, input_net=in_net, output_net=out_net, freqs_hz=freqs_hz,
                source_impedance_ohm=r_src, load_impedance_ohm=r_load, inductor_q=inductor_q, capacitor_esr_ohm=capacitor_esr_ohm,
            )
    else:
        if use_spice is True and not spice_info["available"]:
            warnings.append("External SPICE (ngspice/LTspice) not found; executed pure-Python exact MNA solver.")
        mag_db, phase_deg = _solve_mna_ac(
            base_netlist, input_net=in_net, output_net=out_net, freqs_hz=freqs_hz,
            source_impedance_ohm=r_src, load_impedance_ohm=r_load, inductor_q=inductor_q, capacitor_esr_ohm=capacitor_esr_ohm,
        )

    base_metrics = _compute_bode_metrics(freqs_hz, mag_db, phase_deg)

    mod_net: list[dict[str, Any]] | None = None
    applied_overrides: list[dict[str, Any]] = []
    if modified_netlist is not None:
        mod_net = _normalize_netlist(modified_netlist)
    elif value_overrides:
        mod_net, applied_overrides = _apply_value_overrides(base_netlist, value_overrides)

    mod_mag_db: np.ndarray | None = None
    mod_phase_deg: np.ndarray | None = None
    mod_metrics: dict[str, Any] | None = None
    delta_summary: dict[str, Any] | None = None
    mod_cir_text: str | None = None
    if mod_net is not None:
        mod_mag_db, mod_phase_deg = _solve_mna_ac(
            mod_net, input_net=in_net, output_net=out_net, freqs_hz=freqs_hz,
            source_impedance_ohm=r_src, load_impedance_ohm=r_load, inductor_q=inductor_q, capacitor_esr_ohm=capacitor_esr_ohm,
        )
        mod_metrics = _compute_bode_metrics(freqs_hz, mod_mag_db, mod_phase_deg)
        mod_cir_text = export_spice_netlist(
            mod_net, input_net=in_net, output_net=out_net, f_start_hz=f0, f_stop_hz=f1,
            num_points=n_pts, source_impedance_ohm=r_src, load_impedance_ohm=r_load,
            title=title or f"RF-Pilot Bode Modified ({in_net} -> {out_net})",
        )
        fc0, fc1 = base_metrics["cutoff_3db_hz"], mod_metrics["cutoff_3db_hz"]
        fc_d = round(fc1 - fc0, 3) if (fc0 is not None and fc1 is not None) else None
        fc_pct = round((fc1 - fc0) / fc0 * 100.0, 2) if (fc0 and fc1 is not None) else None
        g_d = round(mod_metrics["passband_gain_db"] - base_metrics["passband_gain_db"], 3)
        delta_summary = {
            "applied_overrides": applied_overrides, "passband_gain_delta_db": g_d,
            "cutoff_3db_delta_hz": fc_d, "cutoff_3db_delta_pct": fc_pct,
            "passband_ripple_delta_db": round(mod_metrics["passband_ripple_db"] - base_metrics["passband_ripple_db"], 3),
            "stopband_attenuation_delta_db": round(mod_metrics["stopband_attenuation_db"] - base_metrics["stopband_attenuation_db"], 3),
            "summary": (
                f"Passband gain {g_d:+.2f} dB; "
                + (f"-3 dB cutoff {_format_freq_label(fc0)} -> {_format_freq_label(fc1)} ({fc_pct:+.1f}%)" if (fc0 and fc1 and fc_pct is not None) else "cutoff unchanged/N/A")
            ),
        }

    plot_title = title or f"Bode Plot: {in_net} -> {out_net}"
    artifacts: dict[str, str] = {}
    if out_dir is not None:
        out_p = Path(out_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        svg_str = render_bode_svg(
            freqs_hz, mag_db, phase_deg, base_metrics,
            mod_mag_db=mod_mag_db, mod_phase_deg=mod_phase_deg, mod_metrics=mod_metrics, title=plot_title, engine_label=engine_used,
        )
        png_bytes = render_bode_png(
            freqs_hz, mag_db, phase_deg, base_metrics,
            mod_mag_db=mod_mag_db, mod_phase_deg=mod_phase_deg, mod_metrics=mod_metrics, title=plot_title, engine_label=engine_used,
        )
        svg_p, png_p, html_p, cir_p = out_p / "bode_plot.svg", out_p / "bode_plot.png", out_p / "bode_plot.html", out_p / "circuit.cir"
        svg_p.write_text(svg_str, encoding="utf-8")
        png_p.write_bytes(png_bytes)
        html_p.write_text(f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>{html.escape(plot_title)}</title></head><body style='margin:16px;background:#0b1020;'>{svg_str}</body></html>\n", encoding="utf-8")
        cir_p.write_text(cir_text, encoding="utf-8")
        artifacts = {"bode_svg_path": str(svg_p), "bode_png_path": str(png_p), "bode_html_path": str(html_p), "spice_netlist_path": str(cir_p)}
        if mod_cir_text is not None:
            mcir_p = out_p / "circuit_modified.cir"
            mcir_p.write_text(mod_cir_text, encoding="utf-8")
            artifacts["spice_modified_netlist_path"] = str(mcir_p)

    result: dict[str, Any] = {
        "ok": True, "engine": engine_used, "spice_available": spice_info["available"],
        "spice_detected": spice_info, "spice_netlist_path": artifacts.get("spice_netlist_path"),
        "extraction": extraction_info,
        "ports": {"input_net": in_net, "output_net": out_net, "source_impedance_ohm": r_src, "load_impedance_ohm": r_load},
        "model_transparency": {
            "passive_model": f"lossy(Q_L={inductor_q}, ESR={capacitor_esr_ohm} ohm)" if (inductor_q is not None or capacitor_esr_ohm is not None) else "ideal_lossless_RLC",
            "opamp_model": "single_pole_finite_gbw (A(s)=A0/(1+s/wp))" if has_opamp else "none",
            "transfer_definition": "V(output_net) / V_source (matches SPICE .ac with Vac=1V)",
            "ac_grounded_power_rails": extraction_info.get("ac_grounded_power_rails", []),
        },
        "element_count": len(base_netlist), "netlist": base_netlist,
        "freq_hz": [round(float(v), 4) for v in freqs_hz],
        "mag_db": [round(float(v), 3) for v in mag_db],
        "phase_deg": [round(float(v), 2) for v in phase_deg],
        "metrics": base_metrics, "modified_metrics": mod_metrics,
        "modified_mag_db": [round(float(v), 3) for v in mod_mag_db] if mod_mag_db is not None else None,
        "modified_phase_deg": [round(float(v), 2) for v in mod_phase_deg] if mod_phase_deg is not None else None,
        "before_vs_after_delta": delta_summary,
        "spice_netlist_preview": "\n".join(cir_text.splitlines()[:24]),
        "artifacts": artifacts, "warnings": warnings,
    }
    if include_transient:
        from .spice_transient_bridge import run_spice_transient_simulation

        tr_dir = (Path(out_dir) / "transient") if out_dir is not None else None
        if (not use_pcb) and has_opamp:
            result["transient_simulation"] = {"ok": False, "skipped": True, "reason": "OPAMP netlists are AC small-signal only; transient simulation supports R/L/C/D/PMOS/NMOS/V/I elements."}
        else:
            try:
                result["transient_simulation"] = run_spice_transient_simulation(
                    project_path if use_pcb else None, output_dir=tr_dir,
                    elements=None if use_pcb else base_netlist,
                    input_net=(input_net or "") if use_pcb else in_net,
                    output_net=(output_net or "") if use_pcb else out_net,
                    v_nom=float(transient_v_nom), stimulus_mode=str(transient_stimulus),  # type: ignore[arg-type]
                )
            except ValueError as exc:
                result["transient_simulation"] = {"ok": False, "skipped": True, "reason": str(exc)}
    if out_dir is not None:
        json_p = Path(out_dir) / "bode_result.json"
        json_p.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        result["artifacts"]["json_path"] = str(json_p)
    return result
