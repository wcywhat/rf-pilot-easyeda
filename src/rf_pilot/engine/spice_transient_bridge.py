"""SPICE Large-Signal Transient Simulation & Optional `ngspice` Bridge (`run_spice_transient_simulation`).

Deterministic power-rail transient verification engine (ZERO matplotlib/scipy):
- Auto-detects locally installed `ngspice` / `ngspice_con` (`detect_ngspice_executable`).
- Builds standard `.cir` transient netlists (`build_transient_spice_netlist`) from EasyEDA `PcbDocument`
  (Mode A, strictly DNP-safe) or explicit declarative elements (`R`, `L`, `C`, `D`, `PMOS`/`NMOS`, `V`, `I`).
- Runs `startup_inrush`, `reverse_polarity`, and `load_step` via Tier 1 `ngspice -b` or Tier 2 NumPy
  Trapezoidal/Backward-Euler MNA + Newton nonlinear diode/MOSFET solver, exporting SVG + Pillow PNG plots.
"""

from __future__ import annotations

import html, io, json, math, os, re, shutil, subprocess, tempfile
from collections import defaultdict, deque
from pathlib import Path
from typing import Any, Literal
import numpy as np
from PIL import Image, ImageDraw
from rf_pilot.eprj3.parser import PcbDocument, find_epcb2_files, parse_epcb2
from .circuit_sim import _load_font, _spice_safe_node, parse_si_value
from .pi_emc import _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role, is_component_dnp, parse_capacitance_farad, parse_inductance_henry, parse_resistance_ohm

StimulusMode = Literal["startup_inrush", "reverse_polarity", "load_step"]
_MODEL_DEFS = {
    "D_SCHOTTKY": ".model D_SCHOTTKY D(IS=1e-6 N=1.05 RS=0.15)",
    "D_BODY": ".model D_BODY D(IS=1e-9 N=1.1 RS=0.2)",
    "PMOS_RPP": ".model PMOS_RPP PMOS(VTO=-1.2 KP=20)",
    "NMOS_RPP": ".model NMOS_RPP NMOS(VTO=1.2 KP=20)",
}
_PMOS_KW = ("PMOS", "P-CH", "P_CH", "P沟道", "AO3401", "SI2301", "SI2305", "CJ2301", "DMP", "WPM", "IRF9", "FQP27P", "PMV")
_NMOS_KW = ("NMOS", "N-CH", "N_CH", "N沟道", "AO3400", "SI2302", "2N7002", "BSS138", "IRF540", "DMN", "WNM")
_UNIT_MAP = {"sec": "", "s": "", "ms": "m", "us": "u", "ns": "n", "ps": "p", "v": "", "mv": "m", "a": "", "ma": "m", "ua": "u", "hz": "", "khz": "k", "mhz": "Meg"}


# --- 1. ngspice Detection & Waveform Helpers ---

def detect_ngspice_executable(explicit_bin: str | Path | None = None) -> Path | None:
    """Auto-detect locally installed `ngspice` / `ngspice_con` without side effects."""
    cands = (
        explicit_bin, os.environ.get("NGSPICE_BIN", "").strip() or None, shutil.which("ngspice"), shutil.which("ngspice_con"),
        r"C:\Spice64\bin\ngspice_con.exe", r"C:\Spice64\bin\ngspice.exe", r"C:\Program Files\Spice64\bin\ngspice_con.exe",
        r"C:\Program Files\Spice64\bin\ngspice.exe", r"C:\Program Files (x86)\Spice64\bin\ngspice_con.exe",
        os.path.expandvars(r"%LOCALAPPDATA%\Programs\Spice64\bin\ngspice_con.exe"),
    )
    for cand in (c for c in cands if c):
        if (p := Path(str(cand))).is_file():
            return p
        if (res := shutil.which(str(cand))) and Path(res).is_file():
            return Path(res)
    return None

def _gnd_map(net: str) -> str:
    return "0" if (not (s := str(net).strip()) or s == "0" or _is_gnd_net(s)) else s

def _parse_num_si(raw: Any, kind: str = "R") -> float:
    if isinstance(raw, (int, float)):
        return float(raw)
    s = re.sub(r"(?i)(sec|ms|us|ns|ps|mv|ma|ua|khz|mhz|hz|v|a|s)$", lambda m: _UNIT_MAP.get(m.group(1).lower(), m.group(1)), str(raw).strip())
    return float(parse_si_value(s, kind))


def _parse_source_waveform(raw: dict[str, Any]) -> dict[str, Any]:
    wf, spec = str(raw.get("waveform") or "").strip().upper(), raw.get("spec") if raw.get("spec") is not None else raw.get("value")
    if isinstance(spec, str) and not wf:
        if m := re.match(r"^(DC|PULSE|PWL|SIN)\b\s*(.*)$", spec.strip(), flags=re.IGNORECASE):
            wf, nums = m.group(1).upper(), [_parse_num_si(t) for t in re.split(r"[\s,]+", m.group(2).strip().strip("()")) if t]
            if wf == "DC":
                return {"waveform": "DC", "dc": nums[0] if nums else 0.0}
            if wf == "PWL":
                return {"waveform": "PWL", "points": [(nums[i], nums[i + 1]) for i in range(0, len(nums) - 1, 2)] or [(0.0, 0.0)]}
            keys = ("v1", "v2", "td", "tr", "tf", "pw", "per") if wf == "PULSE" else ("vo", "va", "freq", "td", "theta")
            return {"waveform": wf, **dict(zip(keys, nums + [0.0] * max(0, len(keys) - len(nums))))}
        return {"waveform": "DC", "dc": _parse_num_si(spec)}
    if wf == "PWL":
        return {"waveform": "PWL", "points": [(_parse_num_si(t), _parse_num_si(y)) for t, y in (raw.get("points") or [(0.0, 0.0)])]}
    if wf in ("PULSE", "SIN"):
        defs = (("v1", 0.0), ("v2", 0.0), ("td", 0.0), ("tr", 1e-6), ("tf", 1e-6), ("pw", 1e-3), ("per", 0.0)) if wf == "PULSE" else (("vo", 0.0), ("va", 0.0), ("freq", 1e3), ("td", 0.0), ("theta", 0.0))
        return {"waveform": wf, **{k: _parse_num_si(raw.get(k, d)) for k, d in defs}}
    return {"waveform": "DC", "dc": _parse_num_si(raw.get("dc", spec if spec is not None else 0.0))}


def _eval_waveform(wf_cfg: dict[str, Any], t: float) -> float:
    kind = wf_cfg["waveform"]
    if kind == "DC":
        return float(wf_cfg["dc"])
    if kind == "PWL":
        pts = wf_cfg["points"]
        if t <= pts[0][0]:
            return float(pts[0][1])
        for (t0, y0), (t1, y1) in zip(pts, pts[1:]):
            if t <= t1:
                return float(y1 if t1 <= t0 else y0 + (y1 - y0) * ((t - t0) / (t1 - t0)))
        return float(pts[-1][1])
    if kind == "PULSE":
        v1, v2, td, tr, tf, pw, per = (wf_cfg[k] for k in ("v1", "v2", "td", "tr", "tf", "pw", "per"))
        if t < td:
            return float(v1)
        tau = ((t - td) % per) if per > 0.0 else (t - td)
        if tau < tr:
            return float(v2 if tr <= 0.0 else v1 + (v2 - v1) * (tau / tr))
        return float(v2) if tau < tr + pw else float(v1 if (tau >= tr + pw + tf or tf <= 0.0) else v2 + (v1 - v2) * ((tau - tr - pw) / tf))
    if kind == "SIN":
        dt_s = t - float(wf_cfg.get("td", 0.0))
        return float(wf_cfg["vo"]) if dt_s < 0.0 else float(wf_cfg["vo"] + wf_cfg["va"] * math.exp(-float(wf_cfg.get("theta", 0.0)) * dt_s) * math.sin(2.0 * math.pi * wf_cfg["freq"] * dt_s))
    return 0.0


def _format_spice_waveform(wf_cfg: dict[str, Any]) -> str:
    k = wf_cfg["waveform"]
    if k == "DC":
        return f"DC {wf_cfg['dc']:.6g}"
    if k == "PWL":
        return "PWL(" + " ".join(f"{t:.6g} {y:.6g}" for t, y in wf_cfg["points"]) + ")"
    if k == "PULSE":
        return "PULSE(" + " ".join(f"{wf_cfg[x]:.6g}" for x in ("v1", "v2", "td", "tr", "tf", "pw", "per")) + ")"
    return "SIN(" + " ".join(f"{wf_cfg[x]:.6g}" for x in ("vo", "va", "freq", "td", "theta")) + ")" if k == "SIN" else "DC 0"


# --- 2. Mode A: EasyEDA PCB Power-Rail Subcircuit Extraction (DNP-Safe) ---

def _infer_rail_voltage(net: str) -> float | None:
    u = net.upper().replace("+", "")
    if m := re.search(r"(\d+)[V_](\d+)", u):
        return float(f"{m.group(1)}.{m.group(2)}")
    return float(m2.group(1)) if (m2 := re.search(r"(\d+(?:\.\d+)?)V", u)) else None

def _extract_named_pins(pmap: dict[str, str], pmeta: dict[str, dict[str, Any]], aliases: tuple[tuple[str, ...], ...], fb: tuple[str, ...]) -> tuple[str, ...] | None:
    found = [""] * len(aliases)
    for pnum, net in sorted(pmap.items()):
        pname = str(pmeta.get(pnum, {}).get("name") or "").strip().upper()
        for idx, names in enumerate(aliases):
            if net and pname in names and not found[idx]:
                found[idx] = net
    if all(found) and len(set(found)) >= 2:
        return tuple(found)
    if all(pmap.get(k) for k in fb):
        return tuple(pmap[k] for k in fb)
    uniq = list(dict.fromkeys(n for _, n in sorted(pmap.items()) if n))
    return tuple(uniq[: len(aliases)]) if len(uniq) >= len(aliases) else None


def _extract_power_subcircuit_from_pcb(project_path_or_doc: str | Path | PcbDocument, *, input_net: str = "", output_net: str = "") -> dict[str, Any]:
    """Extract target power-rail / protection / RLC filter subcircuit from an EasyEDA PCB (excluding DNP parts)."""
    if isinstance(project_path_or_doc, PcbDocument):
        doc, pcb_label = project_path_or_doc, str(getattr(project_path_or_doc, "source_path", "in_memory.epcb2"))
    else:
        p = Path(project_path_or_doc).resolve()
        pcb_file = p if (p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2")) else find_epcb2_files(p.parent if p.is_file() else p)[0]
        doc, pcb_label = parse_epcb2(pcb_file), str(pcb_file)

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    all_els, excluded_dnp, pwr_conn_nets, reg_in_nets = [], [], [], []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        des = comp.designator or cid
        if is_component_dnp(comp):
            excluded_dnp.append(des)
            continue
        role, pmap, pmeta = roles[cid], comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        blob = f"{_extract_device_name(comp)} {comp.attrs.get('Value', '')} {' '.join(str(t) for t in (comp.attrs.get('DeviceTags') or []))}".upper()
        if role == "connector":
            pwr_conn_nets.extend(n for n in pmap.values() if n and not _is_gnd_net(n) and _is_power_net(n))
        elif role in ("ldo", "dcdc"):
            reg_in_nets.extend(n for pn, n in pmap.items() if n and _is_power_net(n) and "IN" in str(pmeta.get(pn, {}).get("name") or "").upper())
        elif role == "diode" and (dp := _extract_named_pins(pmap, pmeta, (("A", "ANODE", "+"), ("K", "C", "CATHODE", "KATHODE", "-")), ("1", "2"))):
            all_els.append({"type": "D", "ref": des, "anode": dp[0], "cathode": dp[1], "model": "D_SCHOTTKY", "vf": 0.35, "ron": 0.15, "roff": 1e7})
        elif role == "transistor" and (any(k in blob for k in _PMOS_KW) or any(k in blob for k in _NMOS_KW)):
            if mp := _extract_named_pins(pmap, pmeta, (("D", "DRAIN"), ("G", "GATE"), ("S", "SOURCE")), ("3", "1", "2")):
                is_p = any(k in blob for k in _PMOS_KW) or not any(k in blob for k in _NMOS_KW)
                all_els.append({"type": "PMOS" if is_p else "NMOS", "ref": des, "drain": mp[0], "gate": mp[1], "source": mp[2], "model": "PMOS_RPP" if is_p else "NMOS_RPP", "vto": -1.2 if is_p else 1.2, "ron": 0.05, "roff": 1e7, "body_diode": True})
        elif len(uniq := list(dict.fromkeys(n for _, n in sorted(pmap.items()) if n))) >= 2:
            if role == "resistor" and (rv := parse_resistance_ohm(comp)) is not None:
                all_els.append({"type": "R", "ref": des, "n1": uniq[0], "n2": uniq[1], "value": max(float(rv), 0.02)})
            elif role == "ferrite_bead":
                all_els.append({"type": "L", "ref": des, "n1": uniq[0], "n2": uniq[1], "value": max((parse_resistance_ohm(comp) or 600.0) / (2.0 * math.pi * 1e8), 1e-7), "dcr_ohm": 0.25})
            elif role == "inductor" and (lv := parse_inductance_henry(comp)) and lv > 0:
                all_els.append({"type": "L", "ref": des, "n1": uniq[0], "n2": uniq[1], "value": float(lv), "dcr_ohm": 0.10})
            elif role == "capacitor" and (cv := parse_capacitance_farad(comp)) and cv > 0:
                all_els.append({"type": "C", "ref": des, "n1": uniq[0], "n2": uniq[1], "value": float(cv), "esr_ohm": 0.15 if cv >= 47e-6 else (0.05 if cv >= 4.7e-6 else 0.02)})

    all_gates = {_gnd_map(e["gate"]) for e in all_els if e["type"] in ("PMOS", "NMOS")} - {"0"}
    series_adj: dict[str, set[str]] = defaultdict(set)
    for el in all_els:
        et = el["type"]
        pair = (el["n1"], el["n2"]) if (et == "L" or (et == "R" and el["value"] <= 50.0)) else ((el["anode"], el["cathode"]) if et == "D" else ((el["drain"], el["source"]) if et in ("PMOS", "NMOS") else None))
        if pair and (a := _gnd_map(pair[0])) != "0" and (b := _gnd_map(pair[1])) != "0" and a != b and (et in ("PMOS", "NMOS") or (a not in all_gates and b not in all_gates)):
            series_adj[a].add(b)
            series_adj[b].add(a)

    in_net, out_net, note = input_net.strip(), output_net.strip(), "user_specified"
    if not in_net:
        cands = list(dict.fromkeys(pwr_conn_nets + reg_in_nets + sorted(n for n in net_to_comps if n and _is_power_net(n))))
        if not cands:
            raise ValueError(f"Could not identify a power rail in {pcb_label}. Pass explicit `input_net` and `output_net`.")
        in_net = cands[0]

    dist, q = {in_net: 0}, deque([in_net])
    while q:
        cur = q.popleft()
        for nxt in sorted(series_adj.get(cur, ())):
            if nxt not in dist:
                dist[nxt] = dist[cur] + 1
                q.append(nxt)
    if not out_net:
        out_net = max(dist.items(), key=lambda kv: (kv[1], _is_power_net(kv[0]), kv[0]))[0]
        note = f"auto_power_path({in_net}->{out_net})" if out_net != in_net else f"auto_single_rail({in_net})"

    active = set(dist.keys()) | {in_net, out_net}
    gates = {_gnd_map(e["gate"]) for e in all_els if e["type"] in ("PMOS", "NMOS") and (_gnd_map(e["drain"]) in active or _gnd_map(e["source"]) in active)} - {"0"}
    keep, extracted = active | gates, []
    for el in all_els:
        et = el["type"]
        if et in ("R", "L", "C"):
            a, b = _gnd_map(el["n1"]), _gnd_map(el["n2"])
            if a != b and (a in keep or b in keep) and not (et == "R" and el["value"] > 50.0 and not (a in gates or b in gates) and {a, b} != {in_net, out_net}):
                if (a in keep and b == "0") or (b in keep and a == "0") or (a in keep and b in keep):
                    extracted.append({**el, "n1": a, "n2": b})
        elif et == "D" and (a := _gnd_map(el["anode"])) != (k := _gnd_map(el["cathode"])) and (a in keep or k in keep):
            extracted.append({**el, "anode": a, "cathode": k})
        elif et in ("PMOS", "NMOS") and ((d := _gnd_map(el["drain"])) in active or _gnd_map(el["source"]) in active):
            extracted.append({**el, "drain": d, "gate": _gnd_map(el["gate"]), "source": _gnd_map(el["source"])})

    return {
        "source_mode": "easyeda_pcb_auto_extracted", "pcb_file": pcb_label, "input_net": in_net, "output_net": out_net,
        "discovery_note": note, "inferred_rail_voltage_v": _infer_rail_voltage(in_net) or _infer_rail_voltage(out_net),
        "excluded_dnp_designators": sorted(excluded_dnp), "elements": extracted,
    }


# --- 3. Element Normalization & SPICE `.cir` Transient Netlist Builder ---

def _normalize_elements(elements: list[dict[str, Any]]) -> list[dict[str, Any]]:
    norm: list[dict[str, Any]] = []
    for idx, raw in enumerate(elements):
        et, ref = str(raw.get("type") or "").strip().upper(), str(raw.get("ref") or raw.get("name") or f"{raw.get('type', 'E')}{idx + 1}").strip()
        if et in ("R", "L", "C"):
            val = float(parse_si_value(raw["value"], et))
            if not math.isfinite(val) or (val < 0.0 if et == "R" else val <= 0.0):
                raise ValueError(f"Element '{ref}' ({et}) must have {'non-negative' if et == 'R' else 'positive'} finite value, got {val!r}.")
            if et == "R" and val == 0.0:
                val = 0.02
            rec: dict[str, Any] = {"type": et, "ref": ref, "n1": _gnd_map(raw["n1"]), "n2": _gnd_map(raw["n2"]), "value": val}
            if et == "C" and ("esr_ohm" in raw or "esr" in raw):
                rec["esr_ohm"] = max(0.0, _parse_num_si(raw.get("esr_ohm", raw.get("esr", 0.0)), "R"))
            if et == "L" and ("dcr_ohm" in raw or "dcr" in raw):
                rec["dcr_ohm"] = max(0.0, _parse_num_si(raw.get("dcr_ohm", raw.get("dcr", 0.0)), "R"))
            norm.append(rec)
        elif et == "D":
            norm.append({"type": "D", "ref": ref, "anode": _gnd_map(raw.get("anode", raw.get("n1", ""))), "cathode": _gnd_map(raw.get("cathode", raw.get("n2", ""))), "model": str(raw.get("model") or "D_SCHOTTKY"), "vf": float(raw.get("vf", 0.35)), "ron": max(1e-3, float(raw.get("ron", 0.15))), "roff": max(1e4, float(raw.get("roff", 1e7)))})
        elif et in ("PMOS", "NMOS", "M"):
            pol = "NMOS" if (et == "NMOS" or str(raw.get("polarity") or raw.get("model") or "").upper().startswith("NMOS")) else "PMOS"
            norm.append({"type": pol, "ref": ref, "drain": _gnd_map(raw.get("drain", raw.get("d", ""))), "gate": _gnd_map(raw.get("gate", raw.get("g", "0"))), "source": _gnd_map(raw.get("source", raw.get("s", ""))), "model": str(raw.get("model") or ("PMOS_RPP" if pol == "PMOS" else "NMOS_RPP")), "vto": float(raw.get("vto", -1.2 if pol == "PMOS" else 1.2)), "ron": max(1e-3, float(raw.get("ron", 0.05))), "roff": max(1e4, float(raw.get("roff", 1e7))), "body_diode": bool(raw.get("body_diode", True))})
        elif et in ("V", "I"):
            norm.append({"type": et, "ref": ref, "n1": _gnd_map(raw["n1"]), "n2": _gnd_map(raw.get("n2", "0")), **_parse_source_waveform(raw)})
        else:
            raise ValueError(f"Unsupported transient element type '{et}' in {raw}")
    return norm


def build_transient_spice_netlist(
    project_path_or_doc: str | Path | PcbDocument | None = None, *,
    elements: list[dict[str, Any]] | None = None, input_net: str = "", output_net: str = "",
    v_nom: float = 5.0, stimulus_mode: StimulusMode = "startup_inrush", t_stop_ms: float = 2.0,
    dt_us: float = 5.0, load_ohm: float = 50.0, rise_us: float = 50.0, load_step_ma: float | None = None,
    wrdata_path: str | Path = "transient_out.dat", title: str = "RF-Pilot SPICE Transient Simulation",
) -> dict[str, Any]:
    """Build a standard ngspice-compatible transient `.cir` netlist from an EasyEDA PCB (Mode A) or element list (Mode B)."""
    if stimulus_mode not in ("startup_inrush", "reverse_polarity", "load_step"):
        raise ValueError(f"Unsupported stimulus_mode '{stimulus_mode}'.")
    if not all(math.isfinite(x) and x > 0.0 for x in (v_nom, t_stop_ms, dt_us)):
        raise ValueError("`v_nom`, `t_stop_ms`, and `dt_us` must be positive finite numbers.")
    if project_path_or_doc is None and elements is None:
        raise ValueError("Provide either `project_path_or_doc` (Mode A) or explicit `elements` (Mode B).")

    if project_path_or_doc is not None and elements is None:
        ext = _extract_power_subcircuit_from_pcb(project_path_or_doc, input_net=input_net, output_net=output_net)
        sim_els, in_net, out_net = _normalize_elements(ext["elements"]), ext["input_net"], ext["output_net"]
        extraction = {k: v for k, v in ext.items() if k != "elements"}
    else:
        sim_els, in_net, out_net = _normalize_elements(elements or []), input_net.strip() or "IN", output_net.strip() or "OUT"
        extraction = {"source_mode": "explicit_elements", "excluded_dnp_designators": []}

    t_stop_s, dt_s, rise_s, src_node = float(t_stop_ms) * 1e-3, float(dt_us) * 1e-6, max(1e-9, float(rise_us) * 1e-6), in_net
    if in_net == out_net and not any(el["type"] == "V" for el in sim_els):
        src_node = "__VIN_SRC"
        sim_els.insert(0, {"type": "R", "ref": "R_SRC_FEED", "n1": src_node, "n2": in_net, "value": 0.2})
    if (vin_ref := next((el["ref"] for el in sim_els if el["type"] == "V" and el["n1"] == src_node), None)) is None:
        wf = {"waveform": "PWL", "points": [(0.0, 0.0), (rise_s, float(v_nom))]} if stimulus_mode == "startup_inrush" else ({"waveform": "PWL", "points": [(0.0, 0.0), (rise_s, -float(v_nom))]} if stimulus_mode == "reverse_polarity" else {"waveform": "DC", "dc": float(v_nom)})
        sim_els.insert(0, {"type": "V", "ref": "Vin", "n1": src_node, "n2": "0", **wf})
        vin_ref = "Vin"
    if load_ohm and math.isfinite(load_ohm) and load_ohm > 0.0:
        sim_els.append({"type": "R", "ref": "R_LOAD", "n1": out_net, "n2": "0", "value": float(load_ohm)})
    if stimulus_mode == "load_step" and not any(el["type"] == "I" for el in sim_els):
        i_step_a = (float(load_step_ma) * 1e-3) if load_step_ma is not None else max(0.05, float(v_nom) / max(float(load_ohm), 1.0))
        tr = max(dt_s, 0.005 * t_stop_s)
        sim_els.append({"type": "I", "ref": "I_STEP", "n1": out_net, "n2": "0", "waveform": "PULSE", "v1": 0.0, "v2": i_step_a, "td": 0.2 * t_stop_s, "tr": tr, "tf": tr, "pw": 0.3 * t_stop_s, "per": 0.6 * t_stop_s})

    lines, models_used, used_refs, vin_spice_ref = [f"* {title} [{stimulus_mode}]", "* Generated by rf-pilot-easyeda (ngspice -b compatible)", ""], set(), set(), "Vin"

    def _sref(pfx: str, raw_ref: str) -> str:
        clean = re.sub(r"[^A-Za-z0-9_]", "_", raw_ref) or pfx
        base = clean if clean.upper().startswith(pfx) else f"{pfx}_{clean}"
        cand, k = base, 2
        while cand.upper() in used_refs:
            cand, k = f"{base}_{k}", k + 1
        used_refs.add(cand.upper())
        return cand

    for el in sim_els:
        et = el["type"]
        if et in ("R", "L", "C"):
            sref, n1, n2 = _sref(et, el["ref"]), _spice_safe_node(el["n1"]), _spice_safe_node(el["n2"])
            r_par = float(el.get("esr_ohm", 0.0) if et == "C" else (el.get("dcr_ohm", 0.0) if et == "L" else 0.0))
            lines.extend([f"R_{sref}_ser {n1} __ser_{sref} {r_par:.6g}", f"{sref} __ser_{sref} {n2} {el['value']:.6g}"] if r_par > 0.0 else [f"{sref} {n1} {n2} {el['value']:.6g}"])
        elif et == "D":
            mdl = el.get("model", "D_SCHOTTKY")
            models_used.add(mdl)
            lines.append(f"{_sref('D', el['ref'])} {_spice_safe_node(el['anode'])} {_spice_safe_node(el['cathode'])} {mdl}")
        elif et in ("PMOS", "NMOS"):
            mdl = el.get("model", "PMOS_RPP" if et == "PMOS" else "NMOS_RPP")
            models_used.add(mdl)
            dn, gn, sn = _spice_safe_node(el["drain"]), _spice_safe_node(el["gate"]), _spice_safe_node(el["source"])
            lines.append(f"{_sref('M', el['ref'])} {dn} {gn} {sn} {sn} {mdl}")
            if el.get("body_diode", True):
                models_used.add("D_BODY")
                ba, bk = (dn, sn) if et == "PMOS" else (sn, dn)
                lines.append(f"{_sref('D', 'BODY_' + el['ref'])} {ba} {bk} D_BODY")
        elif et in ("V", "I"):
            sref = _sref(et, el["ref"])
            vin_spice_ref = sref if (et == "V" and el["ref"] == vin_ref) else vin_spice_ref
            lines.append(f"{sref} {_spice_safe_node(el['n1'])} {_spice_safe_node(el['n2'])} {_format_spice_waveform(el)}")

    if models_used:
        lines.extend([""] + [_MODEL_DEFS[m] for m in sorted(models_used) if m in _MODEL_DEFS])
    dat_str = Path(wrdata_path).as_posix()
    lines.extend(["", ".control", "set wr_vecnames", "set wr_singlescale", f"tran {dt_s:.6g} {t_stop_s:.6g}", f"let i_in_a = -i({vin_spice_ref})", f"wrdata {dat_str} v({_spice_safe_node(src_node)}) v({_spice_safe_node(out_net)}) i_in_a", "quit", ".endc", ".end", ""])
    return {"cir_text": "\n".join(lines), "elements": sim_els, "input_net": in_net, "output_net": out_net, "source_node": src_node, "vin_ref": vin_ref, "extraction": extraction, "stimulus_mode": stimulus_mode, "wrdata_path": dat_str, "models_used": sorted(models_used)}


# --- 4. Tier 1 (`ngspice -b`) & Tier 2 (NumPy Trapezoidal/BE MNA + Newton) ---

def _parse_wrdata_transient(dat_path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    rows: list[tuple[float, float, float, float]] = []
    for ln in dat_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if len(toks := ln.split()) < 4:
            continue
        try:
            vals = [float(x) for x in toks]
        except ValueError:
            continue
        rows.append((vals[0], vals[1], vals[3], vals[5]) if (len(vals) >= 6 and abs(vals[2] - vals[0]) <= 1e-9 * max(1.0, abs(vals[0]))) else (vals[0], vals[1], vals[2], vals[3]))
    if len(rows) < 4:
        raise RuntimeError("ngspice produced insufficient transient data points.")
    arr = np.asarray(rows, dtype=np.float64)
    return arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]


def _run_ngspice_transient(ngspice_exe: Path, cir_text: str) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    with tempfile.TemporaryDirectory(prefix="rf_pilot_tran_") as td:
        cir_p, dat_p = Path(td) / "transient.cir", Path(td) / "transient_out.dat"
        cir_p.write_text(re.sub(r"(?m)^(wrdata\s+)(?:.+?(?=\s+v\()|\S+)", r"\1transient_out.dat", cir_text, count=1), encoding="utf-8")
        proc = subprocess.run([str(ngspice_exe), "-b", cir_p.name], cwd=td, capture_output=True, text=True, timeout=20, check=False)
        if proc.returncode != 0 or not dat_p.is_file():
            raise RuntimeError(f"ngspice -b failed (rc={proc.returncode}): {proc.stderr.strip()[:240]}")
        return _parse_wrdata_transient(dat_p)


def _solve_mna_transient(elements: list[dict[str, Any]], *, source_node: str, output_net: str, vin_ref: str, t_stop_s: float, dt_s: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Pure-Python NumPy Trapezoidal/BE MNA + Newton-Raphson nonlinear diode/MOSFET transient solver."""
    nodes_set: set[str] = {source_node, output_net}
    for el in elements:
        et = el["type"]
        nodes_set.update((el["n1"], el["n2"]) if et in ("R", "L", "C", "V", "I") else ((el["anode"], el["cathode"]) if et == "D" else (el["drain"], el["gate"], el["source"])))
    nodes_set.discard("0")
    nodes = sorted(nodes_set)
    n_idx = {name: i for i, name in enumerate(nodes)}
    if output_net not in n_idx or source_node not in n_idx:
        raise ValueError(f"Invalid transient nodes: source='{source_node}', output='{output_net}'.")

    vsrcs, res_els = [e for e in elements if e["type"] == "V"], [e for e in elements if e["type"] == "R"]
    caps, inds = [e for e in elements if e["type"] == "C"], [e for e in elements if e["type"] == "L"]
    isrcs, diodes, fets = [e for e in elements if e["type"] == "I"], [e for e in elements if e["type"] == "D"], [e for e in elements if e["type"] in ("PMOS", "NMOS")]
    n_nodes, dim = len(nodes), len(nodes) + len(vsrcs)
    vin_col = n_nodes + next((k for k, v in enumerate(vsrcs) if v["ref"] == vin_ref), 0)
    n_steps = max(20, min(20000, int(round(t_stop_s / dt_s))))
    h, ts = t_stop_s / n_steps, np.linspace(0.0, t_stop_s, n_steps + 1)
    cap_vc, cap_i, ind_v, ind_i = np.zeros(len(caps)), np.zeros(len(caps)), np.zeros(len(inds)), np.zeros(len(inds))

    def _nv(vec: np.ndarray, name: str) -> float:
        return 0.0 if (i := n_idx.get(name)) is None else float(vec[i])

    def _sg(mat: np.ndarray, a: str, b: str, g: float) -> None:
        ia, ib = n_idx.get(a), n_idx.get(b)
        if ia is not None:
            mat[ia, ia] += g
        if ib is not None:
            mat[ib, ib] += g
        if ia is not None and ib is not None:
            mat[ia, ib] -= g
            mat[ib, ia] -= g

    def _si(rhs: np.ndarray, a: str, b: str, i_ab: float) -> None:
        if (ia := n_idx.get(a)) is not None:
            rhs[ia] -= i_ab
        if (ib := n_idx.get(b)) is not None:
            rhs[ib] += i_ab

    def _sd(mat: np.ndarray, rhs: np.ndarray, x: np.ndarray, a: str, k: str, vf: float, ron: float, roff: float) -> int:
        if (_nv(x, a) - _nv(x, k)) >= vf:
            gd = 1.0 / ron
            _sg(mat, a, k, gd)
            _si(rhs, a, k, -(gd * vf - vf / roff))
            return 1
        _sg(mat, a, k, 1.0 / roff)
        return 0

    def _comp(el: dict[str, Any], v_p: float, i_p: float, trap: bool) -> tuple[float, float]:
        if el["type"] == "C":
            hc = (h / (2.0 * float(el["value"]))) if trap else (h / float(el["value"]))
            gc = 1.0 / (float(el.get("esr_ohm", 0.0)) + hc)
            return gc, gc * (v_p + (hc * i_p if trap else 0.0))
        rd, hl = float(el.get("dcr_ohm", 0.0)), (2.0 * float(el["value"]) / h) if trap else (float(el["value"]) / h)
        gl = 1.0 / (rd + hl)
        return gl, gl * ((v_p + (hl - rd) * i_p) if trap else (hl * i_p))

    def _step_solve(t_now: float, x_prev: np.ndarray, *, dc_op: bool, trap: bool) -> tuple[np.ndarray, bool]:
        x_cur, prev_st, changed = x_prev.copy(), None, False
        for it in range(25):
            mat, rhs = np.zeros((dim, dim)), np.zeros(dim)
            mat[np.arange(n_nodes), np.arange(n_nodes)] = 1e-12
            for el in res_els:
                _sg(mat, el["n1"], el["n2"], 1.0 / max(el["value"], 1e-6))
            for k, vs in enumerate(vsrcs):
                row, ia, ib = n_nodes + k, n_idx.get(vs["n1"]), n_idx.get(vs["n2"])
                if ia is not None:
                    mat[ia, row] = mat[row, ia] = 1.0
                if ib is not None:
                    mat[ib, row] = mat[row, ib] = -1.0
                rhs[row] = _eval_waveform(vs, t_now)
            for isrc in isrcs:
                _si(rhs, isrc["n1"], isrc["n2"], _eval_waveform(isrc, t_now))
            for ic, cel in enumerate(caps):
                gc, ih = (1e-12, 0.0) if dc_op else _comp(cel, cap_vc[ic], cap_i[ic], trap)
                _sg(mat, cel["n1"], cel["n2"], gc)
                if not dc_op:
                    _si(rhs, cel["n1"], cel["n2"], -ih)
            for il, lel in enumerate(inds):
                gl, ih = (1.0 / max(float(lel.get("dcr_ohm", 0.0)), 1e-4), 0.0) if dc_op else _comp(lel, ind_v[il], ind_i[il], trap)
                _sg(mat, lel["n1"], lel["n2"], gl)
                if not dc_op:
                    _si(rhs, lel["n1"], lel["n2"], ih)
            states = [_sd(mat, rhs, x_cur, d["anode"], d["cathode"], d["vf"], d["ron"], d["roff"]) for d in diodes]
            for f in fets:
                vgs = _nv(x_cur, f["gate"]) - _nv(x_cur, f["source"])
                ch_on = int(vgs <= f["vto"]) if f["type"] == "PMOS" else int(vgs >= f["vto"])
                states.append(ch_on)
                _sg(mat, f["drain"], f["source"], (1.0 / f["ron"]) if ch_on else (1.0 / f["roff"]))
                if f.get("body_diode", True):
                    ba, bk = (f["drain"], f["source"]) if f["type"] == "PMOS" else (f["source"], f["drain"])
                    states.append(_sd(mat, rhs, x_cur, ba, bk, 0.7, 0.25, f["roff"]))
            try:
                x_next = np.linalg.solve(mat, rhs)
            except np.linalg.LinAlgError:
                x_next, _, _, _ = np.linalg.lstsq(mat, rhs, rcond=None)
            st_t, dv = tuple(states), float(np.max(np.abs(x_next[:n_nodes] - x_cur[:n_nodes]))) if n_nodes else 0.0
            changed = changed or (prev_st is not None and st_t != prev_st)
            x_cur = 0.5 * (x_cur + x_next) if (it > 10 and prev_st is not None and st_t != prev_st) else x_next
            if prev_st == st_t and dv < 1e-7:
                break
            prev_st = st_t
        return x_cur, changed

    x_sol, _ = _step_solve(0.0, np.zeros(dim), dc_op=True, trap=False)
    for ic, cel in enumerate(caps):
        cap_vc[ic] = _nv(x_sol, cel["n1"]) - _nv(x_sol, cel["n2"])
    for il, lel in enumerate(inds):
        ind_v[il] = _nv(x_sol, lel["n1"]) - _nv(x_sol, lel["n2"])
        ind_i[il] = ind_v[il] / max(float(lel.get("dcr_ohm", 0.0)), 1e-4)
    v_in, v_out, i_in, be_cool = np.zeros(len(ts)), np.zeros(len(ts)), np.zeros(len(ts)), 2
    v_in[0], v_out[0], i_in[0] = _nv(x_sol, source_node), _nv(x_sol, output_net), -float(x_sol[vin_col])
    for step in range(1, len(ts)):
        trap = be_cool <= 0
        x_sol, chg = _step_solve(float(ts[step]), x_sol, dc_op=False, trap=trap)
        be_cool = 2 if chg else max(0, be_cool - 1)
        for ic, cel in enumerate(caps):
            vt = _nv(x_sol, cel["n1"]) - _nv(x_sol, cel["n2"])
            gc, ih = _comp(cel, cap_vc[ic], cap_i[ic], trap)
            cap_i[ic] = gc * vt - ih
            cap_vc[ic] = vt - float(cel.get("esr_ohm", 0.0)) * cap_i[ic]
        for il, lel in enumerate(inds):
            vt = _nv(x_sol, lel["n1"]) - _nv(x_sol, lel["n2"])
            gl, ih = _comp(lel, ind_v[il], ind_i[il], trap)
            ind_v[il], ind_i[il] = vt, gl * vt + ih
        v_in[step], v_out[step], i_in[step] = _nv(x_sol, source_node), _nv(x_sol, output_net), -float(x_sol[vin_col])
    return ts, v_in, v_out, i_in


# --- 5. Engineering Metrics & Dark-Theme Dual-Panel SVG/PNG Plots ---

def _compute_transient_metrics(t_s: np.ndarray, v_in: np.ndarray, v_out: np.ndarray, i_in: np.ndarray, *, stimulus_mode: StimulusMode, v_nom: float) -> dict[str, Any]:
    t_ms, n = t_s * 1e3, len(t_s)
    tail = v_out[max(0, int(0.85 * n)):]
    v_steady = float(v_out[0]) if stimulus_mode == "load_step" else float(np.mean(tail))
    v_peak, v_min = float(np.max(v_out)), float(np.min(v_out))
    peak_inrush_ma, i_steady_ma = float(np.max(np.abs(i_in)) * 1e3), float(np.mean(i_in[max(0, int(0.85 * n)):]) * 1e3)
    overshoot_pct = max(0.0, (v_peak - v_steady) / abs(v_steady) * 100.0) if (stimulus_mode == "startup_inrush" and abs(v_steady) > 1e-3) else 0.0
    ripple_pp_mv = float((v_peak - v_min) * 1e3) if stimulus_mode == "load_step" else float((np.max(tail) - np.min(tail)) * 1e3)
    v_droop_mv = max(0.0, (float(v_out[0]) - v_min) * 1e3) if stimulus_mode == "load_step" else 0.0

    rise_ms, settle_ms = None, None
    if stimulus_mode == "startup_inrush" and v_steady > 0.05:
        i10, i90 = np.where(v_out >= 0.10 * v_steady)[0], np.where(v_out >= 0.90 * v_steady)[0]
        if len(i10) and len(i90) and i90[0] >= i10[0]:
            rise_ms = round(float(t_ms[i90[0]] - t_ms[i10[0]]), 4)
        out_band = np.where(np.abs(v_out - v_steady) > max(0.02 * abs(v_steady), 1e-3))[0]
        settle_ms = 0.0 if len(out_band) == 0 else (round(float(t_ms[int(out_band[-1]) + 1]), 4) if int(out_band[-1]) < n - 1 else None)

    rev_ok: bool | None = None
    if stimulus_mode == "reverse_polarity":
        rev_ok = bool(v_min >= -0.3)
        verdict = f"PASS: Reverse-polarity protection blocked negative input (V_out_min = {v_min:.3f} V >= -0.300 V)" if rev_ok else f"FAIL: Reverse-polarity voltage leaked to output rail (V_out_min = {v_min:.3f} V < -0.300 V)"
    elif stimulus_mode == "load_step":
        tol = max(50.0, 0.05 * v_nom * 1e3)
        verdict = f"PASS: Load-step ripple within 5% budget (V_pp = {ripple_pp_mv:.1f} mV, droop = {v_droop_mv:.1f} mV)" if ripple_pp_mv <= tol else f"WARN: High load-step ripple/droop (V_pp = {ripple_pp_mv:.1f} mV > {tol:.0f} mV budget)"
    elif overshoot_pct > 25.0:
        verdict = f"WARN: Underdamped startup overshoot ({overshoot_pct:.1f}% > 25%, V_peak = {v_peak:.2f} V, I_inrush = {peak_inrush_ma:.1f} mA)"
    elif v_steady < 0.5 * v_nom:
        verdict = f"WARN: Low startup output voltage (V_steady = {v_steady:.2f} V vs V_nom = {v_nom:.2f} V)"
    else:
        verdict = f"PASS: Nominal startup (V_steady = {v_steady:.2f} V, overshoot = {overshoot_pct:.1f}%, I_inrush = {peak_inrush_ma:.1f} mA)"

    return {"v_out_steady_v": round(v_steady, 4), "v_out_peak_v": round(v_peak, 4), "v_out_min_v": round(v_min, 4), "overshoot_pct": round(overshoot_pct, 2), "ripple_pp_mv": round(ripple_pp_mv, 3), "v_droop_mv": round(v_droop_mv, 3), "peak_inrush_ma": round(peak_inrush_ma, 3), "i_steady_ma": round(i_steady_ma, 3), "rise_time_ms": rise_ms, "settling_time_ms": settle_ms, "reverse_blocked_ok": rev_ok, "engineering_verdict": verdict}


def _nice_axis(arrs: list[np.ndarray], min_span: float) -> tuple[float, float, float]:
    lo, hi = min(float(np.min(a)) for a in arrs), max(float(np.max(a)) for a in arrs)
    if hi - lo < min_span:
        mid = 0.5 * (lo + hi)
        lo, hi = mid - 0.5 * min_span, mid + 0.5 * min_span
    span = hi - lo
    mag = 10.0 ** math.floor(math.log10(max(span / 5.0, 1e-9)))
    step = next((c * mag for c in (1.0, 2.0, 2.5, 5.0, 10.0) if c * mag >= span / 5.0), 10.0 * mag)
    y0 = math.floor((lo - 0.08 * span) / step) * step
    return float(y0), float(max(y0 + step, math.ceil((hi + 0.08 * span) / step) * step)), float(step)


def _transient_layout(t_ms: np.ndarray, v_in: np.ndarray, v_out: np.ndarray, i_ma: np.ndarray, metrics: dict[str, Any], stimulus_mode: str, backend: str, sc: int = 1) -> dict[str, Any]:
    w, h, ml, mr = 1100 * sc, 760 * sc, 92 * sc, 36 * sc
    ty0, ty1, by0, by1, pw = 104 * sc, 396 * sc, 446 * sc, 702 * sc, w - ml - mr
    t0, t1 = float(t_ms[0]), max(float(t_ms[-1]), float(t_ms[0]) + 1e-6)
    vr, ir = _nice_axis([v_in, v_out], 1.0), _nice_axis([i_ma, np.zeros(1)], 10.0)
    kpi = f"Mode: {stimulus_mode}  |  V_steady: {metrics['v_out_steady_v']:.2f} V  |  Overshoot: {metrics['overshoot_pct']:.1f}%  |  Ripple: {metrics['ripple_pp_mv']:.1f} mV  |  I_inrush: {metrics['peak_inrush_ma']:.1f} mA  |  Solver: {backend}"
    return {"w": w, "h": h, "ml": ml, "pw": pw, "ty0": ty0, "ty1": ty1, "by0": by0, "by1": by1, "t_ticks": [t0 + (t1 - t0) * k / 5.0 for k in range(6)], "vr": vr, "ir": ir, "kpi": kpi, "xf": lambda tv: ml + (float(tv) - t0) / (t1 - t0) * pw, "yvf": lambda vv: ty1 - (float(vv) - vr[0]) / max(vr[1] - vr[0], 1e-9) * (ty1 - ty0), "yif": lambda iv: by1 - (float(iv) - ir[0]) / max(ir[1] - ir[0], 1e-9) * (by1 - by0)}


def render_transient_svg(t_ms: np.ndarray, v_in: np.ndarray, v_out: np.ndarray, i_ma: np.ndarray, metrics: dict[str, Any], *, title: str, stimulus_mode: str, backend: str) -> str:
    """Render dark-theme dual-panel (`V_in/V_out` + `I_in`) standalone SVG waveform plot."""
    L = _transient_layout(t_ms, v_in, v_out, i_ma, metrics, stimulus_mode, backend, sc=1)
    w, h, ml, pw, ty0, ty1, by0, by1, xf, yvf, yif = (L[k] for k in ("w", "h", "ml", "pw", "ty0", "ty1", "by0", "by1", "xf", "yvf", "yif"))
    verd = str(metrics.get("engineering_verdict", ""))
    vc = "#ef4444" if verd.startswith("FAIL") else ("#f59e0b" if verd.startswith("WARN") else "#10b981")
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" height="{h}" style="font-family:Segoe UI,Arial,sans-serif;background:#0b1020;">',
        f'<rect x="0" y="0" width="{w}" height="{h}" fill="#0b1020"/><rect x="0" y="0" width="{w}" height="76" fill="#111827"/><line x1="0" y1="76" x2="{w}" y2="76" stroke="#1e293b"/>',
        f'<text x="24" y="30" font-size="18.5" font-weight="700" fill="#f8fafc">{html.escape(title)}</text><text x="24" y="52" font-size="12" fill="#94a3b8">{html.escape(L["kpi"])}</text><text x="24" y="70" font-size="11.5" font-weight="600" fill="{vc}">{html.escape(verd)}</text>',
        f'<text x="{ml}" y="{ty0 - 8}" font-size="12.5" font-weight="600" fill="#e2e8f0">Voltage Waveforms — V_in &amp; V_out (V)</text><text x="{ml}" y="{by0 - 8}" font-size="12.5" font-weight="600" fill="#e2e8f0">Supply Input Current — I_in (mA)</text>',
        f'<rect x="{ml}" y="{ty0}" width="{pw}" height="{ty1 - ty0}" fill="#0f172a" stroke="#334155"/><rect x="{ml}" y="{by0}" width="{pw}" height="{by1 - by0}" fill="#0f172a" stroke="#334155"/>',
    ]
    for tt in L["t_ticks"]:
        xv = xf(tt)
        parts.append(f'<line x1="{xv:.1f}" y1="{ty0}" x2="{xv:.1f}" y2="{ty1}" stroke="#263449"/><line x1="{xv:.1f}" y1="{by0}" x2="{xv:.1f}" y2="{by1}" stroke="#263449"/><text x="{xv:.1f}" y="{by1 + 20}" text-anchor="middle" font-size="11.5" fill="#94a3b8">{tt:.3g} ms</text>')
    for (y0, y1, st), yf, unit in ((L["vr"], yvf, " V"), (L["ir"], yif, " mA")):
        yv = y0
        while yv <= y1 + 1e-6:
            py = yf(yv)
            parts.append(f'<line x1="{ml}" y1="{py:.1f}" x2="{ml + pw}" y2="{py:.1f}" stroke="#1e293b"/><text x="{ml - 10}" y="{py + 4:.1f}" text-anchor="end" font-size="11.5" fill="#94a3b8">{yv:g}{unit}</text>')
            yv += st
    if stimulus_mode == "reverse_polarity" and L["vr"][0] <= -0.3 <= L["vr"][1]:
        parts.append(f'<line x1="{ml}" y1="{yvf(-0.3):.1f}" x2="{ml + pw}" y2="{yvf(-0.3):.1f}" stroke="#ef4444" stroke-width="1.3" stroke-dasharray="6,4"/>')
    for ys, yf, col, dsh, lbl in ((v_in, yvf, "#38bdf8", "7,4", "V_in"), (v_out, yvf, "#10b981", "", "V_out"), (i_ma, yif, "#f59e0b", "", "I_in")):
        pts = " ".join(f"{xf(tx):.1f},{yf(vy):.1f}" for tx, vy in zip(t_ms, ys))
        da = f' stroke-dasharray="{dsh}"' if dsh else ""
        parts.append(f'<polyline fill="none" stroke="{col}" stroke-width="2.4"{da} points="{pts}"><title>{lbl}</title></polyline>')
    lx, ly = ml + pw - 196, ty0 + 10
    parts.append(f'<rect x="{lx}" y="{ly}" width="184" height="50" rx="6" fill="#0b1020" fill-opacity="0.92" stroke="#334155"/><line x1="{lx + 12}" y1="{ly + 16}" x2="{lx + 40}" y2="{ly + 16}" stroke="#38bdf8" stroke-width="2.4" stroke-dasharray="6,4"/><text x="{lx + 48}" y="{ly + 20}" font-size="11.5" fill="#e2e8f0">V_in (Source)</text><line x1="{lx + 12}" y1="{ly + 36}" x2="{lx + 40}" y2="{ly + 36}" stroke="#10b981" stroke-width="2.4"/><text x="{lx + 48}" y="{ly + 40}" font-size="11.5" fill="#e2e8f0">V_out (Protected)</text><text x="{ml + pw / 2:.1f}" y="{h - 14}" text-anchor="middle" font-size="13" font-weight="600" fill="#cbd5e1">Time (ms)</text></svg>')
    return "\n".join(parts)


def render_transient_png(t_ms: np.ndarray, v_in: np.ndarray, v_out: np.ndarray, i_ma: np.ndarray, metrics: dict[str, Any], *, title: str, stimulus_mode: str, backend: str) -> bytes:
    """Render 2x-supersampled dark-theme Pillow PNG dual-panel transient plot (ZERO matplotlib)."""
    sc = 2
    L = _transient_layout(t_ms, v_in, v_out, i_ma, metrics, stimulus_mode, backend, sc=sc)
    w, h, ml, pw, ty0, ty1, by0, by1, xf, yvf, yif = (L[k] for k in ("w", "h", "ml", "pw", "ty0", "ty1", "by0", "by1", "xf", "yvf", "yif"))
    img = Image.new("RGB", (w, h), (11, 16, 32))
    draw, ft, fk, fa = ImageDraw.Draw(img), _load_font(18 * sc), _load_font(11 * sc), _load_font(13 * sc)
    _tw = lambda txt, fnt: int(draw.textbbox((0, 0), txt, font=fnt)[2] - draw.textbbox((0, 0), txt, font=fnt)[0])
    verd = str(metrics.get("engineering_verdict", ""))
    v_rgb = (239, 68, 68) if verd.startswith("FAIL") else ((245, 158, 11) if verd.startswith("WARN") else (16, 185, 129))
    draw.rectangle([0, 0, w, 76 * sc], fill=(17, 24, 39))
    draw.line([(0, 76 * sc), (w, 76 * sc)], fill=(30, 41, 59), width=sc)
    for pos, txt, col, fnt in (((24 * sc, 10 * sc), title, (248, 250, 252), ft), ((24 * sc, 36 * sc), L["kpi"], (148, 163, 184), fk), ((24 * sc, 54 * sc), verd, v_rgb, fk), ((ml, ty0 - 20 * sc), "Voltage Waveforms - V_in & V_out (V)", (226, 232, 240), fk), ((ml, by0 - 20 * sc), "Supply Input Current - I_in (mA)", (226, 232, 240), fk)):
        draw.text(pos, txt, fill=col, font=fnt)
    for y0, y1 in ((ty0, ty1), (by0, by1)):
        draw.rectangle([ml, y0, ml + pw, y1], fill=(15, 23, 42))
    for tt in L["t_ticks"]:
        xv = int(round(xf(tt)))
        draw.line([(xv, ty0), (xv, ty1)], fill=(38, 52, 73), width=sc)
        draw.line([(xv, by0), (xv, by1)], fill=(38, 52, 73), width=sc)
        draw.text((xv - _tw(f"{tt:.3g} ms", fk) // 2, by1 + 8 * sc), f"{tt:.3g} ms", fill=(148, 163, 184), font=fk)
    for (y0, y1, st), yf, unit in ((L["vr"], yvf, " V"), (L["ir"], yif, " mA")):
        yv = y0
        while yv <= y1 + 1e-6:
            py, ylbl = int(round(yf(yv))), f"{yv:g}{unit}"
            draw.line([(ml, py), (ml + pw, py)], fill=(30, 41, 59), width=sc)
            draw.text((ml - 10 * sc - _tw(ylbl, fk), py - 7 * sc), ylbl, fill=(148, 163, 184), font=fk)
            yv += st
    if stimulus_mode == "reverse_polarity" and L["vr"][0] <= -0.3 <= L["vr"][1]:
        pl = int(round(yvf(-0.3)))
        for xd in range(ml, ml + pw, 12 * sc):
            draw.line([(xd, pl), (min(ml + pw, xd + 6 * sc), pl)], fill=(239, 68, 68), width=sc)
    for y0, y1 in ((ty0, ty1), (by0, by1)):
        draw.rectangle([ml, y0, ml + pw, y1], outline=(51, 65, 85), width=sc)
    for ys, yf, col, dashed in ((v_in, yvf, (56, 189, 248), True), (v_out, yvf, (16, 185, 129), False), (i_ma, yif, (245, 158, 11), False)):
        pts = [(float(xf(tx)), float(yf(vy))) for tx, vy in zip(t_ms, ys)]
        for seg in ([pts] if not dashed else [[pts[k], pts[k + 1]] for k in range(0, len(pts) - 1, 2)]):
            draw.line(seg, fill=col, width=int(2.4 * sc))
    bx, by = ml + pw - 196 * sc, ty0 + 10 * sc
    draw.rounded_rectangle([bx, by, bx + 184 * sc, by + 50 * sc], radius=6 * sc, fill=(11, 16, 32), outline=(51, 65, 85), width=sc)
    for dy, col, lbl in ((16, (56, 189, 248), "V_in (Source)"), (36, (16, 185, 129), "V_out (Protected)")):
        draw.line([(bx + 12 * sc, by + dy * sc), (bx + 40 * sc, by + dy * sc)], fill=col, width=int(2.4 * sc))
        draw.text((bx + 48 * sc, by + (dy - 7) * sc), lbl, fill=(226, 232, 240), font=fk)
    draw.text((ml + (pw - _tw("Time (ms)", fa)) // 2, h - 26 * sc), "Time (ms)", fill=(203, 213, 225), font=fa)
    buf = io.BytesIO()
    img.resize((w // sc, h // sc), Image.Resampling.LANCZOS).save(buf, format="PNG")
    return buf.getvalue()


# --- 6. Public Entrypoint (`run_spice_transient_simulation`) ---

def run_spice_transient_simulation(
    project_path_or_doc: str | Path | PcbDocument | None = None, *,
    output_dir: str | Path | None = None, elements: list[dict[str, Any]] | None = None,
    input_net: str = "", output_net: str = "", v_nom: float = 5.0,
    stimulus_mode: StimulusMode = "startup_inrush", t_stop_ms: float = 2.0, dt_us: float = 5.0,
    load_ohm: float = 50.0, ngspice_bin: str | Path | None = None, allow_ngspice: bool = True,
    rise_us: float = 50.0, load_step_ma: float | None = None,
) -> dict[str, Any]:
    """Run deterministic large-signal transient simulation (`ngspice -b` Tier 1 or NumPy MNA Tier 2 fallback)."""
    built = build_transient_spice_netlist(
        project_path_or_doc, elements=elements, input_net=input_net, output_net=output_net,
        v_nom=v_nom, stimulus_mode=stimulus_mode, t_stop_ms=t_stop_ms, dt_us=dt_us,
        load_ohm=load_ohm, rise_us=rise_us, load_step_ma=load_step_ma,
    )
    ng_exe = detect_ngspice_executable(ngspice_bin) if ngspice_bin else detect_ngspice_executable()
    ng_avail, warnings, solver_backend, wave = ng_exe is not None, [], "builtin_mna_transient", None
    if allow_ngspice and ng_exe is not None:
        try:
            wave = _run_ngspice_transient(ng_exe, built["cir_text"])
            solver_backend = "ngspice"
        except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
            warnings.append(f"ngspice execution failed ({exc}); fell back to builtin_mna_transient.")
    elif allow_ngspice and not ng_avail:
        warnings.append("ngspice executable not found; ran builtin_mna_transient fallback and exported .cir netlist.")
    if wave is None:
        wave = _solve_mna_transient(built["elements"], source_node=built["source_node"], output_net=built["output_net"], vin_ref=built["vin_ref"], t_stop_s=float(t_stop_ms) * 1e-3, dt_s=float(dt_us) * 1e-6)

    t_s, v_in, v_out, i_in = wave
    metrics = _compute_transient_metrics(t_s, v_in, v_out, i_in, stimulus_mode=stimulus_mode, v_nom=v_nom)
    t_ms, i_ma, artifacts = t_s * 1e3, i_in * 1e3, {}
    plot_title = f"Transient Simulation ({stimulus_mode}): {built['input_net']} -> {built['output_net']}"
    if output_dir is not None:
        out_p = Path(output_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        for key, fname, payload in (
            ("spice_netlist_path", "transient.cir", built["cir_text"]),
            ("transient_svg_path", "transient_plot.svg", render_transient_svg(t_ms, v_in, v_out, i_ma, metrics, title=plot_title, stimulus_mode=stimulus_mode, backend=solver_backend)),
            ("transient_png_path", "transient_plot.png", render_transient_png(t_ms, v_in, v_out, i_ma, metrics, title=plot_title, stimulus_mode=stimulus_mode, backend=solver_backend)),
        ):
            fp = out_p / fname
            fp.write_bytes(payload) if isinstance(payload, bytes) else fp.write_text(payload, encoding="utf-8")
            artifacts[key] = str(fp)
    result: dict[str, Any] = {
        "ok": True, "solver_backend": solver_backend, "ngspice_available": ng_avail,
        "ngspice_executable": str(ng_exe) if ng_exe is not None else None, "stimulus_mode": stimulus_mode,
        "ports": {"input_net": built["input_net"], "output_net": built["output_net"], "v_nom": float(v_nom), "load_ohm": float(load_ohm), "t_stop_ms": float(t_stop_ms), "dt_us": float(dt_us)},
        "extraction": built["extraction"], "element_count": len(built["elements"]), "elements": built["elements"],
        "metrics": metrics, "engineering_verdict": metrics["engineering_verdict"],
        "waveforms": {"t_ms": [round(float(x), 5) for x in t_ms], "v_in_v": [round(float(x), 4) for x in v_in], "v_out_v": [round(float(x), 4) for x in v_out], "i_in_ma": [round(float(x), 3) for x in i_ma]},
        "spice_netlist": built["cir_text"], "artifacts": artifacts, "warnings": warnings,
    }
    if output_dir is not None:
        json_p = Path(output_dir) / "transient_result.json"
        json_p.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        result["artifacts"]["json_path"] = str(json_p)
    return result
