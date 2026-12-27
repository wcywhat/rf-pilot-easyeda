"""Deterministic V1 vs V2 Engineering Revision Diff Engine for EasyEDA Projects.

Compares ANY two EasyEDA project revisions (`old_project_path` V1 vs `new_project_path` V2 —
accepting `.eprj3` directory/file, `.epcb2`, `.epru`, or `.epro2`, whether modified by RF-Pilot AI
or manually edited by a human engineer in EasyEDA) across 4 deterministic dimensions:
1. BOM & JLCPCB SMT Cost Diff (`bom_diff`)
2. Netlist & MCU Pin Migration Diff (`netlist_and_pin_diff`)
3. Physical Copper, Stackup, Impedance & Picosecond Timing Diff (`routing_and_timing_diff`)
4. 86-Rule Preflight Risk Convergence Diff (`risk_diff`)
"""

from __future__ import annotations

from collections import defaultdict
import html
import json
import logging
import math
from pathlib import Path
import re
from typing import Any

from PIL import Image, ImageDraw, ImageFont
from shapely.errors import GEOSException
from shapely.geometry import LineString, Polygon

from rf_pilot.eprj3.geometry import _sample_arc, parse_complex_polygon
from rf_pilot.eprj3.parser import (
    MIL_TO_MM, ArcPrimitive, ComponentPrimitive, LinePrimitive,
    PcbDocument, PourPrimitive, RegionPrimitive, ViaPrimitive, find_epcb2_files, parse_epcb2,
)
from .bus_timing import audit_highspeed_bus_timing
from .cost_down import _classify_part_library, _extract_smd_package, _is_effective_dnp
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon
from .preflight import _match_pad_to_comp, discover_differential_pairs, run_preflight_audit
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    classify_component_role, format_capacitance, format_inductance, format_resistance,
    parse_capacitance_farad, parse_capacitor_voltage_rating, parse_inductance_henry, parse_resistance_ohm,
)

__all__ = [
    "diff_project_versions",
    "generate_project_diff_html_report",
    "render_project_diff_markdown",
    "render_project_diff_png",
]

EXTENDED_FEEDER_FEE_REF_CNY: float = 20.0
EXTENDED_FEEDER_FEE_NOTE: str = (
    "Reference estimate at ~20 CNY per unique non-DNP JLCPCB Extended Part feeder "
    "(standard 3-20 CNY range depending on JLCPCB SMT tier/promotion)."
)
_HEX_UUID_RE = re.compile(r"^[0-9a-f]{32}$", re.IGNORECASE)
_LCSC_RE = re.compile(r"\b(C[1-9]\d{1,8})\b", re.IGNORECASE)
_MCU_HINTS = ("STM32", "ESP32", "GD32", "CH32", "NRF52", "NRF53", "RP2040", "RP2350", "RK35", "ATMEGA", "LPC", "MIMX")
_MPN_PKG_PREFIXES: tuple[tuple[str, str], ...] = (
    ("CL03", "0201"), ("CL05", "0402"), ("CL10", "0603"), ("CL21", "0805"), ("CL31", "1206"),
    ("CM03", "0201"), ("CM05", "0402"), ("CM105", "0603"), ("CM21", "0805"), ("CM316", "1206"),
    ("GRM03", "0201"), ("GJM03", "0201"), ("GRM15", "0402"), ("GJM15", "0402"),
    ("GRM18", "0603"), ("GRM21", "0805"), ("GRM31", "1206"),
)
_SPEC_FIELDS = ("value", "voltage_rating", "package", "manufacturer_part", "supplier_part", "jlcpcb_part_class", "is_dnp")


def _load_ttf_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    px = max(9, int(size_px))
    for name in ("consolab.ttf", "segoeui.ttf", "arialbd.ttf", "arial.ttf", "consola.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=px)
    except TypeError:
        return ImageFont.load_default()


def _resolve_pcb_document(project_path: str | Path) -> tuple[Path, PcbDocument]:
    p = Path(project_path)
    pcb_path = find_epcb2_files(p.parent if (p.is_file() and p.suffix.lower() == ".eprj3") else p)[0]
    return pcb_path, parse_epcb2(pcb_path)


def _clean_attr(val: Any) -> str:
    s = "" if val is None else str(val).strip()
    if not s or s.startswith("={"):
        return ""
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            if isinstance(obj, dict) and obj.get("name"):
                return str(obj["name"]).strip()
        except json.JSONDecodeError:
            pass
    return s


def _extract_lcsc_id(comp: ComponentPrimitive) -> str:
    for key in ("Supplier Part", "LCSC Part"):
        if m := _LCSC_RE.search(_clean_attr(comp.attrs.get(key))):
            return m.group(1).upper()
    for key in ("Manufacturer Part", "DeviceName"):
        if m := re.search(r"_(C[1-9]\d{1,8})$", _clean_attr(comp.attrs.get(key)), re.IGNORECASE):
            return m.group(1).upper()
    return ""


def _extract_package_label(comp: ComponentPrimitive, mpn: str) -> str:
    for key in ("Package", "Supplier Footprint", "FootprintName", "3D Model Title", "Footprint"):
        if (raw := _clean_attr(comp.attrs.get(key))) and not _HEX_UUID_RE.match(raw):
            return raw
    if smd := _extract_smd_package(comp):
        return smd
    mpn_u = mpn.upper()
    for pref, pkg in _MPN_PKG_PREFIXES:
        if mpn_u.startswith(pref):
            return pkg
    return _clean_attr(comp.attrs.get("Footprint"))[:12]


def _snapshot_component(cid: str, comp: ComponentPrimitive, role: str) -> dict[str, Any]:
    des = "" if (raw_d := (comp.designator or "").strip()).startswith("={") else raw_d
    is_dnp = _is_effective_dnp(comp)
    mpn = _clean_attr(comp.attrs.get("Manufacturer Part")) or _extract_device_name(comp)
    if mpn in (des, cid):
        mpn = _clean_attr(comp.attrs.get("Manufacturer Part"))
    lcsc = _extract_lcsc_id(comp)

    val_fmt, val_si = _clean_attr(comp.attrs.get("Value")), None
    if not is_dnp:
        if role == "capacitor" and (cv := parse_capacitance_farad(comp)) is not None:
            val_si, val_fmt = cv, format_capacitance(cv).replace("μ", "u")
        elif role == "resistor" and (rv := parse_resistance_ohm(comp)) is not None:
            val_si, val_fmt = rv, format_resistance(rv)
        elif role == "inductor" and (lv := parse_inductance_henry(comp)) is not None:
            val_si, val_fmt = lv, format_inductance(lv).replace("μ", "u")
    val_str = (val_fmt or _clean_attr(comp.attrs.get("LCSC Part Name")) or _extract_device_name(comp)).replace("μ", "u").strip()

    volt_str = _clean_attr(comp.attrs.get("Voltage Rating"))
    if (v_parsed := (parse_capacitor_voltage_rating(comp) if (role == "capacitor" or not volt_str) else None)) is not None:
        volt_str = f"{v_parsed:g}V"
    elif volt_str and (m_v := re.search(r"(\d+(?:\.\d+)?)\s*V\b", volt_str, re.IGNORECASE)):
        volt_str = f"{float(m_v.group(1)):g}V"

    return {
        "comp_id": cid, "unique_id": _clean_attr(comp.attrs.get("Unique ID")) or cid,
        "designator": des or cid, "has_designator": bool(des), "role": role, "is_dnp": is_dnp,
        "value": val_str, "value_si": val_si, "voltage_rating": volt_str,
        "package": _extract_package_label(comp, mpn), "manufacturer_part": mpn,
        "supplier_part": lcsc, "jlcpcb_part_class": _classify_part_library(comp, lcsc),
        "x_mil": round(float(comp.x), 2), "y_mil": round(float(comp.y), 2),
        "layer_id": int(comp.layer_id), "angle": round(float(comp.angle) % 360.0, 2),
    }


def _build_complete_comp_pins(doc: PcbDocument) -> dict[str, dict[str, str]]:
    comp_pins = {cid: dict(pmap) for cid, pmap in _build_comp_net_maps(doc)[0].items()}
    if doc.pads and doc.components:
        pad_to_comp = _match_pad_to_comp(doc)
        for pid, pad in doc.pads.items():
            if (cid := pad_to_comp.get(pid)) and pad.net_name:
                comp_pins.setdefault(cid, {}).setdefault(str(pad.num or pid), pad.net_name)
    return comp_pins


def _match_components(
    old_snaps: dict[str, dict[str, Any]], new_snaps: dict[str, dict[str, Any]]
) -> tuple[list[tuple[dict[str, Any], dict[str, Any]]], list[dict[str, Any]], list[dict[str, Any]]]:
    matched, used_old, used_new = [], set(), set()
    old_by_des: dict[str, list[str]] = defaultdict(list)
    new_by_des: dict[str, list[str]] = defaultdict(list)
    for cid, sn in sorted(old_snaps.items(), key=lambda kv: kv[1]["designator"]):
        if sn["has_designator"]:
            old_by_des[sn["designator"].upper()].append(cid)
    for cid, sn in sorted(new_snaps.items(), key=lambda kv: kv[1]["designator"]):
        if sn["has_designator"]:
            new_by_des[sn["designator"].upper()].append(cid)
    for udes in sorted(set(old_by_des) & set(new_by_des)):
        for ocid, ncid in zip(old_by_des[udes], new_by_des[udes]):
            matched.append((old_snaps[ocid], new_snaps[ncid]))
            used_old.add(ocid)
            used_new.add(ncid)
    old_by_uid = {sn["unique_id"]: cid for cid, sn in old_snaps.items() if cid not in used_old and sn["unique_id"]}
    for cid, sn in sorted(new_snaps.items(), key=lambda kv: kv[1]["designator"]):
        if cid not in used_new and (ocid := old_by_uid.get(sn["unique_id"])) and ocid not in used_old:
            matched.append((old_snaps[ocid], sn))
            used_old.add(ocid)
            used_new.add(cid)
    removed = [old_snaps[k] for k in sorted(old_snaps, key=lambda c: old_snaps[c]["designator"]) if k not in used_old]
    added = [new_snaps[k] for k in sorted(new_snaps, key=lambda c: new_snaps[c]["designator"]) if k not in used_new]
    matched.sort(key=lambda pair: pair[1]["designator"])
    return matched, added, removed


def _count_unique_extended_feeders(snaps: list[dict[str, Any]]) -> tuple[int, list[str], int]:
    ext_keys, basic_keys = set(), set()
    for sn in snaps:
        if not sn["is_dnp"] and (key := (sn["supplier_part"] or f"{sn['manufacturer_part']}|{sn['value']}|{sn['package']}".strip("|"))):
            if sn["jlcpcb_part_class"] == "Extended Part":
                ext_keys.add(key)
            elif sn["jlcpcb_part_class"] == "Basic Part":
                basic_keys.add(key)
    return len(ext_keys), sorted(ext_keys), len(basic_keys)


def _compute_bom_diff(
    matched: list[tuple[dict[str, Any], dict[str, Any]]],
    added: list[dict[str, Any]], removed: list[dict[str, Any]],
    all_old: list[dict[str, Any]], all_new: list[dict[str, Any]],
) -> dict[str, Any]:
    modified, relocated, dnp_transitions = [], [], []
    for old_s, new_s in matched:
        changed = ["designator"] if old_s["designator"] != new_s["designator"] else []
        for fld in _SPEC_FIELDS:
            if fld == "value":
                if old_s["value_si"] is not None and new_s["value_si"] is not None and old_s["role"] == new_s["role"]:
                    if abs(old_s["value_si"] - new_s["value_si"]) / max(abs(old_s["value_si"]), abs(new_s["value_si"]), 1e-18) > 1e-3:
                        changed.append("value")
                elif old_s["value"].lower() != new_s["value"].lower():
                    changed.append("value")
            elif old_s[fld] != new_s[fld]:
                changed.append(fld)
        if old_s["is_dnp"] != new_s["is_dnp"]:
            dnp_transitions.append({"designator": new_s["designator"], "old_is_dnp": old_s["is_dnp"], "new_is_dnp": new_s["is_dnp"], "transition": "DNP -> POPULATED" if old_s["is_dnp"] else "POPULATED -> DNP"})
        if changed:
            modified.append({
                "designator": new_s["designator"], "old_designator": old_s["designator"], "changed_fields": changed,
                "old": {k: old_s[k] for k in ("designator", *_SPEC_FIELDS)}, "new": {k: new_s[k] for k in ("designator", *_SPEC_FIELDS)},
                "old_value": old_s["value"], "new_value": new_s["value"], "old_voltage_rating": old_s["voltage_rating"], "new_voltage_rating": new_s["voltage_rating"],
                "old_package": old_s["package"], "new_package": new_s["package"], "old_manufacturer_part": old_s["manufacturer_part"], "new_manufacturer_part": new_s["manufacturer_part"],
                "old_supplier_part": old_s["supplier_part"], "new_supplier_part": new_s["supplier_part"], "old_part_class": old_s["jlcpcb_part_class"], "new_part_class": new_s["jlcpcb_part_class"],
            })
        dx, dy = round(new_s["x_mil"] - old_s["x_mil"], 2), round(new_s["y_mil"] - old_s["y_mil"], 2)
        dist, ang_diff = round(math.hypot(dx, dy), 2), abs(((new_s["angle"] - old_s["angle"] + 180.0) % 360.0) - 180.0)
        if dist > 0.5 or old_s["layer_id"] != new_s["layer_id"] or ang_diff > 0.5:
            relocated.append({
                "designator": new_s["designator"], "old_x_mil": old_s["x_mil"], "old_y_mil": old_s["y_mil"], "new_x_mil": new_s["x_mil"], "new_y_mil": new_s["y_mil"],
                "dx_mil": dx, "dy_mil": dy, "distance_moved_mil": dist, "old_layer": old_s["layer_id"], "new_layer": new_s["layer_id"],
                "layer_transition": f"L{old_s['layer_id']} -> L{new_s['layer_id']}", "old_angle": old_s["angle"], "new_angle": new_s["angle"],
                "angle_transition": f"{old_s['angle']:g}deg -> {new_s['angle']:g}deg",
            })
    ext_b, ext_lb, bas_b = _count_unique_extended_feeders(all_old)
    ext_a, ext_la, bas_a = _count_unique_extended_feeders(all_new)
    return {
        "total_components_before": len(all_old), "total_components_after": len(all_new),
        "added_components": added, "removed_components": removed, "modified_components": modified,
        "relocated_components": relocated, "dnp_transitions": dnp_transitions,
        "extended_unique_before": ext_b, "extended_unique_after": ext_a, "extended_unique_delta": ext_a - ext_b,
        "basic_unique_before": bas_b, "basic_unique_after": bas_a,
        "estimated_feeder_fee_delta_cny": round((ext_a - ext_b) * EXTENDED_FEEDER_FEE_REF_CNY, 2),
        "feeder_fee_unit_cny": EXTENDED_FEEDER_FEE_REF_CNY, "feeder_fee_note": EXTENDED_FEEDER_FEE_NOTE,
        "extended_parts_before": ext_lb, "extended_parts_after": ext_la,
    }


def _collect_all_nets(doc: PcbDocument, comp_pins: dict[str, dict[str, str]]) -> set[str]:
    nets = {n.strip() for pmap in comp_pins.values() for n in pmap.values() if n and n.strip()}
    nets |= {p.net_name.strip() for p in doc.pads.values() if p.net_name and p.net_name.strip()}
    nets |= {l.net_name.strip() for l in doc.lines.values() if l.net_name and l.net_name.strip() and l.layer_id != 11}
    nets |= {a.net_name.strip() for a in doc.arcs.values() if a.net_name and a.net_name.strip() and a.layer_id != 11}
    nets |= {pr.net_name.strip() for pr in doc.pours.values() if pr.net_name and pr.net_name.strip()}
    return nets


def _select_primary_mcu_cid(doc: PcbDocument, snaps: dict[str, dict[str, Any]], comp_pins: dict[str, dict[str, str]]) -> str | None:
    best: tuple[int, int, str] | None = None
    for cid, sn in snaps.items():
        des_u = sn["designator"].upper()
        pin_cnt = max(len(comp_pins.get(cid, {})), len(doc.component_pin_meta.get(cid, {})))
        if (des_u.startswith("U") or sn["role"] == "ic") and (pin_cnt >= 4 or des_u.startswith("U")):
            mcu_bonus = 1 if any(h in f"{sn['manufacturer_part']} {sn['value']}".upper() for h in _MCU_HINTS) else 0
            cand = (1 if des_u.startswith("U") else 0, pin_cnt * 10 + mcu_bonus, cid)
            if best is None or cand[:2] > best[:2]:
                best = cand
    return best[2] if best else None


def _pin_sort_key(pnum: str) -> tuple[int, int | str, str]:
    s = str(pnum).strip()
    return (0, int(s), s) if s.isdigit() else (1, len(s), s)


def _compute_netlist_and_pin_diff(
    doc_old: PcbDocument, doc_new: PcbDocument,
    old_snaps: dict[str, dict[str, Any]], new_snaps: dict[str, dict[str, Any]],
    matched: list[tuple[dict[str, Any], dict[str, Any]]],
    old_pins: dict[str, dict[str, str]], new_pins: dict[str, dict[str, str]],
) -> dict[str, Any]:
    old_nets, new_nets = _collect_all_nets(doc_old, old_pins), _collect_all_nets(doc_new, new_pins)
    rewired_pins = []
    for old_s, new_s in matched:
        ocid, ncid = old_s["comp_id"], new_s["comp_id"]
        opmap, npmap = old_pins.get(ocid, {}), new_pins.get(ncid, {})
        ometa, nmeta = doc_old.component_pin_meta.get(ocid, {}), doc_new.component_pin_meta.get(ncid, {})
        for pnum in sorted(set(opmap) | set(npmap), key=_pin_sort_key):
            onet, nnet = (opmap.get(pnum) or "").strip(), (npmap.get(pnum) or "").strip()
            if onet != nnet:
                des = new_s["designator"]
                pname = (nmeta.get(pnum, {}).get("name") or ometa.get(pnum, {}).get("name") or "").strip()
                rewired_pins.append({"designator": des, "pin_num": pnum, "pin_ref": f"{des}.{pnum}", "pin_name": pname, "old_net": onet, "new_net": nnet, "transition": f"{des}.{pnum}: {onet or 'NC'} -> {nnet or 'NC'}"})

    old_mcu_cid, new_mcu_cid = _select_primary_mcu_cid(doc_old, old_snaps, old_pins), _select_primary_mcu_cid(doc_new, new_snaps, new_pins)
    if old_mcu_cid and new_mcu_cid:
        old_des_u = old_snaps[old_mcu_cid]["designator"].upper()
        if (same_new := next((cid for cid, sn in new_snaps.items() if sn["designator"].upper() == old_des_u), None)) and len(new_pins.get(same_new, {})) >= max(4, len(new_pins.get(new_mcu_cid, {})) // 2):
            new_mcu_cid = same_new

    mcu_changed, mcu_summary, mcu_table = False, None, []
    if old_mcu_cid and new_mcu_cid:
        omcu, nmcu = old_snaps[old_mcu_cid], new_snaps[new_mcu_cid]
        opmap = {k: v.strip() for k, v in old_pins.get(old_mcu_cid, {}).items() if v.strip()}
        npmap = {k: v.strip() for k, v in new_pins.get(new_mcu_cid, {}).items() if v.strip()}
        ometa, nmeta = doc_old.component_pin_meta.get(old_mcu_cid, {}), doc_new.component_pin_meta.get(new_mcu_cid, {})
        part_changed = (omcu["manufacturer_part"].upper() != nmcu["manufacturer_part"].upper()) or (omcu["value"].upper() != nmcu["value"].upper())
        pkg_changed, pins_changed = (omcu["package"].upper() != nmcu["package"].upper()), (opmap != npmap)
        mcu_changed = bool(part_changed or pkg_changed or pins_changed)
        if mcu_changed:
            old_net_pins: dict[str, list[str]] = defaultdict(list)
            new_net_pins: dict[str, list[str]] = defaultdict(list)
            for pn, nv in sorted(opmap.items(), key=lambda kv: _pin_sort_key(kv[0])):
                old_net_pins[nv].append(pn)
            for pn, nv in sorted(npmap.items(), key=lambda kv: _pin_sort_key(kv[0])):
                new_net_pins[nv].append(pn)
            handled_o, handled_n = set(), set()
            for net in sorted(set(old_net_pins) & set(new_net_pins)):
                opl, npl = old_net_pins[net], new_net_pins[net]
                if opl != npl:
                    mcu_table.append({"net_name": net, "old_pin": ",".join(opl), "old_pin_name": ",".join(ometa.get(p, {}).get("name", "") for p in opl).strip(","), "new_pin": ",".join(npl), "new_pin_name": ",".join(nmeta.get(p, {}).get("name", "") for p in npl).strip(","), "old_net": net, "new_net": net, "status": "PIN_MIGRATED"})
                    handled_o.update(opl)
                    handled_n.update(npl)
            for pn in sorted(set(opmap) | set(npmap), key=_pin_sort_key):
                onet, nnet = opmap.get(pn, ""), npmap.get(pn, "")
                if onet == nnet or (pn in handled_o and pn in handled_n) or (pn in handled_o and not nnet) or (pn in handled_n and not onet):
                    continue
                mcu_table.append({"net_name": nnet or onet, "old_pin": pn if onet else "", "old_pin_name": ometa.get(pn, {}).get("name", "") if onet else "", "new_pin": pn if nnet else "", "new_pin_name": nmeta.get(pn, {}).get("name", "") if nnet else "", "old_net": onet, "new_net": nnet, "status": "NET_REWIRED" if (onet and nnet) else ("PIN_ASSIGNED" if nnet else "PIN_FREED")})
            if not mcu_table:
                mcu_table = [{"net_name": npmap[pn], "old_pin": pn, "old_pin_name": ometa.get(pn, {}).get("name", ""), "new_pin": pn, "new_pin_name": nmeta.get(pn, {}).get("name", ""), "old_net": opmap.get(pn, ""), "new_net": npmap[pn], "status": "DROP_IN_PRESERVED"} for pn in sorted(npmap, key=_pin_sort_key)]
            mcu_summary = {"old_designator": omcu["designator"], "new_designator": nmcu["designator"], "old_part": omcu["manufacturer_part"] or omcu["value"], "new_part": nmcu["manufacturer_part"] or nmcu["value"], "old_package": omcu["package"], "new_package": nmcu["package"], "old_pin_count": len(opmap), "new_pin_count": len(npmap), "part_changed": part_changed, "package_changed": pkg_changed, "pins_changed": pins_changed}

    return {"total_nets_before": len(old_nets), "total_nets_after": len(new_nets), "added_nets": sorted(new_nets - old_nets), "removed_nets": sorted(old_nets - new_nets), "rewired_pins": rewired_pins, "mcu_changed": mcu_changed, "mcu_summary": mcu_summary, "mcu_pin_migration_table": mcu_table}


def _board_dimensions_mm(doc: PcbDocument) -> tuple[float, float]:
    if (bpoly := _board_bounds_polygon(doc)) is not None and not bpoly.is_empty:
        x0, y0, x1, y1 = bpoly.bounds
        return round((x1 - x0) * MIL_TO_MM, 2), round((y1 - y0) * MIL_TO_MM, 2)
    xs = [l.start_x for l in doc.lines.values()] + [l.end_x for l in doc.lines.values()] + [c.x for c in doc.components.values()]
    ys = [l.start_y for l in doc.lines.values()] + [l.end_y for l in doc.lines.values()] + [c.y for c in doc.components.values()]
    return (round((max(xs) - min(xs)) * MIL_TO_MM, 2), round((max(ys) - min(ys)) * MIL_TO_MM, 2)) if (xs and ys) else (0.0, 0.0)


def _pour_stats(doc: PcbDocument) -> tuple[int, float]:
    area_mil2 = sum(float(g.area) for pr in doc.pours.values() if (g := parse_complex_polygon(pr.path)) is not None and not g.is_empty)
    return len(doc.pours), round(area_mil2 * (MIL_TO_MM ** 2), 2)


def _poly_geom_signature(path: list[Any]) -> tuple[Any, ...]:
    g = parse_complex_polygon(path)
    if g is None or g.is_empty:
        return ()
    bx0, by0, bx1, by1 = g.bounds
    return (round(float(g.area), 1), round(bx0, 1), round(by0, 1), round(bx1, 1), round(by1, 1))


def _region_key(rg: RegionPrimitive) -> tuple[Any, ...]:
    ptypes = tuple(sorted(str(x).upper() for x in (rg.prohibit_types or [])))
    return (int(rg.layer_id), str(rg.region_type or "").upper(), ptypes, _poly_geom_signature(rg.path))


def _pour_key(pr: PourPrimitive) -> tuple[Any, ...]:
    return (str(pr.net_name or "").strip(), int(pr.layer_id), _poly_geom_signature(pr.path))


def _serialize_region_item(rg: RegionPrimitive) -> dict[str, Any]:
    g = parse_complex_polygon(rg.path)
    area_mm2 = round(float(g.area) * (MIL_TO_MM ** 2), 2) if (g is not None and not g.is_empty) else 0.0
    bbox = [round(v, 2) for v in g.bounds] if (g is not None and not g.is_empty) else None
    return {
        "id": rg.id,
        "name": rg.name or "",
        "layer_id": int(rg.layer_id),
        "region_type": str(rg.region_type or "PROHIBIT"),
        "prohibit_types": list(rg.prohibit_types or []),
        "area_mm2": area_mm2,
        "bbox_mil": bbox,
    }


def _serialize_pour_item(pr: PourPrimitive) -> dict[str, Any]:
    g = parse_complex_polygon(pr.path)
    area_mm2 = round(float(g.area) * (MIL_TO_MM ** 2), 2) if (g is not None and not g.is_empty) else 0.0
    bbox = [round(v, 2) for v in g.bounds] if (g is not None and not g.is_empty) else None
    return {
        "id": pr.id,
        "name": pr.name or "",
        "net_name": pr.net_name or "",
        "layer_id": int(pr.layer_id),
        "area_mm2": area_mm2,
        "bbox_mil": bbox,
    }


def _line_key(ln: LinePrimitive) -> tuple[Any, ...]:
    p1, p2 = (round(ln.start_x, 1), round(ln.start_y, 1)), (round(ln.end_x, 1), round(ln.end_y, 1))
    return (ln.net_name, ln.layer_id, *(p1 if p1 <= p2 else p2), *(p2 if p1 <= p2 else p1), round(ln.width, 2))


def _arc_key(ar: ArcPrimitive) -> tuple[Any, ...]:
    return (ar.net_name, ar.layer_id, round(ar.start_x, 1), round(ar.start_y, 1), round(ar.end_x, 1), round(ar.end_y, 1), round(ar.angle, 1), round(ar.width, 2))


def _via_key(v: ViaPrimitive) -> tuple[Any, ...]:
    return (v.net_name, round(v.center_x, 1), round(v.center_y, 1), round(v.via_diameter, 1), round(v.hole_diameter, 1))


def _summarize_net_copper(lines: list[LinePrimitive], arcs: list[ArcPrimitive], via_cnt: int) -> dict[str, Any]:
    line_len, arc_len, w_sum, layers, sig, pts = 0.0, 0.0, 0.0, set(), [], []
    for ln in lines:
        if (seg := math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)) > 1e-6:
            line_len += seg
            w_sum += ln.width * seg
            layers.add(ln.layer_id)
            sig.append(_line_key(ln))
            pts.extend([(ln.start_x, ln.start_y), ((ln.start_x + ln.end_x) * 0.5, (ln.start_y + ln.end_y) * 0.5), (ln.end_x, ln.end_y)])
    for ar in arcs:
        if (al := ar.length_mil) > 1e-6:
            arc_len += al
            w_sum += ar.width * al
            layers.add(ar.layer_id)
            sig.append(_arc_key(ar))
            pts.extend([(ar.start_x, ar.start_y), (ar.end_x, ar.end_y)])
    tot = line_len + arc_len
    sig.sort()
    return {"length_mil": round(tot, 2), "arc_length_mil": round(arc_len, 2), "arc_count": len(arcs), "width_mil": round((w_sum / tot) if tot > 0 else 0.0, 2), "layers": sorted(layers), "via_count": via_cnt, "sig": tuple(sig), "pts": pts}


def _geometry_shifted_over_tol(pts_a: list[tuple[float, float]], pts_b: list[tuple[float, float]], tol: float = 0.5) -> bool:
    if not pts_a or not pts_b or len(pts_a) > 400 or len(pts_b) > 400:
        return bool(pts_a) != bool(pts_b)
    tol2 = tol * tol
    return any(min((ax - bx) ** 2 + (ay - by) ** 2 for bx, by in pts_b) > tol2 for ax, ay in pts_a) or any(min((bx - ax) ** 2 + (by - ay) ** 2 for ax, ay in pts_a) > tol2 for bx, by in pts_b)


def _index_routed_copper(doc: PcbDocument) -> dict[str, dict[str, Any]]:
    l_by: dict[str, list[LinePrimitive]] = defaultdict(list)
    a_by: dict[str, list[ArcPrimitive]] = defaultdict(list)
    v_by: dict[str, int] = defaultdict(int)
    for ln in doc.lines.values():
        if ln.net_name and ln.layer_id != 11:
            l_by[ln.net_name].append(ln)
    for ar in doc.arcs.values():
        if ar.net_name and ar.layer_id != 11:
            a_by[ar.net_name].append(ar)
    for v in doc.vias.values():
        if v.net_name:
            v_by[v.net_name] += 1
    return {n: _summarize_net_copper(l_by.get(n, []), a_by.get(n, []), v_by.get(n, 0)) for n in (set(l_by) | set(a_by) | set(v_by))}


def _compute_routing_and_timing_diff(doc_old: PcbDocument, doc_new: PcbDocument, *, run_bus_timing_diff: bool = True) -> dict[str, Any]:
    cu_old, cu_new = (doc_old.copper_layer_ids() or [1, 2]), (doc_new.copper_layer_ids() or [1, 2])
    ow, oh = _board_dimensions_mm(doc_old)
    nw, nh = _board_dimensions_mm(doc_new)
    p_cnt_o, p_area_o = _pour_stats(doc_old)
    p_cnt_n, p_area_n = _pour_stats(doc_new)
    stackup_diff = {
        "copper_layers_before": len(cu_old), "copper_layers_after": len(cu_new), "stackup_transition": f"{len(cu_old)}L -> {len(cu_new)}L",
        "stackup_changed": len(cu_old) != len(cu_new) or cu_old != cu_new, "layer_ids_before": cu_old, "layer_ids_after": cu_new,
        "layer_names_before": [doc_old.layers[l].layer_name if l in doc_old.layers else f"L{l}" for l in cu_old],
        "layer_names_after": [doc_new.layers[l].layer_name if l in doc_new.layers else f"L{l}" for l in cu_new],
        "board_width_before_mm": ow, "board_height_before_mm": oh, "board_width_after_mm": nw, "board_height_after_mm": nh,
        "outline_before_mm": f"{ow:.2f} x {oh:.2f} mm", "outline_after_mm": f"{nw:.2f} x {nh:.2f} mm",
        "outline_changed": abs(nw - ow) > 0.05 or abs(nh - oh) > 0.05,
        "pour_count_before": p_cnt_o, "pour_count_after": p_cnt_n, "pour_area_before_mm2": p_area_o, "pour_area_after_mm2": p_area_n, "pour_area_delta_mm2": round(p_area_n - p_area_o, 2),
        "region_count_before": len(doc_old.regions), "region_count_after": len(doc_new.regions),
    }

    old_rk_set = {_region_key(r) for r in doc_old.regions.values() if _poly_geom_signature(r.path)}
    new_rk_set = {_region_key(r) for r in doc_new.regions.values() if _poly_geom_signature(r.path)}
    added_regions = [_serialize_region_item(r) for r in doc_new.regions.values() if _poly_geom_signature(r.path) and _region_key(r) not in old_rk_set]
    removed_regions = [_serialize_region_item(r) for r in doc_old.regions.values() if _poly_geom_signature(r.path) and _region_key(r) not in new_rk_set]
    region_diff = {
        "count_before": len(doc_old.regions),
        "count_after": len(doc_new.regions),
        "added_count": len(added_regions),
        "removed_count": len(removed_regions),
        "changed": bool(added_regions or removed_regions),
        "added_regions": added_regions,
        "removed_regions": removed_regions,
    }

    old_pk_set = {_pour_key(p) for p in doc_old.pours.values() if _poly_geom_signature(p.path)}
    new_pk_set = {_pour_key(p) for p in doc_new.pours.values() if _poly_geom_signature(p.path)}
    added_pours = [_serialize_pour_item(p) for p in doc_new.pours.values() if _poly_geom_signature(p.path) and _pour_key(p) not in old_pk_set]
    removed_pours = [_serialize_pour_item(p) for p in doc_old.pours.values() if _poly_geom_signature(p.path) and _pour_key(p) not in new_pk_set]
    pour_diff = {
        "count_before": p_cnt_o,
        "count_after": p_cnt_n,
        "area_before_mm2": p_area_o,
        "area_after_mm2": p_area_n,
        "area_delta_mm2": round(p_area_n - p_area_o, 2),
        "added_or_resized_count": len(added_pours),
        "removed_or_replaced_count": len(removed_pours),
        "changed": bool(added_pours or removed_pours),
        "added_or_resized_pours": added_pours,
        "removed_or_replaced_pours": removed_pours,
    }

    old_cu, new_cu = _index_routed_copper(doc_old), _index_routed_copper(doc_new)
    empty_cu = {"length_mil": 0.0, "arc_length_mil": 0.0, "arc_count": 0, "width_mil": 0.0, "layers": [], "via_count": 0, "sig": (), "pts": []}
    net_trace_diffs = []
    for net in sorted(set(old_cu) | set(new_cu)):
        oc, nc = old_cu.get(net, empty_cu), new_cu.get(net, empty_cu)
        d_via = nc["via_count"] - oc["via_count"]
        if oc["sig"] == nc["sig"] and d_via == 0:
            continue
        d_len, d_w, layers_changed = round(nc["length_mil"] - oc["length_mil"], 2), round(nc["width_mil"] - oc["width_mil"], 2), (oc["layers"] != nc["layers"])
        geom_moved = False
        if abs(d_len) <= 0.5 and abs(d_w) <= 0.05 and not layers_changed and d_via == 0:
            geom_moved = _geometry_shifted_over_tol(oc["pts"], nc["pts"], tol=0.5)
            if not geom_moved:
                continue
        if oc["length_mil"] == 0.0 and nc["length_mil"] > 0.0:
            status = "ADDED_ROUTING"
        elif oc["length_mil"] > 0.0 and nc["length_mil"] == 0.0:
            status = "REMOVED_ROUTING"
        elif abs(d_w) > 0.1 and abs(d_len) <= 2.0:
            status = "WIDENED" if d_w > 0 else "SLIMMED"
        elif geom_moved or layers_changed:
            status = "REROUTED"
        elif abs(d_len) > 0.5:
            status = "LENGTH_TUNED"
        else:
            status = "VIA_OR_LAYER_UPDATED"
        net_trace_diffs.append({
            "net_name": net, "change_status": status, "old_width_mil": oc["width_mil"], "new_width_mil": nc["width_mil"], "delta_width_mil": d_w,
            "width_transition": f"{oc['width_mil']:.2f} -> {nc['width_mil']:.2f} mil", "old_length_mil": oc["length_mil"], "new_length_mil": nc["length_mil"], "delta_length_mil": d_len,
            "length_transition": f"{oc['length_mil']:.2f} -> {nc['length_mil']:.2f} mil", "old_arc_length_mil": oc["arc_length_mil"], "new_arc_length_mil": nc["arc_length_mil"],
            "old_layers": oc["layers"], "new_layers": nc["layers"], "layers_transition": f"{oc['layers']} -> {nc['layers']}",
            "old_via_count": oc["via_count"], "new_via_count": nc["via_count"], "delta_via_count": d_via,
        })

    pairs_old, pairs_new = {(p, n): tz for p, n, tz in discover_differential_pairs(doc_old)}, {(p, n): tz for p, n, tz in discover_differential_pairs(doc_new)}
    diff_pair_diffs = []
    for p_net, n_net in sorted(set(pairs_old) | set(pairs_new)):
        tz = pairs_new.get((p_net, n_net), pairs_old.get((p_net, n_net), 90.0))
        d_old = d_new = None
        if (p_net, n_net) in pairs_old:
            try:
                d_old = analyze_diff_pair(doc_old, p_net, n_net, target_zdiff_ohm=tz)
            except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
                logging.getLogger(__name__).warning("Old-revision diff-pair analysis failed on %s/%s: %s", p_net, n_net, exc)
        if (p_net, n_net) in pairs_new:
            try:
                d_new = analyze_diff_pair(doc_new, p_net, n_net, target_zdiff_ohm=tz)
            except (ValueError, TypeError, ZeroDivisionError, RuntimeError, GEOSException) as exc:
                logging.getLogger(__name__).warning("New-revision diff-pair analysis failed on %s/%s: %s", p_net, n_net, exc)
        if d_old is None and d_new is None:
            continue
        oz, nz = (d_old.z_diff_ohm if d_old else None), (d_new.z_diff_ohm if d_new else None)
        osk, nsk = (d_old.length_skew_mil if d_old else None), (d_new.length_skew_mil if d_new else None)
        osc, nsc = (d_old.health_score if d_old else None), (d_new.health_score if d_new else None)
        changed = ((d_old is None) != (d_new is None)) or (oz is not None and nz is not None and abs(nz - oz) > 0.1) or (osk is not None and nsk is not None and abs(nsk - osk) > 0.2) or osc != nsc
        diff_pair_diffs.append({"pair_name": f"{p_net}/{n_net}", "pos_net": p_net, "neg_net": n_net, "target_zdiff_ohm": tz, "old_z_diff_ohm": oz, "new_z_diff_ohm": nz, "delta_z_diff_ohm": round(nz - oz, 2) if (oz is not None and nz is not None) else None, "old_skew_mil": osk, "new_skew_mil": nsk, "delta_skew_mil": round(nsk - osk, 2) if (osk is not None and nsk is not None) else None, "old_score": osc, "new_score": nsc, "changed": changed})

    bus_timing_diffs = []
    if run_bus_timing_diff:
        g_old = {g.group_name: g for g in audit_highspeed_bus_timing(doc_old).bus_groups}
        g_new = {g.group_name: g for g in audit_highspeed_bus_timing(doc_new).bus_groups}
        for gname in sorted(set(g_old) | set(g_new)):
            bo, bn = g_old.get(gname), g_new.get(gname)
            sb, sa, pb, pa = (bo.skew_ps if bo else None), (bn.skew_ps if bn else None), (bo.passed if bo else None), (bn.passed if bn else None)
            d_ps = round(sa - sb, 2) if (sb is not None and sa is not None) else None
            changed = (bo is None) != (bn is None) or (d_ps is not None and abs(d_ps) > 0.02) or (pb != pa)
            ref = bn or bo
            b_lbl, a_lbl = (("PASS" if pb else "FAIL") if pb is not None else "N/A"), (("PASS" if pa else "FAIL") if pa is not None else "N/A")
            bus_timing_diffs.append({"group_name": gname, "bus_type": ref.bus_type if ref else "", "max_allowed_skew_ps": ref.max_allowed_skew_ps if ref else 0.0, "skew_before_ps": sb, "skew_after_ps": sa, "delta_skew_ps": d_ps, "passed_before": pb, "passed_after": pa, "status_transition": f"{b_lbl} -> {a_lbl}", "length_skew_before_mil": bo.length_skew_mil if bo else None, "length_skew_after_mil": bn.length_skew_mil if bn else None, "changed": changed})

    return {"stackup_diff": stackup_diff, "region_diff": region_diff, "pour_diff": pour_diff, "changed_net_count": len(net_trace_diffs), "net_trace_diffs": net_trace_diffs, "diff_pair_diffs": diff_pair_diffs, "changed_diff_pair_count": sum(1 for d in diff_pair_diffs if d["changed"]), "bus_timing_enabled": run_bus_timing_diff, "bus_timing_diffs": bus_timing_diffs, "changed_bus_group_count": sum(1 for b in bus_timing_diffs if b["changed"])}


def _finding_fingerprint(f: Any) -> tuple[str, str, tuple[str, ...]]:
    return (str(f.code), str(f.net_name or "").strip(), tuple(sorted(str(d).strip() for d in (f.designators or []) if str(d).strip())))


def _serialize_finding(f: Any, fp: tuple[str, str, tuple[str, ...]]) -> dict[str, Any]:
    return {"code": f.code, "severity": f.severity, "confidence": f.confidence, "category": f.category, "net_name": f.net_name, "designators": list(f.designators or []), "location_mil": list(f.location_mil) if f.location_mil else None, "message": f.message, "fingerprint": [fp[0], fp[1], list(fp[2])]}


def _compute_risk_diff(doc_old: PcbDocument, doc_new: PcbDocument, *, enabled: bool = True) -> dict[str, Any]:
    if not enabled:
        return {"enabled": False, "total_before": 0, "total_after": 0, "delta_total": 0, "critical_before": 0, "critical_after": 0, "delta_critical": 0, "bringup_ready_before": None, "bringup_ready_after": None, "eliminated_count": 0, "newly_introduced_count": 0, "persisting_count": 0, "eliminated_findings": [], "newly_introduced_findings": [], "persisting_findings": []}
    pf_old, pf_new = run_preflight_audit(doc_old), run_preflight_audit(doc_new)
    old_by_fp: dict[tuple[str, str, tuple[str, ...]], list[Any]] = defaultdict(list)
    new_by_fp: dict[tuple[str, str, tuple[str, ...]], list[Any]] = defaultdict(list)
    for f in pf_old.findings:
        old_by_fp[_finding_fingerprint(f)].append(f)
    for f in pf_new.findings:
        new_by_fp[_finding_fingerprint(f)].append(f)
    eliminated, newly_introduced, persisting = [], [], []
    for fp in sorted(set(old_by_fp) | set(new_by_fp)):
        olist, nlist = old_by_fp.get(fp, []), new_by_fp.get(fp, [])
        if not olist:
            newly_introduced.extend(_serialize_finding(nf, fp) for nf in nlist)
            continue
        if not nlist:
            eliminated.extend(_serialize_finding(of, fp) for of in olist)
            continue
        cands = sorted((math.hypot(nf.location_mil[0] - of.location_mil[0], nf.location_mil[1] - of.location_mil[1]) if (of.location_mil and nf.location_mil) else float(abs(oi - ni)), oi, ni) for oi, of in enumerate(olist) for ni, nf in enumerate(nlist))
        paired_o, paired_n = set(), set()
        for _, oi, ni in cands:
            if oi not in paired_o and ni not in paired_n:
                paired_o.add(oi)
                paired_n.add(ni)
                persisting.append(_serialize_finding(nlist[ni], fp))
        eliminated.extend(_serialize_finding(of, fp) for oi, of in enumerate(olist) if oi not in paired_o)
        newly_introduced.extend(_serialize_finding(nf, fp) for ni, nf in enumerate(nlist) if ni not in paired_n)
    return {"enabled": True, "total_before": len(pf_old.findings), "total_after": len(pf_new.findings), "delta_total": len(pf_new.findings) - len(pf_old.findings), "critical_before": pf_old.confirmed_critical_count, "critical_after": pf_new.confirmed_critical_count, "delta_critical": pf_new.confirmed_critical_count - pf_old.confirmed_critical_count, "bringup_ready_before": pf_old.bringup_ready, "bringup_ready_after": pf_new.bringup_ready, "eliminated_count": len(eliminated), "newly_introduced_count": len(newly_introduced), "persisting_count": len(persisting), "eliminated_findings": eliminated, "newly_introduced_findings": newly_introduced, "persisting_findings": persisting}


def render_project_diff_markdown(diff: dict[str, Any]) -> str:
    bom, net, rt, rk = diff["bom_diff"], diff["netlist_and_pin_diff"], diff["routing_and_timing_diff"], diff["risk_diff"]
    stk = rt["stackup_diff"]
    lines = [
        f"# Engineering Revision Diff Report (`{diff['project_name']}`)", "",
        f"- **V1 Baseline**: `{diff['old_pcb_path']}`", f"- **V2 Revision**: `{diff['new_pcb_path']}`",
        f"- **Stackup & Outline**: `{stk['stackup_transition']}` | `{stk['outline_before_mm']}` -> `{stk['outline_after_mm']}` | Pours `{stk['pour_count_before']} -> {stk['pour_count_after']}` (`{stk['pour_area_delta_mm2']:+.2f} mm2`)",
        f"- **JLCPCB SMT Extended Feeders**: `{bom['extended_unique_before']} -> {bom['extended_unique_after']}` (`{bom['estimated_feeder_fee_delta_cny']:+.2f} CNY` ref delta)",
    ]
    if rk.get("enabled"):
        lines.append(f"- **103-Rule Preflight Convergence**: Total `{rk['total_before']} -> {rk['total_after']}` (Critical `{rk['critical_before']} -> {rk['critical_after']}`, Eliminated `{len(rk['eliminated_findings'])}`, Regressions `{len(rk['newly_introduced_findings'])}`, Bring-up Ready `{rk['bringup_ready_before']} -> {rk['bringup_ready_after']}`)")
    lines.extend(["", "## 1. BOM & JLCPCB SMT Cost Diff", ""])
    if bom["added_components"] or bom["removed_components"] or bom["modified_components"]:
        lines.extend(["| Status | Designator | Value | Voltage | Package | MPN | LCSC | JLCPCB Class |", "|---|---|---|---|---|---|---|---|"])
        for tag, items in (("ADDED", bom["added_components"]), ("REMOVED", bom["removed_components"])):
            lines.extend(f"| {tag} | `{c['designator']}` | {c['value']} | {c['voltage_rating']} | {c['package']} | `{c['manufacturer_part']}` | `{c['supplier_part']}` | {c['jlcpcb_part_class']} |" for c in items)
        lines.extend(f"| MODIFIED | `{m['designator']}` | {m['old_value']} -> {m['new_value']} | {m['old_voltage_rating']} -> {m['new_voltage_rating']} | {m['old_package']} -> {m['new_package']} | `{m['old_manufacturer_part']}` -> `{m['new_manufacturer_part']}` | `{m['old_supplier_part']}` -> `{m['new_supplier_part']}` | {m['old_part_class']} -> {m['new_part_class']} |" for m in bom["modified_components"])
        lines.append("")
    else:
        lines.extend(["- No electrical BOM additions, removals, or parameter changes.", ""])
    if bom["relocated_components"]:
        lines.extend(["### Relocated Components", "", "| Designator | dX (mil) | dY (mil) | Distance (mil) | Layer | Angle |", "|---|---|---|---|---|---|"])
        lines.extend(f"| `{r['designator']}` | {r['dx_mil']:+.2f} | {r['dy_mil']:+.2f} | {r['distance_moved_mil']:.2f} | {r['layer_transition']} | {r['angle_transition']} |" for r in bom["relocated_components"][:30])
        lines.append("")
    lines.extend(["## 2. Netlist & MCU Pin Migration Diff", "", f"- **Added Nets ({len(net['added_nets'])})**: {', '.join(f'`{n}`' for n in net['added_nets'][:20]) or 'None'}", f"- **Removed Nets ({len(net['removed_nets'])})**: {', '.join(f'`{n}`' for n in net['removed_nets'][:20]) or 'None'}"])
    if net["rewired_pins"]:
        lines.append(f"- **Rewired Pins ({len(net['rewired_pins'])})**: " + ", ".join(f"`{p['transition']}`" for p in net["rewired_pins"][:20]))
    lines.append("")
    if net["mcu_changed"] and (ms := net["mcu_summary"]):
        lines.extend([f"### Primary MCU Migration (`{ms['old_designator']}`: `{ms['old_part']}` [{ms['old_package']}] -> `{ms['new_part']}` [{ms['new_package']}])", "", "| Net | Old Pin | New Pin | Old Net -> New Net | Status |", "|---|---|---|---|---|"])
        lines.extend(f"| `{r['net_name']}` | `{r['old_pin']}` ({r['old_pin_name']}) | `{r['new_pin']}` ({r['new_pin_name']}) | `{r['old_net'] or 'NC'} -> {r['new_net'] or 'NC'}` | `{r['status']}` |" for r in net["mcu_pin_migration_table"][:40])
        lines.append("")
    lines.extend(["## 3. Physical Copper, Impedance & Picosecond Timing Diff", ""])
    rg_diff = rt.get("region_diff") or {}
    pr_diff = rt.get("pour_diff") or {}
    if rg_diff.get("changed"):
        lines.append(f"- **Keepout / Rule Regions (`REGION`)**: `{rg_diff.get('count_before', 0)} -> {rg_diff.get('count_after', 0)}` (`+{rg_diff.get('added_count', 0)}` added / `-{rg_diff.get('removed_count', 0)}` removed)")
    if pr_diff.get("changed"):
        lines.append(f"- **Copper Pour Outlines (`POUR`)**: `{pr_diff.get('count_before', 0)} -> {pr_diff.get('count_after', 0)}` (`+{pr_diff.get('added_or_resized_count', 0)}` added/resized / `-{pr_diff.get('removed_or_replaced_count', 0)}` removed/replaced, `{pr_diff.get('area_delta_mm2', 0.0):+.2f} mm2`)")
    if rg_diff.get("changed") or pr_diff.get("changed"):
        lines.append("")
    if changed_bus := [b for b in rt["bus_timing_diffs"] if b["changed"]]:
        lines.extend(["### High-Speed Bus Picosecond Timing", "", "| Bus Group | Budget (ps) | Skew Before (ps) | Skew After (ps) | Delta (ps) | Verdict |", "|---|---|---|---|---|---|"])
        lines.extend(f"| `{b['group_name']}` | {b['max_allowed_skew_ps']:.1f} | {b['skew_before_ps']} | {b['skew_after_ps']} | {b['delta_skew_ps']:+.2f} | **{b['status_transition']}** |" for b in changed_bus)
        lines.append("")
    if rt["net_trace_diffs"]:
        lines.extend(["### Changed Copper Nets", "", "| Net | Status | Width (mil) | Length (mil) | Layers | Vias |", "|---|---|---|---|---|---|"])
        lines.extend(f"| `{t['net_name']}` | `{t['change_status']}` | {t['width_transition']} | {t['length_transition']} (`{t['delta_length_mil']:+.2f}`) | `{t['layers_transition']}` | {t['old_via_count']} -> {t['new_via_count']} |" for t in rt["net_trace_diffs"][:35])
        lines.append("")
    if rk.get("enabled"):
        lines.extend(["## 4. 86-Rule Preflight Risk Convergence", "", f"- **Eliminated Findings ({len(rk['eliminated_findings'])})**:"])
        lines.extend(f"  - [FIXED `{f['severity']}`] `{f['code']}` (net=`{f['net_name']}`, des=`{','.join(f['designators'])}`): {f['message']}" for f in rk["eliminated_findings"])
        lines.append(f"- **Newly Introduced Regressions ({len(rk['newly_introduced_findings'])})**:")
        lines.extend(f"  - [REGRESSION `{f['severity']}`] `{f['code']}` (net=`{f['net_name']}`, des=`{','.join(f['designators'])}`): {f['message']}" for f in rk["newly_introduced_findings"])
        lines.append("")
    return "\n".join(lines) + "\n"


def _collect_doc_coords(doc: PcbDocument) -> tuple[list[float], list[float]]:
    xs: list[float] = []
    ys: list[float] = []
    for ln in list(doc.board_outline) + list(doc.lines.values()):
        xs.extend([ln.start_x, ln.end_x])
        ys.extend([ln.start_y, ln.end_y])
    xs.extend(c.x for c in doc.components.values())
    ys.extend(c.y for c in doc.components.values())
    xs.extend(p.center_x for p in doc.pads.values())
    ys.extend(p.center_y for p in doc.pads.values())
    for poly_src in list(doc.regions.values()) + list(doc.pours.values()):
        g = parse_complex_polygon(poly_src.path)
        if g is not None and not g.is_empty:
            bx0, by0, bx1, by1 = g.bounds
            xs.extend([bx0, bx1])
            ys.extend([by0, by1])
    return xs, ys


def _compute_single_doc_viewport(doc: PcbDocument, panel_w: float, panel_h: float, margin_px: float = 28.0) -> tuple[float, float, float, float, float]:
    xs, ys = _collect_doc_coords(doc)
    if not xs or not ys:
        xs, ys = [0.0, 1000.0], [0.0, 800.0]
    min_x, max_x, min_y, max_y = min(xs) - 40.0, max(xs) + 40.0, min(ys) - 40.0, max(ys) + 40.0
    span_x, span_y = max(max_x - min_x, 100.0), max(max_y - min_y, 100.0)
    scale = min((panel_w - 2.0 * margin_px) / span_x, (panel_h - 2.0 * margin_px) / span_y)
    return min_x, min_y, scale, (panel_w - span_x * scale) * 0.5, (panel_h - span_y * scale) * 0.5


def _compute_unified_viewport(doc_old: PcbDocument, doc_new: PcbDocument, panel_w: float, panel_h: float, margin_px: float = 28.0) -> tuple[float, float, float, float, float]:
    xo, yo = _collect_doc_coords(doc_old)
    xn, yn = _collect_doc_coords(doc_new)
    xs, ys = xo + xn, yo + yn
    if not xs or not ys:
        xs, ys = [0.0, 1000.0], [0.0, 800.0]
    min_x, max_x, min_y, max_y = min(xs) - 40.0, max(xs) + 40.0, min(ys) - 40.0, max(ys) + 40.0
    span_x, span_y = max(max_x - min_x, 100.0), max(max_y - min_y, 100.0)
    scale = min((panel_w - 2.0 * margin_px) / span_x, (panel_h - 2.0 * margin_px) / span_y)
    return min_x, min_y, scale, (panel_w - span_x * scale) * 0.5, (panel_h - span_y * scale) * 0.5


def _doc_primary_bbox_mil(doc: PcbDocument) -> tuple[float, float, float, float]:
    bpoly = _board_bounds_polygon(doc)
    if bpoly is not None and not bpoly.is_empty:
        return bpoly.bounds
    xs, ys = _collect_doc_coords(doc)
    if xs and ys:
        return (min(xs), min(ys), max(xs), max(ys))
    return (0.0, 0.0, 1000.0, 800.0)


def _is_major_layout_redesign(doc_old: PcbDocument, doc_new: PcbDocument, diff: dict[str, Any]) -> bool:
    if bool((diff.get("netlist_and_pin_diff") or {}).get("mcu_changed")):
        return True
    ox0, oy0, ox1, oy1 = _doc_primary_bbox_mil(doc_old)
    nx0, ny0, nx1, ny1 = _doc_primary_bbox_mil(doc_new)
    w1, h1 = max(ox1 - ox0, 1.0), max(oy1 - oy0, 1.0)
    w2, h2 = max(nx1 - nx0, 1.0), max(ny1 - ny0, 1.0)
    a1, a2 = w1 * h1, w2 * h2
    if (max(a1, a2) / max(min(a1, a2), 1.0) - 1.0) > 0.40:
        return True
    if (max(w1, w2) / max(min(w1, w2), 1.0) - 1.0) > 0.40 or (max(h1, h2) / max(min(h1, h2), 1.0) - 1.0) > 0.40:
        return True
    cx1, cy1, cx2, cy2 = 0.5 * (ox0 + ox1), 0.5 * (oy0 + oy1), 0.5 * (nx0 + nx1), 0.5 * (ny0 + ny1)
    if math.hypot(cx2 - cx1, cy2 - cy1) > 0.40 * max(w1, h1, w2, h2):
        return True
    return False


def _diff_copper_primitive_sets(doc_old: PcbDocument, doc_new: PcbDocument) -> tuple[set[Any], set[Any], set[Any], set[Any], set[Any], set[Any]]:
    ol, nl = {_line_key(ln) for ln in doc_old.lines.values() if ln.layer_id != 11}, {_line_key(ln) for ln in doc_new.lines.values() if ln.layer_id != 11}
    oa, na = {_arc_key(ar) for ar in doc_old.arcs.values() if ar.layer_id != 11}, {_arc_key(ar) for ar in doc_new.arcs.values() if ar.layer_id != 11}
    ov, nv = {_via_key(v) for v in doc_old.vias.values()}, {_via_key(v) for v in doc_new.vias.values()}
    return ol - nl, nl - ol, oa - na, na - oa, ov - nv, nv - ov


def _diff_region_and_pour_sets(doc_old: PcbDocument, doc_new: PcbDocument) -> tuple[set[Any], set[Any], set[Any], set[Any]]:
    or_s = {_region_key(r) for r in doc_old.regions.values() if _poly_geom_signature(r.path)}
    nr_s = {_region_key(r) for r in doc_new.regions.values() if _poly_geom_signature(r.path)}
    op_s = {_pour_key(p) for p in doc_old.pours.values() if _poly_geom_signature(p.path)}
    np_s = {_pour_key(p) for p in doc_new.pours.values() if _poly_geom_signature(p.path)}
    return or_s - nr_s, nr_s - or_s, op_s - np_s, np_s - op_s


def _extract_polygons(geom: Any) -> list[Polygon]:
    if geom is None or getattr(geom, "is_empty", True):
        return []
    if isinstance(geom, Polygon):
        return [geom]
    return [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon) and not g.is_empty]


def _place_callout_rect(
    cx: int,
    cy: int,
    tw: int,
    th: int,
    occupied: list[tuple[int, int, int, int]],
    panel_box: tuple[int, int, int, int],
    board_px_box: tuple[int, int, int, int] | None,
) -> tuple[tuple[int, int, int, int], int, int, float]:
    """Greedy 2D bounding-box de-overlap placer clamped inside `panel_box` and steering clear of board border."""
    p_left, p_top, p_right, p_bot = panel_box
    max_lx = max(p_left, p_right - tw)
    max_ly = max(p_top, p_bot - th)
    inside_board = bool(
        board_px_box is not None
        and (board_px_box[0] + 4 <= cx <= board_px_box[2] - 4)
        and (board_px_box[1] + 4 <= cy <= board_px_box[3] - 4)
    )

    cands: list[tuple[int, int]] = []
    for r in (11, 18, 28, 40, 54, 69, 85):
        dr = max(8, int(round(r * 0.78)))
        cands.extend([
            (cx + r, cy - th // 2),
            (cx - r - tw, cy - th // 2),
            (cx - tw // 2, cy - r - th),
            (cx - tw // 2, cy + r),
            (cx + dr, cy - dr - th),
            (cx - dr - tw, cy - dr - th),
            (cx + dr, cy + dr),
            (cx - dr - tw, cy + dr),
        ])

    best_sc: tuple[int, int, float] | None = None
    best_res: tuple[tuple[int, int, int, int], int, int, float] | None = None
    for lx0, ly0 in cands:
        lx = max(p_left, min(max_lx, int(lx0)))
        ly = max(p_top, min(max_ly, int(ly0)))
        rx1, ry1 = lx + tw, ly + th
        px0, py0, px1, py1 = lx - 2, ly - 2, rx1 + 2, ry1 + 2
        ov = 0
        for ox0, oy0, ox1, oy1 in occupied:
            iw = min(px1, ox1) - max(px0, ox0)
            ih = min(py1, oy1) - max(py0, oy0)
            if iw > 0 and ih > 0:
                ov += iw * ih
        border_pen = 0.0
        if inside_board and board_px_box is not None:
            bx0_p, by0_p, bx1_p, by1_p = board_px_box
            if lx < bx0_p + 8 or ly < by0_p + 8 or rx1 > bx1_p - 8 or ry1 > by1_p - 8:
                border_pen = 180.0
        near_x = max(lx, min(rx1, cx))
        near_y = max(ly, min(ry1, cy))
        dist = math.hypot(near_x - cx, near_y - cy)
        sc = (1 if ov > 0 else 0, ov, round(border_pen + dist, 2))
        if best_sc is None or sc < best_sc:
            best_sc = sc
            best_res = ((lx, ly, rx1, ry1), near_x, near_y, dist)
            if ov == 0 and border_pen == 0.0 and dist <= 13.0:
                break

    assert best_res is not None
    occupied.append(best_res[0])
    return best_res


def _draw_hatched_region_pillow(
    draw_rgba: ImageDraw.ImageDraw,
    poly_mil: Polygon,
    pt_fn,
    *,
    fill_rgba: tuple[int, int, int, int],
    hatch_rgba: tuple[int, int, int, int],
    outline_rgba: tuple[int, int, int, int],
    step_px: int = 10,
) -> tuple[int, int, int, int] | None:
    ext_px = [pt_fn(x, y) for x, y in poly_mil.exterior.coords]
    if len(ext_px) < 3:
        return None
    holes_px = [[pt_fn(x, y) for x, y in h.coords] for h in poly_mil.interiors if len(h.coords) >= 3]
    draw_rgba.polygon(ext_px, fill=fill_rgba)
    for hp in holes_px:
        draw_rgba.polygon(hp, fill=(2, 6, 23, 235))

    poly_px = Polygon(ext_px, holes_px)
    if not poly_px.is_valid:
        poly_px = poly_px.buffer(0)
    if not poly_px.is_empty:
        bx0, by0, bx1, by1 = poly_px.bounds
        span = (bx1 - bx0) + (by1 - by0) + 20.0
        # Dual 45-degree diagonal cross-hatching clipped cleanly to REGION polygon
        c = (bx0 + by0) - span
        c_end = (bx1 + by1) + span
        while c <= c_end:
            seg = poly_px.intersection(LineString([(c - by1 - 10.0, by1 + 10.0), (c - by0 + 10.0, by0 - 10.0)]))
            for ls in ([seg] if isinstance(seg, LineString) else [g for g in getattr(seg, "geoms", []) if isinstance(g, LineString)]):
                coords = list(ls.coords)
                if len(coords) >= 2:
                    draw_rgba.line([(int(round( coords[0][0])), int(round(coords[0][1]))), (int(round(coords[-1][0])), int(round(coords[-1][1])))], fill=hatch_rgba, width=2)
            c += step_px
        d = (bx0 - by1) - 20.0
        d_end = (bx1 - by0) + 20.0
        while d <= d_end:
            seg2 = poly_px.intersection(LineString([(by0 + d - 10.0, by0 - 10.0), (by1 + d + 10.0, by1 + 10.0)]))
            for ls in ([seg2] if isinstance(seg2, LineString) else [g for g in getattr(seg2, "geoms", []) if isinstance(g, LineString)]):
                coords = list(ls.coords)
                if len(coords) >= 2:
                    draw_rgba.line([(int(round(coords[0][0])), int(round(coords[0][1]))), (int(round(coords[-1][0])), int(round(coords[-1][1])))], fill=hatch_rgba, width=1)
            d += step_px

    draw_rgba.line(ext_px + [ext_px[0]], fill=outline_rgba, width=3)
    for hp in holes_px:
        draw_rgba.line(hp + [hp[0]], fill=outline_rgba, width=2)
    xs_p, ys_p = [p[0] for p in ext_px], [p[1] for p in ext_px]
    return (min(xs_p), min(ys_p), max(xs_p), max(ys_p))


def _render_board_pane_svg(
    doc: PcbDocument, title: str, viewport: tuple[float, float, float, float, float],
    panel_w: float, panel_h: float, *, hl_lines: set[Any], hl_arcs: set[Any], hl_vias: set[Any],
    hl_copper_color: str, emerald_des: set[str], rose_des: set[str], amber_des: set[str],
    move_vectors: list[tuple[float, float, float, float, str]],
    hl_regions: set[Any] | None = None, hl_pours: set[Any] | None = None,
    region_color: str = "#fbbf24", hatch_id: str = "khatch",
) -> str:
    min_x, min_y, scale, pad_x, pad_y = viewport
    tx = lambda x, y: (pad_x + (x - min_x) * scale, panel_h - (pad_y + (y - min_y) * scale))
    defs = (
        f'<defs><pattern id="{hatch_id}" width="10" height="10" patternTransform="rotate(45 0 0)" patternUnits="userSpaceOnUse">'
        f'<rect width="10" height="10" fill="{region_color}" fill-opacity="0.16"/>'
        f'<line x1="0" y1="0" x2="0" y2="10" stroke="{region_color}" stroke-width="2.2" stroke-opacity="0.82"/>'
        f'<line x1="0" y1="5" x2="10" y2="5" stroke="{region_color}" stroke-width="1.1" stroke-opacity="0.55"/>'
        f"</pattern></defs>"
    )
    bg_d: list[str] = []
    fg_els: list[str] = []

    if hl_pours:
        seen_pours: set[Any] = set()
        for pr in doc.pours.values():
            if _pour_key(pr) in hl_pours:
                psig = _poly_geom_signature(pr.path)
                if not psig or psig in seen_pours:
                    continue
                seen_pours.add(psig)
                for poly in _extract_polygons(parse_complex_polygon(pr.path)):
                    pts_s = " ".join(f"{tx(x, y)[0]:.1f},{tx(x, y)[1]:.1f}" for x, y in poly.exterior.coords)
                    fg_els.append(f'<polygon points="{pts_s}" fill="{hl_copper_color}" fill-opacity="0.06" stroke="{hl_copper_color}" stroke-width="1.4" stroke-dasharray="6 3"><title>POUR {html.escape(pr.net_name)} (L{pr.layer_id})</title></polygon>')

    fg_els.extend(f'<line x1="{tx(l.start_x, l.start_y)[0]:.1f}" y1="{tx(l.start_x, l.start_y)[1]:.1f}" x2="{tx(l.end_x, l.end_y)[0]:.1f}" y2="{tx(l.end_x, l.end_y)[1]:.1f}" stroke="#d946ef" stroke-width="1.6"/>' for l in doc.board_outline)

    if hl_regions:
        seen_rgs: set[tuple[Any, ...]] = set()
        for rg in doc.regions.values():
            if _region_key(rg) in hl_regions:
                gsig = _poly_geom_signature(rg.path)
                if not gsig or gsig in seen_rgs:
                    continue
                seen_rgs.add(gsig)
                for poly in _extract_polygons(parse_complex_polygon(rg.path)):
                    pts_s = " ".join(f"{tx(x, y)[0]:.1f},{tx(x, y)[1]:.1f}" for x, y in poly.exterior.coords)
                    rcx, rcy = tx(poly.centroid.x, poly.centroid.y)
                    fg_els.append(f'<polygon points="{pts_s}" fill="url(#{hatch_id})" stroke="{region_color}" stroke-width="2.4"><title>Keepout REGION ({html.escape(rg.region_type)}, L{rg.layer_id})</title></polygon>')
                    fg_els.append(f'<text x="{rcx:.1f}" y="{rcy + 3.5:.1f}" fill="{region_color}" font-size="10" font-weight="800" text-anchor="middle">KEEPOUT</text>')

    for ln in doc.lines.values():
        if ln.layer_id == 11:
            continue
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        if _line_key(ln) in hl_lines:
            fg_els.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{hl_copper_color}" stroke-width="{max(ln.width * scale, 2.5):.1f}" stroke-linecap="round"><title>{html.escape(ln.net_name)} (L{ln.layer_id}, W={ln.width:.2f}mil)</title></line>')
        else:
            bg_d.append(f"M{x1:.1f},{y1:.1f}L{x2:.1f},{y2:.1f}")
    for ar in doc.arcs.values():
        if ar.layer_id == 11:
            continue
        pts = [(ar.start_x, ar.start_y)] + _sample_arc(ar.start_x, ar.start_y, ar.end_x, ar.end_y, ar.angle, segments=10)
        d_str = "M" + "L".join(f"{px:.1f},{py:.1f}" for px, py in (tx(x, y) for x, y in pts))
        if _arc_key(ar) in hl_arcs:
            fg_els.append(f'<path d="{d_str}" fill="none" stroke="{hl_copper_color}" stroke-width="{max(ar.width * scale, 2.5):.1f}" stroke-linecap="round"/>')
        else:
            bg_d.append(d_str)
    for v in doc.vias.values():
        if _via_key(v) in hl_vias:
            cx, cy = tx(v.center_x, v.center_y)
            fg_els.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{max(v.via_diameter * 0.5 * scale, 2.8):.1f}" fill="{hl_copper_color}" stroke="#ecfeff" stroke-width="0.8"/>')
    for ox, oy, nx, ny, _ in move_vectors:
        fg_els.append(f'<line x1="{tx(ox, oy)[0]:.1f}" y1="{tx(ox, oy)[1]:.1f}" x2="{tx(nx, ny)[0]:.1f}" y2="{tx(nx, ny)[1]:.1f}" stroke="#10b981" stroke-width="1.8" stroke-dasharray="4 2"/>')

    b_coords = [tx(l.start_x, l.start_y) for l in doc.board_outline] + [tx(l.end_x, l.end_y) for l in doc.board_outline]
    b_box_svg = (int(min(p[0] for p in b_coords)), int(min(p[1] for p in b_coords)), int(max(p[0] for p in b_coords)), int(max(p[1] for p in b_coords))) if b_coords else None
    occ_svg: list[tuple[int, int, int, int]] = []
    hl_comps: list[tuple[int, int, str, str, str]] = []
    for comp in sorted(doc.components.values(), key=lambda c: (c.x, c.y, c.designator or "")):
        if not (des := (comp.designator or "").strip()) or des.startswith("={"):
            continue
        cx_f, cy_f = tx(comp.x, comp.y)
        cx_i, cy_i = int(round(cx_f)), int(round(cy_f))
        if des in emerald_des:
            color, fill = "#10b981", "#064e3b"
        elif des in rose_des:
            color, fill = "#f43f5e", "#881337"
        elif des in amber_des:
            color, fill = "#f59e0b", "#78350f"
        else:
            fg_els.append(f'<circle cx="{cx_f:.1f}" cy="{cy_f:.1f}" r="1.4" fill="#475569" opacity="0.55"/>')
            continue
        occ_svg.append((cx_i - 8, cy_i - 6, cx_i + 8, cy_i + 6))
        hl_comps.append((cx_i, cy_i, des, color, fill))
        fg_els.append(f'<rect x="{cx_f-7:.1f}" y="{cy_f-5:.1f}" width="14" height="10" rx="2" fill="{fill}" stroke="{color}" stroke-width="1.6"/>')

    p_box_svg = (8, 8, int(panel_w) - 8, int(panel_h) - 8)
    for cx_i, cy_i, des, color, _ in hl_comps:
        tw_s, th_s = max(18, int(len(des) * 6.8 + 6)), 13
        (lx, ly, rx1, ry1), near_x, near_y, dist = _place_callout_rect(cx_i, cy_i, tw_s, th_s, occ_svg, p_box_svg, b_box_svg)
        if dist > 12.0:
            fg_els.append(f'<line x1="{cx_i}" y1="{cy_i}" x2="{near_x}" y2="{near_y}" stroke="{color}" stroke-width="1.0" opacity="0.85"/>')
        fg_els.append(f'<rect x="{lx}" y="{ly}" width="{tw_s}" height="{th_s}" rx="2" fill="#0b1120" fill-opacity="0.88" stroke="{color}" stroke-width="0.9"/><text x="{0.5 * (lx + rx1):.1f}" y="{ly + 9.8:.1f}" fill="{color}" font-size="9.8" font-weight="700" text-anchor="middle">{html.escape(des)}</text>')

    bg_path = f'<path d="{"".join(bg_d)}" fill="none" stroke="#334155" stroke-width="1.0" opacity="0.62"/>' if bg_d else ""
    return f'<div class="pane"><div class="pane-title">{html.escape(title)}</div><svg viewBox="0 0 {panel_w:.0f} {panel_h:.0f}" class="board-svg">{defs}<rect width="100%" height="100%" fill="#020617" rx="8"/>{bg_path}{"".join(fg_els)}</svg></div>'


def generate_project_diff_html_report(doc_old: PcbDocument, doc_new: PcbDocument, diff: dict[str, Any], output_path: str | Path) -> Path:
    """Render dark-mode dual-pane V1 vs V2 SVG board diff HTML report (`report_project_diff.html`)."""
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    bom, net, rt, rk, esc = diff["bom_diff"], diff["netlist_and_pin_diff"], diff["routing_and_timing_diff"], diff["risk_diff"], html.escape
    stk = rt["stackup_diff"]
    ol_d, nl_d, oa_d, na_d, ov_d, nv_d = _diff_copper_primitive_sets(doc_old, doc_new)
    or_d, nr_d, op_d, np_d = _diff_region_and_pour_sets(doc_old, doc_new)
    added_des, moved_des = {c["designator"] for c in bom["added_components"]}, {c["designator"] for c in bom["relocated_components"]}
    removed_des, mod_des = {c["designator"] for c in bom["removed_components"]}, {c["designator"] for c in bom["modified_components"]}
    major_redesign = _is_major_layout_redesign(doc_old, doc_new, diff)
    moves = [] if major_redesign else [(r["old_x_mil"], r["old_y_mil"], r["new_x_mil"], r["new_y_mil"], r["designator"]) for r in bom["relocated_components"]]
    pw, ph = 560.0, 400.0
    if major_redesign:
        vp_old = _compute_single_doc_viewport(doc_old, pw, ph)
        vp_new = _compute_single_doc_viewport(doc_new, pw, ph)
        v1_tag, v2_tag = " [Auto-Fit]", " [Auto-Fit]"
    else:
        vp_old = vp_new = _compute_unified_viewport(doc_old, doc_new, pw, ph)
        v1_tag = v2_tag = ""
    svg_v1 = _render_board_pane_svg(doc_old, f"V1 Baseline ({stk['copper_layers_before']}L, {bom['total_components_before']} comps){v1_tag}", vp_old, pw, ph, hl_lines=ol_d, hl_arcs=oa_d, hl_vias=ov_d, hl_copper_color="#fb7185", emerald_des=set(), rose_des=removed_des, amber_des=mod_des | moved_des, move_vectors=[], hl_regions=or_d, hl_pours=op_d, region_color="#f472b6", hatch_id="khatch_v1")
    svg_v2 = _render_board_pane_svg(doc_new, f"V2 Revision ({stk['copper_layers_after']}L, {bom['total_components_after']} comps){v2_tag}", vp_new, pw, ph, hl_lines=nl_d, hl_arcs=na_d, hl_vias=nv_d, hl_copper_color="#22d3ee", emerald_des=added_des | moved_des, rose_des=set(), amber_des=mod_des - (added_des | moved_des), move_vectors=moves, hl_regions=nr_d, hl_pours=np_d, region_color="#fbbf24", hatch_id="khatch_v2")

    bom_rows = "".join(f"<tr class='{cls}'><td>{tag}</td><td><code>{esc(c['designator'])}</code></td><td>{esc(c['value'])}</td><td>{esc(c['voltage_rating'])}</td><td>{esc(c['package'])}</td><td><code>{esc(c['supplier_part'] or c['manufacturer_part'])}</code></td><td>{esc(c['jlcpcb_part_class'])}</td></tr>" for cls, tag, lst in (("em", "ADDED", bom["added_components"]), ("rs", "REMOVED", bom["removed_components"])) for c in lst) + "".join(f"<tr class='am'><td>MODIFIED</td><td><code>{esc(m['designator'])}</code></td><td>{esc(m['old_value'])} -> {esc(m['new_value'])}</td><td>{esc(m['old_voltage_rating'])} -> {esc(m['new_voltage_rating'])}</td><td>{esc(m['old_package'])} -> {esc(m['new_package'])}</td><td><code>{esc(m['old_supplier_part'] or m['old_manufacturer_part'])}</code> -> <code>{esc(m['new_supplier_part'] or m['new_manufacturer_part'])}</code></td><td>{esc(m['old_part_class'])} -> {esc(m['new_part_class'])}</td></tr>" for m in bom["modified_components"])
    bus_rows = "".join(f"<tr><td><code>{esc(b['group_name'])}</code></td><td>{b['max_allowed_skew_ps']:.1f} ps</td><td>{b['skew_before_ps']} ps</td><td>{b['skew_after_ps']} ps</td><td>{b['delta_skew_ps']:+.2f} ps</td><td><b>{esc(b['status_transition'])}</b></td></tr>" for b in rt["bus_timing_diffs"] if b["changed"])
    trace_rows = "".join(f"<tr><td><code>{esc(t['net_name'])}</code></td><td>{esc(t['change_status'])}</td><td>{esc(t['width_transition'])}</td><td>{esc(t['length_transition'])} ({t['delta_length_mil']:+.2f})</td><td>{esc(t['layers_transition'])}</td><td>{t['old_via_count']} -> {t['new_via_count']}</td></tr>" for t in rt["net_trace_diffs"][:40])
    risk_rows = "".join(f"<tr class='{cls}'><td>{tag} ({esc(f['severity'])})</td><td><code>{esc(f['code'])}</code></td><td><code>{esc(f['net_name'])}</code></td><td>{esc(','.join(f['designators']))}</td><td>{esc(f['message'])}</td></tr>" for cls, tag, lst in (("em", "FIXED", rk.get("eliminated_findings", [])), ("rs", "REGRESSION", rk.get("newly_introduced_findings", []))) for f in lst)
    mcu_rows = "".join(f"<tr><td><code>{esc(r['net_name'])}</code></td><td>{esc(r['old_pin'])} ({esc(r['old_pin_name'])})</td><td>{esc(r['new_pin'])} ({esc(r['new_pin_name'])})</td><td><code>{esc(r['status'])}</code></td></tr>" for r in net["mcu_pin_migration_table"][:35])
    pf_kpi = f"{rk['total_before']} -> {rk['total_after']} (Crit {rk['critical_before']}->{rk['critical_after']})" if rk.get("enabled") else "Disabled"

    out.write_text(f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"/>
<title>RF-Pilot Engineering Revision Diff - {esc(diff['project_name'])}</title>
<style>
body{{background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:24px;}} h1{{margin:0 0 6px;font-size:22px;color:#f8fafc;}} h2{{font-size:16px;color:#38bdf8;margin:22px 0 10px;}}
.sub{{color:#94a3b8;font-size:13px;margin-bottom:18px;}} .kpis{{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:18px;}}
.kpi{{background:#111827;border:1px solid #1e293b;border-radius:10px;padding:12px 14px;}} .kpi .lbl{{color:#94a3b8;font-size:12px;}} .kpi .val{{font-size:18px;font-weight:700;margin-top:4px;color:#f1f5f9;}}
.dual{{display:grid;grid-template-columns:1fr 1fr;gap:14px;}} .pane{{background:#111827;border:1px solid #1e293b;border-radius:10px;padding:10px;}} .pane-title{{font-size:13px;font-weight:600;color:#cbd5e1;margin-bottom:8px;}} .board-svg{{width:100%;height:auto;display:block;}}
.legend{{display:flex;gap:18px;font-size:12px;color:#cbd5e1;margin:10px 0 4px;}} .dot{{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:5px;vertical-align:middle;}}
table{{width:100%;border-collapse:collapse;font-size:12.5px;background:#111827;border-radius:8px;overflow:hidden;}} th,td{{padding:7px 10px;border-bottom:1px solid #1e293b;text-align:left;}}
th{{background:#0f172a;color:#94a3b8;font-weight:600;}} tr.em td{{color:#6ee7b7;}} tr.rs td{{color:#fda4af;}} tr.am td{{color:#fcd34d;}} code{{background:#020617;padding:1px 5px;border-radius:4px;color:#7dd3fc;}}
</style></head><body>
<h1>RF-Pilot V1 vs V2 Engineering Revision Diff - {esc(diff['project_name'])}</h1>
<div class="sub">V1: <code>{esc(diff['old_pcb_path'])}</code> -> V2: <code>{esc(diff['new_pcb_path'])}</code></div>
<div class="kpis">
  <div class="kpi"><div class="lbl">BOM &amp; SMT Extended Feeders</div><div class="val">+{len(bom['added_components'])} / -{len(bom['removed_components'])} / ~{len(bom['modified_components'])} ({bom['estimated_feeder_fee_delta_cny']:+.0f} CNY)</div></div>
  <div class="kpi"><div class="lbl">Stackup &amp; Changed Nets</div><div class="val">{esc(stk['stackup_transition'])} · {rt['changed_net_count']} nets</div></div>
  <div class="kpi"><div class="lbl">Rewired Pins / Bus Groups</div><div class="val">{len(net['rewired_pins'])} pins · {rt['changed_bus_group_count']} buses</div></div>
  <div class="kpi"><div class="lbl">86-Rule Preflight Risk</div><div class="val">{esc(pf_kpi)}</div></div>
</div>
<div class="legend">
  <span><i class="dot" style="background:#10b981"></i>Added / Relocated Component</span><span><i class="dot" style="background:#f43f5e"></i>Removed Component / Old Copper</span>
  <span><i class="dot" style="background:#f59e0b"></i>Modified BOM Spec</span><span><i class="dot" style="background:#22d3ee"></i>New / Widened / Serpentine Copper</span>
  <span><i class="dot" style="background:#fbbf24"></i>Added / Removed Keepout (REGION)</span>
</div>
<div class="dual">{svg_v1}{svg_v2}</div>
<h2>1. BOM &amp; JLCPCB SMT Cost Diff</h2><table><thead><tr><th>Status</th><th>Designator</th><th>Value</th><th>Voltage</th><th>Package</th><th>LCSC / MPN</th><th>JLCPCB Class</th></tr></thead><tbody>{bom_rows or '<tr><td colspan="7">No BOM changes</td></tr>'}</tbody></table>
{f'<h2>2. Primary MCU Pin Migration</h2><table><thead><tr><th>Net</th><th>Old Pin</th><th>New Pin</th><th>Status</th></tr></thead><tbody>{mcu_rows}</tbody></table>' if mcu_rows else ''}
{f'<h2>3a. High-Speed Bus Picosecond Timing Diff</h2><table><thead><tr><th>Bus Group</th><th>Budget</th><th>Before</th><th>After</th><th>Delta</th><th>Verdict</th></tr></thead><tbody>{bus_rows}</tbody></table>' if bus_rows else ''}
<h2>3b. Physical Copper Trace &amp; Via Diff</h2><table><thead><tr><th>Net</th><th>Status</th><th>Width</th><th>Length</th><th>Layers</th><th>Vias</th></tr></thead><tbody>{trace_rows or '<tr><td colspan="6">No physical trace changes</td></tr>'}</tbody></table>
<h2>4. 86-Rule Preflight Risk Convergence (-{len(rk.get('eliminated_findings', []))} Fixed / +{len(rk.get('newly_introduced_findings', []))} Regressions)</h2><table><thead><tr><th>Transition</th><th>Rule Code</th><th>Net</th><th>Designators</th><th>Detail</th></tr></thead><tbody>{risk_rows or '<tr><td colspan="5">No finding transitions</td></tr>'}</tbody></table>
</body></html>""", encoding="utf-8")
    return out


def render_project_diff_png(doc_old: PcbDocument, doc_new: PcbDocument, diff: dict[str, Any], output_path: str | Path) -> Path:
    """Render high-res side-by-side V1 vs V2 board visual diff PNG (`project_diff_visual.png`) via Pillow."""
    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    img_w, img_h = 1800, 960
    img = Image.new("RGBA", (img_w, img_h), (11, 17, 32, 255))
    draw = ImageDraw.Draw(img, "RGBA")
    font_title = _load_ttf_font(19)
    font_sub = _load_ttf_font(13)
    font_tag = _load_ttf_font(12)
    bom, rt, rk = diff["bom_diff"], diff["routing_and_timing_diff"], diff["risk_diff"]
    stk = rt["stackup_diff"]
    rg_diff = rt.get("region_diff") or {}

    draw.rectangle([0, 0, img_w, 78], fill=(15, 23, 42, 255))
    pf_txt = f"Preflight: {rk['total_before']} -> {rk['total_after']} (-{len(rk['eliminated_findings'])}/+{len(rk['newly_introduced_findings'])})" if rk.get("enabled") else "Preflight: off"
    pname_disp = str(diff["project_name"]) if len(str(diff["project_name"])) <= 34 else (str(diff["project_name"])[:31] + "...")
    draw.text((24, 13), f"RF-Pilot V1 vs V2 Engineering Diff: {pname_disp} | Stackup {stk['stackup_transition']} | {pf_txt}", fill=(248, 250, 252, 255), font=font_title)
    keepout_kpi = f" | Keepouts: +{rg_diff.get('added_count', 0)}/-{rg_diff.get('removed_count', 0)}" if rg_diff.get("changed") else ""
    draw.text((24, 45), f"BOM: +{len(bom['added_components'])} added / -{len(bom['removed_components'])} removed / ~{len(bom['modified_components'])} modified / {len(bom['relocated_components'])} moved | Changed Nets: {rt['changed_net_count']}{keepout_kpi} | Feeder Delta: {bom['estimated_feeder_fee_delta_cny']:+.0f} CNY", fill=(148, 163, 184, 255), font=font_sub)

    legend_items = [
        ((16, 185, 129, 255), "Added/Moved Comp"),
        ((244, 63, 94, 255), "Removed/Old Cu"),
        ((245, 158, 11, 255), "Modified Spec"),
        ((34, 211, 238, 255), "New/Tuned Copper"),
        ((251, 191, 36, 255), "Added/Removed Keepout"),
        ((217, 70, 239, 255), "Board Outline"),
    ]
    for idx, (col, lbl) in enumerate(legend_items):
        lx = 1135 + (idx % 3) * 218
        ly = 16 if idx < 3 else 45
        draw.rectangle([lx, ly + 1, lx + 12, ly + 13], fill=col)
        draw.text((lx + 17, ly), lbl, fill=(226, 232, 240, 255), font=font_tag)

    panel_w, panel_h = 860.0, 830.0
    major_redesign = _is_major_layout_redesign(doc_old, doc_new, diff)
    if major_redesign:
        vp_old = _compute_single_doc_viewport(doc_old, panel_w, panel_h, margin_px=38.0)
        vp_new = _compute_single_doc_viewport(doc_new, panel_w, panel_h, margin_px=38.0)
    else:
        vp_old = vp_new = _compute_unified_viewport(doc_old, doc_new, panel_w, panel_h, margin_px=38.0)

    ol_d, nl_d, oa_d, na_d, ov_d, nv_d = _diff_copper_primitive_sets(doc_old, doc_new)
    or_d, nr_d, op_d, np_d = _diff_region_and_pour_sets(doc_old, doc_new)
    added_des, moved_des = {c["designator"] for c in bom["added_components"]}, {c["designator"] for c in bom["relocated_components"]}
    removed_des, mod_des = {c["designator"] for c in bom["removed_components"]}, {c["designator"] for c in bom["modified_components"]}

    panel_specs = [
        (
            doc_old, 26, 98,
            f"V1 BASELINE ({stk['copper_layers_before']}L, {stk['outline_before_mm']})" + (" [AUTO-FIT]" if major_redesign else ""),
            vp_old, ol_d, oa_d, ov_d, or_d, op_d,
            (251, 113, 133, 255),
            ((236, 72, 153, 52), (244, 114, 182, 210), (244, 114, 182, 255), "REMOVED KEEPOUT"),
            ((244, 63, 94, 14), (251, 113, 133, 135)),
            set(), removed_des, mod_des | moved_des, False,
        ),
        (
            doc_new, 914, 98,
            f"V2 REVISION ({stk['copper_layers_after']}L, {stk['outline_after_mm']})" + (" [AUTO-FIT]" if major_redesign else ""),
            vp_new, nl_d, na_d, nv_d, nr_d, np_d,
            (34, 211, 238, 255),
            ((245, 158, 11, 56), (251, 191, 36, 220), (251, 191, 36, 255), "ADDED KEEPOUT"),
            ((56, 189, 248, 14), (56, 189, 248, 145)),
            added_des | moved_des, set(), mod_des - (added_des | moved_des), (not major_redesign),
        ),
    ]

    for doc, ox, oy, ptitle, vp, hl_l, hl_a, hl_v, hl_r, hl_p, cu_col, rg_style, pr_style, em_set, rs_set, am_set, show_moves in panel_specs:
        min_x, min_y, scale, pad_x, pad_y = vp
        draw.rectangle([ox, oy, int(ox + panel_w), int(oy + panel_h)], fill=(2, 6, 23, 255), outline=(30, 41, 59, 255), width=2)
        draw.text((ox + 14, oy + 9), ptitle, fill=(125, 211, 252, 255), font=font_sub)

        def pt(wx: float, wy: float, _ox: int = ox, _oy: int = oy, _mx: float = min_x, _my: float = min_y, _sc: float = scale, _px: float = pad_x, _py: float = pad_y) -> tuple[int, int]:
            return (int(round(_ox + _px + (wx - _mx) * _sc)), int(round(_oy + panel_h - (_py + (wy - _my) * _sc))))

        # 1) Changed/Added/Removed POUR outlines (subtle single-pass translucent fill + contour)
        seen_pours_px: set[Any] = set()
        for pr in doc.pours.values():
            if _pour_key(pr) in hl_p:
                psig = _poly_geom_signature(pr.path)
                if not psig or psig in seen_pours_px:
                    continue
                seen_pours_px.add(psig)
                for ppoly in _extract_polygons(parse_complex_polygon(pr.path)):
                    ext = [pt(x, y) for x, y in ppoly.exterior.coords]
                    if len(ext) >= 3:
                        draw.polygon(ext, fill=pr_style[0])
                        draw.line(ext + [ext[0]], fill=pr_style[1], width=2)

        # 2) Unchanged background copper
        for ln in doc.lines.values():
            if ln.layer_id != 11 and _line_key(ln) not in hl_l:
                draw.line([pt(ln.start_x, ln.start_y), pt(ln.end_x, ln.end_y)], fill=(51, 65, 85, 220), width=1)
        for ar in doc.arcs.values():
            if ar.layer_id != 11 and _arc_key(ar) not in hl_a:
                pts = [pt(ar.start_x, ar.start_y)] + [pt(px, py) for px, py in _sample_arc(ar.start_x, ar.start_y, ar.end_x, ar.end_y, ar.angle, segments=8)]
                if len(pts) >= 2:
                    draw.line(pts, fill=(51, 65, 85, 220), width=1)

        # 3) Board outline & board pixel bounding box
        bo_pts: list[tuple[int, int]] = []
        for ln in doc.board_outline:
            p0, p1 = pt(ln.start_x, ln.start_y), pt(ln.end_x, ln.end_y)
            bo_pts.extend([p0, p1])
            draw.line([p0, p1], fill=(217, 70, 239, 255), width=2)
        board_px_box = (min(p[0] for p in bo_pts), min(p[1] for p in bo_pts), max(p[0] for p in bo_pts), max(p[1] for p in bo_pts)) if bo_pts else None

        panel_inner_box = (ox + 10, oy + 32, int(ox + panel_w) - 10, int(oy + panel_h) - 10)
        occupied_rects: list[tuple[int, int, int, int]] = []

        # 4) Added / Removed REGION Keepouts (prominent diagonal cross-hatching + bright amber/magenta outline!)
        seen_rg_sigs: set[tuple[Any, ...]] = set()
        for rg in doc.regions.values():
            if _region_key(rg) in hl_r:
                gsig = _poly_geom_signature(rg.path)
                if not gsig or gsig in seen_rg_sigs:
                    continue
                seen_rg_sigs.add(gsig)
                for rpoly in _extract_polygons(parse_complex_polygon(rg.path)):
                    rbox_px = _draw_hatched_region_pillow(
                        draw, rpoly, pt,
                        fill_rgba=rg_style[0], hatch_rgba=rg_style[1], outline_rgba=rg_style[2], step_px=10,
                    )
                    if rbox_px is not None:
                        rcx, rcy = pt(rpoly.centroid.x, rpoly.centroid.y)
                        klbl = rg_style[3]
                        ktb = draw.textbbox((0, 0), klbl, font=font_tag)
                        ktw, kth = max(24, ktb[2] - ktb[0] + 10), max(15, ktb[3] - ktb[1] + 6)
                        (klx, kly, krx1, kry1), knear_x, knear_y, kdist = _place_callout_rect(
                            rcx, rcy, ktw, kth, occupied_rects, panel_inner_box, board_px_box
                        )
                        if kdist > 12.0:
                            draw.line([(rcx, rcy), (knear_x, knear_y)], fill=rg_style[2], width=1)
                        draw.rectangle([klx, kly, krx1, kry1], fill=(15, 23, 42, 240), outline=rg_style[2], width=2)
                        draw.text((klx + 5, kly + 2), klbl, fill=rg_style[2], font=font_tag)

        # 5) Changed/Added/Removed copper traces & vias
        for ln in doc.lines.values():
            if ln.layer_id != 11 and _line_key(ln) in hl_l:
                draw.line([pt(ln.start_x, ln.start_y), pt(ln.end_x, ln.end_y)], fill=cu_col, width=max(3, int(round(ln.width * scale))))
        for ar in doc.arcs.values():
            if ar.layer_id != 11 and _arc_key(ar) in hl_a:
                pts = [pt(ar.start_x, ar.start_y)] + [pt(px, py) for px, py in _sample_arc(ar.start_x, ar.start_y, ar.end_x, ar.end_y, ar.angle, segments=10)]
                if len(pts) >= 2:
                    draw.line(pts, fill=cu_col, width=max(3, int(round(ar.width * scale))))
        for v in doc.vias.values():
            if _via_key(v) in hl_v:
                vx, vy = pt(v.center_x, v.center_y)
                vr = max(3, int(round(v.via_diameter * 0.5 * scale)))
                draw.ellipse([vx - vr, vy - vr, vx + vr, vy + vr], fill=cu_col, outline=(236, 254, 255, 255))

        # 6) Same-board move vectors (suppressed on major MCU/outline redesigns)
        if show_moves:
            for r in bom["relocated_components"]:
                draw.line([pt(r["old_x_mil"], r["old_y_mil"]), pt(r["new_x_mil"], r["new_y_mil"])], fill=(16, 185, 129, 220), width=2)

        # 7) Component markers + greedy 2D bounding-box de-overlapped callout tags
        hl_comp_items: list[tuple[int, int, str, tuple[int, int, int, int], tuple[int, int, int, int]]] = []
        for comp in sorted(doc.components.values(), key=lambda c: (c.x, c.y, c.designator or "")):
            if not (des := (comp.designator or "").strip()) or des.startswith("={"):
                continue
            cx, cy = pt(comp.x, comp.y)
            if des in em_set:
                col, bg = (16, 185, 129, 255), (6, 78, 59, 235)
            elif des in rs_set:
                col, bg = (244, 63, 94, 255), (136, 19, 55, 235)
            elif des in am_set:
                col, bg = (245, 158, 11, 255), (120, 53, 15, 235)
            else:
                draw.rectangle([cx - 1, cy - 1, cx + 1, cy + 1], fill=(71, 85, 105, 210))
                continue
            draw.rectangle([cx - 7, cy - 5, cx + 7, cy + 5], fill=bg, outline=col, width=2)
            occupied_rects.append((cx - 8, cy - 6, cx + 8, cy + 6))
            hl_comp_items.append((cx, cy, des, col, bg))

        for cx, cy, des, col, _ in hl_comp_items:
            tb = draw.textbbox((0, 0), des, font=font_tag)
            tw, th = max(16, tb[2] - tb[0] + 8), max(14, tb[3] - tb[1] + 5)
            (lx, ly, rx1, ry1), near_x, near_y, offset_dist = _place_callout_rect(
                cx, cy, tw, th, occupied_rects, panel_inner_box, board_px_box
            )
            if offset_dist > 12.0:
                draw.line([(cx, cy), (near_x, near_y)], fill=col, width=1)
            draw.rectangle([lx, ly, rx1, ry1], fill=(11, 17, 32, 232), outline=col, width=1)
            draw.text((lx + 4 - tb[0], ly + 2 - tb[1]), des, fill=col, font=font_tag)

    img.convert("RGB").save(out, format="PNG")
    return out


def diff_project_versions(
    old_project_path: str | Path,
    new_project_path: str | Path,
    *,
    output_dir: str | Path | None = None,
    run_preflight_diff: bool = True,
    run_bus_timing_diff: bool = True,
) -> dict[str, Any]:
    """Compare two EasyEDA project revisions (V1 vs V2) across BOM, Netlist, Copper/Timing, and Preflight."""
    old_pcb_path, doc_old = _resolve_pcb_document(old_project_path)
    new_pcb_path, doc_new = _resolve_pcb_document(new_project_path)

    old_pins, new_pins = _build_complete_comp_pins(doc_old), _build_complete_comp_pins(doc_new)
    old_roles = {cid: classify_component_role(doc_old, cid, old_pins) for cid in doc_old.components}
    new_roles = {cid: classify_component_role(doc_new, cid, new_pins) for cid in doc_new.components}
    old_snaps = {cid: _snapshot_component(cid, comp, old_roles[cid]) for cid, comp in doc_old.components.items()}
    new_snaps = {cid: _snapshot_component(cid, comp, new_roles[cid]) for cid, comp in doc_new.components.items()}
    matched, added, removed = _match_components(old_snaps, new_snaps)

    bom_diff = _compute_bom_diff(matched, added, removed, list(old_snaps.values()), list(new_snaps.values()))
    netlist_diff = _compute_netlist_and_pin_diff(doc_old, doc_new, old_snaps, new_snaps, matched, old_pins, new_pins)
    routing_diff = _compute_routing_and_timing_diff(doc_old, doc_new, run_bus_timing_diff=run_bus_timing_diff)
    risk_diff = _compute_risk_diff(doc_old, doc_new, enabled=run_preflight_diff)

    project_name = new_pcb_path.parent.parent.name if new_pcb_path.parent.name.lower() == "pcb" else new_pcb_path.stem
    has_changes = any([
        bom_diff["added_components"], bom_diff["removed_components"], bom_diff["modified_components"],
        bom_diff["relocated_components"], netlist_diff["added_nets"], netlist_diff["removed_nets"],
        netlist_diff["rewired_pins"], routing_diff["stackup_diff"]["stackup_changed"],
        routing_diff["stackup_diff"]["outline_changed"], routing_diff["region_diff"]["changed"],
        routing_diff["pour_diff"]["changed"], routing_diff["net_trace_diffs"],
        risk_diff["eliminated_findings"], risk_diff["newly_introduced_findings"],
    ])
    result: dict[str, Any] = {
        "project_name": project_name, "old_project_path": str(Path(old_project_path)), "new_project_path": str(Path(new_project_path)),
        "old_pcb_path": str(old_pcb_path), "new_pcb_path": str(new_pcb_path),
        "summary": {
            "has_changes": has_changes, "added_components_count": len(bom_diff["added_components"]),
            "removed_components_count": len(bom_diff["removed_components"]), "modified_components_count": len(bom_diff["modified_components"]),
            "relocated_components_count": len(bom_diff["relocated_components"]), "estimated_feeder_fee_delta_cny": bom_diff["estimated_feeder_fee_delta_cny"],
            "rewired_pins_count": len(netlist_diff["rewired_pins"]), "mcu_changed": netlist_diff["mcu_changed"],
            "stackup_transition": routing_diff["stackup_diff"]["stackup_transition"], "changed_nets_count": routing_diff["changed_net_count"],
            "changed_bus_groups_count": routing_diff["changed_bus_group_count"], "eliminated_findings_count": len(risk_diff["eliminated_findings"]),
            "newly_introduced_findings_count": len(risk_diff["newly_introduced_findings"]),
            "bringup_ready_before": risk_diff["bringup_ready_before"], "bringup_ready_after": risk_diff["bringup_ready_after"],
        },
        "bom_diff": bom_diff, "netlist_and_pin_diff": netlist_diff,
        "routing_and_timing_diff": routing_diff, "risk_diff": risk_diff, "artifacts": {},
    }

    if output_dir is not None:
        odir = Path(output_dir)
        odir.mkdir(parents=True, exist_ok=True)
        json_path, md_path, html_path, png_path = odir / "project_diff.json", odir / "project_diff.md", odir / "report_project_diff.html", odir / "project_diff_visual.png"
        result["artifacts"] = {"json": str(json_path), "markdown": str(md_path), "html": str(html_path), "png": str(png_path)}
        json_path.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        md_path.write_text(render_project_diff_markdown(result), encoding="utf-8")
        generate_project_diff_html_report(doc_old, doc_new, result, html_path)
        render_project_diff_png(doc_old, doc_new, result, png_path)
    return result
