"""Token-efficient board physical vitals, raw anomaly radar & engineering profile for `review_packet`."""

from __future__ import annotations

import importlib
import json
import logging
import math
import re
from collections import Counter
from typing import Any

from shapely.errors import GEOSException
from shapely.geometry import Point
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import build_layer_copper_geometry, fill_to_geometry, is_ground_net_name, pad_to_geometry
from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument, pad_belongs_to_comp_id
from .outline_geom import build_board_outline_polygon
from .pi_emc import _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name, _is_rf_connector
from .rlc_audit import classify_component_role, is_component_dnp

logger = logging.getLogger(__name__)
_MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM
_CONN_DES_RE = re.compile(r"^(?:J|JP|P|H|CN|CON|SMA|RF|USB|DC|HDR)\d*", re.IGNORECASE)
_COAX_RE = re.compile(r"(?<![A-Z0-9])(?:SMA|SMB|SMC|BNC|TNC|MMCX|MCX|IPEX|U\.?FL|UFL|COAX|RF_?CONN)(?![A-Z0-9])", re.IGNORECASE)
_TP_DES_RE = re.compile(r"^(?:TP|TEST|PROBE)\d*", re.IGNORECASE)
_RF_NET_RE = re.compile(r"^(?:RF|LO|ANT|TX|RX|PA|LNA)(?:[_-]?\w*)?$", re.IGNORECASE)
_IF_ANALOG_NET_RE = re.compile(r"^(?:IF|VCOM|AIN|AOUT|VREF|DAC|ADC|OP|SIG|VIN|VOUT)[_-]?\w*[+-]?$", re.IGNORECASE)
_DIG_NET_RE = re.compile(r"^(?:SPI|I2C|UART|SWD|JTAG|USB|CAN|SCK|SCL|SDA|MOSI|MISO|TXD|RXD|GPIO|CLK)[_-]?\w*$", re.IGNORECASE)
_STD_NON_COPPER_LAYERS = frozenset({3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59})
_MASK_LAYERS = frozenset({5, 6, 7, 8})
_BUILTIN_RULE_NAMES = frozenset({
    "COMMON", "BLINDVIA", "COPPERREGION", "CREEPAGE", "DIFFERENTIALPAIR", "HEIGHT",
    "NETLENGTH", "NETLENGTHTOLERANCE", "OTHERCLEARANCE", "PASTEMASKEXPANSION",
    "INNERPLANE", "VIASIZE", "SOLDERMASKEXPANSION", "0.1", "COPPERTHICKNESS1OZ", "COPPERTHICKNESS2OZ",
})


def _nat_key(text: str) -> tuple[Any, ...]:
    return tuple((0, int(p)) if p.isdigit() else (1, p.upper()) for p in re.split(r"(\d+)", text or ""))


def _sf(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _jlcpcb_via_tier_hint(drill_mm: float | None, pad_mm: float | None, ring_mm: float | None, layers: int) -> dict[str, Any]:
    if drill_mm is None or pad_mm is None:
        return {"tier": "no_vias", "min_drill_mm": None, "min_pad_mm": None, "min_annular_ring_mm": None}
    try:
        jlc_cap = importlib.import_module("rf_pilot.engine.jlcpcb_capabilities")
        fn = getattr(jlc_cap, "classify_via_against_jlcpcb", None)
        if callable(fn) and isinstance(res := fn(drill_mm, pad_mm, layers), dict):
            return {
                "tier": str(res.get("tier") or "STANDARD_FREE"),
                "standard_free": bool(res.get("standard_free", False)),
                "matched_preset": res.get("matched_preset"),
                "min_drill_mm": round(drill_mm, 3),
                "min_pad_mm": round(pad_mm, 3),
                "min_annular_ring_mm": round(ring_mm, 3) if ring_mm is not None else None,
                "note": str(res.get("reason") or ""),
            }
    except ImportError:
        pass
    min_std_pad = 0.40 if layers >= 4 else 0.50
    if drill_mm < 0.15 or pad_mm < 0.25 or (ring_mm is not None and ring_mm < 0.048):
        tier, note = "UNMANUFACTURABLE", "Below JLCPCB minimum via capability"
    elif drill_mm < 0.30 or pad_mm < min_std_pad or (ring_mm is not None and ring_mm < (0.048 if layers >= 4 else 0.10)):
        tier, note = "ADVANCED_PAID", "Requires JLCPCB advanced/precision capability"
    else:
        tier, note = "STANDARD_FREE", "Within JLCPCB standard free via capability"
    return {
        "tier": tier, "min_drill_mm": round(drill_mm, 3), "min_pad_mm": round(pad_mm, 3),
        "min_annular_ring_mm": round(ring_mm, 3) if ring_mm is not None else None, "note": note,
    }


def _collect_comp_pads(doc: PcbDocument) -> dict[str, list[Any]]:
    comp_pads: dict[str, list[Any]] = {cid: [] for cid in doc.components}
    b4: dict[str, list[str]] = {}
    short_ids: list[str] = []
    for cid in sorted(doc.components.keys(), key=len, reverse=True):
        (b4.setdefault(cid[:4], []) if len(cid) >= 4 else short_ids).append(cid)
    for pad in doc.pads.values():
        cands = (b4.get(pad.id[:4], []) if len(pad.id) > 4 else []) + short_ids
        if (mcid := next((c for c in cands if pad_belongs_to_comp_id(pad.id, c)), None)) is not None:
            comp_pads[mcid].append(pad)
    return comp_pads


def _build_physical_vitals(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], comp_pads: dict[str, list[Any]],
    roles: dict[str, str], parity_summary: dict[str, Any] | None,
) -> dict[str, Any]:
    board_poly = build_board_outline_polygon(doc)
    outline_present = board_poly is not None and not board_poly.is_empty and board_poly.area >= 1.0
    if outline_present and board_poly is not None:
        minx, miny, maxx, maxy = board_poly.bounds
        width_mm, height_mm = round((maxx - minx) * MIL_TO_MM, 2), round((maxy - miny) * MIL_TO_MM, 2)
        board_area_mm2 = float(board_poly.area) * _MIL2_TO_MM2
    else:
        width_mm, height_mm, board_area_mm2 = None, None, 0.0

    cu_layers = list(doc.copper_layer_ids() or [])
    if not cu_layers:
        seen_cu = {ln.layer_id for ln in doc.lines.values()} | {p.layer_id for p in doc.pads.values() if p.layer_id != 12}
        cu_layers = sorted(lid for lid in seen_cu if lid in (1, 2) or 15 <= lid <= 46) or [1, 2]
    layer_count = len(cu_layers)

    via_counts: Counter[str] = Counter()
    min_drill = min_pad = min_ring = None
    for v in doc.vias.values():
        d_raw, p_raw = float(v.hole_diameter) * MIL_TO_MM, float(v.via_diameter) * MIL_TO_MM
        via_counts[f"{round(d_raw, 2):.2f}x{round(p_raw, 2):.2f}"] += 1
        ring = max(0.0, (p_raw - d_raw) / 2.0)
        min_drill = d_raw if min_drill is None else min(min_drill, d_raw)
        min_pad = p_raw if min_pad is None else min(min_pad, p_raw)
        min_ring = ring if min_ring is None else min(min_ring, ring)
    via_buckets = dict(sorted(via_counts.items(), key=lambda kv: (-kv[1], kv[0])))

    layer_cov: list[dict[str, Any]] = []
    empty_hints: list[str] = []
    for idx, lid in enumerate(cu_layers, 1):
        lname = doc.layers[lid].layer_name if lid in doc.layers else f"Layer{lid}"
        nets = {pr.net_name for pr in doc.pours.values() if pr.layer_id == lid and pr.net_name} | {
            fl.net_name for fl in doc.fills.values() if fl.layer_id == lid and fl.net_name
        }
        geoms = [g for n in sorted(nets) if not (g := build_layer_copper_geometry(doc, lid, n)).is_empty]
        for fl in doc.fills.values():
            if fl.layer_id == lid and not (fl.net_name or "").strip() and fl.fill_style in (0, 1, 2):
                if not (fg := fill_to_geometry(fl)).is_empty:
                    geoms.append(fg)
        pour_mm2 = 0.0
        if geoms:
            try:
                u = geoms[0] if len(geoms) == 1 else unary_union(geoms)
                if outline_present and board_poly is not None:
                    u = u.intersection(board_poly)
                pour_mm2 = float(u.area) * _MIL2_TO_MM2
            except (GEOSException, ValueError) as exc:
                logger.debug("Copper union failed on layer %s: %s", lid, exc)

        trk_cnt = sum(1 for ln in doc.lines.values() if ln.layer_id == lid) + sum(1 for ar in doc.arcs.values() if ar.layer_id == lid)
        smd_cnt = sum(1 for p in doc.pads.values() if p.layer_id == lid)
        pour_cnt = sum(1 for pr in doc.pours.values() if pr.layer_id == lid)
        trk_mil2 = sum(math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) * max(ln.width, 0.0) for ln in doc.lines.values() if ln.layer_id == lid)
        trk_mil2 += sum(ar.length_mil * max(ar.width, 0.0) for ar in doc.arcs.values() if ar.layer_id == lid)
        pad_mil2 = sum(pad_to_geometry(p).area for p in doc.pads.values() if p.layer_id in (lid, 12))
        pour_pct = round(min(100.0, 100.0 * pour_mm2 / board_area_mm2), 1) if board_area_mm2 > 0 else 0.0
        tp_pct = round(min(100.0, 100.0 * ((trk_mil2 + pad_mil2) * _MIL2_TO_MM2) / board_area_mm2), 1) if board_area_mm2 > 0 else 0.0
        cov_pct = round(min(100.0, pour_pct + tp_pct), 1)
        layer_cov.append({
            "layer": f"L{idx}", "layer_id": lid, "name": lname, "pour_pct": pour_pct,
            "track_pad_pct": tp_pct, "coverage_pct": cov_pct, "tracks": trk_cnt, "pours": pour_cnt, "smd_pads": smd_cnt,
        })
        if pour_pct == 0.0 and trk_cnt == 0 and smd_cnt == 0:
            empty_hints.append(f"L{idx} ({lname}): 0.0% copper (empty layer)")
        elif pour_pct < 2.0 and trk_cnt == 0 and pour_cnt == 0:
            empty_hints.append(f"L{idx} ({lname}): {pour_pct}% pour, 0 tracks/pours (pads/patches only)")

    conn_tables: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: _nat_key(kv[1].designator or kv[0])):
        des, role = comp.designator or cid, roles.get(cid, "other")
        if role != "connector" and not (_CONN_DES_RE.match(des) and role == "other"):
            continue
        pmap, pmeta = comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        pnums = sorted(set(pmap.keys()) | set(pmeta.keys()) | {str(p.num) for p in comp_pads.get(cid, []) if p.num}, key=_nat_key)
        pins_out = [{"pin": pn, "net": (pmap.get(pn) or pmeta.get(pn, {}).get("net") or "")} for pn in pnums]
        conn_tables.append({
            "designator": des, "part": str(comp.attrs.get("Value") or "").strip() or _extract_device_name(comp),
            "pin_count": len(pins_out), "pins": pins_out,
        })

    return {
        "outline_present": outline_present, "width_mm": width_mm, "height_mm": height_mm,
        "area_mm2": round(board_area_mm2, 1) if outline_present else None, "copper_layer_count": layer_count,
        "total_vias": len(doc.vias), "via_buckets_mm": via_buckets,
        "jlcpcb_via_tier": _jlcpcb_via_tier_hint(min_drill, min_pad, min_ring, layer_count),
        "layer_copper_coverage": layer_cov, "empty_layer_hints": empty_hints,
        "connector_pin_tables": conn_tables,
        "sch_pcb_parity": _resolve_parity_summary(doc, comp_pins, comp_pads, roles, parity_summary),
    }


def _resolve_parity_summary(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], comp_pads: dict[str, list[Any]],
    roles: dict[str, str], parity_summary: dict[str, Any] | None,
) -> dict[str, Any]:
    if parity_summary is None:
        try:
            from rf_pilot.engine.sch_pcb_parity import audit_sch_pcb_parity  # type: ignore[import-not-found]

            if isinstance(res := audit_sch_pcb_parity(doc), dict):
                parity_summary = res
        except ImportError:
            parity_summary = None

    if isinstance(parity_summary, dict) and parity_summary.get("available"):
        raw_rows = parity_summary.get("ic_and_connector_summary") or parity_summary.get("ic_and_connector_pins") or []
        compact_rows = [
            {
                "designator": it.get("designator", ""), "role": it.get("kind") or it.get("role") or "ic",
                "sch_pins": it["sch_pin_count"] if "sch_pin_count" in it else (len(it["sch_pins"]) if isinstance(it.get("sch_pins"), dict) else it.get("sch_pins")),
                "pcb_pins": it["pcb_pin_count"] if "pcb_pin_count" in it else (len(it["pcb_pins"]) if isinstance(it.get("pcb_pins"), dict) else it.get("pcb_pins")),
                "matched": bool(it.get("matched", True)),
            }
            for it in raw_rows
        ]
        return {"status": str(parity_summary.get("status") or "matched"), "available": True, "mismatch_count": int(parity_summary.get("mismatch_count") or 0), "ic_and_connector_pins": compact_rows}

    rows: list[dict[str, Any]] = []
    mismatches = 0
    for cid, comp in sorted(doc.components.items(), key=lambda kv: _nat_key(kv[1].designator or kv[0])):
        if (role := roles.get(cid, "other")) not in ("ic", "ldo", "dcdc", "connector"):
            continue
        sch_cnt = len(doc.component_pin_meta.get(cid, {}))
        pcb_cnt = len({str(p.num) for p in comp_pads.get(cid, []) if str(p.num or "").strip()}) or len(comp_pins.get(cid, {}))
        if sch_cnt > 0 and pcb_cnt > 0 and sch_cnt != pcb_cnt:
            mismatches += 1
        rows.append({"designator": comp.designator or cid, "role": role, "sch_pins": sch_cnt or None, "pcb_pins": pcb_cnt})
    has_sym = any(r["sch_pins"] is not None for r in rows)
    status = ("mismatch" if mismatches else "ok_from_symbol_meta") if has_sym else str((parity_summary or {}).get("status") or "unavailable_no_sch_meta")
    return {"status": status, "available": False, "mismatch_count": mismatches, "ic_and_connector_pins": rows}


def _build_raw_anomaly_radar(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], comp_pads: dict[str, list[Any]], roles: dict[str, str],
) -> dict[str, Any]:
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    allowed_layers = cu_layers | _STD_NON_COPPER_LAYERS
    nonstd_counts: Counter[tuple[str, int, str]] = Counter()
    custom_rules: list[dict[str, Any]] = []
    rule_bindings: list[str] = []
    silk_texts: list[tuple[int, str, float, float]] = []
    des_vis_by_cid: dict[str, tuple[bool, int]] = {}
    anomalous_attrs: list[str] = []

    for (rtype, rid), rec in sorted((getattr(doc, "compacted_records", {}) or {}).items()):
        if not isinstance(d := rec.data, dict):
            continue
        if rtype in ("LINE", "ARC", "PAD", "FILL", "POUR", "POLY", "REGION", "STRING", "TEXT"):
            lid = int(d.get("layerId", 0) or 0)
            if lid and (lid not in allowed_layers or (lid in _MASK_LAYERS and rtype in ("LINE", "ARC", "FILL", "POUR", "POLY", "STRING", "TEXT"))):
                reason = "solder_or_paste_mask_primitive" if lid in _MASK_LAYERS else (
                    "unused_layer" if lid in doc.layers and not doc.layers[lid].used else "nonstandard_or_undefined_layer"
                )
                nonstd_counts[(rtype, lid, reason)] += 1
        if rtype in ("STRING", "TEXT"):
            lid, txt = int(d.get("layerId", 0) or 0), str(d.get("text") or "").strip()
            xv, yv = d.get("x") if d.get("x") is not None else d.get("positionX"), d.get("y") if d.get("y") is not None else d.get("positionY")
            if lid in (3, 4) and txt and xv is not None and yv is not None:
                silk_texts.append((lid, txt, _sf(xv), _sf(yv)))
            elif not txt:
                anomalous_attrs.append(f"Empty {rtype} on layer {lid}")
        elif rtype == "ATTR":
            pid, key, vis, lid = str(d.get("parentId") or ""), str(d.get("key") or ""), bool(d.get("valueVisible", True)), int(d.get("layerId", 3) or 3)
            if key == "Designator" and pid:
                des_vis_by_cid[pid] = (vis, lid)
            elif vis and lid in (3, 4) and str(d.get("value") or "").strip() and d.get("x") is not None and d.get("y") is not None:
                silk_texts.append((lid, str(d["value"]).strip(), _sf(d["x"]), _sf(d["y"])))
        elif rtype == "RULE":
            state, rcls, rname = str(d.get("ruleState") or "").upper(), "", rid
            if rid.startswith("["):
                try:
                    arr = json.loads(rid)
                    if isinstance(arr, list) and len(arr) >= 3:
                        rcls, rname = str(arr[1]), str(arr[2])
                except json.JSONDecodeError:
                    pass
            if re.sub(r"[^A-Z0-9.]", "", rname.upper()) not in _BUILTIN_RULE_NAMES and state != "DISABLED":
                custom_rules.append({"rule_class": rcls or str(d.get("ruleType") or ""), "name": rname, "state": state or "NORMAL"})
        elif rtype == "RULE_SELECTOR" and (d.get("ruleKeyValue") or d.get("copperValue") or d.get("innerPlaneValue")):
            rule_bindings.append(rid)

    nonstd_list = [
        {"type": rt, "layer_id": lid, "layer_name": doc.layers[lid].layer_name if lid in doc.layers else "Undefined", "count": cnt, "reason": rsn}
        for (rt, lid, rsn), cnt in sorted(nonstd_counts.items())
    ]
    extreme_widths = sum(1 for ln in doc.lines.values() if ln.layer_id in cu_layers and (ln.width <= 0.0 or ln.width < 3.0 or ln.width > 200.0)) + sum(
        1 for ar in doc.arcs.values() if ar.layer_id in cu_layers and (ar.width <= 0.0 or ar.width < 3.0 or ar.width > 200.0)
    )
    broken_vias = sum(1 for v in doc.vias.values() if v.hole_diameter <= 0.0 or v.via_diameter <= v.hole_diameter)
    unassigned_vias = sum(1 for v in doc.vias.values() if not (v.net_name or "").strip())
    orphan_tracks = sum(1 for ln in doc.lines.values() if ln.layer_id in cu_layers and not (ln.net_name or "").strip()) + sum(
        1 for ar in doc.arcs.values() if ar.layer_id in cu_layers and not (ar.net_name or "").strip()
    )
    orphan_pads = sum(1 for p in doc.pads.values() if not any(pad_belongs_to_comp_id(p.id, cid) for cid in doc.components))
    if extreme_widths:
        anomalous_attrs.append(f"{extreme_widths} copper tracks with extreme/zero width (<3mil or >200mil)")
    if broken_vias:
        anomalous_attrs.append(f"{broken_vias} vias with zero/broken drill or pad<=drill")
    if unassigned_vias:
        anomalous_attrs.append(f"{unassigned_vias} floating vias without net assignment")

    board_poly = build_board_outline_polygon(doc)
    orphan_texts = sum(1 for _, _, tx, ty in silk_texts if not board_poly.buffer(100.0).contains(Point(tx, ty))) if (board_poly is not None and not board_poly.is_empty) else 0

    missing_silk_conns: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: _nat_key(kv[1].designator or kv[0])):
        if is_component_dnp(comp):
            continue
        des, dev = comp.designator or cid, _extract_device_name(comp)
        is_sma = _is_rf_connector(comp, dev) or bool(_COAX_RE.search(f"{des} {dev} {comp.attrs.get('FootprintName', '')}"))
        is_conn = roles.get(cid) == "connector" or bool(_CONN_DES_RE.match(des) and roles.get(cid) == "other")
        if not (is_sma or is_conn):
            continue
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n and not is_ground_net_name(n)}, key=_nat_key)
        pin_cnt = max(len(comp_pins.get(cid, {})), len(comp_pads.get(cid, [])))
        if not is_sma and not nets and pin_cnt < 2:
            continue
        vis_ok = des_vis_by_cid.get(cid, (True, 3))[0] if cid in des_vis_by_cid else bool(des)
        pts = [(float(comp.x), float(comp.y))] + [(float(p.center_x), float(p.center_y)) for p in comp_pads.get(cid, [])]
        has_port_silk = any(math.hypot(sx - px, sy - py) <= 450.0 for _, _, sx, sy in silk_texts for px, py in pts)
        if not vis_ok or not has_port_silk:
            missing_silk_conns.append({
                "designator": des, "is_rf_sma": is_sma, "nets": nets[:4],
                "missing": "designator_and_port_label" if not vis_ok and not has_port_silk else ("designator" if not vis_ok else "port_label_silkscreen"),
            })

    return {
        "nonstandard_layer_primitives": nonstd_list, "custom_rules": custom_rules,
        "custom_rule_bindings_count": len(rule_bindings), "anomalous_attributes": anomalous_attrs,
        "orphan_primitives": {
            "unattached_tracks": orphan_tracks, "unattached_pads": orphan_pads, "out_of_board_texts": orphan_texts,
            "connectors_missing_silkscreen_count": len(missing_silk_conns), "connectors_missing_silkscreen": missing_silk_conns,
        },
    }


def _build_engineering_profile(
    doc: PcbDocument, active_topology: list[dict[str, Any]], spatial: list[dict[str, Any]],
    comp_pins: dict[str, dict[str, str]], roles: dict[str, str], vitals: dict[str, Any], radar: dict[str, Any],
) -> dict[str, Any]:
    cats, roles_cnt = Counter(d.get("device_category", "") for d in active_topology), Counter(roles.values())
    all_nets = {n for pm in comp_pins.values() for n in pm.values() if n}
    has_coax = any(_is_rf_connector(c, _extract_device_name(c)) or bool(_COAX_RE.search(f"{c.designator} {_extract_device_name(c)}")) for c in doc.components.values())
    has_50r_rule = any("50" in str(r.get("name", "")) for r in radar.get("custom_rules", []))
    rf_score = (2 if has_coax else 0) + (1 if any(_RF_NET_RE.match(n) for n in all_nets) else 0) + (1 if has_50r_rule else 0)
    analog_score = (2 if (cats["opamp"] + cats["voltage_reference"] + cats["dac_adc"]) >= 1 else 0) + (1 if any(_IF_ANALOG_NET_RE.match(n) for n in all_nets) else 0)
    mcu_score = (2 if cats["mcu_soc"] >= 1 else 0) + (1 if roles_cnt["crystal"] >= 1 else 0) + (1 if any(_DIG_NET_RE.match(n) for n in all_nets) else 0)
    pwr_score = (2 if (cats["dcdc_regulator"] + cats["ldo_regulator"]) >= 2 else (1 if (cats["dcdc_regulator"] + cats["ldo_regulator"]) == 1 else 0)) + (1 if sum(1 for n in all_nets if _is_power_net(n)) >= 3 else 0)

    detected = [d for d, sc in (("analog_if", analog_score), ("rf", rf_score), ("mcu_digital", mcu_score), ("power", pwr_score)) if sc >= 2]
    if not detected:
        top = max((("power", pwr_score), ("analog_if", analog_score), ("rf", rf_score), ("mcu_digital", mcu_score)), key=lambda kv: kv[1])
        detected = [top[0] if top[1] > 0 else "mixed"]
    primary = "mixed" if len(detected) >= 2 else detected[0]

    tp_count = sum(1 for c in doc.components.values() if _TP_DES_RE.match(c.designator or "") or roles.get(c.id) == "testpoint_or_jumper")
    prot_count = roles_cnt["diode"] + roles_cnt["tvs_esd"]
    has_gnd_plane = any(is_ground_net_name(pr.net_name) and vitals["layer_copper_coverage"] for pr in doc.pours.values())
    max_cap_dist = max((c["nearest_active_ic_pin"]["dist_mm"] for row in spatial for c in row.get("capacitors", []) if c.get("nearest_active_ic_pin")), default=None)

    checklist: list[dict[str, Any]] = [
        {"item": "test_points", "status": "present" if tp_count > 0 else "missing", "detail": f"{tp_count} dedicated test points"},
        {"item": "reverse_polarity_or_esd", "status": "present" if prot_count > 0 else "missing", "detail": f"{prot_count} diode/TVS protection parts"},
        {"item": "decoupling_proximity", "status": "ok" if (max_cap_dist is None or max_cap_dist <= 8.0) else "far_decoupling", "detail": f"max cap-to-IC distance {max_cap_dist} mm" if max_cap_dist is not None else "no rail caps"},
        {"item": "connector_silkscreen", "status": "ok" if radar["orphan_primitives"]["connectors_missing_silkscreen_count"] == 0 else "missing_port_labels", "detail": f"{radar['orphan_primitives']['connectors_missing_silkscreen_count']} connectors missing port silkscreen"},
    ]
    if "rf" in detected or "analog_if" in detected:
        checklist.append({"item": "rf_50ohm_and_gnd_ref", "status": "ok" if (has_gnd_plane or has_50r_rule) else "review_needed", "detail": f"gnd_plane={has_gnd_plane}, rule_50r={has_50r_rule}"})
    return {"primary_domain": primary, "detected_domains": detected, "checklist": checklist}


def build_review_packet_enhancements(
    doc: Any, active_topology: list[dict], spatial: list[dict], parity_summary: dict | None = None,
) -> dict[str, Any]:
    """Build compact `board_physical_vitals`, `raw_anomaly_radar`, and `board_engineering_profile` sections."""
    comp_pins, _ = _build_comp_net_maps(doc)
    comp_pads = _collect_comp_pads(doc)
    for cid, pads in comp_pads.items():
        for p in pads:
            pn, net = str(getattr(p, "num", "") or "").strip(), str(getattr(p, "net_name", "") or "").strip()
            if pn and net and pn not in comp_pins.get(cid, {}):
                comp_pins.setdefault(cid, {})[pn] = net
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    vitals = _build_physical_vitals(doc, comp_pins, comp_pads, roles, parity_summary)
    radar = _build_raw_anomaly_radar(doc, comp_pins, comp_pads, roles)
    profile = _build_engineering_profile(doc, active_topology, spatial, comp_pins, roles, vitals, radar)
    return {"board_physical_vitals": vitals, "raw_anomaly_radar": radar, "board_engineering_profile": profile}
