"""Milestone M3 Universal RF, Solder-Mask, Floating-Via, Custom-Rule & Passive-Board Polish Engine.

Zero-hardcoding, purely geometric/schema repair primitives:
  1. `clean_bridging_solder_mask_openings`: Tombstones Layer 5/6 bridging solder-mask FILL/POLY openings.
  2. `clean_or_assign_floating_vias`: Binds GND-pour-safe net='' vias to 'GND' or deletes colliding ones.
  3. `reconcile_asymmetric_custom_rules`: Symmetrizes EasyEDA `RULE_SELECTOR` bindings onto RF signal nets.
  4. `upgrade_resistor_package_and_bom`: Upgrades under-rated SMD resistors (e.g. 0603 -> 1206) across SCH+PCB+BOM.
  5. `relocate_misplaced_port_strings`: Moves colliding/OOB/distant free port `STRING` labels upright near ports.
  6. `convert_rf_polys_to_lines_and_arcs` & `bridge_ref_gnd_splits`: Converts RF POLY traces + bridges L2 GND splits.
  7. `is_purely_passive_rf_board`: Prevents proposing DC power circuits on passive RF boards.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry,
    build_layer_any_ground_geometry,
    component_body_box,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
)
from ..eprj3.parser import (
    LinePrimitive,
    PcbDocument,
    RawRecord,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from .analog_dfm_audit import _build_pad_to_comp
from .analyzer import analyze_rf_pcb
from .cad_dfm_rules import (
    _PORT_LABEL_ALIASES,
    _collect_rf_signal_nets,
    _pad_has_hole,
    _parse_safe_rules_and_selectors,
    _string_text_polygon,
    check_asymmetric_custom_rule_binding,
    check_port_label_silkscreen_and_bom_footprint,
    check_solder_mask_opening_bridge_risk,
)
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher
from .pi_emc import _is_power_net
from .preflight import designator_text_polygon
from .rlc_audit import classify_component_role, is_component_dnp


def _pad_geoms_map(doc: PcbDocument) -> dict[str, Any]:
    return {pid: pad_to_geometry(p) for pid, p in doc.pads.items()}


def _build_comp_pins_map(doc: PcbDocument, comp_pads_map: dict[str, list[Any]]) -> dict[str, dict[str, str]]:
    out: dict[str, dict[str, str]] = {}
    for cid in doc.components:
        pm = dict(doc.component_pin_nets.get(cid, {}))
        for p in comp_pads_map.get(cid, ()):
            if p.num and p.net_name:
                pm[str(p.num)] = p.net_name
        out[cid] = pm
    return out


def clean_bridging_solder_mask_openings(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Tombstone Layer-5/6 manual solder-mask opening FILL/POLY primitives causing inter-net bridging."""
    pad_to_comp, _ = _build_pad_to_comp(doc)
    pad_cache = _pad_geoms_map(doc)
    issues = check_solder_mask_opening_bridge_risk(doc, pad_to_comp, pad_cache)
    removed: list[dict[str, Any]] = []
    seen_ids: set[str] = set()

    for iss in issues:
        oid = str((iss.metrics or {}).get("opening_id") or "").strip()
        if not oid or oid in seen_ids:
            continue
        seen_ids.add(oid)
        rtype = "FILL" if oid in doc.fills else "POLY"
        if not dry_run:
            patcher._pending_lines.append(patcher._format_record(rtype, oid, patcher._alloc_ticket(), None))
            doc.fills.pop(oid, None)
            doc.compacted_records.pop((rtype, oid), None)
        removed.append(
            {
                "opening_id": oid,
                "record_type": rtype,
                "mask_layer_id": (iss.metrics or {}).get("mask_layer_id"),
                "exposed_nets": (iss.metrics or {}).get("exposed_nets", []),
                "min_gap_mil": (iss.metrics or {}).get("min_gap_mil"),
            }
        )
    return {
        "applied": (not dry_run) and bool(removed),
        "removed_count": len(removed),
        "removed_ids": [r["opening_id"] for r in removed],
        "removed_openings": removed,
    }


def clean_or_assign_floating_vias(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    min_clearance_mil: float = 7.0,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Bind floating (`net=''`) vias inside clean GND copper to `'GND'`, or delete if colliding/adjacent to RF."""
    floating = [v for v in list(doc.vias.values()) if not (v.net_name or "").strip()]
    if not floating:
        return {"applied": False, "assigned_to_gnd": [], "deleted_vias": [], "total_processed": 0}

    cu_layers = doc.copper_layer_ids() or [1, 2]
    gnd_geoms = {lid: build_layer_any_ground_geometry(doc, lid) for lid in cu_layers}
    obs_by_layer = {lid: _build_foreign_obstacles(doc, {"GND", ""}, lid) for lid in cu_layers}

    comp_pads_map = _build_pad_to_comp(doc)[1]
    comp_pins = _build_comp_pins_map(doc, comp_pads_map)
    rf_nets_u = {n.upper() for n in _collect_rf_signal_nets(doc, comp_pins)}
    rf_traces = [
        line_to_geometry(ln).buffer(0.5 * max(ln.width, 6.0) + 20.0)
        for ln in doc.lines.values()
        if (ln.net_name or "").strip().upper() in rf_nets_u
    ]
    rf_u = unary_union(rf_traces) if rf_traces else Polygon()

    assigned: list[dict[str, Any]] = []
    deleted: list[dict[str, Any]] = []
    for v in floating:
        pt = Point(v.center_x, v.center_y)
        r_clr = 0.5 * max(v.via_diameter, 18.0) + float(min_clearance_mil)
        disc = pt.buffer(r_clr)
        in_gnd = any(not gg.is_empty and gg.intersects(pt.buffer(0.5 * max(v.via_diameter, 16.0))) for gg in gnd_geoms.values())
        clr_ok = not any(not obs.is_empty and obs.intersects(disc) for obs in obs_by_layer.values())
        near_rf = (not rf_u.is_empty) and rf_u.intersects(disc)
        if in_gnd and clr_ok and not near_rf:
            if not dry_run:
                patcher.update_via_net(v.id, "GND")
                v.net_name = "GND"
            assigned.append({"via_id": v.id, "x": round(v.center_x, 2), "y": round(v.center_y, 2), "net": "GND"})
        else:
            if not dry_run:
                patcher.delete_via(v.id)
                doc.vias.pop(v.id, None)
            deleted.append({"via_id": v.id, "x": round(v.center_x, 2), "y": round(v.center_y, 2), "reason": "rf_or_clearance"})

    return {
        "applied": (not dry_run) and bool(assigned or deleted),
        "assigned_gnd_count": len(assigned),
        "removed_count": len(deleted),
        "assigned_ids": [a["via_id"] for a in assigned],
        "removed_ids": [d["via_id"] for d in deleted],
        "assigned_to_gnd": assigned,
        "deleted_vias": deleted,
        "total_processed": len(assigned) + len(deleted),
    }


def reconcile_asymmetric_custom_rules(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Bind missing RF signal nets symmetrically to custom tight clearance rules (`ASYMMETRIC_CUSTOM_RULE_BINDING`)."""
    comp_pads_map = _build_pad_to_comp(doc)[1]
    comp_pins = _build_comp_pins_map(doc, comp_pads_map)
    rules_info = _parse_safe_rules_and_selectors(doc)
    rf_nets = _collect_rf_signal_nets(doc, comp_pins)
    issues = check_asymmetric_custom_rule_binding(rules_info, rf_nets)
    if not issues:
        return {"applied": False, "updated_count": 0, "added_nets": [], "updated_bindings": [], "remaining_issues": 0}

    sel_by_net_u: dict[str, RawRecord] = {}
    tmpl_sel: dict[str, Any] = {}
    for (rtype, _rid), rec in doc.compacted_records.items():
        if rtype == "RULE_SELECTOR" and isinstance(rec.data, dict):
            if not tmpl_sel:
                tmpl_sel = dict(rec.data)
            sel = rec.data.get("ruleSelect")
            if isinstance(sel, list) and len(sel) >= 2 and str(sel[0]).upper() == "NET":
                sel_by_net_u[str(sel[1]).strip().upper()] = rec

    def _with_rule_selector_defaults(d: dict[str, Any]) -> dict[str, Any]:
        out_d = dict(d)
        if "ruleOrder" not in out_d or out_d["ruleOrder"] is None:
            out_d["ruleOrder"] = tmpl_sel.get("ruleOrder") if tmpl_sel.get("ruleOrder") is not None else 1
        if "copperValue" not in out_d or not isinstance(out_d["copperValue"], dict):
            cv = tmpl_sel.get("copperValue")
            out_d["copperValue"] = dict(cv) if isinstance(cv, dict) else {}
        if "innerPlaneValue" not in out_d or not isinstance(out_d["innerPlaneValue"], dict):
            iv = tmpl_sel.get("innerPlaneValue")
            out_d["innerPlaneValue"] = dict(iv) if isinstance(iv, dict) else {}
        return out_d

    updated: list[dict[str, Any]] = []
    for iss in issues:
        m = iss.metrics or {}
        rule_name = str(m.get("custom_rule") or "").strip()
        if not rule_name:
            continue
        for net_disp in (m.get("unbound_rf_nets") or []):
            nu = str(net_disp).strip().upper()
            if not nu:
                continue
            existing = sel_by_net_u.get(nu)
            if existing is not None and isinstance(existing.data, dict):
                nd = _with_rule_selector_defaults(dict(existing.data))
                rkv = dict(nd.get("ruleKeyValue") or {})
                rkv["SAFE"] = rule_name
                nd["ruleKeyValue"] = rkv
                rid_val = existing.rec_id
                if not dry_run:
                    patcher._pending_lines.append(patcher._format_record("RULE_SELECTOR", rid_val, patcher._alloc_ticket(), nd))
                    existing.data = nd
            else:
                rid_val = json.dumps(["RULE_SELECTOR", ["NET", net_disp]], separators=(",", ":"), ensure_ascii=False)
                nd = _with_rule_selector_defaults(
                    {
                        "partitionId": str(tmpl_sel.get("partitionId") or ""),
                        "ruleSelect": ["NET", net_disp],
                        "ruleKeyValue": {"SAFE": rule_name},
                    }
                )
                if not dry_run:
                    t_val = patcher._alloc_ticket()
                    patcher._pending_lines.append(patcher._format_record("RULE_SELECTOR", rid_val, t_val, nd))
                    new_rec = RawRecord("PCB", doc.doc_uuid, doc.client, "RULE_SELECTOR", rid_val, t_val, nd, -1)
                    doc.compacted_records[("RULE_SELECTOR", rid_val)] = new_rec
                    sel_by_net_u[nu] = new_rec
            updated.append({"net": net_disp, "rule": rule_name})
    if not dry_run:
        for ex_rec in list(sel_by_net_u.values()):
            if isinstance(ex_rec.data, dict) and any(k not in ex_rec.data for k in ("ruleOrder", "copperValue", "innerPlaneValue")):
                nd_ex = _with_rule_selector_defaults(dict(ex_rec.data))
                patcher._pending_lines.append(patcher._format_record("RULE_SELECTOR", ex_rec.rec_id, patcher._alloc_ticket(), nd_ex))
                ex_rec.data = nd_ex

    rem = 0 if dry_run else len(check_asymmetric_custom_rule_binding(_parse_safe_rules_and_selectors(doc), rf_nets))
    return {
        "applied": (not dry_run) and bool(updated),
        "updated_count": len(updated),
        "added_nets": [u["net"] for u in updated],
        "updated_bindings": updated,
        "remaining_issues": rem,
    }


def upgrade_resistor_package_and_bom(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: Any | None,
    params: dict[str, Any],
    *,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Upgrade an under-rated SMD resistor (`0603` -> `1206`) across PCB footprint + SCH + BOM + traces."""
    des = str(params.get("designator") or "").strip()
    comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des.upper()), None)
    if comp is None:
        return {"applied": False, "reason": f"component_{des}_not_found"}

    target_pkg = str(params.get("target_package") or params.get("recommended_package") or "1206").strip()
    new_lcsc = str(params.get("lcsc_id") or params.get("new_lcsc_id") or "").strip()
    new_mpn = str(params.get("mpn") or params.get("new_mpn") or "").strip()
    new_mfr = str(params.get("manufacturer") or params.get("new_manufacturer") or "UNI-ROYAL").strip()
    new_val = str(params.get("value") or params.get("new_value") or comp.attrs.get("Value") or "").strip()
    pclass = str(params.get("jlcpcb_part_class") or "Extended Part").strip()

    comp_pads = sorted(
        [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)],
        key=lambda p: (0, int(p.num)) if str(p.num).isdigit() else (1, str(p.num)),
    )
    net_a = comp_pads[0].net_name if len(comp_pads) >= 1 else ""
    net_b = comp_pads[1].net_name if len(comp_pads) >= 2 else ""

    if dry_run:
        return {
            "applied": False, "dry_run": True, "designator": des, "from_package": comp.attrs.get("FootprintName", ""),
            "to_package": target_pkg, "lcsc_id": new_lcsc, "mpn": new_mpn, "value": new_val,
        }

    # Check if new larger footprint fits at (comp.x, comp.y) without hitting foreign copper; shift only if needed
    px, py, pang = comp.x, comp.y, comp.angle
    own_pad_ids = {p.id for p in comp_pads}
    f_obs_geoms = [
        pad_to_geometry(p).buffer(6.5) for p in doc.pads.values()
        if p.id not in own_pad_ids and p.layer_id in (comp.layer_id, 12)
    ] + [
        line_to_geometry(ln).buffer(0.5 * max(ln.width, 6.0) + 6.0) for ln in doc.lines.values()
        if ln.layer_id == comp.layer_id and (ln.net_name or "").strip().upper() not in {net_a.upper(), net_b.upper()}
    ]
    f_obs_u = unary_union(f_obs_geoms) if f_obs_geoms else Polygon()
    bpoly = _board_bounds_polygon(doc)
    pad_off = 63.0 if "1206" in target_pkg else 39.4
    rad_a = math.radians(pang)
    ca, sa = math.cos(rad_a), math.sin(rad_a)
    cand_hull = unary_union([
        shapely_box(px + sgn * pad_off * ca - 26.0, py + sgn * pad_off * sa - 34.0, px + sgn * pad_off * ca + 26.0, py + sgn * pad_off * sa + 34.0)
        for sgn in (-1.0, 1.0)
    ])
    if (not f_obs_u.is_empty and cand_hull.intersects(f_obs_u)) or (bpoly is not None and not bpoly.buffer(-15.0).contains(cand_hull)):
        for r_dist in (25.0, 50.0, 80.0, 115.0, 155.0):
            found = False
            for deg in range(0, 360, 45):
                tx = round(comp.x + r_dist * math.cos(math.radians(deg)), 2)
                ty = round(comp.y + r_dist * math.sin(math.radians(deg)), 2)
                thull = unary_union([
                    shapely_box(tx + sgn * pad_off * ca - 26.0, ty + sgn * pad_off * sa - 34.0, tx + sgn * pad_off * ca + 26.0, ty + sgn * pad_off * sa + 34.0)
                    for sgn in (-1.0, 1.0)
                ])
                if (bpoly is None or bpoly.buffer(-16.0).contains(thull)) and (f_obs_u.is_empty or not thull.intersects(f_obs_u)):
                    px, py = tx, ty
                    found = True
                    break
            if found:
                break

    uid_val = str(comp.attrs.get("Unique ID") or "")
    old_layer = comp.layer_id
    patcher.delete_component_pcb(comp)
    pres = patcher.add_passive_component_pcb(
        designator=des,
        value=new_val,
        package=target_pkg,
        lcsc_id=new_lcsc,
        mpn=new_mpn or new_val,
        x=px,
        y=py,
        net_a=net_a,
        net_b=net_b,
        unique_id=uid_val or None,
        angle=pang,
        layer_id=old_layer,
        manufacturer=new_mfr,
        role="resistor",
    )
    fp_uuid_new = str(pres.get("footprint_uuid") or "")
    fp_lines_new = pres.get("footprint_lines")
    if new_comp := doc.components.get(pres["component_id"]):
        new_comp.attrs["JLCPCB Part Class"] = pclass
        if not fp_uuid_new:
            fp_uuid_new = str(new_comp.attrs.get("Footprint") or "")

    if sch_patcher is not None and sch_patcher.doc.get_component(des) is not None:
        sch_upd = {
            "Value": new_val,
            "Supplier Part": new_lcsc,
            "Supplier": "LCSC",
            "Supplier Footprint": target_pkg,
            "JLCPCB Part Class": pclass,
        }
        if fp_uuid_new:
            sch_patcher.ensure_embedded_footprint(
                fp_uuid_new,
                fp_lines_new,
                title=f"SMD_{target_pkg}",
                package=target_pkg,
            )
            sch_upd["Footprint"] = fp_uuid_new
        if new_mpn:
            sch_upd["Manufacturer Part"] = new_mpn
        if new_mfr:
            sch_upd["Manufacturer"] = new_mfr
        sch_patcher.update_component_attrs(des, sch_upd)

    routed: dict[str, bool] = {}
    cu_lids = doc.copper_layer_ids() or [1, 2]
    inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=6.5, outline_clearance_mil=15.0)
    for rnet in [n for n in (net_a, net_b) if n and not is_ground_net_name(n)]:
        if len([p for p in doc.pads.values() if (p.net_name or "").strip().upper() == rnet.upper()]) >= 2:
            router._spatial_rev = (-1, -1, -1, -1)
            rr = router.route_net_steiner(rnet, patcher, trace_width_mil=10.0, high_speed=False)
            routed[rnet] = bool(rr.get("routed"))

    return {
        "applied": True,
        "designator": des,
        "component_id": pres["component_id"],
        "to_package": target_pkg,
        "footprint_uuid": fp_uuid_new,
        "footprint_lines": fp_lines_new,
        "lcsc_id": new_lcsc,
        "mpn": new_mpn,
        "value": new_val,
        "pcb_xy": [pres["x"], pres["y"]],
        "routed": routed,
    }


_PORT_LABEL_FAMILY_MAP: dict[str, set[str]] = {
    "RFIN": {"INPUT", "IN", "RFIN", "RF", "RF50R", "ANT", "VCO"},
    "IN": {"INPUT", "IN", "RFIN", "RF", "ANT"},
    "RFOUT": {"OUTPUT", "OUT", "RFOUT", "RF", "RF50R", "ANT", "VCO"},
    "OUT": {"OUTPUT", "OUT", "RFOUT", "RF", "ANT"},
    "RF50R": {"RF", "RF50R", "INPUT", "OUTPUT", "IN", "OUT", "RFIN", "RFOUT", "ANT", "VCO"},
    "ANT": {"ANT", "RF", "RF50R", "INPUT", "OUTPUT", "RFIN", "RFOUT"},
    "LO50R": {"LO", "LO50R", "LOIN", "VCO"},
    "IF50R": {"IF", "IF50R", "IFOUT", "IFIN"},
}


def has_existing_port_silkscreen_label(
    existing_strings_side: list[tuple[str, Polygon]],
    anchor_geom: Any,
    norm_lbl: str,
    is_pin_lbl: bool,
) -> bool:
    """Return True if an equivalent or compatible port label already exists near the interface connector."""
    if is_pin_lbl:
        return any(
            re.sub(r"\s+", "", ex_t) == norm_lbl and ex_p.distance(anchor_geom) <= 42.0
            for ex_t, ex_p in existing_strings_side
        )
    base_tok = norm_lbl.removesuffix("50R")
    compat = _PORT_LABEL_FAMILY_MAP.get(norm_lbl)
    max_d = 320.0 if compat is not None else 220.0
    for ex_t, ex_p in existing_strings_side:
        ex_n = re.sub(r"\s+", "", ex_t)
        if ex_p.distance(anchor_geom) > max_d:
            continue
        if ex_n == norm_lbl or norm_lbl in ex_n or (base_tok and ex_n == base_tok):
            return True
        if compat is not None and ex_n in compat:
            return True
    return False


def relocate_misplaced_port_strings(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    max_connector_dist_mil: float = 180.0,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Relocate colliding, out-of-board, or distant free `STRING` port labels upright (`0°`) near their connector."""
    bpoly = _board_bounds_polygon(doc)
    if bpoly is not None and not bpoly.is_empty and hasattr(bpoly, "geoms"):
        bpoly = max(bpoly.geoms, key=lambda g: g.area)
    safe_board = bpoly.buffer(-15.0) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty and bpoly is not None:
        safe_board = bpoly.buffer(-10.0)
    comp_pads_map = _build_pad_to_comp(doc)[1]
    comp_pins = _build_comp_pins_map(doc, comp_pads_map)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    pad_obs = {
        3: unary_union([pad_to_geometry(p).buffer(6.0) for p in doc.pads.values() if p.layer_id in (1, 12)] or [Polygon()]),
        4: unary_union([pad_to_geometry(p).buffer(6.0) for p in doc.pads.values() if p.layer_id in (2, 12)] or [Polygon()]),
    }
    trace_obs = {
        3: unary_union([line_to_geometry(ln).buffer(0.5 * max(ln.width, 6.0) + 6.0) for ln in doc.lines.values() if ln.layer_id == 1] or [Polygon()]),
        4: unary_union([line_to_geometry(ln).buffer(0.5 * max(ln.width, 6.0) + 6.0) for ln in doc.lines.values() if ln.layer_id == 2] or [Polygon()]),
    }
    via_obs = unary_union([Point(v.center_x, v.center_y).buffer(0.5 * v.via_diameter + 4.0) for v in doc.vias.values()] or [Polygon()])

    conn_pts: dict[str, list[tuple[str, float, float, Polygon]]] = {}
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or roles.get(cid) != "connector":
            continue
        cbody = shapely_box(*component_body_box(doc, comp))
        for p in comp_pads_map.get(cid, ()):
            if pn := (p.net_name or "").strip().upper():
                conn_pts.setdefault(pn, []).append((comp.designator or cid, p.center_x, p.center_y, cbody))

    des_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    str_entries: list[tuple[str, RawRecord, int, str, Polygon]] = []
    for (rtype, rid), rec in doc.compacted_records.items():
        if not isinstance(rec.data, dict):
            continue
        if rtype == "ATTR" and rec.data.get("key") == "Designator" and rec.data.get("valueVisible") is not False:
            lid_a = int(rec.data.get("layerId") or 3)
            if lid_a in (3, 4) and (dp := designator_text_polygon(rec.data)) is not None:
                des_polys[lid_a].append(dp)
        elif rtype == "STRING" and (lid_s := int(rec.data.get("layerId") or 0)) in (3, 4):
            txt = str(rec.data.get("text") or "").strip()
            if txt and (sp := _string_text_polygon(rec.data)) is not None:
                str_entries.append((rid, rec, lid_s, txt, sp))

    # First deduplicate identical free STRING labels near the same port/region; then relocate colliding/misplaced ones
    relocated: list[dict[str, Any]] = []
    placed_strings: dict[int, list[Polygon]] = {3: list(des_polys[3]), 4: list(des_polys[4])}
    port_issues = check_port_label_silkscreen_and_bom_footprint(doc, bpoly, comp_pins, comp_pads_map, _pad_geoms_map(doc), roles)
    flagged_ids = {str((i.metrics or {}).get("string_id") or "") for i in port_issues if i.code == "PORT_LABEL_SILKSCREEN_MISPLACED"}
    body_obs = {
        3: unary_union([shapely_box(*component_body_box(doc, c)).buffer(2.0) for c in doc.components.values() if c.layer_id != 2] or [Polygon()]),
        4: unary_union([shapely_box(*component_body_box(doc, c)).buffer(2.0) for c in doc.components.values() if c.layer_id == 2] or [Polygon()]),
    }
    seen_str_pts: dict[int, list[tuple[str, Point]]] = {3: [], 4: []}

    to_move: list[tuple[str, RawRecord, int, str, Polygon, tuple[float, float, Polygon] | None]] = []
    for rid, rec, lid_s, txt, sp in str_entries:
        u_txt = re.sub(r"\s+", "", txt.upper())
        if any(su == u_txt and pt.distance(sp.centroid) <= 350.0 for su, pt in seen_str_pts[lid_s]):
            if not dry_run:
                patcher._pending_lines.append(patcher._format_record("STRING", rid, patcher._alloc_ticket(), None))
                doc.compacted_records.pop(("STRING", rid), None)
            relocated.append({"string_id": rid, "text": txt, "deduplicated": True})
            continue
        seen_str_pts[lid_s].append((u_txt, sp.centroid))

        cands_c = [c for al in _PORT_LABEL_ALIASES.get(u_txt, (u_txt,)) for c in conn_pts.get(al, ())]
        best_c = min(cands_c, key=lambda c: math.hypot(sp.centroid.x - c[1], sp.centroid.y - c[2])) if cands_c else None
        too_far = bool(best_c is not None and math.hypot(sp.centroid.x - best_c[1], sp.centroid.y - best_c[2]) > max_connector_dist_mil)
        pad_hit = not pad_obs[lid_s].is_empty and sp.intersects(pad_obs[lid_s])
        trace_hit = not trace_obs[lid_s].is_empty and sp.intersects(trace_obs[lid_s])
        via_hit = not via_obs.is_empty and sp.intersects(via_obs)
        body_hit = not body_obs[lid_s].is_empty and sp.intersects(body_obs[lid_s])
        sib_hit = any(sp.intersects(g.buffer(3.0)) for g in placed_strings[lid_s])
        oob_hit = (safe_board is not None and not safe_board.contains(sp)) or (bpoly is not None and not bpoly.contains(sp))
        if rid in flagged_ids or pad_hit or trace_hit or via_hit or body_hit or sib_hit or oob_hit or too_far:
            to_move.append((rid, rec, lid_s, txt, sp, (best_c[1], best_c[2], best_c[3]) if best_c else None))
        else:
            placed_strings[lid_s].append(sp)

    for rid, rec, lid_s, txt, old_poly, target_info in to_move:
        ax, ay = (target_info[0], target_info[1]) if target_info else (old_poly.centroid.x, old_poly.centroid.y)
        anchor_geom = target_info[2] if target_info else Point(ax, ay).buffer(25.0)
        ab0, ab1, ab2, ab3 = anchor_geom.bounds
        other_ic_geoms = [
            shapely_box(*component_body_box(doc, c_ic))
            for cid_ic, c_ic in doc.components.items()
            if roles.get(cid_ic) in ("ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp")
        ]
        sib_u = unary_union([g.buffer(3.0) for g in placed_strings[lid_s]] or [Polygon()])
        orig_fs = float(rec.data.get("fontSize") or 40.0)
        chosen: tuple[float, float, float, float, Polygon] | None = None
        for fs_try in dict.fromkeys([orig_fs, min(orig_fs, 36.0), 32.0, 28.0]):
            sw_try = max(4.5, round(fs_try * 0.14, 2))
            lw, lh = max(fs_try * 0.8, len(txt) * fs_try * 0.72) + sw_try, fs_try * 1.05
            cands = []
            acx, acy = 0.5 * (ab0 + ab2), 0.5 * (ab1 + ab3)
            for ring in (6.0, 12.0, 22.0, 35.0, 52.0, 75.0, 105.0, 140.0, 175.0):
                d_diag = round(ring * 0.707, 2)
                cands.extend([
                    (round(acx - 0.5 * lw, 2), round(ab3 + ring, 2), 0.0),
                    (round(acx - 0.5 * lw, 2), round(ab1 - ring - lh, 2), 0.0),
                    (round(ab2 + ring, 2), round(acy - 0.5 * lh, 2), 0.0),
                    (round(ab0 - ring - lw, 2), round(acy - 0.5 * lh, 2), 0.0),
                    (round(ab2 + d_diag, 2), round(ab3 + d_diag, 2), 0.0),
                    (round(ab0 - d_diag - lw, 2), round(ab3 + d_diag, 2), 0.0),
                    (round(ab2 + d_diag, 2), round(ab1 - d_diag - lh, 2), 0.0),
                    (round(ab0 - d_diag - lw, 2), round(ab1 - d_diag - lh, 2), 0.0),
                ])
                for lat in (-36.0, 36.0):
                    cands.extend([
                        (round(acx - 0.5 * lw + lat, 2), round(ab3 + ring, 2), 0.0),
                        (round(acx - 0.5 * lw + lat, 2), round(ab1 - ring - lh, 2), 0.0),
                    ])
            cands.extend([
                (round(ab2 + r_v + lh, 2), round(acy - 0.5 * lw, 2), 90.0)
                for r_v in (10.0, 24.0, 44.0, 70.0)
            ] + [
                (round(ab0 - r_v, 2), round(acy - 0.5 * lw, 2), 90.0)
                for r_v in (10.0, 24.0, 44.0, 70.0)
            ])
            best_cost: float | None = None
            max_host_d = min(180.0, max_connector_dist_mil) if target_info is not None else 200.0
            for px, py, ang in cands:
                probe = dict(rec.data, x=px, y=py, angle=ang, fontSize=fs_try, strokeWidth=sw_try, origin="LEFT_BOTTOM", mirror=False)
                poly = _string_text_polygon(probe)
                if poly is None or (safe_board is not None and not safe_board.contains(poly)) or (bpoly is not None and not bpoly.contains(poly)):
                    continue
                if (not pad_obs[lid_s].is_empty and poly.intersects(pad_obs[lid_s])) or (not trace_obs[lid_s].is_empty and poly.intersects(trace_obs[lid_s])) or (not via_obs.is_empty and poly.intersects(via_obs)) or (not body_obs[lid_s].is_empty and poly.intersects(body_obs[lid_s])) or (not sib_u.is_empty and poly.intersects(sib_u)):
                    continue
                d_host = float(poly.distance(anchor_geom))
                if d_host > max_host_d:
                    continue
                d_ic = min((float(poly.distance(ig)) for ig in other_ic_geoms), default=200.0)
                cost_v = d_host - 0.5 * min(d_ic, 160.0) + (120.0 if abs(ang) > 0.5 else 0.0)
                if best_cost is None or cost_v < best_cost:
                    best_cost = cost_v
                    chosen = (px, py, ang, fs_try, poly)
            if chosen is not None:
                break
        if chosen is not None:
            nx, ny, nang, nfs, npoly = chosen
            if not dry_run:
                nd = dict(rec.data, x=nx, y=ny, angle=nang, fontSize=nfs, strokeWidth=max(4.5, round(nfs * 0.14, 2)), origin="LEFT_BOTTOM", mirror=False)
                t_val = patcher._alloc_ticket()
                patcher._pending_lines.append(patcher._format_record("STRING", rid, t_val, nd))
                rec.data = nd
                rec.ticket = t_val
            placed_strings[lid_s].append(npoly)
            relocated.append({"string_id": rid, "text": txt, "from": [round(old_poly.centroid.x, 1), round(old_poly.centroid.y, 1)], "to": [nx, ny], "angle": nang, "font_size": nfs})
        else:
            placed_strings[lid_s].append(old_poly)

    return {"applied": (not dry_run) and bool(relocated), "relocated_count": len(relocated), "relocated": relocated}


def convert_rf_polys_to_lines_and_arcs(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
) -> dict[str, Any]:
    """Convert copper-layer `POLY` trace records on `net_name` into explicit `LINE` primitives."""
    want_u = (net_name or "").strip().upper()
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    converted_polys: list[str] = []
    added_lines: list[str] = []

    for (rtype, rid), rec in list(doc.compacted_records.items()):
        if rtype != "POLY" or not isinstance(rec.data, dict):
            continue
        lid = int(rec.data.get("layerId", 0) or 0)
        pnet = str(rec.data.get("netName") or "").strip()
        if lid not in cu_layers or pnet.upper() != want_u:
            continue
        path = rec.data.get("path") or []
        width = max(float(rec.data.get("width") or 10.0), 4.0)
        pts: list[tuple[float, float]] = []
        i = 0
        while i < len(path):
            tok = path[i]
            if isinstance(tok, (int, float)) and i + 1 < len(path) and isinstance(path[i + 1], (int, float)):
                pts.append((float(tok), float(path[i + 1])))
                i += 2
            else:
                i += 1
        if len(pts) < 2:
            continue
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if math.hypot(x1 - x0, y1 - y0) > 0.5:
                lid_new = patcher.add_line(pnet, lid, x0, y0, x1, y1, width)
                doc.lines[lid_new] = LinePrimitive(lid_new, 0, pnet, lid, x0, y0, x1, y1, width, False, {})
                added_lines.append(lid_new)
        patcher._pending_lines.append(patcher._format_record("POLY", rid, patcher._alloc_ticket(), None))
        doc.compacted_records.pop((rtype, rid), None)
        converted_polys.append(rid)

    return {"converted_poly_count": len(converted_polys), "converted_poly_ids": converted_polys, "added_line_ids": added_lines}


def bridge_ref_gnd_splits(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    *,
    min_clearance_mil: float = 6.5,
    extra_via_pts: list[tuple[float, float]] | None = None,
) -> dict[str, Any]:
    """Bridge L2 `REF_GND_SPLIT` discontinuities beneath RF traces using collision-safe paired GND vias + strap."""
    rep = analyze_rf_pcb(doc, net_name=net_name)
    splits = [d for d in rep.defects if d.code == "REF_GND_SPLIT" and d.location_mil is not None]
    if not splits:
        return {"bridged_count": 0, "added_vias": 0, "added_lines": 0}

    cu_layers = doc.copper_layer_ids() or [1, 2]
    ref_lid = 2 if (doc.net_lines(net_name) and doc.net_lines(net_name)[0].layer_id == 1) else (cu_layers[1] if len(cu_layers) > 1 else 2)
    bpoly = _board_bounds_polygon(doc)
    obs_all = {lid: _build_foreign_obstacles(doc, {"GND"}, lid) for lid in cu_layers}
    obs_ref = obs_all.get(ref_lid, Polygon())

    rf_lines = doc.net_lines(net_name)
    bridged = 0
    vias_added = 0
    lines_added = 0
    existing_vpts = [(v.center_x, v.center_y) for v in doc.vias.values()]
    if extra_via_pts:
        existing_vpts.extend((float(px), float(py)) for px, py in extra_via_pts)
    for p in doc.pads.values():
        if p.hole:
            existing_vpts.append((p.center_x, p.center_y))

    for sp in splits:
        sx, sy = sp.location_mil
        near_ln = min(rf_lines, key=lambda ln: LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(Point(sx, sy)), default=None)
        if near_ln is not None and math.hypot(near_ln.end_x - near_ln.start_x, near_ln.end_y - near_ln.start_y) > 1.0:
            ux = (near_ln.end_x - near_ln.start_x) / math.hypot(near_ln.end_x - near_ln.start_x, near_ln.end_y - near_ln.start_y)
            uy = (near_ln.end_y - near_ln.start_y) / math.hypot(near_ln.end_x - near_ln.start_x, near_ln.end_y - near_ln.start_y)
        else:
            ux, uy = 1.0, 0.0

        # Place paired GND vias at (-55*ux, -55*uy) & (+55*ux, +55*uy) offset laterally across split seam
        placed_pair: list[tuple[float, float]] = []
        for lat_s in (42.0, -42.0, 56.0, -56.0):
            pair_pts = []
            for along in (-38.0, 38.0):
                vx = round(sx + along * ux - lat_s * uy, 2)
                vy = round(sy + along * uy + lat_s * ux, 2)
                vpt = Point(vx, vy)
                if bpoly is not None and not bpoly.buffer(-16.0).contains(vpt):
                    continue
                if any(math.hypot(vx - ex, vy - ey) < 26.0 for ex, ey in existing_vpts):
                    continue
                if any(not o.is_empty and vpt.buffer(12.0 + min_clearance_mil).intersects(o) for o in obs_all.values()):
                    continue
                pair_pts.append((vx, vy))
            if len(pair_pts) == 2:
                seg_br = LineString(pair_pts).buffer(8.0 + min_clearance_mil)
                if obs_ref.is_empty or not obs_ref.intersects(seg_br):
                    placed_pair = pair_pts
                    break
        if len(placed_pair) == 2:
            for vx, vy in placed_pair:
                patcher.add_via(vx, vy, net_name="GND", hole_diameter=11.811, via_diameter=23.622, via_type="SUTURE")
                existing_vpts.append((vx, vy))
                vias_added += 1
            commit_route_to_doc_and_patcher(
                doc, patcher,
                {"segments": [{"net": "GND", "layer": ref_lid, "start_x": placed_pair[0][0], "start_y": placed_pair[0][1], "end_x": placed_pair[1][0], "end_y": placed_pair[1][1], "width_mil": 16.0}], "vias": []},
            )
            lines_added += 1
            bridged += 1

    return {"bridged_count": bridged, "added_vias": vias_added, "added_lines": lines_added}


def is_purely_passive_rf_board(doc: PcbDocument, comp_pins: dict[str, dict[str, str]] | None = None) -> bool:
    """Return True iff the board contains zero active DC power ICs/regulators and zero DC power rails."""
    if not doc.components:
        return False
    comp_pads_map = _build_pad_to_comp(doc)[1]
    if comp_pins is None:
        comp_pins = _build_comp_pins_map(doc, comp_pads_map)
    all_nets: set[str] = {p.net_name.strip() for p in doc.pads.values() if p.net_name and p.net_name.strip()}
    all_nets.update(ln.net_name.strip() for ln in doc.lines.values() if ln.net_name and ln.net_name.strip())
    if any(_is_power_net(n) and not is_ground_net_name(n) for n in all_nets):
        return False
    active_roles = {"ic", "ldo", "dcdc", "mcu", "pmic", "regulator", "opamp"}
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        role = classify_component_role(doc, cid, comp_pins)
        if role in active_roles:
            return False
    return True


def prune_dangling_copper_stubs(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    min_length_mil: float = 5.0,
    target_nets: set[str] | None = None,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Prune open-ended non-antenna dangling copper trace stubs (> min_length_mil) whose free end touches no pad/via/arc/poly/trace."""
    from ..eprj3.geometry import arc_to_geometry, poly_stroke_to_geometry

    target_u = {n.strip().upper() for n in target_nets if n and n.strip()} if target_nets is not None else None
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    pruned_ids: list[str] = []
    tol = 2.0

    def _copper_poly_geoms(nu_t: str, layer_filter: int | None = None) -> list[Any]:
        out_p: list[Any] = []
        for rec_p in doc.compacted_records.values():
            if rec_p.rec_type != "POLY" or not isinstance(rec_p.data, dict):
                continue
            dp = rec_p.data
            plid = int(dp.get("layerId", 0) or 0)
            if plid not in cu_layers or (layer_filter is not None and plid != layer_filter):
                continue
            if str(dp.get("polyType") or "").upper() == "BOARD_OUTLINE":
                continue
            if (str(dp.get("netName") or "")).strip().upper() != nu_t:
                continue
            path_p = dp.get("path")
            if isinstance(path_p, list):
                pg = poly_stroke_to_geometry(path_p, width_mil=float(dp.get("width", 6.0) or 6.0))
                if pg is not None and not pg.is_empty:
                    out_p.append(pg.buffer(tol))
        return out_p

    def _pad_via_island_count(nu_t: str, skip_id: str = "") -> int:
        geoms: list[Any] = [
            pad_to_geometry(p).buffer(tol)
            for p in doc.pads.values()
            if (p.net_name or "").strip().upper() == nu_t
        ] + [
            Point(v.center_x, v.center_y).buffer(max(0.5 * v.via_diameter, 8.0) + tol)
            for v in doc.vias.values()
            if (v.net_name or "").strip().upper() == nu_t
        ]
        if len(geoms) <= 1:
            return len(geoms)
        for ol in doc.lines.values():
            if ol.id != skip_id and ol.layer_id in cu_layers and (ol.net_name or "").strip().upper() == nu_t:
                geoms.append(line_to_geometry(ol).buffer(tol))
        for oa in doc.arcs.values():
            if oa.layer_id in cu_layers and (oa.net_name or "").strip().upper() == nu_t:
                geoms.append(arc_to_geometry(oa).buffer(tol))
        geoms.extend(_copper_poly_geoms(nu_t))
        u = unary_union(geoms)
        return len(u.geoms) if hasattr(u, "geoms") else 1

    for _pass in range(4):
        did_any = False
        all_lines_by_grp: dict[tuple[int, str], list[LinePrimitive]] = {}
        by_grp: dict[tuple[int, str], list[LinePrimitive]] = {}
        for ln in list(doc.lines.values()):
            if ln.layer_id in cu_layers and ln.net_name:
                nu = ln.net_name.strip().upper()
                if is_ground_net_name(nu) or any(k in nu for k in ("ANT", "PCB_ANT", "DIPOLE", "MEANDER")):
                    continue
                if target_u is not None and nu not in target_u:
                    continue
                all_lines_by_grp.setdefault((ln.layer_id, nu), []).append(ln)
                if not ln.locked and math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > min_length_mil:
                    by_grp.setdefault((ln.layer_id, nu), []).append(ln)

        for (lid, nu), grp in by_grp.items():
            grp_all = all_lines_by_grp.get((lid, nu), grp)
            if len(grp_all) <= 1:
                continue
            net_pads = [pad_to_geometry(p).buffer(tol) for p in doc.pads.values() if (p.net_name or "").strip().upper() == nu and p.layer_id in (lid, 12)]
            net_vias = [Point(v.center_x, v.center_y).buffer(max(0.5 * v.via_diameter, 8.0) + tol) for v in doc.vias.values() if (v.net_name or "").strip().upper() == nu]
            net_arc_pts = [pt for a in doc.arcs.values() if a.layer_id == lid and (a.net_name or "").strip().upper() == nu for pt in ((a.start_x, a.start_y), (a.end_x, a.end_y))]
            net_polys = _copper_poly_geoms(nu, layer_filter=lid)

            def _end_touches(px: float, py: float, skip_id: str) -> tuple[bool, bool]:
                pt = Point(px, py)
                has_anchor = (
                    any(g.contains(pt) for g in net_pads)
                    or any(v.contains(pt) for v in net_vias)
                    or any(math.hypot(px - ax, py - ay) <= tol for ax, ay in net_arc_pts)
                    or any(gp.contains(pt) for gp in net_polys)
                )
                has_other_ln = any(
                    ol.id != skip_id and ol.id in doc.lines and (
                        math.hypot(px - ol.start_x, py - ol.start_y) <= tol
                        or math.hypot(px - ol.end_x, py - ol.end_y) <= tol
                        or LineString([(ol.start_x, ol.start_y), (ol.end_x, ol.end_y)]).distance(pt) <= tol
                    )
                    for ol in grp_all
                )
                return has_anchor, has_other_ln

            for ln in grp:
                if ln.id not in doc.lines:
                    continue
                live_grp = [ol for ol in grp_all if ol.id in doc.lines]
                if len(live_grp) <= 1:
                    break
                s_anc, s_ln = _end_touches(ln.start_x, ln.start_y, ln.id)
                e_anc, e_ln = _end_touches(ln.end_x, ln.end_y, ln.id)
                free_s = (not s_anc) and (not s_ln)
                free_e = (not e_anc) and (not e_ln)
                if free_s ^ free_e:
                    if _pad_via_island_count(nu, skip_id=ln.id) > _pad_via_island_count(nu):
                        continue
                    if not dry_run:
                        patcher.delete_line(ln.id)
                        doc.lines.pop(ln.id, None)
                    pruned_ids.append(ln.id)
                    did_any = True
        if not did_any:
            break

    return {"applied": (not dry_run) and bool(pruned_ids), "pruned_count": len(pruned_ids), "pruned_line_ids": pruned_ids}


def sync_rf_custom_rule_gap(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    gap_mil: float,
    *,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Tune the custom `SAFE` RULE `track_pour` spacing (row 7 col 0) bound to `net_name` for exact CPWG `S`."""
    nu = (net_name or "").strip().upper()
    if not nu or gap_mil <= 0.0:
        return {"updated": False}
    rules_info = _parse_safe_rules_and_selectors(doc)
    rname = rules_info.get("net_safe_bindings", {}).get(nu, "")
    if not rname:
        return {"updated": False}
    g_round = round(float(gap_mil), 4)
    updated_rules: list[str] = []
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype != "RULE" or not isinstance(rec.data, dict):
            continue
        rn = str(rec.data.get("ruleName") or "")
        rid_name = ""
        if rid.strip().startswith("["):
            try:
                arr = json.loads(rid)
                if isinstance(arr, list) and len(arr) >= 3 and str(arr[1]).upper() == "SAFE":
                    rid_name = str(arr[2])
            except json.JSONDecodeError:
                rid_name = ""
        if rn != rname and rid_name != rname:
            continue
        rc = dict(rec.data.get("ruleContext") or {})
        ss_list = list(rc.get("safeSpacing") or []) if isinstance(rc.get("safeSpacing"), list) else []
        changed_r = False
        new_ss: list[Any] = []
        for ent in ss_list:
            if not isinstance(ent, dict) or not isinstance(ent.get("content"), list):
                new_ss.append(ent)
                continue
            ct = [list(r) if isinstance(r, list) else r for r in ent["content"]]
            for r_idx in (7, 11):
                if len(ct) > r_idx and isinstance(ct[r_idx], list) and len(ct[r_idx]) > 0:
                    cur_g = float(ct[r_idx][0] or 0.0)
                    if abs(cur_g - g_round) > 0.05:
                        ct[r_idx][0] = g_round
                        changed_r = True
            new_ss.append({**ent, "content": ct})
        if changed_r:
            nd = {**rec.data, "ruleContext": {**rc, "safeSpacing": new_ss}}
            if not dry_run:
                t_val = patcher._alloc_ticket()
                patcher._pending_lines.append(patcher._format_record("RULE", rid, t_val, nd))
                rec.data = nd
                rec.ticket = t_val
            updated_rules.append(rname)
    return {"updated": bool(updated_rules), "rule_name": rname, "track_pour_mil": g_round}


def find_rf_bias_stem_nets(doc: PcbDocument, net_name: str) -> set[str]:
    """Identify 2-pin Bias-Tee stem nets connected via series inductor/resistor/cap off RF `net_name`."""
    nu = (net_name or "").strip().upper()
    out = {nu}
    comp_pads_map = _build_pad_to_comp(doc)[1]
    for _cid, cpads in comp_pads_map.items():
        cnets = {p.net_name.strip().upper() for p in cpads if p.net_name and p.net_name.strip()}
        if len(cpads) == 2 and nu in cnets:
            for onet in cnets:
                if onet != nu and not is_ground_net_name(onet) and (onet.startswith("$1N") or "BIAS" in onet):
                    out.add(onet)
    return out


def resolve_hole_clearance_mil(doc: PcbDocument, default_mil: float = 11.811) -> float:
    """Parse `RULE OTHER otherClearance` `holeClearance` (mil) with a +1.0 mil DRC safety guard."""
    clr = float(default_mil)
    for (rt, rid), rec in doc.compacted_records.items():
        if rt == "RULE" and isinstance(rec.data, dict) and "OTHER" in rid.upper():
            rc = rec.data.get("ruleContext")
            if isinstance(rc, dict) and rc.get("holeClearance") is not None:
                try:
                    clr = max(clr, float(rc["holeClearance"]))
                except (TypeError, ValueError):
                    pass
    return clr + 1.0


def build_th_pad_via_keepout(doc: PcbDocument, *, via_dia_mil: float = 24.0, via_hole_mil: float = 12.0) -> Polygon:
    """Build keepout covering ALL through-hole pads (including same-net GND TH pads) for drill-hole + copper clearance."""
    eff_hole_clr = resolve_hole_clearance_mil(doc)
    vr = 0.5 * via_dia_mil
    vhr = 0.5 * via_hole_mil
    geoms: list[Any] = []
    for p in doc.pads.values():
        if not _pad_has_hole(p):
            continue
        pg = pad_to_geometry(p)
        hw = float(p.hole.get("width", 0.0) or 0.0) if isinstance(p.hole, dict) else 0.0
        hh = float(p.hole.get("height", 0.0) or 0.0) if isinstance(p.hole, dict) else 0.0
        pad_hr = 0.5 * max(hw, hh, 0.0)
        b0, b1, b2, b3 = pg.bounds
        pad_r = 0.5 * math.hypot(b2 - b0, b3 - b1)
        geoms.append(pg.buffer(vr + 2.0))
        geoms.append(Point(p.center_x, p.center_y).buffer(max(pad_hr + vhr + eff_hole_clr, pad_r + vr + 8.0)))
    return unary_union(geoms) if geoms else Polygon()


def resolve_effective_rf_via_clearance_mil(doc: PcbDocument) -> float:
    """Resolve effective RF SAFE rule clearance (mil) for GND vias without false-flagging compliant vias."""
    ri = _parse_safe_rules_and_selectors(doc)
    max_clr = max(
        (
            float(ent[k])
            for rinfo in (ri.get("rules") or {}).values()
            if not rinfo.get("is_default")
            for ent in (rinfo.get("per_layer") or {}).values()
            for k in ("track_track", "track_smd_pad", "track_th_pad", "track_pour")
            if k in ent
        ),
        default=0.0,
    )
    return round(min(10.5, max(7.0, max_clr + 0.35)), 3)


def nudge_rule_violating_gnd_vias(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    rf_net_name: str = "",
) -> dict[str, Any]:
    """Orthogonally nudge or cleanly delete isolated GND vias violating RF SAFE or TH-pad drill-hole clearance."""
    req_clr, eff_hole_clr = resolve_effective_rf_via_clearance_mil(doc), resolve_hole_clearance_mil(doc)
    bpoly = _board_bounds_polygon(doc)
    safe_b = bpoly.buffer(-16.0) if (bpoly is not None and not bpoly.is_empty) else None
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    smd_pad_raw = unary_union([pad_to_geometry(p) for p in doc.pads.values() if not _pad_has_hole(p)]) if doc.pads else Polygon()
    gnd_attach_geoms = (
        [pad_to_geometry(p) for p in doc.pads.values() if not _pad_has_hole(p) and is_ground_net_name(p.net_name)]
        + [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id in cu_layers and is_ground_net_name(ln.net_name)]
        + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id in cu_layers and is_ground_net_name(a.net_name)]
    )
    gnd_attach = unary_union(gnd_attach_geoms) if gnd_attach_geoms else Polygon()
    f_obs_geoms = (
        [pad_to_geometry(p) for p in doc.pads.values() if not is_ground_net_name(p.net_name)]
        + [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id in cu_layers and not is_ground_net_name(ln.net_name)]
        + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id in cu_layers and not is_ground_net_name(a.net_name)]
    )
    f_obs = unary_union(f_obs_geoms) if f_obs_geoms else Polygon()
    rf_u = (rf_net_name or "").strip().upper()
    non_gnd_lines = [
        (ln, LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]))
        for ln in doc.lines.values()
        if ln.layer_id in cu_layers and not is_ground_net_name(ln.net_name) and math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) >= 1.0
    ]
    th_pads = [p for p in doc.pads.values() if _pad_has_hole(p)]

    def _violates_th(cx: float, cy: float, vr: float, vhr: float) -> bool:
        pt = Point(cx, cy)
        for p in th_pads:
            pad_hr = 0.5 * max(float(p.hole.get("width", 0.0) or 0.0), float(p.hole.get("height", 0.0) or 0.0), 0.0) if isinstance(p.hole, dict) else 0.0
            if math.hypot(cx - p.center_x, cy - p.center_y) < (pad_hr + vhr + eff_hole_clr) or pad_to_geometry(p).buffer(vr + 2.0).contains(pt):
                return True
        return False

    def _first_ok(v_obj: Any, vr: float, vhr: float, dirs: list[tuple[float, float]], steps: tuple[float, ...]) -> tuple[float, float] | None:
        for step in steps:
            for dx, dy in dirs:
                cx, cy = round(v_obj.center_x + step * dx, 2), round(v_obj.center_y + step * dy, 2)
                c_disc = Point(cx, cy).buffer(vr)
                if (safe_b is not None and not safe_b.is_empty and not safe_b.contains(c_disc)) or (not smd_pad_raw.is_empty and smd_pad_raw.intersects(c_disc)):
                    continue
                if _violates_th(cx, cy, vr, vhr) or (not f_obs.is_empty and c_disc.distance(f_obs) < req_clr):
                    continue
                if any(ov.id != v_obj.id and math.hypot(cx - ov.center_x, cy - ov.center_y) < max(vr + 0.5 * ov.via_diameter + 7.5, vhr + 0.5 * ov.hole_diameter + eff_hole_clr) for ov in doc.vias.values()):
                    continue
                return (cx, cy)
        return None

    nudged: list[dict[str, Any]] = []
    deleted: list[str] = []
    for v in list(doc.vias.values()):
        if v.locked or not is_ground_net_name(v.net_name):
            continue
        vr, vhr, vpt = 0.5 * max(v.via_diameter, 18.0), 0.5 * max(v.hole_diameter, 10.0), Point(v.center_x, v.center_y)
        if not gnd_attach.is_empty and gnd_attach.intersects(vpt.buffer(vr + 1.0)):
            continue
        bad_th = _violates_th(v.center_x, v.center_y, vr, vhr)
        bad_rf = (not f_obs.is_empty) and (vpt.buffer(vr).distance(f_obs) < req_clr - 0.1)
        if not bad_th and not bad_rf:
            continue
        chosen: tuple[float, float] | None = None
        near_ln = min(
            ((round(lseg.distance(vpt) - 0.5 * ln.width, 1), 0 if (rf_u and (ln.net_name or "").strip().upper() == rf_u) else 1, ln) for ln, lseg in non_gnd_lines if lseg.distance(vpt) <= 90.0),
            key=lambda it: (it[0], it[1]),
            default=None,
        )
        if near_ln is not None:
            ln_ref = near_ln[2]
            seg_l = math.hypot(ln_ref.end_x - ln_ref.start_x, ln_ref.end_y - ln_ref.start_y)
            tx, ty = (ln_ref.end_x - ln_ref.start_x) / seg_l, (ln_ref.end_y - ln_ref.start_y) / seg_l
            signed_d = (v.center_x - ln_ref.start_x) * (-ty) + (v.center_y - ln_ref.start_y) * tx
            normals = [(-ty, tx), (ty, -tx)] if abs(signed_d) <= 1e-4 else ([(-ty, tx)] if signed_d > 0.0 else [(ty, -tx)])
            chosen = _first_ok(v, vr, vhr, normals, (4.0, 7.0, 10.0, 14.0))
        cur_gnd_vias = sum(1 for ov in doc.vias.values() if is_ground_net_name(ov.net_name))
        if chosen is None and cur_gnd_vias < 4:
            card_dirs = sorted(
                [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)],
                key=lambda d: Point(v.center_x + 12.0 * d[0], v.center_y + 12.0 * d[1]).distance(f_obs) if not f_obs.is_empty else 0.0,
                reverse=True,
            )
            chosen = _first_ok(v, vr, vhr, card_dirs, (4.0, 8.0, 12.0))
        if chosen is not None:
            payload = dict(v.raw)
            payload.setdefault("partitionId", "")
            payload.setdefault("groupId", 0)
            payload.setdefault("locked", False)
            payload.setdefault("zIndex", 1)
            payload.setdefault("netName", v.net_name or "GND")
            payload.setdefault("ruleName", "default")
            payload.setdefault("holeDiameter", round(v.hole_diameter, 4))
            payload.setdefault("viaDiameter", round(v.via_diameter, 4))
            payload.setdefault("viaType", str(v.via_type or "NORMAL").upper())
            payload["centerX"], payload["centerY"] = round(chosen[0], 4), round(chosen[1], 4)
            t_val = patcher._alloc_ticket()
            patcher._pending_lines.append(patcher._format_record("VIA", v.id, t_val, payload))
            v.center_x, v.center_y, v.ticket, v.raw = payload["centerX"], payload["centerY"], t_val, payload
            if ("VIA", v.id) in doc.compacted_records:
                doc.compacted_records[("VIA", v.id)].data = payload
                doc.compacted_records[("VIA", v.id)].ticket = t_val
            nudged.append({"via_id": v.id, "to": list(chosen)})
        elif bad_th or cur_gnd_vias > 1:
            patcher.delete_via(v.id)
            doc.vias.pop(v.id, None)
            deleted.append(v.id)
    return {"nudged_count": len(nudged), "deleted_count": len(deleted), "nudged": nudged, "deleted": deleted, "req_clearance_mil": req_clr, "hole_clearance_mil": eff_hole_clr}


def polish_rf_net_cpwg_and_geometry(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_name: str,
    *,
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    coplanar_gap_mil: float | None = 8.0,
    min_clearance_mil: float = 6.0,
) -> dict[str, Any]:
    """Convert RF POLY->LINE, tune CPWG `S` & `W` (including Bias-Tee stems), chamfer 90° corners, and prune stubs."""
    from .analyzer import analyze_rf_pcb, resolve_net_track_pour_gap_mil
    from .router_astar import chamfer_90deg_bends
    from ..physics.impedance import solve_width_for_impedance_mil
    from ..physics.stackups import resolve_stackup

    poly_res = convert_rf_polys_to_lines_and_arcs(doc, patcher, net_name)
    reconcile_asymmetric_custom_rules(doc, patcher)
    nudge_rule_violating_gnd_vias(doc, patcher, rf_net_name=net_name)

    rep = analyze_rf_pcb(doc, net_name=net_name, freq_ghz=freq_ghz, target_z0_ohm=target_z0_ohm, coplanar_gap_mil=coplanar_gap_mil)
    use_gap = coplanar_gap_mil if rep.recommended_mode == "cpwg" else None
    if use_gap is not None:
        sync_res = sync_rf_custom_rule_gap(doc, patcher, net_name, use_gap)
        if not sync_res.get("updated"):
            rg = resolve_net_track_pour_gap_mil(doc, net_name)
            if rg is not None and rg > 0.5:
                use_gap = rg

    stackup = resolve_stackup(doc, None)
    imp = solve_width_for_impedance_mil(target_z0_ohm, stackup, coplanar_gap_mil=use_gap, freq_ghz=freq_ghz)
    target_w = round(imp.width_mil, 2)
    target_nets_u = find_rf_bias_stem_nets(doc, net_name)

    tuned = 0
    for ln in list(doc.lines.values()):
        nu = (ln.net_name or "").strip().upper()
        if ln.locked or nu not in target_nets_u:
            continue
        seg = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        adj_pad_ids = {
            p.id for p in doc.pads.values()
            if p.layer_id in (ln.layer_id, 12) and (
                pad_to_geometry(p).buffer(2.0).contains(Point(ln.start_x, ln.start_y))
                or pad_to_geometry(p).buffer(2.0).contains(Point(ln.end_x, ln.end_y))
            )
        }
        f_obs_geoms = [
            pad_to_geometry(p) for p in doc.pads.values()
            if p.id not in adj_pad_ids and p.layer_id in (ln.layer_id, 12) and (p.net_name or "").strip().upper() != nu
        ] + [
            line_to_geometry(ol) for ol in doc.lines.values()
            if ol.layer_id == ln.layer_id and (ol.net_name or "").strip().upper() != nu
        ] + [
            Point(v.center_x, v.center_y).buffer(0.5 * max(v.via_diameter, 18.0))
            for v in doc.vias.values()
            if (v.net_name or "").strip().upper() != nu
        ]
        f_obs = unary_union(f_obs_geoms) if f_obs_geoms else Polygon()
        safe_w = target_w
        if not f_obs.is_empty:
            max_w = 2.0 * (seg.distance(f_obs) - min_clearance_mil)
            if max_w < safe_w:
                safe_w = max(ln.width, round(max(4.0, max_w), 2))
        # If long segment (>= 45 mil) is pinched ONLY at a pad pin-escape end while remaining trunk (>= 25 mil) has room,
        # split off a short ~20 mil escape neckdown so the main trunk widens freely to 50 ohm target_w!
        if safe_w < target_w - 1.5 and seg.length >= 45.0 and not f_obs.is_empty:
            ds = Point(ln.start_x, ln.start_y).distance(f_obs)
            de = Point(ln.end_x, ln.end_y).distance(f_obs)
            req_d = 0.5 * target_w + min_clearance_mil
            if (ds < req_d <= de) or (de < req_d <= ds):
                dx, dy = (ln.end_x - ln.start_x) / seg.length, (ln.end_y - ln.start_y) / seg.length
                best_split: tuple[float, float, float, float, float, float, float] | None = None
                for esc_cand in (20.0, 28.0, 36.0, 45.0):
                    if esc_cand > seg.length - 25.0:
                        break
                    if ds < de:
                        sx0, sy0 = ln.start_x, ln.start_y
                        mx, my = round(sx0 + esc_cand * dx, 4), round(sy0 + esc_cand * dy, 4)
                        tx1, ty1 = ln.end_x, ln.end_y
                    else:
                        sx0, sy0 = ln.end_x, ln.end_y
                        mx, my = round(sx0 - esc_cand * dx, 4), round(sy0 - esc_cand * dy, 4)
                        tx1, ty1 = ln.start_x, ln.start_y
                    trunk_ls = LineString([(mx, my), (tx1, ty1)])
                    trunk_w = round(min(target_w, max(safe_w, 2.0 * (trunk_ls.distance(f_obs) - min_clearance_mil))), 2)
                    if best_split is None or trunk_w > best_split[6] + 0.3:
                        best_split = (sx0, sy0, mx, my, tx1, ty1, trunk_w)
                    if trunk_w >= target_w - 0.5:
                        break
                if best_split is not None and best_split[6] > safe_w + 1.5:
                    sx0, sy0, mx, my, tx1, ty1, trunk_w = best_split
                    patcher.delete_line(ln.id)
                    doc.lines.pop(ln.id, None)
                    id_e = patcher.add_line(ln.net_name, ln.layer_id, sx0, sy0, mx, my, round(safe_w, 4))
                    id_t = patcher.add_line(ln.net_name, ln.layer_id, mx, my, tx1, ty1, round(trunk_w, 4))
                    doc.lines[id_e] = LinePrimitive(id_e, patcher._next_ticket, ln.net_name, ln.layer_id, sx0, sy0, mx, my, round(safe_w, 4))
                    doc.lines[id_t] = LinePrimitive(id_t, patcher._next_ticket, ln.net_name, ln.layer_id, mx, my, tx1, ty1, round(trunk_w, 4))
                    tuned += 1
                    continue
        if abs(safe_w - ln.width) > 0.2:
            patcher.update_line(ln, width=round(safe_w, 4))
            ln.width = round(safe_w, 4)
            tuned += 1

    ch_res = chamfer_90deg_bends(doc, patcher)
    pr_res = prune_dangling_copper_stubs(doc, patcher, target_nets=target_nets_u)
    return {
        "converted_poly_count": poly_res.get("converted_poly_count", 0),
        "tuned_segments": tuned,
        "target_width_mil": target_w,
        "coplanar_gap_mil": use_gap,
        "chamfered_count": ch_res.get("chamfered_count", 0),
        "pruned_stubs": pr_res.get("pruned_count", 0),
    }


def retune_rf_nets_post_repour(pcb_path: Path) -> bool:
    """Closed-loop CPWG retune against freshly poured POURED copper geometry; returns True if PCB was updated."""
    from .analyzer import analyze_rf_pcb
    from .rf_chain import discover_rf_chains
    from ..eprj3.parser import parse_epcb2
    from ..physics.impedance import solve_width_for_impedance_mil
    from ..physics.stackups import resolve_stackup

    pp_doc = parse_epcb2(pcb_path)
    chains_pp = discover_rf_chains(pp_doc)
    rf_nets_pp = list(dict.fromkeys([rn for ch in (chains_pp.get("chains") or []) for rn in (ch.get("rf_nets") or [])]))
    if not rf_nets_pp:
        return False
    pp_patcher = SafeEpcb2Patcher(pp_doc)
    pp_st = resolve_stackup(pp_doc, None)
    pp_changed = False
    for rnet in rf_nets_pp:
        try:
            rrep = analyze_rf_pcb(pp_doc, net_name=rnet, target_z0_ohm=50.0)
        except (ValueError, KeyError):
            continue
        if rrep.max_z0_error_pct <= 5.0:
            continue
        r_lns = {ln.id: ln for ln in pp_doc.net_lines(rnet)}
        for seg_r in rrep.segments:
            ln_r = r_lns.get(seg_r.primitive_id)
            if ln_r is None or ln_r.locked:
                continue
            w_tgt = round(solve_width_for_impedance_mil(50.0, pp_st, coplanar_gap_mil=seg_r.measured_gap_mil, freq_ghz=rrep.freq_ghz).width_mil, 2)
            if abs(w_tgt - ln_r.width) <= 0.5:
                continue
            adj_p = {
                p.id for p in pp_doc.pads.values()
                if p.layer_id in (ln_r.layer_id, 12) and (
                    pad_to_geometry(p).buffer(2.0).contains(Point(ln_r.start_x, ln_r.start_y))
                    or pad_to_geometry(p).buffer(2.0).contains(Point(ln_r.end_x, ln_r.end_y))
                )
            }
            f_o = unary_union(
                [pad_to_geometry(p) for p in pp_doc.pads.values() if p.id not in adj_p and p.layer_id in (ln_r.layer_id, 12) and (p.net_name or "").upper() != rnet.upper()]
                + [line_to_geometry(ol) for ol in pp_doc.lines.values() if ol.layer_id == ln_r.layer_id and (ol.net_name or "").upper() != rnet.upper()]
                + [Point(v.center_x, v.center_y).buffer(0.5 * max(v.via_diameter, 18.0)) for v in pp_doc.vias.values() if (v.net_name or "").upper() != rnet.upper()]
                or [Polygon()]
            )
            w_safe = w_tgt if f_o.is_empty else min(w_tgt, round(max(4.0, 2.0 * (LineString([(ln_r.start_x, ln_r.start_y), (ln_r.end_x, ln_r.end_y)]).distance(f_o) - 6.0)), 2))
            if abs(w_safe - ln_r.width) > 0.5 and w_safe > 4.0:
                pp_patcher.update_line(ln_r, width=round(w_safe, 4))
                pp_changed = True
    if pp_changed:
        pp_raw = pcb_path.read_text(encoding="utf-8").splitlines()
        pcb_path.write_text("\n".join(pp_patcher.apply_to_lines(pp_raw)) + "\n", encoding="utf-8", newline="\n")
    return pp_changed
