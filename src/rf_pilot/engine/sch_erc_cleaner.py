"""Universal EasyEDA Pro V3 Schematic ERC Cleaner (`ONENETNAME`, `ATTRMATCHCODE`, orphan wires).

Deterministic, zero-hardcoding schematic cleanup:
1. Removes 0-pin orphan wires and anonymous single-pin `$1N*` dangling stubs/netflags (`ONENETNAME`).
2. Synchronizes `COMPONENT` `ATTR` records with embedded `DEVICE` `META.attributes` (`ATTRMATCHCODE`).
"""

from __future__ import annotations

import json
import logging
import re
import uuid
from collections import defaultdict
from pathlib import Path
from typing import Any

from ..eprj3.parser import parse_epcb2, parse_epcb2_line

_LOG = logging.getLogger(__name__)
from ..eprj3.sch_parser import (
    SafeEschPatcher,
    SchematicDocument,
    _point_on_segment,
    parse_esch2,
    transform_symbol_pin,
)

_ANON_NET_RE = re.compile(r"^\$1N\d+$", re.IGNORECASE)
_LCSC_ID_RE = re.compile(r"^C\d{3,10}$", re.IGNORECASE)
_SYNC_ATTR_KEYS = (
    "Value",
    "Supplier Part",
    "Supplier",
    "Manufacturer Part",
    "Manufacturer",
    "Supplier Footprint",
    "LCSC Part Name",
    "JLCPCB Part Class",
)
_LCSC_SYNC_DEV_KEYS = (
    "LCSC Part Name",
    "Supplier Part",
    "Supplier",
    "Manufacturer",
    "Manufacturer Part",
    "Supplier Footprint",
    "JLCPCB Part Class",
    "Datasheet",
    "Value",
    "Tolerance",
    "Voltage Rating",
    "Power(Watts)",
    "Voltage-Supply(Max)",
    "Temperature Coefficient",
    "Operating Temperature",
    "Type",
    "Number of Turns",
    "Name",
    "Description",
)
_PROTECTED_DEV_KEYS = {"Symbol", "Footprint", "Designator", "3D Model", "3D Model Title", "3D Model Transform"}


def _build_pin_net_index(sch_doc: SchematicDocument) -> tuple[dict[str, int], dict[str, list[tuple[str, str, float, float]]]]:
    """Count electrical pin touches per net and per wire."""
    net_pin_counts: dict[str, int] = defaultdict(int)
    pin_pts_by_page: dict[str, list[tuple[str, str, float, float]]] = defaultdict(list)

    for comp in sch_doc.components.values():
        if comp.is_drawing_frame or comp.is_net_flag:
            continue
        sym_pins = sch_doc.get_symbol_pins_for_component(comp)
        for pin in sym_pins.values():
            px, py = transform_symbol_pin(
                pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
            )
            p_ovr = comp.pin_attrs.get(pin.pin_id, {}).get("NET")
            net_u = ""
            if p_ovr and p_ovr[1] is not None and str(p_ovr[1]).strip():
                net_u = str(p_ovr[1]).strip().upper()
            else:
                net_u = sch_doc.resolve_net_at_point(px, py, page_uuid=comp.page_uuid).strip().upper()
            if net_u:
                net_pin_counts[net_u] += 1
            entry = (comp.id, pin.pin_number or pin.pin_id, px, py)
            pin_pts_by_page[comp.page_uuid or ""].append(entry)
            pin_pts_by_page["__ALL__"].append(entry)
    return net_pin_counts, pin_pts_by_page


def _compute_wire_island_pin_counts(
    sch_doc: SchematicDocument,
    pin_pts_by_page: dict[str, list[tuple[str, str, float, float]]],
) -> tuple[dict[str, int], dict[str, int]]:
    """Compute per-wire direct touching pin count and connected wire-island pin count."""
    direct_pins: dict[str, int] = {}
    wire_ids = list(sch_doc.wires.keys())
    adj: dict[str, set[str]] = {wid: set() for wid in wire_ids}

    for wid, wg in sch_doc.wires.items():
        pg_pins = pin_pts_by_page.get(wg.page_uuid or "") or pin_pts_by_page.get("__ALL__", [])
        touched = 0
        for _cid, _pnum, px, py in pg_pins:
            if any(
                _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.6)
                for seg in wg.segments
            ):
                touched += 1
        direct_pins[wid] = touched

    # Link wires that share an endpoint/junction on the same page
    by_page: dict[str, list[str]] = defaultdict(list)
    for wid, wg in sch_doc.wires.items():
        by_page[wg.page_uuid or ""].append(wid)
    for wids_pg in by_page.values():
        for i, w1_id in enumerate(wids_pg):
            w1 = sch_doc.wires[w1_id]
            pts1 = [(s.start_x, s.start_y) for s in w1.segments] + [(s.end_x, s.end_y) for s in w1.segments]
            for w2_id in wids_pg[i + 1 :]:
                w2 = sch_doc.wires[w2_id]
                pts2 = [(s.start_x, s.start_y) for s in w2.segments] + [(s.end_x, s.end_y) for s in w2.segments]
                if any(
                    _point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
                    for px, py in pts1
                    for s in w2.segments
                ) or any(
                    _point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
                    for px, py in pts2
                    for s in w1.segments
                ):
                    adj[w1_id].add(w2_id)
                    adj[w2_id].add(w1_id)

    island_pins: dict[str, int] = {}
    visited: set[str] = set()
    for wid in wire_ids:
        if wid in visited:
            continue
        comp_wids: list[str] = []
        stack = [wid]
        visited.add(wid)
        while stack:
            cur = stack.pop()
            comp_wids.append(cur)
            for nb in adj.get(cur, ()):
                if nb not in visited:
                    visited.add(nb)
                    stack.append(nb)
        total_island = sum(direct_pins.get(cw, 0) for cw in comp_wids)
        for cw in comp_wids:
            island_pins[cw] = total_island
    return direct_pins, island_pins


def clean_schematic_erc_in_patcher(
    sch_doc: SchematicDocument,
    sch_patcher: SafeEschPatcher,
    *,
    clean_onenetname: bool = True,
    clean_attrmatchcode: bool = True,
    clean_orphan_wires: bool = True,
    pcb_doc: Any = None,
    lcsc_meta_by_id: dict[str, dict[str, Any]] | None = None,
    strip_unverified_local_supplier: bool = False,
) -> dict[str, Any]:
    """Queue ERC cleanup patches onto `sch_patcher` (`ONENETNAME`, orphan wires, `ATTRMATCHCODE`)."""
    removed_orphan_wires: list[str] = []
    removed_orphan_graphic_lines: list[str] = []
    removed_onenet_wires: list[str] = []
    removed_onenet_flags: list[str] = []
    synced_attr_comps: list[str] = []
    synced_device_uuids: dict[str, dict[str, str]] = {}
    synced_device_meta: dict[str, dict[str, Any]] = {}
    remaining_single_pin_nets: list[str] = []

    net_pin_counts, pin_pts_by_page = _build_pin_net_index(sch_doc)
    direct_pins, island_pins = _compute_wire_island_pin_counts(sch_doc, pin_pts_by_page)

    pcb_pad_counts: dict[str, int] = defaultdict(int)
    if pcb_doc is not None:
        for pad in getattr(pcb_doc, "pads", {}).values():
            nu = str(getattr(pad, "net_name", "") or "").strip().upper()
            if nu:
                pcb_pad_counts[nu] += 1

    if clean_orphan_wires or clean_onenetname:
        nf_pts_by_page: dict[str, list[tuple[float, float]]] = defaultdict(list)
        for comp in sch_doc.components.values():
            if comp.is_net_flag:
                pts = list(sch_doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)]
                nf_pts_by_page[comp.page_uuid or ""].extend(pts)
                nf_pts_by_page["__ALL__"].extend(pts)

        for wid, wg in list(sch_doc.wires.items()):
            touching_pins = direct_pins.get(wid, 0)
            island_pin_cnt = island_pins.get(wid, touching_pins)
            rnet = (wg.resolved_net or wg.net_name or "").strip()
            rnet_u = rnet.upper()
            total_net_pins = net_pin_counts.get(rnet_u, 0) if rnet_u else 0
            pcb_pads = pcb_pad_counts.get(rnet_u, 0) if rnet_u else 0

            # 1) Completely disconnected wire with 0 electrical pin touches (on wire, wire-island, SCH net, or PCB net)
            if clean_orphan_wires and touching_pins == 0 and island_pin_cnt == 0 and total_net_pins == 0 and pcb_pads == 0:
                sch_patcher.delete_wire(wid)
                removed_orphan_wires.append(wid)
                continue

            # 2) Anonymous `$1N*` single-pin dangling stub (`ONENETNAME`)
            if (
                clean_onenetname
                and rnet
                and _ANON_NET_RE.match(rnet)
                and total_net_pins <= 1
                and island_pin_cnt <= 1
                and pcb_pads <= 1
            ):
                sch_patcher.delete_wire(wid)
                removed_onenet_wires.append(wid)
                continue

            # 3) Unnamed wire segments with a dangling open endpoint (`SHOWDANDLING`)
            if clean_orphan_wires and not (wg.net_name or "").strip() and wg.segments:
                pg_key = wg.page_uuid or ""
                pg_pins = pin_pts_by_page.get(pg_key) or pin_pts_by_page.get("__ALL__", [])
                pg_nfs = nf_pts_by_page.get(pg_key) or nf_pts_by_page.get("__ALL__", [])
                other_wires_segs = [
                    s
                    for owid, owg in sch_doc.wires.items()
                    if owid != wid and (not wg.page_uuid or not owg.page_uuid or owg.page_uuid == wg.page_uuid)
                    for s in owg.segments
                ]

                def _pt_connected(px: float, py: float, self_seg_id: str) -> bool:
                    if any(abs(px - x) <= 0.6 and abs(py - y) <= 0.6 for _, _, x, y in pg_pins):
                        return True
                    if any(abs(px - x) <= 0.6 and abs(py - y) <= 0.6 for x, y in pg_nfs):
                        return True
                    if any(
                        s.id != self_seg_id and _point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
                        for s in wg.segments
                    ):
                        return True
                    return any(
                        _point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
                        for s in other_wires_segs
                    )

                pruned_dangling = True
                while pruned_dangling and wg.segments:
                    pruned_dangling = False
                    for seg in list(wg.segments):
                        if (not _pt_connected(seg.start_x, seg.start_y, seg.id)) or (
                            not _pt_connected(seg.end_x, seg.end_y, seg.id)
                        ):
                            sch_patcher.delete_wire_segment(seg.id, page_uuid=wg.page_uuid)
                            removed_orphan_wires.append(seg.id)
                            pruned_dangling = True
                if not wg.segments:
                    sch_patcher.delete_wire(wid)
                    removed_orphan_wires.append(wid)
                    continue

            if rnet and total_net_pins == 1 and pcb_pads <= 1 and rnet not in remaining_single_pin_nets:
                remaining_single_pin_nets.append(rnet)

        if clean_onenetname:
            for comp in list(sch_doc.components.values()):
                if comp.is_net_flag and _ANON_NET_RE.match((comp.global_net_name or "").strip()):
                    nu = comp.global_net_name.strip().upper()
                    if net_pin_counts.get(nu, 0) <= 1 and pcb_pad_counts.get(nu, 0) <= 1:
                        sch_patcher.delete_component(comp.id)
                        removed_onenet_flags.append(comp.id)

    if clean_attrmatchcode:
        lcsc_map = {str(k).strip().upper(): v for k, v in (lcsc_meta_by_id or {}).items() if isinstance(v, dict)}
        for comp in sch_doc.components.values():
            if comp.is_drawing_frame or comp.is_net_flag or not comp.device_uuid:
                continue
            dmeta = sch_doc.device_meta.get(comp.device_uuid)
            if not isinstance(dmeta, dict):
                continue
            dev_attrs = dmeta.get("attributes")
            if not isinstance(dev_attrs, dict):
                continue

            comp_updates: dict[str, str] = {}
            dev_updates: dict[str, str] = {}
            dev_meta_extra: dict[str, Any] = {}

            orig_source = str(dmeta.get("source") or "").strip()
            c_sp_entry = comp.child_attrs.get("Supplier Part")
            c_sp = str(c_sp_entry[1]).strip() if (c_sp_entry and c_sp_entry[1] is not None) else ""
            d_sp = str(dev_attrs.get("Supplier Part") or "").strip()
            eff_sp = (c_sp or d_sp).upper()
            lmeta = lcsc_map.get(eff_sp) if (_LCSC_ID_RE.match(eff_sp) and lcsc_map) else None

            if lmeta is not None:
                op = dict(lmeta.get("otherProperty") or {})
                old_dev_val = str(dev_attrs.get("Value") or "").strip()
                old_dev_name = str(dev_attrs.get("Name") or "").strip()
                for key in _LCSC_SYNC_DEV_KEYS:
                    if key in _PROTECTED_DEV_KEYS:
                        continue
                    if key in op and op[key] is not None and str(op[key]).strip() != "":
                        new_v = str(op[key]).strip()
                        if str(dev_attrs.get(key) or "").strip() != new_v:
                            dev_updates[key] = new_v
                for key in _SYNC_ATTR_KEYS:
                    if key in op and op[key] is not None and str(op[key]).strip() != "":
                        new_v = str(op[key]).strip()
                        c_entry = comp.child_attrs.get(key)
                        c_val = str(c_entry[1]).strip() if (c_entry and c_entry[1] is not None) else ""
                        if c_entry is not None and c_val != new_v:
                            comp_updates[key] = new_v
                # Handle pre-existing parts whose DEVICE lacked Value / used ={Manufacturer Part} while LCSC defines Value
                op_val = str(op.get("Value") or "").strip()
                c_name_entry = comp.child_attrs.get("Name")
                if op_val and (not old_dev_val or old_dev_name == "={Manufacturer Part}"):
                    if c_name_entry is not None and (c_name_entry[1] is None or str(c_name_entry[1]).strip() == ""):
                        comp_updates["Name"] = op_val

                if lmeta.get("source") and str(dmeta.get("source") or "").strip() != str(lmeta["source"]):
                    dev_meta_extra["source"] = str(lmeta["source"])
                if lmeta.get("title") and str(dmeta.get("title") or "").strip() != str(lmeta["title"]):
                    dev_meta_extra["title"] = str(lmeta["title"])
                if lmeta.get("description"):
                    dev_updates.setdefault("Description", str(lmeta["description"]))
            else:
                for key in _SYNC_ATTR_KEYS:
                    c_entry = comp.child_attrs.get(key)
                    c_val = str(c_entry[1]).strip() if (c_entry and c_entry[1] is not None) else ""
                    d_val = str(dev_attrs.get(key) or "").strip()
                    if d_val.startswith("={"):
                        d_val = ""
                    if c_val and d_val and c_val != d_val:
                        # Component child ATTR was edited (e.g., BOM swap) -> align DEVICE block to match
                        dev_updates[key] = c_val
                    elif d_val and not c_val:
                        # Do not push catalog-only keys onto existing components unless already present
                        if key in ("Value", "Supplier Part", "Manufacturer Part", "Supplier Footprint"):
                            comp_updates[key] = d_val
                    elif c_val and not d_val:
                        dev_updates[key] = c_val
                cfp_e = comp.child_attrs.get("Footprint")
                c_fp = str(cfp_e[1]).strip() if (cfp_e and cfp_e[1] is not None) else ""
                d_fp = str(dev_attrs.get("Footprint") or "").strip()
                if c_fp and d_fp and c_fp != d_fp:
                    dev_updates["Footprint"] = c_fp

            # NEVER wipe a valid LCSC `Cxxxxxx` Supplier Part or Supplier when live lookup returned None;
            # only strip non-LCSC/placeholder supplier tokens on unverified local DEVICE blocks.
            if strip_unverified_local_supplier and lmeta is None and not orig_source and not _LCSC_ID_RE.match(eff_sp):
                if c_sp or d_sp or str(dev_attrs.get("Supplier") or "").strip():
                    if "Supplier Part" in comp.child_attrs:
                        comp_updates["Supplier Part"] = ""
                    if "Supplier" in comp.child_attrs:
                        comp_updates["Supplier"] = ""
                    dev_updates["Supplier Part"] = ""
                    dev_updates["Supplier"] = ""

            if comp_updates:
                sch_patcher.update_component_attrs(comp.id, comp_updates, clear_empty=strip_unverified_local_supplier)
                synced_attr_comps.append(comp.designator or comp.id)
            if dev_updates or dev_meta_extra:
                if dev_updates:
                    dev_attrs.update(dev_updates)
                    synced_device_uuids.setdefault(comp.device_uuid, {}).update(dev_updates)
                if dev_meta_extra:
                    dmeta.update(dev_meta_extra)
                dm_rec = synced_device_meta.setdefault(comp.device_uuid, {})
                if dev_updates:
                    dm_rec.setdefault("attributes", {}).update(dev_updates)
                for mk, mv in dev_meta_extra.items():
                    dm_rec[mk] = mv
                if comp.designator and (comp.designator not in synced_attr_comps):
                    synced_attr_comps.append(comp.designator)

    sch_layout_res: dict[str, Any] = {}
    if clean_orphan_wires:
        removed_orphan_graphic_lines = clean_orphan_wire_graphic_lines_in_patcher(sch_doc, sch_patcher)
    if clean_orphan_wires or clean_onenetname:
        from .sch_label_layout import optimize_schematic_labels

        sch_layout_res = optimize_schematic_labels(sch_doc, sch_patcher)

    return {
        "removed_orphan_wires": removed_orphan_wires,
        "removed_orphan_graphic_lines": removed_orphan_graphic_lines,
        "removed_onenet_wires": removed_onenet_wires,
        "removed_onenet_flags": removed_onenet_flags,
        "synced_attr_components": synced_attr_comps,
        "synced_device_uuids": synced_device_uuids,
        "synced_device_meta": synced_device_meta,
        "remaining_single_pin_nets": remaining_single_pin_nets,
        "sch_label_layout": sch_layout_res,
    }


def clean_orphan_wire_graphic_lines_in_patcher(
    sch_doc: SchematicDocument,
    sch_patcher: SafeEschPatcher,
    *,
    target_line_ids: set[str] | None = None,
) -> list[str]:
    """Tombstone non-electrical SCH LINEs whose `lineGroup` lacks a live WIRE/BUS/shape record."""
    removed_ids: list[str] = []
    for p_uuid, pinfo in sch_doc.pages.items():
        live_wire_ids = {
            rec.rec_id
            for rec in pinfo.compacted_records.values()
            if rec.rec_type == "WIRE" and rec.data is not None
        }
        live_non_line_ids = {
            rec.rec_id
            for rec in pinfo.compacted_records.values()
            if rec.rec_type not in ("LINE", "ATTR") and rec.data is not None
        }
        for rec_key, rec in list(pinfo.compacted_records.items()):
            if rec.rec_type != "LINE" or rec.data is None:
                continue
            lg = str(rec.data.get("lineGroup") or "").strip()
            if not lg or lg in live_wire_ids or lg in live_non_line_ids:
                continue
            if target_line_ids and (rec.rec_id not in target_line_ids and lg not in target_line_ids):
                continue
            sch_patcher.delete_wire_segment(rec.rec_id, page_uuid=p_uuid)
            pinfo.compacted_records.pop(rec_key, None)
            removed_ids.append(rec.rec_id)
    return removed_ids


def clean_orphan_wire_graphic_lines(
    sch_file: str | Path,
    *,
    target_line_ids: set[str] | None = None,
) -> dict[str, Any]:
    """Remove orphan non-electrical schematic LINE primitives from `.esch2` and sanitize."""
    sch_p = Path(sch_file)
    raw_lines = sch_p.read_text(encoding="utf-8").splitlines()
    sch_doc = parse_esch2(sch_p)
    patcher = SafeEschPatcher(sch_doc)
    removed = clean_orphan_wire_graphic_lines_in_patcher(sch_doc, patcher, target_line_ids=target_line_ids)
    changed = bool(removed)
    if changed:
        patched = patcher.apply_to_lines(raw_lines)
        sch_p.write_text("\n".join(patched) + "\n", encoding="utf-8", newline="\n")
        from .self_heal import sanitize_v3_schema_files

        sanitize_v3_schema_files(sch_p, None)
    return {"changed": changed, "removed_orphan_graphic_lines": removed, "removed_count": len(removed)}


def _split_conflicting_shared_devices(raw_lines: list[str], sch_doc: SchematicDocument) -> tuple[list[str], bool]:
    """Clone shared `DEVICE` blocks if multiple components with different Supplier Part/Value share one UUID."""
    by_dev: dict[str, list[Any]] = defaultdict(list)
    for comp in sch_doc.components.values():
        if comp.is_drawing_frame or comp.is_net_flag or not comp.device_uuid:
            continue
        by_dev[comp.device_uuid].append(comp)

    def _sig(comp: Any) -> tuple[str, str, str]:
        sp_e = comp.child_attrs.get("Supplier Part")
        val_e = comp.child_attrs.get("Value")
        fp_e = comp.child_attrs.get("Footprint")
        sp = str(sp_e[1]).strip().upper() if (sp_e and sp_e[1] is not None) else ""
        val = str(val_e[1]).strip().upper() if (val_e and val_e[1] is not None) else ""
        fp = str(fp_e[1]).strip() if (fp_e and fp_e[1] is not None) else ""
        return (sp, val, fp)

    rebind_comp_dev: dict[str, str] = {}
    clone_dev_specs: dict[str, list[tuple[str, str]]] = {}
    for dev_u, comps in by_dev.items():
        if len(comps) <= 1:
            continue
        sigs = {_sig(c) for c in comps}
        if len(sigs) <= 1:
            continue
        # Keep the first signature on the original device; clone for remaining signatures
        first_sig = _sig(comps[0])
        sig_to_new_dev: dict[tuple[str, str, str], str] = {first_sig: dev_u}
        for c in comps:
            s = _sig(c)
            if s not in sig_to_new_dev:
                new_du = uuid.uuid4().hex[:16]
                sig_to_new_dev[s] = new_du
                clone_dev_specs.setdefault(dev_u, []).append((new_du, s[0]))
            if sig_to_new_dev[s] != dev_u:
                rebind_comp_dev[c.id] = sig_to_new_dev[s]

    if not rebind_comp_dev:
        return raw_lines, False

    out: list[str] = []
    cur_dev_uuid = ""
    dev_buf: list[str] = []

    def _flush_dev_buf() -> None:
        nonlocal cur_dev_uuid, dev_buf
        if not dev_buf:
            return
        out.extend(dev_buf)
        for new_du, clone_sp in clone_dev_specs.get(cur_dev_uuid, ()):
            for dln in dev_buf:
                dp = parse_epcb2_line(dln)
                if dp is not None:
                    d_out, d_in = dp
                    d_rt = str(d_out.get("type") or "")
                    tail = "|" if dln.rstrip().endswith("|") else ""
                    if d_rt == "DOCHEAD" and isinstance(d_in, dict):
                        d_in2 = dict(d_in)
                        d_in2["uuid"] = new_du
                        out.append(f"{json.dumps(d_out, separators=(',', ':'), ensure_ascii=False)}||{json.dumps(d_in2, separators=(',', ':'), ensure_ascii=False)}{tail}")
                        continue
                    if d_rt == "META" and isinstance(d_in, dict) and not clone_sp:
                        d_in2 = dict(d_in)
                        d_in2["source"] = ""
                        da2 = dict(d_in2.get("attributes") or {})
                        for bk in ("Supplier Part", "Manufacturer Part", "LCSC Part Name", "Manufacturer", "JLCPCB Part Class"):
                            if bk in da2:
                                da2[bk] = ""
                        d_in2["attributes"] = da2
                        out.append(f"{json.dumps(d_out, separators=(',', ':'), ensure_ascii=False)}||{json.dumps(d_in2, separators=(',', ':'), ensure_ascii=False)}{tail}")
                        continue
                out.append(dln)
        cur_dev_uuid = ""
        dev_buf = []

    for ln in raw_lines:
        p = parse_epcb2_line(ln)
        if p is not None:
            outer, inner = p
            rt = str(outer.get("type") or "")
            if rt == "DOCHEAD" and isinstance(inner, dict):
                _flush_dev_buf()
                if inner.get("docType") == "DEVICE":
                    cur_dev_uuid = str(inner.get("uuid") or "")
                    dev_buf = [ln]
                    continue
            elif cur_dev_uuid:
                dev_buf.append(ln)
                continue
            elif rt == "ATTR" and isinstance(inner, dict) and inner.get("key") == "Device":
                pid = str(inner.get("parentId") or "")
                if pid in rebind_comp_dev:
                    inner2 = dict(inner)
                    inner2["value"] = rebind_comp_dev[pid]
                    tail = "|" if ln.rstrip().endswith("|") else ""
                    ln = f"{json.dumps(outer, separators=(',', ':'), ensure_ascii=False)}||{json.dumps(inner2, separators=(',', ':'), ensure_ascii=False)}{tail}"
        out.append(ln)
    _flush_dev_buf()
    return out, True


def _apply_device_meta_updates_to_lines(
    raw_lines: list[str],
    dev_updates: dict[str, dict[str, Any]],
) -> list[str]:
    """Update embedded `DEVICE` `META` (`attributes`, `source`, `title`) lines in `.esch2`."""
    if not dev_updates:
        return raw_lines
    out: list[str] = []
    cur_dev_uuid = ""
    for line in raw_lines:
        parsed = parse_epcb2_line(line)
        if parsed is not None:
            outer, inner = parsed
            rtype = str(outer.get("type") or "")
            if rtype == "DOCHEAD" and isinstance(inner, dict):
                cur_dev_uuid = str(inner.get("uuid") or "") if inner.get("docType") == "DEVICE" else ""
            elif rtype == "META" and cur_dev_uuid in dev_updates and isinstance(inner, dict):
                spec = dev_updates[cur_dev_uuid]
                attr_patch = spec["attributes"] if ("attributes" in spec or "source" in spec or "title" in spec) else spec
                attrs = dict(inner.get("attributes") or {})
                if isinstance(attr_patch, dict):
                    attrs.update(attr_patch)
                inner_new = dict(inner)
                inner_new["attributes"] = attrs
                if "source" in spec:
                    inner_new["source"] = str(spec["source"])
                if "title" in spec and spec["title"]:
                    inner_new["title"] = str(spec["title"])
                tail = "|" if line.rstrip().endswith("|") else ""
                outer_s = json.dumps(outer, separators=(",", ":"), ensure_ascii=False)
                inner_s = json.dumps(inner_new, separators=(",", ":"), ensure_ascii=False)
                out.append(f"{outer_s}||{inner_s}{tail}")
                continue
        out.append(line)
    return out


def clean_schematic_erc_issues(
    sch_file: str | Path,
    *,
    clean_onenetname: bool = True,
    clean_attrmatchcode: bool = True,
    clean_orphan_wires: bool = True,
    pcb_doc: Any = None,
    lcsc_meta_by_id: dict[str, dict[str, Any]] | None = None,
    strip_unverified_local_supplier: bool = False,
) -> dict[str, Any]:
    """Parse an `.esch2` file, clean ERC triggers (`ONENETNAME`, `ATTRMATCHCODE`, orphan wires), and write back."""
    sch_p = Path(sch_file)
    raw_lines = sch_p.read_text(encoding="utf-8").splitlines()
    sch_doc = parse_esch2(sch_p)
    cloned_changed = False
    if clean_attrmatchcode:
        raw_lines, cloned_changed = _split_conflicting_shared_devices(raw_lines, sch_doc)
        if cloned_changed:
            sch_p.write_text("\n".join(raw_lines) + "\n", encoding="utf-8", newline="\n")
            sch_doc = parse_esch2(sch_p)

    patcher = SafeEschPatcher(sch_doc)
    res = clean_schematic_erc_in_patcher(
        sch_doc,
        patcher,
        clean_onenetname=clean_onenetname,
        clean_attrmatchcode=clean_attrmatchcode,
        clean_orphan_wires=clean_orphan_wires,
        pcb_doc=pcb_doc,
        lcsc_meta_by_id=lcsc_meta_by_id,
        strip_unverified_local_supplier=strip_unverified_local_supplier,
    )
    dev_meta_updates = res.get("synced_device_meta") or res.get("synced_device_uuids") or {}
    changed = bool(cloned_changed or patcher.pending_count > 0 or dev_meta_updates)
    if changed:
        patched = patcher.apply_to_lines(raw_lines)
        if dev_meta_updates:
            patched = _apply_device_meta_updates_to_lines(patched, dev_meta_updates)
        sch_p.write_text("\n".join(patched) + "\n", encoding="utf-8", newline="\n")
        from .self_heal import sanitize_v3_schema_files

        sanitize_v3_schema_files(sch_p, None)
    res["changed"] = changed
    res["sch_file"] = str(sch_p)
    return res


def collect_schematic_lcsc_ids(sch_files: list[Path]) -> list[str]:
    """Collect unique LCSC C-numbers across `.esch2` component/device attributes."""
    ids: list[str] = []
    seen: set[str] = set()
    for sf in sch_files:
        if not sf.is_file():
            continue
        sdoc = parse_esch2(sf)
        for comp in sdoc.components.values():
            if comp.is_drawing_frame or comp.is_net_flag:
                continue
            sp_e = comp.child_attrs.get("Supplier Part")
            dmeta = sdoc.device_meta.get(comp.device_uuid) or {}
            dattrs = dmeta.get("attributes") if isinstance(dmeta, dict) else {}
            for raw in (
                sp_e[1] if sp_e else None,
                dattrs.get("Supplier Part") if isinstance(dattrs, dict) else None,
            ):
                u = str(raw or "").strip().upper()
                if _LCSC_ID_RE.match(u) and u not in seen:
                    seen.add(u)
                    ids.append(u)
    return ids


def repair_schematic_erc_with_cli(
    cli: Any,
    eprj3_file: str | Path,
    sch_files: list[Path],
    pcb_file: str | Path | None,
    erc_res: Any,
) -> Any:
    """Repair remaining ERC issues (`ONENETNAME`, `ATTRMATCHCODE`) using live LCSC lookup + PCB net awareness."""
    if not getattr(erc_res, "ran", False) or (int(getattr(erc_res, "error_count", 0)) == 0 and int(getattr(erc_res, "warning_count", 0)) == 0):
        return erc_res
    by_rule = getattr(erc_res, "by_rule", {}) or {}
    has_attr = "ATTRMATCHCODE" in by_rule
    lcsc_meta: dict[str, dict[str, Any]] = {}
    if has_attr and hasattr(cli, "fetch_lcsc_catalog_metadata"):
        lcsc_ids = collect_schematic_lcsc_ids(sch_files)
        if lcsc_ids:
            try:
                lcsc_meta = cli.fetch_lcsc_catalog_metadata(lcsc_ids, fallback_project=eprj3_file)
            except (OSError, RuntimeError, ValueError, TypeError) as exc:
                _LOG.debug("Live LCSC metadata lookup unavailable during ERC repair: %s", exc)
                lcsc_meta = {}
    pcb_doc = parse_epcb2(pcb_file) if (pcb_file is not None and Path(pcb_file).is_file()) else None
    any_changed = False
    for sf in sch_files:
        if not sf.is_file():
            continue
        r = clean_schematic_erc_issues(
            sf,
            pcb_doc=pcb_doc,
            lcsc_meta_by_id=lcsc_meta or None,
            strip_unverified_local_supplier=has_attr,
        )
        if r.get("changed"):
            any_changed = True
    if any_changed:
        if pcb_file is not None and Path(pcb_file).is_file():
            sync_pcb_bom_device_meta(pcb_file, sch_files)
        return cli.run_native_erc(eprj3_file, headless=True)
    return erc_res


def sync_pcb_bom_device_meta(pcb_file: str | Path, sch_files: list[Path] | None = None) -> bool:
    """Sync `.epcb2` embedded `DEVICE` `META` blocks (and `COMPONENT` attrs) from updated components / `.esch2`."""
    pcb_p = Path(pcb_file)
    if not pcb_p.is_file():
        return False
    sch_dev_by_sp: dict[str, dict[str, Any]] = {}
    sch_comp_by_uid: dict[str, dict[str, str]] = {}
    sch_comp_by_des: dict[str, dict[str, str]] = {}
    sch_comp_dev_by_uid: dict[str, str] = {}
    sch_comp_dev_by_des: dict[str, str] = {}
    for sf in (sch_files or ()):
        if not Path(sf).is_file():
            continue
        sdoc = parse_esch2(sf)
        for dm in sdoc.device_meta.values():
            if isinstance(dm, dict) and isinstance(dm.get("attributes"), dict):
                sp = str(dm["attributes"].get("Supplier Part") or "").strip().upper()
                if sp and dm.get("source"):
                    sch_dev_by_sp[sp] = dm
        for comp in sdoc.components.values():
            if comp.is_drawing_frame or comp.is_net_flag:
                continue
            vals = {k: str(v) for k, (_, v, _) in comp.child_attrs.items() if k in _SYNC_ATTR_KEYS and v is not None and str(v).strip()}
            dev_e = comp.child_attrs.get("Device")
            sch_du = str(dev_e[1]).strip() if (dev_e and dev_e[1] is not None) else ""
            if comp.unique_id:
                if vals:
                    sch_comp_by_uid[comp.unique_id] = vals
                if sch_du:
                    sch_comp_dev_by_uid[comp.unique_id] = sch_du
            if comp.designator:
                des_u = comp.designator.strip().upper()
                if vals:
                    sch_comp_by_des[des_u] = vals
                if sch_du:
                    sch_comp_dev_by_des[des_u] = sch_du

    raw_lines = pcb_p.read_text(encoding="utf-8").splitlines()
    # Read raw PCB COMPONENT.attrs & ATTR children directly (without companion .esch2 device_meta inheritance!)
    raw_pcb_attrs: dict[str, dict[str, str]] = {}
    cur_dt_raw = ""
    cur_fp_uuid = ""
    pcb_fp_blocks: dict[str, list[str]] = {}
    pcb_dev_uuids: set[str] = set()
    for ln_r in raw_lines:
        p_r = parse_epcb2_line(ln_r)
        if p_r is None:
            continue
        o_r, i_r = p_r
        t_r = str(o_r.get("type") or "")
        if t_r == "DOCHEAD" and isinstance(i_r, dict):
            cur_dt_raw = str(i_r.get("docType") or "")
            cur_fp_uuid = str(i_r.get("uuid") or "") if cur_dt_raw == "FOOTPRINT" else ""
            if cur_dt_raw == "DEVICE" and i_r.get("uuid"):
                pcb_dev_uuids.add(str(i_r["uuid"]))
            elif cur_fp_uuid:
                pcb_fp_blocks[cur_fp_uuid] = [ln_r]
        elif cur_fp_uuid:
            pcb_fp_blocks[cur_fp_uuid].append(ln_r)
        elif t_r == "COMPONENT" and cur_dt_raw == "PCB" and isinstance(i_r, dict):
            cid_r = str(o_r.get("id") or "")
            if cid_r and isinstance(i_r.get("attrs"), dict):
                raw_pcb_attrs[cid_r] = {str(k): str(v) for k, v in i_r["attrs"].items() if v is not None and not isinstance(v, (dict, list))}
        elif t_r == "ATTR" and cur_dt_raw == "PCB" and isinstance(i_r, dict):
            pid_r = str(i_r.get("parentId") or "")
            ak_r = str(i_r.get("key") or "")
            if pid_r and (ak_r in _SYNC_ATTR_KEYS or ak_r == "Footprint") and i_r.get("value") is not None:
                raw_pcb_attrs.setdefault(pid_r, {})[ak_r] = str(i_r["value"])

    doc = parse_epcb2(pcb_p)
    dev_updates: dict[str, dict[str, Any]] = {}
    rebind_comp_dev: dict[str, str] = {}

    def _comp_ref_vals(c: Any) -> dict[str, str]:
        raw_a = raw_pcb_attrs.get(c.id, {})
        uid_k = str(raw_a.get("Unique ID") or c.attrs.get("Unique ID") or "").strip()
        des_k = (c.designator or "").strip().upper()
        if uid_k in sch_comp_by_uid:
            return sch_comp_by_uid[uid_k]
        if des_k in sch_comp_by_des:
            return sch_comp_by_des[des_k]
        return raw_a

    def _eff_bom_val(c: Any, key: str) -> str:
        ref_v = _comp_ref_vals(c)
        if ref_v:
            return str(ref_v.get(key) or raw_pcb_attrs.get(c.id, {}).get(key) or "").strip()
        return str(raw_pcb_attrs.get(c.id, {}).get(key) or "").strip()

    def _csig(c: Any) -> tuple[str, str]:
        sp_e = _eff_bom_val(c, "Supplier Part").upper()
        val_e = (_eff_bom_val(c, "Value") or str(c.attrs.get("Value") or "")).strip().upper()
        return (sp_e, val_e)

    clone_dev: dict[str, list[tuple[str, str]]] = {}
    # First align PCB component Device UUIDs to schematic's post-split Device UUIDs (prevents SCH/PCB Device drift)
    for c in doc.components.values():
        du = str(raw_pcb_attrs.get(c.id, {}).get("Device") or c.attrs.get("Device") or "").strip()
        uid_k = str(raw_pcb_attrs.get(c.id, {}).get("Unique ID") or c.attrs.get("Unique ID") or "").strip()
        des_k = (c.designator or "").strip().upper()
        sch_du = sch_comp_dev_by_uid.get(uid_k) or sch_comp_dev_by_des.get(des_k) or ""
        if du and sch_du and sch_du != du:
            rebind_comp_dev[c.id] = sch_du
            if sch_du not in pcb_dev_uuids:
                clone_dev.setdefault(du, []).append((sch_du, _csig(c)[0]))
                pcb_dev_uuids.add(sch_du)

    by_eff_dev: dict[str, list[Any]] = defaultdict(list)
    for c in doc.components.values():
        eff_d = rebind_comp_dev.get(c.id) or str(raw_pcb_attrs.get(c.id, {}).get("Device") or c.attrs.get("Device") or "").strip()
        if eff_d:
            by_eff_dev[eff_d].append(c)

    for du, comps in by_eff_dev.items():
        if len(comps) > 1 and len({_csig(c) for c in comps}) > 1:
            first_s = next((_csig(c) for c in comps if not _csig(c)[0]), _csig(comps[0]))
            smap = {first_s: du}
            for c in comps:
                s = _csig(c)
                if s not in smap:
                    ndu = uuid.uuid4().hex[:16]
                    smap[s] = ndu
                    clone_dev.setdefault(du, []).append((ndu, s[0]))
                if smap[s] != du:
                    rebind_comp_dev[c.id] = smap[s]

    for c in doc.components.values():
        eff_du = rebind_comp_dev.get(c.id) or str(c.attrs.get("Device") or "").strip()
        if not eff_du:
            continue
        sp = _eff_bom_val(c, "Supplier Part").upper()
        ref_vals = _comp_ref_vals(c)
        attr_patch: dict[str, str] = {}
        for k in _SYNC_ATTR_KEYS:
            v = str(ref_vals.get(k) or raw_pcb_attrs.get(c.id, {}).get(k) or "").strip()
            if v and not v.startswith("={"):
                attr_patch[k] = v
        if not sp:
            for bk in ("Supplier Part", "Manufacturer Part", "LCSC Part Name", "Manufacturer", "JLCPCB Part Class"):
                attr_patch[bk] = ""
        dm_src = sch_dev_by_sp.get(sp) if sp else None
        rec = dev_updates.setdefault(eff_du, {})
        if dm_src:
            rec["attributes"] = {**dict(dm_src.get("attributes") or {}), **attr_patch}
            if dm_src.get("source"):
                rec["source"] = str(dm_src["source"])
            if dm_src.get("title"):
                rec["title"] = str(dm_src["title"])
        else:
            if not sp:
                rec["source"] = ""
            if attr_patch:
                rec.setdefault("attributes", {}).update(attr_patch)

    if not rebind_comp_dev and not dev_updates:
        return False

    out_lines: list[str] = []
    cur_du = ""
    dev_buf: list[str] = []

    def _flush() -> None:
        nonlocal cur_du, dev_buf
        if not dev_buf:
            return
        out_lines.extend(dev_buf)
        for ndu, cl_sp in clone_dev.get(cur_du, ()):
            for dln in dev_buf:
                dp = parse_epcb2_line(dln)
                if dp and str(dp[0].get("type") or "") == "DOCHEAD" and isinstance(dp[1], dict):
                    d2 = dict(dp[1])
                    d2["uuid"] = ndu
                    tail = "|" if dln.rstrip().endswith("|") else ""
                    out_lines.append(f"{json.dumps(dp[0], separators=(',', ':'), ensure_ascii=False)}||{json.dumps(d2, separators=(',', ':'), ensure_ascii=False)}{tail}")
                elif dp and str(dp[0].get("type") or "") == "META" and isinstance(dp[1], dict) and not cl_sp:
                    d2 = dict(dp[1])
                    d2["source"] = ""
                    da2 = dict(d2.get("attributes") or {})
                    for bk in ("Supplier Part", "Manufacturer Part", "LCSC Part Name", "Manufacturer", "JLCPCB Part Class"):
                        if bk in da2:
                            da2[bk] = ""
                    d2["attributes"] = da2
                    tail = "|" if dln.rstrip().endswith("|") else ""
                    out_lines.append(f"{json.dumps(dp[0], separators=(',', ':'), ensure_ascii=False)}||{json.dumps(d2, separators=(',', ':'), ensure_ascii=False)}{tail}")
                else:
                    out_lines.append(dln)
        cur_du = ""
        dev_buf = []

    for ln in raw_lines:
        p = parse_epcb2_line(ln)
        if p is not None:
            outer, inner = p
            rt = str(outer.get("type") or "")
            if rt == "DOCHEAD" and isinstance(inner, dict):
                _flush()
                if inner.get("docType") == "DEVICE":
                    cur_du = str(inner.get("uuid") or "")
                    dev_buf = [ln]
                    continue
            elif cur_du:
                dev_buf.append(ln)
                continue
            elif rt == "COMPONENT" and isinstance(inner, dict) and str(outer.get("id") or "") in rebind_comp_dev:
                ndu = rebind_comp_dev[str(outer.get("id") or "")]
                in2 = dict(inner)
                attrs2 = dict(in2.get("attrs") or {})
                attrs2["Device"] = ndu
                in2["attrs"] = attrs2
                tail = "|" if ln.rstrip().endswith("|") else ""
                ln = f"{json.dumps(outer, separators=(',', ':'), ensure_ascii=False)}||{json.dumps(in2, separators=(',', ':'), ensure_ascii=False)}{tail}"
            elif rt == "ATTR" and isinstance(inner, dict) and inner.get("key") == "Device" and str(inner.get("parentId") or "") in rebind_comp_dev:
                in2 = dict(inner)
                in2["value"] = rebind_comp_dev[str(inner.get("parentId") or "")]
                tail = "|" if ln.rstrip().endswith("|") else ""
                ln = f"{json.dumps(outer, separators=(',', ':'), ensure_ascii=False)}||{json.dumps(in2, separators=(',', ':'), ensure_ascii=False)}{tail}"
        out_lines.append(ln)
    _flush()

    patched = _apply_device_meta_updates_to_lines(out_lines, dev_updates)
    changed = patched != raw_lines
    if changed:
        from .self_heal import _join_v3_records_clean

        pcb_p.write_bytes(_join_v3_records_clean(patched))

    # Sync PCB-upgraded Footprint UUID + Supplier Footprint + FOOTPRINT DOCHEAD block back onto companion .esch2
    pcb_fp_by_uid: dict[str, tuple[str, str]] = {}
    pcb_fp_by_des: dict[str, tuple[str, str]] = {}
    for c in doc.components.values():
        ra = raw_pcb_attrs.get(c.id, {})
        pfp = str(ra.get("Footprint") or "").strip()
        psfp = str(ra.get("Supplier Footprint") or "").strip()
        if not pfp:
            continue
        puid = str(ra.get("Unique ID") or c.attrs.get("Unique ID") or "").strip()
        pdes = (c.designator or "").strip().upper()
        if puid:
            pcb_fp_by_uid[puid] = (pfp, psfp)
        if pdes:
            pcb_fp_by_des[pdes] = (pfp, psfp)

    for sf in sch_files:
        if not sf.is_file():
            continue
        s_raw = sf.read_text(encoding="utf-8").splitlines()
        s_doc = parse_esch2(sf)
        s_patch = SafeEschPatcher(s_doc)
        s_dev_upd: dict[str, dict[str, Any]] = {}
        need_fps: list[str] = []
        sch_fp_uuids: set[str] = set()
        for sln in s_raw:
            sp_ln = parse_epcb2_line(sln)
            if sp_ln and str(sp_ln[0].get("type") or "") == "DOCHEAD" and isinstance(sp_ln[1], dict) and sp_ln[1].get("docType") == "FOOTPRINT" and sp_ln[1].get("uuid"):
                sch_fp_uuids.add(str(sp_ln[1]["uuid"]))
        for comp in s_doc.components.values():
            if comp.is_drawing_frame or comp.is_net_flag:
                continue
            pair = pcb_fp_by_uid.get(comp.unique_id) or pcb_fp_by_des.get((comp.designator or "").strip().upper())
            if not pair:
                continue
            pfp, psfp = pair
            cfp_e = comp.child_attrs.get("Footprint")
            csfp_e = comp.child_attrs.get("Supplier Footprint")
            sfp = str(cfp_e[1]).strip() if (cfp_e and cfp_e[1] is not None) else ""
            ssfp = str(csfp_e[1]).strip() if (csfp_e and csfp_e[1] is not None) else ""
            if pfp and (pfp != sfp or (psfp and psfp != ssfp)) and (not sfp or (psfp and psfp != ssfp)):
                upd_a: dict[str, str] = {"Footprint": pfp}
                if psfp:
                    upd_a["Supplier Footprint"] = psfp
                s_patch.update_component_attrs(comp.id, upd_a)
                if comp.device_uuid:
                    s_dev_upd.setdefault(comp.device_uuid, {}).setdefault("attributes", {}).update(upd_a)
                if pfp not in sch_fp_uuids and pfp in pcb_fp_blocks and pfp not in need_fps:
                    need_fps.append(pfp)
        if s_patch.pending_count > 0 or s_dev_upd or need_fps:
            s_out = s_patch.apply_to_lines(s_raw)
            if s_dev_upd:
                s_out = _apply_device_meta_updates_to_lines(s_out, s_dev_upd)
            for fpu in need_fps:
                s_out.extend(pcb_fp_blocks[fpu])
            from .self_heal import _join_v3_records_clean

            sf.write_bytes(_join_v3_records_clean(s_out))
            changed = True

    return changed
