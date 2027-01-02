"""Global Unified Post-Edit 86-Rule + Native DRC Self-Healing Quality Gate.

Single source of truth middleware invoked at the delivery gate of EVERY PCB-mutating engine
(`add_subcircuit` / `interface_expansion`, `power_topology`, `layer_upgrade`, `layout_router`,
and `cross_pkg_upgrade`):

1. Sanitizes EasyEDA Pro v4.1 serializer quirks (`PRIMITIVE.display`, `NO_CONNECT`, LF newlines);
2. Runs official `lceda-pro` `format validate` + headless repour + native `DRC` (and optional `ERC`)
   or offline Shapely exact clearance audit when offline;
3. Runs all 86 deterministic `preflight_check` rules + auto-discovered differential-pair physics audit;
4. Automatically self-heals every deterministically fixable defect (up to `max_rounds=2`, zero infinite loops):
   - `SILKSCREEN_OUT_OF_BOARD` / `SILKSCREEN_OVERLAP_PAD` -> `auto_place_clean_silkscreen`
   - `POUR_COVERAGE_ANOMALY` -> expand declared pour contour to board inset minus `PROHIBIT`
   - `BOARD_EDGE_RADIATION_NO_FENCE` -> collision-safe perimeter `SUTURE` GND fence vias
   - `POWER_TRUNK_NECKDOWN` / `POWER_TRUNK_TOO_NARROW` -> IPC-2152 collision-safe widening
   - `MISSING_RETURN_VIA` -> `<= 54 mil` companion GND return via
   - `DIFF_PAIR_LENGTH_SKEW` -> collision-safe 45° serpentine length tuning
   - `DRC_CLEARANCE > 0` (native or offline) -> transactional rip-up & reroute at `7.5 mil` (auto-restores original copper on failure)
5. Re-repours & re-verifies cleanly, logging transparent before/after `self_heal_rounds`, `audit_warnings`, and honest `remaining_findings`.
"""

from __future__ import annotations

import json
import logging
import math
import shutil
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import LinePrimitive, PcbDocument, SafeEpcb2Patcher, ViaPrimitive, pad_belongs_to_comp_id, parse_epcb2
from .constraints import extract_board_constraints
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    _rip_up_committed_net,
    auto_place_clean_silkscreen,
    tune_diff_pair_length_serpentine,
)
from .mutation_guard import (
    diff_diagnostic_signatures,
    extract_drc_signatures,
    extract_preflight_signatures,
    snapshot_pad_nets,
    verify_pad_net_blast_radius,
)
from .preflight import run_preflight_audit


_AUTO_HEALABLE_PREFLIGHT_CODES: frozenset[str] = frozenset(
    {
        "SILKSCREEN_OUT_OF_BOARD",
        "SILKSCREEN_OVERLAP_PAD",
        "INTERFACE_POLARITY_SILKSCREEN_MISSING",
        "POUR_COVERAGE_ANOMALY",
        "DUPLICATE_OVERLAPPING_POUR",
        "BOARD_EDGE_RADIATION_NO_FENCE",
        "BOARD_EDGE_RADIATION",
        "POWER_TRUNK_NECKDOWN",
        "POWER_TRUNK_TOO_NARROW",
        "DIFF_PAIR_LENGTH_SKEW",
        "UNPLUGGED_VIA_IN_SMD_PAD",
        "SPARSE_GND_STITCHING_VIAS",
        "GND_PLANES_NO_STITCHING_VIAS",
        "SOLDER_MASK_OPENING_BRIDGE_RISK",
        "FLOATING_UNASSIGNED_VIA",
        "PORT_LABEL_SILKSCREEN_MISPLACED",
    }
)


def transactional_ripup_and_reroute_net(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    router: PhysicsAwareAStarRouter,
    net_name: str,
    *,
    trace_width_mil: float = 7.5,
    high_speed: bool = False,
) -> dict[str, Any]:
    """Transactionally rip up `net_name`'s lines & vias and reroute; restores exact original copper if reroute fails."""
    saved_lines = [
        {
            "layer_id": int(ln.layer_id),
            "start_x": float(ln.start_x),
            "start_y": float(ln.start_y),
            "end_x": float(ln.end_x),
            "end_y": float(ln.end_y),
            "width": float(ln.width),
        }
        for ln in doc.lines.values()
        if ln.net_name == net_name
    ]
    saved_vias = [
        {
            "x": float(vv.center_x),
            "y": float(vv.center_y),
            "hole_diameter": float(vv.hole_diameter),
            "via_diameter": float(vv.via_diameter),
            "via_type": str(getattr(vv, "via_type", "NORMAL") or "NORMAL"),
        }
        for vv in doc.vias.values()
        if vv.net_name == net_name
    ]

    for lid, ln in list(doc.lines.items()):
        if ln.net_name == net_name:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid, vv in list(doc.vias.items()):
        if vv.net_name == net_name:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)
    router._spatial_rev = (-1, -1, -1, -1)

    rr = router.route_net_steiner(net_name, patcher, trace_width_mil=trace_width_mil, high_speed=high_speed)
    if rr.get("routed"):
        router._spatial_rev = (-1, -1, -1, -1)
        return {
            "routed": True,
            "rolled_back": False,
            "route": rr,
            "restored_lines": 0,
            "restored_vias": 0,
        }

    # Rollback: remove any partial segments/vias committed during failed Steiner attempt, then restore original copper!
    _rip_up_committed_net(doc, patcher, rr)
    for lid, ln in list(doc.lines.items()):
        if ln.net_name == net_name:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid, vv in list(doc.vias.items()):
        if vv.net_name == net_name:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)

    for sl in saved_lines:
        new_lid = patcher.add_line(
            net_name=net_name,
            layer_id=sl["layer_id"],
            start_x=sl["start_x"],
            start_y=sl["start_y"],
            end_x=sl["end_x"],
            end_y=sl["end_y"],
            width=sl["width"],
        )
        if new_lid not in doc.lines:
            doc.lines[new_lid] = LinePrimitive(
                id=new_lid,
                ticket=patcher._next_ticket,
                net_name=net_name,
                layer_id=sl["layer_id"],
                start_x=sl["start_x"],
                start_y=sl["start_y"],
                end_x=sl["end_x"],
                end_y=sl["end_y"],
                width=sl["width"],
            )
    for sv in saved_vias:
        new_vid = patcher.add_via(
            sv["x"],
            sv["y"],
            net_name=net_name,
            hole_diameter=sv["hole_diameter"],
            via_diameter=sv["via_diameter"],
            via_type=sv["via_type"],
        )
        if new_vid not in doc.vias:
            doc.vias[new_vid] = ViaPrimitive(
                id=new_vid,
                ticket=patcher._next_ticket,
                net_name=net_name,
                center_x=sv["x"],
                center_y=sv["y"],
                hole_diameter=sv["hole_diameter"],
                via_diameter=sv["via_diameter"],
                via_type=sv["via_type"],
            )
    router._spatial_rev = (-1, -1, -1, -1)
    return {
        "routed": False,
        "rolled_back": True,
        "route": rr,
        "restored_lines": len(saved_lines),
        "restored_vias": len(saved_vias),
    }


def _join_v3_records_clean(records: list[str]) -> bytes:
    """Serialize pipe-delimited V3 `.esch2`/`.epcb2` records preserving `|||` tombstones cleanly."""
    cleaned = [r.strip() for r in records if r.strip() and r.strip() != "|"]
    if not cleaned:
        return b""
    out: list[str] = []
    last_idx = len(cleaned) - 1
    for i, rec in enumerate(cleaned):
        # Normalize malformed empty-body tombstones (`||` -> `|||`, `||||+` -> `|||`; NEVER strip 3rd `|`)
        while rec.endswith("||||"):
            rec = rec[:-1]
        if rec.endswith("||") and not rec.endswith("|||"):
            rec = rec + "|"
        if i < last_idx:
            if not rec.endswith("|"):
                rec = rec + "|"
        else:
            if rec.endswith("|") and not rec.endswith("||"):
                rec = rec[:-1]
        out.append(rec)
    from ..eprj3.pcb_patcher import _avoid_trailing_tombstone_eof

    out = _avoid_trailing_tombstone_eof(out)
    return "\n".join(out).encode("utf-8")


_BOM_SINGLETON_KEYS = frozenset({
    "Designator", "Supplier Part", "Manufacturer Part", "LCSC Part Name",
    "LCSC Part", "Supplier", "Manufacturer", "JLCPCB Part Class",
    "Name", "Value", "Footprint", "Resistance", "Capacitance", "Inductance",
})


def _sync_bom_device_and_component_records(lines: list[str]) -> tuple[list[str], bool]:
    """Keep COMPONENT.attrs, child ATTR('LCSC Part Name'), and unshared DEVICE META.attributes consistent."""
    dev_users: dict[str, list[dict[str, str]]] = {}
    comp_updates: dict[str, dict[str, str]] = {}
    cur_dt = ""
    comp_raw_attrs: dict[str, dict[str, Any]] = {}
    comp_child: dict[str, dict[str, str]] = {}

    for raw in lines:
        if "||" not in raw:
            continue
        h_r, rest_r = raw.split("||", 1)
        if rest_r.strip() in ("", "|"):
            continue
        try:
            hd = json.loads(h_r)
            bd = json.loads(rest_r.removesuffix("|"))
        except (json.JSONDecodeError, ValueError, TypeError):
            continue
        if not isinstance(hd, dict) or not isinstance(bd, dict):
            continue
        tp = hd.get("type")
        if tp == "DOCHEAD":
            cur_dt = str(bd.get("docType") or "")
        elif tp == "COMPONENT" and cur_dt in ("PCB", "SCH_PAGE", "SCHEMATIC"):
            cid = str(hd.get("id") or "")
            if cid:
                comp_raw_attrs[cid] = dict(bd.get("attrs") or {}) if isinstance(bd.get("attrs"), dict) else {}
        elif tp == "ATTR" and cur_dt in ("PCB", "SCH_PAGE", "SCHEMATIC"):
            pid = str(bd.get("parentId") or "")
            ak = str(bd.get("key") or "")
            if pid and ak in _BOM_SINGLETON_KEYS and bd.get("value") is not None:
                comp_child.setdefault(pid, {})[ak] = str(bd.get("value") or "")

    dev_all_refs: dict[str, list[tuple[str, str]]] = {}
    for cid, c_attrs in comp_raw_attrs.items():
        merged = {k: str(v) for k, v in c_attrs.items() if v is not None and not isinstance(v, (dict, list))}
        merged.update(comp_child.get(cid, {}))
        sp = merged.get("Supplier Part", "").strip()
        mpn = merged.get("Manufacturer Part", "").strip()
        val = merged.get("Value", "").strip()
        dev_id = merged.get("Device", "").strip()
        if not dev_id and isinstance(c_attrs.get("DeviceName"), str) and c_attrs["DeviceName"].strip().startswith("{"):
            try:
                dev_id = str(json.loads(c_attrs["DeviceName"]).get("uuid") or "")
            except (json.JSONDecodeError, ValueError, TypeError):
                dev_id = ""
        if dev_id:
            norm_val = "".join(val.upper().replace("Ω", "").split())
            dev_all_refs.setdefault(dev_id, []).append((sp.upper(), norm_val))
        if sp and (mpn or val):
            expected_lpn = f"{val} {mpn}".strip() if (val and mpn and val.upper() not in mpn.upper()) else (mpn or val)
            cur_lpn = merged.get("LCSC Part Name", "").strip()
            if cur_lpn and expected_lpn and cur_lpn != expected_lpn:
                upd = {"LCSC Part Name": expected_lpn, "Supplier Part": sp}
                if mpn:
                    upd["Manufacturer Part"] = mpn
                if val:
                    upd["Value"] = val
                if merged.get("Manufacturer"):
                    upd["Manufacturer"] = merged["Manufacturer"]
                if merged.get("Supplier"):
                    upd["Supplier"] = merged["Supplier"]
                if merged.get("JLCPCB Part Class"):
                    upd["JLCPCB Part Class"] = merged["JLCPCB Part Class"]
                comp_updates[cid] = upd
            if dev_id and (mpn or cur_lpn):
                dev_users.setdefault(dev_id, []).append(
                    {"sp": sp, "mpn": mpn, "val": val, "lpn": expected_lpn, "mfr": merged.get("Manufacturer", ""), "sup": merged.get("Supplier", ""), "pclass": merged.get("JLCPCB Part Class", "")}
                )

    unshared_dev_upd: dict[str, dict[str, str]] = {}
    for did, infos in dev_users.items():
        all_refs = dev_all_refs.get(did, [])
        if len(all_refs) == 1 or (
            len(all_refs) >= 1
            and len({s for s, _ in all_refs}) == 1
            and len({v for _, v in all_refs}) == 1
        ):
            unshared_dev_upd[did] = infos[0]

    if not comp_updates and not unshared_dev_upd:
        return lines, False

    out: list[str] = []
    changed = False
    cur_dt2, cur_duid2 = "", ""
    for raw in lines:
        if "||" not in raw:
            out.append(raw)
            continue
        h_r, rest_r = raw.split("||", 1)
        if rest_r.strip() in ("", "|"):
            out.append(raw)
            continue
        tail = "|" if rest_r.endswith("|") else ""
        try:
            hd = json.loads(h_r)
            bd = json.loads(rest_r.removesuffix("|"))
        except (json.JSONDecodeError, ValueError, TypeError):
            out.append(raw)
            continue
        tp = hd.get("type")
        if tp == "DOCHEAD" and isinstance(bd, dict):
            cur_dt2, cur_duid2 = str(bd.get("docType") or ""), str(bd.get("uuid") or "")
        elif tp == "META" and cur_dt2 == "DEVICE" and cur_duid2 in unshared_dev_upd and isinstance(bd, dict):
            info = unshared_dev_upd[cur_duid2]
            da = dict(bd.get("attributes") or {}) if isinstance(bd.get("attributes"), dict) else {}
            mod_d = False
            if info["sp"] and da.get("Supplier Part") != info["sp"]:
                da["Supplier Part"] = info["sp"]
                mod_d = True
            if info["mpn"] and da.get("Manufacturer Part") != info["mpn"]:
                da["Manufacturer Part"] = info["mpn"]
                bd["title"] = info["mpn"]
                mod_d = True
            if info["val"] and da.get("Value") != info["val"]:
                da["Value"] = info["val"]
                mod_d = True
            if info["lpn"] and da.get("LCSC Part Name") != info["lpn"]:
                da["LCSC Part Name"] = info["lpn"]
                mod_d = True
            if info["mfr"] and da.get("Manufacturer") != info["mfr"]:
                da["Manufacturer"] = info["mfr"]
                mod_d = True
            if info["sup"] and da.get("Supplier") != info["sup"]:
                da["Supplier"] = info["sup"]
                mod_d = True
            if info["pclass"] and da.get("JLCPCB Part Class") != info["pclass"]:
                da["JLCPCB Part Class"] = info["pclass"]
                mod_d = True
            if mod_d:
                bd["attributes"] = da
                out.append(f"{h_r}||{json.dumps(bd, ensure_ascii=False, separators=(',', ':'))}{tail}")
                changed = True
                continue
        elif tp == "COMPONENT" and cur_dt2 in ("PCB", "SCH_PAGE", "SCHEMATIC") and isinstance(bd, dict):
            cid = str(hd.get("id") or "")
            if cid in comp_updates:
                ca = dict(bd.get("attrs") or {}) if isinstance(bd.get("attrs"), dict) else {}
                if cur_dt2 == "PCB" or "LCSC Part Name" in ca:
                    ca["LCSC Part Name"] = comp_updates[cid]["LCSC Part Name"]
                    bd["attrs"] = ca
                    out.append(f"{h_r}||{json.dumps(bd, ensure_ascii=False, separators=(',', ':'))}{tail}")
                    changed = True
                    continue
        elif tp == "ATTR" and cur_dt2 in ("PCB", "SCH_PAGE", "SCHEMATIC") and isinstance(bd, dict):
            pid = str(bd.get("parentId") or "")
            if pid in comp_updates and str(bd.get("key") or "") == "LCSC Part Name":
                bd["value"] = comp_updates[pid]["LCSC Part Name"]
                out.append(f"{h_r}||{json.dumps(bd, ensure_ascii=False, separators=(',', ':'))}{tail}")
                changed = True
                continue
        out.append(raw)
    return out, changed


def sanitize_v3_schema_files(sch_file: Path | None, pcb_file: Path | None) -> None:
    """Fix EasyEDA Pro v3.2/v4.1 serializer omissions so `lceda-pro format validate` reports 0 schema errors (LF)."""
    if sch_file is not None and sch_file.is_file():
        raw_bytes = sch_file.read_bytes()
        lines_s = raw_bytes.decode("utf-8").splitlines()
        blob_ids: set[str] = set()
        seen_by_doc: dict[int, set[str]] = {}
        live_by_doc: dict[int, set[str]] = {}
        live_wire_bus_by_doc: dict[int, set[str]] = {}
        doc_type_by_idx: dict[int, str] = {}
        attr_win_by_doc: dict[tuple[int, str, str], tuple[int, int, str]] = {}
        singleton_attr_keys = _BOM_SINGLETON_KEYS
        scan_doc_idx = -1
        for idx_s, raw in enumerate(lines_s):
            if "||" not in raw:
                continue
            h_s, r_s = raw.split("||", 1)
            try:
                hd_b = json.loads(h_s)
            except (json.JSONDecodeError, ValueError, TypeError) as exc:
                logging.getLogger(__name__).debug("Skipping malformed SCH record header during sanitize: %s", exc)
                continue
            tp_b = hd_b.get("type")
            if tp_b == "DOCHEAD":
                scan_doc_idx += 1
                seen_by_doc.setdefault(scan_doc_idx, set())
                live_by_doc.setdefault(scan_doc_idx, set())
                live_wire_bus_by_doc.setdefault(scan_doc_idx, set())
                try:
                    dh_b = json.loads(r_s.removesuffix("|"))
                    if isinstance(dh_b, dict):
                        doc_type_by_idx[scan_doc_idx] = str(dh_b.get("docType") or "")
                except (json.JSONDecodeError, ValueError, TypeError):
                    doc_type_by_idx[scan_doc_idx] = ""
                continue
            rid_b = hd_b.get("id")
            is_del_s = r_s.strip() in ("", "|")
            if tp_b == "BLOB" and rid_b and not is_del_s:
                blob_ids.add(str(rid_b))
            if scan_doc_idx >= 0 and rid_b is not None:
                rid_key = rid_b if isinstance(rid_b, str) else json.dumps(rid_b, separators=(",", ":"), ensure_ascii=False)
                seen_by_doc[scan_doc_idx].add(str(rid_key))
                if is_del_s:
                    live_by_doc[scan_doc_idx].discard(str(rid_key))
                    if tp_b in ("WIRE", "BUS"):
                        live_wire_bus_by_doc[scan_doc_idx].discard(str(rid_key))
                else:
                    live_by_doc[scan_doc_idx].add(str(rid_key))
                    if tp_b in ("WIRE", "BUS"):
                        live_wire_bus_by_doc[scan_doc_idx].add(str(rid_key))
                    if tp_b == "ATTR":
                        try:
                            ab = json.loads(r_s.removesuffix("|"))
                            if isinstance(ab, dict):
                                pk = str(ab.get("parentId") or "")
                                ak = str(ab.get("key") or "")
                                if pk and ak in singleton_attr_keys:
                                    vis_sc = 1 if (ak != "Designator" or ab.get("valueVisible") is not False) else 0
                                    prev_w = attr_win_by_doc.get((scan_doc_idx, pk, ak))
                                    cand_w = (vis_sc, idx_s, str(rid_key))
                                    if prev_w is None or (cand_w[0], cand_w[1]) >= (prev_w[0], prev_w[1]):
                                        attr_win_by_doc[(scan_doc_idx, pk, ak)] = cand_w
                        except (json.JSONDecodeError, ValueError, TypeError) as exc_a:
                            logging.getLogger(__name__).debug("Skipping non-JSON SCH ATTR during dedup scan: %s", exc_a)
        deleted_by_doc = {di: (seen_by_doc[di] - live_by_doc.get(di, set())) for di in seen_by_doc}

        out_sch: list[str] = []
        needs_eof_fix = bool(
            lines_s
            and (
                lines_s[-1].endswith("|||")
                or raw_bytes.endswith((b"||\n", b"||\r\n", b"|\n"))
                or (raw_bytes.endswith((b"\n", b"\r\n")) and not lines_s[-1].rstrip().endswith("|"))
            )
        )
        changed = (b"\r\n" in raw_bytes) or needs_eof_fix
        cur_doc_idx = -1
        for raw in lines_s:
            if not raw.strip() or raw.strip() == "|":
                changed = True
                continue
            if "||" in raw and '"type":"DOCHEAD"' in raw:
                try:
                    if json.loads(raw.split("||", 1)[0]).get("type") == "DOCHEAD":
                        cur_doc_idx += 1
                except (json.JSONDecodeError, ValueError, TypeError, AttributeError) as exc:
                    logging.getLogger(__name__).debug("Malformed SCH DOCHEAD header skipped: %s", exc)
            if "||" in raw and not raw.split("||", 1)[1].strip() in ("", "|"):
                h, rest = raw.split("||", 1)
                tail = "|" if rest.endswith("|") else ""
                try:
                    hd = json.loads(h)
                    tp = hd.get("type")
                    if tp in ("ATTR", "LINE", "TEXT", "CANVAS", "PREFERENCE", "OBJ", "POLY", "PIN", "BEZIER", "RECT"):
                        body = json.loads(rest.removesuffix("|"))
                        if isinstance(body, dict):
                            del_set = deleted_by_doc.get(cur_doc_idx, set())
                            live_set = live_by_doc.get(cur_doc_idx, set())
                            cur_dtype = doc_type_by_idx.get(cur_doc_idx, "")
                            is_sch_page = cur_dtype in ("SCH_PAGE", "SCHEMATIC")
                            if tp in ("POLY", "PIN", "BEZIER", "RECT") and cur_dtype != "SYMBOL":
                                out_sch.append(raw)
                                continue
                            if tp == "LINE":
                                lg_id = str(body.get("lineGroup") or "")
                                live_wbs = live_wire_bus_by_doc.get(cur_doc_idx, set())
                                if (lg_id and lg_id in del_set) or (is_sch_page and (not lg_id or lg_id not in live_wbs)):
                                    changed = True
                                    continue
                            elif tp == "ATTR":
                                pid_a = str(body.get("parentId") or "")
                                akey_s = str(body.get("key") or "")
                                rid_a = str(hd.get("id") or "")
                                win_a = attr_win_by_doc.get((cur_doc_idx, pid_a, akey_s))
                                if win_a is not None and rid_a and rid_a != win_a[2]:
                                    changed = True
                                    continue
                                if pid_a and (
                                    pid_a in del_set
                                    or (
                                        is_sch_page
                                        and pid_a not in live_set
                                        and not any(pid_a.startswith(lid) for lid in live_set if len(lid) >= 8)
                                    )
                                ):
                                    changed = True
                                    continue
                            mod_s = False
                            if tp == "OBJ":
                                cont = str(body.get("content") or body.get("blob") or body.get("src") or "")
                                if cont.startswith("blob:") and cont[5:] not in blob_ids:
                                    # Drop dangling image OBJ (including inside SYMBOL/FOOTPRINT blocks)
                                    changed = True
                                    continue
                            elif tp == "ATTR":
                                for k_def, v_def in (
                                    ("keyVisible", False),
                                    ("valueVisible", False),
                                    ("rotation", 0),
                                    ("strikeout", False),
                                    ("underline", False),
                                    ("italic", False),
                                    ("fontWeight", False),
                                    ("align", None),
                                    ("color", None),
                                    ("fillColor", None),
                                    ("fontFamily", None),
                                    ("fontSize", None),
                                ):
                                    if k_def not in body:
                                        body[k_def] = v_def
                                        mod_s = True
                            elif tp == "TEXT" and (cur_dtype == "SYMBOL" or not body.get("partId")) and "strikeout" not in body:
                                body["strikeout"] = False
                                mod_s = True
                            elif cur_dtype == "SYMBOL" and tp in ("PIN", "RECT", "POLY", "BEZIER"):
                                if "locked" not in body:
                                    body["locked"] = False
                                    mod_s = True
                                if tp == "POLY" and "closed" not in body:
                                    pts = body.get("points") or []
                                    body["closed"] = bool(isinstance(pts, list) and len(pts) >= 4 and pts[0] == pts[-2] and pts[1] == pts[-1])
                                    mod_s = True
                            elif tp == "CANVAS" and "layerBrightness" not in body:
                                body["layerBrightness"] = "NORMAL"
                                mod_s = True
                            elif tp == "PREFERENCE" and "preferenceConfig" not in body:
                                body["preferenceConfig"] = ""
                                mod_s = True
                            if mod_s:
                                out_sch.append(f"{h}||{json.dumps(body, ensure_ascii=False, separators=(',', ':'))}{tail}")
                                changed = True
                                continue
                except (json.JSONDecodeError, ValueError, TypeError, KeyError, AttributeError) as exc:
                    logging.getLogger(__name__).debug("Skipping non-JSON SCH body during sanitize: %s", exc)
            out_sch.append(raw)
        out_sch, bom_sch_ch = _sync_bom_device_and_component_records(out_sch)
        if changed or bom_sch_ch:
            sch_file.write_bytes(_join_v3_records_clean(out_sch))

    if pcb_file is not None and pcb_file.is_file():
        raw_bytes = pcb_file.read_bytes()
        lines = raw_bytes.decode("utf-8").splitlines()
        active_pours: set[str] = set()
        active_pcb_ids: set[str] = set()
        pcb_blob_ids: set[str] = set()
        in_pcb_doc = False
        pcb_dochead_idx: int | None = None
        pcb_has_meta = False
        pcb_client = ""
        pcb_attr_win: dict[tuple[str, str], tuple[int, int, str]] = {}
        pcb_singleton_attr_keys = _BOM_SINGLETON_KEYS
        for idx_p, raw in enumerate(lines):
            if "||" not in raw:
                continue
            h_p, r_p = raw.split("||", 1)
            try:
                hd_p = json.loads(h_p)
            except (json.JSONDecodeError, ValueError, TypeError) as exc:
                logging.getLogger(__name__).debug("Skipping malformed PCB record header during sanitize: %s", exc)
                continue
            tp_p = hd_p.get("type")
            if tp_p == "DOCHEAD":
                try:
                    bd_dh = json.loads(r_p.removesuffix("|"))
                    in_pcb_doc = str(bd_dh.get("docType") or "") == "PCB"
                    if in_pcb_doc:
                        pcb_dochead_idx = idx_p
                        pcb_client = str(bd_dh.get("client") or "")
                except Exception:
                    in_pcb_doc = False
                continue
            rid_p = hd_p.get("id")
            is_del = r_p.strip() in ("", "|")
            if tp_p == "BLOB" and rid_p and not is_del:
                pcb_blob_ids.add(str(rid_p))
            if in_pcb_doc and rid_p is not None:
                rid_s = rid_p if isinstance(rid_p, str) else json.dumps(rid_p, separators=(",", ":"), ensure_ascii=False)
                if is_del:
                    active_pcb_ids.discard(str(rid_s))
                    if tp_p == "POUR":
                        active_pours.discard(str(rid_s))
                    if tp_p == "META" and str(rid_s) == "META":
                        pcb_has_meta = False
                else:
                    active_pcb_ids.add(str(rid_s))
                    if tp_p == "POUR":
                        active_pours.add(str(rid_s))
                    if tp_p == "META" and str(rid_s) == "META":
                        pcb_has_meta = True
                    if tp_p == "ATTR":
                        try:
                            ab_p = json.loads(r_p.removesuffix("|"))
                            if isinstance(ab_p, dict):
                                pkp = str(ab_p.get("parentId") or "")
                                akp = str(ab_p.get("key") or "")
                                if pkp and akp in pcb_singleton_attr_keys:
                                    vis_p = 1 if (akp != "Designator" or ab_p.get("valueVisible") is not False) else 0
                                    prev_wp = pcb_attr_win.get((pkp, akp))
                                    cand_wp = (vis_p, idx_p, str(rid_s))
                                    if prev_wp is None or (cand_wp[0], cand_wp[1]) >= (prev_wp[0], prev_wp[1]):
                                        pcb_attr_win[(pkp, akp)] = cand_wp
                        except (json.JSONDecodeError, ValueError, TypeError) as exc_ap:
                            logging.getLogger(__name__).debug("Skipping non-JSON PCB ATTR during dedup scan: %s", exc_ap)

        out_pcb: list[str] = []
        needs_pcb_eof = bool(
            lines
            and (
                lines[-1].endswith("|||")
                or raw_bytes.endswith((b"||\n", b"||\r\n", b"|\n"))
                or (raw_bytes.endswith((b"\n", b"\r\n")) and not lines[-1].rstrip().endswith("|"))
            )
        )
        changed = (b"\r\n" in raw_bytes) or needs_pcb_eof or (pcb_dochead_idx is not None and not pcb_has_meta)
        write_dtype = ""
        for idx_p, raw in enumerate(lines):
            if not raw.strip() or raw.strip() == "|":
                changed = True
                continue
            if "||" not in raw:
                out_pcb.append(raw)
                continue
            h, rest = raw.split("||", 1)
            if rest.strip() in ("", "|"):
                out_pcb.append(raw)
                continue
            try:
                hd = json.loads(h)
            except Exception:
                out_pcb.append(raw)
                continue
            t = hd.get("type")
            tail = "|" if rest.endswith("|") else ""
            if t == "DOCHEAD":
                try:
                    write_dtype = str((json.loads(rest.removesuffix("|")) or {}).get("docType") or "")
                except Exception:
                    write_dtype = ""
                out_pcb.append(raw)
                if idx_p == pcb_dochead_idx and not pcb_has_meta:
                    meta_h = json.dumps({"type": "META", "ticket": 1, "id": "META", **({"client": pcb_client} if pcb_client else {})}, separators=(",", ":"), ensure_ascii=False)
                    meta_b = json.dumps({"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}, separators=(",", ":"), ensure_ascii=False)
                    out_pcb.append(f"{meta_h}||{meta_b}|")
                continue
            if t == "POURED":
                pid_raw = hd.get("id")
                parent_id = ""
                if isinstance(pid_raw, list) and len(pid_raw) >= 2:
                    parent_id = str(pid_raw[1])
                elif isinstance(pid_raw, str):
                    try:
                        arr_p = json.loads(pid_raw)
                        if isinstance(arr_p, list) and len(arr_p) >= 2:
                            parent_id = str(arr_p[1])
                    except (json.JSONDecodeError, ValueError, TypeError) as exc:
                        logging.getLogger(__name__).debug("Non-JSON poured parentId skipped: %s", exc)
                if not parent_id or parent_id not in active_pours:
                    changed = True
                    continue
            elif t == "TEARDROP":
                try:
                    td_body = json.loads(rest.removesuffix("|"))
                    refs = td_body.get("refs") if isinstance(td_body, dict) else None
                    if isinstance(refs, list) and any(str(rf) not in active_pcb_ids for rf in refs if rf):
                        changed = True
                        continue
                except (json.JSONDecodeError, ValueError, TypeError, AttributeError) as exc:
                    logging.getLogger(__name__).debug("Skipping non-JSON TEARDROP body during sanitize: %s", exc)
            elif t == "OBJ":
                try:
                    obj_body = json.loads(rest.removesuffix("|"))
                    cont_p = str(obj_body.get("content") or obj_body.get("blob") or obj_body.get("src") or "") if isinstance(obj_body, dict) else ""
                    if cont_p.startswith("blob:") and cont_p[5:] not in pcb_blob_ids:
                        changed = True
                        continue
                except (json.JSONDecodeError, ValueError, TypeError, AttributeError) as exc:
                    logging.getLogger(__name__).debug("Skipping non-JSON OBJ body during sanitize: %s", exc)
            elif t in ("PRIMITIVE", "CANVAS", "PREFERENCE", "COMPONENT", "ATTR", "TEXT", "PIN", "RECT", "POLY", "BEZIER"):
                try:
                    body = json.loads(rest.removesuffix("|"))
                    if isinstance(body, dict):
                        mod_p = False
                        if t == "PRIMITIVE" and "display" not in body:
                            body["display"] = True
                            mod_p = True
                        elif t == "CANVAS" and "layerBrightness" not in body:
                            body["layerBrightness"] = "NORMAL"
                            mod_p = True
                        elif t == "PREFERENCE" and "preferenceConfig" not in body:
                            body["preferenceConfig"] = ""
                            mod_p = True
                        elif t == "COMPONENT" and "footprintPrimitives" not in body:
                            body["footprintPrimitives"] = True
                            mod_p = True
                        elif write_dtype == "SYMBOL" and t == "TEXT" and "strikeout" not in body:
                            body["strikeout"] = False
                            mod_p = True
                        elif write_dtype == "SYMBOL" and t in ("PIN", "RECT", "POLY", "BEZIER"):
                            if "locked" not in body:
                                body["locked"] = False
                                mod_p = True
                            if t == "POLY" and "closed" not in body:
                                pts = body.get("points") or []
                                body["closed"] = bool(isinstance(pts, list) and len(pts) >= 4 and pts[0] == pts[-2] and pts[1] == pts[-1])
                                mod_p = True
                        elif t == "ATTR":
                            pkp_r = str(body.get("parentId") or "")
                            akp_r = str(body.get("key") or "")
                            rid_pr = str(hd.get("id") or "")
                            win_pr = pcb_attr_win.get((pkp_r, akp_r))
                            if win_pr is not None and rid_pr and rid_pr != win_pr[2]:
                                changed = True
                                continue
                            for k_def, v_def in (
                                ("italic", False),
                                ("fontWeight", False),
                                ("align", None),
                                ("strikeout", False),
                                ("underline", False),
                            ):
                                if k_def not in body:
                                    body[k_def] = v_def
                                    mod_p = True
                        if mod_p:
                            out_pcb.append(f"{h}||{json.dumps(body, ensure_ascii=False, separators=(',', ':'))}{tail}")
                            changed = True
                            continue
                except (json.JSONDecodeError, ValueError, TypeError, KeyError, AttributeError) as exc:
                    logging.getLogger(__name__).debug("Skipping non-JSON PCB primitive body during sanitize: %s", exc)
            out_pcb.append(raw)
        out_pcb, bom_pcb_ch = _sync_bom_device_and_component_records(out_pcb)
        if changed or bom_pcb_ch:
            pcb_file.write_bytes(_join_v3_records_clean(out_pcb))


def _offline_clearance_violation_points(
    doc: PcbDocument,
    *,
    min_clearance_mil: float = 5.8,
) -> list[tuple[float, float, str]]:
    """Fast Shapely foreign-copper clearance audit returning `[(x, y, offending_net), ...]` for outer layers."""
    lines_l12 = [ln for ln in doc.lines.values() if ln.layer_id in (1, 2) and ln.net_name]
    pads_all = list(doc.pads.values())
    if not lines_l12:
        return []

    pad_geoms = [(p, pad_to_geometry(p)) for p in pads_all]
    line_geoms = [(ln, line_to_geometry(ln)) for ln in lines_l12]
    hits: list[tuple[float, float, str]] = []
    seen_nets: set[str] = set()

    # Check LINE vs foreign PAD and LINE vs foreign LINE
    for ln, lg in line_geoms:
        if ln.net_name in seen_nets:
            continue
        un = ln.net_name.strip().upper()
        # vs pads
        for p, pg in pad_geoms:
            if p.layer_id not in (12, ln.layer_id):
                continue
            if p.net_name and p.net_name.strip().upper() == un:
                continue
            if lg.distance(pg) < min_clearance_mil:
                hits.append((round(0.5 * (ln.start_x + ln.end_x), 1), round(0.5 * (ln.start_y + ln.end_y), 1), ln.net_name))
                seen_nets.add(ln.net_name)
                break
        if ln.net_name in seen_nets:
            continue
        # vs foreign lines on same layer
        for ln2, lg2 in line_geoms:
            if ln2.id == ln.id or ln2.layer_id != ln.layer_id:
                continue
            if ln2.net_name.strip().upper() == un:
                continue
            if lg.distance(lg2) < min_clearance_mil:
                hits.append((round(0.5 * (ln.start_x + ln.end_x), 1), round(0.5 * (ln.start_y + ln.end_y), 1), ln.net_name))
                seen_nets.add(ln.net_name)
                break
    return hits


def _extract_native_drc_clearance_points(drc_raw: dict[str, Any] | None) -> list[tuple[float, float]]:
    """Recursively scan EasyEDA native `drcDetail` tree for clearance error `(x, y)` mil coordinates."""
    pts: list[tuple[float, float]] = []

    def _walk(node: Any, in_clearance: bool = False) -> None:
        if isinstance(node, dict):
            title = str(node.get("title") or node.get("name") or node.get("ruleName") or "").lower()
            is_clr = in_clearance or ("clearance" in title or "间距" in title)
            if is_clr:
                x = node.get("x") if node.get("x") is not None else node.get("centerX")
                y = node.get("y") if node.get("y") is not None else node.get("centerY")
                if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                    pts.append((float(x), float(y)))
            for k in ("children", "items", "errors", "list", "drcDetail"):
                if k in node and isinstance(node[k], list):
                    for ch in node[k]:
                        _walk(ch, is_clr)
        elif isinstance(node, list):
            for ch in node:
                _walk(ch, in_clearance)

    if drc_raw:
        _walk(drc_raw, False)
    return pts


def verify_and_self_heal_pcb(
    project_dir: str | Path,
    *,
    validate_erc_drc: bool = True,
    run_erc: bool = False,
    max_rounds: int = 2,
    inner_gnd_layer: int | None = None,
    inner_pwr_layer: int | None = None,
    min_clearance_mil: float = 7.5,
    protected_nets: set[str] | None = None,
    protected_line_ids: set[str] | None = None,
    auto_heal_silkscreen: bool = True,
    auto_heal_pour: bool = False,
    auto_heal_edge_vias: bool = True,
    auto_heal_power_width: bool = True,
    auto_heal_diff_pairs: bool = True,
    auto_heal_decoupling: bool = True,
    auto_heal_drc_clearance: bool = True,
    authorized_pad_net_designators: set[str] | None = None,
) -> dict[str, Any]:
    """Universal post-edit 86-rule + native DRC verification & automatic self-healing delivery gate."""
    proj_dir = Path(project_dir)
    eprj3_path = next(proj_dir.glob("*.eprj3"), None)
    pcb_file = next(proj_dir.rglob("*.epcb2"), None)
    sch_files_all = sorted(proj_dir.rglob("*.esch2"))
    sch_file = sch_files_all[0] if sch_files_all else None
    if pcb_file is None:
        raise FileNotFoundError(f"未在 {proj_dir} 中找到 .epcb2 文件")

    for sf_it in sch_files_all:
        sanitize_v3_schema_files(sf_it, None)
    sanitize_v3_schema_files(None, pcb_file)
    initial_pad_snap = snapshot_pad_nets(parse_epcb2(pcb_file))
    first_pf_sigs = None
    first_drc_sigs = None
    last_drc_sigs = None
    blast_rolled_back = False
    blast_violation_detail: dict[str, Any] | None = None
    has_lceda = bool(validate_erc_drc and detect_lceda_executable() is not None)
    cli = LcedaCli() if has_lceda else None

    self_heal_rounds: list[dict[str, Any]] = []
    audit_warnings: list[str] = []
    validation: dict[str, Any] = {
        "format_ok": True,
        "sch_format_errors": 0,
        "pcb_format_errors": 0,
        "erc_ran": False,
        "erc_passed": True,
        "erc_errors": 0,
        "drc_ran": False,
        "drc_passed": False,
        "drc_clearance": 0,
        "drc_total": 0,
        "drc_by_category": {},
        "offline_clearance_count": 0,
    }
    pf_findings: list[dict[str, Any]] = []
    diff_pair_audit: list[dict[str, Any]] = []
    protected_u = {n.strip().upper() for n in (protected_nets or set()) if n}
    prot_lids = set(protected_line_ids or set())

    native_drc_runs = 0
    total_round_cap = max(1, int(max_rounds)) + (1 if cli is not None else 0)
    for r_idx in range(1, total_round_cap + 1):
        for sf_it in sch_files_all:
            sanitize_v3_schema_files(sf_it, None)
        sanitize_v3_schema_files(None, pcb_file)
        drc_raw_dict: dict[str, Any] | None = None
        round_warnings: list[str] = []

        def _record_warn(msg: str) -> None:
            round_warnings.append(msg)
            if msg not in audit_warnings:
                audit_warnings.append(msg)

        def _audit_offline() -> tuple[
            PcbDocument,
            int | None,
            int | None,
            Any,
            list[dict[str, Any]],
            int,
            int,
            list[dict[str, Any]],
            list[str],
            list[str],
            list[tuple[float, float, str]],
            set[str],
        ]:
            d = parse_epcb2(pcb_file)
            cu = d.copper_layer_ids()
            eg = inner_gnd_layer if inner_gnd_layer is not None else (
                next((l for l in cu if l not in (1, 2)), None)
                or next((pr.layer_id for pr in d.pours.values() if pr.layer_id not in (1, 2) and is_ground_net_name(pr.net_name)), None)
            )
            ep = inner_pwr_layer if inner_pwr_layer is not None else (
                next((l for l in cu if l not in (1, 2, eg)), None)
                or next((pr.layer_id for pr in d.pours.values() if pr.layer_id not in (1, 2, eg)), None)
            )
            cs = extract_board_constraints(d)
            pr = run_preflight_audit(d)
            pff = list(pr.to_dict().get("findings") or [])
            cc = sum(1 for f in pff if str(f.get("severity")).upper() == "CRITICAL")
            wc = sum(1 for f in pff if str(f.get("severity")).upper() == "WARNING")
            dpa: list[dict[str, Any]] = []
            mrp: list[str] = []
            skp: list[str] = []
            for dp in cs.diff_pairs:
                try:
                    dr = analyze_diff_pair(
                        d, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz
                    )
                    mr = sum(1 for df in dr.defects if df.code == "MISSING_RETURN_VIA")
                    if mr > 0:
                        mrp.append(f"{dp.pos_net}/{dp.neg_net}")
                    if dr.length_skew_mil > dp.max_skew_mil:
                        skp.append(f"{dp.pos_net}/{dp.neg_net}")
                    dpa.append(
                        {
                            "pair": f"{dp.pos_net}/{dp.neg_net}",
                            "zdiff_ohm": round(dr.z_diff_ohm, 2),
                            "skew_mil": round(dr.length_skew_mil, 2),
                            "missing_return_via": mr,
                            "score": dr.health_score,
                        }
                    )
                except Exception as exc:
                    _record_warn(f"diff_pair_audit({dp.pos_net}/{dp.neg_net}): {type(exc).__name__}: {exc}")
            och = _offline_clearance_violation_points(d, min_clearance_mil=5.8)
            fc = {
                str(f.get("code"))
                for f in pff
                if str(f.get("code")) != "INTERFACE_POLARITY_SILKSCREEN_MISSING"
                or str(f.get("severity") or "").upper() in ("WARNING", "CRITICAL")
            } & _AUTO_HEALABLE_PREFLIGHT_CODES
            if not auto_heal_silkscreen:
                fc -= {"SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD", "INTERFACE_POLARITY_SILKSCREEN_MISSING"}
            if not auto_heal_pour:
                fc -= {"POUR_COVERAGE_ANOMALY", "DUPLICATE_OVERLAPPING_POUR"}
            if not auto_heal_edge_vias:
                fc -= {"BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"}
            if not auto_heal_power_width:
                fc -= {"POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW"}
            if not auto_heal_diff_pairs:
                fc.discard("DIFF_PAIR_LENGTH_SKEW")
                mrp = []
                skp = []
            return d, eg, ep, cs, pff, cc, wc, dpa, mrp, skp, och, fc

        # Fast offline 86-rule + diff-pair + Shapely audit FIRST (<0.2s) before invoking heavy lceda-pro!
        doc, eff_gnd_l, eff_pwr_l, cset, pf_findings, crit_cnt, warn_cnt, diff_pair_audit, missing_ret_pairs, skew_pairs, offline_clr_hits, fixable_codes = _audit_offline()
        if first_pf_sigs is None:
            first_pf_sigs = extract_preflight_signatures(pf_findings)
        validation["offline_clearance_count"] = len(offline_clr_hits)
        offline_needs_heal = bool(
            fixable_codes or missing_ret_pairs or skew_pairs or (auto_heal_drc_clearance and len(offline_clr_hits) > 0)
        )

        # Invoke official lceda-pro when offline checks are already clean, or on the final round (always allow final verification)
        run_native_now = (cli is not None) and (not offline_needs_heal or r_idx >= int(max_rounds)) and native_drc_runs < total_round_cap
        if run_native_now:
            native_drc_runs += 1
            fv_pcb = cli.format_validate(pcb_file)
            fv_sch_list = [cli.format_validate(sf_it) for sf_it in sch_files_all]
            sch_err_sum = sum(f.error_count for f in fv_sch_list)
            sch_all_ok = all(f.ok for f in fv_sch_list)
            validation["pcb_format_errors"] = fv_pcb.error_count
            validation["sch_format_errors"] = sch_err_sum
            validation["format_ok"] = fv_pcb.ok and sch_all_ok
            if run_erc and sch_file is not None and eprj3_path is not None and sch_all_ok:
                try:
                    erc = cli.run_native_erc(eprj3_path, headless=True)
                    if not erc.ran:
                        import time as _t_erc
                        _t_erc.sleep(2.5)
                        erc = cli.run_native_erc(eprj3_path, headless=True)
                    if erc.ran and (erc.error_count > 0 or erc.warning_count > 0):
                        from .sch_erc_cleaner import repair_schematic_erc_with_cli

                        erc = repair_schematic_erc_with_cli(cli, eprj3_path, sch_files_all, pcb_file, erc)
                    validation.update({
                        "erc_ran": erc.ran,
                        "erc_passed": erc.passed,
                        "erc_errors": erc.error_count,
                        "erc_warnings": erc.warning_count,
                    })
                except Exception as exc:
                    _record_warn(f"run_native_erc: {type(exc).__name__}: {exc}")
            if fv_pcb.ok and eprj3_path is not None:
                drc = cli.run_native_drc(eprj3_path, headless=True, rebuild_copper=True, save_after_rebuild=True)
                if not drc.ran:
                    import time as _t_drc
                    _t_drc.sleep(2.5)
                    drc = cli.run_native_drc(eprj3_path, headless=True, rebuild_copper=True, save_after_rebuild=True)
                # EasyEDA Pro v4.1.140+ flags benign SCH->PCB attr diffs (e.g. LCSC Part Name) as `Netlist Error: 1`.
                # Re-run once with `sync_from_sch=True` transactionally: if importChanges fails DRC or drifts ANY
                # component/designator/footprint/pad-net, atomically restore the original PCB bytes and keep `drc`.
                if drc.ran and not drc.passed and set((drc.by_category or {}).keys()) == {"Netlist Error"}:
                    _orig_pcb_bytes = pcb_file.read_bytes()
                    drc_sync = cli.run_native_drc(
                        eprj3_path, headless=True, rebuild_copper=True, save_after_rebuild=True, sync_from_sch=True
                    )
                    if drc_sync.ran and drc_sync.passed:
                        drc = drc_sync
                    else:
                        pcb_file.write_bytes(_orig_pcb_bytes)
                sanitize_v3_schema_files(sch_file, pcb_file)
                drc_raw_dict = drc.raw if isinstance(drc.raw, dict) else None
                if drc.ran:
                    cur_drc_sigs = extract_drc_signatures(drc_raw_dict)
                    if first_drc_sigs is None:
                        first_drc_sigs = cur_drc_sigs
                    last_drc_sigs = cur_drc_sigs
                validation.update(
                    {
                        "drc_ran": drc.ran,
                        "drc_passed": drc.passed,
                        "drc_clearance": drc.clearance_error_count,
                        "drc_non_clearance": max(0, int(drc.total_leaf_errors) - int(drc.clearance_error_count)),
                        "drc_total": drc.total_leaf_errors,
                        "drc_by_category": dict(getattr(drc, "by_category", None) or {}),
                    }
                )
                # Refresh post-repour preflight metrics
                doc, eff_gnd_l, eff_pwr_l, cset, pf_findings, crit_cnt, warn_cnt, diff_pair_audit, missing_ret_pairs, skew_pairs, offline_clr_hits, fixable_codes = _audit_offline()
                validation["offline_clearance_count"] = len(offline_clr_hits)

        inner_plane_by_net_u: dict[str, tuple[str, int]] = {}
        if eff_gnd_l is not None:
            inner_plane_by_net_u["GND"] = ("GND", eff_gnd_l)
        for pr_ip in doc.pours.values():
            if pr_ip.layer_id not in (1, 2) and pr_ip.net_name:
                inner_plane_by_net_u[pr_ip.net_name.strip().upper()] = (pr_ip.net_name.strip(), pr_ip.layer_id)
        has_gnd_unrouted = any(
            str(f.get("code")) == "UNROUTED_NET"
            and (
                (is_ground_net_name(str(f.get("net_name") or "")) and eff_gnd_l is not None)
                or str(f.get("net_name") or "").strip().upper() in inner_plane_by_net_u
            )
            for f in pf_findings
        )
        has_drc_clearance = (validation["drc_clearance"] > 0) or (not validation["drc_ran"] and len(offline_clr_hits) > 0)
        needs_heal = bool(
            fixable_codes
            or has_gnd_unrouted
            or missing_ret_pairs
            or skew_pairs
            or (auto_heal_drc_clearance and has_drc_clearance)
        )
        round_rec: dict[str, Any] = {
            "round": r_idx,
            "critical_count": crit_cnt,
            "warning_count": warn_cnt,
            "drc_clearance": validation["drc_clearance"],
            "drc_total": validation["drc_total"],
            "offline_clearance_count": len(offline_clr_hits),
            "fixable_codes_seen": sorted(
                fixable_codes
                | ({"UNROUTED_GND_ISLAND"} if has_gnd_unrouted else set())
                | ({"MISSING_RETURN_VIA"} if missing_ret_pairs else set())
                | ({"DRC_CLEARANCE"} if (auto_heal_drc_clearance and has_drc_clearance) else set())
            ),
            "repairs_applied": [],
            "audit_warnings": round_warnings,
            "converged": not needs_heal,
        }
        self_heal_rounds.append(round_rec)
        # Stop when converged (and native DRC already ran if enabled), or when we hit the round cap
        if (not needs_heal and (cli is None or native_drc_runs > 0)) or r_idx >= total_round_cap or (cli is None and r_idx >= int(max_rounds)):
            break
        if not needs_heal:
            continue

        # ---- Execute Deterministic Self-Healing Repairs ----
        heal_patcher = SafeEpcb2Patcher(doc)
        repairs: list[str] = []

        # 0. Post-repour pinched-off / orphan SMD plane pad (GND or inner power plane) -> stitch into inner plane or nearest same-net anchor
        if has_gnd_unrouted:
            comps_by_len = sorted(doc.components.values(), key=lambda c: len(c.id), reverse=True)
            g_router = PhysicsAwareAStarRouter(
                doc, grid_mil=2.5, routing_layers=(1, 2), ref_gnd_layer=eff_gnd_l or 2, min_clearance_mil=6.05, via_hole_mil=12.0, via_dia_mil=22.0
            )
            stitched_n = 0
            plane_findings = [
                f for f in pf_findings
                if str(f.get("code")) == "UNROUTED_NET"
                and (
                    (is_ground_net_name(str(f.get("net_name") or "")) and eff_gnd_l is not None)
                    or str(f.get("net_name") or "").strip().upper() in inner_plane_by_net_u
                )
            ]
            handled_plane_nets: set[str] = set()
            for f in plane_findings:
                raw_pnet = str(f.get("net_name") or "GND").strip()
                pnet_u = "GND" if is_ground_net_name(raw_pnet) else raw_pnet.upper()
                if pnet_u in handled_plane_nets:
                    continue
                handled_plane_nets.add(pnet_u)
                pnet_actual, plane_lid = ("GND", int(eff_gnd_l)) if pnet_u == "GND" else inner_plane_by_net_u[pnet_u]
                des_set_p = {
                    str(d).strip().upper()
                    for fp in plane_findings
                    if ("GND" if is_ground_net_name(str(fp.get("net_name") or "")) else str(fp.get("net_name") or "").strip().upper()) == pnet_u
                    for d in (fp.get("designators") or [])
                }
                loc_pads = [
                    p for fp in plane_findings
                    if ("GND" if is_ground_net_name(str(fp.get("net_name") or "")) else str(fp.get("net_name") or "").strip().upper()) == pnet_u
                    and fp.get("location_mil")
                    for p in doc.pads.values()
                    if (("GND" if is_ground_net_name(p.net_name) else (p.net_name or "").strip().upper()) == pnet_u)
                    and math.hypot(p.center_x - float(fp["location_mil"][0]), p.center_y - float(fp["location_mil"][1])) <= 25.0
                ]
                cids_p = {c.id for c in comps_by_len if (c.designator or "").strip().upper() in des_set_p}
                for lp in loc_pads:
                    ow = next((c.id for c in comps_by_len if pad_belongs_to_comp_id(lp.id, c.id)), "")
                    if ow:
                        cids_p.add(ow)
                if cids_p:
                    try:
                        from .cross_pkg_upgrade import _attach_smd_pads_to_inner_plane

                        att_p = _attach_smd_pads_to_inner_plane(
                            doc, heal_patcher, g_router, pnet_actual, plane_lid,
                            stub_width_mil=7.5, min_pad_clr_mil=6.1, only_comp_ids=cids_p,
                        )
                        stitched_n += int(att_p.get("connected", 0))
                    except Exception as exc:
                        _record_warn(f"stitch_plane_island({pnet_actual}): {type(exc).__name__}: {exc}")
                loc_pad_ids = {lp.id for lp in loc_pads}
                anchors_xy: list[tuple[float, float, int]] = [
                    (v.center_x, v.center_y, 12) for v in doc.vias.values()
                    if (("GND" if is_ground_net_name(v.net_name) else (v.net_name or "").strip().upper()) == pnet_u)
                ] + [
                    (p.center_x, p.center_y, p.layer_id) for p in doc.pads.values()
                    if p.id not in loc_pad_ids and (("GND" if is_ground_net_name(p.net_name) else (p.net_name or "").strip().upper()) == pnet_u)
                ]
                for lp in loc_pads:
                    if anchors_xy:
                        cands_a = sorted(anchors_xy, key=lambda a: math.hypot(a[0] - lp.center_x, a[1] - lp.center_y) + (0.0 if a[2] in (12, lp.layer_id) else 30.0))[:5]
                        for ax_p, ay_p, al_p in cands_a:
                            if math.hypot(ax_p - lp.center_x, ay_p - lp.center_y) < 1.0:
                                continue
                            g_router._spatial_rev = (-1, -1, -1, -1)
                            rg = g_router.route_two_points(pnet_actual, (lp.center_x, lp.center_y), lp.layer_id, (ax_p, ay_p), al_p, trace_width_mil=5.8, allow_vias=True)
                            if rg.get("routed"):
                                from .layout_router import commit_route_to_doc_and_patcher

                                commit_route_to_doc_and_patcher(doc, heal_patcher, rg)
                                anchors_xy.append((lp.center_x, lp.center_y, lp.layer_id))
                                stitched_n += 1
                                break
            if stitched_n > 0:
                repairs.append(f"stitched {stitched_n} pinched-off inner-plane pad(s)")

        # 1. Silkscreen global zero-collision placement & missing board-edge power/RF polarity silkscreen
        if (r_idx == 1) or (fixable_codes & {"SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD"}):
            s_fix = auto_place_clean_silkscreen(doc, heal_patcher, board_margin_mil=12.0, pad_margin_mil=5.5, label_gap_mil=8.5)
            if s_fix["relocated_count"] > 0:
                repairs.append(f"relocated {s_fix['relocated_count']} silkscreen label(s)")
        if "INTERFACE_POLARITY_SILKSCREEN_MISSING" in fixable_codes:
            miss_iface_des = sorted({
                str(d)
                for f in pf_findings
                if f.get("code") == "INTERFACE_POLARITY_SILKSCREEN_MISSING"
                and str(f.get("severity") or "").upper() in ("WARNING", "CRITICAL")
                for d in (f.get("designators") or [])
            })
            if miss_iface_des:
                from .dfm_thermal_fixer import apply_interface_polarity_silkscreen

                pol_fix = apply_interface_polarity_silkscreen(
                    doc, heal_patcher, target_designators=miss_iface_des, font_size_mil=34.0, stroke_width_mil=5.5, dry_run=False
                )
                if int(pol_fix.get("labels_added") or 0) > 0:
                    repairs.append(f"added {pol_fix['labels_added']} interface polarity silkscreen label(s)")
        if "UNPLUGGED_VIA_IN_SMD_PAD" in fixable_codes:
            from .pour_cleanup import relocate_unplugged_vias_in_smd_pads

            vip_fix = relocate_unplugged_vias_in_smd_pads(doc, heal_patcher, dry_run=False)
            n_vip = int(vip_fix.get("relocated_count") or 0) + int(vip_fix.get("removed_redundant_count") or 0)
            if n_vip > 0:
                repairs.append(f"cleared {n_vip} unplugged via(s) in non-thermal SMD pads")
        if "SPARSE_GND_STITCHING_VIAS" in fixable_codes or "GND_PLANES_NO_STITCHING_VIAS" in fixable_codes:
            from .bom_reconcile import add_collision_free_gnd_stitching_vias

            gs_fix = add_collision_free_gnd_stitching_vias(doc, heal_patcher)
            if int(gs_fix.get("vias_added") or 0) > 0:
                repairs.append(f"added {gs_fix['vias_added']} collision-free GND stitching via(s)")
        if "SOLDER_MASK_OPENING_BRIDGE_RISK" in fixable_codes:
            from .rf_board_polish import clean_bridging_solder_mask_openings

            sm_fix = clean_bridging_solder_mask_openings(doc, heal_patcher)
            if int(sm_fix.get("removed_count") or 0) > 0:
                repairs.append(f"removed {sm_fix['removed_count']} bridging solder-mask opening(s)")
        if "FLOATING_UNASSIGNED_VIA" in fixable_codes:
            from .rf_board_polish import clean_or_assign_floating_vias

            fv_fix = clean_or_assign_floating_vias(doc, heal_patcher)
            if int(fv_fix.get("assigned_gnd_count") or 0) + int(fv_fix.get("removed_count") or 0) > 0:
                repairs.append(f"healed floating vias (gnd={fv_fix['assigned_gnd_count']}, removed={fv_fix['removed_count']})")
        if "PORT_LABEL_SILKSCREEN_MISPLACED" in fixable_codes:
            from .rf_board_polish import relocate_misplaced_port_strings

            ps_fix = relocate_misplaced_port_strings(doc, heal_patcher)
            if int(ps_fix.get("relocated_count") or 0) > 0:
                repairs.append(f"relocated {ps_fix['relocated_count']} misplaced port silkscreen label(s)")

        # 2. Pour deduplication & coverage anomaly -> deduplicate overlapping pours and clip to board inset minus PROHIBIT
        if "DUPLICATE_OVERLAPPING_POUR" in fixable_codes:
            from .pour_cleanup import deduplicate_and_clip_pours

            dedup_res = deduplicate_and_clip_pours(doc, heal_patcher)
            if dedup_res["removed_pour_count"] > 0 or dedup_res["clipped_pour_count"] > 0:
                repairs.append(
                    f"deduplicated {dedup_res['removed_pour_count']} overlapping pour(s) and clipped {dedup_res['clipped_pour_count']} canonical pour(s)"
                )
        if "POUR_COVERAGE_ANOMALY" in fixable_codes:
            from .outline_geom import safe_inset_board_polygon
            from .pour_cleanup import is_layer_eligible_for_full_board_pour
            from .power_isolation_audit import find_isolation_boundaries

            bpoly = _board_bounds_polygon(doc)
            if bpoly is not None and not bpoly.is_empty:
                inset_poly = safe_inset_board_polygon(bpoly, 18.0)
                if inset_poly is None or inset_poly.is_empty:
                    inset_poly = bpoly
                full_ring = [(round(float(x), 4), round(float(y), 4)) for x, y in inset_poly.exterior.coords]
                bad_layers = {int((f.get("metrics") or {}).get("layer_id", 0)) for f in pf_findings if f.get("code") == "POUR_COVERAGE_ANOMALY"}
                iso_info = find_isolation_boundaries(doc)
                safe_bad_layers: set[int] = set()
                for blid in sorted(bad_layers):
                    eligible, skip_reason = is_layer_eligible_for_full_board_pour(
                        doc, blid, inset_board=inset_poly, iso_info=iso_info
                    )
                    if eligible:
                        safe_bad_layers.add(blid)
                    else:
                        _record_warn(f"skipped full-board pour expansion on L{blid}: {skip_reason}")
                for pr in list(doc.pours.values()):
                    if pr.layer_id in safe_bad_layers:
                        try:
                            heal_patcher.reshape_pour(pr, full_ring, outline_inset_mil=18.0)
                            repairs.append(f"expanded L{pr.layer_id} pour {pr.name or pr.id} to full board minus PROHIBIT")
                        except Exception as exc:
                            _record_warn(f"reshape_pour({pr.id}): {type(exc).__name__}: {exc}")

        # 3. Board-edge HS radiation -> collision-safe outer perimeter SUTURE GND shielding fence vias (supports non-rectangular outlines)
        has_any_gnd_plane = eff_gnd_l is not None or any(is_ground_net_name(pr.net_name) for pr in doc.pours.values())
        if (fixable_codes & {"BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"}) and has_any_gnd_plane:
            from .outline_geom import describe_outline_geometry, sample_perimeter_fence_via_points

            bpoly = _board_bounds_polygon(doc)
            if bpoly is not None and not bpoly.is_empty:
                bx0, by0, bx1, by1 = bpoly.bounds
                edge_cands: list[tuple[float, float]] = []
                shape_info = describe_outline_geometry(bpoly)
                if shape_info.get("shape_class") not in ("rectangle", "rounded_rectangle"):
                    edge_cands.extend(sample_perimeter_fence_via_points(bpoly, inset_mil=22.0, pitch_mil=90.0))
                for f in pf_findings:
                    if f.get("code") not in ("BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"):
                        continue
                    f_lid = str((f.get("metrics") or {}).get("line_id") or "")
                    flagged_ln = doc.lines.get(f_lid) if f_lid else None
                    sample_pts: list[tuple[float, float]] = []
                    if flagged_ln is not None:
                        seg_ls = LineString([(flagged_ln.start_x, flagged_ln.start_y), (flagged_ln.end_x, flagged_ln.end_y)])
                        n_sp = max(2, int(seg_ls.length / 65.0) + 1)
                        for k_s in range(n_sp):
                            sp_pt = seg_ls.interpolate((k_s / max(n_sp - 1, 1)) * seg_ls.length)
                            sample_pts.append((float(sp_pt.x), float(sp_pt.y)))
                    elif f.get("location_mil"):
                        lx0, ly0 = float(f["location_mil"][0]), float(f["location_mil"][1])
                        for delta in (-140.0, -70.0, 0.0, 70.0, 140.0):
                            if min(abs(lx0 - bx0), abs(lx0 - bx1)) <= min(abs(ly0 - by0), abs(ly0 - by1)):
                                sample_pts.append((lx0, ly0 + delta))
                            else:
                                sample_pts.append((lx0 + delta, ly0))
                    for lx, ly in sample_pts:
                        for inset in (19.0, 23.0, 38.0):
                            if min(abs(lx - bx0), abs(lx - bx1)) <= min(abs(ly - by0), abs(ly - by1)):
                                ex = bx0 + inset if abs(lx - bx0) <= abs(lx - bx1) else bx1 - inset
                                cand_xy = (round(ex, 1), round(max(by0 + 25.0, min(by1 - 25.0, ly)), 1))
                            else:
                                ey = by0 + inset if abs(ly - by0) <= abs(ly - by1) else by1 - inset
                                cand_xy = (round(max(bx0 + 25.0, min(bx1 - 25.0, lx)), 1), round(ey, 1))
                            if bpoly.contains(Point(cand_xy[0], cand_xy[1])):
                                edge_cands.append(cand_xy)
                check_lids = [lid for lid in (1, 2, eff_gnd_l, eff_pwr_l) if lid is not None]
                f_obs_e = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in check_lids]
                added_edge = 0
                placed_xy: list[tuple[float, float]] = [(ev.center_x, ev.center_y) for ev in doc.vias.values()]
                for ex, ey in edge_cands:
                    pt = Point(ex, ey)
                    if any(pad_to_geometry(op).buffer(17.0).contains(pt) for op in doc.pads.values()):
                        continue
                    if any(not o.is_empty and pt.buffer(16.5).intersects(o) for o in f_obs_e):
                        continue
                    if any(math.hypot(ex - vx0, ey - vy0) < 34.0 for vx0, vy0 in placed_xy):
                        continue
                    heal_patcher.add_via(ex, ey, net_name="GND", hole_diameter=12.0, via_diameter=20.0, via_type="SUTURE")
                    placed_xy.append((ex, ey))
                    added_edge += 1
                if added_edge > 0:
                    repairs.append(f"added {added_edge} board-edge SUTURE GND shielding via(s)")

        # 4. Skinny power trunk -> IPC-2152 collision-safe widening
        if fixable_codes & {"POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW"}:
            widened_cnt = 0
            for f in pf_findings:
                if f.get("code") in ("POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW") and f.get("net_name"):
                    pnet = str(f["net_name"])
                    target_w = float(cset.power_min_widths_mil.get(pnet) or (f.get("metrics") or {}).get("recommended_min_width_mil") or 18.0)
                    for ln in list(doc.lines.values()):
                        if ln.id in prot_lids:
                            continue
                        if ln.net_name.upper() == pnet.upper() and ln.width < target_w - 0.5:
                            f_obs_w = _build_foreign_obstacles(doc, {pnet}, ln.layer_id)
                            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                            ls_buf = ls.buffer(target_w / 2.0 + 6.5)
                            hits_prohibit = False
                            for reg in doc.regions.values():
                                if reg.region_type == "PROHIBIT" and reg.layer_id in (ln.layer_id, 12):
                                    rp = parse_complex_polygon(reg.path)
                                    if rp is not None and not rp.is_empty and ls_buf.intersects(rp):
                                        hits_prohibit = True
                                        break
                            if not hits_prohibit and (f_obs_w is None or f_obs_w.is_empty or not ls_buf.intersects(f_obs_w)):
                                heal_patcher.update_line(ln, width=target_w)
                                ln.width = target_w
                                widened_cnt += 1
            if widened_cnt > 0:
                repairs.append(f"widened {widened_cnt} skinny power trunk segment(s) to IPC-2152 spec")

        # 5. Diff-pair companion return GND vias & 45° serpentine skew healing
        if missing_ret_pairs or skew_pairs or ("DIFF_PAIR_LENGTH_SKEW" in fixable_codes):
            dp_router = PhysicsAwareAStarRouter(
                doc, grid_mil=5.0, routing_layers=(1, 2), ref_gnd_layer=eff_gnd_l, min_clearance_mil=6.5
            )
            for dp in cset.diff_pairs:
                try:
                    dr_h = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
                    for d_it in dr_h.defects:
                        if d_it.code == "MISSING_RETURN_VIA" and d_it.location_mil is not None:
                            rv = dp_router.place_companion_return_gnd_via(heal_patcher, d_it.location_mil, max_dist_mil=54.0)
                            if rv is not None:
                                repairs.append(f"{dp.pos_net}/{dp.neg_net}: added return GND via @({rv['x']},{rv['y']})")
                    if dr_h.length_skew_mil > dp.max_skew_mil:
                        st_h = tune_diff_pair_length_serpentine(
                            doc, heal_patcher, dp.pos_net, dp.neg_net, max_skew_mil=dp.max_skew_mil, min_clearance_mil=6.5, pair_gap_mil=dp.spacing_mil
                        )
                        if st_h.get("applied"):
                            repairs.append(f"{dp.pos_net}/{dp.neg_net}: serpentine skew {st_h['skew_before_mil']}->{st_h['skew_after_mil']}mil")
                except Exception as exc:
                    _record_warn(f"diff_pair_heal({dp.pos_net}/{dp.neg_net}): {type(exc).__name__}: {exc}")

        # 6. DRC clearance errors (native or offline) -> transactional rip-up & reroute offending non-locked tracks at 7.5mil!
        if auto_heal_drc_clearance and has_drc_clearance:
            prot_line_nets_u = {
                doc.lines[lid_p].net_name.strip().upper()
                for lid_p in prot_lids
                if lid_p in doc.lines and doc.lines[lid_p].net_name
            }
            locked_u = cset.diff_net_names_upper() | protected_u | prot_line_nets_u
            offending_nets: list[str] = []
            for _, _, onet in offline_clr_hits:
                if onet and not is_ground_net_name(onet) and onet.upper() not in locked_u and onet not in offending_nets:
                    offending_nets.append(onet)
            for dx, dy in _extract_native_drc_clearance_points(drc_raw_dict)[:6]:
                pt_d = Point(dx, dy)
                for ln in doc.lines.values():
                    if (
                        ln.net_name
                        and not is_ground_net_name(ln.net_name)
                        and ln.net_name.upper() not in locked_u
                        and ln.net_name not in offending_nets
                        and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(pt_d) < 40.0
                    ):
                        offending_nets.append(ln.net_name)
                        if len(offending_nets) >= 6:
                            break
            if offending_nets:
                drc_router = PhysicsAwareAStarRouter(
                    doc,
                    grid_mil=10.0,
                    routing_layers=(1, 2),
                    ref_gnd_layer=eff_gnd_l,
                    min_clearance_mil=max(7.5, float(min_clearance_mil)),
                    via_hole_mil=12.0,
                    via_dia_mil=22.0,
                )
                for onet in offending_nets[:6]:
                    old_widths = [ln.width for ln in doc.lines.values() if ln.net_name == onet]
                    target_w = min(old_widths) if old_widths else 7.5
                    target_w = max(6.0, min(target_w, 10.0))
                    tx_res = transactional_ripup_and_reroute_net(
                        doc,
                        heal_patcher,
                        drc_router,
                        onet,
                        trace_width_mil=target_w,
                        high_speed=False,
                    )
                    if tx_res["routed"]:
                        repairs.append(f"DRC rip-up & rerouted offending net {onet} at {max(7.5, float(min_clearance_mil))}mil clearance")
                    else:
                        _record_warn(
                            f"drc_reroute_rollback({onet}): reroute failed, restored {tx_res['restored_lines']} line(s) and {tx_res['restored_vias']} via(s)"
                        )

        round_rec["repairs_applied"] = repairs
        if not repairs:
            if cli is not None and native_drc_runs == 0:
                continue
            break
        # Never mutate disk on the terminal round where no subsequent repour/DRC pass can re-validate
        if r_idx >= total_round_cap:
            break

        # Atomically write repaired project & verify zero unauthorized pad-net drift BEFORE promoting over proj_dir
        heal_tmp = proj_dir.parent / f"_{proj_dir.name}_heal_tmp"
        if heal_tmp.exists():
            shutil.rmtree(heal_tmp)
        heal_patcher.write_to_project(heal_tmp)
        cand_pcb = next(heal_tmp.rglob("*.epcb2"), None)
        if cand_pcb is not None:
            round_blast = verify_pad_net_blast_radius(
                initial_pad_snap,
                snapshot_pad_nets(parse_epcb2(cand_pcb)),
                authorized_designators=authorized_pad_net_designators or set(),
                allow_new_designators=False,
            )
            if not round_blast["passed"]:
                shutil.rmtree(heal_tmp, ignore_errors=True)
                blast_rolled_back = True
                blast_violation_detail = round_blast
                _record_warn(f"blast_radius_rollback(round={r_idx}): {round_blast['summary']}")
                round_rec["blast_radius_rolled_back"] = True
                break
        shutil.rmtree(proj_dir)
        shutil.move(str(heal_tmp), str(proj_dir))
        eprj3_path = next(proj_dir.glob("*.eprj3"), None)
        pcb_file = next(proj_dir.rglob("*.epcb2"), None)
        sch_files_all = sorted(proj_dir.rglob("*.esch2"))
        sch_file = sch_files_all[0] if sch_files_all else None
        for sf_it in sch_files_all:
            sanitize_v3_schema_files(sf_it, None)
        sanitize_v3_schema_files(None, pcb_file)

    final_blast = blast_violation_detail or verify_pad_net_blast_radius(
        initial_pad_snap,
        snapshot_pad_nets(doc),
        authorized_designators=authorized_pad_net_designators or set(),
        allow_new_designators=False,
    )
    final_pf_sigs = extract_preflight_signatures(pf_findings)
    sig_diff: dict[str, Any] = {
        "preflight": diff_diagnostic_signatures(first_pf_sigs or final_pf_sigs, final_pf_sigs, kind="PREFLIGHT"),
    }
    if first_drc_sigs is not None and last_drc_sigs is not None:
        sig_diff["native_drc"] = diff_diagnostic_signatures(first_drc_sigs, last_drc_sigs, kind="DRC")

    crit_final = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "CRITICAL")
    warn_final = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "WARNING")
    return {
        "validation": validation,
        "preflight": {
            "critical_count": crit_final,
            "warning_count": warn_final,
            "total_findings": len(pf_findings),
            "top_findings": [
                {
                    "severity": f.get("severity"),
                    "code": f.get("code"),
                    "message": str(f.get("message") or f.get("summary") or "")[:140],
                }
                for f in pf_findings[:12]
            ],
        },
        "diff_pair_audit": diff_pair_audit,
        "audit_warnings": audit_warnings,
        "self_heal_rounds": self_heal_rounds,
        "converged": bool(self_heal_rounds and self_heal_rounds[-1].get("converged")) and (not blast_rolled_back),
        "blast_radius_guard": {**final_blast, "rolled_back": blast_rolled_back},
        "signature_diff": sig_diff,
        "remaining_findings": [
            {
                "severity": f.get("severity"),
                "code": f.get("code"),
                "message": str(f.get("message") or f.get("summary") or "")[:140],
            }
            for f in pf_findings
            if str(f.get("severity")).upper() in ("CRITICAL", "WARNING")
        ],
    }
