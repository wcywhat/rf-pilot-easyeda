"""Full-Pin Bidirectional SCH<->PCB Netlist Consistency Audit (`audit_sch_pcb_parity`).

Independently extracts:
1. Pure cross-page schematic netlist via `build_cross_page_schematic_graph` (isolated `sch_only` mode,
   never merged/backfilled with PCB nets so real discrepancies cannot hide).
2. Pure PCB pin-net map from `PAD_NET` + expanded `PAD` records (`PcbDocument`), resolving
   EasyEDA/Altium comment-style designators via `Unique ID` when needed.

Compares same-designator, same-pin connectivity bidirectionally:
- Named nets (`VCC`, `3V3`, `GND`, `RF_IN`, ...): strict canonical comparison (`strip().upper()`).
- Anonymous / compiler-generated nets (`$1Nxx`, `__LOCAL_*`, ...): connected-component pin-set
  isomorphism `frozenset{(designator, pin), ...}` so harmless compiler renumbering produces zero
  false alarms while any extra, missing, or swapped pin emits `SCH_PCB_NETLIST_MISMATCH` (`CRITICAL`).
"""

from __future__ import annotations

import math
import re
import tempfile
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.geometry import is_ground_net_name
from rf_pilot.eprj3.parser import PcbDocument, pad_belongs_to_comp_id, parse_epcb2
from rf_pilot.eprj3.sch_parser import SchematicDocument, parse_esch2
from .power_isolation_audit import (
    build_sch_multi_label_findings,
    classify_sch_multi_label_groups,
    detect_sch_multi_label_same_wire,
)
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role, is_component_dnp
from .sch_semantic_graph import _is_attrs_dnp, _resolve_inputs, build_cross_page_schematic_graph

RULE_SCH_PCB_NETLIST_MISMATCH = "SCH_PCB_NETLIST_MISMATCH"

_ANON_OR_SYN_NET_RE = re.compile(
    r"^(?:\$\d*N\d+|\$\d+I\d+\\\$?\d*N\d+|__LOCAL_.*|__SCHPAGE_.*|N\$\d+)$",
    re.IGNORECASE,
)
_IC_DES_RE = re.compile(r"^(?:U|IC)\d+", re.IGNORECASE)
_CONN_DES_RE = re.compile(r"^(?:JP|J|P|H|CN|CON|CONN|HDR|SMA|USB|FPC)\d+", re.IGNORECASE)
_MECH_IGNORE_DES_RE = re.compile(r"^(?:MH|FID|TP|TEST)\d*$", re.IGNORECASE)
_MECH_PAD_NAMES = frozenset({"EP", "EPAD", "SHIELD", "MTG", "MH", "MH1", "MH2", "MH3", "MH4", "S1", "S2", "G1", "G2"})
_IC_ROLES = frozenset({"ic", "pmic", "ldo", "dcdc", "opamp", "adc", "dac", "level_shifter", "load_switch"})


def _is_anonymous_net(net_name: str) -> bool:
    s = (net_name or "").strip()
    return bool(s and _ANON_OR_SYN_NET_RE.match(s))


def _canon_named_net(net_name: str) -> str:
    return (net_name or "").strip().upper()


def _pin_sort_key(pin: str) -> tuple[int, int, str]:
    s = str(pin).strip()
    return (0, int(s), s) if s.isdigit() else (1, len(s), s)


def _no_result(project_name: str, status: str) -> dict[str, Any]:
    return {
        "available": False,
        "status": status,
        "project_name": project_name,
        "sch_file_count": 0,
        "page_count": 0,
        "checked_component_count": 0,
        "checked_pin_count": 0,
        "mismatch_count": 0,
        "mismatches": [],
        "ic_and_connector_summary": [],
        "findings": [],
    }


def _mk_finding(
    message: str,
    designators: list[str],
    net_name: str,
    location_mil: tuple[float, float] | None,
    metrics: dict[str, Any],
) -> dict[str, Any]:
    return {
        "code": RULE_SCH_PCB_NETLIST_MISMATCH,
        "severity": "CRITICAL",
        "confidence": "CONFIRMED",
        "category": "sch_pcb_parity",
        "message": message,
        "designators": designators,
        "net_name": net_name,
        "location_mil": location_mil,
        "metrics": metrics,
    }


def _has_real_sch_components(sch_docs: list[SchematicDocument]) -> bool:
    return any(
        not c.is_drawing_frame and not c.is_net_flag and c.designator and "?" not in c.designator
        for sd in sch_docs
        for c in sd.components.values()
    )


def _load_multi_esch_from_zip(
    zip_path: Path,
    *,
    allowed_page_uuids: set[str] | None = None,
) -> list[SchematicDocument]:
    with zipfile.ZipFile(zip_path, "r") as zf:
        names = zf.namelist()
        if any(n.lower().endswith(".epru") for n in names):
            return [parse_esch2(zip_path, allowed_page_uuids=allowed_page_uuids)]
        esch_names = sorted(n for n in names if n.lower().endswith(".esch2"))
        if len(esch_names) <= 1:
            return [parse_esch2(zip_path, allowed_page_uuids=allowed_page_uuids)] if esch_names else []
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            zf.extractall(td_p)
            _, loaded, _ = _resolve_inputs(td_p)
            return loaded


def resolve_parity_sch_docs(
    project_or_doc: str | Path | PcbDocument,
    sch_path: str | Path | None = None,
) -> tuple[PcbDocument | None, list[SchematicDocument], str]:
    """Resolve `(pcb_doc, sch_docs, project_name)` without re-parsing `PCB.epcb2` when a `PcbDocument` is given."""
    pcb_doc: PcbDocument | None = None
    proj_name = "unknown_project"

    if isinstance(project_or_doc, PcbDocument):
        pcb_doc = project_or_doc
        src_p = pcb_doc.source_path
        proj_root = src_p.parent.parent if src_p.parent.name.lower() in ("pcb", "pcb_variants") else src_p.parent
        proj_name = proj_root.name if src_p.parent.name.lower() in ("pcb", "pcb_variants") else src_p.stem
        if sch_path is None:
            suf = src_p.suffix.lower()
            if suf in (".epru", ".epro2") and src_p.is_file():
                allowed_pages = set(pcb_doc.paired_sch_page_uuids) if pcb_doc.paired_sch_page_uuids else None
                try:
                    return pcb_doc, (
                        _load_multi_esch_from_zip(src_p, allowed_page_uuids=allowed_pages)
                        if suf == ".epro2"
                        else [parse_esch2(src_p, allowed_page_uuids=allowed_pages)]
                    ), proj_name
                except (OSError, ValueError, zipfile.BadZipFile):
                    return pcb_doc, [], proj_name
            if not proj_root.is_dir():
                return pcb_doc, [], proj_name
            _, sch_docs, _ = _resolve_inputs(pcb_doc)
            return pcb_doc, sch_docs, proj_name
    else:
        in_p = Path(project_or_doc)
        proj_name = in_p.stem if in_p.is_file() else in_p.name
        if in_p.is_file() and in_p.suffix.lower() == ".epro2" and sch_path is None:
            try:
                pcb_doc = parse_epcb2(in_p)
            except (FileNotFoundError, ValueError, OSError, zipfile.BadZipFile):
                pcb_doc = None
            try:
                sch_docs = _load_multi_esch_from_zip(in_p)
            except (FileNotFoundError, ValueError, OSError, zipfile.BadZipFile):
                sch_docs = []
            return pcb_doc, sch_docs, proj_name
        pcb_doc, auto_sch, proj_name = _resolve_inputs(in_p)
        if sch_path is None:
            return pcb_doc, auto_sch, proj_name

    sp = Path(sch_path)
    if sp.is_file() and sp.suffix.lower() == ".epro2":
        try:
            return pcb_doc, _load_multi_esch_from_zip(sp), proj_name
        except (OSError, ValueError, zipfile.BadZipFile):
            return pcb_doc, [], proj_name
    _, sch_docs, _ = _resolve_inputs(sp)
    return pcb_doc, sch_docs, proj_name


def _extract_pcb_pin_nets(
    pcb_doc: PcbDocument,
    sch_dnp_des: set[str],
    sch_des_set: set[str],
    uid_to_sch_des: dict[str, str],
) -> tuple[dict[str, dict[str, str]], dict[str, str], dict[str, str]]:
    """Return `(pcb_pin_nets, pcb_parts, pcb_roles)` keyed by canonical uppercase designator."""
    comp_pins_raw, _ = _build_comp_net_maps(pcb_doc)
    if pcb_doc.pads:
        b4: dict[str, list[str]] = defaultdict(list)
        b2: dict[str, list[str]] = defaultdict(list)
        short_cids: list[str] = []
        for cid_k in sorted(pcb_doc.components.keys(), key=len, reverse=True):
            if len(cid_k) >= 4:
                b4[cid_k[:4]].append(cid_k)
            elif len(cid_k) >= 2:
                b2[cid_k[:2]].append(cid_k)
            elif cid_k:
                short_cids.append(cid_k)
        for pad in pcb_doc.pads.values():
            if not pad.net_name:
                continue
            pid_s = pad.id
            owner_cid = None
            if len(pid_s) > 4 and pid_s[:4] in b4:
                owner_cid = next((c for c in b4[pid_s[:4]] if pad_belongs_to_comp_id(pid_s, c)), None)
            if owner_cid is None and len(pid_s) > 2 and pid_s[:2] in b2:
                owner_cid = next((c for c in b2[pid_s[:2]] if pad_belongs_to_comp_id(pid_s, c)), None)
            if owner_cid is None and short_cids:
                owner_cid = next((c for c in short_cids if pad_belongs_to_comp_id(pid_s, c)), None)
            if owner_cid is None:
                best_d = 90.0
                for cid_c, comp_c in pcb_doc.components.items():
                    d = math.hypot(pad.center_x - comp_c.x, pad.center_y - comp_c.y)
                    if d < best_d:
                        best_d, owner_cid = d, cid_c
            if owner_cid:
                comp_pins_raw.setdefault(owner_cid, {})[(pad.num or pad.id).strip()] = pad.net_name

    pcb_pin_nets: dict[str, dict[str, str]] = {}
    pcb_parts: dict[str, str] = {}
    pcb_roles: dict[str, str] = {}
    for cid, comp in pcb_doc.components.items():
        des = (comp.designator or cid).strip().upper()
        if des not in sch_des_set:
            uid = str(comp.attrs.get("Unique ID") or "").strip()
            if uid and uid in uid_to_sch_des:
                des = uid_to_sch_des[uid]
        if not des or des in sch_dnp_des or is_component_dnp(comp):
            continue
        pmap = {
            str(k).strip(): str(v).strip()
            for k, v in comp_pins_raw.get(cid, {}).items()
            if str(k).strip() and str(v or "").strip()
        }
        pcb_pin_nets.setdefault(des, {}).update(pmap)
        pcb_parts.setdefault(des, _extract_device_name(comp))
        pcb_roles.setdefault(des, classify_component_role(pcb_doc, cid, comp_pins_raw))
    return pcb_pin_nets, pcb_parts, pcb_roles


def _collect_sch_dnp_and_uids(sch_docs: list[SchematicDocument]) -> tuple[set[str], dict[str, str]]:
    dnp_set: set[str] = set()
    uid_map: dict[str, str] = {}
    for sd in sch_docs:
        for comp in sd.components.values():
            if comp.is_drawing_frame or comp.is_net_flag or not comp.designator or "?" in comp.designator:
                continue
            u = comp.designator.strip().upper()
            m_dot = re.fullmatch(r"([A-Z]+\d+)\.(?:\d+|[A-Z])", u)
            base_u = m_dot.group(1) if m_dot else u
            if comp.unique_id:
                uid_map[comp.unique_id] = base_u
            if _is_attrs_dnp(comp.attrs, comp.designator):
                dnp_set.add(u)
                dnp_set.add(base_u)
    return dnp_set, uid_map


def audit_sch_pcb_parity(
    project_or_doc: str | Path | PcbDocument,
    sch_path: str | Path | None = None,
    *,
    sch_docs: list[SchematicDocument] | None = None,
    sch_graph: Any = None,
) -> dict[str, Any]:
    """Audit full-pin bidirectional netlist parity between schematic and PCB."""
    if sch_docs is not None and isinstance(project_or_doc, PcbDocument):
        pcb_doc = project_or_doc
        proj_name = pcb_doc.source_path.stem
    else:
        pcb_doc, sch_docs, proj_name = resolve_parity_sch_docs(project_or_doc, sch_path=sch_path)
    if pcb_doc is None or not pcb_doc.components:
        return _no_result(proj_name, "no_pcb")
    if not sch_docs or not _has_real_sch_components(sch_docs):
        return _no_result(proj_name, "no_schematic")

    if sch_graph is None:
        sch_graph = build_cross_page_schematic_graph(Path("__sch_only_sentinel__"), sch_docs=sch_docs)
    if not sch_graph.devices:
        return _no_result(proj_name, "no_schematic")

    sch_dnp_des, uid_to_sch_des = _collect_sch_dnp_and_uids(sch_docs)
    pcb_raw_des = {(c.designator or cid).strip().upper() for cid, c in pcb_doc.components.items()}
    sch_pin_nets: dict[str, dict[str, str]] = {}
    sch_parts: dict[str, str] = {}
    sch_roles: dict[str, str] = {}
    sch_known_pins: dict[str, set[str]] = {}
    sch_locs: dict[str, tuple[float, float] | None] = {}
    for raw_des, sdev in sch_graph.devices.items():
        des = raw_des.strip().upper()
        m_alpha = re.fullmatch(r"([A-Z]+\d+)[A-H]", des)
        if m_alpha and des not in pcb_raw_des and m_alpha.group(1) in pcb_raw_des:
            des = m_alpha.group(1)
        bucket = sch_pin_nets.setdefault(des, {})
        for pnum, net in sdev.pin_nets.items():
            pn, nv = str(pnum).strip(), str(net or "").strip()
            if pn and nv:
                bucket[pn] = nv
        sch_known_pins.setdefault(des, set()).update(str(p).strip() for p in sdev.pin_names if str(p).strip())
        sch_parts.setdefault(des, sdev.part_name or sdev.value or des)
        sch_roles.setdefault(des, sdev.role)
        if des not in sch_locs and sdev.location_mil is not None:
            sch_locs[des] = sdev.location_mil

    pcb_pin_nets, pcb_parts, pcb_roles = _extract_pcb_pin_nets(
        pcb_doc, sch_dnp_des, set(sch_pin_nets.keys()), uid_to_sch_des
    )

    def _build_pin_sets(by_des: dict[str, dict[str, str]]) -> tuple[dict[str, set[tuple[str, str]]], dict[str, set[tuple[str, str]]]]:
        named_sets: dict[str, set[tuple[str, str]]] = defaultdict(set)
        anon_sets: dict[str, set[tuple[str, str]]] = defaultdict(set)
        for d, pmap in by_des.items():
            for p, net in pmap.items():
                if _is_anonymous_net(net):
                    anon_sets[net].add((d, p))
                else:
                    named_sets[_canon_named_net(net)].add((d, p))
        return named_sets, anon_sets

    sch_named_sets, sch_anon_sets = _build_pin_sets(sch_pin_nets)
    pcb_named_sets, pcb_anon_sets = _build_pin_sets(pcb_pin_nets)
    multi_label_aliases, multi_label_groups = detect_sch_multi_label_same_wire(sch_docs)
    safe_alias_groups, group_eval = classify_sch_multi_label_groups(multi_label_groups, sch_pin_nets, pcb_pin_nets)
    alias_hits: dict[frozenset[str], list[tuple[str, str, str, str]]] = defaultdict(list)

    mismatches: list[dict[str, Any]] = []
    findings: list[dict[str, Any]] = []
    mismatched_comps: set[str] = set()
    seen_anon_pairs: set[tuple[str, str]] = set()
    checked_pin_count = 0

    all_des = sorted(set(sch_pin_nets) | set(pcb_pin_nets))
    for des in all_des:
        s_map, p_map = sch_pin_nets.get(des, {}), pcb_pin_nets.get(des, {})
        if des not in pcb_pin_nets:
            if _MECH_IGNORE_DES_RE.match(des) or not s_map:
                continue
            mismatched_comps.add(des)
            m_rec = {"kind": "missing_on_pcb", "designator": des, "pin": "", "sch_net": ", ".join(sorted(set(s_map.values()))[:4]), "pcb_net": ""}
            mismatches.append(m_rec)
            findings.append(_mk_finding(f"原理图器件 {des} ({sch_parts.get(des, des)}, {len(s_map)} 个已连引脚) 在 PCB 中缺失！", [des], "", sch_locs.get(des), m_rec))
            continue
        if des not in sch_pin_nets:
            if _MECH_IGNORE_DES_RE.match(des) or not p_map:
                continue
            mismatched_comps.add(des)
            m_rec = {"kind": "missing_on_sch", "designator": des, "pin": "", "sch_net": "", "pcb_net": ", ".join(sorted(set(p_map.values()))[:4])}
            mismatches.append(m_rec)
            findings.append(_mk_finding(f"PCB 器件 {des} ({pcb_parts.get(des, des)}, {len(p_map)} 个已连焊盘) 在原理图中缺失！", [des], "", None, m_rec))
            continue

        for pin in sorted(set(s_map) | set(p_map), key=_pin_sort_key):
            checked_pin_count += 1
            s_net, p_net = s_map.get(pin, ""), p_map.get(pin, "")
            if not s_net and not p_net:
                continue
            if not s_net:
                if pin not in sch_known_pins.get(des, set()) and pin.upper() in _MECH_PAD_NAMES and is_ground_net_name(p_net):
                    continue
                mismatched_comps.add(des)
                m_rec = {"kind": "sch_unconnected_pcb_wired", "designator": des, "pin": pin, "sch_net": "", "pcb_net": p_net}
                mismatches.append(m_rec)
                findings.append(_mk_finding(f"SCH<->PCB 网表不一致：{des}.{pin} 在原理图未连接，但 PCB 焊盘连至 '{p_net}'！", [des], p_net, sch_locs.get(des), m_rec))
                continue
            if not p_net:
                mismatched_comps.add(des)
                m_rec = {"kind": "sch_wired_pcb_unconnected", "designator": des, "pin": pin, "sch_net": s_net, "pcb_net": ""}
                mismatches.append(m_rec)
                findings.append(_mk_finding(f"SCH<->PCB 网表不一致：{des}.{pin} 在原理图连至 '{s_net}'，但 PCB 焊盘悬空未连！", [des], s_net, sch_locs.get(des), m_rec))
                continue

            s_anon, p_anon = _is_anonymous_net(s_net), _is_anonymous_net(p_net)
            if not s_anon and not p_anon:
                s_u, p_u = _canon_named_net(s_net), _canon_named_net(p_net)
                if s_u != p_u:
                    if p_u in multi_label_aliases.get(s_u, ()):
                        gkey = frozenset(multi_label_aliases[s_u])
                        if gkey in safe_alias_groups:
                            alias_hits[gkey].append((des, pin, s_net, p_net))
                            continue
                    mismatched_comps.add(des)
                    m_rec = {"kind": "named_net_mismatch", "designator": des, "pin": pin, "sch_net": s_net, "pcb_net": p_net}
                    mismatches.append(m_rec)
                    findings.append(_mk_finding(f"SCH<->PCB 命名网络冲突：{des}.{pin} 原理图为 '{s_net}'，而 PCB 为 '{p_net}'！", [des], f"{s_net} != {p_net}", sch_locs.get(des), m_rec))
            elif s_anon and p_anon:
                s_set, p_set = sch_anon_sets.get(s_net, set()), pcb_anon_sets.get(p_net, set())
                if s_set != p_set:
                    mismatched_comps.add(des)
                    only_sch = sorted(f"{d}.{p}" for d, p in (s_set - p_set))
                    only_pcb = sorted(f"{d}.{p}" for d, p in (p_set - s_set))
                    m_rec = {"kind": "anonymous_topology_mismatch", "designator": des, "pin": pin, "sch_net": s_net, "pcb_net": p_net, "only_in_sch": only_sch, "only_in_pcb": only_pcb}
                    mismatches.append(m_rec)
                    if (s_net, p_net) not in seen_anon_pairs:
                        seen_anon_pairs.add((s_net, p_net))
                        findings.append(_mk_finding(f"SCH<->PCB 匿名网络拓扑不一致 ({des}.{pin}: SCH '{s_net}' vs PCB '{p_net}')：仅原理图={only_sch or '无'}, 仅PCB={only_pcb or '无'}！", sorted({d for d, _ in (s_set | p_set)})[:10], p_net, sch_locs.get(des), m_rec))
            else:
                mismatched_comps.add(des)
                m_rec = {"kind": "named_vs_anonymous_mismatch", "designator": des, "pin": pin, "sch_net": s_net, "pcb_net": p_net}
                mismatches.append(m_rec)
                findings.append(_mk_finding(f"SCH<->PCB 网络属性冲突：{des}.{pin} 原理图为 '{s_net}'，而 PCB 为 '{p_net}'！", [des], s_net if not s_anon else p_net, sch_locs.get(des), m_rec))

    if multi_label_groups:
        ml_findings, ml_mismatches, ml_bad = build_sch_multi_label_findings(
            multi_label_groups, alias_hits, sch_pin_nets, pcb_pin_nets, group_eval=group_eval,
        )
        findings.extend(ml_findings)
        mismatches.extend(ml_mismatches)
        mismatched_comps.update(ml_bad)

    ic_and_connector_summary: list[dict[str, Any]] = []
    for des in all_des:
        s_role, p_role = sch_roles.get(des, ""), pcb_roles.get(des, "")
        is_ic = bool(_IC_DES_RE.match(des) or s_role in _IC_ROLES or p_role in _IC_ROLES)
        is_conn = bool(_CONN_DES_RE.match(des) or s_role == "connector" or p_role == "connector")
        if not (is_ic or is_conn):
            continue
        s_pins = {k: sch_pin_nets[des][k] for k in sorted(sch_pin_nets.get(des, {}), key=_pin_sort_key)}
        p_pins = {k: pcb_pin_nets[des][k] for k in sorted(pcb_pin_nets.get(des, {}), key=_pin_sort_key)}
        ic_and_connector_summary.append({
            "designator": des,
            "kind": "connector" if (is_conn and not is_ic) else "ic",
            "part": sch_parts.get(des) or pcb_parts.get(des) or des,
            "sch_pins": s_pins,
            "pcb_pins": p_pins,
            "sch_pin_count": len(s_pins),
            "pcb_pin_count": len(p_pins),
            "matched": des not in mismatched_comps,
        })

    return {
        "available": True,
        "status": "matched" if not mismatches else "mismatch",
        "project_name": sch_graph.project_name if sch_graph.project_name != "__sch_only_sentinel__" else proj_name,
        "sch_file_count": sch_graph.sch_file_count,
        "page_count": sch_graph.page_count,
        "checked_component_count": len(all_des),
        "checked_pin_count": checked_pin_count,
        "named_net_count": len(sch_named_sets | pcb_named_sets),
        "anonymous_net_count": len(sch_anon_sets | pcb_anon_sets),
        "mismatch_count": len(mismatches),
        "mismatches": mismatches,
        "ic_and_connector_summary": ic_and_connector_summary,
        "findings": findings,
    }


def check_sch_pcb_parity_for_preflight(
    doc: PcbDocument,
    sch_path: str | Path | None = None,
    *,
    sch_docs: list[SchematicDocument] | None = None,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Thin preflight hook returning `(findings_dicts, compact_parity_summary)`."""
    res = audit_sch_pcb_parity(doc, sch_path=sch_path, sch_docs=sch_docs)
    summary = {
        "available": res["available"],
        "status": res["status"],
        "sch_file_count": res["sch_file_count"],
        "page_count": res["page_count"],
        "checked_component_count": res["checked_component_count"],
        "checked_pin_count": res["checked_pin_count"],
        "mismatch_count": res["mismatch_count"],
        "ic_and_connector_count": len(res["ic_and_connector_summary"]),
        "ic_and_connector_summary": res["ic_and_connector_summary"],
    }
    return list(res["findings"]), summary
