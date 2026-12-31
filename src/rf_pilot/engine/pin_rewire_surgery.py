"""Universal Existing-Component Safe Pin Rewiring Engine (`rewire_component_pins`).

Atomically rewires existing component pin(s) across BOTH Schematic (`.esch2`) and PCB
(`.epcb2`) with zero collateral blast radius:
1. Strict HITL Gate (`not confirmed` or `dry_run`): validates every `(designator, pin)`,
   optional `from_net`, and target `to_net` without mutating any files.
2. Bidirectional Schematic Sync (named nets AND anonymous `$1N*` PCB nets): detaches
   ONLY the target pin's exclusive wire branch/stub without disconnecting sibling pins
   (handles leaf stubs, multi-branch junctions, and pins sitting collinearly inside a
   straight wire); aligns companion schematic wires for anonymous `$1N*` targets so
   `sch_pcb_parity` stays 100% `matched` and `0` new format errors are emitted.
3. PCB Copper Surgery & 45° A* Reroute: prunes ONLY dead-end copper (`LINE`/`ARC`/`VIA`)
   touching rewired pads on `old_net`, automatically reconnects split surviving `old_net`
   islands around moved pads, updates `PAD_NET`, and A*-routes to `to_net`.
4. Atomic `mutation_guard` Verification & Rollback: re-parses patched PCB/SCH and rolls
   back immediately on any unauthorized pad drift, target mismatch, or parity regression.
"""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass
import math
from pathlib import Path
import shutil
import tempfile
from typing import Any

from shapely.geometry import Point

from ..eprj3.geometry import arc_to_geometry, fill_to_geometry, is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import (
    ComponentPrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    find_epcb2_files,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from ..eprj3.sch_parser import (
    SafeEschPatcher,
    SchComponent,
    SchSymbolPin,
    SchWireGroup,
    SchematicDocument,
    _point_on_segment,
    find_esch2_files,
    parse_esch2,
    transform_pin_outward_dir,
)
from .layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher
from .mounting_hole_fixer import _route_npth_bypass_if_split
from .mutation_guard import rollback_project_dir_from_backup, snapshot_pad_nets, verify_pad_net_blast_radius
from .net_split_surgery import ensure_gnd_pads_connected
from .pi_emc import _is_power_net
from .sch_pcb_parity import _is_anonymous_net, audit_sch_pcb_parity
from .sch_symbol_art import pick_clean_stub_path, prune_orphaned_netflags

__all__ = ["PinRewireOp", "apply_pin_rewire_ops", "rewire_component_pins"]


@dataclass(frozen=True)
class PinRewireOp:
    designator: str
    pin: str
    from_net: str = ""
    to_net: str = ""
    new_value: str | None = None
    new_lcsc_id: str | None = None
    new_mpn: str | None = None


def _coerce_op(raw: PinRewireOp | dict[str, Any]) -> PinRewireOp:
    if isinstance(raw, PinRewireOp):
        return raw
    if not isinstance(raw, dict):
        raise TypeError(f"Expected PinRewireOp or dict, got {type(raw).__name__}")
    return PinRewireOp(
        designator=str(raw.get("designator") or "").strip(),
        pin=str(raw.get("pin") or "").strip(),
        from_net=str(raw.get("from_net") or "").strip(),
        to_net=str(raw.get("to_net") or "").strip(),
        new_value=(str(raw["new_value"]).strip() if raw.get("new_value") not in (None, "") else None),
        new_lcsc_id=(str(raw["new_lcsc_id"]).strip() if raw.get("new_lcsc_id") not in (None, "") else None),
        new_mpn=(str(raw["new_mpn"]).strip() if raw.get("new_mpn") not in (None, "") else None),
    )


def _resolve_project_files(project_path: str | Path) -> tuple[Path, Path, list[Path]]:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() == ".eprj3":
        p = p.parent
    epcb = find_epcb2_files(p)[0]
    root = p if p.is_dir() else (epcb.parent.parent if epcb.parent.name.lower() == "pcb" else epcb.parent)
    try:
        sch_paths = list(find_esch2_files(root))
    except FileNotFoundError:
        sch_paths = []
    return root, epcb, sch_paths


def _find_comp(doc: PcbDocument, designator: str) -> ComponentPrimitive | None:
    u = designator.strip().upper()
    return next((c for c in doc.components.values() if (c.designator or "").strip().upper() == u), None)


def _find_pad(doc: PcbDocument, comp_id: str, pin: str) -> PadPrimitive | None:
    p_s = str(pin).strip()
    return next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp_id) and str(p.num).strip() == p_s), None)


def _collect_existing_pcb_nets(doc: PcbDocument) -> dict[str, str]:
    nets: dict[str, str] = {}
    for coll in (doc.pads.values(), doc.lines.values(), doc.arcs.values(), doc.vias.values(), doc.pours.values()):
        for obj in coll:
            n = (getattr(obj, "net_name", "") or "").strip()
            if n:
                nets.setdefault(n.upper(), n)
    for n in doc.net_types:
        if n and n.strip():
            nets.setdefault(n.strip().upper(), n.strip())
    return nets


def _pcb_pins_on_net(doc: PcbDocument, net_upper: str) -> list[tuple[str, str]]:
    out: list[tuple[str, str]] = []
    for p in doc.pads.values():
        if (p.net_name or "").strip().upper() != net_upper:
            continue
        owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
        if owner is not None and owner.designator:
            out.append((owner.designator.strip(), str(p.num).strip()))
    return sorted(set(out))


def _normalize_sch_docs(
    sch_docs: SchematicDocument | list[SchematicDocument] | tuple[SchematicDocument, ...] | None,
) -> list[SchematicDocument]:
    if sch_docs is None:
        return []
    if isinstance(sch_docs, SchematicDocument):
        return [sch_docs]
    return [sd for sd in sch_docs if sd is not None]


def _normalize_sch_patchers(
    sch_patchers: SafeEschPatcher | list[SafeEschPatcher] | tuple[SafeEschPatcher, ...] | None,
) -> list[SafeEschPatcher]:
    if sch_patchers is None:
        return []
    if isinstance(sch_patchers, SafeEschPatcher):
        return [sch_patchers]
    return [sp for sp in sch_patchers if sp is not None]


def _validate_operations(
    doc: PcbDocument,
    sch_docs: SchematicDocument | list[SchematicDocument] | None,
    raw_ops: list[PinRewireOp | dict[str, Any]],
) -> tuple[list[dict[str, Any]], list[str]]:
    if not raw_ops:
        return [], ["No pin rewire operations supplied."]
    sdocs = _normalize_sch_docs(sch_docs)
    existing_nets = _collect_existing_pcb_nets(doc)
    ops = [_coerce_op(r) for r in raw_ops]
    moving_keys = {(op.designator.upper(), str(op.pin)) for op in ops if op.designator and op.pin}

    resolved: list[dict[str, Any]] = []
    errors: list[str] = []
    seen_targets: set[tuple[str, str]] = set()
    for idx, op in enumerate(ops):
        if not op.designator or not op.pin:
            errors.append(f"op[{idx}]: designator and pin are required.")
            continue
        if not op.to_net:
            errors.append(f"op[{idx}] ({op.designator}.{op.pin}): to_net is required.")
            continue
        key = (op.designator.upper(), str(op.pin))
        if key in seen_targets:
            errors.append(f"op[{idx}]: duplicate operation for pin {op.designator}.{op.pin}.")
            continue
        seen_targets.add(key)

        comp = _find_comp(doc, op.designator)
        if comp is None:
            errors.append(f"op[{idx}]: component '{op.designator}' not found on PCB.")
            continue
        pad = _find_pad(doc, comp.id, op.pin)
        if pad is None:
            errors.append(f"op[{idx}]: pad '{op.pin}' not found on PCB component '{comp.designator}'.")
            continue

        cur_net = (pad.net_name or "").strip()
        if op.from_net and cur_net.upper() != op.from_net.strip().upper():
            errors.append(f"op[{idx}] ({comp.designator}.{op.pin}): expected from_net={op.from_net!r}, got {cur_net!r}.")
            continue

        to_u = op.to_net.strip().upper()
        canon_to = existing_nets.get(to_u)
        if canon_to is None:
            errors.append(f"op[{idx}] ({comp.designator}.{op.pin}): target net {op.to_net!r} does not exist on PCB.")
            continue
        sch_idx: int | None = None
        if sdocs:
            for s_i, sd in enumerate(sdocs):
                _, p_obj, tip = _find_sch_pin_owner(sd, comp.designator, str(op.pin))
                if p_obj is not None and tip is not None:
                    sch_idx = s_i
                    break
            if sch_idx is None:
                errors.append(f"op[{idx}]: component pin '{comp.designator}.{op.pin}' not found in schematic.")
                continue

        comp_pins = [pair for pair in _pcb_pins_on_net(doc, to_u) if (pair[0].upper(), pair[1]) not in moving_keys]
        resolved.append({
            "op": op, "comp": comp, "pad": pad, "designator": comp.designator, "pin": str(op.pin),
            "actual_from_net": cur_net, "canonical_to_net": canon_to, "to_is_anonymous": _is_anonymous_net(canon_to),
            "companion_pins": comp_pins, "no_op_net": cur_net.upper() == canon_to.upper(), "sch_index": sch_idx,
        })
    return resolved, errors


def _find_sch_pin_owner(
    sch_doc: SchematicDocument, designator: str, pin: str
) -> tuple[SchComponent | None, SchSymbolPin | None, tuple[float, float] | None]:
    for cand in sch_doc.get_components_by_id_or_des(designator):
        pobj, tip = sch_doc.get_component_pin_info(cand.id, str(pin))
        if pobj is not None and tip is not None:
            return cand, pobj, tip
    return None, None, None


def _ensure_companion_sch_net_labeled(
    sch_patchers: SafeEschPatcher | list[SafeEschPatcher], target_net: str, companion_pins: list[tuple[str, str]]
) -> str:
    """Ensure companion pins on an anonymous PCB net share a concrete schematic wire label matching `target_net`."""
    sp_list = _normalize_sch_patchers(sch_patchers)
    if not companion_pins or not sp_list:
        return target_net
    companion_wires: list[tuple[SafeEschPatcher, SchWireGroup]] = []
    seen_wids: set[tuple[int, str]] = set()
    first_owner: tuple[SafeEschPatcher, SchComponent, SchSymbolPin, tuple[float, float]] | None = None
    for cdes, cpin in companion_pins:
        for sp_i, sp in enumerate(sp_list):
            sdoc = sp.doc
            comp_c, pobj_c, tip_c = _find_sch_pin_owner(sdoc, cdes, cpin)
            if comp_c is None or tip_c is None:
                continue
            if first_owner is None and pobj_c is not None:
                first_owner = (sp, comp_c, pobj_c, tip_c)
            pid_c = comp_c.page_uuid or sp._default_page_uuid
            for wg in sdoc.wires.values():
                if pid_c and wg.page_uuid and wg.page_uuid != pid_c:
                    continue
                if any(_point_on_segment(tip_c[0], tip_c[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments):
                    if (sp_i, wg.id) not in seen_wids:
                        seen_wids.add((sp_i, wg.id))
                        companion_wires.append((sp, wg))
            break

    eff_net = next((wg.net_name.strip() for _, wg in companion_wires if (wg.net_name or "").strip()), "") or target_net
    for sp, wg in companion_wires:
        if (wg.net_name or "").strip().upper() != eff_net.strip().upper():
            sp.rename_wire_or_netflag(wg.id, eff_net)

    if not companion_wires and first_owner is not None:
        sp, comp_c, pobj_c, tip_c = first_owner
        pid_c = comp_c.page_uuid or sp._default_page_uuid
        odx, ody = transform_pin_outward_dir(pobj_c, comp_c.rotation, comp_c.is_mirror, y_axis_up=comp_c.y_axis_up)
        stub_pts = pick_clean_stub_path(sp.doc, tip_c[0], tip_c[1], odx, ody, comp_c.id, pobj_c.pin_id, pid_c, net_name=eff_net, allow_l_stub=True)
        if stub_pts is not None:
            sp.add_wire(stub_pts, net_name=eff_net, page_uuid=pid_c)
        else:
            sp._set_pin_net_override(comp_c, pobj_c, eff_net, pid_c)
    return eff_net


def _group_segments_into_islands(
    segs: list[tuple[tuple[float, float], tuple[float, float]]],
) -> list[list[tuple[tuple[float, float], tuple[float, float]]]]:
    n = len(segs)
    if n == 0:
        return []
    parent = list(range(n))

    def _find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for i in range(n):
        a0, a1 = segs[i]
        for j in range(i + 1, n):
            b0, b1 = segs[j]
            if any(_point_on_segment(px, py, b0[0], b0[1], b1[0], b1[1], tol=0.6) for px, py in (a0, a1)) or any(
                _point_on_segment(qx, qy, a0[0], a0[1], a1[0], a1[1], tol=0.6) for qx, qy in (b0, b1)
            ):
                parent[_find(i)] = _find(j)

    groups: dict[int, list[tuple[tuple[float, float], tuple[float, float]]]] = defaultdict(list)
    for i in range(n):
        groups[_find(i)].append(segs[i])
    return list(groups.values())


def _detach_pin_from_sch_wires(
    sch_patcher: SafeEschPatcher,
    comp: SchComponent,
    pin_obj: SchSymbolPin,
    tip: tuple[float, float],
    old_net: str,
) -> dict[str, Any]:
    """Detach ONLY `(comp, pin_obj)` at `tip` from existing schematic wires/NetFlags, keeping sibling pins intact."""
    sdoc = sch_patcher.doc
    pid = comp.page_uuid or sch_patcher._default_page_uuid
    px, py = tip
    sch_patcher.clear_pin_no_connect(comp.id, pin_obj.pin_id, tip, pid)
    if pin_obj.pin_id in comp.pin_attrs and "NET" in comp.pin_attrs[pin_obj.pin_id]:
        aid_old, _, _ = comp.pin_attrs[pin_obj.pin_id].pop("NET")
        sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid_old, sch_patcher._alloc_ticket(pid), None), pid)

    touching_wgs = [
        wg for wg in list(sdoc.wires.values())
        if (not pid or not wg.page_uuid or wg.page_uuid == pid)
        and any(_point_on_segment(px, py, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments)
    ]
    deleted_wires: list[str] = []
    rebuilt_wires: list[str] = []

    if not touching_wgs:
        direct_hits = sch_patcher._find_other_pins_at(px, py, comp.id, pin_obj.pin_id, pid, tol=0.6)
        direct_nfs = [h[0] for h in direct_hits if h[0].is_net_flag]
        direct_elec = [h for h in direct_hits if not h[0].is_net_flag]
        if direct_nfs and not direct_elec:
            for nf in direct_nfs:
                if not sch_patcher._netflag_used_by_other_wires(nf, "", pid):
                    sch_patcher.delete_component(nf.id)
        return {"deleted_wires": deleted_wires, "rebuilt_wires": rebuilt_wires, "direct_abutment": bool(direct_elec)}

    multi_wg_at_tip = len(touching_wgs) >= 2
    shared_bridge_net = (
        next(((w.net_name or w.resolved_net or "").strip() for w in touching_wgs if (w.net_name or w.resolved_net or "").strip()), "")
        or old_net.strip()
        or (f"$DETACH_{touching_wgs[0].id[:8]}" if multi_wg_at_tip else "")
    )

    def _dedup_pts(pts: list[tuple[float, float]], tol_d: float = 0.6) -> list[tuple[float, float]]:
        out_p: list[tuple[float, float]] = []
        for qx, qy in pts:
            if not any(math.hypot(qx - ex, qy - ey) <= tol_d for ex, ey in out_p):
                out_p.append((qx, qy))
        return out_p

    for wg in touching_wgs:
        if wg.id not in sdoc.wires:
            continue
        old_wire_net = (wg.resolved_net or wg.net_name or old_net or shared_bridge_net).strip()
        orig_explicit_label = (wg.net_name or "").strip()

        sib_elec: list[tuple[SchComponent, SchSymbolPin | None, tuple[float, float]]] = []
        sib_nfs: list[SchComponent] = []
        seen_sib: set[tuple[str, str]] = set()
        seen_nf: set[str] = set()
        for seg in wg.segments:
            for h_comp, h_pin, h_pt in sch_patcher._find_other_pins_on_segment(seg, comp.id, pin_obj.pin_id, pid, tol=0.6):
                if h_comp.is_net_flag:
                    if h_comp.id not in seen_nf:
                        seen_nf.add(h_comp.id)
                        sib_nfs.append(h_comp)
                else:
                    sk = (h_comp.id, h_pin.pin_id if h_pin else "")
                    if sk not in seen_sib:
                        seen_sib.add(sk)
                        sib_elec.append((h_comp, h_pin, h_pt))

        # Collect ALL contact points where OTHER WIRE groups touch `wg` so T-junction bridges stay intact!
        other_wg_contacts: list[tuple[float, float]] = []
        for owg in sdoc.wires.values():
            if owg.id == wg.id or (pid and owg.page_uuid and owg.page_uuid != pid):
                continue
            for seg in wg.segments:
                s0, s1 = (seg.start_x, seg.start_y), (seg.end_x, seg.end_y)
                for oseg in owg.segments:
                    o0, o1 = (oseg.start_x, oseg.start_y), (oseg.end_x, oseg.end_y)
                    for q in (o0, o1):
                        if _point_on_segment(q[0], q[1], s0[0], s0[1], s1[0], s1[1], tol=0.6):
                            other_wg_contacts.append(q)
                    for q in (s0, s1):
                        if _point_on_segment(q[0], q[1], o0[0], o0[1], o1[0], o1[1], tol=0.6):
                            other_wg_contacts.append(q)
        other_wg_contacts = _dedup_pts(other_wg_contacts)

        nf_anchor_pts = [
            pt for nf in sib_nfs for pt in (list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)])
        ]
        strong_all_anchors = _dedup_pts([pt for _, _, pt in sib_elec] + nf_anchor_pts + other_wg_contacts)

        kept_segs: list[tuple[tuple[float, float], tuple[float, float]]] = []
        for s_idx, seg in enumerate(wg.segments):
            p0, p1 = (seg.start_x, seg.start_y), (seg.end_x, seg.end_y)
            if not _point_on_segment(px, py, p0[0], p0[1], p1[0], p1[1], tol=0.6):
                kept_segs.append((p0, p1))
                continue
            d0, d1 = math.hypot(px - p0[0], py - p0[1]), math.hypot(px - p1[0], py - p1[1])
            seg_strong = [
                pt for pt in strong_all_anchors
                if math.hypot(pt[0] - px, pt[1] - py) > 0.6 and _point_on_segment(pt[0], pt[1], p0[0], p0[1], p1[0], p1[1], tol=0.6)
            ]
            seg_same_wg: list[tuple[float, float]] = []
            for j_idx, oseg in enumerate(wg.segments):
                if j_idx == s_idx:
                    continue
                for q in ((oseg.start_x, oseg.start_y), (oseg.end_x, oseg.end_y)):
                    if math.hypot(q[0] - px, q[1] - py) > 0.6 and _point_on_segment(q[0], q[1], p0[0], p0[1], p1[0], p1[1], tol=0.6):
                        seg_same_wg.append(q)
                for q in (p0, p1):
                    if math.hypot(q[0] - px, q[1] - py) > 0.6 and _point_on_segment(q[0], q[1], oseg.start_x, oseg.start_y, oseg.end_x, oseg.end_y, tol=0.6):
                        seg_same_wg.append(q)
            seg_all_surv = _dedup_pts(seg_strong + seg_same_wg)

            if d0 > 0.6 and d1 > 0.6:
                for end_pt, dist_e in ((p0, d0), (p1, d1)):
                    if dist_e < 3.0:
                        continue
                    half_dists = [
                        math.hypot(a[0] - px, a[1] - py)
                        for a in seg_all_surv
                        if _point_on_segment(a[0], a[1], px, py, end_pt[0], end_pt[1], tol=0.6)
                    ]
                    min_d = min(half_dists) if half_dists else dist_e
                    backoff = min(10.0, max(2.0, 0.35 * min_d)) if min_d > 2.5 else max(1.0, 0.5 * min_d)
                    if backoff < dist_e - 1.5:
                        ux, uy = (end_pt[0] - px) / dist_e, (end_pt[1] - py) / dist_e
                        cut_pt = (round(px + ux * backoff, 4), round(py + uy * backoff, 4))
                        if math.hypot(end_pt[0] - cut_pt[0], end_pt[1] - cut_pt[1]) >= 1.5:
                            kept_segs.append((end_pt, cut_pt))
            else:
                end_pt, dist_e = (p1, d1) if d0 <= 0.6 else (p0, d0)
                if dist_e >= 3.0 and seg_all_surv:
                    has_interior_strong = any(math.hypot(a[0] - px, a[1] - py) < dist_e - 0.6 for a in seg_strong)
                    has_multi_anchors = len(seg_all_surv) >= 2
                    keep_backed_off = (
                        has_multi_anchors
                        or has_interior_strong
                        or (multi_wg_at_tip and bool(seg_all_surv))
                        or (bool(orig_explicit_label) and bool(seg_strong))
                        or (bool(seg_strong) and not seg_same_wg)
                    )
                    if keep_backed_off:
                        min_d = min(math.hypot(a[0] - px, a[1] - py) for a in seg_all_surv)
                        backoff = min(10.0, max(2.0, 0.35 * min_d)) if min_d > 2.5 else max(1.0, 0.5 * min_d)
                        if backoff < dist_e - 1.5:
                            ux, uy = (end_pt[0] - px) / dist_e, (end_pt[1] - py) / dist_e
                            cut_pt = (round(px + ux * backoff, 4), round(py + uy * backoff, 4))
                            if math.hypot(end_pt[0] - cut_pt[0], end_pt[1] - cut_pt[1]) >= 1.5:
                                kept_segs.append((cut_pt, end_pt))

        anchor_pts = [pt for pt in strong_all_anchors if math.hypot(pt[0] - px, pt[1] - py) > 0.6]

        def _pt_anchored(q: tuple[float, float], skip_i: int) -> bool:
            if any(math.hypot(q[0] - ax, q[1] - ay) <= 0.6 for ax, ay in anchor_pts):
                return True
            return any(j != skip_i and _point_on_segment(q[0], q[1], b0[0], b0[1], b1[0], b1[1], tol=0.6) for j, (b0, b1) in enumerate(kept_segs))

        changed = True
        while changed and kept_segs:
            changed = False
            for idx_k in range(len(kept_segs) - 1, -1, -1):
                k0, k1 = kept_segs[idx_k]
                a0_ok, a1_ok = _pt_anchored(k0, idx_k), _pt_anchored(k1, idx_k)
                if not a0_ok and not a1_ok:
                    kept_segs.pop(idx_k)
                    changed = True
                elif not orig_explicit_label and not multi_wg_at_tip and (not a0_ok or not a1_ok):
                    if not any(_point_on_segment(ax, ay, k0[0], k0[1], k1[0], k1[1], tol=0.6) for ax, ay in anchor_pts):
                        kept_segs.pop(idx_k)
                        changed = True

        # Tombstone all non-NET child ATTRs of `wg.id` too so lceda-pro REF_DANGLING stays 0
        pinfo_w = sdoc.pages.get(pid)
        if pinfo_w is not None:
            for rkey, rec in list(pinfo_w.compacted_records.items()):
                if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("parentId") or "") == wg.id:
                    if rec.rec_id != wg.net_attr_id:
                        sch_patcher._queue_line(sch_patcher._format_record("ATTR", rec.rec_id, sch_patcher._alloc_ticket(pid), None), pid)
                    pinfo_w.compacted_records.pop(rkey, None)
        sch_patcher.delete_wire(wg.id)
        deleted_wires.append(wg.id)

        islands = _group_segments_into_islands(kept_segs)
        stranded_sibs = [
            (sc, sp, spt) for sc, sp, spt in sib_elec
            if not any(_point_on_segment(spt[0], spt[1], s0[0], s0[1], s1[0], s1[1], tol=0.6) for s0, s1 in kept_segs)
        ]
        need_label = bool(orig_explicit_label) or multi_wg_at_tip or len(islands) > 1 or bool(stranded_sibs)
        if not need_label and islands and sib_nfs:
            if not any(_point_on_segment(nx, ny, s0[0], s0[1], s1[0], s1[1], tol=0.6) for nx, ny in nf_anchor_pts for s0, s1 in islands[0]):
                need_label = True

        fallback_lbl = old_wire_net or (f"$DETACH_{wg.id[:8]}" if (len(islands) > 1 or multi_wg_at_tip) else "")
        label_surv = (orig_explicit_label or fallback_lbl) if need_label else ""
        for isl in islands:
            best_i = max(range(len(isl)), key=lambda i: math.hypot(isl[i][1][0] - isl[i][0][0], isl[i][1][1] - isl[i][0][1]))
            for idx_e, (e0, e1) in enumerate(isl):
                wid_new = sch_patcher.add_wire([e0, e1], net_name=(label_surv if idx_e == best_i else ""), page_uuid=pid, snap_grid=False)
                if wid_new in sdoc.wires and old_wire_net:
                    sdoc.wires[wid_new].resolved_net = old_wire_net
                rebuilt_wires.append(wid_new)

        for sc, sp, spt in stranded_sibs:
            if not old_wire_net or sdoc.resolve_net_at_point(spt[0], spt[1], page_uuid=pid).strip().upper() == old_wire_net.upper():
                continue
            sdx, sdy = transform_pin_outward_dir(sp, sc.rotation, sc.is_mirror, y_axis_up=sc.y_axis_up) if sp is not None else (1.0, 0.0)
            cand_end = (round(spt[0] + sdx * 10.0, 4), round(spt[1] + sdy * 10.0, 4))
            if math.hypot(cand_end[0] - px, cand_end[1] - py) >= 4.5 and not _point_on_segment(px, py, spt[0], spt[1], cand_end[0], cand_end[1], tol=1.0):
                stub_pts: list[tuple[float, float]] | None = [spt, cand_end]
            else:
                stub_pts = pick_clean_stub_path(sdoc, spt[0], spt[1], sdx, sdy, sc.id, sp.pin_id if sp else "", pid, net_name=old_wire_net, allow_l_stub=True)
            if stub_pts is not None:
                rebuilt_wires.append(sch_patcher.add_wire(stub_pts, net_name=old_wire_net, page_uuid=pid, snap_grid=False))
            elif sp is not None:
                sch_patcher._set_pin_net_override(sc, sp, old_wire_net, pid)

        if sib_nfs:
            prune_orphaned_netflags(sch_patcher, [nf.id for nf in sib_nfs], migrated_pts=[(px, py)], old_net_u=old_wire_net.upper())

    return {"deleted_wires": deleted_wires, "rebuilt_wires": rebuilt_wires, "direct_abutment": False}


def _attach_pin_to_sch_net(
    sch_patcher: SafeEschPatcher,
    comp: SchComponent,
    pin_obj: SchSymbolPin,
    tip: tuple[float, float],
    target_net: str,
    *,
    direct_abutment: bool = False,
) -> dict[str, Any]:
    sdoc, pid = sch_patcher.doc, (comp.page_uuid or sch_patcher._default_page_uuid)
    px, py = tip
    if direct_abutment:
        return {"method": "pin_attr_override", "attr_id": sch_patcher._set_pin_net_override(comp, pin_obj, target_net, pid), "wire_id": ""}

    odx, ody = transform_pin_outward_dir(pin_obj, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
    stub_pts = pick_clean_stub_path(sdoc, px, py, odx, ody, comp.id, pin_obj.pin_id, pid, net_name=target_net, allow_l_stub=True)
    if stub_pts is None:
        for dx, dy in ((odx, ody), (-ody, odx), (ody, -odx), (-odx, -ody)):
            if abs(dx) < 1e-6 and abs(dy) < 1e-6:
                continue
            ep = (round(px + dx * 10.0, 4), round(py + dy * 10.0, 4))
            if not sch_patcher._find_other_pins_at(ep[0], ep[1], comp.id, pin_obj.pin_id, pid, tol=1.5):
                stub_pts = [(px, py), ep]
                break
    if stub_pts is None:
        return {"method": "pin_attr_override", "attr_id": sch_patcher._set_pin_net_override(comp, pin_obj, target_net, pid), "wire_id": ""}

    wid = sch_patcher.add_wire(stub_pts, net_name=target_net, page_uuid=pid, snap_grid=False)
    wg = sdoc.wires.get(wid)
    end_pt = (wg.segments[-1].end_x, wg.segments[-1].end_y) if (wg and wg.segments) else stub_pts[-1]
    prev_pt = (wg.segments[-1].start_x, wg.segments[-1].start_y) if (wg and wg.segments) else stub_pts[-2]

    added_flag = False
    is_gnd = is_ground_net_name(target_net)
    has_existing_nf = any(c.is_net_flag and (c.global_net_name or "").strip().upper() == target_net.strip().upper() for c in sdoc.components.values())
    if (is_gnd or (has_existing_nf and not _is_anonymous_net(target_net))) and not sch_patcher._find_other_pins_at(end_pt[0], end_pt[1], comp.id, pin_obj.pin_id, pid, tol=1.0):
        sdx, sdy = end_pt[0] - prev_pt[0], end_pt[1] - prev_pt[1]
        ldir = "left" if (abs(sdx) >= abs(sdy) and sdx < -1.0) else ("right" if (abs(sdx) >= abs(sdy) and sdx > 1.0) else "auto")
        sch_patcher.add_power_rail_flag(end_pt[0], end_pt[1], target_net, is_gnd=is_gnd, page_uuid=pid, snap_to_grid=False, label_dir=ldir)
        added_flag = True
    return {"method": "stub_wire", "wire_id": wid, "added_net_flag": added_flag}


def _prune_old_net_copper_at_pads(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, old_net: str, moved_pads: list[PadPrimitive]
) -> dict[str, Any]:
    """Remove ONLY copper traces/arcs/vias on `old_net` touching `moved_pads` and dead-end tails exclusively serving them."""
    old_u = old_net.strip().upper()
    if not old_u or not moved_pads:
        return {"deleted_lines": 0, "deleted_arcs": 0, "deleted_vias": 0, "surviving_split": False}

    moved_ids = {p.id for p in moved_pads}
    keep_pads = [p for p in doc.pads.values() if (p.net_name or "").strip().upper() == old_u and p.id not in moved_ids]
    net_lines = [ln for ln in doc.lines.values() if (ln.net_name or "").strip().upper() == old_u]
    net_arcs = [ar for ar in doc.arcs.values() if (ar.net_name or "").strip().upper() == old_u]
    net_vias = [v for v in doc.vias.values() if (v.net_name or "").strip().upper() == old_u]
    if not (net_lines or net_arcs or net_vias):
        return {"deleted_lines": 0, "deleted_arcs": 0, "deleted_vias": 0, "surviving_split": False}

    tol = 1.5
    nodes: dict[tuple[str, str], tuple[int | None, Any]] = {}
    for p in moved_pads:
        nodes[("pad_moved", p.id)] = (None if p.layer_id == 12 else p.layer_id, pad_to_geometry(p).buffer(tol))
    for p in keep_pads:
        nodes[("pad_keep", p.id)] = (None if p.layer_id == 12 else p.layer_id, pad_to_geometry(p).buffer(tol))
    for ln in net_lines:
        nodes[("line", ln.id)] = (ln.layer_id, line_to_geometry(ln).buffer(tol))
    for ar in net_arcs:
        nodes[("arc", ar.id)] = (ar.layer_id, arc_to_geometry(ar).buffer(tol))
    for v in net_vias:
        nodes[("via", v.id)] = (None, Point(v.center_x, v.center_y).buffer(0.5 * v.via_diameter + tol))
    for pr in doc.pours.values():
        if (pr.net_name or "").strip().upper() == old_u:
            pg = parse_complex_polygon(pr.path)
            if pg is not None and not pg.is_empty:
                nodes[("pour", pr.id)] = (pr.layer_id, pg)
    for fl in doc.fills.values():
        if (fl.net_name or "").strip().upper() == old_u and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                nodes[("pour", f"fill_{fl.id}")] = (fl.layer_id, fg)

    adj: dict[tuple[str, str], set[tuple[str, str]]] = defaultdict(set)
    keys = list(nodes.keys())
    for i in range(len(keys)):
        ki, (li, gi) = keys[i], nodes[keys[i]]
        for j in range(i + 1, len(keys)):
            kj, (lj, gj) = keys[j], nodes[keys[j]]
            if (li is None or lj is None or li == lj) and gi.intersects(gj):
                adj[ki].add(kj)
                adj[kj].add(ki)

    # Restrict peeling STRICTLY to the connected frontier reachable from moved_pads (never touch unrelated fanout vias!)
    to_remove: set[tuple[str, str]] = {nb for p in moved_pads for nb in adj.get(("pad_moved", p.id), ()) if nb[0] in ("line", "arc", "via")}
    frontier: deque[tuple[str, str]] = deque(
        nb for rm in to_remove for nb in adj.get(rm, ()) if nb[0] in ("line", "arc", "via") and nb not in to_remove
    )
    while frontier:
        nk = frontier.popleft()
        if nk in to_remove or nk[0] not in ("line", "arc", "via"):
            continue
        live_nbs = [nb for nb in adj.get(nk, ()) if nb not in to_remove and nb[0] != "pad_moved"]
        # Anchor any copper/via touching a surviving pad OR >= 1 same-net pour (for ANY net, not GND-only!)
        if any(nb[0] in ("pad_keep", "pour") for nb in live_nbs):
            continue
        if len(live_nbs) <= 1:
            to_remove.add(nk)
            for nb in live_nbs:
                if nb[0] in ("line", "arc", "via") and nb not in to_remove:
                    frontier.append(nb)

    del_l = del_a = del_v = 0
    for kind, rid in to_remove:
        if kind == "line" and rid in doc.lines:
            patcher.delete_line(rid)
            doc.lines.pop(rid, None)
            del_l += 1
        elif kind == "arc" and rid in doc.arcs:
            patcher.delete_arc(rid)
            doc.arcs.pop(rid, None)
            del_a += 1
        elif kind == "via" and rid in doc.vias:
            patcher.delete_via(rid)
            doc.vias.pop(rid, None)
            del_v += 1

    surviving_split = False
    if len(keep_pads) >= 2:
        rem_nodes = {k for k in nodes if k not in to_remove and k[0] != "pad_moved"}
        start_k = ("pad_keep", keep_pads[0].id)
        seen, q = {start_k}, deque([start_k])
        while q:
            cur = q.popleft()
            for nb in adj.get(cur, ()):
                if nb in rem_nodes and nb not in seen:
                    seen.add(nb)
                    q.append(nb)
        surviving_split = any(("pad_keep", kp.id) not in seen for kp in keep_pads)
    return {"deleted_lines": del_l, "deleted_arcs": del_a, "deleted_vias": del_v, "surviving_split": surviving_split}


def _route_pad_to_existing_net(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, pad: PadPrimitive, target_net: str, *, trace_width_mil: float | None = None
) -> bool:
    if is_ground_net_name(target_net):
        owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(pad.id, c.id)), None)
        ensure_gnd_pads_connected(doc, patcher, gnd_net=target_net, comp_ids=[owner.id] if owner else None)
        return True

    tgt_u, pad_lid = target_net.strip().upper(), (1 if pad.layer_id in (1, 12) else 2)
    w_mil = float(trace_width_mil) if trace_width_mil is not None else (10.0 if _is_power_net(target_net) else 8.0)
    anchors = [
        (op.center_x, op.center_y, pad_lid if op.layer_id == 12 else (1 if op.layer_id == 1 else 2))
        for op in doc.pads.values() if op.id != pad.id and (op.net_name or "").strip().upper() == tgt_u
    ] + [
        (v.center_x, v.center_y, pad_lid) for v in doc.vias.values() if (v.net_name or "").strip().upper() == tgt_u
    ] + [
        pt for ln in doc.lines.values() if (ln.net_name or "").strip().upper() == tgt_u and ln.layer_id in (1, 2)
        for pt in ((ln.start_x, ln.start_y, ln.layer_id), (ln.end_x, ln.end_y, ln.layer_id))
    ]
    if not anchors:
        return True

    anchors.sort(key=lambda t: math.hypot(t[0] - pad.center_x, t[1] - pad.center_y))
    inner_gnd = next((l for l in (doc.copper_layer_ids() or [1, 2]) if l not in (1, 2)), None)
    for grid_m, clr_m, max_exp in ((10.0, 6.5, 160000), (5.0, 6.0, 260000)):
        router = PhysicsAwareAStarRouter(doc, grid_mil=grid_m, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=clr_m, outline_clearance_mil=15.0)
        for tx, ty, tl in anchors[:8]:
            if math.hypot(tx - pad.center_x, ty - pad.center_y) < 1.0:
                return True
            rr = router.route_two_points(target_net, (pad.center_x, pad.center_y), pad_lid, (tx, ty), tl, trace_width_mil=w_mil, allow_vias=True, max_expansions=max_exp)
            if rr.get("routed"):
                commit_route_to_doc_and_patcher(doc, patcher, rr, chamfer_90=True)
                return True
        if router.route_net_steiner(target_net, patcher, trace_width_mil=w_mil, high_speed=False, max_expansions=max_exp).get("routed"):
            return True
    return False


def apply_pin_rewire_ops(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | list[SafeEschPatcher] | None,
    operations: list[PinRewireOp | dict[str, Any]],
    *,
    trace_width_mil: float | None = None,
) -> dict[str, Any]:
    """Apply validated pin-rewire operations onto open `(PcbDocument, SafeEpcb2Patcher, SafeEschPatcher(s))`."""
    sp_list = _normalize_sch_patchers(sch_patcher)
    resolved, errors = _validate_operations(doc, [sp.doc for sp in sp_list] if sp_list else None, operations)
    if errors:
        return {"ok": False, "errors": errors, "rewired": []}

    moved_by_old_net: dict[str, list[PadPrimitive]] = defaultdict(list)
    for item in resolved:
        if not item["no_op_net"] and item["actual_from_net"]:
            moved_by_old_net[item["actual_from_net"]].append(item["pad"])

    sch_results: list[dict[str, Any]] = []
    if sp_list:
        eff_sch_target = {
            idx: (_ensure_companion_sch_net_labeled(sp_list, item["canonical_to_net"], item["companion_pins"]) if item["to_is_anonymous"] else item["canonical_to_net"])
            for idx, item in enumerate(resolved)
        }
        for idx, item in enumerate(resolved):
            op: PinRewireOp = item["op"]
            des, pin = item["designator"], item["pin"]
            sp_owner = sp_list[item["sch_index"]] if item.get("sch_index") is not None else sp_list[0]
            comp_s, pobj_s, tip_s = _find_sch_pin_owner(sp_owner.doc, des, pin)
            sch_entry: dict[str, Any] = {"designator": des, "pin": pin, "sch_target_net": eff_sch_target[idx]}
            if not item["no_op_net"] and comp_s is not None and pobj_s is not None and tip_s is not None:
                det = _detach_pin_from_sch_wires(sp_owner, comp_s, pobj_s, tip_s, item["actual_from_net"])
                att = _attach_pin_to_sch_net(sp_owner, comp_s, pobj_s, tip_s, eff_sch_target[idx], direct_abutment=bool(det.get("direct_abutment")))
                sch_entry.update({"detach": det, "attach": att})
            sch_attr_upd: dict[str, Any] = {}
            if op.new_value:
                sch_attr_upd["Value"] = op.new_value
                if comp_s is not None and (not comp_s.name or comp_s.name == comp_s.value or comp_s.name.startswith("={")):
                    sch_attr_upd["Name"] = op.new_value
            if op.new_lcsc_id:
                sch_attr_upd.update({"Supplier Part": op.new_lcsc_id, "Supplier": "LCSC"})
            if op.new_mpn:
                sch_attr_upd["Manufacturer Part"] = op.new_mpn
            if sch_attr_upd and comp_s is not None:
                sp_owner.update_component_attrs(comp_s.id, sch_attr_upd)
                sch_entry["attr_updates"] = sch_attr_upd
            sch_results.append(sch_entry)

    old_nets_needing_reroute: list[str] = []
    prune_summary: dict[str, Any] = {}
    for old_net, mpads in moved_by_old_net.items():
        pr = _prune_old_net_copper_at_pads(doc, patcher, old_net, mpads)
        prune_summary[old_net] = pr
        if pr.get("surviving_split"):
            old_nets_needing_reroute.append(old_net)

    rewired_records: list[dict[str, Any]] = []
    for item in resolved:
        op, comp, pad, to_net = item["op"], item["comp"], item["pad"], item["canonical_to_net"]
        if not item["no_op_net"]:
            eid = pad.id if ("PAD", pad.id) in doc.compacted_records else ""
            patcher.update_pad_net(comp.id, str(pad.num), pad_eid=eid, new_net=to_net)
            pad.net_name = to_net
            doc.component_pin_nets.setdefault(comp.id, {})[str(pad.num)] = to_net
        pcb_attr_upd: dict[str, Any] = {}
        if op.new_value:
            pcb_attr_upd["Value"] = op.new_value
        if op.new_lcsc_id:
            pcb_attr_upd.update({"Supplier Part": op.new_lcsc_id, "Supplier": "LCSC"})
        if op.new_mpn:
            pcb_attr_upd["Manufacturer Part"] = op.new_mpn
        if pcb_attr_upd:
            patcher.update_component_attrs(comp, pcb_attr_upd)
            comp.attrs.update(pcb_attr_upd)
        rewired_records.append({"designator": item["designator"], "pin": item["pin"], "from_net": item["actual_from_net"], "to_net": to_net, "attr_updates": pcb_attr_upd})

    reconnected_old_nets: dict[str, bool] = {}
    for split_net in old_nets_needing_reroute:
        keep_ids = {p.id for p in doc.pads.values() if (p.net_name or "").strip().upper() == split_net.strip().upper()}
        _, ok_bridge = _route_npth_bypass_if_split(doc, patcher, split_net, keep_ids, 1, 6.5)
        reconnected_old_nets[split_net] = bool(ok_bridge)

    for rec, item in zip(rewired_records, resolved):
        rec["routed"] = True if item["no_op_net"] else _route_pad_to_existing_net(doc, patcher, item["pad"], item["canonical_to_net"], trace_width_mil=trace_width_mil)

    return {
        "ok": True, "rewired": rewired_records, "authorized_pin_nets": [[r["designator"].upper(), r["pin"]] for r in rewired_records],
        "pruned_old_copper": prune_summary, "reconnected_old_nets": reconnected_old_nets, "schematic_sync": sch_results,
    }


def rewire_component_pins(
    project_path: str | Path,
    operations: list[PinRewireOp | dict[str, Any]],
    *,
    output_dir: str | Path | None = None,
    confirmed: bool = False,
    dry_run: bool = False,
    trace_width_mil: float | None = None,
) -> dict[str, Any]:
    """Safely rewire existing component pin(s) across SCH + PCB with strict HITL gate, A* reroute, and atomic rollback."""
    src_root, epcb_path, sch_paths = _resolve_project_files(project_path)
    doc = parse_epcb2(epcb_path)
    sch_docs = [parse_esch2(sp) for sp in sch_paths]

    resolved, errors = _validate_operations(doc, sch_docs if sch_docs else None, operations)
    if errors:
        return {"ok": False, "dry_run": bool(dry_run or not confirmed), "confirmed": bool(confirmed), "modified": False, "rolled_back": False, "errors": errors}

    preview = [
        {
            "designator": it["designator"], "pin": it["pin"], "from_net": it["actual_from_net"],
            "to_net": it["canonical_to_net"], "to_is_anonymous": it["to_is_anonymous"],
            "companion_pins": [f"{d}.{p}" for d, p in it["companion_pins"][:8]],
            "new_value": it["op"].new_value, "new_lcsc_id": it["op"].new_lcsc_id, "new_mpn": it["op"].new_mpn,
        }
        for it in resolved
    ]
    if dry_run or not confirmed:
        return {
            "ok": True, "dry_run": True, "confirmed": bool(confirmed), "requires_confirmation": not bool(confirmed),
            "modified": False, "rolled_back": False, "operations_preview": preview,
            "output_path": str(output_dir) if output_dir else str(src_root),
            "summary": f"Dry-run preview: {len(preview)} pin rewire operation(s) validated against PCB{' + SCH' if sch_docs else ''}. Pass confirmed=True, dry_run=False to execute.",
        }

    before_snap = snapshot_pad_nets(doc)
    pre_parity = audit_sch_pcb_parity(doc, sch_docs=sch_docs) if sch_docs else None
    pre_mismatch_cnt = int(pre_parity["mismatch_count"]) if pre_parity and pre_parity.get("available") else 0
    patcher = SafeEpcb2Patcher(doc)
    sch_patchers = [SafeEschPatcher(sd) for sd in sch_docs]
    allowed_pad_changes = {(it["designator"].upper(), it["pin"]): it["canonical_to_net"] for it in resolved}

    apply_res = apply_pin_rewire_ops(doc, patcher, sch_patchers if sch_patchers else None, operations, trace_width_mil=trace_width_mil)
    if not apply_res.get("ok"):
        return {"ok": False, "dry_run": False, "confirmed": True, "modified": False, "rolled_back": False, "errors": apply_res.get("errors", [])}

    in_place = output_dir is None or Path(output_dir).resolve() == src_root.resolve()
    target_dir = src_root if in_place else Path(output_dir)

    with tempfile.TemporaryDirectory(prefix="rf_pilot_rewire_") as td:
        stage_dir, backup_dir = Path(td) / "stage_out", Path(td) / "backup"
        shutil.copytree(src_root, backup_dir)

        written_pcb = patcher.write_to_project(stage_dir, sch_patchers=(sch_patchers if sch_patchers else None))
        post_doc = parse_epcb2(written_pcb)
        after_snap = snapshot_pad_nets(post_doc)
        guard = verify_pad_net_blast_radius(before_snap, after_snap, authorized_pin_nets=list(allowed_pad_changes.keys()), allow_new_designators=False)

        violation_msg = "" if guard["passed"] else guard["summary"]
        if not violation_msg:
            for (des_u, pin_s), want_net in allowed_pad_changes.items():
                got_net = after_snap.pad_nets.get((des_u, pin_s), "")
                if got_net.strip().upper() != want_net.strip().upper():
                    violation_msg = f"Authorized pin {des_u}.{pin_s} expected net {want_net!r} after write, got {got_net!r}."
                    break

        post_parity: dict[str, Any] | None = None
        if sch_paths:
            post_sch_docs = [parse_esch2(sp) for sp in find_esch2_files(stage_dir)]
            post_parity = audit_sch_pcb_parity(post_doc, sch_docs=post_sch_docs)
            if not violation_msg and post_parity.get("available") and int(post_parity["mismatch_count"]) > pre_mismatch_cnt:
                violation_msg = f"SCH<->PCB parity regression: mismatches increased {pre_mismatch_cnt} -> {post_parity['mismatch_count']} ({post_parity['mismatches'][:3]})."

        if violation_msg:
            if in_place:
                rollback_project_dir_from_backup(src_root, backup_dir)
            return {"ok": False, "dry_run": False, "confirmed": True, "modified": False, "rolled_back": True, "violation": violation_msg, "mutation_guard": guard, "sch_pcb_parity": post_parity}

        if in_place:
            rollback_project_dir_from_backup(src_root, stage_dir)
            final_pcb = find_epcb2_files(src_root)[0]
        else:
            if target_dir.exists():
                shutil.rmtree(target_dir)
            shutil.copytree(stage_dir, target_dir)
            final_pcb = find_epcb2_files(target_dir)[0]

    return {
        "ok": True, "dry_run": False, "confirmed": True, "modified": True, "rolled_back": False,
        "output_path": str(target_dir), "pcb_path": str(final_pcb), "rewired": apply_res["rewired"],
        "pruned_old_copper": apply_res["pruned_old_copper"], "reconnected_old_nets": apply_res["reconnected_old_nets"],
        "schematic_sync": apply_res["schematic_sync"], "mutation_guard": guard,
        "sch_pcb_parity": {"status": post_parity["status"], "mismatch_count": post_parity["mismatch_count"]} if post_parity else None,
        "summary": f"Safely rewired {len(apply_res['rewired'])} pin(s) with 0 unauthorized pad drifts" + (f" and sch_pcb_parity={post_parity['status']}." if post_parity else "."),
    }
