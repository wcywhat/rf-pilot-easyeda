"""Deterministic copper POUR deduplication and board-outline clipping.

Removes redundant overlapping same-layer, same-net POUR records (e.g. duplicate
pours from merged/re-imported templates) and their stale POURED caches, keeping
one canonical pour per `(layer_id, net_name)` clipped to `board_outline` inset
minus `PROHIBIT` keepouts.
"""

from __future__ import annotations

from collections import defaultdict
import math
from typing import Any

from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import arc_to_geometry, is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import PcbDocument, PourPrimitive, SafeEpcb2Patcher, pad_belongs_to_comp_id
from .outline_geom import build_board_outline_polygon, safe_inset_board_polygon


def is_layer_eligible_for_full_board_pour(
    doc: PcbDocument,
    layer_id: int,
    *,
    inset_board: Any,
    iso_info: dict[str, Any] | None = None,
) -> tuple[bool, str]:
    """Return `(eligible, reason)` indicating whether `layer_id` is a single-net full-board pour layer.

    Intentionally zoned power layers (e.g. multi-net BUS+/SW/PGND/GND partitions, split power/ground
    planes, disjoint local copper patches) and galvanically isolated boards MUST NOT be flagged by
    `POUR_COVERAGE_ANOMALY` or auto-expanded to full-board contours by `self_heal`.
    """
    from .power_isolation_audit import find_isolation_boundaries

    if inset_board is None or inset_board.is_empty or float(inset_board.area) <= 0.0:
        return False, "missing_board_outline"

    layer_pours: list[tuple[PourPrimitive, Any]] = []
    for pr in doc.pours.values():
        if int(pr.layer_id) != int(layer_id):
            continue
        pg = parse_complex_polygon(pr.path)
        if pg is not None and not pg.is_valid:
            pg = pg.buffer(0)
        if pg is not None and not pg.is_empty and float(pg.area) > 0.0:
            layer_pours.append((pr, pg))

    if not layer_pours:
        return False, "no_pours_on_layer"

    # 1. Galvanic isolation guard: never demand or synthesize a full-board pour across an isolation barrier.
    iso = iso_info if iso_info is not None else find_isolation_boundaries(doc)
    if iso.get("boundaries"):
        return False, "galvanic_isolation_boundary"

    all_board_gnd_pour_nets = {
        (pr.net_name or "").strip().upper()
        for pr in doc.pours.values()
        if (pr.net_name or "").strip() and is_ground_net_name(pr.net_name)
    }
    if iso.get("isolator_cids") and len(all_board_gnd_pour_nets) >= 2:
        return False, "isolated_multi_ground_domains"

    # 2. Multi-net zoned layer guard (e.g. BUS+/SW/PGND/GND or split 3V3/5V or AGND/DGND on same layer).
    layer_nets = {(pr.net_name or "").strip().upper() for pr, _ in layer_pours if (pr.net_name or "").strip()}
    if len(layer_nets) >= 2:
        return False, f"multi_net_zoned_layer({len(layer_nets)}_nets)"

    # 3. Split-ground board guard: if this layer pours one of multiple ground domains (e.g. PGND on top half,
    #    GND on bottom half), do not treat it as an incomplete full-board pour.
    sole_net = next(iter(layer_nets), "")
    if sole_net and is_ground_net_name(sole_net) and len(all_board_gnd_pour_nets) >= 2:
        return False, "split_ground_domain_board"

    # 4. Disjoint local copper patch guard: require a single dominant pour (>= 35% of board) rather than
    #    several separate local islands whose areas only sum over 35%.
    max_single_area = max(float(pg.area) for _, pg in layer_pours)
    if max_single_area / max(float(inset_board.area), 1.0) < 0.35:
        return False, "local_zoned_patches"

    if len(layer_pours) >= 2:
        merged = unary_union([pg.buffer(10.0) for _, pg in layer_pours])
        if hasattr(merged, "geoms") and len(list(merged.geoms)) >= 2:
            return False, "disjoint_zoned_pours"

    return True, "single_net_full_board_candidate"


def _tombstone_pour_and_poured(doc: PcbDocument, patcher: SafeEpcb2Patcher, pour_id: str) -> int:
    """Tombstone a redundant POUR record and all POURED caches referencing it."""
    patcher._pending_lines.append(patcher._format_record("POUR", pour_id, patcher._alloc_ticket(), None))
    doc.compacted_records.pop(("POUR", pour_id), None)
    doc.pours.pop(pour_id, None)

    removed_poured = 0
    for pd_id, pd in list(doc.poured.items()):
        if pd.target_pour_id == pour_id:
            patcher._pending_lines.append(patcher._format_record("POURED", pd_id, patcher._alloc_ticket(), None))
            doc.compacted_records.pop(("POURED", pd_id), None)
            doc.poured.pop(pd_id, None)
            removed_poured += 1
    return removed_poured


def deduplicate_and_clip_pours(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    overlap_threshold: float = 0.50,
    outline_inset_mil: float = 15.0,
) -> dict[str, Any]:
    """Deduplicate overlapping same-layer same-net POURs and clip canonical pours to board_outline inset."""
    bpoly = build_board_outline_polygon(doc)
    inset_poly = (
        safe_inset_board_polygon(bpoly, outline_inset_mil)
        if (bpoly is not None and not bpoly.is_empty)
        else None
    )
    if inset_poly is not None and inset_poly.is_empty:
        inset_poly = bpoly
    clip_ring = (
        [(round(float(x), 4), round(float(y), 4)) for x, y in inset_poly.exterior.coords]
        if (inset_poly is not None and not inset_poly.is_empty)
        else None
    )

    by_layer_net: dict[tuple[int, str], list[PourPrimitive]] = defaultdict(list)
    for pr in doc.pours.values():
        by_layer_net[(int(pr.layer_id), (pr.net_name or "").strip().upper())].append(pr)

    removed_pour_ids: list[str] = []
    removed_poured_count = 0
    clipped_pour_ids: list[str] = []
    kept_canonical_ids: list[str] = []

    for (_lid, _net_u), group in sorted(by_layer_net.items()):
        geoms: dict[str, Any] = {}
        for pr in group:
            pg = parse_complex_polygon(pr.path)
            if pg is not None and not pg.is_valid:
                pg = pg.buffer(0)
            geoms[pr.id] = pg

        def _canon_rank(pr: PourPrimitive) -> tuple[int, float, str]:
            pg = geoms.get(pr.id)
            if pg is None or pg.is_empty:
                eff_area = 0.0
            elif bpoly is not None and not bpoly.is_empty:
                eff_area = float(pg.intersection(bpoly).area)
            else:
                eff_area = float(pg.area)
            return (int(getattr(pr, "order", 0) or 0), -round(eff_area, 2), pr.id)

        ranked = sorted(group, key=_canon_rank)
        kept_in_group: list[PourPrimitive] = []
        group_had_dedup = False

        for cand in ranked:
            cg = geoms.get(cand.id)
            is_dup = False
            for keeper in kept_in_group:
                kg = geoms.get(keeper.id)
                if cg is None or cg.is_empty or kg is None or kg.is_empty:
                    is_dup = True
                    break
                inter_a = float(cg.intersection(kg).area)
                min_a = max(min(float(cg.area), float(kg.area)), 1e-6)
                if inter_a / min_a >= float(overlap_threshold):
                    is_dup = True
                    break
            if is_dup:
                removed_poured_count += _tombstone_pour_and_poured(doc, patcher, cand.id)
                removed_pour_ids.append(cand.id)
                group_had_dedup = True
            else:
                kept_in_group.append(cand)

        for keeper in kept_in_group:
            kept_canonical_ids.append(keeper.id)
            kg = geoms.get(keeper.id)
            is_oversized = bool(
                bpoly is not None
                and not bpoly.is_empty
                and kg is not None
                and not kg.is_empty
                and float(kg.difference(bpoly.buffer(1.0)).area) > 10.0
            )
            if clip_ring is not None and inset_poly is not None and (is_oversized or group_had_dedup):
                # Preserve local/zoned pour footprints by intersecting with board inset rather than expanding to full board.
                target_ring = clip_ring
                if kg is not None and not kg.is_empty:
                    clipped_geom = kg.intersection(inset_poly)
                    if not clipped_geom.is_empty:
                        if hasattr(clipped_geom, "geoms"):
                            polys = [g for g in clipped_geom.geoms if getattr(g, "geom_type", "") == "Polygon" and not g.is_empty]
                            clipped_poly = max(polys, key=lambda g: g.area) if polys else None
                        elif getattr(clipped_geom, "geom_type", "") == "Polygon":
                            clipped_poly = clipped_geom
                        else:
                            clipped_poly = None
                        if clipped_poly is not None and float(clipped_poly.area) < 0.85 * float(inset_poly.area):
                            target_ring = [(round(float(x), 4), round(float(y), 4)) for x, y in clipped_poly.exterior.coords]
                patcher.reshape_pour(keeper, target_ring, outline_inset_mil=outline_inset_mil)
                clipped_pour_ids.append(keeper.id)

    # Also sweep any orphan POURED records whose POUR no longer exists
    live_pour_ids = set(doc.pours.keys())
    for pd_id, pd in list(doc.poured.items()):
        if pd.target_pour_id not in live_pour_ids:
            patcher._pending_lines.append(patcher._format_record("POURED", pd_id, patcher._alloc_ticket(), None))
            doc.compacted_records.pop(("POURED", pd_id), None)
            doc.poured.pop(pd_id, None)
            removed_poured_count += 1

    return {
        "removed_pour_count": len(removed_pour_ids),
        "removed_pour_ids": removed_pour_ids,
        "removed_poured_count": removed_poured_count,
        "clipped_pour_count": len(clipped_pour_ids),
        "clipped_pour_ids": clipped_pour_ids,
        "kept_canonical_ids": kept_canonical_ids,
    }


def relocate_unplugged_vias_in_smd_pads(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    target_designators: list[str] | None = None,
    clearance_mil: float = 7.5,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Relocate open unplugged vias out of non-thermal-plane SMD pads (or remove redundant open vias with no opposite-side pour/trace)."""
    from .cad_dfm_rules import _via_is_plugged

    bpoly = build_board_outline_polygon(doc)
    safe_board = safe_inset_board_polygon(bpoly, 16.0) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty:
        safe_board = bpoly

    des_filter = {d.strip().upper() for d in (target_designators or []) if d and d.strip()}
    comp_by_id = doc.components
    pad_owner: dict[str, str] = {}
    for p in doc.pads.values():
        for cid in comp_by_id:
            if pad_belongs_to_comp_id(p.id, cid):
                pad_owner[p.id] = cid
                break

    pours_by_net_layer: dict[tuple[str, int], list[Any]] = defaultdict(list)
    for pr in doc.pours.values():
        nu = (pr.net_name or "").strip().upper()
        pp = parse_complex_polygon(pr.path)
        if nu and pp is not None and not pp.is_empty:
            pours_by_net_layer[(nu, int(pr.layer_id))].append(pp)

    prohibit_u = unary_union([
        pg for reg in doc.regions.values()
        if reg.region_type == "PROHIBIT" and (pg := parse_complex_polygon(reg.path)) is not None and not pg.is_empty
    ] or [Polygon()])

    relocated: list[dict[str, Any]] = []
    removed_redundant: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    used_vias = [(float(v.center_x), float(v.center_y), max(float(v.via_diameter) * 0.5, 8.0)) for v in doc.vias.values()]

    for p in list(doc.pads.values()):
        if p.layer_id not in (1, 2) or p.hole is not None or p.raw.get("padType") in (1, 2):
            continue
        nu = (p.net_name or "").strip().upper()
        if not nu:
            continue
        cid = pad_owner.get(p.id, "")
        comp = comp_by_id.get(cid) if cid else None
        des = (comp.designator or cid) if comp is not None else p.id
        if des_filter and des.strip().upper() not in des_filter:
            continue
        dp = p.default_pad if isinstance(p.default_pad, dict) else {}
        pw = float(dp.get("width") or 20.0)
        ph = float(dp.get("height") or 20.0)
        # Preserve intentional exposed thermal pad via arrays on large SMD ground pads
        if min(pw, ph) >= 55.0 and is_ground_net_name(p.net_name):
            continue

        pg = pad_to_geometry(p)
        in_pad_vias = [
            v for v in list(doc.vias.values())
            if (v.net_name or "").strip().upper() == nu
            and str(v.via_type).upper() != "BURIED"
            and float(v.hole_diameter) >= 6.0
            and not _via_is_plugged(v)
            and pg.contains(Point(v.center_x, v.center_y))
        ]
        if not in_pad_vias:
            continue

        # Collect foreign copper obstacles on outer layers + via clearances
        foreign_geoms: list[Any] = [
            pad_to_geometry(op) for op in doc.pads.values()
            if (op.net_name or "").strip().upper() != nu
        ] + [
            line_to_geometry(ln).buffer(max(float(ln.width) * 0.5, 3.0))
            for ln in doc.lines.values()
            if (ln.net_name or "").strip().upper() != nu
        ] + [
            arc_to_geometry(ar).buffer(max(float(ar.width) * 0.5, 3.0))
            for ar in doc.arcs.values()
            if (ar.net_name or "").strip().upper() != nu
        ]
        own_other_pads = [
            pad_to_geometry(op) for op in doc.pads.values()
            if op.id != p.id and (op.net_name or "").strip().upper() == nu and op.layer_id in (p.layer_id, 12)
        ]
        obs_u = unary_union(foreign_geoms + own_other_pads) if (foreign_geoms or own_other_pads) else Polygon()

        for v in in_pad_vias:
            vpt = Point(v.center_x, v.center_y)
            vr = max(float(v.via_diameter) * 0.5, 10.0)
            # Determine if a layer transition is actually needed at this via
            other_layer_pour = any(
                pp.contains(vpt)
                for (pnu, plid), pps in pours_by_net_layer.items()
                if pnu == nu and plid != p.layer_id
                for pp in pps
            )
            other_layer_lines = [
                ln for ln in doc.lines.values()
                if ln.layer_id != p.layer_id
                and (ln.net_name or "").strip().upper() == nu
                and (math.hypot(ln.start_x - v.center_x, ln.start_y - v.center_y) <= vr + 3.0 or math.hypot(ln.end_x - v.center_x, ln.end_y - v.center_y) <= vr + 3.0)
            ]
            needs_transition = bool(other_layer_pour or other_layer_lines)

            if not needs_transition:
                if not dry_run:
                    patcher.delete_via(v.id)
                    doc.vias.pop(v.id, None)
                used_vias = [u for u in used_vias if math.hypot(u[0] - v.center_x, u[1] - v.center_y) > 0.5]
                removed_redundant.append({"via_id": v.id, "designator": des, "pad": p.num, "net": p.net_name, "x": v.center_x, "y": v.center_y})
                continue

            # Find collision-free spot just outside pad bbox (`pad_half + vr + 14 mil`, up to +42 mil)
            pb0, pb1, pb2, pb3 = pg.bounds
            pad_hx = 0.5 * (pb2 - pb0)
            pad_hy = 0.5 * (pb3 - pb1)
            chosen_xy: tuple[float, float] | None = None
            for extra in (14.0, 20.0, 28.0, 38.0):
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (0.707, 0.707), (-0.707, 0.707), (0.707, -0.707), (-0.707, -0.707)):
                    dist = (pad_hx if abs(dx) >= abs(dy) else pad_hy) + vr + extra
                    nx = round(p.center_x + dx * dist, 2)
                    ny = round(p.center_y + dy * dist, 2)
                    npt = Point(nx, ny)
                    if pg.buffer(vr + 5.0).contains(npt):
                        continue
                    if safe_board is not None and not safe_board.contains(npt.buffer(vr)):
                        continue
                    if not prohibit_u.is_empty and npt.buffer(vr + 2.0).intersects(prohibit_u):
                        continue
                    if not obs_u.is_empty and npt.buffer(vr + clearance_mil).intersects(obs_u):
                        continue
                    if any(math.hypot(nx - ux, ny - uy) < vr + ur + clearance_mil for ux, uy, ur in used_vias if math.hypot(ux - v.center_x, uy - v.center_y) > 0.5):
                        continue
                    chosen_xy = (nx, ny)
                    break
                if chosen_xy is not None:
                    break

            if chosen_xy is None:
                skipped.append({"via_id": v.id, "designator": des, "pad": p.num, "reason": "no_free_outside_site"})
                continue

            nx, ny = chosen_xy
            stub_w = round(min(max(10.0, 12.0), max(min(pw, ph) * 0.5, 8.0)), 2)
            if not dry_run:
                patcher.delete_via(v.id)
                doc.vias.pop(v.id, None)
                new_vid = patcher.add_via(
                    nx, ny, net_name=p.net_name,
                    hole_diameter=float(v.hole_diameter or 11.811),
                    via_diameter=float(v.via_diameter or 20.0),
                    via_type=str(v.via_type or "NORMAL"),
                )
                patcher.add_line(p.net_name, p.layer_id, p.center_x, p.center_y, nx, ny, width=stub_w)
                bridged_layers: set[int] = set()
                for oln in other_layer_lines:
                    if oln.layer_id not in bridged_layers:
                        patcher.add_line(p.net_name, oln.layer_id, v.center_x, v.center_y, nx, ny, width=max(float(oln.width), 8.0))
                        bridged_layers.add(oln.layer_id)
            else:
                new_vid = ""
            used_vias = [u for u in used_vias if math.hypot(u[0] - v.center_x, u[1] - v.center_y) > 0.5]
            used_vias.append((nx, ny, vr))
            relocated.append({
                "old_via_id": v.id, "new_via_id": new_vid, "designator": des, "pad": p.num, "net": p.net_name,
                "from": [v.center_x, v.center_y], "to": [nx, ny], "stub_width_mil": stub_w,
            })

    return {
        "applied": (not dry_run) and bool(relocated or removed_redundant),
        "dry_run": dry_run,
        "relocated_count": len(relocated),
        "removed_redundant_count": len(removed_redundant),
        "relocated": relocated,
        "removed_redundant": removed_redundant,
        "skipped": skipped,
    }
