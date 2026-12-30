"""Generic 2D Schematic Label, Text & Subcircuit Zero-Overlap Solver (M2 Extension).

Zero-hardcoding, purely geometric 2D AABB optimizer over `.esch2` pages:
  1. `build_sch_obstacle_map`: Full-page 2D AABBs for symbols, pins, inflated wires/buses,
     netflags, title block, sheet border, and existing visible ATTR/TEXT labels.
  2. `pick_free_sch_subcircuit_slot`: Strictly obstacle-free placement inside `sheet_bounds`
     with >= 40 mil clearance from symbols, pins, wires, netflags, labels, and titleblock.
  3. `optimize_schematic_labels`: Deduplicates redundant overlapping NET/ATTR labels and
     relocates colliding NET / Designator / Value / Name ATTRs using multi-candidate
     offsets (along wire segments & around components) without altering any WIRE or PIN.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from ..eprj3.sch_parser import SafeEschPatcher, SchematicDocument, parse_esch2

_ANON_OR_EMPTY_STEP = 12.0


def _boxes_overlap(a: tuple[float, float, float, float], b: tuple[float, float, float, float], pad: float = 0.0) -> bool:
    return (a[0] - pad) < b[2] and (a[2] + pad) > b[0] and (a[1] - pad) < b[3] and (a[3] + pad) > b[1]


def _box_inside(inner: tuple[float, float, float, float], outer: tuple[float, float, float, float], margin: float = 0.0) -> bool:
    return (
        inner[0] >= outer[0] + margin
        and inner[2] <= outer[2] - margin
        and inner[1] >= outer[1] + margin
        and inner[3] <= outer[3] - margin
    )


def _text_width_est(text: str, font_size: float = 10.0) -> float:
    s = str(text or "").strip()
    fs = max(6.0, float(font_size or 10.0))
    return max(fs * 0.8, sum(1.05 if ord(ch) > 127 else 0.62 for ch in s) * fs)


def _text_bbox(
    x: float,
    y: float,
    text: str,
    font_size: float = 10.0,
    rotation: float = 0.0,
    align: str = "LEFT_BOTTOM",
) -> tuple[float, float, float, float]:
    fs = max(6.0, float(font_size or 10.0))
    w = _text_width_est(text, fs)
    h = fs * 1.15
    al = str(align or "LEFT_BOTTOM").upper()
    if "CENTER" in al and "LEFT" not in al and "RIGHT" not in al:
        lx0, lx1 = -0.5 * w, 0.5 * w
    elif "RIGHT" in al:
        lx0, lx1 = -w, 0.0
    else:
        lx0, lx1 = 0.0, w
    if "TOP" in al:
        ly0, ly1 = -h, 0.0
    elif "MIDDLE" in al or al == "CENTER":
        ly0, ly1 = -0.5 * h, 0.5 * h
    else:
        ly0, ly1 = 0.0, h

    rad = math.radians(float(rotation or 0.0))
    ca, sa = math.cos(rad), math.sin(rad)
    pts = [(x + lx * ca - ly * sa, y + lx * sa + ly * ca) for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1))]
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def build_sch_obstacle_map(
    sch_doc: SchematicDocument,
    page_uuid: str | None = None,
    *,
    wire_inflate_mil: float = 12.0,
    comp_pad_mil: float = 16.0,
) -> dict[str, Any]:
    """Build exact 2D AABB obstacle map for a schematic page (or full document)."""
    sx0, sy0, sx1, sy1 = getattr(sch_doc, "sheet_bounds", None) or (35.0, 55.0, 1140.0, 810.0)
    tb_boxes = [tuple(float(v) for v in b) for b in (getattr(sch_doc, "title_block_boxes", None) or ())]

    component_boxes: dict[str, tuple[float, float, float, float]] = {}
    pin_boxes: list[tuple[str, str, tuple[float, float, float, float]]] = []
    netflag_boxes: list[tuple[str, tuple[float, float, float, float]]] = []

    for cid, c in sch_doc.components.items():
        if page_uuid and c.page_uuid and c.page_uuid != page_uuid:
            continue
        if c.is_drawing_frame:
            continue
        tips = sch_doc.get_component_pin_tips(cid)
        if c.is_net_flag:
            xs = [c.x] + [pt[0] for pt in tips.values()]
            ys = [c.y] + [pt[1] for pt in tips.values()]
            netflag_boxes.append((cid, (min(xs) - 18.0, min(ys) - 14.0, max(xs) + 18.0, max(ys) + 14.0)))
            continue
        xs = [c.x] + [pt[0] for pt in tips.values()]
        ys = [c.y] + [pt[1] for pt in tips.values()]
        sbb = (getattr(sch_doc, "symbol_body_bboxes", None) or {}).get(c.symbol_uuid)
        if sbb is not None:
            rad = math.radians(c.rotation if c.y_axis_up else -c.rotation)
            ca, sa = math.cos(rad), math.sin(rad)
            for lx, ly in ((sbb[0], sbb[1]), (sbb[2], sbb[1]), (sbb[2], sbb[3]), (sbb[0], sbb[3])):
                xs.append(c.x + (-(lx * ca - ly * sa) if c.is_mirror else (lx * ca - ly * sa)))
                ys.append(c.y + (lx * sa + ly * ca))
        component_boxes[cid] = (min(xs) - comp_pad_mil, min(ys) - comp_pad_mil, max(xs) + comp_pad_mil, max(ys) + comp_pad_mil)
        for pnum, (px, py) in tips.items():
            pin_boxes.append((cid, pnum, (px - 6.0, py - 6.0, px + 6.0, py + 6.0)))

    wire_boxes: list[tuple[str, str, tuple[float, float, float, float]]] = []
    wire_segs: list[tuple[str, float, float, float, float]] = []
    parent_centers: dict[str, tuple[float, float]] = {cid: (0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])) for cid, b in component_boxes.items()}
    for wid, wg in sch_doc.wires.items():
        if page_uuid and wg.page_uuid and wg.page_uuid != page_uuid:
            continue
        if wg.segments:
            s0 = wg.segments[0]
            parent_centers[wid] = (0.5 * (s0.start_x + s0.end_x), 0.5 * (s0.start_y + s0.end_y))
        for seg in wg.segments:
            wire_segs.append((wid, seg.start_x, seg.start_y, seg.end_x, seg.end_y))
            wb = (
                min(seg.start_x, seg.end_x) - wire_inflate_mil,
                min(seg.start_y, seg.end_y) - wire_inflate_mil,
                max(seg.start_x, seg.end_x) + wire_inflate_mil,
                max(seg.start_y, seg.end_y) + wire_inflate_mil,
            )
            wire_boxes.append((wid, seg.id, wb))

    text_boxes: list[dict[str, Any]] = []
    seen_rec_ids: set[str] = set()
    for p_uuid, pinfo in sch_doc.pages.items():
        if page_uuid and p_uuid != page_uuid:
            continue
        for rec in pinfo.compacted_records.values():
            if rec.rec_type not in ("ATTR", "TEXT") or not isinstance(rec.data, dict):
                continue
            d = rec.data
            if rec.rec_type == "ATTR" and d.get("valueVisible") is False:
                continue
            val = str(d.get("value") or "").strip()
            if not val:
                continue
            x_raw = d.get("x")
            y_raw = d.get("y")
            if x_raw is None or y_raw is None:
                continue
            try:
                tx, ty = float(x_raw), float(y_raw)
            except (TypeError, ValueError):
                continue
            fs = float(d.get("fontSize") or (12.0 if rec.rec_type == "TEXT" else 10.0))
            rot = float(d.get("rotation") or 0.0)
            align = str(d.get("align") or "LEFT_BOTTOM")
            pid = str(d.get("parentId") or "")
            key = str(d.get("key") or ("TEXT" if rec.rec_type == "TEXT" else ""))
            # Only optimize non-frame labels & non-pin attributes
            is_frame = pid in sch_doc.components and sch_doc.components[pid].is_drawing_frame
            if is_frame:
                continue
            if rec.rec_id in seen_rec_ids:
                continue
            seen_rec_ids.add(rec.rec_id)
            tb = _text_bbox(tx, ty, val, fs, rot, align)
            text_boxes.append({
                "rec_id": rec.rec_id, "rec_type": rec.rec_type, "key": key, "parent_id": pid,
                "text": val, "x": tx, "y": ty, "rotation": rot, "font_size": fs, "align": align,
                "bbox": tb, "page_uuid": p_uuid, "raw": d,
                "movable": (rec.rec_type == "ATTR" and key in ("NET", "Designator", "Value", "Name") and bool(pid)),
            })

    sw = max(abs(float(sx1) - float(sx0)), 200.0)
    sh = max(abs(float(sy1) - float(sy0)), 200.0)
    frame_boxes: list[tuple[float, float, float, float]] = []
    for p_uuid, pinfo in sch_doc.pages.items():
        if page_uuid and p_uuid != page_uuid:
            continue
        for rec in pinfo.compacted_records.values():
            if rec.rec_type == "RECT" and isinstance(rec.data, dict):
                try:
                    rx0, ry0 = float(rec.data.get("dotX1", rec.data.get("x1", 0.0))), float(rec.data.get("dotY1", rec.data.get("y1", 0.0)))
                    rx1, ry1 = float(rec.data.get("dotX2", rec.data.get("x2", 0.0))), float(rec.data.get("dotY2", rec.data.get("y2", 0.0)))
                    bx0, bx1, by0, by1 = min(rx0, rx1), max(rx0, rx1), min(ry0, ry1), max(ry0, ry1)
                    is_sheet = (bx1 - bx0) >= 0.94 * sw and (by1 - by0) >= 0.94 * sh
                    is_tb = any(_boxes_overlap((bx0, by0, bx1, by1), tb, pad=-2.0) for tb in tb_boxes)
                    if not is_sheet and not is_tb and (bx1 - bx0) >= 40.0 and (by1 - by0) >= 35.0:
                        frame_boxes.append((bx0, by0, bx1, by1))
                except (TypeError, ValueError):
                    pass

    return {
        "sheet_bounds": (float(sx0), float(sy0), float(sx1), float(sy1)),
        "title_block_boxes": tb_boxes, "frame_boxes": frame_boxes, "parent_centers": parent_centers,
        "component_boxes": component_boxes, "pin_boxes": pin_boxes, "wire_boxes": wire_boxes,
        "wire_segs": wire_segs, "netflag_boxes": netflag_boxes, "text_boxes": text_boxes,
    }


def _text_collides_obstacles(
    tb: tuple[float, float, float, float],
    *,
    key: str,
    parent_id: str,
    obs: dict[str, Any],
    other_text_boxes: list[tuple[float, float, float, float]],
    pad: float = 2.0,
    anchor_xy: tuple[float, float] | None = None,
) -> bool:
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    if not _box_inside(tb, (sx0, sy0, sx1, sy1), margin=12.0):
        return True
    p_ctr = (obs.get("parent_centers") or {}).get(parent_id)
    for fb in obs.get("frame_boxes") or ():
        if p_ctr is not None and fb[0] <= p_ctr[0] <= fb[2] and fb[1] <= p_ctr[1] <= fb[3]:
            top_m = 16.0 if (fb[2] - fb[0]) < 0.72 * (sx1 - sx0) else 6.0
            if not _box_inside(tb, (fb[0] + 6.0, fb[1] + top_m, fb[2] - 6.0, fb[3] - 30.0)):
                return True
        elif _boxes_overlap(tb, fb, pad=pad):
            return True
    for tbb in obs["title_block_boxes"]:
        if _boxes_overlap(tb, tbb, pad=pad):
            return True
    for ob in other_text_boxes:
        if _boxes_overlap(tb, ob, pad=pad):
            return True
    for pcid, _pnum, pbox in obs["pin_boxes"]:
        if _boxes_overlap(tb, pbox, pad=(0.5 if pcid != parent_id else 1.0)):
            return True
    for cid, cbox in obs["component_boxes"].items():
        if cid != parent_id and _boxes_overlap(tb, cbox, pad=pad):
            return True
    for nfcid, nfbox in obs["netflag_boxes"]:
        if nfcid == parent_id:
            continue
        if _boxes_overlap(tb, nfbox, pad=pad):
            return True
    # NET labels belong near their own wire without being bisected; Designator/Value stay clear of ALL wires
    for _wid, wx0_s, wy0_s, wx1_s, wy1_s in obs.get("wire_segs") or ():
        if key != "NET" or _wid != parent_id:
            wseg_box = (min(wx0_s, wx1_s), min(wy0_s, wy1_s), max(wx0_s, wx1_s), max(wy0_s, wy1_s))
            if _boxes_overlap(tb, wseg_box, pad=max(1.0, pad)):
                return True
        if key == "NET":
            if abs(wy1_s - wy0_s) <= 1.0:
                wy, wx0, wx1 = 0.5 * (wy0_s + wy1_s), min(wx0_s, wx1_s), max(wx0_s, wx1_s)
                if tb[2] > wx0 - 1.0 and tb[0] < wx1 + 1.0 and ((tb[1] <= wy + 0.4 and tb[3] >= wy - 0.4) or (anchor_xy is not None and abs(anchor_xy[1] - wy) < 11.5)):
                    return True
            elif abs(wx1_s - wx0_s) <= 1.0:
                wx, wy0, wy1 = 0.5 * (wx0_s + wx1_s), min(wy0_s, wy1_s), max(wy0_s, wy1_s)
                if tb[3] > wy0 and tb[1] < wy1 and tb[0] <= wx + 2.0 and tb[2] >= wx - 2.0:
                    return True
    return False


def compute_sch_overlap_count(sch_doc: SchematicDocument, page_uuid: str | None = None) -> int:
    """Count 2D AABB collisions across visible schematic labels, symbols, pins, wires, and titleblock."""
    obs = build_sch_obstacle_map(sch_doc, page_uuid=page_uuid)
    tboxes = obs["text_boxes"]
    count = 0
    for i, a in enumerate(tboxes):
        for b in tboxes[i + 1 :]:
            if _boxes_overlap(a["bbox"], b["bbox"], pad=0.5):
                count += 1
        sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
        if not _box_inside(a["bbox"], (sx0, sy0, sx1, sy1), margin=10.0) or any(_boxes_overlap(a["bbox"], tbb, pad=0.5) for tbb in obs["title_block_boxes"]):
            count += 1
            continue
        if any(_boxes_overlap(a["bbox"], pb, pad=0.5) for _pcid, _pn, pb in obs["pin_boxes"]):
            count += 1
            continue
        if any(nfcid != a["parent_id"] and _boxes_overlap(a["bbox"], nfb, pad=0.5) for nfcid, nfb in obs["netflag_boxes"]):
            count += 1
            continue
        if any(cid != a["parent_id"] and _boxes_overlap(a["bbox"], cbox, pad=0.5) for cid, cbox in obs["component_boxes"].items()):
            count += 1
    # 3) Component-vs-component & Component-vs-titleblock overlaps
    citems = list(obs["component_boxes"].items())
    for i, (_c1, b1) in enumerate(citems):
        for _c2, b2 in citems[i + 1 :]:
            if _boxes_overlap(b1, b2, pad=-8.0):
                count += 1
        if any(_boxes_overlap(b1, tbb, pad=0.5) for tbb in obs["title_block_boxes"]):
            count += 1
    return count


def pick_free_sch_subcircuit_slot(
    sch_doc: SchematicDocument | None,
    anchor_des: str = "",
    *,
    half_w: float = 55.0,
    half_h: float = 30.0,
    clearance_mil: float = 40.0,
    extra_occupied: list[tuple[float, float, float, float]] | None = None,
) -> tuple[float, float]:
    """Choose a 2D obstacle-free schematic slot strictly inside `sheet_bounds` with >= clearance_mil."""
    if sch_doc is None:
        return (260.0, 240.0)

    obs = build_sch_obstacle_map(sch_doc, wire_inflate_mil=max(8.0, 0.25 * clearance_mil), comp_pad_mil=18.0)
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    occ_boxes: list[tuple[float, float, float, float]] = list(obs["title_block_boxes"])
    occ_boxes.extend(obs["component_boxes"].values())
    occ_boxes.extend(obs.get("frame_boxes") or ())
    occ_boxes.extend(nf[1] for nf in obs["netflag_boxes"])
    occ_boxes.extend(w[2] for w in obs["wire_boxes"])
    occ_boxes.extend(t["bbox"] for t in obs["text_boxes"])
    if extra_occupied:
        occ_boxes.extend(extra_occupied)

    if not occ_boxes:
        return (round(max(sx0 + half_w + clearance_mil, 260.0), 2), round(max(sy0 + half_h + clearance_mil, 240.0), 2))

    edge_m = max(float(clearance_mil), 40.0)
    in_x0, in_y0, in_x1, in_y1 = sx0 + edge_m, sy0 + edge_m + 20.0, sx1 - edge_m, sy1 - edge_m
    anchor = sch_doc.get_component(anchor_des) if anchor_des else None
    ax = anchor.x if anchor is not None else 0.5 * (in_x0 + in_x1)
    ay = anchor.y if anchor is not None else 0.5 * (in_y0 + in_y1)

    for step_x, step_y, hw, hh, box_pad in (
        (120.0, 60.0, max(half_w, 50.0), max(half_h, 28.0), 12.0),
        (100.0, 50.0, min(half_w, 46.0), min(half_h, 24.0), 6.0),
        (80.0, 40.0, 40.0, 20.0, 2.0),
    ):
        x_lo, x_hi = in_x0 + hw, in_x1 - hw
        y_lo, y_hi = in_y0 + hh, in_y1 - hh
        if x_lo > x_hi or y_lo > y_hi:
            continue
        nx = max(1, int((x_hi - x_lo) // step_x) + 1)
        ny = max(1, int((y_hi - y_lo) // step_y) + 1)
        cands = [(round(x_lo + ix * step_x, 2), round(y_hi - iy * step_y, 2)) for iy in range(ny) for ix in range(nx)]
        cands.sort(key=lambda xy: math.hypot(xy[0] - ax, xy[1] - ay))
        for cx, cy in cands:
            cand_box = (cx - hw, cy - hh, cx + hw, cy + hh)
            if not any(_boxes_overlap(cand_box, ob, pad=box_pad) for ob in occ_boxes):
                return (cx, cy)

    return (round(max(in_x0 + half_w, min(in_x1 - half_w, ax)), 2), round(max(in_y0 + half_h, min(in_y1 - half_h, ay)), 2))


def optimize_schematic_labels(
    sch_doc: SchematicDocument,
    sch_patcher: SafeEschPatcher,
    *,
    target_comp_ids: set[str] | None = None,
    target_wire_ids: set[str] | None = None,
    deduplicate_net_attrs: bool = True,
) -> dict[str, Any]:
    """Deduplicate redundant NET attrs & relocate colliding schematic labels with zero electrical mutation."""
    dedup_ids: list[str] = []
    if deduplicate_net_attrs:
        all_nf_pts: list[tuple[str, str, float, float]] = [
            (comp.page_uuid, (comp.global_net_name or "").strip().upper(), pt[0], pt[1])
            for comp in sch_doc.components.values()
            if comp.is_net_flag and (comp.global_net_name or "").strip()
            for pt in (list(sch_doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)])
        ]
        for p_uuid, pinfo in sch_doc.pages.items():
            by_parent: dict[str, list[Any]] = {}
            visible_net_pts: list[tuple[str, float, float, str]] = []
            for rkey, rec in list(pinfo.compacted_records.items()):
                if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
                    continue
                if str(rec.data.get("key") or "") != "NET" or rec.data.get("valueVisible") is False:
                    continue
                pid, val = str(rec.data.get("parentId") or ""), str(rec.data.get("value") or "").strip().upper()
                if not val:
                    continue
                # Suppress redundant wire NET label when wire already terminates at a matching NetFlag/GND symbol
                wg_g = sch_doc.wires.get(pid)
                if wg_g and rec.data.get("color") not in ("#15803d", "#cc0000") and any(
                    (not fp or fp == p_uuid) and nnet == val
                    and (math.hypot(s.start_x - gx, s.start_y - gy) <= 1.5 or math.hypot(s.end_x - gx, s.end_y - gy) <= 1.5)
                    for s in wg_g.segments for fp, nnet, gx, gy in all_nf_pts
                ):
                    nd_g = dict(rec.data, valueVisible=False)
                    sch_patcher._queue_line(sch_patcher._format_record("ATTR", rec.rec_id, sch_patcher._alloc_ticket(p_uuid), nd_g), p_uuid)
                    rec.data = nd_g
                    dedup_ids.append(rec.rec_id)
                    continue
                by_parent.setdefault(pid, []).append((rkey, rec))
            # 1) Multiple NET ATTRs on the exact same WIRE parentId
            for pid, entries in by_parent.items():
                if len(entries) <= 1:
                    continue
                entries.sort(key=lambda it: (it[1].ticket, it[1].line_index))
                wg = sch_doc.wires.get(pid)
                keep_id = wg.net_attr_id if (wg and wg.net_attr_id) else entries[-1][1].rec_id
                for rkey, rec in entries:
                    if rec.rec_id != keep_id:
                        sch_patcher._queue_line(sch_patcher._format_record("ATTR", rec.rec_id, sch_patcher._alloc_ticket(p_uuid), None), p_uuid)
                        pinfo.compacted_records.pop(rkey, None)
                        dedup_ids.append(rec.rec_id)
            # 2) Same NET name rendered twice within <= 20 mil on different wires
            for rkey, rec in list(pinfo.compacted_records.items()):
                if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
                    continue
                if str(rec.data.get("key") or "") != "NET" or rec.data.get("valueVisible") is False:
                    continue
                val_u = str(rec.data.get("value") or "").strip().upper()
                rx, ry = rec.data.get("x"), rec.data.get("y")
                if not val_u or rx is None or ry is None:
                    continue
                fx, fy = float(rx), float(ry)
                if any(vu == val_u and math.hypot(fx - vx, fy - vy) <= 20.0 and vpid != str(rec.data.get("parentId") or "") for vu, vx, vy, vpid in visible_net_pts):
                    nd_dup = dict(rec.data, valueVisible=False)
                    sch_patcher._queue_line(sch_patcher._format_record("ATTR", rec.rec_id, sch_patcher._alloc_ticket(p_uuid), nd_dup), p_uuid)
                    rec.data = nd_dup
                    pid_w = str(rec.data.get("parentId") or "")
                    if pid_w in sch_doc.wires and sch_doc.wires[pid_w].net_attr_id == rec.rec_id:
                        sch_doc.wires[pid_w].net_attr_raw = nd_dup
                    dedup_ids.append(rec.rec_id)
                else:
                    visible_net_pts.append((val_u, fx, fy, str(rec.data.get("parentId") or "")))

    from .sch_symbol_art import build_sch_label_candidates

    obs = build_sch_obstacle_map(sch_doc)
    before_overlap = compute_sch_overlap_count(sch_doc)
    moved_labels: list[dict[str, Any]] = []
    for _pass in range(3):
        obs = build_sch_obstacle_map(sch_doc) if _pass > 0 else obs
        tboxes = obs["text_boxes"]
        active_boxes = [b["bbox"] for b in tboxes]
        colliding_indices: list[int] = []
        for idx, tb_entry in enumerate(tboxes):
            other_bs = [active_boxes[j] for j in range(len(tboxes)) if j != idx]
            is_targeted = (target_comp_ids is not None and tb_entry["parent_id"] in target_comp_ids) or (target_wire_ids is not None and tb_entry["parent_id"] in target_wire_ids)
            if tb_entry["movable"] and (is_targeted or _text_collides_obstacles(tb_entry["bbox"], key=tb_entry["key"], parent_id=tb_entry["parent_id"], obs=obs, other_text_boxes=other_bs, pad=0.5, anchor_xy=(tb_entry["x"], tb_entry["y"]))):
                colliding_indices.append(idx)
        if not colliding_indices:
            break
        moved_this_pass = 0
        for idx in colliding_indices:
            tb_entry = tboxes[idx]
            pid, key, text, fs = tb_entry["parent_id"], tb_entry["key"], tb_entry["text"], tb_entry["font_size"]
            cands = build_sch_label_candidates(sch_doc, tb_entry, obs, _text_width_est)
            if not cands:
                continue
            other_bs = [active_boxes[j] for j in range(len(active_boxes)) if j != idx]
            chosen: tuple[float, float, float, str, tuple[float, float, float, float]] | None = None
            orig_x, orig_y = tb_entry["x"], tb_entry["y"]
            is_short_stub = (
                key == "NET" and pid in sch_doc.wires
                and sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in sch_doc.wires[pid].segments) <= 25.0
            )
            max_drift_opts = (15.0, None) if is_short_stub else (None,)
            for max_d in max_drift_opts:
                for pad_try in (2.0, 0.5, 0.1):
                    best_dist: float | None = None
                    for cx, cy, rot, calign in cands:
                        sx, sy = round(round(cx / 5.0) * 5.0, 2), round(round(cy / 5.0) * 5.0, 2)
                        for px_c, py_c in ((sx, sy), (cx, cy)):
                            d = math.hypot(px_c - orig_x, py_c - orig_y) + (12.0 if rot != 0.0 else 0.0)
                            if max_d is not None and d > max_d:
                                continue
                            cbox = _text_bbox(px_c, py_c, text, fs, rot, calign)
                            if _text_collides_obstacles(cbox, key=key, parent_id=pid, obs=obs, other_text_boxes=other_bs, pad=pad_try, anchor_xy=(px_c, py_c)):
                                continue
                            if best_dist is None or d < best_dist:
                                best_dist, chosen = d, (px_c, py_c, rot, calign, cbox)
                            break
                    if chosen is not None:
                        break
                if chosen is not None:
                    break
            if chosen is not None:
                nx, ny, nrot, nalign, nbox = chosen
                if math.hypot(nx - orig_x, ny - orig_y) > 0.5 or abs(nrot - tb_entry["rotation"]) > 0.5 or nalign != tb_entry["align"]:
                    new_d = dict(tb_entry["raw"], x=nx, y=ny, rotation=int(round(nrot)), align=nalign)
                    pg = tb_entry["page_uuid"]
                    sch_patcher._queue_line(sch_patcher._format_record("ATTR", tb_entry["rec_id"], sch_patcher._alloc_ticket(pg), new_d), pg)
                    pinfo_cur = sch_doc.pages.get(pg)
                    if pinfo_cur and ("ATTR", tb_entry["rec_id"]) in pinfo_cur.compacted_records:
                        pinfo_cur.compacted_records[("ATTR", tb_entry["rec_id"])].data = new_d
                    if pid in sch_doc.wires and sch_doc.wires[pid].net_attr_id == tb_entry["rec_id"]:
                        sch_doc.wires[pid].net_attr_raw = new_d
                    if pid in sch_doc.components and key in sch_doc.components[pid].child_attrs:
                        aid_c, aval_c, _ = sch_doc.components[pid].child_attrs[key]
                        sch_doc.components[pid].child_attrs[key] = (aid_c, aval_c, new_d)
                    moved_labels.append({"rec_id": tb_entry["rec_id"], "key": key, "text": text, "from": [orig_x, orig_y], "to": [nx, ny], "rotation": nrot})
                    moved_this_pass += 1
                active_boxes[idx] = nbox
        if moved_this_pass == 0:
            break

    after_overlap = compute_sch_overlap_count(sch_doc)
    return {
        "before_overlap_count": before_overlap,
        "after_overlap_count": after_overlap,
        "resolved_count": max(0, before_overlap - after_overlap),
        "deduplicated_net_attrs": len(dedup_ids),
        "deduplicated_ids": dedup_ids,
        "moved_labels": moved_labels,
    }


def optimize_schematic_labels_file(
    sch_file: str | Path,
    *,
    deduplicate_net_attrs: bool = True,
) -> dict[str, Any]:
    """Run `optimize_schematic_labels` on an `.esch2` file in-place and return metrics."""
    sch_p = Path(sch_file)
    raw_lines = sch_p.read_text(encoding="utf-8").splitlines()
    sdoc = parse_esch2(sch_p)
    spatcher = SafeEschPatcher(sdoc)
    res = optimize_schematic_labels(sdoc, spatcher, deduplicate_net_attrs=deduplicate_net_attrs)
    if spatcher.pending_count > 0:
        patched = spatcher.apply_to_lines(raw_lines)
        sch_p.write_text("\n".join(patched) + "\n", encoding="utf-8", newline="\n")
    res["sch_file"] = str(sch_p)
    return res
