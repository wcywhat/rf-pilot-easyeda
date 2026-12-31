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
    y_down: bool = False,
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
    if "MIDDLE" in al or al == "CENTER":
        ly0, ly1 = -0.5 * h, 0.5 * h
    elif "TOP" in al:
        ly0, ly1 = (0.0, h) if y_down else (-h, 0.0)
    else:
        ly0, ly1 = (-h, 0.0) if y_down else (0.0, h)

    rad = math.radians(-float(rotation or 0.0) if y_down else float(rotation or 0.0))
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
    from .sch_symbol_art import netflag_bar_geometry, resolve_attr_display_text

    sx0, sy0, sx1, sy1 = getattr(sch_doc, "sheet_bounds", None) or (35.0, 55.0, 1140.0, 810.0)
    is_y_up = False
    for p_u, pinfo_y in sch_doc.pages.items():
        if page_uuid and p_u != page_uuid:
            continue
        c_rec = pinfo_y.compacted_records.get(("CANVAS", "CANVAS"))
        if c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up":
            is_y_up = True
            break
    elec_ys = [
        c.y for c in sch_doc.components.values()
        if not c.is_drawing_frame and (not page_uuid or not c.page_uuid or c.page_uuid == page_uuid)
    ]
    y_down = (not is_y_up) and (
        float(sy1) <= 0.0 or (bool(elec_ys) and sum(1 for yv in elec_ys if yv < 0.0) > 0.5 * len(elec_ys))
    )
    tb_boxes = [tuple(float(v) for v in b) for b in (getattr(sch_doc, "title_block_boxes", None) or ())]

    component_boxes: dict[str, tuple[float, float, float, float]] = {}
    tight_component_boxes: dict[str, tuple[float, float, float, float]] = {}
    own_body_boxes: dict[str, tuple[float, float, float, float]] = {}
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
            _ty, _us, bar_b = netflag_bar_geometry(c)
            netflag_boxes.append((
                cid,
                (
                    min(min(xs) - 18.0, bar_b[0]),
                    min(min(ys) - 14.0, bar_b[1]),
                    max(max(xs) + 18.0, bar_b[2]),
                    max(max(ys) + 14.0, bar_b[3]),
                ),
            ))
            continue
        xs = [c.x] + [pt[0] for pt in tips.values()]
        ys = [c.y] + [pt[1] for pt in tips.values()]
        sbb = (getattr(sch_doc, "symbol_body_bboxes", None) or {}).get(c.symbol_uuid)
        if sbb is not None:
            rad = math.radians(c.rotation if c.y_axis_up else -c.rotation)
            ca, sa = math.cos(rad), math.sin(rad)
            bxs: list[float] = []
            bys: list[float] = []
            for lx, ly in ((sbb[0], sbb[1]), (sbb[2], sbb[1]), (sbb[2], sbb[3]), (sbb[0], sbb[3])):
                rx = c.x + (-(lx * ca - ly * sa) if c.is_mirror else (lx * ca - ly * sa))
                ry = c.y + (lx * sa + ly * ca)
                bxs.append(rx)
                bys.append(ry)
                xs.append(rx)
                ys.append(ry)
            own_body_boxes[cid] = (min(bxs), min(bys), max(bxs), max(bys))
        tight_component_boxes[cid] = (min(xs) - 2.0, min(ys) - 2.0, max(xs) + 2.0, max(ys) + 2.0)
        component_boxes[cid] = (min(xs) - comp_pad_mil, min(ys) - comp_pad_mil, max(xs) + comp_pad_mil, max(ys) + comp_pad_mil)
        for pnum, (px, py) in tips.items():
            pin_boxes.append((cid, pnum, (px - 6.0, py - 6.0, px + 6.0, py + 6.0)))

    wire_boxes: list[tuple[str, str, tuple[float, float, float, float]]] = []
    wire_segs: list[tuple[str, float, float, float, float]] = []
    parent_centers: dict[str, tuple[float, float]] = {cid: (0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])) for cid, b in component_boxes.items()}
    for nfcid, nfb in netflag_boxes:
        parent_centers[nfcid] = (0.5 * (nfb[0] + nfb[2]), 0.5 * (nfb[1] + nfb[3]))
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
    live_comp_ids = set(sch_doc.components.keys())
    live_wire_ids = set(sch_doc.wires.keys())

    def _add_text_entry(rec_id: str, rec_type: str, d_src: dict[str, Any], p_uuid: str) -> None:
        if rec_id in seen_rec_ids:
            return
        pid = str(d_src.get("parentId") or "")
        key = str(d_src.get("key") or ("TEXT" if rec_type == "TEXT" else ""))
        if rec_type == "ATTR":
            val = resolve_attr_display_text(sch_doc, pid, key, d_src)
        else:
            val = str(d_src.get("value") or "").strip()
        if not val:
            return
        x_raw = d_src.get("x")
        y_raw = d_src.get("y")
        if x_raw is None or y_raw is None:
            return
        try:
            tx, ty = float(x_raw), float(y_raw)
        except (TypeError, ValueError):
            return
        fs = float(d_src.get("fontSize") or (12.0 if rec_type == "TEXT" else 10.0))
        rot = float(d_src.get("rotation") or 0.0)
        align = str(d_src.get("align") or "LEFT_BOTTOM")
        if pid in sch_doc.components and sch_doc.components[pid].is_drawing_frame:
            return
        seen_rec_ids.add(rec_id)
        tb = _text_bbox(tx, ty, val, fs, rot, align, y_down=y_down)
        text_boxes.append({
            "rec_id": rec_id, "rec_type": rec_type, "key": key, "parent_id": pid,
            "text": val, "x": tx, "y": ty, "rotation": rot, "font_size": fs, "align": align,
            "bbox": tb, "page_uuid": p_uuid, "raw": d_src,
            "movable": (rec_type == "ATTR" and key in ("NET", "Designator", "Value", "Name") and bool(pid)),
        })

    for p_uuid, pinfo in sch_doc.pages.items():
        if page_uuid and p_uuid != page_uuid:
            continue
        for rec in pinfo.compacted_records.values():
            if rec.rec_type not in ("ATTR", "TEXT") or not isinstance(rec.data, dict):
                continue
            d = rec.data
            if rec.rec_type == "ATTR":
                if d.get("valueVisible") is False:
                    continue
                pid = str(d.get("parentId") or "")
                key = str(d.get("key") or "")
                if key == "NET" and pid:
                    if pid not in live_wire_ids:
                        continue
                    wg_cur = sch_doc.wires[pid]
                    if wg_cur.net_attr_id == rec.rec_id and isinstance(wg_cur.net_attr_raw, dict) and wg_cur.net_attr_raw:
                        d = wg_cur.net_attr_raw
                elif key in ("Designator", "Value", "Name", "Global Net Name") and pid:
                    if pid in live_comp_ids:
                        ca_entry = sch_doc.components[pid].child_attrs.get(key)
                        if ca_entry is not None and ca_entry[0] == rec.rec_id and isinstance(ca_entry[2], dict):
                            d = ca_entry[2]
                    elif not any(pid.startswith(cid) and len(pid) > len(cid) for cid in live_comp_ids):
                        continue
            _add_text_entry(rec.rec_id, rec.rec_type, d, p_uuid)

    # Also include in-memory added/updated component child ATTRs and wire NET ATTRs not yet in compacted_records
    for cid, comp in sch_doc.components.items():
        if comp.is_drawing_frame or (page_uuid and comp.page_uuid and comp.page_uuid != page_uuid):
            continue
        for _k_c, (aid_c, _val_c, raw_c) in comp.child_attrs.items():
            if aid_c not in seen_rec_ids and isinstance(raw_c, dict):
                _add_text_entry(aid_c, "ATTR", raw_c, comp.page_uuid or "")
    for wid, wg in sch_doc.wires.items():
        if page_uuid and wg.page_uuid and wg.page_uuid != page_uuid:
            continue
        if wg.net_attr_id and wg.net_attr_id not in seen_rec_ids and isinstance(wg.net_attr_raw, dict) and wg.net_attr_raw:
            _add_text_entry(wg.net_attr_id, "ATTR", wg.net_attr_raw, wg.page_uuid or "")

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
        "y_down": y_down,
        "title_block_boxes": tb_boxes, "frame_boxes": frame_boxes, "parent_centers": parent_centers,
        "component_boxes": component_boxes, "tight_component_boxes": tight_component_boxes,
        "own_body_boxes": own_body_boxes,
        "pin_boxes": pin_boxes, "wire_boxes": wire_boxes,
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
    use_tight_comps: bool = True,
) -> bool:
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    if not _box_inside(tb, (sx0, sy0, sx1, sy1), margin=12.0):
        return True
    p_ctr = (obs.get("parent_centers") or {}).get(parent_id)
    for fb in obs.get("frame_boxes") or ():
        if p_ctr is not None and fb[0] <= p_ctr[0] <= fb[2] and fb[1] <= p_ctr[1] <= fb[3]:
            is_sub_frame = (fb[2] - fb[0]) < 0.72 * (sx1 - sx0)
            if is_sub_frame:
                if anchor_xy is not None and not (fb[0] + 10.0 <= anchor_xy[0] <= fb[2] - 10.0 and fb[1] + 35.0 <= anchor_xy[1] <= fb[3] - 35.0):
                    return True
                if not _box_inside(tb, (fb[0] - 4.0, fb[1] + 24.0, fb[2] + 4.0, fb[3] - 42.0)):
                    return True
            elif not _box_inside(tb, (fb[0] + 6.0, fb[1] + 6.0, fb[2] - 6.0, fb[3] - 30.0)):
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
    comp_map = (obs.get("tight_component_boxes") or obs["component_boxes"]) if use_tight_comps else obs["component_boxes"]
    for cid, cbox in comp_map.items():
        if cid != parent_id and _boxes_overlap(tb, cbox, pad=pad):
            return True
    own_bb = (obs.get("own_body_boxes") or {}).get(parent_id)
    if own_bb is not None and _boxes_overlap(tb, own_bb, pad=min(pad, 0.5)):
        return True
    for nfcid, nfbox in obs["netflag_boxes"]:
        if nfcid == parent_id:
            continue
        if _boxes_overlap(tb, nfbox, pad=pad):
            return True
    # NET labels belong near their own wire without being bisected; Designator/Value/Name stay clear of ALL wires
    for _wid, wx0_s, wy0_s, wx1_s, wy1_s in obs.get("wire_segs") or ():
        if key != "NET" or _wid != parent_id:
            wseg_box = (min(wx0_s, wx1_s), min(wy0_s, wy1_s), max(wx0_s, wx1_s), max(wy0_s, wy1_s))
            if _boxes_overlap(tb, wseg_box, pad=max(1.0, pad)):
                return True
        if key == "NET":
            if abs(wy1_s - wy0_s) <= 1.0:
                wy, wx0, wx1 = 0.5 * (wy0_s + wy1_s), min(wx0_s, wx1_s), max(wx0_s, wx1_s)
                w_clr = max(1.5, pad)
                if (tb[2] > wx0 - 1.0 and tb[0] < wx1 + 1.0 and tb[1] <= wy + w_clr and tb[3] >= wy - w_clr) or (
                    anchor_xy is not None and wx0 - 10.5 <= anchor_xy[0] <= wx1 + 10.5 and abs(anchor_xy[1] - wy) < 11.5
                ):
                    return True
            elif abs(wx1_s - wx0_s) <= 1.0:
                wx, wy0, wy1 = 0.5 * (wx0_s + wx1_s), min(wy0_s, wy1_s), max(wy0_s, wy1_s)
                w_clr = max(2.0, pad)
                if tb[3] > wy0 - 1.0 and tb[1] < wy1 + 1.0 and tb[0] <= wx + w_clr and tb[2] >= wx - w_clr:
                    return True
    return False


def compute_sch_overlap_count(sch_doc: SchematicDocument, page_uuid: str | None = None) -> int:
    """Count 2D AABB collisions across visible schematic labels, symbols, pins, wires, and titleblock."""
    from .sch_symbol_art import netflag_bar_geometry

    obs = build_sch_obstacle_map(sch_doc, page_uuid=page_uuid)
    tboxes = obs["text_boxes"]
    tight_comps = obs.get("tight_component_boxes") or obs["component_boxes"]
    own_bodies = obs.get("own_body_boxes") or {}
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
        pid_a = a["parent_id"]
        if a["key"] == "Name" and pid_a in sch_doc.components and sch_doc.components[pid_a].is_net_flag:
            _ty, _us, nf_sbar = netflag_bar_geometry(sch_doc.components[pid_a], a["text"])
            if _boxes_overlap(a["bbox"], nf_sbar, pad=0.0):
                count += 1
                continue
        if pid_a in own_bodies and _boxes_overlap(a["bbox"], own_bodies[pid_a], pad=0.0):
            count += 1
            continue
        if any(cid != pid_a and _boxes_overlap(a["bbox"], cbox, pad=0.5) for cid, cbox in tight_comps.items()):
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


def _deduplicate_wire_net_attrs(sch_doc: SchematicDocument, sch_patcher: SafeEschPatcher) -> list[str]:
    """Hide redundant wire NET labels on connected/clustered wires or near same-net visible NetFlags."""
    from ..eprj3.sch_parser import _point_on_segment
    from .sch_symbol_art import _pt_seg_dist

    dedup_ids: list[str] = []

    def _hide_wire_net_attr(p_uuid: str, rec_id: str, wid: str, raw_d: dict[str, Any]) -> None:
        # EasyEDA Pro ignores valueVisible=False on WIRE NET ATTRs when value is non-empty -> clear value=""
        nd = dict(raw_d, value="", valueVisible=False)
        sch_patcher._queue_line(sch_patcher._format_record("ATTR", rec_id, sch_patcher._alloc_ticket(p_uuid), nd), p_uuid)
        pinfo_h = sch_doc.pages.get(p_uuid)
        if pinfo_h and ("ATTR", rec_id) in pinfo_h.compacted_records:
            pinfo_h.compacted_records[("ATTR", rec_id)].data = nd
        if wid in sch_doc.wires:
            wg_h = sch_doc.wires[wid]
            if not wg_h.resolved_net and wg_h.net_name:
                wg_h.resolved_net = wg_h.net_name
            if wg_h.net_attr_id == rec_id:
                wg_h.net_attr_raw = nd
                wg_h.net_name = ""
        dedup_ids.append(rec_id)

    all_nf_pts: list[tuple[str, str, float, float]] = [
        (comp.page_uuid, (comp.global_net_name or "").strip().upper(), pt[0], pt[1])
        for comp in sch_doc.components.values()
        if comp.is_net_flag
        and (comp.global_net_name or "").strip()
        and (comp.child_attrs.get("Name") is None or comp.child_attrs["Name"][2].get("valueVisible") is not False)
        for pt in (list(sch_doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)])
    ]
    page_ids = list(sch_doc.pages.keys()) or [sch_patcher._default_page_uuid]
    for p_uuid in page_ids:
        pinfo = sch_doc.pages.get(p_uuid)
        # 1) Tombstone multiple NET ATTRs attached to the exact same WIRE parentId
        if pinfo is not None:
            by_parent: dict[str, list[Any]] = {}
            for rkey, rec in list(pinfo.compacted_records.items()):
                if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
                    continue
                if str(rec.data.get("key") or "") != "NET" or rec.data.get("valueVisible") is False:
                    continue
                if str(rec.data.get("value") or "").strip():
                    by_parent.setdefault(str(rec.data.get("parentId") or ""), []).append((rkey, rec))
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

        # 2) Build same-net connected wire components on this page (both parsed and newly added wires)
        pg_wires = [wg for wg in sch_doc.wires.values() if not wg.page_uuid or wg.page_uuid == p_uuid]
        uf_p: dict[str, str] = {wg.id: wg.id for wg in pg_wires}

        def _uf_find(wid_k: str) -> str:
            while uf_p[wid_k] != wid_k:
                uf_p[wid_k] = uf_p[uf_p[wid_k]]
                wid_k = uf_p[wid_k]
            return wid_k

        for i, wa in enumerate(pg_wires):
            na = (wa.resolved_net or wa.net_name or "").strip().upper()
            pts_a = [pt for s in wa.segments for pt in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
            for wb in pg_wires[i + 1 :]:
                nb = (wb.resolved_net or wb.net_name or "").strip().upper()
                if na and nb and na != nb:
                    continue
                pts_b = [pt for s in wb.segments for pt in ((s.start_x, s.start_y), (s.end_x, s.end_y))]
                touch = any(
                    _point_on_segment(px_a, py_a, sb.start_x, sb.start_y, sb.end_x, sb.end_y, tol=0.25)
                    for px_a, py_a in pts_a for sb in wb.segments
                ) or any(
                    _point_on_segment(px_b, py_b, sa.start_x, sa.start_y, sa.end_x, sa.end_y, tol=0.25)
                    for px_b, py_b in pts_b for sa in wa.segments
                )
                if touch:
                    ra, rb = _uf_find(wa.id), _uf_find(wb.id)
                    if ra != rb:
                        uf_p[rb] = ra

        # Map each visible NetFlag on this page to the connected wire component(s) it touches
        pg_nfs = [(nnet, gx, gy) for fp, nnet, gx, gy in all_nf_pts if not fp or not p_uuid or fp == p_uuid]
        nf_touch_roots: dict[tuple[str, int], set[str]] = {}
        for nf_idx, (nnet, gx, gy) in enumerate(pg_nfs):
            roots = {
                _uf_find(wg.id)
                for wg in pg_wires
                if any(_point_on_segment(gx, gy, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.25) for s in wg.segments)
            }
            nf_touch_roots[(nnet, nf_idx)] = roots

        # 3) Collect all non-empty wire NET attrs on this page (compacted_records + in-memory sch_doc.wires)
        vis_entries: list[dict[str, Any]] = []
        seen_aids: set[str] = set()
        if pinfo is not None:
            for rec in list(pinfo.compacted_records.values()):
                if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
                    continue
                if str(rec.data.get("key") or "") != "NET":
                    continue
                pid_w = str(rec.data.get("parentId") or "")
                wg_c = sch_doc.wires.get(pid_w)
                if wg_c is None:
                    continue
                d_cur = wg_c.net_attr_raw if (wg_c.net_attr_id == rec.rec_id and isinstance(wg_c.net_attr_raw, dict) and wg_c.net_attr_raw) else rec.data
                val_u = str(d_cur.get("value") or "").strip().upper()
                if val_u:
                    seen_aids.add(rec.rec_id)
                    vis_entries.append({
                        "rec_id": rec.rec_id, "wid": pid_w, "wg": wg_c, "val_u": val_u,
                        "raw": d_cur, "vis": d_cur.get("valueVisible") is not False,
                    })
        for wg_m in pg_wires:
            if not wg_m.net_attr_id or wg_m.net_attr_id in seen_aids or not isinstance(wg_m.net_attr_raw, dict):
                continue
            val_u = str(wg_m.net_attr_raw.get("value") or "").strip().upper()
            if val_u:
                seen_aids.add(wg_m.net_attr_id)
                vis_entries.append({
                    "rec_id": wg_m.net_attr_id, "wid": wg_m.id, "wg": wg_m, "val_u": val_u,
                    "raw": wg_m.net_attr_raw, "vis": wg_m.net_attr_raw.get("valueVisible") is not False,
                })

        # 4) Clear wire NET label when a visible NetFlag of the same net touches it OR sits <= 400 units on same connected wire
        survivors_by_net: dict[str, list[dict[str, Any]]] = {}
        for ent in vis_entries:
            wg_e, val_u, raw_e = ent["wg"], ent["val_u"], ent["raw"]
            if raw_e.get("color") not in ("#15803d", "#cc0000"):
                root_e = _uf_find(wg_e.id)
                near_same_nf = any(
                    nnet == val_u
                    and wg_e.segments
                    and (
                        any(_point_on_segment(gx, gy, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.25) for s in wg_e.segments)
                        or (
                            root_e in nf_touch_roots.get((nnet, nf_idx), ())
                            and min(_pt_seg_dist(gx, gy, s.start_x, s.start_y, s.end_x, s.end_y) for s in wg_e.segments) <= 400.0
                        )
                    )
                    for nf_idx, (nnet, gx, gy) in enumerate(pg_nfs)
                )
                if near_same_nf:
                    _hide_wire_net_attr(p_uuid, ent["rec_id"], ent["wid"], raw_e)
                    continue
            survivors_by_net.setdefault(val_u, []).append(ent)

        # 5) Cluster ONLY genuinely electrically connected same-net wires -> keep 1 cleanest non-colliding label
        obs_pg: dict[str, Any] | None = None
        for _val_u, ents in survivors_by_net.items():
            if len(ents) <= 1:
                continue
            clusters: dict[str, list[dict[str, Any]]] = {}
            for ent in ents:
                clusters.setdefault(_uf_find(ent["wid"]), []).append(ent)
            for grp in clusters.values():
                if len(grp) <= 1:
                    continue
                if obs_pg is None:
                    obs_pg = build_sch_obstacle_map(sch_doc, page_uuid=p_uuid)
                y_down_pg = bool(obs_pg.get("y_down", False))
                tight_comps_pg = obs_pg.get("tight_component_boxes") or obs_pg["component_boxes"]
                pin_boxes_pg = obs_pg["pin_boxes"]
                nf_boxes_pg = obs_pg["netflag_boxes"]

                def _keep_rank(e: dict[str, Any]) -> tuple[int, int, int, int, float, str]:
                    vis_pen = 0 if e["vis"] else 1
                    segs_e = e["wg"].segments
                    lbl_hit = 1
                    rx, ry = e["raw"].get("x"), e["raw"].get("y")
                    if rx is not None and ry is not None:
                        try:
                            eb = _text_bbox(
                                float(rx), float(ry),
                                str(e["raw"].get("value") or "").strip(),
                                float(e["raw"].get("fontSize") or 10.0),
                                float(e["raw"].get("rotation") or 0.0),
                                str(e["raw"].get("align") or "LEFT_BOTTOM"),
                                y_down=y_down_pg,
                            )
                            hit_c = any(_boxes_overlap(eb, cb, pad=1.0) for cb in tight_comps_pg.values())
                            hit_p = any(_boxes_overlap(eb, pb, pad=1.0) for _c, _p, pb in pin_boxes_pg)
                            hit_n = any(_boxes_overlap(eb, nfb, pad=1.0) for _nf, nfb in nf_boxes_pg)
                            lbl_hit = 1 if (hit_c or hit_p or hit_n) else 0
                        except (TypeError, ValueError):
                            lbl_hit = 1
                    seg_mid_hit = 0 if any(
                        not any(
                            _boxes_overlap(
                                (0.5 * (s.start_x + s.end_x) - 2.0, 0.5 * (s.start_y + s.end_y) - 2.0, 0.5 * (s.start_x + s.end_x) + 2.0, 0.5 * (s.start_y + s.end_y) + 2.0),
                                cb, pad=2.0,
                            )
                            for cb in tight_comps_pg.values()
                        )
                        and not any(
                            _boxes_overlap(
                                (0.5 * (s.start_x + s.end_x) - 2.0, 0.5 * (s.start_y + s.end_y) - 2.0, 0.5 * (s.start_x + s.end_x) + 2.0, 0.5 * (s.start_y + s.end_y) + 2.0),
                                pb, pad=2.0,
                            )
                            for _c, _p, pb in pin_boxes_pg
                        )
                        for s in segs_e
                    ) else 1
                    tot_l = sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in segs_e)
                    has_h = any(abs(s.end_x - s.start_x) >= abs(s.end_y - s.start_y) and math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) >= 8.0 for s in segs_e)
                    return (vis_pen, lbl_hit, seg_mid_hit, 0 if has_h else 1, -tot_l, e["rec_id"])

                grp.sort(key=_keep_rank)
                for dup_e in grp[1:]:
                    _hide_wire_net_attr(p_uuid, dup_e["rec_id"], dup_e["wid"], dup_e["raw"])
    return dedup_ids


def optimize_schematic_labels(
    sch_doc: SchematicDocument,
    sch_patcher: SafeEschPatcher,
    *,
    target_comp_ids: set[str] | None = None,
    target_wire_ids: set[str] | None = None,
    deduplicate_net_attrs: bool = True,
) -> dict[str, Any]:
    """Deduplicate redundant NET attrs & relocate colliding schematic labels with zero electrical mutation."""
    dedup_ids = _deduplicate_wire_net_attrs(sch_doc, sch_patcher) if deduplicate_net_attrs else []

    from .sch_symbol_art import (
        _pt_seg_dist,
        _segs_intersect,
        box_to_box_dist,
        box_to_wire_dist,
        build_sch_label_candidates,
        is_closer_to_other_comp,
        netflag_bar_geometry,
    )

    obs = build_sch_obstacle_map(sch_doc)
    before_overlap = compute_sch_overlap_count(sch_doc)
    moved_labels: list[dict[str, Any]] = []
    for _pass in range(3):
        obs = build_sch_obstacle_map(sch_doc) if _pass > 0 else obs
        y_down = bool(obs.get("y_down", False))
        tboxes = obs["text_boxes"]
        tight_boxes = obs["tight_component_boxes"]
        own_bodies = obs.get("own_body_boxes") or {}
        active_boxes = [b["bbox"] for b in tboxes]
        colliding_indices: list[int] = []
        for idx, tb_entry in enumerate(tboxes):
            if not tb_entry["movable"]:
                continue
            pid_i, key_i = tb_entry["parent_id"], tb_entry["key"]
            other_bs = [active_boxes[j] for j in range(len(tboxes)) if j != idx]
            is_targeted = (target_comp_ids is not None and pid_i in target_comp_ids) or (target_wire_ids is not None and pid_i in target_wire_ids)
            nf_bar_hit = False
            if key_i == "Name" and pid_i in sch_doc.components and sch_doc.components[pid_i].is_net_flag:
                _, _, self_b = netflag_bar_geometry(sch_doc.components[pid_i], tb_entry["text"])
                nf_bar_hit = _boxes_overlap(tb_entry["bbox"], self_b, pad=0.0)
            own_body_hit = pid_i in own_bodies and _boxes_overlap(tb_entry["bbox"], own_bodies[pid_i], pad=0.0)
            mislabeled = pid_i in tight_boxes and (
                (box_to_box_dist(tb_entry["bbox"], tight_boxes[pid_i]) > 6.0 and is_closer_to_other_comp(tb_entry["bbox"], pid_i, tight_boxes))
                or box_to_box_dist(tb_entry["bbox"], tight_boxes[pid_i]) > 28.0
                or abs(tb_entry["rotation"]) > 1e-3
            )
            wire_far = key_i == "NET" and pid_i in sch_doc.wires and bool(sch_doc.wires[pid_i].segments) and box_to_wire_dist(tb_entry["bbox"], sch_doc.wires[pid_i].segments) > 25.0
            if is_targeted or nf_bar_hit or own_body_hit or mislabeled or wire_far or _text_collides_obstacles(tb_entry["bbox"], key=key_i, parent_id=pid_i, obs=obs, other_text_boxes=other_bs, pad=0.5, anchor_xy=(tb_entry["x"], tb_entry["y"])):
                colliding_indices.append(idx)
        if not colliding_indices:
            break
        colliding_indices.sort(key=lambda i: 1 if tboxes[i]["key"] == "NET" else 0)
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
            is_nf_name = key == "Name" and pid in sch_doc.components and sch_doc.components[pid].is_net_flag
            is_comp_lbl = pid in tight_boxes and not is_nf_name
            is_wire_net = key == "NET" and pid in sch_doc.wires
            own_tight = tight_boxes.get(pid) if is_comp_lbl else None
            own_ctr = (0.5 * (own_tight[0] + own_tight[2]), 0.5 * (own_tight[1] + own_tight[3])) if own_tight else None
            wire_segs_own = sch_doc.wires[pid].segments if is_wire_net else []
            nf_bar_anchor: tuple[float, float] | None = None
            nf_self_bar: tuple[float, float, float, float] | None = None
            nf_foreign_segs: list[tuple[float, float, float, float]] = []
            if is_nf_name:
                nf_c = sch_doc.components[pid]
                tip_y_nf, _up_s, nf_self_bar = netflag_bar_geometry(nf_c, text)
                nf_bar_anchor = (nf_c.x, tip_y_nf)
                nf_foreign_segs = [
                    (wx0, wy0, wx1, wy1)
                    for _w_id, wx0, wy0, wx1, wy1 in (obs.get("wire_segs") or ())
                    if _pt_seg_dist(nf_c.x, nf_c.y, wx0, wy0, wx1, wy1) > 1.5
                ]
            tight_modes = (False, True) if is_nf_name else (True,)
            for use_tight in tight_modes:
                for pad_try in (2.0, 0.5, 0.1):
                    best_key: tuple[int, int, float] | None = None
                    for cx, cy, rot, calign in cands:
                        sx, sy = round(round(cx / 5.0) * 5.0, 2), round(round(cy / 5.0) * 5.0, 2)
                        for px_c, py_c in ((sx, sy), (cx, cy)):
                            cbox = _text_bbox(px_c, py_c, text, fs, rot, calign, y_down=y_down)
                            nf_wire_jump = 0
                            if nf_bar_anchor is not None:
                                bar_d = math.hypot(px_c - nf_bar_anchor[0], py_c - nf_bar_anchor[1])
                                if bar_d > 28.0:
                                    continue
                                if nf_self_bar is not None and _boxes_overlap(cbox, nf_self_bar, pad=0.5):
                                    continue
                                if nf_foreign_segs:
                                    tcx_n, tcy_n = 0.5 * (cbox[0] + cbox[2]), 0.5 * (cbox[1] + cbox[3])
                                    if any(_segs_intersect(nf_bar_anchor[0], nf_bar_anchor[1], tcx_n, tcy_n, fx0, fy0, fx1, fy1) for fx0, fy0, fx1, fy1 in nf_foreign_segs):
                                        nf_wire_jump = 1
                                score_d = bar_d
                            elif own_tight is not None and own_ctr is not None:
                                edge_d = box_to_box_dist(cbox, own_tight)
                                if edge_d > 26.0 or is_closer_to_other_comp(cbox, pid, tight_boxes):
                                    continue
                                lcx, lcy = 0.5 * (cbox[0] + cbox[2]), 0.5 * (cbox[1] + cbox[3])
                                score_d = edge_d + 0.15 * math.hypot(lcx - own_ctr[0], lcy - own_ctr[1]) + 0.05 * math.hypot(px_c - orig_x, py_c - orig_y)
                            elif is_wire_net and wire_segs_own:
                                wd = box_to_wire_dist(cbox, wire_segs_own)
                                if wd > 25.0:
                                    continue
                                score_d = wd + 0.1 * math.hypot(px_c - orig_x, py_c - orig_y)
                            else:
                                score_d = math.hypot(px_c - orig_x, py_c - orig_y)
                            if _text_collides_obstacles(cbox, key=key, parent_id=pid, obs=obs, other_text_boxes=other_bs, pad=pad_try, anchor_xy=(px_c, py_c), use_tight_comps=use_tight):
                                continue
                            cand_k = (nf_wire_jump, 0 if abs(rot) < 1e-3 else 1, score_d)
                            if best_key is None or cand_k < best_key:
                                best_key, chosen = cand_k, (px_c, py_c, rot, calign, cbox)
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
                        if is_nf_name and "Global Net Name" in sch_doc.components[pid].child_attrs:
                            gnn_aid, gnn_val, gnn_raw = sch_doc.components[pid].child_attrs["Global Net Name"]
                            new_gnn = dict(gnn_raw, x=nx, y=ny, rotation=int(round(nrot)), align=nalign)
                            sch_patcher._queue_line(sch_patcher._format_record("ATTR", gnn_aid, sch_patcher._alloc_ticket(pg), new_gnn), pg)
                            if pinfo_cur and ("ATTR", gnn_aid) in pinfo_cur.compacted_records:
                                pinfo_cur.compacted_records[("ATTR", gnn_aid)].data = new_gnn
                            sch_doc.components[pid].child_attrs["Global Net Name"] = (gnn_aid, gnn_val, new_gnn)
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
