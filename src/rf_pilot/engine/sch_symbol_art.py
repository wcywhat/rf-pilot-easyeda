"""IEEE/IEC Schematic Symbol Art, Sheet Border Auto-Scaling & Netlist/Frame Invariants.

Helper module keeping `sch_parser.py`, `sch_functional_frames.py`, and `sch_label_layout.py`
concise while providing:
1. Authentic IEEE/IEC P-Channel MOSFET (`AO3401A`, `1=G, 2=S, 3=D`) with internal `D -> S`
   body diode & outward P-channel arrow (no blank red rectangle).
2. Dynamic schematic sheet-border enlargement (`Drawing-Symbol` / outer `RECT`) + bottom-right
   titleblock shifting so all functional frames sit strictly INSIDE the red sheet border.
3. Deterministic invariants: `assert_sch_netlist_unchanged`, `all_functional_frames_inside_sheet_frame`,
   and `assert_all_group_primitives_inside_frame`.
"""

from __future__ import annotations

import math
from typing import Any, Callable

from ..eprj3.geometry import is_ground_net_name
from ..eprj3.parser import RawRecord

_STD_SIZES: tuple[tuple[str, float, float], ...] = (
    ("A4", 1170.0, 825.0),
    ("A3", 1654.0, 1169.0),
    ("A2", 2339.0, 1654.0),
    ("A1", 3311.0, 2339.0),
)


def build_pmos_symbol_body_records(
    part_id: str,
    fmt_rec: Callable[[str, str, int, dict[str, Any] | None], str],
    start_ticket: int = 3,
) -> tuple[list[str], tuple[float, float, float, float]]:
    """Build IEEE/IEC P-Channel MOSFET graphic primitives with `D -> S` body diode (no enclosing box).

    Pin layout expected in [-25..25] x [-18..18]:
      - Pin 3 (D): left top (-40, -10) -> body (-25, -10)
      - Pin 1 (G): left bottom (-40, +10) -> body (-25, +10)
      - Pin 2 (S): right bottom (+40, +10) -> body (+25, +10)
    """
    tk = start_ticket
    recs: list[str] = []

    def _poly(eid: str, pts: list[tuple[float, float]], *, closed: bool = False, fill: str | None = None) -> None:
        nonlocal tk
        recs.append(
            fmt_rec(
                "POLY",
                eid,
                tk,
                {
                    "partId": part_id,
                    "groupId": "",
                    "locked": False,
                    "zIndex": tk,
                    "points": [{"x": round(px, 3), "y": round(py, 3)} for px, py in pts],
                    "closed": closed,
                    "strokeColor": None,
                    "strokeStyle": "SOLID",
                    "fillColor": fill,
                    "strokeWidth": 1,
                    "fillStyle": "SOLID" if fill else "NONE",
                    "startShape": None,
                    "endShape": None,
                },
            )
        )
        tk += 1

    # Gate lead & vertical insulated gate plate
    _poly("e_g_lead", [(-25.0, 10.0), (-15.0, 10.0)])
    _poly("e_g_plate", [(-15.0, -12.0), (-15.0, 12.0)])
    # Three broken enhancement-mode channel bars
    _poly("e_ch_d", [(-10.0, -14.0), (-10.0, -6.0)])
    _poly("e_ch_b", [(-10.0, -3.0), (-10.0, 3.0)])
    _poly("e_ch_s", [(-10.0, 6.0), (-10.0, 14.0)])
    # Drain (3) & Source (2) horizontal leads + bulk tie
    _poly("e_d_lead", [(-25.0, -10.0), (-10.0, -10.0)])
    _poly("e_s_lead", [(-10.0, 10.0), (25.0, 10.0)])
    _poly("e_bulk", [(-10.0, 0.0), (3.0, 0.0), (3.0, 10.0)])
    # Outward P-channel arrow pointing away from gate toward source/bulk
    _poly("e_parrow", [(-4.0, 0.0), (-10.0, -3.0), (-10.0, 3.0)], closed=True)
    # Internal body diode pointing D (-10, -10) -> S (+14, +10)
    _poly("e_bd_top", [(-10.0, -10.0), (14.0, -10.0), (14.0, -4.0)])
    _poly("e_bd_tri", [(10.0, -4.0), (18.0, -4.0), (14.0, 4.0)], closed=True)
    _poly("e_bd_bar", [(10.0, 4.0), (18.0, 4.0)])
    _poly("e_bd_bot", [(14.0, 4.0), (14.0, 10.0)])

    return recs, (-25.0, -16.0, 25.0, 16.0)


def enlarge_sheet_border_to_fit(
    sch_patcher: Any,
    req_box: tuple[float, float, float, float],
    *,
    pad_mil: float = 35.0,
) -> dict[str, Any]:
    """Enlarge schematic sheet border (`Drawing-Symbol` / outer `RECT`) so `req_box` sits strictly inside."""
    sdoc = sch_patcher.doc
    sx0, sy0, sx1, sy1 = getattr(sdoc, "sheet_bounds", None) or (20.0, -805.0, 1150.0, -20.0)
    is_neg_y = sy1 <= 0.0

    # Target inner bounds needed to contain req_box + pad_mil
    need_x1 = max(sx1, req_box[2] + pad_mil)
    need_y0 = min(sy0, req_box[1] - pad_mil)
    need_y1 = max(sy1, req_box[3] + pad_mil)

    frame_comp = next((c for c in sdoc.components.values() if c.is_drawing_frame), None)
    old_w = float(frame_comp.attrs.get("Width") or 1170.0) if frame_comp else (sx1 - sx0 + 40.0)
    old_h = float(frame_comp.attrs.get("Height") or 825.0) if frame_comp else (sy1 - sy0 + 40.0)
    blade = float(frame_comp.attrs.get("Blade Width") or 10.0) if frame_comp else 10.0
    base_x = frame_comp.x if (frame_comp and frame_comp.x < 100.0) else min(0.0, sx0 - 20.0, need_y0 * 0.0 + req_box[0] - pad_mil - 20.0)
    if is_neg_y:
        base_y = frame_comp.y if (frame_comp and frame_comp.x < 100.0) else max(0.0, sy1 + 20.0, need_y1 + 20.0)
        req_h = max(old_h, base_y - need_y0 + blade + 15.0)
    else:
        base_y = frame_comp.y if (frame_comp and frame_comp.x < 100.0 and frame_comp.y <= need_y0) else min(0.0, sy0 - 20.0, need_y0 - 20.0)
        req_h = max(old_h, need_y1 - base_y + blade + 15.0)
    req_w = max(old_w, need_x1 - base_x + blade + 15.0)

    if req_w <= old_w + 1.0 and req_h <= old_h + 1.0 and req_box[0] >= sx0 and req_box[1] >= sy0 and req_box[2] <= sx1 and req_box[3] <= sy1:
        return {"enlarged": False, "width": old_w, "height": old_h}

    chosen_size, new_w, new_h = "Custom", round(math.ceil(req_w / 20.0) * 20.0, 1), round(math.ceil(req_h / 20.0) * 20.0, 1)
    for sz_name, sw_std, sh_std in _STD_SIZES:
        if sw_std >= req_w and sh_std >= req_h:
            chosen_size, new_w, new_h = sz_name, sw_std, sh_std
            break

    dx = new_w - old_w
    dy = new_h - old_h

    if frame_comp is not None:
        sch_patcher.update_component_attrs(
            frame_comp.id,
            {
                "Width": str(int(round(new_w))),
                "Height": str(int(round(new_h))),
                "Size": chosen_size,
                "Page Size": chosen_size,
            },
        )
        # Shift Drawing-Symbol child ATTRs sitting inside the titleblock to the new bottom-right corner
        if abs(dx) > 0.5:
            pid = frame_comp.page_uuid or sch_patcher._default_page_uuid
            for k, (aid, sval, ainner) in list(frame_comp.child_attrs.items()):
                if ainner.get("x") is not None:
                    ax = float(ainner["x"])
                    if ax >= base_x + old_w - 750.0:
                        na = dict(ainner)
                        na["x"] = round(ax + dx, 2)
                        sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid, sch_patcher._alloc_ticket(pid), na), pid)
                        frame_comp.child_attrs[k] = (aid, sval, na)

        # Shift TABLE & PART.BBOX inside the Drawing-Symbol SYMBOL block so titleblock moves with right edge
        sym_u = frame_comp.symbol_uuid
        if sym_u and hasattr(sch_patcher, "shift_drawing_symbol_geometry"):
            sch_patcher.shift_drawing_symbol_geometry(sym_u, dx=dx, dy=(0.0 if is_neg_y else dy), new_w=new_w, new_h=new_h, is_neg_y=is_neg_y)

    # Also enlarge any explicit outer sheet RECT on SCH_PAGE if present
    for p_uuid, pinfo in sdoc.pages.items():
        for (_rt, rid), rec in list(pinfo.compacted_records.items()):
            if rec.rec_type == "RECT" and isinstance(rec.data, dict):
                if str(rec.data.get("strokeColor") or "").upper() == "#000000":
                    continue
                x0 = min(float(rec.data.get("dotX1", 0.0)), float(rec.data.get("dotX2", 0.0)))
                y0 = min(float(rec.data.get("dotY1", 0.0)), float(rec.data.get("dotY2", 0.0)))
                x1 = max(float(rec.data.get("dotX1", 0.0)), float(rec.data.get("dotX2", 0.0)))
                y1 = max(float(rec.data.get("dotY1", 0.0)), float(rec.data.get("dotY2", 0.0)))
                if (x1 - x0) >= 0.85 * old_w and (y1 - y0) >= 0.72 * old_h:
                    nd = dict(rec.data)
                    nd["dotX1"] = x0
                    nd["dotX2"] = round(x0 + new_w - 2.0 * blade, 2)
                    if is_neg_y:
                        nd["dotY2"] = y1
                        nd["dotY1"] = round(y1 - (new_h - 2.0 * blade), 2)
                    else:
                        nd["dotY1"] = y0
                        nd["dotY2"] = round(y0 + new_h - 2.0 * blade, 2)
                    sch_patcher._queue_line(sch_patcher._format_record("RECT", rid, sch_patcher._alloc_ticket(p_uuid), nd), p_uuid)
                    pinfo.compacted_records[("RECT", rid)] = RawRecord(rec.doc_type, rec.doc_uuid, rec.client, "RECT", rid, rec.ticket + 1, nd, rec.line_index)

    # Refresh in-memory sheet_bounds & title_block_boxes immediately
    margin_in = blade + 10.0
    if is_neg_y:
        new_sb = (round(base_x + margin_in, 2), round(base_y - new_h + margin_in, 2), round(base_x + new_w - margin_in, 2), round(base_y - margin_in, 2))
    else:
        new_sb = (round(base_x + margin_in, 2), round(base_y + margin_in, 2), round(base_x + new_w - margin_in, 2), round(base_y + new_h - margin_in, 2))
    sdoc.sheet_bounds = new_sb
    sdoc.title_block_boxes = [
        (round(tb[0] + dx, 2), tb[1], round(tb[2] + dx, 2), tb[3])
        for tb in (sdoc.title_block_boxes or [])
    ]
    return {"enlarged": True, "size": chosen_size, "width": new_w, "height": new_h, "sheet_bounds": new_sb}


def all_functional_frames_inside_sheet_frame(sch_doc: Any) -> bool:
    """Return True iff every functional black `RECT` frame lies strictly inside `sch_doc.sheet_bounds`."""
    sb = getattr(sch_doc, "sheet_bounds", None)
    if not sb:
        return True
    sx0, sy0, sx1, sy1 = sb
    sw = max(abs(sx1 - sx0), 200.0)
    sh = max(abs(sy1 - sy0), 200.0)
    for pinfo in sch_doc.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type != "RECT" or not isinstance(rec.data, dict):
                continue
            if str(rec.data.get("strokeColor") or "").upper() != "#000000":
                continue
            x0 = min(float(rec.data.get("dotX1", 0.0)), float(rec.data.get("dotX2", 0.0)))
            y0 = min(float(rec.data.get("dotY1", 0.0)), float(rec.data.get("dotY2", 0.0)))
            x1 = max(float(rec.data.get("dotX1", 0.0)), float(rec.data.get("dotX2", 0.0)))
            y1 = max(float(rec.data.get("dotY1", 0.0)), float(rec.data.get("dotY2", 0.0)))
            if (x1 - x0) >= 0.94 * sw and (y1 - y0) >= 0.94 * sh:
                continue
            if x0 < sx0 - 15.0 or x1 > sx1 + 15.0 or y0 < sy0 - 15.0 or y1 > sy1 + 15.0:
                return False
    return True


def assert_all_group_primitives_inside_frame(
    sch_doc: Any,
    frame_bbox: tuple[float, float, float, float],
    comp_ids: list[str],
    *,
    tol_mil: float = 2.0,
) -> bool:
    """Assert that every component's pins, symbol body, and visible labels lie inside `frame_bbox`."""
    fx0, fy0, fx1, fy1 = frame_bbox
    sym_bboxes = getattr(sch_doc, "symbol_body_bboxes", None) or {}
    for cid in comp_ids:
        c = sch_doc.components.get(cid)
        if c is None:
            continue
        tips = list(sch_doc.get_component_pin_tips(cid).values())
        xs = [c.x] + [pt[0] for pt in tips]
        ys = [c.y] + [pt[1] for pt in tips]
        sbb = sym_bboxes.get(c.symbol_uuid)
        if sbb is not None:
            rad = math.radians(c.rotation if c.y_axis_up else -c.rotation)
            ca, sa = math.cos(rad), math.sin(rad)
            for lx, ly in ((sbb[0], sbb[1]), (sbb[2], sbb[1]), (sbb[2], sbb[3]), (sbb[0], sbb[3])):
                rx = -(lx * ca - ly * sa) if c.is_mirror else (lx * ca - ly * sa)
                ry = lx * sa + ly * ca
                xs.append(c.x + rx)
                ys.append(c.y + ry)
        if min(xs) < fx0 - tol_mil or max(xs) > fx1 + tol_mil or min(ys) < fy0 - tol_mil or max(ys) > fy1 + tol_mil:
            raise AssertionError(
                f"Component {c.designator or cid} bounds ({min(xs):.1f},{min(ys):.1f})-({max(xs):.1f},{max(ys):.1f}) "
                f"exceed frame {frame_bbox}"
            )
    return True


def assert_sch_netlist_unchanged(
    before_existing_nets: dict[str, dict[str, str]],
    sch_doc: Any,
    expected_new_pins: dict[str, dict[str, str]],
) -> None:
    """Assert framing/wiring preserved exact expected nets on new parts and never merged pre-existing distinct nets."""
    def _norm(n: str) -> str:
        s = str(n or "").strip().upper()
        return "GND" if (s and is_ground_net_name(s)) else s

    for des, exp_map in expected_new_pins.items():
        actual = sch_doc.get_component_pin_nets(des)
        for pnum, exp_net in exp_map.items():
            if not str(exp_net or "").strip():
                continue
            act_net = actual.get(str(pnum), "")
            if _norm(act_net) != _norm(exp_net):
                raise RuntimeError(
                    f"Schematic netlist corruption on {des}.{pnum}: expected {exp_net!r}, got {act_net!r}"
                )

    from ..eprj3.sch_parser import _point_on_segment

    for cid, old_map in before_existing_nets.items():
        if cid not in sch_doc.components:
            continue
        comp_o = sch_doc.components[cid]
        tips_o = sch_doc.get_component_pin_tips(cid)
        cur_map = sch_doc.get_component_pin_nets(cid)
        for pnum, old_n in old_map.items():
            if not old_n:
                continue
            want_u = _norm(old_n)
            if _norm(cur_map.get(pnum, "")) == want_u:
                continue
            pt_o = tips_o.get(pnum)
            still_wired = pt_o is not None and any(
                _norm(wg.resolved_net or wg.net_name) == want_u
                and (not wg.page_uuid or not comp_o.page_uuid or wg.page_uuid == comp_o.page_uuid)
                and any(_point_on_segment(pt_o[0], pt_o[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments)
                for wg in sch_doc.wires.values()
            )
            if not still_wired:
                raise RuntimeError(
                    f"Pre-existing component {comp_o.designator or cid}.{pnum} mutated: "
                    f"{old_n!r} -> {cur_map.get(pnum, '')!r}"
                )


def _collect_pts_from_sym_rec(rec_type: str, d: dict[str, Any]) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    if rec_type == "RECT":
        pts.extend([
            (float(d.get("dotX1", d.get("x1", 0.0)) or 0.0), float(d.get("dotY1", d.get("y1", 0.0)) or 0.0)),
            (float(d.get("dotX2", d.get("x2", 0.0)) or 0.0), float(d.get("dotY2", d.get("y2", 0.0)) or 0.0)),
        ])
    elif rec_type in ("LINE", "ARC"):
        pts.extend([
            (float(d.get("startX", 0.0) or 0.0), float(d.get("startY", 0.0) or 0.0)),
            (float(d.get("endX", 0.0) or 0.0), float(d.get("endY", 0.0) or 0.0)),
        ])
    elif rec_type == "CIRCLE":
        cx, cy = float(d.get("cx", d.get("centerX", 0.0)) or 0.0), float(d.get("cy", d.get("centerY", 0.0)) or 0.0)
        r = abs(float(d.get("r", d.get("radius", 0.0)) or 0.0))
        pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
    elif rec_type == "POLY":
        for pt in (d.get("points") or []):
            if isinstance(pt, dict) and "x" in pt and "y" in pt:
                pts.append((float(pt["x"]), float(pt["y"])))
        raw_p = d.get("path") or []
        flat_p = raw_p[0] if (raw_p and isinstance(raw_p[0], list)) else raw_p
        k = 0
        while k + 1 < len(flat_p):
            if isinstance(flat_p[k], (int, float)) and isinstance(flat_p[k + 1], (int, float)):
                pts.append((float(flat_p[k]), float(flat_p[k + 1])))
                k += 2
            else:
                k += 1
    elif rec_type == "PIN":
        pts.append((float(d.get("x", 0.0) or 0.0), float(d.get("y", 0.0) or 0.0)))
    elif rec_type == "PART" and isinstance(d.get("BBOX"), list) and len(d["BBOX"]) >= 4:
        bb = [float(d["BBOX"][i]) for i in range(4)]
        pts.extend([(bb[0], bb[1]), (bb[2], bb[3])])
    return pts


def compute_symbol_body_bbox(recs: dict[tuple[str, str], Any]) -> tuple[float, float, float, float] | None:
    """Compute union local bounding box of all graphic primitives + PART.BBOX in a SYMBOL."""
    pts: list[tuple[float, float]] = []
    for rec in recs.values():
        if rec.data is None or not isinstance(rec.data, dict):
            continue
        if rec.rec_type in ("RECT", "POLY", "LINE", "ARC", "CIRCLE", "PIN", "PART"):
            pts.extend(_collect_pts_from_sym_rec(rec.rec_type, rec.data))
    if not pts:
        return None
    return (
        round(min(p[0] for p in pts), 2),
        round(min(p[1] for p in pts), 2),
        round(max(p[0] for p in pts), 2),
        round(max(p[1] for p in pts), 2),
    )


def compute_sch_net_split_plan(
    sch_doc: Any,
    old_net: str,
    branch_pin_groups: dict[str, set[tuple[str, str]]],
    *,
    upstream_net: str = "",
) -> dict[str, Any]:
    """Slice shared wires at collinear pins and partition atomic edges without breaking same-net connections."""
    from ..eprj3.sch_parser import _point_on_segment, transform_symbol_pin

    old_u = old_net.strip().upper()
    up_net = upstream_net.strip() or old_net.strip()
    pin_target_by_key: dict[tuple[str, str], str] = {}
    for bnet, pairs in branch_pin_groups.items():
        for des, pnum in pairs:
            pin_target_by_key[(des.strip().upper(), str(pnum).strip())] = bnet.strip()

    # Locate explicitly moved pins + pins currently on old_net
    pin_entries: list[tuple[Any, Any, tuple[float, float], str]] = []
    explicit_pts: list[tuple[str, tuple[float, float], str]] = []
    seen_cp: set[tuple[str, str]] = set()
    for comp in sch_doc.components.values():
        if comp.is_drawing_frame or comp.is_net_flag:
            continue
        des_u = (comp.designator or "").strip().upper()
        p_nets = sch_doc.get_component_pin_nets(comp.id)
        for pin in sch_doc.get_symbol_pins_for_component(comp).values():
            pnum = (pin.pin_number or pin.pin_id).strip()
            cur_n = (p_nets.get(pnum) or "").strip()
            k_pair = (des_u, pnum)
            if k_pair in pin_target_by_key or cur_n.upper() == old_u:
                pt = transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
                t_net = pin_target_by_key.get(k_pair, up_net)
                pin_entries.append((comp, pin, pt, t_net))
                seen_cp.add((comp.id, pin.pin_id))
                if k_pair in pin_target_by_key:
                    explicit_pts.append((comp.page_uuid, pt, cur_n.upper()))

    def _pt_key(pt: tuple[float, float]) -> tuple[int, int]:
        return (int(round(pt[0] * 2.0)), int(round(pt[1] * 2.0)))

    # Select ONLY wires on old_net, unnamed/auto wires touching split pins, or wires touching an explicit moved pin on its pre-split net
    target_wires = []
    for wg in sch_doc.wires.values():
        w_raw = (wg.resolved_net or wg.net_name or "").strip()
        w_u = w_raw.upper()
        if w_u == old_u:
            target_wires.append(wg)
            continue
        touches_old_or_unnamed = (not w_u or w_u.startswith("$")) and any(
            _point_on_segment(pt[0], pt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
            for s in wg.segments
            for _c, _p, pt, _tn in pin_entries
            if not wg.page_uuid or not _c.page_uuid or wg.page_uuid == _c.page_uuid
        )
        touches_explicit = any(
            (not wg.page_uuid or not e_pid or wg.page_uuid == e_pid)
            and (not w_u or w_u == e_curn)
            and _point_on_segment(e_pt[0], e_pt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6)
            for s in wg.segments
            for e_pid, e_pt, e_curn in explicit_pts
        )
        if touches_old_or_unnamed or touches_explicit:
            target_wires.append(wg)

    # Ensure any un-moved sibling pin touching a matched target_wire retains its original wire net (never stranded)
    for wg in target_wires:
        w_keep_net = (wg.resolved_net or wg.net_name or up_net).strip() or up_net
        if w_keep_net.upper() == old_u:
            w_keep_net = up_net
        for comp in sch_doc.components.values():
            if comp.is_drawing_frame or comp.is_net_flag:
                continue
            if wg.page_uuid and comp.page_uuid and wg.page_uuid != comp.page_uuid:
                continue
            des_u = (comp.designator or "").strip().upper()
            for pin in sch_doc.get_symbol_pins_for_component(comp).values():
                if (comp.id, pin.pin_id) in seen_cp:
                    continue
                pnum = (pin.pin_number or pin.pin_id).strip()
                if (des_u, pnum) in pin_target_by_key:
                    continue
                pt = transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
                if any(_point_on_segment(pt[0], pt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments):
                    pin_entries.append((comp, pin, pt, w_keep_net))
                    seen_cp.add((comp.id, pin.pin_id))

    pin_at_pt: dict[tuple[int, int], list[str]] = {}
    for _c, _p, pt, tn in pin_entries:
        pin_at_pt.setdefault(_pt_key(pt), []).append(tn)

    wire_plans: list[dict[str, Any]] = []
    kept_pin_keys: set[tuple[int, int, str]] = set()
    for wg in target_wires:
        pid = wg.page_uuid
        split_pts: list[tuple[float, float]] = [(pt[0], pt[1]) for c, _p, pt, _tn in pin_entries if not pid or not c.page_uuid or pid == c.page_uuid]
        for s in wg.segments:
            split_pts.extend([(s.start_x, s.start_y), (s.end_x, s.end_y)])

        # Slice every segment collinearly at all intermediate split_pts
        atomic_edges: list[tuple[tuple[float, float], tuple[float, float]]] = []
        for s in wg.segments:
            dx, dy = s.end_x - s.start_x, s.end_y - s.start_y
            L2 = dx * dx + dy * dy
            if L2 < 1e-6:
                continue
            on_seg: list[tuple[float, tuple[float, float]]] = [(0.0, (s.start_x, s.start_y)), (1.0, (s.end_x, s.end_y))]
            for qx, qy in split_pts:
                if _point_on_segment(qx, qy, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6):
                    t = max(0.0, min(1.0, ((qx - s.start_x) * dx + (qy - s.start_y) * dy) / L2))
                    if 0.001 < t < 0.999 and math.hypot(qx - s.start_x, qy - s.start_y) > 0.6 and math.hypot(qx - s.end_x, qy - s.end_y) > 0.6:
                        on_seg.append((t, (qx, qy)))
            on_seg.sort(key=lambda item: item[0])
            dedup: list[tuple[float, float]] = []
            for _, pt_s in on_seg:
                if not dedup or math.hypot(pt_s[0] - dedup[-1][0], pt_s[1] - dedup[-1][1]) > 0.6:
                    dedup.append(pt_s)
            for i in range(len(dedup) - 1):
                atomic_edges.append((dedup[i], dedup[i + 1]))

        # Build node adjacency & group pin nodes by target net
        node_xy: dict[tuple[int, int], tuple[float, float]] = {}
        adj: dict[tuple[int, int], set[tuple[int, int]]] = {}
        for p0, p1 in atomic_edges:
            k0, k1 = _pt_key(p0), _pt_key(p1)
            node_xy.setdefault(k0, p0)
            node_xy.setdefault(k1, p1)
            adj.setdefault(k0, set()).add(k1)
            adj.setdefault(k1, set()).add(k0)

        # Find spanning tree connecting same-net pins (without crossing pins of another net)
        pins_by_tnet: dict[str, list[tuple[int, int]]] = {}
        for pk, tns in pin_at_pt.items():
            if pk in node_xy and len(set(tns)) == 1:
                pins_by_tnet.setdefault(tns[0], []).append(pk)

        kept_edges: list[tuple[tuple[float, float], tuple[float, float], str]] = []
        claimed_junctions: dict[tuple[int, int], str] = {}
        sorted_tnets = sorted(pins_by_tnet.items(), key=lambda kv: (-len(kv[1]), 0 if kv[0] != up_net else 1, kv[0]))
        for tnet, pnodes in sorted_tnets:
            if len(pnodes) < 2:
                continue
            pset = set(pnodes)
            edges_for_net: set[tuple[tuple[int, int], tuple[int, int]]] = set()
            seen_pins: set[tuple[int, int]] = set()
            for start_k in pnodes:
                if start_k in seen_pins:
                    continue
                parent: dict[tuple[int, int], tuple[int, int] | None] = {start_k: None}
                q = [start_k]
                found_targets: list[tuple[int, int]] = []
                while q:
                    cur = q.pop(0)
                    if cur in pset:
                        seen_pins.add(cur)
                        if cur != start_k:
                            found_targets.append(cur)
                    for nb in adj.get(cur, ()):
                        if nb in parent:
                            continue
                        nb_tns = pin_at_pt.get(nb, [])
                        if nb_tns and any(nt != tnet for nt in nb_tns):
                            continue
                        if claimed_junctions.get(nb) not in (None, tnet):
                            continue
                        parent[nb] = cur
                        q.append(nb)
                for tgt in found_targets:
                    cur = tgt
                    while parent.get(cur) is not None:
                        prv = parent[cur]
                        assert prv is not None
                        ek = (prv, cur) if prv <= cur else (cur, prv)
                        edges_for_net.add(ek)
                        if cur not in pin_at_pt:
                            claimed_junctions[cur] = tnet
                        if prv not in pin_at_pt:
                            claimed_junctions[prv] = tnet
                        cur = prv
            for k0, k1 in sorted(edges_for_net):
                kept_edges.append((node_xy[k0], node_xy[k1], tnet))
                kept_pin_keys.add((k0[0], k0[1], tnet))
                kept_pin_keys.add((k1[0], k1[1], tnet))

        wire_plans.append({"wire_id": wg.id, "page_uuid": pid, "kept_edges": kept_edges})

    stub_pins = [
        (c, pin, pt, tn)
        for c, pin, pt, tn in pin_entries
        if (_pt_key(pt)[0], _pt_key(pt)[1], tn) not in kept_pin_keys
    ]
    return {"wire_plans": wire_plans, "stub_pins": stub_pins}


def build_netflag_symbol_and_device(
    sym_uuid: str,
    dev_uuid: str,
    net_name: str,
    is_gnd: bool,
    *,
    client: str,
    fmt_dochead: Callable[[str, str, str], str],
    fmt_rec: Callable[[str, str, int, dict[str, Any] | None], str],
    include_poly: bool = False,
) -> tuple[list[str], list[str], str, dict[str, Any], dict[str, Any]]:
    """Build native EasyEDA V3 1-pin NetPort/GND `SYMBOL` (docType=18) + non-BOM `DEVICE` blocks."""
    part_id = "pid8a0e77bacb214e"
    net_clean = str(net_name or ("GND" if is_gnd else "VCC")).strip()
    sym_title = "Ground-GND" if is_gnd else f"Power-{net_clean}"
    pin_rot = 270 if is_gnd else 90
    bbox = [-10, -19, 10, 0] if is_gnd else [-8, 0, 8, 12]
    tags = ["电源", "GND", "网络标识"] if is_gnd else ["电源", "网络标识"]

    def _s_attr(aid: str, tk: int, pid: str, key: str, val: str, vis: bool = False) -> str:
        return fmt_rec(
            "ATTR",
            aid,
            tk,
            {
                "partId": part_id, "groupId": "", "locked": False, "zIndex": tk, "parentId": pid,
                "key": key, "value": val, "keyVisible": False, "valueVisible": vis,
                "x": None, "y": None, "rotation": 0, "color": None, "fillColor": None,
                "fontFamily": None, "fontSize": 10, "strikeout": False, "underline": False,
                "italic": False, "fontWeight": False, "align": "CENTER_MIDDLE",
            },
        )

    sym_lines = [
        fmt_dochead("SYMBOL", sym_uuid, client or "rf_pilot"),
        fmt_rec("META", "META", 1, {"title": sym_title, "description": "", "tags": tags, "docType": 18, "source": ""}),
        fmt_rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        fmt_rec("PART", part_id, 2, {"BBOX": bbox, "title": ""}),
        _s_attr("e1", 3, "", "Symbol", sym_title),
        fmt_rec("PIN", "e15", 4, {"partId": part_id, "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": 0, "y": 0, "length": 10, "rotation": pin_rot, "color": None, "pinShape": "NONE"}),
        _s_attr("e16", 5, "e15", "Pin Name", "Pin1"),
        _s_attr("e17", 6, "e15", "Pin Number", "1"),
        _s_attr("e18", 7, "e15", "Pin Type", "IN"),
        _s_attr("e19", 8, "", "Global Net Name", net_clean),
        _s_attr("e20", 9, "", "Name", net_clean, vis=True),
    ]
    if include_poly:
        bars = [(10.0, -10.0), (6.0, -14.0), (2.5, -18.0)] if is_gnd else [(8.0, 10.0)]
        for bi, (hw, by) in enumerate(bars, start=10):
            sym_lines.append(
                fmt_rec("POLY", f"eb{bi}", bi, {"partId": part_id, "groupId": "", "locked": False, "zIndex": bi, "points": [{"x": -hw, "y": by}, {"x": hw, "y": by}], "closed": False, "strokeColor": None, "strokeStyle": "SOLID", "fillColor": None, "strokeWidth": 1.5, "fillStyle": "NONE", "startShape": None, "endShape": None})
            )

    dev_attrs = {"Symbol": sym_uuid, "Global Net Name": net_clean, "Name": net_clean, "Add into BOM": "no", "Convert to PCB": "no"}
    dev_meta = {"title": sym_title, "tags": tags, "source": "", "images": [], "attributes": dev_attrs}
    dev_lines = [fmt_dochead("DEVICE", dev_uuid, client or "rf_pilot"), fmt_rec("META", "META", 1, dev_meta)]
    sym_meta = {"title": sym_title, "tags": tags, "docType": 18}
    return sym_lines, dev_lines, part_id, sym_meta, dev_meta


def sync_unnamed_pcb_anon_sch_wires(pcb_doc: Any, sch_patcher: Any) -> list[str]:
    """Label any unnamed core schematic WIREs whose PCB pads carry `$*` nets (fixes `[null, '$1N*']` parity drift)."""
    if sch_patcher is None or pcb_doc is None:
        return []
    from ..eprj3.geometry import pad_belongs_to_comp_id

    by_net: dict[str, tuple[str, list[tuple[str, str]]]] = {}
    for p in pcb_doc.pads.values():
        pnet = (p.net_name or "").strip()
        if not pnet.startswith("$") or is_ground_net_name(pnet):
            continue
        owner = next((c for c in pcb_doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
        if owner is not None and owner.designator:
            _, pairs = by_net.setdefault(pnet.upper(), (pnet, []))
            pairs.append((owner.designator.strip(), str(p.num).strip()))
    labeled: list[str] = []
    for _nu, (pnet, pairs) in sorted(by_net.items()):
        if len(pairs) < 2:
            continue
        if any(not (sch_patcher.doc.get_component_pin_nets(d).get(pn) or "").strip() for d, pn in pairs):
            labeled.extend(sch_patcher.ensure_anon_core_wire_labeled(pnet, pairs))
    return labeled


def nudge_exclusive_pin_netflag_helper(
    sch_patcher: Any, comp_id: str, old_pt: tuple[float, float], new_pt: tuple[float, float], dx: float, dy: float
) -> bool:
    """Translate an exclusive GND/NetFlag (and add/shift a >=15 mil wire so OVERLAPPIN=0 & CHECKFLOATPIN=0)."""
    from ..eprj3.sch_parser import _point_on_segment, transform_pin_outward_dir, transform_symbol_pin

    sdoc = sch_patcher.doc
    comp = sdoc.components.get(comp_id)
    if comp is None:
        return False
    pid = comp.page_uuid or sch_patcher._default_page_uuid
    if any(not h[0].is_net_flag for h in sch_patcher._find_other_pins_at(old_pt[0], old_pt[1], comp_id, "", pid, tol=2.0)):
        return False
    nf_tips = lambda nf: list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]
    wgs = [
        wg for wg in sdoc.wires.values()
        if (not pid or not wg.page_uuid or wg.page_uuid == pid)
        and any(_point_on_segment(old_pt[0], old_pt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=2.0) for s in wg.segments)
    ]
    def _place_nf_15mil_away(nf_comp: Any, wire_net: str = "") -> None:
        odx, ody = 0.0, 1.0
        for sp in sdoc.get_symbol_pins_for_component(comp).values():
            pt_c = transform_symbol_pin(sp, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
            if math.hypot(pt_c[0] - new_pt[0], pt_c[1] - new_pt[1]) <= 2.0:
                odx, ody = transform_pin_outward_dir(sp, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
                break
        else:
            vx, vy = new_pt[0] - comp.x, new_pt[1] - comp.y
            vn = math.hypot(vx, vy)
            if vn > 1e-6:
                odx, ody = round(vx / vn, 4), round(vy / vn, 4)
        cur_nf = nf_tips(nf_comp)[0]
        flag_pt = (round(new_pt[0] + odx * 15.0, 4), round(new_pt[1] + ody * 15.0, 4))
        sch_patcher.nudge_component(nf_comp.id, flag_pt[0] - cur_nf[0], flag_pt[1] - cur_nf[1])
        sch_patcher.add_wire([new_pt, nf_tips(nf_comp)[0]], net_name=wire_net, page_uuid=pid)

    if not wgs:
        hits = [
            nf for nf in sdoc.components.values()
            if nf.is_net_flag and (not pid or not nf.page_uuid or nf.page_uuid == pid)
            and any(math.hypot(nx - old_pt[0], ny - old_pt[1]) <= 2.0 for nx, ny in nf_tips(nf))
            and not sch_patcher._netflag_used_by_other_wires(nf, "", pid)
        ]
        if len(hits) == 1:
            _place_nf_15mil_away(hits[0])
            return True
        return False
    if len(wgs) == 1 and not any(not h[0].is_net_flag for s in wgs[0].segments for h in sch_patcher._find_other_pins_on_segment(s, comp_id, "", pid, tol=1.5)):
        wg = wgs[0]
        hits = [
            nf for nf in sdoc.components.values()
            if nf.is_net_flag and (not pid or not nf.page_uuid or nf.page_uuid == pid)
            and any(_point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=1.5) for nx, ny in nf_tips(nf) for s in wg.segments)
            and not sch_patcher._netflag_used_by_other_wires(nf, wg.id, pid)
        ]
        if len(hits) == 1:
            sch_patcher.delete_wire(wg.id)
            sch_patcher.nudge_component(hits[0].id, dx, dy)
            moved_nf = nf_tips(hits[0])[0]
            if math.hypot(new_pt[0] - moved_nf[0], new_pt[1] - moved_nf[1]) < 5.0:
                _place_nf_15mil_away(hits[0], wg.net_name)
            else:
                sch_patcher.add_wire([new_pt, moved_nf], net_name=wg.net_name, page_uuid=pid)
            return True
    return False


def build_sch_label_candidates(
    sch_doc: Any,
    tb_entry: dict[str, Any],
    obs: dict[str, Any],
    text_w_fn: Callable[[str, float], float],
) -> list[tuple[float, float, float, str]]:
    """Generate `(x, y, rot, align)` placement candidates for wire NETs, component ATTRs, and NetFlag Names."""
    pid, key, text, fs = tb_entry["parent_id"], tb_entry["key"], tb_entry["text"], tb_entry["font_size"]
    tw = text_w_fn(text, fs)
    th = fs * 1.15
    cands: list[tuple[float, float, float, str]] = []
    if key == "NET" and pid in sch_doc.wires:
        for seg in sch_doc.wires[pid].segments:
            dx_s, dy_s = seg.end_x - seg.start_x, seg.end_y - seg.start_y
            sl_s = max(math.hypot(dx_s, dy_s), 1.0)
            ux, uy, horiz = dx_s / sl_s, dy_s / sl_s, abs(dx_s) >= abs(dy_s)
            anchors = [(seg.start_x + t_val * dx_s, seg.start_y + t_val * dy_s) for t_val in (0.5, 0.25, 0.75, 0.0, 1.0)]
            anchors += [(seg.start_x + ext * ux, seg.start_y + ext * uy) for ext in (-15.0, sl_s + 15.0, -30.0, sl_s + 30.0, -45.0, sl_s + 45.0)]
            for bx, by in anchors:
                for off in (12.0, 15.0, 20.0, 25.0, 35.0, 50.0, 65.0):
                    if horiz:
                        lx = round(bx - 0.5 * tw, 2)
                        cands.extend([
                            (lx, round(by - off, 2), 0.0, "LEFT_BOTTOM"),
                            (lx, round(by + off + fs, 2), 0.0, "LEFT_BOTTOM"),
                            (lx, round(by + off, 2), 0.0, "LEFT_BOTTOM"),
                            (lx, round(by - off - fs, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx + off, 2), round(by - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx - off - tw, 2), round(by - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx + off, 2), round(by - 0.5 * tw, 2), 90.0, "LEFT_BOTTOM"),
                        ])
                    else:
                        cands.extend([
                            (round(bx + off, 2), round(by - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx - off - tw, 2), round(by - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx - 0.5 * tw, 2), round(by - off, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx - 0.5 * tw, 2), round(by + off + th, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx + off, 2), round(by - 0.5 * tw, 2), 90.0, "LEFT_BOTTOM"),
                        ])
    elif pid in obs["component_boxes"]:
        cx0, cy0, cx1, cy1 = obs["component_boxes"][pid]
        cx, cy = 0.5 * (cx0 + cx1), 0.5 * (cy0 + cy1)
        for ring in (4.0, 10.0, 16.0, 24.0, 34.0, 48.0, 64.0, 80.0):
            cands.extend([
                (round(cx0 - ring - tw, 2), round(cy - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), round(cy - 0.5 * th, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx - 0.5 * tw, 2), round(cy0 - ring - th, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx - 0.5 * tw, 2), round(cy1 + ring, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx0 - ring - tw, 2), round(cy0 - ring - th, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), round(cy0 - ring - th, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx0 - ring - tw, 2), round(cy1 + ring, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), round(cy1 + ring, 2), 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), round(cy0, 2), 90.0, "LEFT_BOTTOM"),
                (round(cx0 - ring, 2), round(cy0, 2), 90.0, "LEFT_BOTTOM"),
            ])
    elif pid in sch_doc.components and sch_doc.components[pid].is_net_flag:
        nf = sch_doc.components[pid]
        for off in (10.0, 16.0, 22.0):
            cands.extend([
                (round(nf.x - off, 2), round(nf.y, 2), 0.0, "RIGHT_MIDDLE"),
                (round(nf.x + off, 2), round(nf.y, 2), 0.0, "LEFT_MIDDLE"),
                (round(nf.x, 2), round(nf.y - off, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x, 2), round(nf.y + off, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x - off, 2), round(nf.y - 10.0, 2), 0.0, "RIGHT_MIDDLE"),
                (round(nf.x + off, 2), round(nf.y - 10.0, 2), 0.0, "LEFT_MIDDLE"),
            ])
    return cands


def prune_orphaned_netflags(
    sch_patcher: Any,
    candidate_nf_ids: list[str],
    *,
    migrated_pts: list[tuple[float, float]] = (),
    old_net_u: str = "",
) -> list[str]:
    """Delete any NetFlag left orphaned after deleting/splitting a wire or migrating a pin away from `old_net`."""
    sdoc = sch_patcher.doc
    removed: list[str] = []
    seen: set[str] = set()
    for nfid in candidate_nf_ids:
        if nfid in seen or nfid not in sdoc.components:
            continue
        seen.add(nfid)
        nf = sdoc.components[nfid]
        if not nf.is_net_flag:
            continue
        pid = nf.page_uuid or sch_patcher._default_page_uuid
        nf_u = (nf.global_net_name or "").strip().upper()
        if old_net_u and nf_u and nf_u != old_net_u:
            continue
        if sch_patcher._netflag_used_by_other_wires(nf, "", pid):
            continue
        nf_pts = list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]
        # Keep only if directly abutting a non-migrated electrical pin
        abut_elec = any(
            not h[0].is_net_flag
            and not any(math.hypot(pt[0] - mp[0], pt[1] - mp[1]) <= 1.0 for mp in migrated_pts)
            for pt in nf_pts
            for h in sch_patcher._find_other_pins_at(pt[0], pt[1], nf.id, "", pid, tol=1.0)
        )
        if not abut_elec:
            sch_patcher.delete_component(nf.id)
            removed.append(nf.id)
    return removed





