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
            sch_patcher.shift_drawing_symbol_geometry(sym_u, dx=dx, dy=0.0, new_w=new_w, new_h=new_h, is_neg_y=is_neg_y)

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


def box_to_box_dist(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    return math.hypot(max(0.0, max(a[0] - b[2], b[0] - a[2])), max(0.0, max(a[1] - b[3], b[1] - a[3])))


def box_to_wire_dist(box: tuple[float, float, float, float], segs: list[Any]) -> float:
    x0, y0, x1, y1 = box
    edges = ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0))
    best = float("inf")
    for s in segs:
        if _seg_intersects_aabb(s.start_x, s.start_y, s.end_x, s.end_y, x0, y0, x1, y1):
            return 0.0
        for ex0, ey0, ex1, ey1 in edges:
            d = _seg_seg_dist(s.start_x, s.start_y, s.end_x, s.end_y, ex0, ey0, ex1, ey1)
            if d < best:
                best = d
    return best


def is_closer_to_other_comp(
    cbox: tuple[float, float, float, float],
    own_cid: str,
    tight_boxes: dict[str, tuple[float, float, float, float]],
) -> bool:
    own_b = tight_boxes.get(own_cid)
    if own_b is None:
        return False
    lcx, lcy = 0.5 * (cbox[0] + cbox[2]), 0.5 * (cbox[1] + cbox[3])
    own_ed = box_to_box_dist(cbox, own_b)
    own_cd = math.hypot(lcx - 0.5 * (own_b[0] + own_b[2]), lcy - 0.5 * (own_b[1] + own_b[3]))
    for ocid, ob in tight_boxes.items():
        if ocid == own_cid:
            continue
        oed = box_to_box_dist(cbox, ob)
        if oed < own_ed - 0.5:
            return True
        if abs(oed - own_ed) <= 0.5:
            ocd = math.hypot(lcx - 0.5 * (ob[0] + ob[2]), lcy - 0.5 * (ob[1] + ob[3]))
            if ocd < own_cd - 0.5:
                return True
    return False


def resolve_attr_display_text(sch_doc: Any, pid: str, key: str, d_src: dict[str, Any]) -> str:
    """Resolve visible display string for a schematic ATTR, including EasyEDA inherited `={...}` templates."""
    vis = d_src.get("valueVisible")
    if vis is False:
        return ""
    if key not in ("Designator", "Name", "Value", "NET") and vis is not True:
        return ""
    val = str(d_src.get("value") or "").strip()
    if val and not (val.startswith("={") and val.endswith("}")):
        return val
    if (vis is True or (val.startswith("={") and val.endswith("}"))) and key in ("Name", "Value", "Designator") and pid in sch_doc.components:
        comp = sch_doc.components[pid]
        dmeta = sch_doc.device_meta.get(comp.device_uuid) or {}
        dattrs = dmeta.get("attributes") if isinstance(dmeta.get("attributes"), dict) else {}
        tpl = val if (val.startswith("={") and val.endswith("}")) else str(dattrs.get(key) or "").strip()
        if tpl.startswith("={") and tpl.endswith("}"):
            ref_k = tpl[2:-1].strip()
            resolved = str(comp.attrs.get(ref_k) or dattrs.get(ref_k) or "").strip()
            if resolved:
                return resolved
        elif tpl and not tpl.startswith("={"):
            return tpl
        if key == "Name":
            return str(comp.attrs.get("Name") or comp.attrs.get("Value") or comp.attrs.get("Manufacturer Part") or dmeta.get("title") or "").strip()
        return str(comp.attrs.get(key) or "").strip()
    return ""


def build_sch_label_candidates(
    sch_doc: Any,
    tb_entry: dict[str, Any],
    obs: dict[str, Any],
    text_w_fn: Callable[[str, float], float],
) -> list[tuple[float, float, float, str]]:
    """Generate `(x, y, rot, align)` placement candidates for wire NETs, component ATTRs, and NetFlag Names."""
    pid, key, text, fs = tb_entry["parent_id"], tb_entry["key"], tb_entry["text"], tb_entry["font_size"]
    y_down = bool(obs.get("y_down", False))
    tw = text_w_fn(text, fs)
    th = fs * 1.15
    cands: list[tuple[float, float, float, str]] = []
    if key == "NET" and pid in sch_doc.wires:
        cands_h: list[tuple[float, float, float, str]] = []
        cands_v: list[tuple[float, float, float, str]] = []
        for seg in sch_doc.wires[pid].segments:
            dx_s, dy_s = seg.end_x - seg.start_x, seg.end_y - seg.start_y
            sl_s = max(math.hypot(dx_s, dy_s), 1.0)
            ux, uy, horiz = dx_s / sl_s, dy_s / sl_s, abs(dx_s) >= abs(dy_s)
            anchors = [(seg.start_x + t_val * dx_s, seg.start_y + t_val * dy_s) for t_val in (0.5, 0.25, 0.75, 0.0, 1.0)]
            anchors += [(seg.start_x + ext * ux, seg.start_y + ext * uy) for ext in (0.0, -8.0, sl_s + 8.0)]
            for bx, by in anchors:
                mid_y = round(by + (0.5 * th if y_down else -0.5 * th), 2)
                for off in (4.0, 6.0, 10.0, 12.0, 14.0, 18.0, 22.0):
                    if horiz:
                        lx = round(bx - 0.5 * tw, 2)
                        if y_down:
                            # Explicitly probe BOTH sides: -off (above wire) & +off (below wire)
                            cands_h.extend([
                                (lx, round(by - off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by - off, 2), 0.0, "CENTER_BOTTOM"),
                                (lx, round(by + off, 2), 0.0, "LEFT_TOP"),
                                (round(bx, 2), round(by + off, 2), 0.0, "CENTER_TOP"),
                                (lx, round(by + off + th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by + off + th, 2), 0.0, "CENTER_BOTTOM"),
                                (lx, round(by - off - th, 2), 0.0, "LEFT_TOP"),
                                (round(bx, 2), round(by - off - th, 2), 0.0, "CENTER_TOP"),
                                (round(bx, 2), round(by - off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx - tw, 2), round(by - off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by + off + th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx - tw, 2), round(by + off + th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by + off, 2), 0.0, "LEFT_TOP"),
                                (round(bx - tw, 2), round(by + off, 2), 0.0, "LEFT_TOP"),
                                (round(bx + off, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                                (round(bx - off - tw, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                            ])
                        else:
                            cands_h.extend([
                                (lx, round(by + off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by + off, 2), 0.0, "CENTER_BOTTOM"),
                                (lx, round(by - off, 2), 0.0, "LEFT_TOP"),
                                (round(bx, 2), round(by - off, 2), 0.0, "CENTER_TOP"),
                                (lx, round(by - off - th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by - off - th, 2), 0.0, "CENTER_BOTTOM"),
                                (lx, round(by + off + th, 2), 0.0, "LEFT_TOP"),
                                (round(bx, 2), round(by + off + th, 2), 0.0, "CENTER_TOP"),
                                (round(bx, 2), round(by + off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx - tw, 2), round(by + off, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by - off - th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx - tw, 2), round(by - off - th, 2), 0.0, "LEFT_BOTTOM"),
                                (round(bx, 2), round(by - off, 2), 0.0, "LEFT_TOP"),
                                (round(bx - tw, 2), round(by - off, 2), 0.0, "LEFT_TOP"),
                                (round(bx + off, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                                (round(bx - off - tw, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                            ])
                        cands_v.append((round(bx + off + th, 2), round(by + (0.5 * tw if y_down else -0.5 * tw), 2), 90.0, "LEFT_BOTTOM"))
                    else:
                        lx = round(bx - 0.5 * tw, 2)
                        cands_h.extend([
                            (round(bx + off, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                            (round(bx - off - tw, 2), mid_y, 0.0, "LEFT_BOTTOM"),
                            (round(bx + off, 2), round(by, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx + off, 2), round(by, 2), 0.0, "LEFT_TOP"),
                            (round(bx - off - tw, 2), round(by, 2), 0.0, "LEFT_BOTTOM"),
                            (round(bx - off - tw, 2), round(by, 2), 0.0, "LEFT_TOP"),
                            (lx, round(by - off, 2), 0.0, "LEFT_BOTTOM" if y_down else "LEFT_TOP"),
                            (round(bx, 2), round(by - off, 2), 0.0, "CENTER_BOTTOM" if y_down else "CENTER_TOP"),
                            (lx, round(by + off, 2), 0.0, "LEFT_TOP" if y_down else "LEFT_BOTTOM"),
                            (round(bx, 2), round(by + off, 2), 0.0, "CENTER_TOP" if y_down else "CENTER_BOTTOM"),
                            (round(bx - tw, 2), round(by - off, 2), 0.0, "LEFT_BOTTOM" if y_down else "LEFT_TOP"),
                            (round(bx, 2), round(by - off, 2), 0.0, "LEFT_BOTTOM" if y_down else "LEFT_TOP"),
                            (round(bx - tw, 2), round(by + off, 2), 0.0, "LEFT_TOP" if y_down else "LEFT_BOTTOM"),
                            (round(bx, 2), round(by + off, 2), 0.0, "LEFT_TOP" if y_down else "LEFT_BOTTOM"),
                        ])
                        cands_v.append((round(bx + off + th, 2), round(by + (0.5 * tw if y_down else -0.5 * tw), 2), 90.0, "LEFT_BOTTOM"))
        cands.extend(cands_h)
        cands.extend(cands_v)
    elif pid in (obs.get("tight_component_boxes") or obs["component_boxes"]):
        cbox_map = obs.get("tight_component_boxes") or obs["component_boxes"]
        cx0, cy0, cx1, cy1 = cbox_map[pid]
        cx, cy = 0.5 * (cx0 + cx1), 0.5 * (cy0 + cy1)
        rot90_cands: list[tuple[float, float, float, str]] = []
        y_mid_c = round(cy + (0.5 * th if y_down else -0.5 * th), 2)
        for ring in (4.0, 8.0, 12.0, 16.0, 22.0):
            # Strictly horizontal 0-deg outside -Y and +Y sides FIRST (y_down-aware LEFT_BOTTOM anchors)
            y_neg = round(cy0 - ring, 2) if y_down else round(cy0 - ring - th, 2)
            y_pos = round(cy1 + ring + th, 2) if y_down else round(cy1 + ring, 2)
            cands.extend([
                (round(cx - 0.5 * tw, 2), y_neg, 0.0, "LEFT_BOTTOM"),
                (round(cx - 0.5 * tw, 2), y_pos, 0.0, "LEFT_BOTTOM"),
            ])
            if ring <= 16.0:
                for dx_s in (-8.0, 8.0):
                    cands.extend([
                        (round(cx - 0.5 * tw + dx_s, 2), y_neg, 0.0, "LEFT_BOTTOM"),
                        (round(cx - 0.5 * tw + dx_s, 2), y_pos, 0.0, "LEFT_BOTTOM"),
                    ])
            cands.extend([
                (round(cx0 - ring - tw, 2), y_mid_c, 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), y_mid_c, 0.0, "LEFT_BOTTOM"),
                (round(cx0 - ring - tw, 2), y_neg, 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), y_neg, 0.0, "LEFT_BOTTOM"),
                (round(cx0 - ring - tw, 2), y_pos, 0.0, "LEFT_BOTTOM"),
                (round(cx1 + ring, 2), y_pos, 0.0, "LEFT_BOTTOM"),
            ])
            if ring <= 16.0:
                y_r90 = round(cy + (0.5 * tw if y_down else -0.5 * tw), 2)
                rot90_cands.extend([
                    (round(cx1 + ring + th, 2), y_r90, 90.0, "LEFT_BOTTOM"),
                    (round(cx0 - ring, 2), y_r90, 90.0, "LEFT_BOTTOM"),
                ])
        cands.extend(rot90_cands)
    elif pid in sch_doc.components and sch_doc.components[pid].is_net_flag:
        nf = sch_doc.components[pid]
        tip_y, up_s, bar_box = netflag_bar_geometry(nf, text)
        raw_cands: list[tuple[float, float, float, str]] = []
        for vy in (8.0, 12.0, 16.0, 20.0, 24.0, 27.0):
            raw_cands.extend([
                (round(nf.x, 2), round(tip_y - up_s * vy, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x, 2), round(tip_y + up_s * vy, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x, 2), round(nf.y - up_s * vy, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x, 2), round(nf.y + up_s * vy, 2), 0.0, "CENTER_MIDDLE"),
            ])
        for hx in (10.0, 14.0, 18.0, 22.0, 26.0):
            raw_cands.extend([
                (round(nf.x - hx, 2), round(tip_y, 2), 0.0, "RIGHT_MIDDLE"),
                (round(nf.x + hx, 2), round(tip_y, 2), 0.0, "LEFT_MIDDLE"),
                (round(nf.x - hx, 2), round(nf.y, 2), 0.0, "RIGHT_MIDDLE"),
                (round(nf.x + hx, 2), round(nf.y, 2), 0.0, "LEFT_MIDDLE"),
            ])
        # Extra side clearance for 90/270-degree horizontally-oriented NetFlags
        if abs(bar_box[2] - bar_box[0]) > 21.0:
            raw_cands.extend([
                (round(bar_box[2] + 6.0, 2), round(nf.y, 2), 0.0, "LEFT_MIDDLE"),
                (round(bar_box[0] - 6.0, 2), round(nf.y, 2), 0.0, "RIGHT_MIDDLE"),
            ])
        for dx_c in (-6.0, 6.0, -8.0, 8.0):
            raw_cands.extend([
                (round(nf.x + dx_c, 2), round(tip_y + up_s * 8.0, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x + dx_c, 2), round(tip_y - up_s * 14.0, 2), 0.0, "CENTER_MIDDLE"),
                (round(nf.x + dx_c, 2), round(nf.y - up_s * 12.0, 2), 0.0, "CENTER_MIDDLE"),
            ])
        for hx in (10.0, 15.0, 20.0):
            for vy in (6.0, 12.0, 16.0):
                raw_cands.extend([
                    (round(nf.x - hx, 2), round(tip_y + up_s * vy, 2), 0.0, "RIGHT_MIDDLE"),
                    (round(nf.x + hx, 2), round(tip_y + up_s * vy, 2), 0.0, "LEFT_MIDDLE"),
                    (round(nf.x - hx, 2), round(nf.y - up_s * vy, 2), 0.0, "RIGHT_MIDDLE"),
                    (round(nf.x + hx, 2), round(nf.y - up_s * vy, 2), 0.0, "LEFT_MIDDLE"),
                ])
        seen_nf_c: set[tuple[float, float, str]] = set()
        for cx, cy, rot, calign in raw_cands:
            if math.hypot(cx - nf.x, cy - tip_y) <= 28.0:
                ck = (cx, cy, calign)
                if ck not in seen_nf_c:
                    seen_nf_c.add(ck)
                    cands.append((cx, cy, rot, calign))
    return cands


def netflag_bar_geometry(
    nf_comp: Any,
    net_hint: str = "",
) -> tuple[float, float, tuple[float, float, float, float]]:
    """Return `(tip_y, up_sign, self_bar_box)` for a NetFlag component (rotation- & Y-axis-aware)."""
    is_gnd = is_ground_net_name(getattr(nf_comp, "global_net_name", "") or net_hint)
    y_up = bool(getattr(nf_comp, "y_axis_up", False))
    x0, y0 = float(nf_comp.x), float(nf_comp.y)
    eff_y_down = (not y_up) and (y0 <= 0.0)
    rot = round(float(getattr(nf_comp, "rotation", 0.0) or 0.0)) % 360
    if rot == 0:
        return _netflag_bar_geometry_xy(x0, y0, is_gnd, eff_y_down)
    if rot == 180:
        return _netflag_bar_geometry_xy(x0, y0, is_gnd, not eff_y_down)
    local_dy = (1.0 if eff_y_down else -1.0) * (1.0 if is_gnd else -1.0)
    rad = math.radians(rot if y_up else -rot)
    dx_dir = -local_dy * math.sin(rad)
    if bool(getattr(nf_comp, "is_mirror", False)):
        dx_dir = -dx_dir
    dy_dir = local_dy * math.cos(rad)
    span = 19.0 if is_gnd else 10.0
    hw = 10.0 if is_gnd else 8.5
    if abs(dx_dir) > abs(dy_dir):
        far_x = round(x0 + (1.0 if dx_dir >= 0.0 else -1.0) * span, 4)
        bar_box = (min(x0, far_x) - 1.0, y0 - hw, max(x0, far_x) + 1.0, y0 + hw)
        return y0, (-1.0 if eff_y_down else 1.0), bar_box
    return _netflag_bar_geometry_xy(x0, y0, is_gnd, (dy_dir > 0.0) if is_gnd else (dy_dir < 0.0))


def _netflag_bar_geometry_xy(
    x0: float,
    y0: float,
    is_gnd: bool,
    eff_y_down: bool,
) -> tuple[float, float, tuple[float, float, float, float]]:
    """Return `(tip_y, up_sign, self_bar_box)` for a NetFlag origin `(x0, y0)`."""
    up_sign = -1.0 if eff_y_down else 1.0
    stem_len = 10.0
    if is_gnd:
        tip_y = round(y0 - up_sign * stem_len, 4)
        far_y = round(tip_y - up_sign * 8.0, 4)
        bar_box = (x0 - 10.0, min(y0, far_y) - 1.0, x0 + 10.0, max(y0, far_y) + 1.0)
    else:
        tip_y = round(y0 + up_sign * stem_len, 4)
        bar_box = (x0 - 8.5, min(y0, tip_y) - 0.5, x0 + 8.5, max(y0, tip_y) + 0.5)
    return tip_y, up_sign, bar_box


def _score_netflag_placement(
    sch_doc: Any,
    x0: float,
    y0: float,
    net_clean: str,
    is_gnd: bool,
    eff_y_down: bool,
    preferred_dir: str = "auto",
    page_uuid: str | None = None,
    *,
    obs: dict[str, Any] | None = None,
    exclude_nf_id: str = "",
    extra_wire_segs: list[tuple[float, float, float, float]] = (),
) -> tuple[float, float, float, str, tuple[float, float, float, float]]:
    """Score candidate NetFlag `Name` text placements against 2D schematic obstacles."""
    from .sch_label_layout import _box_inside, _boxes_overlap, _text_bbox, build_sch_obstacle_map

    obs_map = obs if obs is not None else build_sch_obstacle_map(sch_doc, page_uuid=page_uuid)
    tip_y, up_sign, self_bar_box = _netflag_bar_geometry_xy(x0, y0, is_gnd, eff_y_down)
    far_gnd_y = round(tip_y - up_sign * 8.0, 4) if is_gnd else y0
    top_anchor = y0 if is_gnd else tip_y
    bot_anchor = far_gnd_y if is_gnd else y0

    pref = str(preferred_dir or "auto").strip().lower()
    if pref == "left":
        dir_order = ("left", "top", "bottom", "right")
    elif pref == "right":
        dir_order = ("right", "top", "bottom", "left")
    elif pref == "top":
        dir_order = ("top", "left", "right", "bottom")
    elif pref == "bottom":
        dir_order = ("bottom", "left", "right", "top")
    else:
        dir_order = ("bottom", "right", "left", "top") if is_gnd else ("top", "right", "left", "bottom")

    hx_min = 12.0 if is_gnd else 10.0
    side_y0 = y0 if is_gnd else tip_y
    cands: list[tuple[float, float, str, int, int]] = []
    for d_idx, dname in enumerate(dir_order):
        if dname == "left":
            pts_d = [
                (x0 - hx_min, side_y0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 4.0), side_y0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 2.0), side_y0 + up_sign * 6.0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 2.0), side_y0 - up_sign * 8.0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 8.0), side_y0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 2.0), top_anchor + up_sign * 10.0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 2.0), bot_anchor - up_sign * 12.0, "RIGHT_MIDDLE"),
                (x0 - (hx_min + 12.0), side_y0, "RIGHT_MIDDLE"),
            ]
        elif dname == "right":
            pts_d = [
                (x0 + hx_min, side_y0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 4.0), side_y0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 2.0), side_y0 + up_sign * 6.0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 2.0), side_y0 - up_sign * 8.0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 8.0), side_y0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 2.0), top_anchor + up_sign * 10.0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 2.0), bot_anchor - up_sign * 12.0, "LEFT_MIDDLE"),
                (x0 + (hx_min + 12.0), side_y0, "LEFT_MIDDLE"),
            ]
        elif dname == "top":
            pts_d = [
                (x0, top_anchor + up_sign * off, "CENTER_MIDDLE")
                for off in (8.0, 12.0, 16.0, 20.0, 24.0, 28.0)
            ] + [
                (x0 - 6.0, top_anchor + up_sign * 8.0, "CENTER_MIDDLE"),
                (x0 + 6.0, top_anchor + up_sign * 8.0, "CENTER_MIDDLE"),
                (x0 - 8.0, top_anchor + up_sign * 8.0, "CENTER_MIDDLE"),
                (x0 + 8.0, top_anchor + up_sign * 8.0, "CENTER_MIDDLE"),
                (x0 - 12.0, top_anchor + up_sign * 10.0, "RIGHT_MIDDLE"),
                (x0 + 12.0, top_anchor + up_sign * 10.0, "LEFT_MIDDLE"),
                (x0 - 12.0, top_anchor + up_sign * 16.0, "RIGHT_MIDDLE"),
                (x0 + 12.0, top_anchor + up_sign * 16.0, "LEFT_MIDDLE"),
                (x0 + 8.0, top_anchor + up_sign * 26.0, "LEFT_MIDDLE"),
                (x0 - 8.0, top_anchor + up_sign * 26.0, "RIGHT_MIDDLE"),
                (x0 + 8.0, top_anchor + up_sign * 30.0, "LEFT_MIDDLE"),
                (x0 - 8.0, top_anchor + up_sign * 30.0, "RIGHT_MIDDLE"),
            ]
        else:  # "bottom"
            offs_b = (9.0, 12.0, 16.0, 20.0, 24.0, 28.0) if is_gnd else (10.0, 14.0, 18.0, 20.0, 24.0, 28.0)
            pts_d = [
                (x0, bot_anchor - up_sign * off, "CENTER_MIDDLE")
                for off in offs_b
            ] + [
                (x0 - 6.0, bot_anchor - up_sign * offs_b[0], "CENTER_MIDDLE"),
                (x0 + 6.0, bot_anchor - up_sign * offs_b[0], "CENTER_MIDDLE"),
                (x0 - 12.0, bot_anchor - up_sign * 12.0, "RIGHT_MIDDLE"),
                (x0 + 12.0, bot_anchor - up_sign * 12.0, "LEFT_MIDDLE"),
                (x0 - 12.0, bot_anchor - up_sign * 16.0, "RIGHT_MIDDLE"),
                (x0 + 12.0, bot_anchor - up_sign * 16.0, "LEFT_MIDDLE"),
            ]
        for o_idx, (cx, cy, calign) in enumerate(pts_d):
            cands.append((round(cx, 4), round(cy, 4), calign, d_idx, o_idx))

    sx0, sy0, sx1, sy1 = obs_map["sheet_bounds"]
    tb_boxes = obs_map["title_block_boxes"]
    frame_boxes = obs_map.get("frame_boxes") or ()
    comp_boxes = list(obs_map["component_boxes"].values())
    pin_boxes = [pb for _c, _p, pb in obs_map["pin_boxes"]]
    nf_boxes = [nb for nfcid, nb in obs_map["netflag_boxes"] if not exclude_nf_id or nfcid != exclude_nf_id]
    net_u = net_clean.strip().upper()
    same_net_touching_wids: set[str] = set()
    for wid_s, wx0_s, wy0_s, wx1_s, wy1_s in (obs_map.get("wire_segs") or ()):
        if math.hypot(wx0_s - x0, wy0_s - y0) <= 1.5 or math.hypot(wx1_s - x0, wy1_s - y0) <= 1.5:
            wg_t = sch_doc.wires.get(wid_s)
            if wg_t is not None and (wg_t.net_name or wg_t.resolved_net or "").strip().upper() == net_u:
                same_net_touching_wids.add(wid_s)
    other_texts = [
        t["bbox"] for t in obs_map["text_boxes"]
        if not (exclude_nf_id and t["parent_id"] == exclude_nf_id and t["key"] == "Name")
        and not (t["key"] == "NET" and t["parent_id"] in same_net_touching_wids and t["text"].strip().upper() == net_u)
    ]
    wire_boxes_tight = [
        (min(wx0, wx1), min(wy0, wy1), max(wx0, wx1), max(wy0, wy1))
        for _wid, wx0, wy0, wx1, wy1 in (obs_map.get("wire_segs") or ())
    ]
    foreign_wire_segs: list[tuple[float, float, float, float]] = [
        (wx0, wy0, wx1, wy1)
        for _wid, wx0, wy0, wx1, wy1 in (obs_map.get("wire_segs") or ())
        if _pt_seg_dist(x0, y0, wx0, wy0, wx1, wy1) > 1.5
    ]
    for wx0, wy0, wx1, wy1 in extra_wire_segs:
        wire_boxes_tight.append((min(wx0, wx1), min(wy0, wy1), max(wx0, wx1), max(wy0, wy1)))
        if _pt_seg_dist(x0, y0, wx0, wy0, wx1, wy1) > 1.5:
            foreign_wire_segs.append((wx0, wy0, wx1, wy1))

    best_key: tuple[float, int, int, float] | None = None
    best_res: tuple[float, float, float, str, tuple[float, float, float, float]] | None = None
    for cx, cy, calign, d_idx, o_idx in cands:
        tb = _text_bbox(cx, cy, net_clean, font_size=10.0, rotation=0.0, align=calign, y_down=eff_y_down)
        pen = 0.0
        if not _box_inside(tb, (sx0, sy0, sx1, sy1), margin=10.0):
            pen += 10000.0
        for tbb in tb_boxes:
            if _boxes_overlap(tb, tbb, pad=1.5):
                pen += 10000.0
        if _boxes_overlap(tb, self_bar_box, pad=0.5):
            pen += 5000.0
        for cbox in comp_boxes:
            if _boxes_overlap(tb, cbox, pad=0.6):
                pen += 1000.0
        for pbox in pin_boxes:
            if _boxes_overlap(tb, pbox, pad=1.0):
                pen += 1000.0
        for nfbox in nf_boxes:
            if _boxes_overlap(tb, nfbox, pad=1.0):
                pen += 1000.0
        for otb in other_texts:
            if _boxes_overlap(tb, otb, pad=1.5):
                pen += 1000.0
        for wbox in wire_boxes_tight:
            if _boxes_overlap(tb, wbox, pad=1.5):
                pen += 800.0
        tcx, tcy = 0.5 * (tb[0] + tb[2]), 0.5 * (tb[1] + tb[3])
        if any(_segs_intersect(x0, tip_y, tcx, tcy, fx0, fy0, fx1, fy1) for fx0, fy0, fx1, fy1 in foreign_wire_segs):
            pen += 1500.0
        for fb in frame_boxes:
            if fb[0] <= x0 <= fb[2] and fb[1] <= y0 <= fb[3]:
                is_sub_frame = (fb[2] - fb[0]) < 0.72 * (sx1 - sx0)
                if is_sub_frame:
                    if not (fb[0] + 10.0 <= cx <= fb[2] - 10.0 and fb[1] + 35.0 <= cy <= fb[3] - 35.0):
                        pen += 600.0
                    elif not _box_inside(tb, (fb[0] - 4.0, fb[1] + 24.0, fb[2] + 4.0, fb[3] - 42.0)):
                        pen += 600.0
                elif not _box_inside(tb, (fb[0] + 6.0, fb[1] + 6.0, fb[2] - 6.0, fb[3] - 30.0)):
                    pen += 600.0
            elif _boxes_overlap(tb, fb, pad=1.0):
                pen += 600.0
        dist = math.hypot(cx - x0, cy - tip_y)
        k_val = (pen, d_idx, o_idx, dist)
        if best_key is None or k_val < best_key:
            best_key = k_val
            best_res = (pen, cx, cy, calign, tb)
            if pen == 0.0 and d_idx == 0 and o_idx == 0:
                break
    assert best_res is not None
    return best_res


def choose_collision_free_netflag_placement(
    sch_doc: Any,
    x0: float,
    y0: float,
    net_clean: str,
    is_gnd: bool,
    eff_y_down: bool,
    preferred_dir: str = "auto",
    page_uuid: str | None = None,
    *,
    obs: dict[str, Any] | None = None,
    exclude_nf_id: str = "",
) -> tuple[float, float, str]:
    """Pick `(lbl_x, lbl_y, lbl_align)` for a NetFlag `Name` ATTR with minimal/zero 2D collision."""
    _pen, cx, cy, calign, _tb = _score_netflag_placement(
        sch_doc, x0, y0, net_clean, is_gnd, eff_y_down,
        preferred_dir=preferred_dir, page_uuid=page_uuid, obs=obs, exclude_nf_id=exclude_nf_id,
    )
    return (cx, cy, calign)


def _seg_intersects_aabb(
    ax: float, ay: float, bx: float, by: float,
    x0: float, y0: float, x1: float, y1: float,
    pad: float = 0.0,
) -> bool:
    rx0, ry0, rx1, ry1 = x0 - pad, y0 - pad, x1 + pad, y1 + pad
    if max(ax, bx) < rx0 or min(ax, bx) > rx1 or max(ay, by) < ry0 or min(ay, by) > ry1:
        return False
    dx, dy = bx - ax, by - ay
    tmin, tmax = 0.0, 1.0
    for p_v, q_v in ((-dx, ax - rx0), (dx, rx1 - ax), (-dy, ay - ry0), (dy, ry1 - ay)):
        if abs(p_v) < 1e-12:
            if q_v < 0.0:
                return False
        else:
            t_v = q_v / p_v
            if p_v < 0.0:
                if t_v > tmax:
                    return False
                if t_v > tmin:
                    tmin = t_v
            else:
                if t_v < tmin:
                    return False
                if t_v < tmax:
                    tmax = t_v
    return tmin <= tmax


def _pt_seg_dist(qx: float, qy: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 < 1e-9:
        return math.hypot(qx - ax, qy - ay)
    t = max(0.0, min(1.0, ((qx - ax) * dx + (qy - ay) * dy) / l2))
    return math.hypot(qx - (ax + t * dx), qy - (ay + t * dy))


def _segs_intersect(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float) -> bool:
    def _ccw(p1x: float, p1y: float, p2x: float, p2y: float, p3x: float, p3y: float) -> float:
        return (p3y - p1y) * (p2x - p1x) - (p2y - p1y) * (p3x - p1x)

    d1, d2 = _ccw(cx, cy, dx, dy, ax, ay), _ccw(cx, cy, dx, dy, bx, by)
    d3, d4 = _ccw(ax, ay, bx, by, cx, cy), _ccw(ax, ay, bx, by, dx, dy)
    if ((d1 > 1e-7 and d2 < -1e-7) or (d1 < -1e-7 and d2 > 1e-7)) and (
        (d3 > 1e-7 and d4 < -1e-7) or (d3 < -1e-7 and d4 > 1e-7)
    ):
        return True
    return (
        _pt_seg_dist(ax, ay, cx, cy, dx, dy) < 1e-5
        or _pt_seg_dist(bx, by, cx, cy, dx, dy) < 1e-5
        or _pt_seg_dist(cx, cy, ax, ay, bx, by) < 1e-5
        or _pt_seg_dist(dx, dy, ax, ay, bx, by) < 1e-5
    )


def _seg_seg_dist(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float) -> float:
    if _segs_intersect(ax, ay, bx, by, cx, cy, dx, dy):
        return 0.0
    return min(
        _pt_seg_dist(ax, ay, cx, cy, dx, dy),
        _pt_seg_dist(bx, by, cx, cy, dx, dy),
        _pt_seg_dist(cx, cy, ax, ay, bx, by),
        _pt_seg_dist(dx, dy, ax, ay, bx, by),
    )


def _component_world_body_box(sch_doc: Any, comp: Any) -> tuple[float, float, float, float] | None:
    sbb = (getattr(sch_doc, "symbol_body_bboxes", None) or {}).get(comp.symbol_uuid)
    if sbb is not None:
        rad = math.radians(comp.rotation if comp.y_axis_up else -comp.rotation)
        ca, sa = math.cos(rad), math.sin(rad)
        pts_b = [
            (
                comp.x + (-(lx * ca - ly * sa) if comp.is_mirror else (lx * ca - ly * sa)),
                comp.y + (lx * sa + ly * ca),
            )
            for lx, ly in ((sbb[0], sbb[1]), (sbb[2], sbb[1]), (sbb[2], sbb[3]), (sbb[0], sbb[3]))
        ]
        return (min(p[0] for p in pts_b), min(p[1] for p in pts_b), max(p[0] for p in pts_b), max(p[1] for p in pts_b))
    tips = list(sch_doc.get_component_pin_tips(comp.id).values())
    if not tips:
        return None
    xs = [comp.x] + [pt[0] for pt in tips]
    ys = [comp.y] + [pt[1] for pt in tips]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    if x1 - x0 < 6.0:
        x0, x1 = x0 - 3.0, x1 + 3.0
    if y1 - y0 < 6.0:
        y0, y1 = y0 - 3.0, y1 + 3.0
    return (x0, y0, x1, y1)


def pick_clean_stub_path(
    sch_doc: Any,
    px: float,
    py: float,
    out_dx: float,
    out_dy: float,
    exclude_comp_id: str,
    exclude_pin_id: str,
    page_uuid: str,
    *,
    net_name: str = "",
    allow_l_stub: bool = True,
) -> list[tuple[float, float]] | None:
    """Choose a collision-free straight or 1-bend L-stub path from `(px, py)` clear of wires, bodies, NetFlags & labels."""
    from ..eprj3.sch_parser import transform_symbol_pin
    from .sch_label_layout import _box_inside, _boxes_overlap, build_sch_obstacle_map

    other_pins: list[tuple[float, float]] = []
    other_body_boxes: list[tuple[float, float, float, float]] = []
    own_body_box: tuple[float, float, float, float] | None = None

    for c in sch_doc.components.values():
        if c.is_drawing_frame:
            continue
        if page_uuid and c.page_uuid and c.page_uuid != page_uuid:
            continue
        sym_pins = sch_doc.get_symbol_pins_for_component(c)
        if sym_pins:
            for pin in sym_pins.values():
                if c.id == exclude_comp_id and pin.pin_id == exclude_pin_id:
                    continue
                ox, oy = transform_symbol_pin(pin, c.x, c.y, c.rotation, c.is_mirror, y_axis_up=c.y_axis_up)
                other_pins.append((ox, oy))
        elif c.is_net_flag and c.id != exclude_comp_id:
            other_pins.append((c.x, c.y))
        if not c.is_net_flag:
            bb = _component_world_body_box(sch_doc, c)
            if bb is not None:
                if c.id == exclude_comp_id:
                    own_body_box = bb
                else:
                    other_body_boxes.append(bb)

    other_segs = [
        seg
        for wg in sch_doc.wires.values()
        if not page_uuid or not wg.page_uuid or wg.page_uuid == page_uuid
        for seg in wg.segments
    ]

    tclean = str(net_name or "").strip()
    check_nf = bool(tclean and not tclean.startswith("$"))
    obs_map = build_sch_obstacle_map(sch_doc, page_uuid=page_uuid) if check_nf else None
    pinfo_pg = sch_doc.pages.get(page_uuid) if page_uuid else None
    c_rec = pinfo_pg.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_pg else None
    page_y_up = bool(c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up")
    is_gnd = is_ground_net_name(tclean) if check_nf else False

    def _snap5(val: float) -> float:
        return round(round(val / 5.0) * 5.0, 4)

    def _ortho_step(ax: float, ay: float, dx: float, dy: float, dist: float) -> tuple[float, float]:
        """Compute exact post-`add_wire` snapped endpoint keeping orthogonal axis aligned with `(ax, ay)`."""
        if abs(dy) <= 1e-4:
            return (_snap5(ax + dx * dist), round(ay, 4))
        if abs(dx) <= 1e-4:
            return (round(ax, 4), _snap5(ay + dy * dist))
        return (_snap5(ax + dx * dist), _snap5(ay + dy * dist))

    def _is_polyline_clean(
        pts: list[tuple[float, float]], *, min_clr: float = 5.0, allow_perp_cross: bool = False
    ) -> tuple[bool, int]:
        if len(pts) < 2 or math.hypot(pts[-1][0] - px, pts[-1][1] - py) < 4.5:
            return False, 0
        cross_cnt = 0
        for si in range(len(pts) - 1):
            ax, ay = pts[si]
            bx, by = pts[si + 1]
            if math.hypot(bx - ax, by - ay) < 4.5:
                return False, 0
            if any(_pt_seg_dist(ox, oy, ax, ay, bx, by) < min_clr for ox, oy in other_pins):
                return False, 0
            mx, my = 0.5 * (ax + bx), 0.5 * (ay + by)
            for bx0, by0, bx1, by1 in other_body_boxes:
                if si == 0 and (bx0 - 1.5 <= px <= bx1 + 1.5 and by0 - 1.5 <= py <= by1 + 1.5):
                    if (bx0 <= bx <= bx1 and by0 <= by <= by1) or (bx0 <= mx <= bx1 and by0 <= my <= by1):
                        return False, 0
                elif _seg_intersects_aabb(ax, ay, bx, by, bx0, by0, bx1, by1, pad=1.5):
                    return False, 0
            if check_nf and own_body_box is not None and (own_body_box[2] - own_body_box[0]) > 6.0 and (own_body_box[3] - own_body_box[1]) > 6.0:
                ob0, ob1, ob2, ob3 = own_body_box[0] + 2.0, own_body_box[1] + 2.0, own_body_box[2] - 2.0, own_body_box[3] - 2.0
                if not (ob0 <= px <= ob2 and ob1 <= py <= ob3):
                    tx0 = ax + (0.25 * (bx - ax) if si == 0 else 0.0)
                    ty0 = ay + (0.25 * (by - ay) if si == 0 else 0.0)
                    if _seg_intersects_aabb(tx0, ty0, bx, by, ob0, ob1, ob2, ob3):
                        return False, 0
            seg_horiz = abs(by - ay) <= 1e-3 and abs(bx - ax) > 1e-3
            seg_vert = abs(bx - ax) <= 1e-3 and abs(by - ay) > 1e-3
            for seg in other_segs:
                touches_origin = (si == 0) and _pt_seg_dist(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y) <= 0.6
                if touches_origin:
                    if _pt_seg_dist(bx, by, seg.start_x, seg.start_y, seg.end_x, seg.end_y) < min_clr:
                        return False, 0
                    if _pt_seg_dist(mx, my, seg.start_x, seg.start_y, seg.end_x, seg.end_y) < 0.5 * min_clr:
                        return False, 0
                    continue
                if _seg_seg_dist(ax, ay, bx, by, seg.start_x, seg.start_y, seg.end_x, seg.end_y) >= min_clr:
                    continue
                if not allow_perp_cross:
                    return False, 0
                o_horiz = abs(seg.end_y - seg.start_y) <= 1e-3 and abs(seg.end_x - seg.start_x) > 1e-3
                o_vert = abs(seg.end_x - seg.start_x) <= 1e-3 and abs(seg.end_y - seg.start_y) > 1e-3
                if not ((seg_vert and o_horiz) or (seg_horiz and o_vert)):
                    return False, 0
                # Endpoints/bends of stub MUST stay strictly clear of foreign wire (pure interior X-crossing only!)
                if _pt_seg_dist(bx, by, seg.start_x, seg.start_y, seg.end_x, seg.end_y) < min_clr:
                    return False, 0
                if si > 0 and _pt_seg_dist(ax, ay, seg.start_x, seg.start_y, seg.end_x, seg.end_y) < min_clr:
                    return False, 0
                ix, iy = (ax, seg.start_y) if seg_vert else (seg.start_x, ay)
                if (
                    min(math.hypot(ix - seg.start_x, iy - seg.start_y), math.hypot(ix - seg.end_x, iy - seg.end_y)) < 4.0
                    or math.hypot(ix - bx, iy - by) < 4.0
                    or (si > 0 and math.hypot(ix - ax, iy - ay) < 4.0)
                ):
                    return False, 0
                cross_cnt += 1
        if obs_map is not None:
            sb = obs_map["sheet_bounds"]
            for p_x, p_y in pts[1:]:
                if not (sb[0] + 10.0 <= p_x <= sb[2] - 10.0 and sb[1] + 10.0 <= p_y <= sb[3] - 10.0):
                    return False, 0
                if any(tb[0] <= p_x <= tb[2] and tb[1] <= p_y <= tb[3] for tb in obs_map["title_block_boxes"]):
                    return False, 0
        return True, cross_cnt

    def _netflag_endpoint_penalty(pts: list[tuple[float, float]]) -> tuple[float, float]:
        assert obs_map is not None
        ex, ey = pts[-1]
        prev_x, prev_y = pts[-2]
        eff_y_down = (not page_y_up) and (ey <= 0.0)
        tip_y, up_sign, self_bar_box = _netflag_bar_geometry_xy(ex, ey, is_gnd, eff_y_down)
        far_y = round(tip_y - up_sign * 8.0, 4) if is_gnd else tip_y
        nf_body = (ex - 10.0, min(ey, far_y) - 2.0, ex + 10.0, max(ey, far_y) + 2.0)
        hw_bar = 10.0 if is_gnd else 8.0

        body_pen = 0.0
        sb = obs_map["sheet_bounds"]
        if not _box_inside(nf_body, sb, margin=10.0):
            body_pen += 10000.0
        for tbb in obs_map["title_block_boxes"]:
            if _boxes_overlap(nf_body, tbb, pad=2.0):
                body_pen += 10000.0
        for obb in other_body_boxes:
            if _boxes_overlap(nf_body, obb, pad=3.0):
                body_pen += 5000.0
        if own_body_box is not None and _boxes_overlap(nf_body, own_body_box, pad=2.0):
            body_pen += 5000.0
        for ox, oy in other_pins:
            if nf_body[0] - 4.0 <= ox <= nf_body[2] + 4.0 and nf_body[1] - 4.0 <= oy <= nf_body[3] + 4.0:
                body_pen += 5000.0
        for _nfcid, nfb in obs_map["netflag_boxes"]:
            if _boxes_overlap(nf_body, nfb, pad=2.0):
                body_pen += 5000.0
        for t_ent in obs_map["text_boxes"]:
            if _boxes_overlap(nf_body, t_ent["bbox"], pad=1.0):
                body_pen += 4000.0
        for seg in other_segs:
            if min(math.hypot(seg.start_x - ex, seg.start_y - ey), math.hypot(seg.end_x - ex, seg.end_y - ey)) <= 0.6:
                continue
            stem_d = _seg_seg_dist(ex, ey, ex, far_y, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
            bar_d = _seg_seg_dist(ex - hw_bar, tip_y, ex + hw_bar, tip_y, seg.start_x, seg.start_y, seg.end_x, seg.end_y)
            if stem_d < 4.0 or bar_d < 4.0 or _seg_intersects_aabb(seg.start_x, seg.start_y, seg.end_x, seg.end_y, self_bar_box[0], self_bar_box[1], self_bar_box[2], self_bar_box[3], pad=4.0):
                body_pen += 5000.0
            elif stem_d < 5.5 or bar_d < 5.5:
                body_pen += 200.0
        # Avoid folding the NetFlag stem right back onto the incoming vertical stub wire
        stem_dy = tip_y - ey
        if abs(prev_x - ex) < 1.0 and (prev_y - ey) * stem_dy > 0.0:
            body_pen += 500.0
        for si in range(len(pts) - 2):
            sx_a, sy_a = pts[si]
            sx_b, sy_b = pts[si + 1]
            if _seg_intersects_aabb(sx_a, sy_a, sx_b, sy_b, self_bar_box[0], self_bar_box[1], self_bar_box[2], self_bar_box[3], pad=1.0):
                body_pen += 3000.0

        sdx, sdy = ex - prev_x, ey - prev_y
        if abs(sdx) >= abs(sdy) and sdx < -1.0:
            ldir = "left"
        elif abs(sdx) >= abs(sdy) and sdx > 1.0:
            ldir = "right"
        else:
            ldir = "auto"
        stub_segs = [(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]) for i in range(len(pts) - 1)]
        lbl_pen, _lx, _ly, _lal, _ltb = _score_netflag_placement(
            sch_doc, ex, ey, tclean, is_gnd, eff_y_down,
            preferred_dir=ldir, page_uuid=page_uuid, obs=obs_map, extra_wire_segs=stub_segs,
        )
        return body_pen, lbl_pen

    perp_dirs = [(0.0, 1.0), (0.0, -1.0)] if abs(out_dx) >= abs(out_dy) else [(1.0, 0.0), (-1.0, 0.0)]
    is_ic = len(sch_doc.get_component_pin_tips(exclude_comp_id)) >= 3
    pref_len = 35.0 if is_ic else 20.0

    if not check_nf:
        stub_lens = (35.0, 30.0, 20.0, 14.0, 10.0) if is_ic else (20.0, 14.0, 10.0)
        fwd_cands = [[(px, py), _ortho_step(px, py, out_dx, out_dy, ln)] for ln in stub_lens]
        perp_cands = [
            [(px, py), _ortho_step(px, py, dx, dy, ln)]
            for ln in (15.0, 10.0, 6.0)
            for dx, dy in perp_dirs
        ]
        back_cands = [[(px, py), _ortho_step(px, py, -out_dx, -out_dy, ln)] for ln in (12.0, 8.0)]
        fwd_clear = any(_is_polyline_clean(c, min_clr=5.0)[0] for c in fwd_cands[:3])
        ordered = (fwd_cands + perp_cands + back_cands) if fwd_clear else (perp_cands + fwd_cands + back_cands)
        for min_clr in (5.0, 3.5):
            for cand in ordered:
                if _is_polyline_clean(cand, min_clr=min_clr)[0]:
                    return cand
        return None

    # Build scored straight + 1-bend L-stub candidates for NetFlag placement
    scored_cands: list[tuple[list[tuple[float, float]], float]] = []
    fwd_lens = (35.0, 30.0, 25.0, 20.0, 15.0, 40.0, 45.0, 50.0, 55.0, 60.0, 70.0) if is_ic else (20.0, 25.0, 15.0, 30.0, 40.0, 45.0, 50.0, 55.0, 60.0, 70.0)
    for ln in fwd_lens:
        scored_cands.append(([(px, py), _ortho_step(px, py, out_dx, out_dy, ln)], 0.0 + 0.15 * abs(ln - pref_len)))
    for ln in (15.0, 20.0, 25.0, 35.0, 45.0, 60.0):
        for dx, dy in perp_dirs:
            scored_cands.append(([(px, py), _ortho_step(px, py, dx, dy, ln)], 12.0 + 0.15 * ln))
    if allow_l_stub:
        # Family A: short outward step, then perpendicular into open whitespace
        for l1 in (5.0, 10.0, 15.0, 20.0):
            mid = _ortho_step(px, py, out_dx, out_dy, l1)
            for dx, dy in perp_dirs:
                for l2 in (15.0, 20.0, 25.0, 35.0, 45.0, 60.0):
                    end = _ortho_step(mid[0], mid[1], dx, dy, l2)
                    scored_cands.append(([(px, py), mid, end], 24.0 + 0.15 * (l1 + l2)))
        # Family B: perpendicular escape first (e.g. around tight resistor above pin), then outward/away
        for dx, dy in perp_dirs:
            for l1 in (15.0, 20.0, 25.0, 35.0, 45.0, 60.0):
                mid = _ortho_step(px, py, dx, dy, l1)
                for d2x, d2y in ((out_dx, out_dy), (-out_dx, -out_dy)):
                    for l2 in (15.0, 20.0, 25.0, 35.0, 45.0, 60.0):
                        end = _ortho_step(mid[0], mid[1], d2x, d2y, l2)
                        scored_cands.append(([(px, py), mid, end], 26.0 + 0.15 * (l1 + l2)))
    for ln in (15.0, 20.0, 25.0, 10.0):
        scored_cands.append(([(px, py), _ortho_step(px, py, -out_dx, -out_dy, ln)], 40.0 + 0.15 * ln))

    best_noncross_score: tuple[float, float] | None = None
    best_noncross_path: list[tuple[float, float]] | None = None
    best_noncross_body_pen = float("inf")
    for min_clr in (5.0, 3.5):
        best_score: tuple[float, float] | None = None
        best_path: list[tuple[float, float]] | None = None
        best_bpen = float("inf")
        for cand_pts, geom_cost in scored_cands:
            ok_c, _ = _is_polyline_clean(cand_pts, min_clr=min_clr, allow_perp_cross=False)
            if not ok_c:
                continue
            body_pen, lbl_pen = _netflag_endpoint_penalty(cand_pts)
            tot_pen = body_pen + lbl_pen
            sc = (tot_pen, geom_cost)
            if best_score is None or sc < best_score:
                best_score, best_path, best_bpen = sc, cand_pts, body_pen
                if tot_pen == 0.0 and geom_cost <= 2.0:
                    return best_path
        if best_path is not None:
            best_noncross_score, best_noncross_path, best_noncross_body_pen = best_score, best_path, best_bpen
            break

    # Pass 3: if pin is boxed inside a closed wire loop (all non-crossing ends hit foreign wire/body or jump wires),
    # allow pure 90-deg interior perpendicular wire X-crossing so the red T-bar & stem land cleanly in open whitespace!
    if best_noncross_path is None or best_noncross_body_pen >= 4000.0 or (best_noncross_score is not None and best_noncross_score[0] >= 800.0):
        best_x_score = best_noncross_score
        best_x_path = best_noncross_path
        for cand_pts, geom_cost in scored_cands:
            ok_x, x_cnt = _is_polyline_clean(cand_pts, min_clr=5.0, allow_perp_cross=True)
            if not ok_x:
                continue
            body_pen, lbl_pen = _netflag_endpoint_penalty(cand_pts)
            sc = (body_pen + lbl_pen, geom_cost + 80.0 * x_cnt)
            if best_x_score is None or sc < best_x_score:
                best_x_score, best_x_path = sc, cand_pts
        return best_x_path
    return best_noncross_path


def _netflag_signed_bar_specs(nf_comp: Any) -> tuple[str, list[tuple[float, float]]]:
    """Return exact `(stroke_color, [(half_w, signed_bar_y), ...])` emitted for a NetFlag."""
    is_gnd_nf = is_ground_net_name(getattr(nf_comp, "global_net_name", "") or "")
    tip_y, up_sign, _ = netflag_bar_geometry(nf_comp)
    bar_step = -up_sign * 4.0
    if is_gnd_nf:
        return "#15803d", [(10.0, tip_y), (6.0, round(tip_y + bar_step, 4)), (2.5, round(tip_y + 2.0 * bar_step, 4))]
    return "#cc0000", [(8.0, tip_y)]


def _delete_netflag_only(sch_patcher: Any, nf: Any) -> None:
    """Tombstone a NetFlag COMPONENT, its child ATTRs, and bar POLYs without deleting surviving wires."""
    sdoc = sch_patcher.doc
    pid = nf.page_uuid or sch_patcher._default_page_uuid
    pinfo_pg = sdoc.pages.get(pid)
    for _, (aid, _, _) in list(nf.child_attrs.items()):
        sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid, sch_patcher._alloc_ticket(pid), None), pid)
        if pinfo_pg is not None:
            pinfo_pg.compacted_records.pop(("ATTR", aid), None)
    for p_attrs in nf.pin_attrs.values():
        for _, (aid, _, _) in p_attrs.items():
            sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid, sch_patcher._alloc_ticket(pid), None), pid)
            if pinfo_pg is not None:
                pinfo_pg.compacted_records.pop(("ATTR", aid), None)
    sch_patcher._queue_line(sch_patcher._format_record("COMPONENT", nf.id, sch_patcher._alloc_ticket(pid), None), pid)
    sdoc.components.pop(nf.id, None)
    if pinfo_pg is not None:
        pinfo_pg.compacted_records.pop(("COMPONENT", nf.id), None)
    deleted_gids: set[str] = set()
    for gid in list(nf.raw.get("_flag_graphic_ids") or ()):
        sch_patcher._queue_line(sch_patcher._format_record("POLY", gid, sch_patcher._alloc_ticket(pid), None), pid)
        deleted_gids.add(gid)
        if pinfo_pg is not None:
            pinfo_pg.compacted_records.pop(("POLY", gid), None)
    # Also clean re-parsed standalone flag bar POLYs matching nf's EXACT signed bar Ys (preserving any surviving sibling's bar!)
    if pinfo_pg is not None:
        want_col, want_bars = _netflag_signed_bar_specs(nf)
        live_bar_specs = [
            (float(c.x), *_netflag_signed_bar_specs(c))
            for c in sdoc.components.values()
            if c.is_net_flag and (not pid or not c.page_uuid or c.page_uuid == pid)
        ]
        for rkey, rec in list(pinfo_pg.compacted_records.items()):
            if rec.rec_type != "POLY" or rec.rec_id in deleted_gids or not isinstance(rec.data, dict):
                continue
            d = rec.data
            pts = d.get("points")
            if (
                d.get("zIndex") == 17 and d.get("strokeColor") == want_col and d.get("closed") is False
                and isinstance(pts, list) and len(pts) == 2
                and isinstance(pts[0], dict) and isinstance(pts[1], dict)
            ):
                x_a, y_a = float(pts[0].get("x", 0.0)), float(pts[0].get("y", 0.0))
                x_b, y_b = float(pts[1].get("x", 0.0)), float(pts[1].get("y", 0.0))
                x_mid = 0.5 * (x_a + x_b)
                hw = 0.5 * abs(x_b - x_a)
                matches_nf = (
                    abs(y_a - y_b) <= 0.1
                    and abs(x_mid - nf.x) <= 0.6
                    and any(abs(hw - wh) <= 0.2 and abs(y_a - wy) <= 0.6 for wh, wy in want_bars)
                )
                if not matches_nf:
                    continue
                owned_by_live = any(
                    o_col == want_col
                    and abs(x_mid - ox) <= 0.6
                    and any(abs(hw - owh) <= 0.2 and abs(y_a - owy) <= 0.6 for owh, owy in o_bars)
                    for ox, o_col, o_bars in live_bar_specs
                )
                if not owned_by_live:
                    sch_patcher._queue_line(sch_patcher._format_record("POLY", rec.rec_id, sch_patcher._alloc_ticket(pid), None), pid)
                    pinfo_pg.compacted_records.pop(rkey, None)


def prune_orphaned_netflags(
    sch_patcher: Any,
    candidate_nf_ids: list[str],
    *,
    migrated_pts: list[tuple[float, float]] = (),
    old_net_u: str = "",
) -> list[str]:
    """Delete any NetFlag left orphaned or shorted onto a renamed wire after splitting/migrating away from `old_net`."""
    from ..eprj3.sch_parser import _point_on_segment

    sdoc = sch_patcher.doc
    removed: list[str] = []
    cand_ids = list(candidate_nf_ids)
    if old_net_u and migrated_pts:
        for nf in sdoc.components.values():
            if not nf.is_net_flag or (nf.global_net_name or "").strip().upper() != old_net_u:
                continue
            nf_pts_c = list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]
            if any(math.hypot(pt[0] - mp[0], pt[1] - mp[1]) <= 1.5 for pt in nf_pts_c for mp in migrated_pts):
                cand_ids.append(nf.id)

    seen: set[str] = set()
    for nfid in cand_ids:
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
        nf_pts = list(sdoc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]
        touches_mismatched_wire = False
        touches_matching_wire = False
        for wg in sdoc.wires.values():
            if pid and wg.page_uuid and wg.page_uuid != pid:
                continue
            if not any(
                _point_on_segment(pt[0], pt[1], seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=1.0)
                for pt in nf_pts
                for seg in wg.segments
            ):
                continue
            w_exp_u = (wg.net_name or "").strip().upper()
            w_res_u = (wg.resolved_net or "").strip().upper()
            w_net_u = w_exp_u or w_res_u
            if w_net_u and nf_u and w_net_u != nf_u:
                touches_mismatched_wire = True
            elif not nf_u or not w_net_u or w_net_u == nf_u:
                touches_matching_wire = True
        if touches_mismatched_wire:
            _delete_netflag_only(sch_patcher, nf)
            removed.append(nf.id)
            continue
        if touches_matching_wire:
            continue
        # Keep only if directly abutting a non-migrated electrical pin
        abut_elec = any(
            not h[0].is_net_flag
            and not any(math.hypot(pt[0] - mp[0], pt[1] - mp[1]) <= 1.5 for mp in migrated_pts)
            for pt in nf_pts
            for h in sch_patcher._find_other_pins_at(pt[0], pt[1], nf.id, "", pid, tol=1.0)
        )
        if not abut_elec:
            _delete_netflag_only(sch_patcher, nf)
            removed.append(nf.id)
    return removed
