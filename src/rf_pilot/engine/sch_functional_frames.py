"""Modular Chinese-Titled Schematic Functional Frames & Direct Solid-Wire Synthesizer.

Creates schema-valid V3 schematic rectangular enclosures (`RECT` + bottom-centered UTF-8 `TEXT`)
around `原有核心电路`, `防反接保护电路`, `电源指示灯`, `磁珠滤波与去耦电路`,
`分段调试 0Ω 电阻`, `过压限幅与运放隔离电路`, and modular extension subcircuits.
"""

from __future__ import annotations

import math
from typing import Any

from ..eprj3.geometry import is_ground_net_name
from ..eprj3.parser import RawRecord
from ..eprj3.sch_parser import SafeEschPatcher, SchematicDocument
from .sch_label_layout import _boxes_overlap, build_sch_obstacle_map
from .sch_symbol_art import assert_all_group_primitives_inside_frame, enlarge_sheet_border_to_fit

_FRAME_GAP = 15.0
_FRAME_PAD = 14.0
_OBS_PAD = 12.0
_STD_SHEET_DIMS: tuple[tuple[float, float], ...] = ((1170.0, 825.0), (1654.0, 1169.0), (2339.0, 1654.0), (3311.0, 2339.0))


def _snap5(v: float) -> float:
    return round(round(float(v) / 5.0) * 5.0, 2)


def _snap_up5(v: float) -> float:
    return round(math.ceil((float(v) - 1e-6) / 5.0) * 5.0, 2)


def _snap_dn5(v: float) -> float:
    return round(math.floor((float(v) + 1e-6) / 5.0) * 5.0, 2)


def _is_doc_y_up(sch_doc: SchematicDocument) -> bool:
    for pinfo in sch_doc.pages.values():
        c_rec = pinfo.compacted_records.get(("CANVAS", "CANVAS"))
        if c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up":
            return True
    return False


def _box_edge_gap(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    return math.hypot(max(0.0, max(a[0] - b[2], b[0] - a[2])), max(0.0, max(a[1] - b[3], b[1] - a[3])))


def _record_rect_in_doc(sch_patcher: SafeEschPatcher, res: dict[str, Any], *, stroke_color: str = "#000000") -> None:
    pid = str(res.get("page_uuid") or sch_patcher._default_page_uuid or "")
    pinfo = sch_patcher.doc.pages.get(pid)
    if pinfo is None:
        return
    x1, y1, x2, y2 = res["bbox"]
    fid, tid = str(res.get("frame_id") or ""), str(res.get("title_id") or "")
    if fid:
        pinfo.compacted_records[("RECT", fid)] = RawRecord("SCH_PAGE", pid, "rf_pilot", "RECT", fid, 9999, {"dotX1": x1, "dotY1": y1, "dotX2": x2, "dotY2": y2, "strokeColor": stroke_color}, -1)
    if tid:
        pinfo.compacted_records[("TEXT", tid)] = RawRecord("SCH_PAGE", pid, "rf_pilot", "TEXT", tid, 9999, {"x": 0.5 * (x1 + x2), "y": max(y1, y2) - 22.0, "value": res.get("title") or "", "fontSize": 14, "align": "CENTER_BOTTOM"}, -1)


def _draw_functional_frame(sch_patcher: SafeEschPatcher, x1: float, y1: float, width: float, height: float, title: str, *, page_uuid: str | None = None) -> dict[str, Any]:
    res = sch_patcher.add_module_frame(x1, y1, width, height, title, stroke_color="#000000", title_color="#000000", stroke_style="SOLID", stroke_width=1.2, radius=0.0, prefix_slashes=False, title_position="bottom_inside", font_size=14.0, page_uuid=page_uuid)
    _record_rect_in_doc(sch_patcher, res, stroke_color="#000000")
    return res


def _collect_existing_frame_boxes(sch_doc: SchematicDocument) -> list[tuple[float, float, float, float]]:
    sx0, sy0, sx1, sy1 = getattr(sch_doc, "sheet_bounds", None) or (35.0, 55.0, 1140.0, 810.0)
    sw, sh = max(abs(sx1 - sx0), 200.0), max(abs(sy1 - sy0), 200.0)
    boxes: list[tuple[float, float, float, float]] = []
    for pinfo in sch_doc.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type != "RECT" or not isinstance(rec.data, dict):
                continue
            try:
                x1, y1 = float(rec.data.get("dotX1", rec.data.get("x1", 0.0))), float(rec.data.get("dotY1", rec.data.get("y1", 0.0)))
                x2, y2 = float(rec.data.get("dotX2", rec.data.get("x2", 0.0))), float(rec.data.get("dotY2", rec.data.get("y2", 0.0)))
            except (TypeError, ValueError):
                continue
            bx0, bx1, by0, by1 = min(x1, x2), max(x1, x2), min(y1, y2), max(y1, y2)
            is_sheet_border = (bx1 - bx0) >= 0.94 * sw and (by1 - by0) >= 0.94 * sh
            if not is_sheet_border and (bx1 - bx0) >= 40.0 and (by1 - by0) >= 35.0:
                boxes.append((bx0, by0, bx1, by1))
    return boxes


def frame_original_core_circuit(
    sch_patcher: SafeEschPatcher, *, exclude_comp_ids: set[str] | None = None, page_uuid: str | None = None
) -> dict[str, Any] | None:
    """Draw a crisp black '原有核心电路' frame around pre-existing user schematic primitives (idempotent)."""
    sdoc = sch_patcher.doc
    for pinfo in sdoc.pages.values():
        if any(rec.rec_type == "TEXT" and isinstance(rec.data, dict) and str(rec.data.get("value") or "").strip() == "原有核心电路" for rec in pinfo.compacted_records.values()):
            return None

    obs = build_sch_obstacle_map(sdoc, page_uuid=page_uuid, wire_inflate_mil=4.0, comp_pad_mil=12.0)
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    excl = exclude_comp_ids or set()
    core_cids = [cid for cid in obs["component_boxes"] if cid not in excl]
    all_core_boxes = (
        [obs["component_boxes"][cid] for cid in core_cids]
        + [nfbox for nfcid, nfbox in obs["netflag_boxes"] if nfcid not in excl]
        + [wbox for _wid, _sid, wbox in obs["wire_boxes"]]
        + [tb_it["bbox"] for tb_it in obs["text_boxes"] if tb_it["parent_id"] not in excl]
    )
    if not all_core_boxes:
        return None
    min_x, max_x = min(b[0] for b in all_core_boxes), max(b[2] for b in all_core_boxes)
    min_y, max_y = min(b[1] for b in all_core_boxes), max(b[3] for b in all_core_boxes)

    def _compute_bounds(sb: tuple[float, float, float, float]) -> tuple[float, float, float, float, float]:
        x0_s, y0_s, x1_s, y1_s = sb
        t_cl = max(y0_s, y1_s - 630.0) if (y1_s <= -150.0 and (y1_s - y0_s) > 660.0) else (y0_s + 10.0)
        return (max(_snap_up5(x0_s + 10.0), _snap_dn5(min_x - 18.0)), max(_snap_up5(t_cl), _snap_dn5(min_y - 22.0)), min(_snap_dn5(x1_s - 10.0), _snap_up5(max_x + 18.0)), min(_snap_dn5(y1_s - 10.0), _snap_up5(max_y + 34.0)), t_cl)

    fx0, fy0, fx1, fy1, top_clamp = _compute_bounds((sx0, sy0, sx1, sy1))
    if min_x - 12.0 < sx0 or max_x + 12.0 > sx1 or min_y - 12.0 < top_clamp or max_y + 24.0 > sy1:
        enlarge_sheet_border_to_fit(sch_patcher, (min_x - 18.0, min_y - 22.0, max_x + 18.0, max_y + 34.0), pad_mil=25.0)
        fx0, fy0, fx1, fy1, _ = _compute_bounds(getattr(sdoc, "sheet_bounds", None) or (sx0, sy0, sx1, sy1))
    for tx0, ty0, tx1, ty1 in obs["title_block_boxes"]:
        if _boxes_overlap((fx0, fy0, fx1, fy1), (tx0, ty0, tx1, ty1), pad=2.0):
            if max_y < ty0:
                fy1 = min(fy1, _snap_dn5(ty0 - 12.0))
            elif min_y > ty1:
                fy0 = max(fy0, _snap_up5(ty1 + 12.0))
            elif max_x < tx0:
                fx1 = min(fx1, _snap_dn5(tx0 - 12.0))
            elif min_x > tx1:
                fx0 = max(fx0, _snap_up5(tx1 + 12.0))
    if fx1 - fx0 < 60.0 or fy1 - fy0 < 60.0:
        return None
    if fy0 <= min_y and fy1 >= max_y and fx0 <= min_x and fx1 >= max_x:
        assert_all_group_primitives_inside_frame(sdoc, (fx0, fy0, fx1, fy1), core_cids, tol_mil=16.0)
    return _draw_functional_frame(sch_patcher, fx0, fy0, fx1 - fx0, fy1 - fy0, "原有核心电路", page_uuid=page_uuid)


def _find_core_and_placed_frames(
    sch_doc: SchematicDocument,
    obs: dict[str, Any],
    extra_rects: list[tuple[float, float, float, float]] | None,
) -> tuple[tuple[float, float, float, float] | None, list[tuple[float, float, float, float]], list[tuple[float, float, float, float]]]:
    """Identify `原有核心电路` bbox (or virtual core circuit bbox), placed functional frames, and all frame boxes."""
    all_frames: list[tuple[float, float, float, float]] = []
    for box_r in list(_collect_existing_frame_boxes(sch_doc)) + list(extra_rects or ()):
        nb = (min(float(box_r[0]), float(box_r[2])), min(float(box_r[1]), float(box_r[3])), max(float(box_r[0]), float(box_r[2])), max(float(box_r[1]), float(box_r[3])))
        if not any(max(abs(nb[i] - ex[i]) for i in range(4)) <= 1.5 for ex in all_frames):
            all_frames.append(nb)

    core_pts: list[tuple[float, float]] = []
    for pinfo in sch_doc.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type == "TEXT" and isinstance(rec.data, dict) and str(rec.data.get("value") or "").strip() == "原有核心电路":
                try:
                    core_pts.append((float(rec.data.get("x", 0.0)), float(rec.data.get("y", 0.0))))
                except (TypeError, ValueError):
                    continue

    if core_pts and all_frames:
        cands = [f for f in all_frames if any(f[0] - 2.0 <= cx <= f[2] + 2.0 and f[1] - 2.0 <= cy <= f[3] + 2.0 for cx, cy in core_pts)]
        if cands:
            core_box = min(cands, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
            return core_box, [f for f in all_frames if f != core_box], all_frames

    if not all_frames:
        raw_boxes = list(obs["component_boxes"].values()) + [wb for _, _, wb in obs["wire_boxes"]] + [nfb for _, nfb in obs["netflag_boxes"]]
        if raw_boxes:
            virt = (_snap_dn5(min(b[0] for b in raw_boxes) - 10.0), _snap_dn5(min(b[1] for b in raw_boxes) - 10.0), _snap_up5(max(b[2] for b in raw_boxes) + 10.0), _snap_up5(max(b[3] for b in raw_boxes) + 10.0))
            return virt, [], []
    return None, list(all_frames), all_frames


def _group_frame_columns(frames: list[tuple[float, float, float, float]], *, is_y_up: bool) -> list[dict[str, Any]]:
    """Cluster frames sharing aligned left edges (`|x0_a - x0_b| <= 10.0`) into ordered masonry columns."""
    vtop = (lambda b: -b[3]) if is_y_up else (lambda b: b[1])
    vbot = (lambda b: -b[1]) if is_y_up else (lambda b: b[3])
    cols: list[list[tuple[float, float, float, float]]] = []
    for f in sorted(frames, key=lambda b: (b[0], vtop(b))):
        hit_col = next((c for c in cols if abs(f[0] - c[0][0]) <= 10.0), None)
        if hit_col is not None:
            hit_col.append(f)
        else:
            cols.append([f])
    out: list[dict[str, Any]] = []
    for col in sorted(cols, key=lambda c: min(b[0] for b in c)):
        cs = sorted(col, key=vtop)
        out.append({"x0": _snap5(min(b[0] for b in cs)), "max_x": max(b[2] for b in cs), "top": min(cs, key=vtop), "bot": max(cs, key=vbot), "frames": cs})
    return out


def _predict_enlarged_sheet(
    sch_doc: SchematicDocument,
    req_box: tuple[float, float, float, float],
    *,
    pad_mil: float = 25.0,
) -> tuple[float, float, float, list[tuple[float, float, float, float]]]:
    """Predict `(new_w, new_h, dx, shifted_title_blocks)` matching `enlarge_sheet_border_to_fit`."""
    sx0, sy0, sx1, sy1 = getattr(sch_doc, "sheet_bounds", None) or (20.0, -805.0, 1150.0, -20.0)
    is_neg_y = sy1 <= 0.0
    need_x1, need_y0, need_y1 = max(sx1, req_box[2] + pad_mil), min(sy0, req_box[1] - pad_mil), max(sy1, req_box[3] + pad_mil)
    fc = next((c for c in sch_doc.components.values() if c.is_drawing_frame), None)
    old_w = float(fc.attrs.get("Width") or 1170.0) if fc else (sx1 - sx0 + 40.0)
    old_h = float(fc.attrs.get("Height") or 825.0) if fc else (sy1 - sy0 + 40.0)
    blade = float(fc.attrs.get("Blade Width") or 10.0) if fc else 10.0
    base_x = fc.x if (fc and fc.x < 100.0) else min(0.0, sx0 - 20.0, req_box[0] - pad_mil - 20.0)
    if is_neg_y:
        base_y = fc.y if (fc and fc.x < 100.0) else max(0.0, sy1 + 20.0, need_y1 + 20.0)
        req_h = max(old_h, base_y - need_y0 + blade + 15.0)
    else:
        base_y = fc.y if (fc and fc.x < 100.0 and fc.y <= need_y0) else min(0.0, sy0 - 20.0, need_y0 - 20.0)
        req_h = max(old_h, need_y1 - base_y + blade + 15.0)
    req_w = max(old_w, need_x1 - base_x + blade + 15.0)
    new_w, new_h = round(math.ceil(req_w / 20.0) * 20.0, 1), round(math.ceil(req_h / 20.0) * 20.0, 1)
    for sw_std, sh_std in _STD_SHEET_DIMS:
        if sw_std >= req_w and sh_std >= req_h:
            new_w, new_h = sw_std, sh_std
            break
    dx = max(0.0, new_w - old_w)
    shifted_tb = [(round(tb[0] + dx, 2), tb[1], round(tb[2] + dx, 2), tb[3]) for tb in (getattr(sch_doc, "title_block_boxes", None) or ())]
    return new_w, new_h, dx, shifted_tb


def pick_free_sch_frame_rect(
    sch_doc: SchematicDocument,
    width: float,
    height: float,
    *,
    anchor_xy: tuple[float, float] | None = None,
    margin: float = 15.0,
    extra_rects: list[tuple[float, float, float, float]] | None = None,
    sch_patcher: SafeEschPatcher | None = None,
) -> tuple[float, float]:
    """Tight aligned masonry packer placing `[x, y, x+width, y+height]` with crisp `15.0` frame gaps."""
    obs = build_sch_obstacle_map(sch_doc, wire_inflate_mil=4.0, comp_pad_mil=10.0)
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    sy0_safe = max(sy0, sy1 - 630.0) if (sy1 <= -150.0 and (sy1 - sy0) > 660.0) else sy0
    is_y_up, is_neg_y, edge_m = _is_doc_y_up(sch_doc), (sy1 <= 0.0), max(10.0, float(margin))

    core_box, placed_frames, all_frames = _find_core_and_placed_frames(sch_doc, obs, extra_rects)
    tb_boxes = list(obs["title_block_boxes"])
    non_tb_occ: list[tuple[float, float, float, float]] = (
        list(obs["component_boxes"].values())
        + [nf[1] for nf in obs["netflag_boxes"]]
        + [w[2] for w in obs["wire_boxes"]]
        + [t["bbox"] for t in obs["text_boxes"]]
    )

    _top_align_y = lambda ref: _snap5(ref[3] - height) if is_y_up else _snap5(ref[1])
    _bot_align_y = lambda ref: _snap5(ref[1]) if is_y_up else _snap5(ref[3] - height)
    _below_y = lambda ref: _snap_dn5(ref[1] - _FRAME_GAP - height) if is_y_up else _snap_up5(ref[3] + _FRAME_GAP)
    _above_y = lambda ref: _snap_up5(ref[3] + _FRAME_GAP) if is_y_up else _snap_dn5(ref[1] - _FRAME_GAP - height)
    _right_x = lambda ref: _snap_up5(ref[2] + _FRAME_GAP)
    _left_x = lambda ref: _snap_dn5(ref[0] - _FRAME_GAP - width)
    _vtop = lambda b: (-b[3] if is_y_up else b[1])
    _vbot = lambda b: (-b[1] if is_y_up else b[3])
    _adist = lambda rx, ry: (0.0 if anchor_xy is None else math.hypot(rx + 0.5 * width - anchor_xy[0], ry + 0.5 * height - anchor_xy[1]))

    def _fits(rx: float, ry: float) -> bool:
        return rx >= sx0 + edge_m - 0.5 and rx + width <= sx1 - edge_m + 0.5 and ry >= sy0_safe + edge_m - 0.5 and ry + height <= sy1 - edge_m + 0.5

    def _clear(rx: float, ry: float, tb_list: list[tuple[float, float, float, float]] | None = None) -> bool:
        rect = (rx, ry, rx + width, ry + height)
        if any(_boxes_overlap(rect, fb, pad=_FRAME_PAD) for fb in all_frames):
            return False
        if any(_boxes_overlap(rect, ob, pad=_OBS_PAD) for ob in non_tb_occ):
            return False
        return not any(_boxes_overlap(rect, tb, pad=_OBS_PAD) for tb in (tb_boxes if tb_list is None else tb_list))

    def _pick(scored: list[tuple[tuple[Any, ...], float, float]]) -> tuple[float, float] | None:
        if not scored:
            return None
        best = min(scored, key=lambda it: it[0])
        return (best[1], best[2])

    in_x0 = _snap_up5(sx0 + edge_m)
    y_lo_in = _snap_up5(sy0_safe + edge_m)
    in_y_top = _snap_dn5(sy1 - edge_m - height) if is_y_up else y_lo_in

    if core_box is None and not placed_frames and _fits(in_x0, in_y_top) and _clear(in_x0, in_y_top):
        return (in_x0, in_y_top)

    all_cols = _group_frame_columns(placed_frames, is_y_up=is_y_up)
    if core_box is not None:
        right_cols = [c for c in all_cols if c["x0"] >= core_box[2] - 5.0]
        below_frames = [f for f in placed_frames if _vtop(f) >= _vbot(core_box) - 5.0 and f[0] < core_box[2] - 5.0]
        above_frames = [f for f in placed_frames if _vbot(f) <= _vtop(core_box) + 5.0 and f[0] < core_box[2] - 5.0]
        left_cols = [c for c in all_cols if c["max_x"] <= core_box[0] + 5.0]
    else:
        right_cols, below_frames, above_frames, left_cols = all_cols, [], [], []

    ref_boxes = list(all_frames) + ([core_box] if (core_box is not None and core_box not in all_frames) else [])
    u_x0 = min((b[0] for b in ref_boxes), default=in_x0)
    u_y0 = min((b[1] for b in ref_boxes), default=in_y_top)
    u_x1 = max((b[2] for b in ref_boxes), default=in_x0 + width)
    u_y1 = max((b[3] for b in ref_boxes), default=in_y_top + height)
    u_vtop = -u_y1 if is_y_up else u_y0

    def _union_metrics(rx: float, ry: float) -> tuple[float, float]:
        nx0, ny0 = min(u_x0, rx), min(u_y0, ry)
        nx1, ny1 = max(u_x1, rx + width), max(u_y1, ry + height)
        return round((nx1 - nx0) * (ny1 - ny0), 1), round((nx1 - nx0) + (ny1 - ny0), 1)

    fc_sheet = next((c for c in sch_doc.components.values() if c.is_drawing_frame), None)
    old_w = float(fc_sheet.attrs.get("Width") or (sx1 - sx0 + 40.0)) if fc_sheet else (sx1 - sx0 + 40.0)
    guard_left = core_box is not None and sch_patcher is not None
    z1_best: tuple[tuple[Any, ...], float, float] | None = None

    def _silhouette_key(rx: float, ry: float, *, col_match: int = 1, align_pen: int = 0) -> tuple[Any, ...]:
        rect = (rx, ry, rx + width, ry + height)
        left_of_core = core_box is not None and rx < core_box[0] - 2.0
        above_core_new = core_box is not None and not above_frames and _vtop(rect) < _vtop(core_box) - 2.0
        zone = 0 if (rx >= u_x0 - 2.0 and _vtop(rect) >= u_vtop - 2.0 and not left_of_core and not above_core_new) else 1
        u_area, u_perim = _union_metrics(rx, ry)
        return (zone, u_area, col_match, align_pen, u_perim, _vtop(rect), rx, _adist(rx, ry))

    y_align_refs: list[float] = list(dict.fromkeys(([ _top_align_y(core_box)] if core_box is not None else []) + [_top_align_y(c["top"]) for c in right_cols])) or [in_y_top]

    if core_box is None:
        t1 = [
            ((0 if abs((col["max_x"] - col["x0"]) - width) <= 10.0 else 1, col["x0"], _vtop((col["x0"], ry, col["x0"] + width, ry + height)), _adist(col["x0"], ry)), col["x0"], ry)
            for col in right_cols for f in col["frames"] for ry in (_below_y(f),)
            if _fits(col["x0"], ry) and _clear(col["x0"], ry)
        ]
        if (hit := _pick(t1)) is not None:
            return hit
        t2 = [
            ((rx, y_idx, _adist(rx, ry)), rx, ry)
            for rx in dict.fromkeys(_snap_up5(c["max_x"] + _FRAME_GAP) for c in right_cols)
            for y_idx, ry in enumerate(y_align_refs)
            if _fits(rx, ry) and _clear(rx, ry) and (not ref_boxes or min(_box_edge_gap((rx, ry, rx + width, ry + height), rb) for rb in ref_boxes) <= 25.0)
        ]
        if (hit := _pick(t2)) is not None:
            return hit
    else:
        if not right_cols and _fits(_right_x(core_box), _top_align_y(core_box)) and _clear(_right_x(core_box), _top_align_y(core_box)):
            return (_right_x(core_box), _top_align_y(core_box))
        # Unified silhouette-optimal pool across Tiers 1-4 (keeps right/below primary, avoids staircases & chasms)
        x_cols = [_right_x(core_box)] if not right_cols else list(dict.fromkeys(_snap_up5(c["max_x"] + _FRAME_GAP) for c in right_cols))
        cands_14: list[tuple[float, float, int, int]] = (
            [(col["x0"], _below_y(f), 0 if abs((col["max_x"] - col["x0"]) - width) <= 10.0 else 1, 0) for col in right_cols for f in col["frames"]]
            + [(_right_x(f), _top_align_y(f), 1, 0) for col in right_cols for f in col["frames"]]
            + [(col["x0"], _above_y(col["top"]), 0 if abs((col["max_x"] - col["x0"]) - width) <= 10.0 else 1, 0 if above_frames else 1) for col in right_cols]
            + [(rx, ry, 1, y_idx) for rx in x_cols for y_idx, ry in enumerate(y_align_refs)]
            + [(_snap5(core_box[0]), _below_y(core_box), 1, 0), (_snap5(core_box[0]), _above_y(core_box), 1, 0), (_left_x(core_box), _top_align_y(core_box), 1, 0)]
            + [slot for bf in below_frames for slot in ((_right_x(bf), _top_align_y(bf), 0, 0), (_right_x(bf), _bot_align_y(bf), 0, 1), (_snap5(bf[0]), _below_y(bf), 0 if abs((bf[2] - bf[0]) - width) <= 10.0 else 1, 0))]
            + [slot for af in above_frames for slot in ((_right_x(af), _top_align_y(af), 0, 0), (_right_x(af), _bot_align_y(af), 0, 0), (_snap5(af[0]), _above_y(af), 1, 0))]
            + [slot for col in left_cols for cm in (0 if abs((col["max_x"] - col["x0"]) - width) <= 10.0 else 1,) for slot in ((col["x0"], _below_y(col["bot"]), cm, 0), (col["x0"], _above_y(col["top"]), cm, 1))]
        )
        seen_14: set[tuple[float, float]] = set()
        t14: list[tuple[tuple[Any, ...], float, float]] = []
        for rx, ry, cm, ap in cands_14:
            if (guard_left and rx < core_box[0] - 2.0) or (rx, ry) in seen_14 or not _fits(rx, ry) or not _clear(rx, ry):
                continue
            seen_14.add((rx, ry))
            if ref_boxes and min(_box_edge_gap((rx, ry, rx + width, ry + height), rb) for rb in ref_boxes) > 25.0:
                continue
            t14.append((_silhouette_key(rx, ry, col_match=cm, align_pen=ap), rx, ry))
        if t14:
            best_14 = min(t14, key=lambda it: it[0])
            if best_14[0][0] == 0 or not guard_left:
                return (best_14[1], best_14[2])
            z1_best = best_14

    # Tier 5: Fine aligned search strictly inside current sheet minimizing silhouette expansion
    x_hi_in, y_hi_in = sx1 - edge_m - width, sy1 - edge_m - height
    if in_x0 <= x_hi_in + 0.5 and y_lo_in <= y_hi_in + 0.5:
        xs_s = {in_x0} | {round(in_x0 + i * 15.0, 2) for i in range(max(1, int((x_hi_in - in_x0) // 15.0) + 1))}
        ys_s = {y_lo_in, in_y_top} | {round(y_lo_in + i * 15.0, 2) for i in range(max(1, int((y_hi_in - y_lo_in) // 15.0) + 1))}
        for rb in ref_boxes:
            xs_s.update(v for v in (_snap5(rb[0]), _right_x(rb), _left_x(rb)) if in_x0 - 0.5 <= v <= x_hi_in + 0.5)
            ys_s.update(v for v in (_top_align_y(rb), _bot_align_y(rb), _below_y(rb), _above_y(rb)) if y_lo_in - 0.5 <= v <= y_hi_in + 0.5)
        t5: list[tuple[tuple[Any, ...], float, float]] = []
        for rx in sorted(xs_s):
            if guard_left and core_box is not None and rx < core_box[0] - 2.0:
                continue
            for ry in sorted(ys_s):
                if not _fits(rx, ry) or not _clear(rx, ry):
                    continue
                rect = (rx, ry, rx + width, ry + height)
                min_g = min((_box_edge_gap(rect, rb) for rb in ref_boxes), default=0.0)
                if ref_boxes and min_g > 25.0:
                    continue
                al = 0 if any(abs(rx - rb[0]) <= 2.5 or abs(ry - rb[1]) <= 2.5 for rb in ref_boxes) else 1
                sk = _silhouette_key(rx, ry, col_match=al, align_pen=0)
                t5.append(((sk[0], sk[1], round(min_g, 1), al, sk[4], sk[5], rx, sk[7]), rx, ry))
        if t5:
            best_5 = min(t5, key=lambda it: it[0])
            if best_5[0][0] == 0 or not guard_left:
                return (best_5[1], best_5[2])
            if z1_best is None or best_5[0][1] < z1_best[0][1] - 1.0:
                z1_best = best_5
    if z1_best is not None and old_w > 1200.0:
        return (z1_best[1], z1_best[2])

    # Tier 6: Tight sheet enlargement anchored at exact FRAME_GAP (ZERO giant jump, minimal sheet & silhouette area)
    rightmost_x = max((rb[2] for rb in ref_boxes), default=in_x0 - _FRAME_GAP)
    new_col_x = _snap_up5(max(in_x0, rightmost_x + _FRAME_GAP))
    enlarge_ys = list(dict.fromkeys(y_align_refs + [_snap_dn5(sy1 - edge_m - height) if is_neg_y else in_y_top, y_lo_in]))
    raw_t6: list[tuple[int, float, float]] = (
        [(0, _right_x(f), _top_align_y(f)) for col in right_cols for f in col["frames"]]
        + ([(0, _right_x(core_box), _top_align_y(core_box))] if core_box is not None else [])
        + [(0 if i == 0 else 1, new_col_x, ry) for i, ry in enumerate(enlarge_ys)]
        + [(2, col["x0"], _snap_dn5(min(f[1] for f in col["frames"]) - _FRAME_GAP - height) if is_neg_y else _snap_up5(max(f[3] for f in col["frames"]) + _FRAME_GAP)) for col in right_cols]
        + ([(3, _snap5(core_box[0]), _snap_dn5(core_box[1] - _FRAME_GAP - height) if is_neg_y else _snap_up5(core_box[3] + _FRAME_GAP))] if core_box is not None else [])
    )
    t6: list[tuple[tuple[Any, ...], float, float, tuple[float, float, float, float], float, float]] = []
    for pr, rx, ry in raw_t6:
        if rx < sx0 + edge_m - 0.5 or (is_neg_y and ry + height > sy1 - edge_m + 0.5) or (not is_neg_y and ry < sy0_safe + edge_m - 0.5):
            continue
        rect = (rx, ry, rx + width, ry + height)
        nw, nh, _dx, shifted_tb = _predict_enlarged_sheet(sch_doc, rect, pad_mil=25.0)
        if _clear(rx, ry, tb_list=shifted_tb):
            u_area, _ = _union_metrics(rx, ry)
            t6_zone = 0 if (core_box is None or (rx >= core_box[0] - 2.0 and (bool(above_frames) or _vtop(rect) >= _vtop(core_box) - 2.0))) else 1
            gap_pen = 0 if (not ref_boxes or min(_box_edge_gap(rect, rb) for rb in ref_boxes) <= 25.0) else 1
            t6.append(((nw * nh, t6_zone, gap_pen, u_area, pr, rx, _vtop(rect), _adist(rx, ry)), rx, ry, rect, nw, nh))
    if sch_patcher is not None and tb_boxes:
        tb_pockets = [(col["x0"], _below_y(col["bot"])) for col in right_cols] + [(_right_x(bf), _top_align_y(bf)) for bf in below_frames] + ([(_snap5(core_box[0]), _below_y(core_box))] if core_box is not None else [])
        for rx, ry in dict.fromkeys(tb_pockets):
            if not _fits(rx, ry):
                continue
            rect = (rx, ry, rx + width, ry + height)
            if ref_boxes and min(_box_edge_gap(rect, rb) for rb in ref_boxes) > 25.0:
                continue
            req_e = (rx, ry, max(rx + width, sx1 + 10.0), ry + height)
            nw, nh, _dx, shifted_tb = _predict_enlarged_sheet(sch_doc, req_e, pad_mil=25.0)
            if _clear(rx, ry, tb_list=shifted_tb):
                u_area, _ = _union_metrics(rx, ry)
                t6.append(((nw * nh, 0, 0, u_area, 0, rx, _vtop(rect), _adist(rx, ry)), rx, ry, req_e, nw, nh))

    best_t6 = min(t6, key=lambda it: it[0]) if t6 else None
    if z1_best is not None and (best_t6 is None or best_t6[0][1] != 0 or best_t6[0][2] != 0 or best_t6[4] > 1660.0 or best_t6[5] > 1180.0):
        return (z1_best[1], z1_best[2])
    if best_t6 is not None:
        chosen_out, enlarge_box = (best_t6[1], best_t6[2]), best_t6[3]
    else:
        max_occ_x = max((ob[2] for ob in list(all_frames) + non_tb_occ), default=sx1)
        fb_x = _snap_up5(max(in_x0, max_occ_x + _FRAME_GAP))
        y_min_fb, y_max_fb = _snap_up5(sy0 + edge_m), _snap_dn5(sy1 - edge_m - height)
        clamp_y = (lambda v: round(min(max(v, y_min_fb), y_max_fb), 2)) if y_min_fb <= y_max_fb else (lambda v: y_max_fb if is_neg_y else y_min_fb)
        fb_y_cands: list[float] = list(dict.fromkeys(clamp_y(v) for v in (in_y_top, y_max_fb if is_y_up else y_min_fb, y_min_fb if is_y_up else y_max_fb)))
        if y_min_fb < y_max_fb:
            for step_i in range(1, int((y_max_fb - y_min_fb) // 25.0) + 1):
                cy_s = clamp_y((y_max_fb - step_i * 25.0) if is_y_up else (y_min_fb + step_i * 25.0))
                if cy_s not in fb_y_cands:
                    fb_y_cands.append(cy_s)
        chosen_out = (fb_x, fb_y_cands[0])
        for cy_fb in fb_y_cands:
            _, _, _, s_tb = _predict_enlarged_sheet(sch_doc, (fb_x, cy_fb, fb_x + width, cy_fb + height), pad_mil=25.0)
            if _clear(fb_x, cy_fb, tb_list=s_tb):
                chosen_out = (fb_x, cy_fb)
                break
        enlarge_box = (chosen_out[0], chosen_out[1], chosen_out[0] + width, chosen_out[1] + height)
    if sch_patcher is not None:
        enlarge_sheet_border_to_fit(sch_patcher, enlarge_box, pad_mil=25.0)
    return chosen_out


def classify_functional_group(cspec: dict[str, Any], pin_nets: dict[str, str]) -> str:
    role = str(cspec.get("role") or "resistor").strip().lower()
    val = str(cspec.get("value") or "").strip().upper()
    net_uppers = [str(n).upper() for n in pin_nets.values()]
    if role in ("pmos", "zener") or (role == "resistor" and any("_GATE" in nu for nu in net_uppers)):
        return "reverse_polarity"
    if role == "led" or (role == "resistor" and any("_LED_" in nu or nu.startswith("LED_A_") for nu in net_uppers)):
        return "power_led"
    if role in ("ferrite_bead", "fb", "capacitor"):
        return "ferrite_decoupling"
    if role == "resistor" and val in ("0Ω", "0R", "0OHM", "0"):
        return "debug_0r"
    return "repair_patch"


def _deduplicate_frame_title(
    sch_doc: SchematicDocument, base_title: str, items: list[dict[str, Any]], *, page_uuid: str | None = None
) -> str:
    """Disambiguate duplicate functional frame titles on the same schematic page."""
    existing = {
        str(rec.data.get("value") or "").strip()
        for pid, pinfo in sch_doc.pages.items()
        if not page_uuid or pid == page_uuid
        for rec in pinfo.compacted_records.values()
        if rec.rec_type == "TEXT" and isinstance(rec.data, dict) and str(rec.data.get("value") or "").strip()
    }
    if base_title not in existing:
        return base_title
    if len(items) >= 2 and "支路" not in base_title and f"{base_title} (支路)" not in existing:
        return f"{base_title} (支路)"
    idx = 2
    while f"{base_title} ({idx})" in existing:
        idx += 1
    return f"{base_title} ({idx})"


def _place_block_part(
    sch_patcher: SafeEschPatcher, item: dict[str, Any], x: float, y: float, *, rotation: float = 0.0, y_axis_up: bool = False
) -> dict[str, Any]:
    cspec, pin_nets = item["cspec"], item["pin_nets"]
    role = str(cspec.get("role") or "resistor").strip().lower()
    is_3pin = len(pin_nets) >= 3 or any(k in str(cspec.get("package") or "").upper() for k in ("SOT-23", "3296", "SOIC"))
    if len(pin_nets) <= 2 and not is_3pin:
        res = sch_patcher.add_passive_component(
            designator=item["designator"], value=str(cspec.get("value") or ""), package=str(cspec.get("package") or "0603"),
            lcsc_id=str(cspec.get("lcsc_id") or ""), mpn=str(cspec.get("mpn") or cspec.get("value") or item["designator"]),
            x=x, y=y, net_a=pin_nets.get("1", ""), net_b=pin_nets.get("2", ""), role=role,
            voltage_rating=str(cspec.get("voltage_rating") or ""), unique_id=item.get("unique_id"),
            footprint_uuid=item.get("footprint_uuid"), device_uuid=item.get("device_uuid"), rotation=rotation,
            manufacturer=str(cspec.get("manufacturer") or ""), footprint_lines=item.get("footprint_lines"), add_stubs=False,
        )
    else:
        pin_names = dict(cspec.get("pin_names") or {})
        ordered = sorted(pin_nets.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
        pin_defs = []
        for idx_p, pnum in enumerate(ordered):
            pname = str(pin_names.get(pnum) or ("K" if (role in ("led", "zener", "diode") and pnum == "1") else ("A" if (role in ("led", "zener", "diode") and pnum == "2") else pnum)))
            if role == "pmos":
                side = "left" if pnum in ("1", "3") or pname.upper() in ("G", "D") else "right"
            elif role in ("led", "zener", "diode"):
                side = "left" if pnum == "1" else "right"
            else:
                side = "left" if idx_p < ((len(ordered) + 1) // 2) else "right"
            pin_defs.append({"num": pnum, "name": pname, "net": pin_nets[pnum], "side": side})
        res = sch_patcher.add_ic_component(
            designator=item["designator"], value=str(cspec.get("value") or ""), package=str(cspec.get("package") or "SOT-23"),
            lcsc_id=str(cspec.get("lcsc_id") or ""), mpn=str(cspec.get("mpn") or cspec.get("value") or item["designator"]),
            x=x, y=y, pin_defs=pin_defs, unique_id=item.get("unique_id"), footprint_uuid=item.get("footprint_uuid"),
            device_uuid=item.get("device_uuid"), manufacturer=str(cspec.get("manufacturer") or ""),
            footprint_lines=item.get("footprint_lines"), add_stubs=False, symbol_role=role,
        )
    comp = sch_patcher.doc.components.get(res["component_id"])
    if comp is not None and y_axis_up:
        comp.y_axis_up = True
    return res


def _pin_tip(sch_patcher: SafeEschPatcher, comp_id: str, pnum: str, fallback: tuple[float, float]) -> tuple[float, float]:
    return sch_patcher.doc.get_component_pin_tips(comp_id).get(str(pnum), fallback)


def _is_rail_like_net(net_name: str) -> bool:
    u = str(net_name or "").strip().upper()
    return bool(u) and (is_ground_net_name(u) or any(tok in u for tok in ("VCC", "VDD", "VBUS", "VIN", "3V3", "3.3V", "5V", "2.5V", "1V8", "12V", "24V", "PWR")))


def _subcircuit_grid_metrics(items: list[dict[str, Any]]) -> tuple[int, float, float, float, float]:
    cols = min(len(items), 3)
    any_ic = any(
        len(it["pin_nets"]) >= 3
        or any(k in str(it["cspec"].get("package") or "").upper() for k in ("SOT", "SOD", "SOIC", "HDR", "CON", "OLED", "SW", "QFP", "QFN"))
        for it in items
    )
    col_w = 175.0 if any_ic else 135.0
    max_rows = max(((len(it["pin_nets"]) + 1) // 2 if len(it["pin_nets"]) >= 3 else 1) for it in items)
    row_h = max(95.0, max_rows * 20.0 + 68.0) if any_ic else 75.0
    n_rows = (len(items) + cols - 1) // cols
    return cols, col_w, row_h, max(300.0, _snap_up5(90.0 + cols * col_w)), max(170.0, _snap_up5(95.0 + n_rows * row_h))


def synthesize_functional_sch_block(
    sch_patcher: SafeEschPatcher,
    group_kind: str,
    items: list[dict[str, Any]],
    *,
    rail_label: str = "",
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Place a grouped functional block with direct solid internal WIREs, upright GND symbols & crisp Chinese frame."""
    if not items:
        return {}

    pinfo_pg = sch_patcher.doc.pages.get(sch_patcher._default_page_uuid)
    c_rec = pinfo_pg.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_pg else None
    page_y_up = bool(c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up")
    r_pfx = f"{rail_label.strip()} " if rail_label.strip() else ""
    is_bypass_sub = group_kind in ("subcircuit", "hf_bypass") and all(
        str(it["cspec"].get("role") or "").lower() in ("capacitor", "ferrite_bead", "fb") for it in items
    )
    sub_grid: tuple[int, float, float, float, float] | None = None

    if group_kind == "reverse_polarity":
        shunt_cnt = sum(1 for it in items if str(it["cspec"].get("role") or "").lower() != "pmos")
        fw = max(300.0, _snap_up5(95.0 + shunt_cnt * 110.0)) if shunt_cnt > 2 else 300.0
        fh, title = (270.0 if shunt_cnt > 0 else 215.0), f"{r_pfx}防反接保护电路"
    elif group_kind == "power_led":
        fw, fh, title = 300.0, 165.0, "电源指示灯"
    elif group_kind in ("ferrite_decoupling", "branch_decoupling") or is_bypass_sub:
        fbs = [it for it in items if str(it["cspec"].get("role") or "").lower() in ("ferrite_bead", "fb", "bead")]
        caps = [it for it in items if it not in fbs]
        fw = max(300.0, round(300.0 + max(0, len(caps) - 1) * 120.0, 2)) if fbs else (220.0 if len(caps) <= 1 else (300.0 if len(caps) == 2 else round(170.0 + (len(caps) - 1) * 120.0, 2)))
        fh = 195.0
        title = (f"{r_pfx}磁珠滤波与去耦电路" if fbs else f"{r_pfx}去耦滤波电路") if group_kind == "ferrite_decoupling" else (f"{r_pfx}后级模块去耦电路" if group_kind == "branch_decoupling" else "高频旁路滤波电路")
    elif group_kind == "debug_0r":
        has_gnd_0r = any(is_ground_net_name(str(v)) for it in items for v in it["pin_nets"].values())
        fw, fh = 300.0, max(155.0, round(65.0 + max(0, len(items) - 1) * 45.0 + (95.0 if has_gnd_0r else 85.0), 2))
        title = f"{r_pfx}分段调试 0Ω 电阻"
    elif group_kind in ("subcircuit", "hf_bypass"):
        sub_grid = _subcircuit_grid_metrics(items)
        _, _, _, fw, fh = sub_grid
        lbl_s = rail_label.strip()
        if lbl_s and any("\u4e00" <= ch <= "\u9fff" for ch in lbl_s):
            title = lbl_s
        elif len(items) <= 2 and any(str(it["cspec"].get("role") or "").lower() == "led" for it in items):
            title = "状态指示灯电路"
        else:
            title = f"功能扩展子电路 ({lbl_s})" if (lbl_s and lbl_s.upper() != "SUBCIRCUIT") else "功能扩展子电路"
    else:
        has_clamp = any(str(it["cspec"].get("role") or "").lower() in ("zener", "tvs", "diode") for it in items)
        is_shunt_clamp = len(items) == 1 and any(is_ground_net_name(str(v)) for v in items[0]["pin_nets"].values())
        has_gnd_rp = any(is_ground_net_name(str(v)) for it in items for v in it["pin_nets"].values())
        fw, fh = 300.0, max(155.0, round(65.0 + max(0, len(items) - 1) * 60.0 + (95.0 if has_gnd_rp else 85.0), 2))
        title = f"{r_pfx}过压限幅保护电路" if (has_clamp or is_shunt_clamp) else "运放隔离与偏置电路"

    title = _deduplicate_frame_title(sch_patcher.doc, title, items, page_uuid=sch_patcher._default_page_uuid)
    fx, fy = pick_free_sch_frame_rect(sch_patcher.doc, fw, fh, extra_rects=extra_frame_rects, sch_patcher=sch_patcher)
    eff_y_down = (not page_y_up) and (fy <= 0.0)
    if extra_frame_rects is not None:
        extra_frame_rects.append((fx, fy, fx + fw, fy + fh))

    def _cap_rail_net(cp: dict[str, Any]) -> tuple[str, str]:
        n1, n2 = cp["pin_nets"].get("1", ""), cp["pin_nets"].get("2", "")
        return (n2, n1) if (is_ground_net_name(n1) and not is_ground_net_name(n2)) else (n1, n2 or "GND")

    placed_comp_ids: list[str] = []
    if group_kind == "power_led":
        r_it = next((it for it in items if str(it["cspec"].get("role") or "").lower() == "resistor"), items[0])
        d_it = next((it for it in items if it is not r_it), None)
        cy = round(fy + 65.0, 2) if eff_y_down else round(fy + fh - 65.0, 2)
        rx = round(fx + 120.0, 2)
        r_res = _place_block_part(sch_patcher, r_it, rx, cy, rotation=0.0, y_axis_up=page_y_up)
        placed_comp_ids.append(r_res["component_id"])
        p1_net = r_it["pin_nets"].get("1", "")
        t_r1, t_r2 = _pin_tip(sch_patcher, r_res["component_id"], "1", (rx - 20.0, cy)), _pin_tip(sch_patcher, r_res["component_id"], "2", (rx + 20.0, cy))
        in_pt = (round(fx + 45.0, 2), t_r1[1])
        sch_patcher.add_wire([in_pt, t_r1], net_name=p1_net)
        sch_patcher.add_power_rail_flag(in_pt[0], in_pt[1], p1_net, is_gnd=False, y_down=eff_y_down)
        if d_it is not None:
            dx = round(fx + 210.0, 2)
            d_res = _place_block_part(sch_patcher, d_it, dx, cy, rotation=180.0, y_axis_up=page_y_up)
            placed_comp_ids.append(d_res["component_id"])
            t_da, t_dk = _pin_tip(sch_patcher, d_res["component_id"], "2", (dx - 20.0, cy)), _pin_tip(sch_patcher, d_res["component_id"], "1", (dx + 20.0, cy))
            sch_patcher.add_wire([t_r2, t_da], net_name=r_it["pin_nets"].get("2", ""), label_offset_y=(25.0 if eff_y_down else -25.0))
            gnd_pt, gnd_net = (round(fx + fw - 40.0, 2), t_dk[1]), d_it["pin_nets"].get("1", "GND")
            sch_patcher.add_wire([t_dk, gnd_pt], net_name=gnd_net)
            sch_patcher.add_power_rail_flag(gnd_pt[0], gnd_pt[1], gnd_net, is_gnd=True, y_down=eff_y_down)

    elif group_kind == "reverse_polarity":
        pmos = next((it for it in items if str(it["cspec"].get("role") or "").lower() == "pmos"), items[0])
        shunts = [it for it in items if it is not pmos]
        qx = _snap5(fx + 0.5 * fw)
        qy = round(fy + 70.0, 2) if eff_y_down else round(fy + fh - 75.0, 2)
        q_res = _place_block_part(sch_patcher, pmos, qx, qy, rotation=0.0, y_axis_up=page_y_up)
        placed_comp_ids.append(q_res["component_id"])
        td = _pin_tip(sch_patcher, q_res["component_id"], "3", (qx - 40.0, qy - 10.0))
        ts = _pin_tip(sch_patcher, q_res["component_id"], "2", (qx + 40.0, qy + 10.0))
        tg = _pin_tip(sch_patcher, q_res["component_id"], "1", (qx - 40.0, qy + 10.0))
        n_in, n_out, n_gate = pmos["pin_nets"].get("3", "VIN"), pmos["pin_nets"].get("2", "VPROT"), pmos["pin_nets"].get("1", "GND")
        in_x = round(fx + 45.0, 2) if eff_y_down else round(fx + 75.0, 2)
        out_x = round(fx + fw - 45.0, 2)
        sch_patcher.add_wire([(in_x, td[1]), td], net_name=n_in)
        sch_patcher.add_power_rail_flag(in_x, td[1], n_in, is_gnd=False, y_down=eff_y_down)
        sch_patcher.add_wire([ts, (out_x, ts[1])], net_name=n_out)
        sch_patcher.add_power_rail_flag(out_x, ts[1], n_out, is_gnd=False, y_down=eff_y_down)
        if shunts:
            shunts.sort(key=lambda sh: (1 if any(is_ground_net_name(str(v)) for v in sh["pin_nets"].values()) else 0))
            gy_drop = round(fy + 150.0, 2) if eff_y_down else round(fy + fh - 155.0, 2)
            gnd_flag_y = round(fy + 175.0, 2) if eff_y_down else round(fy + fh - 180.0, 2)
            tap_x = round(tg[0], 2) if len(shunts) == 1 else _snap5(fx + 0.5 * fw)
            if eff_y_down:
                g_pts = [tg, (tap_x, gy_drop)] if abs(tg[0] - tap_x) <= 1.0 else [tg, (tg[0], gy_drop - 25.0), (tap_x, gy_drop - 25.0), (tap_x, gy_drop)]
            else:
                g_top_y, g_left_x, g_mid_y = round(qy + 25.0, 2), round(fx + 40.0, 2), round(gy_drop + 30.0, 2)
                g_pts = [tg, (tg[0], g_top_y), (g_left_x, g_top_y), (g_left_x, g_mid_y), (tap_x, g_mid_y), (tap_x, gy_drop)]
            sch_patcher.add_wire(g_pts, net_name=n_gate)
            for idx_s, sh in enumerate(shunts):
                sx = _snap5(fx + 0.5 * fw) if len(shunts) == 1 else round(fx + 95.0 + idx_s * 110.0, 2)
                s_res = _place_block_part(sch_patcher, sh, sx, gy_drop, rotation=0.0, y_axis_up=page_y_up)
                placed_comp_ids.append(s_res["component_id"])
                p_nums = sorted(sh["pin_nets"].keys())
                t1 = _pin_tip(sch_patcher, s_res["component_id"], p_nums[0], (sx - 20.0, gy_drop))
                t2 = _pin_tip(sch_patcher, s_res["component_id"], p_nums[1], (sx + 20.0, gy_drop)) if len(p_nums) > 1 else None
                for pnum, tip_p in [(p_nums[0], t1)] + ([(p_nums[1], t2)] if t2 else []):
                    pn = sh["pin_nets"][pnum]
                    if is_ground_net_name(pn):
                        sch_patcher.add_wire([tip_p, (tip_p[0], gnd_flag_y)], net_name=pn)
                        sch_patcher.add_power_rail_flag(tip_p[0], gnd_flag_y, pn, is_gnd=True, y_down=eff_y_down)
                    elif pn == n_gate:
                        if abs(tip_p[0] - tap_x) > 1.0:
                            sch_patcher.add_wire([tip_p, (tap_x, gy_drop)], net_name=pn)
                    else:
                        flag_x = round(fx + fw - 45.0, 2) if tip_p[0] > sx else round(fx + 45.0, 2)
                        sch_patcher.add_wire([(flag_x, tip_p[1]), tip_p], net_name=pn)
                        sch_patcher.add_power_rail_flag(flag_x, tip_p[1], pn, is_gnd=False, y_down=eff_y_down)
        else:
            if eff_y_down:
                gnd_y = round(fy + 120.0, 2)
                sch_patcher.add_wire([tg, (tg[0], gnd_y)], net_name=n_gate)
                sch_patcher.add_power_rail_flag(tg[0], gnd_y, n_gate, is_gnd=True, y_down=eff_y_down)
            else:
                gnd_y, g_top_y, g_left_x = round(fy + fh - 125.0, 2), round(qy + 25.0, 2), round(fx + 40.0, 2)
                sch_patcher.add_wire([tg, (tg[0], g_top_y), (g_left_x, g_top_y), (g_left_x, gnd_y)], net_name=n_gate)
                sch_patcher.add_power_rail_flag(g_left_x, gnd_y, n_gate, is_gnd=True, y_down=eff_y_down)

    elif group_kind in ("ferrite_decoupling", "branch_decoupling") or is_bypass_sub:
        fbs = [it for it in items if str(it["cspec"].get("role") or "").lower() in ("ferrite_bead", "fb", "bead")]
        caps = [it for it in items if it not in fbs]
        bus_y, cap_y, gnd_y = (round(fy + 55.0, 2), round(fy + 80.0, 2), round(fy + 105.0, 2)) if eff_y_down else (round(fy + fh - 55.0, 2), round(fy + fh - 80.0, 2), round(fy + fh - 105.0, 2))
        fb_out_net, left_x, right_x = "", round(fx + 45.0, 2), round(fx + fw - 45.0, 2)
        if fbs:
            fb, fbx = fbs[0], round(fx + 125.0, 2)
            fb_res = _place_block_part(sch_patcher, fb, fbx, bus_y, rotation=0.0, y_axis_up=page_y_up)
            placed_comp_ids.append(fb_res["component_id"])
            tf1, tf2 = _pin_tip(sch_patcher, fb_res["component_id"], "1", (fbx - 20.0, bus_y)), _pin_tip(sch_patcher, fb_res["component_id"], "2", (fbx + 20.0, bus_y))
            in_net, fb_out_net = fb["pin_nets"].get("1", "PROT"), fb["pin_nets"].get("2", "FILT")
            sch_patcher.add_wire([(left_x, bus_y), tf1], net_name=in_net)
            sch_patcher.add_power_rail_flag(left_x, bus_y, in_net, is_gnd=False, y_down=eff_y_down)
            fb_caps = [c for c in caps if _cap_rail_net(c)[0].strip().upper() == fb_out_net.strip().upper()]
            caps = fb_caps + [c for c in caps if c not in fb_caps]
            bus_end_x = round(fx + 220.0 + max(0, len(fb_caps) - 1) * 120.0 + 35.0, 2) if fb_caps else right_x
            sch_patcher.add_wire([tf2, (min(right_x, bus_end_x), bus_y)], net_name=fb_out_net)
            sch_patcher.add_power_rail_flag(min(right_x, bus_end_x), bus_y, fb_out_net, is_gnd=False, y_down=eff_y_down)

        start_cx = round(fx + (220.0 if fbs else (0.5 * fw if len(caps) == 1 else (90.0 if len(caps) == 2 else 85.0))), 2)
        for idx_c, cp in enumerate(caps):
            cx = round(start_cx + idx_c * 120.0, 2)
            pin1_is_gnd = is_ground_net_name(cp["pin_nets"].get("1", "")) and not is_ground_net_name(cp["pin_nets"].get("2", ""))
            cap_rot = 270.0 if ((eff_y_down ^ pin1_is_gnd) != page_y_up) else 90.0
            c_res = _place_block_part(sch_patcher, cp, cx, cap_y, rotation=cap_rot, y_axis_up=page_y_up)
            placed_comp_ids.append(c_res["component_id"])
            t_a, t_b = _pin_tip(sch_patcher, c_res["component_id"], "1", (cx, cap_y - 20.0)), _pin_tip(sch_patcher, c_res["component_id"], "2", (cx, cap_y + 20.0))
            rail_pt, gnd_pt = (t_a, t_b) if (t_a[1] <= t_b[1] if eff_y_down else t_a[1] >= t_b[1]) else (t_b, t_a)
            rail_n, bot_n = _cap_rail_net(cp)
            if rail_n:
                sch_patcher.add_wire([rail_pt, (rail_pt[0], bus_y)], net_name=rail_n)
                if not fbs or rail_n.strip().upper() != fb_out_net.strip().upper():
                    sch_patcher.add_power_rail_flag(rail_pt[0], bus_y, rail_n, is_gnd=is_ground_net_name(rail_n), y_down=eff_y_down)
            if bot_n:
                sch_patcher.add_wire([gnd_pt, (gnd_pt[0], gnd_y)], net_name=bot_n)
                sch_patcher.add_power_rail_flag(gnd_pt[0], gnd_y, bot_n, is_gnd=is_ground_net_name(bot_n), y_down=eff_y_down)

    elif group_kind == "debug_0r" or group_kind not in ("subcircuit", "hf_bypass"):
        is_0r = group_kind == "debug_0r"
        row_x = round(fx + 0.5 * fw + (5.0 if is_0r else 0.0), 2)
        in_x, out_x = round(fx + (45.0 if is_0r else 50.0), 2), round(fx + fw - (45.0 if is_0r else 50.0), 2)
        step_mag = 45.0 if is_0r else 60.0
        top_y, row_step = (round(fy + 60.0, 2), step_mag) if eff_y_down else (round(fy + fh - 60.0, 2), -step_mag)
        n1_vals = [str(it["pin_nets"].get("1", "")).strip() for it in items]
        shared_in = is_0r and len(items) > 1 and bool(n1_vals[0]) and all(nv == n1_vals[0] for nv in n1_vals)
        if shared_in:
            sch_patcher.add_wire([(in_x, top_y), (in_x, round(top_y + (len(items) - 1) * row_step, 2))], net_name=n1_vals[0])
            sch_patcher.add_power_rail_flag(in_x, top_y, n1_vals[0], is_gnd=is_ground_net_name(n1_vals[0]), y_down=eff_y_down)
        for idx_r, it in enumerate(items):
            ry = round(top_y + idx_r * row_step, 2)
            r_res = _place_block_part(sch_patcher, it, row_x, ry, rotation=0.0, y_axis_up=page_y_up)
            placed_comp_ids.append(r_res["component_id"])
            t1, t2 = _pin_tip(sch_patcher, r_res["component_id"], "1", (row_x - 20.0, ry)), _pin_tip(sch_patcher, r_res["component_id"], "2", (row_x + 20.0, ry))
            n1, n2 = it["pin_nets"].get("1", ""), it["pin_nets"].get("2", "")
            if n1:
                sch_patcher.add_wire([(in_x, t1[1]), t1], net_name=n1)
                if not shared_in:
                    sch_patcher.add_power_rail_flag(in_x, t1[1], n1, is_gnd=is_ground_net_name(n1), y_down=eff_y_down)
            if n2:
                sch_patcher.add_wire([t2, (out_x, t2[1])], net_name=n2)
                sch_patcher.add_power_rail_flag(out_x, t2[1], n2, is_gnd=is_ground_net_name(n2), y_down=eff_y_down)

    else:  # subcircuit / non-bypass hf_bypass grid
        assert sub_grid is not None
        cols, col_w, row_h, _, _ = sub_grid
        x_start = fx + 0.5 * (fw - cols * col_w)
        for idx_it, it in enumerate(items):
            r_i, c_i = idx_it // cols, idx_it % cols
            px = round(x_start + (c_i + 0.5) * col_w, 2)
            y_off = 45.0 + (r_i + 0.5) * row_h - 8.0
            py = round(fy + y_off, 2) if eff_y_down else round(fy + fh - y_off, 2)
            p_res = _place_block_part(sch_patcher, it, px, py, rotation=0.0, y_axis_up=page_y_up)
            placed_comp_ids.append(p_res["component_id"])
            for pnum, net_val in it["pin_nets"].items():
                if not str(net_val or "").strip():
                    continue
                tip = _pin_tip(sch_patcher, p_res["component_id"], pnum, (px, py))
                end_pt = (round(tip[0] + (-22.0 if tip[0] < px - 1.0 else 22.0), 2), tip[1])
                sch_patcher.add_wire([tip, end_pt], net_name=net_val)
                if _is_rail_like_net(net_val):
                    sch_patcher.add_power_rail_flag(end_pt[0], end_pt[1], net_val, is_gnd=is_ground_net_name(net_val), y_down=eff_y_down)

    assert_all_group_primitives_inside_frame(sch_patcher.doc, (fx, fy, fx + fw, fy + fh), placed_comp_ids, tol_mil=2.0)
    frame_res = _draw_functional_frame(sch_patcher, fx, fy, fw, fh, title)
    return {"frame": frame_res, "group_kind": group_kind, "title": title, "component_ids": placed_comp_ids}
