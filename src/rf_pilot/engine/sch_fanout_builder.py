"""Modular Schematic Pin-Fanout Builder & Closed-Loop Electrical Verification Engine.

Clean-Room EasyEDA Pro V3 (`.esch2`) multi-module schematic synthesizer providing:
1. Declarative multi-module schema (`build_modular_fanout_schematic`) and in-memory
   composable `append_modular_fanout_to_patcher` hook for existing schematics.
2. Authentic V3 symbol synthesis: reuses `SafeEschPatcher` passives & IEEE PMOS,
   synthesizes IEEE NMOS and proportionally sized 4-side rectangular symbols
   (`left`/`right`/`top`/`bottom` pins on `10`-unit grid with `>= 10` SCH spacing)
   with automatic electrical-role pin-side inference.
3. Exact `stub_len_sch` (default `10.0` SCH units = `100 mil`) outward pin-direction
   fanout with native Ground/Power `NetFlag`s and non-overlapping external `NET` labels
   (zero crossing rat's-nest wires, zero duplicate wire labels, zero pin-to-pin shorts).
4. Flush Chinese/English functional module frames (`sch_functional_frames` conventions)
   packed with zero overlap in both Y-down and Y-up (`yAxisDirection="up"`) modes.
5. Built-in closed-loop verification: `parse_esch2` + `build_cross_page_schematic_graph`
   100% pin-net fidelity check, `audit_schematic_semantics` sign-off, structural ERC
   guards, honest LCSC catalog coverage check, and optional `LcedaCli().format_validate`.
"""

from __future__ import annotations

import json
import math
import re
import tempfile
import uuid
from collections import defaultdict
from pathlib import Path
from typing import Any
from ..data.verified_parts import lookup_verified_part
from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import is_ground_net_name
from ..eprj3.sch_parser import (
    SafeEschPatcher,
    SchematicDocument,
    _point_on_segment,
    find_esch2_files,
    parse_esch2,
    transform_pin_outward_dir,
    transform_symbol_pin,
)
from .sch_functional_frames import _record_rect_in_doc, pick_free_sch_frame_rect
from .sch_label_layout import _boxes_overlap, _text_width_est
from .sch_semantic_audit import audit_schematic_semantics
from .sch_semantic_graph import build_cross_page_schematic_graph
from .sch_fanout_symbols import (
    _STD_SHEET_SIZES,
    _FRAME_GAP,
    _CELL_GAP,
    _TITLE_BAND_H,
    _FRAME_PAD_X,
    _FRAME_PAD_TOP,
    _snap10,
    _snap_up10,
    _is_nc_net,
    _is_power_rail_net,
    _pin_sort_key,
    _is_page_y_up,
    _normalize_component_spec,
    _use_2pin_passive_symbol,
    _choose_passive_rotation,
    _compute_4side_symbol_plan,
    _place_fanout_component,
    _add_fanout_wire_stub,
)

__all__ = [
    "append_modular_fanout_to_patcher",
    "build_modular_fanout_schematic",
]


def _fanout_component_pins(
    sch_patcher: SafeEschPatcher,
    comp_id: str,
    cspec: dict[str, Any],
    *,
    stub_len_sch: float,
    page_y_up: bool,
    eff_y_down: bool,
    page_uuid: str,
    stub_segments_out: list[tuple[str, str, str, float, float, float, float]],
) -> dict[str, Any]:
    """Draw exact outward `stub_len_sch` stubs + Ground/Power NetFlags or external signal NET labels."""
    comp = sch_patcher.doc.components[comp_id]
    sym_pins = sch_patcher.doc.get_symbol_pins_for_component(comp)
    pins_by_num = {(p.pin_number or p.pin_id).strip(): p for p in sym_pins.values()}
    stub_len = max(5.0, float(stub_len_sch))

    wire_ids: list[str] = []
    netflag_ids: list[str] = []
    nc_pins: list[str] = []
    pin_records: list[dict[str, Any]] = []

    for pnum in sorted(cspec["pins"].keys(), key=_pin_sort_key):
        net = cspec["pins"][pnum].strip()
        if _is_nc_net(net):
            nc_pins.append(pnum)
            continue
        pin_obj = pins_by_num.get(pnum)
        if pin_obj is None:
            continue
        px, py = transform_symbol_pin(pin_obj, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
        ux, uy = transform_pin_outward_dir(pin_obj, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
        ex, ey = round(px + ux * stub_len, 4), round(py + uy * stub_len, 4)

        is_gnd = is_ground_net_name(net)
        is_pwr = (not is_gnd) and _is_power_rail_net(net)
        vis_up = (uy < -0.5) if eff_y_down else (uy > 0.5)
        vis_down = (uy > 0.5) if eff_y_down else (uy < -0.5)

        if is_gnd or is_pwr:
            pts = [(px, py), (ex, ey)]
            # Prevent flag stem from folding back onto a vertical stub pointing the opposite way
            if (is_gnd and vis_up) or (is_pwr and vis_down):
                jog_pt = (round(ex + 10.0, 4), ey)
                pts.append(jog_pt)
                fx_pt, fy_pt = jog_pt
                ldir = "right"
            else:
                fx_pt, fy_pt = ex, ey
                ldir = "left" if ux < -0.5 else ("right" if ux > 0.5 else "auto")
            wid = _add_fanout_wire_stub(
                sch_patcher, pts, net_label="", resolved_net=net, label_xy=(fx_pt, fy_pt), page_uuid=page_uuid
            )
            nf_res = sch_patcher.add_power_rail_flag(
                fx_pt, fy_pt, net, is_gnd=is_gnd, page_uuid=page_uuid, y_down=eff_y_down, snap_to_grid=False, label_dir=ldir
            )
            wire_ids.append(wid)
            netflag_ids.append(nf_res["component_id"])
            kind = "ground_flag" if is_gnd else "power_flag"
            nf_id = nf_res["component_id"]
        else:
            pts = [(px, py), (ex, ey)]
            nw = max(8.0, _text_width_est(net, 9.5))
            if ux > 0.5:
                lbl_xy = (round(ex + 3.0, 4), round(ey + (-4.0 if page_y_up else 4.0), 4))
            elif ux < -0.5:
                lbl_xy = (round(ex - 3.0 - nw, 4), round(ey + (-4.0 if page_y_up else 4.0), 4))
            elif vis_up:
                lbl_xy = (round(ex - 0.5 * nw, 4), round(ey + (4.0 if page_y_up else -4.0), 4))
            else:
                lbl_xy = (round(ex - 0.5 * nw, 4), round(ey + (-12.5 if page_y_up else 12.5), 4))
            wid = _add_fanout_wire_stub(
                sch_patcher, pts, net_label=net, resolved_net=net, label_xy=lbl_xy, page_uuid=page_uuid
            )
            wire_ids.append(wid)
            kind = "signal_label"
            nf_id = ""

        for si in range(len(pts) - 1):
            stub_segments_out.append((cspec["designator"], pnum, net, pts[si][0], pts[si][1], pts[si + 1][0], pts[si + 1][1]))
        pin_records.append(
            {
                "pin": pnum,
                "net": net,
                "tip": [px, py],
                "stub_end": [pts[-1][0], pts[-1][1]],
                "outward_dir": [ux, uy],
                "kind": kind,
                "wire_id": wid,
                "netflag_id": nf_id,
            }
        )

    return {"wire_ids": wire_ids, "netflag_ids": netflag_ids, "nc_pins": nc_pins, "pins": pin_records}


def _measure_component_cell(cspec: dict[str, Any], *, stub_len_sch: float, y_up: bool) -> tuple[float, float, float, float]:
    """Compute exact `(left_ext, right_ext, top_ext, bottom_ext)` around center `(cx, cy)` including fanout & labels."""
    stub_l = max(5.0, float(stub_len_sch))
    des_w = _text_width_est(cspec["designator"], 10.0)
    nam_w = _text_width_est(cspec["value"] or cspec["mpn"], 10.0)

    if _use_2pin_passive_symbol(cspec):
        rot = _choose_passive_rotation(cspec)
        is_vert = abs(rot % 180.0 - 90.0) < 1.0
        n1, n2 = cspec["pins"].get("1", ""), cspec["pins"].get("2", "")
        max_lbl = max((_text_width_est(n, 9.5) for n in (n1, n2) if not _is_nc_net(n)), default=18.0)
        if is_vert:
            l_ext = _snap_up10(max(45.0, des_w + 22.0, 0.5 * max_lbl + 16.0))
            r_ext = _snap_up10(max(45.0, nam_w + 22.0, 0.5 * max_lbl + 16.0))
            t_ext = _snap_up10(20.0 + stub_l + 30.0)
            b_ext = _snap_up10(20.0 + stub_l + 32.0)
            return (l_ext, r_ext, t_ext, b_ext)
        h_ext = _snap_up10(20.0 + stub_l + max(28.0, max_lbl + 14.0))
        v_ext = _snap_up10(max(30.0, 26.0))
        return (h_ext, h_ext, v_ext, v_ext)

    if cspec["role"] == "pmos" and len(cspec["pins"]) <= 3:
        max_lbl = max((_text_width_est(n, 9.5) for n in cspec["pins"].values() if not _is_nc_net(n)), default=24.0)
        h_ext = _snap_up10(40.0 + stub_l + max(30.0, max_lbl + 14.0))
        return (h_ext, h_ext, 45.0, 45.0)

    plan = _compute_4side_symbol_plan(cspec, y_up=y_up)
    hw, hh, pl = plan["half_w"], plan["half_h"], plan["pin_len"]

    def _side_lbl_w(side_k: str) -> float:
        ws = [_text_width_est(p["net"], 9.5) for p in plan["by_side"][side_k] if not _is_nc_net(p["net"])]
        return max(ws, default=0.0)

    l_extra = (pl + stub_l + max(28.0, _side_lbl_w("left") + 14.0)) if plan["by_side"]["left"] else 16.0
    r_extra = (pl + stub_l + max(28.0, _side_lbl_w("right") + 14.0)) if plan["by_side"]["right"] else 16.0
    if plan["by_side"]["top"] or plan["by_side"]["bottom"]:
        r_extra = max(r_extra, max(des_w, nam_w) + 12.0)
    t_extra = (pl + stub_l + 32.0) if plan["by_side"]["top"] else 28.0
    b_extra = (pl + stub_l + 34.0) if plan["by_side"]["bottom"] else 30.0
    return (_snap_up10(hw + l_extra), _snap_up10(hw + r_extra), _snap_up10(hh + t_extra), _snap_up10(hh + b_extra))


def _layout_module_cells(
    comp_specs: list[dict[str, Any]],
    title: str,
    *,
    stub_len_sch: float,
    y_up: bool,
) -> tuple[float, float, list[tuple[float, float]]]:
    """Pack module component cells into a clean balanced grid; returns `(fw, fh, rel_centers)`."""
    if not comp_specs:
        min_w = _snap_up10(max(200.0, _text_width_est(title, 14.0) + 40.0))
        return (min_w, 120.0, [])

    cells = [_measure_component_cell(cs, stub_len_sch=stub_len_sch, y_up=y_up) for cs in comp_specs]
    n = len(cells)
    best_cols = 1
    best_score = float("inf")
    for c_try in range(1, min(n, 4) + 1):
        n_rows = (n + c_try - 1) // c_try
        col_ws = [max(cells[r * c_try + c][0] + cells[r * c_try + c][1] for r in range(n_rows) if r * c_try + c < n) for c in range(c_try)]
        row_hs = [max(cells[r * c_try + c][2] + cells[r * c_try + c][3] for c in range(c_try) if r * c_try + c < n) for r in range(n_rows)]
        tw = sum(col_ws) + max(0, c_try - 1) * _CELL_GAP
        th = sum(row_hs) + max(0, n_rows - 1) * _CELL_GAP + _TITLE_BAND_H
        aspect = max(tw, 1.0) / max(th, 1.0)
        score = abs(aspect - 1.65) + 0.0005 * (tw * th)
        if score < best_score:
            best_score, best_cols = score, c_try

    cols = best_cols
    n_rows = (n + cols - 1) // cols
    col_l = [max(cells[r * cols + c][0] for r in range(n_rows) if r * cols + c < n) for c in range(cols)]
    col_r = [max(cells[r * cols + c][1] for r in range(n_rows) if r * cols + c < n) for c in range(cols)]
    row_t = [max(cells[r * cols + c][2] for c in range(cols) if r * cols + c < n) for r in range(n_rows)]
    row_b = [max(cells[r * cols + c][3] for c in range(cols) if r * cols + c < n) for r in range(n_rows)]

    col_cx: list[float] = []
    cur_x = _FRAME_PAD_X
    for c in range(cols):
        cx_c = _snap_up10(cur_x + col_l[c])
        col_cx.append(cx_c)
        cur_x = cx_c + col_r[c] + _CELL_GAP

    # Reserve title band at max_y (visual bottom in Y-down, visual top in Y-up) so title never collides
    row_cy_from_min: list[float] = []
    cur_y = _FRAME_PAD_TOP
    for r in range(n_rows):
        if y_up:
            # Row 0 placed at top (highest y below title band), subsequent rows lower -> compute bottom-up then reverse
            cy_r = _snap_up10(cur_y + row_b[n_rows - 1 - r])
            row_cy_from_min.append(cy_r)
            cur_y = cy_r + row_t[n_rows - 1 - r] + _CELL_GAP
        else:
            cy_r = _snap_up10(cur_y + row_t[r])
            row_cy_from_min.append(cy_r)
            cur_y = cy_r + row_b[r] + _CELL_GAP
    if y_up:
        row_cy_from_min.reverse()

    title_min_w = _text_width_est(title, 14.0) + 50.0
    fw = _snap_up10(max(title_min_w, cur_x - _CELL_GAP + _FRAME_PAD_X))
    fh = _snap_up10(max(140.0, cur_y - _CELL_GAP + _TITLE_BAND_H))
    rel_centers = [(col_cx[i % cols], row_cy_from_min[i // cols]) for i in range(n)]
    return (fw, fh, rel_centers)


def _pack_shelf_frames(
    mod_dims: list[tuple[float, float]],
    *,
    max_row_w: float = 1080.0,
    gap: float = _FRAME_GAP,
) -> tuple[list[tuple[float, float]], float, float]:
    """Pack `(fw, fh)` frames into a compact zero-overlap 2D shelf layout in `[0..total_w] x [0..total_h]`."""
    eff_max_w = max(max_row_w, max((d[0] for d in mod_dims), default=400.0))
    positions: list[tuple[float, float]] = []
    cur_x, cur_y, row_h = 0.0, 0.0, 0.0
    max_x = 0.0
    for fw, fh in mod_dims:
        if cur_x > 0.0 and cur_x + fw > eff_max_w:
            cur_x = 0.0
            cur_y = _snap_up10(cur_y + row_h + gap)
            row_h = 0.0
        positions.append((cur_x, cur_y))
        cur_x = _snap_up10(cur_x + fw + gap)
        max_x = max(max_x, cur_x - gap)
        row_h = max(row_h, fh)
    total_h = _snap_up10(cur_y + row_h)
    return positions, _snap_up10(max_x), total_h


def _choose_sheet_size(content_w: float, content_h: float, margin: float = 40.0) -> tuple[str, float, float]:
    need_w = content_w + 2.0 * margin
    need_h = content_h + 2.0 * margin
    for sz_name, sw, sh in _STD_SHEET_SIZES:
        if sw >= need_w and sh >= need_h:
            return sz_name, sw, sh
    return "Custom", round(math.ceil(need_w / 20.0) * 20.0, 1), round(math.ceil(need_h / 20.0) * 20.0, 1)


def _create_blank_esch2(
    out_path: Path,
    *,
    project_name: str,
    sheet_size: str,
    sheet_w: float,
    sheet_h: float,
) -> Path:
    """Create a schema-valid V3 `.esch2` skeleton with an auto-sized EasyEDA Drawing-Symbol frame."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sym_u = uuid.uuid4().hex[:16]
    dev_u = uuid.uuid4().hex[:16]
    sch_u = uuid.uuid4().hex[:16]
    part_id = "pid8a0e77bacb214e"
    fmt_dh = SafeEschPatcher._format_dochead
    fmt_rec = SafeEschPatcher._format_record
    title_sym = f"Drawing-Symbol_{sheet_size}"
    blade = 10.0

    def _c_attr(aid: str, tk: int, key: str, val: str, vis: bool = False, x: float | None = None, y: float | None = None) -> str:
        return fmt_rec(
            "ATTR",
            aid,
            tk,
            {
                "x": x, "y": y, "rotation": 0 if x is not None else None, "color": None, "fontFamily": None,
                "fontSize": None, "fontWeight": None, "italic": None, "underline": None, "align": "LEFT_BOTTOM" if x is not None else None,
                "value": val, "keyVisible": False, "valueVisible": vis, "key": key, "fillColor": None, "parentId": "comp_sheet_frame", "zIndex": tk,
            },
        )

    dev_name_json = json.dumps({"name": title_sym, "uuid": dev_u, "source": ""}, separators=(",", ":"), ensure_ascii=False)
    lines = [
        # Drawing-Symbol SYMBOL (outer sheet border in negative-Y standard EasyEDA coordinates [0..W] x [-H..0])
        fmt_dh("SYMBOL", sym_u, "rf_pilot"),
        fmt_rec("META", "META", 1, {"title": title_sym, "description": "", "tags": ["图纸"], "docType": 20, "source": ""}),
        fmt_rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        fmt_rec("PART", part_id, 2, {"BBOX": [0, -sheet_h, sheet_w, 0], "title": ""}),
        fmt_rec(
            "RECT", "e_outer", 3,
            {
                "partId": part_id, "groupId": "", "locked": False, "zIndex": 1,
                "dotX1": 0.0, "dotY1": -sheet_h, "dotX2": sheet_w, "dotY2": 0.0,
                "radiusX": 0, "radiusY": 0, "rotation": 0, "strokeColor": "#880000", "strokeStyle": "SOLID",
                "fillColor": None, "strokeWidth": 1.5, "fillStyle": "NONE",
            },
        ),
        fmt_rec(
            "RECT", "e_inner", 4,
            {
                "partId": part_id, "groupId": "", "locked": False, "zIndex": 2,
                "dotX1": blade, "dotY1": -(sheet_h - blade), "dotX2": sheet_w - blade, "dotY2": -blade,
                "radiusX": 0, "radiusY": 0, "rotation": 0, "strokeColor": "#880000", "strokeStyle": "SOLID",
                "fillColor": None, "strokeWidth": 1.0, "fillStyle": "NONE",
            },
        ),
        # Drawing-Symbol DEVICE
        fmt_dh("DEVICE", dev_u, "rf_pilot"),
        fmt_rec(
            "META", "META", 1,
            {
                "title": title_sym, "tags": ["图纸"], "source": "", "images": [],
                "attributes": {
                    "Symbol": sym_u, "Page Size": sheet_size, "Size": sheet_size,
                    "Width": str(int(round(sheet_w))), "Height": str(int(round(sheet_h))),
                    "Blade Width": str(int(round(blade))), "Add into BOM": "no", "Convert to PCB": "no",
                },
            },
        ),
        # SCH_PAGE
        fmt_dh("SCH_PAGE", sch_u, "rf_pilot"),
        fmt_rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        fmt_rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        fmt_rec(
            "COMPONENT", "comp_sheet_frame", 3,
            {
                "partId": part_id, "x": 0.0, "y": 0.0, "rotation": 0.0, "isMirror": False,
                "attrs": {"Footprints": "[]", "Devices": "[]", "DeviceName": dev_name_json, "FootprintName": None},
                "zIndex": 0,
            },
        ),
        _c_attr("sf_a1", 4, "Symbol", sym_u),
        _c_attr("sf_a2", 5, "Device", dev_u),
        _c_attr("sf_a3", 6, "@Project Name", project_name),
        _c_attr("sf_a4", 7, "Page Size", sheet_size),
        _c_attr("sf_a5", 8, "Size", sheet_size),
        _c_attr("sf_a6", 9, "Width", str(int(round(sheet_w)))),
        _c_attr("sf_a7", 10, "Height", str(int(round(sheet_h)))),
        _c_attr("sf_a8", 11, "Blade Width", str(int(round(blade)))),
    ]
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return out_path


def append_modular_fanout_to_patcher(
    sch_patcher: SafeEschPatcher,
    modules: list[dict[str, Any]],
    *,
    origin_xy: tuple[float, float] | None = None,
    stub_len_sch: float = 10.0,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
    page_uuid: str | None = None,
) -> dict[str, Any]:
    """Append modular framed subcircuits with exact outward pin fanout into an existing `SafeEschPatcher`."""
    pid = sch_patcher._target_page(page_uuid)
    page_y_up = _is_page_y_up(sch_patcher.doc, pid)
    placed_frame_rects: list[tuple[float, float, float, float]] = list(extra_frame_rects or ())

    # Normalize specs and precompute every module's exact cell layout & frame dimensions
    prepared: list[tuple[str, list[dict[str, Any]], float, float, list[tuple[float, float]]]] = []
    for idx_m, mod in enumerate(modules or (), start=1):
        title = str(mod.get("title") or mod.get("name") or f"功能模块 {idx_m}").strip()
        comps_norm = [_normalize_component_spec(c, sch_patcher) for c in (mod.get("components") or ())]
        fw, fh, rel_centers = _layout_module_cells(comps_norm, title, stub_len_sch=stub_len_sch, y_up=page_y_up)
        prepared.append((title, comps_norm, fw, fh, rel_centers))

    # Determine frame origins: anchored shelf grid when `origin_xy` given, else tight masonry via `pick_free_sch_frame_rect`
    frame_origins: list[tuple[float, float]] = []
    if origin_xy is not None:
        ox, oy = _snap10(origin_xy[0]), _snap10(origin_xy[1])
        shelf_pos, _tw, _th = _pack_shelf_frames([(fw, fh) for _, _, fw, fh, _ in prepared])
        for (sx, sy), (_, _, fw, fh, _) in zip(shelf_pos, prepared):
            fx = round(ox + sx, 2)
            fy = round(oy - sy - fh, 2) if page_y_up else round(oy + sy, 2)
            frame_origins.append((fx, fy))
    else:
        for _, _, fw, fh, _ in prepared:
            fx, fy = pick_free_sch_frame_rect(
                sch_patcher.doc, fw, fh, extra_rects=placed_frame_rects, sch_patcher=sch_patcher
            )
            frame_origins.append((fx, fy))
            placed_frame_rects.append((fx, fy, fx + fw, fy + fh))

    if extra_frame_rects is not None:
        for rect in placed_frame_rects:
            if rect not in extra_frame_rects:
                extra_frame_rects.append(rect)

    module_reports: list[dict[str, Any]] = []
    placed_components: list[dict[str, Any]] = []
    expected_pin_nets: dict[str, dict[str, str]] = {}
    stub_segments: list[tuple[str, str, str, float, float, float, float]] = []
    total_wires = 0
    total_netflags = 0

    for (title, comps_norm, fw, fh, rel_centers), (fx, fy) in zip(prepared, frame_origins):
        eff_y_down = (not page_y_up) and (fy <= 0.0)
        frame_res = sch_patcher.add_module_frame(
            fx, fy, fw, fh, title,
            stroke_color="#000000", title_color="#000000", stroke_style="SOLID",
            stroke_width=1.2, radius=0.0, prefix_slashes=False,
            title_position="bottom_inside", font_size=14.0, page_uuid=pid,
        )
        _record_rect_in_doc(sch_patcher, frame_res, stroke_color="#000000")

        mod_comp_ids: list[str] = []
        mod_designators: list[str] = []
        for cspec, (rx, ry) in zip(comps_norm, rel_centers):
            cx = _snap10(fx + rx)
            cy = _snap10(fy + ry)
            pres = _place_fanout_component(sch_patcher, cspec, cx, cy, y_up=page_y_up, page_uuid=pid)
            fres = _fanout_component_pins(
                sch_patcher, pres["component_id"], cspec,
                stub_len_sch=stub_len_sch, page_y_up=page_y_up, eff_y_down=eff_y_down,
                page_uuid=pid, stub_segments_out=stub_segments,
            )
            total_wires += len(fres["wire_ids"])
            total_netflags += len(fres["netflag_ids"])
            mod_comp_ids.append(pres["component_id"])
            mod_designators.append(cspec["designator"])
            expected_pin_nets[cspec["designator"]] = {
                pn: net for pn, net in cspec["pins"].items() if not _is_nc_net(net)
            }
            placed_components.append(
                {
                    "module": title,
                    "designator": cspec["designator"],
                    "component_id": pres["component_id"],
                    "unique_id": pres["unique_id"],
                    "role": cspec["role"],
                    "value": cspec["value"],
                    "package": cspec["package"],
                    "lcsc_id": cspec["lcsc_id"],
                    "mpn": cspec["mpn"],
                    "x": cx,
                    "y": cy,
                    "pins": fres["pins"],
                    "nc_pins": fres["nc_pins"],
                }
            )

        module_reports.append(
            {
                "title": title,
                "frame_id": frame_res["frame_id"],
                "title_id": frame_res["title_id"],
                "bbox": [round(fx, 2), round(fy, 2), round(fx + fw, 2), round(fy + fh, 2)],
                "component_ids": mod_comp_ids,
                "designators": mod_designators,
            }
        )

    return {
        "ok": True,
        "page_uuid": pid,
        "module_count": len(module_reports),
        "component_count": len(placed_components),
        "wire_count": total_wires,
        "netflag_count": total_netflags,
        "modules": module_reports,
        "components": placed_components,
        "expected_pin_nets": expected_pin_nets,
        "stub_segments": stub_segments,
    }


def _check_lcsc_catalog_coverage(placed_components: list[dict[str, Any]]) -> dict[str, Any]:
    """Verify component LCSC IDs against verified catalogs without ever fabricating catalog data."""
    verified: list[dict[str, Any]] = []
    unverified: list[dict[str, Any]] = []
    for comp in placed_components:
        lid = str(comp.get("lcsc_id") or "").strip().upper()
        if not lid:
            unverified.append(
                {
                    "designator": comp["designator"],
                    "lcsc_id": "",
                    "value": comp["value"],
                    "package": comp["package"],
                    "reason": "missing_lcsc_id",
                }
            )
            continue
        hit = lookup_verified_part(lid)
        if hit is not None:
            verified.append(
                {
                    "designator": comp["designator"],
                    "lcsc_id": lid,
                    "catalog_mpn": str(hit.get("mpn") or ""),
                    "catalog_package": str(hit.get("package") or ""),
                    "catalog_value": str(hit.get("value") or ""),
                    "part_class": str(hit.get("part_class") or ""),
                    "source": str(hit.get("source") or ""),
                }
            )
        else:
            unverified.append(
                {
                    "designator": comp["designator"],
                    "lcsc_id": lid,
                    "value": comp["value"],
                    "package": comp["package"],
                    "reason": "not_in_offline_verified_catalog",
                }
            )
    return {
        "verified_count": len(verified),
        "unverified_count": len(unverified),
        "verified_lcsc_parts": verified,
        "unverified_lcsc_parts": unverified,
    }


def _segments_touch_or_intersect(
    ax1: float, ay1: float, ax2: float, ay2: float,
    bx1: float, by1: float, bx2: float, by2: float,
    tol: float = 0.5,
) -> bool:
    if max(ax1, ax2) + tol < min(bx1, bx2) or max(bx1, bx2) + tol < min(ax1, ax2):
        return False
    if max(ay1, ay2) + tol < min(by1, by2) or max(by1, by2) + tol < min(ay1, ay2):
        return False
    for px, py in ((ax1, ay1), (ax2, ay2)):
        if _point_on_segment(px, py, bx1, by1, bx2, by2, tol=tol):
            return True
    for px, py in ((bx1, by1), (bx2, by2)):
        if _point_on_segment(px, py, ax1, ay1, ax2, ay2, tol=tol):
            return True

    def _orient(px: float, py: float, qx: float, qy: float, rx: float, ry: float) -> float:
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    o1 = _orient(ax1, ay1, ax2, ay2, bx1, by1)
    o2 = _orient(ax1, ay1, ax2, ay2, bx2, by2)
    o3 = _orient(bx1, by1, bx2, by2, ax1, ay1)
    o4 = _orient(bx1, by1, bx2, by2, ax2, ay2)
    return (o1 * o2 < 0.0) and (o3 * o4 < 0.0)


def _verify_modular_schematic(
    esch2_path: Path,
    expected_pin_nets: dict[str, dict[str, str]],
    module_reports: list[dict[str, Any]],
    placed_components: list[dict[str, Any]],
    stub_segments: list[tuple[str, str, str, float, float, float, float]],
    *,
    run_electrical_audit: bool,
    run_lceda_format_validate: bool,
) -> dict[str, Any]:
    """Run closed-loop schematic reload, pin-net fidelity, ERC, semantic audit & optional format validation."""
    reloaded = parse_esch2(esch2_path)
    graph = build_cross_page_schematic_graph(esch2_path)

    # 1) 100% pin-net fidelity on BOTH `parse_esch2` and `build_cross_page_schematic_graph`
    pin_net_mismatches: list[dict[str, Any]] = []
    total_declared = 0
    verified_pins = 0
    for des, exp_pins in expected_pin_nets.items():
        sch_pins = reloaded.get_component_pin_nets(des)
        g_dev = graph.devices.get(des.upper())
        g_pins = g_dev.pin_nets if g_dev is not None else {}
        for pnum, exp_net in exp_pins.items():
            total_declared += 1
            got_sch = str(sch_pins.get(pnum, "")).strip()
            got_graph = str(g_pins.get(pnum, "")).strip()
            if got_sch.upper() == exp_net.upper() and got_graph.upper() == exp_net.upper():
                verified_pins += 1
            else:
                pin_net_mismatches.append(
                    {
                        "designator": des,
                        "pin": pnum,
                        "expected_net": exp_net,
                        "parse_esch2_net": got_sch,
                        "graph_net": got_graph,
                    }
                )

    # 2) Structural & Electrical ERC checks (shorts, orphan/duplicate NET attrs, overlaps)
    power_gnd_shorts: list[str] = []
    for nname, cnet in graph.nets.items():
        if cnet.is_ground and cnet.is_power_rail:
            power_gnd_shorts.append(nname)
        pin_names_u = {pn.strip().upper() for _, _, pn in cnet.pins}
        if cnet.is_ground and any(k in pin_names_u for k in ("VIN", "VOUT", "VCC", "VDD", "5V", "3V3", "VBUS")):
            power_gnd_shorts.append(f"{nname}:power_pin_tied_to_gnd")

    stub_short_violations: list[dict[str, Any]] = []
    for i in range(len(stub_segments)):
        d1, p1, n1, ax1, ay1, ax2, ay2 = stub_segments[i]
        for j in range(i + 1, len(stub_segments)):
            d2, p2, n2, bx1, by1, bx2, by2 = stub_segments[j]
            if n1.upper() == n2.upper():
                continue
            if _segments_touch_or_intersect(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2, tol=0.5):
                stub_short_violations.append({"pin_a": f"{d1}.{p1}({n1})", "pin_b": f"{d2}.{p2}({n2})"})

    orphan_net_attrs: list[str] = []
    duplicate_wire_net_attrs: list[str] = []
    for pinfo in reloaded.pages.values():
        wire_attr_counts: dict[str, int] = defaultdict(int)
        live_wire_ids = {rid for (rt, rid), rec in pinfo.compacted_records.items() if rt == "WIRE" and rec.data is not None}
        live_comp_ids = {rid for (rt, rid), rec in pinfo.compacted_records.items() if rt == "COMPONENT" and rec.data is not None}
        for (rt, rid), rec in pinfo.compacted_records.items():
            if rt != "ATTR" or not isinstance(rec.data, dict) or rec.data.get("key") != "NET":
                continue
            par = str(rec.data.get("parentId") or "")
            if par in live_wire_ids:
                wire_attr_counts[par] += 1
            elif not any(par.startswith(cid) for cid in live_comp_ids):
                orphan_net_attrs.append(rid)
        for wid, cnt in wire_attr_counts.items():
            if cnt > 1:
                duplicate_wire_net_attrs.append(wid)

    frame_overlaps: list[dict[str, Any]] = []
    for i in range(len(module_reports)):
        ba = tuple(module_reports[i]["bbox"])
        for j in range(i + 1, len(module_reports)):
            bb = tuple(module_reports[j]["bbox"])
            if _boxes_overlap(ba, bb, pad=0.0):
                frame_overlaps.append({"module_a": module_reports[i]["title"], "module_b": module_reports[j]["title"]})

    # 3) Cross-page electrical semantic audit (`audit_schematic_semantics`)
    semantic_summary: dict[str, Any] = {
        "ran": False, "passed": True, "critical_count": 0, "warning_count": 0, "info_count": 0, "issues": [],
    }
    if run_electrical_audit:
        sem_rep = audit_schematic_semantics(esch2_path)
        semantic_summary = {
            "ran": True,
            "passed": bool(sem_rep.passed),
            "critical_count": int(sem_rep.critical_count),
            "warning_count": int(sem_rep.warning_count),
            "info_count": int(sem_rep.info_count),
            "device_count": int(sem_rep.device_count),
            "net_count": int(sem_rep.net_count),
            "issues": [it.to_dict() for it in sem_rep.issues],
        }

    # 4) LCSC catalog coverage
    lcsc_cov = _check_lcsc_catalog_coverage(placed_components)

    # 5) Optional native `lceda-pro format validate`
    fmt_summary: dict[str, Any] = {
        "format_validate_ran": False,
        "format_error_count": None,
        "format_warning_count": None,
        "format_problems": [],
    }
    if run_lceda_format_validate:
        if detect_lceda_executable() is not None:
            fv = LcedaCli().format_validate(esch2_path)
            fmt_summary = {
                "format_validate_ran": True,
                "format_error_count": int(fv.error_count),
                "format_warning_count": int(fv.warning_count),
                "format_problems": list(fv.problems),
            }
        else:
            fmt_summary["note"] = "lceda-pro executable not found"

    erc_checks = {
        "power_gnd_shorts": power_gnd_shorts,
        "stub_short_violations": stub_short_violations,
        "orphan_net_attrs": orphan_net_attrs,
        "duplicate_wire_net_attrs": duplicate_wire_net_attrs,
        "frame_overlaps": frame_overlaps,
        "erc_passed": (
            not power_gnd_shorts
            and not stub_short_violations
            and not orphan_net_attrs
            and not duplicate_wire_net_attrs
            and not frame_overlaps
        ),
    }

    pin_net_fidelity_ok = len(pin_net_mismatches) == 0 and verified_pins == total_declared
    fmt_ok = (not fmt_summary["format_validate_ran"]) or (fmt_summary["format_error_count"] == 0)
    overall_ok = (
        pin_net_fidelity_ok
        and erc_checks["erc_passed"]
        and semantic_summary["critical_count"] == 0
        and fmt_ok
    )

    return {
        "ok": overall_ok,
        "pin_net_fidelity_ok": pin_net_fidelity_ok,
        "verified_pins_count": verified_pins,
        "total_declared_pins_count": total_declared,
        "pin_net_mismatches": pin_net_mismatches,
        "erc_checks": erc_checks,
        "semantic_audit": semantic_summary,
        "lcsc_coverage": lcsc_cov,
        "format_validation": fmt_summary,
        "graph_device_count": len(graph.devices),
        "graph_net_count": len(graph.nets),
    }


def build_modular_fanout_schematic(
    modules: list[dict[str, Any]],
    *,
    project_path: str | Path | None = None,
    output_dir: str | Path | None = None,
    project_name: str = "modular_schematic",
    stub_len_sch: float = 10.0,
    run_electrical_audit: bool = True,
    run_lceda_format_validate: bool = False,
) -> dict[str, Any]:
    """Build or extend a multi-module EasyEDA V3 `.esch2` with outward pin fanout & electrical sign-off."""
    safe_name = re.sub(r"[^A-Za-z0-9_\-]+", "_", str(project_name or "modular_schematic")).strip("_") or "modular_schematic"
    out_dir_p = Path(output_dir) if output_dir is not None else None

    if project_path is not None:
        src_esch = find_esch2_files(project_path)[0]
        sch_doc = parse_esch2(src_esch)
        sch_patcher = SafeEschPatcher(sch_doc)
        append_res = append_modular_fanout_to_patcher(sch_patcher, modules, stub_len_sch=stub_len_sch)
        out_fname = src_esch.name if src_esch.suffix.lower() == ".esch2" else f"{src_esch.stem}_fanout.esch2"
        out_esch2 = (out_dir_p / out_fname) if out_dir_p is not None else src_esch.with_name(f"{src_esch.stem}_fanout.esch2")
        sch_patcher.write_to_file(out_esch2)
        sheet_info: dict[str, Any] = {"mode": "append_existing", "source_esch2": str(src_esch)}
    else:
        if out_dir_p is None:
            out_dir_p = Path(tempfile.mkdtemp(prefix="rf_pilot_modular_sch_"))
        out_dir_p.mkdir(parents=True, exist_ok=True)
        out_esch2 = out_dir_p / f"{safe_name}.esch2"

        # Pre-measure modules using a dry-run dimension pass to auto-size the sheet frame cleanly
        tmp_doc = SchematicDocument(
            source_path=out_esch2, doc_uuid="tmp", client="rf_pilot",
            max_ticket=1, sch_block_start_line=0, sch_block_end_line=0,
        )
        tmp_patcher = SafeEschPatcher(tmp_doc)
        mod_dims: list[tuple[float, float]] = []
        for idx_m, mod in enumerate(modules or (), start=1):
            title = str(mod.get("title") or mod.get("name") or f"功能模块 {idx_m}").strip()
            comps_norm = [_normalize_component_spec(c, tmp_patcher) for c in (mod.get("components") or ())]
            fw, fh, _ = _layout_module_cells(comps_norm, title, stub_len_sch=stub_len_sch, y_up=False)
            mod_dims.append((fw, fh))

        _, total_w, total_h = _pack_shelf_frames(mod_dims, max_row_w=1080.0, gap=_FRAME_GAP)
        sheet_size, sheet_w, sheet_h = _choose_sheet_size(total_w, total_h, margin=40.0)
        _create_blank_esch2(out_esch2, project_name=project_name, sheet_size=sheet_size, sheet_w=sheet_w, sheet_h=sheet_h)

        sch_doc = parse_esch2(out_esch2)
        sch_patcher = SafeEschPatcher(sch_doc)
        origin_xy = (40.0, round(-sheet_h + 40.0, 2))
        append_res = append_modular_fanout_to_patcher(
            sch_patcher, modules, origin_xy=origin_xy, stub_len_sch=stub_len_sch
        )
        sch_patcher.write_to_file(out_esch2)
        sheet_info = {"mode": "from_scratch", "sheet_size": sheet_size, "sheet_w": sheet_w, "sheet_h": sheet_h}

    ver = _verify_modular_schematic(
        out_esch2,
        append_res["expected_pin_nets"],
        append_res["modules"],
        append_res["components"],
        append_res["stub_segments"],
        run_electrical_audit=run_electrical_audit,
        run_lceda_format_validate=run_lceda_format_validate,
    )
    return {
        "ok": ver["ok"],
        "output_esch2": str(out_esch2),
        "project_name": project_name,
        "stub_len_sch": float(stub_len_sch),
        "sheet": sheet_info,
        "module_count": append_res["module_count"],
        "component_count": append_res["component_count"],
        "wire_count": append_res["wire_count"],
        "netflag_count": append_res["netflag_count"],
        "modules": append_res["modules"],
        "components": append_res["components"],
        "pin_net_fidelity_ok": ver["pin_net_fidelity_ok"],
        "verified_pins_count": ver["verified_pins_count"],
        "total_declared_pins_count": ver["total_declared_pins_count"],
        "pin_net_mismatches": ver["pin_net_mismatches"],
        "erc_checks": ver["erc_checks"],
        "semantic_audit": ver["semantic_audit"],
        "lcsc_coverage": ver["lcsc_coverage"],
        "format_validation": ver["format_validation"],
        "graph_device_count": ver["graph_device_count"],
        "graph_net_count": ver["graph_net_count"],
    }


__all__ = [
    "append_modular_fanout_to_patcher",
    "build_modular_fanout_schematic",
]
