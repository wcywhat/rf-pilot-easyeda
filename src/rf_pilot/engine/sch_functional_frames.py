"""Modular Chinese-Titled Schematic Functional Frames & Direct Solid-Wire Synthesizer.

Creates schema-valid V3 schematic rectangular enclosures (`RECT` + bottom-centered UTF-8
`TEXT`) around:
  - `原有核心电路` (tight core bounding box, excluding sheet border & titleblock)
  - `防反接保护电路` (PMOS + optional Zener + gate pull-down with solid internal wires & GND)
  - `电源指示灯` (horizontal inline POWER —[R]—[LED]— GND solid wire chain)
  - `磁珠滤波与去耦电路` (horizontal FB bus + vertical 90° decoupling caps onto shared GND bus)
  - `分段调试 0Ω 电阻` (neat vertical column of horizontal UPSTREAM —[0Ω]— DOWNSTREAM rows)
  - `过压限幅与运放隔离电路` (trimmer clamp / R_iso / bias load block)
"""

from __future__ import annotations

import math
from typing import Any

from ..eprj3.geometry import is_ground_net_name
from ..eprj3.parser import RawRecord
from ..eprj3.sch_parser import SafeEschPatcher, SchematicDocument
from .sch_label_layout import _boxes_overlap, build_sch_obstacle_map
from .sch_symbol_art import assert_all_group_primitives_inside_frame, enlarge_sheet_border_to_fit


def _record_rect_in_doc(sch_patcher: SafeEschPatcher, res: dict[str, Any], *, stroke_color: str = "#000000") -> None:
    pid = str(res.get("page_uuid") or sch_patcher._default_page_uuid or "")
    pinfo = sch_patcher.doc.pages.get(pid)
    if pinfo is None:
        return
    x1, y1, x2, y2 = res["bbox"]
    fid = str(res.get("frame_id") or "")
    tid = str(res.get("title_id") or "")
    if fid:
        pinfo.compacted_records[("RECT", fid)] = RawRecord(
            "SCH_PAGE", pid, "rf_pilot", "RECT", fid, 9999,
            {"dotX1": x1, "dotY1": y1, "dotX2": x2, "dotY2": y2, "strokeColor": stroke_color},
            -1,
        )
    if tid:
        pinfo.compacted_records[("TEXT", tid)] = RawRecord(
            "SCH_PAGE", pid, "rf_pilot", "TEXT", tid, 9999,
            {"x": 0.5 * (x1 + x2), "y": max(y1, y2) - 22.0, "value": res.get("title") or "", "fontSize": 14},
            -1,
        )


def _draw_functional_frame(
    sch_patcher: SafeEschPatcher,
    x1: float,
    y1: float,
    width: float,
    height: float,
    title: str,
    *,
    page_uuid: str | None = None,
) -> dict[str, Any]:
    res = sch_patcher.add_module_frame(
        x1,
        y1,
        width,
        height,
        title,
        stroke_color="#000000",
        title_color="#000000",
        stroke_style="SOLID",
        stroke_width=1.2,
        radius=0.0,
        prefix_slashes=False,
        title_position="bottom_inside",
        font_size=14.0,
        page_uuid=page_uuid,
    )
    _record_rect_in_doc(sch_patcher, res, stroke_color="#000000")
    return res


def _collect_existing_frame_boxes(sch_doc: SchematicDocument) -> list[tuple[float, float, float, float]]:
    sx0, sy0, sx1, sy1 = getattr(sch_doc, "sheet_bounds", None) or (35.0, 55.0, 1140.0, 810.0)
    sw = max(abs(sx1 - sx0), 200.0)
    sh = max(abs(sy1 - sy0), 200.0)
    boxes: list[tuple[float, float, float, float]] = []
    for pinfo in sch_doc.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type != "RECT" or not isinstance(rec.data, dict):
                continue
            try:
                x1 = float(rec.data.get("dotX1", rec.data.get("x1", 0.0)))
                y1 = float(rec.data.get("dotY1", rec.data.get("y1", 0.0)))
                x2 = float(rec.data.get("dotX2", rec.data.get("x2", 0.0)))
                y2 = float(rec.data.get("dotY2", rec.data.get("y2", 0.0)))
            except (TypeError, ValueError):
                continue
            bx0, bx1 = min(x1, x2), max(x1, x2)
            by0, by1 = min(y1, y2), max(y1, y2)
            is_sheet_border = (bx1 - bx0) >= 0.94 * sw and (by1 - by0) >= 0.94 * sh
            if not is_sheet_border and (bx1 - bx0) >= 40.0 and (by1 - by0) >= 35.0:
                boxes.append((bx0, by0, bx1, by1))
    return boxes


def frame_original_core_circuit(
    sch_patcher: SafeEschPatcher,
    *,
    exclude_comp_ids: set[str] | None = None,
    page_uuid: str | None = None,
) -> dict[str, Any] | None:
    """Draw a crisp black '原有核心电路' frame around pre-existing user schematic primitives (idempotent)."""
    sdoc = sch_patcher.doc
    for pinfo in sdoc.pages.values():
        for rec in pinfo.compacted_records.values():
            if rec.rec_type == "TEXT" and isinstance(rec.data, dict) and str(rec.data.get("value") or "").strip() == "原有核心电路":
                return None

    obs = build_sch_obstacle_map(sdoc, page_uuid=page_uuid, wire_inflate_mil=4.0, comp_pad_mil=12.0)
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    excl = exclude_comp_ids or set()
    pts_x: list[float] = []
    pts_y: list[float] = []
    core_cids: list[str] = []
    for cid, cbox in obs["component_boxes"].items():
        if cid in excl:
            continue
        core_cids.append(cid)
        pts_x.extend([cbox[0], cbox[2]])
        pts_y.extend([cbox[1], cbox[3]])
    for nfcid, nfbox in obs["netflag_boxes"]:
        if nfcid in excl:
            continue
        pts_x.extend([nfbox[0], nfbox[2]])
        pts_y.extend([nfbox[1], nfbox[3]])
    for _wid, _sid, wbox in obs["wire_boxes"]:
        pts_x.extend([wbox[0], wbox[2]])
        pts_y.extend([wbox[1], wbox[3]])
    for tb_it in obs["text_boxes"]:
        if tb_it["parent_id"] in excl:
            continue
        tb = tb_it["bbox"]
        pts_x.extend([tb[0], tb[2]])
        pts_y.extend([tb[1], tb[3]])
    if not pts_x or not pts_y:
        return None

    top_clamp = max(sy0, sy1 - 630.0) if (sy1 <= -150.0 and (sy1 - sy0) > 660.0) else (sy0 + 10.0)
    fx0 = max(sx0 + 10.0, min(pts_x) - 18.0)
    fy0 = max(top_clamp, min(pts_y) - 22.0)
    fx1 = min(sx1 - 10.0, max(pts_x) + 18.0)
    fy1 = min(sy1 - 10.0, max(pts_y) + 34.0)
    if min(pts_x) - 12.0 < sx0 or max(pts_x) + 12.0 > sx1 or min(pts_y) - 12.0 < top_clamp or max(pts_y) + 24.0 > sy1:
        enlarge_sheet_border_to_fit(sch_patcher, (min(pts_x) - 18.0, min(pts_y) - 22.0, max(pts_x) + 18.0, max(pts_y) + 34.0))
        sx0, sy0, sx1, sy1 = getattr(sdoc, "sheet_bounds", None) or (sx0, sy0, sx1, sy1)
        top_clamp = max(sy0, sy1 - 630.0) if (sy1 <= -150.0 and (sy1 - sy0) > 660.0) else (sy0 + 10.0)
        fx0 = max(sx0 + 10.0, min(pts_x) - 18.0)
        fy0 = max(top_clamp, min(pts_y) - 22.0)
        fx1 = min(sx1 - 10.0, max(pts_x) + 18.0)
        fy1 = min(sy1 - 10.0, max(pts_y) + 34.0)
    # Trim away titleblock if overlapping
    for tx0, ty0, tx1, ty1 in obs["title_block_boxes"]:
        if _boxes_overlap((fx0, fy0, fx1, fy1), (tx0, ty0, tx1, ty1), pad=2.0):
            if max(pts_y) < ty0:
                fy1 = min(fy1, ty0 - 12.0)
            elif min(pts_y) > ty1:
                fy0 = max(fy0, ty1 + 12.0)
            elif max(pts_x) < tx0:
                fx1 = min(fx1, tx0 - 12.0)
            elif min(pts_x) > tx1:
                fx0 = max(fx0, tx1 + 12.0)
    if fx1 - fx0 < 60.0 or fy1 - fy0 < 60.0:
        return None
    if fy0 <= min(pts_y) and fy1 >= max(pts_y) and fx0 <= min(pts_x) and fx1 >= max(pts_x):
        assert_all_group_primitives_inside_frame(sdoc, (fx0, fy0, fx1, fy1), core_cids, tol_mil=16.0)
    return _draw_functional_frame(sch_patcher, fx0, fy0, fx1 - fx0, fy1 - fy0, "原有核心电路", page_uuid=page_uuid)


def pick_free_sch_frame_rect(
    sch_doc: SchematicDocument,
    width: float,
    height: float,
    *,
    anchor_xy: tuple[float, float] | None = None,
    margin: float = 24.0,
    extra_rects: list[tuple[float, float, float, float]] | None = None,
    sch_patcher: SafeEschPatcher | None = None,
) -> tuple[float, float]:
    """Find an obstacle-free aligned rectangle [x, y, x+width, y+height] strictly inside `sheet_bounds` (enlarging sheet if needed)."""
    obs = build_sch_obstacle_map(sch_doc, wire_inflate_mil=10.0, comp_pad_mil=14.0)
    sx0, sy0, sx1, sy1 = obs["sheet_bounds"]
    sy0_safe = max(sy0, sy1 - 630.0) if (sy1 <= -150.0 and (sy1 - sy0) > 660.0) else sy0
    occ: list[tuple[float, float, float, float]] = list(obs["title_block_boxes"])
    occ.extend(obs["component_boxes"].values())
    occ.extend(nf[1] for nf in obs["netflag_boxes"])
    occ.extend(w[2] for w in obs["wire_boxes"])
    occ.extend(t["bbox"] for t in obs["text_boxes"])
    occ.extend(_collect_existing_frame_boxes(sch_doc))
    if extra_rects:
        occ.extend(extra_rects)

    x_lo = round(math.ceil((sx0 + margin) / 5.0) * 5.0, 2)
    x_hi = sx1 - margin - width
    y_lo = round(math.ceil((sy0_safe + margin) / 5.0) * 5.0, 2)
    y_hi = sy1 - margin - height
    ax, ay = anchor_xy if anchor_xy is not None else (x_lo + 0.5 * width, y_lo + 0.5 * height)

    if x_lo <= x_hi and y_lo <= y_hi:
        step = 20.0
        nx = max(1, int((x_hi - x_lo) // step) + 1)
        ny = max(1, int((y_hi - y_lo) // step) + 1)
        cands = [(round(x_lo + ix * step, 2), round(y_lo + iy * step, 2)) for iy in range(ny) for ix in range(nx)]
        cands.sort(key=lambda xy: (round(xy[1] / 40.0), round(xy[0] / 60.0), math.hypot(xy[0] - ax, xy[1] - ay)))
        for pad_try in (22.0, 10.0, 4.0):
            for rx, ry in cands:
                rect = (rx, ry, rx + width, ry + height)
                if not any(_boxes_overlap(rect, ob, pad=pad_try) for ob in occ):
                    return (rx, ry)

    # Enlarge red sheet border dynamically when current sheet has no space, keeping frames inside sheet!
    col_step = max(width + 36.0, 310.0)
    row_step = 20.0
    row_hi = max(y_lo + row_step, y_hi)
    ny_out = max(1, int((row_hi - y_lo) // row_step) + 1)
    chosen_out: tuple[float, float] | None = None
    for col in range(16):
        rx = round(math.ceil((sx1 + 35.0 + col * col_step) / 5.0) * 5.0, 2)
        for iy in range(ny_out):
            ry = round(y_lo + iy * row_step, 2)
            rect = (rx, ry, rx + width, ry + height)
            if not any(_boxes_overlap(rect, ob, pad=18.0) for ob in occ):
                chosen_out = (rx, ry)
                break
        if chosen_out is not None:
            break
    if chosen_out is None:
        max_occ_x = max((ob[2] for ob in occ), default=sx1)
        chosen_out = (round(math.ceil((max_occ_x + 40.0) / 5.0) * 5.0, 2), round(y_lo, 2))
    chosen_out = (round(round(chosen_out[0] / 5.0) * 5.0, 2), round(round(chosen_out[1] / 5.0) * 5.0, 2))
    if sch_patcher is not None:
        enlarge_sheet_border_to_fit(sch_patcher, (chosen_out[0], chosen_out[1], chosen_out[0] + width, chosen_out[1] + height))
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


def _place_block_part(
    sch_patcher: SafeEschPatcher,
    item: dict[str, Any],
    x: float,
    y: float,
    *,
    rotation: float = 0.0,
) -> dict[str, Any]:
    cspec = item["cspec"]
    pin_nets = item["pin_nets"]
    role = str(cspec.get("role") or "resistor").strip().lower()
    is_3pin = len(pin_nets) >= 3 or any(k in str(cspec.get("package") or "").upper() for k in ("SOT-23", "3296", "SOIC"))
    if len(pin_nets) <= 2 and not is_3pin:
        res = sch_patcher.add_passive_component(
            designator=item["designator"],
            value=str(cspec.get("value") or ""),
            package=str(cspec.get("package") or "0603"),
            lcsc_id=str(cspec.get("lcsc_id") or ""),
            mpn=str(cspec.get("mpn") or cspec.get("value") or item["designator"]),
            x=x,
            y=y,
            net_a=pin_nets.get("1", ""),
            net_b=pin_nets.get("2", ""),
            role=role,
            voltage_rating=str(cspec.get("voltage_rating") or ""),
            unique_id=item.get("unique_id"),
            footprint_uuid=item.get("footprint_uuid"),
            device_uuid=item.get("device_uuid"),
            rotation=rotation,
            manufacturer=str(cspec.get("manufacturer") or ""),
            footprint_lines=item.get("footprint_lines"),
            add_stubs=False,
        )
    else:
        pin_names = dict(cspec.get("pin_names") or {})
        pin_defs = []
        ordered = sorted(pin_nets.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
        for idx_p, pnum in enumerate(ordered):
            pname = str(pin_names.get(pnum) or ("K" if (role in ("led", "zener", "diode") and pnum == "1") else ("A" if (role in ("led", "zener", "diode") and pnum == "2") else pnum)))
            if role == "pmos":
                side = "left" if pnum in ("1", "3") or pname.upper() in ("G", "D") else "right"
            elif role in ("led", "zener", "diode"):
                side = "left" if pnum == "1" else "right"
            else:
                half = (len(ordered) + 1) // 2
                side = "left" if idx_p < half else "right"
            pin_defs.append({"num": pnum, "name": pname, "net": pin_nets[pnum], "side": side})
        res = sch_patcher.add_ic_component(
            designator=item["designator"],
            value=str(cspec.get("value") or ""),
            package=str(cspec.get("package") or "SOT-23"),
            lcsc_id=str(cspec.get("lcsc_id") or ""),
            mpn=str(cspec.get("mpn") or cspec.get("value") or item["designator"]),
            x=x,
            y=y,
            pin_defs=pin_defs,
            unique_id=item.get("unique_id"),
            footprint_uuid=item.get("footprint_uuid"),
            device_uuid=item.get("device_uuid"),
            manufacturer=str(cspec.get("manufacturer") or ""),
            footprint_lines=item.get("footprint_lines"),
            add_stubs=False,
            symbol_role=role,
        )
    return res


def _pin_tip(sch_patcher: SafeEschPatcher, comp_id: str, pnum: str, fallback: tuple[float, float]) -> tuple[float, float]:
    return sch_patcher.doc.get_component_pin_tips(comp_id).get(str(pnum), fallback)


def _is_rail_like_net(net_name: str) -> bool:
    u = str(net_name or "").strip().upper()
    return bool(u) and (is_ground_net_name(u) or any(tok in u for tok in ("VCC", "VDD", "VBUS", "VIN", "3V3", "3.3V", "5V", "2.5V", "1V8", "12V", "24V", "PWR")))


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
    eff_y_down = not bool(c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up")
    r_pfx = f"{rail_label.strip()} " if rail_label.strip() else ""
    is_bypass_sub = group_kind in ("subcircuit", "hf_bypass") and all(
        str(it["cspec"].get("role") or "").lower() in ("capacitor", "ferrite_bead", "fb") for it in items
    )
    if group_kind == "reverse_polarity":
        has_shunts = any(str(it["cspec"].get("role") or "").lower() != "pmos" for it in items)
        fw, fh = 360.0, (312.0 if has_shunts else 240.0)
        title = f"{r_pfx}防反接保护电路"
    elif group_kind == "power_led":
        fw, fh, title = 360.0, 172.0, "电源指示灯"
    elif group_kind == "ferrite_decoupling":
        fbs = [it for it in items if str(it["cspec"].get("role") or "").lower() in ("ferrite_bead", "fb", "bead")]
        caps = [it for it in items if str(it["cspec"].get("role") or "").lower() == "capacitor"]
        fw, fh = max(420.0, 264.0 + len(caps) * 128.0 + 58.0), 256.0
        title = f"{r_pfx}磁珠滤波与去耦电路" if fbs else f"{r_pfx}去耦滤波电路"
    elif group_kind == "debug_0r":
        fw, fh, title = 330.0, max(164.0, 146.0 + max(0, len(items) - 1) * 48.0), f"{r_pfx}分段调试 0Ω 电阻"
    elif group_kind == "branch_decoupling" or is_bypass_sub:
        fw = max(300.0, 102.0 + len(items) * 128.0 + 56.0)
        fh = 256.0
        title = f"{r_pfx}后级模块去耦电路" if group_kind == "branch_decoupling" else "高频旁路滤波电路"
    elif group_kind in ("subcircuit", "hf_bypass"):
        cols = min(len(items), 3)
        any_ic = any(
            len(it["pin_nets"]) >= 3
            or any(k in str(it["cspec"].get("package") or "").upper() for k in ("SOT", "SOD", "SOIC", "HDR", "CON", "OLED", "SW", "QFP", "QFN"))
            for it in items
        )
        col_w = 200.0 if any_ic else 156.0
        max_rows = max(((len(it["pin_nets"]) + 1) // 2 if len(it["pin_nets"]) >= 3 else 1) for it in items)
        row_h = max(112.0, max_rows * 24.0 + 86.0)
        fw = max(300.0, 66.0 + cols * col_w + 66.0)
        fh = max(172.0, 74.0 + ((len(items) + cols - 1) // cols) * row_h + 44.0)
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
        fw, fh = 360.0, max(172.0, 166.0 + max(0, len(items) - 1) * 72.0)
        title = f"{r_pfx}过压限幅保护电路" if (has_clamp or is_shunt_clamp) else "运放隔离与偏置电路"

    fx, fy = pick_free_sch_frame_rect(sch_patcher.doc, fw, fh, extra_rects=extra_frame_rects, sch_patcher=sch_patcher)
    if extra_frame_rects is not None:
        extra_frame_rects.append((fx, fy, fx + fw, fy + fh))

    def _cap_rail_net(cp: dict[str, Any]) -> tuple[str, str]:
        n1, n2 = cp["pin_nets"].get("1", ""), cp["pin_nets"].get("2", "")
        if is_ground_net_name(n1) and not is_ground_net_name(n2):
            return n2, n1
        return n1, (n2 or "GND")

    placed_comp_ids: list[str] = []
    if group_kind == "power_led":
        r_it = next((it for it in items if str(it["cspec"].get("role") or "").lower() == "resistor"), items[0])
        d_it = next((it for it in items if it is not r_it), None)
        cy, rx = round(fy + 70.0, 2), round(fx + 120.0, 2)
        r_res = _place_block_part(sch_patcher, r_it, rx, cy, rotation=0.0)
        placed_comp_ids.append(r_res["component_id"])
        p1_net = r_it["pin_nets"].get("1", "")
        t_r1 = _pin_tip(sch_patcher, r_res["component_id"], "1", (rx - 20.0, cy))
        t_r2 = _pin_tip(sch_patcher, r_res["component_id"], "2", (rx + 20.0, cy))
        in_pt = (round(fx + 55.0, 2), t_r1[1])
        sch_patcher.add_wire([in_pt, t_r1], net_name=p1_net)
        sch_patcher.add_power_rail_flag(in_pt[0], in_pt[1], p1_net, is_gnd=False, y_down=eff_y_down)
        if d_it is not None:
            dx = round(rx + 130.0, 2)
            d_res = _place_block_part(sch_patcher, d_it, dx, cy, rotation=180.0)
            placed_comp_ids.append(d_res["component_id"])
            t_da = _pin_tip(sch_patcher, d_res["component_id"], "2", (dx - 20.0, cy))
            t_dk = _pin_tip(sch_patcher, d_res["component_id"], "1", (dx + 20.0, cy))
            sch_patcher.add_wire([t_r2, t_da], net_name=r_it["pin_nets"].get("2", ""), label_offset_y=(18.0 if eff_y_down else -20.0))
            gnd_pt, gnd_net = (round(fx + fw - 55.0, 2), t_dk[1]), d_it["pin_nets"].get("1", "GND")
            sch_patcher.add_wire([t_dk, gnd_pt], net_name=gnd_net)
            sch_patcher.add_power_rail_flag(gnd_pt[0], gnd_pt[1], gnd_net, is_gnd=True, y_down=eff_y_down)

    elif group_kind == "reverse_polarity":
        pmos = next((it for it in items if str(it["cspec"].get("role") or "").lower() == "pmos"), items[0])
        shunts = [it for it in items if it is not pmos]
        qx, qy = round(round((fx + 0.5 * fw) / 5.0) * 5.0, 2), round(fy + 95.0, 2)
        q_res = _place_block_part(sch_patcher, pmos, qx, qy, rotation=0.0)
        placed_comp_ids.append(q_res["component_id"])
        td = _pin_tip(sch_patcher, q_res["component_id"], "3", (qx - 40.0, qy - 10.0))
        ts = _pin_tip(sch_patcher, q_res["component_id"], "2", (qx + 40.0, qy + 10.0))
        tg = _pin_tip(sch_patcher, q_res["component_id"], "1", (qx - 40.0, qy + 10.0))
        n_in, n_out, n_gate = pmos["pin_nets"].get("3", "VIN"), pmos["pin_nets"].get("2", "VPROT"), pmos["pin_nets"].get("1", "GND")
        in_x, out_x = round(fx + 55.0, 2), round(fx + fw - 55.0, 2)
        sch_patcher.add_wire([(in_x, td[1]), td], net_name=n_in)
        sch_patcher.add_power_rail_flag(in_x, td[1], n_in, is_gnd=False, y_down=eff_y_down)
        sch_patcher.add_wire([ts, (out_x, ts[1])], net_name=n_out)
        sch_patcher.add_power_rail_flag(out_x, ts[1], n_out, is_gnd=False, y_down=eff_y_down)
        if shunts:
            gy_drop, gnd_flag_y, tap_x = round(fy + 190.0, 2), round(fy + 215.0, 2), round(fx + 195.0, 2)
            sch_patcher.add_wire([tg, (tg[0], gy_drop - 30.0), (tap_x, gy_drop - 30.0), (tap_x, gy_drop)], net_name=n_gate)
            for idx_s, sh in enumerate(shunts):
                sx = round(fx + 120.0 + idx_s * 130.0, 2)
                s_res = _place_block_part(sch_patcher, sh, sx, gy_drop, rotation=0.0)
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
                        flag_x = round(fx + 55.0, 2)
                        sch_patcher.add_wire([(flag_x, tip_p[1]), tip_p], net_name=pn)
                        sch_patcher.add_power_rail_flag(flag_x, tip_p[1], pn, is_gnd=False, y_down=eff_y_down)
        else:
            gnd_y = round(fy + 150.0, 2)
            sch_patcher.add_wire([tg, (tg[0], gnd_y)], net_name=n_gate)
            sch_patcher.add_power_rail_flag(tg[0], gnd_y, n_gate, is_gnd=True, y_down=eff_y_down)

    elif group_kind in ("ferrite_decoupling", "branch_decoupling") or is_bypass_sub:
        fbs = [it for it in items if str(it["cspec"].get("role") or "").lower() in ("ferrite_bead", "fb")]
        caps = [it for it in items if it not in fbs]
        bus_y, cap_y, gnd_y = round(fy + 60.0, 2), round(fy + 110.0, 2), round(fy + 160.0, 2)
        fb_out_net = ""
        left_x, right_x = round(fx + 55.0, 2), round(fx + fw - 55.0, 2)
        if fbs:
            fb = fbs[0]
            fbx = round(fx + 150.0, 2)
            fb_res = _place_block_part(sch_patcher, fb, fbx, bus_y, rotation=0.0)
            placed_comp_ids.append(fb_res["component_id"])
            tf1 = _pin_tip(sch_patcher, fb_res["component_id"], "1", (fbx - 20.0, bus_y))
            tf2 = _pin_tip(sch_patcher, fb_res["component_id"], "2", (fbx + 20.0, bus_y))
            in_net, fb_out_net = fb["pin_nets"].get("1", "PROT"), fb["pin_nets"].get("2", "FILT")
            sch_patcher.add_wire([(left_x, bus_y), tf1], net_name=in_net)
            sch_patcher.add_power_rail_flag(left_x, bus_y, in_net, is_gnd=False, y_down=eff_y_down)
            fb_caps = [c for c in caps if _cap_rail_net(c)[0].strip().upper() == fb_out_net.strip().upper()]
            other_caps = [c for c in caps if c not in fb_caps]
            caps = fb_caps + other_caps
            bus_end_x = round(fx + 265.0 + max(0, len(fb_caps) - 1) * 130.0 + 35.0, 2) if fb_caps else right_x
            sch_patcher.add_wire([tf2, (min(right_x, bus_end_x), bus_y)], net_name=fb_out_net)
            sch_patcher.add_power_rail_flag(min(right_x, bus_end_x), bus_y, fb_out_net, is_gnd=False, y_down=eff_y_down)

        start_cx = round(fx + (265.0 if fbs else 100.0), 2)
        for idx_c, cp in enumerate(caps):
            cx = round(start_cx + idx_c * 130.0, 2)
            c_res = _place_block_part(sch_patcher, cp, cx, cap_y, rotation=270.0)
            placed_comp_ids.append(c_res["component_id"])
            t_a = _pin_tip(sch_patcher, c_res["component_id"], "1", (cx, cap_y - 20.0))
            t_b = _pin_tip(sch_patcher, c_res["component_id"], "2", (cx, cap_y + 20.0))
            top_pt = t_a if t_a[1] <= t_b[1] else t_b
            bot_pt = t_b if top_pt == t_a else t_a
            rail_n, bot_n = _cap_rail_net(cp)
            if rail_n:
                sch_patcher.add_wire([top_pt, (top_pt[0], bus_y)], net_name=rail_n)
                if not fbs or rail_n.strip().upper() != fb_out_net.strip().upper():
                    sch_patcher.add_power_rail_flag(top_pt[0], bus_y, rail_n, is_gnd=is_ground_net_name(rail_n), y_down=eff_y_down)
            if bot_n:
                sch_patcher.add_wire([bot_pt, (bot_pt[0], gnd_y)], net_name=bot_n)
                sch_patcher.add_power_rail_flag(bot_pt[0], gnd_y, bot_n, is_gnd=is_ground_net_name(bot_n), y_down=eff_y_down)

    elif group_kind == "debug_0r":
        row_x, top_y = round(fx + 0.5 * fw, 2), round(fy + 70.0, 2)
        in_x, out_x = round(fx + 58.0, 2), round(fx + fw - 58.0, 2)
        n1_vals = [str(it["pin_nets"].get("1", "")).strip() for it in items]
        shared_in = len(items) > 1 and bool(n1_vals[0]) and all(nv == n1_vals[0] for nv in n1_vals)
        if shared_in:
            last_ry = round(top_y + (len(items) - 1) * 48.0, 2)
            sch_patcher.add_wire([(in_x, top_y), (in_x, last_ry)], net_name=n1_vals[0])
            sch_patcher.add_power_rail_flag(in_x, top_y, n1_vals[0], is_gnd=is_ground_net_name(n1_vals[0]), y_down=eff_y_down)
        for idx_r, it in enumerate(items):
            ry = round(top_y + idx_r * 48.0, 2)
            r_res = _place_block_part(sch_patcher, it, row_x, ry, rotation=0.0)
            placed_comp_ids.append(r_res["component_id"])
            t1 = _pin_tip(sch_patcher, r_res["component_id"], "1", (row_x - 20.0, ry))
            t2 = _pin_tip(sch_patcher, r_res["component_id"], "2", (row_x + 20.0, ry))
            n1, n2 = it["pin_nets"].get("1", ""), it["pin_nets"].get("2", "")
            if n1:
                sch_patcher.add_wire([(in_x, t1[1]), t1], net_name=n1)
                if not shared_in:
                    sch_patcher.add_power_rail_flag(in_x, t1[1], n1, is_gnd=is_ground_net_name(n1), y_down=eff_y_down)
            if n2:
                sch_patcher.add_wire([t2, (out_x, t2[1])], net_name=n2)
                sch_patcher.add_power_rail_flag(out_x, t2[1], n2, is_gnd=is_ground_net_name(n2), y_down=eff_y_down)

    elif group_kind in ("subcircuit", "hf_bypass"):
        cols = min(len(items), 3)
        any_ic = any(
            len(it["pin_nets"]) >= 3
            or any(k in str(it["cspec"].get("package") or "").upper() for k in ("SOT", "SOD", "SOIC", "HDR", "CON", "OLED", "SW", "QFP", "QFN"))
            for it in items
        )
        col_w = 200.0 if any_ic else 156.0
        max_rows = max(((len(it["pin_nets"]) + 1) // 2 if len(it["pin_nets"]) >= 3 else 1) for it in items)
        row_h = max(112.0, max_rows * 24.0 + 86.0)
        for idx_it, it in enumerate(items):
            r_i, c_i = idx_it // cols, idx_it % cols
            px, py = round(fx + 66.0 + (c_i + 0.5) * col_w, 2), round(fy + 74.0 + (r_i + 0.5) * row_h - 14.0, 2)
            p_res = _place_block_part(sch_patcher, it, px, py, rotation=0.0)
            placed_comp_ids.append(p_res["component_id"])
            for pnum, net_val in it["pin_nets"].items():
                if not str(net_val or "").strip():
                    continue
                tip = _pin_tip(sch_patcher, p_res["component_id"], pnum, (px, py))
                dx_sign = -1.0 if tip[0] < px - 1.0 else 1.0
                end_pt = (round(tip[0] + dx_sign * 22.0, 2), tip[1])
                sch_patcher.add_wire([tip, end_pt], net_name=net_val)
                if _is_rail_like_net(net_val):
                    sch_patcher.add_power_rail_flag(end_pt[0], end_pt[1], net_val, is_gnd=is_ground_net_name(net_val), y_down=eff_y_down)

    else:
        row_x, top_y = round(fx + 0.5 * fw, 2), round(fy + 74.0, 2)
        in_x, out_x = round(fx + 72.0, 2), round(fx + fw - 72.0, 2)
        for idx_p, it in enumerate(items):
            cy = round(top_y + idx_p * 72.0, 2)
            p_res = _place_block_part(sch_patcher, it, row_x, cy, rotation=0.0)
            placed_comp_ids.append(p_res["component_id"])
            t1, t2 = _pin_tip(sch_patcher, p_res["component_id"], "1", (row_x - 20.0, cy)), _pin_tip(sch_patcher, p_res["component_id"], "2", (row_x + 20.0, cy))
            n1, n2 = it["pin_nets"].get("1", ""), it["pin_nets"].get("2", "")
            if n1:
                sch_patcher.add_wire([(in_x, t1[1]), t1], net_name=n1)
                sch_patcher.add_power_rail_flag(in_x, t1[1], n1, is_gnd=is_ground_net_name(n1), y_down=eff_y_down)
            if n2:
                sch_patcher.add_wire([t2, (out_x, t2[1])], net_name=n2)
                sch_patcher.add_power_rail_flag(out_x, t2[1], n2, is_gnd=is_ground_net_name(n2), y_down=eff_y_down)

    assert_all_group_primitives_inside_frame(sch_patcher.doc, (fx, fy, fx + fw, fy + fh), placed_comp_ids, tol_mil=2.0)
    frame_res = _draw_functional_frame(sch_patcher, fx, fy, fw, fh, title)
    return {"frame": frame_res, "group_kind": group_kind, "title": title, "component_ids": placed_comp_ids}
