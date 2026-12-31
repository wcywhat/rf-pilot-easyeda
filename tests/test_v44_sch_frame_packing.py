"""Heterogeneous synthetic unit tests for compact schematic functional frames & masonry packing."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2
from rf_pilot.engine.sch_functional_frames import (
    _collect_existing_frame_boxes,
    frame_original_core_circuit,
    pick_free_sch_frame_rect,
    synthesize_functional_sch_block,
)
from rf_pilot.engine.sch_label_layout import _boxes_overlap, compute_sch_overlap_count, optimize_schematic_labels_file
from rf_pilot.engine.sch_symbol_art import all_functional_frames_inside_sheet_frame, assert_all_group_primitives_inside_frame


def _rec(rtype: str, rid: str, tk: int, data: dict[str, Any]) -> str:
    outer = {"type": rtype, "id": rid, "ticket": tk}
    return f"{json.dumps(outer, separators=(',', ':'))}||{json.dumps(data, separators=(',', ':'), ensure_ascii=False)}|"


def _edge_gap(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    return math.hypot(max(0.0, max(a[0] - b[2], b[0] - a[2])), max(0.0, max(a[1] - b[3], b[1] - a[3])))


def _make_synthetic_a4_esch2(
    sch_path: Path,
    *,
    y_up: bool = False,
    core_xs: tuple[float, float] = (140.0, 440.0),
    core_ys: tuple[float, float] | None = None,
    tb_x0: float = 700.0,
) -> None:
    """Build a generic synthetic A4 schematic with Drawing-Symbol border, TABLE titleblock & core circuit."""
    sym_frm, dev_frm = "sym_a4_pack", "dev_a4_pack"
    sym_u, dev_u = "sym_ic2_pack", "dev_ic2_pack"
    cy_lo, cy_hi = core_ys if core_ys is not None else ((420.0, 680.0) if y_up else (-660.0, -340.0))
    tb_start_y = 160.0 if y_up else -160.0
    canvas_d = {"originX": 0, "originY": 0, "yAxisDirection": "up"} if y_up else {"viewBox": [0, -825, 1170, 825], "scale": 1}
    sym_canvas = {"originX": 0, "originY": 0, "yAxisDirection": "up"} if y_up else {"originX": 0, "originY": 0}
    tb_w = max(200.0, 1150.0 - tb_x0)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_frm}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "source": "", "docType": 20}),
        _rec("CANVAS", "CANVAS", 3, sym_canvas),
        _rec("PART", "p_frm", 4, {"BBOX": [0, 0, 1170, 825] if y_up else [0, -825, 1170, 0], "title": ""}),
        _rec("TABLE", "tb_a4", 5, {"startX": tb_x0, "startY": tb_start_y, "rowSizes": [70.0, 70.0], "colSizes": [0.5 * tb_w, 0.5 * tb_w]}),
        _rec("DOCHEAD", "DOCHEAD", 6, {"docType": "DEVICE", "uuid": dev_frm}),
        _rec("META", "META", 7, {"title": "Drawing-Symbol_A4", "source": "", "attributes": {"Symbol": sym_frm, "Width": "1170", "Height": "825", "Size": "A4", "Blade Width": "10"}}),
        _rec("DOCHEAD", "DOCHEAD", 8, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", 9, {"title": "GEN_2P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 10, sym_canvas),
        _rec("PART", "p_u", 11, {"BBOX": [-15, -10, 15, 10], "title": ""}),
        _rec("PIN", "pu1", 12, {"partId": "p_u", "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 180, "display": True, "pinShape": "NONE"}),
        _rec("ATTR", "pu1n", 13, {"partId": "p_u", "parentId": "pu1", "key": "Pin Name", "value": "1", "valueVisible": False}),
        _rec("ATTR", "pu1k", 14, {"partId": "p_u", "parentId": "pu1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("PIN", "pu2", 15, {"partId": "p_u", "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 0, "display": True, "pinShape": "NONE"}),
        _rec("ATTR", "pu2n", 16, {"partId": "p_u", "parentId": "pu2", "key": "Pin Name", "value": "2", "valueVisible": False}),
        _rec("ATTR", "pu2k", 17, {"partId": "p_u", "parentId": "pu2", "key": "Pin Number", "value": "2", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 18, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", 19, {"title": "GEN_2P", "source": "lcsc", "attributes": {"Symbol": sym_u}}),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "pg_pack_01"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, canvas_d),
        _rec("COMPONENT", "c_frm", 23, {"partId": "p_frm", "x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": y_up}),
        _rec("ATTR", "af_d", 24, {"parentId": "c_frm", "key": "Device", "value": dev_frm, "valueVisible": False}),
        _rec("ATTR", "af_s", 25, {"parentId": "c_frm", "key": "Symbol", "value": sym_frm, "valueVisible": False}),
        _rec("ATTR", "af_w", 26, {"parentId": "c_frm", "key": "Width", "value": "1170", "valueVisible": False}),
        _rec("ATTR", "af_h", 27, {"parentId": "c_frm", "key": "Height", "value": "825", "valueVisible": False}),
        _rec("ATTR", "af_sz", 28, {"parentId": "c_frm", "key": "Size", "value": "A4", "valueVisible": False}),
        _rec("ATTR", "af_bw", 29, {"parentId": "c_frm", "key": "Blade Width", "value": "10", "valueVisible": False}),
        # Core circuit spanning [core_xs[0]..core_xs[1]] x [cy_lo..cy_hi]
        _rec("COMPONENT", "c_core1", 30, {"partId": "p_u", "x": core_xs[0], "y": cy_lo, "rotation": 0, "yAxisUp": y_up}),
        _rec("ATTR", "ac1d", 31, {"parentId": "c_core1", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac1s", 32, {"parentId": "c_core1", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac1n", 33, {"parentId": "c_core1", "key": "Designator", "value": "U101", "valueVisible": True, "x": core_xs[0] - 10.0, "y": cy_lo - 18.0, "fontSize": 10.0}),
        _rec("COMPONENT", "c_core2", 34, {"partId": "p_u", "x": core_xs[1], "y": cy_hi, "rotation": 0, "yAxisUp": y_up}),
        _rec("ATTR", "ac2d", 35, {"parentId": "c_core2", "key": "Device", "value": dev_u, "valueVisible": False}),
        _rec("ATTR", "ac2s", 36, {"parentId": "c_core2", "key": "Symbol", "value": sym_u, "valueVisible": False}),
        _rec("ATTR", "ac2n", 37, {"parentId": "c_core2", "key": "Designator", "value": "U102", "valueVisible": True, "x": core_xs[1] - 10.0, "y": cy_hi - 18.0, "fontSize": 10.0}),
        _rec("WIRE", "w_core", 38, {"zIndex": 12}),
        _rec("LINE", "l_core1", 39, {"lineGroup": "w_core", "startX": core_xs[0] + 20.0, "startY": cy_lo, "endX": core_xs[1] - 20.0, "endY": cy_lo}),
        _rec("LINE", "l_core2", 40, {"lineGroup": "w_core", "startX": core_xs[1] - 20.0, "startY": cy_lo, "endX": core_xs[1] - 20.0, "endY": cy_hi}),
        _rec("ATTR", "aw_core", 41, {"parentId": "w_core", "key": "NET", "value": "BUS_MAIN", "valueVisible": True, "x": 0.5 * (core_xs[0] + core_xs[1]), "y": cy_lo - 14.0, "fontSize": 10.0}),
    ]
    sch_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def _mixed_functional_blocks() -> list[tuple[str, str, list[dict[str, Any]]]]:
    """Return 7 heterogeneous synthetic functional blocks covering all standard module kinds."""
    return [
        (
            "reverse_polarity",
            "12V",
            [
                {"designator": "Q201", "cspec": {"role": "pmos", "value": "AO3401A", "package": "SOT-23", "mpn": "AO3401A", "pin_names": {"1": "G", "2": "S", "3": "D"}}, "pin_nets": {"1": "12V_GATE", "2": "12V_PROT", "3": "VIN_12V"}},
                {"designator": "D201", "cspec": {"role": "zener", "value": "BZT52C10", "package": "SOD-123", "mpn": "BZT52C10"}, "pin_nets": {"1": "12V_PROT", "2": "12V_GATE"}},
                {"designator": "R201", "cspec": {"role": "resistor", "value": "100kΩ", "package": "0603", "mpn": "100k"}, "pin_nets": {"1": "12V_GATE", "2": "GND"}},
            ],
        ),
        (
            "power_led",
            "12V",
            [
                {"designator": "R202", "cspec": {"role": "resistor", "value": "2.2kΩ", "package": "0603", "mpn": "2.2k"}, "pin_nets": {"1": "12V_PROT", "2": "LED_A_12V"}},
                {"designator": "D202", "cspec": {"role": "led", "value": "LED_GRN", "package": "0603", "mpn": "LED_GRN"}, "pin_nets": {"2": "LED_A_12V", "1": "GND"}},
            ],
        ),
        (
            "ferrite_decoupling",
            "12V",
            [
                {"designator": "FB201", "cspec": {"role": "ferrite_bead", "value": "600R@100MHz", "package": "0603", "mpn": "FB600"}, "pin_nets": {"1": "12V_PROT", "2": "12V_FILT"}},
                {"designator": "C201", "cspec": {"role": "capacitor", "value": "10uF", "package": "0805", "mpn": "10uF"}, "pin_nets": {"1": "12V_FILT", "2": "GND"}},
                {"designator": "C202", "cspec": {"role": "capacitor", "value": "100nF", "package": "0603", "mpn": "100nF"}, "pin_nets": {"1": "12V_FILT", "2": "GND"}},
            ],
        ),
        (
            "debug_0r",
            "12V",
            [
                {"designator": "R203", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "12V_FILT", "2": "12V_DIG"}},
                {"designator": "R204", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "12V_FILT", "2": "12V_ANA"}},
            ],
        ),
        (
            "branch_decoupling",
            "12V",
            [
                {"designator": "C203", "cspec": {"role": "capacitor", "value": "10uF", "package": "0603", "mpn": "10uF"}, "pin_nets": {"1": "12V_DIG", "2": "GND"}},
                {"designator": "C204", "cspec": {"role": "capacitor", "value": "100nF", "package": "0603", "mpn": "100nF"}, "pin_nets": {"1": "12V_ANA", "2": "GND"}},
            ],
        ),
        (
            "repair_patch",
            "3.3V",
            [
                {"designator": "R205", "cspec": {"role": "resistor", "value": "10Ω", "package": "0603", "mpn": "10R"}, "pin_nets": {"1": "3V3_REF", "2": "3V3_ISO"}},
                {"designator": "R206", "cspec": {"role": "resistor", "value": "2.4kΩ", "package": "0603", "mpn": "2.4k"}, "pin_nets": {"1": "3V3_REF", "2": "GND"}},
            ],
        ),
        (
            "subcircuit",
            "传感器接口电路",
            [
                {"designator": "U201", "cspec": {"role": "ic", "value": "SENS_DRV", "package": "SOIC-8", "mpn": "SENS_DRV", "pin_names": {"1": "VDD", "2": "SDA", "3": "SCL", "4": "GND"}}, "pin_nets": {"1": "3V3_ISO", "2": "I2C_SDA", "3": "I2C_SCL", "4": "GND"}},
                {"designator": "R207", "cspec": {"role": "resistor", "value": "4.7kΩ", "package": "0603", "mpn": "4.7k"}, "pin_nets": {"1": "3V3_ISO", "2": "I2C_SDA"}},
            ],
        ),
    ]


def _assert_masonry_invariants(
    re_sdoc: Any,
    core_bbox: tuple[float, float, float, float],
    added_bboxes: list[tuple[float, float, float, float]],
    placed_groups: list[tuple[tuple[float, float, float, float], list[str]]],
) -> None:
    all_bboxes = [core_bbox] + added_bboxes
    # 1. Zero pairwise overlap & minimum crisp gap >= 14.0 across all frames
    for i in range(len(all_bboxes)):
        for j in range(i + 1, len(all_bboxes)):
            assert not _boxes_overlap(all_bboxes[i], all_bboxes[j], pad=0.0), f"Frames {i} and {j} overlap: {all_bboxes[i]} vs {all_bboxes[j]}"
            assert _edge_gap(all_bboxes[i], all_bboxes[j]) >= 13.9, f"Frames {i} and {j} too close: {all_bboxes[i]} vs {all_bboxes[j]}"

    # 2. Every added frame sits within <= 25.0 sch-units of at least one neighbor (zero empty deserts!)
    for idx, fb in enumerate(added_bboxes):
        neighbors = [b for k, b in enumerate(all_bboxes) if k != idx + 1]
        min_gap = min(_edge_gap(fb, nb) for nb in neighbors)
        assert min_gap <= 25.0, f"Frame {idx} stranded at min_gap={min_gap:.1f} (>25.0): {fb}"

    # 3. Stacked frames in the same column share exact aligned left edges and crisp 14..20 gap
    cols: list[list[tuple[float, float, float, float]]] = []
    for fb in sorted(added_bboxes, key=lambda b: (b[0], b[1])):
        grp = next((c for c in cols if abs(fb[0] - c[0][0]) <= 8.0), None)
        if grp is not None:
            grp.append(fb)
        else:
            cols.append([fb])
    stacked_pairs = 0
    for col in cols:
        col.sort(key=lambda b: b[1])
        for a, b in zip(col, col[1:]):
            assert abs(a[0] - b[0]) <= 5.0, f"Column left edges misaligned: {a} vs {b}"
            vgap = b[1] - a[3]
            assert 14.0 <= vgap <= 20.0, f"Column vertical gap {vgap:.2f} outside [14, 20]: {a} vs {b}"
            stacked_pairs += 1
    assert stacked_pairs >= 2, f"Expected >= 2 tightly stacked masonry column pairs, got {stacked_pairs}"

    # 4. Strictly inside sheet border & 0 overlap with titleblock
    assert all_functional_frames_inside_sheet_frame(re_sdoc) is True
    for fb in all_bboxes:
        for tb in re_sdoc.title_block_boxes:
            assert not _boxes_overlap(fb, tb, pad=0.0), f"Frame {fb} overlaps titleblock {tb}"

    # 5. All components & pins strictly inside their assigned black frame
    for fb, cids in placed_groups:
        assert assert_all_group_primitives_inside_frame(re_sdoc, fb, cids, tol_mil=2.0) is True


def test_masonry_packing_negative_y_seven_mixed_blocks(tmp_path: Path) -> None:
    """Negative-Y (y_down) sheet with 7 mixed functional blocks packs into tight aligned columns on A3 (no A2 bloat)."""
    sch_p = tmp_path / "neg_y_masonry.esch2"
    _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(110.0, 400.0), core_ys=(-680.0, -340.0), tb_x0=720.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)

    core_res = frame_original_core_circuit(sp)
    assert core_res is not None
    core_bbox = tuple(float(v) for v in core_res["bbox"])
    used_rects: list[tuple[float, float, float, float]] = []
    added_bboxes: list[tuple[float, float, float, float]] = []
    placed_groups: list[tuple[tuple[float, float, float, float], list[str]]] = []

    for gkind, rlbl, items in _mixed_functional_blocks():
        res = synthesize_functional_sch_block(sp, gkind, items, rail_label=rlbl, extra_frame_rects=used_rects)
        fb = tuple(float(v) for v in res["frame"]["bbox"])
        added_bboxes.append(fb)
        placed_groups.append((fb, list(res["component_ids"])))
        if gkind in ("reverse_polarity", "power_led", "debug_0r", "branch_decoupling", "repair_patch"):
            assert abs((fb[2] - fb[0]) - 300.0) <= 0.1, f"{gkind} should use standardized 300.0 width, got {fb[2] - fb[0]}"

    out_p = tmp_path / "neg_y_masonry_out.esch2"
    sp.write_to_file(out_p)
    optimize_schematic_labels_file(out_p, deduplicate_net_attrs=True)
    re_sdoc = parse_esch2(out_p)

    _assert_masonry_invariants(re_sdoc, core_bbox, added_bboxes, placed_groups)
    # Sheet should stay compact (<= A3 width 1654, NOT jumping to A2 2339!)
    sb = re_sdoc.sheet_bounds
    assert sb is not None and (sb[2] - sb[0]) <= 1660.0, f"Unexpectedly jumped past A3: sheet_bounds={sb}"
    assert compute_sch_overlap_count(re_sdoc) == 0


def test_masonry_packing_positive_y_up_six_mixed_blocks(tmp_path: Path) -> None:
    """Positive-Y (yAxisDirection='up') sheet with 6 mixed blocks packs tightly with zero overlaps & aligned columns."""
    sch_p = tmp_path / "pos_y_masonry.esch2"
    _make_synthetic_a4_esch2(sch_p, y_up=True, core_xs=(110.0, 410.0), core_ys=(400.0, 720.0), tb_x0=720.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)

    core_res = frame_original_core_circuit(sp)
    assert core_res is not None
    core_bbox = tuple(float(v) for v in core_res["bbox"])
    used_rects: list[tuple[float, float, float, float]] = []
    added_bboxes: list[tuple[float, float, float, float]] = []
    placed_groups: list[tuple[tuple[float, float, float, float], list[str]]] = []

    for gkind, rlbl, items in _mixed_functional_blocks()[:6]:
        res = synthesize_functional_sch_block(sp, gkind, items, rail_label=rlbl, extra_frame_rects=used_rects)
        fb = tuple(float(v) for v in res["frame"]["bbox"])
        added_bboxes.append(fb)
        placed_groups.append((fb, list(res["component_ids"])))

    out_p = tmp_path / "pos_y_masonry_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    _assert_masonry_invariants(re_sdoc, core_bbox, added_bboxes, placed_groups)
    sb = re_sdoc.sheet_bounds
    assert sb is not None and (sb[2] - sb[0]) <= 1660.0, f"Unexpectedly jumped past A3 in Y-up: sheet_bounds={sb}"


def test_below_core_packing_fits_a4_without_unnecessary_enlargement(tmp_path: Path) -> None:
    """When horizontal side column fills up, frames pack directly below core on A4 without bloating to A3."""
    sch_p = tmp_path / "fit_a4.esch2"
    # Core occupies upper-left x~[80..740], y~[-740..-440] leaving right side for 1 col (300w) & bottom-left for 2 blocks!
    _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(140.0, 680.0), core_ys=(-700.0, -480.0), tb_x0=780.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)

    core_res = frame_original_core_circuit(sp)
    assert core_res is not None
    core_bbox = tuple(float(v) for v in core_res["bbox"])
    used_rects: list[tuple[float, float, float, float]] = []
    added_bboxes: list[tuple[float, float, float, float]] = []
    placed_groups: list[tuple[tuple[float, float, float, float], list[str]]] = []

    blocks = _mixed_functional_blocks()
    # reverse_polarity (300x260), power_led (300x145), debug_0r (300x175), repair_patch (300x205)
    for idx in (0, 1, 3, 5):
        gkind, rlbl, items = blocks[idx]
        res = synthesize_functional_sch_block(sp, gkind, items, rail_label=rlbl, extra_frame_rects=used_rects)
        fb = tuple(float(v) for v in res["frame"]["bbox"])
        added_bboxes.append(fb)
        placed_groups.append((fb, list(res["component_ids"])))

    out_p = tmp_path / "fit_a4_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    # Must stay strictly on A4 (1170 wide -> sheet_bounds width <= 1140)
    sb = re_sdoc.sheet_bounds
    assert sb is not None and (sb[2] - sb[0]) <= 1140.0, f"Should have stayed on A4, got sheet_bounds={sb}"
    assert all_functional_frames_inside_sheet_frame(re_sdoc) is True
    # At least one block must sit tightly BELOW core_bbox aligned with core_x0
    below_core = [b for b in added_bboxes if b[1] >= core_bbox[3] + 14.0 and b[1] <= core_bbox[3] + 20.0 and abs(b[0] - core_bbox[0]) <= 5.0]
    assert len(below_core) >= 1, f"Expected a frame packed directly below core {core_bbox}, got {added_bboxes}"
    for fb, cids in placed_groups:
        assert assert_all_group_primitives_inside_frame(re_sdoc, fb, cids, tol_mil=2.0) is True
    for i, a in enumerate([core_bbox] + added_bboxes):
        for b in ([core_bbox] + added_bboxes)[i + 1 :]:
            assert not _boxes_overlap(a, b, pad=0.0)


def test_enlargement_anchors_tightly_at_15_unit_gap_no_desert_jump(tmp_path: Path) -> None:
    """When A4 overflows, enlarged column anchors at exact 15.0 gap from neighbor (NOT jumping to sx1 + 35)."""
    sch_p = tmp_path / "enlarge_tight.esch2"
    # Wide core x~[80..900] leaves < 300 on right edge of A4 (sx1=1150) AND tall core leaves < 150 below
    _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(140.0, 860.0), core_ys=(-720.0, -240.0), tb_x0=750.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    core_res = frame_original_core_circuit(sp)
    assert core_res is not None
    core_bbox = tuple(float(v) for v in core_res["bbox"])
    used_rects: list[tuple[float, float, float, float]] = []

    blocks = _mixed_functional_blocks()
    res1 = synthesize_functional_sch_block(sp, blocks[0][0], blocks[0][2], rail_label=blocks[0][1], extra_frame_rects=used_rects)
    res2 = synthesize_functional_sch_block(sp, blocks[1][0], blocks[1][2], rail_label=blocks[1][1], extra_frame_rects=used_rects)
    res3 = synthesize_functional_sch_block(sp, blocks[2][0], blocks[2][2], rail_label=blocks[2][1], extra_frame_rects=used_rects)
    b1 = tuple(float(v) for v in res1["frame"]["bbox"])
    b2 = tuple(float(v) for v in res2["frame"]["bbox"])
    b3 = tuple(float(v) for v in res3["frame"]["bbox"])

    out_p = tmp_path / "enlarge_tight_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    # First enlarged column sits at exact 15..20 gap right of core (NOT jumping to old sx1+35 = 1185!)
    h_gap = b1[0] - core_bbox[2]
    assert 14.0 <= h_gap <= 20.0, f"Enlarged col1 jumped away from core: gap={h_gap:.1f} (core_x1={core_bbox[2]}, b1_x0={b1[0]})"
    # Second block stacks tightly under b1 with identical x0 and 15.0 vertical gap
    assert abs(b2[0] - b1[0]) <= 5.0 and 14.0 <= (b2[1] - b1[3]) <= 20.0
    # Third block (420w ferrite_decoupling) stays tightly adjacent (<= 20.0 gap) to b1/b2
    assert min(_edge_gap(b3, core_bbox), _edge_gap(b3, b1), _edge_gap(b3, b2)) <= 20.0
    assert all_functional_frames_inside_sheet_frame(re_sdoc) is True
    for fb in (core_bbox, b1, b2, b3):
        for tb in re_sdoc.title_block_boxes:
            assert not _boxes_overlap(fb, tb, pad=0.0)


def test_pick_free_sch_frame_rect_standalone_empty_sheet_column_stacking(tmp_path: Path) -> None:
    """Calling pick_free_sch_frame_rect standalone on an empty sheet forms crisp aligned masonry columns."""
    sch_p = tmp_path / "empty_pack.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg_empty"}),
        _rec("META", "META", 2, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 3, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)

    rects: list[tuple[float, float, float, float]] = []
    for w, h in ((300.0, 220.0), (300.0, 220.0), (300.0, 220.0), (300.0, 220.0), (300.0, 150.0)):
        rx, ry = pick_free_sch_frame_rect(sp.doc, w, h, extra_rects=rects, sch_patcher=sp)
        rects.append((rx, ry, rx + w, ry + h))

    # First 3 frames fill Col 1 (3*220 + 2*15 = 690 <= 725); 4th starts Col 2 at exact x0 + 315.0; 5th stacks under 4th!
    assert rects[0][0] == rects[1][0] == rects[2][0]
    assert 14.0 <= (rects[1][1] - rects[0][3]) <= 20.0
    assert 14.0 <= (rects[2][1] - rects[1][3]) <= 20.0
    assert 14.0 <= (rects[3][0] - rects[0][2]) <= 20.0
    assert rects[4][0] == rects[3][0] and 14.0 <= (rects[4][1] - rects[3][3]) <= 20.0
    assert _collect_existing_frame_boxes(sp.doc) == []


def test_compact_single_cap_decoupling_and_bypass_frame_height(tmp_path: Path) -> None:
    """Single-cap decoupling/bypass frames use compact height <= 195 and width 220 (no bloated 300x245 whitespace)."""
    sch_p = tmp_path / "compact_caps.esch2"
    _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(110.0, 380.0), core_ys=(-680.0, -360.0), tb_x0=720.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    frame_original_core_circuit(sp)

    used_rects: list[tuple[float, float, float, float]] = []
    single_cap_cases = [
        ("branch_decoupling", "5V", [{"designator": "C301", "cspec": {"role": "capacitor", "value": "100nF", "package": "0603", "mpn": "100nF"}, "pin_nets": {"1": "5V_MOD", "2": "GND"}}]),
        ("hf_bypass", "", [{"designator": "C302", "cspec": {"role": "capacitor", "value": "10nF", "package": "0603", "mpn": "10nF"}, "pin_nets": {"1": "3V3_RF", "2": "GND"}}]),
        ("ferrite_decoupling", "3.3V", [{"designator": "C303", "cspec": {"role": "capacitor", "value": "1uF", "package": "0603", "mpn": "1uF"}, "pin_nets": {"1": "3V3_CORE", "2": "GND"}}]),
    ]
    cap_bboxes: list[tuple[float, float, float, float]] = []
    for gk, rl, items in single_cap_cases:
        res = synthesize_functional_sch_block(sp, gk, items, rail_label=rl, extra_frame_rects=used_rects)
        fb = tuple(float(v) for v in res["frame"]["bbox"])
        cap_bboxes.append(fb)
        fw, fh = fb[2] - fb[0], fb[3] - fb[1]
        assert fh <= 195.0, f"{gk} single-cap frame height bloated to {fh}"
        assert fw <= 220.5, f"{gk} single-cap frame width bloated to {fw}"

    # FB + 2 caps ferrite_decoupling also uses compact height <= 195
    fb_res = synthesize_functional_sch_block(
        sp,
        "ferrite_decoupling",
        _mixed_functional_blocks()[2][2],
        rail_label="12V",
        extra_frame_rects=used_rects,
    )
    fb_box = tuple(float(v) for v in fb_res["frame"]["bbox"])
    assert (fb_box[3] - fb_box[1]) <= 195.0

    out_p = tmp_path / "compact_caps_out.esch2"
    sp.write_to_file(out_p)
    optimize_schematic_labels_file(out_p, deduplicate_net_attrs=True)
    re_sdoc = parse_esch2(out_p)
    assert compute_sch_overlap_count(re_sdoc) == 0
    assert re_sdoc.get_component_pin_nets("C301") == {"1": "5V_MOD", "2": "GND"}
    assert re_sdoc.get_component_pin_nets("C302") == {"1": "3V3_RF", "2": "GND"}
    assert re_sdoc.get_component_pin_nets("C303") == {"1": "3V3_CORE", "2": "GND"}
    # Internal >= 35 margin invariant on components and visible labels
    for fx0, fy0, fx1, fy1 in cap_bboxes + [fb_box]:
        for comp in re_sdoc.components.values():
            if comp.is_drawing_frame or not (fx0 <= comp.x <= fx1 and fy0 <= comp.y <= fy1):
                continue
            assert comp.x - fx0 >= 35.0 and fx1 - comp.x >= 35.0
            assert comp.y - fy0 >= 35.0 and fy1 - comp.y >= 35.0
            for _k, (_aid, _val, araw) in comp.child_attrs.items():
                if araw.get("valueVisible") and araw.get("x") is not None and araw.get("y") is not None:
                    assert fy0 + 35.0 <= float(araw["y"]) <= fy1 - 35.0


def test_silhouette_fill_ratio_six_frames_no_staircase_voids(tmp_path: Path) -> None:
    """6-frame schematic achieves tight rectangular silhouette (fill ratio >= 0.65) with zero staircase voids."""
    for case_name, core_xs in (("left_aligned_core", (110.0, 410.0)), ("shifted_right_core", (300.0, 620.0))):
        sch_p = tmp_path / f"silhouette_{case_name}.esch2"
        _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=core_xs, core_ys=(-680.0, -340.0), tb_x0=740.0)
        sdoc = parse_esch2(sch_p)
        sp = SafeEschPatcher(sdoc)
        core_res = frame_original_core_circuit(sp)
        assert core_res is not None
        core_bbox = tuple(float(v) for v in core_res["bbox"])

        used_rects: list[tuple[float, float, float, float]] = []
        all_boxes = [core_bbox]
        blocks = _mixed_functional_blocks()[:6]
        for gkind, rlbl, items in blocks:
            res = synthesize_functional_sch_block(sp, gkind, items, rail_label=rlbl, extra_frame_rects=used_rects)
            all_boxes.append(tuple(float(v) for v in res["frame"]["bbox"]))

        ux0 = min(b[0] for b in all_boxes)
        uy0 = min(b[1] for b in all_boxes)
        ux1 = max(b[2] for b in all_boxes)
        uy1 = max(b[3] for b in all_boxes)
        union_area = (ux1 - ux0) * (uy1 - uy0)
        sum_areas = sum((b[2] - b[0]) * (b[3] - b[1]) for b in all_boxes)
        fill_ratio = sum_areas / max(union_area, 1.0)
        assert fill_ratio >= 0.65, f"{case_name} silhouette fill_ratio={fill_ratio:.3f} (< 0.65), boxes={all_boxes}"
        # Zero pairwise overlap and zero titleblock overlap
        for i, a in enumerate(all_boxes):
            for b in all_boxes[i + 1 :]:
                assert not _boxes_overlap(a, b, pad=0.0)
            for tb in sp.doc.title_block_boxes:
                assert not _boxes_overlap(a, tb, pad=0.0)


def test_duplicate_debug_0r_calls_produce_unique_disambiguated_titles(tmp_path: Path) -> None:
    """Multiple debug_0r blocks on the same rail produce strictly unique Chinese frame titles."""
    sch_p = tmp_path / "dup_titles.esch2"
    _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(110.0, 380.0), core_ys=(-680.0, -380.0), tb_x0=740.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    frame_original_core_circuit(sp)

    used_rects: list[tuple[float, float, float, float]] = []
    calls = [
        [{"designator": "R401", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "5V_FILT", "2": "5V_MAIN"}}],
        [
            {"designator": "R402", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "5V_FILT", "2": "5V_DIG"}},
            {"designator": "R403", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "5V_FILT", "2": "5V_ANA"}},
        ],
        [{"designator": "R404", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "5V_FILT", "2": "5V_AUX"}}],
    ]
    titles = [
        synthesize_functional_sch_block(sp, "debug_0r", items, rail_label="5V", extra_frame_rects=used_rects)["title"]
        for items in calls
    ]
    assert len(titles) == 3 and len(set(titles)) == 3, f"Duplicate titles not disambiguated: {titles}"
    assert titles[0] == "5V 分段调试 0Ω 电阻"

    out_p = tmp_path / "dup_titles_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)
    page_texts = [
        str(rec.data.get("value") or "")
        for pinfo in re_sdoc.pages.values()
        for rec in pinfo.compacted_records.values()
        if rec.rec_type == "TEXT" and isinstance(rec.data, dict)
    ]
    for t in titles:
        assert page_texts.count(t) == 1, f"Expected title {t!r} exactly once in page_texts={page_texts}"


def test_y_up_ferrite_decoupling_and_reverse_polarity_zero_gnd_foldback(tmp_path: Path) -> None:
    """In yAxisDirection='up', GND NetFlags point strictly downward away from vertical wires & clear titleblock."""
    sch_p = tmp_path / "yup_orientation.esch2"
    _make_synthetic_a4_esch2(sch_p, y_up=True, core_xs=(110.0, 380.0), core_ys=(420.0, 720.0), tb_x0=720.0)
    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    frame_original_core_circuit(sp)

    blocks = _mixed_functional_blocks()
    used_rects: list[tuple[float, float, float, float]] = []
    rp_res = synthesize_functional_sch_block(sp, "reverse_polarity", blocks[0][2], rail_label="12V", extra_frame_rects=used_rects)
    fd_res = synthesize_functional_sch_block(sp, "ferrite_decoupling", blocks[2][2], rail_label="12V", extra_frame_rects=used_rects)
    bd_res = synthesize_functional_sch_block(
        sp,
        "branch_decoupling",
        [{"designator": "C501", "cspec": {"role": "capacitor", "value": "100nF", "package": "0603", "mpn": "100nF"}, "pin_nets": {"1": "12V_MOD", "2": "GND"}}],
        rail_label="12V",
        extra_frame_rects=used_rects,
    )
    rp_noshunt_res = synthesize_functional_sch_block(
        sp,
        "reverse_polarity",
        [{"designator": "Q502", "cspec": {"role": "pmos", "value": "AO3401A", "package": "SOT-23", "mpn": "AO3401A", "pin_names": {"1": "G", "2": "S", "3": "D"}}, "pin_nets": {"1": "GND", "2": "5V_PROT", "3": "5V_IN"}}],
        rail_label="5V",
        extra_frame_rects=used_rects,
    )

    out_p = tmp_path / "yup_orientation_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)

    # 1. Exact pin nets preserved (zero Gate-to-Drain short and zero Cap polarity flip!)
    assert re_sdoc.get_component_pin_nets("Q201") == {"1": "12V_GATE", "2": "12V_PROT", "3": "VIN_12V"}
    assert re_sdoc.get_component_pin_nets("Q502") == {"1": "GND", "2": "5V_PROT", "3": "5V_IN"}
    assert re_sdoc.get_component_pin_nets("C201") == {"1": "12V_FILT", "2": "GND"}
    assert re_sdoc.get_component_pin_nets("C202") == {"1": "12V_FILT", "2": "GND"}
    assert re_sdoc.get_component_pin_nets("C501") == {"1": "12V_MOD", "2": "GND"}

    # 2. Vertical hierarchy in Y-up: PMOS above shunt above GND; FB/bus above cap above GND
    q201 = re_sdoc.get_component("Q201")
    r201 = re_sdoc.get_component("R201")
    fb201 = re_sdoc.get_component("FB201")
    c201 = re_sdoc.get_component("C201")
    assert q201 is not None and r201 is not None and q201.y > r201.y
    assert fb201 is not None and c201 is not None and fb201.y > c201.y

    # 3. Every GND NetFlag in all 4 blocks has its vertical incoming wire ABOVE (y > nf.y) and green bars strictly BELOW (y < nf.y)!
    gnd_polys = [
        r.data["points"]
        for pinfo in re_sdoc.pages.values()
        for r in pinfo.compacted_records.values()
        if r.rec_type == "POLY" and isinstance(r.data, dict) and r.data.get("strokeColor") == "#15803d"
    ]
    gnd_nfs = [c for c in re_sdoc.components.values() if c.is_net_flag and (c.global_net_name or "").upper() == "GND"]
    assert len(gnd_nfs) >= 5
    for nf in gnd_nfs:
        touching_vsegs = [
            seg
            for wg in re_sdoc.wires.values()
            for seg in wg.segments
            if abs(seg.start_x - seg.end_x) <= 0.5
            and abs(seg.start_x - nf.x) <= 0.5
            and (abs(seg.start_y - nf.y) <= 0.5 or abs(seg.end_y - nf.y) <= 0.5)
        ]
        assert touching_vsegs, f"GND NetFlag at ({nf.x}, {nf.y}) missing vertical wire"
        # Vertical wire arrives from ABOVE (other endpoint y > nf.y)
        for seg in touching_vsegs:
            other_y = seg.start_y if abs(seg.end_y - nf.y) <= 0.5 else seg.end_y
            assert other_y > nf.y, f"Y-up GND wire folds downward instead of arriving from above: nf={nf.y}, seg={seg}"
        # Associated green 3-bar POLYs near nf.x lie strictly BELOW nf.y (zero foldback!)
        near_bars = [pts for pts in gnd_polys if abs(0.5 * (pts[0]["x"] + pts[-1]["x"]) - nf.x) <= 1.0 and abs(pts[0]["y"] - nf.y) <= 22.0]
        assert len(near_bars) == 3, f"Expected 3 green GND bars for ({nf.x}, {nf.y}), got {near_bars}"
        for pts in near_bars:
            assert all(float(pt["y"]) < nf.y - 5.0 for pt in pts), f"GND bar folded onto vertical wire above {nf.y}: {pts}"

    # 4. Strictly inside sheet border and clear of titleblock
    assert all_functional_frames_inside_sheet_frame(re_sdoc) is True
    for res_b in (rp_res, fd_res, bd_res, rp_noshunt_res):
        fb = tuple(float(v) for v in res_b["frame"]["bbox"])
        for tb in re_sdoc.title_block_boxes:
            assert not _boxes_overlap(fb, tb, pad=0.0)


def test_tier6_fallback_checks_shifted_tb_and_clamps_y_both_y_modes(tmp_path: Path) -> None:
    """Tier-6 fallback clamps fb_y inside [sy0+edge_m, sy1-edge_m-height] and clears shifted_tb in both Y modes."""
    for mode_name, y_up in (("neg_y", False), ("pos_y_up", True)):
        sch_p = tmp_path / f"tier6_fb_{mode_name}.esch2"
        _make_synthetic_a4_esch2(sch_p, y_up=y_up, core_xs=(120.0, 420.0), tb_x0=700.0)
        sdoc = parse_esch2(sch_p)
        sp = SafeEschPatcher(sdoc)
        sx0, sy0, sx1, sy1 = sdoc.sheet_bounds
        edge_m = 15.0
        # Place blocking wires spanning right/top/bottom of blocker_rects so Tiers 1-5 and regular Tier-6 candidates fail -> forces Tier-6 fallback!
        sp.add_wire([(sx1 + 40.0, sy0 - 400.0), (sx1 + 40.0, sy1 + 400.0)], net_name="BLK_RIGHT")
        sp.add_wire([(sx0 + 10.0, sy0 - 60.0), (sx1 + 40.0, sy0 - 60.0)], net_name="BLK_TOP")
        sp.add_wire([(sx0 + 10.0, sy1 + 60.0), (sx1 + 40.0, sy1 + 60.0)], net_name="BLK_BOT")
        blocker_rects = [(sx0 + 15.0, sy0 + 15.0, sx1 - 15.0, sy1 - 15.0)]
        w_req, h_req = 300.0, 220.0
        fx, fy = pick_free_sch_frame_rect(sp.doc, w_req, h_req, margin=edge_m, extra_rects=blocker_rects, sch_patcher=sp)
        rect = (fx, fy, fx + w_req, fy + h_req)
        assert fx >= sx1 + 40.0, f"{mode_name}: expected Tier-6 fallback past blocking wire, got fx={fx}"
        assert fy >= sy0 + edge_m - 0.5, f"{mode_name}: fb_y={fy} fell below sy0+edge_m={sy0 + edge_m}"
        assert fy + h_req <= sy1 - edge_m + 0.5, f"{mode_name}: fb_y+h={fy + h_req} exceeded sy1-edge_m={sy1 - edge_m}"
        for tb in sp.doc.title_block_boxes:
            assert not _boxes_overlap(rect, tb, pad=0.0), f"{mode_name}: Tier-6 fallback {rect} overlaps shifted_tb {tb}"


def _make_resized_frame_esch2(
    sch_path: Path,
    *,
    width: float = 1654.0,
    height: float = 1169.0,
    size_name: str = "A3",
    blade: float = 10.0,
    y_up: bool = False,
    table_start_x: float = 460.0,
    table_w: float = 700.0,
) -> None:
    """Build a synthetic sheet whose COMPONENT was resized to A3/A2 while its SYMBOL TABLE keeps A4 startX."""
    sym_frm, dev_frm = "sym_rsz_frm", "dev_rsz_frm"
    tb_start_y = 190.0 if y_up else -190.0
    canvas_d = {"originX": 0, "originY": 0, "yAxisDirection": "up"} if y_up else {"viewBox": [0, -height, width, height], "scale": 1}
    sym_canvas = {"originX": 0, "originY": 0, "yAxisDirection": "up"} if y_up else {"originX": 0, "originY": 0}
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_frm}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "source": "", "docType": 20}),
        _rec("CANVAS", "CANVAS", 3, sym_canvas),
        _rec("PART", "p_frm", 4, {"BBOX": [0, 0, 1170, 825] if y_up else [0, -825, 1170, 0], "title": ""}),
        _rec("TABLE", "tb_a4", 5, {"startX": table_start_x, "startY": tb_start_y, "rowSizes": [90.0, 90.0], "colSizes": [0.5 * table_w, 0.5 * table_w]}),
        _rec("DOCHEAD", "DOCHEAD", 6, {"docType": "DEVICE", "uuid": dev_frm}),
        _rec("META", "META", 7, {"title": "Drawing-Symbol_A4", "source": "", "attributes": {"Symbol": sym_frm, "Width": "1170", "Height": "825", "Size": "A4", "Blade Width": "10"}}),
        _rec("DOCHEAD", "DOCHEAD", 8, {"docType": "SCH_PAGE", "uuid": "pg_rsz_01"}),
        _rec("META", "META", 9, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 10, canvas_d),
        _rec("COMPONENT", "c_frm", 11, {"partId": "p_frm", "x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": y_up}),
        _rec("ATTR", "af_d", 12, {"parentId": "c_frm", "key": "Device", "value": dev_frm, "valueVisible": False}),
        _rec("ATTR", "af_s", 13, {"parentId": "c_frm", "key": "Symbol", "value": sym_frm, "valueVisible": False}),
        _rec("ATTR", "af_w", 14, {"parentId": "c_frm", "key": "Width", "value": str(int(width)), "valueVisible": False}),
        _rec("ATTR", "af_h", 15, {"parentId": "c_frm", "key": "Height", "value": str(int(height)), "valueVisible": False}),
        _rec("ATTR", "af_sz", 16, {"parentId": "c_frm", "key": "Size", "value": size_name, "valueVisible": False}),
        _rec("ATTR", "af_bw", 17, {"parentId": "c_frm", "key": "Blade Width", "value": str(int(blade)), "valueVisible": False}),
    ]
    sch_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def test_resized_drawing_frame_right_aligns_titleblock_no_phantom_box(tmp_path: Path) -> None:
    """Resized A3/A2 Drawing-Symbol with A4 TABLE startX=460 parses titleblock flush to comp.x + cw - blade."""
    for sz_name, cw, ch, y_up in (("A3", 1654.0, 1169.0, False), ("A2", 2339.0, 1654.0, False), ("A3_yup", 1654.0, 1169.0, True)):
        sch_p = tmp_path / f"resized_{sz_name}.esch2"
        _make_resized_frame_esch2(sch_p, width=cw, height=ch, size_name=sz_name.split("_")[0], blade=10.0, y_up=y_up)
        sdoc = parse_esch2(sch_p)
        assert len(sdoc.title_block_boxes) == 1
        tx0, ty0, tx1, ty1 = sdoc.title_block_boxes[0]
        right_inner = cw - 10.0
        exp_sx = right_inner - 700.0
        assert abs(tx0 - (exp_sx - 5.0)) <= 0.1, f"{sz_name}: expected tx0={exp_sx - 5.0}, got {tx0}"
        assert abs(tx1 - (right_inner + 5.0)) <= 0.1, f"{sz_name}: expected tx1={right_inner + 5.0}, got {tx1}"
        # Middle-bottom pocket (previously blocked by phantom A4 box 455..1165) must be strictly clear!
        mid_bottom = (460.0, 20.0, 900.0, 180.0) if y_up else (460.0, -180.0, 900.0, -20.0)
        assert not _boxes_overlap(mid_bottom, sdoc.title_block_boxes[0], pad=0.0)
        # True bottom-right corner must be protected!
        true_corner = (exp_sx + 20.0, 20.0, right_inner - 20.0, 180.0) if y_up else (exp_sx + 20.0, -180.0, right_inner - 20.0, -20.0)
        assert _boxes_overlap(true_corner, sdoc.title_block_boxes[0], pad=0.0)


def test_a4_shifted_core_five_frames_no_left_jut_or_above_staircase(tmp_path: Path) -> None:
    """A4 board with core at x0=250 & 5 added frames never juts left of core_x0 and packs flush on A3 (fill >= 0.70)."""
    blocks = _mixed_functional_blocks()
    cap_a = ("branch_decoupling", "5V", [{"designator": "C601", "cspec": {"role": "capacitor", "value": "100nF", "package": "0603", "mpn": "100nF"}, "pin_nets": {"1": "5V_A", "2": "GND"}}])
    cap_b = ("hf_bypass", "", [{"designator": "C602", "cspec": {"role": "capacitor", "value": "10nF", "package": "0603", "mpn": "10nF"}, "pin_nets": {"1": "5V_B", "2": "GND"}}])
    one_0r = ("debug_0r", "5V", [{"designator": "R601", "cspec": {"role": "resistor", "value": "0Ω", "package": "0603", "mpn": "0R"}, "pin_nets": {"1": "5V_FILT", "2": "5V_A"}}])
    cases = (
        ("tight_top_core", (-620.0, -325.0), [blocks[0], blocks[1], blocks[2], cap_a, cap_b], True),
        # Frame #1 (LED 300x165) WOULD fit above core on A4 (-595-15-165=-775 >= -790); must prefer clean A3 right-of-core!
        ("room_above_core", (-540.0, -325.0), [blocks[1], one_0r, blocks[2], cap_a, cap_b], True),
        ("tight_bottom_core", (-640.0, -300.0), [blocks[0], blocks[1], blocks[2], cap_a, cap_b], False),
    )
    for case_name, core_ys, five_specs, expect_no_above in cases:
        sch_p = tmp_path / f"a4_x250_{case_name}.esch2"
        # Core x~[250..1000] on A4 with standard 700-wide bottom-right titleblock (460..1160)
        _make_synthetic_a4_esch2(sch_p, y_up=False, core_xs=(300.0, 950.0), core_ys=core_ys, tb_x0=460.0)
        sdoc = parse_esch2(sch_p)
        sp = SafeEschPatcher(sdoc)
        core_res = frame_original_core_circuit(sp)
        assert core_res is not None
        core_bbox = tuple(float(v) for v in core_res["bbox"])
        assert core_bbox[0] >= 240.0

        used_rects: list[tuple[float, float, float, float]] = []
        added_bboxes: list[tuple[float, float, float, float]] = []
        for gk, rl, items in five_specs:
            res = synthesize_functional_sch_block(sp, gk, items, rail_label=rl, extra_frame_rects=used_rects)
            added_bboxes.append(tuple(float(v) for v in res["frame"]["bbox"]))

        out_p = tmp_path / f"a4_x250_{case_name}_out.esch2"
        sp.write_to_file(out_p)
        re_sdoc = parse_esch2(out_p)

        # 1. Zero left-jutting staircase: EVERY added frame respects core_bbox[0]
        assert all(fb[0] >= core_bbox[0] - 1.0 for fb in added_bboxes), f"{case_name}: jutted left of core {core_bbox[0]}: {added_bboxes}"
        # 2. When bottom space accommodates frames, zero lonely above-core frames (packs flush right + below on A3!)
        if expect_no_above:
            assert all(fb[1] >= core_bbox[1] - 1.0 for fb in added_bboxes), f"{case_name}: stranded above core {core_bbox[1]}: {added_bboxes}"
        # 3. Cleanly lands on A3 (NOT A2) and stays strictly inside sheet + clear of titleblock
        sb = re_sdoc.sheet_bounds
        assert sb is not None and (sb[2] - sb[0]) <= 1660.0
        assert all_functional_frames_inside_sheet_frame(re_sdoc) is True
        all_boxes = [core_bbox] + added_bboxes
        for i, a in enumerate(all_boxes):
            for b in all_boxes[i + 1 :]:
                assert not _boxes_overlap(a, b, pad=0.0)
            for tb in re_sdoc.title_block_boxes:
                assert not _boxes_overlap(a, tb, pad=0.0)
        # 4. High rectangular silhouette packing ratio >= 0.70
        union_area = (max(b[2] for b in all_boxes) - min(b[0] for b in all_boxes)) * (max(b[3] for b in all_boxes) - min(b[1] for b in all_boxes))
        fill_ratio = sum((b[2] - b[0]) * (b[3] - b[1]) for b in all_boxes) / max(union_area, 1.0)
        assert fill_ratio >= 0.70, f"{case_name}: packing_fill={fill_ratio:.3f} (< 0.70), boxes={all_boxes}"


def test_a3_interior_pocket_and_per_frame_right_flush_no_chasm(tmp_path: Path) -> None:
    """A3 board fills interior bottom-row-2 pocket and per-frame tight right edge with zero >25-unit chasm."""
    # Part A: Resized A3 with A4 TABLE startX=460 -> middle-bottom pocket is OPEN; frame drops directly into pocket!
    sch_a = tmp_path / "a3_pocket.esch2"
    _make_resized_frame_esch2(sch_a, width=1654.0, height=1169.0, size_name="A3", table_start_x=460.0, table_w=700.0)
    sdoc_a = parse_esch2(sch_a)
    sp_a = SafeEschPatcher(sdoc_a)
    sp_a.add_module_frame(60.0, -1065.0, 1050.0, 560.0, "原有核心电路", stroke_color="#000000", prefix_slashes=False)
    core_a = (60.0, -1065.0, 1110.0, -505.0)
    existing_a = [
        core_a,
        (1125.0, -1065.0, 1425.0, -795.0),  # 300-wide upper right
        (1125.0, -780.0, 1425.0, -615.0),   # 300-wide mid right
        (1125.0, -600.0, 1605.0, -405.0),   # 480-wide lower right (creates col max_x=1605!)
        (60.0, -490.0, 360.0, -295.0),      # bottom row 1 col 1
        (375.0, -490.0, 675.0, -335.0),     # bottom row 1 col 2
        (690.0, -490.0, 990.0, -335.0),     # bottom row 1 col 3
        (60.0, -280.0, 360.0, -85.0),       # bottom row 2 col 1 -> pocket at x=375..925 open!
    ]
    rx_a, ry_a = pick_free_sch_frame_rect(sp_a.doc, 220.0, 195.0, extra_rects=existing_a, sch_patcher=sp_a)
    placed_a = (rx_a, ry_a, rx_a + 220.0, ry_a + 195.0)
    # Must land in the open interior bottom-row-2 pocket on A3 (NOT enlarging to A2 or stranding past x=1605!)
    assert rx_a < 925.0 and ry_a >= -340.0, f"Missed interior bottom pocket: placed={placed_a}"
    assert min(_edge_gap(placed_a, eb) for eb in existing_a) <= 20.0
    assert (sp_a.doc.sheet_bounds[2] - sp_a.doc.sheet_bounds[0]) <= 1660.0

    # Part B: Wide lower frame (x=1000..1480) + narrow upper frame (x=1000..1300) -> next 220w frame hugs x=1315 (gap=15)!
    sch_b = tmp_path / "a3_right_flush.esch2"
    _make_resized_frame_esch2(sch_b, width=1654.0, height=1169.0, size_name="A3", table_start_x=460.0, table_w=700.0)
    sdoc_b = parse_esch2(sch_b)
    sp_b = SafeEschPatcher(sdoc_b)
    sp_b.add_module_frame(60.0, -1065.0, 925.0, 560.0, "原有核心电路", stroke_color="#000000", prefix_slashes=False)
    existing_b = [
        (60.0, -1065.0, 985.0, -505.0),
        (1000.0, -1065.0, 1300.0, -795.0),  # 300-wide upper right (right edge 1300)
        (1000.0, -780.0, 1300.0, -615.0),   # 300-wide mid right
        (1000.0, -600.0, 1480.0, -405.0),   # 480-wide lower right (col max_x=1480)
        (60.0, -490.0, 985.0, -45.0),       # bottom occupied so frame must go beside upper-right column
    ]
    rx_b, ry_b = pick_free_sch_frame_rect(sp_b.doc, 220.0, 195.0, extra_rects=existing_b, sch_patcher=sp_b)
    placed_b = (rx_b, ry_b, rx_b + 220.0, ry_b + 195.0)
    assert abs(rx_b - 1315.0) <= 5.0 and abs(ry_b - (-1065.0)) <= 5.0, f"Expected tight right-flush (1315,-1065), got {placed_b}"
    assert min(_edge_gap(placed_b, eb) for eb in existing_b) <= 20.0


def test_split_sch_net_pins_emits_single_net_label_per_connected_island(tmp_path: Path) -> None:
    """Splitting a 5-segment connected wire island emits ONLY 1 non-empty wire NET ATTR while all 5 segments resolve."""
    sch_p = tmp_path / "split_island.esch2"
    sym_u, dev_u = "sym_1p_isl", "dev_1p_isl"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", 2, {"title": "GEN_1P", "source": "lcsc", "docType": 1}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "p_u", 4, {"BBOX": [-10, -10, 10, 10], "title": ""}),
        _rec("PIN", "pu1", 5, {"partId": "p_u", "x": 0.0, "y": 0.0, "length": 10.0, "rotation": 180, "display": True, "pinShape": "NONE"}),
        _rec("ATTR", "pu1n", 6, {"partId": "p_u", "parentId": "pu1", "key": "Pin Name", "value": "1", "valueVisible": False}),
        _rec("ATTR", "pu1k", 7, {"partId": "p_u", "parentId": "pu1", "key": "Pin Number", "value": "1", "valueVisible": False}),
        _rec("DOCHEAD", "DOCHEAD", 8, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", 9, {"title": "GEN_1P", "source": "lcsc", "attributes": {"Symbol": sym_u}}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "SCH_PAGE", "uuid": "pg_isl_01"}),
        _rec("META", "META", 11, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 12, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
    ]
    # 4 branch components U1..U4 on a 5-segment connected tree + upstream U0 on the same old wire VDD_MAIN
    tk = 13
    pin_locs = [("U0", 100.0, -300.0), ("U1", 200.0, -300.0), ("U2", 300.0, -300.0), ("U3", 300.0, -200.0), ("U4", 420.0, -200.0)]
    for idx, (des, cx, cy) in enumerate(pin_locs):
        cid = f"c_u{idx}"
        lines.extend([
            _rec("COMPONENT", cid, tk, {"partId": "p_u", "x": cx, "y": cy, "rotation": 0}),
            _rec("ATTR", f"a{idx}d", tk + 1, {"parentId": cid, "key": "Device", "value": dev_u, "valueVisible": False}),
            _rec("ATTR", f"a{idx}s", tk + 2, {"parentId": cid, "key": "Symbol", "value": sym_u, "valueVisible": False}),
            _rec("ATTR", f"a{idx}n", tk + 3, {"parentId": cid, "key": "Designator", "value": des, "valueVisible": True, "x": cx - 10.0, "y": cy - 18.0, "fontSize": 10.0}),
        ])
        tk += 4
    # Multi-segment wire connecting U0 -> U1 -> (250,-300) -> U2 -> (300,-250) -> U3 -> U4 (5 kept edges for U1..U4!)
    lines.append(_rec("WIRE", "w_bus", tk, {"zIndex": 15}))
    tk += 1
    segs = [
        (100.0, -300.0, 200.0, -300.0),  # U0 -> U1 (cut)
        (200.0, -300.0, 250.0, -300.0),  # seg 1 (kept)
        (250.0, -300.0, 300.0, -300.0),  # seg 2 (kept)
        (300.0, -300.0, 300.0, -250.0),  # seg 3 (kept)
        (300.0, -250.0, 300.0, -200.0),  # seg 4 (kept)
        (300.0, -200.0, 420.0, -200.0),  # seg 5 (kept, longest horizontal!)
    ]
    for si, (x0, y0, x1, y1) in enumerate(segs):
        lines.append(_rec("LINE", f"l_b{si}", tk, {"lineGroup": "w_bus", "startX": x0, "startY": y0, "endX": x1, "endY": y1}))
        tk += 1
    lines.append(_rec("ATTR", "aw_bus", tk, {"parentId": "w_bus", "key": "NET", "value": "VDD_MAIN", "valueVisible": True, "x": 220.0, "y": -315.0, "fontSize": 10.0}))
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("VDD_MAIN", {"VDD_SUB": {("U1", "1"), ("U2", "1"), ("U3", "1"), ("U4", "1")}}, upstream_net="VDD_MAIN")

    # Immediately in-memory: all 5 kept wires resolve to VDD_SUB, but ONLY 1 carries explicit net_name="VDD_SUB"
    sub_wires = [w for w in sp.doc.wires.values() if w.resolved_net == "VDD_SUB"]
    labeled_sub = [w for w in sub_wires if w.net_name == "VDD_SUB"]
    assert len(sub_wires) == 5, f"Expected 5 kept segments on VDD_SUB island, got {len(sub_wires)}"
    assert len(labeled_sub) == 1, f"Expected exactly 1 visible NET label on 5-segment island, got {len(labeled_sub)}"

    out_p = tmp_path / "split_island_out.esch2"
    sp.write_to_file(out_p)
    re_sdoc = parse_esch2(out_p)
    re_sub_wires = [w for w in re_sdoc.wires.values() if w.resolved_net == "VDD_SUB"]
    re_labeled_sub = [w for w in re_sub_wires if w.net_name == "VDD_SUB"]
    assert len(re_sub_wires) == 5
    assert len(re_labeled_sub) == 1, f"Expected 1 persisted NET ATTR on 5-segment island, got {len(re_labeled_sub)}"
    for des in ("U1", "U2", "U3", "U4"):
        assert re_sdoc.get_component_pin_nets(des) == {"1": "VDD_SUB"}, f"{des} lost VDD_SUB after single-label split"
    assert re_sdoc.get_component_pin_nets("U0") == {"1": "VDD_MAIN"}
