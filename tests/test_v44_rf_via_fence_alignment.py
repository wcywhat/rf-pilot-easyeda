"""Heterogeneous synthetic unit tests for universal RF GND via fence alignment & orthogonal nudge/prune.

Covers:
1. Two collinear horizontal RF segments separated by a series 0603 coupling cap -> sequential
   `apply_rf_optimization` produces ruler-straight, symmetric twin flanking via rows (`max_lateral_deviation <= 0.5 mil`),
   uniform global pitch, zero clearance violations, and idempotency under re-nudging.
2. Existing straight flanking GND via rows (`y = y_rf +/- 50 mil`) with a wide gap -> preserved straight
   without shotgun scatter, and wide gap filled strictly ON the same `y_rf +/- 50 mil` axis without double rows.
3. `nudge_rule_violating_gnd_vias`: strictly perpendicular outward shift preserving longitudinal coordinate,
   clean deletion of trapped RF/TH-pad violating vias (never 30°/60° diagonal spiral scatter), and accurate
   `resolve_effective_rf_via_clearance_mil` scaling across custom SAFE rules.
4. Blocked fence slots cleanly skipped (no sideways jitter) & shunt GND via cardinal-axis preference.
5. Vertical collinear RF segments -> ruler-straight symmetric left/right via columns.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from rf_pilot.engine.fixer import apply_rf_optimization, run_offline_geometric_drc
from rf_pilot.engine.rf_board_polish import (
    nudge_rule_violating_gnd_vias,
    resolve_effective_rf_via_clearance_mil,
)
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _make_rf_board(
    pcb_path: Path,
    *,
    board_w: float = 1200.0,
    board_h: float = 900.0,
    four_layer: bool = True,
    custom_rf_clr_mil: float | None = 8.0,
    extra_records: list[str] | None = None,
) -> Path:
    """Create a minimal clean synthetic EasyEDA Pro .epcb2 PCB with ground plane and optional custom RF SAFE rule."""
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "synth-rf-fence-001", "client": "lceda-pro"}),
        _rec("META", "META", 2, {"title": "PCB1", "parent": "", "source": "", "board": "", "zIndex": None}),
        _rec("LAYER", '["LAYER",1]', 3, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True}),
        _rec("LAYER", '["LAYER",11]', 5, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Board Outline", "use": True}),
        _rec("LAYER", '["LAYER",12]', 6, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
    ]
    tk = 10
    if four_layer:
        lines.append(_rec("LAYER", '["LAYER",15]', tk, {"layerId": 15, "layerType": "SIGNAL", "layerName": "Inner1_GND", "use": True}))
        tk += 1
        lines.append(_rec("LAYER", '["LAYER",17]', tk, {"layerId": 17, "layerType": "SIGNAL", "layerName": "Inner2_PWR", "use": True}))
        tk += 1
    lines.append(
        _rec(
            "POLY",
            "board_outline",
            tk,
            {"layerId": 11, "netName": "", "width": 4.0, "path": ["R", 0.0, board_h, board_w, board_h, 0, 0], "polyType": "BOARD_OUTLINE"},
        )
    )
    tk += 1
    gnd_lid = 15 if four_layer else 2
    gnd_ring = [20.0, 20.0, "L", board_w - 20.0, 20.0, board_w - 20.0, board_h - 20.0, 20.0, board_h - 20.0, 20.0, 20.0]
    lines.append(_rec("POUR", "pour_ref_gnd", tk, {"layerId": gnd_lid, "netName": "GND", "name": "REF_GND", "order": 0, "path": [gnd_ring]}))
    tk += 1
    lines.append(_rec("POURED", '["POURED","pour_ref_gnd"]', tk, {"targetId": "pour_ref_gnd", "pourFill": [{"fill": True, "path": [gnd_ring]}]}))
    tk += 1
    lines.append(
        _rec(
            "RULE",
            '["RULE","OTHER","otherClearance"]',
            tk,
            {"ruleState": "DEFAULT", "ruleContext": {"holeClearance": 11.811}},
        )
    )
    tk += 1
    if custom_rf_clr_mil is not None:
        c = float(custom_rf_clr_mil)
        lines.append(
            _rec(
                "RULE",
                '["RULE","SAFE","DEFAULT_SAFE"]',
                tk,
                {"ruleType": "SAFE", "ruleState": "DEFAULT", "ruleContext": {"safeSpacing": [{"layerId": 1, "isOpen": True, "content": [[6.0]] * 8}]}},
            )
        )
        tk += 1
        lines.append(
            _rec(
                "RULE",
                '["RULE","SAFE","RF_CUSTOM_CLR"]',
                tk,
                {"ruleType": "SAFE", "ruleState": "ENABLE", "ruleContext": {"safeSpacing": [{"layerId": 1, "isOpen": True, "content": [[c]] * 8}]}},
            )
        )
        tk += 1
    if extra_records:
        lines.extend(extra_records)
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return pcb_path


def test_collinear_rf_segments_separated_by_cap_produce_ruler_straight_symmetric_fence(tmp_path: Path) -> None:
    """Two collinear RF nets separated by a 0603 cap form ONE continuous ruler-straight symmetric twin via fence."""
    y_rf = 450.0
    pcb = _make_rf_board(
        tmp_path / "collinear_in" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("COMPONENT", "comp_c1", 100, {"layerId": 1, "x": 490.0, "y": y_rf, "angle": 0.0, "attrs": {"Designator": "C1"}}),
            _rec("PAD", "comp_c1_p1", 101, {"layerId": 1, "num": "1", "netName": "RF_IN", "centerX": 460.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 24.0, "height": 28.0}}),
            _rec("PAD", "comp_c1_p2", 102, {"layerId": 1, "num": "2", "netName": "RF_OUT", "centerX": 520.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 24.0, "height": 28.0}}),
            _rec("PAD", "pad_src", 103, {"layerId": 1, "num": "1", "netName": "RF_IN", "centerX": 120.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 24.0, "height": 24.0}}),
            _rec("PAD", "pad_dst", 104, {"layerId": 1, "num": "1", "netName": "RF_OUT", "centerX": 900.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 24.0, "height": 24.0}}),
            _rec("LINE", "rf_seg_in", 105, {"layerId": 1, "netName": "RF_IN", "startX": 120.0, "startY": y_rf, "endX": 460.0, "endY": y_rf, "width": 10.0}),
            # Intentionally reversed direction (right-to-left) to verify canonical orientation handling
            _rec("LINE", "rf_seg_out", 106, {"layerId": 1, "netName": "RF_OUT", "startX": 900.0, "startY": y_rf, "endX": 520.0, "endY": y_rf, "width": 10.0}),
        ],
    )

    res1 = apply_rf_optimization(
        parse_epcb2(pcb),
        output_project_dir=tmp_path / "pass1",
        net_name="RF_IN",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert res1.offline_drc.passed is True

    res2 = apply_rf_optimization(
        parse_epcb2(res1.output_epcb2),
        output_project_dir=tmp_path / "pass2",
        net_name="RF_OUT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert res2.offline_drc.passed is True

    final_doc = parse_epcb2(res2.output_epcb2)
    assert run_offline_geometric_drc(final_doc, rf_net="RF_IN").passed is True
    assert run_offline_geometric_drc(final_doc, rf_net="RF_OUT").passed is True

    gnd_vias = final_doc.net_vias("GND")
    top_row = sorted([v for v in gnd_vias if v.center_y > y_rf], key=lambda v: v.center_x)
    bot_row = sorted([v for v in gnd_vias if v.center_y < y_rf], key=lambda v: v.center_x)

    assert len(top_row) >= 6 and len(bot_row) >= 6
    # Spans both RF_IN (x < 460) and RF_OUT (x > 520)
    assert any(v.center_x < 450.0 for v in top_row) and any(v.center_x > 530.0 for v in top_row)
    assert any(v.center_x < 450.0 for v in bot_row) and any(v.center_x > 530.0 for v in bot_row)

    # Ruler-straight lateral alignment on BOTH rows (<= 0.5 mil deviation)
    top_ys = [v.center_y for v in top_row]
    bot_ys = [v.center_y for v in bot_row]
    assert max(top_ys) - min(top_ys) <= 0.5
    assert max(bot_ys) - min(bot_ys) <= 0.5

    # Symmetrical lateral offset & symmetrical X stations across both rows
    top_off = sum(top_ys) / len(top_ys) - y_rf
    bot_off = y_rf - sum(bot_ys) / len(bot_ys)
    assert abs(top_off - bot_off) <= 0.5
    assert len(top_row) == len(bot_row)
    for vt, vb in zip(top_row, bot_row):
        assert abs(vt.center_x - vb.center_x) <= 0.5

    # Uniform global pitch (every step is 1x or 2x pitch across the series cap)
    steps = [round(b.center_x - a.center_x, 2) for a, b in zip(top_row, top_row[1:])]
    base_pitch = min(steps)
    assert 50.0 <= base_pitch <= 66.0
    for st in steps:
        ratio = st / base_pitch
        assert abs(ratio - round(ratio)) <= 0.05

    # Idempotent under subsequent nudge pass (zero vias moved or deleted)
    nudge_check = nudge_rule_violating_gnd_vias(final_doc, SafeEpcb2Patcher(final_doc), rf_net_name="RF_OUT")
    assert nudge_check["nudged_count"] == 0 and nudge_check["deleted_count"] == 0


def test_existing_straight_flanking_fence_preserved_and_wide_gap_filled_on_axis(tmp_path: Path) -> None:
    """Existing straight GND fence at y_rf +/- 50 mil stays untouched; wide gap is filled strictly on the same axis."""
    y_rf = 500.0
    existing_xs = [180.0, 240.0, 300.0, 540.0, 600.0, 660.0, 720.0, 780.0]
    via_recs: list[str] = []
    tk = 120
    for idx, vx in enumerate(existing_xs):
        via_recs.append(_rec("VIA", f"orig_top_{idx}", tk, {"netName": "GND", "centerX": vx, "centerY": y_rf + 50.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}))
        tk += 1
        via_recs.append(_rec("VIA", f"orig_bot_{idx}", tk, {"netName": "GND", "centerX": vx, "centerY": y_rf - 50.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}))
        tk += 1

    pcb = _make_rf_board(
        tmp_path / "existing_row" / "pcb" / "PCB1.epcb2",
        four_layer=False,
        custom_rf_clr_mil=8.5,
        extra_records=[
            _rec("PAD", "p_in", 100, {"layerId": 1, "num": "1", "netName": "RF_SIG", "centerX": 120.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 32.0}}),
            _rec("PAD", "p_out", 101, {"layerId": 1, "num": "1", "netName": "RF_SIG", "centerX": 880.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 32.0}}),
            _rec("LINE", "rf_main", 102, {"layerId": 1, "netName": "RF_SIG", "startX": 120.0, "startY": y_rf, "endX": 880.0, "endY": y_rf, "width": 36.0}),
            *via_recs,
        ],
    )

    res = apply_rf_optimization(
        parse_epcb2(pcb),
        output_project_dir=tmp_path / "existing_row_out",
        net_name="RF_SIG",
        freq_ghz=2.45,
        coplanar_gap_mil=8.0,
    )
    assert res.offline_drc.passed is True

    after_doc = parse_epcb2(res.output_epcb2)
    gnd_vias = after_doc.net_vias("GND")

    # Every original fence via must remain at its exact original (x, y_rf +/- 50) without scatter
    for vx in existing_xs:
        assert any(math.hypot(v.center_x - vx, v.center_y - (y_rf + 50.0)) <= 0.1 for v in gnd_vias)
        assert any(math.hypot(v.center_x - vx, v.center_y - (y_rf - 50.0)) <= 0.1 for v in gnd_vias)

    # Wide gap [300, 540] must be filled on BOTH sides strictly on y_rf +/- 50 mil
    top_row = sorted([v for v in gnd_vias if v.center_y > y_rf], key=lambda v: v.center_x)
    bot_row = sorted([v for v in gnd_vias if v.center_y < y_rf], key=lambda v: v.center_x)
    gap_top = [v for v in top_row if 320.0 <= v.center_x <= 520.0]
    gap_bot = [v for v in bot_row if 320.0 <= v.center_x <= 520.0]
    assert len(gap_top) >= 2 and len(gap_bot) >= 2

    # Zero lateral deviation across ALL old + new vias on both rows (no misaligned double row!)
    assert max(abs(v.center_y - (y_rf + 50.0)) for v in top_row) <= 0.5
    assert max(abs(v.center_y - (y_rf - 50.0)) for v in bot_row) <= 0.5
    # No redundant vias crammed next to the already-dense existing intervals [180..300] and [540..780]
    assert len([v for v in top_row if 170.0 <= v.center_x <= 310.0]) == 3
    assert len([v for v in top_row if 530.0 <= v.center_x <= 790.0]) == 5


def test_nudge_rule_violating_gnd_vias_perpendicular_or_clean_delete_never_diagonal(tmp_path: Path) -> None:
    """Violating GND vias shift strictly perpendicular (preserving longitudinal axis) or delete cleanly; never diagonal scatter."""
    y_rf = 500.0
    pcb = _make_rf_board(
        tmp_path / "nudge_case" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("LINE", "rf_h", 100, {"layerId": 1, "netName": "RF_TX", "startX": 150.0, "startY": y_rf, "endX": 850.0, "endY": y_rf, "width": 24.0}),
            # 4 compliant fence vias at y = 550 (edge clearance = 50 - 12 - 12 = 26 mil >> 8.35 mil) -> untouched!
            _rec("VIA", "v_ok_1", 101, {"netName": "GND", "centerX": 200.0, "centerY": 550.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "v_ok_2", 102, {"netName": "GND", "centerX": 260.0, "centerY": 550.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "v_ok_3", 103, {"netName": "GND", "centerX": 320.0, "centerY": 550.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "v_ok_4", 104, {"netName": "GND", "centerX": 380.0, "centerY": 550.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # Slightly too close to RF trace: edge clearance = 28 - 12 - 12 = 4.0 mil < 8.35 mil -> shifts strictly +Y, X=440 preserved!
            _rec("VIA", "v_near_rf", 105, {"netName": "GND", "centerX": 440.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # Severely overlapping RF trace: cannot clear within 14 mil -> cleanly deleted (never flung diagonally!)
            _rec("VIA", "v_trapped_rf", 106, {"netName": "GND", "centerX": 520.0, "centerY": 514.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # Large TH GND pad with trapped redundant GND via beside it -> cleanly deleted (never flung 20-75 mil diagonally!)
            _rec("PAD", "th_gnd", 107, {"layerId": 12, "num": "2", "netName": "GND", "centerX": 700.0, "centerY": 580.0, "defaultPad": {"padType": "ELLIPSE", "width": 96.0, "height": 96.0}, "hole": {"type": "ELLIPSE", "width": 56.0, "height": 56.0}}),
            _rec("VIA", "v_trapped_th", 108, {"netName": "GND", "centerX": 738.0, "centerY": 580.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        ],
    )
    doc = parse_epcb2(pcb)
    patcher = SafeEpcb2Patcher(doc)
    res = nudge_rule_violating_gnd_vias(doc, patcher, rf_net_name="RF_TX")

    assert res["req_clearance_mil"] == 8.35
    # All 4 compliant vias remain completely untouched
    for vid, exp_x in (("v_ok_1", 200.0), ("v_ok_2", 260.0), ("v_ok_3", 320.0), ("v_ok_4", 380.0)):
        assert vid in doc.vias
        assert doc.vias[vid].center_x == exp_x and doc.vias[vid].center_y == 550.0

    # v_near_rf shifted strictly perpendicular (+Y only; X == 440.0 preserved, shift <= 14 mil!) with ZERO ghost duplicate
    assert "v_near_rf" in doc.vias
    assert res["nudged_count"] == 1
    assert len(doc.vias) == 5  # 4 compliant + 1 nudged, zero ghost duplicates
    assert abs(doc.vias["v_near_rf"].center_x - 440.0) < 1e-6
    dy_shift = doc.vias["v_near_rf"].center_y - 528.0
    assert 4.0 <= dy_shift <= 14.0
    assert (doc.vias["v_near_rf"].center_y - y_rf - 12.0 - 12.0) >= res["req_clearance_mil"]

    # Both trapped vias cleanly deleted rather than scattered diagonally
    assert "v_trapped_rf" not in doc.vias and "v_trapped_rf" in res["deleted"]
    assert "v_trapped_th" not in doc.vias and "v_trapped_th" in res["deleted"]

    # Also verify strictly perpendicular shift along a vertical RF trace (preserves Y!) with ZERO ghost duplicate
    pcb_v = _make_rf_board(
        tmp_path / "nudge_vert" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("LINE", "rf_v", 100, {"layerId": 1, "netName": "RF_V", "startX": 300.0, "startY": 150.0, "endX": 300.0, "endY": 750.0, "width": 24.0}),
            _rec("VIA", "vv_1", 101, {"netName": "GND", "centerX": 350.0, "centerY": 200.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "vv_2", 102, {"netName": "GND", "centerX": 350.0, "centerY": 260.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "vv_3", 103, {"netName": "GND", "centerX": 350.0, "centerY": 320.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "vv_4", 104, {"netName": "GND", "centerX": 350.0, "centerY": 380.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "vv_near", 105, {"netName": "GND", "centerX": 328.0, "centerY": 500.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        ],
    )
    doc_v = parse_epcb2(pcb_v)
    res_v = nudge_rule_violating_gnd_vias(doc_v, SafeEpcb2Patcher(doc_v), rf_net_name="RF_V")
    assert "vv_near" in doc_v.vias
    assert res_v["nudged_count"] == 1 and len(doc_v.vias) == 5
    assert abs(doc_v.vias["vv_near"].center_y - 500.0) < 1e-6
    assert 4.0 <= (doc_v.vias["vv_near"].center_x - 328.0) <= 14.0


def test_blocked_fence_slot_skipped_without_jitter_and_shunt_via_cardinal(tmp_path: Path) -> None:
    """Blocked fence slot is cleanly skipped (zero lateral jitter) and shunt GND via prefers cardinal axis."""
    y_rf = 500.0
    pcb = _make_rf_board(
        tmp_path / "blocked_shunt" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("PAD", "p_a", 100, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 150.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0}}),
            _rec("PAD", "p_b", 101, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 780.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0}}),
            _rec("LINE", "rf_line", 102, {"layerId": 1, "netName": "RF_ANT", "startX": 150.0, "startY": y_rf, "endX": 780.0, "endY": y_rf, "width": 12.0}),
            # Foreign obstacle pad directly on top-row fence slot at x=390 -> that slot must be cleanly skipped
            _rec("PAD", "p_blocker", 103, {"layerId": 1, "num": "1", "netName": "CTRL_IO", "centerX": 390.0, "centerY": y_rf + 32.0, "defaultPad": {"padType": "RECT", "width": 24.0, "height": 24.0}}),
            # Shunt matching cap C_SHUNT with GND pad below RF trace at (300, 460)
            _rec("COMPONENT", "c_shunt", 104, {"layerId": 1, "x": 300.0, "y": 480.0, "angle": 0.0, "attrs": {"Designator": "C_SHUNT"}}),
            _rec("PAD", "c_shunt_p1", 105, {"layerId": 1, "num": "1", "netName": "RF_ANT", "centerX": 300.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 18.0, "height": 18.0}}),
            _rec("PAD", "c_shunt_p2", 106, {"layerId": 1, "num": "2", "netName": "GND", "centerX": 300.0, "centerY": 460.0, "defaultPad": {"padType": "RECT", "width": 18.0, "height": 18.0}}),
        ],
    )
    res = apply_rf_optimization(
        parse_epcb2(pcb),
        output_project_dir=tmp_path / "blocked_shunt_out",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert res.offline_drc.passed is True
    after_doc = parse_epcb2(res.output_epcb2)

    # Shunt via must be placed on strictly cardinal axis (-Y away from RF trace, X == 300.0)
    shunt_act = next(a for a in res.actions if a.action == "ADD_SHUNT_GND_VIA")
    sv_x, sv_y = shunt_act.metrics["via_xy_mil"]
    assert abs(sv_x - 300.0) <= 0.5 and sv_y < 460.0

    # Top row fence vias must be strictly collinear (zero sideways jitter around p_blocker!)
    top_vias = [v for v in after_doc.net_vias("GND") if v.center_y > y_rf]
    assert len(top_vias) >= 5
    assert max(v.center_y for v in top_vias) - min(v.center_y for v in top_vias) <= 0.5
    assert all(math.hypot(v.center_x - 390.0, v.center_y - (y_rf + 32.0)) >= 30.0 for v in top_vias)


def test_vertical_collinear_fence_and_effective_clearance_helper(tmp_path: Path) -> None:
    """Verify resolve_effective_rf_via_clearance_mil bounds & vertical collinear symmetric via columns."""
    for custom_clr, expected in ((None, 7.0), (5.0, 7.0), (8.0, 8.35), (10.0, 10.35), (14.0, 10.5)):
        p = _make_rf_board(tmp_path / f"clr_{custom_clr}" / "PCB1.epcb2", custom_rf_clr_mil=custom_clr)
        assert resolve_effective_rf_via_clearance_mil(parse_epcb2(p)) == expected

    x_rf = 500.0
    pcb_v = _make_rf_board(
        tmp_path / "vert_collinear" / "pcb" / "PCB1.epcb2",
        board_w=1000.0,
        board_h=1200.0,
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("PAD", "vc_1", 100, {"layerId": 1, "num": "1", "netName": "RF_V1", "centerX": x_rf, "centerY": 460.0, "defaultPad": {"padType": "RECT", "width": 28.0, "height": 24.0}}),
            _rec("PAD", "vc_2", 101, {"layerId": 1, "num": "2", "netName": "RF_V2", "centerX": x_rf, "centerY": 520.0, "defaultPad": {"padType": "RECT", "width": 28.0, "height": 24.0}}),
            _rec("LINE", "rf_v1", 102, {"layerId": 1, "netName": "RF_V1", "startX": x_rf, "startY": 120.0, "endX": x_rf, "endY": 460.0, "width": 10.0}),
            _rec("LINE", "rf_v2", 103, {"layerId": 1, "netName": "RF_V2", "startX": x_rf, "startY": 520.0, "endX": x_rf, "endY": 920.0, "width": 10.0}),
        ],
    )
    r1 = apply_rf_optimization(parse_epcb2(pcb_v), tmp_path / "vert_p1", net_name="RF_V1", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    r2 = apply_rf_optimization(parse_epcb2(r1.output_epcb2), tmp_path / "vert_p2", net_name="RF_V2", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    assert r2.offline_drc.passed is True
    doc_f = parse_epcb2(r2.output_epcb2)
    left_col = sorted([v for v in doc_f.net_vias("GND") if v.center_x < x_rf], key=lambda v: v.center_y)
    right_col = sorted([v for v in doc_f.net_vias("GND") if v.center_x > x_rf], key=lambda v: v.center_y)
    assert len(left_col) >= 6 and len(left_col) == len(right_col)
    assert max(v.center_x for v in left_col) - min(v.center_x for v in left_col) <= 0.5
    assert max(v.center_x for v in right_col) - min(v.center_x for v in right_col) <= 0.5
    for vl, vr in zip(left_col, right_col):
        assert abs(vl.center_y - vr.center_y) <= 0.5


def test_nudge_protects_gnd_copper_attached_vias_and_prevents_ghost_duplicates(tmp_path: Path) -> None:
    """P0-1 & P1-2: Never delete/nudge GND vias attached to GND LINE midpoint/ARC/strap/SMD pad edge, and leave 0 ghost vias."""
    y_rf = 500.0
    pcb = _make_rf_board(
        tmp_path / "p0_1_protect" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("LINE", "rf_bus", 100, {"layerId": 1, "netName": "RF_TX", "startX": 120.0, "startY": y_rf, "endX": 1050.0, "endY": y_rf, "width": 24.0}),
            # 1. GND via on the interior midpoint of a long GND LINE (endpoints 80 mil away)
            _rec("LINE", "gnd_mid_ln", 101, {"layerId": 2, "netName": "GND", "startX": 220.0, "startY": 528.0, "endX": 380.0, "endY": 528.0, "width": 10.0}),
            _rec("VIA", "v_line_mid", 102, {"netName": "GND", "centerX": 300.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # 2. GND via connected to a GND ARC
            _rec("ARC", "gnd_arc", 103, {"layerId": 2, "netName": "GND", "startX": 430.0, "startY": 560.0, "endX": 480.0, "endY": 528.0, "angle": 60.0, "width": 10.0, "arcType": "DOT"}),
            _rec("VIA", "v_arc_end", 104, {"netName": "GND", "centerX": 480.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # 3. GND via whose annular ring is overlapped by a GND trace strap stopping 9.0 mil from via center
            _rec("LINE", "gnd_strap", 105, {"layerId": 1, "netName": "GND", "startX": 620.0, "startY": 590.0, "endX": 620.0, "endY": 537.0, "width": 10.0}),
            _rec("VIA", "v_strap_ring", 106, {"netName": "GND", "centerX": 620.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # 4. GND via overlapping an SMD GND pad edge (via center outside pad, copper disc overlaps pad edge)
            _rec("PAD", "smd_gnd_pad", 107, {"layerId": 1, "num": "1", "netName": "GND", "centerX": 760.0, "centerY": 546.0, "defaultPad": {"padType": "RECT", "width": 30.0, "height": 20.0}}),
            _rec("VIA", "v_smd_edge", 108, {"netName": "GND", "centerX": 760.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            # 5. Isolated violating GND via -> nudged strictly +Y with ZERO ghost duplicate in doc.vias
            _rec("VIA", "v_iso_nudge", 109, {"netName": "GND", "centerX": 900.0, "centerY": 528.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        ],
    )
    doc = parse_epcb2(pcb)
    patcher = SafeEpcb2Patcher(doc)
    res = nudge_rule_violating_gnd_vias(doc, patcher, rf_net_name="RF_TX")

    # All 4 copper-attached critical GND vias must remain completely untouched
    for vid, exp_x in (("v_line_mid", 300.0), ("v_arc_end", 480.0), ("v_strap_ring", 620.0), ("v_smd_edge", 760.0)):
        assert vid in doc.vias, f"Protected GND via {vid} was deleted!"
        assert (doc.vias[vid].center_x, doc.vias[vid].center_y) == (exp_x, 528.0)

    # Isolated via nudged in-place with ZERO ghost duplicate in doc.vias or written .epcb2
    assert res["deleted_count"] == 0 and res["nudged_count"] == 1
    assert "v_iso_nudge" in doc.vias and len(doc.vias) == 5
    assert abs(doc.vias["v_iso_nudge"].center_x - 900.0) < 1e-6 and doc.vias["v_iso_nudge"].center_y > 532.0
    out_epcb2 = patcher.write_to_project(tmp_path / "p0_1_protect_out")
    re_doc = parse_epcb2(out_epcb2)
    assert set(re_doc.vias.keys()) == set(doc.vias.keys())
    assert len(re_doc.vias) == 5
    assert (re_doc.vias["v_iso_nudge"].center_x, re_doc.vias["v_iso_nudge"].center_y) == (
        doc.vias["v_iso_nudge"].center_x,
        doc.vias["v_iso_nudge"].center_y,
    )

    # P1-2 fixer guard: two co-located/near-identical GND vias (span < 15 mil) must NEVER hijack fence row adoption
    pcb_dup = _make_rf_board(
        tmp_path / "p1_2_colocated" / "pcb" / "PCB1.epcb2",
        four_layer=True,
        custom_rf_clr_mil=8.0,
        extra_records=[
            _rec("PAD", "dp1", 100, {"layerId": 1, "num": "1", "netName": "RF_DUP", "centerX": 140.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0}}),
            _rec("PAD", "dp2", 101, {"layerId": 1, "num": "1", "netName": "RF_DUP", "centerX": 820.0, "centerY": y_rf, "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0}}),
            _rec("LINE", "rf_dup_ln", 102, {"layerId": 1, "netName": "RF_DUP", "startX": 140.0, "startY": y_rf, "endX": 820.0, "endY": y_rf, "width": 12.0}),
            # Two nearly co-located vias at offset +48 mil (span = 2.0 mil < 15.0 mil)
            _rec("VIA", "dup_a", 103, {"netName": "GND", "centerX": 300.0, "centerY": y_rf + 48.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
            _rec("VIA", "dup_b", 104, {"netName": "GND", "centerX": 302.0, "centerY": y_rf + 48.0, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        ],
    )
    res_dup = apply_rf_optimization(
        parse_epcb2(pcb_dup),
        output_project_dir=tmp_path / "p1_2_colocated_out",
        net_name="RF_DUP",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert res_dup.offline_drc.passed is True
    dup_doc = parse_epcb2(res_dup.output_epcb2)
    new_top = [v for v in dup_doc.net_vias("GND") if v.center_y > y_rf and v.id not in ("dup_a", "dup_b")]
    assert len(new_top) >= 5
    # Must sit on natural base_offset (~28..35 mil), NOT hijacked out to +48 mil!
    assert all(v.center_y < y_rf + 40.0 for v in new_top)
