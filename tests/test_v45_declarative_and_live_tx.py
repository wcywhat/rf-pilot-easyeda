"""Comprehensive offline & live verification for v4.5 Phase B4:
1. `engine/declarative_sketch.py`: logical pad resolution, physics/fanout pre-write gates,
   HITL dry-run / atomic rollback, ARC corner smoothing delegation, blast-radius guard,
   and `lceda-pro format validate` sign-off on `cases/esp32_2g4_4layer`.
2. `engine/live_tx_guard.py`: native rules sync payload (`constraint_set=None`, explicit
   `BoardConstraintSet`, and `rfpilot.rules.yaml`), readback verification, dual-hash
   optimistic lock & `CommandGroup` JS wrapper, and centerline readback consistency.
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine import declarative_sketch as ds
from rf_pilot.engine import router_arc_tune
from rf_pilot.engine.constraints import BoardConstraintSet, DiffPairConstraint
from rf_pilot.engine.declarative_sketch import (
    DeclarativeRoutingPlan,
    SketchSegmentSpec,
    SketchViaSpec,
    execute_declarative_plan,
    resolve_sketch_point,
    validate_declarative_plan,
)
from rf_pilot.engine.live_tx_guard import (
    build_native_rules_sync_payload,
    compute_pcb_source_double_hash,
    verify_centerline_readback_consistency,
    verify_native_rules_readback,
    wrap_live_js_command_group,
)
from rf_pilot.eprj3.parser import ArcPrimitive, LinePrimitive, PcbDocument, SafeEpcb2Patcher, parse_epcb2


# ---------------------------------------------------------------------------
# Heterogeneous Synthetic Project & Document Builders
# ---------------------------------------------------------------------------


def _fmt_rec(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _make_pad_payload(
    net: str, layer: int, num: str, cx: float, cy: float, w: float = 24.0, h: float = 20.0, *, hole: Any = None
) -> dict[str, Any]:
    return {
        "partitionId": "", "groupId": 0, "netName": net, "layerId": layer, "num": num,
        "centerX": cx, "centerY": cy, "padAngle": 0, "hole": hole,
        "defaultPad": {"padType": "RECT", "width": w, "height": h, "cornerRadius": 0},
        "specialPad": [], "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True,
        "padType": "NORMAL", "topSolderExpansion": None, "bottomSolderExpansion": None,
        "topPasteExpansion": None, "bottomPasteExpansion": None, "locked": False, "zIndex": -1,
        "connectMode": None, "spokeSpace": None, "spokeWidth": None, "spokeAngle": None,
        "unusedInnerLayers": [], "padLen": 0, "propagationDelay": 0, "attrsMap": {},
    }


def _make_line_payload(
    net: str, layer: int, x0: float, y0: float, x1: float, y1: float, w: float = 8.0, *, locked: bool = False, z_index: int = -1
) -> dict[str, Any]:
    return {
        "partitionId": "", "groupId": 0, "netName": net, "layerId": layer,
        "startX": x0, "startY": y0, "endX": x1, "endY": y1,
        "width": w, "locked": locked, "zIndex": z_index,
    }


def _build_synthetic_project(tmp_path: Path, *, include_rules_yaml: bool = False) -> Path:
    """Create a rich 4-layer synthetic .eprj3 project with U1, R2, J1, thermal EPAD, keepouts & bus nets."""
    proj_dir = tmp_path / "synth_b4_proj"
    pcb_dir = proj_dir / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "synth_b4_proj.eprj3").write_text('{"name":"synth_b4_proj","version":"2.3.0"}\n', encoding="utf-8")

    t = 1
    lines: list[str] = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","client":"c1","uuid":"sym01","updateTime":1700000000000,"version":"1","editVersion":"2.3.0","user":{}}|',
        _fmt_rec("LINE", "sym_ignore_1", 1, {"startX": 0, "startY": 0, "endX": 50, "endY": 50, "strokeWidth": 1}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","client":"c1","uuid":"pcb01","updateTime":1700000000000,"version":"1","editVersion":"2.3.0","user":{}}|',
    ]

    def emit(rt: str, rid: str, payload: dict[str, Any] | None) -> None:
        nonlocal t
        lines.append(_fmt_rec(rt, rid, t, payload))
        t += 1

    emit("META", "META", {"title": "PCB1", "parent": "", "source": "", "board": "b01", "zIndex": None})
    emit("CANVAS", "CANVAS", {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5})
    emit("ACTIVE_LAYER", "ACTIVE_LAYER", {"layerId": 1})

    for lid, ltype, lname in (
        (1, "TOP", "Top Layer"), (2, "BOTTOM", "Bottom Layer"),
        (3, "TOP_SILK", "Top Silkscreen"), (4, "BOTTOM_SILK", "Bottom Silkscreen"),
        (11, "OUTLINE", "Board Outline"), (12, "MULTI", "Multi-Layer"),
        (15, "SIGNAL", "Inner1_GND"), (17, "SIGNAL", "Inner2_PWR"),
        (50, "SUBSTRATE", "Prepreg1"), (51, "SUBSTRATE", "Core"), (52, "SUBSTRATE", "Prepreg2"),
    ):
        emit("LAYER", json.dumps(["LAYER", lid], separators=(",", ":")), {
            "layerId": lid, "layerType": ltype, "layerName": lname, "use": True, "show": True, "locked": False,
        })
    for lid, mat, thk, er, z in (
        (1, "COPPER", 1.378, None, 1), (50, "FR4_7628", 8.28, 4.6, 2),
        (15, "COPPER", 0.598, None, 3), (51, "FR4_CORE", 41.93, 4.5, 4),
        (17, "COPPER", 0.598, None, 5), (52, "FR4_7628", 8.28, 4.6, 6), (2, "COPPER", 1.378, None, 7),
    ):
        emit("LAYER_PHYS", json.dumps(["LAYER_PHYS", lid], separators=(",", ":")), {
            "material": mat, "thickness": thk, "permittivity": er, "lossTangent": 0.02 if er else None, "zIndex": z,
        })

    all_nets = [
        "GND", "+5V_IN", "+3V3", "SPI_CLK", "SPI_MISO", "OLD_NET",
        "USB_DP", "USB_DM", "EMMC_CLK", "EMMC_CMD", "EMMC_D0", "EMMC_D1", "EMMC_D2", "EMMC_D3", "BLOCKER",
    ]
    for net in all_nets:
        emit("NET", json.dumps(["NET", net], separators=(",", ":")), {
            "netType": None, "specialColor": None, "retLine": True,
            "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None,
        })

    # Board outline: 0..1200 x 0..800 mil
    for rid, x0, y0, x1, y1 in (
        ("out_b", 0, 0, 1200, 0), ("out_r", 1200, 0, 1200, 800),
        ("out_t", 1200, 800, 0, 800), ("out_l", 0, 800, 0, 0),
    ):
        emit("LINE", rid, _make_line_payload("", 11, x0, y0, x1, y1, 4.0, locked=True))

    # Components (IDs use alphabetic suffix separator so pad_belongs_to_comp_id matches `{comp_id}{pad_eid}`)
    emit("COMPONENT", "compu1", {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3"}})
    emit("COMPONENT", "compr2", {"layerId": 1, "x": 700, "y": 550, "angle": 0, "attrs": {"Designator": "R2", "DeviceName": "33R_0603"}})
    emit("COMPONENT", "compj1", {"layerId": 1, "x": 150, "y": 150, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "USB_C"}})

    # Expanded component pads (`{comp_id}p...`)
    emit("PAD", "compu1p1", _make_pad_payload("SPI_CLK", 1, "1", 260, 400, 24, 20))
    emit("PAD", "compu1p2", _make_pad_payload("SPI_MISO", 1, "2", 260, 340, 24, 20))
    emit("PAD", "compu1p3", _make_pad_payload("+3V3", 1, "3", 200, 470, 24, 20))
    emit("PAD", "compu1p4", _make_pad_payload("GND", 1, "4", 200, 330, 24, 20))
    emit("PAD", "compu1pep", _make_pad_payload("GND", 1, "EP", 200, 400, 90, 90))  # Thermal exposed pad
    emit("PAD", "compr2p1", _make_pad_payload("SPI_CLK", 1, "1", 700, 550, 24, 20))
    emit("PAD", "compr2p2", _make_pad_payload("GND", 1, "2", 760, 550, 24, 20))
    emit("PAD", "compj1p1", _make_pad_payload("USB_DP", 1, "1", 150, 170, 20, 16))
    emit("PAD", "compj1p2", _make_pad_payload("USB_DM", 1, "2", 150, 130, 20, 16))
    emit("PAD", "compj1p3", _make_pad_payload("+5V_IN", 1, "3", 190, 150, 24, 24))
    # MCU-side USB pins: a real differential pair always connects >= 2 pads per net
    emit("PAD", "compu1p5", _make_pad_payload("USB_DP", 1, "5", 260, 170, 20, 16))
    emit("PAD", "compu1p6", _make_pad_payload("USB_DM", 1, "6", 260, 130, 20, 16))

    # Existing foreign copper obstacles & narrow corridor near y=680..704 (gap = 24 - 8 = 16 mil!)
    emit("LINE", "blk_top", _make_line_payload("BLOCKER", 1, 350, 704, 650, 704, 8.0, locked=True))
    emit("LINE", "blk_bot", _make_line_payload("BLOCKER", 1, 350, 680, 650, 680, 8.0, locked=True))
    emit("LINE", "obs_miso", _make_line_payload("SPI_MISO", 1, 450, 340, 620, 340, 8.0))
    emit("LINE", "old_net_seg", _make_line_payload("OLD_NET", 1, 400, 400, 580, 400, 8.0))

    # Bus lines (for discover_highspeed_bus_groups in native rules sync tests)
    for idx, bnet in enumerate(("EMMC_CLK", "EMMC_CMD", "EMMC_D0", "EMMC_D1", "EMMC_D2", "EMMC_D3")):
        yy = 200 + idx * 14
        emit("LINE", f"emmc_{idx}", _make_line_payload(bnet, 2, 300, yy, 600, yy, 6.0))

    # PROHIBIT track keepout box at x=[880..980], y=[300..420] on L1
    emit("REGION", "ko_track", {
        "layerId": 1, "regionType": "PROHIBIT", "name": "ANT_KEEPOUT",
        "prohibitTypes": ["TRACK"], "path": [[880, 300, "L", 980, 300, 980, 420, 880, 420, 880, 300]],
    })
    # PROHIBIT via-only keepout box at x=[880..980], y=[120..220] on L12
    emit("REGION", "ko_via", {
        "layerId": 12, "regionType": "PROHIBIT", "name": "MECH_NO_VIA",
        "prohibitTypes": ["VIA"], "path": [[880, 120, "L", 980, 120, 980, 220, 880, 220, 880, 120]],
    })

    # Solid L15 GND plane
    emit("POUR", "pour_gnd", {
        "netName": "GND", "layerId": 15, "width": 1, "name": "L15_GND", "order": 0,
        "path": [[20, 20, "L", 1180, 20, 1180, 780, 20, 780, 20, 20]],
    })

    epcb2 = pcb_dir / "PCB1.epcb2"
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    if include_rules_yaml:
        (proj_dir / "rfpilot.rules.yaml").write_text(
            "schema_version: 1\n"
            "team_name: B4_Verification_Team\n"
            "fab_process_limits:\n"
            "  default_fab: JLCPCB\n"
            "  min_trace_mil: 6.5\n"
            "  min_space_mil: 7.5\n"
            "  min_via_drill_mil: 14.0\n"
            "  min_annular_ring_mil: 5.5\n"
            "  min_edge_clearance_mil: 15.0\n",
            encoding="utf-8",
        )
    return epcb2


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _make_empty_doc(tmp_path: Path) -> PcbDocument:
    return PcbDocument(
        source_path=tmp_path / "readback.epcb2",
        doc_uuid="rb01",
        client="test",
        max_ticket=1,
        pcb_block_end_line=0,
    )


# ===========================================================================
# 1. Declarative Sketch: Logical Pad Resolution & Pre-Write Physics Gates
# ===========================================================================


def test_resolve_sketch_point_pads_coords_and_net_mismatch(tmp_path: Path) -> None:
    doc = parse_epcb2(_build_synthetic_project(tmp_path))

    # Exact logical pad ref resolution (including case-insensitive pin & net match)
    r_u1 = resolve_sketch_point(doc, "U1.1", expected_net="SPI_CLK", layer=1)
    assert r_u1["ok"] is True and r_u1["xy"] == (260.0, 400.0) and r_u1["pad_net"] == "SPI_CLK"
    r_r2 = resolve_sketch_point(doc, "r2.1", expected_net="spi_clk", layer=1)
    assert r_r2["ok"] is True and r_r2["xy"] == (700.0, 550.0)
    r_ep = resolve_sketch_point(doc, "U1.ep", expected_net="GND", layer=1)
    assert r_ep["ok"] is True and r_ep["xy"] == (200.0, 400.0)

    # Coordinate specs ([x, y], dict)
    assert resolve_sketch_point(doc, [320, 410])["xy"] == (320.0, 410.0)
    assert resolve_sketch_point(doc, {"x": 325.5, "y": 415.25})["xy"] == (325.5, 415.25)

    # Hard PAD_NET_MISMATCH reject when pad net != declared segment net
    bad_net = resolve_sketch_point(doc, "U1.2", expected_net="SPI_CLK", layer=1)
    assert bad_net["ok"] is False
    err = bad_net["error"]
    assert err["kind"] == "PAD_NET_MISMATCH"
    assert err["net"] == "SPI_CLK" and err["layer"] == 1 and err["pos_mil"] == [260.0, 340.0]
    assert err["actual_net"] == "SPI_MISO" and "SPI_MISO" in err["detail"]

    # Missing component, missing pin, malformed spec
    assert resolve_sketch_point(doc, "U99.1", expected_net="SPI_CLK")["error"]["kind"] == "COMPONENT_NOT_FOUND"
    assert resolve_sketch_point(doc, "U1.99", expected_net="SPI_CLK")["error"]["kind"] == "PAD_NOT_FOUND"
    assert resolve_sketch_point(doc, "INVALID_REF")["error"]["kind"] == "INVALID_POINT"


def test_validate_prewrite_gates_outline_foreign_keepout_via_in_pad_and_fanout(tmp_path: Path) -> None:
    doc = parse_epcb2(_build_synthetic_project(tmp_path))

    # 1. Board outline, foreign copper clearance, track keepout, via-only keepout, non-thermal via-in-pad
    bad_plan = {
        "clearance_mil": 6.5,
        "edge_clearance_mil": 10.0,
        "enforce_fanout_gate": False,
        "segments": [
            {"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": [[10, 5], [100, 5]]},  # edge/outline
            {"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": [[450, 348], [600, 348]]},  # clips SPI_MISO @ y=340
            {"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": [[850, 360], [1020, 360]]},  # crosses ko_track
            {"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": ["U1.2", [350, 340]]},  # PAD_NET_MISMATCH
        ],
        "vias": [
            {"net": "SPI_CLK", "at": "U1.1"},  # non-thermal SMD via-in-pad!
            {"net": "SPI_CLK", "at": [930, 170]},  # inside via-only keepout ko_via!
            {"net": "GND", "at": "U1.EP"},  # thermal EPAD -> MUST BE ALLOWED!
        ],
    }
    crop_dir = tmp_path / "crops"
    val = validate_declarative_plan(doc, bad_plan, render_conflict_crops=True, crop_output_dir=crop_dir)
    assert val["ok"] is False
    kinds = {c["kind"] for c in val["conflicts"]}
    assert {
        "OUTSIDE_BOARD_OUTLINE",
        "FOREIGN_CLEARANCE_VIOLATION",
        "KEEPOUT_VIOLATION",
        "PAD_NET_MISMATCH",
        "VIA_IN_PAD_COLLISION",
    }.issubset(kinds)
    # Thermal pad GND via at U1.EP must NOT produce a VIA_IN_PAD_COLLISION
    assert not any(c["kind"] == "VIA_IN_PAD_COLLISION" and c["net"] == "GND" for c in val["conflicts"])
    # Exact conflict schema check + zoom crops written
    for cf in val["conflicts"]:
        assert {"kind", "net", "layer", "pos_mil", "detail"}.issubset(cf.keys())
        if cf["pos_mil"] is not None:
            assert isinstance(cf["pos_mil"], list) and len(cf["pos_mil"]) == 2
    assert len(val["conflict_crops"]) >= 1 and Path(val["conflict_crops"][0]).is_file()

    # 2. `channel_fanout_gate` integration (`enforce_fanout_gate=True`):
    # (a) Narrow 16 mil corridor between blk_top (y=704, w=8 -> edge 700) and blk_bot (y=680, w=8 -> edge 684)
    narrow_plan = {
        "clearance_mil": 6.5,
        "enforce_fanout_gate": True,
        "segments": [{"net": "SPI_CLK", "layer": 1, "width_mil": 6.0, "points": [[380, 692], [620, 692]]}],
    }
    v_narrow = validate_declarative_plan(doc, narrow_plan)
    assert v_narrow["fanout_gate_backend"] == "channel_fanout_gate"
    assert v_narrow["ok"] is False
    assert any(c["kind"] == "FANOUT_GATE_VIOLATION" and c.get("gate_code") == "CHANNEL_WIDTH_INSUFFICIENT" for c in v_narrow["conflicts"])

    # (b) Solder-mask dam violation near U1.1 (260, 400, w=24 -> right edge 272); via dia=20 (r=10) at x=283.5 -> gap=1.5 mil < 3.5 mil dam
    # Does NOT overlap pad copper directly, SAME net (no foreign clearance violation), caught by channel_fanout_gate!
    dam_plan = {
        "clearance_mil": 6.0,
        "enforce_fanout_gate": True,
        "vias": [{"net": "SPI_CLK", "at": [283.5, 400.0], "hole_mil": 10.0, "dia_mil": 20.0}],
    }
    v_dam_on = validate_declarative_plan(doc, dam_plan)
    assert v_dam_on["ok"] is False
    assert any(
        c["kind"] == "FANOUT_GATE_VIOLATION" and c.get("gate_code") == "VIA_IN_PAD_OR_DAM_VIOLATION"
        for c in v_dam_on["conflicts"]
    )
    dam_plan_off = {**dam_plan, "enforce_fanout_gate": False}
    assert validate_declarative_plan(doc, dam_plan_off)["ok"] is True

    # (c) Unjustified mid-trace via (> 95 mil from U1.1/R2.1) rejected when midtrace_reason="" and accepted with reason
    mid_no_reason = {
        "clearance_mil": 6.0,
        "enforce_fanout_gate": True,
        "vias": [{"net": "SPI_CLK", "at": [520.0, 500.0], "hole_mil": 11.811, "dia_mil": 23.622, "midtrace_reason": ""}],
    }
    v_mid_bad = validate_declarative_plan(doc, mid_no_reason)
    assert v_mid_bad["ok"] is False
    assert any(c.get("gate_code") == "UNJUSTIFIED_MIDTRACE_VIA" for c in v_mid_bad["conflicts"])

    mid_with_reason = {
        "clearance_mil": 6.0,
        "enforce_fanout_gate": True,
        "vias": [{"net": "SPI_CLK", "at": [520.0, 500.0], "hole_mil": 11.811, "dia_mil": 23.622, "midtrace_reason": "layer transition around keepout"}],
    }
    assert validate_declarative_plan(doc, mid_with_reason)["ok"] is True

    # (d) `remove_nets` frees corridor occupied by OLD_NET (400,400)->(580,400) for SPI_CLK!
    reuse_plan = {
        "remove_nets": ["OLD_NET"],
        "clearance_mil": 6.5,
        "enforce_fanout_gate": True,
        "segments": [{"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": ["U1.1", [500, 400], [500, 550], "R2.1"]}],
    }
    assert validate_declarative_plan(doc, reuse_plan)["ok"] is True


# ===========================================================================
# 2. Declarative Sketch: HITL Gate, Atomic Rollback, ARC Smoothing & Live Validate
# ===========================================================================


def test_execute_declarative_plan_dry_run_hitl_rollback_and_arc_commit(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    epcb2 = _build_synthetic_project(tmp_path)
    proj_dir = epcb2.parent.parent
    orig_hash = _sha256_file(epcb2)

    clean_arc_plan = DeclarativeRoutingPlan(
        remove_nets=["OLD_NET"],
        clearance_mil=6.5,
        enforce_fanout_gate=True,
        segments=[
            SketchSegmentSpec(
                net="SPI_CLK",
                layer=1,
                width_mil=8.0,
                points=["U1.1", [520, 400], [520, 550], "R2.1"],
                corner_style="arc",
                arc_radius_mil=20.0,
            ),
            SketchSegmentSpec(
                net="SPI_MISO",
                layer=2,
                width_mil=6.0,
                points=[[300, 620], [500, 620], [500, 740]],
                corner_style="miter",
                arc_radius_mil=15.0,
            ),
        ],
        vias=[SketchViaSpec(net="GND", at="U1.EP", hole_mil=11.811, dia_mil=23.622)],
    )

    # A. confirmed=False NEVER mutates disk
    out_hitl = tmp_path / "should_not_exist_hitl"
    r_hitl = execute_declarative_plan(proj_dir, clean_arc_plan, output_dir=out_hitl, confirmed=False, dry_run=False)
    assert r_hitl["ok"] is True and r_hitl["status"] == "CONFIRMATION_REQUIRED"
    assert r_hitl["needs_confirmation"] is True and r_hitl["modified"] is False and r_hitl["applied"] is False
    assert _sha256_file(epcb2) == orig_hash and not out_hitl.exists()

    # B. dry_run=True (even with confirmed=True) NEVER mutates disk
    out_dry = tmp_path / "should_not_exist_dry"
    r_dry = execute_declarative_plan(proj_dir, clean_arc_plan, output_dir=out_dry, confirmed=True, dry_run=True)
    assert r_dry["ok"] is True and r_dry["status"] == "DRY_RUN"
    assert r_dry["modified"] is False and r_dry["applied"] is False
    assert _sha256_file(epcb2) == orig_hash and not out_dry.exists()

    # C. Hard conflict on confirmed=True atomically rolls back (modified=False, rolled_back=True)
    conflict_plan = {
        "clearance_mil": 6.5,
        "segments": [{"net": "SPI_CLK", "layer": 1, "width_mil": 8.0, "points": ["U1.2", [500, 340]]}],
    }
    out_bad = tmp_path / "should_not_exist_conflict"
    r_bad = execute_declarative_plan(
        proj_dir, conflict_plan, output_dir=out_bad, confirmed=True, dry_run=False, render_conflict_crops=False
    )
    assert r_bad["ok"] is False and r_bad["status"] == "ABORTED_CONFLICTS"
    assert r_bad["modified"] is False and r_bad["rolled_back"] is True and r_bad["applied"] is False
    assert _sha256_file(epcb2) == orig_hash and not out_bad.exists()
    assert len(r_bad["conflicts"]) >= 1
    cf0 = r_bad["conflicts"][0]
    assert cf0["kind"] == "PAD_NET_MISMATCH" and cf0["net"] == "SPI_CLK" and cf0["layer"] == 1
    assert cf0["pos_mil"] == [260.0, 340.0] and isinstance(cf0["detail"], str) and cf0["detail"]

    # D. Clean execution with corner_style="arc" delegates to router_arc_tune.commit_arc_smoothed_route
    #    and passes mutation_guard with 0 unauthorized pad drifts!
    arc_calls: list[dict[str, Any]] = []
    real_commit_arc = router_arc_tune.commit_arc_smoothed_route

    def _spy_commit_arc(*args: Any, **kwargs: Any) -> dict[str, Any]:
        arc_calls.append({"args": args, "kwargs": kwargs})
        return real_commit_arc(*args, **kwargs)

    monkeypatch.setattr(router_arc_tune, "commit_arc_smoothed_route", _spy_commit_arc)
    out_ok = tmp_path / "committed_arc_proj"
    r_ok = execute_declarative_plan(
        proj_dir, clean_arc_plan, output_dir=out_ok, confirmed=True, dry_run=False, render_conflict_crops=False
    )
    assert r_ok["ok"] is True and r_ok["status"] == "APPLIED"
    assert r_ok["applied"] is True and r_ok["modified"] is True and r_ok["rolled_back"] is False
    assert len(arc_calls) == 1, "corner_style='arc' must delegate to router_arc_tune.commit_arc_smoothed_route"
    assert r_ok["summary"]["committed_arc_count"] == 2
    assert r_ok["summary"]["committed_segment_count"] >= 6  # 3 straight around 2 arcs + 3 mitered segs
    assert all(s.get("id") for s in r_ok["committed_segments"])
    assert all(a.get("id") for a in r_ok["committed_arcs"])
    assert r_ok["removed_primitives"]["lines"] == 1
    assert r_ok["blast_radius"]["passed"] is True
    assert r_ok["blast_radius"]["unauthorized_drift_count"] == 0
    assert _sha256_file(epcb2) == orig_hash  # source untouched when output_dir is separate

    # Reload committed PCB from disk and verify ARCs, miter segments, thermal via, and OLD_NET deletion
    reloaded = parse_epcb2(r_ok["output_epcb2"])
    assert len([a for a in reloaded.arcs.values() if a.net_name == "SPI_CLK"]) == 2
    assert len([ln for ln in reloaded.lines.values() if ln.net_name == "OLD_NET"]) == 0
    assert any(v.net_name == "GND" and abs(v.center_x - 200.0) < 0.1 and abs(v.center_y - 400.0) < 0.1 for v in reloaded.vias.values())

    # E. Blast-radius guard catches unauthorized pad-net drift and atomically rolls back!
    real_apply = ds.apply_declarative_plan_in_doc

    def _rogue_apply(doc_arg: PcbDocument, patcher_arg: SafeEpcb2Patcher, plan_arg: Any, **kw: Any) -> dict[str, Any]:
        res = real_apply(doc_arg, patcher_arg, plan_arg, **kw)
        if res["ok"]:
            patcher_arg.update_pad_net("compu1", "2", "p2", "CORRUPTED_NET")
        return res

    monkeypatch.setattr(ds, "apply_declarative_plan_in_doc", _rogue_apply)
    out_blast = tmp_path / "should_not_exist_blast"
    r_blast = execute_declarative_plan(
        proj_dir, clean_arc_plan, output_dir=out_blast, confirmed=True, dry_run=False, render_conflict_crops=False
    )
    assert r_blast["ok"] is False and r_blast["status"] == "ABORTED_BLAST_RADIUS"
    assert r_blast["modified"] is False and r_blast["rolled_back"] is True
    assert r_blast["conflicts"][0]["kind"] == "BLAST_RADIUS_VIOLATION"
    assert r_blast["blast_radius"]["unauthorized_drift_count"] >= 1
    assert _sha256_file(epcb2) == orig_hash and not out_blast.exists()


@pytest.mark.skipif(
    detect_lceda_executable() is None,
    reason="EasyEDA Pro v4.1.70+ (lceda-pro) not installed on this machine",
)
def test_execute_declarative_arc_sketch_passes_lceda_format_validate_on_esp32_case(tmp_path: Path) -> None:
    """Execute a real corner_style='arc' sketch on a copy of cases/esp32_2g4_4layer and validate via lceda-pro."""
    src_case = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer"
    case_copy = tmp_path / "esp32_copy"
    shutil.copytree(src_case, case_copy)
    out_dir = tmp_path / "esp32_arc_out"

    plan = {
        "remove_nets": ["RF_ANT"],
        "clearance_mil": 6.5,
        "edge_clearance_mil": 10.0,
        "enforce_fanout_gate": True,
        "segments": [
            {
                "net": "RF_ANT",
                "layer": 1,
                "width_mil": 12.0,
                "points": [[260.0, 360.0], [640.0, 360.0], [640.0, 620.0], [1100.0, 620.0]],
                "corner_style": "arc",
                "arc_radius_mil": 24.0,
            }
        ],
    }
    res = execute_declarative_plan(case_copy, plan, output_dir=out_dir, confirmed=True, dry_run=False)
    assert res["ok"] is True and res["status"] == "APPLIED"
    assert res["summary"]["committed_arc_count"] == 2
    assert res["summary"]["committed_segment_count"] == 3
    assert res["blast_radius"]["unauthorized_drift_count"] == 0

    fv = LcedaCli().format_validate(res["output_epcb2"])
    assert fv.ok is True and fv.error_count == 0 and fv.warning_count == 0, f"lceda format validate failed: {fv.by_code}"


# ===========================================================================
# 3. Live TX Guard: Native Rules Sync Payload & Readback Verification
# ===========================================================================


def test_native_rules_sync_payload_auto_explicit_and_yaml_and_readback(tmp_path: Path) -> None:
    # A. Auto extraction (`constraint_set=None`, auto-discovered `rfpilot.rules.yaml`)
    epcb2_yaml = _build_synthetic_project(tmp_path / "with_yaml", include_rules_yaml=True)
    doc_yaml = parse_epcb2(epcb2_yaml)
    payload_auto = build_native_rules_sync_payload(doc_yaml, constraint_set=None)

    assert payload_auto["rules_yaml_path"] is not None
    assert payload_auto["safe_spacing"]["min_clearance_mil"] >= 7.5
    assert payload_auto["safe_spacing"]["min_trace_width_mil"] >= 6.5
    assert payload_auto["safe_spacing"]["min_via_drill_mil"] >= 14.0
    assert payload_auto["safe_spacing"]["min_annular_ring_mil"] == pytest.approx(5.5, abs=0.01)
    assert payload_auto["safe_spacing"]["edge_clearance_mil"] == pytest.approx(15.0, abs=0.01)
    assert any(r["net"] == "*" for r in payload_auto["net_rules"])
    assert any(r["net"] == "+5V_IN" and r["rule_kind"] == "power" for r in payload_auto["net_rules"])
    assert any(d["pos_net"] == "USB_DP" and d["neg_net"] == "USB_DM" for d in payload_auto["diff_pairs"])
    assert any(g["bus_type"] == "EMMC" and len(g["nets"]) >= 4 for g in payload_auto["match_groups"])
    assert "eda.pcb_Drc" in payload_auto["js_apply_rules"]

    # B. Explicit `BoardConstraintSet` + explicit `rules_yaml_path`
    epcb2_plain = _build_synthetic_project(tmp_path / "plain", include_rules_yaml=False)
    doc_plain = parse_epcb2(epcb2_plain)
    explicit_yaml = tmp_path / "custom.rules.yaml"
    explicit_yaml.write_text(
        "schema_version: 1\n"
        "fab_process_limits:\n"
        "  min_trace_mil: 5.5\n"
        "  min_space_mil: 6.5\n"
        "  min_via_drill_mil: 12.0\n"
        "  min_annular_ring_mil: 4.5\n"
        "  min_edge_clearance_mil: 14.0\n",
        encoding="utf-8",
    )
    cs = BoardConstraintSet(
        min_clearance_mil=6.0,
        min_trace_width_mil=5.0,
        min_via_drill_mil=11.8,
        power_min_widths_mil={"+5V_IN": 24.0, "+3V3": 16.0},
        power_min_vias={"+5V_IN": 3, "+3V3": 2},
        power_currents_amp={"+5V_IN": 2.0, "+3V3": 1.0},
        high_speed_nets=["SPI_CLK"],
        diff_pairs=[
            DiffPairConstraint(
                pos_net="USB_DP", neg_net="USB_DM", target_zdiff_ohm=90.0,
                freq_ghz=0.48, width_mil=7.4, spacing_mil=7.0, est_zdiff_ohm=90.1, max_skew_mil=15.0,
            )
        ],
    )
    payload_exp = build_native_rules_sync_payload(doc_plain, cs, rules_yaml_path=explicit_yaml)
    assert payload_exp["safe_spacing"]["min_clearance_mil"] == pytest.approx(6.5, abs=0.01)
    assert payload_exp["safe_spacing"]["min_trace_width_mil"] == pytest.approx(5.5, abs=0.01)
    assert payload_exp["safe_spacing"]["edge_clearance_mil"] == pytest.approx(14.0, abs=0.01)

    # C. Matching readback (camelCase EasyEDA style) -> PASS
    matching_rb = {
        "safeSpacing": {
            "minClearanceMil": 6.5,
            "minTraceWidthMil": 5.5,
            "minViaDrillMil": 12.0,
        },
        "netRules": [
            {"netName": nr["net"], "minWidth": nr["min_width_mil"], "lineWidth": nr["preferred_width_mil"], "clearance": nr["clearance_mil"]}
            for nr in payload_exp["net_rules"]
        ],
        "diffPairs": [
            {"name": dp["name"], "posNet": dp["pos_net"], "negNet": dp["neg_net"], "widthMil": dp["width_mil"], "gapMil": dp["gap_mil"]}
            for dp in payload_exp["diff_pairs"]
        ],
        "equalLengthNetGroups": [
            {"name": mg["name"], "nets": list(mg["nets"])}
            for mg in payload_exp["match_groups"]
        ],
    }
    rb_ok = verify_native_rules_readback(payload_exp, matching_rb)
    assert rb_ok["passed"] is True and rb_ok["verified_count"] == rb_ok["expected_count"]
    assert rb_ok["missing_rules"] == [] and rb_ok["mismatched_rules"] == []

    # D. Missing rules (drop +5V_IN net rule, drop diff pair, drop a match group) -> FAIL
    missing_rb = {
        "safe_spacing": None,
        "net_rules": [r for r in matching_rb["netRules"] if r["netName"] != "+5V_IN"],
        "diff_pairs": [],
        "match_groups": matching_rb["equalLengthNetGroups"][1:],
    }
    rb_miss = verify_native_rules_readback(payload_exp, missing_rb)
    assert rb_miss["passed"] is False
    miss_kinds = {m["kind"] for m in rb_miss["missing_rules"]}
    assert {"safe_spacing", "net_rule", "diff_pair", "match_group"}.issubset(miss_kinds)

    # E. Mismatched values (wrong spacing, wrong minWidth, swapped diff pair / bad gap, incomplete match group) -> FAIL
    mismatched_rb = {
        "safe_spacing": {"minClearanceMil": 3.0, "minTraceWidthMil": 5.5, "minViaDrillMil": 12.0},
        "net_rules": [
            {**r, "minWidth": 2.0} if r["netName"] == "+5V_IN" else r
            for r in matching_rb["netRules"]
        ],
        "diff_pairs": [
            {**dp, "gapMil": 15.0} for dp in matching_rb["diffPairs"]
        ],
        "match_groups": [
            {"name": mg["name"], "nets": mg["nets"][:-1]} for mg in matching_rb["equalLengthNetGroups"]
        ],
    }
    rb_bad = verify_native_rules_readback(payload_exp, mismatched_rb)
    assert rb_bad["passed"] is False
    bad_kinds = {m["kind"] for m in rb_bad["mismatched_rules"]}
    assert {"safe_spacing", "net_rule", "diff_pair", "match_group"}.issubset(bad_kinds)


# ===========================================================================
# 4. Live TX Guard: Dual-Hash Optimistic Lock & Atomic CommandGroup JS Wrapper
# ===========================================================================


def test_double_hash_copper_invariance_and_js_command_group_wrapper(tmp_path: Path) -> None:
    epcb2 = _build_synthetic_project(tmp_path)
    base_text = epcb2.read_text(encoding="utf-8")

    h_path = compute_pcb_source_double_hash(epcb2)
    h_text = compute_pcb_source_double_hash(base_text)
    h_crlf = compute_pcb_source_double_hash(base_text.replace("\n", "\r\n"))
    h_lines = compute_pcb_source_double_hash(base_text.splitlines())
    assert h_path == h_text == h_crlf == h_lines

    # Non-copper UI / viewport / silkscreen / zIndex / outline / SYMBOL-block noise -> full changes, copper INVARIANT!
    ui_noisy = (
        base_text
        + _fmt_rec("CANVAS", "CANVAS", 900, {"originX": 123, "originY": 456, "unit": "mil"}) + "\n"
        + _fmt_rec("ACTIVE_LAYER", "ACTIVE_LAYER", 901, {"layerId": 2}) + "\n"
        + _fmt_rec("ATTR", "ui_attr", 902, {"parentId": "compu1", "key": "Designator", "value": "U1", "x": 10, "y": 10}) + "\n"
        + _fmt_rec("LINE", "silk_l3", 903, _make_line_payload("", 3, 10, 10, 80, 10, 5.0)) + "\n"
        + _fmt_rec("LINE", "old_net_seg", 904, _make_line_payload("OLD_NET", 1, 400, 400, 580, 400, 8.0, z_index=99)) + "\n"
    )
    h_ui = compute_pcb_source_double_hash(ui_noisy)
    assert h_ui["full_sha256"] != h_text["full_sha256"]
    assert h_ui["copper_sha256"] == h_text["copper_sha256"]

    # Real copper mutation (new LINE, tombstoned LINE, or new VIA) -> BOTH hashes change!
    cu_added = base_text + _fmt_rec("LINE", "new_cu", 905, _make_line_payload("SPI_CLK", 1, 260, 400, 340, 400, 8.0)) + "\n"
    cu_deleted = base_text + _fmt_rec("LINE", "old_net_seg", 906, None) + "\n"
    cu_via = base_text + _fmt_rec("VIA", "new_via", 907, {"netName": "GND", "centerX": 200, "centerY": 400, "holeDiameter": 12, "viaDiameter": 24}) + "\n"
    for mutated in (cu_added, cu_deleted, cu_via):
        hm = compute_pcb_source_double_hash(mutated)
        assert hm["full_sha256"] != h_text["full_sha256"]
        assert hm["copper_sha256"] != h_text["copper_sha256"]

    # Static JS structure check on wrap_live_js_command_group
    wrapped = wrap_live_js_command_group(
        'if (globalThis.__failTx) throw new Error("tx_boom"); return { ok: true, applied: 1 };',
        group_name="b4_atomic_route",
        expected_full_hash=h_text["full_sha256"],
        expected_copper_hash=h_text["copper_sha256"],
    )
    for token in ("beginCommandGroup", "commitCommandGroup", "rollbackCommandGroup", "OPTIMISTIC_LOCK_CONFLICT", "b4_atomic_route", h_text["full_sha256"], h_text["copper_sha256"]):
        assert token in wrapped

    # Optional live Node.js execution verifying exact Python<->JS hash parity & CommandGroup rollback semantics
    node_exe = shutil.which("node")
    if node_exe:
        harness = r"""
const runCase = async (name, liveSrc, failTx) => {
  globalThis.__failTx = failTx;
  const events = [];
  globalThis.eda = {
    sys_FileManager: { getDocumentSource: async () => liveSrc },
    pcb_Document: {
      beginCommandGroup: async (g) => events.push('begin:' + g),
      commitCommandGroup: async () => events.push('commit'),
      rollbackCommandGroup: async () => events.push('rollback'),
    }
  };
  const fn = new Function('return (async () => { ' + process.env.WRAPPED_JS + ' })();');
  try {
    return { name, res: await fn(), events };
  } catch (e) {
    return { name, err: e.message, events };
  }
};
(async () => {
  console.log(JSON.stringify([
    await runCase('exact', process.env.SRC_EXACT, false),
    await runCase('ui_only', process.env.SRC_UI, false),
    await runCase('cu_conflict', process.env.SRC_CU, false),
    await runCase('rollback_on_throw', process.env.SRC_EXACT, true),
  ]));
})();
"""
        env = dict(os.environ, WRAPPED_JS=wrapped, SRC_EXACT=base_text, SRC_UI=ui_noisy, SRC_CU=cu_added)
        proc = subprocess.run([node_exe, "-e", harness], env=env, capture_output=True, text=True, check=True)
        outcomes = {item["name"]: item for item in json.loads(proc.stdout)}
        assert outcomes["exact"]["res"]["ok"] is True and outcomes["exact"]["events"] == ["begin:b4_atomic_route", "commit"]
        assert outcomes["ui_only"]["res"]["ok"] is True and outcomes["ui_only"]["events"] == ["begin:b4_atomic_route", "commit"]
        assert outcomes["cu_conflict"]["res"]["conflict"] == "OPTIMISTIC_LOCK_CONFLICT" and outcomes["cu_conflict"]["events"] == []
        assert outcomes["rollback_on_throw"]["err"] == "tx_boom" and outcomes["rollback_on_throw"]["events"] == ["begin:b4_atomic_route", "rollback"]


# ===========================================================================
# 5. Live TX Guard: Geometric Centerline Readback Consistency & Reconcile Plan
# ===========================================================================


def test_centerline_readback_collinear_merge_drop_truncation_and_reconcile(tmp_path: Path) -> None:
    # A. Collinear merge invariance: expected A->B + B->C, EasyEDA merges into single A->C!
    rb_merged = _make_empty_doc(tmp_path)
    rb_merged.lines["m1"] = LinePrimitive("m1", 1, "SPI_CLK", 1, 100.0, 200.0, 300.0, 200.0, 8.0)
    rb_merged.arcs["a1"] = ArcPrimitive("a1", 2, "SPI_CLK", 1, 300.0, 200.0, 320.0, 220.0, 90.0, 8.0)
    expected_merged = [
        {"net": "SPI_CLK", "layer": 1, "start_x": 100.0, "start_y": 200.0, "end_x": 200.0, "end_y": 200.0, "width_mil": 8.0},
        {"net": "SPI_CLK", "layer": 1, "start_x": 200.0, "start_y": 200.0, "end_x": 300.0, "end_y": 200.0, "width_mil": 8.0},
        {"net": "SPI_CLK", "layer": 1, "start_x": 300.0, "start_y": 200.0, "end_x": 320.0, "end_y": 220.0, "angle": 90.0, "width_mil": 8.0},
    ]
    res_ok = verify_centerline_readback_consistency(expected_merged, rb_merged)
    assert res_ok["passed"] is True and res_ok["covered_count"] == 3 and res_ok["dropped_count"] == 0
    assert res_ok["reconcile_plan"]["action"] == "none"
    assert res_ok["reconcile_plan"]["missing_segments"] == []

    # B. Dropped segment & truncated segment -> catches both and emits minimal electrically-continuous reconcile_plan!
    rb_partial = _make_empty_doc(tmp_path)
    # Segment 0 truncated from (100,200)->(300,200) to (100,200)->(200,200); Segment 1 on wrong layer (L2 instead of L1)!
    rb_partial.lines["t1"] = LinePrimitive("t1", 1, "SPI_CLK", 1, 100.0, 200.0, 200.0, 200.0, 8.0)
    rb_partial.lines["wrong_l"] = LinePrimitive("wrong_l", 2, "SPI_MISO", 2, 100.0, 300.0, 250.0, 300.0, 8.0)
    expected_partial = [
        {"net": "SPI_CLK", "layer": 1, "start_x": 100.0, "start_y": 200.0, "end_x": 300.0, "end_y": 200.0, "width_mil": 8.0},
        {"net": "SPI_MISO", "layer": 1, "start_x": 100.0, "start_y": 300.0, "end_x": 250.0, "end_y": 300.0, "width_mil": 8.0},
    ]
    res_fail = verify_centerline_readback_consistency(expected_partial, rb_partial, tol_mil=1.5)
    assert res_fail["passed"] is False and res_fail["dropped_count"] == 2
    plan = res_fail["reconcile_plan"]
    assert plan["action"] == "rewrite_missing_segments"
    assert set(plan["affected_nets"]) == {"SPI_CLK", "SPI_MISO"}
    assert len(plan["missing_segments"]) == 2

    # Minimal truncated reconcile segment must start continuously at x=200.0 (not 201.5!) and end at x=300.0
    clk_rec = next(s for s in plan["missing_segments"] if s["net"] == "SPI_CLK")
    assert clk_rec["start_x"] == pytest.approx(200.0, abs=0.05) and clk_rec["end_x"] == pytest.approx(300.0, abs=0.05)

    # Closed-loop apply of reconcile_plan -> re-verification passes 100%!
    for i, mseg in enumerate(plan["missing_segments"]):
        rb_partial.lines[f"rec_{i}"] = LinePrimitive(
            f"rec_{i}", 10 + i, mseg["net"], mseg["layer"],
            mseg["start_x"], mseg["start_y"], mseg["end_x"], mseg["end_y"], mseg["width_mil"],
        )
    res_healed = verify_centerline_readback_consistency(expected_partial, rb_partial, tol_mil=1.5)
    assert res_healed["passed"] is True and res_healed["covered_count"] == 2
    assert res_healed["reconcile_plan"]["missing_segments"] == []


def test_declarative_unconfirmed_writes_zero_crops_and_refuses_epro2_inplace_overwrite(tmp_path: Path) -> None:
    """P0-4 & P1-3 regression: dry-run/unconfirmed writes zero files; .epro2 archive is never overwritten in-place."""
    import zipfile

    epcb2 = _build_synthetic_project(tmp_path / "src_p")
    # 1. Unconfirmed preview with conflict must NOT write conflict crop PNGs by default
    bad_plan = {"segments": [{"net": "SPI_CLK", "layer": 1, "points": [[450, 330], [520, 350]], "width_mil": 8.0}]}
    prev = execute_declarative_plan(epcb2, bad_plan, confirmed=False)
    assert prev["applied"] is False and prev["conflict_crops"] == []

    # 2. Binary .epro2 archive must never be overwritten in-place when output_dir=None
    epro2 = tmp_path / "board_archive.epro2"
    with zipfile.ZipFile(epro2, "w") as zf:
        zf.writestr("PCB1.epcb2", epcb2.read_text(encoding="utf-8"))
    orig_bytes = epro2.read_bytes()
    good_plan = {"segments": [{"net": "SPI_CLK", "layer": 1, "points": ["U1.1", [340, 400]], "width_mil": 8.0}]}
    with pytest.raises(ValueError, match="archive"):
        execute_declarative_plan(epro2, good_plan, output_dir=None, confirmed=True)
    assert epro2.read_bytes() == orig_bytes

    # 2b. Passing parent/ancestor dir containing .epro2 or .epcb2 must NEVER rmtree source!
    sibling_sentinel = tmp_path / "keep_me.txt"
    sibling_sentinel.write_text("do_not_delete", encoding="utf-8")
    with pytest.raises(ValueError, match="destructive output_dir"):
        execute_declarative_plan(epro2, good_plan, output_dir=epro2.parent, confirmed=True)
    assert epro2.read_bytes() == orig_bytes and sibling_sentinel.read_text(encoding="utf-8") == "do_not_delete"
    with pytest.raises(ValueError, match="destructive output_dir"):
        execute_declarative_plan(epcb2, good_plan, output_dir=epcb2.parent, confirmed=True)
    with pytest.raises(ValueError, match="destructive output_dir"):
        execute_declarative_plan(epcb2, good_plan, output_dir=tmp_path, confirmed=True)
    assert epcb2.is_file() and sibling_sentinel.is_file()

    # 3. With explicit isolated output_dir, .epro2 archive stays untouched and output_epcb2 points to real .epcb2
    out_dir = tmp_path / "isolated_out"
    ok_res = execute_declarative_plan(epro2, good_plan, output_dir=out_dir, confirmed=True)
    assert ok_res["ok"] is True
    assert epro2.read_bytes() == orig_bytes
    assert Path(ok_res["output_epcb2"]).is_file() and Path(ok_res["output_epcb2"]).suffix.lower() == ".epcb2"
