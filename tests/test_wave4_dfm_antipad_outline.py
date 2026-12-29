"""Wave-4 Track D tests: Complex Board Outline Engine (Item #12), Analog Quick-Patch (Item #8),
SMA/HS Antipad Auto-Cutout (Item #9), Thermal Via Array Generator (Item #10),
DFM Beautifier Thermal Relief & Silkscreen (Item #11), and HITL `#42 apply_dfm_and_thermal_fix`.
"""

from __future__ import annotations

import json
import math
import shutil
from pathlib import Path
from typing import Any

import pytest
from shapely.geometry import Point, Polygon, box

from rf_pilot.data.verified_parts import lookup_verified_part
from rf_pilot.engine.dfm_thermal_fixer import (
    apply_antipad_cutouts,
    apply_dfm_and_thermal_fix,
    apply_interface_polarity_silkscreen,
    apply_smd_thermal_relief,
    apply_thermal_via_arrays,
    apply_unused_opamp_voltage_follower,
    build_analog_quick_patch_subcircuit,
)
from rf_pilot.engine.outline_geom import (
    build_board_outline_polygon,
    clip_pour_to_board_and_keepouts,
    describe_outline_geometry,
    safe_inset_board_polygon,
    sample_perimeter_fence_via_points,
)
from rf_pilot.engine.thermal_mcad import audit_board_thermals
from rf_pilot.eprj3.geometry import pad_to_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    LayerInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    PourPrimitive,
    RawRecord,
    RegionPrimitive,
    SafeEpcb2Patcher,
    parse_epcb2,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
RESHAPE_CASE = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _make_blank_doc(tmp_path: Path | None = None) -> PcbDocument:
    src = (tmp_path / "synthetic.epcb2") if tmp_path is not None else Path("synthetic.epcb2")
    doc = PcbDocument(
        source_path=src,
        doc_uuid="doc_test_001",
        client="pytest",
        max_ticket=100,
        pcb_block_end_line=0,
    )
    doc.layers = {
        1: LayerInfo(1, "TOP", "Top Layer", True, 0),
        15: LayerInfo(15, "PLANE", "Inner1_GND", True, 1),
        17: LayerInfo(17, "SIGNAL", "Inner2_PWR", True, 2),
        2: LayerInfo(2, "BOTTOM", "Bottom Layer", True, 3),
    }
    return doc


def _add_outline_segments(doc: PcbDocument, ring_pts: list[tuple[float, float]], *, gap_on_last_mil: float = 0.0) -> None:
    for i in range(len(ring_pts) - 1):
        x0, y0 = ring_pts[i]
        x1, y1 = ring_pts[i + 1]
        if gap_on_last_mil > 0.0 and i == len(ring_pts) - 2:
            x1 += gap_on_last_mil
        doc.board_outline.append(
            LinePrimitive(
                id=f"out_ln_{i}",
                ticket=10 + i,
                net_name="",
                layer_id=11,
                start_x=x0,
                start_y=y0,
                end_x=x1,
                end_y=y1,
                width=6.0,
            )
        )


def _add_poly_outline(doc: PcbDocument, rec_id: str, path: list[Any]) -> None:
    doc.compacted_records[("POLY", rec_id)] = RawRecord(
        doc_type="PCB",
        doc_uuid=doc.doc_uuid,
        client=doc.client,
        rec_type="POLY",
        rec_id=rec_id,
        ticket=50,
        data={"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 8.0, "path": path},
        line_index=1,
    )


# ---------------------------------------------------------------------------
# Item #12: Complex Board Outline Geometry Engine (`outline_geom.py`)
# ---------------------------------------------------------------------------

def test_outline_geom_rectangle_and_real_case() -> None:
    doc = parse_epcb2(RESHAPE_CASE / "pcb" / "PCB1.epcb2")
    poly = build_board_outline_polygon(doc)
    assert poly is not None and not poly.is_empty
    info = describe_outline_geometry(poly)
    assert info["shape_class"] == "rectangle"
    assert info["convexity_ratio"] == pytest.approx(1.0, abs=1e-3)
    assert info["bbox_mil"] == [0.0, 0.0, 1600.0, 1000.0]

    inset = safe_inset_board_polygon(poly, 20.0)
    assert inset.bounds == pytest.approx((20.0, 20.0, 1580.0, 980.0), abs=0.5)

    fence = sample_perimeter_fence_via_points(poly, inset_mil=25.0, pitch_mil=120.0)
    assert len(fence) >= 36
    for x, y in fence:
        assert poly.contains(Point(x, y))
        assert poly.exterior.distance(Point(x, y)) == pytest.approx(25.0, abs=2.0)


def test_outline_geom_rounded_rect_poly_and_line_arc_chain() -> None:
    # 1. Native EasyEDA V3 "R" rounded rectangle POLY
    doc = _make_blank_doc()
    _add_poly_outline(doc, "poly_rr", ["R", 0.0, 1000.0, 1200.0, 1000.0, 0.0, 120.0])
    poly = build_board_outline_polygon(doc)
    assert poly is not None
    info = describe_outline_geometry(poly)
    assert info["shape_class"] == "rounded_rectangle"
    # Corner rounding removes (4 - pi) * r^2 from exact 1200x1000 rectangle
    expected_area = 1200.0 * 1000.0 - (4.0 - math.pi) * (120.0 ** 2)
    assert poly.area == pytest.approx(expected_area, rel=0.02)

    # 2. Chained L11 LINE + ARC rounded rectangle with small 1.0 mil endpoint snap gap
    doc2 = _make_blank_doc()
    r = 100.0
    w, h = 1000.0, 800.0
    lines = [
        ((r, 0.0), (w - r, 0.0)),
        ((w, r), (w, h - r)),
        ((w - r, h), (r, h)),
        ((0.0, h - r), (0.0, r)),
    ]
    for idx, ((x0, y0), (x1, y1)) in enumerate(lines):
        doc2.board_outline.append(LinePrimitive(f"l_{idx}", idx + 1, "", 11, x0, y0, x1, y1, 6.0))
    # 4 CCW 90-degree corner arcs (with 0.8 mil gap on first arc start to test snapping!)
    arcs = [
        (w - r + 0.8, 0.0, w, r, 90.0),
        (w, h - r, w - r, h, 90.0),
        (r, h, 0.0, h - r, 90.0),
        (0.0, r, r, 0.0, 90.0),
    ]
    for idx, (sx, sy, ex, ey, ang) in enumerate(arcs):
        doc2.compacted_records[("ARC", f"a_{idx}")] = RawRecord(
            "PCB", doc2.doc_uuid, doc2.client, "ARC", f"a_{idx}", 20 + idx,
            {"layerId": 11, "startX": sx, "startY": sy, "endX": ex, "endY": ey, "angle": ang, "width": 6.0},
            idx,
        )
    poly2 = build_board_outline_polygon(doc2)
    assert poly2 is not None
    info2 = describe_outline_geometry(poly2)
    assert info2["shape_class"] == "rounded_rectangle"
    # Corner (5, 5) is outside the rounded corner arc!
    assert not poly2.contains(Point(5.0, 5.0))
    assert poly2.contains(Point(500.0, 400.0))


def test_outline_geom_circle_pour_clipping_and_fence_vias() -> None:
    doc = _make_blank_doc()
    cx, cy, rad = 500.0, 500.0, 400.0
    _add_poly_outline(doc, "poly_circ", ["CIRCLE", cx, cy, rad])
    # Add central circular PROHIBIT copper keepout hole
    doc.regions["ko_center"] = RegionPrimitive(
        id="ko_center", ticket=60, layer_id=15, prohibit_types=["COPPER", "PLANE"],
        path=[["CIRCLE", cx, cy, 80.0]], region_type="PROHIBIT", name="CENTER_KEEPOUT",
    )

    poly = build_board_outline_polygon(doc)
    assert poly is not None
    info = describe_outline_geometry(poly)
    assert info["shape_class"] == "circle"
    assert info["isoperimetric_quotient"] >= 0.98

    # Fence vias must follow the circle at radius (rad - 25)
    fence = sample_perimeter_fence_via_points(poly, inset_mil=25.0, pitch_mil=120.0)
    assert len(fence) >= 18
    for vx, vy in fence:
        assert math.hypot(vx - cx, vy - cy) == pytest.approx(rad - 25.0, abs=4.0)

    # Clipping a square bbox pour must yield circular exterior + central hole ring (2 rings!)
    v3_path = clip_pour_to_board_and_keepouts(doc, box(0, 0, 1000, 1000), layer_id=15, outline_inset_mil=15.0)
    assert len(v3_path) == 2  # outer circle + interior hole
    clipped_geom = parse_complex_polygon(v3_path)
    assert clipped_geom is not None
    assert not clipped_geom.contains(Point(cx, cy))  # center hole cut out
    assert not clipped_geom.contains(Point(110.0, 110.0))  # bbox corner outside circle cut out
    assert clipped_geom.contains(Point(cx + 220.0, cy))  # annular copper preserved


def test_outline_geom_l_shape_u_notch_cutout_and_neck_fallback() -> None:
    # 1. L-shaped concave board with 1.0 mil endpoint gap
    doc_l = _make_blank_doc()
    l_ring = [
        (0.0, 0.0), (1000.0, 0.0), (1000.0, 400.0),
        (400.0, 400.0), (400.0, 1000.0), (0.0, 1000.0), (0.0, 0.0),
    ]
    _add_outline_segments(doc_l, l_ring, gap_on_last_mil=1.0)
    poly_l = build_board_outline_polygon(doc_l)
    assert poly_l is not None
    info_l = describe_outline_geometry(poly_l)
    assert info_l["shape_class"] == "concave_polygon"
    assert info_l["convexity_ratio"] < 0.85
    # Missing top-right notch (700, 700) MUST NOT be inside the polygon!
    assert not poly_l.contains(Point(700.0, 700.0))
    assert poly_l.contains(Point(200.0, 200.0))

    fence_l = sample_perimeter_fence_via_points(poly_l, inset_mil=25.0, pitch_mil=120.0)
    assert len(fence_l) >= 24
    assert all(poly_l.contains(Point(x, y)) for x, y in fence_l)
    assert not any(x > 410.0 and y > 410.0 for x, y in fence_l)

    v3_l = clip_pour_to_board_and_keepouts(doc_l, box(0, 0, 1000, 1000), layer_id=15, outline_inset_mil=12.0)
    pour_l = parse_complex_polygon(v3_l)
    assert pour_l is not None
    assert not pour_l.contains(Point(700.0, 700.0))
    assert pour_l.contains(Point(200.0, 700.0))

    # 2. U-notched concave board
    doc_u = _make_blank_doc()
    u_ring = [
        (0.0, 0.0), (1200.0, 0.0), (1200.0, 900.0), (850.0, 900.0),
        (850.0, 350.0), (350.0, 350.0), (350.0, 900.0), (0.0, 900.0), (0.0, 0.0),
    ]
    _add_outline_segments(doc_u, u_ring)
    poly_u = build_board_outline_polygon(doc_u)
    assert poly_u is not None
    assert describe_outline_geometry(poly_u)["shape_class"] == "concave_polygon"
    assert not poly_u.contains(Point(600.0, 650.0))  # inside U-notch!
    fence_u = sample_perimeter_fence_via_points(poly_u, inset_mil=25.0, pitch_mil=110.0)
    assert all(poly_u.contains(Point(x, y)) for x, y in fence_u)
    assert not any(360.0 < x < 840.0 and y > 360.0 for x, y in fence_u)

    # 3. Thin neck inset fallback (never returns empty even when inset > half-thickness)
    thin = Polygon([(0, 0), (500, 0), (500, 30), (0, 30), (0, 0)])
    inset_thin = safe_inset_board_polygon(thin, 40.0)
    assert isinstance(inset_thin, Polygon) and not inset_thin.is_empty and inset_thin.area > 0.0

    # 4. Unclosed degenerate segments fall back to bounding box cleanly
    doc_open = _make_blank_doc()
    doc_open.board_outline.append(LinePrimitive("o1", 1, "", 11, 0.0, 0.0, 500.0, 0.0, 6.0))
    doc_open.board_outline.append(LinePrimitive("o2", 2, "", 11, 500.0, 0.0, 500.0, 300.0, 6.0))
    poly_open = build_board_outline_polygon(doc_open)
    assert poly_open is not None and poly_open.bounds == pytest.approx((0.0, 0.0, 500.0, 300.0))


# ---------------------------------------------------------------------------
# Item #8: Analog Quick-Patch Subcircuit Macros & Unused Op-Amp Follower
# ---------------------------------------------------------------------------

def test_analog_quick_patch_subcircuit_specs() -> None:
    s_vgnd = build_analog_quick_patch_subcircuit("virtual_gnd_dummy_load", target_net="2.5VOUT")
    assert s_vgnd["type"] == "add_subcircuit"
    assert len(s_vgnd["components"]) == 1
    r_spec = s_vgnd["components"][0]
    assert r_spec["lcsc_id"] == "C21190"
    assert r_spec["package"] == "0603"
    assert r_spec["part_class"] == "Basic Part"
    assert r_spec["pins"] == {"1": "2.5VOUT", "2": "{GND}"}
    assert lookup_verified_part("C21190") is not None

    s_prot = build_analog_quick_patch_subcircuit("power_input_protection", bulk_cap_package="0603")
    assert s_prot["type"] == "add_subcircuit"
    assert len(s_prot["components"]) == 3
    q_spec, fb_spec, c_spec = s_prot["components"]
    assert q_spec["lcsc_id"] == "C15127" and q_spec["mpn"] == "AO3401A"
    assert q_spec["pins"] == {"1": "{GND}", "2": "VIN_PROT", "3": "VIN_RAW"}
    assert fb_spec["lcsc_id"] == "C1015" and fb_spec["pins"] == {"1": "VIN_PROT", "2": "VIN_FILT"}
    assert c_spec["lcsc_id"] == "C96446" and c_spec["package"] == "0603"
    assert lookup_verified_part("C15127") is not None
    assert lookup_verified_part("C15850") is not None
    assert lookup_verified_part("C96446") is not None

    s_prot_0805 = build_analog_quick_patch_subcircuit("power_input_protection")
    assert s_prot_0805["components"][2]["lcsc_id"] == "C15850"

    with pytest.raises(ValueError, match="Unsupported analog quick-patch"):
        build_analog_quick_patch_subcircuit("nonexistent_patch")


def test_unused_opamp_voltage_follower_updates_nets_and_routes_bridge() -> None:
    doc = _make_blank_doc()
    _add_outline_segments(doc, [(0, 0), (1000, 0), (1000, 800), (0, 800), (0, 0)])
    comp = ComponentPrimitive("comp_u3", 10, 1, 400.0, 400.0, 0.0, designator="U3", attrs={"Designator": "U3", "Value": "LM358"})
    doc.components[comp.id] = comp
    # Channel B unused pins: 5=+IN, 6=-IN, 7=OUT (SOIC-8 style 50-mil pitch)
    pad_defs = [("5", 320.0, 350.0), ("6", 320.0, 400.0), ("7", 320.0, 450.0)]
    for pnum, px, py in pad_defs:
        pid = f"{comp.id}e{pnum}"
        doc.pads[pid] = PadPrimitive(
            id=pid, ticket=11, net_name="", layer_id=1, num=pnum,
            center_x=px, center_y=py, pad_angle=0.0,
            default_pad={"padType": "RECT", "width": 24.0, "height": 18.0},
        )
    patcher = SafeEpcb2Patcher(doc)

    # Dry-run must not mutate
    dry = apply_unused_opamp_voltage_follower(doc, patcher, designator="U3", out_pin="7", neg_in_pin="6", pos_in_pin="5", bias_net="VREF_2V5", dry_run=True)
    assert dry["dry_run"] is True and dry["applied"] is False
    assert dry["feedback_net"] == "OPAMP_BUF_U3_P7"
    assert patcher.pending_count == 0

    # Real apply
    res = apply_unused_opamp_voltage_follower(doc, patcher, designator="U3", out_pin="7", neg_in_pin="6", pos_in_pin="5", bias_net="VREF_2V5", dry_run=False)
    assert res["applied"] is True
    assert res["feedback_trace_routed"] is True
    assert len(res["added_line_ids"]) >= 1
    assert doc.pads[f"{comp.id}e7"].net_name == "OPAMP_BUF_U3_P7"
    assert doc.pads[f"{comp.id}e6"].net_name == "OPAMP_BUF_U3_P7"
    assert doc.pads[f"{comp.id}e5"].net_name == "VREF_2V5"
    assert patcher.pending_count >= 4


# ---------------------------------------------------------------------------
# Item #9: SMA / High-Speed Pad Antipad Auto-Cutout & Collision Safety
# ---------------------------------------------------------------------------

def test_antipad_cutout_capacitance_physics_and_foreign_trace_guard() -> None:
    doc = _make_blank_doc()
    _add_outline_segments(doc, [(0, 0), (1400, 0), (1400, 900), (0, 900), (0, 0)])
    # Solid L15 GND plane
    doc.pours["p_gnd"] = PourPrimitive(
        "p_gnd", 15, "GND", 15, "L15_GND", 0,
        [[20, 20, "L", 1380, 20, 1380, 880, 20, 880, 20, 20]],
    )
    # SMA1 clean oversized center pad (60x50 mil) + SMA2 obstructed by foreign signal trace on L15
    for idx, (des, cx, cy, net) in enumerate((("J_SMA1", 250.0, 450.0, "RF_ANT"), ("J_SMA2", 750.0, 450.0, "RF_AUX"))):
        cid = f"comp_sma_{idx}"
        doc.components[cid] = ComponentPrimitive(cid, 20 + idx, 1, cx, cy, 0.0, designator=des, attrs={"Designator": des, "DeviceName": "SMA-KWE"})
        pid = f"{cid}e1"
        doc.pads[pid] = PadPrimitive(
            id=pid, ticket=25 + idx, net_name=net, layer_id=1, num="1",
            center_x=cx, center_y=cy, pad_angle=0.0,
            default_pad={"padType": "RECT", "width": 60.0, "height": 50.0},
        )
    # Foreign non-GND trace running right through J_SMA2 center on L15!
    doc.lines["l_foreign_l15"] = LinePrimitive("l_foreign_l15", 30, "SPI_CLK", 15, 700.0, 450.0, 800.0, 450.0, 8.0)

    patcher = SafeEpcb2Patcher(doc)
    res = apply_antipad_cutouts(doc, patcher, antipad_clearance_mil=12.0, freq_ghz=2.45, dry_run=False)
    assert res["applied"] is True
    assert res["cutout_count"] == 1
    cut = res["cutouts"][0]
    assert cut["designator"] == "J_SMA1"
    assert cut["ref_layer"] == 15
    assert cut["c_after_pf"] < cut["c_before_pf"]
    assert cut["delta_c_pf"] > 0.15
    assert cut["return_loss_after_db"] > cut["return_loss_before_db"]
    assert cut["z_dip_reduction_ohm"] > 0.0
    # Verify PROHIBIT region only blocks COPPER & PLANE
    rg = doc.regions[cut["region_id"]]
    assert rg.layer_id == 15
    assert set(rg.prohibit_types) == {"COPPER", "PLANE"}
    # Verify J_SMA2 was safely skipped due to foreign trace collision!
    assert any(s["designator"] == "J_SMA2" and s["reason"] == "foreign_trace_collision_on_ref_layer" for s in res["skipped"])

    # Second run must be idempotent
    res2 = apply_antipad_cutouts(doc, patcher, antipad_clearance_mil=12.0, freq_ghz=2.45, dry_run=False)
    assert res2["cutout_count"] == 0
    assert any(s["designator"] == "J_SMA1" and s["reason"] == "already_has_antipad" for s in res2["skipped"])


# ---------------------------------------------------------------------------
# Item #10 & #11: Thermal Relief, Polarity Silkscreen & Exposed Thermal Pad Via Array
# ---------------------------------------------------------------------------

def test_smd_thermal_relief_divergence_and_exposed_pad_preservation() -> None:
    doc = _make_blank_doc()
    # Standalone SMD pad with DIRECT connectMode (must be upgraded to DIVERGENCE)
    small_pad_data = {
        "layerId": 1, "netName": "GND", "num": "1", "centerX": 200.0, "centerY": 200.0,
        "hole": None, "defaultPad": {"padType": "RECT", "width": 30.0, "height": 24.0},
        "connectMode": "DIRECT", "spokeSpace": None, "spokeWidth": None, "spokeAngle": None,
    }
    big_thermal_data = {
        "layerId": 1, "netName": "GND", "num": "EP", "centerX": 500.0, "centerY": 300.0,
        "hole": None, "defaultPad": {"padType": "RECT", "width": 120.0, "height": 120.0},
        "connectMode": "DIRECT", "spokeSpace": None, "spokeWidth": None, "spokeAngle": None,
    }
    doc.compacted_records[("PAD", "pad_smd_1")] = RawRecord("PCB", doc.doc_uuid, doc.client, "PAD", "pad_smd_1", 10, small_pad_data, 1)
    doc.compacted_records[("PAD", "pad_ep_1")] = RawRecord("PCB", doc.doc_uuid, doc.client, "PAD", "pad_ep_1", 11, big_thermal_data, 2)

    patcher = SafeEpcb2Patcher(doc)
    res = apply_smd_thermal_relief(doc, patcher, spoke_width_mil=10.0, spoke_space_mil=10.0, spoke_angle_deg=90, dry_run=False)
    assert res["applied"] is True
    assert res["connect_mode"] == "DIVERGENCE"
    assert res["standalone_pads_updated"] == 1
    assert res["skipped_exposed_thermal_pads"] == ["pad_ep_1"]
    assert res["board_copper_rule_updated"] is True

    # Verify V3 records updated to DIVERGENCE (NOT "THERMAL")
    assert doc.compacted_records[("PAD", "pad_smd_1")].data["connectMode"] == "DIVERGENCE"
    assert doc.compacted_records[("PAD", "pad_smd_1")].data["spokeWidth"] == 10.0
    assert doc.compacted_records[("PAD", "pad_ep_1")].data["connectMode"] == "DIRECT"
    rule_rec = doc.compacted_records[("RULE", '["RULE","COPPER","copperRegion"]')]
    assert rule_rec.data["ruleState"] is True
    assert rule_rec.data["ruleContext"]["sglPad"]["content"][0]["connType"] == "DIVERGENCE"


def test_polarity_silkscreen_string_records_on_concave_l_board() -> None:
    doc = _make_blank_doc()
    _add_outline_segments(doc, [(0, 0), (1000, 0), (1000, 450), (450, 450), (450, 1000), (0, 1000), (0, 0)])
    # Power jack J1 near bottom-left + UART header J2 near top-left
    j1 = ComponentPrimitive("c_j1", 10, 1, 140.0, 120.0, 0.0, designator="J1", attrs={"Designator": "J1", "DeviceName": "DC_JACK"})
    j2 = ComponentPrimitive("c_j2", 11, 1, 160.0, 760.0, 0.0, designator="J2", attrs={"Designator": "J2", "DeviceName": "HDR_4P"})
    doc.components[j1.id], doc.components[j2.id] = j1, j2
    for cid, pins in ((j1.id, [("1", "5V", 110, 120), ("2", "GND", 170, 120)]), (j2.id, [("1", "UART_TX", 120, 760), ("2", "UART_RX", 160, 760), ("3", "GND", 200, 760)])):
        doc.component_pin_nets[cid] = {pn: net for pn, net, _, _ in pins}
        for pn, net, px, py in pins:
            pid = f"{cid}e{pn}"
            doc.pads[pid] = PadPrimitive(pid, 15, net, 1, pn, float(px), float(py), 0.0, {"padType": "RECT", "width": 32.0, "height": 32.0})

    patcher = SafeEpcb2Patcher(doc)
    res = apply_interface_polarity_silkscreen(doc, patcher, dry_run=False)
    assert res["applied"] is True
    assert res["labels_added"] == 2
    texts = {lb["designator"]: lb["text"] for lb in res["labels"]}
    assert texts["J1"] == "+5V / GND"
    assert texts["J2"] == "UART"

    bpoly = build_board_outline_polygon(doc)
    assert bpoly is not None
    # Verify V3 record type is STRING (never TEXT) and strictly inside L-shaped outline
    string_recs = [r for (rt, _), r in doc.compacted_records.items() if rt == "STRING"]
    assert len(string_recs) == 2
    for sr in string_recs:
        assert sr.data["layerId"] == 3
        assert sr.data["origin"] == "LEFT_BOTTOM"
        assert bpoly.contains(Point(sr.data["x"], sr.data["y"]))
    assert any('"type":"STRING"' in ln for ln in patcher._pending_lines)
    assert not any('"type":"TEXT"' in ln for ln in patcher._pending_lines)

    # Idempotency check
    res2 = apply_interface_polarity_silkscreen(doc, patcher, dry_run=False)
    assert res2["labels_added"] == 0
    assert len(res2["skipped"]) == 2


def test_thermal_via_array_via_in_pad_for_exposed_pad_ic() -> None:
    doc = _make_blank_doc()
    _add_outline_segments(doc, [(0, 0), (1000, 0), (1000, 800), (0, 800), (0, 0)])
    doc.pours["gnd_l15"] = PourPrimitive("gnd_l15", 5, "GND", 15, "L15_GND", 0, [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]])
    u_qfn = ComponentPrimitive("c_u5", 10, 1, 500.0, 400.0, 0.0, designator="U5", attrs={"Designator": "U5", "DeviceName": "MP1584EN", "Package": "SOIC-8-EP"})
    doc.components[u_qfn.id] = u_qfn
    doc.component_pin_nets[u_qfn.id] = {"1": "12V", "2": "3V3", "9": "GND"}
    doc.pads[f"{u_qfn.id}e1"] = PadPrimitive(f"{u_qfn.id}e1", 11, "12V", 1, "1", 400.0, 400.0, 0.0, {"padType": "RECT", "width": 20.0, "height": 20.0})
    doc.pads[f"{u_qfn.id}e2"] = PadPrimitive(f"{u_qfn.id}e2", 11, "3V3", 1, "2", 600.0, 400.0, 0.0, {"padType": "RECT", "width": 20.0, "height": 20.0})
    ep_pad = PadPrimitive(f"{u_qfn.id}e9", 11, "GND", 1, "9", 500.0, 400.0, 0.0, {"padType": "RECT", "width": 140.0, "height": 140.0})
    doc.pads[ep_pad.id] = ep_pad

    patcher = SafeEpcb2Patcher(doc)
    res = apply_thermal_via_arrays(doc, patcher, target_designators=["U5"], via_pitch_mil=45.0, max_vias_per_ic=12, dry_run=False)
    assert res["applied"] is True
    assert res["total_vias_added"] >= 4
    in_pad = [v for v in res["targets"][0]["placed_vias"] if v["tier"] == "via_in_pad"]
    assert len(in_pad) >= 4
    ep_geom = pad_to_geometry(ep_pad)
    for pv in in_pad:
        assert ep_geom.contains(Point(pv["x_mil"], pv["y_mil"]))


# ---------------------------------------------------------------------------
# Unified HITL Entrypoint `#42 apply_dfm_and_thermal_fix` End-to-End Tests
# ---------------------------------------------------------------------------

def test_apply_dfm_and_thermal_fix_hitl_dry_run_and_confirmed_real_case(tmp_path: Path) -> None:
    src_copy = tmp_path / "full_board_reshape_4layer"
    shutil.copytree(RESHAPE_CASE, src_copy)
    src_pcb = src_copy / "pcb" / "PCB1.epcb2"
    orig_bytes = src_pcb.read_bytes()

    # 1. STRICT HITL GATE: confirmed=False MUST return CONFIRMATION_REQUIRED with 0 writes
    dry = apply_dfm_and_thermal_fix(src_copy, target_designators=["U2"], confirmed=False)
    assert dry["ok"] is True
    assert dry["status"] == "CONFIRMATION_REQUIRED"
    assert dry["confirmed"] is False
    assert dry["writes_performed"] == 0
    assert "confirmed=True" in dry["hint"]
    assert dry["estimated_deltas"]["thermal_vias_to_add"] >= 4
    assert dry["estimated_deltas"]["projected_after_peak_tj_c"] < dry["estimated_deltas"]["before_peak_tj_c"]
    assert dry["estimated_deltas"]["thermal_relief_rule_update"] is True
    assert dry["estimated_deltas"]["silkscreen_labels_to_add"] >= 2
    assert src_pcb.read_bytes() == orig_bytes  # Source project completely untouched!

    # 2. CONFIRMED EXECUTION into isolated out_dir
    out_dir = tmp_path / "fixed_out"
    applied = apply_dfm_and_thermal_fix(
        src_copy,
        actions=["thermal_vias", "thermal_relief", "polarity_silkscreen", "virtual_gnd_dummy_load", "power_input_protection"],
        target_designators=["U2"],
        out_dir=out_dir,
        confirmed=True,
        run_self_heal=True,
        run_lceda_validation=False,
    )
    assert applied["ok"] is True
    assert applied["status"] == "APPLIED"
    assert applied["confirmed"] is True
    assert src_pcb.read_bytes() == orig_bytes  # Source project STILL untouched!

    # Verify U2 thermal improvement from real closed-loop thermal_mcad.py audit
    tv = applied["results"]["thermal_vias"]
    assert tv["total_vias_added"] >= 6
    u2_res = tv["targets"][0]
    assert u2_res["designator"] == "U2"
    assert u2_res["after_theta_ja"] < u2_res["before_theta_ja"]
    assert u2_res["after_tj_c"] < u2_res["before_tj_c"]
    assert applied["after_thermal_peak_tj_c"] < applied["before_thermal_peak_tj_c"]
    assert applied["delta_peak_tj_c"] < -15.0

    # Re-parse output .epcb2 from disk and verify every artifact persisted cleanly
    out_epcb2 = Path(applied["output_epcb2"])
    assert out_epcb2.is_file()
    reloaded = parse_epcb2(out_epcb2)
    reloaded_thermal = audit_board_thermals(reloaded)
    u2_prof = next(p for p in reloaded_thermal.profiles if p.designator == "U2")
    assert u2_prof.thermal_via_count >= 7
    assert u2_prof.tj_c < 100.0  # Brought out of WARNING zone!

    # Verify DIVERGENCE copperRegion rule persisted in output .epcb2
    rule_key = ("RULE", json.dumps(["RULE", "COPPER", "copperRegion"], separators=(",", ":")))
    assert rule_key in reloaded.compacted_records
    rule_data = reloaded.compacted_records[rule_key].data
    assert rule_data["ruleState"] is True
    assert rule_data["ruleContext"]["sglPad"]["content"][0]["connType"] == "DIVERGENCE"

    # Verify polarity/function STRING silkscreen labels persisted in output .epcb2
    strings = [r.data for (rt, _), r in reloaded.compacted_records.items() if rt == "STRING" and isinstance(r.data, dict)]
    label_texts = {str(s.get("text") or "") for s in strings}
    assert "+12V / GND" in label_texts
    assert "ANT" in label_texts

    # Verify declarative analog quick-patch subcircuit specs were included
    assert len(applied["subcircuit_specs"]) == 2

    # Verify dual-column before-vs-after SVG HTML report exists & renders both panels
    report_html = Path(applied["report_html"])
    assert report_html.is_file() and report_html.name == "report_dfm_thermal_fix.html"
    html_text = report_html.read_text(encoding="utf-8")
    assert html_text.count("<svg ") == 2
    assert "U2" in html_text
    assert "+12V / GND" in html_text
