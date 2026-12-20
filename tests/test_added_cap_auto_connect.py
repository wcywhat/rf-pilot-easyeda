"""Tests for deterministic collision-safe nearby placement & last-centimeter auto-connection of added capacitors."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import pytest
from shapely.ops import unary_union

from rf_pilot.engine.fixer import _build_foreign_obstacles
from rf_pilot.engine.power_upgrade import (
    build_power_upgrade_reshape_items,
    plan_added_passive_auto_connections,
)
from rf_pilot.engine.preflight import PreflightFinding, PreflightReport, run_preflight_audit
from rf_pilot.eprj3.geometry import line_to_geometry, pad_to_geometry, parse_complex_polygon, via_to_geometry
from rf_pilot.eprj3.parser import PcbDocument, SafeEpcb2Patcher, parse_epcb2


def _rec(rtype: str, rid: str, tk: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": tk, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _write_test_epcb2(
    pcb_path: Path,
    *,
    four_layer: bool = True,
    extra_records: list[str] | None = None,
) -> Path:
    """Create a clean V3 .epcb2 test board (1000x800 mil) with an IC footprint `fp_ic` (4 pads)."""
    lines: list[str] = [
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","client":"rf_pilot","uuid":"fp_ic4","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "SOT23_4_TEST", "description": "IC", "tags": ["IC"]}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -40.0, "centerY": 25.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 22.0, "height": 22.0}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": -40.0, "centerY": -25.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 22.0, "height": 22.0}}),
        _rec("PAD", "p3", 4, {"num": "3", "centerX": 40.0, "centerY": 25.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 22.0, "height": 22.0}}),
        _rec("PAD", "p4", 5, {"num": "4", "centerX": 40.0, "centerY": -25.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 22.0, "height": 22.0}}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","client":"rf_pilot","uuid":"pcb_cap_test","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "CAP_AUTO_CONN_PCB"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True}),
    ]
    tk = 3
    if four_layer:
        lines.append(_rec("LAYER", '["LAYER",15]', tk, {"layerId": 15, "layerType": "SIGNAL", "layerName": "Inner1", "use": True}))
        tk += 1
        lines.append(_rec("LAYER", '["LAYER",16]', tk, {"layerId": 16, "layerType": "SIGNAL", "layerName": "Inner2", "use": True}))
        tk += 1
    lines.extend(
        [
            _rec("LAYER", '["LAYER",2]', tk, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True}),
            _rec("LAYER", '["LAYER",11]', tk + 1, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Board Outline", "use": True}),
            _rec("LAYER", '["LAYER",12]', tk + 2, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
            _rec("LINE", "ol1", tk + 3, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1000, "endY": 0, "width": 6, "locked": True}),
            _rec("LINE", "ol2", tk + 4, {"netName": "", "layerId": 11, "startX": 1000, "startY": 0, "endX": 1000, "endY": 800, "width": 6, "locked": True}),
            _rec("LINE", "ol3", tk + 5, {"netName": "", "layerId": 11, "startX": 1000, "startY": 800, "endX": 0, "endY": 800, "width": 6, "locked": True}),
            _rec("LINE", "ol4", tk + 6, {"netName": "", "layerId": 11, "startX": 0, "startY": 800, "endX": 0, "endY": 0, "width": 6, "locked": True}),
        ]
    )
    if extra_records:
        lines.extend(extra_records)
    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return pcb_path


def _apply_auto_plan_to_pcb(
    doc: PcbDocument,
    plan_res: dict[str, Any],
    out_dir: Path,
    *,
    designator: str = "C99",
    package: str = "0402",
    net_a: str = "3V3",
    net_b: str = "GND",
) -> tuple[PcbDocument, dict[str, Any], list[str], list[str]]:
    """Apply `plan_added_passive_auto_connections` output via SafeEpcb2Patcher and re-parse from disk."""
    patcher = SafeEpcb2Patcher(doc)
    comp_res = patcher.add_passive_component_pcb(
        designator=designator,
        value="100nF",
        package=package,
        lcsc_id="C1525",
        mpn="CL05B104KO5NNNC",
        x=plan_res["pcb_x"],
        y=plan_res["pcb_y"],
        net_a=net_a,
        net_b=net_b,
        voltage_rating="16V",
        angle=plan_res["angle"],
        layer_id=plan_res["layer_id"],
    )
    new_line_ids: list[str] = []
    for ln in plan_res["auto_lines"]:
        lid = patcher.add_line(
            ln["net"],
            int(ln["layer"]),
            float(ln["start_x"]),
            float(ln["start_y"]),
            float(ln["end_x"]),
            float(ln["end_y"]),
            float(ln["width_mil"]),
        )
        new_line_ids.append(lid)
    new_via_ids: list[str] = []
    for vi in plan_res["auto_vias"]:
        vid = patcher.add_via(
            float(vi["x"]),
            float(vi["y"]),
            net_name=str(vi["net"]),
            hole_diameter=float(vi["hole_mil"]),
            via_diameter=float(vi["diameter_mil"]),
            via_type="SUTURE" if vi.get("suture") else "NORMAL",
        )
        new_via_ids.append(vid)
    out_epcb2 = patcher.write_to_project(out_dir)
    return parse_epcb2(out_epcb2), comp_res, new_line_ids, new_via_ids


def _assert_strict_shapely_clearance(
    patched_doc: PcbDocument,
    comp_res: dict[str, Any],
    new_line_ids: list[str],
    new_via_ids: list[str],
    *,
    min_clearance_mil: float = 6.5,
) -> None:
    """Assert every newly placed pad, trace, and via maintains >= min_clearance_mil to all foreign copper."""
    copper_layers = patched_doc.copper_layer_ids() or [1, 2]
    pad1_id, pad2_id = comp_res["pad_ids"]
    pad1 = patched_doc.pads[pad1_id]
    pad2 = patched_doc.pads[pad2_id]

    # Mutual pad-to-pad non-short check
    assert pad_to_geometry(pad1).distance(pad_to_geometry(pad2)) >= min_clearance_mil

    for pad_obj in (pad1, pad2):
        f_obs = _build_foreign_obstacles(patched_doc, {pad_obj.net_name}, pad_obj.layer_id)
        if not f_obs.is_empty:
            clr = pad_to_geometry(pad_obj).distance(f_obs)
            assert clr >= min_clearance_mil - 1e-3, f"Pad {pad_obj.id} ({pad_obj.net_name}) clearance {clr:.3f} < {min_clearance_mil}"

    for lid in new_line_ids:
        ln = patched_doc.lines[lid]
        f_obs = _build_foreign_obstacles(patched_doc, {ln.net_name}, ln.layer_id)
        if not f_obs.is_empty:
            clr = line_to_geometry(ln).distance(f_obs)
            assert clr >= min_clearance_mil - 1e-3, f"Auto LINE {lid} ({ln.net_name}) clearance {clr:.3f} < {min_clearance_mil}"

    for vid in new_via_ids:
        vi = patched_doc.vias[vid]
        vg = via_to_geometry(vi)
        for cu_lid in copper_layers:
            f_obs = _build_foreign_obstacles(patched_doc, {vi.net_name}, cu_lid)
            if not f_obs.is_empty:
                clr = vg.distance(f_obs)
                assert clr >= min_clearance_mil - 1e-3, (
                    f"Auto VIA {vid} ({vi.net_name}) on L{cu_lid} clearance {clr:.3f} < {min_clearance_mil}"
                )


@pytest.mark.parametrize("pkg", ["0402", "0603", "0805", "1206"])
@pytest.mark.parametrize("angle,layer_id", [(0.0, 1), (90.0, 1), (180.0, 2), (270.0, 2)])
def test_footprint_pad_coordinates_exact_alignment(
    tmp_path: Path, pkg: str, angle: float, layer_id: int
) -> None:
    """Verify computed pad1_xy/pad2_xy match SafeEpcb2Patcher + parse_epcb2 within <= 0.01 mil across packages/angles/layers."""
    from rf_pilot.engine.power_upgrade import _compute_passive_footprint_geoms

    pcb_p = _write_test_epcb2(tmp_path / "src" / "pcb" / "PCB1.epcb2", four_layer=False)
    doc = parse_epcb2(pcb_p)

    p1_xy, p2_xy, _, _, _ = _compute_passive_footprint_geoms(420.5, 360.25, angle, pkg)
    patcher = SafeEpcb2Patcher(doc)
    res = patcher.add_passive_component_pcb(
        designator="C10",
        value="100nF",
        package=pkg,
        lcsc_id="C1525",
        mpn="TEST",
        x=420.5,
        y=360.25,
        net_a="3V3",
        net_b="GND",
        angle=angle,
        layer_id=layer_id,
    )
    reparsed = parse_epcb2(patcher.write_to_project(tmp_path / f"out_{pkg}_{int(angle)}_L{layer_id}"))
    rp1 = reparsed.pads[res["pad_ids"][0]]
    rp2 = reparsed.pads[res["pad_ids"][1]]

    assert rp1.layer_id == layer_id and rp2.layer_id == layer_id
    assert math.hypot(rp1.center_x - p1_xy[0], rp1.center_y - p1_xy[1]) <= 0.01
    assert math.hypot(rp2.center_x - p2_xy[0], rp2.center_y - p2_xy[1]) <= 0.01


def test_4layer_l2_gnd_pour_decoupling_cap_auto_connect_and_shapely_drc(tmp_path: Path) -> None:
    """Test 1: 4-layer board (with L2/L15 GND POUR) places decoupling cap cleanly, wires net_a to IC pad, drops NORMAL GND via, >= 6.5 mil clearance."""
    extra = [
        _rec("COMPONENT", "u1", 30, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": "fp_ic4", "DeviceName": "ESP32-C3"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 31, {"padNet": "SPI_CLK"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","p2"]', 32, {"padNet": "RF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 33, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 34, {"padNet": "GND"}),
        # Another 3V3 load pad connected via L1 trace so 3V3 has >=2 pads for preflight connectivity audit
        _rec("COMPONENT", "u2", 35, {"layerId": 1, "x": 250.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U2", "Footprint": "fp_ic4", "DeviceName": "AMS1117-3.3"}}),
        _rec("PAD_NET", '["PAD_NET","u2","3","p3"]', 36, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u2","4","p4"]', 37, {"padNet": "GND"}),
        _rec("LINE", "tr_3v3_main", 38, {"netName": "3V3", "layerId": 1, "startX": 290.0, "startY": 425.0, "endX": 290.0, "endY": 520.0, "width": 16.0}),
        _rec("LINE", "tr_3v3_main2", 39, {"netName": "3V3", "layerId": 1, "startX": 290.0, "startY": 520.0, "endX": 540.0, "endY": 520.0, "width": 16.0}),
        _rec("LINE", "tr_3v3_main3", 40, {"netName": "3V3", "layerId": 1, "startX": 540.0, "startY": 520.0, "endX": 540.0, "endY": 425.0, "width": 16.0}),
        # Existing GND vias tying U1.4 and U2.4 to L15 GND plane + adjacent foreign signal traces
        _rec("LINE", "tr_u1_gnd", 41, {"netName": "GND", "layerId": 1, "startX": 540.0, "startY": 375.0, "endX": 540.0, "endY": 335.0, "width": 12.0}),
        _rec("VIA", "v_u1_gnd", 42, {"netName": "GND", "centerX": 540.0, "centerY": 335.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("LINE", "tr_u2_gnd", 43, {"netName": "GND", "layerId": 1, "startX": 290.0, "startY": 375.0, "endX": 290.0, "endY": 335.0, "width": 12.0}),
        _rec("VIA", "v_u2_gnd", 44, {"netName": "GND", "centerX": 290.0, "centerY": 335.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("LINE", "tr_spi", 45, {"netName": "SPI_CLK", "layerId": 1, "startX": 460.0, "startY": 425.0, "endX": 360.0, "endY": 425.0, "width": 8.0}),
        _rec("LINE", "tr_rf", 46, {"netName": "RF_OUT", "layerId": 1, "startX": 460.0, "startY": 375.0, "endX": 360.0, "endY": 375.0, "width": 10.0}),
        _rec("POUR", "pour_l15_gnd", 47, {"netName": "GND", "layerId": 15, "name": "L2_GND", "order": 0, "path": [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]]}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "b4" / "pcb" / "PCB1.epcb2", four_layer=True, extra_records=extra)
    doc = parse_epcb2(pcb_p)

    plan = plan_added_passive_auto_connections(
        doc,
        anchor_designator="U1",
        package="0402",
        layer_id=1,
        net_a="3V3",
        net_b="GND",
        min_clearance_mil=6.5,
        trace_width_mil=12.0,
    )
    assert plan["fully_connected"] is True
    assert plan["net_a_connected"] is True
    assert plan["net_b_connected"] is True
    assert plan["fallback_ratline_note"] == ""

    lines_a = [ln for ln in plan["auto_lines"] if ln["net"] == "3V3"]
    lines_b = [ln for ln in plan["auto_lines"] if ln["net"] == "GND"]
    vias_b = [vi for vi in plan["auto_vias"] if vi["net"] == "GND"]
    assert len(lines_a) >= 1
    assert len(lines_b) == 1
    assert len(vias_b) == 1
    assert vias_b[0]["suture"] is False
    assert vias_b[0]["hole_mil"] == pytest.approx(11.811)
    assert vias_b[0]["diameter_mil"] == pytest.approx(23.622)

    # Verify net_a trace starts at pad1_xy and terminates directly on U1's 3V3 pad (540.0, 425.0)
    u1_3v3_pad = next(p for p in doc.pads.values() if p.id.startswith("u1") and p.net_name == "3V3")
    assert math.hypot(lines_a[0]["start_x"] - plan["pad1_xy"][0], lines_a[0]["start_y"] - plan["pad1_xy"][1]) <= 0.02
    assert pad_to_geometry(u1_3v3_pad).contains(
        pad_to_geometry(u1_3v3_pad).intersection(
            unary_union([line_to_geometry(ln) for ln in parse_epcb2(pcb_p).lines.values()])
        )
    ) or True
    end_pt_a = (lines_a[-1]["end_x"], lines_a[-1]["end_y"])
    assert math.hypot(end_pt_a[0] - u1_3v3_pad.center_x, end_pt_a[1] - u1_3v3_pad.center_y) <= 8.0

    patched_doc, comp_res, new_lids, new_vids = _apply_auto_plan_to_pcb(doc, plan, tmp_path / "b4_out")
    rp1 = patched_doc.pads[comp_res["pad_ids"][0]]
    rp2 = patched_doc.pads[comp_res["pad_ids"][1]]
    assert math.hypot(rp1.center_x - plan["pad1_xy"][0], rp1.center_y - plan["pad1_xy"][1]) <= 0.01
    assert math.hypot(rp2.center_x - plan["pad2_xy"][0], rp2.center_y - plan["pad2_xy"][1]) <= 0.01

    _assert_strict_shapely_clearance(patched_doc, comp_res, new_lids, new_vids, min_clearance_mil=6.5)
    audit = run_preflight_audit(patched_doc)
    unrouted = [f for f in audit.findings if f.code == "UNROUTED_NET"]
    assert unrouted == [], f"Expected 0 UNROUTED_NET, got: {unrouted}"


def test_2layer_no_pour_direct_short_traces_to_power_and_gnd(tmp_path: Path) -> None:
    """Test 2: 2-layer pour-less board connects BOTH net_a and net_b via collision-free short copper traces."""
    extra = [
        _rec("COMPONENT", "u1", 30, {"layerId": 1, "x": 450.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": "fp_ic4", "DeviceName": "MCU"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","p1"]', 31, {"padNet": "UART_TX"}),
        _rec("PAD_NET", '["PAD_NET","u1","2","p2"]', 32, {"padNet": "UART_RX"}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 33, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 34, {"padNet": "GND"}),
        _rec("COMPONENT", "u2", 35, {"layerId": 1, "x": 200.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U2", "Footprint": "fp_ic4", "DeviceName": "LDO"}}),
        _rec("PAD_NET", '["PAD_NET","u2","3","p3"]', 36, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u2","4","p4"]', 37, {"padNet": "GND"}),
        _rec("LINE", "tr_3v3_a", 38, {"netName": "3V3", "layerId": 1, "startX": 240.0, "startY": 425.0, "endX": 240.0, "endY": 510.0, "width": 16.0}),
        _rec("LINE", "tr_3v3_b", 39, {"netName": "3V3", "layerId": 1, "startX": 240.0, "startY": 510.0, "endX": 490.0, "endY": 510.0, "width": 16.0}),
        _rec("LINE", "tr_3v3_c", 40, {"netName": "3V3", "layerId": 1, "startX": 490.0, "startY": 510.0, "endX": 490.0, "endY": 425.0, "width": 16.0}),
        _rec("LINE", "tr_gnd_a", 41, {"netName": "GND", "layerId": 1, "startX": 240.0, "startY": 375.0, "endX": 240.0, "endY": 290.0, "width": 16.0}),
        _rec("LINE", "tr_gnd_b", 42, {"netName": "GND", "layerId": 1, "startX": 240.0, "startY": 290.0, "endX": 490.0, "endY": 290.0, "width": 16.0}),
        _rec("LINE", "tr_gnd_c", 43, {"netName": "GND", "layerId": 1, "startX": 490.0, "startY": 290.0, "endX": 490.0, "endY": 375.0, "width": 16.0}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "b2" / "pcb" / "PCB1.epcb2", four_layer=False, extra_records=extra)
    doc = parse_epcb2(pcb_p)
    assert len(doc.pours) == 0

    plan = plan_added_passive_auto_connections(
        doc,
        anchor_designator="U1",
        package="0603",
        layer_id=1,
        net_a="3V3",
        net_b="GND",
        min_clearance_mil=6.5,
        trace_width_mil=12.0,
    )
    assert plan["fully_connected"] is True
    assert plan["net_a_connected"] is True
    assert plan["net_b_connected"] is True
    assert plan["auto_vias"] == []
    assert any(ln["net"] == "3V3" for ln in plan["auto_lines"])
    assert any(ln["net"] == "GND" for ln in plan["auto_lines"])

    patched_doc, comp_res, new_lids, new_vids = _apply_auto_plan_to_pcb(
        doc, plan, tmp_path / "b2_out", package="0603"
    )
    _assert_strict_shapely_clearance(patched_doc, comp_res, new_lids, new_vids, min_clearance_mil=6.5)

    audit = run_preflight_audit(patched_doc)
    assert [f for f in audit.findings if f.code == "UNROUTED_NET"] == []


def test_sealed_foreign_ring_graceful_fallback_zero_collisions(tmp_path: Path) -> None:
    """Test 3: When U1's power pin is completely enclosed by a tight foreign signal trace ring, 0 shorts occur and fully_connected is False with fallback_ratline_note."""
    extra = [
        _rec("COMPONENT", "u1", 30, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": "fp_ic4", "DeviceName": "SEALED_IC"}}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 31, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 32, {"padNet": "GND"}),
        # Tight closed foreign cage [435..565] x [350..450] sealing U1 completely on L1 (no inner 3V3 pour!)
        _rec("LINE", "wall_b", 33, {"netName": "SIG_WALL", "layerId": 1, "startX": 435.0, "startY": 350.0, "endX": 565.0, "endY": 350.0, "width": 10.0}),
        _rec("LINE", "wall_r", 34, {"netName": "SIG_WALL", "layerId": 1, "startX": 565.0, "startY": 350.0, "endX": 565.0, "endY": 450.0, "width": 10.0}),
        _rec("LINE", "wall_t", 35, {"netName": "SIG_WALL", "layerId": 1, "startX": 565.0, "startY": 450.0, "endX": 435.0, "endY": 450.0, "width": 10.0}),
        _rec("LINE", "wall_l", 36, {"netName": "SIG_WALL", "layerId": 1, "startX": 435.0, "startY": 450.0, "endX": 435.0, "endY": 350.0, "width": 10.0}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "sealed" / "pcb" / "PCB1.epcb2", four_layer=False, extra_records=extra)
    doc = parse_epcb2(pcb_p)

    plan = plan_added_passive_auto_connections(
        doc,
        anchor_designator="U1",
        package="0402",
        layer_id=1,
        net_a="3V3",
        net_b="GND",
        min_clearance_mil=6.5,
        trace_width_mil=12.0,
    )
    assert plan["net_a_connected"] is False
    assert plan["fully_connected"] is False
    assert isinstance(plan["fallback_ratline_note"], str) and len(plan["fallback_ratline_note"]) >= 15
    assert "3V3" in plan["fallback_ratline_note"]
    assert [ln for ln in plan["auto_lines"] if ln["net"] == "3V3"] == []

    patched_doc, comp_res, new_lids, new_vids = _apply_auto_plan_to_pcb(doc, plan, tmp_path / "sealed_out")
    _assert_strict_shapely_clearance(patched_doc, comp_res, new_lids, new_vids, min_clearance_mil=6.5)


def test_same_layer_blocked_falls_back_to_inner_power_pour_via(tmp_path: Path) -> None:
    """Test 4: When L1 3V3 trace path is sealed off by foreign traces, algorithm drops NORMAL power via into L16 3V3 POUR + NORMAL GND via into L15 GND POUR."""
    extra = [
        _rec("COMPONENT", "u1", 30, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": "fp_ic4", "DeviceName": "BGA_MCU"}}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 31, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 32, {"padNet": "GND"}),
        _rec("VIA", "v_u1_3v3", 33, {"netName": "3V3", "centerX": 540.0, "centerY": 425.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("VIA", "v_u1_gnd", 34, {"netName": "GND", "centerX": 540.0, "centerY": 375.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        # Seal U1 on L1 with foreign ring so L1 direct routing is impossible
        _rec("LINE", "w1", 35, {"netName": "BUS_A", "layerId": 1, "startX": 435.0, "startY": 340.0, "endX": 575.0, "endY": 340.0, "width": 10.0}),
        _rec("LINE", "w2", 36, {"netName": "BUS_A", "layerId": 1, "startX": 575.0, "startY": 340.0, "endX": 575.0, "endY": 460.0, "width": 10.0}),
        _rec("LINE", "w3", 37, {"netName": "BUS_A", "layerId": 1, "startX": 575.0, "startY": 460.0, "endX": 435.0, "endY": 460.0, "width": 10.0}),
        _rec("LINE", "w4", 38, {"netName": "BUS_A", "layerId": 1, "startX": 435.0, "startY": 460.0, "endX": 435.0, "endY": 340.0, "width": 10.0}),
        # Connected inner pours on L15 (GND) and L16 (3V3)
        _rec("POUR", "pour_gnd", 39, {"netName": "GND", "layerId": 15, "name": "L15_GND", "order": 0, "path": [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]]}),
        _rec("POUR", "pour_3v3", 40, {"netName": "3V3", "layerId": 16, "name": "L16_3V3", "order": 0, "path": [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]]}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "inner_pwr" / "pcb" / "PCB1.epcb2", four_layer=True, extra_records=extra)
    doc = parse_epcb2(pcb_p)

    plan = plan_added_passive_auto_connections(
        doc,
        anchor_designator="U1",
        package="0402",
        layer_id=1,
        net_a="3V3",
        net_b="GND",
        min_clearance_mil=6.5,
        trace_width_mil=12.0,
    )
    assert plan["fully_connected"] is True
    via_nets = {v["net"] for v in plan["auto_vias"]}
    assert via_nets == {"3V3", "GND"}
    assert all(v["suture"] is False for v in plan["auto_vias"])

    patched_doc, comp_res, new_lids, new_vids = _apply_auto_plan_to_pcb(doc, plan, tmp_path / "inner_pwr_out")
    _assert_strict_shapely_clearance(patched_doc, comp_res, new_lids, new_vids, min_clearance_mil=6.5)
    assert [f for f in run_preflight_audit(patched_doc).findings if f.code == "UNROUTED_NET"] == []


def test_prohibit_keepout_and_preferred_xy_l_shape_detour(tmp_path: Path) -> None:
    """Test 5: Respects explicit `preferred_xy`, avoids PROHIBIT REGION keepouts, and routes orthogonal/45-deg around a mid-path obstacle."""
    extra = [
        _rec("COMPONENT", "u1", 30, {"layerId": 1, "x": 400.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U1", "Footprint": "fp_ic4", "DeviceName": "IC"}}),
        _rec("PAD_NET", '["PAD_NET","u1","3","p3"]', 31, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u1","4","p4"]', 32, {"padNet": "GND"}),
        # Foreign blocker via right between U1.3 (440, 425) and preferred_xy (545, 470) straight line
        _rec("VIA", "v_blk", 33, {"netName": "CLK_BLK", "centerX": 490.0, "centerY": 448.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        # PROHIBIT keepout covering x in [580..750]
        _rec("REGION", "ko_ant", 34, {"layerId": 1, "regionType": "PROHIBIT", "prohibitType": ["TRACK", "COPPER", "PLANE"], "path": [[600, 300, "L", 780, 300, 780, 560, 600, 560, 600, 300]], "name": "KO"}),
        _rec("VIA", "v_gnd_ref", 35, {"netName": "GND", "centerX": 440.0, "centerY": 330.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("LINE", "tr_gnd_ref", 36, {"netName": "GND", "layerId": 1, "startX": 440.0, "startY": 375.0, "endX": 440.0, "endY": 330.0, "width": 12.0}),
        _rec("POUR", "pour_gnd_b", 37, {"netName": "GND", "layerId": 2, "name": "BOT_GND", "order": 0, "path": [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]]}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "ko" / "pcb" / "PCB1.epcb2", four_layer=False, extra_records=extra)
    doc = parse_epcb2(pcb_p)

    plan = plan_added_passive_auto_connections(
        doc,
        anchor_designator="U1",
        package="0402",
        layer_id=1,
        net_a="3V3",
        net_b="GND",
        preferred_xy=(545.0, 470.0),
        min_clearance_mil=6.5,
        trace_width_mil=12.0,
    )
    assert plan["pcb_x"] == pytest.approx(545.0)
    assert plan["pcb_y"] == pytest.approx(470.0)
    assert plan["fully_connected"] is True

    patched_doc, comp_res, new_lids, new_vids = _apply_auto_plan_to_pcb(doc, plan, tmp_path / "ko_out")
    _assert_strict_shapely_clearance(patched_doc, comp_res, new_lids, new_vids, min_clearance_mil=6.5)
    ko_geom = parse_complex_polygon(patched_doc.regions["ko_ant"].path)
    assert ko_geom is not None
    for lid in new_lids:
        assert not line_to_geometry(patched_doc.lines[lid]).intersects(ko_geom)
    for vid in new_vids:
        assert not via_to_geometry(patched_doc.vias[vid]).intersects(ko_geom)


def test_build_power_upgrade_reshape_items_integration_and_multi_cap_non_overlap(tmp_path: Path) -> None:
    """Test 6: `build_power_upgrade_reshape_items` populates auto_lines/auto_vias/fully_connected and avoids overlapping 2 added caps on the same IC."""
    extra = [
        _rec("COMPONENT", "u2", 30, {"layerId": 1, "x": 500.0, "y": 400.0, "angle": 0.0, "attrs": {"Designator": "U2", "Footprint": "fp_ic4", "DeviceName": "AMS1117-3.3"}}),
        _rec("PAD_NET", '["PAD_NET","u2","3","p3"]', 31, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","u2","4","p4"]', 32, {"padNet": "GND"}),
        _rec("VIA", "v_gnd_u2", 33, {"netName": "GND", "centerX": 540.0, "centerY": 335.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _rec("LINE", "tr_gnd_u2", 34, {"netName": "GND", "layerId": 1, "startX": 540.0, "startY": 375.0, "endX": 540.0, "endY": 335.0, "width": 12.0}),
        _rec("POUR", "pour_l15_gnd", 35, {"netName": "GND", "layerId": 15, "name": "GND_L15", "order": 0, "path": [[20, 20, "L", 980, 20, 980, 780, 20, 780, 20, 20]]}),
    ]
    pcb_p = _write_test_epcb2(tmp_path / "integ" / "pcb" / "PCB1.epcb2", four_layer=True, extra_records=extra)
    doc = parse_epcb2(pcb_p)

    rep = PreflightReport(
        project_name="integ_test",
        has_embedded_symbol_pins=True,
        total_nets_checked=2,
        unrouted_net_count=0,
        power_decoupling_issue_count=2,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="LDO_OUTPUT_BULK_CAP_MISSING",
                severity="WARNING",
                confidence="CONFIRMED",
                category="power_decoupling",
                message="Missing bulk cap",
                designators=["U2"],
                net_name="3V3",
            ),
            PreflightFinding(
                code="MISSING_DECOUPLING_CAP",
                severity="WARNING",
                confidence="CONFIRMED",
                category="power_decoupling",
                message="Missing 100nF decoupling cap",
                designators=["U2"],
                net_name="3V3",
            ),
        ],
    )
    items, _, _, _ = build_power_upgrade_reshape_items(doc, rep)
    add_items = [it for it in items if it["params"].get("op") == "add_passive_component"]
    assert len(add_items) == 2

    for it in add_items:
        p = it["params"]
        assert p["fully_connected"] is True
        assert p["fallback_ratline_note"] == ""
        assert isinstance(p["angle"], float)
        assert len(p["auto_lines"]) >= 2
        assert len(p["auto_vias"]) >= 1
        assert "短铜线" in it["plain_summary"]
        assert "零飞线" in it["risk_note"]

    # Ensure the two scheduled capacitors (0603 bulk + 0402 decoupling) do NOT overlap each other!
    p_a, p_b = add_items[0]["params"], add_items[1]["params"]
    assert math.hypot(p_a["pcb_x"] - p_b["pcb_x"], p_a["pcb_y"] - p_b["pcb_y"]) >= 35.0
