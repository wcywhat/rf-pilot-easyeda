"""v4.5 Phase B3 — pre-route corridor budget, inner-plane antipad web budget, and pad-adjacent fanout via gate."""

from __future__ import annotations

import json
import math
from pathlib import Path

from rf_pilot.eprj3.geometry import pad_to_geometry
from rf_pilot.eprj3.parser import find_epcb2_files, pad_belongs_to_comp_id, parse_epcb2
from rf_pilot.engine.channel_fanout_gate import (
    audit_bga_plane_web_budget,
    compute_channel_width_budget,
    find_nearest_legal_fanout_via,
    validate_fanout_via_gate,
)
from test_v45_phase_a_executors import _fmt, _write_synthetic_board

_INNER_LAYERS = [
    _fmt("LAYER", '["LAYER",15]', 800, {"layerId": 15, "layerType": "INNER", "layerName": "Inner1", "use": True}),
    _fmt("LAYER", '["LAYER",16]', 801, {"layerId": 16, "layerType": "INNER", "layerName": "Inner2", "use": True}),
]


def _via(rid: str, tk: int, net: str, x: float, y: float, hole: float = 11.811, dia: float = 19.685) -> str:
    return _fmt("VIA", rid, tk, {"netName": net, "centerX": x, "centerY": y, "holeDiameter": hole, "viaDiameter": dia, "viaType": "NORMAL"})


def _pad(doc, des: str, pin: str):
    comp = next(c for c in doc.components.values() if c.designator == des)
    return next(p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and str(p.num) == pin)


def test_corridor_capacity_one_trace_fits_two_do_not(tmp_path: Path) -> None:
    walls = [
        _fmt("LINE", "w_lo", 900, {"netName": "FOREIGN_A", "layerId": 1, "startX": 200.0, "startY": 1185.0, "endX": 900.0, "endY": 1185.0, "width": 10.0}),
        _fmt("LINE", "w_hi", 901, {"netName": "FOREIGN_B", "layerId": 1, "startX": 200.0, "startY": 1215.0, "endX": 900.0, "endY": 1215.0, "width": 10.0}),
    ]
    doc = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "ch", include_gnd_pours=False, extra_pcb_records=walls))[0])
    one = compute_channel_width_budget(doc, (300.0, 1200.0), (800.0, 1200.0), layer_id=1, trace_width_mil=6.0, clearance_mil=6.0, trace_count=1)
    two = compute_channel_width_budget(doc, (300.0, 1200.0), (800.0, 1200.0), layer_id=1, trace_width_mil=6.0, clearance_mil=6.0, trace_count=2)
    assert abs(one["min_clear_mil"] - 20.0) < 1.0
    assert one["passed"] is True and one["max_traces_fit"] == 1
    assert two["passed"] is False and two["required_mil"] == 30.0 and two["bottlenecks"]
    # The same walls must be ignorable when they belong to nets being re-routed
    free = compute_channel_width_budget(
        doc, (300.0, 1200.0), (800.0, 1200.0), layer_id=1, trace_count=2, ignore_nets={"FOREIGN_A", "FOREIGN_B"}
    )
    assert free["passed"] is True
    # Diagonal corridors are sampled perpendicular to their own axis
    diag = compute_channel_width_budget(doc, (1100.0, 900.0), (1500.0, 1300.0), layer_id=1, trace_count=1)
    assert diag["passed"] is True


def test_inner_plane_web_healthy_vs_merged_vs_severed(tmp_path: Path) -> None:
    plane = _fmt("POUR", "gnd_l15", 810, {"netName": "GND", "layerId": 15, "name": "GND_IN1", "order": 0,
                                          "path": [[100, 1000, "L", 1900, 1000, 1900, 1400, 100, 1400, 100, 1000]]})
    pitch = 31.5  # 0.8 mm BGA
    grid = [_via(f"v{i}{j}", 820 + i * 3 + j, "SIG", 900 + i * pitch, 1200 + j * pitch) for i in range(3) for j in range(3)]
    doc = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "bga", include_gnd_pours=False, extra_pcb_records=_INNER_LAYERS + [plane] + grid))[0])
    healthy = audit_bga_plane_web_budget(doc, antipad_extra_mil=4.0)  # 23.7 mil antipads -> 7.8 mil web
    assert healthy["critical_count"] == 0 and healthy["warning_count"] == 0
    merged = audit_bga_plane_web_budget(doc, antipad_extra_mil=14.0)  # 33.7 mil antipads -> negative web, local void only
    assert merged["warning_count"] >= 1 and merged["critical_count"] == 0

    # Same-net (GND) vias connect to the plane instead of carving antipads -> never flagged
    gnd_grid = [_via(f"g{i}{j}", 820 + i * 3 + j, "GND", 900 + i * pitch, 1200 + j * pitch) for i in range(3) for j in range(3)]
    doc_g = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "bga_g", include_gnd_pours=False, extra_pcb_records=_INNER_LAYERS + [plane] + gnd_grid))[0])
    assert audit_bga_plane_web_budget(doc_g, antipad_extra_mil=14.0)["warning_count"] == 0

    # A via fence spanning the full height of a narrow plane strip cuts it into two islands -> CRITICAL
    strip = _fmt("POUR", "gnd_strip", 810, {"netName": "GND", "layerId": 15, "name": "GND_STRIP", "order": 0,
                                            "path": [[100, 1000, "L", 1900, 1000, 1900, 1100, 100, 1100, 100, 1000]]})
    fence = [_via(f"f{k}", 830 + k, "SIG", 1000.0, 990.0 + 25.0 * k) for k in range(6)]
    doc_s = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "sev", include_gnd_pours=False, extra_pcb_records=_INNER_LAYERS + [strip] + fence))[0])
    sev = audit_bga_plane_web_budget(doc_s)
    assert sev["critical_count"] >= 1
    assert any(f["plane_severed"] for f in sev["findings"])


def test_nearest_legal_fanout_on_rotated_pads(tmp_path: Path) -> None:
    rot = [
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r45", "1", "p1"], separators=(",", ":")), 850, {"padNet": "NET45"}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r45", "2", "p2"], separators=(",", ":")), 851, {"padNet": "GND"}),
        _fmt("COMPONENT", "comp_r45", 852, {"layerId": 1, "x": 1400.0, "y": 1150.0, "angle": 45.0,
                                            "attrs": {"Designator": "R45", "Value": "1k", "Unique ID": "g45", "Footprint": "fp00000000000603"}}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r90", "1", "p1"], separators=(",", ":")), 853, {"padNet": "NET90"}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r90", "2", "p2"], separators=(",", ":")), 854, {"padNet": "GND"}),
        _fmt("COMPONENT", "comp_r90", 855, {"layerId": 1, "x": 1700.0, "y": 1150.0, "angle": 90.0,
                                            "attrs": {"Designator": "R90", "Value": "1k", "Unique ID": "g90", "Footprint": "fp00000000000603"}}),
    ]
    doc = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "fo", include_gnd_pours=False, extra_pcb_records=rot))[0])
    for des in ("R1", "R45", "R90"):
        pad = _pad(doc, des, "1")
        res = find_nearest_legal_fanout_via(doc, pad)
        assert res["found"] is True, (des, res.get("blocked_reasons"))
        bx, by = res["best_xy"]
        vr = 0.5 * 19.685
        # Via annulus never overlaps its own SMD pad (no via-in-pad) and keeps a solder-mask dam
        assert pad_to_geometry(pad).distance(__import__("shapely.geometry", fromlist=["Point"]).Point(bx, by)) >= vr + 3.5 - 0.05
        assert res["stub_length_mil"] <= 80.0
        # ...and never lands on the neighbouring pad of the same part
        other = _pad(doc, des, "2")
        assert math.hypot(bx - other.center_x, by - other.center_y) > vr + 15.0


def test_fanout_gate_blocks_via_in_pad_and_unjustified_midtrace(tmp_path: Path) -> None:
    doc = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "gate", include_gnd_pours=False))[0])
    r1p1 = _pad(doc, "R1", "1")  # VCC
    in_pad = validate_fanout_via_gate(doc, [{"net": "VCC", "x": r1p1.center_x, "y": r1p1.center_y}])
    assert in_pad["passed"] is False
    assert any(v["code"] == "VIA_IN_PAD_OR_DAM_VIOLATION" for v in in_pad["violations"])

    mid = validate_fanout_via_gate(doc, [{"net": "VCC", "x": 1500.0, "y": 1250.0}])
    assert any(v["code"] == "UNJUSTIFIED_MIDTRACE_VIA" for v in mid["violations"] + mid["warnings"])
    assert mid["alternatives"], "gate must propose the nearest legal pad-adjacent fanout site"

    reasoned = validate_fanout_via_gate(doc, [{"net": "VCC", "x": 1500.0, "y": 1250.0, "midtrace_reason": "layer escape under connector"}])
    assert reasoned["passed"] is True


def test_compact_inner_power_plane_chopped_in_half_flags_critical(tmp_path: Path) -> None:
    """P1-2 regression: compact 120x60 mil inner plane completely severed by 3 merged antipads must be CRITICAL."""
    from rf_pilot.engine.channel_budget import audit_bga_plane_web_budget

    recs = [
        _fmt("LAYER", '["LAYER",15]', 800, {"layerId": 15, "layerType": "INNER", "layerName": "Inner1", "use": True, "show": True, "locked": False}),
        _fmt("POUR", "p_vdd_core", 801, {"netName": "VDD_CORE", "layerId": 15, "path": [[400.0, 1200.0, "L", 520.0, 1200.0, 520.0, 1260.0, 400.0, 1260.0, 400.0, 1200.0]]}),
        _fmt("VIA", "v_s1", 802, {"netName": "SIG1", "centerX": 460.0, "centerY": 1210.0, "viaDiameter": 20.0, "holeDiameter": 10.0}),
        _fmt("VIA", "v_s2", 803, {"netName": "SIG2", "centerX": 460.0, "centerY": 1230.0, "viaDiameter": 20.0, "holeDiameter": 10.0}),
        _fmt("VIA", "v_s3", 804, {"netName": "SIG3", "centerX": 460.0, "centerY": 1250.0, "viaDiameter": 20.0, "holeDiameter": 10.0}),
    ]
    doc = parse_epcb2(find_epcb2_files(_write_synthetic_board(tmp_path / "sev_plane", include_gnd_pours=False, extra_pcb_records=recs))[0])
    rep = audit_bga_plane_web_budget(doc, min_web_mil=6.0)
    crit = [f for f in rep["findings"] if f["net_name"] == "VDD_CORE" and f["severity"] == "CRITICAL"]
    assert crit and crit[0]["plane_severed"] is True
