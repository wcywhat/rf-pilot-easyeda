"""Unit tests for Single-Source-of-Truth `BoardConstraintSet`, Silkscreen/Pour Referee Rules (#77-#79),
Clean Silkscreen Auto-Placer, and Differential-Pair Companion Return GND Vias."""

from __future__ import annotations

from pathlib import Path

from rf_pilot.engine.constraints import extract_board_constraints
from rf_pilot.engine.datasheet_ingest import McuDatasheetProfile
from rf_pilot.engine.diff_pair import analyze_diff_pair
from rf_pilot.engine.layout_router import (
    PhysicsAwareAStarRouter,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
)
from rf_pilot.engine.preflight import _check_silkscreen_and_pour_layout, run_preflight_audit
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


def _base_4layer_header() -> list[str]:
    return [
        '{"type":"DOCHEAD","ticket":1}||{"docType":"PCB","client":"test","uuid":"pcb_cset","updateTime":1}|',
        '{"type":"LAYER","ticket":2,"id":"[\\"LAYER\\",1]"}||{"layerId":1,"layerType":"TOP","layerName":"Top Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":3,"id":"[\\"LAYER\\",2]"}||{"layerId":2,"layerType":"BOTTOM","layerName":"Bottom Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":4,"id":"[\\"LAYER\\",15]"}||{"layerId":15,"layerType":"SIGNAL","layerName":"Inner1_GND","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":5,"id":"[\\"LAYER\\",17]"}||{"layerId":17,"layerType":"SIGNAL","layerName":"Inner2_PWR","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":6,"id":"[\\"LAYER\\",50]"}||{"layerId":50,"layerType":"SUBSTRATE","layerName":"Prepreg_3313","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":7,"id":"[\\"LAYER\\",51]"}||{"layerId":51,"layerType":"SUBSTRATE","layerName":"Core_FR4","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":8,"id":"[\\"LAYER\\",52]"}||{"layerId":52,"layerType":"SUBSTRATE","layerName":"Prepreg_3313_Bot","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER_PHYS","ticket":9,"id":"[\\"LAYER_PHYS\\",1]"}||{"material":"COPPER","thickness":1.378,"permittivity":null,"lossTangent":null,"zIndex":1}|',
        '{"type":"LAYER_PHYS","ticket":10,"id":"[\\"LAYER_PHYS\\",50]"}||{"material":"FR4_3313","thickness":3.913,"permittivity":4.1,"lossTangent":0.02,"zIndex":2}|',
        '{"type":"LAYER_PHYS","ticket":11,"id":"[\\"LAYER_PHYS\\",15]"}||{"material":"COPPER","thickness":0.598,"permittivity":null,"lossTangent":null,"zIndex":3}|',
        '{"type":"LAYER_PHYS","ticket":12,"id":"[\\"LAYER_PHYS\\",51]"}||{"material":"FR4_CORE","thickness":49.8,"permittivity":4.5,"lossTangent":0.02,"zIndex":4}|',
        '{"type":"LAYER_PHYS","ticket":13,"id":"[\\"LAYER_PHYS\\",17]"}||{"material":"COPPER","thickness":0.598,"permittivity":null,"lossTangent":null,"zIndex":5}|',
        '{"type":"LAYER_PHYS","ticket":14,"id":"[\\"LAYER_PHYS\\",52]"}||{"material":"FR4_3313","thickness":3.913,"permittivity":4.1,"lossTangent":0.02,"zIndex":6}|',
        '{"type":"LAYER_PHYS","ticket":15,"id":"[\\"LAYER_PHYS\\",2]"}||{"material":"COPPER","thickness":1.378,"permittivity":null,"lossTangent":null,"zIndex":7}|',
        '{"type":"POLY","ticket":16,"id":"bd"}||{"layerId":11,"polyType":"BOARD_OUTLINE","path":[[0,0,"L",1200,0,1200,800,0,800,0,0]]}|',
        '{"type":"POUR","ticket":17,"id":"gnd15"}||{"netName":"GND","layerId":15,"path":[[20,20,"L",1180,20,1180,780,20,780,20,20]]}|',
    ]


def test_constraints_auto_discovers_non_usb_diff_pair_and_ipc2152_power(tmp_path: Path) -> None:
    """BoardConstraintSet must auto-discover non-USB diff pairs (CAN_H/CAN_L) from unrouted pads,
    solve IPC-2152 dynamic power widths from peak MCU current, and drive coupled 45° routing."""
    epcb2 = tmp_path / "can_board.epcb2"
    lines = _base_4layer_header() + [
        '{"type":"COMPONENT","ticket":20,"id":"u1"}||{"layerId":1,"x":200,"y":400,"angle":0,"locked":false}|',
        '{"type":"COMPONENT","ticket":21,"id":"j1"}||{"layerId":1,"x":960,"y":520,"angle":0,"locked":false}|',
        '{"type":"PAD","ticket":22,"id":"u1e1"}||{"netName":"CAN_H","layerId":1,"num":"1","centerX":200,"centerY":415,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":23,"id":"u1e2"}||{"netName":"CAN_L","layerId":1,"num":"2","centerX":200,"centerY":385,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":24,"id":"j1e1"}||{"netName":"CAN_H","layerId":1,"num":"1","centerX":960,"centerY":535,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":25,"id":"j1e2"}||{"netName":"CAN_L","layerId":1,"num":"2","centerX":960,"centerY":505,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":16,"height":24}}|',
        '{"type":"PAD","ticket":26,"id":"u1e3"}||{"netName":"5V","layerId":1,"num":"3","centerX":200,"centerY":300,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":27,"id":"j1e3"}||{"netName":"5V","layerId":1,"num":"3","centerX":960,"centerY":300,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":28,"id":"u1e4"}||{"netName":"SPI_CLK","layerId":1,"num":"4","centerX":200,"centerY":250,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        '{"type":"PAD","ticket":29,"id":"j1e4"}||{"netName":"SPI_CLK","layerId":1,"num":"4","centerX":960,"centerY":250,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    doc = parse_epcb2(epcb2)
    profile_hi = McuDatasheetProfile(
        part_number="HIGH_POWER_MCU",
        manufacturer="TestCorp",
        package="LQFP-64",
        pin_count=64,
        peak_current_ma=1000.0,
    )
    cset = extract_board_constraints(doc, target_mcu_profile=profile_hi)

    # 1. Auto-discovered CAN_H/CAN_L with 120Ω target & solved coupled width
    assert len(cset.diff_pairs) == 1
    dp = cset.diff_pairs[0]
    assert (dp.pos_net, dp.neg_net) == ("CAN_H", "CAN_L")
    assert dp.target_zdiff_ohm == 120.0
    assert 4.5 <= dp.width_mil <= 12.0

    # 2. IPC-2152 power width scales up dynamically with 1000mA MCU peak current (2.0A design current -> >= 24 mil)
    assert "5V" in cset.power_min_widths_mil
    assert cset.power_min_widths_mil["5V"] >= 24.0
    assert cset.power_min_vias["5V"] >= 2
    assert "SPI_CLK" in cset.high_speed_nets

    # 3. Feed BoardConstraintSet directly into coupled router -> routes CAN_H/CAN_L tightly coupled!
    patcher = SafeEpcb2Patcher(doc)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, min_clearance_mil=6.0)
    r = router.route_diff_pair_coupled(
        dp.pos_net, dp.neg_net, patcher, target_zdiff_ohm=dp.target_zdiff_ohm, desired_gap_mil=dp.spacing_mil, freq_ghz=dp.freq_ghz
    )
    assert r["routed"] is True
    assert r["skew_mil"] <= 20.0


def test_preflight_silkscreen_and_pour_anomaly_and_auto_clean(tmp_path: Path) -> None:
    """Rules #77-#79 must catch SILKSCREEN_OUT_OF_BOARD, SILKSCREEN_OVERLAP_PAD, and POUR_COVERAGE_ANOMALY,
    and `auto_place_clean_silkscreen` must cleanly eliminate both silkscreen defects."""
    epcb2 = tmp_path / "bad_silk_pour.epcb2"
    lines = _base_4layer_header() + [
        # Truncated Top GND pour stopping at y=420 (leaving huge 360x1160 unpoured top strip outside keepout!)
        '{"type":"POUR","ticket":18,"id":"gnd1_trunc"}||{"netName":"GND","layerId":1,"path":[[20,20,"L",1180,20,1180,420,20,420,20,20]]}|',
        '{"type":"COMPONENT","ticket":20,"id":"r1"}||{"layerId":1,"x":1140,"y":720,"angle":0,"locked":false}|',
        '{"type":"COMPONENT","ticket":21,"id":"r2"}||{"layerId":1,"x":500,"y":400,"angle":0,"locked":false}|',
        '{"type":"PAD","ticket":22,"id":"r1e1"}||{"netName":"N1","layerId":1,"num":"1","centerX":1120,"centerY":720,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":24,"height":24}}|',
        '{"type":"PAD","ticket":23,"id":"r1e2"}||{"netName":"GND","layerId":1,"num":"2","centerX":1160,"centerY":720,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":24,"height":24}}|',
        '{"type":"PAD","ticket":24,"id":"r2e1"}||{"netName":"N1","layerId":1,"num":"1","centerX":480,"centerY":400,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":30,"height":30}}|',
        '{"type":"PAD","ticket":25,"id":"r2e2"}||{"netName":"GND","layerId":1,"num":"2","centerX":520,"centerY":400,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":30,"height":30}}|',
        # R1 silkscreen hanging outside right board edge (x=1190..1244 > 1200!)
        '{"type":"ATTR","ticket":26,"id":"a_r1"}||{"parentId":"r1","key":"Designator","value":"R1","x":1195,"y":740,"angle":0,"layerId":3,"fontSize":45,"origin":"LEFT_BOTTOM","valueVisible":true}|',
        # R2 silkscreen stamped dead-center ON TOP of R2 pads!
        '{"type":"ATTR","ticket":27,"id":"a_r2"}||{"parentId":"r2","key":"Designator","value":"R2","x":470,"y":385,"angle":0,"layerId":3,"fontSize":45,"origin":"LEFT_BOTTOM","valueVisible":true}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    doc = parse_epcb2(epcb2)
    findings_before = _check_silkscreen_and_pour_layout(doc)
    codes_before = {f.code for f in findings_before}
    assert "SILKSCREEN_OUT_OF_BOARD" in codes_before
    assert "SILKSCREEN_OVERLAP_PAD" in codes_before
    assert "POUR_COVERAGE_ANOMALY" in codes_before

    # Run online clean silkscreen auto-placer -> both silkscreen defects vanish immediately!
    patcher = SafeEpcb2Patcher(doc)
    res = auto_place_clean_silkscreen(doc, patcher)
    assert res["relocated_count"] == 2
    assert res["remaining_pad_overlaps"] == 0
    assert res["remaining_out_of_board"] == 0

    findings_after = _check_silkscreen_and_pour_layout(doc)
    codes_after = {f.code for f in findings_after}
    assert "SILKSCREEN_OUT_OF_BOARD" not in codes_after
    assert "SILKSCREEN_OVERLAP_PAD" not in codes_after
    assert "POUR_COVERAGE_ANOMALY" in codes_after


def test_companion_return_gnd_via_eliminates_diff_missing_return_via(tmp_path: Path) -> None:
    """`place_companion_return_gnd_via(..., max_dist_mil=54.0)` must place a collision-free GND via
    within diff_pair.py's 55 mil budget and drop MISSING_RETURN_VIA from 1 -> 0."""
    epcb2 = tmp_path / "diff_ret_via.epcb2"
    lines = _base_4layer_header() + [
        '{"type":"LINE","ticket":20,"id":"lp1"}||{"netName":"USB_P","layerId":1,"startX":150,"startY":414.38,"endX":900,"endY":414.38,"width":7.38}|',
        '{"type":"LINE","ticket":21,"id":"ln1"}||{"netName":"USB_N","layerId":1,"startX":150,"startY":400,"endX":500,"endY":400,"width":7.38}|',
        '{"type":"LINE","ticket":22,"id":"ln2"}||{"netName":"USB_N","layerId":2,"startX":500,"startY":400,"endX":900,"endY":400,"width":7.38}|',
        '{"type":"VIA","ticket":23,"id":"vn1"}||{"netName":"USB_N","centerX":500,"centerY":400,"holeDiameter":12,"viaDiameter":22,"viaType":"NORMAL"}|',
    ]
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8")

    doc = parse_epcb2(epcb2)
    dr_before = analyze_diff_pair(doc, "USB_P", "USB_N", target_zdiff_ohm=90.0, freq_ghz=0.48)
    assert sum(1 for d in dr_before.defects if d.code == "MISSING_RETURN_VIA") == 1

    patcher = SafeEpcb2Patcher(doc)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, min_clearance_mil=6.0, via_hole_mil=12.0, via_dia_mil=22.0)
    rv = router.place_companion_return_gnd_via(patcher, (500.0, 400.0), max_dist_mil=54.0)
    assert rv is not None
    assert rv["distance_mil"] <= 54.0

    dr_after = analyze_diff_pair(doc, "USB_P", "USB_N", target_zdiff_ohm=90.0, freq_ghz=0.48)
    assert sum(1 for d in dr_after.defects if d.code == "MISSING_RETURN_VIA") == 0
    assert dr_after.health_score > dr_before.health_score
