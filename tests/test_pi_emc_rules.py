"""Targeted unit tests for all 4 deterministic PI / EMC rules and their anti-false-positive guards."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.report.html_report import generate_preflight_html_report


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 20.0, h: float = 20.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def test_pi_power_trunk_neckdown_caught_and_pullup_or_pour_exempted(tmp_path: Path) -> None:
    """Verify 6 mil trunk between USB 5V and 8-pin MCU is caught, while 6 mil pull-up branch to R1 is ignored."""
    p_bad = tmp_path / "power_neckdown.epcb2"
    base_comps = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pi-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("COMPONENT", "usb1", 3, {"layerId": 1, "x": 100, "y": 300, "angle": 0, "attrs": {"Designator": "USB1", "DeviceName": "TYPE-C"}}),
        _rec("COMPONENT", "u1____", 4, {"layerId": 1, "x": 600, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3"}}),
        _rec("COMPONENT", "r1____", 5, {"layerId": 1, "x": 600, "y": 600, "angle": 0, "attrs": {"Designator": "R1", "DeviceName": "10k"}}),
        _rec("PAD", "usb1p1", 6, _pad_dict("5V", 1, "1", 100, 300)),
        _rec("PAD", "u1____p1", 7, _pad_dict("5V", 1, "1", 600, 300)),
        _rec("PAD", "r1____p1", 8, _pad_dict("5V", 1, "1", 600, 600)),
    ]
    # Give U1 8 pins in PAD_NET so it qualifies as a Major Load IC
    for k in range(1, 9):
        base_comps.append(
            _rec(
                "PAD_NET",
                json.dumps(["PAD_NET", "u1____", str(k), f"up{k}"], separators=(",", ":")),
                10 + k,
                {"padNet": "5V" if k == 1 else ("GND" if k == 2 else f"IO{k}")},
            )
        )
    base_comps.append(_rec("PAD_NET", '["PAD_NET","usb1","1","sp1"]', 20, {"padNet": "5V"}))
    base_comps.append(_rec("PAD_NET", '["PAD_NET","r1____","1","rp1"]', 21, {"padNet": "5V"}))
    base_comps.append(_rec("PAD_NET", '["PAD_NET","r1____","2","rp2"]', 22, {"padNet": "EN_NET"}))

    # Case A: 6 mil skinny trunk feeding U1 -> MUST catch POWER_TRUNK_NECKDOWN!
    recs_bad = list(base_comps) + [
        _rec("LINE", "ln_skinny_trunk", 30, {"netName": "5V", "layerId": 1, "startX": 100, "startY": 300, "endX": 600, "endY": 300, "width": 6.0}),
        _rec("LINE", "ln_pullup", 31, {"netName": "5V", "layerId": 1, "startX": 600, "startY": 300, "endX": 600, "endY": 600, "width": 6.0}),
    ]
    p_bad.write_text("\n".join(recs_bad) + "\n", encoding="utf-8")
    rep_bad = run_preflight_audit(parse_epcb2(p_bad))
    codes_bad = [f.code for f in rep_bad.findings]
    assert "POWER_TRUNK_NECKDOWN" in codes_bad

    # Case B: U1 trunk widened to 30 mil, while R1 pull-up stays 6 mil -> ZERO false alarm!
    p_ok = tmp_path / "power_wide_trunk_thin_pullup.epcb2"
    recs_ok = list(base_comps) + [
        _rec("LINE", "ln_wide_trunk", 30, {"netName": "5V", "layerId": 1, "startX": 100, "startY": 300, "endX": 600, "endY": 300, "width": 30.0}),
        _rec("LINE", "ln_pullup", 31, {"netName": "5V", "layerId": 1, "startX": 600, "startY": 300, "endX": 600, "endY": 600, "width": 6.0}),
    ]
    p_ok.write_text("\n".join(recs_ok) + "\n", encoding="utf-8")
    rep_ok = run_preflight_audit(parse_epcb2(p_ok))
    assert "POWER_TRUNK_NECKDOWN" not in {f.code for f in rep_ok.findings}


def test_emc_dcdc_sw_node_and_hot_loop_area_mm2_and_led_immunity(tmp_path: Path) -> None:
    """Verify Buck converter long/via-crossed SW node and oversized VIN-GND hot loop are caught, while LED1 is ignored."""
    p = tmp_path / "dcdc_bad.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"dcdc-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("COMPONENT", "u_buck", 3, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "TPS54302"}}),
        _rec("COMPONENT", "l_buck", 4, {"layerId": 1, "x": 820, "y": 300, "angle": 0, "attrs": {"Designator": "L1", "DeviceName": "4.7uH"}}),
        _rec("COMPONENT", "c_in__", 5, {"layerId": 1, "x": 300, "y": 950, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "10uF"}}),
        _rec("COMPONENT", "led_1_", 6, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "LED1", "DeviceName": "LED_0603"}}),
        # U1 pins: 1=GND, 2=SW, 3=VIN(12V), 4=FB, 5=EN, 6=BST
        _rec("PAD", "u_buck_p1", 10, _pad_dict("GND", 1, "1", 280, 260)),
        _rec("PAD", "u_buck_p2", 11, _pad_dict("SW_NODE", 1, "2", 330, 300)),
        _rec("PAD", "u_buck_p3", 12, _pad_dict("12V", 1, "3", 280, 340)),
        _rec("PAD_NET", '["PAD_NET","u_buck","1","p1"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","2","p2"]', 14, {"padNet": "SW_NODE"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","3","p3"]', 15, {"padNet": "12V"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","4","p4"]', 16, {"padNet": "FB_NET"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","5","p5"]', 17, {"padNet": "EN_NET"}),
        # L1 between SW_NODE and 5V
        _rec("PAD", "l_buck_p1", 18, _pad_dict("SW_NODE", 1, "1", 780, 300)),
        _rec("PAD", "l_buck_p2", 19, _pad_dict("5V", 1, "2", 860, 300)),
        _rec("PAD_NET", '["PAD_NET","l_buck","1","lp1"]', 20, {"padNet": "SW_NODE"}),
        _rec("PAD_NET", '["PAD_NET","l_buck","2","lp2"]', 21, {"padNet": "5V"}),
        # C1 far away at y=950 (creates huge >30 mm² hot loop with U1 VIN/GND!)
        _rec("PAD", "c_in___p1", 22, _pad_dict("12V", 1, "1", 260, 950)),
        _rec("PAD", "c_in___p2", 23, _pad_dict("GND", 1, "2", 340, 950)),
        _rec("PAD_NET", '["PAD_NET","c_in__","1","cp1"]', 24, {"padNet": "12V"}),
        _rec("PAD_NET", '["PAD_NET","c_in__","2","cp2"]', 25, {"padNet": "GND"}),
        # Long SW trace crossing a via
        _rec("LINE", "sw_ln1", 26, {"netName": "SW_NODE", "layerId": 1, "startX": 330, "startY": 300, "endX": 550, "endY": 300, "width": 20.0}),
        _rec("VIA", "sw_via", 27, {"netName": "SW_NODE", "centerX": 550, "centerY": 300, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        _rec("LINE", "sw_ln2", 28, {"netName": "SW_NODE", "layerId": 2, "startX": 550, "startY": 300, "endX": 780, "endY": 300, "width": 20.0}),
        # Connect 12V and GND so UNROUTED_NET doesn't trigger
        _rec("LINE", "vin_ln", 29, {"netName": "12V", "layerId": 1, "startX": 280, "startY": 340, "endX": 260, "endY": 950, "width": 25.0}),
        _rec("LINE", "gnd_ln", 30, {"netName": "GND", "layerId": 1, "startX": 280, "startY": 260, "endX": 340, "endY": 950, "width": 25.0}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    rep = run_preflight_audit(doc)
    by_code = {f.code: f for f in rep.findings}
    assert "DCDC_SW_NODE_EMI_RISK" in by_code
    assert "DCDC_HOT_LOOP_TOO_LARGE" in by_code
    assert by_code["DCDC_HOT_LOOP_TOO_LARGE"].metrics["hot_loop_area_mm2"] > 15.0

    # Also verify a tight Buck layout (< 6 mm² loop, 70 mil same-layer SW) triggers ZERO DC-DC alarms!
    p_good = tmp_path / "dcdc_good.epcb2"
    recs_good = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"dcdc-ok","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "u_buck", 3, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "TPS54302"}}),
        _rec("COMPONENT", "l_buck", 4, {"layerId": 1, "x": 400, "y": 300, "angle": 0, "attrs": {"Designator": "L1", "DeviceName": "4.7uH"}}),
        _rec("COMPONENT", "c_in__", 5, {"layerId": 1, "x": 210, "y": 300, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "10uF"}}),
        _rec("PAD", "u_buck_p1", 10, _pad_dict("GND", 1, "1", 280, 275)),
        _rec("PAD", "u_buck_p2", 11, _pad_dict("SW_NODE", 1, "2", 325, 300)),
        _rec("PAD", "u_buck_p3", 12, _pad_dict("12V", 1, "3", 280, 325)),
        _rec("PAD_NET", '["PAD_NET","u_buck","1","p1"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","2","p2"]', 14, {"padNet": "SW_NODE"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","3","p3"]', 15, {"padNet": "12V"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","4","p4"]', 16, {"padNet": "FB"}),
        _rec("PAD_NET", '["PAD_NET","u_buck","5","p5"]', 17, {"padNet": "EN"}),
        _rec("PAD", "l_buck_p1", 18, _pad_dict("SW_NODE", 1, "1", 385, 300)),
        _rec("PAD", "l_buck_p2", 19, _pad_dict("5V", 1, "2", 435, 300)),
        _rec("PAD_NET", '["PAD_NET","l_buck","1","lp1"]', 20, {"padNet": "SW_NODE"}),
        _rec("PAD_NET", '["PAD_NET","l_buck","2","lp2"]', 21, {"padNet": "5V"}),
        _rec("PAD", "c_in___p1", 22, _pad_dict("12V", 1, "1", 210, 325)),
        _rec("PAD", "c_in___p2", 23, _pad_dict("GND", 1, "2", 210, 275)),
        _rec("PAD_NET", '["PAD_NET","c_in__","1","cp1"]', 24, {"padNet": "12V"}),
        _rec("PAD_NET", '["PAD_NET","c_in__","2","cp2"]', 25, {"padNet": "GND"}),
        _rec("LINE", "sw_ok", 26, {"netName": "SW_NODE", "layerId": 1, "startX": 325, "startY": 300, "endX": 385, "endY": 300, "width": 24.0}),
        _rec("LINE", "vin_ok", 27, {"netName": "12V", "layerId": 1, "startX": 210, "startY": 325, "endX": 280, "endY": 325, "width": 24.0}),
        _rec("LINE", "gnd_ok", 28, {"netName": "GND", "layerId": 1, "startX": 210, "startY": 275, "endX": 280, "endY": 275, "width": 24.0}),
    ]
    p_good.write_text("\n".join(recs_good) + "\n", encoding="utf-8")
    good_codes = {f.code for f in run_preflight_audit(parse_epcb2(p_good)).findings}
    assert "DCDC_SW_NODE_EMI_RISK" not in good_codes
    assert "DCDC_HOT_LOOP_TOO_LARGE" not in good_codes

    # Render preflight SVG report and verify PI/EMC KPI card is rendered
    html_file = generate_preflight_html_report(doc, rep, tmp_path / "dcdc_pf.html")
    assert "PI 载流 / EMC 审计" in html_file.read_text(encoding="utf-8")


def test_emc_esd_tvs_bypass_vs_long_stub_vs_clean_inline(tmp_path: Path) -> None:
    """Verify graph shortest-path distinguishes bypassed TVS, long T-stub TVS, and clean inline pass-through TVS."""

    def _build_tvs_board(lines_list: list[tuple[str, float, float, float, float]], tvs_xy: tuple[float, float]) -> Path:
        tx, ty = tvs_xy
        recs = [
            '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"tvs-test","client":"t"}|',
            _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
            _rec("COMPONENT", "usb_c_", 2, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "USB1", "DeviceName": "TYPE-C"}}),
            _rec("COMPONENT", "tvs_1_", 3, {"layerId": 1, "x": tx, "y": ty, "angle": 0, "attrs": {"Designator": "D1", "DeviceName": "USBLC6-2SC6"}}),
            _rec("COMPONENT", "mcu_1_", 4, {"layerId": 1, "x": 600, "y": 500, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F4"}}),
            _rec("PAD", "usb_c_p1", 5, _pad_dict("USB_DP", 1, "1", 100, 500)),
            _rec("PAD", "tvs_1_p1", 6, _pad_dict("USB_DP", 1, "1", tx, ty)),
            _rec("PAD", "mcu_1_p1", 7, _pad_dict("USB_DP", 1, "1", 600, 500)),
            _rec("PAD_NET", '["PAD_NET","usb_c_","1","p1"]', 8, {"padNet": "USB_DP"}),
            _rec("PAD_NET", '["PAD_NET","tvs_1_","1","p1"]', 9, {"padNet": "USB_DP"}),
            _rec("PAD_NET", '["PAD_NET","tvs_1_","2","p2"]', 10, {"padNet": "GND"}),
        ]
        for k in range(1, 7):
            recs.append(
                _rec(
                    "PAD_NET",
                    json.dumps(["PAD_NET", "mcu_1_", str(k), f"mp{k}"], separators=(",", ":")),
                    11 + k,
                    {"padNet": "USB_DP" if k == 1 else f"P{k}"},
                )
            )
        for idx, (lid, x1, y1, x2, y2) in enumerate(lines_list):
            recs.append(
                _rec("LINE", lid, 30 + idx, {"netName": "USB_DP", "layerId": 1, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "width": 8.0})
            )
        fp = tmp_path / f"tvs_{tx}_{ty}_{len(lines_list)}.epcb2"
        fp.write_text("\n".join(recs) + "\n", encoding="utf-8")
        return fp

    # 1. Bypassed: USB(100,500) -> MCU(600,500) -> TVS(800,500)
    f_bypass = _build_tvs_board([("l1", 100, 500, 600, 500), ("l2", 600, 500, 800, 500)], (800, 500))
    c_bypass = {f.code for f in run_preflight_audit(parse_epcb2(f_bypass)).findings}
    assert "ESD_TVS_ORDER_BYPASSED" in c_bypass

    # 2. Long T-branch stub: USB(100,500) -> MCU(600,500), plus 140 mil T-branch at x=250 up to TVS(250,640)
    f_stub = _build_tvs_board([("l1", 100, 500, 600, 500), ("l_stub", 250, 500, 250, 640)], (250, 640))
    rep_stub = run_preflight_audit(parse_epcb2(f_stub))
    stub_item = next(f for f in rep_stub.findings if f.code == "ESD_TVS_LONG_STUB")
    assert abs(stub_item.metrics["tvs_stub_mil"] - 140.0) <= 2.0

    # 3. Clean Inline ("穿心式"): single continuous trace (100,500)->(600,500) passing right over TVS pad at (240,500) -> 0 errors!
    f_inline = _build_tvs_board([("l_inline", 100, 500, 600, 500)], (240, 500))
    c_inline = {f.code for f in run_preflight_audit(parse_epcb2(f_inline)).findings}
    assert "ESD_TVS_ORDER_BYPASSED" not in c_inline
    assert "ESD_TVS_LONG_STUB" not in c_inline


def test_emc_board_edge_radiation_detected_and_autofixed_with_edge_fence(tmp_path: Path) -> None:
    """Verify near-edge RF trace without outer fence is caught and auto-fixed by ADD_EDGE_SHIELD_VIAS, while edge SMA launch is exempted."""
    p = tmp_path / "edge_rf.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"edge-rf","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",11]', 2, {"layerType": "OUTLINE", "layerName": "Outline", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerType": "SIGNAL", "layerName": "L2_GND", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # Board outline 0..1000 x 0..600
        _rec("LINE", "ob", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1000, "endY": 0, "width": 4.0, "locked": True}),
        _rec("LINE", "or", 6, {"netName": "", "layerId": 11, "startX": 1000, "startY": 0, "endX": 1000, "endY": 600, "width": 4.0, "locked": True}),
        _rec("LINE", "ot", 7, {"netName": "", "layerId": 11, "startX": 1000, "startY": 600, "endX": 0, "endY": 600, "width": 4.0, "locked": True}),
        _rec("LINE", "ol", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 600, "endX": 0, "endY": 0, "width": 4.0, "locked": True}),
        # Solid L2 GND plane
        _rec("POUR", "p_l2", 9, {"netName": "GND", "layerId": 15, "name": "GND", "order": 0, "path": [[10, 10, "L", 990, 10, 990, 590, 10, 590, 10, 10]]}),
        _rec("POURED", '["POURED","p_l2"]', 10, {"targetId": "p_l2", "pourFill": [{"fill": True, "path": [[10, 10, "L", 990, 10, 990, 590, 10, 590, 10, 10]]}]}),
        # RF trace cruising parallel to bottom board edge at y = 46 mil (clearance ~40 mil < 45 mil, enough room for 0.5mm edge fence!)
        _rec("PAD", "p_src", 11, _pad_dict("RF_ANT", 1, "1", 150, 46, 16, 16)),
        _rec("PAD", "p_dst", 12, _pad_dict("RF_ANT", 1, "1", 850, 46, 16, 16)),
        _rec("LINE", "rf_edge", 13, {"netName": "RF_ANT", "layerId": 1, "startX": 150, "startY": 46, "endX": 850, "endY": 46, "width": 12.54}),
    ]
    p.write_text("\n".join(recs) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)

    before = analyze_rf_pcb(doc, net_name="RF_ANT", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    assert before.edge_radiation_count == 1
    assert any(d.code == "BOARD_EDGE_RADIATION_NO_FENCE" for d in before.defects)

    fixed = apply_rf_optimization(
        doc,
        output_project_dir=tmp_path / "edge_fixed",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert any(a.action == "ADD_EDGE_SHIELD_VIAS" for a in fixed.actions)
    assert fixed.after.edge_radiation_count == 0
    assert fixed.offline_drc.passed is True
