"""Comprehensive deterministic unit & real-board tests for `rf_pilot.engine.project_diff`."""

from __future__ import annotations

import json
from pathlib import Path
import zipfile

from PIL import Image
import pytest

from rf_pilot.engine.project_diff import diff_project_versions


def _rec(rec_type: str, rec_id: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _rect_path(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 16.0, h: float = 16.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _stackup_2l_records() -> list[str]:
    return [
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",1]', 2, {"material": "CU", "thickness": 1.378, "zIndex": 10}),
        _rec("LAYER", '["LAYER",361]', 3, {"layerType": "SUBSTRATE", "layerName": "Core", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",361]', 4, {"material": "FR4", "thickness": 59.2, "permittivity": 4.5, "zIndex": 20}),
        _rec("LAYER", '["LAYER",2]', 5, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",2]', 6, {"material": "CU", "thickness": 1.378, "zIndex": 30}),
        _rec("LAYER", '["LAYER",11]', 7, {"layerType": "OUTLINE", "layerName": "BoardOutLine", "use": True}),
    ]


def _stackup_4l_records() -> list[str]:
    return [
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",1]', 2, {"material": "CU", "thickness": 1.378, "zIndex": 10}),
        _rec("LAYER", '["LAYER",361]', 3, {"layerType": "SUBSTRATE", "layerName": "PP1", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",361]', 4, {"material": "FR4", "thickness": 4.0, "permittivity": 4.1, "zIndex": 20}),
        _rec("LAYER", '["LAYER",15]', 5, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",15]', 6, {"material": "CU", "thickness": 0.689, "zIndex": 30}),
        _rec("LAYER", '["LAYER",362]', 7, {"layerType": "SUBSTRATE", "layerName": "Core", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",362]', 8, {"material": "FR4", "thickness": 48.0, "permittivity": 4.4, "zIndex": 40}),
        _rec("LAYER", '["LAYER",17]', 9, {"layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",17]', 10, {"material": "CU", "thickness": 0.689, "zIndex": 50}),
        _rec("LAYER", '["LAYER",363]', 11, {"layerType": "SUBSTRATE", "layerName": "PP2", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",363]', 12, {"material": "FR4", "thickness": 4.0, "permittivity": 4.1, "zIndex": 60}),
        _rec("LAYER", '["LAYER",2]', 13, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER_PHYS", '["LAYER_PHYS",2]', 14, {"material": "CU", "thickness": 1.378, "zIndex": 70}),
        _rec("LAYER", '["LAYER",11]', 15, {"layerType": "OUTLINE", "layerName": "BoardOutLine", "use": True}),
    ]


def _write_eprj3(proj_dir: Path, records: list[str], *, width_mil: float = 1200.0, height_mil: float = 800.0) -> Path:
    (proj_dir / "pcb").mkdir(parents=True, exist_ok=True)
    (proj_dir / "demo.eprj3").write_text('{"name":"demo"}\n', encoding="utf-8")
    dochead = ['{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb-demo","client":"test"}|']
    outline = [_rec("POLY", "bo_1", 20, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 8.0, "path": _rect_path(0.0, 0.0, width_mil, height_mil)})]
    epcb2 = proj_dir / "pcb" / "PCB1.epcb2"
    epcb2.write_text("\n".join(dochead + outline + records) + "\n", encoding="utf-8")
    return proj_dir


# ---------------------------------------------------------------------------
# 1. BOM & SMT Cost Diff + Netlist & MCU Pin Migration Diff
# ---------------------------------------------------------------------------
def test_bom_cost_relocation_and_mcu_pin_migration_diff(tmp_path: Path) -> None:
    v1_mcu_pins = [
        ("1", "VDD_3V3"), ("2", "GND"), ("3", "NRST"), ("4", "SWDIO"),
        ("5", "SWCLK"), ("10", "UART1_RX"), ("15", "SPI1_MOSI"), ("18", "LED_OLD"),
    ]
    v2_mcu_pins = [
        ("1", "VDD_3V3"), ("2", "GND"), ("3", "NRST"), ("4", "SWDIO"),
        ("5", "SWCLK"), ("10", "UART1_RX"), ("21", "SPI1_MOSI"), ("18", "PWM_NEW"),
    ]

    v1_records = _stackup_2l_records() + [
        # Primary MCU U1 (LQFP-48 -> upgraded to LQFP-64 in V2)
        _rec("COMPONENT", "u1", 30, {
            "layerId": 1, "x": 500.0, "y": 400.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_u1", "Designator": "U1", "Manufacturer Part": "STM32F103C8T6",
                "Value": "STM32F103C8T6", "Package": "LQFP-48", "Supplier Part": "C8734",
                "JLCPCB Part Class": "Basic Part",
            },
        }),
        *[_rec("PAD_NET", f'["PAD_NET","u1","{pn}","b{pn}"]', 40 + idx, {"padNet": net}) for idx, (pn, net) in enumerate(v1_mcu_pins)],
        # C1: 100nF 10V Extended Part -> upgraded to 1uF 25V Basic Part in V2
        _rec("COMPONENT", "c1", 60, {
            "layerId": 1, "x": 350.0, "y": 380.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_c1", "Designator": "C1", "Value": "100nF",
                "Voltage Rating": "10V", "Package": "0402", "Manufacturer Part": "EXT104_10V",
                "Supplier Part": "C990001", "JLCPCB Part Class": "Extended Part",
            },
        }),
        _rec("PAD", "c1_p1", 61, _pad_dict("VDD_3V3", 1, "1", 340.0, 380.0)),
        _rec("PAD", "c1_p2", 62, _pad_dict("GND", 1, "2", 360.0, 380.0)),
        # R1: 10k resistor relocated (dx=+30, dy=+40 -> dist=50 mil, L1->L2, 0->90 deg)
        _rec("COMPONENT", "r1", 70, {
            "layerId": 1, "x": 200.0, "y": 200.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_r1", "Designator": "R1", "Value": "10kΩ",
                "Package": "0402", "Manufacturer Part": "0402WGF1002TCE",
                "Supplier Part": "C25744", "JLCPCB Part Class": "Basic Part",
            },
        }),
        # R_REM: removed component in V2
        _rec("COMPONENT", "r_rem", 75, {
            "layerId": 1, "x": 150.0, "y": 150.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_rem", "Designator": "R99", "Value": "4.7kΩ",
                "Package": "0402", "Supplier Part": "C25900", "JLCPCB Part Class": "Basic Part",
            },
        }),
    ]

    v2_records = _stackup_2l_records() + [
        _rec("COMPONENT", "u1", 30, {
            "layerId": 1, "x": 500.0, "y": 400.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_u1", "Designator": "U1", "Manufacturer Part": "STM32F405RGT6",
                "Value": "STM32F405RGT6", "Package": "LQFP-64", "Supplier Part": "C15742",
                "JLCPCB Part Class": "Extended Part",
            },
        }),
        *[_rec("PAD_NET", f'["PAD_NET","u1","{pn}","b{pn}"]', 40 + idx, {"padNet": net}) for idx, (pn, net) in enumerate(v2_mcu_pins)],
        # C1 upgraded: 100nF/10V/Extended -> 1uF/25V/Basic
        _rec("COMPONENT", "c1", 60, {
            "layerId": 1, "x": 350.0, "y": 380.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_c1", "Designator": "C1", "Value": "1uF",
                "Voltage Rating": "25V", "Package": "0603", "Manufacturer Part": "CL10A105KA8NNNC",
                "Supplier Part": "C15849", "JLCPCB Part Class": "Basic Part",
            },
        }),
        _rec("PAD", "c1_p1", 61, _pad_dict("VDD_3V3", 1, "1", 340.0, 380.0)),
        _rec("PAD", "c1_p2", 62, _pad_dict("GND", 1, "2", 360.0, 380.0)),
        # C2 newly added decoupling capacitor
        _rec("COMPONENT", "c2", 65, {
            "layerId": 1, "x": 420.0, "y": 380.0, "angle": 0,
            "attrs": {
                "Unique ID": "uid_c2", "Designator": "C2", "Value": "100nF",
                "Voltage Rating": "50V", "Package": "0402", "Manufacturer Part": "CL05B104KB54PNC",
                "Supplier Part": "C1525", "JLCPCB Part Class": "Basic Part",
            },
        }),
        _rec("PAD", "c2_p1", 66, _pad_dict("VDD_3V3", 1, "1", 410.0, 380.0)),
        _rec("PAD", "c2_p2", 67, _pad_dict("GND", 1, "2", 430.0, 380.0)),
        # R1 moved + flipped to Bottom L2 + rotated 90 deg
        _rec("COMPONENT", "r1", 70, {
            "layerId": 2, "x": 230.0, "y": 240.0, "angle": 90,
            "attrs": {
                "Unique ID": "uid_r1", "Designator": "R1", "Value": "10kΩ",
                "Package": "0402", "Manufacturer Part": "0402WGF1002TCE",
                "Supplier Part": "C25744", "JLCPCB Part Class": "Basic Part",
            },
        }),
    ]

    v1_dir = _write_eprj3(tmp_path / "v1_bom", v1_records)
    v2_dir = _write_eprj3(tmp_path / "v2_bom", v2_records)
    out_dir = tmp_path / "diff_out_1"

    # Exercise passing .eprj3 manifest file vs .eprj3 directory
    res = diff_project_versions(
        v1_dir / "demo.eprj3",
        v2_dir,
        output_dir=out_dir,
        run_preflight_diff=False,
        run_bus_timing_diff=False,
    )

    bom = res["bom_diff"]
    assert [c["designator"] for c in bom["added_components"]] == ["C2"]
    assert [c["designator"] for c in bom["removed_components"]] == ["R99"]

    mod_by_des = {m["designator"]: m for m in bom["modified_components"]}
    assert "C1" in mod_by_des
    c1_mod = mod_by_des["C1"]
    assert c1_mod["old_value"] == "100nF" and c1_mod["new_value"] == "1uF"
    assert c1_mod["old_voltage_rating"] == "10V" and c1_mod["new_voltage_rating"] == "25V"
    assert c1_mod["old_package"] == "0402" and c1_mod["new_package"] == "0603"
    assert c1_mod["old_part_class"] == "Extended Part" and c1_mod["new_part_class"] == "Basic Part"

    # Extended feeders: V1 had C1 (C990001), V2 swapped C1->Basic but upgraded U1->Extended (C15742): 1 -> 1 (0 CNY delta)
    assert bom["extended_unique_before"] == 1
    assert bom["extended_unique_after"] == 1
    assert bom["estimated_feeder_fee_delta_cny"] == 0.0

    # Relocated R1
    assert len(bom["relocated_components"]) == 1
    r1_move = bom["relocated_components"][0]
    assert r1_move["designator"] == "R1"
    assert r1_move["dx_mil"] == 30.0 and r1_move["dy_mil"] == 40.0
    assert r1_move["distance_moved_mil"] == 50.0
    assert r1_move["layer_transition"] == "L1 -> L2"
    assert r1_move["old_angle"] == 0.0 and r1_move["new_angle"] == 90.0

    # Netlist & MCU Pin Migration
    nd = res["netlist_and_pin_diff"]
    assert nd["added_nets"] == ["PWM_NEW"]
    assert nd["removed_nets"] == ["LED_OLD"]
    rewired_refs = {p["pin_ref"]: p for p in nd["rewired_pins"]}
    assert rewired_refs["U1.15"]["old_net"] == "SPI1_MOSI" and rewired_refs["U1.15"]["new_net"] == ""
    assert rewired_refs["U1.21"]["old_net"] == "" and rewired_refs["U1.21"]["new_net"] == "SPI1_MOSI"
    assert rewired_refs["U1.18"]["transition"] == "U1.18: LED_OLD -> PWM_NEW"

    assert nd["mcu_changed"] is True
    assert nd["mcu_summary"]["old_part"] == "STM32F103C8T6"
    assert nd["mcu_summary"]["new_part"] == "STM32F405RGT6"
    assert nd["mcu_summary"]["old_package"] == "LQFP-48"
    assert nd["mcu_summary"]["new_package"] == "LQFP-64"
    mig_by_net = {r["net_name"]: r for r in nd["mcu_pin_migration_table"]}
    assert mig_by_net["SPI1_MOSI"]["status"] == "PIN_MIGRATED"
    assert mig_by_net["SPI1_MOSI"]["old_pin"] == "15" and mig_by_net["SPI1_MOSI"]["new_pin"] == "21"
    assert mig_by_net["PWM_NEW"]["status"] == "NET_REWIRED"

    # Verify all 4 output artifacts were rendered cleanly
    for key in ("json", "markdown", "html", "png"):
        p = Path(res["artifacts"][key])
        assert p.is_file() and p.stat().st_size > 200
    with Image.open(res["artifacts"]["png"]) as im:
        assert im.size == (1800, 960)


def test_unique_id_fallback_dnp_feeder_cost_and_epro2_archive(tmp_path: Path) -> None:
    """Verify fallback Unique-ID matching across designator renames, DNP feeder exclusion, and .epro2 zip input."""
    v1_recs = _stackup_2l_records() + [
        _rec("COMPONENT", "c_ext1", 30, {
            "layerId": 1, "x": 100.0, "y": 100.0, "angle": 0,
            "attrs": {"Unique ID": "uid_same_part", "Designator": "R5", "Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C880001", "JLCPCB Part Class": "Extended Part"},
        }),
        _rec("COMPONENT", "c_ext2", 31, {
            "layerId": 1, "x": 200.0, "y": 100.0, "angle": 0,
            "attrs": {"Unique ID": "uid_dnp_part", "Designator": "R6", "Value": "1kΩ", "Package": "0402", "Supplier Part": "C880002", "JLCPCB Part Class": "Extended Part"},
        }),
    ]
    v2_recs = _stackup_2l_records() + [
        # R5 renamed to R15 by human engineer in EasyEDA, and swapped Extended -> Basic
        _rec("COMPONENT", "c_ext1", 30, {
            "layerId": 1, "x": 100.0, "y": 100.0, "angle": 0,
            "attrs": {"Unique ID": "uid_same_part", "Designator": "R15", "Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C25900", "JLCPCB Part Class": "Basic Part"},
        }),
        # R6 transitioned POPULATED -> DNP (no longer occupies an SMT feeder!)
        _rec("COMPONENT", "c_ext2", 31, {
            "layerId": 1, "x": 200.0, "y": 100.0, "angle": 0,
            "attrs": {"Unique ID": "uid_dnp_part", "Designator": "R6", "Value": "DNP", "Mounted": "No", "Package": "0402", "Supplier Part": "C880002", "JLCPCB Part Class": "Extended Part"},
        }),
    ]
    v1_dir = _write_eprj3(tmp_path / "v1_uid", v1_recs)
    v2_dir = _write_eprj3(tmp_path / "v2_uid", v2_recs)

    # Package V2 as a zipped .epro2 archive
    v2_epro2 = tmp_path / "v2_archive.epro2"
    with zipfile.ZipFile(v2_epro2, "w") as zf:
        zf.writestr("PCB1.epcb2", (v2_dir / "pcb" / "PCB1.epcb2").read_text(encoding="utf-8"))

    res = diff_project_versions(v1_dir / "pcb" / "PCB1.epcb2", v2_epro2, run_preflight_diff=False, run_bus_timing_diff=False)
    bom = res["bom_diff"]
    assert bom["added_components"] == []
    assert bom["removed_components"] == []
    assert len(bom["dnp_transitions"]) == 1
    assert bom["dnp_transitions"][0]["transition"] == "POPULATED -> DNP"
    assert bom["extended_unique_before"] == 2
    assert bom["extended_unique_after"] == 0
    assert bom["estimated_feeder_fee_delta_cny"] == -40.0
    renamed = next(m for m in bom["modified_components"] if m["designator"] == "R15")
    assert renamed["old_designator"] == "R5" and "designator" in renamed["changed_fields"]


# ---------------------------------------------------------------------------
# 2. 2L -> 4L Upgrade + Trace Widening + ARC + Diff-Pair + 45° Serpentine Skew
# ---------------------------------------------------------------------------
def test_2l_to_4l_widening_arc_diffpair_and_serpentine_bus_timing(tmp_path: Path) -> None:
    v1_recs = _stackup_2l_records() + [
        _rec("POUR", "p_l2_gnd", 25, {"netName": "GND", "layerId": 2, "path": _rect_path(10, 10, 1490, 890)}),
        # Power trunk VCC_3V3: 8 mil wide in V1
        _rec("LINE", "pwr_1", 30, {"netName": "VCC_3V3", "layerId": 1, "startX": 100.0, "startY": 100.0, "endX": 600.0, "endY": 100.0, "width": 8.0}),
        # RF net with straight trace only in V1
        _rec("LINE", "rf_1", 31, {"netName": "RF_ANT", "layerId": 1, "startX": 100.0, "startY": 250.0, "endX": 300.0, "endY": 250.0, "width": 11.0}),
        # USB differential pair (poor Zdiff & 60 mil skew in V1)
        _rec("LINE", "udp_1", 35, {"netName": "USB_DP", "layerId": 1, "startX": 100.0, "startY": 420.0, "endX": 560.0, "endY": 420.0, "width": 12.0}),
        _rec("LINE", "udm_1", 36, {"netName": "USB_DM", "layerId": 1, "startX": 100.0, "startY": 438.0, "endX": 500.0, "endY": 438.0, "width": 12.0}),
        # RGMII RX high-speed bus: PHY_RXD0 = 800 mil vs PHY_RXCLK = 460 mil -> skew > 35 ps FAIL in V1
        _rec("LINE", "rxd0", 40, {"netName": "PHY_RXD0", "layerId": 1, "startX": 100.0, "startY": 650.0, "endX": 900.0, "endY": 650.0, "width": 5.0}),
        _rec("LINE", "rxclk", 41, {"netName": "PHY_RXCLK", "layerId": 1, "startX": 100.0, "startY": 720.0, "endX": 560.0, "endY": 720.0, "width": 5.0}),
    ]

    # V2: 4-layer stackup + 2 inner pours + widened VCC_3V3 (24 mil) + ARC bend on RF_ANT + tuned USB diff pair + 45° serpentine on PHY_RXCLK
    serpentine_pts = [
        (100.0, 720.0), (200.0, 720.0),
        (240.0, 760.0), (350.0, 760.0), (390.0, 720.0),
        (430.0, 680.0), (540.0, 680.0), (580.0, 720.0),
        (620.0, 760.0), (710.0, 760.0), (750.0, 720.0),
    ]
    serpentine_lines = [
        _rec("LINE", f"rxclk_s{i}", 50 + i, {
            "netName": "PHY_RXCLK", "layerId": 1,
            "startX": p0[0], "startY": p0[1], "endX": p1[0], "endY": p1[1], "width": 5.0,
        })
        for i, (p0, p1) in enumerate(zip(serpentine_pts, serpentine_pts[1:]))
    ]

    v2_recs = _stackup_4l_records() + [
        _rec("POUR", "p_l15_gnd", 25, {"netName": "GND", "layerId": 15, "path": _rect_path(10, 10, 1490, 890)}),
        _rec("POUR", "p_l17_pwr", 26, {"netName": "VCC_3V3", "layerId": 17, "path": _rect_path(10, 10, 1490, 890)}),
        _rec("POUR", "p_l2_gnd", 27, {"netName": "GND", "layerId": 2, "path": _rect_path(10, 10, 1490, 890)}),
        # VCC_3V3 widened 8 -> 24 mil
        _rec("LINE", "pwr_1", 30, {"netName": "VCC_3V3", "layerId": 1, "startX": 100.0, "startY": 100.0, "endX": 600.0, "endY": 100.0, "width": 24.0}),
        # RF_ANT slimmed for 4L 50-ohm + 90-deg ARC extension + GND via
        _rec("LINE", "rf_1", 31, {"netName": "RF_ANT", "layerId": 1, "startX": 100.0, "startY": 250.0, "endX": 300.0, "endY": 250.0, "width": 6.2}),
        _rec("ARC", "rf_arc1", 32, {"netName": "RF_ANT", "layerId": 1, "startX": 300.0, "startY": 250.0, "endX": 350.0, "endY": 300.0, "angle": 90.0, "width": 6.2}),
        _rec("VIA", "rf_v1", 33, {"netName": "RF_ANT", "centerX": 350.0, "centerY": 300.0, "viaDiameter": 20.0, "holeDiameter": 10.0}),
        # USB diff pair tuned for 4L + matched length (0 mil skew)
        _rec("LINE", "udp_1", 35, {"netName": "USB_DP", "layerId": 1, "startX": 100.0, "startY": 420.0, "endX": 560.0, "endY": 420.0, "width": 5.6}),
        _rec("LINE", "udm_1", 36, {"netName": "USB_DM", "layerId": 1, "startX": 100.0, "startY": 431.6, "endX": 560.0, "endY": 431.6, "width": 5.6}),
        # RGMII RX matched via 45-deg serpentine
        _rec("LINE", "rxd0", 40, {"netName": "PHY_RXD0", "layerId": 1, "startX": 100.0, "startY": 650.0, "endX": 900.0, "endY": 650.0, "width": 5.0}),
        *serpentine_lines,
    ]

    v1_dir = _write_eprj3(tmp_path / "v1_2l", v1_recs, width_mil=1500.0, height_mil=900.0)
    v2_dir = _write_eprj3(tmp_path / "v2_4l", v2_recs, width_mil=1500.0, height_mil=900.0)

    res = diff_project_versions(v1_dir, v2_dir, run_preflight_diff=False, run_bus_timing_diff=True)
    rt = res["routing_and_timing_diff"]
    stk = rt["stackup_diff"]

    assert stk["copper_layers_before"] == 2 and stk["copper_layers_after"] == 4
    assert stk["stackup_transition"] == "2L -> 4L"
    assert stk["pour_count_before"] == 1 and stk["pour_count_after"] == 3
    assert stk["pour_area_delta_mm2"] > 1000.0

    traces = {t["net_name"]: t for t in rt["net_trace_diffs"]}
    assert traces["VCC_3V3"]["change_status"] == "WIDENED"
    assert traces["VCC_3V3"]["old_width_mil"] == 8.0 and traces["VCC_3V3"]["new_width_mil"] == 24.0

    assert traces["RF_ANT"]["new_arc_length_mil"] > 75.0  # pi/2 * 50 ~= 78.54 mil ARC included!
    assert traces["RF_ANT"]["new_length_mil"] == pytest.approx(200.0 + traces["RF_ANT"]["new_arc_length_mil"], abs=0.1)
    assert traces["RF_ANT"]["old_via_count"] == 0 and traces["RF_ANT"]["new_via_count"] == 1

    dp = {d["pair_name"]: d for d in rt["diff_pair_diffs"]}
    assert "USB_DP/USB_DM" in dp
    assert dp["USB_DP/USB_DM"]["changed"] is True
    assert dp["USB_DP/USB_DM"]["old_skew_mil"] == 60.0 and dp["USB_DP/USB_DM"]["new_skew_mil"] == 0.0

    buses = {b["group_name"]: b for b in rt["bus_timing_diffs"]}
    assert "RGMII_PHY_RX" in buses
    rgmii = buses["RGMII_PHY_RX"]
    assert rgmii["passed_before"] is False and rgmii["passed_after"] is True
    assert rgmii["status_transition"] == "FAIL -> PASS"
    assert rgmii["skew_after_ps"] < rgmii["skew_before_ps"]
    assert rgmii["delta_skew_ps"] < -30.0


# ---------------------------------------------------------------------------
# 3. Preflight Risk Convergence: Eliminated vs Newly Introduced Regression
# ---------------------------------------------------------------------------
def test_preflight_risk_elimination_and_regression_detection(tmp_path: Path) -> None:
    base_common = _stackup_2l_records() + [
        _rec("POUR", "p_gnd", 25, {"netName": "GND", "layerId": 2, "path": _rect_path(10, 10, 990, 790)}),
        # Persisting broken net in both V1 and V2
        _rec("PAD", "brk_a", 28, _pad_dict("SIG_BROKEN", 1, "1", 200.0, 600.0)),
        _rec("PAD", "brk_b", 29, _pad_dict("SIG_BROKEN", 1, "2", 700.0, 600.0)),
        # Connected 12V rail pads so C1 sits on VCC_12V <-> GND
        _rec("PAD", "vin_src", 30, _pad_dict("VCC_12V", 1, "1", 200.0, 300.0)),
        _rec("LINE", "vin_ln", 31, {"netName": "VCC_12V", "layerId": 1, "startX": 200.0, "startY": 300.0, "endX": 390.0, "endY": 300.0, "width": 20.0}),
        _rec("PAD", "c1_p1", 32, _pad_dict("VCC_12V", 1, "1", 390.0, 300.0)),
        _rec("PAD", "c1_p2", 33, _pad_dict("GND", 1, "2", 430.0, 300.0)),
        _rec("VIA", "gnd_v", 34, {"netName": "GND", "centerX": 430.0, "centerY": 300.0, "viaDiameter": 24.0, "holeDiameter": 12.0}),
    ]

    # V1: C1 is only 6.3V on VCC_12V -> CAP_VOLTAGE_OVERSTRESS; silkscreen is safely inside board (400, 330)
    v1_recs = base_common + [
        _rec("COMPONENT", "c1", 40, {
            "layerId": 1, "x": 410.0, "y": 300.0, "angle": 0,
            "attrs": {"Designator": "C1", "Value": "10uF", "Voltage Rating": "6.3V", "Package": "0603"},
        }),
        _rec("ATTR", "attr_c1_des", 41, {
            "parentId": "c1", "key": "Designator", "value": "C1",
            "valueVisible": True, "layerId": 3, "x": 400.0, "y": 330.0, "fontSize": 45.0,
        }),
    ]

    # V2: C1 upgraded to 25V (fixes CAP_VOLTAGE_OVERSTRESS!), but silkscreen dragged outside 1000x800 board to x=1120 -> SILKSCREEN_OUT_OF_BOARD!
    v2_recs = base_common + [
        _rec("COMPONENT", "c1", 40, {
            "layerId": 1, "x": 410.0, "y": 300.0, "angle": 0,
            "attrs": {"Designator": "C1", "Value": "10uF", "Voltage Rating": "25V", "Package": "0603"},
        }),
        _rec("ATTR", "attr_c1_des", 41, {
            "parentId": "c1", "key": "Designator", "value": "C1",
            "valueVisible": True, "layerId": 3, "x": 1120.0, "y": 330.0, "fontSize": 45.0,
        }),
    ]

    v1_dir = _write_eprj3(tmp_path / "v1_risk", v1_recs, width_mil=1000.0, height_mil=800.0)
    v2_dir = _write_eprj3(tmp_path / "v2_risk", v2_recs, width_mil=1000.0, height_mil=800.0)

    res = diff_project_versions(v1_dir, v2_dir, run_preflight_diff=True, run_bus_timing_diff=False)
    rk = res["risk_diff"]

    elim_codes = {f["code"] for f in rk["eliminated_findings"]}
    new_codes = {f["code"] for f in rk["newly_introduced_findings"]}
    pers_codes = {f["code"] for f in rk["persisting_findings"]}

    assert "CAP_VOLTAGE_OVERSTRESS" in elim_codes
    assert "SILKSCREEN_OUT_OF_BOARD" in new_codes
    assert "UNROUTED_NET" in pers_codes
    assert rk["eliminated_count"] == len(rk["eliminated_findings"])
    assert rk["newly_introduced_count"] == len(rk["newly_introduced_findings"])


# ---------------------------------------------------------------------------
# 4. Real 8-Layer RK3566 V1 vs Surgical V2 Board Diff & Report Generation
# ---------------------------------------------------------------------------
def test_real_rk3566_v1_vs_surgical_v2_diff() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    v1_epcb2 = repo_root / "output" / "taishanpi_rk3566" / "PCB_RK3566.epcb2"
    v2_epcb2 = repo_root / "output" / "rk3566_surgical_demo" / "patched_project" / "PCB_RK3566.epcb2"
    if not (v1_epcb2.is_file() and v2_epcb2.is_file()):
        pytest.skip("RK3566 V1/V2 demo boards not present in output/")

    report_dir = repo_root / "output" / "rk3566_surgical_demo" / "diff_report"
    res = diff_project_versions(
        v1_epcb2,
        v2_epcb2,
        output_dir=report_dir,
        run_preflight_diff=True,
        run_bus_timing_diff=True,
    )

    # 1) BOM Diff: C258 10V -> 25V + added C902, C903 stitching caps
    bom = res["bom_diff"]
    added_des = sorted(c["designator"] for c in bom["added_components"])
    assert added_des == ["C902", "C903"]

    mod_by_des = {m["designator"]: m for m in bom["modified_components"]}
    assert "C258" in mod_by_des
    assert mod_by_des["C258"]["old_voltage_rating"] == "10V"
    assert mod_by_des["C258"]["new_voltage_rating"] == "25V"

    # 2) High-speed bus picosecond timing diff: RGMII_PHY_RX 35.32 -> 24.52 ps (FAIL -> PASS)
    rt = res["routing_and_timing_diff"]
    assert rt["stackup_diff"]["stackup_transition"] == "8L -> 8L"
    buses = {b["group_name"]: b for b in rt["bus_timing_diffs"]}
    assert "RGMII_PHY_RX" in buses
    rgmii = buses["RGMII_PHY_RX"]
    assert rgmii["skew_before_ps"] == pytest.approx(35.32, abs=0.05)
    assert rgmii["skew_after_ps"] == pytest.approx(24.52, abs=0.05)
    assert rgmii["passed_before"] is False and rgmii["passed_after"] is True
    assert rgmii["status_transition"] == "FAIL -> PASS"

    # 3) 86-Rule Preflight Risk Convergence: 4 eliminated issues, 0 regressions
    rk = res["risk_diff"]
    assert rk["total_before"] - rk["total_after"] == 4
    assert len(rk["eliminated_findings"]) == 4
    assert rk["newly_introduced_findings"] == []
    elim_codes = sorted(f["code"] for f in rk["eliminated_findings"])
    assert elim_codes == [
        "BUS_GROUP_TIMING_SKEW",
        "CAP_VOLTAGE_OVERSTRESS",
        "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP",
        "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP",
    ]

    # 4) Verify generated report artifacts in output/rk3566_surgical_demo/diff_report/
    for fname in ("project_diff.json", "project_diff.md", "report_project_diff.html", "project_diff_visual.png"):
        fpath = report_dir / fname
        assert fpath.is_file() and fpath.stat().st_size > 1000


# ---------------------------------------------------------------------------
# 5. RT-008: TrueType Fonts, Greedy 2D Label De-Overlap, REGION/POUR & Split Viewports
# ---------------------------------------------------------------------------
def test_rt008_truetype_label_deoverlap_keepout_region_and_split_viewports(tmp_path: Path) -> None:
    import numpy as np
    from rf_pilot.engine.project_diff import (
        _compute_single_doc_viewport,
        _is_major_layout_redesign,
        _load_ttf_font,
        _place_callout_rect,
    )
    from rf_pilot.eprj3.parser import parse_epcb2

    # 8a: Verify TrueType font loads at 19px / 13px / 12px and greedy 2D callout placer produces ZERO overlaps
    f19 = _load_ttf_font(19)
    f12 = _load_ttf_font(12)
    assert f19 is not None and f12 is not None

    occ: list[tuple[int, int, int, int]] = []
    panel_box = (36, 130, 876, 918)
    board_box = (64, 150, 848, 890)
    placed_rects: list[tuple[int, int, int, int]] = []
    # Tight passive cluster (C1/C2, C3/C4, C7/C8) + right-border edge capacitor C902
    test_pts = [
        ("C1", 300, 400), ("C2", 304, 402), ("C3", 308, 400), ("C4", 302, 406),
        ("C7", 306, 405), ("C8", 310, 404), ("C902", 842, 500),
    ]
    for _, px, py in test_pts:
        occ.append((px - 8, py - 6, px + 8, py + 6))
    for des, px, py in test_pts:
        tw = max(18, len(des) * 8 + 8)
        rect, _, _, _ = _place_callout_rect(px, py, tw, 16, occ, panel_box, board_box)
        assert rect[0] >= panel_box[0] and rect[1] >= panel_box[1]
        assert rect[2] <= panel_box[2] and rect[3] <= panel_box[3]
        if des == "C902":
            # C902 near right board edge (x=842 vs board_box[2]=848) must steer inward instead of hitting right border!
            assert rect[2] <= board_box[2] - 4, f"Expected C902 callout {rect} inside right board outline {board_box[2]}"
        for prev in placed_rects:
            iw = min(rect[2], prev[2]) - max(rect[0], prev[0])
            ih = min(rect[3], prev[3]) - max(rect[1], prev[1])
            assert iw <= 0 or ih <= 0, f"Callout overlap detected between {rect} and {prev}"
        placed_rects.append(rect)

    # 8b: Added PROHIBIT antenna keepout REGION + resized POUR outline
    v1_keepout_recs = _stackup_2l_records() + [
        _rec("POUR", "p_top_gnd", 25, {"netName": "GND", "layerId": 1, "path": _rect_path(20, 20, 1180, 780)}),
        _rec("COMPONENT", "u7", 30, {
            "layerId": 1, "x": 950.0, "y": 620.0, "angle": 0,
            "attrs": {"Designator": "U7", "Value": "ESP32-WROOM-32E", "Package": "MODULE"},
        }),
    ]
    v2_keepout_recs = _stackup_2l_records() + [
        # Resized pour leaving antenna cutout + explicit all-layer PROHIBIT antenna keepout REGION
        _rec("POUR", "p_top_gnd", 25, {"netName": "GND", "layerId": 1, "path": _rect_path(20, 20, 820, 780)}),
        _rec("REGION", "rg_u7_ant", 28, {
            "layerId": 12, "regionType": "PROHIBIT", "name": "U7_ANT_KEEPOUT",
            "prohibitTypes": ["COPPER", "TRACK", "VIA"],
            "path": _rect_path(840.0, 500.0, 1180.0, 780.0),
        }),
        _rec("COMPONENT", "u7", 30, {
            "layerId": 1, "x": 950.0, "y": 620.0, "angle": 0,
            "attrs": {"Designator": "U7", "Value": "ESP32-WROOM-32E", "Package": "MODULE"},
        }),
    ]
    v1_ko = _write_eprj3(tmp_path / "v1_wifi", v1_keepout_recs)
    v2_ko = _write_eprj3(tmp_path / "v2_wifi", v2_keepout_recs)
    ko_out = tmp_path / "wifi_diff_out"
    res_ko = diff_project_versions(v1_ko, v2_ko, output_dir=ko_out, run_preflight_diff=False, run_bus_timing_diff=False)

    assert res_ko["summary"]["has_changes"] is True
    rg_d = res_ko["routing_and_timing_diff"]["region_diff"]
    pr_d = res_ko["routing_and_timing_diff"]["pour_diff"]
    assert rg_d["changed"] is True and rg_d["added_count"] == 1 and rg_d["removed_count"] == 0
    assert pr_d["changed"] is True and pr_d["added_or_resized_count"] == 1

    html_txt = Path(res_ko["artifacts"]["html"]).read_text(encoding="utf-8")
    assert "KEEPOUT" in html_txt and "khatch_v2" in html_txt
    with Image.open(res_ko["artifacts"]["png"]) as im_ko:
        arr_ko = np.asarray(im_ko.convert("RGB"), dtype=np.int32)
        # Bright amber cross-hatch pixels (R>220, G>150, B<70) must be prominent in right V2 panel (x >= 914)
        v2_amber_px = int(np.sum((arr_ko[:, 914:, 0] > 210) & (arr_ko[:, 914:, 1] > 145) & (arr_ko[:, 914:, 2] < 80)))
        assert v2_amber_px > 250, f"Expected prominent amber cross-hatched keepout in V2 panel, got {v2_amber_px} px"

    # 8c: Major outline expansion (>40%) -> independent auto-fitted viewports + suppress cross-board move spiderwebs
    v1_small = _write_eprj3(
        tmp_path / "v1_small",
        _stackup_2l_records() + [
            _rec("COMPONENT", "c1", 30, {"layerId": 1, "x": 120.0, "y": 110.0, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF", "Package": "0402"}}),
        ],
        width_mil=600.0,
        height_mil=420.0,
    )
    v2_large = _write_eprj3(
        tmp_path / "v2_large",
        _stackup_4l_records() + [
            _rec("COMPONENT", "c1", 30, {"layerId": 1, "x": 1420.0, "y": 980.0, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF", "Package": "0402"}}),
        ],
        width_mil=1600.0,
        height_mil=1120.0,
    )
    split_out = tmp_path / "split_diff_out"
    res_split = diff_project_versions(v1_small, v2_large, output_dir=split_out, run_preflight_diff=False, run_bus_timing_diff=False)
    doc_s1 = parse_epcb2(v1_small / "pcb" / "PCB1.epcb2")
    doc_s2 = parse_epcb2(v2_large / "pcb" / "PCB1.epcb2")
    assert _is_major_layout_redesign(doc_s1, doc_s2, res_split) is True

    vp1 = _compute_single_doc_viewport(doc_s1, 860.0, 830.0, margin_px=38.0)
    vp2 = _compute_single_doc_viewport(doc_s2, 860.0, 830.0, margin_px=38.0)
    assert vp1[2] > 2.0 * vp2[2], f"Expected independent V1 auto-fit scale ({vp1[2]}) >> V2 scale ({vp2[2]})"

    split_html = Path(res_split["artifacts"]["html"]).read_text(encoding="utf-8")
    assert "[Auto-Fit]" in split_html
    assert 'stroke-dasharray="4 2"' not in split_html, "Expected misleading cross-board green move vector spiderwebs to be suppressed"

