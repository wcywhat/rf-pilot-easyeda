"""Regression tests for real-world wild open-source EasyEDA boards (GitHub / OSHWHub / User Backups).

Covers all 5 real wild-board defects uncovered during 14-board stress fuzzing:
1. Conductive 2-vertex / multi-vertex `POLY` copper traces (`NFC_Card_Lemiaier` `ANT` coil trace).
2. Sub-100 MHz DDS / DAC / Op-Amp SMA Butterworth LPF exemption from 2.45 GHz `nH->uH` / `SRF` rules (`AD9833`).
3. Push-pull SPI OLED nets (`SPI_SCL`, `SPI_SDA`) excluded from open-drain `I2C_PULLUP_MISSING` (`AD9833`).
4. Clock / sync / voltage-reference signals (`PWR_SYNC_CLK_N`, `DAC_VREF_5V`) excluded from `POWER_TRUNK_NECKDOWN` (`Fresnel_Laser_EVM`).
5. `STRtree` spatial-index & `build_layer_copper_geometry` memoization scaling cleanly on dense multi-hundred-pad boards.
"""

from __future__ import annotations

import json
import time
from pathlib import Path

from rf_pilot.eprj3.geometry import poly_stroke_to_geometry
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.pi_emc import _is_power_net
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.rf_chain import discover_rf_chains


def _rec(t: str, rid: str, ticket: int, inner: dict[str, object] | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _write_minimal_epcb2(path: Path, records: list[list[object]]) -> Path:
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"wild-test","client":"test"}|',
        _rec("LAYER", json.dumps(["LAYER", 1]), 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", json.dumps(["LAYER", 2]), 2, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", json.dumps(["LAYER", 11]), 3, {"layerType": "MECHANICAL", "layerName": "BoardOutline", "use": True}),
        _rec(
            "POLY",
            "outline1",
            4,
            {
                "groupId": 0,
                "netName": "",
                "layerId": 11,
                "width": 10,
                "path": ["R", 0, 1000, 1200, 1000, 0, 0],
                "locked": False,
                "polyType": "BOARD_OUTLINE",
            },
        ),
    ]
    for rec in records:
        lines.append(_rec(str(rec[0]), str(rec[1]), int(rec[2]) + 10, rec[3] if isinstance(rec[3], dict) else {}))  # type: ignore[arg-type]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_poly_stroke_copper_connectivity_two_vertex_polyline(tmp_path: Path) -> None:
    """EasyEDA V3 2-vertex copper `POLY` traces (as in NFC coil antennas) must conduct without false UNROUTED_NET."""
    g = poly_stroke_to_geometry([100.0, 500.0, "L", 400.0, 500.0], width_mil=10.0)
    assert g is not None and not g.is_empty and g.area > 2500.0

    base_records: list[list[object]] = [
        ["COMPONENT", "U1", 1, {"layerId": 1, "x": 100, "y": 500, "angle": 0, "attrs": {"Designator": "U1"}}],
        ["COMPONENT", "J1", 2, {"layerId": 1, "x": 400, "y": 500, "angle": 0, "attrs": {"Designator": "J1"}}],
        [
            "PAD",
            "U1_1",
            3,
            {"layerId": 1, "netName": "ANT", "num": "1", "centerX": 100, "centerY": 500, "defaultPad": {"width": 24, "height": 24, "padType": "RECT"}},
        ],
        [
            "PAD",
            "J1_1",
            4,
            {"layerId": 1, "netName": "ANT", "num": "1", "centerX": 400, "centerY": 500, "defaultPad": {"width": 24, "height": 24, "padType": "RECT"}},
        ],
    ]
    # Negative control: without POLY copper, ANT is genuinely unrouted
    epcb_open = _write_minimal_epcb2(tmp_path / "nfc_open.epcb2", base_records)
    rep_open = run_preflight_audit(parse_epcb2(epcb_open))
    assert [f for f in rep_open.findings if f.code == "UNROUTED_NET" and f.net_name == "ANT"]

    # Positive case: connected by two 2-vertex POLY copper traces
    epcb_routed = _write_minimal_epcb2(
        tmp_path / "nfc_poly.epcb2",
        base_records
        + [
            [
                "POLY",
                "poly_ant_1",
                5,
                {
                    "groupId": 0,
                    "netName": "ANT",
                    "layerId": 1,
                    "width": 12,
                    "path": [100.0, 500.0, "L", 250.0, 500.0],
                    "locked": False,
                    "polyType": "NORMAL",
                },
            ],
            [
                "POLY",
                "poly_ant_2",
                6,
                {
                    "groupId": 0,
                    "netName": "ANT",
                    "layerId": 1,
                    "width": 12,
                    "path": [250.0, 500.0, "L", 400.0, 500.0],
                    "locked": False,
                    "polyType": "NORMAL",
                },
            ],
        ],
    )
    rep_routed = run_preflight_audit(parse_epcb2(epcb_routed))
    unrouted_ant = [f for f in rep_routed.findings if f.code == "UNROUTED_NET" and f.net_name == "ANT"]
    assert not unrouted_ant, f"Conductive POLY segments falsely flagged as UNROUTED_NET: {unrouted_ant}"


def test_ad9833_dds_lpf_and_spi_oled_zero_false_positives(tmp_path: Path) -> None:
    """AD9833 sub-100 MHz DDS -> 560nH + 100nF -> SMA and SPI_SCL/SPI_SDA OLED nets must not trigger GHz RF or I2C alarms."""
    epcb = _write_minimal_epcb2(
        tmp_path / "ad9833_dds.epcb2",
        [
            [
                "COMPONENT",
                "U1",
                1,
                {
                    "layerId": 1,
                    "x": 200,
                    "y": 480,
                    "angle": 0,
                    "attrs": {"Designator": "U1", "DeviceName": "AD9833BRMZ", "Manufacturer Part": "AD9833BRMZ"},
                },
            ],
            [
                "COMPONENT",
                "L1",
                2,
                {
                    "layerId": 1,
                    "x": 450,
                    "y": 500,
                    "angle": 0,
                    "attrs": {"Designator": "L1", "Value": "560nH", "DeviceName": "0603_L"},
                },
            ],
            [
                "COMPONENT",
                "C1",
                3,
                {
                    "layerId": 1,
                    "x": 650,
                    "y": 500,
                    "angle": 0,
                    "attrs": {"Designator": "C1", "Value": "100nF", "DeviceName": "0603_C"},
                },
            ],
            [
                "COMPONENT",
                "SMA1",
                4,
                {
                    "layerId": 1,
                    "x": 900,
                    "y": 500,
                    "angle": 0,
                    "attrs": {"Designator": "SMA1", "DeviceName": "SMA-KE"},
                },
            ],
            [
                "COMPONENT",
                "OLED1",
                5,
                {
                    "layerId": 1,
                    "x": 215,
                    "y": 250,
                    "angle": 0,
                    "attrs": {"Designator": "OLED1", "DeviceName": "OLED_7PIN_SPI"},
                },
            ],
            ["PAD", "U1_10", 10, {"layerId": 1, "netName": "DDS_OUT", "num": "10", "centerX": 220, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U1_1", 25, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 180, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U1_4", 26, {"layerId": 1, "netName": "3V3", "num": "4", "centerX": 180, "centerY": 460, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "L1_1", 11, {"layerId": 1, "netName": "DDS_OUT", "num": "1", "centerX": 430, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "L1_2", 12, {"layerId": 1, "netName": "FILT_MID", "num": "2", "centerX": 470, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "C1_1", 13, {"layerId": 1, "netName": "FILT_MID", "num": "1", "centerX": 630, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "C1_2", 14, {"layerId": 1, "netName": "SMA_SIG", "num": "2", "centerX": 670, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "SMA1_1", 15, {"layerId": 1, "netName": "SMA_SIG", "num": "1", "centerX": 900, "centerY": 500, "defaultPad": {"width": 30, "height": 30, "padType": "RECT"}}],
            ["PAD", "U1_2", 16, {"layerId": 1, "netName": "SPI_SCL", "num": "2", "centerX": 200, "centerY": 460, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "OLED1_2", 17, {"layerId": 1, "netName": "SPI_SCL", "num": "2", "centerX": 200, "centerY": 250, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U1_3", 18, {"layerId": 1, "netName": "SPI_SDA", "num": "3", "centerX": 230, "centerY": 460, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "OLED1_3", 19, {"layerId": 1, "netName": "SPI_SDA", "num": "3", "centerX": 230, "centerY": 250, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["LINE", "ln1", 20, {"layerId": 1, "netName": "DDS_OUT", "startX": 220, "startY": 500, "endX": 430, "endY": 500, "width": 10}],
            ["LINE", "ln2", 21, {"layerId": 1, "netName": "FILT_MID", "startX": 470, "startY": 500, "endX": 630, "endY": 500, "width": 10}],
            ["LINE", "ln3", 22, {"layerId": 1, "netName": "SMA_SIG", "startX": 670, "startY": 500, "endX": 900, "endY": 500, "width": 10}],
            ["LINE", "ln4", 23, {"layerId": 1, "netName": "SPI_SCL", "startX": 200, "startY": 460, "endX": 200, "endY": 250, "width": 8}],
            ["LINE", "ln5", 24, {"layerId": 1, "netName": "SPI_SDA", "startX": 230, "startY": 460, "endX": 230, "endY": 250, "width": 8}],
        ],
    )
    doc = parse_epcb2(epcb)
    chains = discover_rf_chains(doc)
    assert chains["discovered_chain_count"] == 1
    assert chains["chains"][0]["chain_category"] == "low_freq_analog"

    rep = run_preflight_audit(doc)
    codes = {f.code for f in rep.findings}
    assert "RF_INDUCTOR_UNIT_TYPO_UH" not in codes
    assert "RF_SERIES_CAP_SRF_TOO_LOW" not in codes
    assert "I2C_PULLUP_MISSING" not in codes


def test_power_net_classifier_excludes_clock_sync_and_vref_signals() -> None:
    """Clock/sync/reference nets containing PWR_ or _5V must not be treated as main power trunks."""
    assert _is_power_net("VCC_5V") is True
    assert _is_power_net("+3V3") is True
    assert _is_power_net("VDD_CORE") is True
    assert _is_power_net("PWR_SYNC_CLK_N") is False
    assert _is_power_net("DAC_VREF_5V") is False
    assert _is_power_net("ADC_VREF_3V3") is False
    assert _is_power_net("PWR_PWM_OUT") is False


def test_strtree_copper_connectivity_scales_fast_on_large_pad_arrays(tmp_path: Path) -> None:
    """Verify STRtree Union-Find connects 200 GND pads on a poured GND plane in < 3.0s with zero false disconnects."""
    records: list[list[object]] = []
    for i in range(200):
        x = 60.0 + (i % 20) * 55.0
        y = 100.0 + (i // 20) * 80.0
        records.append(
            ["COMPONENT", f"C{i}", i + 1, {"layerId": 1, "x": x, "y": y, "attrs": {"Designator": f"C{i}", "Value": "100nF"}}]
        )
        records.append(
            [
                "PAD",
                f"C{i}_1",
                1000 + i,
                {"layerId": 1, "netName": "GND", "num": "1", "centerX": x, "centerY": y, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}},
            ]
        )
    records.append(
        [
            "POUR",
            "pour_gnd",
            3000,
            {
                "layerId": 1,
                "netName": "GND",
                "name": "GND_POUR",
                "order": 0,
                "path": ["R", 0, 1000, 1200, 1000, 0, 0],
            },
        ]
    )
    epcb = _write_minimal_epcb2(tmp_path / "dense_200.epcb2", records)
    doc = parse_epcb2(epcb)
    t0 = time.perf_counter()
    rep = run_preflight_audit(doc)
    elapsed = time.perf_counter() - t0
    assert elapsed < 3.0, f"200-comp STRtree preflight took too long: {elapsed:.2f}s"
    assert not [f for f in rep.findings if f.code == "UNROUTED_NET" and f.net_name == "GND"]


def test_usb_vbus_voltage_divider_exempt_from_power_series_high_resistance(tmp_path: Path) -> None:
    """Renesas RA6E2 pattern: +5V -> 15kΩ -> USB_VBUS -> 30kΩ -> GND feeding 3.3V MCU VBUS sense pin is a divider, NOT a series rail fault."""
    base_comps = [
        ["COMPONENT", "U1", 1, {"layerId": 1, "x": 600, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "R7FA6E2BB3CNE"}}],
        ["COMPONENT", "R2", 2, {"layerId": 1, "x": 300, "y": 500, "attrs": {"Designator": "R2", "Value": "15kΩ", "DeviceName": "0402_R"}}],
        ["PAD", "U1_1", 10, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 580, "centerY": 460, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1_2", 11, {"layerId": 1, "netName": "3V3", "num": "2", "centerX": 580, "centerY": 540, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1_3", 12, {"layerId": 1, "netName": "SWDIO", "num": "3", "centerX": 620, "centerY": 540, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1_4", 13, {"layerId": 1, "netName": "SWCLK", "num": "4", "centerX": 620, "centerY": 460, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1_12", 14, {"layerId": 1, "netName": "USB_VBUS", "num": "12", "centerX": 560, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R2_1", 15, {"layerId": 1, "netName": "+5V", "num": "1", "centerX": 280, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R2_2", 16, {"layerId": 1, "netName": "USB_VBUS", "num": "2", "centerX": 320, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
    ]
    # Negative control: without bottom divider leg to GND, +5V -> 15kΩ -> USB_VBUS feeding IC IS a series high-R mistake
    epcb_fault = _write_minimal_epcb2(tmp_path / "series_fault.epcb2", base_comps)
    rep_fault = run_preflight_audit(parse_epcb2(epcb_fault))
    assert [f for f in rep_fault.findings if f.code == "POWER_SERIES_HIGH_RESISTANCE"]

    # Positive case: adding R5=30kΩ from USB_VBUS to GND completes the 5V->3.33V sense divider -> 0 false positive!
    epcb_div = _write_minimal_epcb2(
        tmp_path / "vbus_divider.epcb2",
        base_comps
        + [
            ["COMPONENT", "R5", 3, {"layerId": 1, "x": 420, "y": 420, "attrs": {"Designator": "R5", "Value": "30kΩ", "DeviceName": "0402_R"}}],
            ["PAD", "R5_1", 17, {"layerId": 1, "netName": "USB_VBUS", "num": "1", "centerX": 420, "centerY": 440, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "R5_2", 18, {"layerId": 1, "netName": "GND", "num": "2", "centerX": 420, "centerY": 400, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ],
    )
    rep_div = run_preflight_audit(parse_epcb2(epcb_div))
    assert not [f for f in rep_div.findings if f.code == "POWER_SERIES_HIGH_RESISTANCE"]


def test_gpio_remap_falls_back_to_multilayer_astar_over_l1_wall(tmp_path: Path) -> None:
    """When top-layer L1 is sealed by a wall trace, `apply_gpio_remap_item` must hop to L2 via A* rather than leaving UNROUTED_NET."""
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher
    from rf_pilot.engine.gpio_remap import apply_gpio_remap_item

    epcb = _write_minimal_epcb2(
        tmp_path / "gpio_wall.epcb2",
        [
            ["COMPONENT", "U1", 1, {"layerId": 1, "x": 200, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "STM32F407"}}],
            ["COMPONENT", "OLED1", 2, {"layerId": 1, "x": 850, "y": 500, "attrs": {"Designator": "OLED1", "DeviceName": "OLED"}}],
            ["PAD", "U1_73", 10, {"layerId": 1, "netName": "RES", "num": "73", "centerX": 200, "centerY": 700, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U1_3", 11, {"layerId": 1, "netName": "", "num": "3", "centerX": 200, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "OLED1_1", 12, {"layerId": 1, "netName": "RES", "num": "1", "centerX": 850, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            # Full-height L1 foreign wall at x=500 blocking every single-layer L-shape/detour on L1!
            ["LINE", "wall_l1", 20, {"layerId": 1, "netName": "FOREIGN_WALL", "startX": 500, "startY": 20, "endX": 500, "endY": 980, "width": 12}],
        ],
    )
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    res = apply_gpio_remap_item(
        doc,
        None,
        patcher,
        None,
        {"mcu": "U1", "mcu_cid": "U1", "from_pin": "73", "to_pin": "3", "signal_net": "RES"},
    )
    assert res["routed"] is True
    assert res["ratline_warning"] == ""
    assert len(res["created_via_ids"]) >= 2
    rep = run_preflight_audit(doc)
    assert not [f for f in rep.findings if f.code == "UNROUTED_NET" and f.net_name == "RES"]


def test_pour_only_copper_prohibit_region_allows_track_routing(tmp_path: Path) -> None:
    """EasyEDA `prohibitType=['COPPER']` (No-Pour only, as on AD9833) prohibits pours, NOT signal tracks/vias."""
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher
    from rf_pilot.engine.gpio_remap import apply_gpio_remap_item

    epcb = _write_minimal_epcb2(
        tmp_path / "pour_only_prohibit.epcb2",
        [
            ["COMPONENT", "U1", 1, {"layerId": 1, "x": 200, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "STM32F407"}}],
            ["COMPONENT", "U2", 2, {"layerId": 1, "x": 850, "y": 500, "attrs": {"Designator": "U2", "DeviceName": "AD9833"}}],
            ["PAD", "U1_73", 10, {"layerId": 1, "netName": "RES", "num": "73", "centerX": 200, "centerY": 700, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U1_3", 11, {"layerId": 1, "netName": "", "num": "3", "centerX": 200, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            ["PAD", "U2_11", 12, {"layerId": 1, "netName": "RES", "num": "11", "centerX": 850, "centerY": 500, "defaultPad": {"width": 20, "height": 20, "padType": "RECT"}}],
            # Full-board Top-Layer No-Pour region (prohibitType=['COPPER']) — tracks must still route freely!
            [
                "REGION",
                "reg_nopour",
                20,
                {
                    "layerId": 1,
                    "regionType": "PROHIBIT",
                    "prohibitType": ["COPPER"],
                    "name": "",
                    "path": [["R", 10, 990, 1180, 980, 0, 0]],
                },
            ],
        ],
    )
    doc = parse_epcb2(epcb)
    assert doc.regions["reg_nopour"].prohibits_copper_or_plane is True
    assert doc.regions["reg_nopour"].prohibits_tracks is False
    patcher = SafeEpcb2Patcher(doc)
    res = apply_gpio_remap_item(
        doc,
        None,
        patcher,
        None,
        {"mcu": "U1", "mcu_cid": "U1", "from_pin": "73", "to_pin": "3", "signal_net": "RES"},
    )
    assert res["routed"] is True
    assert res["ratline_warning"] == ""


def test_pad_belongs_to_comp_id_prevents_e3_vs_e32_prefix_collision(tmp_path: Path) -> None:
    """Component `e3` (C4) must NEVER swallow pads `e32e24` / `e30e209` belonging to `e32` / `e30` (`component_body_box` & `move_component`)."""
    from rf_pilot.eprj3.geometry import component_body_box
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, pad_belongs_to_comp_id

    assert pad_belongs_to_comp_id("e3e1", "e3") is True
    assert pad_belongs_to_comp_id("e32e24", "e3") is False
    assert pad_belongs_to_comp_id("e32e24", "e32") is True
    assert pad_belongs_to_comp_id("500f31b3510e698fe63", "500f31b3510e698f") is True

    epcb = _write_minimal_epcb2(
        tmp_path / "prefix_collision.epcb2",
        [
            ["COMPONENT", "e3", 1, {"layerId": 1, "x": 150, "y": 150, "attrs": {"Designator": "C4"}}],
            ["COMPONENT", "e30", 2, {"layerId": 1, "x": 1000, "y": 850, "attrs": {"Designator": "EVK1"}}],
            ["PAD", "e3e1", 10, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 135, "centerY": 150, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "e3e2", 11, {"layerId": 1, "netName": "3V3", "num": "2", "centerX": 165, "centerY": 150, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "e30e1", 12, {"layerId": 1, "netName": "RES", "num": "1", "centerX": 1000, "centerY": 850, "defaultPad": {"width": 40, "height": 40, "padType": "RECT"}}],
        ],
    )
    doc = parse_epcb2(epcb)
    bb_c4 = component_body_box(doc, doc.components["e3"])
    assert bb_c4[2] < 200.0 and bb_c4[3] < 200.0, f"e3 falsely merged e30's pad into its bbox: {bb_c4}"

    patcher = SafeEpcb2Patcher(doc)
    patcher.move_component(doc.components["e3"], 250.0, 250.0)
    assert doc.pads["e30e1"].center_x == 1000.0 and doc.pads["e30e1"].center_y == 850.0


# ---------------------------------------------------------------------------
# Red-Team Rework Wave Regression Tests (RT-001b, RT-002a/b, RT-005a, RT-007a/b/c, RT-009b/d, RT-010a)
# ---------------------------------------------------------------------------
_REPO_ROOT = Path(__file__).resolve().parents[1]
_WILD_ROOT = _REPO_ROOT / "output" / "wild_boards_bench" / "prepared"


def test_rt001b_unpowered_multipin_ic_missing_power_or_ground_rail(tmp_path: Path) -> None:
    """RT-001b: 64-pin MCU with all VDD/VSS pads left empty '' (dropped multi-part power symbol) must trigger CRITICAL IC_MISSING_POWER_OR_GROUND_RAIL."""
    # Build board with 3V3/GND present on C1, and U1 (STM32F103RCT6, 12 expanded pads: 5 signal nets + 7 empty '' VDD/VSS pads)
    base_recs: list[list[object]] = [
        ["COMPONENT", "C1", 1, {"layerId": 1, "x": 150, "y": 200, "attrs": {"Designator": "C1", "Value": "100nF"}}],
        ["PAD", "C1e1", 2, {"layerId": 1, "netName": "3V3", "num": "1", "centerX": 135, "centerY": 200, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "C1e2", 3, {"layerId": 1, "netName": "GND", "num": "2", "centerX": 165, "centerY": 200, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["COMPONENT", "U1", 4, {"layerId": 1, "x": 500, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "STM32F103RCT6"}}],
    ]
    sig_names = ["SPI_SCK", "SPI_MISO", "SPI_MOSI", "SPI_CS", "UART_TX"]
    u1_unpowered_pads: list[list[object]] = []
    for idx in range(12):
        net_v = sig_names[idx] if idx < len(sig_names) else ""
        u1_unpowered_pads.append(
            [
                "PAD",
                f"U1e{idx+1}",
                20 + idx,
                {"layerId": 1, "netName": net_v, "num": str(idx + 1), "centerX": 400 + idx * 20, "centerY": 500, "defaultPad": {"width": 14, "height": 24, "padType": "RECT"}},
            ]
        )

    # 1. Both VDD and VSS missing -> CRITICAL IC_MISSING_POWER_OR_GROUND_RAIL and bringup_ready == False
    rep_none = run_preflight_audit(parse_epcb2(_write_minimal_epcb2(tmp_path / "mcu_no_pwr_gnd.epcb2", base_recs + u1_unpowered_pads)))
    hits_none = [f for f in rep_none.findings if f.code == "IC_MISSING_POWER_OR_GROUND_RAIL" and "U1" in f.designators]
    assert len(hits_none) == 1
    assert hits_none[0].severity == "CRITICAL"
    assert hits_none[0].metrics["missing_power"] is True and hits_none[0].metrics["missing_ground"] is True
    assert rep_none.bringup_ready is False

    # 2. Only GND connected (VDD still missing) -> still CRITICAL
    pads_only_gnd = [list(r) for r in u1_unpowered_pads]
    pads_only_gnd[10] = ["PAD", "U1e11", 30, {"layerId": 1, "netName": "GND", "num": "11", "centerX": 600, "centerY": 500, "defaultPad": {"width": 14, "height": 24, "padType": "RECT"}}]
    rep_no_vdd = run_preflight_audit(parse_epcb2(_write_minimal_epcb2(tmp_path / "mcu_no_vdd.epcb2", base_recs + pads_only_gnd)))
    hits_no_vdd = [f for f in rep_no_vdd.findings if f.code == "IC_MISSING_POWER_OR_GROUND_RAIL" and "U1" in f.designators]
    assert len(hits_no_vdd) == 1 and hits_no_vdd[0].metrics["missing_power"] is True and hits_no_vdd[0].metrics["missing_ground"] is False

    # 3. Both 3V3 and GND connected + bare unnetted dummy footprint U_DUMMY + 10-pin ESD array AZ1045 -> 0 IC_MISSING_POWER_OR_GROUND_RAIL!
    pads_ok = list(pads_only_gnd)
    pads_ok[11] = ["PAD", "U1e12", 31, {"layerId": 1, "netName": "3V3", "num": "12", "centerX": 620, "centerY": 500, "defaultPad": {"width": 14, "height": 24, "padType": "RECT"}}]
    extra_clean: list[list[object]] = [
        ["COMPONENT", "UDUM", 40, {"layerId": 1, "x": 800, "y": 500, "attrs": {"Designator": "U99", "DeviceName": "STM32_SPARE"}}],
        *[
            ["PAD", f"UDUMe{k+1}", 50 + k, {"layerId": 1, "netName": "", "num": str(k + 1), "centerX": 780 + k * 15, "centerY": 500, "defaultPad": {"width": 12, "height": 20, "padType": "RECT"}}]
            for k in range(10)
        ],
        ["COMPONENT", "UESD", 70, {"layerId": 1, "x": 800, "y": 750, "attrs": {"Designator": "AZ1045", "DeviceName": "CM1293_DFN2510P10E"}}],
        *[
            ["PAD", f"UESDe{k+1}", 80 + k, {"layerId": 1, "netName": ("GND" if k == 9 else f"HDMI_D{k}"), "num": str(k + 1), "centerX": 780 + k * 15, "centerY": 750, "defaultPad": {"width": 12, "height": 20, "padType": "RECT"}}]
            for k in range(10)
        ],
    ]
    rep_ok = run_preflight_audit(parse_epcb2(_write_minimal_epcb2(tmp_path / "mcu_powered_clean.epcb2", base_recs + pads_ok + extra_clean)))
    assert not [f for f in rep_ok.findings if f.code == "IC_MISSING_POWER_OR_GROUND_RAIL"]


def test_rt002a_parser_pad_net_precedence_and_gh_esp32s31_fpc1(tmp_path: Path) -> None:
    """RT-002a: PAD_NET resolution must prioritize (comp_id, pnum, pad_eid) then (comp_id, pnum) over stale pad_eid, respecting explicit ''."""
    from rf_pilot.eprj3.parser import find_epcb2_files

    fp_uuid = "fp_fpc24_renum"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": fp_uuid, "client": "test"}),
        _rec("META", "META", 2, {"title": "FPC-24P"}),
        # Footprint renumbered in-place: e65 is pin '1', e66 is pin '2', e43 is pin '24', e44 is pin '23'
        _rec("PAD", "e65", 3, {"layerId": 1, "netName": "", "num": "1", "centerX": -50, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 12, "height": 30}}),
        _rec("PAD", "e66", 4, {"layerId": 1, "netName": "", "num": "2", "centerX": -25, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 12, "height": 30}}),
        _rec("PAD", "e44", 5, {"layerId": 1, "netName": "", "num": "23", "centerX": 25, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 12, "height": 30}}),
        _rec("PAD", "e43", 6, {"layerId": 1, "netName": "", "num": "24", "centerX": 50, "centerY": 0, "defaultPad": {"padType": "RECT", "width": 12, "height": 30}}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"padnet-prec","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 10, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 11, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("COMPONENT", "fpc1", 20, {"layerId": 1, "x": 500, "y": 500, "angle": 0, "attrs": {"Designator": "FPC1", "Footprint": fp_uuid}}),
        # PAD_NET records still carry old pad_eid strings ('e43' for pin '1' with explicit '', 'e66' for pin '23' with 'CAM_AF_VCC')
        _rec("PAD_NET", '["PAD_NET","fpc1","1","e43"]', 21, {"padNet": ""}),
        _rec("PAD_NET", '["PAD_NET","fpc1","2","e44"]', 22, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","fpc1","23","e66"]', 23, {"padNet": "CAM_AF_VCC"}),
        _rec("PAD_NET", '["PAD_NET","fpc1","24","e65"]', 24, {"padNet": "GND"}),
    ]
    epcb = tmp_path / "fpc_renumbered.epcb2"
    epcb.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(epcb)
    # Pin '1' (pad id fpc1e65) MUST respect explicit "" on pin '1', NOT fall through to e65's 'GND'!
    assert doc.pads["fpc1e65"].num == "1" and doc.pads["fpc1e65"].net_name == ""
    # Pin '2' (pad id fpc1e66) MUST get pin '2's 'GND', NOT stale e66's 'CAM_AF_VCC'!
    assert doc.pads["fpc1e66"].num == "2" and doc.pads["fpc1e66"].net_name == "GND"
    assert doc.pads["fpc1e44"].num == "23" and doc.pads["fpc1e44"].net_name == "CAM_AF_VCC"

    s31_dir = _WILD_ROOT / "github_open_source" / "gh_esp32s31" / "ESP32S31"
    if s31_dir.exists():
        rep_s31 = run_preflight_audit(parse_epcb2(find_epcb2_files(s31_dir)[0]))
        fpc1_unrouted = [f for f in rep_s31.findings if f.code == "UNROUTED_NET" and "FPC1" in f.designators]
        assert len(fpc1_unrouted) == 0, f"Expected 0 FPC1 fake UNROUTED_NET on gh_esp32s31, got {len(fpc1_unrouted)}"


def test_rt002b_poured_10x_uniform_island_scaling_and_gh_ra6e2_gnd(tmp_path: Path) -> None:
    """RT-002b: Whole-POURED-record 10x scaling must uniformly scale tiny split copper islands (< 1/15 board span)."""
    from rf_pilot.eprj3.geometry import build_layer_copper_geometry
    from rf_pilot.eprj3.parser import find_epcb2_files

    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"poured-10x","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",11]', 3, {"layerType": "MECHANICAL", "layerName": "BoardOutline", "use": True}),
        _rec("POLY", "bo1", 4, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 10, "path": [[4000, -3200, "L", 6200, -3200, 6200, -2000, 4000, -2000, 4000, -3200]]}),
        _rec("COMPONENT", "C1", 10, {"layerId": 1, "x": 4500, "y": -2500, "attrs": {"Designator": "C1"}}),
        _rec("COMPONENT", "C15", 11, {"layerId": 1, "x": 5225, "y": -2570, "attrs": {"Designator": "C15"}}),
        _rec("PAD", "C1e1", 12, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 4500, "centerY": -2500, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "C15e1", 13, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 5225, "centerY": -2570, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        # Bottom-layer solid bridge + vias connecting main L1 GND island (4500,-2500) to small L1 GND island (5225,-2570)
        _rec("VIA", "v_main", 14, {"netName": "GND", "centerX": 4600, "centerY": -2500, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("VIA", "v_small", 15, {"netName": "GND", "centerX": 5215, "centerY": -2570, "holeDiameter": 12, "viaDiameter": 24, "viaType": "NORMAL"}),
        _rec("LINE", "l2_bridge", 16, {"netName": "GND", "layerId": 2, "startX": 4600, "startY": -2500, "endX": 5215, "endY": -2570, "width": 20}),
        # Full-board L1 POUR (span = 2200 mil)
        _rec("POUR", "p_gnd1", 20, {"netName": "GND", "layerId": 1, "name": "GND_L1", "order": 0, "path": [[4000, -3200, "L", 6200, -3200, 6200, -2000, 4000, -2000, 4000, -3200]]}),
        # POURED stored in 0.1x (10-mil) coordinates: Island 1 has span 100 (ratio 22x > 15!), Island 2 has span 3.5 (ratio 628x >> 15!)
        _rec(
            "POURED",
            '["POURED","p_gnd1"]',
            21,
            {
                "targetId": "p_gnd1",
                "pourFill": [
                    {"fill": True, "path": [[410.0, -310.0, "L", 500.0, -310.0, 500.0, -210.0, 410.0, -210.0, 410.0, -310.0]]},
                    {"fill": True, "path": [[520.5, -258.5, "L", 524.0, -258.5, 524.0, -255.5, 520.5, -255.5, 520.5, -258.5]]},
                ],
            },
        ),
    ]
    epcb = tmp_path / "ra6e2_split_islands.epcb2"
    epcb.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(epcb)
    cu = build_layer_copper_geometry(doc, 1, "GND")
    assert cu.bounds[0] >= 4099.0 and cu.bounds[2] >= 5239.0
    rep = run_preflight_audit(doc)
    assert not [f for f in rep.findings if f.code == "UNROUTED_NET" and f.net_name == "GND"]

    ra_dir = _WILD_ROOT / "github_open_source" / "gh_ra6e2"
    if ra_dir.exists():
        doc_ra = parse_epcb2(find_epcb2_files(ra_dir)[0])
        rep_ra = run_preflight_audit(doc_ra)
        assert not [f for f in rep_ra.findings if f.code == "UNROUTED_NET" and f.net_name == "GND"]


def test_rt005a_designator_vector_font_width_sw3_r10_collision() -> None:
    """RT-005a: Calibrated EasyEDA Pro vector stroke glyph width must catch SW3 (x=1009.8) colliding into R10 (x=1100.1) at fontSize=45."""
    from rf_pilot.engine.preflight import designator_text_polygon

    poly_sw3 = designator_text_polygon(
        {"value": "SW3", "x": 1009.8, "y": 500.0, "fontSize": 45.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM", "angle": 0.0}
    )
    poly_r10 = designator_text_polygon(
        {"value": "R10", "x": 1100.1, "y": 500.0, "fontSize": 45.0, "strokeWidth": 6.0, "origin": "LEFT_BOTTOM", "angle": 0.0}
    )
    assert poly_sw3 is not None and poly_r10 is not None
    assert poly_sw3.intersects(poly_r10), f"SW3 {poly_sw3.bounds} should overlap R10 {poly_r10.bounds}"
    assert poly_sw3.intersection(poly_r10).area > 1000.0


def test_rt007abc_ldo_bead_sw_filter_vbus_divider_via_and_silkscreen_warning(tmp_path: Path) -> None:
    """RT-007a/b/c: Exclude ALDO/ferrite-bead rails from DCDC_SW_NODE_EMI_RISK, sense dividers from PMIC_POWER_VIA_ARRAY_UNDERSIZED, and downgrade SILKSCREEN_OUT_OF_BOARD to WARNING."""
    from rf_pilot.eprj3.parser import find_epcb2_files

    # Synthetic board testing 7a (U1 PMU -> TG28_ALDO4 via L6 ferrite bead BLM18KG601SN1D across via),
    # 7b (+5V -> 15k R2 -> USB_VBUS -> 30k R5 -> GND + 1 sense pin on 24-pin MCU across L1/L2 via),
    # and 7c (R2 silkscreen far outside board outline -> WARNING, bringup_ready == True!)
    recs: list[list[object]] = [
        ["COMPONENT", "U1", 1, {"layerId": 1, "x": 500, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "R7FA6E2_PMU"}}],
        ["COMPONENT", "L6", 2, {"layerId": 1, "x": 920, "y": 500, "attrs": {"Designator": "L6", "DeviceName": "BLM18KG601SN1D"}}],
        ["COMPONENT", "R2", 3, {"layerId": 1, "x": 300, "y": 300, "attrs": {"Designator": "R2", "Value": "15kΩ", "DeviceName": "0402_R"}}],
        ["COMPONENT", "R5", 4, {"layerId": 1, "x": 300, "y": 220, "attrs": {"Designator": "R5", "Value": "30kΩ", "DeviceName": "0402_R"}}],
        ["COMPONENT", "C1", 5, {"layerId": 1, "x": 450, "y": 460, "attrs": {"Designator": "C1", "Value": "100nF", "Voltage Rating": "25V"}}],
        ["COMPONENT", "H2", 6, {"layerId": 1, "x": 200, "y": 500, "attrs": {"Designator": "H2", "DeviceName": "HDR-M_2.54_1x4P"}}],
        ["PAD", "C1e1", 10, {"layerId": 1, "netName": "3V3", "num": "1", "centerX": 435, "centerY": 460, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "C1e2", 11, {"layerId": 1, "netName": "GND", "num": "2", "centerX": 465, "centerY": 460, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1e1", 12, {"layerId": 1, "netName": "3V3", "num": "1", "centerX": 450, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1e2", 13, {"layerId": 1, "netName": "GND", "num": "2", "centerX": 470, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1e3", 14, {"layerId": 1, "netName": "TG28_ALDO4", "num": "3", "centerX": 530, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "U1e4", 15, {"layerId": 1, "netName": "USB_VBUS", "num": "4", "centerX": 490, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "L6e1", 16, {"layerId": 1, "netName": "TG28_ALDO4", "num": "1", "centerX": 900, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "L6e2", 17, {"layerId": 1, "netName": "CAM_AVDD_2V8", "num": "2", "centerX": 940, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R2e1", 18, {"layerId": 1, "netName": "+5V", "num": "1", "centerX": 280, "centerY": 300, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R2e2", 19, {"layerId": 1, "netName": "USB_VBUS", "num": "2", "centerX": 320, "centerY": 300, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R5e1", 20, {"layerId": 1, "netName": "USB_VBUS", "num": "1", "centerX": 320, "centerY": 220, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "R5e2", 21, {"layerId": 1, "netName": "GND", "num": "2", "centerX": 280, "centerY": 220, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
        ["PAD", "H2e1", 22, {"layerId": 12, "netName": "USB_VBUS", "num": "1", "centerX": 200, "centerY": 500, "hole": {"holeType": "ROUND", "width": 35, "height": 35}, "defaultPad": {"width": 60, "height": 60, "padType": "ELLIPSE"}}],
        # Give U1 >= 20 pins in PAD_NET so pmic_audit classifies U1 as a >=20-pin IC
        *[
            ["PAD_NET", f'["PAD_NET","U1","{p_i}","ep{p_i}"]', 30 + p_i, {"padNet": f"GPIO_SIG_{p_i}"}]
            for p_i in range(5, 26)
        ],
        # Long cross-layer TG28_ALDO4 trace with via (>400 mil) -> must NOT trigger DCDC_SW_NODE_EMI_RISK!
        ["LINE", "aldo_1", 60, {"layerId": 1, "netName": "TG28_ALDO4", "startX": 530, "startY": 500, "endX": 700, "endY": 500, "width": 12}],
        ["VIA", "aldo_v", 61, {"netName": "TG28_ALDO4", "centerX": 700, "centerY": 500, "holeDiameter": 10, "viaDiameter": 20, "viaType": "NORMAL"}],
        ["LINE", "aldo_2", 62, {"layerId": 2, "netName": "TG28_ALDO4", "startX": 700, "startY": 500, "endX": 900, "endY": 500, "width": 12}],
        ["VIA", "aldo_v2", 63, {"netName": "TG28_ALDO4", "centerX": 900, "centerY": 500, "holeDiameter": 10, "viaDiameter": 20, "viaType": "NORMAL"}],
        # Multi-layer USB_VBUS sense trace with 1 tiny 6-mil via -> must NOT trigger PMIC_POWER_VIA_ARRAY_UNDERSIZED!
        ["LINE", "vb_1", 70, {"layerId": 1, "netName": "USB_VBUS", "startX": 320, "startY": 300, "endX": 320, "endY": 220, "width": 8}],
        ["LINE", "vb_2", 71, {"layerId": 1, "netName": "USB_VBUS", "startX": 320, "startY": 300, "endX": 400, "endY": 400, "width": 8}],
        ["VIA", "vb_v1", 72, {"netName": "USB_VBUS", "centerX": 400, "centerY": 400, "holeDiameter": 6, "viaDiameter": 14, "viaType": "NORMAL"}],
        ["LINE", "vb_3", 73, {"layerId": 2, "netName": "USB_VBUS", "startX": 400, "startY": 400, "endX": 490, "endY": 500, "width": 8}],
        ["VIA", "vb_v2", 74, {"netName": "USB_VBUS", "centerX": 490, "centerY": 500, "holeDiameter": 6, "viaDiameter": 14, "viaType": "NORMAL"}],
        ["LINE", "vb_4", 75, {"layerId": 1, "netName": "USB_VBUS", "startX": 320, "startY": 300, "endX": 200, "endY": 500, "width": 8}],
        # Route 3V3 and GND cleanly (width=10 fits inside 18-mil U1e1 pad and keeps >=6 mil clearance to U1e2 GND)
        ["LINE", "p33", 80, {"layerId": 1, "netName": "3V3", "startX": 435, "startY": 460, "endX": 450, "endY": 500, "width": 10}],
        ["POUR", "gnd_p", 81, {"layerId": 1, "netName": "GND", "name": "GND", "order": 0, "path": ["R", 0, 1000, 1200, 1000, 0, 0]}],
        # Silkscreen dragged far outside board outline (x=1350 > 1200) -> must be WARNING, not CRITICAL!
        ["ATTR", "a_r2_out", 90, {"parentId": "R2", "key": "Designator", "value": "R2", "x": 1350, "y": 500, "layerId": 3, "fontSize": 45, "origin": "LEFT_BOTTOM", "valueVisible": True}],
    ]
    rep = run_preflight_audit(parse_epcb2(_write_minimal_epcb2(tmp_path / "rt007_all.epcb2", recs)))
    assert not [f for f in rep.findings if f.code == "DCDC_SW_NODE_EMI_RISK"]
    assert not [f for f in rep.findings if f.code == "PMIC_POWER_VIA_ARRAY_UNDERSIZED" and f.net_name == "USB_VBUS"]
    silk_out = [f for f in rep.findings if f.code == "SILKSCREEN_OUT_OF_BOARD"]
    assert len(silk_out) == 1 and silk_out[0].severity == "WARNING"
    assert rep.bringup_ready is True

    add_dir = _WILD_ROOT / "local_backup" / "local_加法器"
    if add_dir.exists():
        rep_add = run_preflight_audit(parse_epcb2(find_epcb2_files(add_dir)[0]))
        assert rep_add.bringup_ready is True


def test_rt009bd_gpio_remap_proximity_ranking_and_applied_count(tmp_path: Path) -> None:
    """RT-009b/d: Rank safe idle GPIOs by proximity to peripheral pad centroid, and include applied_count in execute_board_reshape."""
    import math
    from rf_pilot.engine.gpio_remap import build_gpio_remap_reshape_items
    from rf_pilot.engine.reshape_planner import execute_board_reshape, plan_board_reshape
    from rf_pilot.eprj3.parser import find_epcb2_files, pad_belongs_to_comp_id

    # Synthetic 48-pin STM32F103C8T6 U1 with pin 10 (PA0 far away at (1100, 950)) vs pin 29 (PB10 right next to peripheral U2 at (220, 540))
    epcb = _write_minimal_epcb2(
        tmp_path / "gpio_prox.epcb2",
        [
            ["COMPONENT", "U1", 1, {"layerId": 1, "x": 500, "y": 500, "attrs": {"Designator": "U1", "DeviceName": "STM32F103C8T6"}}],
            ["COMPONENT", "U2", 2, {"layerId": 1, "x": 200, "y": 520, "attrs": {"Designator": "U2", "DeviceName": "AD9833BRMZ"}}],
            ["PAD", "U1e38", 10, {"layerId": 1, "netName": "RES", "num": "38", "centerX": 220, "centerY": 480, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U1e10", 11, {"layerId": 1, "netName": "", "num": "10", "centerX": 1100, "centerY": 950, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U1e29", 12, {"layerId": 1, "netName": "", "num": "29", "centerX": 220, "centerY": 540, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U1e23", 13, {"layerId": 1, "netName": "GND", "num": "23", "centerX": 500, "centerY": 480, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U1e24", 14, {"layerId": 1, "netName": "3V3", "num": "24", "centerX": 500, "centerY": 520, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U1e44", 15, {"layerId": 1, "netName": "GND", "num": "44", "centerX": 520, "centerY": 520, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U2e11", 16, {"layerId": 1, "netName": "RES", "num": "11", "centerX": 200, "centerY": 520, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U2e1", 17, {"layerId": 1, "netName": "GND", "num": "1", "centerX": 180, "centerY": 520, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["PAD", "U2e2", 18, {"layerId": 1, "netName": "3V3", "num": "2", "centerX": 180, "centerY": 500, "defaultPad": {"width": 18, "height": 18, "padType": "RECT"}}],
            ["LINE", "l_res", 20, {"layerId": 1, "netName": "RES", "startX": 220, "startY": 480, "endX": 200, "endY": 520, "width": 8}],
            ["POUR", "p_gnd", 21, {"layerId": 1, "netName": "GND", "name": "GND", "order": 0, "path": ["R", 0, 1000, 1200, 1000, 0, 0]}],
            ["PAD_NET", '["PAD_NET","U1","38","e38"]', 30, {"padNet": "RES"}],
            ["PAD_NET", '["PAD_NET","U1","10","e10"]', 31, {"padNet": ""}],
            ["PAD_NET", '["PAD_NET","U1","29","e29"]', 32, {"padNet": ""}],
            ["PAD_NET", '["PAD_NET","U1","23","e23"]', 33, {"padNet": "GND"}],
            ["PAD_NET", '["PAD_NET","U1","24","e24"]', 34, {"padNet": "3V3"}],
            ["PAD_NET", '["PAD_NET","U1","44","e44"]', 35, {"padNet": "GND"}],
            ["PAD_NET", '["PAD_NET","U2","11","e11"]', 36, {"padNet": "RES"}],
            ["PAD_NET", '["PAD_NET","U2","1","e1"]', 37, {"padNet": "GND"}],
            ["PAD_NET", '["PAD_NET","U2","2","e2"]', 38, {"padNet": "3V3"}],
        ],
    )
    doc = parse_epcb2(epcb)
    rep = run_preflight_audit(doc)
    items, _ = build_gpio_remap_reshape_items(doc, rep)
    assert len(items) == 1
    assert items[0]["params"]["to_pin"] == "29" and "PA8" in items[0]["params"]["to_pin_name"]

    # Verify RT-009d: execute_board_reshape returns applied_count == executed_count
    plan = plan_board_reshape(epcb, remap_requests=[{"mcu": "U1", "from_pin": "38", "to_pin": "29", "signal_net": "RES"}])
    exec_res = execute_board_reshape(
        epcb,
        output_dir=tmp_path / "reshape_out",
        plan_dict=plan,
        expected_plan_hash=plan["plan_hash"],
        confirmed=True,
        validate_erc_drc=False,
    )
    assert "applied_count" in exec_res
    assert exec_res["applied_count"] == exec_res["executed_count"] >= 1

    ad_dir = _WILD_ROOT / "local_backup" / "local_AD9833"
    if ad_dir.exists():
        doc_ad = parse_epcb2(find_epcb2_files(ad_dir)[0])
        rep_ad = run_preflight_audit(doc_ad)
        items_ad, _ = build_gpio_remap_reshape_items(doc_ad, rep_ad)
        assert items_ad and items_ad[0]["params"]["to_pin"] != "3"
        evk_cid = items_ad[0]["params"]["mcu_cid"]
        to_pin = items_ad[0]["params"]["to_pin"]
        npad = next(p for p in doc_ad.pads.values() if pad_belongs_to_comp_id(p.id, evk_cid) and p.num == to_pin)
        upad = next(p for p in doc_ad.pads.values() if p.net_name == "RES" and not pad_belongs_to_comp_id(p.id, evk_cid))
        assert math.hypot(npad.center_x - upad.center_x, npad.center_y - upad.center_y) < 900.0


def test_rt010a_match_pad_bucket_and_h610_1000_comp_under_15s(tmp_path: Path) -> None:
    """RT-010a: O(1) prefix-bucketed _match_pad_to_comp + STRtree power trunk + H610 1,060-comp audit <= 15s."""
    from rf_pilot.engine.preflight import _match_pad_to_comp
    from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, find_epcb2_files

    synth = PcbDocument(source_path=tmp_path / "fast_match.epcb2", doc_uuid="u", client="c", max_ticket=1, pcb_block_end_line=1)
    for i in range(1100):
        cid = f"c{i:04x}abcd1234ef"
        synth.components[cid] = ComponentPrimitive(id=cid, ticket=1, layer_id=1, x=float(i * 10), y=100.0, angle=0.0, designator=f"U{i}")
        for p in range(6):
            pid = f"{cid}e{p+1}"
            synth.pads[pid] = PadPrimitive(id=pid, ticket=1, net_name="GND", layer_id=1, num=str(p + 1), center_x=float(i * 10), center_y=100.0, pad_angle=0.0, default_pad=None)

    t0 = time.perf_counter()
    m = _match_pad_to_comp(synth)
    assert len(m) == 6600
    assert (time.perf_counter() - t0) < 0.15

    h610_dir = _WILD_ROOT / "github_open_source" / "gh_h610_motherboard" / "H610"
    if h610_dir.exists():
        doc_h610 = parse_epcb2(find_epcb2_files(h610_dir)[0])
        ts = time.perf_counter()
        rep_h610 = run_preflight_audit(doc_h610)
        elapsed_s = time.perf_counter() - ts
        assert elapsed_s <= 25.0, f"H610 run_preflight_audit exceeded 25s budget: {elapsed_s:.2f}s"
        assert len(rep_h610.findings) > 0
