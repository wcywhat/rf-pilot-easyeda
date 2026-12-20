"""Unit & physics verification tests for `datasheet_ingest.py` and `mcu_swap.py`."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.datasheet_ingest import (
    extract_pdf_pages_text,
    ingest_mcu_datasheet,
    list_builtin_mcu_profiles,
    write_deterministic_datasheet_pdf,
)
from rf_pilot.engine.mcu_swap import evaluate_mcu_swap


DATASHEETS_DIR = Path(__file__).resolve().parents[1] / "cases" / "datasheets"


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


def _build_slow_stm32f103_board(tmp_path: Path, *, package_name: str = "LQFP-48", spi_len_mil: float = 2400.0) -> Path:
    """Build a 4-layer STM32F103C8T6 board with:
    - `SPI_SCK` routed 2400 mil (~61 mm, safe under F103 tr=8ns L_crit~220mm, but > L_crit~41mm under G431 tr=1.5ns!)
    - `5V_SENSOR_INT` pulled up to `+5V` via R_PU on Pin 14 (`PA4`, FT=False on G431!)
    - `STATUS_SIG` on Pin 22 (`PB11` on F103, becomes `VCAP_1` on F411!)
    - Crystal caps `C_X1` / `C_X2` = `30pF` on `HSE_OSC_IN`
    - Skinny `10 mil` `+3V3` supply trunk
    """
    proj = tmp_path / "f103_board"
    (proj / "pcb").mkdir(parents=True)

    sym_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"SYMBOL","uuid":"sym_mcu","client":"test"}|',
    ]
    pin_defs = [
        ("5", "PD0/OSC_IN"),
        ("6", "PD1/OSC_OUT"),
        ("14", "PA4"),
        ("15", "PA5"),
        ("21", "PB10"),
        ("22", "PB11"),
        ("23", "VSS_1"),
        ("24", "VDD_1"),
        ("25", "PB12"),
        ("29", "PA8"),
        ("42", "PB6"),
        ("43", "PB7"),
    ]
    tk = 1
    for pnum, pname in pin_defs:
        pid = f"p_{pnum}"
        sym_lines.append(_rec("ATTR", f"a1_{pnum}", tk, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        sym_lines.append(_rec("ATTR", f"a2_{pnum}", tk + 1, {"parentId": pid, "key": "Pin Name", "value": pname}))
        tk += 2

    fp_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"FOOTPRINT","uuid":"fp_mcu48","client":"test"}|',
    ]
    for idx, (pnum, _) in enumerate(pin_defs):
        fp_lines.append(_rec("PAD", f"mp{pnum}", 100 + idx, _pad_dict("", 1, pnum, -150.0 + idx * 28.0, 0.0)))
    fp_lines.extend(
        [
            '{"type":"DOCHEAD","version":"3.0"}||{"docType":"FOOTPRINT","uuid":"fp_0603","client":"test"}|',
            _rec("PAD", "cp1", 201, _pad_dict("", 1, "1", -28.0, 0.0)),
            _rec("PAD", "cp2", 202, _pad_dict("", 1, "2", 28.0, 0.0)),
            '{"type":"DOCHEAD","version":"3.0"}||{"docType":"DEVICE","uuid":"dev_mcu","client":"test"}|',
            _rec(
                "META",
                "META",
                300,
                {
                    "title": "STM32F103C8T6",
                    "tags": ["微控制器", "MCU"],
                    "attributes": {"Symbol": "sym_mcu", "Footprint": "fp_mcu48", "Supplier Footprint": package_name},
                },
            ),
        ]
    )

    pcb_lines = [
        *sym_lines,
        *fp_lines,
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"PCB","uuid":"pcb_swap","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerId": 16, "layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "SIGNAL", "layerName": "Bottom", "use": True}),
        _rec("LINE", "bo1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 4000, "endY": 0, "width": 6}),
        _rec("LINE", "bo2", 6, {"netName": "", "layerId": 11, "startX": 4000, "startY": 0, "endX": 4000, "endY": 2000, "width": 6}),
        _rec("LINE", "bo3", 7, {"netName": "", "layerId": 11, "startX": 4000, "startY": 2000, "endX": 0, "endY": 2000, "width": 6}),
        _rec("LINE", "bo4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 2000, "endX": 0, "endY": 0, "width": 6}),
        _rec(
            "POUR",
            "pour_l2_gnd",
            9,
            {
                "netName": "GND",
                "layerId": 15,
                "name": "GND_L2",
                "order": 0,
                "path": [[20, 20, "L", 3980, 20, 3980, 1980, 20, 1980, 20, 20]],
            },
        ),
        _rec(
            "COMPONENT",
            "c_u1",
            20,
            {
                "layerId": 1,
                "x": 600,
                "y": 900,
                "angle": 0,
                "attrs": {
                    "Designator": "U1",
                    "Device": "dev_mcu",
                    "Footprint": "fp_mcu48",
                    "Supplier Footprint": package_name,
                    "Value": "STM32F103C8T6",
                },
            },
        ),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","mp5"]', 21, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","14","mp14"]', 22, {"padNet": "SENSOR_5V_INT"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","15","mp15"]', 23, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","22","mp22"]', 24, {"padNet": "STATUS_SIG"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","23","mp23"]', 25, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","24","mp24"]', 26, {"padNet": "+3V3"}),
        # Pull-up resistor R1 from SENSOR_5V_INT to +5V
        _rec(
            "COMPONENT",
            "c_rpu",
            30,
            {
                "layerId": 1,
                "x": 420,
                "y": 650,
                "angle": 0,
                "attrs": {"Designator": "R1", "Footprint": "fp_0603", "Value": "4.7kΩ"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","c_rpu","1","cp1"]', 31, {"padNet": "+5V"}),
        _rec("PAD_NET", '["PAD_NET","c_rpu","2","cp2"]', 32, {"padNet": "SENSOR_5V_INT"}),
        # Crystal load capacitor C_X1 = 33pF on HSE_OSC_IN
        _rec(
            "COMPONENT",
            "c_cx1",
            35,
            {
                "layerId": 1,
                "x": 350,
                "y": 1100,
                "angle": 0,
                "attrs": {"Designator": "C10", "Footprint": "fp_0603", "Value": "33pF"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","c_cx1","1","cp1"]', 36, {"padNet": "HSE_OSC_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_cx1","2","cp2"]', 37, {"padNet": "GND"}),
        # Skinny 6 mil SPI_SCK trace with a layer-transition via lacking return GND via
        _rec(
            "LINE",
            "ln_spi",
            40,
            {
                "netName": "SPI_SCK",
                "layerId": 1,
                "startX": 560,
                "startY": 900,
                "endX": 560 + spi_len_mil,
                "endY": 900,
                "width": 6.0,
            },
        ),
        _rec("VIA", "v_spi", 41, {"netName": "SPI_SCK", "centerX": 560 + spi_len_mil, "centerY": 900, "holeDiameter": 12, "viaDiameter": 24}),
        # Skinny 10 mil +3V3 supply trunk
        _rec(
            "LINE",
            "ln_3v3",
            42,
            {"netName": "+3V3", "layerId": 1, "startX": 200, "startY": 400, "endX": 700, "endY": 400, "width": 10.0},
        ),
    ]
    pcb_p = proj / "pcb" / "PCB1.epcb2"
    pcb_p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return pcb_p


def test_deterministic_pdf_datasheet_write_and_ingest_with_page_citations() -> None:
    """Verify real multi-page FlateDecode PDF datasheet generation & deterministic extraction."""
    pdf_path = DATASHEETS_DIR / "STM32G431CBT6_datasheet.pdf"
    write_deterministic_datasheet_pdf(
        pdf_path,
        [
            [
                "STM32G431CBT6 Datasheet Summary (DS12589 Rev 6)",
                "Part Number: STM32G431CBT6",
                "Manufacturer: STMicroelectronics",
                "Package: LQFP-48",
                "LCSC: C529314",
                "VDD Range: 1.71V to 3.6V",
                "Peak Supply Current: 145 mA",
                "Fastest Rise Time: 1.5 ns",
                "Max Bus Frequency: 170 MHz",
                "Max Insertion Loss: 1.5 dB",
                "Max Timing Skew: 60 ps",
                "Series Damping: 22 ohm",
                "Crystal Load Capacitance: 12 pF",
            ],
            [
                "Table 12: Pin Definitions (LQFP-48)",
                "| 10 | PA0 | IO | No | GPIO,ADC,UART | TT_a 3.6V max |",
                "| 14 | PA4 | IO | No | GPIO,ADC,SPI | TT_a analog switch NOT 5V tolerant |",
                "| 15 | PA5 | IO | Yes | GPIO,SPI | High-speed SPI1_SCK |",
                "| 21 | PB10 | IO | Yes | GPIO,I2C,UART | 5V tolerant FT IO |",
                "| 25 | PB12 | IO | Yes | GPIO,SPI | 5V tolerant FT IO |",
                "| 29 | PA8 | IO | Yes | GPIO,PWM | 5V tolerant FT IO |",
            ],
        ],
    )
    pages = extract_pdf_pages_text(pdf_path)
    assert len(pages) == 2
    prof = ingest_mcu_datasheet(pdf_path)
    assert prof.part_number == "STM32G431CBT6"
    assert prof.package == "LQFP-48"
    assert prof.lcsc_id == "C529314"
    assert prof.high_speed_si.fastest_rise_time_ns == 1.5
    assert prof.high_speed_si.max_insertion_loss_db == 1.5
    assert prof.pins["14"].five_volt_tolerant is False
    assert prof.pins["25"].five_volt_tolerant is True
    assert "Page 2" in prof.pins["14"].citation
    assert any(c["page"] == 1 for c in prof.citations)


def test_markdown_vcap_datasheet_ingest() -> None:
    md_path = DATASHEETS_DIR / "STM32F411CEU6_VCAP_datasheet.md"
    prof = ingest_mcu_datasheet(md_path)
    assert prof.part_number == "STM32F411CEU6"
    assert prof.peripherals.vcap_pins == ["22"]
    assert prof.peripherals.vcap_capacitance_uf == 4.7
    assert prof.pins["22"].electrical_type == "VCAP"
    assert "Page 2" in prof.pins["22"].citation
    assert "STM32F103C8T6" in list_builtin_mcu_profiles()


def test_same_package_mcu_swap_detects_newly_sensitive_hs_line_5v_non_ft_and_optimizes_pcb(tmp_path: Path) -> None:
    """Swapping slow STM32F103C8T6 (tr=8ns) -> fast LQFP-48 STM32G431CBT6 (tr=1.5ns) from PDF datasheet."""
    pdf_path = DATASHEETS_DIR / "STM32G431CBT6_datasheet.pdf"
    if not pdf_path.is_file():
        test_deterministic_pdf_datasheet_write_and_ingest_with_page_citations()

    pcb_p = _build_slow_stm32f103_board(tmp_path, package_name="LQFP-48", spi_len_mil=2400.0)
    doc = parse_epcb2(pcb_p)
    res = evaluate_mcu_swap(doc, target_datasheet=pdf_path, current_datasheet="STM32F103C8T6")

    assert res["package_compatible"] is True
    phys = res["physics_summary"]
    # L_crit shrinks from >200mm (8ns) down to ~42mm (1.5ns); 61mm SPI_SCK becomes newly sensitive!
    assert phys["l_crit_old_mm"] > 180.0
    assert phys["l_crit_new_mm"] < 50.0
    assert phys["newly_sensitive_hs_net_count"] >= 1
    hs_entry = next(x for x in phys["newly_sensitive_hs_nets"] if x["net_name"] == "SPI_SCK")
    assert hs_entry["newly_promoted_by_swap"] is True
    assert hs_entry["missing_return_via_count"] >= 1

    codes = {f["code"] for f in res["findings"]}
    assert "MCU_SWAP_NEWLY_SENSITIVE_HS_LINE" in codes
    assert "MCU_SWAP_5V_NON_FT_HAZARD" in codes
    assert "MCU_SWAP_POWER_CURRENT_UPGRADE" in codes
    assert "MCU_SWAP_CRYSTAL_CL_MISMATCH" in codes

    # Verify automatable reshape items cover BOM swap, 5V non-FT GPIO remap, HS trace optimization & power widening
    modes = {it["execution_mode"] for it in res["reshape_items"] if it["automatable"]}
    assert {"bom_3way_sync", "gpio_remap", "rf_or_diff_fix", "pcb_geometry_fix"}.issubset(modes)


def test_long_trace_triggers_insertion_loss_exceeded_and_recommends_low_loss_stackup(tmp_path: Path) -> None:
    """Verify high-frequency attenuation exceeding datasheet max_insertion_loss_db recommends JLC04161H-3313."""
    pcb_p = _build_slow_stm32f103_board(tmp_path, package_name="LQFP-48", spi_len_mil=18000.0)
    doc = parse_epcb2(pcb_p)
    tight_prof = ingest_mcu_datasheet("STM32G431CBT6").to_dict()
    tight_prof["high_speed_si"]["fastest_rise_time_ns"] = 0.5
    tight_prof["high_speed_si"]["max_insertion_loss_db"] = 0.35

    res = evaluate_mcu_swap(doc, target_datasheet=tight_prof, current_datasheet="STM32F103C8T6")
    codes = {f["code"] for f in res["findings"]}
    assert "MCU_SWAP_INSERTION_LOSS_EXCEEDED" in codes
    assert res["physics_summary"]["recommended_stackup"] == "JLC04161H-3313"
    assert any(it["params"].get("op") == "write_stackup_layer_phys" for it in res["reshape_items"])


def test_vcap_pin_collision_and_missing_vcap_capacitor_auto_planned(tmp_path: Path) -> None:
    """Swapping to a UFQFPN-48 datasheet where Pin 22 becomes VCAP_1 evacuates STATUS_SIG and adds 4.7uF VCAP cap."""
    md_path = DATASHEETS_DIR / "STM32F411CEU6_VCAP_datasheet.md"
    pcb_p = _build_slow_stm32f103_board(tmp_path, package_name="UFQFPN-48")
    doc = parse_epcb2(pcb_p)
    curr_ufq = ingest_mcu_datasheet("STM32F103C8T6").to_dict()
    curr_ufq["package"] = "UFQFPN-48"

    res = evaluate_mcu_swap(doc, target_datasheet=md_path, current_datasheet=curr_ufq)
    assert res["package_compatible"] is True
    codes = {f["code"] for f in res["findings"]}
    assert "MCU_SWAP_VCAP_PIN_COLLISION" in codes
    assert "MCU_SWAP_VCAP_REQUIRED" in codes
    assert any(
        it["execution_mode"] == "sch_primitive_patch" and it["params"].get("value") == "4.7uF"
        for it in res["reshape_items"]
    )


def test_cross_package_swap_lqfp48_to_lqfp100_emits_migration_table_and_honest_manual_review(tmp_path: Path) -> None:
    """Heterogeneous LQFP-48 -> LQFP-100 swap must NEVER auto-smash PCB footprint; must emit MANUAL_REVIEW + draft header."""
    pcb_p = _build_slow_stm32f103_board(tmp_path, package_name="LQFP-48")
    doc = parse_epcb2(pcb_p)
    res = evaluate_mcu_swap(doc, target_datasheet="STM32H750VBT6", current_datasheet="STM32F103C8T6")

    assert res["package_compatible"] is False
    assert all(not it["automatable"] and it["tier"] == "MANUAL_REVIEW" for it in res["reshape_items"])
    mig = res["pin_migration_table"]
    assert len(mig) >= 5
    assert all(row["target_pin_number"] != "" for row in mig)
    assert "#define PIN_SPI_SCK" in res["board_pins_draft_h"]
    assert "STM32H750VBT6" in res["board_pins_draft_h"]
