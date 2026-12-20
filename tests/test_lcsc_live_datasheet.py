"""Tests for live EasyEDA System Library symbol pinout + official LCSC PDF datasheet auto-fetch & fusion."""

from __future__ import annotations

from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.datasheet_ingest import (
    build_profile_from_lcsc_and_pdf,
    extract_pdf_pages_text,
    ingest_mcu_datasheet,
    write_deterministic_datasheet_pdf,
)
from rf_pilot.mcp_server import evaluate_mcu_swap_json, ingest_mcu_datasheet_json


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _has_alive_easyeda_session() -> bool:
    if detect_lceda_executable() is None:
        return False
    try:
        return LcedaCli()._pick_alive_session(None) is not None
    except Exception:
        return False


def test_lcsc_and_pdf_fusion_offline_mcu_and_passive_pin_count(tmp_path: Path) -> None:
    """Verify LCSC symbol pinout + manufacturer PDF prose/FT fusion without requiring a live EasyEDA window."""
    pdf_p = write_deterministic_datasheet_pdf(
        tmp_path / "STM32F407_sample.pdf",
        [
            [
                "STM32F407VET6 ARM Cortex-M4 MCU",
                "CPU frequency up to 168 MHz",
                "VDD = 1.8 to 3.6 V",
            ],
            [
                "5.3.2 VCAP_1/VCAP_2 external capacitor",
                "When bypassing the voltage regulator, the two 2.2uF VCAP capacitors are not required.",
            ],
            [
                "Table 7. STM32F40x pin and ball definitions",
                "10 PA0 I/O TTa ADC1_IN0",
                "29 PA8 I/O FT TIM1_CH1",
                "72 PA13 I/O FT JTMS-SWDIO",
            ],
        ],
    )
    pages = extract_pdf_pages_text(pdf_p)
    assert [pno for pno, _ in pages] == [1, 2, 3]

    fetch_mcu = {
        "device": {
            "mpn": "STM32F407VET6",
            "lcsc_id": "C28730",
            "manufacturer": "ST(意法半导体)",
            "package": "LQFP-100(14x14)",
            "jlcpcb_part_class": "Extended Part",
            "datasheet_page_url": "https://item.szlcsc.com/datasheet/STM32F407VET6/29482.html",
            "other_property": {"Voltage - Supply": "1.8V~3.6V", "CPU Maximum Speed": "168MHz"},
        },
        "symbol_pins": [
            {"pin_number": "10", "pin_name": "PA0", "pin_type": "IO"},
            {"pin_number": "29", "pin_name": "PA8", "pin_type": "IO"},
            {"pin_number": "49", "pin_name": "VCAP_1", "pin_type": "Power"},
            {"pin_number": "72", "pin_name": "PA13(JTMS-SWDIO)", "pin_type": "IO"},
            {"pin_number": "73", "pin_name": "VCAP_2", "pin_type": "Power"},
            {"pin_number": "94", "pin_name": "BOOT0", "pin_type": "Input"},
        ],
        "pdf_url": "https://atta.szlcsc.com/upload/public/pdf/source/20140801/1457707197138.pdf",
        "downloaded_pdf_path": str(pdf_p),
    }
    prof = build_profile_from_lcsc_and_pdf(fetch_mcu)
    assert prof.part_number == "STM32F407VET6"
    assert prof.lcsc_id == "C28730"
    assert prof.package == "LQFP-100"
    assert prof.pin_count == 6
    assert prof.vdd_min_v == 1.8 and prof.vdd_max_v == 3.6
    assert prof.high_speed_si.max_bus_freq_mhz == 168.0
    assert prof.high_speed_si.fastest_rise_time_ns <= 2.5
    assert prof.peripherals.vcap_pins == ["49", "73"]
    assert prof.peripherals.vcap_capacitance_uf == 2.2
    assert prof.pins["10"].five_volt_tolerant is False  # TTa
    assert prof.pins["29"].five_volt_tolerant is True  # FT
    assert prof.pins["72"].electrical_type == "DEBUG"
    assert prof.pins["94"].electrical_type == "BOOT"
    assert prof.datasheet_url.endswith(".pdf")
    assert prof.downloaded_pdf_path == str(pdf_p)

    # Regression guard: 0603 passive must report 2 pins (NEVER 603 pins!)
    fetch_cap = {
        "device": {
            "mpn": "FCC0603B104K500CT",
            "lcsc_id": "C5137636",
            "manufacturer": "FOJAN(富捷)",
            "package": "0603",
            "jlcpcb_part_class": "Extended Part",
            "other_property": {"Voltage Rating": "50V"},
        },
        "symbol_pins": [
            {"pin_number": "1", "pin_name": "1", "pin_type": "Passive"},
            {"pin_number": "2", "pin_name": "2", "pin_type": "Passive"},
        ],
        "pdf_url": "https://atta.szlcsc.com/example.pdf",
        "downloaded_pdf_path": "",
    }
    cap_prof = build_profile_from_lcsc_and_pdf(fetch_cap)
    assert cap_prof.pin_count == 2
    assert cap_prof.vdd_max_v == 50.0


def test_missing_local_file_path_fails_fast() -> None:
    with pytest.raises(FileNotFoundError):
        ingest_mcu_datasheet("nonexistent_dir/missing_chip.pdf", allow_live_lcsc=True)


@pytest.mark.skipif(not _has_alive_easyeda_session(), reason="No running EasyEDA Pro live window session")
def test_live_easyeda_lcsc_auto_fetch_stm32f407_and_c5137636(tmp_path: Path) -> None:
    """Live EasyEDA Pro verification: auto-fetch real 100-pin STM32F407VET6 & C5137636 + official LCSC PDF."""
    cache_dir = tmp_path / "ds_cache"
    p_mcu = ingest_mcu_datasheet("STM32F407VET6", cache_dir=cache_dir)
    assert p_mcu.part_number == "STM32F407VET6"
    assert p_mcu.lcsc_id == "C28730"
    assert p_mcu.package == "LQFP-100"
    assert p_mcu.pin_count == 100
    assert p_mcu.vdd_min_v == 1.8 and p_mcu.vdd_max_v == 3.6
    assert p_mcu.high_speed_si.max_bus_freq_mhz == 168.0
    assert "49" in p_mcu.peripherals.vcap_pins and "73" in p_mcu.peripherals.vcap_pins
    assert p_mcu.peripherals.vcap_capacitance_uf == 2.2
    assert p_mcu.downloaded_pdf_path and Path(p_mcu.downloaded_pdf_path).is_file()
    assert Path(p_mcu.downloaded_pdf_path).read_bytes()[:5] == b"%PDF-"

    # Exact capacitor from user's screenshot: C5137636
    p_cap = ingest_mcu_datasheet("C5137636", cache_dir=cache_dir)
    assert p_cap.lcsc_id == "C5137636"
    assert p_cap.pin_count == 2
    assert p_cap.downloaded_pdf_path and Path(p_cap.downloaded_pdf_path).is_file()

    # Verify MCP JSON wrapper + live swap evaluation
    res_mcp = ingest_mcu_datasheet_json("C28730")
    assert res_mcp["lcsc_id"] == "C28730"
    assert res_mcp["pin_count"] == 100

    sw = evaluate_mcu_swap_json(str(CASE5_DIR), target_datasheet="STM32F407VET6")
    assert sw["target_mcu"] == "STM32F407VET6"
    assert sw["package_compatible"] is False
    assert len(sw["pin_migration_table"]) >= 5
