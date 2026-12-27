"""Dual Anti-Cheat Verification for Universal 5-Domain MCU Hardware Contract & Cross-Package Upgrade Engine.

1. Test A — Unseen Fictional MCU Blind Test (`AETHER_RV32_X77`, `LQFP-32`):
   Constructs a brand-new invented PDF datasheet on the fly in `tmp_path` (`CORE_REG_CAP=2.2uF`,
   `PLL_RREF=10kΩ`, `XIN/XOUT` `16MHz` crystal `CL=12pF` -> `18pF` load caps, `NRST_B` active-low RC,
   `BOOT_SEL` `10kΩ` pull-down, `USB_DP/USB_DM`, `SWDIO/SWCLK`, and `PA0..PA15` GPIOs) and verifies
   100% deterministic extraction + synthesis with ZERO hardcoded knowledge of `"AETHER_RV32_X77"`.

2. Test B — Multi-Vendor Real LCSC Cross-Package Live End-to-End Verification:
   Executes full `upgrade_mcu_cross_package(..., confirmed=True, validate_erc_drc=True)` across
   3 independent chip vendors and 3 distinct package types, persisting output `.eprj3` boards under
   `output/universal_mcu_upgrades/`:
   - Vendor 1 (Espressif RISC-V RF Module): `ESP32-C3-WROOM-02` (`C2934560`, `SMD,20x18mm`)
   - Vendor 2 (STMicroelectronics High-Pin Bare QFP with VCAP + Crystal): `STM32F405RGT6` (`C15742`, `LQFP-64`)
   - Vendor 3 (WCH RISC-V Bare Fine-Pitch QFN with Thermal EPAD): `CH32V203G6U6` (`C5142280`, `QFN-28`)
"""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.cross_pkg_upgrade import (
    _assert_imported_mcu_power_ground_nets,
    upgrade_mcu_cross_package,
)
from rf_pilot.engine.datasheet_ingest import (
    ingest_mcu_datasheet,
    write_deterministic_datasheet_pdf,
)
from rf_pilot.engine.mcu_contract import (
    classify_source_board,
    extract_mcu_hardware_contract,
)
from rf_pilot.eprj3.parser import parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"
PERSISTED_UPGRADES_ROOT = REPO_ROOT / "output" / "universal_mcu_upgrades"


def _copy_clean_source_fixture(tmp_path: Path, slug: str) -> Path:
    dst = tmp_path / f"src_{slug}"
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(CASE5_DIR, dst)
    return dst / "full_board_reshape_4layer.eprj3"


def _build_fictional_aether_rv32_datasheet_pdf(tmp_path: Path) -> Path:
    """Create an unseen invented 32-pin RISC-V MCU PDF datasheet on the fly in `tmp_path`."""
    pdf_path = tmp_path / "AETHER_RV32_X77_datasheet.pdf"
    page1 = [
        "AETHER_RV32_X77 Preliminary Datasheet Rev 1.0",
        "Part Number: AETHER_RV32_X77",
        "Manufacturer: AetherSilicon",
        "Package: LQFP-32",
        "VDD Range: 2.0V to 3.6V",
        "Peak Supply Current: 120 mA",
        "Fastest Rise Time: 2.0 ns",
        "Max Bus Frequency: 144 MHz",
        "External Clock: 16MHz external crystal resonator",
        "Crystal Load Capacitance: 12 pF",
        "CORE_REG_CAP: connect 2.2uF low-ESR ceramic capacitor to GND for internal regulator stabilization.",
        "PLL_RREF: connect 10kohm precision reference resistor to GND.",
        "BOOT_SEL: connect 10kohm pull-down to GND for normal internal flash boot.",
    ]
    page2 = [
        "Table 1: AETHER_RV32_X77 Pin Definitions (LQFP-32)",
        "| 1 | VDD_1 | POWER | No | - | Digital 3.3V supply |",
        "| 2 | VSS_1 | GND | No | - | Digital ground |",
        "| 3 | CORE_REG_CAP | PASSIVE | No | - | Core regulator cap requires 2.2uF to GND |",
        "| 4 | PLL_RREF | PASSIVE | No | - | PLL bias reference requires 10kohm to GND |",
        "| 5 | XIN | CLOCK | No | OSC | 16MHz crystal input |",
        "| 6 | XOUT | CLOCK | No | OSC | 16MHz crystal output |",
        "| 7 | NRST_B | RESET | No | RESET | Active-low system reset |",
        "| 8 | BOOT_SEL | BOOT | No | BOOT | Boot mode select pull-down 10kohm to GND |",
        "| 9 | PA0 | IO | No | GPIO,ADC | General purpose IO / ADC0 |",
        "| 10 | PA1 | IO | No | GPIO,ADC | General purpose IO / ADC1 |",
        "| 11 | PA2 | IO | Yes | GPIO,UART_TX | UART0 TX / GPIO |",
        "| 12 | PA3 | IO | Yes | GPIO,UART_RX | UART0 RX / GPIO |",
        "| 13 | PA4 | IO | Yes | GPIO,SPI | SPI NSS |",
        "| 14 | PA5 | IO | Yes | GPIO,SPI | SPI SCK |",
        "| 15 | PA6 | IO | Yes | GPIO,SPI | SPI MISO |",
        "| 16 | PA7 | IO | Yes | GPIO,SPI | SPI MOSI |",
        "| 17 | VSS_2 | GND | No | - | Digital ground |",
        "| 18 | VDD_2 | POWER | No | - | Digital 3.3V supply |",
        "| 19 | PA8 | IO | Yes | GPIO,PWM | Timer PWM0 |",
        "| 20 | PA9 | IO | Yes | GPIO,I2C_SCL | I2C0 SCL |",
        "| 21 | PA10 | IO | Yes | GPIO,I2C_SDA | I2C0 SDA |",
        "| 22 | PA11 | IO | Yes | GPIO,PWM | Timer PWM1 |",
        "| 23 | PA12 | IO | Yes | GPIO | General purpose IO |",
        "| 24 | PA13 | IO | Yes | GPIO | General purpose IO |",
        "| 25 | USB_DM | IO | Yes | USB_DM,GPIO | Native USB Full-Speed D- |",
        "| 26 | USB_DP | IO | Yes | USB_DP,GPIO | Native USB Full-Speed D+ |",
        "| 27 | SWDIO | DEBUG | Yes | SWD | Debug data IO |",
        "| 28 | SWCLK | DEBUG | Yes | SWD | Debug clock |",
        "| 29 | PA14 | IO | Yes | GPIO | General purpose IO |",
        "| 30 | PA15 | IO | Yes | GPIO | General purpose IO |",
        "| 31 | VSSA | GND | No | - | Analog ground |",
        "| 32 | VDDA | POWER | No | - | Analog 3.3V supply |",
    ]
    return write_deterministic_datasheet_pdf(pdf_path, [page1, page2])


def test_anti_cheat_zero_chip_hardcoding_in_contract_and_upgrade_engine() -> None:
    """Audit `mcu_contract.py`, `cross_pkg_upgrade.py`, and all 4 `upgrade_*.py` submodules for zero chip-model hardcoding."""
    eng_dir = REPO_ROOT / "src" / "rf_pilot" / "engine"
    contract_src = (eng_dir / "mcu_contract.py").read_text(encoding="utf-8")
    upgrade_src = "\n".join(
        (eng_dir / fname).read_text(encoding="utf-8")
        for fname in (
            "cross_pkg_upgrade.py",
            "upgrade_sch_builder.py",
            "upgrade_pcb_helpers.py",
            "upgrade_pcb_layout.py",
            "upgrade_orchestrator.py",
        )
    )
    ingest_src = (eng_dir / "datasheet_ingest.py").read_text(encoding="utf-8")

    # Invented blind-test tokens must NEVER appear anywhere in production `src/`
    for forbidden_blind in ("AETHER_RV32_X77", "AetherSilicon", "PLL_RREF"):
        assert forbidden_blind not in contract_src
        assert forbidden_blind not in upgrade_src
        assert forbidden_blind not in ingest_src

    # `mcu_contract.py` must have ZERO vendor/chip-family branching (`STM32`, `ESP32`, `CH32`, `RP2040`, `GD32`)
    for vendor_tok in ("STM32", "ESP32", "CH32V", "RP2040", "GD32"):
        assert vendor_tok not in contract_src, f"Vendor token {vendor_tok} leaked into universal mcu_contract.py!"


def test_unseen_fictional_mcu_blind_contract_and_offline_synthesis(tmp_path: Path) -> None:
    """Test A — Unseen Fictional MCU (`AETHER_RV32_X77`, `LQFP-32`) full 5-domain contract & plan synthesis."""
    pdf_path = _build_fictional_aether_rv32_datasheet_pdf(tmp_path)
    src_eprj3 = _copy_clean_source_fixture(tmp_path, "blind_aether")

    profile = ingest_mcu_datasheet(pdf_path, allow_live_lcsc=False)
    assert profile.part_number == "AETHER_RV32_X77"
    assert profile.package == "LQFP-32"
    assert profile.pin_count == 32

    contract = extract_mcu_hardware_contract(profile)

    # Domain 1: Power Domains
    assert contract.power_domains.digital_supply_pins == ["1", "18"]
    assert contract.power_domains.analog_supply_pins == ["32"]
    assert contract.power_domains.ground_pins == ["2", "17"]
    assert contract.power_domains.analog_ground_pins == ["31"]
    assert contract.power_domains.vdd_min_v == pytest.approx(2.0)
    assert contract.power_domains.vdd_max_v == pytest.approx(3.6)
    assert contract.power_domains.peak_current_ma == pytest.approx(120.0)
    assert contract.power_domains.analog_filter_required is True

    # Domain 2: Special External Stabilization & Reference Passives (`CORE_REG_CAP=2.2uF`, `PLL_RREF=10kΩ`)
    by_name = {sp.pin_name: sp for sp in contract.special_external_passives}
    assert "CORE_REG_CAP" in by_name
    assert by_name["CORE_REG_CAP"].passive_kind == "C"
    assert by_name["CORE_REG_CAP"].value_str == "2.2uF"
    assert by_name["CORE_REG_CAP"].target_net == "GND"
    assert "PLL_RREF" in by_name
    assert by_name["PLL_RREF"].passive_kind == "R"
    assert by_name["PLL_RREF"].value_str == "10kΩ"
    assert by_name["PLL_RREF"].target_net == "GND"

    # Domain 3: Clock & Storage (`16MHz` crystal, `CL=12pF` -> `C_load ≈ 2*(12 - 3) = 18pF`, NO antenna)
    clk = contract.clock_and_storage
    assert clk.is_integrated_rf_module is False
    assert clk.has_onboard_antenna is False
    assert clk.requires_external_hse_crystal is True
    assert clk.osc_high_in_pin == "5"
    assert clk.osc_high_out_pin == "6"
    assert clk.crystal_freq_mhz == pytest.approx(16.0)
    assert clk.crystal_cl_pf == pytest.approx(12.0)
    assert clk.matched_load_cap_pf == pytest.approx(18.0)
    assert clk.load_cap_value_str == "18pF"

    # Domain 4: Boot, Reset & Debug (`NRST_B` active-low, `BOOT_SEL` 10kΩ pull-down, `SWD`, `USB_DP/DM`)
    brd = contract.boot_reset_debug
    assert brd.reset_pin is not None
    assert brd.reset_pin.pin_name == "NRST_B"
    assert brd.reset_pin.active_low is True
    assert brd.reset_pin.pull_target_net == "3V3"
    assert len(brd.boot_pins) == 1
    assert brd.boot_pins[0].pin_name == "BOOT_SEL"
    assert brd.boot_pins[0].default_pull == "DOWN"
    assert brd.boot_pins[0].pull_resistor_value == "10kΩ"
    assert brd.boot_pins[0].pull_target_net == "GND"
    assert brd.debug_interface.swd_dio_pin == "27"
    assert brd.debug_interface.swd_clk_pin == "28"
    assert brd.debug_interface.usb_dm_pin == "25"
    assert brd.debug_interface.usb_dp_pin == "26"
    assert brd.debug_interface.uart_tx_pin == "11"
    assert brd.debug_interface.uart_rx_pin == "12"

    # Domain 5: IO Mux Matrix (`PA0..PA15` = 16 GPIOs + `USB_DM/USB_DP` all classified cleanly)
    pa_pins = [s for s in contract.io_mux_matrix.values() if s.pin_name.startswith("PA")]
    assert len(pa_pins) == 16
    assert all(s.usable_as_general_io for s in pa_pins)

    # Source-board partition + read-only dry-run synthesis (`confirmed=False`)
    src_doc = parse_epcb2(src_eprj3.parent / "pcb" / "PCB1.epcb2")
    part = classify_source_board(src_doc)
    assert part.old_mcu is not None
    assert len(part.old_mcu_private_min_sys) >= 3

    out_dir = tmp_path / "aether_dry"
    res = upgrade_mcu_cross_package(
        src_eprj3,
        target_mcu=str(pdf_path),
        output_dir=out_dir,
        confirmed=False,
    )
    assert res["ok"] is True
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert not out_dir.exists()
    plan = res["upgrade_plan"]
    assert plan["has_onboard_antenna"] is False
    assert isinstance(plan.get("dropped_unmodeled_peripherals"), list)
    assert any(d["designator"] == "DC1" for d in plan["dropped_unmodeled_peripherals"])
    specs = plan["sch_specs"]

    special_specs = [s for s in specs if s["role"] == "mcu_special_passive"]
    assert len(special_specs) == 2
    assert {s["value"] for s in special_specs} == {"2.2uF", "10kΩ"}

    xtal_specs = [s for s in specs if s["role"] == "mcu_crystal"]
    xcap_specs = [s for s in specs if s["role"] == "mcu_crystal_cap"]
    assert len(xtal_specs) == 1 and xtal_specs[0]["value"] == "16MHz"
    assert len(xcap_specs) == 2 and all(s["value"] == "18pF" for s in xcap_specs)

    boot_specs = [s for s in specs if s["role"] == "boot"]
    assert len(boot_specs) == 1 and boot_specs[0]["nets"]["1"] == "GND"

    dbg_hdr = next(s for s in specs if s["role"] == "hdr_dbg")
    assert dbg_hdr["nets"] == {"1": "GND", "2": "SWDIO", "3": "SWCLK", "4": "3V3"}

    mcu_sp = next(s for s in specs if s["role"] == "mcu")
    assert mcu_sp["nets"]["25"] == "USB_D_N"
    assert mcu_sp["nets"]["26"] == "USB_D_P"
    # All 16 PA0..PA15 GPIOs must be assigned (14 to breakout headers/LED/button + 2 PA2/PA3 to UART0 bridge)
    for pno in [str(k) for k in range(9, 17)] + [str(k) for k in range(19, 25)] + ["29", "30"]:
        assert pno in mcu_sp["nets"], f"Expected PA pin {pno} mapped in mcu_nets"


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro (lceda-pro) not installed")
@pytest.mark.parametrize(
    ("route_slug", "target_query", "expected_vendor_kw", "expect_antenna", "expect_vcap_count", "expect_crystal"),
    [
        ("esp32_c3_wroom_02", "C2980301", "ESPRESSIF", True, 0, False),
        ("stm32f405rgt6_lqfp64", "C15742", "ST", False, 2, True),
        ("ch32v203g6u6_qfn28", "C5142280", "WCH", False, 0, True),
    ],
)
def test_multi_vendor_real_lcsc_cross_package_live_e2e(
    tmp_path: Path,
    route_slug: str,
    target_query: str,
    expected_vendor_kw: str,
    expect_antenna: bool,
    expect_vcap_count: int,
    expect_crystal: bool,
) -> None:
    """Test B — Live E2E cross-package synthesis across 3 distinct chip vendors & package families."""
    src_eprj3 = _copy_clean_source_fixture(tmp_path, route_slug)
    out_dir = PERSISTED_UPGRADES_ROOT / route_slug
    if out_dir.exists():
        shutil.rmtree(out_dir)

    res = upgrade_mcu_cross_package(
        src_eprj3,
        target_mcu=target_query,
        output_dir=out_dir,
        confirmed=True,
        validate_erc_drc=True,
    )

    assert res["ok"] is True, f"Upgrade failed for {route_slug}: {res}"
    assert res["status"] == "APPLIED"
    hw = res["hardware_contract"]
    assert expected_vendor_kw in (hw["manufacturer"] + " " + hw["part_number"]).upper()
    assert hw["clock_and_storage"]["has_onboard_antenna"] is expect_antenna
    assert len(hw["special_external_passives"]) == expect_vcap_count
    assert hw["clock_and_storage"]["requires_external_hse_crystal"] is expect_crystal

    # Official format validate + native Schematic ERC + repoured native PCB DRC sign-off
    val = res["validation"]
    assert val["format_ok"] is True, f"Format validation failed on {route_slug}: {val}"
    assert val["sch_format_errors"] == 0
    assert val["pcb_format_errors"] == 0
    assert val["erc_passed"] is True, f"Native ERC failed on {route_slug}: {val}"
    assert val["erc_errors"] == 0
    assert val["drc_ran"] is True
    assert val["drc_clearance"] == 0, f"Native DRC clearance error on {route_slug}: {val}"
    assert val["drc_passed"] is True, f"Native DRC failed on {route_slug}: {val}"
    assert val["drc_total"] == 0

    # 100% routability + 0 preflight criticals/warnings
    assert res["summary"]["routability_pct"] == 100.0, f"Unrouted nets on {route_slug}: {res['summary']['unrouted_nets']}"
    assert res["summary"]["unrouted_nets"] == []
    assert res["preflight"]["critical_count"] == 0, f"Preflight criticals on {route_slug}: {res['preflight']}"
    assert res["preflight"]["warning_count"] == 0, f"Preflight warnings on {route_slug}: {res['preflight']}"

    # Verify physical PCB invariants: antenna keepout ONLY on RF module, NEVER on bare LQFP/QFN,
    # AND RT-001a: every MCU power & ground pin across all symbol sub-units (.1/.2) has its 3V3/GND net!
    final_doc = parse_epcb2(res["output_epcb2"])
    verified_pwr_gnd = _assert_imported_mcu_power_ground_nets(
        final_doc,
        [{"role": "mcu", "des": "U1", "nets": {**{p: "3V3" for p in (hw["power_domains"]["digital_supply_pins"] + hw["power_domains"]["analog_supply_pins"] + hw["power_domains"]["backup_supply_pins"] + hw["power_domains"]["usb_supply_pins"])}, **{p: "GND" for p in (hw["power_domains"]["ground_pins"] + hw["power_domains"]["analog_ground_pins"] + hw["power_domains"]["epad_ground_pins"])}}}],
    )
    assert len(verified_pwr_gnd) >= 3, f"Expected all MCU 3V3/GND pins verified on {route_slug}, got {verified_pwr_gnd}"
    prohibit_regions = [
        rg
        for rg in final_doc.regions.values()
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT"
    ]
    if expect_antenna:
        assert len(prohibit_regions) == 4, f"Expected 4-layer antenna PROHIBIT keepout on {route_slug}"
    else:
        assert len(prohibit_regions) == 0, f"False antenna cutout found on bare IC {route_slug}!"

    assert Path(res["output_eprj3"]).is_file()
    for d_key in ("bom_csv", "board_pins_h", "eco_md", "report_html"):
        assert Path(res["deliverables"][d_key]).is_file()
