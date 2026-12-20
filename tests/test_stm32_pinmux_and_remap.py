"""Unit & E2E tests for STM32 family pinmux trap auditing, C macro generation, and safe GPIO auto-remapping."""

from __future__ import annotations

import json
from pathlib import Path

from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument, parse_epcb2
from rf_pilot.eprj3.sch_parser import parse_esch2
from rf_pilot.engine.board_surgery import (
    audit_mcu_pinmux_traps,
    extract_stm32_port_pin,
    generate_firmware_pin_header,
)
from rf_pilot.engine.gpio_remap import find_safe_idle_gpios
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.reshape_planner import execute_board_reshape, plan_board_reshape


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _make_doc(tmp_path: Path, name: str = "stm32_unit.epcb2") -> PcbDocument:
    return PcbDocument(
        source_path=tmp_path / name,
        doc_uuid="doc_stm32",
        client="rf_pilot",
        max_ticket=100,
        pcb_block_end_line=20,
    )


def _add_comp(
    doc: PcbDocument,
    cid: str,
    des: str,
    dev_name: str,
    pins: dict[str, tuple[str, str]],
    *,
    attrs_extra: dict[str, str] | None = None,
    x: float = 300.0,
    y: float = 300.0,
) -> None:
    attrs = {"Designator": des, "DeviceName": dev_name}
    if attrs_extra:
        attrs.update(attrs_extra)
    doc.components[cid] = ComponentPrimitive(
        id=cid,
        ticket=len(doc.components) + 1,
        layer_id=1,
        x=x,
        y=y,
        angle=0.0,
        designator=des,
        attrs=attrs,
    )
    doc.component_pin_meta[cid] = {}
    doc.component_pin_nets[cid] = {}
    for pnum, (pname, pnet) in pins.items():
        if pname:
            doc.component_pin_meta[cid][pnum] = {"name": pname, "type": "IO", "net": pnet}
        doc.component_pin_nets[cid][pnum] = pnet


def test_stm32_swd_debug_pin_conflict_vs_standard_swd_header_no_false_positive(tmp_path: Path) -> None:
    """PA13/PA14 driving peripherals or <=2.2k pull-ups triggers CRITICAL; standard SWD header + 10k pull-up is clean."""
    # Case A: Legitimate SWD programming header J1 + testpoint TP1 + 10k weak pull-up R1
    doc_ok = _make_doc(tmp_path, "swd_clean.epcb2")
    _add_comp(
        doc_ok,
        "u1",
        "U1",
        "STM32F103C8T6",
        {
            "24": ("VDD", "3V3"),
            "23": ("VSS", "GND"),
            "44": ("BOOT0", "GND"),
            "34": ("PA13/SWDIO", "SWDIO"),
            "37": ("PA14/SWCLK", "SWCLK"),
            "14": ("PA4", ""),
        },
    )
    _add_comp(doc_ok, "j1", "J1", "HDR-2.54-1x4", {"1": ("3V3", "3V3"), "2": ("DIO", "SWDIO"), "3": ("CLK", "SWCLK"), "4": ("GND", "GND")})
    _add_comp(doc_ok, "tp1", "TP1", "TESTPOINT", {"1": ("1", "SWDIO")})
    _add_comp(doc_ok, "r1", "R1", "RES_0603", {"1": ("1", "SWDIO"), "2": ("2", "3V3")}, attrs_extra={"Value": "10kΩ"})

    ok_codes = {f.code for f in audit_mcu_pinmux_traps(doc_ok)}
    assert "STM32_SWD_DEBUG_PIN_CONFLICT" not in ok_codes
    assert "STM32_BOOT0_FLOATING_HAZARD" not in ok_codes

    # Case B: PA13 wired to sensor IC U2, and PA14 pulled down via strong 1kΩ resistor R_STRONG
    doc_bad = _make_doc(tmp_path, "swd_conflict.epcb2")
    _add_comp(
        doc_bad,
        "u1",
        "U1",
        "STM32F407VET6",
        {
            "72": ("PA13", "SENSOR_DATA"),
            "76": ("PA14", "SWCLK_STRONG"),
            "94": ("BOOT0", "GND"),
        },
    )
    _add_comp(doc_bad, "u2", "U2", "BME280", {"1": ("SDA", "SENSOR_DATA"), "2": ("GND", "GND"), "3": ("VDD", "3V3"), "4": ("SCL", "SCL"), "5": ("CS", "CS")})
    _add_comp(doc_bad, "rs", "R2", "RES_0603", {"1": ("1", "SWCLK_STRONG"), "2": ("2", "GND")}, attrs_extra={"Value": "1kΩ"})

    swd_findings = [f for f in audit_mcu_pinmux_traps(doc_bad) if f.code == "STM32_SWD_DEBUG_PIN_CONFLICT"]
    assert len(swd_findings) == 2
    assert all(f.severity == "CRITICAL" and f.confidence == "CONFIRMED" and f.category == "boot_interface" for f in swd_findings)
    assert {f.net_name for f in swd_findings} == {"SENSOR_DATA", "SWCLK_STRONG"}


def test_stm32_boot0_floating_hazard_vs_10k_pulldown_and_direct_gnd_clean(tmp_path: Path) -> None:
    """Floating or single-pin isolated BOOT0 triggers CRITICAL; 10k pull-down to GND or jumper is clean."""
    # 1) Completely unconnected BOOT0
    doc_float = _make_doc(tmp_path, "boot0_float.epcb2")
    _add_comp(doc_float, "u1", "U1", "STM32F103RCT6", {"60": ("BOOT0", ""), "1": ("VBAT", "3V3")})
    f_float = [f for f in audit_mcu_pinmux_traps(doc_float) if f.code == "STM32_BOOT0_FLOATING_HAZARD"]
    assert len(f_float) == 1
    assert f_float[0].severity == "CRITICAL"

    # 2) BOOT0 has a net name 'BOOT0_NET' but no resistor/jumper/GND attached (dangling net)
    doc_dangle = _make_doc(tmp_path, "boot0_dangle.epcb2")
    _add_comp(doc_dangle, "u1", "U1", "STM32F103RCT6", {"60": ("BOOT0", "BOOT0_NET")})
    assert any(f.code == "STM32_BOOT0_FLOATING_HAZARD" for f in audit_mcu_pinmux_traps(doc_dangle))

    # 3) BOOT0 pulled down via 10kΩ resistor R_BOOT to GND -> ZERO hazard!
    doc_pd = _make_doc(tmp_path, "boot0_pd.epcb2")
    _add_comp(doc_pd, "u1", "U1", "STM32F103RCT6", {"60": ("BOOT0", "BOOT0_CFG")})
    _add_comp(doc_pd, "rb", "R10", "RES_0603", {"1": ("1", "BOOT0_CFG"), "2": ("2", "GND")}, attrs_extra={"Value": "10kΩ"})
    assert not any(f.code == "STM32_BOOT0_FLOATING_HAZARD" for f in audit_mcu_pinmux_traps(doc_pd))


def test_stm32_jtag_default_pin_trap_on_f1_f4_vs_jtag_header_and_cortex_m0_immunity(tmp_path: Path) -> None:
    """PB3/PB4/PA15 peripheral reuse warns on Full-SWJ STM32F1/F4, ignores JTAG header, and skips SWD-only STM32G0."""
    doc_f1 = _make_doc(tmp_path, "jtag_f1.epcb2")
    _add_comp(
        doc_f1,
        "u1",
        "U1",
        "STM32F103C8T6",
        {
            "38": ("PA15", "FLASH_CS"),
            "39": ("PB3", "JTDO_SWO_DBG"),
            "40": ("PB4", "RELAY_CTRL"),
            "44": ("BOOT0", "GND"),
        },
    )
    _add_comp(doc_f1, "u2", "U2", "W25Q64", {"1": ("CS", "FLASH_CS"), "2": ("DO", "MISO"), "3": ("WP", "3V3"), "4": ("GND", "GND"), "5": ("DI", "MOSI")})
    _add_comp(doc_f1, "j_dbg", "J1", "HDR-JTAG", {"1": ("SWO", "JTDO_SWO_DBG"), "2": ("GND", "GND")})
    _add_comp(doc_f1, "q1", "Q1", "AO3400", {"1": ("G", "RELAY_CTRL"), "2": ("S", "GND"), "3": ("D", "COIL")})

    jtag_traps = [f for f in audit_mcu_pinmux_traps(doc_f1) if f.code == "STM32_JTAG_DEFAULT_PIN_TRAP"]
    assert {f.net_name for f in jtag_traps} == {"FLASH_CS", "RELAY_CTRL"}
    assert all(f.severity == "WARNING" and f.confidence == "CONFIRMED" for f in jtag_traps)

    # Cortex-M0+ STM32G0 has no JTAG port -> plain PB3 driving LED/IC does NOT trigger JTAG trap
    doc_g0 = _make_doc(tmp_path, "g0_no_jtag.epcb2")
    _add_comp(doc_g0, "u1", "U1", "STM32G030C8T6", {"39": ("PB3", "SPI_SCK"), "44": ("BOOT0", "GND")})
    _add_comp(doc_g0, "u2", "U2", "W25Q64", {"1": ("CLK", "SPI_SCK"), "2": ("GND", "GND"), "3": ("VDD", "3V3"), "4": ("CS", "CS"), "5": ("DO", "DO")})
    assert not any(f.code == "STM32_JTAG_DEFAULT_PIN_TRAP" for f in audit_mcu_pinmux_traps(doc_g0))


def test_stm32_backup_domain_pc13_330r_led_critical_vs_4k7_led_and_button_safe(tmp_path: Path) -> None:
    """PC13 sinking >3mA LED via 330Ω (both topologies) is CRITICAL; >=2.2kΩ LED or button input is safe."""
    # Topology A: +3V3 -> R1(330Ω) -> LED1 -> PC13 (active-low sink > 3mA -> CRITICAL)
    doc_330 = _make_doc(tmp_path, "pc13_330r.epcb2")
    _add_comp(doc_330, "u1", "U1", "STM32F103C8T6", {"2": ("PC13-TAMPER-RTC", "LED_K"), "44": ("BOOT0", "GND")})
    _add_comp(doc_330, "led1", "LED1", "LED_0603", {"1": ("A", "LED_A"), "2": ("K", "LED_K")})
    _add_comp(doc_330, "r1", "R1", "RES_0603", {"1": ("1", "3V3"), "2": ("2", "LED_A")}, attrs_extra={"Value": "330Ω"})

    bkp_330 = [f for f in audit_mcu_pinmux_traps(doc_330) if f.code == "STM32_BACKUP_DOMAIN_WEAK_DRIVE"]
    assert len(bkp_330) == 1
    assert bkp_330[0].severity == "CRITICAL"

    # Topology B: PC13 -> R2(4.7kΩ) -> LED2 -> GND (<0.5mA) AND PC14 -> SW1 button + 10kΩ pull-up -> ZERO CRITICAL!
    doc_safe = _make_doc(tmp_path, "pc13_safe.epcb2")
    _add_comp(
        doc_safe,
        "u1",
        "U1",
        "STM32F103C8T6",
        {"2": ("PC13", "STATUS_LED"), "3": ("PC14", "KEY_IN"), "44": ("BOOT0", "GND")},
    )
    _add_comp(doc_safe, "r2", "R2", "RES_0603", {"1": ("1", "STATUS_LED"), "2": ("2", "LED2_A")}, attrs_extra={"Value": "4.7kΩ"})
    _add_comp(doc_safe, "led2", "LED2", "LED_0603", {"1": ("A", "LED2_A"), "2": ("K", "GND")})
    _add_comp(doc_safe, "sw1", "SW1", "TACTILE_SWITCH", {"1": ("1", "KEY_IN"), "2": ("2", "GND")})
    _add_comp(doc_safe, "r3", "R3", "RES_0603", {"1": ("1", "KEY_IN"), "2": ("2", "3V3")}, attrs_extra={"Value": "10kΩ"})

    assert not any(f.severity == "CRITICAL" for f in audit_mcu_pinmux_traps(doc_safe))
    assert not any(f.code == "STM32_BACKUP_DOMAIN_WEAK_DRIVE" for f in audit_mcu_pinmux_traps(doc_safe))


def test_stm32_lse_osc32_and_hse_osc_crystal_pin_reuse_conflicts(tmp_path: Path) -> None:
    """Clean LSE 32.768kHz & HSE 8MHz crystal networks pass; illegal external peripheral reuse triggers CRITICAL."""
    doc = _make_doc(tmp_path, "osc_check.epcb2")
    _add_comp(
        doc,
        "u1",
        "U1",
        "STM32F103RCT6",
        {
            "3": ("PC14-OSC32_IN", "LSE_IN"),
            "4": ("PC15-OSC32_OUT", "LSE_OUT"),
            "5": ("PD0-OSC_IN", "HSE_IN"),
            "6": ("PD1-OSC_OUT", "HSE_OUT"),
            "60": ("BOOT0", "GND"),
        },
    )
    _add_comp(doc, "y1", "Y1", "32.768KHz_XTAL", {"1": ("1", "LSE_IN"), "2": ("2", "LSE_OUT")})
    _add_comp(doc, "c1", "C1", "CAP_0402", {"1": ("1", "LSE_IN"), "2": ("2", "GND")}, attrs_extra={"Value": "12pF"})
    _add_comp(doc, "c2", "C2", "CAP_0402", {"1": ("1", "LSE_OUT"), "2": ("2", "GND")}, attrs_extra={"Value": "12pF"})
    _add_comp(doc, "y2", "Y2", "8MHz_CRYSTAL", {"1": ("1", "HSE_IN"), "2": ("2", "HSE_OUT")})
    _add_comp(doc, "c3", "C3", "CAP_0402", {"1": ("1", "HSE_IN"), "2": ("2", "GND")}, attrs_extra={"Value": "22pF"})
    _add_comp(doc, "c4", "C4", "CAP_0402", {"1": ("1", "HSE_OUT"), "2": ("2", "GND")}, attrs_extra={"Value": "22pF"})
    _add_comp(doc, "rfb", "R1", "RES_0402", {"1": ("1", "HSE_IN"), "2": ("2", "HSE_OUT")}, attrs_extra={"Value": "1MΩ"})

    # Clean crystal circuitry -> 0 findings
    assert audit_mcu_pinmux_traps(doc) == []

    # Wire external peripheral LED1 onto LSE_IN and U2 onto HSE_IN -> both caught as CRITICAL!
    _add_comp(doc, "led1", "LED1", "LED_0603", {"1": ("A", "LSE_IN"), "2": ("K", "GND")})
    _add_comp(doc, "u2", "U2", "CH340N", {"1": ("UD+", "DP"), "2": ("UD-", "DM"), "3": ("GND", "GND"), "4": ("RXD", "HSE_IN"), "5": ("VCC", "3V3")})
    codes = {f.code: f for f in audit_mcu_pinmux_traps(doc)}
    assert "STM32_BACKUP_DOMAIN_WEAK_DRIVE" in codes and codes["STM32_BACKUP_DOMAIN_WEAK_DRIVE"].severity == "CRITICAL"
    assert "STM32_OSC_PIN_CONFLICT" in codes and codes["STM32_OSC_PIN_CONFLICT"].severity == "CRITICAL"


def test_stm32_48pin_fallback_inference_and_firmware_pin_header_macros(tmp_path: Path) -> None:
    """Explicit 48-pin C8T6/CBU6 models infer missing pin names accurately & emit PA/PB macros; 100-pin VET6 never guesses."""
    assert extract_stm32_port_pin("PA13/JTMS-SWDIO") == "PA13"
    assert extract_stm32_port_pin("PC13-TAMPER-RTC") == "PC13"

    # 1) STM32G431CBU6 (UFQFPN-48) with NO symbol pin names: pin 36=PA13(SWDIO), pin 13=PA5, pin 25=PB12, pin 46=PB8-BOOT0(floating!)
    doc_g4 = _make_doc(tmp_path, "g431_no_sym.epcb2")
    _add_comp(
        doc_g4,
        "u1",
        "U1",
        "STM32G431CBU6",
        {
            "1": ("", "3V3"),
            "13": ("", "SPI_SCK"),
            "14": ("", "SPI_MISO"),
            "15": ("", "SPI_MOSI"),
            "23": ("", "3V3"),
            "25": ("", "SPI_CS"),
            "35": ("", "3V3"),
            "36": ("", "BAD_SWD_LED"),
            "48": ("", "3V3"),
            "49": ("", "GND"),
        },
    )
    _add_comp(doc_g4, "u2", "U2", "W25Q128", {"1": ("CS", "SPI_CS"), "2": ("DO", "SPI_MISO"), "3": ("GND", "GND"), "4": ("DI", "SPI_MOSI"), "5": ("CLK", "SPI_SCK")})
    _add_comp(doc_g4, "led1", "LED1", "LED_0603", {"1": ("A", "BAD_SWD_LED"), "2": ("K", "GND")})

    g4_codes = {f.code for f in audit_mcu_pinmux_traps(doc_g4)}
    assert "STM32_SWD_DEBUG_PIN_CONFLICT" in g4_codes
    assert "STM32_BOOT0_FLOATING_HAZARD" in g4_codes

    hdr = generate_firmware_pin_header(doc_g4)
    assert "#ifndef PA5" in hdr
    assert "#define PIN_SPI_SCK                      PA5  // -> U2 (PA5, pin 13)" in hdr
    assert "#define PIN_SPI_CS                       PB12  // -> U2 (PB12, pin 25)" in hdr

    # 2) Non-48-pin STM32F407VET6 (LQFP-100) with NO symbol pin names -> MUST NOT guess 48-pin numbers!
    doc_100 = _make_doc(tmp_path, "f407_100_no_sym.epcb2")
    _add_comp(doc_100, "u1", "U1", "STM32F407VET6", {str(i): ("", f"SIG_{i}") for i in range(30, 40)})
    _add_comp(doc_100, "led1", "LED1", "LED_0603", {"1": ("A", "SIG_34"), "2": ("K", "GND")})
    assert audit_mcu_pinmux_traps(doc_100) == []


def test_stm32_safe_gpio_classification_blocks_all_reserved_pins_and_usb_conditional(tmp_path: Path) -> None:
    """Verify STM32 safe GPIO filter blocks SWD, JTAG, PC13-15, BOOT0/BOOT1, F1 PD0/1, OSC, NRST, power, and USB PA11/12."""
    doc = _make_doc(tmp_path, "stm32_safety.epcb2")
    _add_comp(
        doc,
        "u_stm",
        "U1",
        "STM32F103C8T6",
        {
            "1": ("VBAT", ""),
            "2": ("PC13", ""),
            "3": ("PC14-OSC32_IN", ""),
            "4": ("PC15-OSC32_OUT", ""),
            "5": ("PD0", ""),  # 48-pin STM32F1 PD0 -> blocked even without OSC suffix!
            "6": ("PD1", ""),
            "7": ("NRST", ""),
            "8": ("VSSA", ""),
            "9": ("VDDA", ""),
            "14": ("PA4", ""),  # SAFE
            "18": ("PB0", ""),  # SAFE
            "20": ("PB2/BOOT1", ""),
            "24": ("VDD", ""),
            "32": ("PA11", ""),  # Blocked iff USB used
            "33": ("PA12", ""),  # Blocked iff USB used
            "34": ("PA13", ""),
            "37": ("PA14", ""),
            "38": ("PA15", ""),
            "39": ("PB3", ""),
            "40": ("PB4", ""),
            "44": ("BOOT0", ""),
            "99": ("VCAP_1", ""),
        },
    )
    _add_comp(doc, "usb1", "USB1", "TYPE-C-16P", {"1": ("VBUS", "5V"), "2": ("GND", "GND")})

    fam, cands_usb, _ = find_safe_idle_gpios(doc, "u_stm")
    assert fam == "stm32"
    assert [c.pin_name for c in cands_usb] == ["PA4", "PB0"]

    # When USB is explicitly not used on board, PA11 & PA12 become valid general-purpose GPIOs
    _, cands_no_usb, _ = find_safe_idle_gpios(doc, "u_stm", usb_in_use=False)
    assert [c.pin_name for c in cands_no_usb] == ["PA4", "PB0", "PA11", "PA12"]


def _build_stm32_e2e_project(proj_dir: Path, *, occupy_safe_pins: bool = False) -> Path:
    """Build a complete STM32F103C8T6 .esch2 + .epcb2 project with PA13 & PB3 conflicts."""
    pcb_dir = proj_dir / "pcb"
    sch_dir = proj_dir / "sch"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    sch_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "stm32_demo.eprj3").write_text('{"name":"stm32_demo"}\n', encoding="utf-8")

    sym_2p = "1100000000000001"
    sym_stm = "1100000000000002"
    fp_0603 = "2100000000000001"
    fp_stm = "2100000000000002"
    dev_stm = "3100000000000001"
    dev_res = "3100000000000002"
    dev_cap = "3100000000000003"

    def _p_attr(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"partId": "pid1", "parentId": pid, "key": k, "value": v})

    def _s_attr(aid: str, tk: int, cid: str, k: str, v: str) -> str:
        return _rec("ATTR", aid, tk, {"parentId": cid, "key": k, "value": v, "valueVisible": False})

    # STM32 symbol pins: 34=PA13(conflict LED_DRV), 39=PB3(JTAG trap SPI_CS), 14=PA4(idle), 16=PA6(idle),
    # 15=PA5(SPI_SCK), 44=BOOT0(GND), 7=NRST(NRST_NET), 24=VDD(3V3), 23=VSS(GND)
    stm_pins = [
        ("mp34", "34", "PA13/SWDIO", 40, 60, 180),
        ("mp39", "39", "PB3/JTDO", 40, 40, 180),
        ("mp14", "14", "PA4", 40, 20, 180),
        ("mp16", "16", "PA6", 40, 0, 180),
        ("mp15", "15", "PA5", 40, -20, 180),
        ("mp44", "44", "BOOT0", -40, 40, 0),
        ("mp7", "7", "NRST", -40, 20, 0),
        ("mp24", "24", "VDD", -40, 0, 0),
        ("mp23", "23", "VSS", -40, -20, 0),
    ]
    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_2p, "version": "1"}),
        _rec("META", "META", 1, {"title": "PASSIVE_2P", "docType": 2}),
        _rec("PART", "pid1", 2, {"BBOX": [-10, -5, 10, 5]}),
        _rec("PIN", "e1", 3, {"partId": "pid1", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _p_attr("pa1", 4, "e1", "Pin Name", "1"),
        _p_attr("pa2", 5, "e1", "Pin Number", "1"),
        _rec("PIN", "e2", 6, {"partId": "pid1", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _p_attr("pa3", 7, "e2", "Pin Name", "2"),
        _p_attr("pa4", 8, "e2", "Pin Number", "2"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_stm, "version": "1"}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "tags": ["单片机"], "docType": 2}),
        _rec("PART", "pid1", 2, {"BBOX": [-40, -60, 40, 80]}),
    ]
    stk = 10
    for pid, pnum, pname, px, py, rot in stm_pins:
        sch_lines.append(_rec("PIN", pid, stk, {"partId": "pid1", "x": px, "y": py, "length": 10, "rotation": rot}))
        sch_lines.append(_p_attr(f"{pid}_n", stk + 1, pid, "Pin Name", pname))
        sch_lines.append(_p_attr(f"{pid}_m", stk + 2, pid, "Pin Number", pnum))
        stk += 3

    sch_lines.extend([
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_stm, "version": "1"}),
        _rec("META", "META", 1, {"title": "STM32F103C8T6", "tags": ["单片机"], "attributes": {"Symbol": sym_stm, "Footprint": fp_stm}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_res, "version": "1"}),
        _rec("META", "META", 1, {"title": "RES_0603", "tags": ["电阻"], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_cap, "version": "1"}),
        _rec("META", "META", 1, {"title": "CAP_0603", "tags": ["电容"], "attributes": {"Symbol": sym_2p, "Footprint": fp_0603}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": "9100000000000001", "version": "1"}),
        _rec("META", "META", 1, {"title": "P1"}),
        _rec("COMPONENT", "sch_u1", 50, {"partId": "pid1", "x": 200, "y": -200, "rotation": 0, "isMirror": False}),
        _s_attr("su1_s", 51, "sch_u1", "Symbol", sym_stm),
        _s_attr("su1_d", 52, "sch_u1", "Device", dev_stm),
        _s_attr("su1_u", 53, "sch_u1", "Unique ID", "uid_u1"),
        _s_attr("su1_des", 54, "sch_u1", "Designator", "U1"),
        _s_attr("su1_val", 55, "sch_u1", "Value", "STM32F103C8T6"),
        # Wire on U1 pin 34 tip (240, -140) -> LED_DRV; pin 39 tip (240, -160) -> SPI_CS
        _rec("WIRE", "w_34", 60, {"zIndex": 5}),
        _rec("LINE", "l_34", 61, {"startX": 240, "startY": -140, "endX": 280, "endY": -140, "lineGroup": "w_34"}),
        _s_attr("a_34", 62, "w_34", "NET", "LED_DRV"),
        _rec("WIRE", "w_39", 63, {"zIndex": 5}),
        _rec("LINE", "l_39", 64, {"startX": 240, "startY": -160, "endX": 280, "endY": -160, "lineGroup": "w_39"}),
        _s_attr("a_39", 65, "w_39", "NET", "SPI_CS"),
    ])
    (sch_dir / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8", newline="\n")

    def _fpad(pid: str, tk: int, num: str, cx: float, cy: float) -> str:
        return _rec("PAD", pid, tk, {"netName": "", "layerId": 1, "num": num, "centerX": cx, "centerY": cy, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}})

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_0603, "version": "1"}),
        _rec("META", "META", 1, {"title": "0603"}),
        _fpad("p1", 2, "1", -28, 0),
        _fpad("p2", 3, "2", 28, 0),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_stm, "version": "1"}),
        _rec("META", "META", 1, {"title": "LQFP-48"}),
        _fpad("mp34", 2, "34", -70, 90),
        _fpad("mp14", 3, "14", -70, 50),
        _fpad("mp39", 4, "39", -70, 0),
        _fpad("mp16", 5, "16", -70, -40),
        _fpad("mp15", 6, "15", -70, -80),
        _fpad("mp44", 7, "44", 70, 60),
        _fpad("mp7", 8, "7", 70, 20),
        _fpad("mp24", 9, "24", 70, -20),
        _fpad("mp23", 10, "23", 70, -60),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "8100000000000001", "version": "1"}),
        _rec("META", "META", 1, {"title": "PCB1"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Board Outline", "use": True}),
        _rec("LINE", "ol1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1200, "endY": 0, "width": 5, "locked": True}),
        _rec("LINE", "ol2", 6, {"netName": "", "layerId": 11, "startX": 1200, "startY": 0, "endX": 1200, "endY": 900, "width": 5, "locked": True}),
        _rec("LINE", "ol3", 7, {"netName": "", "layerId": 11, "startX": 1200, "startY": 900, "endX": 0, "endY": 900, "width": 5, "locked": True}),
        _rec("LINE", "ol4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 900, "endX": 0, "endY": 0, "width": 5, "locked": True}),
        _rec("COMPONENT", "pcb_u1", 20, {"layerId": 1, "x": 450, "y": 450, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32F103C8T6", "Value": "STM32F103C8T6", "Unique ID": "uid_u1", "Device": dev_stm, "Footprint": fp_stm}}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","34","mp34"]', 21, {"padNet": "LED_DRV"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","39","mp39"]', 22, {"padNet": "SPI_CS"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","15","mp15"]', 23, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","44","mp44"]', 24, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","7","mp7"]', 25, {"padNet": "NRST_NET"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","24","mp24"]', 26, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","pcb_u1","23","mp23"]', 27, {"padNet": "GND"}),
        # External load R1 (1kΩ on LED_DRV) and R2 (10kΩ pullup on SPI_CS) and C1 decoupling
        _rec("COMPONENT", "pcb_r1", 30, {"layerId": 1, "x": 200, "y": 520, "angle": 0, "attrs": {"Designator": "R1", "DeviceName": "RES_0603", "Value": "1kΩ", "Footprint": fp_0603, "Supplier Part": "C21190", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","pcb_r1","1","p1"]', 31, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","pcb_r1","2","p2"]', 32, {"padNet": "LED_DRV"}),
        _rec("COMPONENT", "pcb_r2", 33, {"layerId": 1, "x": 200, "y": 430, "angle": 0, "attrs": {"Designator": "R2", "DeviceName": "RES_0603", "Value": "10kΩ", "Footprint": fp_0603, "Supplier Part": "C25804", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","pcb_r2","1","p1"]', 34, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","pcb_r2","2","p2"]', 35, {"padNet": "SPI_CS"}),
        _rec("COMPONENT", "pcb_r3", 36, {"layerId": 1, "x": 620, "y": 470, "angle": 0, "attrs": {"Designator": "R3", "DeviceName": "RES_0603", "Value": "10kΩ", "Footprint": fp_0603, "Supplier Part": "C25804", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","pcb_r3","1","p1"]', 37, {"padNet": "NRST_NET"}),
        _rec("PAD_NET", '["PAD_NET","pcb_r3","2","p2"]', 38, {"padNet": "3V3"}),
        _rec("COMPONENT", "pcb_c1", 39, {"layerId": 1, "x": 600, "y": 430, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "CAP_0603", "Value": "100nF", "Voltage Rating": "50V", "Footprint": fp_0603, "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}}),
        _rec("PAD_NET", '["PAD_NET","pcb_c1","1","p1"]', 40, {"padNet": "3V3"}),
        _rec("PAD_NET", '["PAD_NET","pcb_c1","2","p2"]', 41, {"padNet": "GND"}),
        # Old copper traces on PA13 (380,540)->(228,520) and PB3 (380,450)->(228,430)
        _rec("LINE", "old_pa13_tr", 50, {"netName": "LED_DRV", "layerId": 1, "startX": 380, "startY": 540, "endX": 228, "endY": 520, "width": 8.0}),
        _rec("LINE", "old_pb3_tr", 51, {"netName": "SPI_CS", "layerId": 1, "startX": 380, "startY": 450, "endX": 228, "endY": 430, "width": 8.0}),
    ]
    if occupy_safe_pins:
        pcb_lines.append(_rec("PAD_NET", '["PAD_NET","pcb_u1","14","mp14"]', 60, {"padNet": "BUSY_1"}))
        pcb_lines.append(_rec("PAD_NET", '["PAD_NET","pcb_u1","16","mp16"]', 61, {"padNet": "BUSY_2"}))

    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8", newline="\n")
    return proj_dir


def test_stm32_end_to_end_linked_sch_pcb_headers_auto_remap(tmp_path: Path) -> None:
    """Verify PA13 SWD conflict (P0) & PB3 JTAG trap (P1) auto-remap to safe PA4/PA6 across .esch2 + .epcb2 + board_pins.h."""
    proj = _build_stm32_e2e_project(tmp_path / "stm32_e2e", occupy_safe_pins=False)
    plan = plan_board_reshape(proj, goals=["gpio_remap"])
    gpio_items = [it for it in plan["items"] if it["domain"] == "gpio_remap"]
    assert len(gpio_items) == 2
    by_net = {it["nets"][0]: it for it in gpio_items}
    assert by_net["LED_DRV"]["tier"] == "P0_CRITICAL"
    assert by_net["LED_DRV"]["params"]["to_pin"] == "14"  # PA4
    assert by_net["SPI_CS"]["tier"] == "P1_RECOMMENDED"
    assert by_net["SPI_CS"]["params"]["to_pin"] == "16"  # PA6

    out_dir = tmp_path / "stm32_exec"
    res = execute_board_reshape(proj, out_dir, plan_dict=plan, confirmed=True)
    assert res["status"] == "EXECUTED" and res["executed"] is True

    after_pcb = parse_epcb2(res["patched_epcb2"])
    after_sch = parse_esch2(res["patched_schematic_files"][0])

    # Old pins 34 (PA13) & 39 (PB3) detached in both SCH and PCB; new pins 14 (PA4) & 16 (PA6) connected & routed!
    sch_nets = after_sch.get_component_pin_nets("U1")
    assert sch_nets["34"] == "" and sch_nets["39"] == ""
    assert sch_nets["14"] == "LED_DRV" and sch_nets["16"] == "SPI_CS"
    assert after_pcb.component_pin_nets["pcb_u1"].get("34", "") == ""
    assert after_pcb.component_pin_nets["pcb_u1"].get("39", "") == ""
    assert after_pcb.component_pin_nets["pcb_u1"]["14"] == "LED_DRV"
    assert after_pcb.component_pin_nets["pcb_u1"]["16"] == "SPI_CS"
    assert "old_pa13_tr" not in after_pcb.lines
    assert "old_pb3_tr" not in after_pcb.lines
    assert len(after_pcb.net_lines("LED_DRV")) >= 1
    assert len(after_pcb.net_lines("SPI_CS")) >= 1

    # Both STM32 pinmux hazards eliminated!
    after_codes = {f.code for f in run_preflight_audit(after_pcb).findings}
    assert "STM32_SWD_DEBUG_PIN_CONFLICT" not in after_codes
    assert "STM32_JTAG_DEFAULT_PIN_TRAP" not in after_codes

    # Firmware header updated with clean STM32 PA4 / PA6 / PA5 macros
    pins_h = Path(res["board_pins_h_path"]).read_text(encoding="utf-8")
    assert "#define PIN_LED_DRV                      PA4" in pins_h
    assert "#define PIN_SPI_CS                       PA6" in pins_h
    assert "#define PIN_SPI_SCK                      PA5" in pins_h


def test_stm32_zero_idle_safe_pins_degrades_to_manual_review(tmp_path: Path) -> None:
    """When 0 safe idle PA/PB/PC GPIOs remain on STM32, auto-remap honestly degrades to MANUAL_REVIEW."""
    proj = _build_stm32_e2e_project(tmp_path / "stm32_exhausted", occupy_safe_pins=True)
    plan = plan_board_reshape(proj, goals=["gpio_remap"])
    gpio_items = [it for it in plan["items"] if it["domain"] == "gpio_remap"]
    assert len(gpio_items) == 2
    for it in gpio_items:
        assert it["tier"] == "MANUAL_REVIEW"
        assert it["automatable"] is False
        assert it["execution_mode"] == "manual_only"
        assert "GPIO_NO_SAFE_IDLE_PIN" in it["finding_codes"]
