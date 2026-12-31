"""v4.5 Phase B5 — modular Chinese function-frame schematic with outward pin-stub fanout + electrical sign-off."""

from __future__ import annotations

from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.sch_fanout_builder import append_modular_fanout_to_patcher, build_modular_fanout_schematic
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, find_esch2_files, parse_esch2
from test_v45_phase_a_executors import _write_synthetic_board

_HAS_LCEDA = detect_lceda_executable() is not None


def _three_modules() -> list[dict]:
    return [
        {"title": "电源稳压模块", "components": [
            {"designator": "U1", "role": "ldo", "value": "AMS1117-3.3", "package": "SOT-223", "lcsc_id": "C6186", "mpn": "AMS1117-3.3",
             "pins": {"1": "GND", "2": "3V3", "3": "5V_IN"}, "pin_names": {"1": "GND", "2": "VOUT", "3": "VIN"}},
            {"designator": "C1", "role": "capacitor", "value": "10uF", "package": "0805", "lcsc_id": "C15850", "pins": {"1": "5V_IN", "2": "GND"}},
            {"designator": "C2", "role": "capacitor", "value": "10uF", "package": "0805", "lcsc_id": "C15850", "pins": {"1": "3V3", "2": "GND"}},
            {"designator": "C3", "role": "capacitor", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "pins": {"1": "3V3", "2": "GND"}},
        ]},
        {"title": "主控与传感接口", "components": [
            {"designator": "U2", "role": "sensor", "value": "SHT30-DIS", "package": "DFN-8", "lcsc_id": "",
             "pins": {"1": "I2C_SDA", "2": "ADDR", "3": "ALERT", "4": "I2C_SCL", "5": "3V3", "6": "NRST", "7": "", "8": "GND"},
             "pin_names": {"1": "SDA", "2": "ADDR", "3": "ALERT", "4": "SCL", "5": "VDD", "6": "nRESET", "7": "NC", "8": "VSS"}},
            {"designator": "R1", "role": "resistor", "value": "4.7kΩ", "package": "0603", "lcsc_id": "C23162", "pins": {"1": "3V3", "2": "I2C_SDA"}},
            {"designator": "R2", "role": "resistor", "value": "4.7kΩ", "package": "0603", "lcsc_id": "C23162", "pins": {"1": "3V3", "2": "I2C_SCL"}},
            {"designator": "R3", "role": "resistor", "value": "10kΩ", "package": "0603", "lcsc_id": "C25804", "pins": {"1": "ADDR", "2": "GND"}},
        ]},
        {"title": "状态指示与调试", "components": [
            {"designator": "R4", "role": "resistor", "value": "1kΩ", "package": "0603", "lcsc_id": "C21190", "pins": {"1": "3V3", "2": "LED_A"}},
            {"designator": "D1", "role": "led", "value": "Green", "package": "0603", "lcsc_id": "C72043", "pins": {"1": "GND", "2": "LED_A"}},
            {"designator": "J1", "role": "connector", "value": "SWD 4P", "package": "HDR-2.54-4P", "lcsc_id": "",
             "pins": {"1": "3V3", "2": "I2C_SDA", "3": "I2C_SCL", "4": "GND"}},
        ]},
    ]


def test_three_module_schematic_from_scratch_signs_off(tmp_path: Path) -> None:
    res = build_modular_fanout_schematic(_three_modules(), output_dir=tmp_path, run_electrical_audit=True, run_lceda_format_validate=_HAS_LCEDA)
    assert res["ok"] is True
    assert res["module_count"] == 3 and res["component_count"] == 11
    assert res["pin_net_fidelity_ok"] is True and not res["pin_net_mismatches"]
    assert res["verified_pins_count"] == res["total_declared_pins_count"]
    erc = res["erc_checks"]
    assert erc["erc_passed"] is True
    assert not erc["frame_overlaps"] and not erc["stub_short_violations"] and not erc["power_gnd_shorts"]
    assert res["semantic_audit"]["critical_count"] == 0
    # Honest catalog reporting: parts without an LCSC id are listed as unverified, never fabricated
    assert res["lcsc_coverage"]["unverified_count"] >= 1
    if _HAS_LCEDA:
        assert res["format_validation"]["format_error_count"] == 0, res["format_validation"]["format_problems"][:5]
    # Every module frame is a disjoint rectangle
    boxes = [m["bbox"] for m in res["modules"]]
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            a, b = boxes[i], boxes[j]
            assert a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1]


def test_negative_rail_nc_pins_and_auto_designators(tmp_path: Path) -> None:
    mods = [{"title": "双电源运放", "components": [
        {"prefix": "U", "role": "ic", "value": "NE5532", "package": "SOIC-8",
         "pins": {"1": "OUT_A", "2": "INN_A", "3": "INP_A", "4": "-12V", "5": "", "6": "", "7": "", "8": "+12V"}},
        {"prefix": "C", "role": "capacitor", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "pins": {"1": "+12V", "2": "GND"}},
        {"prefix": "C", "role": "capacitor", "value": "100nF", "package": "0603", "lcsc_id": "C14663", "pins": {"1": "-12V", "2": "GND"}},
        {"prefix": "R", "role": "resistor", "value": "10kΩ", "package": "0603", "lcsc_id": "C25804", "pins": {"1": "OUT_A", "2": "INN_A"}},
    ]}]
    res = build_modular_fanout_schematic(mods, output_dir=tmp_path, run_electrical_audit=True, run_lceda_format_validate=_HAS_LCEDA)
    assert res["ok"] is True and res["pin_net_fidelity_ok"] is True
    des = sorted(c["designator"] for c in res["components"])
    assert des == ["C1", "C2", "R1", "U1"]
    assert res["erc_checks"]["erc_passed"] is True
    if _HAS_LCEDA:
        assert res["format_validation"]["format_error_count"] == 0


def test_append_to_existing_schematic_preserves_original_pins(tmp_path: Path) -> None:
    proj = _write_synthetic_board(tmp_path / "host", include_gnd_pours=False, with_schematic=True)
    esch = find_esch2_files(proj)[0]
    before = parse_esch2(esch)
    orig = {d: dict(before.get_component_pin_nets(d)) for d in ("R1", "R2", "C1")}
    patcher = SafeEschPatcher(before)
    add = append_modular_fanout_to_patcher(patcher, _three_modules()[2:])
    assert add.get("ok", True) is not False
    out = tmp_path / "out.esch2"
    patcher.write_to_file(out)
    after = parse_esch2(out)
    for d, nets in orig.items():
        assert dict(after.get_component_pin_nets(d)) == nets, f"existing {d} pins were corrupted"
    assert after.get_component_pin_nets("D1").get("2") == "LED_A"
    assert after.get_component_pin_nets("J1").get("4") == "GND"


@pytest.mark.skipif(not _HAS_LCEDA, reason="lceda-pro not installed")
def test_appended_schematic_passes_official_format_validate(tmp_path: Path) -> None:
    from rf_pilot.eda.lceda_cli import LcedaCli

    proj = _write_synthetic_board(tmp_path / "host2", include_gnd_pours=False, with_schematic=True)
    patcher = SafeEschPatcher(parse_esch2(find_esch2_files(proj)[0]))
    append_modular_fanout_to_patcher(patcher, _three_modules()[:1])
    out = tmp_path / "appended.esch2"
    patcher.write_to_file(out)
    baseline = LcedaCli().format_validate(find_esch2_files(proj)[0]).error_count
    assert LcedaCli().format_validate(out).error_count <= baseline


def test_mosfet_to252_and_sot23_pins_never_collide_and_passives_embed_footprints(tmp_path: Path) -> None:
    """P0-3 regression: 1=G/2=D/3=S (TO-252/TO-220) and 1=G/2=S/3=D (SOT-23) MOSFET pins never short on same coord."""
    from rf_pilot.engine.sch_fanout_symbols import _compute_4side_symbol_plan

    for role in ("nmos", "pmos"):
        for pnames in ({"1": "G", "2": "D", "3": "S"}, {"1": "G", "2": "S", "3": "D"}):
            plan = _compute_4side_symbol_plan(
                {
                    "role": role,
                    "pins": {"1": "GATE", "2": "NET2", "3": "NET3"},
                    "pin_names": pnames,
                    "pin_sides": {},
                    "pin_types": {},
                },
                y_up=False,
            )
            coords = [(p["x"], p["y"]) for p in plan["pins"]]
            assert len(set(coords)) == 3, f"Colliding {role} pins for {pnames}: {plan['pins']}"

    mods = [
        {
            "title": "功率开关模块",
            "components": [
                {"designator": "Q1", "role": "nmos", "value": "IRFB4110", "package": "TO-220",
                 "pins": {"1": "GATE_PWM", "2": "SW_DRAIN", "3": "GND"}, "pin_names": {"1": "G", "2": "D", "3": "S"}},
                {"designator": "R1", "role": "resistor", "value": "10R", "package": "0603", "pins": {"1": "DRV_OUT", "2": "GATE_PWM"}},
            ],
        }
    ]
    res = build_modular_fanout_schematic(mods, output_dir=tmp_path / "mos_sch", run_electrical_audit=True)
    assert res["ok"] is True and res["pin_net_fidelity_ok"] is True
    sdoc = parse_esch2(res["output_esch2"])
    assert sdoc.get_component_pin_nets("Q1") == {"1": "GATE_PWM", "2": "SW_DRAIN", "3": "GND"}
    r1 = next(c for c in sdoc.components.values() if c.designator == "R1")
    assert r1.attrs.get("Footprint"), "2-pin passive must embed a Footprint UUID for native ERC=0"
