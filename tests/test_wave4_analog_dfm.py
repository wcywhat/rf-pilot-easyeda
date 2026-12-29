"""Unit & real-board tests for Wave-4 Analog, Resistor Power Derating, RF Cascade & DFM Auditor."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analog_dfm_audit import (
    AnalogDfmFinding,
    RF_STAGE_CATALOG,
    SMD_RESISTOR_RATED_POWER_W,
    _pi_pad_loss_db,
    _t_pad_loss_db,
    check_analog_circuit_hazards,
    check_dfm_hand_solder_and_testability,
    check_resistor_power_derating,
    check_rf_cascade_power_budget,
    run_analog_rf_dfm_audit,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------------------
# Synthetic .epcb2 Builders
# ---------------------------------------------------------------------------
def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _make_board(path: Path, extra_recs: list[str], *, sgl_conn_type: str = "DIVERGENCE") -> Path:
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"w4-test","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "TOP_SILKSCREEN", "layerName": "TopSilk", "use": True}),
        _rec("LAYER", '["LAYER",4]', 4, {"layerType": "BOTTOM_SILKSCREEN", "layerName": "BotSilk", "use": True}),
        _rec(
            "RULE",
            '["RULE","COPPER","copperRegion"]',
            5,
            {
                "ruleState": "DEFAULT",
                "ruleContext": {
                    "unit": "mm",
                    "sglPad": {"isOpen": True, "content": [{"layerId": 1, "connType": sgl_conn_type}, {"layerId": 2, "connType": sgl_conn_type}]},
                },
            },
        ),
    ]
    recs.extend(extra_recs)
    path.write_text("\n".join(recs) + "\n", encoding="utf-8")
    return path


def _comp(cid: str, ticket: int, des: str, dev: str, x: float, y: float, *, val: str = "", fp: str = "", extra_attrs: dict | None = None, layer: int = 1) -> str:
    attrs = {"Designator": des, "DeviceName": dev}
    if val:
        attrs["Value"] = val
    if fp:
        attrs["FootprintName"] = fp
    if extra_attrs:
        attrs.update(extra_attrs)
    return _rec("COMPONENT", cid, ticket, {"layerId": layer, "x": x, "y": y, "angle": 0, "attrs": attrs})


def _pad(pid: str, ticket: int, net: str, num: str, cx: float, cy: float, *, w: float = 24.0, h: float = 24.0, layer: int = 1, hole: dict | None = None, connect_mode: str | None = None, solder_exp: float | None = None) -> str:
    d: dict = {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }
    if hole is not None:
        d["hole"] = hole
    if connect_mode is not None:
        d["connectMode"] = connect_mode
    if solder_exp is not None:
        d["topSolderExpansion" if layer == 1 else "bottomSolderExpansion"] = solder_exp
    return _rec("PAD", pid, ticket, d)


def _pin_net(cid: str, pnum: str, net: str, ticket: int) -> str:
    return _rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), ticket, {"padNet": net})


def _add_two_pin_passive(recs: list[str], ticket_base: int, cid: str, des: str, dev: str, val: str, fp: str, n1: str, n2: str, x: float, y: float, extra_attrs: dict | None = None) -> None:
    recs.append(_comp(cid, ticket_base, des, dev, x, y, val=val, fp=fp, extra_attrs=extra_attrs))
    recs.append(_pad(f"{cid}p1", ticket_base + 1, n1, "1", x - 25.0, y))
    recs.append(_pad(f"{cid}p2", ticket_base + 2, n2, "2", x + 25.0, y))
    recs.append(_pin_net(cid, "1", n1, ticket_base + 3))
    recs.append(_pin_net(cid, "2", n2, ticket_base + 4))


def _attach_pin_meta(doc, cid: str, pin_names: dict[str, str], pin_nets: dict[str, str]) -> None:
    doc.component_pin_meta[cid] = {
        pn: {"name": pname, "net": pin_nets.get(pn, ""), "type": ""}
        for pn, pname in pin_names.items()
    }


# ---------------------------------------------------------------------------
# Item #3: SMD Resistor 50% Power Derating Tests
# ---------------------------------------------------------------------------
def test_resistor_power_derating_critical_warning_and_safe(tmp_path: Path) -> None:
    recs: list[str] = []
    # R1: 12V to GND, 100R, 0603 (rated 0.1W) -> P = 1.44W -> CRITICAL
    _add_two_pin_passive(recs, 10, "r1_", "R1", "RES_0603", "100R", "R0603", "12V", "GND", 100, 100)
    # R2: 5V to GND, 330R, 0603 (rated 0.1W, 50% = 0.05W) -> P = 0.0758W -> WARNING, rec 1206
    _add_two_pin_passive(recs, 20, "r2_", "R2", "RES_0603", "330Ω", "R0603", "5V", "GND", 200, 100)
    # R3: 5V to GND, 10k, 0402 -> P = 2.5mW -> SAFE
    _add_two_pin_passive(recs, 30, "r3_", "R3", "RES_0402", "10k", "R0402", "5V", "GND", 300, 100)
    # R4: +12V to -12V, 1k, 0805 (rated 0.125W) -> dV = 24V, P = 0.576W -> CRITICAL
    _add_two_pin_passive(recs, 40, "r4_", "R4", "RES_0805", "1k", "R0805", "+12V", "-12V", 400, 100)
    # R5: 0603 with explicit Power(Watts) = "1/4W" (0.25W, 50%=0.125W), 5V/330R=75.8mW -> SAFE!
    _add_two_pin_passive(recs, 50, "r5_", "R5", "RES_0603", "330R", "R0603", "5V", "GND", 500, 100, extra_attrs={"Power(Watts)": "1/4W"})
    # R6: Digital signal line pull-up (5V <-> I2C_SDA, 100R) -> SKIPPED (zero false positives)
    _add_two_pin_passive(recs, 60, "r6_", "R6", "RES_0402", "100R", "R0402", "5V", "I2C_SDA", 600, 100)
    # R7: 0R jumper between 5V and 3V3 -> SKIPPED (<0.05R)
    _add_two_pin_passive(recs, 70, "r7_", "R7", "RES_0402", "0R", "R0402", "5V", "3V3", 700, 100)
    # R8: DNP resistor 12V to GND 10R -> SKIPPED
    _add_two_pin_passive(recs, 80, "r8_", "R8", "RES_0402", "10R", "R0402", "12V", "GND", 800, 100, extra_attrs={"Mounted": "DNP"})

    doc = parse_epcb2(_make_board(tmp_path / "r_pwr.epcb2", recs))
    findings = check_resistor_power_derating(doc)
    by_des = {f.designators[0]: f for f in findings}

    assert set(by_des.keys()) == {"R1", "R2", "R4"}
    assert by_des["R1"].severity == "CRITICAL"
    assert by_des["R1"].metrics["estimated_power_w"] == pytest.approx(1.44, rel=1e-3)
    assert by_des["R2"].severity == "WARNING"
    assert by_des["R2"].metrics["recommended_min_package"] == "1206"
    assert by_des["R4"].severity == "CRITICAL"
    assert by_des["R4"].metrics["estimated_voltage_drop_v"] == pytest.approx(24.0, rel=1e-3)
    assert by_des["R4"].metrics["estimated_power_w"] == pytest.approx(0.576, rel=1e-3)
    assert SMD_RESISTOR_RATED_POWER_W["0402"] == pytest.approx(0.0625)


def test_resistor_power_derating_led_and_divider_strings(tmp_path: Path) -> None:
    recs: list[str] = []
    # LED series: 12V -- R_LED (100R, 0603) -- LED_A -- LED1 -- GND => dV = 12 - 2 = 10V => P = 1.0W => CRITICAL
    _add_two_pin_passive(recs, 10, "rled_", "R_LED", "RES_0603", "100R", "R0603", "12V", "LED_A", 100, 100)
    _add_two_pin_passive(recs, 20, "led1_", "LED1", "LED_0603_RED", "RED", "LED0603", "LED_A", "GND", 180, 100)

    # Resistive divider: 24V -- R_TOP (3k, 0603) -- DIV_MID -- R_BOT (1k, 0603) -- GND
    # I = 24 / 4000 = 6 mA => P_TOP = 0.108W (CRITICAL > 0.10W), P_BOT = 0.036W (<= 0.05W SAFE!)
    _add_two_pin_passive(recs, 30, "rtop_", "R_TOP", "RES_0603", "3k", "R0603", "24V", "DIV_MID", 300, 100)
    _add_two_pin_passive(recs, 40, "rbot_", "R_BOT", "RES_0603", "1k", "R0603", "DIV_MID", "GND", 380, 100)

    doc = parse_epcb2(_make_board(tmp_path / "r_div_led.epcb2", recs))
    findings = check_resistor_power_derating(doc)
    by_des = {f.designators[0]: f for f in findings}

    assert set(by_des.keys()) == {"R_LED", "R_TOP"}
    assert by_des["R_LED"].severity == "CRITICAL"
    assert by_des["R_LED"].metrics["topology"] == "led_series"
    assert by_des["R_LED"].metrics["estimated_voltage_drop_v"] == pytest.approx(10.0, rel=1e-3)
    assert by_des["R_LED"].metrics["estimated_power_w"] == pytest.approx(1.0, rel=1e-3)

    assert by_des["R_TOP"].severity == "CRITICAL"
    assert by_des["R_TOP"].metrics["topology"] == "resistive_divider"
    assert by_des["R_TOP"].metrics["estimated_voltage_drop_v"] == pytest.approx(18.0, rel=1e-3)
    assert by_des["R_TOP"].metrics["estimated_power_w"] == pytest.approx(0.108, rel=1e-3)


# ---------------------------------------------------------------------------
# Item #4: Analog Circuit 3-Rule Deep Audit Tests
# ---------------------------------------------------------------------------
def test_ac_coupling_missing_dc_bias_positive_and_negative(tmp_path: Path) -> None:
    recs: list[str] = []
    # U1: Dual op-amp TL072 with CH1 missing DC bias on IN1+ (C1=1uF) and CH2 properly biased (C2=1uF + R_BIAS=100k to 2.5V)
    recs.append(_comp("u1_", 10, "U1", "TL072IDR", 400, 300, fp="SOIC-8"))
    u1_nets = {"1": "OUT1", "2": "OUT1", "3": "NO_BIAS_IN", "4": "GND", "5": "BIASED_IN", "6": "OUT2", "7": "OUT2", "8": "5V"}
    for i, (pn, net) in enumerate(u1_nets.items(), start=11):
        recs.append(_pad(f"u1_p{pn}", i, net, pn, 360 + int(pn) * 15, 300))
        recs.append(_pin_net("u1_", pn, net, i + 20))

    # C1 (1uF) coupling into NO_BIAS_IN (no bias resistor!) -> CRITICAL
    _add_two_pin_passive(recs, 50, "c1_", "C1", "CAP_0603", "1uF", "C0603", "SIG_IN1", "NO_BIAS_IN", 200, 300)
    # C2 (1uF) coupling into BIASED_IN + R_BIAS (100k to 2.5V) -> SAFE
    _add_two_pin_passive(recs, 60, "c2_", "C2", "CAP_0603", "1uF", "C0603", "SIG_IN2", "BIASED_IN", 200, 400)
    _add_two_pin_passive(recs, 70, "rb_", "R_BIAS", "RES_0603", "100k", "R0603", "BIASED_IN", "2.5V", 280, 400)
    # C3 (22pF RF matching cap) into NO_BIAS_IN -> ignored (< 1nF)
    _add_two_pin_passive(recs, 80, "c3_", "C3", "CAP_0402", "22pF", "C0402", "RF_NODE", "NO_BIAS_IN", 200, 200)

    doc = parse_epcb2(_make_board(tmp_path / "ac_bias.epcb2", recs))
    _attach_pin_meta(doc, "u1_", {"1": "OUT1", "2": "IN1-", "3": "IN1+", "4": "V-", "5": "IN2+", "6": "IN2-", "7": "OUT2", "8": "V+"}, u1_nets)

    findings = [f for f in check_analog_circuit_hazards(doc) if f.code == "AC_COUPLING_MISSING_DC_BIAS"]
    assert len(findings) == 1
    assert findings[0].severity == "CRITICAL"
    assert findings[0].confidence == "CONFIRMED"
    assert findings[0].net_name == "NO_BIAS_IN"
    assert "C1" in findings[0].designators and "U1" in findings[0].designators


def test_opamp_classb_virtual_gnd_deadband_and_exemptions(tmp_path: Path) -> None:
    recs: list[str] = []
    # U1: LM358 single-supply (GND, 5V), CH1 drives VGND_BAD without dummy load -> WARNING;
    #     CH2 drives VGND_OK WITH 2.2k pull-down R_LOAD to GND -> SAFE!
    recs.append(_comp("u1_", 10, "U1", "LM358DR", 200, 200, fp="SOIC-8"))
    u1_nets = {"1": "VGND_BAD", "2": "VGND_BAD", "3": "MID1", "4": "GND", "5": "MID2", "6": "VGND_OK", "7": "VGND_OK", "8": "5V"}
    for i, (pn, net) in enumerate(u1_nets.items(), start=11):
        recs.append(_pin_net("u1_", pn, net, i))
    _add_two_pin_passive(recs, 30, "rload_", "R_LOAD", "RES_0603", "2.2k", "R0603", "VGND_OK", "GND", 300, 200)

    # U2: LM358 split-supply (+12V, -12V) driving VGND_SPLIT -> SAFE (not single-supply!)
    recs.append(_comp("u2_", 40, "U2", "LM358DR", 500, 200, fp="SOIC-8"))
    u2_nets = {"1": "VGND_SPLIT", "2": "VGND_SPLIT", "3": "GND", "4": "-12V", "5": "2.5V", "6": "OUT_S2", "7": "OUT_S2", "8": "+12V"}
    for i, (pn, net) in enumerate(u2_nets.items(), start=41):
        recs.append(_pin_net("u2_", pn, net, i))

    # U3: Rail-to-rail Class-AB TLV9002 single-supply driving VGND_RR -> SAFE!
    recs.append(_comp("u3_", 60, "U3", "TLV9002IDR", 700, 200, fp="SOIC-8"))
    u3_nets = {"1": "VGND_RR", "2": "VGND_RR", "3": "MID3", "4": "GND", "5": "MID3", "6": "OUT_RR2", "7": "OUT_RR2", "8": "5V"}
    for i, (pn, net) in enumerate(u3_nets.items(), start=61):
        recs.append(_pin_net("u3_", pn, net, i))

    doc = parse_epcb2(_make_board(tmp_path / "classb.epcb2", recs))
    meta_dual = {"1": "OUT1", "2": "IN1-", "3": "IN1+", "4": "V-", "5": "IN2+", "6": "IN2-", "7": "OUT2", "8": "V+"}
    _attach_pin_meta(doc, "u1_", meta_dual, u1_nets)
    _attach_pin_meta(doc, "u2_", meta_dual, u2_nets)
    _attach_pin_meta(doc, "u3_", meta_dual, u3_nets)

    findings = [f for f in check_analog_circuit_hazards(doc) if f.code == "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND"]
    assert len(findings) == 1
    assert findings[0].designators == ["U1"]
    assert findings[0].net_name == "VGND_BAD"
    assert findings[0].severity == "WARNING"
    assert findings[0].metrics["recommended_lcsc"] == "C21190"


def test_unused_opamp_pins_floating_and_gnd_short(tmp_path: Path) -> None:
    recs: list[str] = []
    # U1: Dual TL072 — CH1 active follower, CH2 pins floating (omitted / unconnected) -> WARNING
    recs.append(_comp("u1_", 10, "U1", "TL072IDR", 200, 200, fp="SOIC-8"))
    u1_nets = {"1": "SIG_OUT", "2": "SIG_OUT", "3": "SIG_IN", "4": "GND", "8": "5V"}
    for i, (pn, net) in enumerate(u1_nets.items(), start=11):
        recs.append(_pin_net("u1_", pn, net, i))
    # Give SIG_IN another pin so CH1 is active
    _add_two_pin_passive(recs, 25, "r1_", "R1", "RES_0603", "10k", "R0603", "SIG_IN", "2.5V", 100, 200)

    # U2: Dual MCP6002 — CH1 active, CH2 both inputs shorted to GND without feedback -> WARNING
    recs.append(_comp("u2_", 40, "U2", "MCP6002-I/SN", 500, 200, fp="SOIC-8"))
    u2_nets = {"1": "OUT_A", "2": "OUT_A", "3": "SIG_IN", "4": "GND", "5": "GND", "6": "GND", "7": "NC_OUT2", "8": "5V"}
    for i, (pn, net) in enumerate(u2_nets.items(), start=41):
        recs.append(_pin_net("u2_", pn, net, i))

    # U3: Dual OPA2134 — CH2 properly terminated as follower to 2.5V -> SAFE
    recs.append(_comp("u3_", 70, "U3", "OPA2134UA", 800, 200, fp="SOIC-8"))
    u3_nets = {"1": "OUT_B", "2": "OUT_B", "3": "SIG_IN", "4": "GND", "5": "2.5V", "6": "U3_FB2", "7": "U3_FB2", "8": "5V"}
    for i, (pn, net) in enumerate(u3_nets.items(), start=71):
        recs.append(_pin_net("u3_", pn, net, i))

    doc = parse_epcb2(_make_board(tmp_path / "unused_opamp.epcb2", recs))
    meta_dual = {"1": "OUT1", "2": "IN1-", "3": "IN1+", "4": "V-", "5": "IN2+", "6": "IN2-", "7": "OUT2", "8": "V+"}
    _attach_pin_meta(doc, "u1_", meta_dual, u1_nets)
    _attach_pin_meta(doc, "u2_", meta_dual, u2_nets)
    _attach_pin_meta(doc, "u3_", meta_dual, u3_nets)

    findings = [f for f in check_analog_circuit_hazards(doc) if f.code == "UNUSED_OPAMP_PINS_FLOATING"]
    by_des = {f.designators[0]: f for f in findings}
    assert set(by_des.keys()) == {"U1", "U2"}
    assert by_des["U1"].metrics["hazard_kind"] == "floating_input_pins"
    assert by_des["U2"].metrics["hazard_kind"] == "both_inputs_shorted_to_gnd"


# ---------------------------------------------------------------------------
# Item #5: RF Cascade Power Budget Tests
# ---------------------------------------------------------------------------
def test_pi_and_t_attenuator_exact_50ohm_loss() -> None:
    # Standard 6 dB Pi pad (50 Ohm): R_sh = 150.5, R_ser = 37.35
    assert _pi_pad_loss_db(150.5, 37.35, 150.5) == pytest.approx(6.0, abs=0.05)
    # Standard 10 dB Pi pad (50 Ohm): R_sh = 96.25, R_ser = 71.15
    assert _pi_pad_loss_db(96.25, 71.15, 96.25) == pytest.approx(10.0, abs=0.05)
    # Standard 6 dB T pad (50 Ohm): R_ser = 16.61, R_sh = 66.93
    assert _t_pad_loss_db(16.61, 66.93, 16.61) == pytest.approx(6.0, abs=0.05)
    assert len(RF_STAGE_CATALOG) >= 15


def test_rf_cascade_mixer_lo_underdrive_and_amp_p1db_and_padded_pass(tmp_path: Path) -> None:
    # Case 1: MAX2750 (-3 dBm) directly into ADE-3G+ (+7 dBm LO, min +4 dBm) -> CRITICAL underdrive
    recs1 = [
        _comp("u1_", 10, "U1", "MAX2750AUA+", 100, 100, fp="MSOP-8"),
        _pin_net("u1_", "7", "LO_NET", 11),
        _pin_net("u1_", "3", "GND", 12),
        _comp("u2_", 20, "U2", "ADE-3G+", 300, 100, fp="CD542"),
        _pin_net("u2_", "6", "LO_NET", 21),
        _pin_net("u2_", "3", "RF_NET", 22),
        _pin_net("u2_", "2", "IF_NET", 23),
        _pin_net("u2_", "1", "GND", 24),
    ]
    doc1 = parse_epcb2(_make_board(tmp_path / "rf_underdrive.epcb2", recs1))
    _attach_pin_meta(doc1, "u1_", {"7": "OUT", "3": "GND"}, {"7": "LO_NET", "3": "GND"})
    _attach_pin_meta(doc1, "u2_", {"6": "LO", "3": "RF", "2": "IF", "1": "GND"}, {"6": "LO_NET", "3": "RF_NET", "2": "IF_NET", "1": "GND"})

    f1 = check_rf_cascade_power_budget(doc1)
    assert len(f1) == 1
    assert f1[0].code == "RF_CASCADE_BUDGET_VIOLATION"
    assert f1[0].severity == "CRITICAL"
    assert f1[0].metrics["violation_type"] == "mixer_lo_underdrive"
    assert f1[0].metrics["p_lo_dbm"] == pytest.approx(-3.0)
    assert f1[0].metrics["model_transparency"]["active_stages"] == "typical_datasheet_spec"
    assert len(f1[0].metrics["stage_trace"]) == 2

    # Case 2: ADF4351 (+5 dBm) -> MAR-6+ (G=20dB, IP1dB=-15.5, OP1dB=+3.5) -> P1dB compression CRITICAL
    recs2 = [
        _comp("u1_", 10, "U1", "ADF4351BCPZ", 100, 100, fp="LFCSP-32"),
        _pin_net("u1_", "12", "SYN_OUT", 11),
        _comp("u2_", 20, "U2", "MAR-6SM+", 300, 100, fp="WW107"),
        _pin_net("u2_", "1", "SYN_OUT", 21),
        _pin_net("u2_", "3", "AMP_OUT", 22),
    ]
    doc2 = parse_epcb2(_make_board(tmp_path / "rf_p1db.epcb2", recs2))
    _attach_pin_meta(doc2, "u1_", {"12": "RFOUTA+"}, {"12": "SYN_OUT"})
    _attach_pin_meta(doc2, "u2_", {"1": "RF_IN", "3": "RF_OUT"}, {"1": "SYN_OUT", "3": "AMP_OUT"})
    f2 = check_rf_cascade_power_budget(doc2)
    assert len(f2) == 1
    assert f2[0].severity == "CRITICAL"
    assert f2[0].metrics["violation_type"] == "amplifier_p1db_compression"

    # Case 3: Properly engineered cascade:
    # MAX2750 (-3 dBm) -> 10 dB Pi-pad (-13 dBm) -> ERA-3+ (+21 dB => +8 dBm < OP1dB 12.5-1) -> ADE-3G+ (+8 dBm inside [+4, +10]) => 0 findings!
    recs3: list[str] = [
        _comp("u1_", 10, "U1", "MAX2750AUA+", 100, 100, fp="MSOP-8"),
        _pin_net("u1_", "7", "VCO_OUT", 11),
        _comp("u2_", 50, "U2", "ERA-3SM+", 300, 100, fp="ERA-XXX"),
        _pin_net("u2_", "1", "PAD_OUT", 51),
        _pin_net("u2_", "3", "AMP_OUT", 52),
        _comp("u3_", 60, "U3", "ADE-3G+", 500, 100, fp="CD542"),
        _pin_net("u3_", "6", "MIX_LO", 61),
        _pin_net("u3_", "3", "RF_IN", 62),
        _pin_net("u3_", "2", "IF_OUT", 63),
    ]
    # 10 dB Pi pad between VCO_OUT and PAD_OUT: 96.25R shunt, 71.15R series, 96.25R shunt
    _add_two_pin_passive(recs3, 20, "rp1_", "R1", "RES_0402", "96.25R", "R0402", "VCO_OUT", "GND", 160, 100)
    _add_two_pin_passive(recs3, 30, "rp2_", "R2", "RES_0402", "71.15R", "R0402", "VCO_OUT", "PAD_OUT", 200, 100)
    _add_two_pin_passive(recs3, 40, "rp3_", "R3", "RES_0402", "96.25R", "R0402", "PAD_OUT", "GND", 240, 100)
    # DC-block cap between AMP_OUT and MIX_LO
    _add_two_pin_passive(recs3, 70, "cb_", "C1", "CAP_0402", "100pF", "C0402", "AMP_OUT", "MIX_LO", 400, 100)

    doc3 = parse_epcb2(_make_board(tmp_path / "rf_ok.epcb2", recs3))
    _attach_pin_meta(doc3, "u1_", {"7": "OUT"}, {"7": "VCO_OUT"})
    _attach_pin_meta(doc3, "u2_", {"1": "RF IN", "3": "RF-OUT and DC-IN"}, {"1": "PAD_OUT", "3": "AMP_OUT"})
    _attach_pin_meta(doc3, "u3_", {"6": "LO", "3": "RF", "2": "IF"}, {"6": "MIX_LO", "3": "RF_IN", "2": "IF_OUT"})
    assert check_rf_cascade_power_budget(doc3) == []

    # Case 4: Passive MCU + chip antenna (no active RF catalog stages) -> 0 findings!
    recs4 = [
        _comp("u1_", 10, "U1", "ESP32-S3-WROOM-1", 200, 200),
        _pin_net("u1_", "1", "RF_ANT", 11),
        _comp("ant1_", 20, "ANT1", "2.4GHz_Chip_Antenna", 400, 200),
        _pin_net("ant1_", "1", "RF_ANT", 21),
    ]
    doc4 = parse_epcb2(_make_board(tmp_path / "rf_passive.epcb2", recs4))
    assert check_rf_cascade_power_budget(doc4) == []

    # Case 5: Over-driven Mixer LO (MAX2750 -3 dBm -> SPF5189Z +18.5 dB => +15.5 dBm -> ADE-3G+ max +10 dBm) -> CRITICAL overdrive;
    #         adding a 6 dB T-pad (16.61 / 66.93 / 16.61) + SAW filter (2 dB) brings LO to +7.5 dBm -> PASS!
    recs5_bad = [
        _comp("u1_", 10, "U1", "MAX2750AUA+", 100, 100, fp="MSOP-8"),
        _pin_net("u1_", "7", "N_VCO", 11),
        _comp("u2_", 20, "U2", "SPF5189Z", 250, 100, fp="SOT-89"),
        _pin_net("u2_", "1", "N_VCO", 21),
        _pin_net("u2_", "3", "N_AMP", 22),
        _comp("u3_", 30, "U3", "ADE-3G+", 400, 100, fp="CD542"),
        _pin_net("u3_", "6", "N_AMP", 31),
    ]
    doc5_bad = parse_epcb2(_make_board(tmp_path / "rf_over.epcb2", recs5_bad))
    _attach_pin_meta(doc5_bad, "u1_", {"7": "OUT"}, {"7": "N_VCO"})
    _attach_pin_meta(doc5_bad, "u2_", {"1": "RF_IN", "3": "RF_OUT"}, {"1": "N_VCO", "3": "N_AMP"})
    _attach_pin_meta(doc5_bad, "u3_", {"6": "LO"}, {"6": "N_AMP"})
    f5_bad = check_rf_cascade_power_budget(doc5_bad)
    assert len(f5_bad) == 1
    assert f5_bad[0].severity == "CRITICAL"
    assert f5_bad[0].metrics["violation_type"] == "mixer_lo_overdrive"
    assert f5_bad[0].metrics["p_lo_dbm"] == pytest.approx(15.5, abs=0.1)

    recs5_ok: list[str] = [
        _comp("u1_", 10, "U1", "MAX2750AUA+", 100, 100, fp="MSOP-8"),
        _pin_net("u1_", "7", "N_VCO", 11),
        _comp("u2_", 20, "U2", "SPF5189Z", 250, 100, fp="SOT-89"),
        _pin_net("u2_", "1", "N_VCO", 21),
        _pin_net("u2_", "3", "N_AMP", 22),
        _comp("fl1_", 60, "FL1", "SAW_FILTER_2G4", 420, 100, fp="SAW-3030"),
        _pin_net("fl1_", "1", "N_TPAD_OUT", 61),
        _pin_net("fl1_", "2", "N_LO", 62),
        _comp("u3_", 70, "U3", "ADE-3G+", 550, 100, fp="CD542"),
        _pin_net("u3_", "6", "N_LO", 71),
    ]
    # 6 dB T-pad between N_AMP and N_TPAD_OUT
    _add_two_pin_passive(recs5_ok, 30, "rt1_", "R1", "RES_0402", "16.61R", "R0402", "N_AMP", "N_TMID", 300, 100)
    _add_two_pin_passive(recs5_ok, 40, "rt2_", "R2", "RES_0402", "66.93R", "R0402", "N_TMID", "GND", 330, 100)
    _add_two_pin_passive(recs5_ok, 50, "rt3_", "R3", "RES_0402", "16.61R", "R0402", "N_TMID", "N_TPAD_OUT", 360, 100)
    doc5_ok = parse_epcb2(_make_board(tmp_path / "rf_tpad_ok.epcb2", recs5_ok))
    _attach_pin_meta(doc5_ok, "u1_", {"7": "OUT"}, {"7": "N_VCO"})
    _attach_pin_meta(doc5_ok, "u2_", {"1": "RF_IN", "3": "RF_OUT"}, {"1": "N_VCO", "3": "N_AMP"})
    _attach_pin_meta(doc5_ok, "u3_", {"6": "LO"}, {"6": "N_LO"})
    assert check_rf_cascade_power_budget(doc5_ok) == []


def test_fine_pitch_strtree_large_qfn_and_jedec_opamp_fallback(tmp_path: Path) -> None:
    # 24-pad fine-pitch QFN exercises STRtree path (> 16 pads) + JEDEC 8-pin dual op-amp without symbol pin meta
    recs: list[str] = [_comp("qfn1_", 10, "U1", "QFN24_IC", 200, 200, fp="QFN-24_P0.4")]
    for idx in range(24):
        recs.append(_pad(f"qfn1_p{idx + 1}", 11 + idx, f"QN_{idx}", str(idx + 1), 100 + idx * 15.75, 200, w=9.0, h=24.0, solder_exp=2.0))

    # Dual LM358 without component_pin_meta, 8 pads, CH2 pins 5 & 6 floating -> NEEDS_MANUAL_CHECK
    recs.append(_comp("op1_", 50, "U2", "LM358DR", 600, 200, fp="SOIC-8"))
    op_nets = {"1": "OP_O1", "2": "OP_O1", "3": "OP_IN1", "4": "GND", "5": "", "6": "", "7": "", "8": "5V"}
    for idx, (pn, net) in enumerate(op_nets.items(), start=51):
        recs.append(_pad(f"op1_p{pn}", idx, net, pn, 560 + int(pn) * 50.0, 400, w=20.0, h=40.0))
        if net:
            recs.append(_pin_net("op1_", pn, net, idx + 20))
    _add_two_pin_passive(recs, 90, "r1_", "R1", "RES_0603", "10k", "R0603", "OP_IN1", "2.5V", 500, 400)

    doc = parse_epcb2(_make_board(tmp_path / "strtree_jedec.epcb2", recs))
    f_dfm = [f for f in check_dfm_hand_solder_and_testability(doc) if f.code == "FINE_PITCH_SOLDER_BRIDGE_RISK"]
    assert len(f_dfm) == 1 and f_dfm[0].designators == ["U1"] and f_dfm[0].metrics["risk_pair_count"] == 23

    f_an = [f for f in check_analog_circuit_hazards(doc) if f.code == "UNUSED_OPAMP_PINS_FLOATING"]
    assert len(f_an) == 1 and f_an[0].designators == ["U2"] and f_an[0].confidence == "NEEDS_MANUAL_CHECK"


# ---------------------------------------------------------------------------
# Item #6: DFM Hand-Solder & Board Testability Tests
# ---------------------------------------------------------------------------
def test_smd_thermal_relief_pad_direct_board_rule_solid_fill_and_ep_exempt(tmp_path: Path) -> None:
    pour_rect = _rec("POUR", "pour_gnd", 6, {"netName": "GND", "layerId": 1, "name": "GND_TOP", "order": 1, "path": [["R", 0, 500, 800, 500]]})
    # Board 1: Board rule DIVERGENCE, C1 pad 1 explicit DIRECT (flag), C2 pad 1 DIVERGENCE (ok), U1 EP pad (area 6400 > 2500, exempt!)
    recs1 = [
        pour_rect,
        _comp("c1_", 10, "C1", "CAP_0603", 100, 250, val="100nF", fp="C0603"),
        _pad("c1_p1", 11, "GND", "1", 80, 250, connect_mode="DIRECT"),
        _pad("c1_p2", 12, "3V3", "2", 120, 250),
        _comp("c2_", 20, "C2", "CAP_0603", 300, 250, val="100nF", fp="C0603"),
        _pad("c2_p1", 21, "GND", "1", 280, 250, connect_mode="DIVERGENCE"),
        _pad("c2_p2", 22, "3V3", "2", 320, 250),
        _comp("u1_", 30, "U1", "ESP32-S3", 500, 250, fp="QFN-48"),
        _pad("u1_ep", 31, "GND", "EP", 500, 250, w=80.0, h=80.0, connect_mode="DIRECT"),
        # Solid FILL (area = 100*100 = 10000 >= 4000) covering R1 pad 1 -> bypasses pour thermal relief!
        _rec("FILL", "fill_gnd", 35, {"layerId": 1, "netName": "GND", "fillStyle": 0, "width": 0, "path": [["R", 620, 300, 100, 100]]}),
        _comp("r1_", 40, "R1", "RES_0603", 670, 250, val="10k", fp="R0603"),
        _pad("r1_p1", 41, "GND", "1", 650, 250),
        _pad("r1_p2", 42, "3V3", "2", 690, 250),
    ]
    doc1 = parse_epcb2(_make_board(tmp_path / "tr1.epcb2", recs1, sgl_conn_type="DIVERGENCE"))
    f1 = [f for f in check_dfm_hand_solder_and_testability(doc1) if f.code == "SMD_THERMAL_RELIEF_MISSING"]
    by_des = {f.designators[0]: f for f in f1}
    assert set(by_des.keys()) == {"C1", "R1"}
    assert by_des["C1"].metrics["reason"] == "pad_direct_connect"
    assert by_des["R1"].metrics["reason"] == "solid_copper_fill_bypass"

    # Board 2: Board-level RULE sglPad connType = DIRECT with pad connectMode=None -> flagged as board_rule_direct_connect
    recs2 = [
        pour_rect,
        _comp("c1_", 10, "C1", "CAP_0603", 100, 250, val="100nF", fp="C0603"),
        _pad("c1_p1", 11, "GND", "1", 80, 250),
        _pad("c1_p2", 12, "3V3", "2", 120, 250),
    ]
    doc2 = parse_epcb2(_make_board(tmp_path / "tr2.epcb2", recs2, sgl_conn_type="DIRECT"))
    f2 = [f for f in check_dfm_hand_solder_and_testability(doc2) if f.code == "SMD_THERMAL_RELIEF_MISSING"]
    assert len(f2) == 1
    assert f2[0].metrics["reason"] == "board_rule_direct_connect"
    assert "C1" in f2[0].designators


def test_fine_pitch_solder_bridge_risk_qfn_vs_bga_vs_soic(tmp_path: Path) -> None:
    recs: list[str] = []
    # U1: Fine-pitch QFN (0.4 mm pitch = 15.75 mil, pad width 9 mil => gap = 6.75 mil <= 9.84 mil, web = 6.75 - 4 = 2.75 mil < 3.5 mil) -> WARNING
    recs.append(_comp("u1_", 10, "U1", "STM32G431", 100, 100, fp="QFN-32_P0.4"))
    for idx in range(4):
        recs.append(_pad(f"u1_p{idx + 1}", 11 + idx, f"NET_{idx}", str(idx + 1), 100 + idx * 15.75, 100, w=9.0, h=24.0, solder_exp=2.0))

    # U2: Wide-pitch SOIC (50 mil pitch, 20 mil pad => gap = 30 mil) -> SAFE
    recs.append(_comp("u2_", 30, "U2", "LM358", 400, 100, fp="SOIC-8"))
    for idx in range(4):
        recs.append(_pad(f"u2_p{idx + 1}", 31 + idx, f"SNET_{idx}", str(idx + 1), 400 + idx * 50.0, 100, w=20.0, h=40.0, solder_exp=2.0))

    # U3: Fine-pitch BGA -> INFO (not WARNING/CRITICAL!)
    recs.append(_comp("u3_", 50, "U3", "RK3566", 700, 100, fp="TFBGA-256"))
    for idx in range(4):
        recs.append(_pad(f"u3_p{idx + 1}", 51 + idx, f"BNET_{idx}", f"A{idx + 1}", 700 + idx * 15.0, 100, w=9.0, h=9.0, solder_exp=2.0))

    doc = parse_epcb2(_make_board(tmp_path / "pitch.epcb2", recs))
    findings = [f for f in check_dfm_hand_solder_and_testability(doc) if f.code == "FINE_PITCH_SOLDER_BRIDGE_RISK"]
    by_des = {f.designators[0]: f for f in findings}
    assert set(by_des.keys()) == {"U1", "U3"}
    assert by_des["U1"].severity == "WARNING"
    assert by_des["U1"].metrics["min_gap_mil"] == pytest.approx(6.75, abs=0.05)
    assert by_des["U1"].metrics["solder_web_mil"] == pytest.approx(2.75, abs=0.05)
    assert by_des["U3"].severity == "INFO"
    assert by_des["U3"].metrics["is_bga"] is True


def test_interface_polarity_silkscreen_present_vs_missing(tmp_path: Path) -> None:
    recs = [
        # J1: Power terminal WITHOUT silkscreen -> WARNING
        _comp("j1_", 10, "J1", "KF128-5.08-2P", 100, 100, fp="CONN-TH_2P"),
        _pin_net("j1_", "1", "12V", 11),
        _pin_net("j1_", "2", "GND", 12),
        # J2: Power terminal WITH nearby '+' silkscreen STRING on layer 3 -> SAFE!
        _comp("j2_", 20, "J2", "KF128-5.08-2P", 1000, 100, fp="CONN-TH_2P"),
        _pin_net("j2_", "1", "5V", 21),
        _pin_net("j2_", "2", "GND", 22),
        _rec("STRING", "str_pwr", 25, {"layerId": 3, "x": 1050.0, "y": 120.0, "text": "+5V GND"}),
        # J3: SMA RF connector WITH nearby 'RF_IN' silkscreen on layer 4 -> SAFE!
        _comp("j3_", 30, "J3", "SMA-KWE", 1000, 800, fp="SMA-TH"),
        _pin_net("j3_", "1", "SIG_RF", 31),
        _pin_net("j3_", "2", "GND", 32),
        _rec("STRING", "str_rf", 35, {"layerId": 4, "x": 1020.0, "y": 820.0, "text": "RF_IN"}),
        # J4: SMA RF connector WITHOUT silkscreen -> WARNING
        _comp("j4_", 40, "J4", "SMA-KWE", 100, 800, fp="SMA-TH"),
        _pin_net("j4_", "1", "SIG_OUT", 41),
        _pin_net("j4_", "2", "GND", 42),
    ]
    doc = parse_epcb2(_make_board(tmp_path / "silk.epcb2", recs))
    findings = [f for f in check_dfm_hand_solder_and_testability(doc) if f.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING"]
    des_set = {f.designators[0] for f in findings}
    assert des_set == {"J1", "J4"}
    assert all(f.severity in ("WARNING", "INFO") for f in findings)


# ---------------------------------------------------------------------------
# Orchestrator & Real Lab Smoke Tests (Read-Only)
# ---------------------------------------------------------------------------
def test_orchestrator_finding_schema_and_real_boards() -> None:
    lab1 = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
    lab2 = REPO_ROOT / "output" / "user_labs" / "LAB2" / "LAB2.epru"
    lab3 = REPO_ROOT / "output" / "user_labs" / "LAB3" / "LAB3.epru"
    lab4 = REPO_ROOT / "output" / "user_labs" / "LAB4" / "LAB4.epru"
    watch = REPO_ROOT / "output" / "user_labs" / "watch_board" / "watch_board.epru"
    reshape = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"

    required_keys = {"code", "severity", "confidence", "category", "message", "designators", "net_name", "location_mil", "metrics"}

    if lab1.is_file():
        f_lab1 = run_analog_rf_dfm_audit(parse_epcb2(lab1))
        assert any(f.code == "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND" and "U4" in f.designators for f in f_lab1)
        for f in f_lab1:
            assert isinstance(f, AnalogDfmFinding)
            assert required_keys <= set(f.to_dict().keys())

    if lab2.is_file():
        f_lab2 = run_analog_rf_dfm_audit(parse_epcb2(lab2))
        # LAB2 has properly biased TL972 op-amps and properly terminated unused U6 CH2 -> 0 analog false positives!
        assert not any(f.code in ("AC_COUPLING_MISSING_DC_BIAS", "UNUSED_OPAMP_PINS_FLOATING", "RESISTOR_POWER_DERATING_EXCEEDED") for f in f_lab2)

    if lab3.is_file():
        f_lab3 = run_analog_rf_dfm_audit(parse_epcb2(lab3))
        assert not any(f.severity == "CRITICAL" for f in f_lab3)

    if lab4.is_file():
        f_lab4 = run_analog_rf_dfm_audit(parse_epcb2(lab4))
        # LAB4 SMAs U2/U3 already have INPUT/OUTPUT silkscreen -> only P1 power header flagged!
        silk_des = {d for f in f_lab4 if f.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING" for d in f.designators}
        assert "P1" in silk_des
        assert "U2" not in silk_des and "U3" not in silk_des

    if watch.is_file():
        f_watch = run_analog_rf_dfm_audit(parse_epcb2(watch))
        assert any(f.code == "SMD_THERMAL_RELIEF_MISSING" and f.metrics.get("reason") == "board_rule_direct_connect" for f in f_watch)

    if reshape.is_file():
        f_res = run_analog_rf_dfm_audit(parse_epcb2(reshape))
        assert not any(f.severity == "CRITICAL" for f in f_res)
        # Chip antenna ANT1 is NOT falsely flagged as coaxial RF connector missing silkscreen
        silk_des = {d for f in f_res if f.code == "INTERFACE_POLARITY_SILKSCREEN_MISSING" for d in f.designators}
        assert "ANT1" not in silk_des
        assert "DC1" in silk_des
        assert math.isfinite(len(f_res))
