"""Regression & unit tests for UPG-005a, UPG-010b, and UPG-012c.

Covers:
1. UPG-005a (`thermal_mcad.py`):
   - Adjustable regulator Vout inference (never matches `1.2V` inside `1.2V~37V` / `1.25V-37V`;
     prefers explicit connected `vout_net` voltage or solves `Vref * (1 + R2/R1)` for fixed dividers).
   - Upstream Vin inference never hops backward across a reverse protection diode to `vout_net`
     and marks unknown external Vin as `vin_assumed=True` with realistic headroom (`> vout`).
   - Dynamic tab-net thermal via detection by max pad area (non-SOT-223 DPAK/D2PAK `5VOUT` tab).
   - Wide copper `LINE` heatsink bars (`width >= 18 mil`) on opposite/inner layers.
   - Real-board verification on `output/user_labs/Lab1/Lab1.epru` and `cases/full_board_reshape_4layer`.
2. UPG-010b (`pdn_impedance.py`):
   - External connector virtual-ground reference rails feeding only analog op-amp high-Z inputs
     (`< 5 mA` DC load, 0 local regulators/MCUs/high-speed digital ICs) classified as
     `virtual_ground_ref_input` and exempted from `10 uF` digital MLCC additions.
   - Real power input headers (`5V`, `3V3`, `12V`) feeding op-amp `VCC+`, VCOs, MCUs, or LDOs
     remain fully analyzed for PDN.
   - Real-board verification on `output/user_labs/LAB2/LAB2.epru`, `LAB4`, `Lab1`, and `cases/full_board_reshape_4layer`.
3. UPG-012c (`analog_dfm_audit.py`):
   - MMIC bias resistor power derating (`P = I_bias^2 * R`) for catalog MMIC gain blocks
     (`ERA-3SM+`, `MAR-6+`, `SPF5189Z`) across direct or RF-choke-coupled anonymous bias nets,
     with `model_transparency` disclosing typical datasheet bias current and zero false positives
     on RF Pi/T attenuators or properly sized packages.
   - Real-board verification on `output/user_labs/LAB3/LAB3.epru` and line-count guard `<= 1200`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.analog_dfm_audit import check_resistor_power_derating
from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance
from rf_pilot.engine.thermal_mcad import (
    _infer_fixed_regulator_vout,
    audit_board_thermals,
    run_thermal_mcad_audit,
)
from rf_pilot.eprj3.parser import ComponentPrimitive, find_epcb2_files, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
LAB2_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB2" / "LAB2.epru"
LAB3_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB3" / "LAB3.epru"
LAB4_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB4" / "LAB4.epru"
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _write_pcb(path: Path, recs: list[str]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")
    return path


def _base_2layer_header(board_w: float = 1600.0, board_h: float = 1200.0) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "upg-p4", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerId": 11, "layerType": "BOARD_OUTLINE", "layerName": "BoardOutLine", "use": True}),
        _rec("LINE", "bo1", 5, {"layerId": 11, "startX": 0.0, "startY": 0.0, "endX": board_w, "endY": 0.0, "width": 5.0}),
        _rec("LINE", "bo2", 6, {"layerId": 11, "startX": board_w, "startY": 0.0, "endX": board_w, "endY": board_h, "width": 5.0}),
        _rec("LINE", "bo3", 7, {"layerId": 11, "startX": board_w, "startY": board_h, "endX": 0.0, "endY": board_h, "width": 5.0}),
        _rec("LINE", "bo4", 8, {"layerId": 11, "startX": 0.0, "startY": board_h, "endX": 0.0, "endY": 0.0, "width": 5.0}),
        _rec("POUR", "gnd_l2", 9, {"netName": "GND", "layerId": 2, "path": [[20, 20, "L", board_w - 20, 20, board_w - 20, board_h - 20, 20, board_h - 20, 20, 20]]}),
    ]


def _add_comp(
    recs: list[str],
    t: int,
    cid: str,
    des: str,
    x: float,
    y: float,
    attrs: dict[str, Any],
    pads: list[tuple[str, str, float, float, float, float]],  # (num, net, dx, dy, w, h)
    *,
    layer: int = 1,
) -> int:
    recs.append(_rec("COMPONENT", cid, t, {"layerId": layer, "x": x, "y": y, "angle": 0.0, "attrs": {"Designator": des, **attrs}}))
    t += 1
    for pnum, net, dx, dy, w, h in pads:
        recs.append(_rec("PAD", f"{cid}.p{pnum}", t, {
            "layerId": layer, "num": pnum, "netName": net,
            "centerX": x + dx, "centerY": y + dy, "padAngle": 0.0,
            "defaultPad": {"padType": "RECT", "width": w, "height": h},
        }))
        t += 1
        if net:
            recs.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), t, {"padNet": net}))
            t += 1
    return t


def _attach_pin_meta(doc, cid: str, pin_specs: dict[str, tuple[str, str, str]]) -> None:
    doc.component_pin_meta[cid] = {
        pn: {"name": name, "type": ptype, "net": net}
        for pn, (name, ptype, net) in pin_specs.items()
    }


# ---------------------------------------------------------------------------
# 1. UPG-005a — Adjustable Regulator Vout/Vin, Dynamic Tab Vias & Wide LINEs
# ---------------------------------------------------------------------------


def test_upg005a_infer_fixed_vout_ignores_ranges_and_adjustable_regulators() -> None:
    lm317 = ComponentPrimitive(
        id="u2", ticket=1, layer_id=1, x=0.0, y=0.0, angle=0.0, designator="U2",
        attrs={"DeviceName": "LM317MDT-TR", "Output Voltage": "1.2V~37V", "Description": "输出电压:1.2V~37V;输出类型:可调"},
    )
    assert _infer_fixed_regulator_vout(lm317, "LM317MDT-TR 1.2V~37V") is None

    ams_adj = ComponentPrimitive(
        id="u3", ticket=2, layer_id=1, x=0.0, y=0.0, angle=0.0, designator="U3",
        attrs={"DeviceName": "AMS1117-ADJ", "Output Voltage": "1.25V-13.8V"},
    )
    assert _infer_fixed_regulator_vout(ams_adj, "AMS1117-ADJ 1.25V-13.8V") is None

    generic_adj_pin = ComponentPrimitive(
        id="u4", ticket=3, layer_id=1, x=0.0, y=0.0, angle=0.0, designator="U4",
        attrs={"DeviceName": "MYLDO_1.2V-15V", "Output Voltage": "1.2V-15V"},
    )
    assert _infer_fixed_regulator_vout(generic_adj_pin, "MYLDO 1.2V-15V", pin_meta={"1": {"name": "ADJ", "net": "$1N10"}}) is None

    # Fixed AMS1117-3.3 must still resolve cleanly to 3.3 V
    ams_33 = ComponentPrimitive(
        id="u5", ticket=4, layer_id=1, x=0.0, y=0.0, angle=0.0, designator="U5",
        attrs={"DeviceName": "AMS1117-3.3", "Output Voltage": "3.3V"},
    )
    assert _infer_fixed_regulator_vout(ams_33, "AMS1117-3.3 3.3V", pin_meta={"1": {"name": "GND", "net": "GND"}}) == pytest.approx(3.3)


def test_upg005a_synthetic_lm317_protection_diode_tab_vias_and_l2_heatsink_bars(tmp_path: Path) -> None:
    recs = _base_2layer_header()
    t = 100
    # U2: LM317MDT-TR DPAK with oversized pad#3 (228 x 244 mil) on 5VOUT, anonymous VIN=$1N7, ADJ=$1N10
    t = _add_comp(
        recs, t, "u2", "U2", 600.0, 500.0,
        {
            "DeviceName": "LM317MDT-TR",
            "Manufacturer Part": "LM317MDT-TR",
            "Output Voltage": "1.2V~37V",
            "FootprintName": "TO-252-2_L6.6-W6.1-P4.57-LS9.9-TL",
            "Description": "输出电压:1.2V~37V;输出类型:可调",
        },
        [
            ("1", "$1N10", 90.0, 140.0, 63.0, 118.0),
            ("2", "$1N7", -90.0, 140.0, 63.0, 118.0),
            ("3", "5VOUT", 0.0, -140.0, 228.0, 244.0),
        ],
    )
    # D1: Reverse protection diode from 5VOUT (A) -> $1N7 (K) — MUST NOT yield vin = 4.65 V!
    t = _add_comp(
        recs, t, "d1", "D1", 400.0, 500.0,
        {"DeviceName": "1N4001W", "FootprintName": "SOD-123"},
        [("1", "$1N7", -30.0, 0.0, 40.0, 40.0), ("2", "5VOUT", 30.0, 0.0, 40.0, 40.0)],
    )
    # R1 (220R) + R2 (3-pin trimmer pot 5k) on ADJ — trimmer must not override explicit 5VOUT
    t = _add_comp(
        recs, t, "r1", "R1", 780.0, 500.0,
        {"DeviceName": "RES_0603", "Value": "220Ω", "FootprintName": "R0603"},
        [("1", "$1N10", -25.0, 0.0, 28.0, 30.0), ("2", "5VOUT", 25.0, 0.0, 28.0, 30.0)],
    )
    t = _add_comp(
        recs, t, "r2", "R2", 780.0, 620.0,
        {"DeviceName": "JT3296X-1-502LF", "Value": "5kΩ", "FootprintName": "RES-ADJ-TH_3296X"},
        [("1", "$1N10", -60.0, 0.0, 50.0, 50.0), ("2", "$1N10", 0.0, 0.0, 50.0, 50.0), ("3", "GND", 60.0, 0.0, 50.0, 50.0)],
    )
    # 6 thermal vias on 5VOUT directly inside U2.3 DPAK tab
    for idx, (vx, vy) in enumerate([
        (530.0, 310.0), (600.0, 310.0), (670.0, 310.0),
        (530.0, 400.0), (600.0, 400.0), (670.0, 400.0),
    ]):
        recs.append(_rec("VIA", f"v_th_{idx}", t, {"netName": "5VOUT", "centerX": vx, "centerY": vy, "holeDiameter": 12.0, "viaDiameter": 24.0}))
        t += 1
    # 4 wide 80 mil L2 heatsink bars on 5VOUT underneath U2.3
    for idx, ly in enumerate([290.0, 340.0, 390.0, 440.0]):
        recs.append(_rec("LINE", f"hs_bar_{idx}", t, {"netName": "5VOUT", "layerId": 2, "startX": 500.0, "startY": ly, "endX": 700.0, "endY": ly, "width": 80.0}))
        t += 1

    doc = parse_epcb2(_write_pcb(tmp_path / "lm317_synth.epcb2", recs))
    _attach_pin_meta(doc, "u2", {"1": ("ADJ", "Undefined", "$1N10"), "2": ("VIN", "Power", "$1N7"), "3": ("VOUT", "Power", "5VOUT")})
    _attach_pin_meta(doc, "d1", {"1": ("K", "Undefined", "$1N7"), "2": ("A", "Undefined", "5VOUT")})

    rep = run_thermal_mcad_audit(doc)
    u2_prof = next(p for p in rep.thermal.profiles if p.designator == "U2")
    assert u2_prof.vout_v == pytest.approx(5.0)
    assert u2_prof.vin_v >= 7.5
    assert u2_prof.vin_v > u2_prof.vout_v
    assert u2_prof.vin_assumed is True
    assert u2_prof.thermal_via_count == 6
    assert u2_prof.inner_cu_area_mm2 > 25.0

    mt = rep.to_dict()["model_transparency"]["assumed_parameters"]
    assert "U2" in mt["assumed_vin_regulators"]
    assert mt["assumed_vin_regulators"]["U2"]["assumed_vin_v"] == pytest.approx(u2_prof.vin_v)


def test_upg005a_adjustable_regulator_fixed_divider_and_series_input_diode(tmp_path: Path) -> None:
    recs = _base_2layer_header()
    t = 100
    # LM317 on anonymous output net $1N20 with fixed divider R1=240R (VOUT<->ADJ), R2=720R (ADJ<->GND) => 1.25*(1+720/240) = 5.0 V
    # Plus series input diode D_IN from 12V_IN (A) -> $1N7 (K) => vin = 11.65 V (NOT assumed!)
    t = _add_comp(
        recs, t, "u2", "U2", 600.0, 500.0,
        {"DeviceName": "LM317MDT-TR", "Output Voltage": "1.25V-37V", "FootprintName": "TO-252-2"},
        [("1", "$1N10", 90.0, 140.0, 63.0, 118.0), ("2", "$1N7", -90.0, 140.0, 63.0, 118.0), ("3", "$1N20", 0.0, -140.0, 228.0, 244.0)],
    )
    t = _add_comp(
        recs, t, "din", "D1", 400.0, 500.0,
        {"DeviceName": "1N4001W", "FootprintName": "SOD-123"},
        [("1", "$1N7", 30.0, 0.0, 40.0, 40.0), ("2", "12V_IN", -30.0, 0.0, 40.0, 40.0)],
    )
    t = _add_comp(
        recs, t, "r1", "R1", 780.0, 500.0,
        {"DeviceName": "RES_0603", "Value": "240Ω", "FootprintName": "R0603"},
        [("1", "$1N10", -25.0, 0.0, 28.0, 30.0), ("2", "$1N20", 25.0, 0.0, 28.0, 30.0)],
    )
    t = _add_comp(
        recs, t, "r2", "R2", 780.0, 620.0,
        {"DeviceName": "RES_0603", "Value": "720Ω", "FootprintName": "R0603"},
        [("1", "$1N10", -25.0, 0.0, 28.0, 30.0), ("2", "GND", 25.0, 0.0, 28.0, 30.0)],
    )
    doc = parse_epcb2(_write_pcb(tmp_path / "lm317_div.epcb2", recs))
    _attach_pin_meta(doc, "u2", {"1": ("ADJ", "Undefined", "$1N10"), "2": ("VIN", "Power", "$1N7"), "3": ("VOUT", "Power", "$1N20")})
    _attach_pin_meta(doc, "din", {"1": ("K", "Undefined", "$1N7"), "2": ("A", "Undefined", "12V_IN")})

    th = audit_board_thermals(doc)
    u2_prof = next(p for p in th.profiles if p.designator == "U2")
    assert u2_prof.vout_v == pytest.approx(5.0, abs=0.02)
    assert u2_prof.vin_v == pytest.approx(11.65, abs=0.02)
    assert u2_prof.vin_assumed is False


@pytest.mark.skipif(not LAB1_EPRU.is_file(), reason="Local Lab1.epru fixture not present")
def test_upg005a_lab1_real_board_u2_lm317_exact_physics() -> None:
    doc = parse_epcb2(LAB1_EPRU)
    rep = run_thermal_mcad_audit(doc)
    u2 = next(p for p in rep.thermal.profiles if p.designator == "U2")

    assert u2.vout_net == "5VOUT"
    assert u2.vout_v == pytest.approx(5.0)
    assert u2.vin_v > u2.vout_v
    assert u2.vin_v != pytest.approx(4.65)
    assert u2.vin_assumed is True
    assert u2.thermal_via_count == 6
    assert u2.inner_cu_area_mm2 == pytest.approx(40.04, abs=1.5)
    assert "U2" in rep.to_dict()["model_transparency"]["assumed_parameters"]["assumed_vin_regulators"]


# ---------------------------------------------------------------------------
# 2. UPG-010b — Virtual-Ground Reference Header PDN Exemption
# ---------------------------------------------------------------------------


def test_upg010b_virtual_ground_ref_header_exempt_while_power_headers_analyzed(tmp_path: Path) -> None:
    recs = _base_2layer_header()
    t = 100
    # H1: 2.5V external virtual-ground reference header
    t = _add_comp(
        recs, t, "h1", "H1", 200.0, 400.0,
        {"DeviceName": "HDR-2P-2.54", "FootprintName": "HDR-TH_2P-P2.54"},
        [("1", "GND", 0.0, -50.0, 60.0, 60.0), ("2", "2.5V", 0.0, 50.0, 60.0, 60.0)],
    )
    # H2: 5V real power supply header
    t = _add_comp(
        recs, t, "h2", "H2", 200.0, 700.0,
        {"DeviceName": "HDR-2P-2.54", "FootprintName": "HDR-TH_2P-P2.54"},
        [("1", "GND", 0.0, -50.0, 60.0, 60.0), ("2", "5V", 0.0, 50.0, 60.0, 60.0)],
    )
    # U1: Dual op-amp TL972IDR powered by 5V (VCC+), receiving 2.5V ONLY on IN2+ and via bias resistor R1
    t = _add_comp(
        recs, t, "u1", "U1", 650.0, 550.0,
        {"DeviceName": "TL972IDR", "FootprintName": "SOIC-8"},
        [
            ("1", "OUT1", -80.0, -75.0, 24.0, 50.0), ("2", "IN1M", -80.0, -25.0, 24.0, 50.0),
            ("3", "IN1P", -80.0, 25.0, 24.0, 50.0), ("4", "GND", -80.0, 75.0, 24.0, 50.0),
            ("5", "2.5V", 80.0, 75.0, 24.0, 50.0), ("6", "OUT2", 80.0, 25.0, 24.0, 50.0),
            ("7", "OUT2", 80.0, -25.0, 24.0, 50.0), ("8", "5V", 80.0, -75.0, 24.0, 50.0),
        ],
    )
    # Bias resistor R1 (10k) from 2.5V -> IN1P + local 100nF caps on both 2.5V and 5V
    t = _add_comp(
        recs, t, "r1", "R1", 450.0, 520.0,
        {"DeviceName": "RES_0603", "Value": "10kΩ", "FootprintName": "R0603"},
        [("1", "2.5V", -25.0, 0.0, 28.0, 30.0), ("2", "IN1P", 25.0, 0.0, 28.0, 30.0)],
    )
    t = _add_comp(
        recs, t, "c1", "C1", 350.0, 420.0,
        {"DeviceName": "CAP_0603", "Value": "100nF", "FootprintName": "C0603"},
        [("1", "2.5V", -25.0, 0.0, 28.0, 30.0), ("2", "GND", 25.0, 0.0, 28.0, 30.0)],
    )
    t = _add_comp(
        recs, t, "c2", "C2", 520.0, 700.0,
        {"DeviceName": "CAP_0603", "Value": "100nF", "FootprintName": "C0603"},
        [("1", "5V", -25.0, 0.0, 28.0, 30.0), ("2", "GND", 25.0, 0.0, 28.0, 30.0)],
    )

    doc = parse_epcb2(_write_pcb(tmp_path / "vgnd_hdr.epcb2", recs))
    _attach_pin_meta(doc, "u1", {
        "1": ("OUT1", "OUT", "OUT1"), "2": ("IN1-", "Undefined", "IN1M"),
        "3": ("IN1+", "Undefined", "IN1P"), "4": ("VCC-", "Power", "GND"),
        "5": ("IN2+", "Undefined", "2.5V"), "6": ("IN2-", "Undefined", "OUT2"),
        "7": ("OUT2", "OUT", "OUT2"), "8": ("VCC+", "Power", "5V"),
    })

    rep = analyze_pdn_impedance(doc, num_points=96)
    r_2v5 = rep["rails"]["2.5V"]
    assert r_2v5["driver_class"] == "virtual_ground_ref_input"
    assert r_2v5["pdn_digital_cap_exempt"] is True
    assert r_2v5["optimization"]["recommended_additions"] == []
    assert r_2v5["meets_target"] is True
    assert any(f["code"] == "PDN_ANALOG_DRIVER_EXEMPT" and f["net_name"] == "2.5V" for f in rep["findings"])

    r_5v = rep["rails"]["5V"]
    assert r_5v["driver_class"] == "external_or_unclassified"
    assert r_5v["pdn_digital_cap_exempt"] is False
    assert rep["primary_rail"] == "5V"

    # Negative guard: adding a heavy 100R DC load (25 mA >= 5 mA) to GND on 2.5V disqualifies virtual_ground_ref_input
    recs_heavy = list(recs)
    _add_comp(
        recs_heavy, t + 10, "r_load", "R_LOAD", 450.0, 350.0,
        {"DeviceName": "RES_0603", "Value": "100Ω", "FootprintName": "R0603"},
        [("1", "2.5V", -25.0, 0.0, 28.0, 30.0), ("2", "GND", 25.0, 0.0, 28.0, 30.0)],
    )
    doc_heavy = parse_epcb2(_write_pcb(tmp_path / "vgnd_heavy.epcb2", recs_heavy))
    _attach_pin_meta(doc_heavy, "u1", {
        "1": ("OUT1", "OUT", "OUT1"), "2": ("IN1-", "Undefined", "IN1M"),
        "3": ("IN1+", "Undefined", "IN1P"), "4": ("VCC-", "Power", "GND"),
        "5": ("IN2+", "Undefined", "2.5V"), "6": ("IN2-", "Undefined", "OUT2"),
        "7": ("OUT2", "OUT", "OUT2"), "8": ("VCC+", "Power", "5V"),
    })
    rep_heavy = analyze_pdn_impedance(doc_heavy, num_points=96)
    assert rep_heavy["rails"]["2.5V"]["driver_class"] != "virtual_ground_ref_input"
    assert rep_heavy["rails"]["2.5V"]["pdn_digital_cap_exempt"] is False


@pytest.mark.skipif(not LAB2_EPRU.is_file(), reason="Local LAB2.epru fixture not present")
def test_upg010b_lab2_real_board_exempts_2v5_and_keeps_5v_analyzed() -> None:
    doc = parse_epcb2(LAB2_EPRU)
    rep = analyze_pdn_impedance(doc, num_points=128)

    r_2v5 = rep["rails"]["2.5V"]
    assert r_2v5["driver_class"] == "virtual_ground_ref_input"
    assert r_2v5["pdn_digital_cap_exempt"] is True
    assert r_2v5["optimization"]["recommended_additions"] == []
    assert r_2v5["meets_target"] is True
    assert "H1" in r_2v5["driver_designators"]
    assert not any(
        f["net_name"] == "2.5V" and f["code"] in ("PDN_ANTI_RESONANCE_SPIKE", "PDN_TARGET_IMPEDANCE_EXCEEDED")
        for f in rep["findings"]
    )

    r_5v = rep["rails"]["5V"]
    assert r_5v["driver_class"] == "external_or_unclassified"
    assert r_5v["pdn_digital_cap_exempt"] is False
    assert len(r_5v["optimization"]["recommended_additions"]) >= 1
    assert rep["primary_rail"] == "5V"


def test_upg010b_case5_and_lab4_real_power_headers_remain_non_exempt() -> None:
    c5_doc = parse_epcb2(find_epcb2_files(CASE5_DIR)[0])
    rep_c5 = analyze_pdn_impedance(c5_doc, num_points=96)
    assert rep_c5["rails"]["3V3"]["pdn_digital_cap_exempt"] is False
    assert rep_c5["rails"]["+12V"]["pdn_digital_cap_exempt"] is False
    assert len(rep_c5["rails"]["3V3"]["optimization"]["recommended_additions"]) >= 1

    if LAB4_EPRU.is_file():
        rep_l4 = analyze_pdn_impedance(parse_epcb2(LAB4_EPRU), num_points=96)
        assert rep_l4["rails"]["5V"]["pdn_digital_cap_exempt"] is False
        assert rep_l4["rails"]["5V"]["driver_class"] == "external_or_unclassified"


# ---------------------------------------------------------------------------
# 3. UPG-012c — MMIC Bias Resistor Power Derating & Line-Count Ceiling
# ---------------------------------------------------------------------------


def test_upg012c_mmic_bias_resistor_derating_synthetic_variants_and_zero_fp(tmp_path: Path) -> None:
    recs = _base_2layer_header()
    t = 100
    # Stage 1: ERA-3SM+ (35 mA) biased via choke L1 + R1 (51.1R 0603 => 62.6 mW > 50 mW => WARNING)
    t = _add_comp(recs, t, "u1", "U1", 150.0, 300.0, {"DeviceName": "HDR-2P-2.54", "FootprintName": "HDR-TH_2P"}, [("1", "GND", 0, -40, 60, 60), ("2", "$1N5", 0, 40, 60, 60)])
    t = _add_comp(recs, t, "c3", "C3", 230.0, 300.0, {"DeviceName": "CAP_0603", "Value": "100nF", "FootprintName": "C0603"}, [("1", "$1N5", -25, 0, 28, 30), ("2", "GND", 25, 0, 28, 30)])
    t = _add_comp(recs, t, "r1", "R1", 320.0, 300.0, {"DeviceName": "RES_0603", "Value": "51.1Ω", "FootprintName": "R0603"}, [("1", "$1N11", -25, 0, 28, 30), ("2", "$1N5", 25, 0, 28, 30)])
    t = _add_comp(recs, t, "l1", "L1", 410.0, 300.0, {"DeviceName": "LQW18AN47NG00D", "Value": "47nH", "FootprintName": "L0603"}, [("1", "$1N11", -25, 0, 28, 30), ("2", "$1N4", 25, 0, 28, 30)])
    t = _add_comp(recs, t, "x1", "X1", 520.0, 300.0, {"DeviceName": "ERA-3SM+", "FootprintName": "ERA-XXX"}, [("1", "$1N3", -40, 0, 30, 30), ("2", "GND", 0, -40, 30, 30), ("3", "$1N4", 40, 0, 30, 30), ("4", "GND", 0, 40, 30, 30)])

    # Stage 2: SPF5189Z (90 mA) direct bias resistor R2 (15R 0603 => 121.5 mW > 100 mW => CRITICAL)
    t = _add_comp(recs, t, "r2", "R2", 320.0, 600.0, {"DeviceName": "RES_0603", "Value": "15Ω", "FootprintName": "R0603"}, [("1", "5V", -25, 0, 28, 30), ("2", "$1N_SPF", 25, 0, 28, 30)])
    t = _add_comp(recs, t, "x2", "X2", 520.0, 600.0, {"DeviceName": "SPF5189Z", "FootprintName": "SOT-89"}, [("1", "RF_IN2", -40, 0, 30, 30), ("2", "GND", 0, -40, 30, 30), ("3", "$1N_SPF", 40, 0, 30, 30)])

    # Stage 3: MAR-6+ (16 mA) with oversized 1206 resistor R3 (220R => 56.3 mW <= 125 mW => SAFE!)
    t = _add_comp(recs, t, "r3", "R3", 320.0, 900.0, {"DeviceName": "RES_1206", "Value": "220Ω", "FootprintName": "R1206"}, [("1", "5V", -40, 0, 40, 40), ("2", "$1N_MAR", 40, 0, 40, 40)])
    t = _add_comp(recs, t, "x3", "X3", 520.0, 900.0, {"DeviceName": "MAR-6+", "FootprintName": "WW107"}, [("1", "RF_IN3", -40, 0, 30, 30), ("2", "GND", 0, -40, 30, 30), ("3", "$1N_MAR", 40, 0, 30, 30)])

    # Stage 4 (Zero-FP guard): Series RF Pi-pad resistor R_ATT (71.15R 0402) on ERA-3SM+ RF IN pin -> MUST NOT flag!
    t = _add_comp(recs, t, "ratt", "R_ATT", 680.0, 300.0, {"DeviceName": "RES_0402", "Value": "71.15Ω", "FootprintName": "R0402"}, [("1", "SRC_RF", -20, 0, 20, 20), ("2", "$1N3", 20, 0, 20, 20)])

    doc = parse_epcb2(_write_pcb(tmp_path / "mmic_bias.epcb2", recs))
    _attach_pin_meta(doc, "x1", {"1": ("RF IN", "Undefined", "$1N3"), "2": ("GND", "Undefined", "GND"), "3": ("RF-OUT and DC-IN", "Undefined", "$1N4"), "4": ("GND", "Undefined", "GND")})
    _attach_pin_meta(doc, "x2", {"1": ("RF_IN", "Undefined", "RF_IN2"), "2": ("GND", "Undefined", "GND"), "3": ("RF_OUT", "Undefined", "$1N_SPF")})
    _attach_pin_meta(doc, "x3", {"1": ("RF_IN", "Undefined", "RF_IN3"), "2": ("GND", "Undefined", "GND"), "3": ("RF_OUT", "Undefined", "$1N_MAR")})

    findings = check_resistor_power_derating(doc)
    by_des = {f.designators[0]: f for f in findings}
    assert set(by_des.keys()) == {"R1", "R2"}

    f_r1 = by_des["R1"]
    assert f_r1.code == "RESISTOR_POWER_DERATING_EXCEEDED"
    assert f_r1.severity == "WARNING"
    assert f_r1.confidence == "NEEDS_MANUAL_CHECK"
    assert f_r1.metrics["topology"] == "mmic_bias_resistor"
    assert f_r1.metrics["estimated_power_w"] == pytest.approx(0.035**2 * 51.1, rel=1e-3)
    assert f_r1.metrics["model_transparency"]["i_bias_source"] == "typical_datasheet_spec"
    assert f_r1.metrics["model_transparency"]["i_bias_ma"] == pytest.approx(35.0)

    f_r2 = by_des["R2"]
    assert f_r2.severity == "CRITICAL"
    assert f_r2.metrics["estimated_power_w"] == pytest.approx(0.090**2 * 15.0, rel=1e-3)
    assert f_r2.metrics["mmic_family"] == "SPF5189Z"


@pytest.mark.skipif(not LAB3_EPRU.is_file(), reason="Local LAB3.epru fixture not present")
def test_upg012c_lab3_real_board_flags_r1_mmic_bias_derating() -> None:
    doc = parse_epcb2(LAB3_EPRU)
    findings = check_resistor_power_derating(doc)
    assert len(findings) == 1
    f = findings[0]
    assert f.code == "RESISTOR_POWER_DERATING_EXCEEDED"
    assert f.designators == ["R1"]
    assert f.severity == "WARNING"
    assert f.confidence == "NEEDS_MANUAL_CHECK"
    assert f.metrics["resistance_ohm"] == pytest.approx(51.1)
    assert f.metrics["package"] == "0603"
    assert f.metrics["estimated_power_w"] == pytest.approx(0.0626, abs=0.001)
    assert f.metrics["assumed_i_bias_ma"] == pytest.approx(35.0)
    assert f.metrics["model_transparency"]["i_bias_source"] == "typical_datasheet_spec"


def test_analog_dfm_audit_strict_line_ceiling() -> None:
    p = REPO_ROOT / "src" / "rf_pilot" / "engine" / "analog_dfm_audit.py"
    n_lines = len(p.read_text(encoding="utf-8").splitlines())
    assert n_lines <= 1200, f"analog_dfm_audit.py exceeded 1200-line ceiling: {n_lines}"
