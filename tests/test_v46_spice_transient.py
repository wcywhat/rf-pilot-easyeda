"""v4.6 Track B2 tests: SPICE Large-Signal Transient Simulation & Optional `ngspice` Bridge.

Covers:
1. `startup_inrush` on RLC power filter: exact analytical underdamped overshoot, settling time,
   peak inrush current, valid `.cir` export, and dual-panel SVG + Pillow PNG artifact generation.
2. `reverse_polarity` WITH Schottky diode (PASS: V_out >= -0.1V) vs WITHOUT protection (FAIL: V_out drops to ~-V_nom),
   plus PMOS reverse-polarity protection (blocks reverse polarity & conducts forward).
3. `load_step` steady-state pre-charged DC op + ripple/droop measurement (auto and explicit `I` pulse).
4. `detect_ngspice_executable` (`NGSPICE_BIN`) + mocked `ngspice -b` CLI invocation + 4-col & 6-col `wrdata` parsing
   (`solver_backend == "ngspice"`) + graceful fallback to `builtin_mna_transient` on error.
5. Real read-only `.epcb2` extraction on `cases/full_board_reshape_4layer/pcb/PCB1.epcb2` (DNP `R2` excluded,
   valid `.cir` emitted, zero mutation verified via SHA-256) + synthetic Mode-A PCB with Schottky/ferrite/DNP cap.
"""

from __future__ import annotations

import hashlib
import io
import json
import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image

from rf_pilot.engine import spice_transient_bridge as stb
from rf_pilot.engine.spice_transient_bridge import (
    build_transient_spice_netlist,
    detect_ngspice_executable,
    run_spice_transient_simulation,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
REAL_PCB1 = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"


# ---------------------------------------------------------------------------
# 1. Startup Inrush on Underdamped RLC Power Filter (Exact Analytical Check)
# ---------------------------------------------------------------------------

def test_startup_inrush_rlc_analytical_overshoot_and_plots(tmp_path: Path) -> None:
    """Verify exact analytical RLC damped overshoot, settling, inrush current, .cir, SVG & PNG."""
    # Series RLC: R1 = 2 ohm, L1 = 100 uH, C1 = 10 uF, Rload = 1000 ohm, V_nom = 5 V
    # w0 = 1/sqrt(L*C) = 31622.78 rad/s (T0 ~ 198.7 us)
    # zeta = (R1/2)*sqrt(C/L) + (1/(2*Rload))*sqrt(L/C) = 0.31623 + 0.00158 = 0.31781
    # Ideal step overshoot: Mp = exp(-pi * zeta / sqrt(1 - zeta^2)) = 34.89%
    r_ser, l_h, c_f, r_load, v_nom = 2.0, 100e-6, 10e-6, 1000.0, 5.0
    zeta = 0.5 * r_ser * math.sqrt(c_f / l_h) + (0.5 / r_load) * math.sqrt(l_h / c_f)
    expected_overshoot_pct = 100.0 * math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta * zeta))
    expected_steady_v = v_nom * r_load / (r_load + r_ser)

    elements = [
        {"type": "R", "ref": "R1", "n1": "VIN", "n2": "MID", "value": "2"},
        {"type": "L", "ref": "L1", "n1": "MID", "n2": "VOUT", "value": "100uH"},
        {"type": "C", "ref": "C1", "n1": "VOUT", "n2": "GND", "value": "10uF"},
    ]
    out_dir = tmp_path / "rlc_startup"
    res = run_spice_transient_simulation(
        elements=elements,
        input_net="VIN",
        output_net="VOUT",
        v_nom=v_nom,
        stimulus_mode="startup_inrush",
        t_stop_ms=2.0,
        dt_us=2.0,
        load_ohm=r_load,
        rise_us=1.0,
        allow_ngspice=False,
        output_dir=out_dir,
    )
    assert res["ok"] is True
    assert res["solver_backend"] == "builtin_mna_transient"
    assert res["stimulus_mode"] == "startup_inrush"

    m = res["metrics"]
    assert m["v_out_steady_v"] == pytest.approx(expected_steady_v, abs=0.02)
    assert m["overshoot_pct"] == pytest.approx(expected_overshoot_pct, abs=1.5)
    assert m["v_out_peak_v"] == pytest.approx(expected_steady_v * (1.0 + expected_overshoot_pct / 100.0), abs=0.08)
    # Peak inrush current for underdamped RLC step ~ V_nom / sqrt(L/C) * exp(...) ~ 1.15 A = 1150 mA
    assert 900.0 <= m["peak_inrush_ma"] <= 1400.0
    assert m["settling_time_ms"] is not None
    assert 0.25 <= m["settling_time_ms"] <= 0.65
    assert m["rise_time_ms"] is not None and m["rise_time_ms"] > 0.0
    assert m["reverse_blocked_ok"] is None
    assert "WARN" in m["engineering_verdict"]  # overshoot ~35% > 25%

    # Verify exported `.cir`, SVG, PNG, and JSON artifacts
    cir_p = Path(res["artifacts"]["spice_netlist_path"])
    svg_p = Path(res["artifacts"]["transient_svg_path"])
    png_p = Path(res["artifacts"]["transient_png_path"])
    json_p = Path(res["artifacts"]["json_path"])
    assert cir_p.is_file() and svg_p.is_file() and png_p.is_file() and json_p.is_file()

    cir_txt = cir_p.read_text(encoding="utf-8")
    assert ".control" in cir_txt and "tran " in cir_txt and "wrdata " in cir_txt and ".endc" in cir_txt and ".end" in cir_txt
    assert re.search(r"^R1\s+VIN\s+MID\s+2\b", cir_txt, flags=re.MULTILINE)
    assert re.search(r"^L1\s+MID\s+VOUT\s+", cir_txt, flags=re.MULTILINE)
    assert re.search(r"^C1\s+VOUT\s+0\s+", cir_txt, flags=re.MULTILINE)

    svg_txt = svg_p.read_text(encoding="utf-8")
    assert svg_txt.startswith("<svg ") and "</svg>" in svg_txt and "<polyline " in svg_txt
    png_bytes = png_p.read_bytes()
    assert png_bytes[:8] == b"\x89PNG\r\n\x1a\n"
    im = Image.open(io.BytesIO(png_bytes))
    assert im.size == (1100, 760)
    assert json.loads(json_p.read_text(encoding="utf-8"))["metrics"]["overshoot_pct"] == m["overshoot_pct"]


# ---------------------------------------------------------------------------
# 2. Reverse-Polarity Protection: WITH Schottky / PMOS vs WITHOUT Protection
# ---------------------------------------------------------------------------

def test_reverse_polarity_with_and_without_protection(tmp_path: Path) -> None:
    """Verify Schottky & PMOS block negative input (PASS) while unprotected rail drops to -V_nom (FAIL)."""
    # A. WITH series Schottky diode -> PASS (V_out stays >= -0.1V)
    schottky_els = [
        {"type": "D", "ref": "D1", "anode": "VIN_RAW", "cathode": "VBUS_PROT", "model": "D_SCHOTTKY"},
        {"type": "C", "ref": "C1", "n1": "VBUS_PROT", "n2": "GND", "value": "10uF", "esr_ohm": 0.05},
    ]
    res_pass = run_spice_transient_simulation(
        elements=schottky_els,
        input_net="VIN_RAW",
        output_net="VBUS_PROT",
        v_nom=12.0,
        stimulus_mode="reverse_polarity",
        t_stop_ms=1.0,
        dt_us=5.0,
        load_ohm=100.0,
        allow_ngspice=False,
        output_dir=tmp_path / "rpp_pass",
    )
    assert res_pass["metrics"]["reverse_blocked_ok"] is True
    assert res_pass["metrics"]["v_out_min_v"] >= -0.1
    assert res_pass["metrics"]["peak_inrush_ma"] < 1.0
    assert res_pass["engineering_verdict"].startswith("PASS:")
    assert ".model D_SCHOTTKY D(IS=1e-6 N=1.05 RS=0.15)" in res_pass["spice_netlist"]

    # B. WITHOUT reverse protection (just 0.5 ohm series trace/fuse + decap) -> FAIL (V_out ~ -12V)
    unprotected_els = [
        {"type": "R", "ref": "R_FUSE", "n1": "VIN_RAW", "n2": "VBUS_UNPROT", "value": "0.5"},
        {"type": "C", "ref": "C1", "n1": "VBUS_UNPROT", "n2": "GND", "value": "10uF"},
    ]
    res_fail = run_spice_transient_simulation(
        elements=unprotected_els,
        input_net="VIN_RAW",
        output_net="VBUS_UNPROT",
        v_nom=12.0,
        stimulus_mode="reverse_polarity",
        t_stop_ms=1.0,
        dt_us=5.0,
        load_ohm=100.0,
        allow_ngspice=False,
        output_dir=tmp_path / "rpp_fail",
    )
    assert res_fail["metrics"]["reverse_blocked_ok"] is False
    assert res_fail["metrics"]["v_out_min_v"] < -11.5
    assert res_fail["engineering_verdict"].startswith("FAIL:")

    # C. WITH PMOS reverse-polarity protection (Drain=VIN, Gate=GND, Source=VOUT)
    pmos_els = [
        {"type": "PMOS", "ref": "Q1", "drain": "VIN_RAW", "gate": "GND", "source": "VBUS_PMOS"},
        {"type": "C", "ref": "C1", "n1": "VBUS_PMOS", "n2": "GND", "value": "10uF"},
    ]
    res_pmos_rev = run_spice_transient_simulation(
        elements=pmos_els, input_net="VIN_RAW", output_net="VBUS_PMOS",
        v_nom=12.0, stimulus_mode="reverse_polarity", t_stop_ms=1.0, dt_us=5.0, load_ohm=100.0, allow_ngspice=False,
    )
    assert res_pmos_rev["metrics"]["reverse_blocked_ok"] is True
    assert res_pmos_rev["metrics"]["v_out_min_v"] >= -0.1
    assert ".model PMOS_RPP PMOS(VTO=-1.2 KP=20)" in res_pmos_rev["spice_netlist"]

    # Confirm PMOS conducts with low drop during forward startup
    res_pmos_fwd = run_spice_transient_simulation(
        elements=pmos_els, input_net="VIN_RAW", output_net="VBUS_PMOS",
        v_nom=12.0, stimulus_mode="startup_inrush", t_stop_ms=1.0, dt_us=5.0, load_ohm=100.0, allow_ngspice=False,
    )
    assert res_pmos_fwd["metrics"]["v_out_steady_v"] > 11.9


# ---------------------------------------------------------------------------
# 3. Load-Step Ripple / Droop Measurement
# ---------------------------------------------------------------------------

def test_load_step_ripple_and_droop_measurement(tmp_path: Path) -> None:
    """Verify DC-precharged load-step transient droop and peak-to-peak ripple measurement."""
    # Rail with R_src = 0.5 ohm + bulk C = 22uF (ESR = 0.05 ohm) + 50 ohm static load + 400 mA step pulse
    # Steady droop during 400 mA step across 0.5 ohm (in parallel with 50 ohm -> R_th = 0.495 ohm) ~ 198 mV!
    elements = [
        {"type": "R", "ref": "R_PATH", "n1": "VIN", "n2": "VOUT", "value": "0.5"},
        {"type": "C", "ref": "C_BULK", "n1": "VOUT", "n2": "GND", "value": "22uF", "esr_ohm": 0.05},
    ]
    res = run_spice_transient_simulation(
        elements=elements,
        input_net="VIN",
        output_net="VOUT",
        v_nom=5.0,
        stimulus_mode="load_step",
        t_stop_ms=2.0,
        dt_us=5.0,
        load_ohm=50.0,
        load_step_ma=400.0,
        allow_ngspice=False,
        output_dir=tmp_path / "load_step",
    )
    m = res["metrics"]
    # Pre-charged baseline V(0) = 5.0 * 50 / 50.5 = 4.9505 V
    assert m["v_out_steady_v"] == pytest.approx(5.0 * 50.0 / 50.5, abs=0.01)
    assert res["waveforms"]["v_out_v"][0] == pytest.approx(5.0 * 50.0 / 50.5, abs=0.01)
    # 400 mA step across R_th = 0.495 ohm -> ~198 mV droop & ripple
    assert 180.0 <= m["v_droop_mv"] <= 215.0
    assert 180.0 <= m["ripple_pp_mv"] <= 220.0
    assert m["engineering_verdict"].startswith("PASS:")  # 5% of 5V = 250 mV budget
    assert "I_STEP" in res["spice_netlist"] and "PULSE(" in res["spice_netlist"]
    assert Path(res["artifacts"]["transient_png_path"]).is_file()

    # Verify explicit user-provided `I` element is honored without injecting duplicate `I_STEP`
    explicit_els = elements + [
        {"type": "I", "ref": "I_CUSTOM", "n1": "VOUT", "n2": "GND", "value": "PULSE(0 0.8 0.2m 5u 5u 0.5m 1.2m)"},
    ]
    res_exp = run_spice_transient_simulation(
        elements=explicit_els, input_net="VIN", output_net="VOUT", v_nom=5.0,
        stimulus_mode="load_step", t_stop_ms=1.5, dt_us=5.0, load_ohm=50.0, allow_ngspice=False,
    )
    assert "I_CUSTOM" in res_exp["spice_netlist"] and "I_STEP" not in res_exp["spice_netlist"]
    assert res_exp["metrics"]["ripple_pp_mv"] > 350.0  # 800 mA * 0.495 ohm ~ 396 mV > 250 mV budget
    assert res_exp["metrics"]["engineering_verdict"].startswith("WARN:")


# ---------------------------------------------------------------------------
# 4. ngspice Detection, Mock `ngspice -b` Runner & Graceful Fallback
# ---------------------------------------------------------------------------

def test_detect_and_mock_ngspice_cli_runner_and_fallback(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    """Verify NGSPICE_BIN detection, `ngspice -b` invocation + wrdata parsing, and fallback."""
    fake_ng = tmp_path / "ngspice_con.exe"
    fake_ng.write_text("stub", encoding="utf-8")
    monkeypatch.setenv("NGSPICE_BIN", str(fake_ng))
    assert detect_ngspice_executable() == fake_ng

    elements = [
        {"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": "10"},
        {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": "10uF"},
    ]
    invoked_cmds: list[list[str]] = []

    # A. Mock ngspice writing 4-column `wr_singlescale` tabular output with header line
    def _fake_ngspice_4col(cmd: list[str], **_kw: object) -> SimpleNamespace:
        invoked_cmds.append(list(cmd))
        assert cmd[0] == str(fake_ng) and cmd[1] == "-b" and cmd[2] == "transient.cir"
        cwd = Path(str(_kw["cwd"]))
        cir_src = (cwd / cmd[2]).read_text(encoding="utf-8")
        m_wr = re.search(r"(?m)^wrdata\s+(\S+)", cir_src)
        assert m_wr is not None and m_wr.group(1) == "transient_out.dat"
        dat_p = cwd / m_wr.group(1)
        rows = ["time v(in) v(out) i_in_a"]
        for t in np.linspace(0.0, 2e-3, 101):
            vin_v = 5.0 * min(1.0, t / 50e-6)
            vout_v = 5.0 * (1.0 - math.exp(-t / 1e-4))
            iin_a = (vin_v - vout_v) / 10.0
            rows.append(f"{t:.6e} {vin_v:.6f} {vout_v:.6f} {iin_a:.6f}")
        dat_p.write_text("\n".join(rows) + "\n", encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(stb.subprocess, "run", _fake_ngspice_4col)
    res_ng = run_spice_transient_simulation(
        elements=elements, input_net="IN", output_net="OUT", v_nom=5.0,
        stimulus_mode="startup_inrush", t_stop_ms=2.0, dt_us=20.0, load_ohm=1e6,
        allow_ngspice=True, output_dir=tmp_path / "mock_ng",
    )
    assert res_ng["solver_backend"] == "ngspice"
    assert res_ng["ngspice_available"] is True
    assert len(invoked_cmds) == 1
    assert res_ng["metrics"]["v_out_steady_v"] == pytest.approx(5.0, abs=0.02)
    assert res_ng["metrics"]["overshoot_pct"] == pytest.approx(0.0, abs=0.1)

    # B. Mock ngspice writing classic 6-column paired-scale wrdata format
    def _fake_ngspice_6col(cmd: list[str], **_kw: object) -> SimpleNamespace:
        cwd = Path(str(_kw["cwd"]))
        cir_src = (cwd / cmd[2]).read_text(encoding="utf-8")
        m_wr = re.search(r"(?m)^wrdata\s+(\S+)", cir_src)
        assert m_wr is not None and m_wr.group(1) == "transient_out.dat"
        dat_p = cwd / m_wr.group(1)
        rows = []
        for t in np.linspace(0.0, 1e-3, 51):
            rows.append(f"{t:.6e} {-5.0:.4f} {t:.6e} {-0.02:.4f} {t:.6e} {0.0001:.6f}")
        dat_p.write_text("\n".join(rows) + "\n", encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(stb.subprocess, "run", _fake_ngspice_6col)
    res_6col = run_spice_transient_simulation(
        elements=elements, input_net="IN", output_net="OUT", v_nom=5.0,
        stimulus_mode="reverse_polarity", t_stop_ms=1.0, dt_us=20.0, allow_ngspice=True,
    )
    assert res_6col["solver_backend"] == "ngspice"
    assert res_6col["metrics"]["reverse_blocked_ok"] is True
    assert res_6col["metrics"]["v_out_min_v"] == pytest.approx(-0.02, abs=1e-4)

    # C. Mock ngspice failure -> clean fallback to `builtin_mna_transient` with warning
    monkeypatch.setattr(
        stb.subprocess, "run", lambda *_a, **_kw: SimpleNamespace(returncode=1, stdout="", stderr="syntax error"),
    )
    res_fb = run_spice_transient_simulation(
        elements=elements, input_net="IN", output_net="OUT", v_nom=5.0,
        stimulus_mode="startup_inrush", t_stop_ms=1.0, dt_us=10.0, allow_ngspice=True,
    )
    assert res_fb["solver_backend"] == "builtin_mna_transient"
    assert any("fell back" in w for w in res_fb["warnings"])

    # D. When ngspice is NOT available at all -> explicit `ngspice_available: False` + fallback + `.cir` saved
    monkeypatch.setattr(stb, "detect_ngspice_executable", lambda *_a, **_kw: None)
    res_none = run_spice_transient_simulation(
        elements=elements, input_net="IN", output_net="OUT", v_nom=5.0,
        allow_ngspice=True, output_dir=tmp_path / "no_ngspice",
    )
    assert res_none["solver_backend"] == "builtin_mna_transient"
    assert res_none["ngspice_available"] is False
    assert Path(res_none["artifacts"]["spice_netlist_path"]).is_file()


# ---------------------------------------------------------------------------
# 5. Real Read-Only EasyEDA `.epcb2` Extraction + DNP Exclusion Verification
# ---------------------------------------------------------------------------

def test_real_epcb2_extraction_dnp_exclusion_and_readonly(tmp_path: Path) -> None:
    """Verify read-only Mode-A extraction on real `PCB1.epcb2` (DNP excluded, valid .cir, zero mutation)."""
    assert REAL_PCB1.is_file(), f"Expected case fixture at {REAL_PCB1}"
    sha_before = hashlib.sha256(REAL_PCB1.read_bytes()).hexdigest()

    res = run_spice_transient_simulation(
        REAL_PCB1,
        v_nom=12.0,
        stimulus_mode="startup_inrush",
        t_stop_ms=1.0,
        dt_us=5.0,
        load_ohm=50.0,
        allow_ngspice=False,
        output_dir=tmp_path / "pcb1_sim",
    )
    sha_after = hashlib.sha256(REAL_PCB1.read_bytes()).hexdigest()
    assert sha_before == sha_after, "Fixture PCB1.epcb2 must NEVER be mutated!"

    assert res["ok"] is True
    assert res["extraction"]["source_mode"] == "easyeda_pcb_auto_extracted"
    assert res["extraction"]["input_net"] == "+12V"
    assert res["extraction"]["inferred_rail_voltage_v"] == 12.0
    assert "R2" in res["extraction"]["excluded_dnp_designators"]

    cir_txt = Path(res["artifacts"]["spice_netlist_path"]).read_text(encoding="utf-8")
    # Decoupling caps on +12V (C1, C2, C4) extracted with ESR; DNP R2 & unrelated RF parts excluded!
    assert "C1" in cir_txt and "C2" in cir_txt and "C4" in cir_txt
    assert not re.search(r"(?m)^R2\b", cir_txt)
    assert not re.search(r"(?m)^C3\b", cir_txt)
    assert ".control" in cir_txt and "wrdata " in cir_txt and ".end" in cir_txt
    assert res["metrics"]["v_out_steady_v"] > 11.5
    assert res["metrics"]["peak_inrush_ma"] > 100.0  # Real inrush into 20.1 uF decoupling bank!
    assert Path(res["artifacts"]["transient_svg_path"]).is_file()
    assert Path(res["artifacts"]["transient_png_path"]).is_file()


def test_mode_a_synthetic_pcb_schottky_ferrite_and_dnp_excluded(tmp_path: Path) -> None:
    """Verify Mode-A extraction of Schottky diode + ferrite bead + decoupling cap while excluding DNP cap on power rail."""
    def _rec(rtype: str, rid: str, ticket: int, payload: dict) -> str:
        return f'{json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))}||{json.dumps(payload, separators=(",", ":"))}|'

    def _pnet(cid: str, pnum: str, net: str, ticket: int) -> str:
        return _rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), ticket, {"padNet": net})

    pcb_p = tmp_path / "pwr_rpp.epcb2"
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pwr-rpp","client":"t"}|',
        _rec("COMPONENT", "j1_", 1, {"layerId": 1, "x": 100.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "J1", "DeviceName": "DC_JACK", "DeviceTags": ["连接器"]}}),
        _pnet("j1_", "1", "VBUS_IN", 2), _pnet("j1_", "2", "GND", 3),
        _rec("COMPONENT", "d1_", 10, {"layerId": 1, "x": 200.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "D1", "DeviceName": "SS34", "Value": "SS34", "DeviceTags": ["二极管"]}}),
        _pnet("d1_", "1", "VBUS_IN", 11), _pnet("d1_", "2", "VBUS_MID", 12),
        _rec("COMPONENT", "fb1_", 20, {"layerId": 1, "x": 300.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "FB1", "DeviceName": "BLM18PG601SN1", "Value": "600R@100MHz", "DeviceTags": ["磁珠"]}}),
        _pnet("fb1_", "1", "VBUS_MID", 21), _pnet("fb1_", "2", "+5V", 22),
        _rec("COMPONENT", "c1_", 30, {"layerId": 1, "x": 400.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "C1", "DeviceName": "CAP_0603", "Value": "10uF", "DeviceTags": ["电容"]}}),
        _pnet("c1_", "1", "+5V", 31), _pnet("c1_", "2", "GND", 32),
        _rec("COMPONENT", "c_dnp_", 40, {"layerId": 1, "x": 450.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "C99", "DeviceName": "CAP_0603", "Value": "100uF", "Add into BOM": "no", "DeviceTags": ["电容"]}}),
        _pnet("c_dnp_", "1", "+5V", 41), _pnet("c_dnp_", "2", "GND", 42),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

    built = build_transient_spice_netlist(pcb_p, v_nom=5.0, stimulus_mode="reverse_polarity")
    assert built["input_net"] == "VBUS_IN" and built["output_net"] == "+5V"
    assert "C99" in built["extraction"]["excluded_dnp_designators"]
    assert "C99" not in built["cir_text"]
    assert "D1" in built["cir_text"] and "D_SCHOTTKY" in built["cir_text"] and "L_FB1" in built["cir_text"]

    res_rev = run_spice_transient_simulation(pcb_p, v_nom=5.0, stimulus_mode="reverse_polarity", allow_ngspice=False)
    assert res_rev["metrics"]["reverse_blocked_ok"] is True
    assert res_rev["metrics"]["v_out_min_v"] >= -0.1


def test_pcb_document_object_input_and_explicit_v_waveforms() -> None:
    """Verify PcbDocument instance input and explicit Mode-B V waveforms (SIN/PULSE/PWL/DC)."""
    from rf_pilot.eprj3.parser import parse_epcb2

    doc = parse_epcb2(REAL_PCB1)
    built = build_transient_spice_netlist(doc, v_nom=12.0, stimulus_mode="startup_inrush")
    assert built["input_net"] == "+12V"
    assert "R2" in built["extraction"]["excluded_dnp_designators"]

    # Explicit SIN voltage source on RC lowpass filter (5V DC + 1V @ 1kHz sine)
    res_sin = run_spice_transient_simulation(
        elements=[
            {"type": "V", "ref": "V_AC", "n1": "IN", "n2": "GND", "value": "SIN(5 1 1k)"},
            {"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": "100"},
            {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": "100nF"},
        ],
        input_net="IN", output_net="OUT", v_nom=5.0,
        stimulus_mode="load_step", t_stop_ms=2.0, dt_us=10.0, load_ohm=1e6, allow_ngspice=False,
    )
    assert "SIN(5 1 1000" in res_sin["spice_netlist"]
    assert res_sin["metrics"]["v_out_peak_v"] > 5.8 and res_sin["metrics"]["v_out_min_v"] < 4.2

    with pytest.raises(ValueError):
        build_transient_spice_netlist(elements=[], stimulus_mode="invalid_mode")  # type: ignore[arg-type]


# ---------------------------------------------------------------------------
# 6. Red-Team Regression Tests (P0-7 PMOS RPP Gate Bias/Zener, P1-4 0R, P2-3 Spaces)
# ---------------------------------------------------------------------------

def test_mode_a_ao3401_pmos_rpp_preserves_gate_bias_and_zener(tmp_path: Path) -> None:
    """P0-7: Mode-A AO3401 PMOS RPP keeps R2 (G-GND) and D1 (Zener G-S) and turns Q1 fully ON (>11.7V)."""
    def _rec(rtype: str, rid: str, ticket: int, payload: dict) -> str:
        return f'{json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))}||{json.dumps(payload, separators=(",", ":"))}|'

    def _pnet(cid: str, pnum: str, net: str, ticket: int) -> str:
        return _rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), ticket, {"padNet": net})

    pcb_p = tmp_path / "ao3401_rpp.epcb2"
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"ao3401-rpp","client":"t"}|',
        _rec("COMPONENT", "j1_", 1, {"layerId": 1, "x": 100.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "J1", "DeviceName": "DC_JACK", "DeviceTags": ["连接器"]}}),
        _pnet("j1_", "1", "+12V_IN", 2), _pnet("j1_", "2", "GND", 3),
        # AO3401 SOT-23: pin 1 = Gate, pin 2 = Source (+12V_PROT), pin 3 = Drain (+12V_IN)
        _rec("COMPONENT", "q1_", 10, {"layerId": 1, "x": 200.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "Q1", "DeviceName": "AO3401A", "Value": "AO3401", "DeviceTags": ["场效应管"]}}),
        _pnet("q1_", "1", "Q1_GATE", 11), _pnet("q1_", "2", "+12V_PROT", 12), _pnet("q1_", "3", "+12V_IN", 13),
        # R1 = 100k Source-to-Gate pull-up
        _rec("COMPONENT", "r1_", 20, {"layerId": 1, "x": 250.0, "y": 150.0, "angle": 0.0, "attrs": {"Designator": "R1", "DeviceName": "RES_0603", "Value": "100k", "DeviceTags": ["电阻"]}}),
        _pnet("r1_", "1", "+12V_PROT", 21), _pnet("r1_", "2", "Q1_GATE", 22),
        # R2 = 10k Gate-to-GND bias resistor (pulls Gate low so V_GS << V_th and Q1 turns fully ON!)
        _rec("COMPONENT", "r2_", 30, {"layerId": 1, "x": 250.0, "y": 200.0, "angle": 0.0, "attrs": {"Designator": "R2", "DeviceName": "RES_0603", "Value": "10k", "DeviceTags": ["电阻"]}}),
        _pnet("r2_", "1", "Q1_GATE", 31), _pnet("r2_", "2", "GND", 32),
        # D1 = Gate-Source Zener clamp (Anode=Q1_GATE, Cathode=+12V_PROT)
        _rec("COMPONENT", "d1_", 40, {"layerId": 1, "x": 280.0, "y": 150.0, "angle": 0.0, "attrs": {"Designator": "D1", "DeviceName": "BZT52C10", "Value": "10V", "DeviceTags": ["二极管"]}}),
        _pnet("d1_", "1", "Q1_GATE", 41), _pnet("d1_", "2", "+12V_PROT", 42),
        # D2 = Gate-to-GND Zener diode (proves gate-only diodes with GND are also preserved)
        _rec("COMPONENT", "d2_", 45, {"layerId": 1, "x": 280.0, "y": 200.0, "angle": 0.0, "attrs": {"Designator": "D2", "DeviceName": "BZT52C10", "Value": "10V", "DeviceTags": ["二极管"]}}),
        _pnet("d2_", "1", "GND", 46), _pnet("d2_", "2", "Q1_GATE", 47),
        # C1 = 10uF output bulk capacitor
        _rec("COMPONENT", "c1_", 50, {"layerId": 1, "x": 350.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "C1", "DeviceName": "CAP_0805", "Value": "10uF", "DeviceTags": ["电容"]}}),
        _pnet("c1_", "1", "+12V_PROT", 51), _pnet("c1_", "2", "GND", 52),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

    built = build_transient_spice_netlist(pcb_p, v_nom=12.0, stimulus_mode="startup_inrush")
    assert built["input_net"] == "+12V_IN"
    assert built["output_net"] == "+12V_PROT"
    extracted_refs = {el["ref"] for el in built["elements"]}
    assert {"Q1", "R1", "R2", "D1", "D2", "C1"}.issubset(extracted_refs)
    assert "R2" in built["cir_text"] and "D1" in built["cir_text"] and "D2" in built["cir_text"]

    res_fwd = run_spice_transient_simulation(
        pcb_p, v_nom=12.0, stimulus_mode="startup_inrush", t_stop_ms=2.0, dt_us=5.0, load_ohm=50.0, allow_ngspice=False,
    )
    assert res_fwd["metrics"]["v_out_steady_v"] > 11.7

    res_rev = run_spice_transient_simulation(
        pcb_p, v_nom=12.0, stimulus_mode="reverse_polarity", t_stop_ms=1.0, dt_us=5.0, load_ohm=50.0, allow_ngspice=False,
    )
    assert res_rev["metrics"]["reverse_blocked_ok"] is True
    assert res_rev["metrics"]["v_out_min_v"] >= -0.1


def test_mode_b_zero_ohm_jumper_resistor_and_invalid_rlc_validation() -> None:
    """P1-4: Mode B accepts 0-ohm jumpers ('0R', '0', 0.0 -> 0.02 ohm) while rejecting R<0 and L/C<=0."""
    for zero_val in ("0R", "0", 0.0):
        res = run_spice_transient_simulation(
            elements=[
                {"type": "R", "name": "R0", "n1": "VIN", "n2": "VOUT", "value": zero_val},
                {"type": "C", "ref": "C1", "n1": "VOUT", "n2": "GND", "value": "1uF"},
            ],
            input_net="VIN", output_net="VOUT", v_nom=5.0,
            stimulus_mode="startup_inrush", t_stop_ms=1.0, dt_us=5.0, load_ohm=50.0, allow_ngspice=False,
        )
        assert res["ok"] is True
        r0 = next(el for el in res["elements"] if el["ref"] == "R0")
        assert r0["value"] == pytest.approx(0.02)
        assert res["metrics"]["v_out_steady_v"] > 4.95

    for bad_el in (
        {"type": "R", "ref": "R_NEG", "n1": "VIN", "n2": "VOUT", "value": "-1"},
        {"type": "L", "ref": "L_ZERO", "n1": "VIN", "n2": "VOUT", "value": "0uH"},
        {"type": "C", "ref": "C_ZERO", "n1": "VOUT", "n2": "GND", "value": "0uF"},
        {"type": "C", "ref": "C_NEG", "n1": "VOUT", "n2": "GND", "value": "-1uF"},
    ):
        with pytest.raises(ValueError):
            build_transient_spice_netlist(elements=[bad_el], input_net="VIN", output_net="VOUT")


def test_ngspice_runner_temp_dir_with_spaces_uses_cwd_and_relative_wrdata(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    """P2-3: Tier-1 ngspice runs with cwd=td and relative wrdata so spaced temp paths never break."""
    spaced_td = tmp_path / "User Temp With Spaces" / "rf_pilot_tran"
    spaced_td.mkdir(parents=True)
    fake_ng = tmp_path / "ngspice_con.exe"
    fake_ng.write_text("stub", encoding="utf-8")
    monkeypatch.setenv("NGSPICE_BIN", str(fake_ng))

    class _SpacedTempDir:
        def __init__(self, **_kw: object) -> None:
            pass
        def __enter__(self) -> str:
            return str(spaced_td)
        def __exit__(self, *_a: object) -> None:
            pass

    monkeypatch.setattr(stb.tempfile, "TemporaryDirectory", _SpacedTempDir)
    seen_calls: list[tuple[list[str], str]] = []

    def _fake_spaced_ng(cmd: list[str], **kw: object) -> SimpleNamespace:
        cwd = Path(str(kw["cwd"]))
        seen_calls.append((list(cmd), str(cwd)))
        assert " " in str(cwd)
        assert cmd == [str(fake_ng), "-b", "transient.cir"]
        cir_src = (cwd / "transient.cir").read_text(encoding="utf-8")
        assert re.search(r"(?m)^wrdata\s+transient_out\.dat\s+v\(", cir_src)
        rows = ["time v(in) v(out) i_in_a"] + [f"{t:.6e} 5.0 4.98 0.1" for t in np.linspace(0.0, 1e-3, 21)]
        (cwd / "transient_out.dat").write_text("\n".join(rows) + "\n", encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(stb.subprocess, "run", _fake_spaced_ng)
    res = run_spice_transient_simulation(
        elements=[{"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": "1"}],
        input_net="IN", output_net="OUT", v_nom=5.0, t_stop_ms=1.0, dt_us=50.0, allow_ngspice=True,
    )
    assert res["solver_backend"] == "ngspice"
    assert len(seen_calls) == 1
    assert res["metrics"]["v_out_steady_v"] == pytest.approx(4.98, abs=1e-3)

