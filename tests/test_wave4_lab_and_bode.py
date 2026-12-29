"""Wave-4 Track C tests: Lab Diagnostics (`lab_diagnostics.py`) & Bode Circuit Sim (`circuit_sim.py`).

Covers:
1. Pure-Python Touchstone (.s1p/.s2p) parser (RI/MA/DB, HZ/KHZ/MHZ/GHZ, multiline, real demo_antenna_2g4.s2p).
2. Oscilloscope CSV parser (Rigol/generic headers, clipping, LM321 crossover deadband, overshoot/ringing, ripple).
3. Zero-API Pillow+NumPy waveform image heuristic analyzer & anti-hallucination scale honesty gate.
4. Board-linked root-cause attribution (`diagnose_lab_symptom`) on public cases & synthetic EasyEDA boards.
5. Exact MNA Bode simulator (1st-order RC, 7th-order Chebyshev LC, finite-GBW op-amp, Mode-A PCB auto-extraction).
6. Pure-Python SVG + Pillow PNG Bode plot generation & SPICE `.cir` export / mocked `ngspice` execution.
"""

from __future__ import annotations

import io
import json
import math
import os
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image, ImageDraw

from rf_pilot.engine import circuit_sim
from rf_pilot.engine.circuit_sim import (
    export_spice_netlist,
    parse_si_value,
    simulate_circuit_bode,
)
from rf_pilot.engine.lab_diagnostics import (
    analyze_waveform_image,
    diagnose_lab_symptom,
    parse_scope_csv,
    parse_touchstone,
    parse_touchstone_text,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
REAL_DEMO_S2P = REPO_ROOT.parent / "rf_tools" / "demo_antenna_2g4.s2p"
REAL_ESP32_CASE = REPO_ROOT / "cases" / "esp32_2g4_4layer"

# Portable inline slice of 2.4 GHz detuned antenna S2P matching demo_antenna_2g4.s2p physics
_INLINE_DETUNED_ANTENNA_S2P = """\
! Portable Touchstone 2-port detuned antenna fixture
# GHZ S MA R 50
2.3000  0.6804 -54.75  0.0000 0.00  0.0000 0.00  0.6804 -54.75
2.4000  0.6467 -70.29  0.0000 0.00  0.0000 0.00  0.6467 -70.29
2.4500  0.6169 -80.11  0.0000 0.00  0.0000 0.00  0.6169 -80.11 ! 2.45 GHz ISM target
2.6000  0.4317 -122.65 0.0000 0.00  0.0000 0.00  0.4317 -122.65
2.6600  0.3226 -149.08 0.0000 0.00  0.0000 0.00  0.3226 -149.08
2.7000  0.2570 -172.95 0.0000 0.00  0.0000 0.00  0.2570 -172.95
2.7600  0.2103 139.56  0.0000 0.00  0.0000 0.00  0.2103 139.56
2.8200  0.2461 96.05   0.0000 0.00  0.0000 0.00  0.2461 96.05
2.8800  0.3186 69.37   0.0000 0.00  0.0000 0.00  0.3186 69.37
2.9500  0.4042 50.91   0.0000 0.00  0.0000 0.00  0.4042 50.91
"""


# ---------------------------------------------------------------------------
# Helpers to generate synthetic oscilloscope CSVs & waveform PNG screenshots
# ---------------------------------------------------------------------------

def _write_csv(path: Path, t: np.ndarray, v: np.ndarray, *, header: list[str] | None = None) -> Path:
    lines = list(header or ["Time (s),CH1 (V)"])
    for ti, vi in zip(t, v):
        lines.append(f"{ti:.9g},{vi:.6g}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _render_synthetic_waveform_png(
    path: Path,
    y_norm: np.ndarray,
    *,
    dark_bg: bool = True,
    trace_color: tuple[int, int, int] = (255, 225, 40),
) -> Path:
    w, h = 800, 500
    bg = (14, 18, 24) if dark_bg else (252, 252, 254)
    grid = (44, 52, 64) if dark_bg else (218, 224, 232)
    im = Image.new("RGB", (w, h), bg)
    draw = ImageDraw.Draw(im)

    # Outer UI chrome (simulates real scope/VNA bezel)
    chrome = (32, 38, 48) if dark_bg else (232, 236, 242)
    draw.rectangle([0, 0, w, 36], fill=chrome)
    draw.rectangle([0, h - 32, w, h], fill=chrome)

    x0, y0, x1, y1 = 48, 44, 752, 456
    for i in range(11):
        gx = x0 + int(round((x1 - x0) * i / 10.0))
        draw.line([(gx, y0), (gx, y1)], fill=grid, width=1)
    for j in range(9):
        gy = y0 + int(round((y1 - y0) * j / 8.0))
        draw.line([(x0, gy), (x1, gy)], fill=grid, width=1)
    draw.rectangle([x0, y0, x1, y1], outline=grid, width=1)

    xs = np.linspace(x0 + 4, x1 - 4, len(y_norm))
    pts = [(float(xv), float(y1 - np.clip(yv, 0.02, 0.98) * (y1 - y0))) for xv, yv in zip(xs, y_norm)]
    draw.line(pts, fill=trace_color, width=3)
    im.save(path, format="PNG")
    return path


# ---------------------------------------------------------------------------
# 1. Touchstone Parser Tests
# ---------------------------------------------------------------------------

def test_parse_touchstone_formats_ri_db_multiline_and_z0(tmp_path: Path) -> None:
    # 1-port RI with custom Z0 = 75 ohm and multiline record
    s1p_ri = tmp_path / "filter_ri.s1p"
    s1p_ri.write_text(
        "! 1-port RI test\n"
        "# MHZ S RI R 75\n"
        "100.0  0.5  0.0\n"
        "200.0\n"
        "  0.0  0.0 ! exact match\n"
        "300.0  0.2  0.4\n",
        encoding="utf-8",
    )
    res_ri = parse_touchstone(s1p_ri, target_freq_ghz=0.3)
    assert res_ri["n_ports"] == 1
    assert res_ri["option"]["z0_ohm"] == 75.0
    assert res_ri["f_res_ghz"] == pytest.approx(0.2, abs=1e-6)
    assert res_ri["min_s11_db"] < -100.0
    assert res_ri["vswr_at_res"] == pytest.approx(1.0, abs=1e-3)
    # At 300 MHz, S11 = 0.2 + j0.4, Z_in = 75*(1.2+j0.4)/(0.8-j0.4) = 75*(0.8+j0.8)/0.8 = 75 + j75 ohm
    assert res_ri["z_in_at_target_ohm"]["r_ohm"] == pytest.approx(75.0, abs=0.2)
    assert res_ri["z_in_at_target_ohm"]["x_ohm"] == pytest.approx(75.0, abs=0.2)
    assert res_ri["impedance_diagnosis"] == "inductive_detuning"

    # 2-port DB format in KHZ
    s2p_db = tmp_path / "amp_db.s2p"
    s2p_db.write_text(
        "# KHZ S DB R 50\n"
        "1000  -20.0 0.0  10.0 -45.0  -40.0 0.0  -18.0 0.0\n"
        "2000  -15.0 0.0   9.5 -90.0  -40.0 0.0  -15.0 0.0\n",
        encoding="utf-8",
    )
    res_db = parse_touchstone(s2p_db, target_freq_ghz=0.001)
    assert res_db["n_ports"] == 2
    assert res_db["min_s11_db"] == pytest.approx(-20.0, abs=1e-2)
    assert res_db["max_s21_db"] == pytest.approx(10.0, abs=1e-2)
    assert res_db["s21_at_target_db"] == pytest.approx(10.0, abs=1e-2)
    assert res_db["impedance_diagnosis"] == "well_matched"


def test_parse_touchstone_real_and_inline_demo_antenna_2g4() -> None:
    res_inline = parse_touchstone_text(_INLINE_DETUNED_ANTENNA_S2P, n_ports=2, target_freq_ghz=2.45)
    assert res_inline["f_res_ghz"] == pytest.approx(2.76, abs=1e-4)
    assert res_inline["min_s11_db"] == pytest.approx(-13.543, abs=0.05)
    assert res_inline["freq_shift_mhz"] == pytest.approx(310.0, abs=0.5)
    assert res_inline["detuning_direction"] == "shifted_high"
    assert res_inline["impedance_diagnosis"] == "capacitive_detuning"

    if REAL_DEMO_S2P.is_file():
        res_real = parse_touchstone(REAL_DEMO_S2P, target_freq_ghz=2.45)
        assert res_real["point_count"] == 101
        assert res_real["f_res_ghz"] == pytest.approx(2.76, abs=1e-4)
        assert res_real["min_s11_db"] == pytest.approx(-13.543, abs=0.05)
        assert res_real["bw_10db_mhz"] == pytest.approx(214.6, abs=1.0)
        assert res_real["s11_at_target_db"] == pytest.approx(-4.196, abs=0.05)
        assert res_real["vswr_at_target"] == pytest.approx(4.22, abs=0.05)
        assert res_real["z_in_at_target_ohm"]["x_ohm"] < -40.0


# ---------------------------------------------------------------------------
# 2. Oscilloscope CSV Parser Tests
# ---------------------------------------------------------------------------

def test_parse_scope_csv_clean_clipped_deadband_ringing_and_rigol(tmp_path: Path) -> None:
    # A. Clean 1 kHz sine wave (Rigol 2-row Start/Increment format)
    n = 1000
    dt = 5e-6  # 5 ms total = 5 cycles at 1 kHz
    t = np.arange(n) * dt
    clean = 2.5 + 1.0 * np.sin(2.0 * math.pi * 1000.0 * t)
    rigol_lines = ["X,CH1,Start,Increment", f"Second,Volt,0.0,{dt}"]
    rigol_lines.extend(f"{i},{clean[i]:.6f}" for i in range(n))
    p_clean = tmp_path / "rigol_clean.csv"
    p_clean.write_text("\n".join(rigol_lines) + "\n", encoding="utf-8")

    m_clean = parse_scope_csv(p_clean)
    assert m_clean["sample_count"] == n
    assert m_clean["estimated_freq_hz"] == pytest.approx(1000.0, rel=0.03)
    assert m_clean["v_pp"] == pytest.approx(2.0, abs=0.02)
    assert m_clean["v_dc_mean"] == pytest.approx(2.5, abs=0.02)
    assert m_clean["clipping_detected"] is False
    assert m_clean["crossover_deadband_detected"] is False
    assert m_clean["ringing_detected"] is False

    # B. Rail-clipped sine wave (clipped at 0.2V and 4.8V)
    clipped = np.clip(2.5 + 3.2 * np.sin(2.0 * math.pi * 1000.0 * t), 0.2, 4.8)
    m_clip = parse_scope_csv(_write_csv(tmp_path / "clipped.csv", t * 1e3, clipped, header=["Model,DS1054Z", "Time (ms),CH1 (V)"]))
    assert m_clip["duration_s"] == pytest.approx(t[-1], rel=1e-2)
    assert m_clip["clipping_detected"] is True
    assert m_clip["clipping_top_detected"] is True
    assert m_clip["clipping_bottom_detected"] is True
    assert m_clip["crossover_deadband_detected"] is False

    # C. LM321/LM358 crossover deadband sine wave (flat dwell plateau at zero crossing)
    raw_sin = np.sin(2.0 * math.pi * 1000.0 * t)
    deadband = 2.5 + np.where(np.abs(raw_sin) < 0.28, 0.0, np.sign(raw_sin) * (np.abs(raw_sin) - 0.28)) * 1.4
    m_db = parse_scope_csv(_write_csv(tmp_path / "deadband.csv", t, deadband))
    assert m_db["crossover_deadband_detected"] is True
    assert m_db["clipping_detected"] is False

    # D. Underdamped step response with 30% overshoot and damped ringing
    t_step = np.linspace(0.0, 2e-6, 600)
    v_step = np.zeros_like(t_step)
    after = t_step >= 0.4e-6
    tau = t_step[after] - 0.4e-6
    v_step[after] = 3.3 * (1.0 - np.exp(-tau / 1.8e-7) * np.cos(2.0 * math.pi * 6.0e6 * tau))
    m_ring = parse_scope_csv(_write_csv(tmp_path / "ringing.csv", t_step * 1e6, v_step, header=["Time (us),CH1 (V)"]))
    assert m_ring["ringing_detected"] is True
    assert m_ring["overshoot_pct"] > 20.0


# ---------------------------------------------------------------------------
# 3. Pure-Text LLM Waveform Image Heuristic & Scale-Honesty Tests
# ---------------------------------------------------------------------------

def test_analyze_waveform_image_honesty_and_morphology(tmp_path: Path) -> None:
    x = np.linspace(0.0, 1.0, 500)

    # 1) Uncalibrated dark oscilloscope screenshot with rail clipping -> MUST NOT fabricate volts!
    y_clip = np.clip(0.5 + 0.55 * np.sin(2.0 * math.pi * 3.0 * x), 0.12, 0.88)
    p_clip = _render_synthetic_waveform_png(tmp_path / "scope_clip.png", y_clip, dark_bg=True)
    res_clip = analyze_waveform_image(p_clip)
    assert res_clip["ok"] is True
    assert res_clip["extraction_mode"] == "pillow_pixel_heuristic"
    assert res_clip["needs_scale_confirmation"] is True
    assert "calibrated_estimates" not in res_clip
    assert res_clip["normalized_metrics"]["clipping_detected"] is True

    # 2) Uncalibrated dark scope screenshot with crossover deadband
    s = np.sin(2.0 * math.pi * 2.5 * x)
    y_dead = 0.5 + 0.42 * np.where(np.abs(s) < 0.30, 0.0, np.sign(s) * (np.abs(s) - 0.30))
    p_dead = _render_synthetic_waveform_png(tmp_path / "scope_dead.png", y_dead, dark_bg=True, trace_color=(40, 235, 255))
    res_dead = analyze_waveform_image(p_dead)
    assert res_dead["needs_scale_confirmation"] is True
    assert res_dead["normalized_metrics"]["crossover_deadband_detected"] is True

    # 3) Light-background VNA S11 screenshot with deep downward dip at x = 0.76
    y_vna = 0.84 - 0.68 * np.exp(-((x - 0.76) / 0.06) ** 2)
    p_vna = _render_synthetic_waveform_png(tmp_path / "vna_s11.png", y_vna, dark_bg=False, trace_color=(30, 90, 220))
    res_vna_raw = analyze_waveform_image(p_vna)
    assert res_vna_raw["background"] == "light"
    assert res_vna_raw["needs_scale_confirmation"] is True
    assert res_vna_raw["normalized_metrics"]["vna_s11_dip_detected"] is True
    assert res_vna_raw["normalized_metrics"]["dip_x_fraction"] == pytest.approx(0.76, abs=0.03)

    # Same VNA screenshot WITH calibration scales -> calibrated_heuristic & accurate GHz estimate!
    res_vna_cal = analyze_waveform_image(p_vna, freq_start_ghz=2.0, freq_stop_ghz=3.0, db_per_div=5.0)
    assert res_vna_cal["extraction_mode"] == "calibrated_heuristic"
    assert res_vna_cal["needs_scale_confirmation"] is False
    assert res_vna_cal["calibrated_estimates"]["estimated_dip_freq_ghz"] == pytest.approx(2.76, abs=0.04)

    # Multimodal host passing explicit observed_metrics
    res_host = analyze_waveform_image(p_vna, observed_metrics={"f_res_ghz": 2.76, "min_s11_db": -13.5})
    assert res_host["extraction_mode"] == "multimodal_host_metrics"
    assert res_host["needs_scale_confirmation"] is False


# ---------------------------------------------------------------------------
# 4. End-to-End Board-Linked Root-Cause Attribution (`diagnose_lab_symptom`)
# ---------------------------------------------------------------------------

def test_diagnose_lab_symptom_board_linked_real_projects(tmp_path: Path) -> None:
    # A. RF detuning linked to real ESP32 board (with inline S2P saved to tmp_path)
    s2p_file = tmp_path / "antenna.s2p"
    s2p_file.write_text(_INLINE_DETUNED_ANTENNA_S2P, encoding="utf-8")
    proj_rf = REAL_ESP32_CASE if REAL_ESP32_CASE.is_dir() else None
    out_rf = tmp_path / "diag_rf"
    d_rf = diagnose_lab_symptom(
        proj_rf,
        touchstone_path=s2p_file,
        target_freq_ghz=2.45,
        out_dir=out_rf,
    )
    assert d_rf["ok"] is True
    assert "rf_detuning_or_mismatch" in d_rf["detected_symptoms"]
    assert d_rf["hypotheses"][0]["hypothesis_id"] == "RF_ANTENNA_MATCH_DETUNING"
    assert d_rf["eco_proposals"]
    eco = d_rf["eco_proposals"][0]
    for key in ("item_id", "tier", "domain", "title", "plain_summary", "execution_mode", "designators", "nets"):
        assert key in eco
    assert Path(d_rf["artifacts"]["json_path"]).is_file()
    assert Path(d_rf["artifacts"]["report_md_path"]).is_file()

    # B. Crossover deadband CSV linked to synthetic single-supply LM321 board (pins U4 = LM321!)
    def _rec_epcb(rtype: str, rid: str, ticket: int, payload: dict) -> str:
        return f'{json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))}||{json.dumps(payload, separators=(",", ":"))}|'

    def _pnet(cid: str, pnum: str, net: str, ticket: int) -> str:
        return _rec_epcb("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), ticket, {"padNet": net})

    syn_pcb = tmp_path / "syn_analog.epcb2"
    syn_lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"syn-a","client":"t"}|',
        _rec_epcb("COMPONENT", "u4_", 10, {"layerId": 1, "x": 100.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "U4", "DeviceName": "LM321T5", "Value": "LM321"}}),
        _pnet("u4_", "1", "2.5V", 11),
        _pnet("u4_", "2", "GND", 12),
        _pnet("u4_", "3", "2.5VOUT", 13),
        _pnet("u4_", "4", "2.5VOUT", 14),
        _pnet("u4_", "5", "5V", 15),
    ]
    syn_pcb.write_text("\n".join(syn_lines) + "\n", encoding="utf-8")

    t = np.linspace(0.0, 5e-3, 1000)
    s = np.sin(2.0 * math.pi * 1000.0 * t)
    v_db = 2.5 + np.where(np.abs(s) < 0.28, 0.0, np.sign(s) * (np.abs(s) - 0.28)) * 1.4
    csv_db = _write_csv(tmp_path / "syn_deadband.csv", t, v_db)
    d_db = diagnose_lab_symptom(syn_pcb, scope_csv_path=csv_db)
    top = d_db["hypotheses"][0]
    assert top["hypothesis_id"] == "OPAMP_CLASS_B_CROSSOVER_DEADBAND"
    assert "U4" in top["suspect_designators"]

    # C. Clipping CSV linked to synthetic single-supply op-amp board (pins U4 & 2.5V virtual GND!)
    v_cl = np.clip(2.5 + 3.5 * np.sin(2.0 * math.pi * 1000.0 * t), 0.1, 4.9)
    csv_cl = _write_csv(tmp_path / "syn_clip.csv", t, v_cl)
    d_cl = diagnose_lab_symptom(syn_pcb, scope_csv_path=csv_cl)
    top2 = d_cl["hypotheses"][0]
    assert top2["hypothesis_id"] == "ANALOG_RAIL_CLIPPING_OR_BIAS_SHIFT"
    assert "U4" in top2["suspect_designators"]
    assert "2.5V" in top2["suspect_nets"]


# ---------------------------------------------------------------------------
# 5. Exact MNA Frequency-Domain Bode Simulator Tests (Mode B)
# ---------------------------------------------------------------------------

def test_parse_si_value_variants() -> None:
    assert parse_si_value("22pF", "C") == pytest.approx(22e-12)
    assert parse_si_value("470nH", "L") == pytest.approx(470e-9)
    assert parse_si_value("4k7", "R") == pytest.approx(4700.0)
    assert parse_si_value("2.2uF", "C") == pytest.approx(2.2e-6)
    assert parse_si_value("1Meg", "R") == pytest.approx(1e6)
    assert parse_si_value("4R7", "R") == pytest.approx(4.7)


def test_simulate_circuit_bode_rc_lowpass_exact_theory(tmp_path: Path) -> None:
    # 1st-order RC LPF: R = 1k, C = 100nF -> fc = 1 / (2*pi*1k*100n) = 1591.549 Hz
    netlist = [
        {"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": 1000.0},
        {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": 100e-9},
    ]
    res = simulate_circuit_bode(
        netlist=netlist,
        input_net="IN",
        output_net="OUT",
        value_overrides={"C1": "200nF"},
        f_start_hz=10.0,
        f_stop_hz=1e6,
        source_impedance_ohm=0.0,
        load_impedance_ohm=1e9,
        use_spice=False,
        out_dir=tmp_path,
    )
    m = res["metrics"]
    m_mod = res["modified_metrics"]
    fc_exact = 1.0 / (2.0 * math.pi * 1000.0 * 100e-9)
    assert res["engine"] == "python_mna_exact"
    assert m["response_type"] == "lowpass"
    assert m["dc_gain_db"] == pytest.approx(0.0, abs=0.02)
    assert m["cutoff_3db_hz"] == pytest.approx(fc_exact, rel=0.01)
    assert m["phase_at_cutoff_deg"] == pytest.approx(-45.0, abs=1.0)
    assert m["stopband_attenuation_10fc_db"] == pytest.approx(20.04, abs=0.25)

    # Doubling C1 halves fc exactly (-50%)
    assert m_mod["cutoff_3db_hz"] == pytest.approx(fc_exact / 2.0, rel=0.01)
    assert res["before_vs_after_delta"]["cutoff_3db_delta_pct"] == pytest.approx(-50.0, abs=1.0)

    # Verify SVG, PNG (with Pillow variance check), and SPICE .cir artifacts
    svg_p = Path(res["artifacts"]["bode_svg_path"])
    png_p = Path(res["artifacts"]["bode_png_path"])
    cir_p = Path(res["artifacts"]["spice_netlist_path"])
    assert "<svg" in svg_p.read_text(encoding="utf-8")
    assert "stroke-dasharray" in svg_p.read_text(encoding="utf-8")
    raw_png = png_p.read_bytes()
    assert raw_png[:4] == b"\x89PNG"
    with Image.open(io.BytesIO(raw_png)) as im:
        assert im.size == (1100, 760)
        assert float(np.var(np.asarray(im.convert("RGB"), dtype=np.float32))) > 150.0
    cir_txt = cir_p.read_text(encoding="utf-8")
    assert "R1 IN OUT 1000" in cir_txt
    assert "C1 OUT 0 1e-07" in cir_txt
    assert ".ac dec" in cir_txt and ".end" in cir_txt


def test_simulate_circuit_bode_7th_order_chebyshev_lc_and_lossy_q() -> None:
    # Standard 50-ohm, 0.5 dB ripple, 7th-order Chebyshev LC low-pass filter (~25 MHz, AD9833 class)
    # Normalized g-values (0.5 dB, N=7): g1=g7=1.7372, g2=g6=1.2583, g3=g5=2.6381, g4=1.3444
    z0 = 50.0
    w0 = 2.0 * math.pi * 25.0e6
    c1 = 1.7372 / (z0 * w0)
    l2 = 1.2583 * z0 / w0
    c3 = 2.6381 / (z0 * w0)
    l4 = 1.3444 * z0 / w0
    netlist = [
        {"type": "C", "ref": "C1", "n1": "IN", "n2": "GND", "value": c1},
        {"type": "L", "ref": "L1", "n1": "IN", "n2": "N1", "value": l2},
        {"type": "C", "ref": "C2", "n1": "N1", "n2": "GND", "value": c3},
        {"type": "L", "ref": "L2", "n1": "N1", "n2": "N2", "value": l4},
        {"type": "C", "ref": "C3", "n1": "N2", "n2": "GND", "value": c3},
        {"type": "L", "ref": "L3", "n1": "N2", "n2": "OUT", "value": l2},
        {"type": "C", "ref": "C4", "n1": "OUT", "n2": "GND", "value": c1},
    ]
    ideal = simulate_circuit_bode(
        netlist=netlist,
        input_net="IN",
        output_net="OUT",
        f_start_hz=1e6,
        f_stop_hz=300e6,
        source_impedance_ohm=50.0,
        load_impedance_ohm=50.0,
        use_spice=False,
    )
    m = ideal["metrics"]
    assert m["dc_gain_db"] == pytest.approx(-6.02, abs=0.05)  # 50/(50+50) voltage ratio
    assert 24.0e6 <= m["cutoff_3db_hz"] <= 28.0e6
    assert m["passband_ripple_db"] <= 0.70
    assert m["stopband_attenuation_2fc_db"] > 45.0  # Steep 7th-order skirt!

    lossy = simulate_circuit_bode(
        netlist=netlist,
        input_net="IN",
        output_net="OUT",
        f_start_hz=1e6,
        f_stop_hz=300e6,
        source_impedance_ohm=50.0,
        load_impedance_ohm=50.0,
        inductor_q=30.0,
        capacitor_esr_ohm=0.2,
        use_spice=False,
    )
    assert "lossy" in lossy["model_transparency"]["passive_model"]
    # Finite Q shifts cutoff slightly lower / increases loss near band edge
    assert lossy["metrics"]["cutoff_3db_hz"] < ideal["metrics"]["cutoff_3db_hz"]


def test_simulate_circuit_bode_opamp_finite_gbw_exact() -> None:
    # Non-inverting op-amp: G = 1 + 9k/1k = 10 (+20 dB), GBW = 1 MHz -> closed-loop fc = 100 kHz!
    netlist = [
        {"type": "OPAMP", "ref": "U1", "n_pos": "IN", "n_neg": "FB", "n_out": "OUT", "gbw_hz": 1.0e6, "a0_db": 100.0},
        {"type": "R", "ref": "R1", "n1": "FB", "n2": "GND", "value": 1000.0},
        {"type": "R", "ref": "R2", "n1": "OUT", "n2": "FB", "value": 9000.0},
    ]
    res = simulate_circuit_bode(
        netlist=netlist,
        input_net="IN",
        output_net="OUT",
        f_start_hz=100.0,
        f_stop_hz=10.0e6,
        source_impedance_ohm=0.0,
        load_impedance_ohm=1e6,
        use_spice=False,
    )
    m = res["metrics"]
    assert m["dc_gain_db"] == pytest.approx(20.0, abs=0.05)
    assert m["cutoff_3db_hz"] == pytest.approx(100.0e3, rel=0.02)
    assert m["phase_at_cutoff_deg"] == pytest.approx(-45.0, abs=2.0)


# ---------------------------------------------------------------------------
# 6. Mode A EasyEDA PCB Auto-Extraction & Override Verification (Portable)
# ---------------------------------------------------------------------------

def test_simulate_circuit_bode_pcb_auto_extraction_and_overrides(tmp_path: Path) -> None:
    """Verify Mode-A EasyEDA PCB auto-extraction (active Sallen-Key LPF + mid-rail AC GND + unique SPICE refs)."""
    def _rec(rtype: str, rid: str, ticket: int, payload: dict) -> str:
        return f'{json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))}||{json.dumps(payload, separators=(",", ":"))}|'

    def _pnet(cid: str, pnum: str, net: str, ticket: int) -> str:
        return _rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), ticket, {"padNet": net})

    # 2nd-order unity-gain Sallen-Key LPF (R1=R2=10k, C1=2.2nF, C2=1nF -> fc ~ 10.7 kHz) + 2.5V AC-grounded bias rail
    pcb_p = tmp_path / "active_lpf.epcb2"
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"sallen-key","client":"t"}|',
        _rec("COMPONENT", "r1_", 10, {"layerId": 1, "x": 100.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "R1", "DeviceName": "RES_0603", "Value": "10k"}}),
        _pnet("r1_", "1", "SIG_IN", 11),
        _pnet("r1_", "2", "NODE_A", 12),
        _rec("COMPONENT", "r2_", 20, {"layerId": 1, "x": 200.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "R2", "DeviceName": "RES_0603", "Value": "10k"}}),
        _pnet("r2_", "1", "NODE_A", 21),
        _pnet("r2_", "2", "NODE_B", 22),
        _rec("COMPONENT", "c1_", 30, {"layerId": 1, "x": 200.0, "y": 180.0, "angle": 0.0, "attrs": {"Designator": "C1", "DeviceName": "CAP_0603", "Value": "2.2nF"}}),
        _pnet("c1_", "1", "NODE_A", 31),
        _pnet("c1_", "2", "SIG_OUT", 32),
        _rec("COMPONENT", "c2_", 40, {"layerId": 1, "x": 300.0, "y": 180.0, "angle": 0.0, "attrs": {"Designator": "C2", "DeviceName": "CAP_0603", "Value": "1nF"}}),
        _pnet("c2_", "1", "NODE_B", 41),
        _pnet("c2_", "2", "2.5V", 42),
        _rec("COMPONENT", "c3_", 50, {"layerId": 1, "x": 300.0, "y": 260.0, "angle": 0.0, "attrs": {"Designator": "C3", "DeviceName": "CAP_0603", "Value": "10uF"}}),
        _pnet("c3_", "1", "2.5V", 51),
        _pnet("c3_", "2", "GND", 52),
        _rec("COMPONENT", "u1_", 60, {"layerId": 1, "x": 400.0, "y": 100.0, "angle": 0.0, "attrs": {"Designator": "U1", "DeviceName": "TL972IDR", "Value": "TL972"}}),
        _pnet("u1_", "1", "SIG_OUT", 61),
        _pnet("u1_", "2", "SIG_OUT", 62),
        _pnet("u1_", "3", "NODE_B", 63),
        _pnet("u1_", "4", "GND", 64),
        _pnet("u1_", "5", "2.5V", 65),
        _pnet("u1_", "6", "BUF2_OUT", 66),
        _pnet("u1_", "7", "BUF2_OUT", 67),
        _pnet("u1_", "8", "5V", 68),
    ]
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

    res = simulate_circuit_bode(
        pcb_p,
        input_net="SIG_IN",
        output_net="SIG_OUT",
        value_overrides={"R1": "20k", "R2": "20k"},
        source_impedance_ohm=0.0,
        load_impedance_ohm=1e6,
        use_spice=False,
        out_dir=tmp_path / "bode_out",
    )
    assert res["ok"] is True
    assert res["extraction"]["source_mode"] == "easyeda_pcb_auto_extracted"
    assert "2.5V" in res["extraction"]["ac_grounded_power_rails"]
    assert res["metrics"]["response_type"] == "lowpass"
    assert 9.5e3 <= res["metrics"]["cutoff_3db_hz"] <= 12.0e3
    assert res["before_vs_after_delta"]["cutoff_3db_delta_pct"] == pytest.approx(-50.0, abs=3.0)

    # Verify exported SPICE netlist has unique component refs (no collapsed `R`/`C`)
    cir_text = Path(res["artifacts"]["spice_netlist_path"]).read_text(encoding="utf-8")
    assert re.search(r"^R1\s+", cir_text, flags=re.MULTILINE)
    assert re.search(r"^C1\s+", cir_text, flags=re.MULTILINE)
    assert ".subckt RF_OPAMP" in cir_text

    # Optional private local board smoke test (opt-in via RF_PILOT_PRIVATE_LABS_DIR)
    priv_dir_str = os.environ.get("RF_PILOT_PRIVATE_LABS_DIR", "").strip()
    if priv_dir_str and Path(priv_dir_str).is_dir():
        for cand in sorted(Path(priv_dir_str).rglob("*.epru"))[:2]:
            try:
                r_priv = simulate_circuit_bode(cand, use_spice=False)
                assert r_priv["ok"] is True
            except ValueError:
                pass


# ---------------------------------------------------------------------------
# 7. External SPICE Bridge (Mocked ngspice & Graceful Fallback)
# ---------------------------------------------------------------------------

def test_spice_bridge_mocked_ngspice_and_fallback(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    netlist = [
        {"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": 1000.0},
        {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": 100e-9},
    ]
    cir = export_spice_netlist(netlist, input_net="IN", output_net="OUT", f_start_hz=10.0, f_stop_hz=1e6)
    assert "* RF-Pilot SPICE Netlist" in cir and ".ac dec" in cir and ".end" in cir

    # Case 1: SPICE unavailable -> transparent fallback to python_mna_exact
    monkeypatch.setattr(
        circuit_sim,
        "detect_spice_engines",
        lambda: {"available": False, "ngspice": None, "ltspice": None, "preferred": None},
    )
    res_fb = simulate_circuit_bode(
        netlist=netlist, input_net="IN", output_net="OUT", use_spice=True, out_dir=tmp_path / "fb"
    )
    assert res_fb["engine"] == "python_mna_exact"
    assert res_fb["spice_available"] is False
    assert res_fb["warnings"]
    assert Path(res_fb["spice_netlist_path"]).is_file()

    # Case 2: Mocked ngspice binary succeeds and writes wrdata
    monkeypatch.setattr(
        circuit_sim,
        "detect_spice_engines",
        lambda: {"available": True, "ngspice": "/mock/ngspice", "ltspice": None, "preferred": "/mock/ngspice"},
    )

    def _fake_ngspice_run(cmd: list[str], **_kw: object) -> SimpleNamespace:
        cir_src = Path(cmd[2]).read_text(encoding="utf-8")
        m_dat = re.search(r"wrdata\s+(\S+)", cir_src)
        assert m_dat is not None
        dat_path = Path(m_dat.group(1))
        rows = []
        for f_hz in np.geomspace(10.0, 1e6, 81):
            h = 1.0 / (1.0 + 1j * 2.0 * math.pi * f_hz * 1000.0 * 100e-9)
            rows.append(f"{f_hz:.6e} {20.0 * math.log10(abs(h)):.6f} {f_hz:.6e} {math.atan2(h.imag, h.real):.6f}")
        dat_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(circuit_sim.subprocess, "run", _fake_ngspice_run)
    res_sp = simulate_circuit_bode(
        netlist=netlist,
        input_net="IN",
        output_net="OUT",
        f_start_hz=10.0,
        f_stop_hz=1e6,
        source_impedance_ohm=0.0,
        load_impedance_ohm=1e9,
        use_spice="auto",
    )
    assert res_sp["engine"] == "ngspice_ac"
    assert res_sp["spice_available"] is True
    assert res_sp["metrics"]["cutoff_3db_hz"] == pytest.approx(1591.5, rel=0.02)

    # Case 3: Mocked ngspice fails -> graceful fallback to python_mna_exact with warning
    monkeypatch.setattr(
        circuit_sim.subprocess,
        "run",
        lambda *_a, **_kw: SimpleNamespace(returncode=1, stdout="", stderr="mock crash"),
    )
    res_err = simulate_circuit_bode(netlist=netlist, input_net="IN", output_net="OUT", use_spice="auto")
    assert res_err["engine"] == "python_mna_exact"
    assert any("fell back" in w for w in res_err["warnings"])
