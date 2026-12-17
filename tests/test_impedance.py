"""Calibration tests for all 6 PCB transmission line models, frequency dispersion, loss, and stackups."""

from pathlib import Path
import pytest

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.physics.impedance import (
    coupled_microstrip_impedance_mil,
    coupled_stripline_impedance_mil,
    cpw_ungrounded_impedance,
    differential_microstrip_impedance_mil,
    electrical_length_deg,
    evaluate_impedance_mil,
    max_stitching_via_pitch_mil,
    microstrip_impedance,
    physical_length_mm_for_deg,
    solve_width_for_impedance_mil,
    stripline_impedance,
)
from rf_pilot.physics.stackups import (
    DIELECTRIC_MATERIALS,
    JLCPCB_STACKUPS,
    StackupPreset,
    resolve_stackup_with_source,
)


@pytest.mark.parametrize(
    "stackup_name,gap_mil,expected_w_mil,tol_pct",
    [
        # JLCPCB JLC04161H-7628 (H=0.2104mm, Er=4.6): microstrip 50Ω ~14.1 mil
        ("JLC04161H-7628", None, 14.1, 5.0),
        # JLCPCB JLC04161H-7628 CPWG (G=8 mil): 50Ω ~12.5 mil
        ("JLC04161H-7628", 8.0, 12.5, 5.0),
        # JLCPCB JLC04161H-3313 (H=0.0994mm, Er=4.1): microstrip 50Ω ~6.8 mil
        ("JLC04161H-3313", None, 6.8, 5.0),
        # Rogers RO4350B 20mil (0.508mm, Er=3.66): microstrip 50Ω ~42.5 mil (~1.08 mm)
        ("ROGERS_RO4350B_20MIL", None, 42.5, 6.0),
    ],
)
def test_50ohm_solver_matches_jlcpcb_and_rogers_reference(stackup_name, gap_mil, expected_w_mil, tol_pct):
    stackup = JLCPCB_STACKUPS[stackup_name]
    sol = solve_width_for_impedance_mil(50.0, stackup, coplanar_gap_mil=gap_mil, freq_ghz=2.45)
    assert abs(sol.z0_ohm - 50.0) < 0.05
    err = abs(sol.width_mil - expected_w_mil) / expected_w_mil * 100.0
    assert err <= tol_pct, f"{stackup_name} solved {sol.width_mil:.2f} mil vs expected {expected_w_mil} mil"


def test_microstrip_frequency_dispersion_increases_er_eff_at_10ghz():
    st = StackupPreset("FR4_1.6", 2, 1.6, 0.035, 0.035, 1.6, 4.4, 0.02)
    z_dc, er_dc = microstrip_impedance(3.017, st, include_solder_mask=False, freq_ghz=0.0)
    z_10g, er_10g = microstrip_impedance(3.017, st, include_solder_mask=False, freq_ghz=10.0)
    assert abs(z_dc - 50.0) < 0.3
    assert er_10g > er_dc  # Kirschning-Jansen dispersion raises er_eff toward Er at 10 GHz
    assert z_10g < z_dc


def test_rogers_loss_is_dramatically_lower_than_fr4_at_10ghz():
    fr4 = JLCPCB_STACKUPS["JLC04161H-7628"]
    rogers = JLCPCB_STACKUPS["ROGERS_RO4350B_20MIL"]
    r_fr4 = solve_width_for_impedance_mil(50.0, fr4, mode="microstrip", freq_ghz=10.0)
    r_rog = solve_width_for_impedance_mil(50.0, rogers, mode="microstrip", freq_ghz=10.0)
    assert r_fr4.loss_db_per_cm > 0.2
    assert r_rog.loss_db_per_cm < r_fr4.loss_db_per_cm * 0.4


def test_all_6_pcb_topologies_stripline_cpw_and_coupled_lines():
    st6 = JLCPCB_STACKUPS["JLC06161H-3313"]
    # Stripline (inner layer): b=0.55mm, Er=4.1 -> 50 ohm width ~0.23 mm (~9 mil)
    sl_sol = solve_width_for_impedance_mil(50.0, st6, mode="stripline", freq_ghz=2.45)
    assert abs(sl_sol.z0_ohm - 50.0) < 0.05
    assert 6.0 <= sl_sol.width_mil <= 12.0

    # Ungrounded CPW on 2-layer 1.6mm FR4
    st2 = JLCPCB_STACKUPS["JLC02161H-FR4"]
    z_cpw, er_cpw = cpw_ungrounded_impedance(1.2, 0.25, st2)
    assert 40.0 <= z_cpw <= 75.0
    assert 2.0 <= er_cpw <= 3.5

    # Coupled Microstrip (Kirschning-Jansen 1984): Z0e > Z0o, Zdiff = 2 * Z0o
    st4 = JLCPCB_STACKUPS["JLC04161H-7628"]
    cms = coupled_microstrip_impedance_mil(10.0, 6.0, st4, freq_ghz=2.45)
    assert cms.z0_even_ohm > cms.z0_odd_ohm
    assert abs(cms.z_diff_ohm - 2.0 * cms.z0_odd_ohm) < 1e-6
    assert 80.0 <= cms.z_diff_ohm <= 105.0

    # Coupled Stripline (Cohn): Z0e > Z0o, Zdiff = 2 * Z0o
    csl = coupled_stripline_impedance_mil(6.0, 6.0, st6)
    assert csl.z0_even_ohm > csl.z0_odd_ohm
    assert 70.0 <= csl.z_diff_ohm <= 120.0


def test_electrical_length_and_lambda_over_20():
    # Quarter-wave transformer at 2.45 GHz on Er_eff=3.45 -> ~16.5 mm
    qlen = physical_length_mm_for_deg(90.0, 2.45, 3.45)
    assert 15.5 <= qlen <= 17.5
    assert abs(electrical_length_deg(qlen, 2.45, 3.45) - 90.0) < 1e-6

    pitch_mil = max_stitching_via_pitch_mil(2.45, er_eff=3.3, fraction=20.0)
    assert 115.0 <= pitch_mil <= 150.0


def test_narrow_6mil_trace_on_7628_is_severely_mismatched():
    stackup = JLCPCB_STACKUPS["JLC04161H-7628"]
    res = evaluate_impedance_mil(6.0, stackup, coplanar_gap_mil=8.0)
    assert res.z0_ohm > 65.0
    assert "ROGERS_RO4350B" in DIELECTRIC_MATERIALS


def test_stackup_source_transparency_from_epcb2():
    case1_pcb = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(case1_pcb)
    # Case 1 has LAYER_PHYS populated -> must read directly from epcb2!
    res = resolve_stackup_with_source(doc, preset_name=None)
    assert res.source == "epcb2_layer_phys"
    assert res.warning is None
    assert abs(res.stackup.er - 4.6) < 0.01
    assert abs(res.stackup.prepreg_h_mm - 0.2104) < 0.002

    # If LAYER_PHYS is empty, must explicitly emit warning instead of silent guessing!
    doc.layer_phys.clear()
    res_fallback = resolve_stackup_with_source(doc, preset_name=None)
    assert res_fallback.source == "inferred_fallback"
    assert res_fallback.warning is not None
