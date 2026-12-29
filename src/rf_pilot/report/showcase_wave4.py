"""Live-computed offline Wave-4 engineering highlights payload for Showcase (Tab 8).

Runs real deterministic Wave-4 engines inside the showcase staging directory (never mutating `cases/`):
1. Pure-Python MNA Bode simulation (Before vs After 7th-order Chebyshev / RC-LC filter + PNG asset)
   and Touchstone S-parameter resonance/detuning attribution (`simulate_circuit_bode` + `diagnose_lab_symptom`).
2. Evolvable pitfall memory (YAML + Okapi BM25 search) & custom multi-inheritance engineer profile resolution.
3. Thermal via array + RF antipad + SMD thermal relief DFM execution on an isolated Case 5 copy
   (quantifying real `Theta_JA` & `T_J` drop from `thermal_mcad.py`).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from rf_pilot.engine.circuit_sim import simulate_circuit_bode
from rf_pilot.engine.dfm_thermal_fixer import apply_dfm_and_thermal_fix
from rf_pilot.engine.lab_diagnostics import diagnose_lab_symptom
from rf_pilot.engine.pitfall_memory import manage_pitfall_memory

_DEMO_S2P_TEXT = """! Synthetic 2.4 GHz Patch Antenna S-parameter Demo (Detuned High)
# GHZ S MA R 50
2.35 0.68 -62.0 0.0 0.0 0.0 0.0 0.68 -62.0
2.40 0.64 -70.0 0.0 0.0 0.0 0.0 0.64 -70.0
2.45 0.61 -80.1 0.0 0.0 0.0 0.0 0.61 -80.1
2.50 0.56 -92.0 0.0 0.0 0.0 0.0 0.56 -92.0
2.60 0.42 -122.0 0.0 0.0 0.0 0.0 0.42 -122.0
2.70 0.25 -172.0 0.0 0.0 0.0 0.0 0.25 -172.0
2.76 0.21 139.6 0.0 0.0 0.0 0.0 0.21 139.6
2.85 0.28 81.0 0.0 0.0 0.0 0.0 0.28 81.0
2.95 0.40 51.0 0.0 0.0 0.0 0.0 0.40 51.0
"""

_DEMO_CHEBYSHEV_LC = [
    {"type": "C", "ref": "C1", "n1": "IN", "n2": "GND", "value": "330pF"},
    {"type": "L", "ref": "L1", "n1": "IN", "n2": "N1", "value": "1.2uH"},
    {"type": "C", "ref": "C2", "n1": "N1", "n2": "GND", "value": "680pF"},
    {"type": "L", "ref": "L2", "n1": "N1", "n2": "OUT", "value": "1.2uH"},
    {"type": "C", "ref": "C3", "n1": "OUT", "n2": "GND", "value": "330pF"},
]


def run_wave4_showcase_demo(cases_root: Path, out_root: Path, assets_dir: Path) -> dict[str, Any]:
    """Execute deterministic offline Wave-4 showcase demos and return compact JSON-safe payload."""
    w4_dir = out_root / "wave4_demos"
    w4_dir.mkdir(parents=True, exist_ok=True)
    assets_dir.mkdir(parents=True, exist_ok=True)

    # 1. Pure-Python MNA Bode simulation (Before vs After filter cutoff shift)
    bode_dir = w4_dir / "bode_demo"
    bode_res = simulate_circuit_bode(
        netlist=_DEMO_CHEBYSHEV_LC,
        input_net="IN",
        output_net="OUT",
        value_overrides={"C1": "220pF", "C2": "470pF", "C3": "220pF"},
        f_start_hz=1e5,
        f_stop_hz=1e8,
        num_points=201,
        source_impedance_ohm=50.0,
        load_impedance_ohm=50.0,
        use_spice="false",
        out_dir=bode_dir,
        title="5th-Order LC Low-Pass Filter: Baseline vs Retuned",
    )
    bode_png_rel = ""
    bode_png_src = bode_dir / "bode_plot.png"
    if bode_png_src.is_file():
        bode_png_dst = assets_dir / "wave4_bode_demo.png"
        bode_png_dst.write_bytes(bode_png_src.read_bytes())
        bode_png_rel = "assets/wave4_bode_demo.png"

    # 2. VNA Touchstone S-parameter lab symptom attribution
    s2p_file = w4_dir / "demo_2g4.s2p"
    s2p_file.write_text(_DEMO_S2P_TEXT, encoding="utf-8", newline="\n")
    c1_dir = cases_root / "esp32_2g4_4layer"
    lab_res = diagnose_lab_symptom(
        project_path=(c1_dir if c1_dir.is_dir() else None),
        symptom_text="2.45 GHz antenna return loss poor on VNA, resonance shifted high",
        touchstone_path=s2p_file,
        target_freq_ghz=2.45,
        out_dir=w4_dir / "lab_diag",
    )

    # 3. Pitfall memory BM25 search + custom multi-inheritance engineer profile
    pit_search = manage_pitfall_memory(action="search", query="LM321 虚地 交越死区", top_k=3)
    prof_res = manage_pitfall_memory(action="resolve_profile", profile="rf,power")
    prof_list = manage_pitfall_memory(action="list_profiles")

    # 4. Thermal via array + SMD thermal relief + polarity silkscreen on isolated Case 5 copy
    dfm_summary: dict[str, Any] = {}
    c5_dir = cases_root / "full_board_reshape_4layer"
    if c5_dir.is_dir():
        dfm_res = apply_dfm_and_thermal_fix(
            c5_dir,
            actions=["thermal_vias", "thermal_relief", "polarity_silkscreen"],
            target_designators=["U2"],
            out_dir=w4_dir / "case5_dfm_thermal",
            confirmed=True,
            run_self_heal=False,
            run_lceda_validation=False,
        )
        tv = (dfm_res.get("results") or {}).get("thermal_vias") or {}
        u2_delta = next(iter(tv.get("targets") or []), {})
        dfm_summary = {
            "applied": bool(dfm_res.get("status") == "APPLIED"),
            "vias_added": int(tv.get("total_vias_added") or 0),
            "target_ic": str(u2_delta.get("designator") or "U2"),
            "before_theta_ja": u2_delta.get("before_theta_ja", u2_delta.get("before_theta_ja_c_per_w")),
            "after_theta_ja": u2_delta.get("after_theta_ja", u2_delta.get("after_theta_ja_c_per_w")),
            "before_tj_c": u2_delta.get("before_tj_c", dfm_res.get("before_thermal_peak_tj_c")),
            "after_tj_c": u2_delta.get("after_tj_c", dfm_res.get("after_thermal_peak_tj_c")),
            "delta_tj_c": u2_delta.get("delta_tj_c", dfm_res.get("delta_peak_tj_c")),
            "relief_updated": bool(((dfm_res.get("results") or {}).get("thermal_relief") or {}).get("board_copper_rule_updated")),
            "silkscreen_added": int(((dfm_res.get("results") or {}).get("polarity_silkscreen") or {}).get("labels_added") or 0),
        }

    b_base = bode_res.get("metrics") or {}
    b_mod = bode_res.get("modified_metrics") or {}
    ts = (lab_res.get("measurements") or {}).get("touchstone") or {}
    resolved_p = prof_res.get("profile") or {}
    return {
        "bode": {
            "engine": bode_res.get("engine", "python_mna_exact"),
            "baseline_fc_mhz": round(float(b_base.get("cutoff_3db_hz") or 0.0) / 1e6, 2),
            "modified_fc_mhz": round(float(b_mod.get("cutoff_3db_hz") or 0.0) / 1e6, 2),
            "baseline_stopband_db": round(float(b_base.get("stopband_attenuation_db") or 0.0), 1),
            "bode_png_rel": bode_png_rel,
        },
        "lab_vna": {
            "f_res_ghz": ts.get("f_res_ghz"),
            "min_s11_db": ts.get("min_s11_db"),
            "s11_at_target_db": ts.get("s11_at_target_db"),
            "freq_shift_mhz": ts.get("freq_shift_mhz"),
            "top_hypothesis": (lab_res.get("hypotheses") or [{}])[0].get("title", ""),
        },
        "pitfall_and_profiles": {
            "top_bm25_hits": [
                {
                    "id": (h.get("pitfall") or h).get("id"),
                    "title": (h.get("pitfall") or h).get("title"),
                    "score": round(float(h.get("score") or 0.0), 2),
                }
                for h in (pit_search.get("results") or [])[:3]
            ],
            "profile_count": len(prof_list.get("profiles") or []),
            "composed_profile": resolved_p.get("profile_name", "rf+power"),
            "priority_categories": resolved_p.get("priority_categories") or {},
        },
        "dfm_thermal": dfm_summary,
    }
