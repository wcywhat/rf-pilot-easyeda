"""Wave-3 Phase-2 Round-1 tests: Wave-2 -> reshape_planner bridge, model transparency & verified parts catalog."""

from __future__ import annotations

import shutil
from pathlib import Path

from rf_pilot.data.verified_parts import (
    audit_parts_catalog_integrity,
    get_verified_ic_xref_catalog,
    get_verified_passive_catalog,
    get_verified_pdn_decap_catalog,
    lookup_verified_part,
)
from rf_pilot.engine.ir_drop import analyze_board_ir_drop
from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance
from rf_pilot.engine.preflight import PreflightFinding, PreflightReport
from rf_pilot.engine.reshape_planner import execute_board_reshape, plan_board_reshape
from rf_pilot.engine.thermal_mcad import run_thermal_mcad_audit
from rf_pilot.engine.wave2_reshape_bridge import build_wave2_reshape_items
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def test_verified_parts_registry_cross_module_lookup_and_integrity() -> None:
    """All embedded part catalogs stay mutually consistent with zero drift."""
    assert audit_parts_catalog_integrity() == []
    assert len(get_verified_passive_catalog()) >= 65
    assert len(get_verified_pdn_decap_catalog()) >= 12
    assert len(get_verified_ic_xref_catalog()) >= 40
    assert lookup_verified_part("C96446")["package"] == "0603"
    assert lookup_verified_part("C29823")["value"] == "470nF"
    assert lookup_verified_part("C6186")["mpn"] == "AMS1117-3.3"
    assert lookup_verified_part("NONEXISTENT") is None


def test_physics_reports_expose_measured_vs_assumed_model_transparency() -> None:
    """PDN, Thermal/MCAD, and IR-Drop reports must explicitly separate measured geometry from assumed params."""
    doc = parse_epcb2(find_epcb2_files(CASE5_DIR)[0])

    # 1. PDN transparency
    pdn = analyze_pdn_impedance(doc, num_points=64)
    mt_pdn = pdn["model_transparency"]
    assert mt_pdn["measured_geometry"]["copper_layer_count"] == 4
    assert "vdd_source" in mt_pdn["assumed_parameters"]
    assert "transient_source" in mt_pdn["assumed_parameters"]
    assert len(mt_pdn["override_hints"]) >= 2

    # 2. Thermal/MCAD transparency
    thm = run_thermal_mcad_audit(doc).to_dict()
    mt_thm = thm["model_transparency"]
    assert mt_thm["measured_geometry"]["power_ics_evaluated"] >= 1
    assert "U2" in mt_thm["measured_geometry"]["outer_cu_areas_mm2"]
    assert mt_thm["assumed_parameters"]["convection_model"] == "natural_convection_still_air_analytical"
    assert mt_thm["assumed_parameters"]["heuristic_load_ic_count"] >= 1

    # User override reflects accurately in transparency counters
    thm_ov = run_thermal_mcad_audit(doc, rail_load_overrides_ma={"3V3": 200.0}).to_dict()
    assert thm_ov["model_transparency"]["assumed_parameters"]["user_override_load_ic_count"] >= 1

    # 3. IR-Drop transparency
    ird = analyze_board_ir_drop(doc).to_dict()
    mt_ird = ird["model_transparency"]
    assert mt_ird["measured_geometry"]["rails_analyzed"] >= 1
    assert "model_boundary" in mt_ird["assumed_parameters"]
    assert len(mt_ird["override_hints"]) >= 2


def test_wave2_reshape_bridge_converts_mlcc_adc_thermal_and_pdn_into_proposals(tmp_path: Path) -> None:
    """Verify Wave-2 findings emit actionable proposals in `plan_board_reshape` and execute cleanly."""
    case_copy = tmp_path / "case5_w2"
    shutil.copytree(CASE5_DIR, case_copy)
    plan = plan_board_reshape(case_copy, output_dir=tmp_path / "plan_out")
    items = plan["items"]

    # Case 5 emits MLCC_DC_BIAS_DERATING_CRITICAL, THERMAL_RUNAWAY_RISK, and failing 3V3 PDN
    mlcc_items = [it for it in items if "MLCC_DC_BIAS_DERATING_CRITICAL" in (it.get("finding_codes") or [])]
    thm_items = [it for it in items if "THERMAL_RUNAWAY_RISK" in (it.get("finding_codes") or [])]
    pdn_items = [it for it in items if "PDN_TARGET_IMPEDANCE_EXCEEDED" in (it.get("finding_codes") or [])]
    assert len(mlcc_items) >= 1
    assert len(thm_items) >= 1
    assert thm_items[0]["params"].get("recommended_tool") == "plan_power_topology_swap"
    assert len(pdn_items) >= 1
    assert pdn_items[0]["params"].get("recommended_additions")

    # Synthetic ADC divider over-range finding must produce an executable P0_CRITICAL E24 bom_3way_sync proposal!
    doc = parse_epcb2(find_epcb2_files(case_copy)[0])
    fake_pf = PreflightReport(
        project_name="synth_adc",
        has_embedded_symbol_pins=True,
        total_nets_checked=5,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="ANALOG_ADC_FRONTEND_LOGIC_ERROR",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="sch_semantic",
                message="ADC 采样分压超量程",
                designators=["U1", "R1", "R2"],
                net_name="ADC_VIN_SENSE",
                metrics={
                    "sub_rule": "adc_divider_overrange",
                    "v_source": 12.0,
                    "r_top_ohm": 10000.0,
                    "r_bot_ohm": 10000.0,
                    "v_adc_calculated": 6.0,
                    "v_ref_limit": 3.3,
                    "recommended_r_top_ohm": 47000.0,
                    "recommended_r_bot_ohm": 10000.0,
                    "recommended_v_adc": 2.105,
                },
            )
        ],
    )
    w2_items, w2_prot = build_wave2_reshape_items(doc, fake_pf, set(), include_pdn_bridge=False)
    assert len(w2_items) == 1
    adc_it = w2_items[0]
    assert adc_it["tier"] == "P0_CRITICAL"
    assert adc_it["execution_mode"] == "bom_3way_sync"
    assert adc_it["automatable"] is True
    assert adc_it["params"]["designator"] == "R1"
    assert adc_it["params"]["value"] == "47kΩ"
    assert adc_it["params"]["lcsc_id"].startswith("C")
    assert "R1" in w2_prot and "R2" in w2_prot

    # Execute that synthetic ADC E24 bom_3way_sync proposal end-to-end on isolated Case 5 copy
    plan_custom = dict(plan)
    adc_it_exec = dict(adc_it, item_id="RSH-ADC-1")
    plan_custom["items"] = [adc_it_exec]
    exec_res = execute_board_reshape(
        case_copy,
        output_dir=tmp_path / "exec_adc_out",
        plan_dict=plan_custom,
        confirmed=True,
        approved_item_ids=["RSH-ADC-1"],
        validate_erc_drc=False,
    )
    assert exec_res["executed"] is True
    patched_doc = parse_epcb2(find_epcb2_files(Path(exec_res["patched_project_dir"]))[0])
    r1_comp = next(c for c in patched_doc.components.values() if (c.designator or "").upper() == "R1")
    assert r1_comp.attrs.get("Value") == "47kΩ"
    assert r1_comp.attrs.get("Supplier Part") == adc_it["params"]["lcsc_id"]


def test_red_team_wave3_parts_mlcc_adc_goals_and_transparency_regressions(tmp_path: Path) -> None:
    """Lock down all Red-Team P0/P1 fixes for catalog collisions, ADC/MLCC sync, goals ordering & transparency."""
    import pytest

    # P0-1: C23182 (47Ω) vs C23196 (51kΩ), C51118 (Extended Part), C14259 (MP1584EN SOIC-8-EP)
    p47 = lookup_verified_part("C23182")
    p51k = lookup_verified_part("C23196")
    p2112 = lookup_verified_part("C51118")
    p1584 = lookup_verified_part("C14259")
    assert p47 is not None and "47" in str(p47.get("value")) and "51" not in str(p47.get("mpn"))
    assert p51k is not None and "5102" in str(p51k.get("mpn"))
    assert p2112 is not None and p2112.get("part_class") == "Extended Part"
    assert p1584 is not None and p1584.get("package") == "SOIC-8-EP"

    # P0-2: Missing offline Basic Part for 0402 39kΩ must emit MANUAL_REVIEW, never blank-LCSC bom_3way_sync
    case_copy = tmp_path / "case5_rt"
    shutil.copytree(CASE5_DIR, case_copy)
    doc = parse_epcb2(find_epcb2_files(case_copy)[0])
    # Give R1 an 0402 footprint in memory so 39kΩ is absent from 0402 offline catalog
    r1_orig = next(c for c in doc.components.values() if (c.designator or "").upper() == "R1")
    r1_orig.attrs["Supplier Footprint"] = "0402"
    pf_39k = PreflightReport(
        project_name="synth_39k",
        has_embedded_symbol_pins=True,
        total_nets_checked=5,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="ANALOG_ADC_FRONTEND_LOGIC_ERROR",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="sch_semantic",
                message="ADC 采样分压超量程",
                designators=["U1", "R1", "R2"],
                net_name="ADC_VIN",
                metrics={
                    "sub_rule": "adc_divider_overrange",
                    "r_top_ohm": 10000.0,
                    "r_bot_ohm": 10000.0,
                    "v_adc_calculated": 6.0,
                    "v_ref_limit": 3.3,
                    "recommended_r_top_ohm": 39000.0,
                    "recommended_r_bot_ohm": 10000.0,
                    "recommended_v_adc": 2.45,
                },
            )
        ],
    )
    items_39k, _ = build_wave2_reshape_items(doc, pf_39k, set(), include_pdn_bridge=False)
    assert len(items_39k) == 1
    assert items_39k[0]["tier"] == "MANUAL_REVIEW"
    assert items_39k[0]["automatable"] is False
    assert items_39k[0]["execution_mode"] == "manual_only"

    # P0-2 executor defense-in-depth: refuse changing Value without a matching lcsc_id when old Supplier Part exists
    plan_base = plan_board_reshape(case_copy, output_dir=tmp_path / "plan_rt")
    bad_sync_plan = dict(plan_base)
    bad_sync_plan["items"] = [
        {
            "item_id": "RSH-BAD-SYNC",
            "tier": "P0_CRITICAL",
            "domain": "bom_rlc",
            "title": "bad sync without lcsc",
            "plain_summary": "test",
            "finding_codes": ["ANALOG_ADC_FRONTEND_LOGIC_ERROR"],
            "designators": ["R1"],
            "nets": ["ADC_VIN"],
            "automatable": True,
            "selected_by_default": True,
            "execution_mode": "bom_3way_sync",
            "params": {"designator": "R1", "value": "39kΩ", "lcsc_id": ""},
        }
    ]
    exec_bad = execute_board_reshape(
        case_copy,
        output_dir=tmp_path / "exec_bad",
        plan_dict=bad_sync_plan,
        confirmed=True,
        approved_item_ids=["RSH-BAD-SYNC"],
        validate_erc_drc=False,
    )
    assert any(s.get("reason") == "value_change_requires_matching_lcsc_id" for s in exec_bad.get("skipped_items") or [])

    # B-P1-3: Component WITHOUT existing LCSC Supplier Part must NOT trigger str(None) -> "None" false refusal
    lcsc_less_plan = dict(plan_base)
    lcsc_less_plan["items"] = [
        {
            "item_id": "RSH-NO-LCSC-OK",
            "tier": "P1_RECOMMENDED",
            "domain": "bom_rlc",
            "title": "update LCSC-less component value",
            "plain_summary": "test",
            "finding_codes": ["TEST_VALUE_UPDATE"],
            "designators": ["U1"],
            "nets": [],
            "automatable": True,
            "selected_by_default": True,
            "execution_mode": "bom_3way_sync",
            "params": {"designator": "U1", "value": "ESP32-S3-CUSTOM", "lcsc_id": ""},
        }
    ]
    exec_ok_nolcsc = execute_board_reshape(
        case_copy,
        output_dir=tmp_path / "exec_ok_nolcsc",
        plan_dict=lcsc_less_plan,
        confirmed=True,
        approved_item_ids=["RSH-NO-LCSC-OK"],
        validate_erc_drc=False,
    )
    assert not any(s.get("reason") == "value_change_requires_matching_lcsc_id" for s in exec_ok_nolcsc.get("skipped_items") or [])

    # P0-3: MLCC DC-bias same_pkg_rec must carry value, manufacturer, package & disclose nominal change
    c4_orig = next(c for c in doc.components.values() if (c.designator or "").upper() == "C4")
    c4_orig.attrs["Value"] = "10uF"
    pf_mlcc = PreflightReport(
        project_name="synth_mlcc",
        has_embedded_symbol_pins=True,
        total_nets_checked=5,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="MLCC_DC_BIAS_DERATING_CRITICAL",
                severity="WARNING",
                confidence="CONFIRMED",
                category="supply_chain",
                message="C4 12V 偏压降容",
                designators=["C4"],
                net_name="+12V",
                metrics={
                    "rail_voltage_v": 12.0,
                    "worst_cap_designator": "C4",
                    "worst_cap_package": "0805",
                    "worst_cap_c_eff_uf": 2.1,
                    "worst_cap_loss_pct": 79.0,
                    "recommended_replacements": [
                        {
                            "lcsc_id": "C45783",
                            "mpn": "CL21A226MAQNNNE",
                            "package": "0805",
                            "nominal_uf": 22.0,
                            "voltage_rating": "25V",
                            "part_class": "Basic Part",
                        }
                    ],
                },
            )
        ],
    )
    mlcc_items, _ = build_wave2_reshape_items(doc, pf_mlcc, set(), include_pdn_bridge=False)
    assert len(mlcc_items) == 1
    assert mlcc_items[0]["params"]["value"] == "22uF"
    assert mlcc_items[0]["params"]["package"] == "0805"
    assert mlcc_items[0]["params"]["manufacturer"]
    assert "10uF → 22uF" in mlcc_items[0]["title"]

    # P1-6: goals=["cost_down"] still propagates Wave-2 MLCC protections; goals=["power_upgrade"] includes PDN bridge
    plan_cd = plan_board_reshape(case_copy, goals=["cost_down"])
    assert not any("C4" in (it.get("designators") or []) and it.get("domain") == "cost_down" for it in plan_cd["items"])
    plan_pw = plan_board_reshape(case_copy, goals=["power_upgrade"])
    assert any("PDN_TARGET_IMPEDANCE_EXCEEDED" in (it.get("finding_codes") or []) for it in plan_pw["items"])

    # P1-7: Unchanged ADC divider finding must NOT mark covered_keys
    cov: set[tuple[str, str, str]] = set()
    pf_unch = PreflightReport(
        project_name="synth_unch",
        has_embedded_symbol_pins=True,
        total_nets_checked=5,
        unrouted_net_count=0,
        power_decoupling_issue_count=0,
        crystal_issue_count=0,
        boot_interface_issue_count=0,
        module_keepout_issue_count=0,
        findings=[
            PreflightFinding(
                code="ANALOG_ADC_FRONTEND_LOGIC_ERROR",
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="sch_semantic",
                message="unchanged",
                designators=["U1", "R1", "R2"],
                net_name="ADC_VIN",
                metrics={
                    "sub_rule": "adc_divider_overrange",
                    "r_top_ohm": 10000.0,
                    "r_bot_ohm": 10000.0,
                    "recommended_r_top_ohm": 10000.0,
                    "recommended_r_bot_ohm": 10000.0,
                },
            )
        ],
    )
    unch_items, _ = build_wave2_reshape_items(doc, pf_unch, cov, include_pdn_bridge=False)
    assert unch_items == [] and cov == set()

    # P1-10: Missing LAYER_PHYS (Case 2) must place fallback stackup/thickness under assumed_parameters, NOT measured_geometry
    case2_doc = parse_epcb2(find_epcb2_files(REPO_ROOT / "cases" / "lora_subg_split_gnd")[0])
    pdn_c2 = analyze_pdn_impedance(case2_doc, num_points=64)
    assert "stackup_name" not in pdn_c2["model_transparency"]["measured_geometry"]
    assert "h_plane_mm" not in pdn_c2["model_transparency"]["measured_geometry"]
    assert "fallback_stackup_name" in pdn_c2["model_transparency"]["assumed_parameters"]
    ir_c2 = analyze_board_ir_drop(case2_doc).to_dict()
    assert "board_thickness_mm" not in ir_c2["model_transparency"]["measured_geometry"]
    assert "fallback_board_thickness_mm" in ir_c2["model_transparency"]["assumed_parameters"]
    assert pytest.approx(ir_c2["model_transparency"]["assumed_parameters"]["default_outer_copper_um"]) == 35.0
