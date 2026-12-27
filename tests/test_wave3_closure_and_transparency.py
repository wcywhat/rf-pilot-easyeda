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


def test_execute_board_reshape_auto_firmware_pinmux_sync_and_git_apply(tmp_path: Path) -> None:
    """Verify end-to-end hardware GPIO remap -> automatic git-apply `pinmux_diff.patch` via `--firmware`."""
    import json
    import re
    import subprocess
    from rf_pilot.cli import main as cli_main

    # 1. Copy Case 5 (ESP32-S3 with Octal PSRAM GPIO35 conflict on SPI_CS) without mutating cases/
    proj_copy = tmp_path / "case5_fw_loop"
    shutil.copytree(CASE5_DIR, proj_copy)
    plan = plan_board_reshape(proj_copy, output_dir=tmp_path / "plan_fw")
    gpio_item = next(
        (it for it in plan["items"] if it.get("execution_mode") == "gpio_remap" and it.get("automatable")),
        None,
    )
    assert gpio_item is not None, "Expected at least one automatable gpio_remap item on Case 5"
    g_params = gpio_item.get("params") or {}
    sig_net = str(g_params.get("signal_net") or (gpio_item.get("nets") or [""])[0])
    from_pin_name = str(g_params.get("from_pin_name") or g_params.get("from_pin") or "")
    m_num = re.search(r"(\d+)", from_pin_name)
    assert sig_net and m_num is not None, f"Unexpected gpio_remap params: {g_params}"
    from_gpio = int(m_num.group(1))

    # 2. Create a minimal git repo holding an ESP-IDF C header `pins.h` referencing that exact old GPIO
    fw_repo = tmp_path / "fw_repo"
    fw_repo.mkdir(parents=True, exist_ok=True)
    pins_h = fw_repo / "pins.h"
    orig_header = (
        "#pragma once\n"
        f"#define {sig_net.upper()}_PIN GPIO_NUM_{int(from_gpio)}\n"
        "#define KEEP_ALIVE_PIN GPIO_NUM_2\n"
    )
    pins_h.write_text(orig_header, encoding="utf-8", newline="\n")
    subprocess.run(["git", "init"], cwd=fw_repo, check=True, capture_output=True)
    subprocess.run(["git", "config", "user.email", "test@rfpilot.local"], cwd=fw_repo, check=True, capture_output=True)
    subprocess.run(["git", "config", "user.name", "RF-Pilot Test"], cwd=fw_repo, check=True, capture_output=True)
    subprocess.run(["git", "add", "pins.h"], cwd=fw_repo, check=True, capture_output=True)
    subprocess.run(["git", "commit", "-m", "initial pins.h"], cwd=fw_repo, check=True, capture_output=True)

    # 3. Execute reshape via CLI `--firmware` (and confirm original pins.h is NEVER mutated in place!)
    out_exec = tmp_path / "exec_fw_out"
    rc = cli_main(
        [
            "reshape-apply",
            str(proj_copy),
            "--plan",
            plan["plan_json_path"],
            "--approve",
            gpio_item["item_id"],
            "--confirm",
            "--firmware",
            str(pins_h),
            "--out",
            str(out_exec),
        ]
    )
    assert rc == 0
    res = json.loads((out_exec / "reshape_result.json").read_text(encoding="utf-8"))
    fw_sync = res["firmware_sync"]
    assert fw_sync is not None and fw_sync["ok"] is True
    assert fw_sync["mcu_name"] == "ESP32-S3-WROOM-1-N16R8"
    assert fw_sync["mcu_family"] == "ESP32-S3"
    assert fw_sync["valid"] is True and fw_sync["critical_count"] == 0
    assert fw_sync["changed"] is True
    assert fw_sync["applied_in_place"] is False
    assert len(fw_sync["applied_migrations"]) >= 1
    assert pins_h.read_text(encoding="utf-8") == orig_header, "Original firmware file must remain untouched"

    patch_path = Path(fw_sync["artifacts"]["patch_path"])
    assert patch_path.is_file() and patch_path.stat().st_size > 0
    assert Path(fw_sync["artifacts"]["board_pins_h_path"]).is_file()
    eco_txt = (out_exec / "ECO.md").read_text(encoding="utf-8")
    assert "firmware_sync" in eco_txt and "pinmux_diff.patch" in eco_txt

    # 4. Real `git apply --check` + `git apply` must succeed cleanly and update the macro!
    chk = subprocess.run(["git", "apply", "--check", str(patch_path)], cwd=fw_repo, capture_output=True, text=True)
    assert chk.returncode == 0, f"git apply --check failed: {chk.stderr}"
    app = subprocess.run(["git", "apply", str(patch_path)], cwd=fw_repo, capture_output=True, text=True)
    assert app.returncode == 0, f"git apply failed: {app.stderr}"
    new_header = pins_h.read_text(encoding="utf-8")
    assert f"GPIO_NUM_{int(from_gpio)}" not in new_header
    assert "#define KEEP_ALIVE_PIN GPIO_NUM_2" in new_header

    # 5. Track A P1-1 regression: overriding `to_pin` via `item_overrides` must patch firmware to the NEW pin (GPIO11), NOT stale GPIO10!
    pins_h_ov = tmp_path / "pins_ov.h"
    pins_h_ov.write_text(orig_header, encoding="utf-8", newline="\n")
    res_ov = execute_board_reshape(
        proj_copy,
        output_dir=tmp_path / "exec_fw_override",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[gpio_item["item_id"]],
        item_overrides={gpio_item["item_id"]: {"to_pin": "4"}},
        firmware_path=pins_h_ov,
    )
    assert res_ov["executed"] is True
    fw_ov = res_ov["firmware_sync"]
    assert fw_ov["ok"] is True and fw_ov["valid"] is True and fw_ov["changed"] is True
    ov_patch = Path(fw_ov["artifacts"]["patch_path"]).read_text(encoding="utf-8")
    assert "GPIO_NUM_11" in ov_patch and "GPIO_NUM_10" not in ov_patch

    # 6. Track A P2-2 regression: when 0 gpio_remap items execute, read-only validation runs with zero unwanted patch rewriting
    res_nogpio = execute_board_reshape(
        proj_copy,
        output_dir=tmp_path / "exec_fw_nogpio",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[],
        firmware_path=pins_h_ov,
    )
    assert res_nogpio["firmware_sync"]["ok"] is True
    assert res_nogpio["firmware_sync"]["changed"] is False
    assert res_nogpio["firmware_sync"]["skipped_reason"] == "no_gpio_remap_executed"
    assert res_nogpio["firmware_sync"]["artifacts"] == {}

    # 7. Missing firmware file records structured error & eco_warning cleanly (and ECO.md shows error, not `None`)
    res_missing = execute_board_reshape(
        proj_copy,
        output_dir=tmp_path / "exec_fw_missing",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[gpio_item["item_id"]],
        firmware_path=tmp_path / "does_not_exist.ioc",
    )
    assert res_missing["executed"] is True
    assert res_missing["firmware_sync"]["ok"] is False
    assert any("固件引脚同步失败" in w for w in res_missing["eco_warnings"])
    eco_miss = (tmp_path / "exec_fw_missing" / "ECO.md").read_text(encoding="utf-8")
    assert "错误原因" in eco_miss and "校验通过: `None`" not in eco_miss

    # 8. Track A R2-P1-1 & R2-P2-2 regression: PCB-only board with empty component_pin_meta + `to_pin` override
    #    + UTF-8 BOM `.ioc` must NOT falsely skip firmware sync; must fall back to PCB/datasheet diff (PA13 -> PA6)!
    stm_proj = tmp_path / "stm32_no_meta_proj"
    (stm_proj / "pcb").mkdir(parents=True, exist_ok=True)
    (stm_proj / "stm32_no_meta.eprj3").write_text(json.dumps({"name": "stm32_no_meta"}), encoding="utf-8")
    stm_epcb = stm_proj / "pcb" / "PCB_STM32.epcb2"
    stm_epcb.write_text(
        "\n".join(
            [
                '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_stm_1","version":"3.0"}|',
                '{"type":"LAYER","id":"1","ticket":1}||{"id":1,"type":"SIGNAL","name":"TopLayer","used":true}|',
                '{"type":"LAYER","id":"2","ticket":2}||{"id":2,"type":"SIGNAL","name":"BottomLayer","used":true}|',
                '{"type":"LAYER","id":"11","ticket":3}||{"id":11,"type":"BOARD_OUTLINE","name":"BoardOutline","used":true}|',
                '{"type":"POLY","id":"bo1","ticket":4}||{"layerId":11,"path":[0,0,"L",1000,0,"L",1000,1000,"L",0,1000,"L",0,0]}|',
                '{"type":"NET","id":"n1","ticket":5}||{"name":"LED_CTRL"}|',
                '{"type":"COMPONENT","id":"u1","ticket":6}||{"layerId":1,"x":400,"y":400,"rotation":0,"attrs":{"Designator":"U1","Manufacturer Part":"STM32F103C8T6","Footprint":"LQFP-48"}}|',
                '{"type":"COMPONENT","id":"r1","ticket":7}||{"layerId":1,"x":700,"y":400,"rotation":0,"attrs":{"Designator":"R1","Value":"10k","Footprint":"0603"}}|',
                '{"type":"PAD","id":"u1.34","ticket":8}||{"netName":"LED_CTRL","layerId":1,"padNumber":"34","centerX":420,"centerY":400,"shape":["RECT",20,20,0]}|',
                '{"type":"PAD","id":"u1.16","ticket":9}||{"netName":"","layerId":1,"padNumber":"16","centerX":420,"centerY":460,"shape":["RECT",20,20,0]}|',
                '{"type":"PAD","id":"r1.1","ticket":10}||{"netName":"LED_CTRL","layerId":1,"padNumber":"1","centerX":700,"centerY":400,"shape":["RECT",20,20,0]}|',
                '{"type":"LINE","id":"ln1","ticket":11}||{"netName":"LED_CTRL","layerId":1,"startX":420,"startY":400,"endX":700,"endY":400,"width":10}|',
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    bom_ioc = tmp_path / "board_bom.ioc"
    bom_ioc.write_bytes(
        "\ufeffMcu.Family=STM32F1\nMcu.Name=STM32F103C8Tx\n"
        "PA13.GPIO_Label=LED_CTRL\nPA13.Mode=Output\nPA13.Signal=GPIO_Output\n".encode("utf-8")
    )
    synth_plan = {
        "items": [
            {
                "item_id": "RSH-STM-1",
                "execution_mode": "gpio_remap",
                "automatable": True,
                "adjustable_fields": ["to_pin"],
                "title": "Remap LED_CTRL off SWDIO",
                "params": {
                    "mcu": "U1",
                    "from_pin": "34",
                    "to_pin": "15",
                    "signal_net": "LED_CTRL",
                },
            }
        ]
    }
    res_stm = execute_board_reshape(
        stm_proj,
        output_dir=tmp_path / "exec_stm_fallback",
        plan_dict=synth_plan,
        confirmed=True,
        approved_item_ids=["RSH-STM-1"],
        item_overrides={"RSH-STM-1": {"to_pin": "16"}},
        firmware_path=bom_ioc,
    )
    assert res_stm["executed"] is True
    fw_stm = res_stm["firmware_sync"]
    assert fw_stm["ok"] is True and fw_stm["valid"] is True and fw_stm["changed"] is True
    assert fw_stm["gpio_remaps_applied"] == 1
    assert fw_stm.get("skipped_reason") is None
    assert fw_stm["mcu_name"] == "STM32F103C8Tx"
    stm_patch = Path(fw_stm["artifacts"]["patch_path"]).read_text(encoding="utf-8")
    assert "-PA13.Signal=GPIO_Output" in stm_patch and "+PA6.Signal=GPIO_Output" in stm_patch


def test_logical_mcu_pin_extractor_edge_cases() -> None:
    """Track A P1-3 & R2-P2-1 regression: Rockchip _u/_d, STM32/ESP32 priority, and SPI/QSPI IO<N> exclusion."""
    from rf_pilot.engine.reshape_executor import _extract_logical_pin_token

    assert _extract_logical_pin_token("GPIO1_B2_u") == "GPIO1_B2"
    assert _extract_logical_pin_token("GPIO1_B2_d/I2C3_SCL_M0") == "GPIO1_B2"
    assert _extract_logical_pin_token("PB10_I2C2_SCL") == "PB10"
    assert _extract_logical_pin_token("PA9_USART1_TX") == "PA9"
    assert _extract_logical_pin_token("GPIO35_FSPID") == "GPIO35"
    assert _extract_logical_pin_token("IO35_FSPID") == "GPIO35"
    assert _extract_logical_pin_token("FSPID/IO35") == "GPIO35"
    assert _extract_logical_pin_token("IO35") == "GPIO35"
    assert _extract_logical_pin_token("QSPI-IO2/PA7") == "PA7"
    assert _extract_logical_pin_token("SPI_IO0/GPIO12") == "GPIO12"
    assert _extract_logical_pin_token("QSPI_IO2/GPIO35") == "GPIO35"
    assert _extract_logical_pin_token("FSPID_IO0/IO35") == "GPIO35"
    assert _extract_logical_pin_token("QSPI_BK1_IO0") == ""
    assert _extract_logical_pin_token("28") == ""
