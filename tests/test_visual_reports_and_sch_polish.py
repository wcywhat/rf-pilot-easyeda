"""Tests for Before/After Dual-Pane SVG Visual HTML Reports & SafeEschPatcher visual polish helpers."""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2
from rf_pilot.report.subcircuit_report import (
    render_power_swap_svg_html,
    render_subcircuit_expansion_html,
)

ROOT = Path(__file__).resolve().parents[1]
RESHAPE_CASE = ROOT / "cases" / "full_board_reshape_4layer"
RESHAPE_PCB = RESHAPE_CASE / "pcb" / "PCB1.epcb2"
RESHAPE_SCH = RESHAPE_CASE / "sch" / "Schematic1" / "P1.esch2"


def test_render_subcircuit_expansion_html_dual_svg_kpis_gpio_bom_and_self_heal(tmp_path: Path) -> None:
    """Verify render_subcircuit_expansion_html produces rich dual-pane SVG HTML with KPIs, GPIO card, BOM, and self-heal timeline."""
    before_doc = parse_epcb2(RESHAPE_PCB)

    # Synthesize realistic After PCB by adding an I2C OLED header, 2 pull-ups, status LED, tracks, and GND via
    work_doc = parse_epcb2(RESHAPE_PCB)
    pp = SafeEpcb2Patcher(work_doc)
    pp.add_ic_component_pcb(
        designator="J1",
        value="OLED_096_I2C",
        package="HDR_4P",
        lcsc_id="C42391438",
        mpn="OLED_096_4P",
        x=920.0,
        y=340.0,
        pin_nets={"1": "GND", "2": "3V3", "3": "I2C_SCL", "4": "I2C_SDA"},
    )
    pp.add_passive_component_pcb(
        designator="R10",
        value="4.7k",
        package="0603",
        lcsc_id="C23162",
        mpn="0603WAF4701T5E",
        x=810.0,
        y=380.0,
        net_a="3V3",
        net_b="I2C_SDA",
    )
    pp.add_passive_component_pcb(
        designator="R11",
        value="4.7k",
        package="0603",
        lcsc_id="C23162",
        mpn="0603WAF4701T5E",
        x=810.0,
        y=310.0,
        net_a="3V3",
        net_b="I2C_SCL",
    )
    pp.add_passive_component_pcb(
        designator="LED1",
        value="Green LED",
        package="0603",
        lcsc_id="C72043",
        mpn="19-217/GHC-YR1S2/3T",
        x=720.0,
        y=260.0,
        net_a="LED_STAT",
        net_b="GND",
    )
    pp.add_line("I2C_SDA", 1, 810.0, 380.0, 920.0, 380.0, 8.0)
    pp.add_line("I2C_SCL", 2, 810.0, 310.0, 920.0, 310.0, 8.0)
    pp.add_via(880.0, 340.0, "GND", hole_diameter=12.0, via_diameter=22.0, via_type="NORMAL")
    after_epcb2 = pp.write_to_project(tmp_path / "sub_after_proj")
    after_doc = parse_epcb2(after_epcb2)

    result = {
        "ok": True,
        "status": "APPLIED",
        "output_project_dir": str(tmp_path / "sub_after_proj"),
        "esd_order_issues": 0,
        "preflight_critical_after": 0,
        "preflight_warning_after": 1,
        "actions_executed": [
            {
                "type": "add_subcircuit",
                "name": "I2C_OLED_096",
                "ok": True,
                "components_placed": [
                    {"role": "connector", "designator": "J1", "value": "OLED_096_I2C", "package": "HDR_4P", "lcsc_id": "C42391438", "part_class": "Extended Part"},
                    {"role": "resistor", "designator": "R10", "value": "4.7k", "package": "0603", "lcsc_id": "C23162", "part_class": "Basic Part"},
                    {"role": "resistor", "designator": "R11", "value": "4.7k", "package": "0603", "lcsc_id": "C23162", "part_class": "Basic Part"},
                    {"role": "led", "designator": "LED1", "value": "Green LED", "package": "0603", "lcsc_id": "C72043", "part_class": "Basic Part"},
                ],
                "routed_nets": {"I2C_SDA": True, "I2C_SCL": True, "LED_STAT": True, "3V3": True},
                "diff_pairs_routed": [],
            }
        ],
        "mcu_pin_allocations": [
            {"logical_net": "I2C_SDA", "actual_net": "I2C_SDA", "mcu": "U1", "pin": "3", "pin_name": "GPIO10", "gpio_number": 10, "mode": "idle_pin"},
            {"logical_net": "I2C_SCL", "actual_net": "I2C_SCL", "mcu": "U1", "pin": "4", "pin_name": "GPIO11", "gpio_number": 11, "mode": "idle_pin"},
            {"logical_net": "LED_STAT", "actual_net": "LED_STAT", "mcu": "U1", "pin": "9", "pin_name": "GPIO12", "gpio_number": 12, "mode": "idle_pin"},
        ],
        "self_heal_rounds": [
            {
                "round": 1,
                "critical_count": 0,
                "warning_count": 2,
                "drc_clearance": 1,
                "drc_total": 1,
                "offline_clearance_count": 1,
                "fixable_codes_seen": ["SILKSCREEN_OVERLAP_PAD", "DRC_CLEARANCE"],
                "repairs_applied": [
                    "relocated 2 silkscreen label(s)",
                    "DRC rip-up & rerouted offending net I2C_SCL at 7.5mil clearance",
                ],
                "converged": False,
            },
            {
                "round": 2,
                "critical_count": 0,
                "warning_count": 1,
                "drc_clearance": 0,
                "drc_total": 0,
                "offline_clearance_count": 0,
                "fixable_codes_seen": [],
                "repairs_applied": [],
                "converged": True,
            },
        ],
        "remaining_findings": [
            {
                "severity": "WARNING",
                "code": "I2C_PULLUPS_CHECK",
                "message": "建议确认外部 OLED 模块内部是否已内置上拉电阻以避免并联阻值过小。",
            }
        ],
        "validation": {
            "format_ok": True,
            "sch_format_errors": 0,
            "pcb_format_errors": 0,
            "erc_ran": True,
            "erc_passed": True,
            "erc_errors": 0,
            "drc_ran": True,
            "drc_passed": True,
            "drc_clearance": 0,
            "drc_total": 0,
            "offline_clearance_count": 0,
        },
    }

    html_out = render_subcircuit_expansion_html(before_doc, after_doc, result)

    # Structural validity & strictly zero <pre> raw JSON dump
    assert html_out.lstrip().startswith("<!DOCTYPE html>")
    assert "</html>" in html_out
    assert html_out.count("<svg") == 2
    assert "<pre" not in html_out.lower()
    assert "#0f172a" in html_out

    # Dual-pane labels, newly highlighted components/nets, and PROHIBIT keepout hatching
    assert "Before PCB" in html_out
    assert "After PCB" in html_out
    assert "keepoutHatch_sub_before" in html_out
    assert "keepoutHatch_sub_after" in html_out
    for token in ("J1", "R10", "R11", "LED1", "I2C_SDA", "I2C_SCL", "C42391438", "C23162", "C72043"):
        assert token in html_out

    # KPI cards, GPIO pinout & board_pins.h preview, BOM badges, self_heal timeline & remaining findings
    assert "+4 颗" in html_out
    assert "3 路" in html_out
    assert "100.0%" in html_out
    assert "0 / 1" in html_out
    assert "#define BOARD_I2C_SDA_GPIO  10" in html_out
    assert "#define BOARD_I2C_SCL_GPIO  11" in html_out
    assert "Basic Part" in html_out
    assert "Extended Part" in html_out
    assert "Round #1" in html_out
    assert "Round #2" in html_out
    assert "CONVERGED" in html_out
    assert "SILKSCREEN_OVERLAP_PAD" in html_out
    assert "I2C_PULLUPS_CHECK" in html_out


def test_render_power_swap_svg_html_ldo_to_buck_and_reverse_dcdc_to_ldo(tmp_path: Path) -> None:
    """Verify render_power_swap_svg_html for both LDO->Buck (with SW magenta/gold highlight) and Buck->LDO."""
    before_doc = parse_epcb2(RESHAPE_PCB)

    # Build realistic After PCB for LDO -> Buck swap on U2
    work_doc = parse_epcb2(RESHAPE_PCB)
    pp = SafeEpcb2Patcher(work_doc)
    old_u2 = next(c for c in work_doc.components.values() if c.designator == "U2")
    pp.delete_component_pcb(old_u2)
    pp.add_ic_component_pcb(
        designator="U2",
        value="TPS54302DDCR",
        package="SOT-23-6",
        lcsc_id="C8598",
        mpn="TPS54302DDCR",
        x=620.0,
        y=340.0,
        pin_nets={"1": "GND", "2": "U2_SW", "3": "+12V", "4": "U2_FB", "5": "U2_EN", "6": "U2_BST"},
    )
    pp.add_ic_component_pcb(
        designator="L2",
        value="10uH",
        package="IND_5040",
        lcsc_id="C167222",
        mpn="SWPA5040S100MT",
        x=810.0,
        y=340.0,
        pin_nets={"1": "U2_SW", "2": "3V3"},
    )
    pp.add_ic_component_pcb(
        designator="D1",
        value="SS34 40V 3A",
        package="SMA",
        lcsc_id="C8678",
        mpn="SS34",
        x=720.0,
        y=220.0,
        pin_nets={"1": "GND", "2": "U2_SW"},
    )
    pp.add_passive_component_pcb(
        designator="R10",
        value="45.3k",
        package="0603",
        lcsc_id="C23050",
        mpn="0603WAF4532T5E",
        x=600.0,
        y=200.0,
        net_a="3V3",
        net_b="U2_FB",
    )
    pp.add_passive_component_pcb(
        designator="R11",
        value="10k",
        package="0603",
        lcsc_id="C25804",
        mpn="0603WAF1002T5E",
        x=490.0,
        y=200.0,
        net_a="U2_FB",
        net_b="GND",
    )
    pp.add_line("U2_SW", 1, 660.0, 340.0, 740.0, 340.0, 16.0)
    pp.add_line("U2_FB", 1, 600.0, 200.0, 620.0, 320.0, 8.0)
    after_epcb2 = pp.write_to_project(tmp_path / "pwr_after_proj")
    after_doc = parse_epcb2(after_epcb2)

    result_buck = {
        "ok": True,
        "status": "APPLIED",
        "direction": "LDO->BUCK",
        "thermal_evaluation": {
            "vin_v": 12.0,
            "vout_v": 3.3,
            "i_load_a": 0.5,
            "ldo_power_loss_w": 4.35,
            "ldo_temp_rise_sot223_c": 282.8,
            "current_topology": "LDO",
            "recommended_topology": "BUCK",
            "reason": "12V -> 3.3V @ 500mA 采用 LDO 损耗 4.35W 严重过热，切换至同步 Buck 效率达 92%。",
            "candidates": [
                {
                    "part_number": "TPS54302DDCR",
                    "lcsc_id": "C8598",
                    "package": "SOT-23-6",
                    "topology": "BUCK",
                    "is_synchronous": True,
                    "part_class": "Extended Part",
                    "imax_a": 3.0,
                    "est_efficiency_pct": 92.0,
                    "est_power_loss_w": 0.144,
                    "est_temp_rise_c": 16.6,
                },
                {
                    "part_number": "MP1584EN",
                    "lcsc_id": "C14259",
                    "package": "SOIC-8",
                    "topology": "BUCK",
                    "is_synchronous": False,
                    "part_class": "Extended Part",
                    "imax_a": 3.0,
                    "est_efficiency_pct": 89.0,
                    "est_power_loss_w": 0.204,
                    "est_temp_rise_c": 17.3,
                },
            ],
        },
        "swap_plan": {
            "direction": "LDO->BUCK",
            "source_regulator": "U2",
            "source_topology": "LDO",
            "target_regulator": "TPS54302DDCR",
            "target_topology": "BUCK",
            "vin_net": "+12V",
            "vout_net": "3V3",
            "vin_v": 12.0,
            "vout_v": 3.3,
            "load_current_a": 0.5,
            "removed_components": ["U2"],
            "added_components": [
                {"role": "regulator", "designator": "U2", "value": "TPS54302DDCR", "package": "SOT-23-6", "lcsc_id": "C8598", "part_class": "Extended Part"},
                {"role": "inductor", "designator": "L2", "value": "10uH", "package": "IND_5040", "lcsc_id": "C167222", "part_class": "Basic Part"},
                {"role": "d_schottky", "designator": "D1", "value": "SS34 40V 3A", "package": "SMA", "lcsc_id": "C8678", "part_class": "Basic Part"},
                {"role": "r_fb_top", "designator": "R10", "value": "45.3k", "package": "0603", "lcsc_id": "C23050", "part_class": "Basic Part"},
                {"role": "r_fb_bot", "designator": "R11", "value": "10k", "package": "0603", "lcsc_id": "C25804", "part_class": "Basic Part"},
            ],
            "feedback_divider": {
                "vout_target_v": 3.3,
                "vref_v": 0.596,
                "r_top_label": "45.3k",
                "r_bot_label": "10k",
                "r_top_lcsc": "C23050",
                "r_top_mpn": "0603WAF4532T5E",
                "r_bot_lcsc": "C25804",
                "r_bot_mpn": "0603WAF1002T5E",
                "vout_actual_v": 3.296,
                "error_pct": 0.12,
            },
            "inductor": {
                "value": "10uH",
                "package": "IND_5040",
                "lcsc_id": "C167222",
                "mpn": "SWPA5040S100MT",
                "theoretical_uh": 8.6,
                "selected_uh": 10.0,
                "duty_cycle": 0.275,
                "peak_current_a": 0.59,
            },
            "target_spec": {
                "part_number": "TPS54302DDCR",
                "r_theta_ja_c_per_w": 115.0,
                "typical_efficiency": 0.92,
            },
        },
        "routed_nets": {"U2_SW": True, "U2_FB": True, "+12V": True, "3V3": True},
        "post_checks": {
            "dcdc_hot_loop_issues": 0,
            "dcdc_hot_loop_details": [],
            "fb_vout_actual_v": 3.296,
            "preflight_critical": 0,
            "preflight_total": 0,
        },
        "self_heal_rounds": [
            {
                "round": 1,
                "critical_count": 0,
                "warning_count": 0,
                "drc_clearance": 0,
                "drc_total": 0,
                "offline_clearance_count": 0,
                "fixable_codes_seen": [],
                "repairs_applied": [],
                "converged": True,
            }
        ],
        "remaining_findings": [],
        "validation": {
            "format_ok": True,
            "sch_format_errors": 0,
            "pcb_format_errors": 0,
            "drc_ran": True,
            "drc_passed": True,
            "drc_clearance": 0,
            "drc_total": 0,
        },
    }

    html_buck = render_power_swap_svg_html(before_doc, after_doc, result_buck)

    assert html_buck.lstrip().startswith("<!DOCTYPE html>")
    assert "</html>" in html_buck
    assert html_buck.count("<svg") == 2
    assert "<pre" not in html_buck.lower()
    assert "Before Power Island" in html_buck
    assert "After Power Island" in html_buck

    # Removed component dashed red on Left pane; SW bright magenta/gold highlight + SW (L1) badge on Right pane
    assert 'stroke="#ef4444"' in html_buck
    assert 'stroke-dasharray="5 3"' in html_buck
    assert 'stroke="#e879f9"' in html_buck
    assert 'stroke="#fbbf24"' in html_buck
    assert "SW (L1)" in html_buck
    assert "U2_SW" in html_buck

    # KPIs, Candidate Ranking, E24 Feedback Divider, Magnetics, Self-Heal timeline, Clean Findings Banner
    assert "LDO → BUCK" in html_buck
    assert "PASS (0)" in html_buck
    assert "3.296V" in html_buck
    assert "0.12%" in html_buck
    assert "TPS54302DDCR" in html_buck
    assert "MP1584EN" in html_buck
    assert "SELECTED" in html_buck
    assert "SWPA5040S100MT" in html_buck
    assert "Round #1" in html_buck
    assert "CONVERGED" in html_buck

    # Reverse direction sanity test: BUCK -> LDO (fixed voltage, no feedback divider, no thermal_evaluation passed)
    result_ldo = {
        "ok": True,
        "status": "APPLIED",
        "direction": "BUCK->LDO",
        "swap_plan": {
            "direction": "BUCK->LDO",
            "source_regulator": "U2",
            "source_topology": "BUCK",
            "target_regulator": "ME6211C33M5G",
            "target_topology": "LDO",
            "vin_net": "5V",
            "vout_net": "3V3",
            "vin_v": 5.0,
            "vout_v": 3.3,
            "load_current_a": 0.1,
            "removed_components": ["U2", "L2", "D1", "R10", "R11"],
            "added_components": [
                {"role": "regulator", "designator": "U2", "value": "ME6211C33M5G", "package": "SOT-23-5", "lcsc_id": "C82942", "part_class": "Basic Part"}
            ],
            "feedback_divider": None,
            "inductor": None,
            "target_spec": {"part_number": "ME6211C33M5G", "lcsc_id": "C82942", "package": "SOT-23-5", "topology": "LDO", "r_theta_ja_c_per_w": 200.0},
        },
        "post_checks": {"dcdc_hot_loop_issues": 0},
        "self_heal_rounds": [{"round": 1, "critical_count": 0, "warning_count": 0, "converged": True, "repairs_applied": []}],
        "remaining_findings": [],
        "validation": {"format_ok": True, "offline_clearance_count": 0},
    }
    html_ldo = render_power_swap_svg_html(after_doc, before_doc, result_ldo)
    assert html_ldo.count("<svg") == 2
    assert "<pre" not in html_ldo.lower()
    assert "BUCK → LDO" in html_ldo
    assert "Fixed 3.3V" in html_ldo
    assert "ME6211C33M5G" in html_ldo


def test_safe_esch_patcher_module_frame_and_power_rail_flags_offline(tmp_path: Path) -> None:
    """Verify add_module_frame and add_power_rail_flag emit valid RECT/TEXT/POLY/WIRE records & resolve nets offline."""
    cloned_sch = tmp_path / "P1.esch2"
    shutil.copy2(RESHAPE_SCH, cloned_sch)

    doc = parse_esch2(cloned_sch)
    orig_des = doc.all_designators()
    sp = SafeEschPatcher(doc)

    f1 = sp.add_module_frame(420.0, 480.0, 360.0, 160.0, "// I2C_OLED_096")
    f2 = sp.add_module_frame(420.0, 220.0, 420.0, 180.0, "BUCK_TPS54302")
    assert f1["title"] == "// I2C_OLED_096"
    assert f2["title"] == "// BUCK_TPS54302"
    assert f1["bbox"] == [420.0, 480.0, 780.0, 640.0]

    vcc_flag = sp.add_power_rail_flag(500.0, 560.0, "3V3", is_gnd=False)
    gnd_flag = sp.add_power_rail_flag(560.0, 560.0, "GND", is_gnd=True)
    assert len(vcc_flag["graphic_ids"]) == 1  # Horizontal T-bar
    assert len(gnd_flag["graphic_ids"]) == 3  # Inverted 3-bar GND symbol

    out_sch = sp.write_to_file(tmp_path / "P1_polished.esch2")
    raw = out_sch.read_bytes()
    assert b"\r\n" not in raw
    for ln in raw.decode("utf-8").splitlines():
        if ln.strip():
            assert ln.endswith("|")

    reloaded = parse_esch2(out_sch)
    assert orig_des <= reloaded.all_designators()

    # Check RECT + TEXT records persisted cleanly
    rect1 = reloaded.compacted_records.get(("RECT", f1["frame_id"]))
    text1 = reloaded.compacted_records.get(("TEXT", f1["title_id"]))
    text2 = reloaded.compacted_records.get(("TEXT", f2["title_id"]))
    assert rect1 is not None and rect1.data is not None
    assert rect1.data["dotX1"] == 420.0 and rect1.data["dotX2"] == 780.0
    assert text1 is not None and text1.data is not None and text1.data["value"] == "// I2C_OLED_096"
    assert text2 is not None and text2.data is not None and text2.data["value"] == "// BUCK_TPS54302"

    # Check VCC T-bar & GND 3-bar POLY records + electrical net resolution at flag origins
    vcc_bar = reloaded.compacted_records.get(("POLY", vcc_flag["graphic_ids"][0]))
    assert vcc_bar is not None and vcc_bar.data is not None
    assert vcc_bar.data["points"] == [{"x": 492.0, "y": 570.0}, {"x": 508.0, "y": 570.0}]

    gnd_widths = []
    for gid in gnd_flag["graphic_ids"]:
        rec = reloaded.compacted_records.get(("POLY", gid))
        assert rec is not None and rec.data is not None
        pts = rec.data["points"]
        gnd_widths.append(round(abs(pts[1]["x"] - pts[0]["x"]), 2))
    assert gnd_widths == [20.0, 12.0, 5.0]  # Decreasing inverted 3-bar triangle!

    assert reloaded.resolve_net_at_point(500.0, 560.0) == "3V3"
    assert reloaded.resolve_net_at_point(560.0, 560.0) == "GND"


@pytest.mark.skipif(detect_lceda_executable() is None, reason="lceda-pro not available in environment")
def test_safe_esch_patcher_frame_and_flags_live_lceda_format_validate(tmp_path: Path) -> None:
    """LIVE official EasyEDA Pro format validate on cloned full_board_reshape_4layer/P1.esch2 -> 0 errors & 0 warnings."""
    cloned_sch = tmp_path / "P1.esch2"
    shutil.copy2(RESHAPE_SCH, cloned_sch)

    doc = parse_esch2(cloned_sch)
    sp = SafeEschPatcher(doc)
    sp.add_module_frame(440.0, 480.0, 360.0, 180.0, "// I2C_OLED_096")
    sp.add_module_frame(440.0, 220.0, 400.0, 200.0, "// BUCK_TPS54302")
    sp.add_passive_component(
        designator=sp.next_designator("R"),
        value="4.7k",
        package="0603",
        lcsc_id="C23162",
        mpn="0603WAF4701T5E",
        x=560.0,
        y=560.0,
        net_a="3V3",
        net_b="I2C_SDA",
        role="resistor",
    )
    sp.add_power_rail_flag(520.0, 560.0, "3V3", is_gnd=False)
    sp.add_power_rail_flag(640.0, 520.0, "GND", is_gnd=True)

    out_sch = sp.write_to_file(tmp_path / "P1_live_validated.esch2")
    fv = LcedaCli().format_validate(out_sch)
    assert fv.ok, f"lceda-pro format validate failed: {fv.problems}"
    assert fv.error_count == 0, f"Unexpected format errors: {fv.problems}"
    assert fv.warning_count == 0, f"Unexpected format warnings: {fv.problems}"
