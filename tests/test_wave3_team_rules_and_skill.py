"""Wave-3 unit tests for `rfpilot.rules.yaml` (`team_rules.py`) and slimmed `SKILL.md` + `references/`."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from rf_pilot.engine.constraints import extract_board_constraints
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.team_rules import (
    RULE_FAB_PROCESS,
    RULE_FORBIDDEN_PACKAGE,
    RULE_FORBIDDEN_PART,
    RULE_SILKSCREEN_TOO_SMALL,
    RULE_THERMAL_LIMIT,
    TeamRulesValidationError,
    discover_team_rules,
    is_part_forbidden,
    is_part_preferred,
    load_team_rules,
    parse_yaml_text,
    validate_team_rules_dict,
)
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.tool_registry import TOOL_REGISTRY


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _make_min_pcb(tmp_dir: Path, extra_lines: list[str] | None = None) -> Path:
    proj = tmp_dir / "board"
    pcb_dir = proj / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_tr_1","version":"3.0"}|',
        '{"type":"LAYER","id":"1","ticket":1}||{"id":1,"type":"SIGNAL","name":"TopLayer","used":true}|',
        '{"type":"LAYER","id":"2","ticket":2}||{"id":2,"type":"SIGNAL","name":"BottomLayer","used":true}|',
        '{"type":"LAYER","id":"11","ticket":3}||{"id":11,"type":"BOARD_OUTLINE","name":"BoardOutline","used":true}|',
        '{"type":"POLY","id":"bo1","ticket":4}||{"layerId":11,"path":[0,0,"L",1000,0,"L",1000,800,"L",0,800,"L",0,0]}|',
        '{"type":"NET","id":"n_gnd","ticket":5}||{"name":"GND"}|',
        '{"type":"NET","id":"n_3v3","ticket":6}||{"name":"3V3"}|',
    ]
    if extra_lines:
        lines.extend(extra_lines)
    epcb2 = pcb_dir / "PCB1.epcb2"
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    (proj / "board.eprj3").write_text(json.dumps({"name": "board"}), encoding="utf-8")
    return epcb2


def test_example_yaml_template_parses_and_validates_offline() -> None:
    """`rfpilot.rules.example.yaml` must parse cleanly with pure-Python YAML parser & validate."""
    example_path = REPO_ROOT / "rfpilot.rules.example.yaml"
    assert example_path.is_file()
    cfg = load_team_rules(example_path)
    assert cfg.schema_version == 1
    assert "0201" in cfg.forbidden_packages
    assert cfg.fab_process_limits.default_fab == "JLCPCB"
    assert cfg.fab_process_limits.min_trace_mil == pytest.approx(5.0)
    assert cfg.silkscreen.min_font_size_mil == pytest.approx(30.0)
    assert cfg.thermal.max_tj_warn_c == pytest.approx(95.0)
    assert cfg.thermal.max_tj_critical_c == pytest.approx(115.0)
    assert is_part_preferred("C14663", "", cfg) is True
    assert is_part_forbidden("C999999", "", cfg) is True
    assert is_part_forbidden("C14663", "", cfg) is False

    # Inline lists & JSON-like YAML also parse cleanly
    inline_dict = parse_yaml_text(
        'schema_version: 1\nforbidden_packages: ["0201", "BGA"]\nfab_process_limits:\n  min_trace_mil: 6.5\n'
    )
    cfg2 = validate_team_rules_dict(inline_dict)
    assert cfg2.forbidden_packages == ("0201", "BGA")
    assert cfg2.fab_process_limits.min_trace_mil == pytest.approx(6.5)


def test_team_rules_schema_validation_rejects_malformed_configs() -> None:
    """Unknown keys, bad numeric ranges, tabs, and warn>=critical must raise TeamRulesValidationError."""
    with pytest.raises(TeamRulesValidationError, match="Unknown top-level"):
        validate_team_rules_dict({"schema_version": 1, "unknown_knob": True})

    with pytest.raises(TeamRulesValidationError, match="strictly less"):
        validate_team_rules_dict({"thermal": {"max_tj_warn_c": 120.0, "max_tj_critical_c": 110.0}})

    with pytest.raises(TeamRulesValidationError, match="> 0"):
        validate_team_rules_dict({"fab_process_limits": {"min_trace_mil": -1.0}})

    with pytest.raises(TeamRulesValidationError, match="Tabs"):
        parse_yaml_text("schema_version: 1\n\tteam_name: bad\n")


def test_team_rules_auto_discovery_constraints_and_preflight_positive_vs_clean(tmp_path: Path) -> None:
    """Verify auto-discovery, BoardConstraintSet tightening (never loosening), and all 5 team rules."""
    # 1. Violating board triggers forbidden pkg (0201), blacklisted part, fab trace/drill/annular/edge, small silkscreen
    bad_lines = [
        # 0201 component + blacklisted part
        '{"type":"COMPONENT","id":"c_bad","ticket":10}||{"layerId":1,"x":200,"y":200,"rotation":0}|',
        '{"type":"ATTR","id":"a1","ticket":11}||{"parentId":"c_bad","key":"Designator","value":"R1","valueVisible":true,"x":200,"y":220,"fontSize":18,"strokeWidth":3}|',
        '{"type":"ATTR","id":"a2","ticket":12}||{"parentId":"c_bad","key":"Supplier Footprint","value":"R0201"}|',
        '{"type":"ATTR","id":"a3","ticket":13}||{"parentId":"c_bad","key":"Supplier Part","value":"C999999"}|',
        '{"type":"ATTR","id":"a4","ticket":14}||{"parentId":"c_bad","key":"Manufacturer Part","value":"BANNED-PART-X"}|',
        # Thin 3.5 mil trace + edge-hugging trace (4 mil from x=0)
        '{"type":"LINE","id":"l_thin","ticket":15}||{"netName":"3V3","layerId":1,"startX":200,"startY":200,"endX":400,"endY":200,"width":3.5}|',
        '{"type":"LINE","id":"l_edge","ticket":16}||{"netName":"3V3","layerId":1,"startX":4,"startY":200,"endX":4,"endY":400,"width":8.0}|',
        # Undersized via drill (8 mil) and tight annular ring (10-8)/2 = 1 mil
        '{"type":"VIA","id":"v_small","ticket":17}||{"netName":"GND","centerX":500,"centerY":500,"holeDiameter":8.0,"viaDiameter":10.0,"viaType":"NORMAL"}|',
    ]
    bad_pcb = _make_min_pcb(tmp_path / "violating", bad_lines)
    rules_file = bad_pcb.parent.parent / "rfpilot.rules.yaml"
    shutil.copy2(REPO_ROOT / "rfpilot.rules.example.yaml", rules_file)

    # Auto-discovery finds rfpilot.rules.yaml in project root
    assert discover_team_rules(bad_pcb) == rules_file

    doc_bad = parse_epcb2(bad_pcb)
    # BoardConstraintSet auto-loads team rules and TIGHTENS clearance/trace/drill floors
    cset = extract_board_constraints(doc_bad, min_clearance_mil=4.0, via_hole_mil=10.0)
    assert cset.team_rules_path == str(rules_file)
    assert cset.min_clearance_mil >= 5.0  # tightened from 4.0 up to fab min_space_mil=5.0
    assert cset.min_via_drill_mil >= 11.8  # tightened from 10.0 up to 11.8
    assert "0201" in cset.forbidden_packages

    # Physical floor must NOT be relaxed if team rule has smaller space than caller's 8.0 mil
    cset_strict = extract_board_constraints(doc_bad, min_clearance_mil=8.0)
    assert cset_strict.min_clearance_mil == pytest.approx(8.0)

    # Preflight audit detects all 4 geometric/BOM team violations
    pf_bad = run_preflight_audit(doc_bad)
    assert pf_bad.team_rules_applied == str(rules_file)
    bad_codes = {f.code for f in pf_bad.findings}
    assert RULE_FORBIDDEN_PACKAGE in bad_codes
    assert RULE_FORBIDDEN_PART in bad_codes
    assert RULE_FAB_PROCESS in bad_codes
    assert RULE_SILKSCREEN_TOO_SMALL in bad_codes
    assert pf_bad.team_rule_issue_count >= 5

    # Thermal team rule triggers on Case 5 (U2 AMS1117 Tj ~ 121C) when team sets strict max_tj_critical_c=110C
    case5_doc = parse_epcb2(find_epcb2_files(CASE5_DIR)[0])
    pf_thm = run_preflight_audit(
        case5_doc,
        team_rules={"schema_version": 1, "thermal": {"max_tj_warn_c": 85.0, "max_tj_critical_c": 110.0, "max_temp_rise_c": 60.0}},
    )
    assert any(f.code == RULE_THERMAL_LIMIT and f.severity == "CRITICAL" for f in pf_thm.findings)

    # 2. Clean compliant board produces ZERO team-rule findings
    clean_lines = [
        '{"type":"COMPONENT","id":"c_ok","ticket":10}||{"layerId":1,"x":400,"y":400,"rotation":0}|',
        '{"type":"ATTR","id":"a1","ticket":11}||{"parentId":"c_ok","key":"Designator","value":"R1","valueVisible":true,"x":400,"y":430,"fontSize":40,"strokeWidth":6}|',
        '{"type":"ATTR","id":"a2","ticket":12}||{"parentId":"c_ok","key":"Supplier Footprint","value":"R0603"}|',
        '{"type":"ATTR","id":"a3","ticket":13}||{"parentId":"c_ok","key":"Supplier Part","value":"C25804"}|',
        '{"type":"LINE","id":"l_ok","ticket":15}||{"netName":"3V3","layerId":1,"startX":300,"startY":400,"endX":600,"endY":400,"width":12.0}|',
        '{"type":"VIA","id":"v_ok","ticket":17}||{"netName":"GND","centerX":500,"centerY":500,"holeDiameter":12.0,"viaDiameter":24.0,"viaType":"NORMAL"}|',
    ]
    clean_pcb = _make_min_pcb(tmp_path / "clean", clean_lines)
    shutil.copy2(REPO_ROOT / "rfpilot.rules.example.yaml", clean_pcb.parent.parent / "rfpilot.rules.yaml")
    pf_clean = run_preflight_audit(parse_epcb2(clean_pcb))
    assert pf_clean.team_rule_issue_count == 0


def test_slimmed_skill_md_and_modular_references_integrity() -> None:
    """Verify root `SKILL.md` is lean (<140 lines) and `references/` covers all 38 tools cleanly."""
    skill_path = REPO_ROOT / "SKILL.md"
    skill_txt = skill_path.read_text(encoding="utf-8")
    skill_lines = skill_txt.splitlines()

    # Lean front-loaded skill (drastically lower initial token footprint)
    assert skill_txt.startswith("---\n"), "SKILL.md must have YAML frontmatter"
    assert len(skill_lines) <= 140, f"SKILL.md too long ({len(skill_lines)} lines > 140)"
    assert len(skill_txt.encode("utf-8")) <= 9000, f"SKILL.md byte size too large ({len(skill_txt.encode('utf-8'))})"
    assert "JLCEDA" not in skill_txt, "English SKILL.md must use 'EasyEDA', never 'JLCEDA'"

    # Progressive references must exist and be linked from SKILL.md
    for rel in ("references/tools_catalog.md", "references/rules_and_physics.md", "references/workflows.md"):
        assert rel in skill_txt, f"SKILL.md missing link to {rel}"
        ref_p = REPO_ROOT / rel
        assert ref_p.is_file(), f"Missing reference file: {rel}"
        ref_txt = ref_p.read_text(encoding="utf-8")
        assert "JLCEDA" not in ref_txt, f"{rel} must use 'EasyEDA', never 'JLCEDA'"

    # Every single one of the 38 tools in TOOL_REGISTRY must be documented in references/tools_catalog.md
    catalog_txt = (REPO_ROOT / "references" / "tools_catalog.md").read_text(encoding="utf-8")
    missing_tools = [spec.name for spec in TOOL_REGISTRY if f"`{spec.name}`" not in catalog_txt]
    assert missing_tools == [], f"Tools missing from references/tools_catalog.md: {missing_tools}"


def test_red_team_wave3_team_rules_yaml_matching_constraints_and_cost_down_regressions(tmp_path: Path) -> None:
    """Lock down Red-Team P1-1..P1-5 & P2-5 fixes on YAML edge cases, BGA matching, min_space & non-relaxing constraints."""
    from rf_pilot.engine.cost_down import analyze_cost_down_basic_bom
    from rf_pilot.engine.team_rules import _package_matches_forbidden, _part_matches_pattern

    # P1-1: UTF-8 BOM, scientific float (5e0), negative industrial ambient_c, inline YAML mapping, escaped quotes
    bom_yaml = (
        '\ufeffschema_version: 1\n'
        'team_name: "Lab \\"RF\\" Unit"\n'
        'fab_process_limits: { default_fab: JLCPCB, min_trace_mil: 5e0, min_space_mil: 6.0 }\n'
        'thermal: { ambient_c: -20, max_tj_warn_c: 90, max_tj_critical_c: 115, max_temp_rise_c: 65 }\n'
    )
    bom_path = tmp_path / "bom_rules.yaml"
    bom_path.write_text(bom_yaml, encoding="utf-8")
    cfg_bom = load_team_rules(bom_path)
    assert cfg_bom.team_name == 'Lab "RF" Unit'
    assert cfg_bom.fab_process_limits.min_trace_mil == pytest.approx(5.0)
    assert cfg_bom.thermal.ambient_c == pytest.approx(-20.0)

    # P1-1 & P2-5 & Round-2 B-P1-2/4/5/6: Reject NaN/+.inf/-.inf, duplicate keys (YAML+JSON), trailing list junk, unquoted 0201 preservation
    with pytest.raises(TeamRulesValidationError, match="finite"):
        validate_team_rules_dict({"fab_process_limits": {"min_trace_mil": float("nan")}})
    with pytest.raises(TeamRulesValidationError, match="finite"):
        validate_team_rules_dict(parse_yaml_text("schema_version: 1\nfab_process_limits:\n  min_trace_mil: +.inf\n"))
    with pytest.raises(TeamRulesValidationError, match="finite"):
        validate_team_rules_dict(parse_yaml_text("schema_version: 1\nfab_process_limits:\n  min_trace_mil: -.inf\n"))
    with pytest.raises(TeamRulesValidationError, match="Duplicate key"):
        parse_yaml_text("schema_version: 1\nteam_name: A\nteam_name: B\n")
    with pytest.raises(TeamRulesValidationError, match="Duplicate key"):
        parse_yaml_text('{"schema_version": 1, "team_name": "A", "team_name": "B"}')
    with pytest.raises(TeamRulesValidationError, match="trailing"):
        parse_yaml_text('schema_version: 1\nteam_name: "foo" bar\n')
    with pytest.raises(TeamRulesValidationError, match="trailing"):
        parse_yaml_text("schema_version: 1\nforbidden_packages: [0201] [01005]\n")
    with pytest.raises(TeamRulesValidationError, match="string"):
        validate_team_rules_dict({"schema_version": 1, "team_name": True})
    with pytest.raises(TeamRulesValidationError, match="non-empty"):
        validate_team_rules_dict({"schema_version": 1, "fab_process_limits": {"default_fab": ""}})
    unquoted_cfg = validate_team_rules_dict(parse_yaml_text("schema_version: 1\nforbidden_packages: [0201, 01005]\n"))
    assert unquoted_cfg.forbidden_packages == ("0201", "01005")
    assert _package_matches_forbidden("C0201", unquoted_cfg.forbidden_packages[0]) is True
    assert _package_matches_forbidden("SUBGA", "BGA") is False

    # P1-2: Dotted directory name `proj.v2/` must discover `proj.v2/rfpilot.rules.yaml`
    dotted_dir = tmp_path / "proj.v2"
    dotted_dir.mkdir()
    dotted_rules = dotted_dir / "rfpilot.rules.yaml"
    dotted_rules.write_text("schema_version: 1\n", encoding="utf-8")
    assert discover_team_rules(dotted_dir) == dotted_rules

    # P1-3: BGA family prefixes & tight part pattern matching (no accidental numeric substring hits)
    for bga_pkg in ("TFBGA256", "FBGA-96", "PBGA-144", "LFBGA", "VFBGA", "UFBGA-64", "DSBGA"):
        assert _package_matches_forbidden(bga_pkg, "BGA") is True, f"Failed to ban {bga_pkg}"
    assert _part_matches_pattern("", "AMS1117-3.3", "", "1117") is False
    assert _part_matches_pattern("", "AMS1117-3.3", "", "*1117*") is True

    # P1-3 + P1-4: min_space_mil spacing violation + ATTR x=None fallback to component (x,y) + stroke-only message
    extra = [
        '{"type":"COMPONENT","id":"c_silk","ticket":10}||{"layerId":1,"x":321.5,"y":456.0,"rotation":0}|',
        '{"type":"ATTR","id":"a_s1","ticket":11}||{"parentId":"c_silk","key":"Designator","value":"R9","valueVisible":true,"fontSize":40,"strokeWidth":2.0}|',
        # Two inter-net traces only 2.0 mil apart edge-to-edge (y=200 width=6 -> top=203; y=211 width=6 -> bot=208 -> gap=5; use y=208 -> gap=2)
        '{"type":"LINE","id":"l_sp1","ticket":15}||{"netName":"3V3","layerId":1,"startX":200,"startY":200,"endX":400,"endY":200,"width":6.0}|',
        '{"type":"LINE","id":"l_sp2","ticket":16}||{"netName":"GND","layerId":1,"startX":200,"startY":208,"endX":400,"endY":208,"width":6.0}|',
    ]
    sp_pcb = _make_min_pcb(tmp_path / "space_board", extra)
    pf_sp = run_preflight_audit(parse_epcb2(sp_pcb), team_rules={"schema_version": 1, "fab_process_limits": {"min_space_mil": 5.0}})
    assert any(f.code == RULE_FAB_PROCESS and f.metrics.get("violation") == "min_space_mil" for f in pf_sp.findings)
    silk_f = next(f for f in pf_sp.findings if f.code == RULE_SILKSCREEN_TOO_SMALL)
    assert silk_f.location_mil == (321.5, 456.0)
    assert "最小线宽" in silk_f.message and "最小字高" not in silk_f.message

    # P1-4: Default thermal limits must NOT duplicate base THERMAL_RUNAWAY_RISK on Case 5
    case5_doc = parse_epcb2(find_epcb2_files(CASE5_DIR)[0])
    pf_def_thm = run_preflight_audit(case5_doc, team_rules={"schema_version": 1})
    assert not any(f.code == RULE_THERMAL_LIMIT for f in pf_def_thm.findings)

    # P1-5: Relaxed team rules must NEVER loosen BoardConstraintSet below baseline physical safety floors
    cset_relax = extract_board_constraints(
        case5_doc,
        team_rules={
            "schema_version": 1,
            "fab_process_limits": {"min_trace_mil": 2.0, "min_space_mil": 2.0, "min_via_drill_mil": 6.0},
            "silkscreen": {"min_font_size_mil": 10.0},
            "thermal": {"max_tj_warn_c": 140.0, "max_tj_critical_c": 160.0},
        },
    )
    assert cset_relax.min_trace_width_mil >= 5.0
    assert cset_relax.min_clearance_mil >= 6.0
    assert cset_relax.min_via_drill_mil >= 12.0
    assert cset_relax.min_silkscreen_height_mil >= 25.0
    assert cset_relax.max_tj_warn_c <= 100.0
    assert cset_relax.max_tj_critical_c <= 125.0

    # P1-3 cost_down integration: blacklisting C14663 prevents cost_down from recommending C14663
    c5_copy = tmp_path / "case5_cd"
    shutil.copytree(CASE5_DIR, c5_copy)
    (c5_copy / "rfpilot.rules.yaml").write_text(
        'schema_version: 1\nforbidden_parts_blacklist:\n  - "C14663"\n',
        encoding="utf-8",
    )
    cd_rep = analyze_cost_down_basic_bom(parse_epcb2(find_epcb2_files(c5_copy)[0]))
    for e in cd_rep.entries:
        if e.recommended_candidate:
            assert str(e.recommended_candidate.get("lcsc_id", "")).upper() != "C14663"
