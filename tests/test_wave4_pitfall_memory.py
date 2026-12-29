"""Comprehensive offline tests for Wave-4 Items #14 (Pitfall Memory & Custom Profiles) & #2 (Package Pinout Audit)."""

from __future__ import annotations

import ast
import json
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.pitfall_memory import (
    DEFAULT_PITFALLS_PATH,
    DEFAULT_PROFILES_PATH,
    PACKAGE_PINOUT_TRUTH_TABLE,
    RULE_PACKAGE_PINOUT_MISMATCH,
    RULE_PITFALL_HIT,
    PitfallFinding,
    PitfallMemoryError,
    ProfileResolutionError,
    add_pitfall,
    apply_profile_to_findings,
    audit_board_pitfalls,
    audit_package_pinout_mismatches,
    delete_custom_profile,
    dump_yaml_document,
    load_pitfalls,
    load_profiles,
    manage_pitfall_memory,
    parse_yaml_document,
    resolve_engineer_profile,
    save_custom_profile,
    search_pitfalls_bm25,
    set_pitfall_enabled,
)
from rf_pilot.engine.preflight import PreflightFinding
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    FillPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    parse_epcb2,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def _make_doc(
    components: list[tuple[str, str, dict[str, Any], dict[str, str], dict[str, dict[str, str]]]] | None = None,
    *,
    pads: list[PadPrimitive] | None = None,
    lines: list[LinePrimitive] | None = None,
    fills: list[FillPrimitive] | None = None,
    source_path: Path | None = None,
) -> PcbDocument:
    doc = PcbDocument(
        source_path=source_path or Path("synthetic_board.epcb2"),
        doc_uuid="doc1",
        client="test",
        max_ticket=1,
        pcb_block_end_line=1,
    )
    for idx, (cid, des, attrs, pin_nets, pin_meta) in enumerate(components or (), start=1):
        doc.components[cid] = ComponentPrimitive(
            id=cid,
            ticket=idx,
            layer_id=1,
            x=float(idx * 100),
            y=100.0,
            angle=0.0,
            designator=des,
            attrs=dict(attrs),
        )
        if pin_nets:
            doc.component_pin_nets[cid] = dict(pin_nets)
        if pin_meta:
            doc.component_pin_meta[cid] = dict(pin_meta)
    for pad in pads or ():
        doc.pads[pad.id] = pad
    for ln in lines or ():
        doc.lines[ln.id] = ln
    for fl in fills or ():
        doc.fills[fl.id] = fl
    return doc


# ---------------------------------------------------------------------------
# 1. YAML Round-Trip, Sanitization & Zero-Hardcoding Architecture Guards
# ---------------------------------------------------------------------------

def test_yaml_parser_serializer_roundtrip_and_strict_guards() -> None:
    pitfalls_raw = parse_yaml_document(DEFAULT_PITFALLS_PATH.read_text(encoding="utf-8"))
    assert parse_yaml_document(dump_yaml_document(pitfalls_raw)) == pitfalls_raw
    assert len(pitfalls_raw["pitfalls"]) >= 12

    profiles_raw = parse_yaml_document(DEFAULT_PROFILES_PATH.read_text(encoding="utf-8"))
    assert parse_yaml_document(dump_yaml_document(profiles_raw)) == profiles_raw
    assert {p["profile_name"] for p in profiles_raw["profiles"]} == {"full", "power", "rf", "highspeed", "test_dfm"}

    # Verify block scalars, comments, leading-zero SMD packages, and inline mappings/lists
    sample = """
    # Comment line
    schema_version: 1
    packages: [0402, "0201", SOT-23]
    meta: {owner: "hw-team", strict: true}
    items:
      - id: test_block
        note: |-
          Line 1: check 50-ohm trace
          Line 2: keep 0402 derated
        enabled: true
    """
    parsed = parse_yaml_document(sample)
    assert parsed["packages"] == ["0402", "0201", "SOT-23"]
    assert parsed["meta"] == {"owner": "hw-team", "strict": True}
    assert parsed["items"][0]["note"] == "Line 1: check 50-ohm trace\nLine 2: keep 0402 derated"
    assert parse_yaml_document(dump_yaml_document(parsed)) == parsed

    # Strict guards: tabs and duplicate keys rejected
    with pytest.raises(PitfallMemoryError, match="Tabs"):
        parse_yaml_document("a:\n\tb: 1\n")
    with pytest.raises(PitfallMemoryError, match="Duplicate"):
        parse_yaml_document("a: 1\na: 2\n")


def test_privacy_sanitization_and_zero_hardcoded_profiles() -> None:
    banned_tokens = (
        "SZTU", "深圳技术大学", "LAB1", "LAB2", "LAB3", "M1D08", "M1D09", "M1D03",
        "Rigol", "MSO5102", "PNB-60", "Lenovo", "2026-12-",
    )
    for path in (DEFAULT_PITFALLS_PATH, DEFAULT_PROFILES_PATH, REPO_ROOT / "src" / "rf_pilot" / "engine" / "pitfall_memory.py"):
        txt = path.read_text(encoding="utf-8")
        for tok in banned_tokens:
            assert tok.lower() not in txt.lower(), f"Privacy leak token {tok!r} found in {path.name}"

    # Verify zero hardcoded `if profile == "rf":` / `"power"` / `"highspeed"` / `"test_dfm"` branches in Python code
    src = (REPO_ROOT / "src" / "rf_pilot" / "engine" / "pitfall_memory.py").read_text(encoding="utf-8")
    tree = ast.parse(src)
    hardcoded_profiles = {"rf", "power", "highspeed", "test_dfm"}
    for node in ast.walk(tree):
        if isinstance(node, ast.Compare):
            consts = [
                n.value for n in (node.left, *node.comparators)
                if isinstance(n, ast.Constant) and isinstance(n.value, str)
            ]
            assert not (set(consts) & hardcoded_profiles), f"Hardcoded profile comparison detected: {consts}"


# ---------------------------------------------------------------------------
# 2. Layered Pitfall Memory & Bilingual Okapi BM25 Retrieval
# ---------------------------------------------------------------------------

def test_pitfall_layering_persistence_and_bm25_en_zh(tmp_path: Path) -> None:
    user_store = tmp_path / "user_home"
    proj_dir = tmp_path / "my_board"
    proj_dir.mkdir()

    # Built-in pitfalls load cleanly
    builtins = load_pitfalls(project_path=proj_dir, user_store_path=user_store)
    ids = {e.id for e in builtins}
    assert {
        "ch340_v3_pin_miswiring",
        "lm317_package_pinout_swap",
        "opamp_class_b_vref_crossover_deadband",
        "through_hole_straight_sma_rf_discontinuity",
        "usb_typec_cc_shared_or_missing_5k1",
        "smd_0402_resistor_power_derating",
        "ac_coupling_missing_dc_rebias",
        "unused_opamp_channel_floating",
        "linear_reg_package_pinout_mismatch",
        "floating_en_boot_reset_pin",
        "split_agnd_dgnd_ferrite_trap",
        "decap_solid_pour_tombstoning",
    }.issubset(ids)

    # Bilingual BM25 checks (English & Chinese)
    en_hits = search_pitfalls_bm25("CH340 V3 pin tied to 5V overheating", user_store_path=user_store, top_k=3)
    assert en_hits and en_hits[0]["pitfall"]["id"] == "ch340_v3_pin_miswiring"

    zh_hits = search_pitfalls_bm25("单电源运放 正半周台阶 虚地交越死区", user_store_path=user_store, top_k=3)
    assert zh_hits and zh_hits[0]["pitfall"]["id"] == "opamp_class_b_vref_crossover_deadband"

    zh_tomb = search_pitfalls_bm25("0402 贴片电容立碑 十字花热焊盘", user_store_path=user_store, top_k=3)
    assert zh_tomb and zh_tomb[0]["pitfall"]["id"] == "decap_solid_pour_tombstoning"

    zh_cc = search_pitfalls_bm25("Type-C 双头C线没电 CC1 CC2 共用电阻", user_store_path=user_store, top_k=3)
    assert zh_cc and zh_cc[0]["pitfall"]["id"] == "usb_typec_cc_shared_or_missing_5k1"

    # Add user-level and project-level pitfalls + disable/re-enable built-in without mutating default YAML
    r_add_u = add_pitfall(
        {
            "id": "custom_can_term_resistor",
            "title": "CAN Bus Missing 120-Ohm Termination",
            "severity": "WARNING",
            "category": "boot_interface",
            "tags": ["can", "interface"],
            "match_criteria": {"part_regex": r"(?i)TJA1050|SN65HVD230", "net_regex": r"(?i)CAN[HL]"},
            "symptom_keywords": ["CAN bus reflection", "CAN总线丢帧 120欧终端电阻"],
            "recommendation": "Place a 120-ohm termination resistor between CANH and CANL at bus ends.",
        },
        scope="user",
        user_store_path=user_store,
    )
    assert r_add_u["ok"] is True

    # Project override disables built-in ch340 rule without modifying default_pitfalls.yaml
    r_dis = set_pitfall_enabled("ch340_v3_pin_miswiring", False, scope="project", project_path=proj_dir, user_store_path=user_store)
    assert r_dis["ok"] is True
    active_ids = {e.id for e in load_pitfalls(project_path=proj_dir, user_store_path=user_store)}
    assert "custom_can_term_resistor" in active_ids
    assert "ch340_v3_pin_miswiring" not in active_ids
    # Default YAML still intact when loaded with another project
    assert "ch340_v3_pin_miswiring" in {e.id for e in load_pitfalls(user_store_path=user_store)}

    r_en = set_pitfall_enabled("ch340_v3_pin_miswiring", True, scope="project", project_path=proj_dir, user_store_path=user_store)
    assert r_en["ok"] is True
    assert "ch340_v3_pin_miswiring" in {e.id for e in load_pitfalls(project_path=proj_dir, user_store_path=user_store)}


# ---------------------------------------------------------------------------
# 3. Data-Driven Infinite Custom Engineer Profiles & Finding Prioritization
# ---------------------------------------------------------------------------

def test_custom_profiles_inheritance_cycles_composition_and_prioritization(tmp_path: Path) -> None:
    user_store = tmp_path / "home_profiles"
    proj_dir = tmp_path / "radar_proj"
    proj_dir.mkdir()

    # Load all 5 built-in profiles
    profs = load_profiles(project_path=proj_dir, user_store_path=user_store)
    assert {"full", "power", "rf", "highspeed", "test_dfm"}.issubset(profs.keys())

    # Save custom multi-inheritance profile extending both rf & power
    saved = save_custom_profile(
        {
            "profile_name": "custom_radar_fe",
            "display_name": "Radar Front-End Specialist",
            "description": "Combines RF matching discipline with analog/power cleanliness.",
            "extends": ["rf", "power"],
            "priority_categories": {"low_freq_analog": 3.5, "rf_high_freq": 3.2},
            "pitfall_tags": ["radar_fe", "lna"],
            "preferred_packages": ["0402", "QFN-16"],
            "forbidden_packages": ["0201", "SMA-TH-STRAIGHT"],
            "report_focus_notes": ["Verify LNA S11 and virtual-ground stability first."],
        },
        scope="project",
        project_path=proj_dir,
        user_store_path=user_store,
    )
    assert saved["ok"] is True
    resolved = resolve_engineer_profile("custom_radar_fe", project_path=proj_dir, user_store_path=user_store)
    assert resolved.inheritance_chain == ["full", "rf", "power", "custom_radar_fe"]
    assert resolved.priority_categories["low_freq_analog"] == 3.5
    assert resolved.priority_categories["rf_high_freq"] == 3.2
    assert resolved.priority_categories["pi_power"] == 2.8  # inherited from power
    assert "radar_fe" in resolved.pitfall_tags and "sma" in resolved.pitfall_tags

    # Multi-profile composition via comma-separated string or list
    composed = resolve_engineer_profile("rf,test_dfm", project_path=proj_dir, user_store_path=user_store)
    assert composed.profile_name == "rf+test_dfm"
    assert composed.priority_categories["rf_high_freq"] == 3.0
    assert composed.priority_categories["layout_assembly"] == 3.0
    assert "rf_high_freq" in composed.fast_scan_categories
    assert "layout_assembly" in composed.fast_scan_categories

    # Cycle detection (A -> B -> A)
    with pytest.raises(ProfileResolutionError, match="Circular"):
        resolve_engineer_profile(
            "cyc_a",
            catalog={
                "cyc_a": load_profiles(user_store_path=user_store)["full"].__class__(profile_name="cyc_a", extends=["cyc_b"]),
                "cyc_b": load_profiles(user_store_path=user_store)["full"].__class__(profile_name="cyc_b", extends=["cyc_a"]),
            },
        )
    # Unknown profile error
    with pytest.raises(ProfileResolutionError, match="Unknown"):
        resolve_engineer_profile("nonexistent_profile_xyz", project_path=proj_dir, user_store_path=user_store)

    # Cannot delete built-in default profile, CAN delete custom profile
    assert delete_custom_profile("rf", scope="project", project_path=proj_dir, user_store_path=user_store)["ok"] is False
    assert delete_custom_profile("custom_radar_fe", scope="project", project_path=proj_dir, user_store_path=user_store)["ok"] is True
    assert "custom_radar_fe" not in load_profiles(project_path=proj_dir, user_store_path=user_store)

    # apply_profile_to_findings: preserves CRITICAL above WARNING, ranks within severity by profile weight
    rf_prof = resolve_engineer_profile("rf", user_store_path=user_store)
    sample_findings = [
        PreflightFinding("W_DFM", "WARNING", "CONFIRMED", "layout_assembly", "silkscreen warning"),
        PreflightFinding("W_RF", "WARNING", "CONFIRMED", "rf_high_freq", "rf impedance mismatch"),
        PreflightFinding("C_DFM", "CRITICAL", "CONFIRMED", "layout_assembly", "critical assembly issue"),
        PreflightFinding("C_RF", "CRITICAL", "CONFIRMED", "rf_module_keepout", "critical rf keepout"),
    ]
    ranked = apply_profile_to_findings(sample_findings, rf_prof, fast_scan=False)
    assert [f.code for f in ranked] == ["C_RF", "C_DFM", "W_RF", "W_DFM"]
    assert ranked[0].metrics["active_profile"] == "rf"
    assert ranked[0].metrics["profile_priority_score"] > ranked[1].metrics["profile_priority_score"]
    # fast_scan=True keeps only rf fast_scan_categories
    fast = apply_profile_to_findings(sample_findings, rf_prof, fast_scan=True)
    assert [f.code for f in fast] == ["C_RF", "W_RF"]
    # Also works seamlessly on plain dict findings
    dict_ranked = apply_profile_to_findings([f.to_dict() if hasattr(f, "to_dict") else {"code": f.code, "severity": f.severity, "confidence": f.confidence, "category": f.category, "metrics": {}} for f in sample_findings], rf_prof)
    assert [d["code"] for d in dict_ranked] == ["C_RF", "C_DFM", "W_RF", "W_DFM"]


# ---------------------------------------------------------------------------
# 4. Item #2: Package Pinout Mismatch Audit (`PACKAGE_PINOUT_MISMATCH`)
# ---------------------------------------------------------------------------

def test_package_pinout_mismatches_true_positives_and_zero_false_positives() -> None:
    assert len(PACKAGE_PINOUT_TRUTH_TABLE) >= 18

    # Clean board with EVERY supported family wired properly -> ZERO false positives!
    clean_doc = _make_doc([
        ("c1", "U1", {"Value": "LM317MDT-TR", "FootprintName": "TO-252"}, {"1": "ADJ_NET", "2": "5V", "3": "12V", "4": "5V"}, {"1": {"name": "ADJ"}, "2": {"name": "VOUT"}, "3": {"name": "VIN"}}),
        ("c2", "U2", {"Value": "AMS1117-3.3", "FootprintName": "SOT-223"}, {"1": "GND", "2": "3V3", "3": "5V", "4": "3V3"}, {"1": {"name": "GND"}, "2": {"name": "OUT"}, "3": {"name": "IN"}}),
        ("c3", "U3", {"Value": "L7805CV", "FootprintName": "TO-220"}, {"1": "12V", "2": "GND", "3": "5V"}, {"1": {"name": "IN"}, "2": {"name": "GND"}, "3": {"name": "OUT"}}),
        ("c4", "U4", {"Value": "L78L05ACZ", "FootprintName": "TO-92"}, {"1": "5V", "2": "GND", "3": "12V"}, {"1": {"name": "OUT"}, "2": {"name": "GND"}, "3": {"name": "IN"}}),
        ("c5", "U5", {"Value": "L7905CV", "FootprintName": "TO-220"}, {"1": "GND", "2": "-12V", "3": "-5V"}, {"1": {"name": "GND"}, "2": {"name": "IN"}, "3": {"name": "OUT"}}),
        ("c6", "U6", {"Value": "HT7333", "FootprintName": "SOT-23"}, {"1": "GND", "2": "3V3", "3": "5V"}, {"1": {"name": "GND"}, "2": {"name": "VOUT"}, "3": {"name": "VIN"}}),
        ("c7", "U7", {"Value": "HT7333-A", "FootprintName": "SOT-89"}, {"1": "GND", "2": "5V", "3": "3V3"}, {"1": {"name": "GND"}, "2": {"name": "VIN"}, "3": {"name": "VOUT"}}),
        ("c8", "U8", {"Value": "ME6211C33", "FootprintName": "SOT-23-5"}, {"1": "5V", "2": "GND", "3": "5V", "5": "3V3"}, {"1": {"name": "VIN"}, "2": {"name": "GND"}, "3": {"name": "EN"}, "5": {"name": "VOUT"}}),
        ("c1b", "U1B", {"Value": "LM317LD", "FootprintName": "SOIC-8"}, {"1": "12V", "2": "5V", "3": "5V", "4": "ADJ_N", "6": "5V", "7": "5V"}, {"1": {"name": "VIN"}, "2": {"name": "VOUT"}, "3": {"name": "VOUT"}, "4": {"name": "ADJ"}, "6": {"name": "VOUT"}, "7": {"name": "VOUT"}}),
        ("c9", "U9", {"Value": "CH340X", "FootprintName": "MSOP-10"}, {"3": "GND", "5": "CTS_N", "7": "5V", "10": "V3_CAP"}, {"3": {"name": "GND"}, "7": {"name": "VCC"}, "10": {"name": "V3"}}),
        ("c10", "U10", {"Value": "CH340E", "FootprintName": "MSOP-10"}, {"3": "GND", "7": "3V3", "10": "3V3"}, {"3": {"name": "GND"}, "7": {"name": "VCC"}, "10": {"name": "V3"}}),
        ("c10k", "U10K", {"Value": "CH340K", "FootprintName": "ESSOP-10"}, {"3": "GND", "7": "3V3", "8": "TXD", "9": "RXD", "10": "3V3"}, {"3": {"name": "GND"}, "7": {"name": "VCC"}, "8": {"name": "TXD"}, "9": {"name": "RXD"}, "10": {"name": "V3"}}),
        ("c10n", "U10N", {"Value": "CH340N", "FootprintName": "SOP-8"}, {"3": "GND", "5": "5V", "8": "V3_CAP"}, {"3": {"name": "GND"}, "5": {"name": "VCC"}, "8": {"name": "V3"}}),
        # P-MOS reverse-polarity protection: Gate=GND, Source=5V_LOAD, Drain=5V_IN -> MUST NOT false positive!
        ("c11", "Q1", {"Value": "AO3401A", "FootprintName": "SOT-23"}, {"1": "GND", "2": "5V_LOAD", "3": "5V_IN"}, {"1": {"name": "G"}, "2": {"name": "S"}, "3": {"name": "D"}}),
        # DNP miswired part MUST be skipped!
        ("c12", "U99", {"Value": "AMS1117-3.3 DNP", "FootprintName": "SOT-223", "Add into BOM": "no"}, {"1": "5V", "2": "GND", "3": "3V3"}, {}),
    ])
    assert audit_package_pinout_mismatches(clean_doc) == []

    # Faulty board with classic real-world package pinout swaps -> EVERY SINGLE ONE caught!
    bad_doc = _make_doc([
        # LM317 TO-252 wired with 7805 pinout
        ("b1", "U1", {"Value": "LM317MDT", "FootprintName": "TO-252"}, {"1": "12V", "2": "GND", "3": "5V"}, {}),
        # 78L05 TO-92 wired with 7805 TO-220 pinout (reversed 1<->3!)
        ("b2", "U2", {"Value": "78L05", "FootprintName": "TO-92"}, {"1": "12V", "2": "GND", "3": "5V"}, {}),
        # HT7333 SOT-89 wired with SOT-23 pinout (pins 2/3 swapped!)
        ("b3", "U3", {"Value": "HT7333", "FootprintName": "SOT-89"}, {"1": "GND", "2": "3V3", "3": "5V"}, {"1": {"name": "GND"}, "2": {"name": "VOUT"}, "3": {"name": "VIN"}}),
        # 7905 negative regulator wired with 7805 pinout (1=-12V, 2=GND)
        ("b4", "U4", {"Value": "LM7905", "FootprintName": "TO-220"}, {"1": "-12V", "2": "GND", "3": "-5V"}, {}),
        # CH340X MSOP-10 miswired with CH340N SOP-8 pinout (Pin 5=5V instead of Pin 7=5V)
        ("b5", "U5", {"Value": "CH340X", "FootprintName": "MSOP-10"}, {"3": "GND", "5": "5V", "8": "V3_CAP", "7": "TXD_SIG"}, {}),
        # LM317LD SOIC-8 with VIN/VOUT reversed (Pin 1=VOUT=5V, Pin 2=VIN=12V)
        ("b5b", "U5B", {"Value": "LM317LD", "FootprintName": "SOIC-8"}, {"1": "5V", "2": "12V", "4": "ADJ_N"}, {"1": {"name": "VOUT"}, "2": {"name": "VIN"}, "4": {"name": "ADJ"}}),
        # SOT-23 MOSFET drawn with BJT/wrong G-S-D pin numbers
        ("b6", "Q1", {"Value": "AO3400", "FootprintName": "SOT-23"}, {"1": "CTRL", "2": "LOAD", "3": "GND"}, {"1": {"name": "D"}, "2": {"name": "G"}, "3": {"name": "S"}}),
        # P-MOS Source shorted to GND with Drain on +5V
        ("b7", "Q2", {"Value": "SI2301", "FootprintName": "SOT-23"}, {"1": "CTRL", "2": "GND", "3": "5V"}, {}),
    ])
    hits = audit_package_pinout_mismatches(bad_doc)
    hit_des = {f.designators[0] for f in hits}
    assert hit_des == {"U1", "U2", "U3", "U4", "U5", "U5B", "Q1", "Q2"}
    assert all(f.code == RULE_PACKAGE_PINOUT_MISMATCH and f.severity == "CRITICAL" and f.confidence == "CONFIRMED" for f in hits)


# ---------------------------------------------------------------------------
# 5. Deterministic Pitfall Board Rules (True Positives & Zero False Positives)
# ---------------------------------------------------------------------------

def test_deterministic_pitfall_rules_board_audit(tmp_path: Path) -> None:
    user_store = tmp_path / "u_store"

    # (A) CH340 V3 5V miswiring vs valid 5V+100nF vs 3.3V miswiring vs valid 3.3V
    ch_bad_5v = _make_doc([
        ("u1", "U1", {"Value": "CH340C", "FootprintName": "SOP-16"}, {"1": "GND", "4": "5V", "16": "5V"}, {"1": {"name": "GND"}, "4": {"name": "V3"}, "16": {"name": "VCC"}}),
    ])
    f_ch5 = audit_board_pitfalls(ch_bad_5v, user_store_path=user_store)
    assert any(f.metrics.get("pitfall_id") == "ch340_v3_pin_miswiring" and f.confidence == "CONFIRMED" for f in f_ch5)

    ch_good_5v = _make_doc([
        ("u1", "U1", {"Value": "CH340C", "FootprintName": "SOP-16"}, {"1": "GND", "4": "CH340_V3", "16": "5V"}, {"1": {"name": "GND"}, "4": {"name": "V3"}, "16": {"name": "VCC"}}),
        ("c1", "C1", {"Value": "100nF", "FootprintName": "0603"}, {"1": "CH340_V3", "2": "GND"}, {}),
    ])
    assert audit_board_pitfalls(ch_good_5v, user_store_path=user_store) == []

    ch_bad_3v3 = _make_doc([
        ("u1", "U1", {"Value": "CH340C", "FootprintName": "SOP-16"}, {"1": "GND", "4": "V3_CAP", "16": "3V3"}, {"1": {"name": "GND"}, "4": {"name": "V3"}, "16": {"name": "VCC"}}),
    ])
    assert any(f.metrics.get("pitfall_id") == "ch340_v3_pin_miswiring" for f in audit_board_pitfalls(ch_bad_3v3, user_store_path=user_store))

    # (B) USB Type-C CC1/CC2 tied together vs independent 5.1k pull-downs
    usbc_shared = _make_doc([
        ("j1", "J1", {"Value": "TYPE-C-16P", "FootprintName": "USB-C"}, {"A5": "CC_SHARED", "B5": "CC_SHARED"}, {"A5": {"name": "CC1"}, "B5": {"name": "CC2"}}),
        ("r1", "R1", {"Value": "5.1k", "FootprintName": "0603"}, {"1": "CC_SHARED", "2": "GND"}, {}),
    ])
    assert any(f.metrics.get("pitfall_id") == "usb_typec_cc_shared_or_missing_5k1" for f in audit_board_pitfalls(usbc_shared, user_store_path=user_store))

    usbc_ok = _make_doc([
        ("j1", "J1", {"Value": "TYPE-C-16P", "FootprintName": "USB-C"}, {"A5": "CC1_NET", "B5": "CC2_NET"}, {"A5": {"name": "CC1"}, "B5": {"name": "CC2"}}),
        ("r1", "R1", {"Value": "5.1k", "FootprintName": "0603"}, {"1": "CC1_NET", "2": "GND"}, {}),
        ("r2", "R2", {"Value": "5.1k", "FootprintName": "0603"}, {"1": "CC2_NET", "2": "GND"}, {}),
    ])
    assert audit_board_pitfalls(usbc_ok, user_store_path=user_store) == []

    # (C) 0402 resistor derating + LM321 virtual-GND deadband + TH SMA + AC coupling + unused op-amp + floating EN + split AGND/DGND ferrite + legacy 1117 MLCC + RF cap SRF + tombstoning
    multi_bug_doc = _make_doc(
        [
            ("r0402", "R1", {"Value": "100R", "FootprintName": "R0402"}, {"1": "5V", "2": "GND"}, {}),
            ("op_vref", "U1", {"Value": "LM321", "FootprintName": "SOT-23-5"}, {"1": "VREF_2V5", "3": "VREF_IN", "4": "VREF_2V5"}, {"1": {"name": "OUT"}, "3": {"name": "IN+"}, "4": {"name": "IN-"}}),
            ("sma1", "J2", {"Value": "SMA-TH-STRAIGHT", "FootprintName": "SMA_DIP_VERTICAL"}, {"1": "RF_IN", "2": "GND"}, {}),
            ("ac_cap", "C2", {"Value": "1uF", "FootprintName": "0603"}, {"1": "SIG_SRC", "2": "AC_FLOAT"}, {}),
            ("op_dual", "U2", {"Value": "LM358", "FootprintName": "SOIC-8"}, {"1": "OUT1_NET", "2": "IN1M", "3": "AC_FLOAT", "5": "", "6": "", "7": ""}, {"1": {"name": "OUT1"}, "2": {"name": "IN1-"}, "3": {"name": "IN1+"}, "5": {"name": "IN2+"}, "6": {"name": "IN2-"}, "7": {"name": "OUT2"}}),
            ("ldo_en", "U3", {"Value": "RT9193-33", "FootprintName": "SOT-23-5"}, {"1": "5V", "2": "GND", "3": "", "5": "3V3"}, {"1": {"name": "VIN"}, "2": {"name": "GND"}, "3": {"name": "EN"}, "5": {"name": "VOUT"}}),
            ("fb1", "FB1", {"Value": "BLM18PG121", "FootprintName": "0603"}, {"1": "AGND", "2": "DGND"}, {}),
            ("ldo1117", "U4", {"Value": "AMS1117-3.3", "FootprintName": "SOT-223"}, {"1": "GND", "2": "3V3_LDO", "3": "5V"}, {"1": {"name": "GND"}, "2": {"name": "VOUT"}, "3": {"name": "VIN"}}),
            ("c_mlcc", "C3", {"Value": "10uF X7R MLCC", "FootprintName": "0805"}, {"1": "3V3_LDO", "2": "GND"}, {}),
            ("c_rf", "C4", {"Value": "100pF", "FootprintName": "0603"}, {"1": "RF_IN", "2": "RF_LNA"}, {}),
            ("c_tomb", "C5", {"Value": "100nF", "FootprintName": "0402"}, {"1": "GND", "2": "SIG_A"}, {}),
        ],
        pads=[
            PadPrimitive("c_tombp1", 1, "GND", 1, "1", 1100.0, 100.0, 0.0, {}),
            PadPrimitive("c_tombp2", 2, "SIG_A", 1, "2", 1140.0, 100.0, 0.0, {}),
        ],
        lines=[LinePrimitive("l1", 1, "SIG_A", 1, 1140.0, 100.0, 1200.0, 100.0, 6.0)],
        fills=[FillPrimitive("f1", 1, 1, "GND", [1050.0, 50.0, 1120.0, 150.0], fill_style=0)],
    )
    hits = audit_board_pitfalls(multi_bug_doc, user_store_path=user_store)
    hit_ids = {f.metrics.get("pitfall_id") for f in hits}
    assert {
        "smd_0402_resistor_power_derating",
        "opamp_class_b_vref_crossover_deadband",
        "through_hole_straight_sma_rf_discontinuity",
        "ac_coupling_missing_dc_rebias",
        "unused_opamp_channel_floating",
        "floating_en_boot_reset_pin",
        "split_agnd_dgnd_ferrite_trap",
        "legacy_ldo_ultra_low_esr_mlcc_oscillation",
        "rf_dc_block_cap_exceeds_srf",
        "decap_solid_pour_tombstoning",
    }.issubset(hit_ids)


def test_user_added_regex_pitfall_fires_in_audit_and_manage_backend_all_actions(tmp_path: Path) -> None:
    user_store = tmp_path / "u_home"
    proj_dir = tmp_path / "proj_e2e"
    proj_dir.mkdir()

    # Add a custom declarative regex pitfall via manage_pitfall_memory
    res_add = manage_pitfall_memory(
        "add",
        project_path=proj_dir,
        user_store_path=user_store,
        scope="project",
        pitfall_data={
            "id": "custom_esp_strapping_mtdo",
            "title": "ESP32-S3 MTDO Strapping Warning",
            "severity": "WARNING",
            "category": "boot_interface",
            "tags": ["esp32", "strapping"],
            "match_criteria": {"part_regex": r"(?i)ESP32-S3", "net_regex": r"(?i)MTDO|GPIO40"},
            "recommendation": "Avoid pulling GPIO40/MTDO high during reset.",
        },
    )
    assert res_add["ok"] is True

    doc = _make_doc(
        [("u1", "U1", {"Value": "ESP32-S3-WROOM-1", "FootprintName": "MODULE"}, {"1": "MTDO_SIG", "2": "3V3"}, {})],
        source_path=proj_dir / "PCB1.epcb2",
    )

    # Audit via manage_pitfall_memory with profile
    res_aud = manage_pitfall_memory("audit", doc=doc, project_path=proj_dir, profile="highspeed", user_store_path=user_store)
    assert res_aud["ok"] is True
    assert res_aud["finding_count"] == 1
    assert res_aud["findings"][0]["code"] == RULE_PITFALL_HIT
    assert res_aud["findings"][0]["metrics"]["pitfall_id"] == "custom_esp_strapping_mtdo"
    assert res_aud["engineer_profile"]["profile_name"] == "highspeed"
    json.dumps(res_aud)  # verify strict JSON serializability

    # Disable custom rule -> audit finds 0
    assert manage_pitfall_memory("disable", pitfall_id="custom_esp_strapping_mtdo", project_path=proj_dir, user_store_path=user_store)["ok"] is True
    res_aud2 = manage_pitfall_memory("audit", doc=doc, project_path=proj_dir, user_store_path=user_store)
    assert res_aud2["finding_count"] == 0

    # Re-enable -> audit finds 1 again
    assert manage_pitfall_memory("enable", pitfall_id="custom_esp_strapping_mtdo", project_path=proj_dir, user_store_path=user_store)["ok"] is True
    assert manage_pitfall_memory("audit", doc=doc, project_path=proj_dir, user_store_path=user_store)["finding_count"] == 1

    # Cover remaining manage_pitfall_memory actions: list, search, list_profiles, resolve_profile, save_profile, delete_profile, unknown
    assert manage_pitfall_memory("list", project_path=proj_dir, user_store_path=user_store)["count"] >= 17
    assert manage_pitfall_memory("search", query="ESP32 MTDO strapping", project_path=proj_dir, user_store_path=user_store)["results"][0]["pitfall"]["id"] == "custom_esp_strapping_mtdo"
    assert manage_pitfall_memory("list_profiles", project_path=proj_dir, user_store_path=user_store)["count"] == 5
    assert manage_pitfall_memory("save_profile", project_path=proj_dir, user_store_path=user_store, profile_data={"profile_name": "motor_ctrl", "extends": ["power"], "priority_categories": {"thermal_mcad": 3.5}})["ok"] is True
    rp = manage_pitfall_memory("resolve_profile", profile="motor_ctrl", project_path=proj_dir, user_store_path=user_store)
    assert rp["ok"] is True and rp["profile"]["priority_categories"]["thermal_mcad"] == 3.5
    assert manage_pitfall_memory("delete_profile", profile_name="motor_ctrl", project_path=proj_dir, user_store_path=user_store)["ok"] is True
    assert manage_pitfall_memory("bad_action_xyz", user_store_path=user_store)["ok"] is False


def test_real_case_boards_low_false_positives(tmp_path: Path) -> None:
    user_store = tmp_path / "isolated_user"
    esp_pcb = REPO_ROOT / "cases" / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"
    if esp_pcb.is_file():
        doc = parse_epcb2(esp_pcb)
        assert audit_board_pitfalls(doc, user_store_path=user_store) == []
    usb_pcb = REPO_ROOT / "cases" / "usb_hs_diff_4layer" / "pcb" / "PCB1.epcb2"
    if usb_pcb.is_file():
        doc = parse_epcb2(usb_pcb)
        assert audit_board_pitfalls(doc, user_store_path=user_store) == []
    # Verify PitfallFinding matches PreflightFinding contract fields
    pf = PitfallFinding(RULE_PITFALL_HIT, "WARNING", "CONFIRMED", "boot_interface", "msg", ["U1"], "5V", (10.0, 20.0), {})
    assert set(pf.to_dict().keys()) == {"code", "severity", "confidence", "category", "message", "designators", "net_name", "location_mil", "metrics"}
