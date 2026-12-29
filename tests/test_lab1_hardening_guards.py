"""Lab1 P0 Hardening Regression Guards (Track 2).

Locks down:
1. `pyproject.toml` runtime & dev dependencies (`pillow`, `pypdf`, `pyflakes`).
2. `cost_down.py` Rigid Gates A (pad/pin count != 2), B (potentiometer/trimmer/array),
   C (explicit standard 2-pin SMD package required), and unified `¥20/款` deduplicated
   Extended Part feeder-fee accounting (excluding `Unset / Missing Supplier Part`).
3. `pdn_impedance.py` op-amp output (`LM321` -> `2.5VOUT`) & precision voltage reference
   (`LT1009`/`TL431`) MLCC exemption + capacitive-load phase-margin stability advisory +
   dynamic analog bandwidth scaling (with digital MCU regression check on Case 5).
4. `analyzer.py` through-hole SMA GND pad return-path recognition (0 `inf mil` false
   positives) & strictly clamped (`pad_radius + 15 mil`) endpoint TH antipad exemption,
   with zero regression on `cases/lora_subg_split_gnd` (Case 2) and mid-trace splits.
5. `R3` (`FRC0603F3601TS`) 4-digit EIA (`3601` -> `3600.0 Ω`) & Lab1 no-`Value` decode.
"""

from __future__ import annotations

import json
import tomllib
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.cost_down import (
    EXTENDED_PART_FEEDER_FEE_CNY,
    build_cost_down_reshape_items,
)
from rf_pilot.engine.pdn_impedance import (
    analyze_pdn_impedance,
    render_pdn_png,
    render_pdn_svg_html,
)
from rf_pilot.engine.rlc_audit import _decode_eia_digit_code, parse_resistance_ohm
from rf_pilot.eprj3.parser import ComponentPrimitive, find_epcb2_files, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
CASE2_DIR = REPO_ROOT / "cases" / "lora_subg_split_gnd"
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _rect_poly(x0: float, y0: float, x1: float, y1: float) -> list[list[Any]]:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y0]]


def _write_pcb(path: Path, lines: list[str]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return path


# ---------------------------------------------------------------------------
# 1. pyproject.toml dependency completeness
# ---------------------------------------------------------------------------


def test_pyproject_declares_pillow_pypdf_and_dev_pyflakes() -> None:
    data = tomllib.loads((REPO_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    deps = list(data["project"]["dependencies"])
    dev_deps = list(data["project"]["optional-dependencies"]["dev"])

    assert any(d.lower().startswith("pillow>=") for d in deps), f"Missing pillow in {deps}"
    assert any(d.lower().startswith("pypdf>=") for d in deps), f"Missing pypdf in {deps}"
    assert any(d.lower().startswith("pyflakes>=") for d in dev_deps), f"Missing pyflakes in {dev_deps}"


# ---------------------------------------------------------------------------
# 2. cost_down.py Rigid Gates A / B / C & Unified ¥20/款 Feeder Fee Accounting
# ---------------------------------------------------------------------------


def test_cost_down_rigid_gates_abc_block_3pin_pot_arrays_and_blank_or_th_packages(tmp_path: Path) -> None:
    lines = [
        # 2-pin standard SMD 0603 footprint
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_0603", "client": "t"}),
        _rec("META", "META", 1, {"title": "R0603"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        # 3-pin through-hole potentiometer footprint (3296X)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_3296", "client": "t"}),
        _rec("META", "META", 1, {"title": "RES-ADJ-TH_3296X"}),
        _rec("PAD", "t1", 2, {"num": "1", "centerX": -100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "t2", 3, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "t3", 4, {"num": "3", "centerX": 100, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        # 3-pin SMD feedthrough cap footprint (tests Gate A even when SMD + 0603!)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_ft3", "client": "t"}),
        _rec("META", "META", 1, {"title": "C0603_3T"}),
        _rec("PAD", "f1", 2, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "f2", 3, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "f3", 4, {"num": "3", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        # 2-pin custom / blank-package footprint (tests Gate C missing source package)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_custom", "client": "t"}),
        _rec("META", "META", 1, {"title": "CUSTOM_RES_2P"}),
        _rec("PAD", "u1", 2, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "u2", 3, {"num": "2", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        # 2-pin through-hole axial resistor footprint (tests Gate C TH check)
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_axial", "client": "t"}),
        _rec("META", "META", 1, {"title": "RES-TH_AXIAL"}),
        _rec("PAD", "a1", 2, {"num": "1", "centerX": -150, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "a2", 3, {"num": "2", "centerX": 150, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 32, "height": 32}, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        # PCB
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_gates", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        # R2: 3-pin TH potentiometer JT3296X-1-502LF (triggers Gates A, B, C)
        _rec("COMPONENT", "c_r2", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {
            "Designator": "R2", "Footprint": "fp_3296", "FootprintName": "RES-ADJ-TH_3296X",
            "DeviceName": "JT3296X-1-502LF", "Manufacturer Part": "JT3296X-1-502LF",
            "Supplier Part": "C55156129", "Supplier Footprint": "SIP-3P,9.5x4.9mm",
            "DeviceTags": ["电阻", "可调电阻/电位器"], "JLCPCB Part Class": "Extended Part",
        }}),
        # C_FT: 3-terminal feedthrough capacitor (triggers Gate A despite 0603!)
        _rec("COMPONENT", "c_ft", 11, {"layerId": 1, "x": 400, "y": 200, "angle": 0, "attrs": {
            "Designator": "C10", "Footprint": "fp_ft3", "FootprintName": "C0603",
            "Supplier Footprint": "0603", "Value": "100nF", "Voltage Rating": "50V",
            "Supplier Part": "C991001", "JLCPCB Part Class": "Extended Part",
        }}),
        # VR1: 2-pin SMD-packaged varistor/trimmer (triggers Gate B!)
        _rec("COMPONENT", "c_vr1", 12, {"layerId": 1, "x": 600, "y": 200, "angle": 0, "attrs": {
            "Designator": "VR1", "Footprint": "fp_0603", "FootprintName": "R0603",
            "Supplier Footprint": "0603", "Value": "10kΩ", "DeviceName": "TRIMPOT_10K",
            "DeviceTags": ["电阻", "微调电位器"], "Supplier Part": "C991002", "JLCPCB Part Class": "Extended Part",
        }}),
        # R_BLANK: 2-pin resistor with completely blank / non-standard source package (triggers Gate C!)
        _rec("COMPONENT", "c_rblank", 13, {"layerId": 1, "x": 800, "y": 200, "angle": 0, "attrs": {
            "Designator": "R3", "Footprint": "fp_custom", "Value": "10kΩ",
            "Supplier Part": "C991003", "JLCPCB Part Class": "Extended Part",
        }}),
        # R_AXIAL: 2-pin axial TH resistor (triggers Gate C!)
        _rec("COMPONENT", "c_raxial", 14, {"layerId": 1, "x": 1000, "y": 200, "angle": 0, "attrs": {
            "Designator": "R4", "Footprint": "fp_axial", "FootprintName": "RES-TH_AXIAL",
            "Supplier Footprint": "插件", "Value": "10kΩ",
            "Supplier Part": "C991004", "JLCPCB Part Class": "Extended Part",
        }}),
        # R_OK: legitimate 2-pin SMD 0603 10k 5% Extended resistor -> MUST auto-swap cleanly!
        _rec("COMPONENT", "c_rok", 15, {"layerId": 1, "x": 1200, "y": 200, "angle": 0, "attrs": {
            "Designator": "R5", "Footprint": "fp_0603", "FootprintName": "R0603",
            "Supplier Footprint": "0603", "Value": "10kΩ", "Tolerance": "±5%",
            "Supplier Part": "C991005", "JLCPCB Part Class": "Extended Part",
        }}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "gates.epcb2", lines))
    items, rep = build_cost_down_reshape_items(doc)
    by_des = {e.designator: e for e in rep.entries}

    # Gate A + B + C on R2 (3-pin potentiometer)
    assert by_des["R2"].action == "manual_review_protected_passive"
    assert by_des["R2"].recommended_candidate is None
    assert "multi_pin_passive_not_2pin_smd" in by_des["R2"].guard_reasons
    assert "variable_resistor_or_potentiometer_protected" in by_des["R2"].guard_reasons
    assert "missing_or_non_smd_source_package" in by_des["R2"].guard_reasons

    # Gate A on 3-pin feedthrough cap C10
    assert by_des["C10"].action == "manual_review_protected_passive"
    assert by_des["C10"].recommended_candidate is None
    assert "multi_pin_passive_not_2pin_smd" in by_des["C10"].exempt_reason

    # Gate B on 2-pin trimmer/varistor VR1
    assert by_des["VR1"].action == "manual_review_protected_passive"
    assert by_des["VR1"].recommended_candidate is None
    assert "variable_resistor_or_potentiometer_protected" in by_des["VR1"].guard_reasons

    # Gate C on blank-package R3 and through-hole axial R4 (never guessed as 0402!)
    for des in ("R3", "R4"):
        assert by_des[des].action == "manual_review_protected_passive"
        assert by_des[des].recommended_candidate is None
        assert "missing_or_non_smd_source_package" in by_des[des].exempt_reason

    # Legitimate 2-pin SMD 0603 R5 still auto-swaps to Basic Part
    assert by_des["R5"].action == "auto_swap_basic"
    assert by_des["R5"].recommended_candidate is not None
    assert by_des["R5"].recommended_candidate["package"] == "0603"

    # Reshape items enforce MANUAL_REVIEW & non-automatable on R2
    r2_item = next(it for it in items if "R2" in it["designators"])
    assert r2_item["tier"] == "MANUAL_REVIEW"
    assert r2_item["automatable"] is False
    assert r2_item["execution_mode"] == "manual_only"


def test_cost_down_unified_20cny_feeder_fee_dedup_and_missing_part_exclusion(tmp_path: Path) -> None:
    # 1) Static guard: zero legacy "3 元/种" strings left in cost_down.py
    src_text = (REPO_ROOT / "src" / "rf_pilot" / "engine" / "cost_down.py").read_text(encoding="utf-8")
    assert "3 元/种" not in src_text
    assert "¥20/款" in src_text
    assert EXTENDED_PART_FEEDER_FEE_CNY == 20.0

    # 2) Build board with:
    #    - C1, C2, C3 sharing ONE Extended LCSC ID C888111 (all 3 swapped -> 1 unique species = ¥20)
    #    - R1, R2 sharing ONE Extended LCSC ID C888222 (R1 swapped, R2 protected -> 0 eliminated species!)
    #    - R3 unique Extended LCSC ID C888333 (swapped -> +1 unique species = ¥40 total)
    #    - C5, C6, C7, C8 Unset / Missing Supplier Part (recommended Basic fill, ¥0 feeder savings!)
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_0603", "client": "t"}),
        _rec("META", "META", 1, {"title": "C0603"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_fee", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
    ]
    tk = 10
    for des in ("C1", "C2", "C3"):
        lines.append(_rec("COMPONENT", f"cid_{des}", tk, {"layerId": 1, "x": 100 + tk * 20, "y": 100, "angle": 0, "attrs": {
            "Designator": des, "Footprint": "fp_0603", "Supplier Footprint": "0603",
            "Value": "100nF", "Voltage Rating": "50V", "Supplier Part": "C888111", "JLCPCB Part Class": "Extended Part",
        }}))
        tk += 1
    for des in ("R1", "R2"):
        lines.append(_rec("COMPONENT", f"cid_{des}", tk, {"layerId": 1, "x": 100 + tk * 20, "y": 200, "angle": 0, "attrs": {
            "Designator": des, "Footprint": "fp_0603", "Supplier Footprint": "0603",
            "Value": "10kΩ", "Tolerance": "±5%", "Supplier Part": "C888222", "JLCPCB Part Class": "Extended Part",
        }}))
        tk += 1
    lines.append(_rec("COMPONENT", "cid_R3", tk, {"layerId": 1, "x": 100 + tk * 20, "y": 200, "angle": 0, "attrs": {
        "Designator": "R3", "Footprint": "fp_0603", "Supplier Footprint": "0603",
        "Value": "10kΩ", "Tolerance": "±5%", "Supplier Part": "C888333", "JLCPCB Part Class": "Extended Part",
    }}))
    tk += 1
    for des in ("C5", "C6", "C7", "C8"):
        lines.append(_rec("COMPONENT", f"cid_{des}", tk, {"layerId": 1, "x": 100 + tk * 20, "y": 300, "angle": 0, "attrs": {
            "Designator": des, "Footprint": "fp_0603", "Supplier Footprint": "0603",
            "FootprintName": "C0603", "Value": "100nF",
        }}))
        tk += 1

    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "fee.epcb2", lines))
    items, rep = build_cost_down_reshape_items(doc, protected_designators={"R2"})

    assert rep.unique_extended_parts_total == 3
    assert rep.unique_extended_parts_eliminated == 2
    assert rep.eliminated_extended_part_keys == ["C888111", "C888333"]
    assert rep.estimated_feeder_savings_cny == pytest.approx(40.0)
    assert rep.missing_part_fill_count == 4
    assert "¥20/款" in rep.feeder_fee_note

    by_des = {e.designator: e for e in rep.entries}
    for des in ("C5", "C6", "C7", "C8"):
        ent = by_des[des]
        assert ent.action == "auto_swap_basic"
        assert ent.counts_toward_feeder_savings is False
        assert "推荐补齐基础库料号" in ent.plain_summary
        assert "免除换料费" not in ent.plain_summary
        assert "3 元/种" not in ent.plain_summary

    for it in items:
        assert "3 元/种" not in it["plain_summary"]
        if it["designators"][0] in ("C5", "C6", "C7", "C8"):
            assert it["finding_codes"] == ["COST_DOWN_MISSING_PART_BASIC_FILL"]
            assert it["params"]["counts_toward_feeder_savings"] is False


@pytest.mark.skipif(not LAB1_EPRU.is_file(), reason="Local Lab1.epru fixture not present")
def test_cost_down_lab1_real_board_guards_r2_and_deduplicates_feeder_savings() -> None:
    doc = parse_epcb2(LAB1_EPRU)
    items, rep = build_cost_down_reshape_items(doc)
    by_des = {e.designator: e for e in rep.entries}

    # R2 (JT3296X-1-502LF 3-pin TH pot) MUST NEVER be auto-swapped to 0402
    assert by_des["R2"].action == "manual_review_protected_passive"
    assert by_des["R2"].recommended_candidate is None
    assert "multi_pin_passive_not_2pin_smd" in by_des["R2"].guard_reasons
    assert "variable_resistor_or_potentiometer_protected" in by_des["R2"].guard_reasons
    assert "missing_or_non_smd_source_package" in by_des["R2"].guard_reasons

    # C1..C4 are 4 unique real Extended Parts -> ¥80; C5..C10 missing parts -> ¥0
    assert rep.unique_extended_parts_eliminated == 4
    assert rep.estimated_feeder_savings_cny == pytest.approx(80.0)
    assert rep.missing_part_fill_count == 6
    for des in ("C5", "C6", "C7", "C8", "C9", "C10"):
        assert by_des[des].counts_toward_feeder_savings is False
        assert "推荐补齐基础库料号" in by_des[des].plain_summary
        assert "免除换料费" not in by_des[des].plain_summary
    assert all("3 元/种" not in e.plain_summary for e in rep.entries)
    assert all("3 元/种" not in it["plain_summary"] for it in items)


# ---------------------------------------------------------------------------
# 3. pdn_impedance.py Op-Amp / Vref Exemption & Dynamic Analog Bandwidth
# ---------------------------------------------------------------------------


def test_pdn_exempts_opamp_output_and_vref_and_scales_analog_bandwidth_while_mcu_unchanged(tmp_path: Path) -> None:
    lines = [
        # Symbols with pin names for LM321, LT1009, LM317
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_lm321", "client": "t"}),
        _rec("ATTR", "a1", 1, {"parentId": "sp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "sp1", "key": "Pin Name", "value": "+IN"}),
        _rec("ATTR", "a3", 3, {"parentId": "sp2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a4", 4, {"parentId": "sp2", "key": "Pin Name", "value": "V-"}),
        _rec("ATTR", "a5", 5, {"parentId": "sp3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "a6", 6, {"parentId": "sp3", "key": "Pin Name", "value": "-IN"}),
        _rec("ATTR", "a7", 7, {"parentId": "sp4", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "a8", 8, {"parentId": "sp4", "key": "Pin Name", "value": "OUT"}),
        _rec("ATTR", "a9", 9, {"parentId": "sp4", "key": "Pin Type", "value": "OUT"}),
        _rec("ATTR", "a10", 10, {"parentId": "sp5", "key": "Pin Number", "value": "5"}),
        _rec("ATTR", "a11", 11, {"parentId": "sp5", "key": "Pin Name", "value": "V+"}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_lt1009", "client": "t"}),
        _rec("ATTR", "b1", 1, {"parentId": "vp1", "key": "Pin Number", "value": "4"}),
        _rec("ATTR", "b2", 2, {"parentId": "vp1", "key": "Pin Name", "value": "ANODE"}),
        _rec("ATTR", "b3", 3, {"parentId": "vp2", "key": "Pin Number", "value": "8"}),
        _rec("ATTR", "b4", 4, {"parentId": "vp2", "key": "Pin Name", "value": "CATHODE"}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_lm317", "client": "t"}),
        _rec("ATTR", "l1", 1, {"parentId": "lp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "l2", 2, {"parentId": "lp1", "key": "Pin Name", "value": "ADJ"}),
        _rec("ATTR", "l3", 3, {"parentId": "lp2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "l4", 4, {"parentId": "lp2", "key": "Pin Name", "value": "VIN"}),
        _rec("ATTR", "l5", 5, {"parentId": "lp3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "l6", 6, {"parentId": "lp3", "key": "Pin Name", "value": "VOUT"}),
        # Footprints
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_sot5", "client": "t"}),
        _rec("PAD", "e1", 1, {"num": "1", "centerX": -40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e2", 2, {"num": "2", "centerX": 0, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e3", 3, {"num": "3", "centerX": 40, "centerY": -40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e4", 4, {"num": "4", "centerX": 40, "centerY": 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e5", 5, {"num": "5", "centerX": -40, "centerY": 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_2p", "client": "t"}),
        _rec("PAD", "c1", 1, {"num": "1", "centerX": -30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "c2", 2, {"num": "2", "centerX": 30, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_3p", "client": "t"}),
        _rec("PAD", "r1", 1, {"num": "1", "centerX": -60, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("PAD", "r2", 2, {"num": "2", "centerX": 0, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        _rec("PAD", "r3", 3, {"num": "3", "centerX": 60, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 30, "height": 30}}),
        # Devices linking symbols
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": "dev_lm321", "client": "t"}),
        _rec("META", "META", 1, {"title": "LM321T5", "tags": ["运算放大器"], "attributes": {"Symbol": "sym_lm321", "Footprint": "fp_sot5"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": "dev_lt1009", "client": "t"}),
        _rec("META", "META", 1, {"title": "LT1009CDR", "tags": ["电压基准芯片"], "attributes": {"Symbol": "sym_lt1009", "Footprint": "fp_2p"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": "dev_lm317", "client": "t"}),
        _rec("META", "META", 1, {"title": "LM317MDT-TR", "tags": ["线性稳压器(LDO)"], "attributes": {"Symbol": "sym_lm317", "Footprint": "fp_3p"}}),
        # PCB
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_analog_pdn", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_bot", 3, {"netName": "GND", "layerId": 2, "path": _rect_poly(0, 0, 2000, 1200)}),
        # U2: LM317 LDO generating 5VOUT
        _rec("COMPONENT", "u2", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U2", "Device": "dev_lm317", "DeviceName": "LM317MDT-TR"}}),
        _rec("PAD_NET", '["PAD_NET","u2","1","r1"]', 11, {"padNet": "ADJ_NODE"}),
        _rec("PAD_NET", '["PAD_NET","u2","2","r2"]', 12, {"padNet": "12VIN"}),
        _rec("PAD_NET", '["PAD_NET","u2","3","r3"]', 13, {"padNet": "5VOUT"}),
        # U1: LT1009 precision voltage reference driving VREF_2V5
        _rec("COMPONENT", "u1", 20, {"layerId": 1, "x": 650, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "Device": "dev_lt1009", "DeviceName": "LT1009CDR"}}),
        _rec("PAD_NET", '["PAD_NET","u1","4","c1"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u1","8","c2"]', 22, {"padNet": "VREF_2V5"}),
        # U4: LM321T5 unity-gain op-amp buffer driving 2.5VOUT
        _rec("COMPONENT", "u4", 30, {"layerId": 1, "x": 1000, "y": 400, "angle": 0, "attrs": {"Designator": "U4", "Device": "dev_lm321", "DeviceName": "LM321T5"}}),
        _rec("PAD_NET", '["PAD_NET","u4","1","e1"]', 31, {"padNet": "VREF_2V5"}),
        _rec("PAD_NET", '["PAD_NET","u4","2","e2"]', 32, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u4","3","e3"]', 33, {"padNet": "2.5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","u4","4","e4"]', 34, {"padNet": "2.5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","u4","5","e5"]', 35, {"padNet": "5VOUT"}),
        # Direct MLCC caps on 2.5VOUT (C3=1uF, C4=100nF), 5VOUT (C2=1uF, C6=100nF), and VREF_2V5 (C1=100nF)
        _rec("COMPONENT", "c3", 40, {"layerId": 1, "x": 1150, "y": 400, "angle": 0, "attrs": {"Designator": "C3", "Footprint": "fp_2p", "FootprintName": "C0603", "Value": "1uF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c3","1","c1"]', 41, {"padNet": "2.5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","c3","2","c2"]', 42, {"padNet": "GND"}),
        _rec("COMPONENT", "c4", 43, {"layerId": 1, "x": 1250, "y": 400, "angle": 0, "attrs": {"Designator": "C4", "Footprint": "fp_2p", "FootprintName": "C0603", "Value": "100nF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c4","1","c1"]', 44, {"padNet": "2.5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","c4","2","c2"]', 45, {"padNet": "GND"}),
        _rec("COMPONENT", "c2", 46, {"layerId": 1, "x": 450, "y": 400, "angle": 0, "attrs": {"Designator": "C2", "Footprint": "fp_2p", "FootprintName": "C0603", "Value": "1uF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c2","1","c1"]', 47, {"padNet": "5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","c2","2","c2"]', 48, {"padNet": "GND"}),
        _rec("COMPONENT", "c6", 49, {"layerId": 1, "x": 520, "y": 400, "angle": 0, "attrs": {"Designator": "C6", "Footprint": "fp_2p", "FootprintName": "C0603", "Value": "100nF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c6","1","c1"]', 50, {"padNet": "5VOUT"}),
        _rec("PAD_NET", '["PAD_NET","c6","2","c2"]', 51, {"padNet": "GND"}),
        _rec("COMPONENT", "c1", 52, {"layerId": 1, "x": 760, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Footprint": "fp_2p", "FootprintName": "C0603", "Value": "100nF", "Voltage Rating": "50V"}}),
        _rec("PAD_NET", '["PAD_NET","c1","1","c1"]', 53, {"padNet": "VREF_2V5"}),
        _rec("PAD_NET", '["PAD_NET","c1","2","c2"]', 54, {"padNet": "GND"}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "analog.epcb2", lines))

    rep = analyze_pdn_impedance(doc, num_points=128)
    assert rep["board_speed_profile"] == "analog_or_low_speed"
    assert "analog_or_low_speed" in rep["override_note"]
    assert rep["model_transparency"]["assumed_parameters"]["board_speed_profile"] == "analog_or_low_speed"

    # 2.5VOUT driven by LM321 op-amp output -> strictly exempt, zero MLCC additions, stability warning emitted
    r_2v5 = rep["rails"]["2.5VOUT"]
    assert r_2v5["driver_class"] == "opamp_output"
    assert r_2v5["pdn_digital_cap_exempt"] is True
    assert r_2v5["optimization"]["recommended_additions"] == []
    opamp_f = next(f for f in rep["findings"] if f["net_name"] == "2.5VOUT")
    assert opamp_f["code"] == "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK"
    assert "R_iso" in opamp_f["message"]
    assert opamp_f["metrics"]["existing_cap_count"] == 2
    assert opamp_f["metrics"]["existing_total_nominal_uf"] == pytest.approx(1.1, abs=1e-3)

    # VREF_2V5 driven by LT1009 voltage reference -> strictly exempt, zero MLCC additions
    rep_vref = analyze_pdn_impedance(doc, power_net="VREF_2V5", num_points=128)
    assert rep_vref["driver_class"] == "voltage_reference"
    assert rep_vref["pdn_digital_cap_exempt"] is True
    assert rep_vref["optimization"]["recommended_additions"] == []
    assert any(f["code"] == "PDN_ANALOG_DRIVER_EXEMPT" for f in rep_vref["findings"])

    # 5VOUT analog LDO rail scales f_pdn_max_mhz <= 10 MHz and conservative transient current
    r_5v = rep["rails"]["5VOUT"]
    assert r_5v["f_pdn_max_mhz"] <= 10.0
    assert r_5v["transient_current_a"] <= 0.15
    assert r_5v["meets_target"] is True

    # Direct targeted rendering on exempt op-amp rail succeeds cleanly
    rep_2v5_only = analyze_pdn_impedance(doc, power_net="2.5VOUT", num_points=64)
    assert "<svg" in render_pdn_svg_html(rep_2v5_only)
    assert render_pdn_png(rep_2v5_only).startswith(b"\x89PNG\r\n\x1a\n")

    # Digital MCU regression: Case 5 still runs full 100 MHz PDN optimization cleanly
    c5_doc = parse_epcb2(find_epcb2_files(CASE5_DIR)[0])
    rep_c5 = analyze_pdn_impedance(c5_doc, num_points=128)
    assert rep_c5["board_speed_profile"] in ("digital_mcu_or_rf", "high_speed_soc")
    r_3v3 = rep_c5["rails"]["3V3"]
    assert r_3v3["pdn_digital_cap_exempt"] is False
    assert r_3v3["f_pdn_max_mhz"] == pytest.approx(100.0)
    assert len(r_3v3["optimization"]["recommended_additions"]) >= 1


@pytest.mark.skipif(not LAB1_EPRU.is_file(), reason="Local Lab1.epru fixture not present")
def test_pdn_lab1_real_board_exempts_lm321_2v5out_and_adapts_5vout() -> None:
    doc = parse_epcb2(LAB1_EPRU)
    rep = analyze_pdn_impedance(doc, num_points=128)

    assert rep["board_speed_profile"] == "analog_or_low_speed"
    r_2v5 = rep["rails"]["2.5VOUT"]
    assert r_2v5["driver_class"] == "opamp_output"
    assert r_2v5["pdn_digital_cap_exempt"] is True
    assert r_2v5["optimization"]["recommended_additions"] == []

    op_finding = next(f for f in rep["findings"] if f["net_name"] == "2.5VOUT")
    assert op_finding["code"] == "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK"
    assert "U4" in op_finding["designators"]
    assert op_finding["metrics"]["existing_cap_count"] == 4
    assert op_finding["metrics"]["existing_total_nominal_uf"] == pytest.approx(1.3, abs=1e-3)

    r_5v = rep["rails"]["5VOUT"]
    assert r_5v["f_pdn_max_mhz"] <= 10.0
    assert r_5v["meets_target"] is True
    assert r_5v["optimization"]["recommended_additions"] == []


# ---------------------------------------------------------------------------
# 4. analyzer.py Through-Hole Pad Return Path & Endpoint Antipad Guard + Case 2
# ---------------------------------------------------------------------------


def test_analyzer_th_sma_eliminates_false_positives_without_weakening_mid_trace_or_case2(tmp_path: Path) -> None:
    # Synthetic 2-layer board:
    # - Through-hole SMA U5 at (800, 400): center signal pad radius = 49 mil, 4 TH GND legs (L12 + hole), ZERO GND vias!
    # - L2 GND pour covers whole board EXCEPT a 60 mil clearance cutout around U5 signal pin (60 <= 49 + 15 = 64 mil!)
    # - RF trace runs from (300, 400) -> (800, 400) into U5 signal pad
    cutout_x0, cutout_x1, cutout_y0, cutout_y1 = 740.0, 860.0, 340.0, 460.0
    pour_with_antipad = [
        [0, 0, "L", 1200, 0, 1200, 800, 0, 800, 0, 0],
        [cutout_x0, cutout_y0, "L", cutout_x1, cutout_y0, cutout_x1, cutout_y1, cutout_x0, cutout_y1, cutout_x0, cutout_y0],
    ]
    base_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_sma_th", "client": "t"}),
        _rec("META", "META", 1, {"title": "SMA-TH"}),
        _rec("PAD", "s5", 2, {"num": "5", "centerX": 0, "centerY": 0, "layerId": 12, "hole": {"holeType": "ROUND", "width": 59, "height": 59}, "defaultPad": {"padType": "ELLIPSE", "width": 98, "height": 98}}),
        _rec("PAD", "s1", 3, {"num": "1", "centerX": -100, "centerY": -100, "layerId": 12, "hole": {"holeType": "ROUND", "width": 59, "height": 59}, "defaultPad": {"padType": "ELLIPSE", "width": 98, "height": 98}}),
        _rec("PAD", "s2", 4, {"num": "2", "centerX": -100, "centerY": 100, "layerId": 12, "hole": {"holeType": "ROUND", "width": 59, "height": 59}, "defaultPad": {"padType": "ELLIPSE", "width": 98, "height": 98}}),
        _rec("PAD", "s3", 5, {"num": "3", "centerX": 100, "centerY": -100, "layerId": 12, "hole": {"holeType": "ROUND", "width": 59, "height": 59}, "defaultPad": {"padType": "ELLIPSE", "width": 98, "height": 98}}),
        _rec("PAD", "s4", 6, {"num": "4", "centerX": 100, "centerY": 100, "layerId": 12, "hole": {"holeType": "ROUND", "width": 59, "height": 59}, "defaultPad": {"padType": "ELLIPSE", "width": 98, "height": 98}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_sma_th", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": pour_with_antipad}),
        _rec("COMPONENT", "u5", 10, {"layerId": 1, "x": 800, "y": 400, "angle": 0, "attrs": {"Designator": "U5", "Footprint": "fp_sma_th", "DeviceName": "SMA-KWE"}}),
        _rec("PAD_NET", '["PAD_NET","u5","5","s5"]', 11, {"padNet": "RF_SIG"}),
        _rec("PAD_NET", '["PAD_NET","u5","1","s1"]', 12, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u5","2","s2"]', 13, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u5","3","s3"]', 14, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u5","4","s4"]', 15, {"padNet": "GND"}),
        _rec("LINE", "rf_1", 20, {"netName": "RF_SIG", "layerId": 1, "startX": 300, "startY": 400, "endX": 800, "endY": 400, "width": 30}),
    ]
    doc_clean = parse_epcb2(_write_pcb(tmp_path / "pcb" / "sma_clean.epcb2", base_lines))
    rep_clean = analyze_rf_pcb(doc_clean, net_name="RF_SIG", freq_ghz=2.45)

    assert not any(d.code == "HIGH_GND_RETURN_INDUCTANCE" for d in rep_clean.defects)
    assert not any(d.code == "REF_GND_SPLIT" for d in rep_clean.defects)
    assert rep_clean.split_count == 0

    # Hard-constraint clamp verification:
    # (a) mid-trace split at x=[450, 520] MUST STILL be caught
    # (b) oversized endpoint cutout extending to pad_radius + 45 mil (x=706..894) MUST STILL be caught!
    pour_with_mid_split = [
        [0, 0, "L", 1200, 0, 1200, 800, 0, 800, 0, 0],
        [cutout_x0, cutout_y0, "L", cutout_x1, cutout_y0, cutout_x1, cutout_y1, cutout_x0, cutout_y1, cutout_x0, cutout_y0],
        [450, 300, "L", 520, 300, 520, 500, 450, 500, 450, 300],
    ]
    split_lines = [
        ln if '"gnd_l2"' not in ln else _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": pour_with_mid_split})
        for ln in base_lines
    ]
    doc_split = parse_epcb2(_write_pcb(tmp_path / "pcb" / "sma_midsplit.epcb2", split_lines))
    rep_split = analyze_rf_pcb(doc_split, net_name="RF_SIG", freq_ghz=2.45)
    assert rep_split.split_count == 1
    assert any(d.code == "REF_GND_SPLIT" for d in rep_split.defects)

    pour_with_oversized_ep_gap = [
        [0, 0, "L", 1200, 0, 1200, 800, 0, 800, 0, 0],
        [706, 306, "L", 894, 306, 894, 494, 706, 494, 706, 306],
    ]
    ov_lines = [
        ln if '"gnd_l2"' not in ln else _rec("POUR", "gnd_l2", 3, {"netName": "GND", "layerId": 2, "path": pour_with_oversized_ep_gap})
        for ln in base_lines
    ]
    doc_ov = parse_epcb2(_write_pcb(tmp_path / "pcb" / "sma_ovgap.epcb2", ov_lines))
    rep_ov = analyze_rf_pcb(doc_ov, net_name="RF_SIG", freq_ghz=2.45)
    assert rep_ov.split_count == 1
    assert any(d.code == "REF_GND_SPLIT" for d in rep_ov.defects)

    # Case 2 (lora_subg_split_gnd) STRICT protection: exact REF_GND_SPLIT & HIGH_GND_RETURN_INDUCTANCE intact
    c2_doc = parse_epcb2(find_epcb2_files(CASE2_DIR)[0])
    rep_c2 = analyze_rf_pcb(c2_doc, net_name="LORA_RF", freq_ghz=0.868, stackup_name=None)
    c2_codes = {d.code for d in rep_c2.defects}
    assert "REF_GND_SPLIT" in c2_codes
    assert "HIGH_GND_RETURN_INDUCTANCE" in c2_codes
    assert rep_c2.split_count >= 1


@pytest.mark.skipif(not LAB1_EPRU.is_file(), reason="Local Lab1.epru fixture not present")
def test_analyzer_lab1_real_board_u5_sma_zero_th_false_positives() -> None:
    doc = parse_epcb2(LAB1_EPRU)
    rep = analyze_rf_pcb(doc, net_name="$1N30", freq_ghz=2.45)

    assert rep.split_count == 0
    assert not any(d.code == "REF_GND_SPLIT" for d in rep.defects)
    u5_ind = [d for d in rep.defects if d.code == "HIGH_GND_RETURN_INDUCTANCE" and d.metrics.get("component") == "U5"]
    assert u5_ind == []
    assert all("inf mil" not in d.message for d in rep.defects)


# ---------------------------------------------------------------------------
# 5. R3 (FRC0603F3601TS) 4-Digit EIA Decode & No-Value Regression
# ---------------------------------------------------------------------------


def test_r3_frc0603f3601ts_4digit_eia_and_no_value_decode() -> None:
    # 4-digit EIA code "3601" -> 360 * 10^1 = 3600.0 Ohm
    assert _decode_eia_digit_code("3601", 1.0) == pytest.approx(3600.0)

    # R3 without schematic Value (preserving Lab1 LCSC/MPN metadata) -> 3600.0 Ohm
    r3_no_val = ComponentPrimitive(
        id="r3_test",
        ticket=0,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator="R3",
        attrs={
            "Designator": "R3",
            "DeviceName": "FRC0603F3601TS",
            "Manufacturer Part": "FRC0603F3601TS",
            "LCSC Part Name": "3.6kΩ ±1% 100mW 厚膜电阻",
            "Supplier Footprint": "0603",
        },
    )
    assert parse_resistance_ohm(r3_no_val) == pytest.approx(3600.0)

    # Bare MPN only (NO Value AND NO LCSC Part Name) -> FOJAN FRC0603F3601TS must still decode to 3.6k Ohm
    r3_bare_mpn = ComponentPrimitive(
        id="r3_bare_mpn",
        ticket=0,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator="R3",
        attrs={
            "Designator": "R3",
            "Manufacturer Part": "FRC0603F3601TS",
            "Supplier Footprint": "0603",
        },
    )
    assert parse_resistance_ohm(r3_bare_mpn) == pytest.approx(3600.0)

    if LAB1_EPRU.is_file():
        doc = parse_epcb2(LAB1_EPRU)
        r3_orig = next(c for c in doc.components.values() if c.designator == "R3")
        r3_stripped = ComponentPrimitive(
            id=r3_orig.id,
            ticket=r3_orig.ticket,
            layer_id=r3_orig.layer_id,
            x=r3_orig.x,
            y=r3_orig.y,
            angle=r3_orig.angle,
            designator=r3_orig.designator,
            attrs={k: v for k, v in r3_orig.attrs.items() if k != "Value"},
        )
        assert parse_resistance_ohm(r3_stripped) == pytest.approx(3600.0)


def test_lcsc_pricing_dedup_and_missing_part_alignment_with_cost_down(tmp_path: Path) -> None:
    """Ensure `lcsc_pricing` matches `cost_down` deduplicated Extended Part savings and excludes Missing Part fills."""
    from rf_pilot.engine.lcsc_pricing import enrich_reshape_items_with_lcsc_pricing

    lines = [
        _rec("DOCHEAD", "d1", 1, {"docType": "PCB"}),
        _rec("OUTLINE", "o1", 2, {"path": [[0, 0, "L", 1000, 0, 1000, 1000, 0, 1000, 0, 0]]}),
        # Two resistors sharing the SAME Extended Part SKU (C9991111) -> 1 unique Extended Part (-20 CNY, NOT -40)
        _rec("COMPONENT", "r1", 3, {
            "x": 200, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R1", "Value": "10k", "Supplier Part": "C9991111",
                "Manufacturer Part": "EXT_10K_0603", "JLCPCB Part Class": "Extended Part",
                "Supplier Footprint": "0603",
            },
        }),
        _rec("PAD", "r1_p1", 4, {"netName": "VCC", "layerId": 1, "num": "1", "centerX": 180, "centerY": 200, "parentId": "r1"}),
        _rec("PAD", "r1_p2", 5, {"netName": "N1", "layerId": 1, "num": "2", "centerX": 220, "centerY": 200, "parentId": "r1"}),
        _rec("COMPONENT", "r2", 6, {
            "x": 400, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R2", "Value": "10k", "Supplier Part": "C9991111",
                "Manufacturer Part": "EXT_10K_0603", "JLCPCB Part Class": "Extended Part",
                "Supplier Footprint": "0603",
            },
        }),
        _rec("PAD", "r2_p1", 7, {"netName": "VCC", "layerId": 1, "num": "1", "centerX": 380, "centerY": 200, "parentId": "r2"}),
        _rec("PAD", "r2_p2", 8, {"netName": "N2", "layerId": 1, "num": "2", "centerX": 420, "centerY": 200, "parentId": "r2"}),
        # Missing Supplier Part capacitor -> recommended Basic fill, MUST NOT count toward Extended Part fee savings
        _rec("COMPONENT", "c1", 9, {
            "x": 600, "y": 200, "layerId": 1, "attrs": {
                "Designator": "C1", "Value": "100nF", "Supplier Footprint": "0603",
            },
        }),
        _rec("PAD", "c1_p1", 10, {"netName": "VCC", "layerId": 1, "num": "1", "centerX": 580, "centerY": 200, "parentId": "c1"}),
        _rec("PAD", "c1_p2", 11, {"netName": "GND", "layerId": 1, "num": "2", "centerX": 620, "centerY": 200, "parentId": "c1"}),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "dedup_cost.epcb2", lines))
    cd_items, cd_rep = build_cost_down_reshape_items(doc, allow_live_lookup=False)
    pricing_summary = enrich_reshape_items_with_lcsc_pricing(cd_items, board_qty=5, offline_only=True)

    assert cd_rep.unique_extended_parts_eliminated == 1
    assert cd_rep.estimated_feeder_savings_cny == pytest.approx(20.0)
    assert cd_rep.missing_part_fill_count == 1
    assert pricing_summary["extended_parts_saved_count"] == 1
    assert pricing_summary["extended_part_fee_delta_cny"] == pytest.approx(-20.0)


def test_rt003_ldo_and_buck_with_bandgap_description_not_exempted_from_pdn(tmp_path: Path) -> None:
    """RT-003: Real LDO/Buck regulators mentioning internal voltage reference in Description must NOT be exempted as voltage_reference."""
    lines = [
        _rec("DOCHEAD", "d1", 1, {"docType": "PCB"}),
        _rec("OUTLINE", "o1", 2, {"path": [[0, 0, "L", 2000, 0, 2000, 1500, 0, 1500, 0, 0]]}),
        _rec("LAYER", "l1", 3, {"layerId": 1, "layerType": "TOP", "use": True}),
        _rec("LAYER", "l2", 4, {"layerId": 2, "layerType": "BOTTOM", "use": True}),
        _rec("POUR", "p_gnd", 5, {"netName": "GND", "layerId": 2, "path": [[20, 20, "L", 1980, 20, 1980, 1480, 20, 1480, 20, 20]]}),
        _rec("COMPONENT", "u1", 10, {
            "x": 400, "y": 400, "layerId": 1, "attrs": {
                "Designator": "U1", "DeviceName": "AMS1117-3.3", "Manufacturer Part": "AMS1117-3.3",
                "Description": "1A LDO 线性稳压器 内置高精度电压基准",
            },
        }),
        _rec("PAD", "u1_p1", 11, {"netName": "GND", "layerId": 1, "num": "1", "centerX": 350, "centerY": 400, "parentId": "u1"}),
        _rec("PAD", "u1_p2", 12, {"netName": "3V3", "layerId": 1, "num": "2", "centerX": 400, "centerY": 400, "parentId": "u1"}),
        _rec("PAD", "u1_p3", 13, {"netName": "5V", "layerId": 1, "num": "3", "centerX": 450, "centerY": 400, "parentId": "u1"}),
        _rec("COMPONENT", "u2", 20, {
            "x": 900, "y": 400, "layerId": 1, "attrs": {
                "Designator": "U2", "DeviceName": "TPS5430DDAR", "Manufacturer Part": "TPS5430DDAR",
                "Description": "3A Buck DC-DC 降压稳压器 内置1.221V基准电压",
            },
        }),
        _rec("PAD", "u2_p1", 21, {"netName": "5V", "layerId": 1, "num": "8", "centerX": 850, "centerY": 400, "parentId": "u2"}),
        _rec("PAD", "u2_p2", 22, {"netName": "12V", "layerId": 1, "num": "7", "centerX": 900, "centerY": 400, "parentId": "u2"}),
        _rec("PAD", "u2_p3", 23, {"netName": "GND", "layerId": 1, "num": "6", "centerX": 950, "centerY": 400, "parentId": "u2"}),
    ]
    pcb_path = _write_pcb(tmp_path / "pcb" / "ldo_buck_vref_desc.epcb2", lines)
    doc = parse_epcb2(pcb_path)
    doc.component_pin_meta["u1"] = {"1": {"name": "GND", "type": "POWER"}, "2": {"name": "VOUT", "type": "OUT"}, "3": {"name": "VIN", "type": "POWER"}}
    doc.component_pin_meta["u2"] = {"8": {"name": "VOUT", "type": "OUT"}, "7": {"name": "VIN", "type": "POWER"}, "6": {"name": "GND", "type": "POWER"}}

    res_3v3 = analyze_pdn_impedance(doc, power_net="3V3")
    res_5v = analyze_pdn_impedance(doc, power_net="5V")
    assert res_3v3["driver_class"] != "voltage_reference"
    assert res_3v3["pdn_digital_cap_exempt"] is False
    assert res_5v["driver_class"] != "voltage_reference"
    assert res_5v["pdn_digital_cap_exempt"] is False


def test_rt005_partial_sku_elimination_and_array_blank_package_guards(tmp_path: Path) -> None:
    """RT-005: Partial SKU elimination must report 0 feeder savings in BOTH cost_down and lcsc_pricing; 0603x4 / blank-pkg / 3314 blocked."""
    from rf_pilot.engine.lcsc_pricing import enrich_reshape_items_with_lcsc_pricing

    lines = [
        _rec("DOCHEAD", "d1", 1, {"docType": "PCB"}),
        _rec("OUTLINE", "o1", 2, {"path": [[0, 0, "L", 1200, 0, 1200, 1200, 0, 1200, 0, 0]]}),
        # R10 (5%) & R11 (0.1% precision exempt) share Extended SKU C999999 -> partially eliminated -> 0 CNY feeder savings
        _rec("COMPONENT", "r10", 3, {
            "x": 200, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R10", "Value": "10k", "Supplier Part": "C999999",
                "Manufacturer Part": "EXT_10K", "JLCPCB Part Class": "Extended Part", "Supplier Footprint": "0603",
            },
        }),
        _rec("PAD", "r10_p1", 4, {"netName": "VCC", "layerId": 1, "num": "1", "centerX": 180, "centerY": 200, "parentId": "r10"}),
        _rec("PAD", "r10_p2", 5, {"netName": "N1", "layerId": 1, "num": "2", "centerX": 220, "centerY": 200, "parentId": "r10"}),
        _rec("COMPONENT", "r11", 6, {
            "x": 400, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R11", "Value": "10k", "Tolerance": "±0.1%", "Supplier Part": "C999999",
                "Manufacturer Part": "EXT_10K", "JLCPCB Part Class": "Extended Part", "Supplier Footprint": "0603",
            },
        }),
        _rec("PAD", "r11_p1", 7, {"netName": "VCC", "layerId": 1, "num": "1", "centerX": 380, "centerY": 200, "parentId": "r11"}),
        _rec("PAD", "r11_p2", 8, {"netName": "N2", "layerId": 1, "num": "2", "centerX": 420, "centerY": 200, "parentId": "r11"}),
        # Guard bypass regressions on bare components without embedded pads:
        _rec("COMPONENT", "r9d", 9, {
            "x": 600, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R9D", "Value": "10k", "FootprintName": "0603x4",
                "Description": "10k 4-element 0603x4", "Supplier Part": "C888001", "JLCPCB Part Class": "Extended Part",
            },
        }),
        _rec("COMPONENT", "r8", 10, {
            "x": 800, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R8", "Value": "10k", "Manufacturer Part": "FOO0603BAR103",
                "Supplier Part": "C888002", "JLCPCB Part Class": "Extended Part",
            },
        }),
        _rec("COMPONENT", "r7", 11, {
            "x": 1000, "y": 200, "layerId": 1, "attrs": {
                "Designator": "R7", "Value": "10k", "Manufacturer Part": "3314J-1-103E",
                "Description": "Bourns 3314J 10k 4mm SMD Variable", "Package": "0603",
                "Supplier Part": "C888003", "JLCPCB Part Class": "Extended Part",
            },
        }),
    ]
    doc = parse_epcb2(_write_pcb(tmp_path / "pcb" / "rt005_guards.epcb2", lines))
    cd_items, cd_rep = build_cost_down_reshape_items(doc, allow_live_lookup=False)
    by_des = {e.designator: e for e in cd_rep.entries}

    assert by_des["R9D"].action == "manual_review_protected_passive"
    assert by_des["R8"].action == "manual_review_protected_passive"
    assert by_des["R7"].action == "manual_review_protected_passive"
    assert cd_rep.unique_extended_parts_eliminated == 0
    assert cd_rep.estimated_feeder_savings_cny == pytest.approx(0.0)

    pricing_summary = enrich_reshape_items_with_lcsc_pricing(cd_items, board_qty=5, offline_only=True)
    assert pricing_summary["extended_parts_saved_count"] == 0
    assert pricing_summary["extended_part_fee_delta_cny"] == pytest.approx(0.0)
