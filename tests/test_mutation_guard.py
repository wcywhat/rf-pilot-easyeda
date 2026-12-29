"""Comprehensive regression tests for `rf_pilot.engine.mutation_guard` and executor hooks.

Covers:
1. Full-board `(DESIGNATOR, PIN) -> NET` blast-radius detection (e.g. authorized U4 swap
   catching silent collateral drift on D3/D4/R8/R9) & atomic rollback.
2. ERC / DRC / Preflight signature-level multiset diff catching masked regressions
   (total error count drops 2 -> 1 while a new error signature was silently introduced).
3. Same-package pad-geometry compatibility pre-check (SOT-23-5 rotation match, pitch/span
   mismatch, pad-size mismatch, exposed-pad count mismatch, and pin-order permutation).
4. Live integration hooks in `self_heal.verify_and_self_heal_pcb`,
   `reshape_executor.execute_board_reshape`, and `dfm_thermal_fixer.apply_dfm_and_thermal_fix`.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.dfm_thermal_fixer import apply_dfm_and_thermal_fix
from rf_pilot.engine.mutation_guard import (
    PadNetSnapshot,
    check_pad_geometry_compatibility,
    diff_diagnostic_signatures,
    evaluate_reshape_mutation_guard,
    extract_component_pad_geometry,
    extract_drc_signatures,
    extract_erc_signatures,
    extract_preflight_signatures,
    snapshot_pad_nets,
    verify_pad_net_blast_radius,
)
from rf_pilot.engine.reshape_executor import execute_board_reshape
from rf_pilot.engine.reshape_planner import plan_board_reshape
from rf_pilot.engine.self_heal import verify_and_self_heal_pcb
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_4LAYER = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _sot23_5_pads_mil(pitch_mil: float = 37.4, row_span_mil: float = 102.4, pw: float = 23.6, ph: float = 43.3) -> list[dict[str, Any]]:
    """Standard SOT-23-5 pad cloud centered at origin (pins 1-3 bottom row, pins 4-5 top row)."""
    hy = row_span_mil / 2.0
    return [
        {"pin": "1", "cx_mil": -pitch_mil, "cy_mil": -hy, "width_mil": pw, "height_mil": ph},
        {"pin": "2", "cx_mil": 0.0, "cy_mil": -hy, "width_mil": pw, "height_mil": ph},
        {"pin": "3", "cx_mil": pitch_mil, "cy_mil": -hy, "width_mil": pw, "height_mil": ph},
        {"pin": "4", "cx_mil": pitch_mil, "cy_mil": hy, "width_mil": pw, "height_mil": ph},
        {"pin": "5", "cx_mil": -pitch_mil, "cy_mil": hy, "width_mil": pw, "height_mil": ph},
    ]


# ---------------------------------------------------------------------------
# 1. Blast-Radius Guard & Atomic Rollback Tests
# ---------------------------------------------------------------------------


def test_blast_radius_catches_collateral_drift_on_untouched_components() -> None:
    """Authorizing U4 must STILL catch silent pad-net shifts on D3, D4, R8, R9."""
    before = PadNetSnapshot(
        pad_nets={
            ("U4", "1"): "VIN_5V",
            ("U4", "2"): "GND",
            ("U4", "3"): "3V3",
            ("D3", "1"): "LED_TX",
            ("D4", "1"): "LED_RX",
            ("R8", "2"): "I2C_SDA",
            ("R9", "2"): "I2C_SCL",
        },
        designators=frozenset({"U4", "D3", "D4", "R8", "R9"}),
        pad_count=7,
    )
    after = PadNetSnapshot(
        pad_nets={
            ("U4", "1"): "VIN_5V",
            ("U4", "2"): "GND",
            ("U4", "3"): "3V3_LDO",   # Authorized change on U4
            ("D3", "1"): "3V3_LDO",   # Collateral drift!
            ("D4", "1"): "",          # Collateral dropped net!
            ("R8", "2"): "GND",       # Collateral drift!
            ("R9", "2"): "I2C_SDA",   # Collateral drift!
        },
        designators=frozenset({"U4", "D3", "D4", "R8", "R9"}),
        pad_count=7,
    )

    rep = verify_pad_net_blast_radius(before, after, authorized_designators={"U4"})
    assert rep["passed"] is False
    assert rep["authorized_changes_count"] == 1
    assert rep["unauthorized_drift_count"] == 4
    assert rep["unauthorized_designators"] == ["D3", "D4", "R8", "R9"]
    assert "BLAST-RADIUS VIOLATION" in rep["summary"]


def test_blast_radius_passes_when_only_authorized_and_new_parts_change() -> None:
    before = PadNetSnapshot(
        pad_nets={("U1", "1"): "3V3", ("U1", "2"): "GND", ("R1", "1"): "SIG_A"},
        designators=frozenset({"U1", "R1"}),
        pad_count=3,
    )
    after = PadNetSnapshot(
        pad_nets={
            ("U1", "1"): "3V3",
            ("U1", "2"): "GND",
            ("U1", "22"): "U1_VCAP_22",
            ("R1", "1"): "SIG_A",
            ("C99", "1"): "U1_VCAP_22",
            ("C99", "2"): "GND",
        },
        designators=frozenset({"U1", "R1", "C99"}),
        pad_count=6,
    )

    rep = verify_pad_net_blast_radius(before, after, authorized_designators={"U1"}, allow_new_designators=True)
    assert rep["passed"] is True
    assert rep["unauthorized_drift_count"] == 0
    assert rep["added_designators"] == ["C99"]


def test_blast_radius_catches_unauthorized_component_removal() -> None:
    before = PadNetSnapshot(
        pad_nets={("U1", "1"): "3V3", ("R8", "1"): "SDA"},
        designators=frozenset({"U1", "R8"}),
        pad_count=2,
    )
    after = PadNetSnapshot(
        pad_nets={("U1", "1"): "3V3"},
        designators=frozenset({"U1"}),
        pad_count=1,
    )
    rep = verify_pad_net_blast_radius(before, after, authorized_designators={"U1"})
    assert rep["passed"] is False
    assert rep["unauthorized_removed_components"] == ["R8"]


def test_evaluate_reshape_mutation_guard_auto_rolls_back_real_epcb2(tmp_path: Path) -> None:
    """Corrupting an untouched component's pad net triggers atomic rollback to clean backup."""
    src_copy = tmp_path / "src_proj"
    shutil.copytree(CASE_4LAYER, src_copy)
    epcb2 = next(src_copy.rglob("*.epcb2"))
    before_doc = parse_epcb2(epcb2)
    before_snap = snapshot_pad_nets(before_doc)

    # Pick an untouched component (any component with >= 1 named pad)
    victim_cid, victim_pad = next(
        (cid, p)
        for cid, c in sorted(before_doc.components.items())
        if c.designator
        for p in before_doc.pads.values()
        if p.id.startswith(cid[:6]) and p.net_name
    )
    victim_des = before_doc.components[victim_cid].designator
    orig_net = victim_pad.net_name

    # Mutate victim pad net inside an isolated patched dir (unauthorized: only U999 authorized)
    patched_dir = tmp_path / "patched_proj"
    patcher = SafeEpcb2Patcher(before_doc)
    patcher.update_pad_net(victim_cid, str(victim_pad.num), new_net="CORRUPTED_NET_XYZ")
    patched_epcb2 = patcher.write_to_project(patched_dir)
    corrupted_doc = parse_epcb2(patched_epcb2)
    assert snapshot_pad_nets(corrupted_doc).pad_nets[(victim_des.upper(), str(victim_pad.num))] == "CORRUPTED_NET_XYZ"

    guard = evaluate_reshape_mutation_guard(
        before_snap,
        corrupted_doc,
        executed_items=[{"item_id": "RSH-001", "execution_mode": "bom_3way_sync", "designator": "U999"}],
        selected_items=[{"item_id": "RSH-001", "execution_mode": "bom_3way_sync", "params": {"designator": "U999"}}],
        before_findings=[],
        after_findings=[],
        patched_proj_dir=patched_dir,
        backup_proj_dir=src_copy,
        auto_rollback=True,
    )
    assert guard["passed"] is False
    assert guard["rolled_back"] is True
    assert victim_des.upper() in guard["blast_radius"]["unauthorized_designators"]

    # Patched directory must now be restored to the exact original netlist
    restored_epcb2 = next(patched_dir.rglob("*.epcb2"))
    restored_snap = snapshot_pad_nets(parse_epcb2(restored_epcb2))
    assert restored_snap.pad_nets[(victim_des.upper(), str(victim_pad.num))] == orig_net


# ---------------------------------------------------------------------------
# 2. ERC / DRC / Preflight Signature-Level Set Diff Tests
# ---------------------------------------------------------------------------


def test_drc_signature_diff_catches_masked_regression_2_to_1() -> None:
    """Count dropping 2 -> 1 must STILL fail as masked_regression when a new signature appears."""
    before_drc = {
        "drcDetail": [
            {
                "name": "Clearance Error",
                "list": [
                    {
                        "name": "Track to Pad",
                        "list": [
                            {"layer": "TopLayer", "net1": "3V3", "net2": "GND", "x": 120.2, "y": 330.1},
                            {"layer": "TopLayer", "net1": "UART_TX", "net2": "GND", "x": 410.0, "y": 210.0},
                        ],
                    }
                ],
            }
        ]
    }
    after_drc = {
        "drcDetail": [
            {
                "name": "Short Circuit",
                "list": [
                    {
                        "name": "Pad to Track",
                        "list": [
                            {"layer": "TopLayer", "net1": "5V", "net2": "GND", "x": 800.0, "y": 500.0},
                        ],
                    }
                ],
            }
        ]
    }
    diff = diff_diagnostic_signatures(
        extract_drc_signatures(before_drc),
        extract_drc_signatures(after_drc),
        kind="DRC",
    )
    assert diff["before_count"] == 2
    assert diff["after_count"] == 1
    assert diff["net_delta"] == -1
    assert diff["resolved_count"] == 2
    assert diff["introduced_count"] == 1
    assert diff["regression_detected"] is True
    assert diff["masked_regression"] is True
    assert diff["passed"] is False


def test_drc_signature_diff_handles_coord_jitter_and_multiset_growth() -> None:
    """Sub-5mil jitter maps to the same signature; duplicate count 1 -> 2 is caught."""
    b_drc = [{"name": "Clearance Error", "list": [{"name": "Track", "list": [{"layer": "L1", "net1": "3V3", "x": 120.2, "y": 330.1}]}]}]
    a_same = [{"name": "Clearance Error", "list": [{"name": "Track", "list": [{"layer": "L1", "net1": "3V3", "x": 121.3, "y": 329.4}]}]}]
    a_dup = [
        {
            "name": "Clearance Error",
            "list": [
                {
                    "name": "Track",
                    "list": [
                        {"layer": "L1", "net1": "3V3", "x": 120.2, "y": 330.1},
                        {"layer": "L1", "net1": "3V3", "x": 121.0, "y": 330.0},
                    ],
                }
            ],
        }
    ]
    d_same = diff_diagnostic_signatures(extract_drc_signatures(b_drc), extract_drc_signatures(a_same))
    assert d_same["passed"] is True and d_same["persisted_count"] == 1 and d_same["introduced_count"] == 0

    d_dup = diff_diagnostic_signatures(extract_drc_signatures(b_drc), extract_drc_signatures(a_dup))
    assert d_dup["passed"] is False and d_dup["introduced_count"] == 1


def test_erc_and_preflight_signature_diffs() -> None:
    erc_b = [{"type": "error", "rule": "UNCONNECTED_PIN", "primitives": [{"name": "U1:3"}, {"name": "U1:4"}]}]
    erc_a = [{"type": "error", "rule": "UNCONNECTED_PIN", "primitives": [{"name": "U1:3"}]}, {"type": "error", "rule": "POWER_SHORT", "primitives": [{"name": "U4:2"}]}]
    ediff = diff_diagnostic_signatures(extract_erc_signatures(erc_b), extract_erc_signatures(erc_a), kind="ERC")
    assert ediff["before_count"] == 2 and ediff["after_count"] == 2
    assert ediff["introduced_count"] == 1 and ediff["masked_regression"] is True and ediff["passed"] is False

    pf_b = [{"severity": "WARNING", "code": "SILKSCREEN_OVERLAP_PAD", "designators": ["R1"], "location_mil": [100, 200]}]
    pf_a = [{"severity": "CRITICAL", "code": "UNROUTED_NET", "net_name": "3V3", "designators": ["U4"]}]
    pdiff = diff_diagnostic_signatures(extract_preflight_signatures(pf_b), extract_preflight_signatures(pf_a), kind="PREFLIGHT")
    assert pdiff["passed"] is False and pdiff["masked_regression"] is True and pdiff["introduced_count"] == 1


# ---------------------------------------------------------------------------
# 3. Same-Package Pad-Geometry Compatibility Pre-Check Tests
# ---------------------------------------------------------------------------


def test_pad_geometry_compatible_under_90deg_rotation_and_translation() -> None:
    src = _sot23_5_pads_mil()
    # Rotate target pads +90° and translate by (+500, -300) mil
    tgt_rot90 = [
        {
            "pin": p["pin"],
            "cx_mil": -p["cy_mil"] + 500.0,
            "cy_mil": p["cx_mil"] - 300.0,
            "width_mil": p["height_mil"],
            "height_mil": p["width_mil"],
        }
        for p in src
    ]
    res = check_pad_geometry_compatibility(src, tgt_rot90)
    assert res["compatible"] is True
    assert res["reason"] == "COMPATIBLE"
    assert res["max_center_delta_mil"] <= 0.1
    assert res["rotation_compensation_deg"] in (90.0, 270.0)


def test_pad_geometry_detects_same_package_pitch_and_span_mismatch() -> None:
    """Two footprints both named SOT-23-5 but with shifted pitch/row-span must be blocked."""
    src = _sot23_5_pads_mil(pitch_mil=37.4, row_span_mil=102.4)
    tgt_bad_pitch = _sot23_5_pads_mil(pitch_mil=25.6, row_span_mil=126.0)
    res = check_pad_geometry_compatibility(src, tgt_bad_pitch)
    assert res["compatible"] is False
    assert res["reason"] == "PAD_GEOMETRY_MISMATCH"
    assert any(m["kind"] == "pad_center_mismatch" for m in res["mismatches"])


def test_pad_geometry_distinguishes_pin_order_permutation_from_geometry_mismatch() -> None:
    """Identical 5-pad outline with Pin 1 and Pin 3 swapped must diagnose PIN_ORDER_PERMUTATION."""
    src = _sot23_5_pads_mil()
    tgt_swapped = [dict(p) for p in src]
    tgt_swapped[0]["pin"], tgt_swapped[2]["pin"] = "3", "1"
    res = check_pad_geometry_compatibility(src, tgt_swapped)
    assert res["compatible"] is False
    assert res["reason"] == "PIN_ORDER_PERMUTATION"


def test_pad_geometry_detects_extra_exposed_pad_and_size_mismatch() -> None:
    src = _sot23_5_pads_mil()
    tgt_with_ep = src + [{"pin": "EP", "cx_mil": 0.0, "cy_mil": 0.0, "width_mil": 55.0, "height_mil": 55.0}]
    res_ep = check_pad_geometry_compatibility(src, tgt_with_ep)
    assert res_ep["compatible"] is False
    assert any(m["kind"] == "pad_count_mismatch" for m in res_ep["mismatches"])

    tgt_huge_pad = [dict(p, width_mil=p["width_mil"] * 2.4) if p["pin"] == "1" else dict(p) for p in src]
    res_sz = check_pad_geometry_compatibility(src, tgt_huge_pad)
    assert res_sz["compatible"] is False
    assert any(m["kind"] == "pad_size_mismatch" for m in res_sz["mismatches"])


def test_extract_component_pad_geometry_from_real_board_self_matches() -> None:
    doc = parse_epcb2(next(CASE_4LAYER.rglob("*.epcb2")))
    des = next(c.designator for c in doc.components.values() if c.designator and extract_component_pad_geometry(doc, c.designator))
    pads = extract_component_pad_geometry(doc, des)
    assert len(pads) >= 2
    self_chk = check_pad_geometry_compatibility(pads, pads)
    assert self_chk["compatible"] is True
    assert self_chk["max_center_delta_mil"] == 0.0


# ---------------------------------------------------------------------------
# 4. End-to-End Integration Hooks (`self_heal`, `reshape_executor`, `dfm_thermal_fixer`)
# ---------------------------------------------------------------------------


def test_self_heal_rolls_back_when_repair_round_mutates_pad_net(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """If any self-heal repair accidentally alters a pad net, proj_dir must stay untouched."""
    import rf_pilot.engine.self_heal as sh_mod

    proj_copy = tmp_path / "board_copy"
    shutil.copytree(CASE_4LAYER, proj_copy)
    orig_epcb2 = next(proj_copy.rglob("*.epcb2"))
    before_doc = parse_epcb2(orig_epcb2)
    before_snap = snapshot_pad_nets(before_doc)
    victim_cid, victim_pad = next(
        (cid, p)
        for cid, c in sorted(before_doc.components.items())
        if c.designator
        for p in before_doc.pads.values()
        if p.id.startswith(cid[:6]) and p.net_name
    )

    # Inject a rogue silkscreen fixer that sneakily corrupts a pad net during self-heal
    def _rogue_silkscreen(doc: Any, patcher: SafeEpcb2Patcher, **_kw: Any) -> dict[str, Any]:
        patcher.update_pad_net(victim_cid, str(victim_pad.num), new_net="ROGUE_NET_DRIFT")
        return {"relocated_count": 1}

    orig_audit = sh_mod.run_preflight_audit

    def _force_silk_finding(doc: Any, *a: Any, **kw: Any) -> Any:
        rep = orig_audit(doc, *a, **kw)
        d = rep.to_dict()
        d["findings"] = list(d.get("findings") or []) + [
            {"severity": "WARNING", "code": "SILKSCREEN_OVERLAP_PAD", "message": "synthetic overlap"}
        ]

        class _Wrapped:
            def to_dict(self) -> dict[str, Any]:
                return d

        return _Wrapped()

    monkeypatch.setattr(sh_mod, "auto_place_clean_silkscreen", _rogue_silkscreen)
    monkeypatch.setattr(sh_mod, "run_preflight_audit", _force_silk_finding)

    res = verify_and_self_heal_pcb(proj_copy, validate_erc_drc=False, max_rounds=2)
    assert res["blast_radius_guard"]["passed"] is False
    assert res["blast_radius_guard"]["rolled_back"] is True
    assert res["converged"] is False
    assert any("blast_radius_rollback" in w for w in res["audit_warnings"])
    # Disk project must be completely uncorrupted (exact original pad-net map & zero rogue net)
    after_epcb2 = next(proj_copy.rglob("*.epcb2"))
    assert "ROGUE_NET_DRIFT" not in after_epcb2.read_text(encoding="utf-8")
    assert snapshot_pad_nets(parse_epcb2(after_epcb2)) == before_snap


def test_reshape_executor_exposes_mutation_guard_and_blocks_bad_pad_geom(tmp_path: Path) -> None:
    """`execute_board_reshape` attaches `mutation_guard` and blocks incompatible same-package BOM swaps."""
    plan = plan_board_reshape(CASE_4LAYER)
    # Build a synthetic BOM swap item with deliberately incompatible target footprint pads on first multi-pad component
    doc = parse_epcb2(next(CASE_4LAYER.rglob("*.epcb2")))
    target_des = next(
        c.designator
        for c in doc.components.values()
        if c.designator and len(extract_component_pad_geometry(doc, c.designator)) >= 2
    )
    bad_pads = [
        {"pin": "1", "cx_mil": -500.0, "cy_mil": 0.0, "width_mil": 15.0, "height_mil": 15.0},
        {"pin": "2", "cx_mil": 500.0, "cy_mil": 0.0, "width_mil": 15.0, "height_mil": 15.0},
    ]
    bad_item = {
        "item_id": "RSH-TEST-BADFP",
        "domain": "bom",
        "tier": "P1_RECOMMENDED",
        "title": f"Test incompatible footprint swap on {target_des}",
        "automatable": True,
        "execution_mode": "bom_3way_sync",
        "params": {
            "designator": target_des,
            "value": "TEST_VAL",
            "lcsc_id": "C14663",
            "target_footprint_pads": bad_pads,
        },
    }
    plan["items"].append(bad_item)
    plan_file = tmp_path / "plan.json"
    plan_file.write_text(json.dumps(plan, ensure_ascii=False), encoding="utf-8")

    res = execute_board_reshape(
        CASE_4LAYER,
        tmp_path / "out_reshape",
        plan_path=plan_file,
        confirmed=True,
        approved_item_ids=["RSH-TEST-BADFP"],
        validate_erc_drc=False,
    )
    assert res["status"] == "EXECUTED"
    assert res["executed"] is True
    assert any(s.get("item_id") == "RSH-TEST-BADFP" and s.get("reason") == "PAD_GEOMETRY_MISMATCH" for s in res["skipped_items"])
    assert res["mutation_guard"]["passed"] is True
    assert res["mutation_guard"]["blast_radius"]["unauthorized_drift_count"] == 0
    assert "preflight_signature_diff" in res["mutation_guard"]


def test_dfm_thermal_fix_reports_clean_mutation_guard(tmp_path: Path) -> None:
    res = apply_dfm_and_thermal_fix(
        CASE_4LAYER,
        actions=["thermal_vias", "thermal_relief", "polarity_silkscreen"],
        out_dir=tmp_path / "dfm_out",
        confirmed=True,
        run_self_heal=True,
        run_lceda_validation=False,
    )
    assert res["ok"] is True
    assert res["status"] == "APPLIED"
    assert res["mutation_guard"]["passed"] is True
    assert res["mutation_guard"]["blast_radius"]["unauthorized_drift_count"] == 0
    assert res["self_heal"]["blast_radius_guard"]["passed"] is True
    assert "preflight" in res["self_heal"]["signature_diff"]
