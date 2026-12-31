"""Comprehensive tests for v4.5 Phase A Universal Board Surgery Executors (Subagent A2).

Covers:
1. `pin_rewire_surgery.py`: HITL dry-run gate, validation, named & anonymous (`$1N*`)
   bidirectional SCH+PCB pin rewiring, middle-of-wire split preservation, BOM updates,
   A* rerouting, and atomic `mutation_guard` rollback on unauthorized drift.
2. `neg_rail_protection.py` + `net_split_surgery.py` delegation: negative-rail detection
   (excluding 0V grounds), NMOS (`AO3400A` C20917 + `BZT52C10` C213123 + `100kΩ` C25803)
   and Schottky (`SS34` C8678 / `SS14` C2480) topologies, voltage derating, positive-rail
   non-regression, and full SCH+PCB insertion.
3. `mounting_hole_fixer.py`: HITL gate, active-pin safety filter, `enlarge_pad` vs
   `convert_npth` vs `auto` clearance/edge selection, component-owned 1-pin mounting holes,
   and `PTH_PAD_ANNULAR_RING_VIOLATION == 0` post-verification.
4. `bom_reconcile.py:add_collision_free_gnd_stitching_vias`: full-board 0-GND-via stitching
   grid clearing BOTH `GND_PLANES_NO_STITCHING_VIAS` and `SPARSE_GND_STITCHING_VIAS`.
5. Isolated temp-copy integration tests on real `lowpass_2nd` (never mutating `00_original/`).
"""

from __future__ import annotations

import json
from pathlib import Path
import shutil
from typing import Any

import pytest

from rf_pilot.engine.bom_reconcile import add_collision_free_gnd_stitching_vias
from rf_pilot.engine.cad_dfm_rules import (
    check_copper_clearance_drc,
    check_jlcpcb_via_and_pth_annular_rings,
    check_sparse_gnd_stitching_vias,
    _parse_safe_rules_and_selectors,
)
from rf_pilot.engine.analog_dfm_audit import _build_pad_to_comp
from rf_pilot.engine.grounding_si import audit_ground_plane_integrity
from rf_pilot.engine.mounting_hole_fixer import fix_broken_mounting_holes
from rf_pilot.engine.neg_rail_protection import (
    build_negative_power_protection_spec,
    is_negative_power_rail,
)
from rf_pilot.engine.net_split_surgery import (
    apply_power_rail_protection,
    build_power_protection_spec,
)
from rf_pilot.engine.outline_geom import build_board_outline_polygon
from rf_pilot.engine.pin_rewire_surgery import PinRewireOp, rewire_component_pins
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.sch_pcb_parity import audit_sch_pcb_parity
from rf_pilot.eprj3.parser import (
    MM_TO_MIL,
    SafeEpcb2Patcher,
    find_epcb2_files,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, find_esch2_files, parse_esch2

_LOWPASS_2ND_DIR = Path(
    r"c:\Users\Lenovo\.gemini\antigravity\scratch\rf_hardware_journey\output\v45_verify\00_original\lowpass_2nd\二阶低通滤波\二阶低通滤波"
)


# ---------------------------------------------------------------------------
# Minimal Synthetic EasyEDA V3 Project Builders
# ---------------------------------------------------------------------------


def _fmt(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _dochead(doc_type: str, doc_uuid: str) -> str:
    inner = {
        "docType": doc_type,
        "client": "test_client",
        "uuid": doc_uuid,
        "updateTime": 1700000000000,
        "version": "1",
        "editVersion": "2.3.0",
        "user": {},
    }
    return f'{{"type":"DOCHEAD"}}||{json.dumps(inner, separators=(",", ":"))}|'


def _write_synthetic_board(
    proj_dir: Path,
    *,
    width_mil: float = 2000.0,
    height_mil: float = 1500.0,
    extra_pcb_records: list[str] | None = None,
    extra_fp_blocks: list[str] | None = None,
    include_gnd_pours: bool = True,
    gnd_vias: list[tuple[float, float]] | None = None,
    with_schematic: bool = False,
) -> Path:
    """Create a self-contained EasyEDA Pro V3 `.eprj3` test project with 3 passives R1/R2/C1."""
    proj_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "pcb").mkdir(exist_ok=True)
    (proj_dir / "test.eprj3").write_text('{"name":"test"}', encoding="utf-8")

    fp_uuid = "fp00000000000603"
    sym_r_uuid = "sym0000000000res"
    sym_c_uuid = "sym0000000000cap"
    dev_r_uuid = "dev0000000000res"
    dev_c_uuid = "dev0000000000cap"

    fp_lines = [
        _dochead("FOOTPRINT", fp_uuid),
        _fmt("META", "META", 1, {"title": "R0603", "description": "0603", "tags": ["0603"], "source": ""}),
        _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "layerBrightness": "NORMAL"}),
        _fmt("PAD", "p1", 3, {"layerId": 1, "num": "1", "centerX": -30.0, "centerY": 0.0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 34.0, "radius": 0}, "plated": True, "padType": "NORMAL"}),
        _fmt("PAD", "p2", 4, {"layerId": 1, "num": "2", "centerX": 30.0, "centerY": 0.0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 32.0, "height": 34.0, "radius": 0}, "plated": True, "padType": "NORMAL"}),
    ]

    pcb_lines: list[str] = list(fp_lines) + list(extra_fp_blocks or [])
    pcb_lines.extend([
        _dochead("PCB", "pcb0000000000001"),
        _fmt("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True}),
        _fmt("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True}),
        _fmt("LAYER", '["LAYER",11]', 3, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Board Outline", "use": True}),
        _fmt("LAYER", '["LAYER",12]', 4, {"layerId": 12, "layerType": "MULTI", "layerName": "Multi-Layer", "use": True}),
        _fmt("POLY", "outline1", 5, {"layerId": 11, "width": 10.0, "polyType": "BOARD_OUTLINE", "path": [[0.0, 0.0, "L", width_mil, 0.0, width_mil, height_mil, 0.0, height_mil, 0.0, 0.0]]}),
    ])
    tk = 10

    # R1 @ (400, 700): pin1=VCC, pin2=$1N10
    # R2 @ (700, 700): pin1=$1N10, pin2=SIG_OUT
    # C1 @ (550, 500): pin1=$1N10, pin2=GND
    comps = [
        ("comp_r1", "R1", "10kΩ", 400.0, 700.0, "VCC", "$1N10", "gge1", dev_r_uuid),
        ("comp_r2", "R2", "10kΩ", 700.0, 700.0, "$1N10", "SIG_OUT", "gge2", dev_r_uuid),
        ("comp_c1", "C1", "100nF", 550.0, 500.0, "$1N10", "GND", "gge3", dev_c_uuid),
        ("comp_r3", "R3", "1kΩ", 1000.0, 700.0, "SIG_OUT", "GND", "gge4", dev_r_uuid),
    ]
    for cid, des, val, cx, cy, n1, n2, uid, dev_u in comps:
        pcb_lines.append(_fmt("PAD_NET", json.dumps(["PAD_NET", cid, "1", "p1"], separators=(",", ":")), tk, {"padNet": n1}))
        tk += 1
        pcb_lines.append(_fmt("PAD_NET", json.dumps(["PAD_NET", cid, "2", "p2"], separators=(",", ":")), tk, {"padNet": n2}))
        tk += 1
        pcb_lines.append(_fmt("COMPONENT", cid, tk, {
            "layerId": 1, "x": cx, "y": cy, "angle": 0.0,
            "attrs": {"Designator": des, "Value": val, "Unique ID": uid, "Footprint": fp_uuid, "FootprintName": "R0603", "Device": dev_u},
        }))
        tk += 1

    # Existing traces:
    # $1N10 daisy-chain: R1.2 (430,700) -> C1.1 (520,500) -> R2.1 (670,700)
    pcb_lines.append(_fmt("LINE", "ln_n10_a", tk, {"netName": "$1N10", "layerId": 1, "startX": 430.0, "startY": 700.0, "endX": 520.0, "endY": 500.0, "width": 10.0}))
    tk += 1
    pcb_lines.append(_fmt("LINE", "ln_n10_b", tk, {"netName": "$1N10", "layerId": 1, "startX": 520.0, "startY": 500.0, "endX": 670.0, "endY": 700.0, "width": 10.0}))
    tk += 1
    # SIG_OUT trace: R2.2 (730,700) -> R3.1 (970,700)
    pcb_lines.append(_fmt("LINE", "ln_sig", tk, {"netName": "SIG_OUT", "layerId": 1, "startX": 730.0, "startY": 700.0, "endX": 970.0, "endY": 700.0, "width": 10.0}))
    tk += 1

    if include_gnd_pours:
        inset = 20.0
        ppath = [[inset, inset, "L", width_mil - inset, inset, width_mil - inset, height_mil - inset, inset, height_mil - inset, inset, inset]]
        pcb_lines.append(_fmt("POUR", "pour_l1", tk, {"netName": "GND", "layerId": 1, "name": "GND_L1", "order": 0, "path": ppath}))
        tk += 1
        pcb_lines.append(_fmt("POUR", "pour_l2", tk, {"netName": "GND", "layerId": 2, "name": "GND_L2", "order": 0, "path": ppath}))
        tk += 1

    for idx_v, (vx, vy) in enumerate(gnd_vias or ()):
        pcb_lines.append(_fmt("VIA", f"gvia_{idx_v}", tk, {"netName": "GND", "centerX": vx, "centerY": vy, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "SUTURE"}))
        tk += 1

    for extra_rec in (extra_pcb_records or ()):
        pcb_lines.append(extra_rec)

    epcb_path = proj_dir / "pcb" / "PCB1.epcb2"
    epcb_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")

    if with_schematic:
        sch_dir = proj_dir / "sch" / "Schematic1"
        sch_dir.mkdir(parents=True, exist_ok=True)
        part_id = "pid_test"
        sch_lines: list[str] = []
        for sym_u, title in ((sym_r_uuid, "RES"), (sym_c_uuid, "CAP")):
            sch_lines.extend([
                _dochead("SYMBOL", sym_u),
                _fmt("META", "META", 1, {"title": title, "docType": 2}),
                _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
                _fmt("PART", part_id, 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
                _fmt("PIN", "ep1", 4, {"partId": part_id, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 0.0, "display": True}),
                _fmt("ATTR", "ea1", 5, {"partId": part_id, "parentId": "ep1", "key": "Pin Number", "value": "1"}),
                _fmt("ATTR", "ea2", 6, {"partId": part_id, "parentId": "ep1", "key": "Pin Name", "value": "1"}),
                _fmt("PIN", "ep2", 7, {"partId": part_id, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 180.0, "display": True}),
                _fmt("ATTR", "ea3", 8, {"partId": part_id, "parentId": "ep2", "key": "Pin Number", "value": "2"}),
                _fmt("ATTR", "ea4", 9, {"partId": part_id, "parentId": "ep2", "key": "Pin Name", "value": "2"}),
            ])
        sch_lines.extend([
            _dochead("SCH_PAGE", "schpage000000001"),
            _fmt("META", "META", 1, {"title": "P1"}),
            _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        ])
        stk = 10
        # R1 @ (100, 100): pin1=(80,100), pin2=(120,100)
        # C1 @ (160, 120), rot=90 (y_up): pin1=(160,100), pin2=(160,140)
        # R2 @ (220, 100): pin1=(200,100), pin2=(240,100)
        # R3 @ (300, 100): pin1=(280,100), pin2=(320,100)
        s_comps = [
            ("sc_r1", "R1", "10kΩ", 100.0, 100.0, 0.0, sym_r_uuid, "gge1"),
            ("sc_c1", "C1", "100nF", 160.0, 120.0, 90.0, sym_c_uuid, "gge3"),
            ("sc_r2", "R2", "10kΩ", 220.0, 100.0, 0.0, sym_r_uuid, "gge2"),
            ("sc_r3", "R3", "1kΩ", 300.0, 100.0, 0.0, sym_r_uuid, "gge4"),
        ]
        for scid, des, val, sx, sy, rot, sym_u, uid in s_comps:
            sch_lines.append(_fmt("COMPONENT", scid, stk, {"partId": part_id, "x": sx, "y": sy, "rotation": rot, "isMirror": False, "attrs": {}}))
            stk += 1
            for k, v in (("Symbol", sym_u), ("Designator", des), ("Value", val), ("Name", val), ("Unique ID", uid)):
                sch_lines.append(_fmt("ATTR", f"{scid}_{k}", stk, {"parentId": scid, "key": k, "value": v, "valueVisible": k in ("Designator", "Name")}))
                stk += 1

        # Wires matching PCB netlist:
        # VCC stub on R1.1 (80,100)-(60,100)
        # Unlabeled anonymous wire connecting R1.2 (120,100) -> C1.1 (160,100) -> R2.1 (200,100) [C1.1 sits in MIDDLE!]
        # Named SIG_OUT wire connecting R2.2 (240,100) -> R3.1 (280,100)
        # GND stubs on C1.2 (160,140)-(160,160) and R3.2 (320,100)-(340,100)
        wires = [
            ("w_vcc", "VCC", [(80.0, 100.0, 60.0, 100.0)]),
            ("w_anon", "", [(120.0, 100.0, 200.0, 100.0)]),  # single straight wire with C1.1 strictly in interior!
            ("w_sig", "SIG_OUT", [(240.0, 100.0, 280.0, 100.0)]),
            ("w_gnd1", "GND", [(160.0, 140.0, 160.0, 160.0)]),
            ("w_gnd2", "GND", [(320.0, 100.0, 340.0, 100.0)]),
        ]
        for wid, wnet, segs in wires:
            sch_lines.append(_fmt("WIRE", wid, stk, {"zIndex": 15}))
            stk += 1
            for s_i, (x0, y0, x1, y1) in enumerate(segs):
                sch_lines.append(_fmt("LINE", f"{wid}_l{s_i}", stk, {"lineGroup": wid, "startX": x0, "startY": y0, "endX": x1, "endY": y1}))
                stk += 1
            sch_lines.append(_fmt("ATTR", f"{wid}_net", stk, {"parentId": wid, "key": "NET", "value": wnet, "valueVisible": bool(wnet)}))
            stk += 1

        (sch_dir / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    return proj_dir


# ---------------------------------------------------------------------------
# 1. Existing-Component Safe Pin Rewiring Tests
# ---------------------------------------------------------------------------


def test_pin_rewire_hitl_gate_and_validation(tmp_path: Path) -> None:
    proj = _write_synthetic_board(tmp_path / "proj", with_schematic=True)
    pcb_before = (proj / "pcb" / "PCB1.epcb2").read_bytes()

    # Dry-run / unconfirmed must NEVER mutate files
    res_dry = rewire_component_pins(
        proj,
        [PinRewireOp(designator="C1", pin="1", from_net="$1N10", to_net="SIG_OUT", new_value="22nF")],
        confirmed=False,
        dry_run=False,
    )
    assert res_dry["ok"] is True
    assert res_dry["dry_run"] is True
    assert res_dry["modified"] is False
    assert res_dry["requires_confirmation"] is True
    assert len(res_dry["operations_preview"]) == 1
    assert (proj / "pcb" / "PCB1.epcb2").read_bytes() == pcb_before

    # Validation catches wrong from_net, missing component, non-existent target net
    bad_from = rewire_component_pins(
        proj, [PinRewireOp(designator="C1", pin="1", from_net="WRONG_NET", to_net="SIG_OUT")], confirmed=True
    )
    assert bad_from["ok"] is False and bad_from["modified"] is False
    assert any("from_net" in e for e in bad_from["errors"])

    bad_to = rewire_component_pins(
        proj, [PinRewireOp(designator="C1", pin="1", from_net="$1N10", to_net="NO_SUCH_NET")], confirmed=True
    )
    assert bad_to["ok"] is False and any("does not exist" in e for e in bad_to["errors"])

    bad_comp = rewire_component_pins(
        proj, [PinRewireOp(designator="U99", pin="1", from_net="", to_net="GND")], confirmed=True
    )
    assert bad_comp["ok"] is False and any("U99" in e for e in bad_comp["errors"])


def test_pin_rewire_middle_of_wire_detach_reroute_and_bom_sync(tmp_path: Path) -> None:
    """Rewiring C1.1 (strictly inside R1.2--R2.1 wire) to SIG_OUT preserves R1.2--R2.1 & keeps parity=matched."""
    proj = _write_synthetic_board(tmp_path / "proj", with_schematic=True)
    out_dir = tmp_path / "out_rewired"

    res = rewire_component_pins(
        proj,
        [
            PinRewireOp(
                designator="C1",
                pin="1",
                from_net="$1N10",
                to_net="SIG_OUT",
                new_value="22nF",
                new_lcsc_id="C1592",
                new_mpn="CL10B223KB8NNNC",
            )
        ],
        output_dir=out_dir,
        confirmed=True,
        dry_run=False,
    )
    assert res["ok"] is True, res
    assert res["rolled_back"] is False
    assert res["modified"] is True
    assert res["mutation_guard"]["passed"] is True
    assert res["mutation_guard"]["unauthorized_drift_count"] == 0
    assert res["sch_pcb_parity"]["status"] == "matched"
    assert res["sch_pcb_parity"]["mismatch_count"] == 0
    assert res["rewired"][0]["routed"] is True
    # Daisy-chained $1N10 was split when C1.1 detached and must have been automatically reconnected!
    assert res["reconnected_old_nets"].get("$1N10") is True

    post_doc = parse_epcb2(find_epcb2_files(out_dir)[0])
    post_sch = parse_esch2(find_esch2_files(out_dir)[0])
    c1_pcb = next(c for c in post_doc.components.values() if c.designator == "C1")
    assert c1_pcb.attrs.get("Value") == "22nF"
    assert c1_pcb.attrs.get("Supplier Part") == "C1592"
    assert c1_pcb.attrs.get("Manufacturer Part") == "CL10B223KB8NNNC"
    c1_sch = post_sch.get_component("C1")
    assert c1_sch is not None
    assert c1_sch.attrs.get("Value") == "22nF"
    assert c1_sch.attrs.get("Supplier Part") == "C1592"
    assert audit_sch_pcb_parity(post_doc, sch_docs=[post_sch])["status"] == "matched"


def test_pin_rewire_atomic_rollback_on_unauthorized_drift(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """If ANY unauthorized pad changes net during mutation, immediately rollback to original bytes."""
    import rf_pilot.engine.pin_rewire_surgery as prs

    proj = _write_synthetic_board(tmp_path / "proj_rb", with_schematic=True)
    orig_pcb_bytes = (proj / "pcb" / "PCB1.epcb2").read_bytes()
    orig_sch_bytes = (proj / "sch" / "Schematic1" / "P1.esch2").read_bytes()

    real_apply = prs.apply_pin_rewire_ops

    def _corrupting_apply(doc: Any, patcher: Any, sch_patcher: Any, ops: Any, **kw: Any) -> dict[str, Any]:
        res = real_apply(doc, patcher, sch_patcher, ops, **kw)
        # Simulate accidental collateral drift on untouched R3.1!
        r3 = next(c for c in doc.components.values() if c.designator == "R3")
        patcher.update_pad_net(r3.id, "1", new_net="VCC")
        return res

    monkeypatch.setattr(prs, "apply_pin_rewire_ops", _corrupting_apply)
    res = prs.rewire_component_pins(
        proj,
        [PinRewireOp(designator="C1", pin="1", from_net="$1N10", to_net="SIG_OUT")],
        output_dir=None,  # in-place rollback test
        confirmed=True,
        dry_run=False,
    )
    assert res["ok"] is False
    assert res["rolled_back"] is True
    assert res["modified"] is False
    assert "BLAST-RADIUS" in str(res.get("violation") or "")
    assert (proj / "pcb" / "PCB1.epcb2").read_bytes() == orig_pcb_bytes
    assert (proj / "sch" / "Schematic1" / "P1.esch2").read_bytes() == orig_sch_bytes


# ---------------------------------------------------------------------------
# 2. Negative Power Rail Reverse-Polarity & Protection Topology Tests
# ---------------------------------------------------------------------------


def test_is_negative_power_rail_classification() -> None:
    for neg_name in ("-12V", "-5V", "-15V", "-3V3", "-3.3V", "VEE", "AVEE", "DVEE", "VNEG", "NEG_12V", "MINUS_12V", "N12V", "N5V", "VSS_NEG"):
        assert is_negative_power_rail(neg_name) is True, f"Expected negative rail: {neg_name}"
    assert is_negative_power_rail("CUSTOM_RAIL", rail_v_min=-5.0, rail_v_max=-5.0) is True

    for non_neg in ("GND", "AGND", "DGND", "PGND", "VSS", "AVSS", "+12V", "12V", "5V", "3V3", "VCC", "VDD", "NET5V", "N$12"):
        assert is_negative_power_rail(non_neg) is False, f"Expected NOT negative rail: {non_neg}"


def test_negative_rail_nmos_and_schottky_physics_and_delegation() -> None:
    # 1) -12V via net_split_surgery.build_power_protection_spec delegates automatically to NMOS AO3400A + Zener
    built_12 = build_power_protection_spec("-12V", -12.0, -12.0, [("U1", "4"), ("C51", "1")])
    assert built_12["is_negative_rail"] is True
    assert built_12["strategy"] == "nmos"
    assert built_12["zener_clamp_enabled"] is True

    sp12 = built_12["split_spec"]
    series12 = sp12.branches[0].insert_components
    q_spec = next(c for c in series12 if c["role"] == "nmos")
    assert q_spec["lcsc_id"] == "C20917" and q_spec["mpn"] == "AO3400A"
    # Drain(3)=VIN_RAW (-12V), Source(2)=VIN_PROT (body diode S->D), Gate(1)=clamped gate
    assert q_spec["pins"]["3"] == "{UPSTREAM}"
    assert q_spec["pins"]["2"] == "{DOWNSTREAM}"
    assert q_spec["pins"]["1"] == "-12V_PROT_GATE"

    z_spec = next(c for c in sp12.shunt_components if c["role"] == "zener")
    r_gate = next(c for c in sp12.shunt_components if c["role"] == "resistor")
    assert z_spec["lcsc_id"] == "C213123" and z_spec["mpn"] == "BZT52C10"
    # Gate (0V) > Source (-12V): Cathode(1)->Gate, Anode(2)->Source (-12V_PROT)
    assert z_spec["pins"]["1"] == "-12V_PROT_GATE"
    assert z_spec["pins"]["2"] == "-12V_PROT"
    assert r_gate["lcsc_id"] == "C25803" and r_gate["pins"] == {"1": "-12V_PROT_GATE", "2": "GND"}

    # Downstream FB (C1015) + 0Ω (C21189) + 10uF 25V (C15850) + 100nF 50V (C14663)
    assert any(c["role"] == "ferrite_bead" and c["lcsc_id"] == "C1015" for c in series12)
    assert any(c["role"] == "resistor" and c["lcsc_id"] == "C21189" for c in series12)
    caps12 = sp12.branches[0].shunt_components
    assert any(c["lcsc_id"] == "C15850" and c["voltage_rating"] == "25V" for c in caps12)
    assert any(c["lcsc_id"] == "C14663" for c in caps12)

    # 2) -5V: NMOS without Zener (|V_max| = 5V <= 10V), Gate tied directly to GND
    built_5 = build_negative_power_protection_spec("-5V", -5.0, -5.0, [("U1", "4")])
    assert built_5["strategy"] == "nmos" and built_5["zener_clamp_enabled"] is False
    assert built_5["split_spec"].branches[0].insert_components[0]["pins"]["1"] == "GND"
    assert built_5["split_spec"].shunt_components == []

    # 3) -3.3V: auto falls back to Schottky SS34 (Cathode 1 -> VIN_RAW, Anode 2 -> VIN_PROT)
    built_3v3 = build_negative_power_protection_spec("-3V3", -3.3, -3.3, [("U1", "4")])
    assert built_3v3["strategy"] == "schottky"
    d_spec = built_3v3["split_spec"].branches[0].insert_components[0]
    assert d_spec["lcsc_id"] == "C8678" and d_spec["pins"] == {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}

    # 4) -24V: voltage derating picks 50V MLCC (1.6 * 24 = 38.4V > 25V)
    built_24 = build_negative_power_protection_spec("-24V", -24.0, -24.0, [("U1", "4")])
    assert any(c["lcsc_id"] == "C440198" and c["voltage_rating"] == "50V" for c in built_24["split_spec"].branches[0].shunt_components)

    # 5) Positive +12V must STILL select PMOS AO3401A (zero regression!)
    built_pos = build_power_protection_spec("+12V", 12.0, 12.0, [("U1", "8")])
    assert not built_pos.get("is_negative_rail")
    assert built_pos["split_spec"].branches[0].insert_components[0]["lcsc_id"] == "C15127"


# ---------------------------------------------------------------------------
# 3. Broken Mounting-Hole Auto-Repair Tests
# ---------------------------------------------------------------------------


def test_mounting_hole_enlarge_npth_auto_and_active_pin_guard(tmp_path: Path) -> None:
    drill_32 = round(3.2 * MM_TO_MIL, 4)
    pad_15 = round(1.524 * MM_TO_MIL, 4)
    extra_pads = [
        # MH A: spacious interior GND hole -> auto should ENLARGE to 3.2 + 1.6 = 4.8 mm
        _fmt("PAD", "mh_spacious", 200, {"netName": "GND", "layerId": 12, "num": "1", "centerX": 1500.0, "centerY": 1000.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": drill_32, "height": drill_32}, "defaultPad": {"padType": "ELLIPSE", "width": pad_15, "height": pad_15}, "plated": True, "padType": "NORMAL"}),
        # MH B: tight corner GND hole (edge dist = 70 mil = 1.78 mm < 2.70 mm) -> auto MUST convert to NPTH
        _fmt("PAD", "mh_corner", 201, {"netName": "GND", "layerId": 12, "num": "2", "centerX": 70.0, "centerY": 70.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": drill_32, "height": drill_32}, "defaultPad": {"padType": "ELLIPSE", "width": pad_15, "height": pad_15}, "plated": True, "padType": "NORMAL"}),
        # MH C: unnetted interior hole -> auto converts to NPTH cleanly
        _fmt("PAD", "mh_unnet", 202, {"netName": "", "layerId": 12, "num": "3", "centerX": 1500.0, "centerY": 400.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": drill_32, "height": drill_32}, "defaultPad": {"padType": "ELLIPSE", "width": pad_15, "height": pad_15}, "plated": True, "padType": "NORMAL"}),
        # Active signal broken PTH pad -> MUST BE SKIPPED (never blindly converted to NPTH!)
        _fmt("PAD", "sig_pth_keep", 203, {"netName": "SIG_OUT", "layerId": 12, "num": "9", "centerX": 1200.0, "centerY": 1000.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": 50.0, "height": 50.0}, "defaultPad": {"padType": "ELLIPSE", "width": 40.0, "height": 40.0}, "plated": True, "padType": "NORMAL"}),
    ]
    proj = _write_synthetic_board(tmp_path / "proj_mh", extra_pcb_records=extra_pads)

    # Dry-run gate
    dry = fix_broken_mounting_holes(proj, mode="auto", confirmed=False, dry_run=True)
    assert dry["ok"] is True and dry["modified"] is False and dry["repaired_count"] == 3 and dry["skipped_count"] == 1

    # Apply mode="auto"
    out_auto = tmp_path / "out_mh_auto"
    res = fix_broken_mounting_holes(proj, output_dir=out_auto, mode="auto", enlarge_margin_mm=1.6, confirmed=True, dry_run=False)
    assert res["ok"] is True and res["modified"] is True and res["rolled_back"] is False
    assert res["repaired_count"] == 3
    assert res["skipped_count"] == 1  # sig_pth_keep skipped safely!
    by_id = {h["pad_id"]: h for h in res["repaired_holes"]}
    assert by_id["mh_spacious"]["action"] == "enlarge_pad"
    assert abs(by_id["mh_spacious"]["new_pad_mm"] - 4.8) < 0.02
    assert by_id["mh_corner"]["action"] == "convert_npth"
    assert by_id["mh_unnet"]["action"] == "convert_npth"

    post_doc = parse_epcb2(find_epcb2_files(out_auto)[0])
    assert post_doc.pads["mh_spacious"].raw.get("plated") is True
    assert post_doc.pads["mh_spacious"].net_name == "GND"
    assert post_doc.pads["mh_corner"].raw.get("plated") is False
    assert post_doc.pads["mh_corner"].net_name == ""
    assert post_doc.pads["sig_pth_keep"].net_name == "SIG_OUT"
    assert post_doc.pads["sig_pth_keep"].raw.get("plated") is True


# ---------------------------------------------------------------------------
# 4. Full-Board 0-GND-Via Stitching Grid Tests
# ---------------------------------------------------------------------------


def test_gnd_stitching_clears_zero_via_and_sparse_boards(tmp_path: Path) -> None:
    # Case A: 0 GND vias on 2-layer board with L1+L2 GND pours (`GND_PLANES_NO_STITCHING_VIAS`)
    proj0 = _write_synthetic_board(tmp_path / "proj_gnd0", gnd_vias=[])
    doc0 = parse_epcb2(find_epcb2_files(proj0)[0])
    assert any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in audit_ground_plane_integrity(doc0))
    patcher0 = SafeEpcb2Patcher(doc0)
    res0 = add_collision_free_gnd_stitching_vias(doc0, patcher0, grid_pitch_mm=7.5)
    assert res0["vias_added"] >= 6
    assert "GND_PLANES_NO_STITCHING_VIAS" in res0["triggered_by"]
    assert res0["remaining_no_stitching"] is False
    assert res0["remaining_sparse"] is False
    out0 = tmp_path / "out_gnd0"
    w0 = patcher0.write_to_project(out0)
    post0 = parse_epcb2(w0)
    assert not any(i.code == "GND_PLANES_NO_STITCHING_VIAS" for i in audit_ground_plane_integrity(post0))
    assert check_sparse_gnd_stitching_vias(post0, build_board_outline_polygon(post0), _build_pad_to_comp(post0)[0], {}) == []
    assert check_copper_clearance_drc(post0, _build_pad_to_comp(post0)[0], {}, _parse_safe_rules_and_selectors(post0)) == []

    # Case B: 1 sparse GND via (`SPARSE_GND_STITCHING_VIAS`)
    proj1 = _write_synthetic_board(tmp_path / "proj_gnd1", gnd_vias=[(100.0, 100.0)])
    doc1 = parse_epcb2(find_epcb2_files(proj1)[0])
    patcher1 = SafeEpcb2Patcher(doc1)
    res1 = add_collision_free_gnd_stitching_vias(doc1, patcher1, grid_pitch_mm=8.0)
    assert res1["vias_added"] >= 4
    assert res1["remaining_sparse"] is False
    assert res1["remaining_no_stitching"] is False


# ---------------------------------------------------------------------------
# 5. Real-Board Integration Tests on Isolated Temp Copy of `lowpass_2nd`
# ---------------------------------------------------------------------------


@pytest.mark.skipif(not _LOWPASS_2ND_DIR.is_dir(), reason="lowpass_2nd fixture not present")
def test_real_lowpass_2nd_all_four_executors_isolated(tmp_path: Path) -> None:
    """Verify all 4 executors end-to-end on isolated temp copies of `lowpass_2nd`."""
    # 1) Mounting holes + 2) Full-board 0-GND-via stitching grid
    work_dfm = tmp_path / "lp_dfm"
    shutil.copytree(_LOWPASS_2ND_DIR, work_dfm)
    out_mh = tmp_path / "lp_mh_out"
    r_mh = fix_broken_mounting_holes(work_dfm, output_dir=out_mh, mode="auto", confirmed=True, dry_run=False)
    assert r_mh["ok"] is True and r_mh["repaired_count"] == 4 and r_mh["remaining_pth_violations"] == 0

    doc_mh = parse_epcb2(find_epcb2_files(out_mh)[0])
    assert check_jlcpcb_via_and_pth_annular_rings(doc_mh, _build_pad_to_comp(doc_mh)[0]) == []
    p_gnd = SafeEpcb2Patcher(doc_mh)
    r_gnd = add_collision_free_gnd_stitching_vias(doc_mh, p_gnd, grid_pitch_mm=7.5)
    assert r_gnd["vias_added"] >= 8
    assert r_gnd["remaining_no_stitching"] is False
    assert r_gnd["remaining_sparse"] is False
    out_gnd = tmp_path / "lp_gnd_out"
    w_gnd = p_gnd.write_to_project(out_gnd)
    post_gnd_doc = parse_epcb2(w_gnd)
    assert audit_ground_plane_integrity(post_gnd_doc) == []

    # 3) Negative power rail protection on `-12V` (NMOS + Zener + FB + 0Ω + 25V decoupling)
    work_neg = tmp_path / "lp_neg"
    shutil.copytree(_LOWPASS_2ND_DIR, work_neg)
    doc_neg = parse_epcb2(find_epcb2_files(work_neg)[0])
    sdoc_neg = parse_esch2(find_esch2_files(work_neg)[0])
    p_neg, sp_neg = SafeEpcb2Patcher(doc_neg), SafeEschPatcher(sdoc_neg)
    r_neg = apply_power_rail_protection(
        doc_neg,
        p_neg,
        sp_neg,
        {"vin_raw_net": "-12V", "rail_v_min": -12.0, "rail_v_max": -12.0, "source_pins": [("U2", "3")]},
    )
    assert r_neg["ok"] is True and r_neg["is_negative_rail"] is True and r_neg["strategy"] == "nmos"
    assert all(r_neg["routed_nets"].values())
    out_neg = tmp_path / "lp_neg_out"
    w_neg = p_neg.write_to_project(out_neg, sch_patchers=sp_neg)
    post_neg_pcb = parse_epcb2(w_neg)
    post_neg_sch = parse_esch2(find_esch2_files(out_neg)[0])
    par_neg = audit_sch_pcb_parity(post_neg_pcb, sch_docs=[post_neg_sch])
    assert par_neg["status"] == "matched" and par_neg["mismatch_count"] == 0

    # 4) Safe pin rewiring on existing C2.1 (GND -> $1N8) and C1.2 ($1N375 -> $1N6)
    work_rw = tmp_path / "lp_rw"
    shutil.copytree(_LOWPASS_2ND_DIR, work_rw)
    out_rw = tmp_path / "lp_rw_out"
    r_rw = rewire_component_pins(
        work_rw,
        [
            PinRewireOp(designator="C2", pin="1", from_net="GND", to_net="$1N8", new_value="22nF"),
            PinRewireOp(designator="C1", pin="2", from_net="$1N375", to_net="$1N6", new_value="10nF"),
        ],
        output_dir=out_rw,
        confirmed=True,
        dry_run=False,
    )
    assert r_rw["ok"] is True and r_rw["rolled_back"] is False
    assert r_rw["mutation_guard"]["passed"] is True and r_rw["mutation_guard"]["unauthorized_drift_count"] == 0
    assert r_rw["sch_pcb_parity"]["status"] == "matched" and r_rw["sch_pcb_parity"]["mismatch_count"] == 0
    assert all(entry["routed"] for entry in r_rw["rewired"])

    post_rw_pcb = parse_epcb2(find_epcb2_files(out_rw)[0])
    pf_rw = run_preflight_audit(post_rw_pcb)
    assert not any(f.code == "UNROUTED_NET" for f in pf_rw.findings)
    c2_comp = next(c for c in post_rw_pcb.components.values() if c.designator == "C2")
    c2_p1 = next(p for p in post_rw_pcb.pads.values() if pad_belongs_to_comp_id(p.id, c2_comp.id) and str(p.num) == "1")
    assert c2_p1.net_name == "$1N8"
    assert c2_comp.attrs.get("Value") == "22nF"


# ---------------------------------------------------------------------------
# 6. Neon XHigh Red-Team Regression Tests (P0-1, P0-2, P0-5, P0-6, P1-1, P1-2, P1-3, P1-7)
# ---------------------------------------------------------------------------


def test_p0_1_pin_rewire_preserves_untouched_fanout_vias_and_reconnects_pourless_gnd(tmp_path: Path) -> None:
    """P0-1: Untouched fanout vias on 2L L2-GND & 4L L3-3V3 pours stay intact; pourless GND daisy chain reconnects."""
    # PoC 1a: 2L board with L2-only GND pour + untouched IC fanout via on GND far from moved C1.2
    inset = 20.0
    ppath = [[inset, inset, "L", 1980.0, inset, 1980.0, 1480.0, inset, 1480.0, inset, inset]]
    extra_2l = [
        _fmt("POUR", "pour_l2_only", 300, {"netName": "GND", "layerId": 2, "name": "GND_L2", "order": 0, "path": ppath}),
        # Untouched IC fanout via far from C1.2 (1600, 1100), connected only to L2 GND pour
        _fmt("VIA", "ic_gnd_fanout", 301, {"netName": "GND", "centerX": 1600.0, "centerY": 1100.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _fmt("LINE", "c1_gnd_stub", 302, {"netName": "GND", "layerId": 1, "startX": 580.0, "startY": 500.0, "endX": 620.0, "endY": 500.0, "width": 10.0}),
    ]
    proj_2l = _write_synthetic_board(tmp_path / "p01_2l", include_gnd_pours=False, extra_pcb_records=extra_2l)
    out_2l = tmp_path / "p01_2l_out"
    res_2l = rewire_component_pins(
        proj_2l, [PinRewireOp(designator="C1", pin="2", from_net="GND", to_net="SIG_OUT")],
        output_dir=out_2l, confirmed=True, dry_run=False,
    )
    assert res_2l["ok"] is True, res_2l
    post_2l = parse_epcb2(find_epcb2_files(out_2l)[0])
    assert "ic_gnd_fanout" in post_2l.vias, "Untouched 2L L2-only GND fanout via was wrongly deleted!"

    # PoC 1b: 4L board with L3 (layerId=15) 3V3 pour + untouched IC 3V3 fanout via while rewiring R1.1 (3V3 -> SIG_OUT)
    extra_4l = [
        _fmt("LAYER", '["LAYER",15]', 310, {"layerId": 15, "layerType": "INNER", "layerName": "Inner1", "use": True}),
        _fmt("LAYER", '["LAYER",16]', 311, {"layerId": 16, "layerType": "INNER", "layerName": "Inner2", "use": True}),
        _fmt("POUR", "pour_l3_vcc", 312, {"netName": "VCC", "layerId": 15, "name": "VCC_L3", "order": 0, "path": ppath}),
        _fmt("VIA", "ic_vcc_fanout", 313, {"netName": "VCC", "centerX": 1700.0, "centerY": 1200.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
        _fmt("LINE", "r1_vcc_stub", 314, {"netName": "VCC", "layerId": 1, "startX": 370.0, "startY": 700.0, "endX": 310.0, "endY": 700.0, "width": 10.0}),
    ]
    proj_4l = _write_synthetic_board(tmp_path / "p01_4l", include_gnd_pours=True, extra_pcb_records=extra_4l)
    out_4l = tmp_path / "p01_4l_out"
    res_4l = rewire_component_pins(
        proj_4l, [PinRewireOp(designator="R1", pin="1", from_net="VCC", to_net="SIG_OUT")],
        output_dir=out_4l, confirmed=True, dry_run=False,
    )
    assert res_4l["ok"] is True, res_4l
    post_4l = parse_epcb2(find_epcb2_files(out_4l)[0])
    assert "ic_vcc_fanout" in post_4l.vias, "Untouched 4L L3 power fanout via was wrongly deleted!"

    # PoC 1c: Pourless routed-GND daisy chain R4.GND -- C1.2(moved) -- R3.GND -> must detect split & reconnect GND!
    fp_uuid = "fp00000000000603"
    extra_daisy = [
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r4", "1", "p1"], separators=(",", ":")), 320, {"padNet": "VCC"}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r4", "2", "p2"], separators=(",", ":")), 321, {"padNet": "GND"}),
        _fmt("COMPONENT", "comp_r4", 322, {"layerId": 1, "x": 300.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "R4", "Value": "1kΩ", "Unique ID": "gge9", "Footprint": fp_uuid, "FootprintName": "R0603"}}),
        # Routed GND daisy-chain ONLY through C1.2 (580,500): R4.2 (330,500) -> C1.2 (580,500) -> R3.2 (1030,700)
        _fmt("LINE", "gnd_daisy_a", 323, {"netName": "GND", "layerId": 1, "startX": 330.0, "startY": 500.0, "endX": 580.0, "endY": 500.0, "width": 10.0}),
        _fmt("LINE", "gnd_daisy_b", 324, {"netName": "GND", "layerId": 1, "startX": 580.0, "startY": 500.0, "endX": 1030.0, "endY": 700.0, "width": 10.0}),
    ]
    proj_daisy = _write_synthetic_board(tmp_path / "p01_daisy", include_gnd_pours=False, extra_pcb_records=extra_daisy)
    out_daisy = tmp_path / "p01_daisy_out"
    res_daisy = rewire_component_pins(
        proj_daisy, [PinRewireOp(designator="C1", pin="2", from_net="GND", to_net="SIG_OUT")],
        output_dir=out_daisy, confirmed=True, dry_run=False,
    )
    assert res_daisy["ok"] is True, res_daisy
    assert res_daisy["pruned_old_copper"]["GND"]["surviving_split"] is True
    assert res_daisy["reconnected_old_nets"].get("GND") is True
    post_daisy = parse_epcb2(find_epcb2_files(out_daisy)[0])
    pf_daisy = run_preflight_audit(post_daisy)
    unrouted_gnd = [f for f in pf_daisy.findings if f.code == "UNROUTED_NET" and (f.net_name or "").upper() == "GND"]
    assert unrouted_gnd == [], f"Pourless routed GND split was not reconnected: {unrouted_gnd}"


def test_p0_2_mounting_hole_npth_conversion_routes_bypass_on_pourless_gnd_and_cleans_arc_via(tmp_path: Path) -> None:
    """P0-2: Pourless R4.GND -- MH1 -- R3.GND bypass-routes cleanly around NPTH hole (plus ARC/VIA cleanup) -> UNROUTED_NET == []."""
    from rf_pilot.engine.mounting_hole_fixer import repair_broken_mounting_holes_in_doc

    drill_32 = round(3.2 * MM_TO_MIL, 4)
    pad_15 = round(1.524 * MM_TO_MIL, 4)
    fp_uuid = "fp00000000000603"
    extra = [
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r4", "1", "p1"], separators=(",", ":")), 330, {"padNet": "VCC"}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_r4", "2", "p2"], separators=(",", ":")), 331, {"padNet": "GND"}),
        _fmt("COMPONENT", "comp_r4", 332, {"layerId": 1, "x": 400.0, "y": 1100.0, "angle": 0.0, "attrs": {"Designator": "R4", "Value": "1kΩ", "Unique ID": "gge10", "Footprint": fp_uuid, "FootprintName": "R0603"}}),
        # Broken mounting hole MH1 sitting directly on the routed GND chain between R4.2 (430,1100) and R3.2 (1030,700)
        _fmt("PAD", "mh_chain", 333, {"netName": "GND", "layerId": 12, "num": "1", "centerX": 730.0, "centerY": 1100.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": drill_32, "height": drill_32}, "defaultPad": {"padType": "ELLIPSE", "width": pad_15, "height": pad_15}, "plated": True, "padType": "NORMAL"}),
        _fmt("LINE", "gnd_seg_l", 334, {"netName": "GND", "layerId": 1, "startX": 430.0, "startY": 1100.0, "endX": 730.0, "endY": 1100.0, "width": 10.0}),
        _fmt("LINE", "gnd_seg_r", 335, {"netName": "GND", "layerId": 1, "startX": 730.0, "startY": 1100.0, "endX": 1030.0, "endY": 1100.0, "width": 10.0}),
        _fmt("LINE", "gnd_seg_d", 336, {"netName": "GND", "layerId": 1, "startX": 1030.0, "startY": 1100.0, "endX": 1030.0, "endY": 700.0, "width": 10.0}),
        _fmt("LINE", "gnd_seg_c1", 337, {"netName": "GND", "layerId": 1, "startX": 580.0, "startY": 500.0, "endX": 1030.0, "endY": 700.0, "width": 10.0}),
        # Also place an ARC and a VIA on GND inside MH1's NPTH clearance zone to ensure both are cleaned up
        _fmt("ARC", "gnd_arc_in", 338, {"netName": "GND", "layerId": 1, "startX": 710.0, "startY": 1100.0, "endX": 750.0, "endY": 1100.0, "arcAngle": 90.0, "width": 10.0}),
        _fmt("VIA", "gnd_via_in", 339, {"netName": "GND", "centerX": 730.0, "centerY": 1135.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
    ]
    proj = _write_synthetic_board(tmp_path / "p02_pourless", include_gnd_pours=False, extra_pcb_records=extra)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    patcher = SafeEpcb2Patcher(doc)
    res = repair_broken_mounting_holes_in_doc(doc, patcher, mode="convert_npth", dry_run=False)
    assert res["ok"] is True and res["repaired_count"] == 1
    assert res["repaired_holes"][0]["copper_cleanup"]["removed_arcs"] == 1
    assert res["repaired_holes"][0]["copper_cleanup"]["removed_vias"] == 1
    assert res["repaired_holes"][0]["old_net_split_detected"] is True
    assert res["repaired_holes"][0]["bypass_routed"] is True

    out_dir = tmp_path / "p02_out"
    post_doc = parse_epcb2(patcher.write_to_project(out_dir))
    assert "gnd_arc_in" not in post_doc.arcs and "gnd_via_in" not in post_doc.vias
    pf = run_preflight_audit(post_doc)
    unrouted_gnd = [f for f in pf.findings if f.code == "UNROUTED_NET" and (f.net_name or "").upper() == "GND"]
    assert unrouted_gnd == [], f"NPTH conversion left GND unrouted: {unrouted_gnd}"

    # Also verify safe abort when bypass routing is completely blocked by a full-height PROHIBIT keepout wall
    wall_extra = list(extra) + [
        _fmt("REGION", "block_wall", 340, {"layerId": 12, "regionType": "PROHIBIT", "prohibitVias": True, "prohibitTracks": True, "path": [[640.0, 0.0, "L", 820.0, 0.0, 820.0, 1500.0, 640.0, 1500.0, 640.0, 0.0]]}),
    ]
    proj_blk = _write_synthetic_board(tmp_path / "p02_blocked", include_gnd_pours=False, extra_pcb_records=wall_extra)
    doc_blk = parse_epcb2(find_epcb2_files(proj_blk)[0])
    p_blk = SafeEpcb2Patcher(doc_blk)
    res_blk = repair_broken_mounting_holes_in_doc(doc_blk, p_blk, mode="convert_npth", dry_run=False)
    assert res_blk["repaired_count"] == 0 and res_blk["skipped_count"] == 1
    assert "convert_npth_aborted_bypass_route_failed" in res_blk["skipped_holes"][0]["reason"]
    assert doc_blk.pads["mh_chain"].net_name == "GND" and doc_blk.pads["mh_chain"].raw.get("plated") is True


def test_p0_5_split_ground_no_gnd_vias_inside_pgnd_and_nudge_preserves_net(tmp_path: Path) -> None:
    """P0-5: On a split-ground GND + isolated PGND board, ZERO GND vias land inside PGND and nudged PGND via keeps net."""
    from shapely.geometry import Point, Polygon

    # Left half [20..940] = GND on L1+L2; Right half [1060..1980] = isolated PGND on L1+L2 (120 mil moat)
    gnd_path = [[20.0, 20.0, "L", 940.0, 20.0, 940.0, 1480.0, 20.0, 1480.0, 20.0, 20.0]]
    pgnd_path = [[1060.0, 20.0, "L", 1980.0, 20.0, 1980.0, 1480.0, 1060.0, 1480.0, 1060.0, 20.0]]
    extra = [
        _fmt("POUR", "gnd_l1", 400, {"netName": "GND", "layerId": 1, "name": "GND_L1", "order": 0, "path": gnd_path}),
        _fmt("POUR", "gnd_l2", 401, {"netName": "GND", "layerId": 2, "name": "GND_L2", "order": 0, "path": gnd_path}),
        _fmt("POUR", "pgnd_l1", 402, {"netName": "PGND", "layerId": 1, "name": "PGND_L1", "order": 0, "path": pgnd_path}),
        _fmt("POUR", "pgnd_l2", 403, {"netName": "PGND", "layerId": 2, "name": "PGND_L2", "order": 0, "path": pgnd_path}),
        # Existing isolated PGND via sitting on a silkscreen circle -> nudge MUST preserve netName="PGND"!
        _fmt("CIRCLE", "pgnd_silk", 404, {"layerId": 3, "cx": 1500.0, "cy": 750.0, "r": 12.0, "strokeWidth": 6.0}),
        _fmt("VIA", "pgnd_v0", 405, {"netName": "PGND", "centerX": 1504.0, "centerY": 750.0, "holeDiameter": 11.811, "viaDiameter": 23.622, "viaType": "NORMAL"}),
    ]
    proj = _write_synthetic_board(tmp_path / "p05_split", include_gnd_pours=False, extra_pcb_records=extra)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    patcher = SafeEpcb2Patcher(doc)
    res = add_collision_free_gnd_stitching_vias(doc, patcher, grid_pitch_mm=7.5)
    assert res["vias_added"] >= 6
    assert any(n["net"] == "PGND" for n in res["nudged_silkscreen_vias"])

    out_dir = tmp_path / "p05_out"
    post_doc = parse_epcb2(patcher.write_to_project(out_dir))
    gnd_poly = Polygon([(20, 20), (940, 20), (940, 1480), (20, 1480)])
    pgnd_poly = Polygon([(1060, 20), (1980, 20), (1980, 1480), (1060, 1480)])

    gnd_vias = [v for v in post_doc.vias.values() if (v.net_name or "").upper() == "GND"]
    pgnd_vias = [v for v in post_doc.vias.values() if (v.net_name or "").upper() == "PGND"]
    assert len(gnd_vias) >= 4 and len(pgnd_vias) >= 1
    for v in gnd_vias:
        assert not pgnd_poly.buffer(15.0).contains(Point(v.center_x, v.center_y)), f"GND via leaked into PGND pour at ({v.center_x},{v.center_y})"
    for v in pgnd_vias:
        assert not gnd_poly.buffer(15.0).contains(Point(v.center_x, v.center_y)), f"PGND via leaked into GND pour at ({v.center_x},{v.center_y})"
    assert check_copper_clearance_drc(post_doc, _build_pad_to_comp(post_doc)[0], {}, _parse_safe_rules_and_selectors(post_doc)) == []


def test_p0_6_sch_detach_preserves_t_junction_wire_bridge(tmp_path: Path) -> None:
    """P0-6: Detaching C1.1 from wg_left -- wg_mid(C1.1) -- wg_right keeps wg_left and wg_right electrically connected."""
    from rf_pilot.engine.pin_rewire_surgery import _detach_pin_from_sch_wires, _find_sch_pin_owner

    # Build a synthetic schematic with 3 separate WIRE groups forming a T-junction bridge:
    # R1.2 @ (120,100) --[wg_left]-- (140,100) --[wg_mid with C1.1 at (140,100) or (160,100)]-- (180,100) --[wg_right]-- R2.1 @ (200,100)
    for variant, c1_x in (("interior", 160.0), ("endpoint_with_interior_touch", 130.0)):
        sch_p = tmp_path / f"p06_{variant}.esch2"
        sym_u, part_id = "sym_p06", "pid_p06"
        lines = [
            _dochead("SYMBOL", sym_u),
            _fmt("META", "META", 1, {"title": "RES", "docType": 2}),
            _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
            _fmt("PART", part_id, 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
            _fmt("PIN", "ep1", 4, {"partId": part_id, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 0.0, "display": True}),
            _fmt("ATTR", "ea1", 5, {"partId": part_id, "parentId": "ep1", "key": "Pin Number", "value": "1"}),
            _fmt("PIN", "ep2", 6, {"partId": part_id, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 180.0, "display": True}),
            _fmt("ATTR", "ea2", 7, {"partId": part_id, "parentId": "ep2", "key": "Pin Number", "value": "2"}),
            _dochead("SCH_PAGE", "pg_p06"),
            _fmt("META", "META", 1, {"title": "P1"}),
            _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        ]
        tk = 10
        # R1.2=(120,100), R2.1=(220,100), C1.1=(c1_x,100)
        for cid, des, x, y, rot in (("sc_r1", "R1", 100.0, 100.0, 0.0), ("sc_r2", "R2", 240.0, 100.0, 0.0), ("sc_c1", "C1", c1_x, 120.0, 90.0)):
            lines.append(_fmt("COMPONENT", cid, tk, {"partId": part_id, "x": x, "y": y, "rotation": rot, "isMirror": False, "attrs": {}}))
            tk += 1
            for k, v in (("Symbol", sym_u), ("Designator", des), ("Value", "10k")):
                lines.append(_fmt("ATTR", f"{cid}_{k}", tk, {"parentId": cid, "key": k, "value": v}))
                tk += 1
        if variant == "interior":
            # wg_left: (120,100)-(140,100), wg_mid: (140,100)-(190,100) [C1.1 at 160], wg_right: (190,100)-(220,100)
            wdefs = [("wg_left", [(120.0, 100.0, 140.0, 100.0)]), ("wg_mid", [(140.0, 100.0, 190.0, 100.0)]), ("wg_right", [(190.0, 100.0, 220.0, 100.0)])]
        else:
            # C1.1 sits at endpoint (130,100) of wg_mid=(130,100)-(190,100), while wg_left touches wg_mid at interior (155,100) & wg_right touches (190,100)
            wdefs = [
                ("wg_left", [(120.0, 100.0, 120.0, 80.0), (120.0, 80.0, 155.0, 80.0), (155.0, 80.0, 155.0, 100.0)]),
                ("wg_mid", [(130.0, 100.0, 190.0, 100.0)]),
                ("wg_right", [(190.0, 100.0, 220.0, 100.0)]),
            ]
        for wid, segs in wdefs:
            lines.append(_fmt("WIRE", wid, tk, {"zIndex": 15}))
            tk += 1
            for si, (x0, y0, x1, y1) in enumerate(segs):
                lines.append(_fmt("LINE", f"{wid}_s{si}", tk, {"lineGroup": wid, "startX": x0, "startY": y0, "endX": x1, "endY": y1}))
                tk += 1
            lines.append(_fmt("ATTR", f"{wid}_net", tk, {"parentId": wid, "key": "NET", "value": "", "valueVisible": False}))
            tk += 1
        sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8")

        sdoc = parse_esch2(sch_p)
        sp = SafeEschPatcher(sdoc)
        c1, p1, tip1 = _find_sch_pin_owner(sdoc, "C1", "1")
        assert c1 is not None and p1 is not None and tip1 is not None
        _detach_pin_from_sch_wires(sp, c1, p1, tip1, "$1N10")
        out_sch = tmp_path / f"p06_{variant}_out.esch2"
        sp.write_to_file(out_sch)
        re_sdoc = parse_esch2(out_sch)
        r1_net = re_sdoc.get_component_pin_nets("R1").get("2", "")
        r2_net = re_sdoc.get_component_pin_nets("R2").get("1", "")
        c1_net = re_sdoc.get_component_pin_nets("C1").get("1", "")
        if variant == "interior":
            assert r1_net and r1_net == r2_net, f"[{variant}] T-junction broke: R1.2={r1_net!r} != R2.1={r2_net!r}"
            assert c1_net != r1_net, f"[{variant}] C1.1 was not detached from {r1_net!r}!"
        else:
            # Verify physical wire connectivity R1.2 -> wg_left -> backed-off wg_mid -> wg_right -> R2.1 while C1.1 is detached!
            from rf_pilot.eprj3.sch_parser import _point_on_segment

            _, tip_r1 = re_sdoc.get_component_pin_info("R1", "2")
            _, tip_r2 = re_sdoc.get_component_pin_info("R2", "1")
            _, tip_c1 = re_sdoc.get_component_pin_info("C1", "1")
            assert tip_r1 is not None and tip_r2 is not None and tip_c1 is not None
            all_segs = [(s.start_x, s.start_y, s.end_x, s.end_y) for w in re_sdoc.wires.values() for s in w.segments]
            # C1.1 must NOT touch any remaining wire segment
            assert not any(_point_on_segment(tip_c1[0], tip_c1[1], *sg, tol=0.6) for sg in all_segs)
            # BFS across touching segments from tip_r1 must reach tip_r2!
            visited_i: set[int] = set()
            q_i = [i for i, sg in enumerate(all_segs) if _point_on_segment(tip_r1[0], tip_r1[1], *sg, tol=0.6)]
            visited_i.update(q_i)
            while q_i:
                cur_i = q_i.pop()
                a0x, a0y, a1x, a1y = all_segs[cur_i]
                for j, sg in enumerate(all_segs):
                    if j in visited_i:
                        continue
                    b0x, b0y, b1x, b1y = sg
                    if (
                        _point_on_segment(a0x, a0y, *sg, tol=0.6)
                        or _point_on_segment(a1x, a1y, *sg, tol=0.6)
                        or _point_on_segment(b0x, b0y, a0x, a0y, a1x, a1y, tol=0.6)
                        or _point_on_segment(b1x, b1y, a0x, a0y, a1x, a1y, tol=0.6)
                    ):
                        visited_i.add(j)
                        q_i.append(j)
            assert any(_point_on_segment(tip_r2[0], tip_r2[1], *all_segs[i], tol=0.6) for i in visited_i), (
                f"[{variant}] R1.2 and R2.1 lost physical wire bridge! segs={all_segs}"
            )


def test_p1_1_schottky_strategy_emits_schottky_symbol_not_capacitor(tmp_path: Path) -> None:
    """P1-1: Negative-rail strategy='schottky' (-3.3V, SS34) emits SCHOTTKY_2P_STD (K/A), NEVER CAP_2P_STD."""
    proj = _write_synthetic_board(tmp_path / "p11_schottky", with_schematic=True)
    # Rename VCC -> -3V3 on both PCB and SCH so apply_power_rail_protection selects strategy="schottky"
    for p in (proj / "pcb" / "PCB1.epcb2", proj / "sch" / "Schematic1" / "P1.esch2"):
        p.write_text(p.read_text(encoding="utf-8").replace('"VCC"', '"-3V3"'), encoding="utf-8")

    doc = parse_epcb2(find_epcb2_files(proj)[0])
    sdoc = parse_esch2(find_esch2_files(proj)[0])
    p, sp = SafeEpcb2Patcher(doc), SafeEschPatcher(sdoc)
    res = apply_power_rail_protection(
        doc, p, sp,
        {"vin_raw_net": "-3V3", "rail_v_min": -3.3, "rail_v_max": -3.3, "strategy": "schottky", "downstream_pins": [("R1", "1")], "route_after": False},
    )
    assert res["ok"] is True and res["strategy"] == "schottky"
    d_rec = next(c for c in res["inserted_components"] if c["lcsc_id"] == "C8678")

    out_dir = tmp_path / "p11_out"
    w_pcb = p.write_to_project(out_dir, sch_patchers=sp)
    re_sch = parse_esch2(find_esch2_files(out_dir)[0])
    re_pcb = parse_epcb2(w_pcb)
    d_comp = re_sch.get_component(d_rec["designator"])
    assert d_comp is not None
    sym_title = str((re_sch.symbol_meta.get(d_comp.symbol_uuid) or {}).get("title") or "")
    assert sym_title == "SCHOTTKY_2P_STD", f"Expected SCHOTTKY_2P_STD, got {sym_title!r}"
    assert "CAP_2P_STD" not in sym_title
    pin_names = {pin.pin_number: pin.pin_name for pin in (re_sch.symbol_pins.get(d_comp.symbol_uuid) or {}).values()}
    assert pin_names == {"1": "K", "2": "A"}
    assert audit_sch_pcb_parity(re_pcb, sch_docs=[re_sch])["status"] == "matched"


def test_p1_2_clustered_corner_gnd_vias_force_grid_and_spatial_void_fill(tmp_path: Path) -> None:
    """P1-2: When 7+ GND vias are clustered in one corner, force_grid=True (and spatial void detection) fills uncovered regions."""
    clustered = [(100.0 + 30.0 * (i % 3), 100.0 + 30.0 * (i // 3)) for i in range(9)]
    # 1) force_grid=True fills uncovered right/top region of board
    proj_fg = _write_synthetic_board(tmp_path / "p12_fg", gnd_vias=clustered)
    doc_fg = parse_epcb2(find_epcb2_files(proj_fg)[0])
    patcher_fg = SafeEpcb2Patcher(doc_fg)
    res_fg = add_collision_free_gnd_stitching_vias(doc_fg, patcher_fg, grid_pitch_mm=7.5, force_grid=True)
    assert res_fg["vias_added"] >= 8
    assert "FORCE_GRID" in res_fg["triggered_by"]
    assert any(xy[0] > 1200.0 and xy[1] > 800.0 for xy in res_fg["gnd_via_coords"])

    # 2) force_grid=False ALSO catches large spatial coverage voids (> 1.35 * grid_pitch_mm)
    proj_sv = _write_synthetic_board(tmp_path / "p12_sv", gnd_vias=clustered)
    doc_sv = parse_epcb2(find_epcb2_files(proj_sv)[0])
    patcher_sv = SafeEpcb2Patcher(doc_sv)
    res_sv = add_collision_free_gnd_stitching_vias(doc_sv, patcher_sv, grid_pitch_mm=7.5, force_grid=False)
    assert res_sv["vias_added"] >= 6
    assert "SPATIAL_GND_STITCHING_VOID" in res_sv["triggered_by"]
    assert any(xy[0] > 1200.0 and xy[1] > 800.0 for xy in res_sv["gnd_via_coords"])


def test_p1_3_power_protection_param_aliases_and_positive_rail_0r_debug(tmp_path: Path) -> None:
    """P1-3: Accept include_ferrite/include_0ohm_debug aliases and insert 0Ω C21189 on positive rails when enabled."""
    # Positive rail with include_debug_0r=True -> inserts downstream 0Ω C21189 bridging FILT -> FILT_LOAD
    built_pos_0r = build_power_protection_spec("+12V", 12.0, 12.0, [("U1", "8")], include_debug_0r=True)
    ser_pos = built_pos_0r["split_spec"].branches[0].insert_components
    assert any(c["lcsc_id"] == "C21189" and c["value"] == "0Ω" for c in ser_pos)
    assert built_pos_0r["final_downstream_net"] == "+12V_FILT_LOAD"

    # Legacy positive rail without include_debug_0r -> preserves +12V_FILT without 0Ω resistor
    built_pos_legacy = build_power_protection_spec("+12V", 12.0, 12.0, [("U1", "8")])
    assert not any(c["lcsc_id"] == "C21189" for c in built_pos_legacy["split_spec"].branches[0].insert_components)
    assert built_pos_legacy["final_downstream_net"] == "+12V_FILT"

    # Parameter aliases via apply_power_rail_protection: include_ferrite=False + include_0ohm_debug=True
    proj = _write_synthetic_board(tmp_path / "p13_alias", with_schematic=True)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    sdoc = parse_esch2(find_esch2_files(proj)[0])
    p, sp = SafeEpcb2Patcher(doc), SafeEschPatcher(sdoc)
    res = apply_power_rail_protection(
        doc, p, sp,
        {
            "vin_raw_net": "VCC", "rail_v_min": 5.0, "rail_v_max": 5.0,
            "downstream_pins": [("R1", "1")], "include_led": False,
            "include_ferrite": False, "include_0ohm_debug": True, "route_after": False,
        },
    )
    assert res["ok"] is True
    inserted = res["inserted_components"]
    assert not any(c["role"] == "ferrite_bead" for c in inserted), "include_ferrite=False alias was ignored!"
    assert any(c["lcsc_id"] == "C21189" for c in inserted), "include_0ohm_debug=True alias was ignored on positive rail!"


def test_p1_7_multipage_sch_rewire_and_one_pin_electrical_terminal_guard(tmp_path: Path) -> None:
    """P1-7: rewire_component_pins finds targets on P2.esch2; mounting_hole_fixer never converts 1-pin electrical terminals."""
    # Part A: Multi-page SCH project where C5 lives ONLY on P2.esch2
    fp_uuid = "fp00000000000603"
    extra_c5 = [
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_c5", "1", "p1"], separators=(",", ":")), 450, {"padNet": "VCC"}),
        _fmt("PAD_NET", json.dumps(["PAD_NET", "comp_c5", "2", "p2"], separators=(",", ":")), 451, {"padNet": "GND"}),
        _fmt("COMPONENT", "comp_c5", 452, {"layerId": 1, "x": 1200.0, "y": 500.0, "angle": 0.0, "attrs": {"Designator": "C5", "Value": "100nF", "Unique ID": "gge55", "Footprint": fp_uuid, "FootprintName": "R0603"}}),
    ]
    proj_mp = _write_synthetic_board(tmp_path / "p17_mp", with_schematic=True, extra_pcb_records=extra_c5)
    part_id, sym_c_uuid = "pid_test", "sym0000000000cap"
    p2_lines = [
        _dochead("SYMBOL", sym_c_uuid),
        _fmt("META", "META", 1, {"title": "CAP", "docType": 2}),
        _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _fmt("PART", part_id, 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _fmt("PIN", "ep1", 4, {"partId": part_id, "x": -20.0, "y": 0.0, "length": 10.0, "rotation": 0.0, "display": True}),
        _fmt("ATTR", "ea1", 5, {"partId": part_id, "parentId": "ep1", "key": "Pin Number", "value": "1"}),
        _fmt("PIN", "ep2", 6, {"partId": part_id, "x": 20.0, "y": 0.0, "length": 10.0, "rotation": 180.0, "display": True}),
        _fmt("ATTR", "ea2", 7, {"partId": part_id, "parentId": "ep2", "key": "Pin Number", "value": "2"}),
        _dochead("SCH_PAGE", "schpage000000002"),
        _fmt("META", "META", 1, {"title": "P2"}),
        _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _fmt("COMPONENT", "sc_c5", 10, {"partId": part_id, "x": 200.0, "y": 200.0, "rotation": 0.0, "isMirror": False, "attrs": {}}),
        _fmt("ATTR", "sc_c5_s", 11, {"parentId": "sc_c5", "key": "Symbol", "value": sym_c_uuid}),
        _fmt("ATTR", "sc_c5_d", 12, {"parentId": "sc_c5", "key": "Designator", "value": "C5"}),
        _fmt("ATTR", "sc_c5_v", 13, {"parentId": "sc_c5", "key": "Value", "value": "100nF"}),
        _fmt("ATTR", "sc_c5_u", 14, {"parentId": "sc_c5", "key": "Unique ID", "value": "gge55"}),
        _fmt("WIRE", "w_c5_1", 15, {"zIndex": 15}),
        _fmt("LINE", "w_c5_1_l", 16, {"lineGroup": "w_c5_1", "startX": 180.0, "startY": 200.0, "endX": 150.0, "endY": 200.0}),
        _fmt("ATTR", "w_c5_1_n", 17, {"parentId": "w_c5_1", "key": "NET", "value": "VCC", "valueVisible": True}),
        _fmt("WIRE", "w_c5_2", 18, {"zIndex": 15}),
        _fmt("LINE", "w_c5_2_l", 19, {"lineGroup": "w_c5_2", "startX": 220.0, "startY": 200.0, "endX": 250.0, "endY": 200.0}),
        _fmt("ATTR", "w_c5_2_n", 20, {"parentId": "w_c5_2", "key": "NET", "value": "GND", "valueVisible": True}),
    ]
    (proj_mp / "sch" / "Schematic1" / "P2.esch2").write_text("\n".join(p2_lines) + "\n", encoding="utf-8")

    out_mp = tmp_path / "p17_mp_out"
    res_mp = rewire_component_pins(
        proj_mp, [PinRewireOp(designator="C5", pin="1", from_net="VCC", to_net="SIG_OUT", new_value="10nF")],
        output_dir=out_mp, confirmed=True, dry_run=False,
    )
    assert res_mp["ok"] is True, res_mp
    assert res_mp["sch_pcb_parity"]["status"] == "matched"
    post_p2 = parse_esch2(out_mp / "sch" / "Schematic1" / "P2.esch2")
    assert post_p2.get_component_pin_nets("C5").get("1") == "SIG_OUT"
    assert post_p2.get_component("C5").attrs.get("Value") == "10nF"

    # Part B: 1-pin electrical terminals (J1 BANANA, TB1 SCREW_TERM, TP1 TESTPOINT, P1 PGND, CN1, X1 TURRET) MUST be skipped!
    drill_30 = round(3.0 * MM_TO_MIL, 4)
    pad_15 = round(1.524 * MM_TO_MIL, 4)
    fp_1p = "fp00000000001pin"
    fp_1p_block = [
        _dochead("FOOTPRINT", fp_1p),
        _fmt("META", "META", 1, {"title": "PAD_1P_BROKEN", "description": "1-pin", "tags": [], "source": ""}),
        _fmt("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0, "unit": "mil", "layerBrightness": "NORMAL"}),
        _fmt("PAD", "p1", 3, {"layerId": 12, "num": "1", "centerX": 0.0, "centerY": 0.0, "padAngle": 0, "hole": {"holeType": "ROUND", "width": drill_30, "height": drill_30}, "defaultPad": {"padType": "ELLIPSE", "width": pad_15, "height": pad_15}, "plated": True, "padType": "NORMAL"}),
    ]
    term_recs: list[str] = []
    tk = 500
    cases = [
        ("c_j1", "J1", "BANANA_4MM", "GND", 200.0, 1200.0),
        ("c_tb1", "TB1", "SCREW_TERM_1P", "GND", 450.0, 1200.0),
        ("c_tp1", "TP1", "TESTPOINT_3MM", "GND", 700.0, 1200.0),
        ("c_p1", "P1", "POST_1P", "PGND", 950.0, 1200.0),
        ("c_cn1", "CN1", "HEADER_1P", "GND", 1200.0, 1200.0),
        ("c_x1", "X1", "TURRET_LUG", "GND", 1450.0, 1200.0),
        # Genuine mechanical mounting hole MH1 -> MUST BE REPAIRED!
        ("c_mh1", "MH1", "MountingHole_M3", "GND", 1700.0, 1200.0),
    ]
    for cid, des, fp_nm, net, cx, cy in cases:
        term_recs.append(_fmt("PAD_NET", json.dumps(["PAD_NET", cid, "1", "p1"], separators=(",", ":")), tk, {"padNet": net}))
        tk += 1
        term_recs.append(_fmt("COMPONENT", cid, tk, {"layerId": 1, "x": cx, "y": cy, "angle": 0.0, "attrs": {"Designator": des, "Value": fp_nm, "Unique ID": f"u_{cid}", "Footprint": fp_1p, "FootprintName": fp_nm}}))
        tk += 1

    proj_t = _write_synthetic_board(tmp_path / "p17_terms", extra_fp_blocks=fp_1p_block, extra_pcb_records=term_recs)
    out_t = tmp_path / "p17_terms_out"
    res_t = fix_broken_mounting_holes(proj_t, output_dir=out_t, mode="auto", confirmed=True, dry_run=False)
    assert res_t["ok"] is True
    assert res_t["repaired_count"] == 1
    assert res_t["repaired_holes"][0]["designator"] == "MH1"
    assert res_t["skipped_count"] == 6
    skipped_reasons = {s["reason"] for s in res_t["skipped_holes"]}
    assert all("electrical_terminal" in r for r in skipped_reasons), f"Unexpected skip reasons: {skipped_reasons}"


def test_r2_gnd_stitching_live_net_preservation_4layer_power_plane_and_epro2(tmp_path: Path) -> None:
    """Round 2 Red-Team regressions:
    - P0-R2-1: board_expansion live create_vias preserves PGND/AGND net (0 GND vias inside PGND).
    - P1-R2-1: 4-layer board with full inner L3 (17) 3V3 dynamic POUR still gets GND stitching vias.
    - P1-R2-2: add_collision_free_gnd_stitching_vias works cleanly on zipped .epro2 archives without JSONDecodeError.
    """
    import zipfile
    from rf_pilot.engine.board_expansion import execute_pcb_geometry_fix_op

    # 1) P0-R2-1: Split GND (left X=20..900) vs isolated PGND (right X=1100..1980)
    split_recs = [
        _fmt("POUR", "p_gnd_l1", 600, {"layerId": 1, "netName": "GND", "path": [[20, 20, "L", 900, 20, 900, 1480, 20, 1480, 20, 20]]}),
        _fmt("POUR", "p_gnd_l2", 601, {"layerId": 2, "netName": "GND", "path": [[20, 20, "L", 900, 20, 900, 1480, 20, 1480, 20, 20]]}),
        _fmt("POUR", "p_pgnd_l1", 602, {"layerId": 1, "netName": "PGND", "path": [[1100, 20, "L", 1980, 20, 1980, 1480, 1100, 1480, 1100, 20]]}),
        _fmt("POUR", "p_pgnd_l2", 603, {"layerId": 2, "netName": "PGND", "path": [[1100, 20, "L", 1980, 20, 1980, 1480, 1100, 1480, 1100, 20]]}),
    ]
    proj_sp = _write_synthetic_board(tmp_path / "r2_split", include_gnd_pours=False, extra_pcb_records=split_recs)
    doc_sp = parse_epcb2(find_epcb2_files(proj_sp)[0])
    patcher_sp = SafeEpcb2Patcher(doc_sp)
    live_ops: dict[str, list] = {"create_vias": []}
    _, ex_it, _, _ = execute_pcb_geometry_fix_op(doc_sp, patcher_sp, "RSH-GND", {"op": "gnd_stitching", "grid_pitch_mm": 7.5}, live_ops)
    assert ex_it["vias_added"] >= 4
    assert any(v["net"] == "PGND" for v in live_ops["create_vias"])
    assert not any(v["net"] == "GND" and v["x"] > 1000.0 for v in live_ops["create_vias"])
    assert not any(v["net"] == "PGND" and v["x"] < 1000.0 for v in live_ops["create_vias"])

    # 2) P1-R2-1: 4-layer board L1=GND, L2(15)=GND, L3(17)=3V3 POUR, L4(2)=GND
    l4_recs = [
        _fmt("LAYER", "layer_15", 610, {"layerId": 15, "name": "Inner1", "type": "SIGNAL", "active": True}),
        _fmt("LAYER", "layer_17", 611, {"layerId": 17, "name": "Inner2", "type": "SIGNAL", "active": True}),
        _fmt("POUR", "p_l15_gnd", 612, {"layerId": 15, "netName": "GND", "path": [[20, 20, "L", 1980, 20, 1980, 1480, 20, 1480, 20, 20]]}),
        _fmt("POUR", "p_l17_3v3", 613, {"layerId": 17, "netName": "3V3", "path": [[20, 20, "L", 1980, 20, 1980, 1480, 20, 1480, 20, 20]]}),
    ]
    proj_4l = _write_synthetic_board(tmp_path / "r2_4layer", include_gnd_pours=True, extra_pcb_records=l4_recs)
    doc_4l = parse_epcb2(find_epcb2_files(proj_4l)[0])
    patcher_4l = SafeEpcb2Patcher(doc_4l)
    res_4l = add_collision_free_gnd_stitching_vias(doc_4l, patcher_4l, grid_pitch_mm=7.5, force_grid=True)
    assert res_4l["vias_added"] >= 4, f"4L board with L3 3V3 plane got blocked: {res_4l}"
    assert res_4l["remaining_no_stitching"] is False

    # 3) P1-R2-2: Zipped .epro2 archive must NOT raise JSONDecodeError
    epro2_path = tmp_path / "r2_archive.epro2"
    epcb_src = find_epcb2_files(proj_4l)[0]
    with zipfile.ZipFile(epro2_path, "w") as zf:
        zf.write(epcb_src, arcname="PCB/PCB1.epcb2")
    doc_zip = parse_epcb2(epro2_path)
    patcher_zip = SafeEpcb2Patcher(doc_zip)
    res_zip = add_collision_free_gnd_stitching_vias(doc_zip, patcher_zip, grid_pitch_mm=7.5, force_grid=True)
    assert res_zip["vias_added"] >= 4
