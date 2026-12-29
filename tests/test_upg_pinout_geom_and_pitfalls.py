"""Regression & physics verification tests for UPG-002 (spatial TAB/lead pinout geometry)
and UPG-011a (RF-chain-aware through-hole SMA pitfall with right-angle vs straight wording).
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from rf_pilot.engine.package_pinout_geom import (
    compute_pad_area_mil2,
    resolve_tabbed_package_spatial_pins,
)
from rf_pilot.engine.pitfall_memory import (
    RULE_PACKAGE_PINOUT_MISMATCH,
    RULE_PITFALL_HIT,
    _match_pinout_spec,
    audit_board_pitfalls,
    audit_package_pinout_mismatches,
)
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    PadPrimitive,
    PcbDocument,
    find_epcb2_files,
    parse_epcb2,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
LAB2_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB2" / "LAB2.epru"
LAB3_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB3" / "LAB3.epru"
LAB4_EPRU = REPO_ROOT / "output" / "user_labs" / "LAB4" / "LAB4.epru"
LAB5_BLIND_EPCB2 = REPO_ROOT / "output" / "blind_study_labs" / "LAB5" / "LAB5" / "LAB5" / "pcb" / "PCB1.epcb2"
LAB5_USER_EPCB2 = REPO_ROOT / "output" / "user_labs" / "LAB5" / "LAB5.epcb2"


def _empty_doc() -> PcbDocument:
    return PcbDocument(
        source_path=Path("synthetic_upg.epcb2"),
        doc_uuid="upg_doc",
        client="test",
        max_ticket=1,
        pcb_block_end_line=1,
    )


def _xform_easyeda(
    cx: float, cy: float, lx: float, ly: float, angle_deg: float, layer_id: int
) -> tuple[float, float]:
    """Exact EasyEDA Pro pad world expansion matching `pcb_reader.py`."""
    if layer_id == 2:
        ly = -ly
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    return (cx + lx * ca - ly * sa, cy + lx * sa + ly * ca)


def _add_tabbed_regulator(
    doc: PcbDocument,
    *,
    cid: str,
    des: str,
    value: str,
    footprint: str,
    layer_id: int,
    angle_deg: float,
    pad_specs: list[tuple[str, float, float, float, float, str, str]],
    cx: float = 500.0,
    cy: float = -500.0,
) -> ComponentPrimitive:
    """Place a tabbed regulator with local pad specs `(pad_num, lx, ly, w, h, net, sym_name)`."""
    comp = ComponentPrimitive(
        id=cid,
        ticket=1,
        layer_id=layer_id,
        x=cx,
        y=cy,
        angle=angle_deg,
        designator=des,
        attrs={"Value": value, "FootprintName": footprint},
    )
    doc.components[cid] = comp
    pin_nets: dict[str, str] = {}
    pin_meta: dict[str, dict[str, str]] = {}
    for idx, (pnum, lx, ly, w, h, net, sym_name) in enumerate(pad_specs, start=1):
        wx, wy = _xform_easyeda(cx, cy, lx, ly, angle_deg, layer_id)
        doc.pads[f"{cid}_p{idx}"] = PadPrimitive(
            id=f"{cid}_p{idx}",
            ticket=idx + 1,
            net_name=net,
            layer_id=layer_id,
            num=pnum,
            center_x=wx,
            center_y=wy,
            pad_angle=angle_deg,
            default_pad={"padType": "RECT", "width": w, "height": h, "radius": 0.0},
            hole=None,
        )
        if pnum and net:
            pin_nets[pnum] = net
        if pnum and sym_name:
            pin_meta[pnum] = {"name": sym_name, "type": "Power", "net": net}
    doc.component_pin_nets[cid] = pin_nets
    doc.component_pin_meta[cid] = pin_meta
    return comp


# ---------------------------------------------------------------------------
# UPG-002: Pad Area & Spatial TAB / Lead Geometry Pinout Verification
# ---------------------------------------------------------------------------


def test_pad_area_calculation_all_shapes_and_missing_fallback() -> None:
    p_rect = PadPrimitive("p1", 1, "N", 1, "1", 0, 0, 0, {"padType": "RECT", "width": 60.0, "height": 120.0})
    assert compute_pad_area_mil2(p_rect) == pytest.approx(7200.0)

    p_rrect = PadPrimitive("p2", 1, "N", 1, "1", 0, 0, 0, {"padType": "RECT", "width": 100.0, "height": 100.0, "radius": 10.0})
    assert compute_pad_area_mil2(p_rrect) == pytest.approx(10000.0 - (4.0 - math.pi) * 100.0)

    p_ellipse = PadPrimitive("p3", 1, "N", 1, "1", 0, 0, 0, {"padType": "ELLIPSE", "width": 100.0, "height": 100.0})
    assert compute_pad_area_mil2(p_ellipse) == pytest.approx(math.pi * 2500.0)

    p_oval = PadPrimitive("p4", 1, "N", 1, "1", 0, 0, 0, {"padType": "OVAL", "width": 20.0, "height": 60.0})
    assert compute_pad_area_mil2(p_oval) == pytest.approx(math.pi * 100.0 + 20.0 * 40.0)

    p_poly = PadPrimitive(
        "p5", 1, "N", 1, "1", 0, 0, 0,
        {"padType": "POLYGON", "path": [[0.0, 0.0, "L", 200.0, 0.0, 200.0, 250.0, 0.0, 250.0, 0.0, 0.0]]},
    )
    assert compute_pad_area_mil2(p_poly) == pytest.approx(50000.0)

    p_empty = PadPrimitive("p6", 1, "N", 1, "1", 0, 0, 0, {})
    assert compute_pad_area_mil2(p_empty) is None


def test_upg002_three_pad_dpak_tab_as_pad3_zero_false_positive() -> None:
    """Exact geometry of EasyEDA 3-pad TO-252-2 (DPAK) with TAB=pad#3, Left=pad#1, Right=pad#2."""
    doc = _empty_doc()
    comp = ComponentPrimitive(
        id="u2_dpak",
        ticket=1,
        layer_id=1,
        x=575.0,
        y=-1000.0,
        angle=-90.0,
        designator="U2",
        attrs={"Value": "LM317MDT-TR", "FootprintName": "TO-252-2_L6.6-W6.1-P4.57-LS9.9-TL"},
    )
    doc.components[comp.id] = comp
    doc.pads["u2_dpak_p1"] = PadPrimitive(
        "u2_dpak_p1", 2, "$1N10", 1, "1", 664.96, -858.76, 180.0,
        {"padType": "RECT", "width": 62.992, "height": 118.11, "radius": 0},
    )
    doc.pads["u2_dpak_p2"] = PadPrimitive(
        "u2_dpak_p2", 3, "$1N7", 1, "2", 485.04, -858.71, 0.0,
        {"padType": "RECT", "width": 62.992, "height": 118.11, "radius": 0},
    )
    doc.pads["u2_dpak_p3"] = PadPrimitive(
        "u2_dpak_p3", 4, "5VOUT", 1, "3", 575.0, -1141.29, 180.0,
        {"padType": "RECT", "width": 228.346, "height": 244.094, "radius": 0},
    )
    doc.component_pin_nets[comp.id] = {"1": "$1N10", "2": "$1N7", "3": "5VOUT"}
    doc.component_pin_meta[comp.id] = {
        "1": {"name": "ADJ", "type": "Undefined", "net": "$1N10"},
        "2": {"name": "VIN", "type": "Power", "net": "$1N7"},
        "3": {"name": "VOUT", "type": "Power", "net": "5VOUT"},
    }

    spec = _match_pinout_spec("LM317MDT-TR", "TO-252-2")
    assert spec is not None
    res = resolve_tabbed_package_spatial_pins(
        comp, list(doc.pads.values()), spec, doc.component_pin_meta[comp.id], doc.component_pin_nets[comp.id]
    )
    assert res is not None
    assert res.tab_pad_num == "3"
    assert res.tab_area_ratio > 7.0
    by_slot = {e.spatial_slot: e for e in res.entries}
    assert by_slot["LEFT_LEAD"].pad_num == "1" and by_slot["LEFT_LEAD"].expected_role == "ADJ"
    assert by_slot["TAB"].pad_num == "3" and by_slot["TAB"].expected_role == "VOUT"
    assert by_slot["RIGHT_LEAD"].pad_num == "2" and by_slot["RIGHT_LEAD"].expected_role == "VIN"

    assert audit_package_pinout_mismatches(doc) == []


@pytest.mark.parametrize("layer_id", [1, 2])
@pytest.mark.parametrize("angle_deg", [0.0, 90.0, -90.0, 180.0])
def test_upg002_3pad_and_4pad_dpak_all_orientations_valid_and_swapped(
    layer_id: int, angle_deg: float
) -> None:
    """Verify both 0 FP on properly wired parts and CRITICAL catches on true physical swaps
    across Top/Bottom layers and 0°/90°/-90°/180° rotations for 3-pad DPAK & 4-pad DPAK/SOT-223.
    """
    # 1. Valid 3-pad DPAK LM317 (EasyEDA numbering: pad#1=Left ADJ, pad#2=Right VIN, pad#3=TAB VOUT)
    doc_ok3 = _empty_doc()
    _add_tabbed_regulator(
        doc_ok3, cid="u_lm3", des="U1", value="LM317MDT-TR", footprint="TO-252-2",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "ADJ_N", "ADJ"),
            ("2", +90.0, -140.0, 63.0, 118.0, "12V", "VIN"),
            ("3", 0.0, +140.0, 228.0, 244.0, "5V", "VOUT"),
        ],
    )
    # Also valid 3-pad DPAK 7805 with pad#3=TAB(GND), pad#1=Left(VIN), pad#2=Right(VOUT)
    _add_tabbed_regulator(
        doc_ok3, cid="u_78", des="U2", value="L7805CD2T", footprint="TO-263-2",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -100.0, -160.0, 65.0, 120.0, "12V", "VIN"),
            ("2", +100.0, -160.0, 65.0, 120.0, "5V", "VOUT"),
            ("3", 0.0, +160.0, 260.0, 260.0, "GND", "GND"),
        ],
        cx=1200.0,
    )
    assert audit_package_pinout_mismatches(doc_ok3) == []

    # 2. Valid 4-pad DPAK LM317 (with shortened center stub lead) + 4-pad SOT-223 AMS1117
    doc_ok4 = _empty_doc()
    _add_tabbed_regulator(
        doc_ok4, cid="u_lm4", des="U3", value="LM317MDT-TR", footprint="TO-252-3",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "ADJ_N", "ADJ"),
            ("2", 0.0, -95.0, 50.0, 50.0, "", ""),  # cropped NC center stub
            ("3", +90.0, -140.0, 63.0, 118.0, "12V", "VIN"),
            ("4", 0.0, +140.0, 228.0, 244.0, "5V", "VOUT"),
        ],
    )
    _add_tabbed_regulator(
        doc_ok4, cid="u_1117", des="U4", value="AMS1117-3.3", footprint="SOT-223",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -122.0, 38.0, 78.0, "GND", "GND"),
            ("2", 0.0, -122.0, 38.0, 78.0, "3V3", "VOUT"),
            ("3", +90.0, -122.0, 38.0, 78.0, "5V", "VIN"),
            ("4", 0.0, +122.0, 130.0, 78.0, "3V3", "VOUT"),
        ],
        cx=1200.0,
    )
    assert audit_package_pinout_mismatches(doc_ok4) == []

    # 3. TRUE PHYSICAL SWAP on 3-pad DPAK: TO-220 pin numbers (2=VOUT, 3=VIN) wired onto TO-252-2 (pad#2=Right, pad#3=TAB)!
    doc_bad3_to220 = _empty_doc()
    _add_tabbed_regulator(
        doc_bad3_to220, cid="u_bad3a", des="U10", value="LM317MDT-TR", footprint="TO-252-2",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "ADJ_N", "ADJ"),
            ("2", +90.0, -140.0, 63.0, 118.0, "5V", "VOUT"),    # WRONG: physical Right lead expects VIN!
            ("3", 0.0, +140.0, 228.0, 244.0, "12V", "VIN"),     # WRONG: physical TAB expects VOUT!
        ],
    )
    # Also test Left/Right swap WITHOUT symbol names (pure rail-voltage spatial catch!)
    _add_tabbed_regulator(
        doc_bad3_to220, cid="u_bad3b", des="U11", value="LM317MDT-TR", footprint="TO-252-2",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "12V", ""),       # WRONG: physical Left lead expects ADJ!
            ("2", +90.0, -140.0, 63.0, 118.0, "ADJ_N", ""),
            ("3", 0.0, +140.0, 228.0, 244.0, "5V", ""),
        ],
        cx=1200.0,
    )
    hits3 = audit_package_pinout_mismatches(doc_bad3_to220)
    assert {h.designators[0] for h in hits3} == {"U10", "U11"}
    assert all(
        h.code == RULE_PACKAGE_PINOUT_MISMATCH
        and h.severity == "CRITICAL"
        and h.confidence == "CONFIRMED"
        and h.metrics["verification_mode"] == "spatial_tab_geometry"
        and h.metrics["is_bottom_layer"] is (layer_id == 2)
        for h in hits3
    )

    # 4. TRUE PHYSICAL SWAP on 4-pad DPAK & SOT-223: Left/Right swapped + Center-vs-TAB net conflict
    doc_bad4 = _empty_doc()
    _add_tabbed_regulator(
        doc_bad4, cid="u_bad4a", des="U12", value="AMS1117-3.3", footprint="SOT-223",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -122.0, 38.0, 78.0, "5V", ""),         # WRONG: physical Left expects GND/ADJ!
            ("2", 0.0, -122.0, 38.0, 78.0, "3V3", ""),
            ("3", +90.0, -122.0, 38.0, 78.0, "GND", ""),        # WRONG: physical Right expects VIN!
            ("4", 0.0, +122.0, 130.0, 78.0, "3V3", ""),
        ],
    )
    _add_tabbed_regulator(
        doc_bad4, cid="u_bad4b", des="U13", value="LM317MDT-TR", footprint="TO-252-3",
        layer_id=layer_id, angle_deg=angle_deg,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "ADJ_N", "ADJ"),
            ("2", 0.0, -140.0, 50.0, 60.0, "GND", ""),          # WRONG: conflicts with VOUT TAB & shorted to GND!
            ("3", +90.0, -140.0, 63.0, 118.0, "12V", "VIN"),
            ("4", 0.0, +140.0, 228.0, 244.0, "5V", "VOUT"),
        ],
        cx=1200.0,
    )
    hits4 = audit_package_pinout_mismatches(doc_bad4)
    assert {h.designators[0] for h in hits4} == {"U12", "U13"}
    assert all(
        h.code == RULE_PACKAGE_PINOUT_MISMATCH
        and h.severity == "CRITICAL"
        and h.metrics["verification_mode"] == "spatial_tab_geometry"
        for h in hits4
    )


def test_upg002_neg_reg_and_fallback_when_pad_geometry_absent_or_collinear() -> None:
    doc = _empty_doc()
    # Valid LM7905 3-pad DPAK with TAB=pad#3 (-12V), Left=pad#1 (GND), Right=pad#2 (-5V) -> 0 FP
    _add_tabbed_regulator(
        doc, cid="u_79_ok", des="U1", value="LM7905", footprint="TO-252-2",
        layer_id=1, angle_deg=0.0,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "GND", "GND"),
            ("2", +90.0, -140.0, 63.0, 118.0, "-5V", "VOUT"),
            ("3", 0.0, +140.0, 228.0, 244.0, "-12V", "VIN"),
        ],
    )
    # Swapped LM7905 3-pad DPAK (wired like 7805: Left=-12V, TAB=GND, Right=-5V) -> CRITICAL
    _add_tabbed_regulator(
        doc, cid="u_79_bad", des="U2", value="LM7905", footprint="TO-252-2",
        layer_id=1, angle_deg=0.0,
        pad_specs=[
            ("1", -90.0, -140.0, 63.0, 118.0, "-12V", ""),
            ("2", +90.0, -140.0, 63.0, 118.0, "-5V", ""),
            ("3", 0.0, +140.0, 228.0, 244.0, "GND", ""),
        ],
        cx=1200.0,
    )
    # Bare-stub (no pads) miswired LM317 -> falls back cleanly to pin_number_table and catches CRITICAL
    doc.components["u_stub"] = ComponentPrimitive(
        "u_stub", 10, 1, 1800.0, 0.0, 0.0, "U3", {"Value": "LM317MDT", "FootprintName": "TO-252"}
    )
    doc.component_pin_nets["u_stub"] = {"1": "12V", "2": "GND", "3": "5V"}

    hits = audit_package_pinout_mismatches(doc)
    by_des = {h.designators[0]: h for h in hits}
    assert set(by_des.keys()) == {"U2", "U3"}
    assert by_des["U2"].metrics["verification_mode"] == "spatial_tab_geometry"
    assert by_des["U3"].metrics["verification_mode"] == "pin_number_table"


# ---------------------------------------------------------------------------
# UPG-011a: RF-Chain-Aware Through-Hole SMA Pitfall & Accurate Wording
# ---------------------------------------------------------------------------


def _add_sma(
    doc: PcbDocument,
    cid: str,
    des: str,
    value: str,
    fp: str,
    sig_net: str,
    *,
    with_drill: bool | None = None,
    x: float = 200.0,
) -> None:
    doc.components[cid] = ComponentPrimitive(
        cid, 1, 1, x, 0.0, 0.0, des, {"Value": value, "DeviceName": value, "FootprintName": fp}
    )
    doc.component_pin_nets[cid] = {"5": sig_net, "1": "GND", "2": "GND", "3": "GND", "4": "GND"}
    if with_drill is not None:
        hole = {"holeType": "ROUND", "width": 59.0, "height": 59.0} if with_drill else {"holeType": "ROUND", "width": 0.0, "height": 0.0}
        layer = 12 if with_drill else 1
        doc.pads[f"{cid}_p5"] = PadPrimitive(
            f"{cid}_p5", 2, sig_net, layer, "5", x, 0.0, 0.0,
            {"padType": "ELLIPSE", "width": 98.4, "height": 98.4}, hole=hole,
        )
        doc.pads[f"{cid}_p1"] = PadPrimitive(
            f"{cid}_p1", 3, "GND", layer, "1", x - 100.0, -100.0, 0.0,
            {"padType": "ELLIPSE", "width": 98.4, "height": 98.4}, hole=hole,
        )


def test_upg011a_synthetic_rf_chain_rf_ic_ports_and_mount_style_wording(tmp_path: Path) -> None:
    user_store = tmp_path / "u_store"
    doc = _empty_doc()

    # Mixer (ADE-25MH+) with RF / LO / IF right-angle TH SMAs
    doc.components["u_mix"] = ComponentPrimitive(
        "u_mix", 1, 1, 500.0, 0.0, 0.0, "U1", {"DeviceName": "ADE-25MH+", "FootprintName": "SMD-6P"}
    )
    doc.component_pin_nets["u_mix"] = {"1": "GND", "2": "IF", "3": "RF", "4": "GND", "5": "GND", "6": "LO"}
    doc.component_pin_meta["u_mix"] = {"2": {"name": "IF"}, "3": {"name": "RF"}, "6": {"name": "LO"}}
    _add_sma(doc, "sma_rf", "J_RF", "SMA-KWE 6GHz 弯头", "SMA-TH_SMA-KWE", "RF", with_drill=True, x=100.0)
    _add_sma(doc, "sma_lo", "J_LO", "SMA-KWE_C7498154", "SMA-TH_SMA-KWE", "LO", with_drill=True, x=900.0)
    _add_sma(doc, "sma_if", "J_IF", "SMA-TH-RA 90°", "SMA-TH_RA", "IF", with_drill=True, x=500.0)

    # VCO (MAX2750): Pin 7 OUT -> right-angle TH SMA (MUST catch!), Pin 2 TUNE -> TH SMA (DC tune -> MUST NOT catch!)
    doc.components["u_vco"] = ComponentPrimitive(
        "u_vco", 2, 1, 1500.0, 0.0, 0.0, "U2", {"DeviceName": "MAX2750AUA+", "FootprintName": "MSOP-8"}
    )
    doc.component_pin_nets["u_vco"] = {"2": "TUNE_IN", "3": "GND", "7": "OUT", "8": "GND"}
    doc.component_pin_meta["u_vco"] = {"2": {"name": "TUNE"}, "7": {"name": "OUT"}}
    _add_sma(doc, "sma_tune", "J_TUNE", "SMA-KWE", "SMA-TH_SMA-KWE", "TUNE_IN", with_drill=True, x=1300.0)
    _add_sma(doc, "sma_out", "J_OUT", "SMA-TH-EDGE", "SMA-TH_EDGE", "OUT", with_drill=True, x=1700.0)

    # Wideband MMIC (ERA-3SM+) with anonymous RF chain net $1N8 via series cap -> straight vertical TH SMA (SMA-KE)
    doc.components["u_amp"] = ComponentPrimitive(
        "u_amp", 3, 1, 2500.0, 0.0, 0.0, "X1", {"DeviceName": "ERA-3SM+", "FootprintName": "SMD-4P"}
    )
    doc.component_pin_nets["u_amp"] = {"1": "$1N3", "2": "GND", "3": "$1N4", "4": "GND"}
    doc.components["c_blk"] = ComponentPrimitive(
        "c_blk", 4, 1, 2300.0, 0.0, 0.0, "C1", {"Value": "10pF", "FootprintName": "0402"}
    )
    doc.component_pin_nets["c_blk"] = {"1": "$1N8", "2": "$1N3"}
    _add_sma(doc, "sma_ke", "J_STRAIGHT", "SMA-KE 直插", "SMA-TH_SMA-KE", "$1N8", with_drill=True, x=2100.0)

    # Edge-Launch SMD SMA (zero drill) on RF port -> MUST NOT trigger!
    _add_sma(doc, "sma_smd", "J_SMD", "SMA-EDGE-LAUNCH SMD", "SMA-SMD-EDGE", "$1N4", with_drill=False, x=2900.0)

    # Low-frequency DAC SMA -> MUST NOT trigger!
    doc.components["u_dac"] = ComponentPrimitive(
        "u_dac", 5, 1, 3500.0, 0.0, 0.0, "P1", {"DeviceName": "MCP4921-E/SN", "FootprintName": "SOIC-8"}
    )
    doc.component_pin_nets["u_dac"] = {"8": "$1N30", "7": "GND"}
    _add_sma(doc, "sma_dac", "J_DAC", "SMA-KWE", "SMA-TH_SMA-KWE", "$1N30", with_drill=True, x=3700.0)

    findings = audit_board_pitfalls(doc, user_store_path=user_store)
    sma_hits = {
        f.designators[0]: f
        for f in findings
        if f.code == RULE_PITFALL_HIT and f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity"
    }

    assert set(sma_hits.keys()) == {"J_RF", "J_LO", "J_IF", "J_OUT", "J_STRAIGHT"}
    for des in ("J_RF", "J_LO", "J_IF", "J_OUT"):
        assert sma_hits[des].metrics["sma_mount_style"] == "right_angle"
        assert "弯插" in sma_hits[des].message
        assert "直插立式" not in sma_hits[des].message

    assert sma_hits["J_STRAIGHT"].metrics["sma_mount_style"] == "straight"
    assert "直插立式" in sma_hits["J_STRAIGHT"].message
    assert sma_hits["J_STRAIGHT"].net_name == "$1N8"


# ---------------------------------------------------------------------------
# Optional Real-Board Verification (Lab1 / LAB2 / LAB3 / LAB4 / LAB5)
# ---------------------------------------------------------------------------


def _load_board(path: Path) -> PcbDocument:
    epcb = find_epcb2_files(path)[0] if path.suffix == ".epru" else path
    return parse_epcb2(epcb)


@pytest.mark.skipif(not LAB1_EPRU.is_file(), reason="Local Lab1.epru fixture not present")
def test_real_lab1_u2_zero_pinout_fp_and_u5_zero_sma_fp(tmp_path: Path) -> None:
    doc = _load_board(LAB1_EPRU)
    assert audit_package_pinout_mismatches(doc) == []
    hits = audit_board_pitfalls(doc, user_store_path=tmp_path / "u")
    assert not any(f.code == RULE_PACKAGE_PINOUT_MISMATCH for f in hits)
    assert not any(f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity" for f in hits)


@pytest.mark.skipif(not LAB2_EPRU.is_file(), reason="Local LAB2.epru fixture not present")
def test_real_lab2_low_freq_sma_zero_fp(tmp_path: Path) -> None:
    doc = _load_board(LAB2_EPRU)
    hits = audit_board_pitfalls(doc, user_store_path=tmp_path / "u")
    assert not any(f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity" for f in hits)


@pytest.mark.skipif(not LAB3_EPRU.is_file(), reason="Local LAB3.epru fixture not present")
def test_real_lab3_catches_rf1_and_rf2_right_angle_sma(tmp_path: Path) -> None:
    doc = _load_board(LAB3_EPRU)
    hits = [
        f for f in audit_board_pitfalls(doc, user_store_path=tmp_path / "u")
        if f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity"
    ]
    by_des = {f.designators[0]: f for f in hits}
    assert set(by_des.keys()) == {"RF1", "RF2"}
    assert {f.net_name for f in hits} == {"$1N7", "$1N8"}
    for f in hits:
        assert f.metrics["sma_mount_style"] == "right_angle"
        assert "弯插" in f.message and "直插立式" not in f.message


@pytest.mark.skipif(not LAB4_EPRU.is_file(), reason="Local LAB4.epru fixture not present")
def test_real_lab4_catches_u3_out_and_skips_u2_tune(tmp_path: Path) -> None:
    doc = _load_board(LAB4_EPRU)
    hits = [
        f for f in audit_board_pitfalls(doc, user_store_path=tmp_path / "u")
        if f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity"
    ]
    assert len(hits) == 1
    assert hits[0].designators == ["U3"]
    assert hits[0].net_name == "OUT"
    assert hits[0].metrics["sma_mount_style"] == "right_angle"
    assert "弯插" in hits[0].message and "直插立式" not in hits[0].message


@pytest.mark.skipif(not LAB5_BLIND_EPCB2.is_file(), reason="Local LAB5 PCB1.epcb2 fixture not present")
def test_real_lab5_catches_u3_rf_and_u4_lo_right_angle_sma(tmp_path: Path) -> None:
    for p in (LAB5_BLIND_EPCB2, LAB5_USER_EPCB2):
        if not p.is_file():
            continue
        doc = _load_board(p)
        hits = [
            f for f in audit_board_pitfalls(doc, user_store_path=tmp_path / "u")
            if f.metrics.get("pitfall_id") == "through_hole_straight_sma_rf_discontinuity"
        ]
        by_des = {f.designators[0]: f for f in hits}
        assert {"U3", "U4"}.issubset(by_des.keys())
        assert by_des["U3"].net_name == "RF"
        assert by_des["U4"].net_name == "LO"
        for f in hits:
            assert f.metrics["sma_mount_style"] == "right_angle"
            assert "弯插" in f.message and "直插立式" not in f.message


def test_module_line_count_ceilings() -> None:
    geom_lines = len((REPO_ROOT / "src" / "rf_pilot" / "engine" / "package_pinout_geom.py").read_text(encoding="utf-8").splitlines())
    pitfall_lines = len((REPO_ROOT / "src" / "rf_pilot" / "engine" / "pitfall_memory.py").read_text(encoding="utf-8").splitlines())
    assert geom_lines <= 400, f"package_pinout_geom.py exceeded 400 lines ({geom_lines})"
    assert pitfall_lines <= 1200, f"pitfall_memory.py exceeded 1200 lines ({pitfall_lines})"
