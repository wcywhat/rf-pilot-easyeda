"""UPG-001 & UPG-013b tests: EasyEDA schematic CW rotation, multi-unit partId filtering,
SCH+PCB power/ground Union-Find guards, and orphaned wire graphic line detection."""

from __future__ import annotations

import json
import math
from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.eprj3.sch_parser import (
    SchSymbolPin,
    parse_esch2,
    transform_pin_outward_dir,
    transform_symbol_pin,
)
from rf_pilot.engine.sch_semantic_audit import (
    RULE_ORPHAN_WIRE_GRAPHIC_LINE,
    audit_schematic_semantics,
)
from rf_pilot.engine.sch_semantic_graph import build_cross_page_schematic_graph


ROOT = Path(__file__).resolve().parents[1]
OFFICIAL_PROJ = ROOT / "output" / "official_eprj3_full"
OFFICIAL_SCH = OFFICIAL_PROJ / "sch" / "Schematic1" / "P1.esch2"
OFFICIAL_PCB = OFFICIAL_PROJ / "pcb" / "PCB1.epcb2"
RESHAPE_4L = ROOT / "cases" / "full_board_reshape_4layer"
LAB1_EPRU = ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
LAB2_EPRU = ROOT / "output" / "user_labs" / "LAB2" / "LAB2.epru"
LAB3_EPRU = ROOT / "output" / "user_labs" / "LAB3" / "LAB3.epru"
LAB4_EPRU = ROOT / "output" / "user_labs" / "LAB4" / "LAB4.epru"
LAB4_BLIND = ROOT / "output" / "blind_study_labs" / "LAB4" / "LAB4" / "LAB4"
LAB5_PROJ = ROOT / "output" / "user_labs" / "LAB5"


def _rec(rtype: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pin_attr(aid: str, tk: int, pid: str, key: str, val: str, part_id: str = "pid1") -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "partId": part_id,
            "groupId": "",
            "locked": False,
            "zIndex": tk,
            "parentId": pid,
            "key": key,
            "value": val,
            "keyVisible": False,
            "valueVisible": False,
            "x": None,
            "y": None,
            "rotation": 0,
            "align": "LEFT_BOTTOM",
        },
    )


def _comp_attr(aid: str, tk: int, cid: str, key: str, val: str) -> str:
    return _rec(
        "ATTR",
        aid,
        tk,
        {
            "x": None,
            "y": None,
            "rotation": None,
            "value": val,
            "keyVisible": False,
            "valueVisible": False,
            "key": key,
            "parentId": cid,
            "zIndex": tk,
        },
    )


def _wire_recs(
    wid: str,
    tk: int,
    segs: list[tuple[float, float, float, float]],
    net_name: str = "",
) -> list[str]:
    out = [_rec("WIRE", wid, tk, {"zIndex": 10})]
    cur = tk + 1
    for i, (sx, sy, ex, ey) in enumerate(segs):
        out.append(
            _rec(
                "LINE",
                f"{wid}_s{i}",
                cur,
                {
                    "fillColor": None,
                    "fillStyle": None,
                    "strokeColor": None,
                    "strokeStyle": None,
                    "strokeWidth": None,
                    "startX": sx,
                    "startY": sy,
                    "endX": ex,
                    "endY": ey,
                    "lineGroup": wid,
                },
            )
        )
        cur += 1
    out.append(_comp_attr(f"{wid}_net", cur, wid, "NET", net_name))
    return out


def test_transform_symbol_pin_and_outward_dir_cw_rotation_mirror_and_yaxis_up() -> None:
    """Verify 0/90/180/270 deg + mirrored pin transforms match real EasyEDA Pro geometry."""
    # Standard EasyEDA V3 Y-down schematic coordinates (default y_axis_up=False):
    # Horizontal 2-pin passive: Pin 1 at (-20, 0), rot=0 (points right into body); Pin 2 at (20, 0), rot=180.
    p1 = SchSymbolPin("p1", x=-20.0, y=0.0, length=10.0, rotation=0.0, pin_number="1", pin_name="1")
    p2 = SchSymbolPin("p2", x=20.0, y=0.0, length=10.0, rotation=180.0, pin_number="2", pin_name="2")
    p_asym = SchSymbolPin("pa", x=20.0, y=10.0, length=10.0, rotation=90.0, pin_number="3", pin_name="3")

    # 90 deg CW (-90 rad): (-20, 0) -> (0, +20), (20, 0) -> (0, -20)
    assert transform_symbol_pin(p1, 325.0, -545.0, rotation=90.0, is_mirror=False) == (325.0, -525.0)
    assert transform_symbol_pin(p2, 325.0, -545.0, rotation=90.0, is_mirror=False) == (325.0, -565.0)
    assert transform_pin_outward_dir(p1, rotation=90.0, is_mirror=False) == (0.0, 1.0)
    assert transform_pin_outward_dir(p2, rotation=90.0, is_mirror=False) == (0.0, -1.0)

    # 180 deg: (-20, 0) -> (+20, 0), (20, 0) -> (-20, 0)
    assert transform_symbol_pin(p1, 100.0, -100.0, rotation=180.0, is_mirror=False) == (120.0, -100.0)
    assert transform_symbol_pin(p2, 100.0, -100.0, rotation=180.0, is_mirror=False) == (80.0, -100.0)
    assert transform_pin_outward_dir(p1, rotation=180.0, is_mirror=False) == (1.0, 0.0)

    # 270 deg CW (-270 rad = +90 rad): (-20, 0) -> (0, -20), (20, 0) -> (0, +20)
    assert transform_symbol_pin(p1, 100.0, -100.0, rotation=270.0, is_mirror=False) == (100.0, -120.0)
    assert transform_symbol_pin(p2, 100.0, -100.0, rotation=270.0, is_mirror=False) == (100.0, -80.0)
    assert transform_pin_outward_dir(p1, rotation=270.0, is_mirror=False) == (0.0, -1.0)

    # 90 deg + isMirror=True in standard Y-down:
    # (20, 10) -> rot -90 -> (10, -20) -> mirror X -> (-10, -20) -> translate (100, -50) -> (90, -70)
    wx, wy = transform_symbol_pin(p_asym, 100.0, -50.0, rotation=90.0, is_mirror=True, y_axis_up=False)
    assert math.isclose(wx, 90.0, abs_tol=1e-4)
    assert math.isclose(wy, -70.0, abs_tol=1e-4)

    # Outward direction for vertical Y-down op-amp supply pins:
    # VCC- at (0, +40) rot=90 (points UP (0,-1) into body) -> outward is DOWN (0, +1)
    # VCC+ at (0, -40) rot=270 (points DOWN (0,+1) into body) -> outward is UP (0, -1)
    p_vcc_neg = SchSymbolPin("v-", x=0.0, y=40.0, length=10.0, rotation=90.0, pin_number="4", pin_name="VCC-")
    p_vcc_pos = SchSymbolPin("v+", x=0.0, y=-40.0, length=10.0, rotation=270.0, pin_number="8", pin_name="VCC+")
    assert transform_pin_outward_dir(p_vcc_neg, rotation=0.0, is_mirror=False) == (0.0, 1.0)
    assert transform_pin_outward_dir(p_vcc_pos, rotation=0.0, is_mirror=False) == (0.0, -1.0)

    # EasyEDA Y-up mode (`yAxisDirection == "up"`): +90 deg -> mirror X -> translate
    wx_up, wy_up = transform_symbol_pin(p_asym, 100.0, -50.0, rotation=90.0, is_mirror=True, y_axis_up=True)
    assert math.isclose(wx_up, 110.0, abs_tol=1e-4)
    assert math.isclose(wy_up, -30.0, abs_tol=1e-4)

    # Real EasyEDA fixture check: OFFICIAL_PROJ R1/R2/L1/C1 (rot=90) must match OFFICIAL_PCB pin-for-pin!
    if OFFICIAL_SCH.is_file() and OFFICIAL_PCB.is_file():
        sdoc = parse_esch2(OFFICIAL_SCH)
        pdoc = parse_epcb2(OFFICIAL_PCB)
        pcb_by_des = {c.designator: pdoc.component_pin_nets.get(cid, {}) for cid, c in pdoc.components.items() if c.designator}
        for des in ("R1", "R2", "L1", "C1"):
            sch_nets = sdoc.get_component_pin_nets(des)
            assert sch_nets == pcb_by_des[des], f"{des}: SCH {sch_nets} != PCB {pcb_by_des[des]}"


def test_multi_unit_dual_opamp_part_id_filtering_and_zero_pin_superimposition(tmp_path: Path) -> None:
    """Verify multi-unit symbol PIN.partId filtering prevents superimposition & false merges."""
    sym_op = "sym_dual_opamp_01"
    sym_c = "sym_cap_2p_00001"
    sch_path = tmp_path / "dual_opamp.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "test", "uuid": sym_op, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "TL972IDR", "tags": ["运放"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        # Unit 1 (TL972IDR.1): pins 1(OUT1), 2(IN1-), 3(IN1+), 4(VCC-), 8(VCC+)
        _rec("PIN", "p1", 3, {"partId": "TL972IDR.1", "x": 40, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("p1_n", 4, "p1", "Pin Number", "1", "TL972IDR.1"),
        _pin_attr("p1_nm", 5, "p1", "Pin Name", "OUT1", "TL972IDR.1"),
        _rec("PIN", "p2", 6, {"partId": "TL972IDR.1", "x": -40, "y": -10, "length": 10, "rotation": 0}),
        _pin_attr("p2_n", 7, "p2", "Pin Number", "2", "TL972IDR.1"),
        _pin_attr("p2_nm", 8, "p2", "Pin Name", "IN1-", "TL972IDR.1"),
        _rec("PIN", "p3", 9, {"partId": "TL972IDR.1", "x": -40, "y": 10, "length": 10, "rotation": 0}),
        _pin_attr("p3_n", 10, "p3", "Pin Number", "3", "TL972IDR.1"),
        _pin_attr("p3_nm", 11, "p3", "Pin Name", "IN1+", "TL972IDR.1"),
        _rec("PIN", "p4", 12, {"partId": "TL972IDR.1", "x": 0, "y": 40, "length": 10, "rotation": 90}),
        _pin_attr("p4_n", 13, "p4", "Pin Number", "4", "TL972IDR.1"),
        _pin_attr("p4_nm", 14, "p4", "Pin Name", "VCC-", "TL972IDR.1"),
        _rec("PIN", "p8", 15, {"partId": "TL972IDR.1", "x": 0, "y": -40, "length": 10, "rotation": 270}),
        _pin_attr("p8_n", 16, "p8", "Pin Number", "8", "TL972IDR.1"),
        _pin_attr("p8_nm", 17, "p8", "Pin Name", "VCC+", "TL972IDR.1"),
        # Unit 2 (TL972IDR.2): SAME local coords as Unit 1 for pins 5(IN2+), 6(IN2-), 7(OUT2)!
        _rec("PIN", "p5", 18, {"partId": "TL972IDR.2", "x": -40, "y": 10, "length": 10, "rotation": 0}),
        _pin_attr("p5_n", 19, "p5", "Pin Number", "5", "TL972IDR.2"),
        _pin_attr("p5_nm", 20, "p5", "Pin Name", "IN2+", "TL972IDR.2"),
        _rec("PIN", "p6", 21, {"partId": "TL972IDR.2", "x": -40, "y": -10, "length": 10, "rotation": 0}),
        _pin_attr("p6_n", 22, "p6", "Pin Number", "6", "TL972IDR.2"),
        _pin_attr("p6_nm", 23, "p6", "Pin Name", "IN2-", "TL972IDR.2"),
        _rec("PIN", "p7", 24, {"partId": "TL972IDR.2", "x": 40, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("p7_n", 25, "p7", "Pin Number", "7", "TL972IDR.2"),
        _pin_attr("p7_nm", 26, "p7", "Pin Name", "OUT2", "TL972IDR.2"),
        # 2-pin capacitor symbol
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "test", "uuid": sym_c, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "CAP", "tags": ["电容"], "docType": 2, "source": ""}),
        _rec("PIN", "c1", 2, {"partId": "CAP.1", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _pin_attr("c1_n", 3, "c1", "Pin Number", "1", "CAP.1"),
        _rec("PIN", "c2", 4, {"partId": "CAP.1", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("c2_n", 5, "c2", "Pin Number", "2", "CAP.1"),
        # SCH_PAGE
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "test", "uuid": "pg_dual_op", "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1"}),
        # U3 unit 1 at (200, -200)
        _rec("COMPONENT", "u3_a", 10, {"partId": "TL972IDR.1", "x": 200, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("u3a_s", 11, "u3_a", "Symbol", sym_op),
        _comp_attr("u3a_d", 12, "u3_a", "Designator", "U3"),
        _comp_attr("u3a_v", 13, "u3_a", "Value", "TL972IDR"),
        # U3 unit 2 at (500, -200)
        _rec("COMPONENT", "u3_b", 14, {"partId": "TL972IDR.2", "x": 500, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("u3b_s", 15, "u3_b", "Symbol", sym_op),
        _comp_attr("u3b_d", 16, "u3_b", "Designator", "U3"),
        _comp_attr("u3b_v", 17, "u3_b", "Value", "TL972IDR"),
        # C1 rotated 90 deg CW at (100, -200): Pin 1 at (100, -180) = GND, Pin 2 at (100, -220) = 5V
        _rec("COMPONENT", "c1_comp", 18, {"partId": "CAP.1", "x": 100, "y": -200, "rotation": 90, "isMirror": False, "attrs": {}}),
        _comp_attr("c1_s", 19, "c1_comp", "Symbol", sym_c),
        _comp_attr("c1_d", 20, "c1_comp", "Designator", "C1"),
        _comp_attr("c1_v", 21, "c1_comp", "Value", "100nF"),
        # Wires for Unit 1
        *_wire_recs("w_5v", 30, [(100, -220, 100, -240), (100, -240, 200, -240)], "5V"),
        *_wire_recs("w_gnd", 35, [(100, -180, 100, -160), (100, -160, 200, -160)], "GND"),
        *_wire_recs("w_out1", 40, [(240, -200, 280, -200)], "OUT1"),
        *_wire_recs("w_in1n", 44, [(160, -210, 140, -210)], "IN1_N"),
        *_wire_recs("w_in1p", 48, [(160, -190, 140, -190)], "2.5V"),
        # Wires for Unit 2 (completely separate nets!)
        *_wire_recs("w_out2", 52, [(540, -200, 580, -200)], "OUT2"),
        *_wire_recs("w_in2n", 56, [(460, -210, 440, -210)], "IN2_N"),
        *_wire_recs("w_in2p", 60, [(460, -190, 440, -190)], "SIG_STAGE2"),
    ]
    sch_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    sdoc = parse_esch2(sch_path)
    # 1) SchSymbolPin preserves part_id
    sym_pins = sdoc.symbol_pins[sym_op]
    assert sym_pins["p1"].part_id == "TL972IDR.1"
    assert sym_pins["p7"].part_id == "TL972IDR.2"

    # 2) Per-unit pin tips never superimpose sibling unit pins
    tips_a = sdoc.get_component_pin_tips("u3_a")
    tips_b = sdoc.get_component_pin_tips("u3_b")
    assert set(tips_a.keys()) == {"1", "2", "3", "4", "8"}
    assert set(tips_b.keys()) == {"5", "6", "7"}
    assert tips_a["1"] == (240.0, -200.0)
    assert tips_b["7"] == (540.0, -200.0)

    # 3) Designator-level lookup merges both units cleanly at their distinct coordinates
    u3_nets = sdoc.get_component_pin_nets("U3")
    assert u3_nets == {
        "1": "OUT1",
        "2": "IN1_N",
        "3": "2.5V",
        "4": "GND",
        "8": "5V",
        "5": "SIG_STAGE2",
        "6": "IN2_N",
        "7": "OUT2",
    }
    assert sdoc.get_component_pin_nets("C1") == {"1": "GND", "2": "5V"}

    # 4) Cross-page semantic graph preserves all distinct rails and channels
    g = build_cross_page_schematic_graph(sch_path)
    assert g.rail_voltages.get("5V") == 5.0
    assert g.rail_voltages.get("2.5V") == 2.5
    assert g.rail_voltages.get("GND") == 0.0
    assert g.devices["U3"].pin_nets["1"] == "OUT1"
    assert g.devices["U3"].pin_nets["7"] == "OUT2"
    assert g.devices["U3"].pin_nets["8"] == "5V"
    assert g.devices["U3"].pin_nets["4"] == "GND"

    # 5) Real LAB2 dual op-amps U3 & U6 unit filtering check
    if LAB2_EPRU.is_file():
        sdoc2 = parse_esch2(LAB2_EPRU)
        u3_units = sdoc2.get_components_by_id_or_des("U3")
        assert len(u3_units) == 2
        unit_pin_sets = [set(sdoc2.get_component_pin_tips(u.id).keys()) for u in u3_units]
        assert {"1", "2", "3", "4", "8"} in unit_pin_sets
        assert {"5", "6", "7"} in unit_pin_sets


def test_sch_pcb_union_find_guards_passive_pin_swap_and_power_rails(tmp_path: Path) -> None:
    """Guard 2-pin passive pin-swaps & SCH+PCB merges so distinct power/GND rails NEVER merge."""
    proj = tmp_path / "rail_guard_proj"
    (proj / "sch").mkdir(parents=True)
    (proj / "pcb").mkdir(parents=True)
    sym_p = "sym_pass_2p_0001"
    sym_ic = "sym_ic_3p_000001"

    sch_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_p, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASS2", "docType": 2}),
        _rec("PIN", "p1", 2, {"partId": "P.1", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _pin_attr("p1n", 3, "p1", "Pin Number", "1", "P.1"),
        _rec("PIN", "p2", 4, {"partId": "P.1", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("p2n", 5, "p2", "Pin Number", "2", "P.1"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "IC3", "docType": 2}),
        _rec("PIN", "i1", 2, {"partId": "I.1", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _pin_attr("i1n", 3, "i1", "Pin Number", "1", "I.1"),
        _pin_attr("i1nm", 4, "i1", "Pin Name", "VDD", "I.1"),
        _rec("PIN", "i2", 5, {"partId": "I.1", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("i2n", 6, "i2", "Pin Number", "2", "I.1"),
        _pin_attr("i2nm", 7, "i2", "Pin Name", "GND", "I.1"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "pg_guard", "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1"}),
        # C1: SCH 1=5VOUT, 2=GND (PCB will have swapped 1=GND, 2=5VOUT!)
        _rec("COMPONENT", "c1", 10, {"partId": "P.1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("c1s", 11, "c1", "Symbol", sym_p),
        _comp_attr("c1d", 12, "c1", "Designator", "C1"),
        _comp_attr("c1v", 13, "c1", "Value", "100nF"),
        *_wire_recs("w_5vout", 14, [(80, -100, 60, -100)], "5VOUT"),
        *_wire_recs("w_gnd1", 17, [(120, -100, 140, -100)], "GND"),
        # R1: SCH 1=5V, 2=2.5V (PCB will have swapped 1=2.5V, 2=5V!)
        _rec("COMPONENT", "r1", 20, {"partId": "P.1", "x": 200, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("r1s", 21, "r1", "Symbol", sym_p),
        _comp_attr("r1d", 22, "r1", "Designator", "R1"),
        _comp_attr("r1v", 23, "r1", "Value", "10k"),
        *_wire_recs("w_5v", 24, [(180, -100, 160, -100)], "5V"),
        *_wire_recs("w_2v5", 27, [(220, -100, 240, -100)], "2.5V"),
        # U1: SCH 1=3V3, 2=GND (adversarial PCB pin mismatch 1=GND, 2=3V3 -> must STILL not merge!)
        _rec("COMPONENT", "u1", 30, {"partId": "I.1", "x": 300, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("u1s", 31, "u1", "Symbol", sym_ic),
        _comp_attr("u1d", 32, "u1", "Designator", "U1"),
        _comp_attr("u1v", 33, "u1", "Value", "MCU_TEST"),
        *_wire_recs("w_3v3", 34, [(280, -100, 260, -100)], "3V3"),
        *_wire_recs("w_gnd2", 37, [(320, -100, 340, -100)], "GND"),
    ]
    (proj / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "t", "uuid": "pcb_guard", "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("COMPONENT", "pc1", 10, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "Value": "100nF"}}),
        _rec("PAD_NET", '["PAD_NET","pc1","1","e1"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","pc1","2","e2"]', 12, {"padNet": "5VOUT"}),
        _rec("COMPONENT", "pr1", 13, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "R1", "Value": "10k"}}),
        _rec("PAD_NET", '["PAD_NET","pr1","1","e1"]', 14, {"padNet": "2.5V"}),
        _rec("PAD_NET", '["PAD_NET","pr1","2","e2"]', 15, {"padNet": "5V"}),
        _rec("COMPONENT", "pu1", 16, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "U1", "Value": "MCU_TEST"}}),
        _rec("PAD_NET", '["PAD_NET","pu1","1","e1"]', 17, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","pu1","2","e2"]', 18, {"padNet": "3V3"}),
    ]
    (proj / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")

    g = build_cross_page_schematic_graph(proj)
    assert g.rail_voltages.get("5VOUT") == 5.0
    assert g.rail_voltages.get("5V") == 5.0
    assert g.rail_voltages.get("2.5V") == 2.5
    assert g.rail_voltages.get("3V3") == 3.3
    assert g.rail_voltages.get("GND") == 0.0
    assert {"5VOUT", "5V", "2.5V", "3V3", "GND"} <= set(g.nets.keys())
    # C1 pins remain on distinct nets (5VOUT vs GND), R1 on (5V vs 2.5V), U1 on (3V3 vs GND)
    assert g.devices["C1"].pin_nets["1"] != g.devices["C1"].pin_nets["2"]
    assert g.devices["R1"].pin_nets["1"] != g.devices["R1"].pin_nets["2"]
    assert g.devices["U1"].pin_nets["1"] != g.devices["U1"].pin_nets["2"]


def test_orphan_wire_graphic_line_synthetic_and_real_boards(tmp_path: Path) -> None:
    """Verify SCH_ORPHAN_WIRE_GRAPHIC_LINE catches synthetic + real LAB2 visual shorts with 0 FPs."""
    sym_ic = "sym_ic_orph_0001"
    sym_p = "sym_pass_orph_01"
    sch_path = tmp_path / "orphan_test.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "OPAMP_TEST", "docType": 2}),
        _rec("PIN", "p8", 2, {"partId": "OP.1", "x": 0, "y": -40, "length": 10, "rotation": 270}),
        _pin_attr("p8n", 3, "p8", "Pin Number", "8", "OP.1"),
        _pin_attr("p8nm", 4, "p8", "Pin Name", "VCC+", "OP.1"),
        _rec("PIN", "p4", 5, {"partId": "OP.1", "x": 0, "y": 40, "length": 10, "rotation": 90}),
        _pin_attr("p4n", 6, "p4", "Pin Number", "4", "OP.1"),
        _pin_attr("p4nm", 7, "p4", "Pin Name", "VCC-", "OP.1"),
        _rec("PIN", "p1", 8, {"partId": "OP.1", "x": 40, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("p1n", 9, "p1", "Pin Number", "1", "OP.1"),
        _pin_attr("p1nm", 10, "p1", "Pin Name", "OUT", "OP.1"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "t", "uuid": sym_p, "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PASS", "docType": 2}),
        _rec("PIN", "s1", 2, {"partId": "P.1", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _pin_attr("s1n", 3, "s1", "Pin Number", "1", "P.1"),
        _rec("PIN", "s2", 4, {"partId": "P.1", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _pin_attr("s2n", 5, "s2", "Pin Number", "2", "P.1"),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "t", "uuid": "pg_orph", "updateTime": 1, "version": "1", "editVersion": "3.2.0", "user": {}}),
        _rec("META", "META", 1, {"title": "MainSheet"}),
        # U1 at (200, -200): Pin 8=(200,-240) 5V, Pin 4=(200,-160) GND, Pin 1=(240,-200) OUT_SIG
        _rec("COMPONENT", "c_u1", 10, {"partId": "OP.1", "x": 200, "y": -200, "rotation": 0, "isMirror": False, "attrs": {}}),
        _comp_attr("u1s", 11, "c_u1", "Symbol", sym_ic),
        _comp_attr("u1d", 12, "c_u1", "Designator", "U1"),
        _comp_attr("u1v", 13, "c_u1", "Value", "TL972IDR"),
        # C5 at (120, -220), rot=90 CW: Pin 1=(120,-200) GND, Pin 2=(120,-240) OUT_SIG
        _rec("COMPONENT", "c_c5", 14, {"partId": "P.1", "x": 120, "y": -220, "rotation": 90, "isMirror": False, "attrs": {}}),
        _comp_attr("c5s", 15, "c_c5", "Symbol", sym_p),
        _comp_attr("c5d", 16, "c_c5", "Designator", "C5"),
        _comp_attr("c5v", 17, "c_c5", "Value", "100nF"),
        # R1 at (350, -220), rot=90 CW: Pin 1=(350,-200) SIG_A, Pin 2=(350,-240) 5V (passive drop residue test)
        _rec("COMPONENT", "c_r1", 18, {"partId": "P.1", "x": 350, "y": -220, "rotation": 90, "isMirror": False, "attrs": {}}),
        _comp_attr("r1s", 19, "c_r1", "Symbol", sym_p),
        _comp_attr("r1d", 20, "c_r1", "Designator", "R1"),
        _comp_attr("r1v", 21, "c_r1", "Value", "220"),
        # Live wires
        *_wire_recs("w_5v", 30, [(200, -280, 200, -240)], "5V"),
        *_wire_recs("w_gnd", 34, [(200, -160, 200, -120)], "GND"),
        *_wire_recs("w_out", 38, [(120, -260, 120, -240)], "OUT_SIG"),
        *_wire_recs("w_c5_gnd", 42, [(120, -200, 120, -180)], "GND"),
        *_wire_recs("w_r1_top", 46, [(350, -260, 350, -240)], "5V"),
        *_wire_recs("w_r1_bot", 50, [(350, -200, 350, -180)], "SIG_A"),
        # 1) REAL DECEPTIVE ORPHAN LINE: lineGroup='dead_wire_short' visually bridges U1.8 (200,-240, 5V) to C5.2 (120,-240, OUT_SIG)!
        _rec("LINE", "orph_1", 60, {"startX": 200, "startY": -240, "endX": 120, "endY": -240, "lineGroup": "dead_wire_short"}),
        # 2) BENIGN same-net orphan line touching only GND -> must NOT trigger
        _rec("LINE", "orph_gnd", 61, {"startX": 200, "startY": -160, "endX": 230, "endY": -160, "lineGroup": "dead_wire_gnd_only"}),
        # 3) BENIGN freehand graphic line (empty lineGroup) -> must NOT trigger
        _rec("LINE", "gfx_line", 62, {"startX": 120, "startY": -240, "endX": 200, "endY": -160, "lineGroup": ""}),
        # 4) BENIGN 2-pin passive drop-split single straight line across R1 body -> must NOT trigger
        _rec("LINE", "r1_drop", 63, {"startX": 350, "startY": -200, "endX": 350, "endY": -245, "lineGroup": "dead_wire_r1_split"}),
    ]
    sch_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    rep = audit_schematic_semantics(sch_path)
    orphan_issues = [i for i in rep.issues if i.code == RULE_ORPHAN_WIRE_GRAPHIC_LINE]
    assert len(orphan_issues) == 1
    iss = orphan_issues[0]
    assert iss.severity == "WARNING"
    assert iss.confidence == "CONFIRMED"
    assert iss.metrics["line_group"] == "dead_wire_short"
    assert set(iss.designators) == {"C5", "U1"}
    assert set(iss.metrics["distinct_nets"]) == {"5V", "OUT_SIG"}

    # Real LAB2 check: catches ff81b90848647ceb touching U6.8 (5V) and C5.2!
    if LAB2_EPRU.is_file():
        rep_lab2 = audit_schematic_semantics(LAB2_EPRU)
        lab2_orphans = [i for i in rep_lab2.issues if i.code == RULE_ORPHAN_WIRE_GRAPHIC_LINE]
        assert len(lab2_orphans) == 1
        assert lab2_orphans[0].severity == "WARNING"
        assert lab2_orphans[0].confidence == "CONFIRMED"
        assert lab2_orphans[0].metrics["line_group"] == "ff81b90848647ceb"
        assert {"U6", "C5"} <= set(lab2_orphans[0].designators)
        assert "5V" in lab2_orphans[0].metrics["distinct_nets"]

    # Real clean / zero-false-positive boards check
    for clean_path in (RESHAPE_4L, LAB1_EPRU, LAB3_EPRU, LAB4_EPRU, LAB4_BLIND, LAB5_PROJ, OFFICIAL_PROJ):
        if clean_path.exists():
            rep_c = audit_schematic_semantics(clean_path)
            fp_orphans = [i for i in rep_c.issues if i.code == RULE_ORPHAN_WIRE_GRAPHIC_LINE]
            assert fp_orphans == [], f"Unexpected SCH_ORPHAN_WIRE_GRAPHIC_LINE on {clean_path}: {fp_orphans}"


def test_real_labs_cross_page_schematic_graph_zero_power_to_gnd_shorts() -> None:
    """Verify Lab1, LAB2, LAB4 (and LAB3/OFFICIAL_PROJ) have zero power-to-GND false merges."""
    if LAB1_EPRU.is_file():
        g1 = build_cross_page_schematic_graph(LAB1_EPRU)
        assert g1.rail_voltages.get("5VOUT") == 5.0
        assert g1.rail_voltages.get("2.5VOUT") == 2.5
        assert g1.rail_voltages.get("GND") == 0.0
        assert {"5VOUT", "2.5VOUT", "GND"} <= set(g1.nets.keys())
        assert g1.devices["P1"].pin_nets.get("1") == "5VOUT"
        assert g1.devices["P1"].pin_nets.get("5") == "GND"
        for cap_des in ("C1", "C2", "C3", "C4", "C6", "C7", "C8", "C10"):
            if cap_des in g1.devices and len(g1.devices[cap_des].pin_nets) == 2:
                vals = list(g1.devices[cap_des].pin_nets.values())
                assert vals[0] != vals[1], f"Lab1 {cap_des} pins falsely shorted: {g1.devices[cap_des].pin_nets}"

    if LAB2_EPRU.is_file():
        g2 = build_cross_page_schematic_graph(LAB2_EPRU)
        assert g2.rail_voltages.get("5V") == 5.0
        assert g2.rail_voltages.get("2.5V") == 2.5
        assert g2.rail_voltages.get("GND") == 0.0
        assert {"5V", "2.5V", "GND"} <= set(g2.nets.keys())
        assert g2.devices["U3"].pin_nets.get("8") == "5V"
        assert g2.devices["U3"].pin_nets.get("4") == "GND"
        assert g2.devices["U6"].pin_nets.get("8") == "5V"
        assert g2.devices["U6"].pin_nets.get("4") == "GND"
        # Dual op-amp stages must stay isolated from 5V & from each other
        assert g2.devices["U3"].pin_nets.get("1") != "5V"
        assert g2.devices["U3"].pin_nets.get("7") != "5V"
        assert g2.devices["U3"].pin_nets.get("1") != g2.devices["U3"].pin_nets.get("7")

    for lab4_p in (LAB4_EPRU, LAB4_BLIND):
        if lab4_p.exists():
            g4 = build_cross_page_schematic_graph(lab4_p)
            assert g4.rail_voltages.get("5V") == 5.0
            assert g4.rail_voltages.get("GND") == 0.0
            assert {"5V", "GND"} <= set(g4.nets.keys())
            assert g4.devices["U1"].pin_nets.get("5") == "5V"
            assert g4.devices["U1"].pin_nets.get("3") == "GND"
            for cap_des in ("C2", "C3", "C5"):
                if cap_des in g4.devices and len(g4.devices[cap_des].pin_nets) == 2:
                    vals = list(g4.devices[cap_des].pin_nets.values())
                    assert vals[0] != vals[1], f"LAB4 {cap_des} pins falsely shorted: {g4.devices[cap_des].pin_nets}"
