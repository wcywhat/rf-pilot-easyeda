"""Comprehensive tests for Milestone M1: V3 schematic primitive parser/patcher and linked PCB patcher extensions."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.eprj3.geometry import build_layer_copper_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import (
    SafeEpcb2Patcher,
    parse_epcb2,
    parse_epcb2_line,
)
from rf_pilot.eprj3.sch_parser import (
    SafeEschPatcher,
    SchSymbolPin,
    parse_esch2,
    transform_symbol_pin,
)


ROOT = Path(__file__).resolve().parents[1]
OFFICIAL_PROJ = ROOT / "output" / "official_eprj3_full"
OFFICIAL_SCH = OFFICIAL_PROJ / "sch" / "Schematic1" / "P1.esch2"
OFFICIAL_PCB = OFFICIAL_PROJ / "pcb" / "PCB1.epcb2"
LAB5_PROJ = ROOT / "output" / "user_labs" / "LAB5"
LAB5_PCB = LAB5_PROJ / "LAB5.epcb2"
LAB5_SCH = LAB5_PROJ / "SCH_0_P1.esch2"
LAB1_EPRU = ROOT / "output" / "user_labs" / "Lab1" / "Lab1.epru"
CASE1_PCB = ROOT / "cases" / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _build_minimal_clean_esch2(path: Path) -> Path:
    """Create a schema-clean V3 .esch2 with SYMBOL, DEVICE, 2 components, multi-branch WIRE, NetFlag, and direct-abutment pair."""
    sym_r = "1111111111111111"
    sym_ic = "2222222222222222"
    sym_nf = "3333333333333333"
    dev_r = "4444444444444444"
    dev_ic = "5555555555555555"
    dev_nf = "6666666666666666"
    sch_uuid = "7777777777777777"

    def _pin_attr(aid: str, tk: int, pid: str, k: str, v: str) -> str:
        return _rec(
            "ATTR",
            aid,
            tk,
            {
                "partId": "pid1",
                "groupId": "",
                "locked": False,
                "zIndex": tk,
                "parentId": pid,
                "key": k,
                "value": v,
                "keyVisible": False,
                "valueVisible": False,
                "x": None,
                "y": None,
                "rotation": 0,
                "color": None,
                "fillColor": None,
                "fontFamily": None,
                "fontSize": 9,
                "strikeout": False,
                "underline": False,
                "italic": False,
                "fontWeight": False,
                "align": "LEFT_BOTTOM",
            },
        )

    def _comp_attr(aid: str, tk: int, cid: str, k: str, v: str, vis: bool = False) -> str:
        return _rec(
            "ATTR",
            aid,
            tk,
            {
                "x": None,
                "y": None,
                "rotation": None,
                "color": None,
                "fontFamily": None,
                "fontSize": None,
                "fontWeight": None,
                "italic": None,
                "underline": None,
                "align": None,
                "value": v,
                "keyVisible": False,
                "valueVisible": vis,
                "key": k,
                "fillColor": None,
                "parentId": cid,
                "zIndex": tk,
            },
        )

    lines = [
        # SYMBOL: 2-pin resistor (Pin 1 at (-20, 0), Pin 2 at (20, 0))
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_STD", "description": "", "tags": ["电阻"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("PIN", "e1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("e2", 5, "e1", "Pin Name", "1"),
        _pin_attr("e3", 6, "e1", "Pin Number", "1"),
        _pin_attr("e4", 7, "e1", "Pin Type", "Undefined"),
        _rec("PIN", "e5", 8, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 8, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("e6", 9, "e5", "Pin Name", "2"),
        _pin_attr("e7", 10, "e5", "Pin Number", "2"),
        _pin_attr("e8", 11, "e5", "Pin Type", "Undefined"),
        # SYMBOL: 3-pin IC (Pin 1 at (40, 20), Pin 2 at (40, 0), Pin 3 at (-40, 0))
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "MCU_MINI", "description": "", "tags": ["IC"], "docType": 2, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-30, -20, 30, 30], "title": ""}),
        _rec("PIN", "p1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": 40, "y": 20, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa1", 5, "p1", "Pin Name", "GPIO36"),
        _pin_attr("pa2", 6, "p1", "Pin Number", "1"),
        _rec("PIN", "p2", 7, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 7, "display": True, "x": 40, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa3", 8, "p2", "Pin Name", "VDD"),
        _pin_attr("pa4", 9, "p2", "Pin Number", "2"),
        _rec("PIN", "p3", 10, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": -40, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"}),
        _pin_attr("pa5", 11, "p3", "Pin Name", "GPIO10"),
        _pin_attr("pa6", 12, "p3", "Pin Number", "3"),
        # SYMBOL: NetFlag (docType=18, Pin 1 at (0, 0))
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "client": "rf_pilot", "uuid": sym_nf, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Power-VCC", "description": "", "tags": [], "docType": 18, "source": ""}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        _rec("PART", "pid1", 3, {"BBOX": [-5, 0, 5, 10], "title": ""}),
        _rec("PIN", "np1", 4, {"partId": "pid1", "groupId": "", "locked": False, "zIndex": 4, "display": True, "x": 0, "y": 0, "length": 5, "rotation": 90, "color": None, "pinShape": "NONE"}),
        _pin_attr("npa1", 5, "np1", "Pin Name", "1"),
        _pin_attr("npa2", 6, "np1", "Pin Number", "1"),
        # DEVICEs
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_r, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "RES_10K", "tags": ["电阻"], "source": "", "images": [], "attributes": {"Value": "10k", "Symbol": sym_r, "Supplier Part": "C25744"}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "ESP32-S3-MINI", "tags": ["IC"], "source": "", "images": [], "attributes": {"Symbol": sym_ic}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "client": "rf_pilot", "uuid": dev_nf, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "Power-VCC", "tags": ["网络标识"], "source": "", "images": [], "attributes": {"Global Net Name": "VCC_OLD", "Name": "VCC_OLD", "Symbol": sym_nf}}),
        # SCH_PAGE
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "client": "rf_pilot", "uuid": sch_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "P1", "schematic": "", "source": "", "zIndex": 1}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        # U1 at (100, -100): Pin 1=(140, -80), Pin 2=(140, -100), Pin 3=(60, -100)
        _rec("COMPONENT", "comp_u1", 10, {"partId": "pid1", "x": 100, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 1}),
        _comp_attr("ua1", 11, "comp_u1", "Symbol", sym_ic),
        _comp_attr("ua2", 12, "comp_u1", "Device", dev_ic),
        _comp_attr("ua3", 13, "comp_u1", "Unique ID", "gge1"),
        _comp_attr("ua4", 14, "comp_u1", "Designator", "U1", vis=True),
        # R1 at (200, -80): Pin 1=(180, -80), Pin 2=(220, -80)
        _rec("COMPONENT", "comp_r1", 15, {"partId": "pid1", "x": 200, "y": -80, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 2}),
        _comp_attr("ra1", 16, "comp_r1", "Symbol", sym_r),
        _comp_attr("ra2", 17, "comp_r1", "Device", dev_r),
        _comp_attr("ra3", 18, "comp_r1", "Unique ID", "gge2"),
        _comp_attr("ra4", 19, "comp_r1", "Designator", "R1", vis=True),
        _comp_attr("ra5", 20, "comp_r1", "Value", "10k", vis=True),
        # R2 directly abutting U1 Pin 3=(60, -100): R2 at (40, -100) -> Pin 2=(60, -100)!
        _rec("COMPONENT", "comp_r2", 21, {"partId": "pid1", "x": 40, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 3}),
        _comp_attr("r2a1", 22, "comp_r2", "Symbol", sym_r),
        _comp_attr("r2a2", 23, "comp_r2", "Device", dev_r),
        _comp_attr("r2a3", 24, "comp_r2", "Unique ID", "gge3"),
        _comp_attr("r2a4", 25, "comp_r2", "Designator", "R2", vis=True),
        _comp_attr("r2a5", 26, "comp_r2", "Value", "4.7k", vis=True),
        # Multi-branch WIRE group connecting U1.1 (140,-80) -> junction (160,-80) -> R1.1 (180,-80) + branch (160,-80)->(160,-60)
        _rec("WIRE", "wire_mb", 30, {"zIndex": 4}),
        _rec("LINE", "seg_u1_p1", 31, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 140, "startY": -80, "endX": 160, "endY": -80, "lineGroup": "wire_mb"}),
        _rec("LINE", "seg_r1_p1", 32, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 160, "startY": -80, "endX": 180, "endY": -80, "lineGroup": "wire_mb"}),
        _rec("LINE", "seg_branch", 33, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 160, "startY": -80, "endX": 160, "endY": -60, "lineGroup": "wire_mb"}),
        _comp_attr("wmb_net", 34, "wire_mb", "NET", "SPI_CS", vis=True),
        # Exclusive NetFlag + WIRE attached to U1.2 (140,-100) -> (160,-100)
        _rec("COMPONENT", "comp_nf1", 35, {"partId": "pid1", "x": 160, "y": -100, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 5}),
        _comp_attr("nfa1", 36, "comp_nf1", "Symbol", sym_nf),
        _comp_attr("nfa2", 37, "comp_nf1", "Device", dev_nf),
        _comp_attr("nfa3", 38, "comp_nf1", "Global Net Name", "VCC_OLD"),
        _comp_attr("nfa4", 39, "comp_nf1", "Name", "VCC_OLD", vis=True),
        _rec("WIRE", "wire_nf", 40, {"zIndex": 6}),
        _rec("LINE", "seg_nf", 41, {"fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None, "startX": 140, "startY": -100, "endX": 160, "endY": -100, "lineGroup": "wire_nf"}),
        _comp_attr("wnf_net", 42, "wire_nf", "NET", "", vis=True),
    ]
    with path.open("w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return path


def test_parse_official_esch2_and_pin_world_transform_against_wires() -> None:
    """Parse real P1.esch2, verify NetFlag wire net inheritance and SYMBOL PIN world transform order."""
    # Explicit unit check for EasyEDA V3 transform order:
    # Default Y-down SCH canvas rotates by -rotation (CW in math, visual CCW), then horizontal mirror (x -> -x), then translate:
    # (20, 10) rotated -90 deg -> (10, -20); horizontal mirror -> (-10, -20); translate (100, -50) -> (90, -70).
    pin = SchSymbolPin("p1", x=20.0, y=10.0, length=10.0, rotation=0.0, pin_number="1", pin_name="1")
    wx, wy = transform_symbol_pin(pin, comp_x=100.0, comp_y=-50.0, rotation=90.0, is_mirror=True)
    assert math.isclose(wx, 90.0, abs_tol=1e-4)
    assert math.isclose(wy, -70.0, abs_tol=1e-4)
    # Explicit Y-up mode (`yAxisDirection == "up"`) rotates by +rotation (CCW): (20, 10) -> (-10, 20) -> mirror (10, 20) -> (110, -30)
    wx_up, wy_up = transform_symbol_pin(pin, comp_x=100.0, comp_y=-50.0, rotation=90.0, is_mirror=True, y_axis_up=True)
    assert math.isclose(wx_up, 110.0, abs_tol=1e-4)
    assert math.isclose(wy_up, -30.0, abs_tol=1e-4)

    if not OFFICIAL_SCH.is_file():
        pytest.skip(f"Optional local fixture not present: {OFFICIAL_SCH}")

    doc = parse_esch2(OFFICIAL_SCH)
    assert doc.doc_uuid == "ea6d0c40a1576515"
    assert {"R1", "R2", "L1", "C1"} <= doc.all_designators()

    # R1 in P1.esch2 sits at (325, -545), rotation=90 (Y-down -> -90 deg), isMirror=False; matches PCB1.epcb2 (Pin 1=GND, Pin 2=VCC)
    r1_tips = doc.get_component_pin_tips("R1")
    assert r1_tips["1"] == (325.0, -525.0)
    assert r1_tips["2"] == (325.0, -565.0)
    # In P1.esch2, R1 Pin 1 wire goes to Ground-GND NetFlag (ATTR NET="") and Pin 2 wire goes to Power-VCC NetFlag (ATTR NET="")
    r1_nets = doc.get_component_pin_nets("R1")
    assert r1_nets["1"] == "GND"
    assert r1_nets["2"] == "VCC"


def test_parse_lab5_root_esch2_and_lab1_epru_embedded_sch_page(tmp_path: Path) -> None:
    """Verify real LAB5 SCH_0_P1.esch2 and embedded SCH_PAGE inside Lab1.epru parse & roundtrip cleanly."""
    if LAB5_SCH.is_file():
        doc5 = parse_esch2(LAB5_SCH)
        assert {"U1", "U2", "U3", "U4"} <= doc5.all_designators()
        wire_nets = {w.resolved_net for w in doc5.wires.values() if w.resolved_net}
        assert {"LO", "IF", "RF", "GND"} <= wire_nets

    if LAB1_EPRU.is_file():
        doc1 = parse_esch2(LAB1_EPRU)
        assert {"U1", "P1", "U2", "U3"} <= doc1.all_designators()
        # Patch embedded SCH_PAGE inside a copy of Lab1.epru without breaking PCB block
        sp = SafeEschPatcher(doc1)
        sp.update_component_attrs("U1", {"Value": "LT1009_VERIFIED"})
        out_epru = sp.write_to_file(tmp_path / "Lab1_patched.epru")
        re_sch = parse_esch2(out_epru)
        assert re_sch.get_component("U1") is not None
        assert re_sch.get_component("U1").value == "LT1009_VERIFIED"
        re_pcb = parse_epcb2(out_epru)
        assert len(re_pcb.components) > 0


def test_safe_esch_patcher_next_designator_add_passive_and_attr_reuse(tmp_path: Path) -> None:
    """Verify next_designator across SCH+PCB, add_passive_component, ATTR ID reuse, LF, and closing `|`."""
    src_esch = _build_minimal_clean_esch2(tmp_path / "clean.esch2")
    doc = parse_esch2(src_esch)
    patcher = SafeEschPatcher(doc)

    # Collides with PCB R5 -> allocates R6 then R7
    d1 = patcher.next_designator("R", existing_pcb_designators={"R5"})
    d2 = patcher.next_designator("R", existing_pcb_designators={"R5"})
    c1 = patcher.next_designator("C", existing_pcb_designators={"C1", "C3"})
    assert (d1, d2, c1) == ("R6", "R7", "C4")

    # Add capacitor C4 with SYMBOL + DEVICE + Unique ID + ATTRs + 2 WIRE stubs
    added = patcher.add_passive_component(
        designator=c1,
        value="100nF",
        package="0402",
        lcsc_id="C1525",
        mpn="CL05B104KO5NNNC",
        x=300.0,
        y=-200.0,
        net_a="3V3",
        net_b="GND",
        role="capacitor",
        voltage_rating="16V",
    )
    assert added["designator"] == "C4"
    assert added["unique_id"].startswith("gge")
    assert len(added["wire_ids"]) == 2

    # Update R1 Value reusing its EXISTING ATTR record ID ("ra5")!
    r1_before = doc.get_component("R1")
    assert r1_before is not None
    old_val_aid = r1_before.child_attrs["Value"][0]
    patcher.update_component_attrs("R1", {"Value": "22k", "Supplier Part": "C25768"})

    out_esch = patcher.write_to_file(tmp_path / "patched.esch2")
    raw_bytes = out_esch.read_bytes()
    assert b"\r\n" not in raw_bytes  # Strictly LF
    text_lines = raw_bytes.decode("utf-8").splitlines()
    assert all(ln.endswith("|") for ln in text_lines if ln.strip())

    # Check ATTR ID reuse and monotonic tickets inside SCH_PAGE
    in_sch = False
    sch_tickets: list[int] = []
    val_aids: list[str] = []
    for ln in text_lines:
        parsed = parse_epcb2_line(ln)
        assert parsed is not None
        outer, inner = parsed
        if outer.get("type") == "DOCHEAD":
            in_sch = isinstance(inner, dict) and inner.get("docType") == "SCH_PAGE"
            continue
        if in_sch:
            tk = int(outer.get("ticket", 0))
            if tk > 42:
                sch_tickets.append(tk)
            if outer.get("type") == "ATTR" and isinstance(inner, dict):
                if inner.get("parentId") == "comp_r1" and inner.get("key") == "Value":
                    val_aids.append(str(outer.get("id")))
    assert sch_tickets == sorted(sch_tickets) and len(set(sch_tickets)) == len(sch_tickets)
    assert val_aids == [old_val_aid, old_val_aid]

    reloaded = parse_esch2(out_esch)
    assert reloaded.get_component("R1").value == "22k"
    assert reloaded.get_component("R1").attrs["Supplier Part"] == "C25768"
    c4_re = reloaded.get_component("C4")
    assert c4_re is not None
    assert c4_re.value == "100nF"
    assert c4_re.unique_id == added["unique_id"]
    assert reloaded.get_component_pin_nets("C4") == {"1": "3V3", "2": "GND"}


def test_safe_esch_patcher_add_wire_rename_and_remap_pin_net_all_topologies(tmp_path: Path) -> None:
    """Test add_wire, rename_wire_or_netflag, and remap_pin_net on multi-branch WIRE, NetFlag, and direct abutment."""
    src_esch = _build_minimal_clean_esch2(tmp_path / "topo.esch2")
    doc = parse_esch2(src_esch)
    patcher = SafeEschPatcher(doc)

    # 1) Multi-branch WIRE split: U1 Pin 1 shares wire_mb with R1 Pin 1 -> only seg_u1_p1 is deleted via |||
    res_mb = patcher.remap_pin_net("U1", "1", "SPI_CS", "GPIO12_NEW")
    assert res_mb["topology"] == "multi_branch_wire_split"
    assert res_mb["deleted_line_ids"] == ["seg_u1_p1"]

    # 2) Exclusive NetFlag: U1 Pin 2 -> comp_nf1 (VCC_OLD -> 3V3_CLEAN)
    res_nf = patcher.remap_pin_net("U1", "2", "VCC_OLD", "3V3_CLEAN")
    assert res_nf["topology"] == "exclusive_netflag"

    # 3) Direct pin abutment: U1 Pin 3 directly touches R2 Pin 2 at (60, -100) -> pin ATTR override without mutating R2
    res_ab = patcher.remap_pin_net("U1", "3", "", "UART_TX")
    assert res_ab["topology"] == "direct_pin_abutment"

    # 4) Explicit add_wire + rename_wire_or_netflag
    w_extra = patcher.add_wire([(300.0, -300.0), (340.0, -300.0), (340.0, -320.0)], net_name="TMP_NET")
    patcher.rename_wire_or_netflag(w_extra, "FINAL_NET")

    out_esch = patcher.write_to_file(tmp_path / "topo_patched.esch2")
    reloaded = parse_esch2(out_esch)

    assert reloaded.get_component_pin_nets("U1")["1"] == "GPIO12_NEW"
    assert reloaded.get_component_pin_nets("U1")["2"] == "3V3_CLEAN"
    assert reloaded.get_component_pin_nets("U1")["3"] == "UART_TX"
    # Sibling R1 Pin 1 MUST still be on SPI_CS!
    assert reloaded.get_component_pin_nets("R1")["1"] == "SPI_CS"
    # Sibling R2 Pin 2 MUST NOT have been given UART_TX
    assert reloaded.get_component_pin_nets("R2")["2"] != "UART_TX"
    assert reloaded.wires[w_extra].resolved_net == "FINAL_NET"


def test_safe_epcb2_patcher_pad_net_passive_pour_and_via(tmp_path: Path) -> None:
    """Test update_pad_net (including derived pad_eid), synchronized passive add, reshape_pour, add_pour, and add_via."""
    # Build PCB with FOOTPRINT pad having NO initial PAD_NET record + board_outline + PROHIBIT keepout + POUR + stale POURED
    pcb_path = tmp_path / "board" / "pcb" / "PCB1.epcb2"
    pcb_path.parent.mkdir(parents=True)
    sch_path = tmp_path / "board" / "sch" / "P1.esch2"
    sch_path.parent.mkdir(parents=True)
    _build_minimal_clean_esch2(sch_path)

    fp_ic = "aaaa1111aaaa1111"
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "client": "rf_pilot", "uuid": fp_ic, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "IC_3P", "description": "", "tags": [], "source": ""}),
        _rec("PAD", "pad_a", 2, {"groupId": 0, "netName": "", "layerId": 1, "num": "1", "centerX": -40, "centerY": 0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 20, "height": 20, "radius": 0}}),
        _rec("PAD", "pad_b", 3, {"groupId": 0, "netName": "", "layerId": 1, "num": "2", "centerX": 0, "centerY": 0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 20, "height": 20, "radius": 0}}),
        _rec("PAD", "pad_idle", 4, {"groupId": 0, "netName": "", "layerId": 1, "num": "3", "centerX": 40, "centerY": 0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 20, "height": 20, "radius": 0}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "client": "rf_pilot", "uuid": "bbbb2222bbbb2222", "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}),
        _rec("META", "META", 1, {"title": "PCB1", "parent": "", "source": "", "board": "cccc3333cccc3333", "zIndex": None}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 3, {"layerId": 15, "layerType": "SIGNAL", "layerName": "L2", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bot", "use": True}),
        _rec("LINE", "out_1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1000, "endY": 0, "width": 4}),
        _rec("LINE", "out_2", 6, {"netName": "", "layerId": 11, "startX": 1000, "startY": 0, "endX": 1000, "endY": 800, "width": 4}),
        _rec("LINE", "out_3", 7, {"netName": "", "layerId": 11, "startX": 1000, "startY": 800, "endX": 0, "endY": 800, "width": 4}),
        _rec("LINE", "out_4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 800, "endX": 0, "endY": 0, "width": 4}),
        _rec("COMPONENT", "comp_u1_pcb", 9, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "U1", "Unique ID": "gge1", "Footprint": fp_ic}}),
        _rec("PAD_NET", '["PAD_NET","comp_u1_pcb","1","pad_a"]', 10, {"padNet": "SPI_CS"}),
        # Note: pad 3 ("pad_idle") has NO PAD_NET record yet!
        _rec("REGION", "ko_ant", 11, {"layerId": 15, "regionType": "PROHIBIT", "prohibitType": ["TRACK", "COPPER", "PLANE"], "path": [[700, 500, "L", 950, 500, 950, 750, 700, 750, 700, 500]], "name": "ANT_KO"}),
        _rec("POUR", "pour_pwr", 12, {"netName": "3V3", "layerId": 15, "name": "PWR_3V3", "order": 0, "path": [[50, 50, "L", 400, 50, 400, 400, 50, 400, 50, 50]]}),
        _rec("POURED", '["POURED","pour_pwr"]', 13, {"targetId": "pour_pwr", "pourFill": [{"fill": True, "path": [[50, 50, "L", 400, 50, 400, 400, 50, 400, 50, 50]]}]}),
    ]
    with pcb_path.open("w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(pcb_lines) + "\n")

    pcb_doc = parse_epcb2(pcb_path)
    sch_doc = parse_esch2(sch_path)
    pcb_patcher = SafeEpcb2Patcher(pcb_doc)
    sch_patcher = SafeEschPatcher(sch_doc)

    # 1) Update previously unconnected pad 3 with empty pad_eid -> derives "pad_idle" from PadPrimitive.id!
    pn_id = pcb_patcher.update_pad_net("comp_u1_pcb", "3", "", "GPIO10_SAFE")
    assert '"pad_idle"' in pn_id

    # 2) Synchronized passive component add (SCH + PCB sharing Unique ID & Designator)
    new_des = sch_patcher.next_designator("C", [c.designator for c in pcb_doc.components.values() if c.designator])
    sch_res = sch_patcher.add_passive_component(
        designator=new_des,
        value="10uF",
        package="0603",
        lcsc_id="C19702",
        mpn="CL10A106KP8NNNC",
        x=320.0,
        y=-180.0,
        net_a="3V3",
        net_b="GND",
        role="capacitor",
        voltage_rating="10V",
    )
    pcb_res = pcb_patcher.add_passive_component_pcb(
        designator=new_des,
        value="10uF",
        package="0603",
        lcsc_id="C19702",
        mpn="CL10A106KP8NNNC",
        x=None,
        y=None,
        net_a="3V3",
        net_b="GND",
        voltage_rating="10V",
        unique_id=sch_res["unique_id"],
    )
    assert 0.0 < pcb_res["x"] < 1000.0 and 0.0 < pcb_res["y"] < 800.0

    # 3) Reshape POUR extending past outline & into PROHIBIT keepout -> clipped + stale POURED deleted via |||
    pcb_patcher.reshape_pour(
        pcb_doc.pours["pour_pwr"],
        [(-50.0, -50.0), (1100.0, -50.0), (1100.0, 900.0), (-50.0, 900.0)],
        net_name="3V3_UPGRADED",
        outline_inset_mil=15.0,
    )
    # 4) Add new POUR and NORMAL + SUTURE vias
    new_pour_id = pcb_patcher.add_pour("GND", 2, [(20.0, 20.0), (980.0, 20.0), (980.0, 780.0), (20.0, 780.0)], name="BOT_GND")
    v_pwr = pcb_patcher.add_via(150.0, 150.0, "3V3_UPGRADED", hole_diameter=12.0, via_diameter=24.0, via_type="NORMAL")
    v_sut = pcb_patcher.add_via(180.0, 150.0, "GND", via_type="SUTURE")

    out_epcb2 = pcb_patcher.write_to_project(tmp_path / "cloned_board", sch_patchers=sch_patcher)
    re_pcb = parse_epcb2(out_epcb2)
    re_sch = parse_esch2(tmp_path / "cloned_board" / "sch" / "P1.esch2")

    assert re_pcb.component_pin_nets["comp_u1_pcb"]["3"] == "GPIO10_SAFE"
    assert re_pcb.pads["comp_u1_pcbpad_idle"].net_name == "GPIO10_SAFE"
    assert re_pcb.vias[v_pwr].via_type == "NORMAL"
    assert re_pcb.vias[v_sut].is_stitching is True
    assert new_pour_id in re_pcb.pours

    # Stale POURED deleted, reshaped POUR clipped to outline inset (15 mil) & keepout (700..950, 500..750)
    assert '["POURED","pour_pwr"]' not in re_pcb.poured
    reshaped_poly = parse_complex_polygon(re_pcb.pours["pour_pwr"].path)
    assert reshaped_poly is not None
    minx, miny, maxx, maxy = reshaped_poly.bounds
    assert minx >= 14.9 and miny >= 14.9 and maxx <= 985.1 and maxy <= 785.1
    ko_poly = parse_complex_polygon(re_pcb.regions["ko_ant"].path)
    assert reshaped_poly.intersection(ko_poly).area < 1e-3
    # build_layer_copper_geometry reads the reshaped 3V3_UPGRADED polygon!
    cu = build_layer_copper_geometry(re_pcb, 15, "3V3_UPGRADED")
    assert cu.area > 500000.0

    # Synchronized new component C1 across SCH & PCB
    c_pcb = next(c for c in re_pcb.components.values() if c.designator == new_des)
    c_sch = re_sch.get_component(new_des)
    assert c_sch is not None
    assert c_pcb.attrs["Unique ID"] == c_sch.unique_id
    assert c_pcb.attrs["Supplier Part"] == "C19702"
    assert re_pcb.component_pin_nets[c_pcb.id] == {"1": "3V3", "2": "GND"}


def test_write_to_project_guards_root_copy_and_closing_pipe_guard(tmp_path: Path) -> None:
    """Verify self-overwrite / nested out_dir ValueError, flat LAB5 sibling copying, and closing `|` fix."""
    # 1) Self-overwrite and nested directory guard on pcb/ subdir project
    doc_case1 = parse_epcb2(CASE1_PCB)
    p1 = SafeEpcb2Patcher(doc_case1)
    with pytest.raises(ValueError):
        p1.write_to_project(CASE1_PCB.parent.parent)
    with pytest.raises(ValueError):
        p1.write_to_project(CASE1_PCB.parent.parent / "nested_out")

    # 2) Flat root project (like LAB5: LAB5.epcb2 + SCH_0_P1.esch2 at root)
    if LAB5_PCB.is_file() and LAB5_SCH.is_file():
        doc_lab5 = parse_epcb2(LAB5_PCB)
        p5 = SafeEpcb2Patcher(doc_lab5)
        with pytest.raises(ValueError):
            p5.write_to_project(LAB5_PROJ)
        with pytest.raises(ValueError):
            p5.write_to_project(LAB5_PROJ / "sub_out")

        p5.add_via(100.0, 100.0, "GND", via_type="SUTURE")
        out_lab5_pcb = p5.write_to_project(
            tmp_path / "lab5_clone",
            sch_replacements_by_des={"U1": {"Value": "ADE-25MH+"}},
        )
        assert out_lab5_pcb.is_file()
        cloned_sch = tmp_path / "lab5_clone" / LAB5_SCH.name
        assert cloned_sch.is_file()
        # Closing `|` guard ensured every line ends with `|`
        for ln in cloned_sch.read_text(encoding="utf-8").splitlines():
            if ln.strip():
                assert ln.endswith("|")
        for ln in out_lab5_pcb.read_text(encoding="utf-8").splitlines():
            if ln.strip():
                assert ln.endswith("|")
        re_lab5_sch = parse_esch2(cloned_sch)
        assert re_lab5_sch.get_component("U1").value == "ADE-25MH+"


def test_lceda_format_validate_on_patched_sch_and_pcb(tmp_path: Path) -> None:
    """When lceda-pro is available, verify 0 format errors on patched .esch2 and .epcb2."""
    if detect_lceda_executable() is None:
        pytest.skip("lceda-pro not available in environment")

    cli = LcedaCli()

    # 1) Clean schematic patched with add_passive_component + update_component_attrs + add_wire + remap_pin_net
    src_esch = _build_minimal_clean_esch2(tmp_path / "val_sch.esch2")
    sch_doc = parse_esch2(src_esch)
    sp = SafeEschPatcher(sch_doc)
    sp.add_passive_component(
        designator="C10",
        value="100nF",
        package="0402",
        lcsc_id="C1525",
        mpn="CL05B104KO5NNNC",
        x=300.0,
        y=-200.0,
        net_a="3V3",
        net_b="GND",
        role="capacitor",
        voltage_rating="16V",
    )
    sp.update_component_attrs("R1", {"Value": "4.7k"})
    sp.add_wire([(260.0, -200.0), (260.0, -240.0)], net_name="3V3")
    sp.remap_pin_net("U1", "1", "SPI_CS", "GPIO12")
    out_esch = sp.write_to_file(tmp_path / "val_sch_patched.esch2")

    sch_fv = cli.format_validate(out_esch)
    assert sch_fv.error_count == 0, f"Schematic format errors: {sch_fv.problems}"
    assert sch_fv.warning_count == 0, f"Schematic format warnings: {sch_fv.problems}"

    # 2) Case 1 PCB patched with add_passive_component_pcb + update_pad_net + reshape_pour + add_pour + add_via
    pcb_doc = parse_epcb2(CASE1_PCB)
    pp = SafeEpcb2Patcher(pcb_doc)
    pp.add_passive_component_pcb(
        designator="C99",
        value="10uF",
        package="0603",
        lcsc_id="C19702",
        mpn="CL10A106KP8NNNC",
        x=None,
        y=None,
        net_a="3V3_PWR",
        net_b="GND",
        voltage_rating="10V",
    )
    pp.reshape_pour(
        pcb_doc.pours["pour_l2_gnd"],
        [(20.0, 20.0), (1380.0, 20.0), (1380.0, 880.0), (20.0, 880.0)],
    )
    pp.add_pour("3V3_PWR", 17, [(30.0, 30.0), (1370.0, 30.0), (1370.0, 870.0), (30.0, 870.0)], name="L3_PWR")
    pp.add_via(250.0, 320.0, "3V3_PWR", via_type="NORMAL")
    out_epcb2 = pp.write_to_project(tmp_path / "val_case1_out")

    pcb_fv = cli.format_validate(out_epcb2)
    assert pcb_fv.error_count == 0, f"PCB format errors: {pcb_fv.problems}"


def test_remap_pin_net_shared_segment_in_multibranch_wire_preserves_siblings(tmp_path: Path) -> None:
    """When a multi-branch WIRE has >= 2 segments and the deleted segment touches a sibling pin, preserve old_net on all siblings."""
    src_esch = _build_minimal_clean_esch2(tmp_path / "shared_mb.esch2")
    doc = parse_esch2(src_esch)
    sp = SafeEschPatcher(doc)
    # Add R3 whose Pin 1 at (200, -140) shares a single WIRE segment with R4 Pin 1 at (300, -140),
    # while a second branch segment in the same WIRE runs from midpoint (250, -140) to (250, -180).
    r3 = sp.add_passive_component("R3", "1k", "0402", "C11702", "RC0402", 220.0, -140.0, "", "", role="resistor")
    r4 = sp.add_passive_component("R4", "1k", "0402", "C11702", "RC0402", 320.0, -140.0, "", "", role="resistor")
    r5 = sp.add_passive_component("R5", "1k", "0402", "C11702", "RC0402", 270.0, -180.0, "", "", role="resistor")
    # R3.1 = (200, -140), R4.1 = (300, -140), R5.1 = (250, -180)
    wid = sp.add_wire([(200.0, -140.0), (300.0, -140.0)], net_name="SIG_OLD")
    # Append second branch LINE in the same WIRE group (`wid`) from midpoint (250, -140) -> R5.1 (250, -180)
    extra_lid = sp._new_id()
    extra_tk = sp._alloc_ticket()
    extra_seg = {
        "fillColor": None,
        "fillStyle": None,
        "strokeColor": None,
        "strokeStyle": None,
        "strokeWidth": None,
        "startX": 250.0,
        "startY": -140.0,
        "endX": 250.0,
        "endY": -180.0,
        "lineGroup": wid,
    }
    sp._queue_line(sp._format_record("LINE", extra_lid, extra_tk, extra_seg))
    out1 = sp.write_to_file(tmp_path / "shared_mb_step1.esch2")

    sp2 = SafeEschPatcher(parse_esch2(out1))
    sp2.remap_pin_net("R3", "1", "SIG_OLD", "SIG_NEW")
    out2 = sp2.write_to_file(tmp_path / "shared_mb_step2.esch2")

    reloaded = parse_esch2(out2)
    assert reloaded.get_component_pin_nets(r3["designator"])["1"] == "SIG_NEW"
    assert reloaded.get_component_pin_nets(r4["designator"])["1"] == "SIG_OLD"
    assert reloaded.get_component_pin_nets(r5["designator"])["1"] == "SIG_OLD"

    if detect_lceda_executable() is not None:
        fv = LcedaCli().format_validate(out2)
        assert fv.error_count == 0, f"Format errors: {fv.problems}"

